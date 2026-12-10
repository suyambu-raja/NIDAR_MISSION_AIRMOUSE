"""
Master ROS 2 Integration Manager for NIDAR AirMouse GCS.
Coordinates the subscriber bridge, video bridge, command bridge, AND provides the
centralized headless ROS 2 contract ingestion adapter (requires NO rclpy runtime
on Windows) so live ROS 2 nodes and deterministic MOCK_ROS_INTERFACE fixtures
share the exact same validated pipeline.
"""
import asyncio
import inspect
import json
import threading
import time
from typing import Optional, Any, Dict, List, Tuple

try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

from communication.ros2_bridge import ROS2BridgeNode
from communication.video_bridge import VideoBridgeNode
from communication.command_bridge import CommandBridgeNode
from communication.ros2_contract import (
    ROS_CONTRACT_SCHEMA_VERSION,
    ROSContractEnvelope,
    ROSContractValidationError,
    ROSContractValidator,
    get_ros_interface_contract_spec,
)
from backend.schemas import ClientMessageValidationError, validate_client_message


class ROS2IntegrationManager:
    """
    Master coordinator for live ROS 2 backend integration.
    """

    def __init__(self, message_queue, server=None, grid_mgr=None):
        self.message_queue = message_queue
        self.server = server
        self.grid_mgr = grid_mgr or (getattr(server, "grid_mgr", None) if server else None)

        self.ros2_bridge: Optional[ROS2BridgeNode] = None
        self.video_bridge: Optional[VideoBridgeNode] = None
        self.command_bridge: Optional[CommandBridgeNode] = None

        self._executor = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self.is_ros2_active = False

        # Centralized headless ROS contract validator & cached interface state
        self.contract_validator = ROSContractValidator()
        self.clear_state()

        # Hook into server's command handler if server is provided
        if self.server and hasattr(self.server, "_handle_client_command"):
            self._hook_server_commands()

    def clear_state(self) -> None:
        """Clears cached ROS interface metrics, prior-source state, and sequence counters."""
        self.contract_validator.reset()
        self.packets_received: int = 0
        self.packets_rejected: int = 0
        self.last_packet_epoch: Optional[float] = None
        self.last_message_type: Optional[str] = None
        self.last_error: Optional[str] = None
        self.last_error_code: Optional[str] = None
        self.packet_counts_by_type: Dict[str, int] = {}
        self.rejected_reasons: Dict[str, int] = {}
        self._pending_coros: List[Any] = []
        self.latest_regions: Optional[Dict[str, Any]] = None
        self.latest_ros_mission_status: Optional[Dict[str, Any]] = None
        self.latest_sensor_health: Optional[Dict[str, Any]] = None
        self.latest_comm_status: Optional[Dict[str, Any]] = None
        self.latest_camera_metadata: Dict[str, Dict[str, Any]] = {}
        self.latest_ai_health: Optional[Dict[str, Any]] = None
        self.latest_failsafe: Optional[Dict[str, Any]] = None
        self.latest_pose: Optional[Dict[str, Any]] = None
        self.ros_frame_transform: Any = None
        self.outbound_tx_count: int = 0
        self._camera_frame_epochs: Dict[str, Any] = {}

    def get_status_snapshot(self, now: Optional[float] = None) -> Dict[str, Any]:
        ts = now if now is not None else time.time()
        age_s = round(max(0.0, ts - self.last_packet_epoch), 2) if self.last_packet_epoch else None
        is_stale = bool(age_s is not None and age_s > self.contract_validator.stale_timeout_sec)
        conn_state = "DISCONNECTED"
        if self.last_packet_epoch is not None:
            conn_state = "STALE" if is_stale else ("ACTIVE_RCLPY" if self.is_ros2_active else "MOCK_ACTIVE")
        elif self.is_ros2_active:
            conn_state = "LISTENING"
        return {
            "schema_version": ROS_CONTRACT_SCHEMA_VERSION,
            "rclpy_available": ROS2_AVAILABLE,
            "is_ros2_active": self.is_ros2_active,
            "connection_state": conn_state,
            "packets_received": self.packets_received,
            "packets_rejected": self.packets_rejected,
            "last_packet_epoch": self.last_packet_epoch,
            "packet_age_s": age_s,
            "last_message_type": self.last_message_type,
            "last_error": self.last_error,
            "last_error_code": self.last_error_code,
            "packet_counts_by_type": dict(self.packet_counts_by_type),
            "rejected_reasons": dict(self.rejected_reasons),
            "latest_regions": self.latest_regions,
            "latest_ros_mission_status": self.latest_ros_mission_status,
            "latest_comm_status": self.latest_comm_status,
            "latest_camera_metadata": dict(self.latest_camera_metadata),
            "latest_ai_health": self.latest_ai_health,
            "latest_failsafe": self.latest_failsafe,
            "outbound_tx_count": self.outbound_tx_count,
            "physical_hardware_verified": False,
        }

    def _enqueue_high(self, payload: Dict[str, Any]) -> None:
        if not self.message_queue:
            return
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(self.message_queue.put_high(payload))
        except RuntimeError:
            try:
                self.message_queue.high_queue.put_nowait(payload)
            except Exception:
                pass

    def _enqueue_normal(self, payload: Dict[str, Any]) -> None:
        if not self.message_queue:
            return
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(self.message_queue.put_normal(payload))
        except RuntimeError:
            try:
                self.message_queue.normal_queue.put_nowait(payload)
            except Exception:
                pass

    def _enqueue_video(self, camera_id: str, payload: Dict[str, Any]) -> None:
        if not self.message_queue:
            return
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(self.message_queue.put_video_frame(camera_id, payload))
        except RuntimeError:
            q = (
                getattr(self.message_queue, "video_thermal_queue", None)
                if camera_id == "thermal"
                else getattr(self.message_queue, "video_rgb_queue", None)
            )
            if q is not None:
                try:
                    if q.full():
                        q.get_nowait()
                    q.put_nowait(payload)
                except Exception:
                    pass

    def _persist_db(self, fn_name: str, *args: Any, **kwargs: Any) -> None:
        if not self.server or not getattr(self.server, "mission_db", None):
            return
        db = self.server.mission_db
        fn = getattr(db, fn_name, None)
        if not callable(fn):
            return
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(db.async_call(fn, *args, **kwargs))
        except RuntimeError:
            try:
                fn(*args, **kwargs)
            except Exception:
                pass

    def ingest_ros_envelope(
        self,
        raw_msg: Dict[str, Any],
        *,
        frame_transform: Any = None,
    ) -> Tuple[bool, Optional[str], Dict[str, Any]]:
        """
        Centralized headless entry point for ROS 2 contract envelopes.
        Works identically without rclpy (Windows development/mock fixtures) or with rclpy.
        Returns (accepted, error_message, result_detail).
        """
        srv = self.server
        active_profile = getattr(srv, "operating_profile", "SIMULATION") if srv else "SIMULATION"
        telem_src = getattr(srv, "telemetry_source", "MOCK_ROS_INTERFACE") if srv else "MOCK_ROS_INTERFACE"
        aux_ros = bool(getattr(srv, "_auxiliary_ros_mapping", False)) if srv else False
        allow_mock = (
            bool(active_profile == "SIMULATION" and (telem_src == "MOCK_ROS_INTERFACE" or (telem_src == "EXTERNAL_SITL" and aux_ros)))
            if srv
            else True
        )
        is_sim_profile = bool(getattr(srv, "allow_simulation_data", True)) if srv else True

        if frame_transform is None:
            frame_transform = getattr(self, "ros_frame_transform", None)

        try:
            env = self.contract_validator.validate_envelope(
                raw_msg,
                active_profile=active_profile,
                allow_mock=allow_mock,
                frame_transform=frame_transform,
            )
        except ROSContractValidationError as exc:
            self.packets_rejected += 1
            self.last_error = exc.message
            self.last_error_code = exc.code
            self.rejected_reasons[exc.code] = self.rejected_reasons.get(exc.code, 0) + 1
            if srv and hasattr(srv, "_record_security_event"):
                srv._record_security_event(f"ROS_CONTRACT_{exc.code}", exc.message)
            return False, exc.message, {"code": exc.code, "message_type": exc.message_type}

        if getattr(env, "session_reset_applied", False) and srv and hasattr(srv, "_record_security_event"):
            srv._record_security_event(
                "ROS_SESSION_RESET",
                f"Monotonic sequence counter reset by {env.source_id}:{env.message_type} (ts={env.original_timestamp:.3f})",
            )

        # Enforce multi-stream source ownership: when EXTERNAL_SITL owns FCU telemetry, ROS cannot overwrite FCU pose/comm
        if telem_src == "EXTERNAL_SITL" and env.message_type in ("drone_pose", "odometry", "comm_status"):
            self.packets_rejected += 1
            msg = f"Competing stream '{env.message_type}' rejected: EXTERNAL_SITL owns FCU telemetry."
            self.last_error = msg
            self.last_error_code = "COMPETING_STREAM_OWNER"
            self.rejected_reasons["COMPETING_STREAM_OWNER"] = self.rejected_reasons.get("COMPETING_STREAM_OWNER", 0) + 1
            return False, msg, {"code": "COMPETING_STREAM_OWNER", "message_type": env.message_type}

        # Enforce that HARDWARE mode rejects any envelope claiming simulation/mock provenance
        if not is_sim_profile and (env.is_mock or env.operating_profile != "HARDWARE"):
            self.packets_rejected += 1
            msg = "Rejected non-HARDWARE ROS envelope in HARDWARE profile."
            self.last_error = msg
            self.last_error_code = "ISOLATION_VIOLATION"
            self.rejected_reasons["ISOLATION_VIOLATION"] = self.rejected_reasons.get("ISOLATION_VIOLATION", 0) + 1
            return False, msg, {"code": "ISOLATION_VIOLATION"}

        # Enforce mission-ID consistency when an active mission session exists
        active_mid = getattr(srv, "current_mission_id", None) if srv else None
        if active_mid and env.mission_id and env.mission_id != active_mid:
            self.packets_rejected += 1
            msg = f"Rejected ROS envelope for mismatched mission_id '{env.mission_id}' (active: '{active_mid}')."
            self.last_error = msg
            self.last_error_code = "MISSION_ID_MISMATCH"
            self.rejected_reasons["MISSION_ID_MISMATCH"] = self.rejected_reasons.get("MISSION_ID_MISMATCH", 0) + 1
            if srv and hasattr(srv, "_record_security_event"):
                srv._record_security_event("ROS_MISSION_ID_MISMATCH", msg)
            return False, msg, {"code": "MISSION_ID_MISMATCH", "message_type": env.message_type}

        self.packets_received += 1
        self.last_packet_epoch = env.receive_timestamp
        self.last_message_type = env.message_type
        self.packet_counts_by_type[env.message_type] = self.packet_counts_by_type.get(env.message_type, 0) + 1
        self.last_error = None
        self.last_error_code = None

        route_res = self._route_validated_envelope(env, is_sim_profile=is_sim_profile)
        return True, None, {
            "schema_version": env.schema_version,
            "message_type": env.message_type,
            "seq": env.seq,
            "validity_status": env.validity_status,
            "is_mock": env.is_mock,
            **route_res,
        }

    async def ingest_ros_envelope_async(
        self,
        raw_msg: Dict[str, Any],
        *,
        frame_transform: Any = None,
    ) -> Tuple[bool, Optional[str], Dict[str, Any]]:
        """Async variant that awaits mission-state transitions sequentially without batch races."""
        ok, err, detail = self.ingest_ros_envelope(raw_msg, frame_transform=frame_transform)
        pending = list(self._pending_coros)
        self._pending_coros.clear()
        for coro in pending:
            await coro
        return ok, err, detail

    def _route_validated_envelope(self, env: ROSContractEnvelope, *, is_sim_profile: bool) -> Dict[str, Any]:
        srv = self.server
        p = dict(env.payload)
        src_label = "MOCK_ROS_INTERFACE" if env.is_mock else "ROS2"
        mid = getattr(srv, "current_mission_id", None) if srv else None
        mtype = env.message_type

        if mtype in ("drone_pose", "odometry"):
            loc_verified = bool(p.get("localization_verified", True))
            if self.grid_mgr and loc_verified:
                loc = self.grid_mgr.localize_metric(p["x"], p["y"], coord_frame=env.coord_frame)
                grid_cell = loc["grid_cell"] if loc.get("verified") else loc.get("grid_cell", "UNVERIFIED")
            else:
                grid_cell = "UNVERIFIED"

            telem_dict = {
                "type": "telemetry",
                "timestamp": env.original_timestamp,
                "original_timestamp": env.original_timestamp,
                "receive_timestamp": env.receive_timestamp,
                "x": p["x"],
                "y": p["y"],
                "z": p["z"],
                "altitude": p["altitude"],
                "roll": p["roll"],
                "pitch": p["pitch"],
                "heading": p["heading"],
                "yaw": p["yaw"],
                "velocity": p["velocity"],
                "coord_frame": p["coord_frame"],
                "localization_verified": loc_verified,
                "grid_cell": grid_cell,
                "telemetry_source": src_label,
                "data_source": src_label,
                "is_simulation": is_sim_profile or env.is_mock,
                "is_mock": env.is_mock,
                "hardware_connected": (not is_sim_profile and not env.is_mock),
                "mavlink_connected": bool(self.latest_comm_status.get("connected", False)) if self.latest_comm_status else False,
                "flight_mode": str(self.latest_comm_status.get("mode", "UNKNOWN")) if self.latest_comm_status else "UNKNOWN",
                "armed": bool(self.latest_comm_status.get("armed", False)) if self.latest_comm_status else False,
            }
            if srv:
                prev = getattr(srv, "_latest_telemetry_dict", None) or {}
                for keep_k in ("battery_v", "battery_pct", "battery_a"):
                    if keep_k in prev and prev[keep_k] is not None:
                        telem_dict[keep_k] = prev[keep_k]
                srv._latest_telemetry_dict = dict(telem_dict)
                if getattr(srv, "health_registry", None):
                    srv.health_registry.update_pixhawk_and_pm02(
                        {**telem_dict, "is_simulation": is_sim_profile or env.is_mock},
                        is_simulation_profile=is_sim_profile,
                    )
                if not is_sim_profile and not env.is_mock:
                    srv._last_hw_telemetry_time = env.receive_timestamp
                if mid:
                    self._persist_db(
                        "record_telemetry_dict",
                        mid,
                        dict(telem_dict),
                        operating_profile=srv.operating_profile,
                        is_simulation=is_sim_profile,
                    )
            self.latest_pose = telem_dict
            self._enqueue_normal(telem_dict)
            return {"grid_cell": grid_cell, "localization_verified": loc_verified}

        if mtype == "occupancy_grid":
            comp_summary = None
            if srv and getattr(srv, "competition_grid", None):
                srv.competition_grid.ingest_occupancy_points(
                    p.get("occupied_cells", []),
                    p.get("free_cells", []),
                    timestamp=env.original_timestamp,
                    source=src_label,
                )
                comp_summary = srv.competition_grid.export_grid_summary(include_cells=False)

            map_out = {
                "type": "map_update",
                "timestamp": env.original_timestamp,
                "width": p["width"],
                "height": p["height"],
                "resolution": p["resolution"],
                "origin_x": p["origin_x"],
                "origin_y": p["origin_y"],
                "origin_yaw_deg": p.get("origin_yaw_deg", 0.0),
                "coord_frame": p["coord_frame"],
                "map_revision": p.get("map_revision"),
                "occupied_cells": p.get("occupied_cells", []),
                "free_cells": p.get("free_cells", []),
                "counts": p.get("counts", {}),
                "is_simulation": is_sim_profile or env.is_mock,
                "is_mock": env.is_mock,
                "telemetry_source": src_label,
                "slam_mode": "REALTIME",
                "competition_cells_summary": comp_summary,
            }
            if srv:
                if comp_summary is not None:
                    map_out["explored_bounds"] = {
                        "structural_tags": dict(comp_summary.get("structural_tags") or {}),
                        "competition_summary": {
                            k: v for k, v in comp_summary.items() if k != "structural_tags"
                        },
                    }
                if mid:
                    map_out["mission_id"] = mid
                    self._persist_db("save_occupancy_map", mid, map_out, is_final=False)
                srv._latest_map_snapshot = dict(map_out)
                if not is_sim_profile and not env.is_mock:
                    srv._last_hw_map_time = env.receive_timestamp
                if getattr(srv, "health_registry", None):
                    srv.health_registry.update_optional_sensor(
                        "lidar",
                        active=True,
                        is_simulation_profile=is_sim_profile,
                        data_source=src_label,
                    )
            self._enqueue_normal(map_out)
            return {"occupied": len(p.get("occupied_cells", [])), "free": len(p.get("free_cells", []))}

        if mtype == "survivor_observation":
            accepted_ids: List[str] = []
            rejected_count = 0
            for item in p.get("observations", []):
                obs = {
                    **item,
                    "operating_profile": srv.operating_profile if srv else env.operating_profile,
                    "is_simulation": is_sim_profile or env.is_mock,
                    "telemetry_source": src_label,
                }
                if srv and srv.ingest_survivor_observation(obs, source_channel=src_label):
                    accepted_ids.append(obs["id"])
                else:
                    rejected_count += 1
            return {"accepted_ids": accepted_ids, "rejected_count": rejected_count}

        if mtype == "room_corridor_classification":
            tagged = 0
            if srv and getattr(srv, "competition_grid", None):
                for reg in p.get("regions", []):
                    for box in reg.get("grid_boxes", []):
                        ok_tag = srv.competition_grid.set_structural_tag(
                            box,
                            reg["classification"],
                            source=env.source_id,
                            confidence=reg.get("confidence"),
                            timestamp=env.original_timestamp,
                            is_mock=env.is_mock,
                        )
                        if ok_tag:
                            tagged += 1
            reg_msg = {
                "type": "map_regions",
                **p,
                "source_id": env.source_id,
                "telemetry_source": src_label,
                "is_mock": env.is_mock,
                "is_simulation": is_sim_profile or env.is_mock,
                "tagged_cells": tagged,
            }
            self.latest_regions = reg_msg
            if srv and mid:
                tags_snap = {
                    b: reg["classification"]
                    for reg in p.get("regions", [])
                    for b in reg.get("grid_boxes", [])
                }
                self._persist_db(
                    "record_event_dict",
                    mid,
                    "INFO",
                    "TOPOLOGY",
                    f"ROS topology update ({len(p.get('regions', []))} regions, {tagged} grid cells): {json.dumps(tags_snap)[:220]}",
                )
            self._enqueue_normal(reg_msg)
            return {"regions": len(p.get("regions", [])), "tagged_cells": tagged}

        if mtype == "mission_status":
            out = {
                "type": "ros_mission_status",
                **p,
                "source_id": env.source_id,
                "telemetry_source": src_label,
                "is_mock": env.is_mock,
                "is_simulation": is_sim_profile or env.is_mock,
            }
            self.latest_ros_mission_status = out
            # Drive competition timer / state machine ONLY on explicit onboard confirmations
            if srv:
                onboard_state = str(p.get("state") or "").upper().strip()
                if p.get("takeoff_confirmed") is True and getattr(srv, "competition_timer", None):
                    if srv.competition_timer.takeoff_epoch is None:
                        srv.competition_timer.record_takeoff(now=env.original_timestamp)
                if p.get("autonomous_exit_confirmed") is True and getattr(srv, "competition_timer", None):
                    if srv.competition_timer.takeoff_epoch is not None and not srv.competition_timer.autonomous_exit_completed:
                        srv.competition_timer.record_autonomous_exit(now=env.original_timestamp)
                state_alias = {
                    "TAKEOFF": "TAKEOFF",
                    "LOCALIZE": "ENTERING",
                    "ENTERING": "ENTERING",
                    "EXPLORE": "EXPLORING",
                    "EXPLORING": "EXPLORING",
                    "SURVIVOR_DETECTED": "SURVIVOR_DETECTED",
                    "EXITING": "EXITING",
                    "AREA_COMPLETE": "EXITING",
                    "MISSION_COMPLETE": "MISSION_COMPLETE",
                    "ABORTED": "ABORTED",
                }.get(onboard_state)
                can_drive = (
                    (onboard_state == "TAKEOFF" and p.get("takeoff_confirmed") is True)
                    or (onboard_state == "MISSION_COMPLETE" and p.get("autonomous_exit_confirmed") is True)
                    or (onboard_state in ("LOCALIZE", "ENTERING", "EXPLORE", "EXPLORING", "SURVIVOR_DETECTED", "EXITING", "AREA_COMPLETE", "ABORTED") and getattr(srv, "mission_state", None) and srv.mission_state.value != "READY")
                )
                if can_drive and state_alias and hasattr(srv, "_set_mission_state"):
                    from mission.mission_state import MissionState
                    try:
                        target_ms = MissionState(state_alias)
                        coro = srv._set_mission_state(target_ms, f"Onboard ROS event: {onboard_state}")
                        try:
                            asyncio.get_running_loop()
                            # Queue coroutine so async callers run transitions deterministically in order
                            self._pending_coros.append(coro)
                        except RuntimeError:
                            coro.close()
                    except ValueError:
                        pass
            self._enqueue_normal(out)
            return {"onboard_state": p["state"]}

        if mtype == "sensor_health":
            self.latest_sensor_health = p
            if srv and getattr(srv, "health_registry", None):
                sys_res = p.get("system_resources")
                if isinstance(sys_res, dict):
                    srv.health_registry.update_resource_metrics({
                        **sys_res,
                        "data_source": src_label,
                        "is_mock": env.is_mock,
                    })
                statuses = p.get("sensor_statuses") or {}
                for opt_k in ("lidar", "rgb_camera", "stereo_camera", "optical_flow", "downward_rangefinder"):
                    if opt_k in statuses:
                        st_u = str(statuses[opt_k]).upper()
                        srv.health_registry.update_optional_sensor(
                            opt_k,
                            active=(st_u in ("HEALTHY", "CONNECTED", "SIMULATED", "OK")),
                            is_simulation_profile=is_sim_profile,
                            data_source=src_label,
                        )
                if hasattr(srv, "_build_system_health_payload"):
                    sh_dict = srv._build_system_health_payload().to_dict()
                    self._enqueue_normal(sh_dict)
                    if mid:
                        self._persist_db("record_system_health", mid, sh_dict)
            return {"is_mock": env.is_mock}

        if mtype == "comm_status":
            self.latest_comm_status = p
            if srv and getattr(srv, "health_registry", None):
                srv.health_registry.update_pixhawk_and_pm02(
                    {
                        "armed": p.get("armed", False),
                        "flight_mode": p.get("mode", "UNKNOWN"),
                        "is_simulation": is_sim_profile or env.is_mock,
                        "telemetry_source": src_label,
                        "data_source": src_label,
                    },
                    is_simulation_profile=is_sim_profile,
                )
            self._enqueue_normal({
                "type": "fcu_state",
                "timestamp": env.original_timestamp,
                "telemetry_source": src_label,
                "is_mock": env.is_mock,
                **p,
            })
            return {"connected": p["connected"]}

        if mtype in ("camera_metadata", "camera_frame"):
            from collections import deque
            cam_id = p["camera_id"]
            meta = {k: v for k, v in p.items() if k != "frame_base64"}
            meta["telemetry_source"] = src_label
            meta["is_mock"] = env.is_mock
            meta["rf_transmission_allowed"] = False
            meta["metadata_only"] = (mtype == "camera_metadata")
            self.latest_camera_metadata[cam_id] = meta

            if mtype == "camera_metadata":
                # Metadata alone must NEVER refresh live frame epoch or fake active video delivery
                if srv:
                    srv._last_camera_metadata_epoch = env.receive_timestamp
                    cam_snap = srv._build_camera_status_snapshot() if hasattr(srv, "_build_camera_status_snapshot") else meta
                else:
                    cam_snap = meta
                self._enqueue_normal({"type": "camera_status", **cam_snap})
                return {"camera_id": cam_id, "metadata_only": True, "rf_transmission_allowed": False}

            # Real decoded camera_frame path
            ep_win = self._camera_frame_epochs.setdefault(cam_id, deque(maxlen=30))
            ep_win.append(env.receive_timestamp)
            obs_fps = 0.0
            if len(ep_win) >= 2:
                span = max(1e-3, ep_win[-1] - ep_win[0])
                obs_fps = round((len(ep_win) - 1) / span, 2)
            elif p.get("fps") is not None:
                obs_fps = float(p.get("fps", 10.0))

            if srv:
                srv._last_camera_frame_epoch = env.receive_timestamp
                srv._last_camera_displayed_epoch = env.receive_timestamp
                srv._last_camera_fps = obs_fps if obs_fps > 0 else float(p.get("fps", 10.0))
                srv._camera_observed_fps = obs_fps
                srv._last_camera_status = "SIMULATED" if (is_sim_profile or env.is_mock) else "LIVE"
            if srv and getattr(srv, "health_registry", None) and cam_id == "rgb":
                srv.health_registry.update_optional_sensor(
                    "rgb_camera",
                    active=True,
                    is_simulation_profile=is_sim_profile,
                    data_source=src_label,
                )
            self._enqueue_video(cam_id, {
                "type": "camera_frame",
                "camera_id": cam_id,
                "frame_base64": p["frame_base64"],
                "decoded_width": p.get("decoded_width"),
                "decoded_height": p.get("decoded_height"),
                "timestamp": env.original_timestamp,
                "fps": obs_fps or float(p.get("fps", 10.0)),
                "status": "SIMULATED" if (is_sim_profile or env.is_mock) else "LIVE",
                "rf_transmission_allowed": False,
                "telemetry_source": src_label,
                "is_mock": env.is_mock,
            })
            if srv and hasattr(srv, "_build_camera_status_snapshot"):
                self._enqueue_normal({"type": "camera_status", **srv._build_camera_status_snapshot()})
            return {
                "camera_id": cam_id,
                "metadata_only": False,
                "decoded_width": p.get("decoded_width"),
                "decoded_height": p.get("decoded_height"),
                "observed_fps": obs_fps,
                "rf_transmission_allowed": False,
            }

        if mtype == "thermal_observation":
            if "temperature_c" in p or "matrix" in p:
                th_payload = {
                    "temperature_c": p.get("temperature_c", p.get("matrix")),
                    "sensor_model": p.get("sensor_model", "MLX90640"),
                    "timestamp": env.original_timestamp,
                    "is_simulation": is_sim_profile or env.is_mock,
                    "data_source": src_label,
                }
                if srv and getattr(srv, "health_registry", None):
                    srv.health_registry.update_thermal(th_payload, is_simulation_profile=is_sim_profile)
                if srv and not is_sim_profile and not env.is_mock:
                    srv._last_hw_thermal_time = env.receive_timestamp
            # Thermal-only candidates stay strictly unconfirmed
            for c_idx, cand in enumerate(p.get("candidates") or []):
                if isinstance(cand, dict) and srv:
                    cid = str(cand.get("id") or f"THM-{c_idx + 1}").strip().upper()
                    cx = cand.get("local_x", cand.get("x"))
                    cy = cand.get("local_y", cand.get("y"))
                    c_frame = cand.get("coord_frame") or ("map" if (cx is not None and cy is not None) else env.coord_frame)
                    srv.ingest_survivor_observation(
                        {
                            "id": cid,
                            "local_x": cx,
                            "local_y": cy,
                            "confidence": cand.get("confidence", 0.5),
                            "source": "MLX90640_THERMAL",
                            "status": "UNCONFIRMED",
                            "confirmed_human": False,
                            "coord_frame": c_frame,
                            "is_simulation": is_sim_profile or env.is_mock,
                            "obs_timestamp": env.original_timestamp,
                        },
                        source_channel=src_label,
                    )
            return {"confirmed_human": False}

        if mtype == "ai_inference_health":
            self.latest_ai_health = p
            if srv and getattr(srv, "ingest_hailo_status", None):
                srv.ingest_hailo_status({**p, "data_source": src_label, "is_simulation": is_sim_profile or env.is_mock})
                if hasattr(srv, "_build_system_health_payload"):
                    sh_dict = srv._build_system_health_payload().to_dict()
                    self._enqueue_normal(sh_dict)
                    if mid:
                        self._persist_db("record_system_health", mid, sh_dict)
            return {"active_backend": p.get("active_backend", "UNAVAILABLE")}

        if mtype == "failsafe_event":
            fs_msg = {
                "type": "failsafe_status",
                **p,
                "source_id": env.source_id,
                "telemetry_source": src_label,
                "is_mock": env.is_mock,
            }
            self.latest_failsafe = fs_msg
            if srv:
                if p.get("active"):
                    srv._active_failsafes["ROS_FAILSAFE"] = {
                        "code": p.get("state", "TRIGGERED"),
                        "severity": "CRITICAL",
                        "message": f"[{src_label}] {p.get('reason', 'FAILSAFE')} -> {p.get('action', 'RTL')}",
                        "timestamp": env.original_timestamp,
                    }
                else:
                    srv._active_failsafes.pop("ROS_FAILSAFE", None)
                if mid:
                    self._persist_db(
                        "record_failsafe_event",
                        mid,
                        f"ROS_{p.get('state', 'FAILSAFE')}",
                        "CRITICAL" if p.get("active") else "INFO",
                        str(p.get("reason", "NONE")),
                        {"source": src_label, "is_mock": env.is_mock},
                    )
            self._enqueue_high(fs_msg)
            return {"active": p.get("active", False)}

        return {}

    def get_contract_spec(self) -> Dict[str, Any]:
        return get_ros_interface_contract_spec()

    def _hook_server_commands(self):
        """Intercepts client commands sent to server and forwards them to CommandBridge only in authorized HARDWARE mode."""
        original_handler = self.server._handle_client_command
        try:
            sig = inspect.signature(original_handler)
            accepts_ws = "ws" in sig.parameters or any(
                p.kind == inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
            )
        except (TypeError, ValueError):
            accepts_ws = True

        async def intercepted_handle_client_command(cmd_data: Any, *args, ws: Optional[Any] = None, **kwargs):
            is_hw_allowed = bool(
                self.server
                and not getattr(self.server, "allow_simulation_data", True)
                and getattr(self.server, "allow_physical_commands", False)
                and getattr(self.server, "is_connected", False)
            )
            if self.command_bridge and is_hw_allowed:
                try:
                    validate_client_message(cmd_data)
                    self.command_bridge.handle_command(cmd_data)
                except ClientMessageValidationError:
                    pass
                except Exception as e:
                    print(f"[ROS2IntegrationManager] Command bridge error: {e}")
            if accepts_ws:
                return await original_handler(cmd_data, *args, ws=ws, **kwargs)
            return await original_handler(cmd_data, *args, **kwargs)

        self.server._handle_client_command = intercepted_handle_client_command

    def _hook_ros2_ingestion(self):
        """Forwards live ROS 2 hardware packets into GCSServer validated health ingestion."""
        if not self.server or not self.ros2_bridge:
            return
        orig_norm = getattr(self.ros2_bridge, "_dispatch_normal", None)
        orig_high = getattr(self.ros2_bridge, "_dispatch_high", None)

        def _forward(payload) -> bool:
            if not isinstance(payload, dict) or getattr(self.server, "allow_simulation_data", True):
                return False
            mtype = payload.get("type")
            if mtype == "telemetry":
                return bool(self.server.ingest_hardware_telemetry(payload))
            elif mtype == "map_update":
                return bool(self.server.ingest_hardware_map(payload))
            elif mtype in ("survivor_detected", "survivor_update"):
                return bool(self.server.ingest_hardware_survivor(payload))
            elif mtype == "thermal_grid":
                return bool(self.server.ingest_hardware_thermal(payload))
            elif mtype == "ai_inference_health" and hasattr(self.server, "ingest_hailo_status"):
                return bool(self.server.ingest_hailo_status(payload))
            elif mtype == "map_regions" and getattr(self.server, "competition_grid", None):
                for reg in payload.get("regions", []):
                    for box in reg.get("grid_boxes", []):
                        self.server.competition_grid.set_structural_tag(
                            box,
                            str(reg.get("type", "UNKNOWN")),
                            source="ROS2_CORRIDOR_CLASSIFIER",
                            confidence=reg.get("confidence"),
                            timestamp=payload.get("timestamp"),
                            is_mock=False,
                        )
                self.latest_regions = payload
                return True
            return True

        if callable(orig_norm):
            def _wrapped_norm(payload):
                _forward(payload)
                return orig_norm(payload)
            self.ros2_bridge._dispatch_normal = _wrapped_norm

        if callable(orig_high):
            def _wrapped_high(payload):
                accepted = _forward(payload)
                if isinstance(payload, dict) and payload.get("type") in ("survivor_detected", "survivor_update"):
                    if not accepted:
                        return None
                    try:
                        asyncio.get_running_loop()
                        # ingest_hardware_survivor already enqueued validated payload onto server.queue
                        return None
                    except RuntimeError:
                        sid = payload.get("id") or payload.get("survivor_id")
                        eng = getattr(self.server, "survivor_engine", None)
                        surv_obj = (eng.survivors.get(sid) or eng.unconfirmed_observations.get(sid)) if (eng and sid) else None
                        return orig_high(surv_obj.to_dict() if surv_obj is not None else payload)
                return orig_high(payload)
            self.ros2_bridge._dispatch_high = _wrapped_high

    def start(self):
        """Starts ROS 2 bridge nodes in a dedicated daemon background thread."""
        if self._running:
            return
        self._running = True

        if not ROS2_AVAILABLE:
            is_hw = bool(
                self.server
                and getattr(self.server, "is_hardware_mode", False)
            )
            print("[ROS2IntegrationManager] Notice: rclpy not installed in environment.")
            if is_hw:
                print("[ROS2IntegrationManager] HARDWARE profile active — simulation fallback disabled; ROS 2 link DISCONNECTED.")
            else:
                print("[ROS2IntegrationManager] Seamlessly using built-in SIMULATION fallback engine.")
            self.command_bridge = CommandBridgeNode()
            return

        try:
            if not rclpy.ok():
                rclpy.init()

            loop = None
            try:
                loop = asyncio.get_running_loop()
            except RuntimeError:
                pass

            self.ros2_bridge = ROS2BridgeNode(
                message_queue=self.message_queue,
                loop=loop,
                grid_mgr=self.grid_mgr
            )
            self.video_bridge = VideoBridgeNode(
                message_queue=self.message_queue,
                loop=loop
            )
            self.command_bridge = CommandBridgeNode()
            self._hook_ros2_ingestion()

            self._executor = MultiThreadedExecutor(num_threads=4)
            self._executor.add_node(self.ros2_bridge)
            self._executor.add_node(self.video_bridge)
            self._executor.add_node(self.command_bridge)

            self._thread = threading.Thread(target=self._worker, daemon=True, name="ROS2BridgeExecutor")
            self._thread.start()
            self.is_ros2_active = True

            # If connected to live ROS 2, switch GCS mode flag
            if self.server:
                self.server.slam_mode = "REALTIME"

            print("[ROS2IntegrationManager] Live ROS 2 bridges successfully started and spinning!")

        except Exception as e:
            print(f"[ROS2IntegrationManager] Failed to start ROS 2 bridges ({e}). Falling back to simulation.")
            self.is_ros2_active = False

    def _worker(self):
        """Executor worker thread."""
        try:
            if self._executor:
                self._executor.spin()
        except Exception:
            pass

    def stop(self):
        """Gracefully shuts down ROS 2 nodes and executor thread."""
        self._running = False
        if not self.is_ros2_active:
            return

        print("[ROS2IntegrationManager] Shutting down ROS 2 bridges...")
        try:
            if self._executor:
                self._executor.shutdown()
            if self.ros2_bridge:
                self.ros2_bridge.destroy_node()
            if self.video_bridge:
                self.video_bridge.destroy_node()
            if self.command_bridge:
                self.command_bridge.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
            self._thread = None

        self.is_ros2_active = False
        print("[ROS2IntegrationManager] ROS 2 bridges stopped.")
