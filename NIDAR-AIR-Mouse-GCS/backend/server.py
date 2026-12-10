"""
Unified Async Backend & WebSocket Server for NIDAR AirMouse GCS.
Serves the HTML5/JS dashboard statically and orchestrates high-throughput real-time telemetry,
dynamic 2D SLAM mapping, dual video streams, RF radio layer, and autonomous survivor detections.
"""
import asyncio
import base64
from collections import deque
import hmac
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any, Deque, Dict, Optional, Set, Tuple
import aiohttp
from aiohttp import web
import cv2
import numpy as np

from config.config_manager import ConfigManager, GCSConfig
from mapping.grid_manager import GridManager
from mapping.occupancy_grid import OccupancyGrid
from backend.schemas import (
    MessageType,
    TelemetryPayload,
    MapUpdatePayload,
    SurvivorPayload,
    CameraFramePayload,
    MissionStatusPayload,
    RadioStatusPayload,
    SystemHealthPayload,
    EventPayload,
    CommandPayload,
    ErrorPayload,
    ClientMessageValidationError,
    validate_client_message,
)
from backend.message_queue import PriorityMessageQueue
from backend.radio_manager import RadioInterface, SimulatedRadioLink, SerialRadioLink
from backend.sik_rf_link import (
    CompactRFCodec,
    GroundSerialToWebSocketBridge,
    PhysicalSerialTransport,
    SerialTransportConfig,
    SimulatedAirsideRFNode,
    create_virtual_serial_pair,
)
from backend.resource_monitor import ResourceMonitor
from backend.hardware_health import HardwareHealthRegistry
from backend.mission_planner_service import (
    MAX_IMPORT_BYTES,
    build_authoritative_config_view,
    validate_config_draft,
    validate_mission_plan,
)
from backend.calibration_readiness import (
    CalibrationManager,
    CalibrationTransitionError,
    evaluate_esc_compatibility,
    evaluate_preflight_readiness,
)
from backend.replay_service import MissionReplayService, ReplayValidationError
from backend.survivor_engine import SurvivorEngine
from backend.competition_engine import (
    CompetitionGridAggregator,
    CompetitionTimer,
    CompetitionRestrictionGuard,
    PenaltyTracker,
    evaluate_camera_freshness,
    evaluate_airmouse_score,
    freeze_competition_evidence,
    verify_evidence_integrity,
)
from logging_system.log_exporter import (
    LogExporter,
    VALID_CSV_DATASETS,
    VALID_EXPORT_FORMATS,
)
from logging_system.mission_logger import MissionLogger
from communication.sitl_telemetry_provider import (
    HeadlessSITLTelemetryProvider,
    SITLFrameTransform,
    validate_sitl_udp_endpoint,
)
from communication.ros2_contract import get_ros_interface_contract_spec
from communication.ros2_integration_manager import ROS2IntegrationManager
from simulation.arena_geometry import verify_landmark_transform
from simulation.simulated_telemetry import SimulatedTelemetryProvider
from simulation.simulated_map import SimulatedMapProvider
from simulation.simulated_video import DualSimulatedVideoGenerator
from mission.mission_state import MissionState, VALID_TRANSITIONS


class LiveCameraReceiver:
    """
    Non-blocking background frame grabber for IP Webcam / RTSP / USB video streams.
    Eliminates buffer lag and manages auto-reconnects smoothly.
    """

    def __init__(self, source: str, target_width: int = 640, target_height: int = 480, quality: int = 65):
        self.source = source
        self.target_width = target_width
        self.target_height = target_height
        self.encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), quality]

        # Normalize IP webcam URL
        if isinstance(self.source, str) and self.source.startswith("http://") and not self.source.endswith(("/video", "/videofeed", ".mjpg", ".mjpeg")):
            self._normalized_source = self.source.rstrip("/") + "/video"
        else:
            self._normalized_source = self.source

        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._latest_b64: Optional[str] = None
        self._last_frame_time = 0.0
        self._is_live = False
        self._lock = threading.Lock()

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None

    def get_latest_frame_b64(self) -> Optional[str]:
        with self._lock:
            if self._is_live and (time.time() - self._last_frame_time < 3.5):
                return self._latest_b64
            return None

    @property
    def is_live(self) -> bool:
        with self._lock:
            return self._is_live and (time.time() - self._last_frame_time < 3.5)

    def _worker(self):
        src = self._normalized_source
        if isinstance(src, str) and src.isdigit():
            src = int(src)

        print(f"[LiveCameraReceiver] Background capture thread started for: {src}")

        while self._running:
            cap = None
            try:
                cap = cv2.VideoCapture(src)
                try:
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                except Exception:
                    pass

                if not cap.isOpened():
                    with self._lock:
                        self._is_live = False
                    time.sleep(2.0)
                    continue

                print(f"[LiveCameraReceiver] Connected to camera feed: {src}")

                while self._running:
                    ret, frame = cap.read()
                    if not ret or frame is None:
                        with self._lock:
                            self._is_live = False
                        time.sleep(0.05)
                        break

                    # Resize to dashboard resolution
                    if self.target_width and self.target_height:
                        h, w = frame.shape[:2]
                        scale = min(self.target_width / w, self.target_height / h)
                        nw, nh = int(w * scale), int(h * scale)
                        frame_resized = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
                    else:
                        frame_resized = frame

                    _, buffer = cv2.imencode('.jpg', frame_resized, self.encode_params)
                    b64 = base64.b64encode(buffer).decode('utf-8')

                    with self._lock:
                        self._latest_b64 = b64
                        self._last_frame_time = time.time()
                        self._is_live = True

                    time.sleep(0.03)  # ~30 FPS rate limit
            except Exception as e:
                with self._lock:
                    self._is_live = False
                time.sleep(2.0)
            finally:
                if cap is not None:
                    try:
                        cap.release()
                    except Exception:
                        pass


class GCSServer:
    """
    Core GCS Web & WebSocket Server.
    """

    def __init__(
        self,
        host: Optional[str] = None,
        port: Optional[int] = None,
        config_mgr: Optional[ConfigManager] = None,
        db_path: Optional[str] = None,
    ):
        self.config_mgr = config_mgr or ConfigManager()
        self.config_mgr.validate_or_raise()
        self.config: GCSConfig = self.config_mgr.config
        self.host = host if host is not None else self.config.server.host
        self.port = int(port) if port is not None else int(self.config.server.port)
        self.ws_path = self.config.server.ws_path or "/ws"
        self.gcs_root = Path(__file__).resolve().parent.parent

        # Persistent SQLite Mission Storage (decoupled from PySide6)
        cfg_db = Path(db_path) if db_path else Path(self.config.storage.db_path)
        if not cfg_db.is_absolute():
            cfg_db = self.gcs_root / cfg_db
        self.db_path = cfg_db
        cfg_export = Path(self.config.storage.export_dir)
        self.export_dir = cfg_export if cfg_export.is_absolute() else (self.gcs_root / cfg_export)
        cfg_backup = Path(self.config.storage.backup_dir)
        self.backup_dir = cfg_backup if cfg_backup.is_absolute() else (self.gcs_root / cfg_backup)
        self.mission_db = MissionLogger(
            db_path=str(self.db_path),
            telemetry_min_interval_sec=float(self.config.storage.telemetry_log_interval_sec),
            wal_auto_checkpoint_writes=int(getattr(self.config.storage, "sqlite_wal_auto_checkpoint_writes", 250)),
        )
        self.replay_service = MissionReplayService(self.mission_db)
        self.current_mission_id: Optional[str] = None
        self._latest_map_snapshot: Optional[Dict[str, Any]] = None
        self._last_map_persist_time: float = 0.0

        # Operating Profile Isolation (SIMULATION vs HARDWARE) & Telemetry Source Separation
        self.operating_profile: str = self.config.active_profile_name
        self.is_hardware_mode: bool = self.config.is_hardware_mode
        self.allow_simulation_data: bool = (
            (not self.is_hardware_mode)
            and self.config.active_profile.allow_simulation_data
        )
        cfg_src = str(getattr(self.config.simulation, "telemetry_source", "INTERNAL_SIMULATION")).upper().strip()
        if not self.allow_simulation_data:
            self.telemetry_source: str = "PHYSICAL_HARDWARE"
        elif cfg_src in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE"):
            self.telemetry_source = cfg_src
        else:
            self.telemetry_source = "INTERNAL_SIMULATION"

        # 1. Coordinate Grid & Survivor Engine
        comp_cfg = self.config.competition
        self.grid_mgr = GridManager(
            grid_width_meters=self.config.map.grid_width_meters,
            grid_height_meters=self.config.map.grid_height_meters,
            cell_size_meters=self.config.map.cell_size_meters,
            origin_x=self.config.map.grid_origin_x,
            origin_y=self.config.map.grid_origin_y,
            orientation_deg=self.config.map.grid_orientation_deg,
            launch_zone_center=(comp_cfg.launch_zone_x_m, comp_cfg.launch_zone_y_m),
            launch_zone_size_m=comp_cfg.launch_zone_size_m,
        )
        self.survivor_engine = SurvivorEngine(
            self.grid_mgr,
            max_survivors=int(comp_cfg.max_survivor_targets),
        )
        self.competition_grid = CompetitionGridAggregator(self.grid_mgr)
        self.competition_timer = CompetitionTimer(
            setup_limit_s=comp_cfg.setup_duration_seconds,
            flight_limit_s=comp_cfg.max_flight_duration_seconds,
            fast_bonus_s=comp_cfg.fast_completion_seconds,
        )
        self.competition_guard = CompetitionRestrictionGuard(comp_cfg.operation_mode)
        self.penalty_tracker = PenaltyTracker(penalty_cap=comp_cfg.penalty_cap_marks)
        self._competition_evidence: Optional[Dict[str, Any]] = None
        self._manual_intervention_count: int = 0
        self._last_geofence_breach_logged: float = 0.0
        self._was_in_geofence_breach: bool = False
        self._last_camera_frame_epoch: Optional[float] = None
        self._last_camera_metadata_epoch: Optional[float] = None
        self._last_camera_displayed_epoch: Optional[float] = None
        self._camera_observed_fps: float = 0.0
        self._last_camera_fps: float = 0.0
        self._last_camera_status: str = "SIMULATED" if self.allow_simulation_data else "UNCONFIRMED"
        self._auxiliary_ros_mapping: bool = bool(
            self.allow_simulation_data and getattr(self.config.simulation, "auxiliary_ros_mapping", False)
        )

        # 2. Priority Bounded Queue (Eliminates Buffer Errors)
        self.queue = PriorityMessageQueue()
        self.resource_monitor = ResourceMonitor(self.config.resource_monitor)
        self.health_registry = HardwareHealthRegistry(self.config)
        self.calibration_mgr = CalibrationManager(self.config, event_callback=self._on_calibration_event)

        # Live hardware / readiness / failsafe tracking
        self._hw_armed: bool = False
        self._hw_flight_mode: str = "UNKNOWN"
        self._last_hw_telemetry_time: float = 0.0
        self._last_hw_map_time: float = 0.0
        self._last_hw_thermal_time: float = 0.0
        self._last_hw_survivor_time: float = 0.0
        self._latest_telemetry_dict: Optional[Dict[str, Any]] = None
        self._latest_draft_plan: Optional[Dict[str, Any]] = None
        self._active_failsafes: Dict[str, Dict[str, Any]] = {}
        self._last_readiness_signature: Optional[str] = None

        # 3. Radio / RF Link & Simulation Isolation & Headless Read-Only SITL Receiver
        self._init_rf_subsystem()
        self.sitl_provider = HeadlessSITLTelemetryProvider(
            endpoint=str(getattr(self.config.communication, "sitl_endpoint", "udpin:127.0.0.1:14550")),
            grid_manager=self.grid_mgr,
            frame_transform=SITLFrameTransform(
                verified=bool(getattr(self.config.communication, "sitl_frame_transform_verified", True)),
                origin_offset_x_m=float(getattr(self.config.communication, "sitl_origin_offset_x_m", 0.0)),
                origin_offset_y_m=float(getattr(self.config.communication, "sitl_origin_offset_y_m", 0.0)),
                yaw_offset_deg=float(getattr(self.config.communication, "sitl_yaw_offset_deg", 0.0)),
            ),
            heartbeat_timeout_s=float(self.config.safety.telemetry_timeout_seconds),
            stale_timeout_s=float(self.config.safety.telemetry_timeout_seconds),
        )
        # Headless ROS 2 interface manager (no rclpy required on Windows; shared contract validator)
        self.ros2_manager = ROS2IntegrationManager(self.queue, server=self, grid_mgr=self.grid_mgr)

        # 5. Live Camera Stream Receiver (if explicitly enabled)
        self.webcam_provider = None
        vid_src = self.config.video.source
        rgb_cfg = self.config.hardware.optional_sensors.rgb_camera
        if (
            vid_src
            and vid_src.lower() not in ("simulated", "simulation", "webcam", "hardware", "none", "ros2")
            and (not self.is_hardware_mode or rgb_cfg.enabled)
        ):
            self.live_camera = LiveCameraReceiver(
                source=vid_src,
                target_width=self.config.video.width,
                target_height=self.config.video.height,
            )
        else:
            self.live_camera = None

        # Ground truth reference arena & simulated survivors (SIMULATION profile ONLY, never preloaded in COMPETITION map)
        self._reference_arena_data: Optional[Dict[str, Any]] = None
        self._reference_maze_preloaded_in_runtime: bool = False
        self._sim_targets = [
            {"id": "S01", "x": 2.54, "y": 3.21, "conf": 0.94, "source": "THERMAL", "radius": 1.6},
            {"id": "S02", "x": 7.54, "y": 1.39, "conf": 0.93, "source": "RGB", "radius": 1.6},
            {"id": "S03", "x": 11.50, "y": 2.49, "conf": 0.96, "source": "FUSED_AI", "radius": 1.6},
            {"id": "S04", "x": 2.54, "y": 9.50, "conf": 0.91, "source": "THERMAL", "radius": 1.6},
            {"id": "S05", "x": 7.60, "y": 8.30, "conf": 0.95, "source": "RGB", "radius": 1.6},
            {"id": "S06", "x": 13.43, "y": 9.60, "conf": 0.97, "source": "FUSED_AI", "radius": 1.6},
        ]
        ref_path = self.gcs_root / "simulation" / "arenas" / f"{comp_cfg.active_sim_arena_id}.json"
        if self.allow_simulation_data and comp_cfg.allow_reference_maze_in_sim and ref_path.exists():
            try:
                loaded_ref = json.loads(ref_path.read_text(encoding="utf-8"))
                self._reference_arena_data = loaded_ref
                ref_survs = loaded_ref.get("survivors") or []
                if ref_survs:
                    self._sim_targets = [
                        {
                            "id": str(s["id"]),
                            "x": float(s["x"]),
                            "y": float(s["y"]),
                            "conf": float(s.get("conf", 0.94)),
                            "source": str(s.get("source", "THERMAL")),
                            "radius": 1.6,
                        }
                        for s in ref_survs[: int(comp_cfg.max_survivor_targets)]
                    ]
            except Exception as e:
                print(f"[GCSServer] Warning: Failed loading reference arena fixture: {e}")
        self._detected_targets = set()

        # Mission State & Security Controls
        self.mission_state = MissionState.READY if self.allow_simulation_data else MissionState.IDLE
        self.mission_start_time: Optional[float] = None
        self.elapsed_time_str = "00:00"
        self.is_paused = False
        self._explicit_disarm: bool = False
        self.is_connected = self.allow_simulation_data
        self.slam_mode = "SIMULATION" if self.allow_simulation_data else "REALTIME"
        self.stored_waypoints: list = []

        self.allow_physical_commands: bool = bool(getattr(self.config.server, "allow_physical_commands", False))
        self.auth_token: str = os.environ.get("NIDAR_GCS_TOKEN") or str(getattr(self.config.server, "auth_token", "") or "")
        self.trusted_origins: Set[str] = {
            str(o).strip().rstrip("/")
            for o in getattr(self.config.server, "trusted_origins", [])
            if str(o).strip()
        }
        self.allow_empty_origin: bool = bool(getattr(self.config.server, "allow_empty_origin", True))
        self.max_ws_message_bytes: int = int(getattr(self.config.server, "max_ws_message_bytes", 65536))
        self.ws_rate_limit_per_sec: int = int(getattr(self.config.server, "ws_rate_limit_per_sec", 30))
        self.security_events: Deque[Dict[str, Any]] = deque(maxlen=200)
        self._ws_client_rates: Dict[web.WebSocketResponse, Deque[float]] = {}
        self._http_ros_rates: Dict[str, Deque[float]] = {}

        # aiohttp App & Tasks
        self.app = web.Application(middlewares=[self._http_error_middleware])
        self.runner: Optional[web.AppRunner] = None
        self._tasks: list[asyncio.Task] = []
        self.frontend_dir = Path(__file__).resolve().parent.parent / "frontend"

        self._setup_routes()

    @web.middleware
    async def _http_error_middleware(self, request: web.Request, handler):
        """Applies baseline local security headers and structured JSON errors without exposing tracebacks."""
        try:
            resp = await handler(request)
            if isinstance(resp, web.StreamResponse) and not isinstance(resp, web.WebSocketResponse):
                resp.headers.setdefault("X-Content-Type-Options", "nosniff")
                resp.headers.setdefault("X-Frame-Options", "SAMEORIGIN")
                resp.headers.setdefault("Referrer-Policy", "no-referrer")
                if request.path.startswith("/api/"):
                    resp.headers.setdefault("Cache-Control", "no-store")
            return resp
        except web.HTTPException as http_exc:
            if request.path.startswith("/api/") or request.path == self.ws_path:
                return web.json_response(
                    ErrorPayload(code=f"HTTP_{http_exc.status}", message=http_exc.reason or "Request error").to_dict(),
                    status=http_exc.status,
                )
            raise
        except Exception as exc:
            self._record_security_event("HTTP_INTERNAL_ERROR", f"Unhandled HTTP error on {request.path}: {type(exc).__name__}")
            return web.json_response(
                ErrorPayload(code="INTERNAL_ERROR", message="Internal server error").to_dict(),
                status=500,
            )

    def _record_security_event(self, code: str, message: str, remote: str = "") -> None:
        evt = {
            "timestamp": time.time(),
            "code": code,
            "message": message,
            "remote": remote,
        }
        self.security_events.append(evt)
        print(f"[GCSSecurity] {code}: {message}" + (f" (remote={remote})" if remote else ""))

    def _is_origin_allowed(self, request: web.Request) -> bool:
        origin = request.headers.get("Origin", "").strip().rstrip("/")
        if not origin:
            return self.allow_empty_origin
        same_origin_http = f"http://{request.host}"
        same_origin_https = f"https://{request.host}"
        if origin in (same_origin_http, same_origin_https):
            return True
        if origin in self.trusted_origins:
            return True
        if origin in (f"http://127.0.0.1:{self.port}", f"http://localhost:{self.port}"):
            return True
        return False

    def _is_request_authorized(self, request: web.Request) -> bool:
        if not self.auth_token:
            return True
        auth_header = request.headers.get("Authorization", "")
        candidate = ""
        if auth_header.lower().startswith("bearer "):
            candidate = auth_header[7:].strip()
        elif request.headers.get("X-GCS-Token"):
            candidate = request.headers.get("X-GCS-Token", "").strip()
        elif request.query.get("token"):
            candidate = request.query.get("token", "").strip()
        if not candidate:
            return False
        return hmac.compare_digest(candidate, self.auth_token)

    async def _send_ws_error(self, ws: Optional[web.WebSocketResponse], code: str, message: str, action: str = "") -> None:
        payload = ErrorPayload(code=code, message=message, action=action).to_dict()
        if ws is not None and not ws.closed:
            try:
                await ws.send_json(payload)
            except Exception:
                pass
        else:
            await self.queue.put_high(payload)

    def _setup_routes(self):
        # Explicit views routing for direct browser access & refresh
        for view_route in ('/', '/index.html', '/data', '/plan', '/calibrate', '/setup', '/config', '/simulation', '/help'):
            self.app.router.add_get(view_route, self._index_handler)
        self.app.router.add_get(self.ws_path, self._websocket_handler)
        self.app.router.add_get('/api/hardware_status', self._hardware_status_handler)
        self.app.router.add_get('/api/hardware_health', self._hardware_health_handler)
        self.app.router.add_get('/api/plan/state', self._plan_state_handler)
        self.app.router.add_post('/api/plan/validate', self._plan_validate_handler)
        self.app.router.add_get('/api/config', self._config_get_handler)
        self.app.router.add_post('/api/config/validate', self._config_validate_handler)
        self.app.router.add_get('/api/calibration/status', self._calibration_status_handler)
        self.app.router.add_post('/api/calibration/action', self._calibration_action_handler)
        self.app.router.add_get('/api/preflight/status', self._preflight_status_handler)
        self.app.router.add_get('/api/failsafe/status', self._failsafe_status_handler)
        self.app.router.add_get('/api/competition/status', self._competition_status_handler)
        self.app.router.add_post('/api/competition/mode', self._competition_mode_handler)
        self.app.router.add_post('/api/competition/penalty', self._competition_penalty_handler)
        self.app.router.add_get('/api/competition/evidence', self._competition_evidence_handler)
        self.app.router.add_get('/api/telemetry/source', self._telemetry_source_get_handler)
        self.app.router.add_post('/api/telemetry/source', self._telemetry_source_post_handler)
        self.app.router.add_get('/api/ros/contract', self._ros_contract_get_handler)
        self.app.router.add_get('/api/ros/status', self._ros_status_get_handler)
        self.app.router.add_post('/api/ros/ingest', self._ros_ingest_post_handler)
        self.app.router.add_get('/api/mission_report', self._mission_report_handler)
        self.app.router.add_get('/api/missions', self._missions_list_handler)
        self.app.router.add_get('/api/missions/{mission_id}', self._mission_detail_handler)
        self.app.router.add_get('/api/missions/{mission_id}/survivors', self._mission_survivors_handler)
        self.app.router.add_get('/api/missions/{mission_id}/events', self._mission_events_handler)
        self.app.router.add_get('/api/missions/{mission_id}/telemetry', self._mission_telemetry_handler)
        self.app.router.add_get('/api/missions/{mission_id}/map', self._mission_map_handler)
        self.app.router.add_get('/api/missions/{mission_id}/summary', self._mission_summary_handler)
        self.app.router.add_get('/api/missions/{mission_id}/export', self._mission_export_handler)
        self.app.router.add_get('/api/missions/{mission_id}/replay/metadata', self._mission_replay_metadata_handler)
        self.app.router.add_get('/api/missions/{mission_id}/replay/timeline', self._mission_replay_timeline_handler)
        self.app.router.add_get('/api/missions/{mission_id}/replay/events', self._mission_replay_events_handler)
        self.app.router.add_get('/api/missions/{mission_id}/replay/snapshot', self._mission_replay_snapshot_handler)
        self.app.router.add_static('/', path=str(self.frontend_dir), name='static')

    def _require_auth_or_401(self, request: web.Request, endpoint: str) -> Optional[web.Response]:
        if not self._is_request_authorized(request):
            self._record_security_event("UNAUTHORIZED_ACCESS", f"Unauthorized {endpoint} access", str(request.remote))
            return web.json_response(
                ErrorPayload(code="UNAUTHORIZED", message="Authentication token required").to_dict(),
                status=401,
            )
        return None

    @staticmethod
    def _parse_pagination(request: web.Request, *, default_limit: int = 25, max_limit: int = 200):
        try:
            limit = int(request.query.get("limit", default_limit))
            offset = int(request.query.get("offset", 0))
        except (TypeError, ValueError):
            raise ValueError("Pagination parameters 'limit' and 'offset' must be integers.")
        if limit < 1 or offset < 0:
            raise ValueError("Pagination parameters must satisfy limit >= 1 and offset >= 0.")
        return min(limit, max_limit), offset

    async def _index_handler(self, request):
        return web.FileResponse(self.frontend_dir / "index.html")

    def get_grid_config_dict(self) -> Dict[str, Any]:
        cols, rows, cell_sz = self.grid_mgr.get_grid_dimensions()
        comp = self.config.competition
        return {
            "grid_width_meters": self.grid_mgr.grid_width_meters,
            "grid_height_meters": self.grid_mgr.grid_height_meters,
            "cell_size_meters": cell_sz,
            "origin_x": self.grid_mgr.origin_x,
            "origin_y": self.grid_mgr.origin_y,
            "orientation_deg": self.grid_mgr.orientation_deg,
            "num_cols": cols,
            "num_rows": rows,
            "total_cells": cols * rows,
            "max_draft_waypoints": int(self.config.map.max_draft_waypoints),
            "grid_naming_proposal": self.config.map.grid_naming_proposal,
            "grid_naming": self.config.map.grid_naming_proposal,
            "rulebook_version": comp.rulebook_version,
            "map_source": "EXPLORED",
            "launch_zone_size_m": comp.launch_zone_size_m,
            "launch_zone_bounds": {
                "min_x": self.grid_mgr.launch_zone_bounds[0],
                "min_y": self.grid_mgr.launch_zone_bounds[1],
                "max_x": self.grid_mgr.launch_zone_bounds[2],
                "max_y": self.grid_mgr.launch_zone_bounds[3],
                "center_x": self.grid_mgr.launch_zone_center[0],
                "center_y": self.grid_mgr.launch_zone_center[1],
            },
            "entry_exit_cell": comp.entry_exit_cell,
            "entry_exit_point": {"x": comp.entry_exit_x_m, "y": comp.entry_exit_y_m},
            "standard_room_size_m": comp.standard_room_size_m,
            "min_corridor_width_m": comp.min_corridor_width_m,
            "min_vertical_clearance_m": comp.min_vertical_clearance_m,
            "max_survivor_targets": int(comp.max_survivor_targets),
            "frame_id": "map",
        }

    def generate_mission_report(self) -> dict:
        """Generates a structured post-mission report (simulation or hardware)."""
        survivors = [s.to_dict() for s in self.survivor_engine.get_all_survivors()]
        unconfirmed = [s.to_dict() for s in self.survivor_engine.get_unconfirmed_observations()]
        battery_pct = (
            round(float(self.sim_telemetry._battery_pct), 1)
            if (self.allow_simulation_data and self.sim_telemetry is not None)
            else None
        )
        return {
            "generated_at": time.time(),
            "mission_id": self.current_mission_id,
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "physical_flight_outputs_blocked": bool(self.allow_simulation_data),
            "mission_state": self.mission_state.value,
            "elapsed_time": self.elapsed_time_str,
            "progress_pct": round(self._calculate_progress() * 100.0, 1),
            "survivors_found": self.survivor_engine.confirmed_survivor_count,
            "total_registered": self.survivor_engine.survivor_count,
            "unconfirmed_count": len(unconfirmed),
            "survivors": survivors,
            "unconfirmed_observations": unconfirmed,
            "grid_config": self.get_grid_config_dict(),
            "battery_pct": battery_pct,
            "slam_mode": self.slam_mode,
        }

    async def _mission_report_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/mission_report")
        if denied is not None:
            return denied
        req_mid = request.query.get("mission_id")
        if req_mid:
            try:
                mid = LogExporter.validate_mission_id(req_mid)
            except ValueError as exc:
                return web.json_response(
                    ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(),
                    status=400,
                )
            bundle = await self.mission_db.async_call(LogExporter.build_mission_json_bundle, self.mission_db, mid)
            if bundle is None:
                return web.json_response(
                    ErrorPayload(code="NOT_FOUND", message=f"Mission '{mid}' not found.").to_dict(),
                    status=404,
                )
            return web.json_response(bundle)
        return web.json_response(self.generate_mission_report())

    async def _missions_list_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/missions")
        if denied is not None:
            return denied
        try:
            limit, offset = self._parse_pagination(request, default_limit=25, max_limit=200)
        except ValueError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        profile = request.query.get("profile")
        if profile and profile.upper().strip() not in ("SIMULATION", "HARDWARE", "ALL"):
            return web.json_response(
                ErrorPayload(code="INVALID_PARAMS", message="Filter 'profile' must be SIMULATION, HARDWARE, or ALL.").to_dict(),
                status=400,
            )
        status = request.query.get("status")
        search = request.query.get("search")
        res = await self.mission_db.async_call(
            self.mission_db.list_missions,
            limit=limit,
            offset=offset,
            profile=None if (not profile or profile.upper().strip() == "ALL") else profile,
            status=status,
            search=search,
        )
        return web.json_response(res)

    async def _resolve_mission_or_error(self, request: web.Request, endpoint: str):
        denied = self._require_auth_or_401(request, endpoint)
        if denied is not None:
            return None, denied
        raw_mid = request.match_info.get("mission_id", "")
        try:
            mid = LogExporter.validate_mission_id(raw_mid)
        except ValueError as exc:
            return None, web.json_response(
                ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(),
                status=400,
            )
        mission = await self.mission_db.async_call(self.mission_db.get_mission, mid)
        if mission is None:
            return None, web.json_response(
                ErrorPayload(code="NOT_FOUND", message=f"Mission '{mid}' not found.").to_dict(),
                status=404,
            )
        return mission, None

    async def _mission_detail_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}")
        if err is not None:
            return err
        mid = mission["mission_id"]
        summary = await self.mission_db.async_call(self.mission_db.get_mission_summary, mid)
        survivors = await self.mission_db.async_call(self.mission_db.get_mission_survivors, mid, limit=200, offset=0)
        events = await self.mission_db.async_call(self.mission_db.get_mission_events, mid, limit=200, offset=0)
        failsafes = await self.mission_db.async_call(self.mission_db.get_mission_failsafes, mid)
        comm_stats = await self.mission_db.async_call(self.mission_db.get_mission_comm_stats, mid, limit=10)
        saved_map = await self.mission_db.async_call(self.mission_db.get_mission_map, mid)
        return web.json_response({
            "mission": mission,
            "summary": summary,
            "survivors": survivors["survivors"],
            "unconfirmed_observations": survivors.get("unconfirmed_observations", []),
            "confirmed_count": survivors.get("confirmed_count", 0),
            "unconfirmed_count": survivors.get("unconfirmed_count", 0),
            "events": events["events"],
            "failsafes": failsafes,
            "comm_stats": comm_stats,
            "occupancy_map_available": saved_map is not None,
        })

    async def _mission_survivors_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/survivors")
        if err is not None:
            return err
        try:
            limit, offset = self._parse_pagination(request, default_limit=200, max_limit=500)
        except ValueError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        data = await self.mission_db.async_call(
            self.mission_db.get_mission_survivors, mission["mission_id"], limit=limit, offset=offset
        )
        return web.json_response({"mission_id": mission["mission_id"], "operating_profile": mission["operating_profile"], **data})

    async def _mission_events_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/events")
        if err is not None:
            return err
        try:
            limit, offset = self._parse_pagination(request, default_limit=200, max_limit=1000)
        except ValueError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        level = request.query.get("level")
        data = await self.mission_db.async_call(
            self.mission_db.get_mission_events, mission["mission_id"], limit=limit, offset=offset, level=level
        )
        return web.json_response({"mission_id": mission["mission_id"], "operating_profile": mission["operating_profile"], **data})

    async def _mission_telemetry_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/telemetry")
        if err is not None:
            return err
        try:
            limit, offset = self._parse_pagination(request, default_limit=500, max_limit=5000)
        except ValueError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        data = await self.mission_db.async_call(
            self.mission_db.get_mission_telemetry, mission["mission_id"], limit=limit, offset=offset
        )
        return web.json_response({"mission_id": mission["mission_id"], "operating_profile": mission["operating_profile"], **data})

    async def _mission_map_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/map")
        if err is not None:
            return err
        payload = await self.mission_db.async_call(
            LogExporter.build_occupancy_map_json, self.mission_db, mission["mission_id"]
        )
        return web.json_response(payload)

    async def _mission_summary_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/summary")
        if err is not None:
            return err
        mid = mission["mission_id"]
        summary = await self.mission_db.async_call(self.mission_db.get_mission_summary, mid)
        comm_stats = await self.mission_db.async_call(self.mission_db.get_mission_comm_stats, mid, limit=20)
        health_records = await self.mission_db.async_call(self.mission_db.get_mission_health_records, mid, limit=20)
        failsafes = await self.mission_db.async_call(self.mission_db.get_mission_failsafes, mid)
        return web.json_response({
            "mission": mission,
            "summary": summary,
            "comm_stats": comm_stats,
            "system_health_records": health_records,
            "failsafes": failsafes,
        })

    async def _mission_export_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/export")
        if err is not None:
            return err
        mid = mission["mission_id"]
        fmt = request.query.get("format", "json").lower().strip()
        dataset = request.query.get("dataset", "all").lower().strip()
        if fmt not in VALID_EXPORT_FORMATS:
            return web.json_response(
                ErrorPayload(code="INVALID_EXPORT_FORMAT", message=f"Unsupported export format '{fmt}'.").to_dict(),
                status=400,
            )
        if fmt == "csv" and dataset not in VALID_CSV_DATASETS:
            return web.json_response(
                ErrorPayload(code="INVALID_EXPORT_DATASET", message=f"Unsupported CSV dataset '{dataset}'.").to_dict(),
                status=400,
            )

        if fmt == "json":
            bundle = await self.mission_db.async_call(LogExporter.build_mission_json_bundle, self.mission_db, mid)
            return web.Response(
                text=json.dumps(bundle, indent=2),
                content_type="application/json",
                headers={"Content-Disposition": f'attachment; filename="{mid}.json"'},
            )
        if fmt == "map":
            map_payload = await self.mission_db.async_call(LogExporter.build_occupancy_map_json, self.mission_db, mid)
            return web.Response(
                text=json.dumps(map_payload, indent=2),
                content_type="application/json",
                headers={"Content-Disposition": f'attachment; filename="{mid}_map.json"'},
            )
        if fmt in ("summary", "html", "printable"):
            doc = await self.mission_db.async_call(LogExporter.build_printable_summary_html, self.mission_db, mid)
            return web.Response(
                text=doc,
                content_type="text/html",
                charset="utf-8",
            )

        csv_text = await self.mission_db.async_call(LogExporter.build_mission_csv, self.mission_db, mid, dataset)
        return web.Response(
            text=csv_text,
            content_type="text/csv",
            charset="utf-8",
            headers={"Content-Disposition": f'attachment; filename="{mid}_{dataset}.csv"'},
        )

    @staticmethod
    def _parse_optional_float_query(request: web.Request, key: str) -> Optional[float]:
        raw = request.query.get(key)
        if raw is None or raw == "":
            return None
        try:
            val = float(raw)
        except (TypeError, ValueError):
            raise ReplayValidationError(f"Query parameter '{key}' must be a valid finite number.")
        if not math.isfinite(val):
            raise ReplayValidationError(f"Query parameter '{key}' must be finite.")
        return val

    async def _mission_replay_metadata_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/replay/metadata")
        if err is not None:
            return err
        data = await self.mission_db.async_call(self.replay_service.get_replay_metadata, mission["mission_id"])
        return web.json_response(data)

    async def _mission_replay_events_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/replay/events")
        if err is not None:
            return err
        try:
            limit, offset = self._parse_pagination(request, default_limit=500, max_limit=2000)
            start_sec = self._parse_optional_float_query(request, "start_sec")
            end_sec = self._parse_optional_float_query(request, "end_sec")
            data = await self.mission_db.async_call(
                self.replay_service.get_replay_events,
                mission["mission_id"],
                start_sec=start_sec,
                end_sec=end_sec,
                limit=limit,
                offset=offset,
            )
        except (ValueError, ReplayValidationError) as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        return web.json_response(data)

    async def _mission_replay_timeline_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/replay/timeline")
        if err is not None:
            return err
        try:
            limit, offset = self._parse_pagination(request, default_limit=1000, max_limit=5000)
            start_sec = self._parse_optional_float_query(request, "start_sec")
            end_sec = self._parse_optional_float_query(request, "end_sec")
            data = await self.mission_db.async_call(
                self.replay_service.get_replay_timeline,
                mission["mission_id"],
                start_sec=start_sec,
                end_sec=end_sec,
                limit=limit,
                offset=offset,
            )
        except (ValueError, ReplayValidationError) as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        return web.json_response(data)

    async def _mission_replay_snapshot_handler(self, request):
        mission, err = await self._resolve_mission_or_error(request, "/api/missions/{mission_id}/replay/snapshot")
        if err is not None:
            return err
        try:
            t_val = self._parse_optional_float_query(request, "t")
            target_sec = 0.0 if t_val is None else t_val
            interp_raw = str(request.query.get("interpolate", "false")).lower().strip()
            if interp_raw not in ("true", "false", "1", "0", "yes", "no"):
                raise ReplayValidationError("Parameter 'interpolate' must be boolean.")
            interpolate = interp_raw in ("true", "1", "yes")
            data = await self.mission_db.async_call(
                self.replay_service.get_replay_snapshot,
                mission["mission_id"],
                target_sec=target_sec,
                interpolate=interpolate,
            )
        except ReplayValidationError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        return web.json_response(data)

    async def _hardware_status_handler(self, request):
        if not self._is_request_authorized(request):
            self._record_security_event("UNAUTHORIZED_ACCESS", "Unauthorized /api/hardware_status access", str(request.remote))
            return web.json_response(
                ErrorPayload(code="UNAUTHORIZED", message="Authentication token required").to_dict(),
                status=401,
            )
        res_payload = self.resource_monitor.sample() if self.config.resource_monitor.enabled else {}
        if res_payload:
            self.health_registry.update_resource_metrics(res_payload)
        rf_payload = self._build_radio_status_snapshot().to_dict()
        self.health_registry.update_rf_status(rf_payload, is_simulation_profile=self.allow_simulation_data)
        health_dict = self._build_system_health_payload().to_dict()
        return web.json_response({
            "profile": self.operating_profile,
            "allow_simulation_data": self.allow_simulation_data,
            "system_health": health_dict,
            "radio_status": rf_payload,
            "resource_status": res_payload,
            "subsystems": health_dict.get("subsystems", {}),
            "hailo_status": health_dict.get("hailo_status", {}),
            "thermal_status_detail": health_dict.get("thermal_status_detail", {}),
            "pixhawk_status": health_dict.get("pixhawk_status", {}),
        })

    async def _hardware_health_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/hardware_health")
        if denied is not None:
            return denied
        return await self._hardware_status_handler(request)

    async def _plan_state_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/plan/state")
        if denied is not None:
            return denied
        snap = self._latest_map_snapshot if isinstance(self._latest_map_snapshot, dict) else None
        if snap is not None and (not self.allow_simulation_data) and bool(snap.get("is_simulation", False)):
            snap = None
        return web.json_response({
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "grid_config": self.get_grid_config_dict(),
            "max_waypoints": int(self.config.map.max_draft_waypoints),
            "occupancy_map": snap,
            "stored_waypoints": list(self.stored_waypoints),
            "physical_uploads_enabled": False,
        })

    async def _plan_validate_handler(self, request):
        if not self._is_origin_allowed(request):
            self._record_security_event("ORIGIN_REJECTED", "Blocked POST /api/plan/validate origin", str(request.remote))
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/plan/validate")
        if denied is not None:
            return denied

        raw_bytes = await request.read()
        if len(raw_bytes) > MAX_IMPORT_BYTES:
            return web.json_response(
                ErrorPayload(code="PAYLOAD_TOO_LARGE", message=f"Mission plan exceeds {MAX_IMPORT_BYTES} bytes.").to_dict(),
                status=413,
            )
        try:
            body = json.loads(raw_bytes.decode("utf-8"))
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed mission plan JSON.").to_dict(), status=400)

        occ_snap = body.get("occupancy_map") if isinstance(body, dict) and isinstance(body.get("occupancy_map"), dict) else None
        if occ_snap is None and isinstance(self._latest_map_snapshot, dict):
            if self.allow_simulation_data or not bool(self._latest_map_snapshot.get("is_simulation", False)):
                occ_snap = self._latest_map_snapshot

        result = validate_mission_plan(
            body,
            grid_mgr=self.grid_mgr,
            occupancy_snapshot=occ_snap,
            payload_bytes=len(raw_bytes),
            max_waypoints=int(self.config.map.max_draft_waypoints),
        )
        if isinstance(body, dict) and isinstance(body.get("waypoints"), list):
            self._latest_draft_plan = body
        return web.json_response(result)

    async def _config_get_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/config")
        if denied is not None:
            return denied
        hw_conn = bool(self.is_hardware_mode and self.is_connected)
        return web.json_response(build_authoritative_config_view(self.config, is_hardware_connected=hw_conn))

    async def _config_validate_handler(self, request):
        if not self._is_origin_allowed(request):
            self._record_security_event("ORIGIN_REJECTED", "Blocked POST /api/config/validate origin", str(request.remote))
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/config/validate")
        if denied is not None:
            return denied

        try:
            body = await request.json()
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON configuration draft.").to_dict(), status=400)

        if not isinstance(body, dict):
            return web.json_response(ErrorPayload(code="INVALID_SCHEMA", message="Payload must be a JSON object.").to_dict(), status=400)

        draft = body.get("updates", body)
        apply_local = bool(body.get("apply_local", False))
        save_to_file = bool(body.get("save_to_file", False))
        ok, errs, warns, candidate = validate_config_draft(self.config_mgr, draft)
        if not ok or candidate is None:
            return web.json_response({
                "valid": False,
                "errors": errs,
                "warnings": warns,
                "applied": False,
                "saved": False,
            }, status=400)

        saved = False
        applied = False
        if apply_local:
            is_active_msn = self.mission_state in (
                MissionState.TAKEOFF,
                MissionState.ENTERING,
                MissionState.EXPLORING,
                MissionState.SURVIVOR_DETECTED,
                MissionState.EXITING,
            )
            if not self.competition_guard.allows_config_mutation_during_mission(is_active_msn):
                return web.json_response({
                    "valid": False,
                    "errors": ["COMPETITION LOCK: Configuration changes are blocked after mission start."],
                    "warnings": warns,
                    "applied": False,
                    "saved": False,
                }, status=403)
            self.config_mgr.config = candidate
            self.config = candidate
            self.competition_guard.operation_mode = str(candidate.competition.operation_mode or "TRAINING_EVAL").upper().strip()
            self.grid_mgr = GridManager(
                grid_width_meters=candidate.map.grid_width_meters,
                grid_height_meters=candidate.map.grid_height_meters,
                cell_size_meters=candidate.map.cell_size_meters,
                origin_x=candidate.map.grid_origin_x,
                origin_y=candidate.map.grid_origin_y,
                orientation_deg=candidate.map.grid_orientation_deg,
                launch_zone_center=(candidate.competition.launch_zone_x_m, candidate.competition.launch_zone_y_m),
                launch_zone_size_m=candidate.competition.launch_zone_size_m,
            )
            self.survivor_engine.grid_manager = self.grid_mgr
            self.competition_grid = CompetitionGridAggregator(self.grid_mgr)
            self.sitl_provider.configure(
                endpoint=str(getattr(candidate.communication, "sitl_endpoint", self.sitl_provider.endpoint)),
                grid_manager=self.grid_mgr,
                frame_transform=SITLFrameTransform(
                    verified=bool(getattr(candidate.communication, "sitl_frame_transform_verified", True)),
                    origin_offset_x_m=float(getattr(candidate.communication, "sitl_origin_offset_x_m", 0.0)),
                    origin_offset_y_m=float(getattr(candidate.communication, "sitl_origin_offset_y_m", 0.0)),
                    yaw_offset_deg=float(getattr(candidate.communication, "sitl_yaw_offset_deg", 0.0)),
                ),
            )
            applied = True
            if save_to_file:
                self.config_mgr.save_config(candidate)
                saved = True
            await self.queue.put_high({"type": "grid_config", **self.get_grid_config_dict()})

        return web.json_response({
            "valid": True,
            "errors": [],
            "warnings": warns,
            "applied": applied,
            "saved": saved,
            "config": build_authoritative_config_view(candidate, is_hardware_connected=bool(self.is_hardware_mode and self.is_connected)),
        })

    def _on_calibration_event(self, event_name: str, calib_type: str, session_dict: Dict[str, Any]) -> None:
        """Broadcasts calibration session transitions and logs events under active mission ID."""
        msg_text = f"[{session_dict.get('operating_profile', 'SIMULATION')}] {calib_type} calibration -> {session_dict.get('status')}: {session_dict.get('step_instruction') or session_dict.get('error_reason') or ''}".strip()
        lvl = "ERROR" if session_dict.get("status") in ("FAILED", "TIMEOUT", "BLOCKED") else ("SUCCESS" if session_dict.get("status") == "COMPLETED" else "INFO")
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(self.queue.put_high({
                "type": "calibration_status",
                "calibration_type": calib_type,
                "session": session_dict,
                "snapshot": self.calibration_mgr.get_snapshot(),
            }))
            if self.current_mission_id:
                loop.create_task(self.mission_db.async_call(
                    self.mission_db.record_event_dict,
                    self.current_mission_id,
                    lvl,
                    "CALIBRATION",
                    f"{event_name}: {msg_text}",
                ))
        except RuntimeError:
            if self.current_mission_id:
                self.mission_db.record_event_dict(
                    self.current_mission_id,
                    lvl,
                    "CALIBRATION",
                    f"{event_name}: {msg_text}",
                )

    def _build_camera_status_snapshot(self) -> Dict[str, Any]:
        rgb_cfg = self.config.hardware.optional_sensors.rgb_camera
        return evaluate_camera_freshness(
            operating_profile=self.operating_profile,
            video_source=str(self.config.video.source or "simulation"),
            last_frame_epoch=self._last_camera_frame_epoch,
            last_metadata_epoch=self._last_camera_metadata_epoch,
            last_displayed_frame_epoch=self._last_camera_displayed_epoch,
            fps=self._last_camera_fps,
            observed_fps=self._camera_observed_fps,
            rgb_optional_enabled=bool(rgb_cfg.enabled),
            timeout_s=float(self.config.safety.video_timeout_seconds),
        )

    def _build_competition_snapshot(self, *, include_cells: bool = False, include_reference: bool = False) -> Dict[str, Any]:
        timer_snap = self.competition_timer.snapshot()
        grid_sum = self.competition_grid.export_grid_summary(include_cells=include_cells)
        cam_snap = self._build_camera_status_snapshot()
        pen_sum = self.penalty_tracker.summary()
        allow_ref = bool(
            self.allow_simulation_data
            and self.competition_guard.allows_reference_maze_overlay()
            and self._reference_arena_data is not None
        )
        grid_eval = (
            self.competition_grid.evaluate_against_reference(self._reference_arena_data)
            if (allow_ref and grid_sum.get("mapped_cells_count", 0) > 0)
            else None
        )
        safe_done: Optional[bool] = None
        if self.mission_state == MissionState.MISSION_COMPLETE and not pen_sum.get("events"):
            safe_done = True
        elif self.mission_state in (MissionState.ABORTED, MissionState.FAILSAFE) or any(
            e.get("penalty_type") == "CRASH" for e in pen_sum.get("events", [])
        ):
            safe_done = False

        score = evaluate_airmouse_score(
            verified_survivor_count=self.survivor_engine.confirmed_survivor_count,
            max_survivors=int(self.config.competition.max_survivor_targets),
            grid_eval=grid_eval,
            has_live_map_display=bool(self._latest_map_snapshot is not None or grid_sum.get("mapped_cells_count", 0) > 0),
            has_drone_pose=bool(self._latest_telemetry_dict is not None),
            autonomous_exit_completed=bool(timer_snap.get("autonomous_exit_completed")),
            manual_intervention_count=self._manual_intervention_count,
            flight_elapsed_s=float(timer_snap.get("flight_elapsed_s") or 0.0),
            fast_completion_limit_s=float(self.config.competition.fast_completion_seconds),
            safe_completion=safe_done,
            penalty_summary=pen_sum,
            operation_mode=self.competition_guard.operation_mode,
            is_simulation=bool(self.allow_simulation_data),
        )
        mission_active = self.mission_state in (
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        )
        ev_valid: Optional[bool] = None
        if self._competition_evidence is not None:
            ev_valid, _ = verify_evidence_integrity(self._competition_evidence)
        out: Dict[str, Any] = {
            "rulebook_version": self.config.competition.rulebook_version,
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "operation_mode": self.competition_guard.operation_mode,
            "mission_active": mission_active,
            "controls_locked": bool(self.competition_guard.operation_mode == "COMPETITION" and mission_active),
            "grid_config": self.get_grid_config_dict(),
            "timer": timer_snap,
            "competition_grid": grid_sum,
            "camera_status": cam_snap,
            "penalties": pen_sum,
            "score": score,
            "survivors_verified_count": self.survivor_engine.confirmed_survivor_count,
            "survivors_max_targets": int(self.config.competition.max_survivor_targets),
            "reference_maze_available": allow_ref,
            "reference_arena": self._reference_arena_data if (allow_ref and include_reference) else None,
            "evidence_frozen": self._competition_evidence is not None,
            "evidence_sha256": (self._competition_evidence or {}).get("evidence_sha256"),
            "evidence_integrity_valid": ev_valid,
        }
        return out

    async def _freeze_and_persist_evidence(self, reason: str) -> Dict[str, Any]:
        if self._competition_evidence is None:
            comp_snap = self._build_competition_snapshot(include_cells=True, include_reference=False)
            self._competition_evidence = freeze_competition_evidence(
                mission_id=self.current_mission_id,
                operating_profile=self.operating_profile,
                operation_mode=self.competition_guard.operation_mode,
                timer_snapshot=comp_snap["timer"],
                grid_config=comp_snap["grid_config"],
                grid_summary=comp_snap["competition_grid"],
                survivors=[s.to_dict() for s in self.survivor_engine.get_all_survivors()],
                unconfirmed_observations=[s.to_dict() for s in self.survivor_engine.get_unconfirmed_observations()],
                score_summary=comp_snap["score"],
                penalty_summary=comp_snap["penalties"],
                camera_status=comp_snap["camera_status"],
                reason=reason,
            )
            if self.current_mission_id:
                await self.mission_db.async_call(
                    self.mission_db.update_competition_state,
                    self.current_mission_id,
                    operation_mode=self.competition_guard.operation_mode,
                    grid_metadata=self.get_grid_config_dict(),
                    timer_state=self.competition_timer.to_dict(),
                    takeoff_timestamp=self.competition_timer.takeoff_epoch,
                    exit_timestamp=self.competition_timer.exit_epoch,
                    evidence_snapshot=self._competition_evidence,
                )
        return self._competition_evidence

    def _build_preflight_snapshot(self) -> Dict[str, Any]:
        occ_snap = self._latest_map_snapshot if isinstance(self._latest_map_snapshot, dict) else None
        if occ_snap is not None and (not self.allow_simulation_data) and bool(occ_snap.get("is_simulation", False)):
            occ_snap = None
        hw_conn = bool(self.is_hardware_mode and self.is_connected)
        return evaluate_preflight_readiness(
            cfg_mgr=self.config_mgr,
            health_registry=self.health_registry,
            calibration_mgr=self.calibration_mgr,
            grid_mgr=self.grid_mgr,
            latest_telemetry=self._latest_telemetry_dict,
            occupancy_snapshot=occ_snap,
            mission_plan=self._latest_draft_plan,
            failsafe_state=self._active_failsafes,
            camera_status=self._build_camera_status_snapshot(),
            operation_mode=self.competition_guard.operation_mode,
            reference_maze_preloaded=bool(
                self.competition_guard.operation_mode == "COMPETITION" and self._reference_maze_preloaded_in_runtime
            ),
            is_hardware_connected=hw_conn,
        )

    def _evaluate_failsafe_conditions(self) -> Dict[str, Any]:
        """
        Read-only GCS failsafe status aggregator monitoring battery, link loss,
        telemetry staleness, localization unavailability, sensor/resource warnings, and aborts.
        Never issues autonomous physical flight commands.
        """
        now = time.time()
        subs = self.health_registry.snapshot(now=now)
        telem = self._latest_telemetry_dict or {}
        bv = telem.get("battery_v")
        res = subs.get("raspberry_pi_5", {}).get("details", {})
        pwr_cfg = self.config.hardware.power

        conditions: Dict[str, Dict[str, Any]] = {}

        def _set(cond_key: str, active: bool, severity: str, source: str, message: str, ftype: str):
            prev = self._active_failsafes.get(cond_key, {})
            changed = bool(active) != bool(prev.get("active", False))
            entry = {
                "key": cond_key,
                "failsafe_type": ftype,
                "active": bool(active),
                "severity": severity if active else "CLEAR",
                "source": source,
                "message": message,
                "timestamp": now,
                "time_str": time.strftime("%H:%M:%S", time.localtime(now)),
                "operating_profile": self.operating_profile,
                "is_simulation": bool(self.allow_simulation_data),
            }
            conditions[cond_key] = entry
            if changed and active and self.current_mission_id:
                try:
                    loop = asyncio.get_running_loop()
                    loop.create_task(self.mission_db.async_call(
                        self.mission_db.record_failsafe_event,
                        self.current_mission_id,
                        ftype,
                        severity,
                        message,
                        {"source": source, "operating_profile": self.operating_profile, "is_simulation": bool(self.allow_simulation_data)},
                    ))
                except RuntimeError:
                    self.mission_db.record_failsafe_event(
                        self.current_mission_id,
                        ftype,
                        severity,
                        message,
                        {"source": source, "operating_profile": self.operating_profile, "is_simulation": bool(self.allow_simulation_data)},
                    )

        # Low / Critical Battery
        is_crit_bat = bv is not None and float(bv) > 1.0 and float(bv) <= float(pwr_cfg.voltage_critical_v)
        is_low_bat = bv is not None and float(bv) > 1.0 and (not is_crit_bat) and float(bv) <= float(pwr_cfg.voltage_warning_v)
        _set("critical_battery", is_crit_bat, "CRITICAL", "PM02_POWER", f"Critical 6S battery voltage ({bv:.1f}V <= {pwr_cfg.voltage_critical_v}V)" if is_crit_bat else "6S critical voltage nominal", "CRITICAL_BATTERY")
        _set("low_battery", is_low_bat, "WARNING", "PM02_POWER", f"Low 6S battery voltage ({bv:.1f}V <= {pwr_cfg.voltage_warning_v}V)" if is_low_bat else "6S warning voltage nominal", "LOW_BATTERY")

        # Communication loss
        sik = subs.get("sik_rf_radio", {})
        sik_st = str(sik.get("health_status", "DISCONNECTED")).upper()
        comm_lost = sik_st in ("DISCONNECTED", "STALE", "ERROR")
        _set("comm_loss", comm_lost, "ERROR" if not self.allow_simulation_data else "WARNING", "SIK_RF_433MHZ", f"SiK RF link status: {sik_st}" if comm_lost else "SiK RF link nominal", "COMM_LOSS")

        # Stale telemetry
        pix = subs.get("pixhawk_6c", {})
        pix_st = str(pix.get("health_status", "DISCONNECTED")).upper()
        stale_telem = pix_st == "STALE"
        _set("stale_telemetry", stale_telem, "ERROR", "PIXHAWK_6C", "FCU telemetry stream STALE" if stale_telem else "Telemetry freshness nominal", "STALE_TELEMETRY")

        # Localization unavailable
        loc_unavail = (not self.allow_simulation_data) and (pix_st in ("DISCONNECTED", "UNAVAILABLE", "ERROR") or not telem)
        _set("localization_unavailable", loc_unavail, "WARNING", "EKF3_LOC", "Physical indoor localization telemetry unavailable" if loc_unavail else "Localization stream available", "LOCALIZATION_UNAVAILABLE")

        # Sensor error (Thermal / Pixhawk / Hailo errors)
        mlx_st = str(subs.get("mlx90640_thermal", {}).get("health_status", "")).upper()
        sensor_err = (pix_st == "ERROR") or (mlx_st == "ERROR")
        _set("sensor_error", sensor_err, "ERROR", "SENSOR_HEALTH", f"Sensor error detected (FCU={pix_st}, MLX={mlx_st})" if sensor_err else "No active sensor validation errors", "SENSOR_ERROR")

        # Resource warnings
        res_st = str(res.get("status", "NOMINAL")).upper()
        res_warn = res_st in ("WARNING", "CRITICAL")
        _set("resource_warning", res_warn, res_st if res_warn else "NOMINAL", res.get("data_source", "RESOURCE_MONITOR"), f"Compute resource alert: {res_st}" if res_warn else "Compute resources nominal", "RESOURCE_WARNING")

        # Mission interruption / abort
        aborted = self.mission_state == MissionState.ABORTED
        _set("mission_interruption", aborted, "CRITICAL", "MISSION_STATE", "Mission aborted / interrupted" if aborted else "No mission abort active", "MISSION_INTERRUPTION")

        self._active_failsafes = conditions
        active_list = [c for c in conditions.values() if c["active"]]
        return {
            "type": "failsafe_status",
            "timestamp": now,
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "active_count": len(active_list),
            "overall_severity": ("CRITICAL" if any(c["severity"] == "CRITICAL" for c in active_list) else ("ERROR" if any(c["severity"] == "ERROR" for c in active_list) else ("WARNING" if active_list else "NOMINAL"))),
            "failsafes": conditions,
            "active_failsafes": active_list,
        }

    def report_external_failsafe(
        self,
        *,
        failsafe_key: str,
        failsafe_type: str,
        severity: str,
        source: str,
        message: str,
        active: bool = True,
        details: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Records an external failsafe contract observation (read-only UI + SQLite visibility)."""
        now = time.time()
        entry = {
            "key": failsafe_key,
            "failsafe_type": failsafe_type,
            "active": bool(active),
            "severity": str(severity or "WARNING").upper(),
            "source": str(source or "SYSTEM"),
            "message": str(message or ""),
            "timestamp": now,
            "time_str": time.strftime("%H:%M:%S", time.localtime(now)),
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "details": details or {},
        }
        self._active_failsafes[failsafe_key] = entry
        if self.current_mission_id and active:
            self.mission_db.record_failsafe_event(
                self.current_mission_id,
                failsafe_type,
                entry["severity"],
                entry["message"],
                {"source": entry["source"], "operating_profile": self.operating_profile, "is_simulation": bool(self.allow_simulation_data), **(details or {})},
            )
        return entry

    async def _calibration_status_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/calibration/status")
        if denied is not None:
            return denied
        return web.json_response(self.calibration_mgr.get_snapshot())

    async def _calibration_action_handler(self, request):
        if not self._is_origin_allowed(request):
            self._record_security_event("ORIGIN_REJECTED", "Blocked POST /api/calibration/action origin", str(request.remote))
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/calibration/action")
        if denied is not None:
            return denied
        try:
            body = await request.json()
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON body.").to_dict(), status=400)
        if not isinstance(body, dict):
            return web.json_response(ErrorPayload(code="INVALID_SCHEMA", message="Payload must be JSON object.").to_dict(), status=400)

        op = str(body.get("operation", "") or "").lower().strip()
        calib_type = str(body.get("calibration_type", "") or "").strip()
        hw_conn = bool(self.is_hardware_mode and self.is_connected)
        try:
            if op == "start":
                sess = self.calibration_mgr.start_session(
                    calib_type,
                    is_hardware_connected=hw_conn,
                    confirm_props_removed=bool(body.get("confirm_props_removed", False)),
                    respect_esc_protocol=bool(body.get("respect_esc_protocol", True)),
                    timeout_seconds=float(body.get("timeout_seconds", 60.0)),
                )
            elif op == "advance":
                sess = self.calibration_mgr.advance_step(calib_type)
            elif op == "complete":
                sess = self.calibration_mgr.complete_session(calib_type, result=body.get("result") if isinstance(body.get("result"), dict) else None)
            elif op == "cancel":
                sess = self.calibration_mgr.cancel_session(calib_type, str(body.get("reason", "Cancelled by operator")))
            elif op == "fail":
                sess = self.calibration_mgr.fail_session(calib_type, str(body.get("reason", "Simulated failure")))
            else:
                return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=f"Unknown calibration operation '{op}'.").to_dict(), status=400)
            return web.json_response({"ok": True, "session": sess.to_dict(), "snapshot": self.calibration_mgr.get_snapshot()})
        except CalibrationTransitionError as exc:
            return web.json_response({"ok": False, "error": str(exc), "snapshot": self.calibration_mgr.get_snapshot()}, status=400)

    async def _preflight_status_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/preflight/status")
        if denied is not None:
            return denied
        return web.json_response(self._build_preflight_snapshot())

    async def _failsafe_status_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/failsafe/status")
        if denied is not None:
            return denied
        return web.json_response(self._evaluate_failsafe_conditions())

    async def _competition_status_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/competition/status")
        if denied is not None:
            return denied
        inc_cells = str(request.query.get("include_cells", "")).lower() in ("1", "true", "yes")
        inc_ref = str(request.query.get("include_reference", "")).lower() in ("1", "true", "yes")
        return web.json_response(self._build_competition_snapshot(include_cells=inc_cells, include_reference=inc_ref))

    async def _competition_mode_handler(self, request):
        if not self._is_origin_allowed(request):
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/competition/mode")
        if denied is not None:
            return denied
        try:
            body = await request.json()
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON payload").to_dict(), status=400)
        mode = str((body or {}).get("operation_mode") or "").upper().strip()
        active = (
            self.mission_state in (
                MissionState.TAKEOFF, MissionState.ENTERING, MissionState.EXPLORING,
                MissionState.SURVIVOR_DETECTED, MissionState.EXITING,
            )
            or (self.competition_timer.takeoff_epoch is not None and self.competition_timer.terminated_epoch is None)
        )
        ok, err = self.competition_guard.set_mode(mode, mission_active=active)
        if not ok:
            return web.json_response(ErrorPayload(code="COMPETITION_LOCK", message=err or "Mode change rejected").to_dict(), status=409)
        self.config.competition.operation_mode = self.competition_guard.operation_mode
        if self.competition_timer.takeoff_epoch is None:
            self.competition_grid.reset()
        await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot(include_reference=False)})
        return web.json_response(self._build_competition_snapshot(include_reference=False))

    async def _competition_penalty_handler(self, request):
        if not self._is_origin_allowed(request):
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/competition/penalty")
        if denied is not None:
            return denied
        try:
            body = await request.json()
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON payload").to_dict(), status=400)
        ptype = str((body or {}).get("penalty_type") or "").upper().strip()
        try:
            evt = self.penalty_tracker.record(
                ptype,
                reason=str((body or {}).get("reason") or ""),
                exempt_reason=(body or {}).get("exempt_reason"),
                safety_critical=bool((body or {}).get("safety_critical", False)),
                category=(body or {}).get("category"),
                dedup_key=(body or {}).get("dedup_key"),
            )
        except ValueError as exc:
            return web.json_response(ErrorPayload(code="INVALID_PARAMS", message=str(exc)).to_dict(), status=400)
        if self.current_mission_id and not evt.get("deduplicated"):
            await self.mission_db.async_call(self.mission_db.record_penalty_event, self.current_mission_id, evt)
        await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot()})
        return web.json_response({"event": evt, "penalties": self.penalty_tracker.summary()})

    async def _competition_evidence_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/competition/evidence")
        if denied is not None:
            return denied
        if self._competition_evidence is not None:
            ev_valid, ev_msg = verify_evidence_integrity(self._competition_evidence)
            return web.json_response({
                **self._competition_evidence,
                "integrity_verified": ev_valid,
                "integrity_message": ev_msg,
            })
        comp = self._build_competition_snapshot(include_cells=True, include_reference=False)
        return web.json_response({"immutable": False, "frozen_at": None, **comp})

    def _build_stream_ownership_map(self) -> Dict[str, str]:
        """Authoritative single owner per telemetry/mission stream."""
        src = self.telemetry_source
        if src == "EXTERNAL_SITL":
            aux = bool(self._auxiliary_ros_mapping)
            return {
                "fcu_telemetry": "EXTERNAL_SITL",
                "indoor_pose": "ROS_AUXILIARY" if aux else "EXTERNAL_SITL",
                "occupancy_map": "ROS_AUXILIARY" if aux else "UNAVAILABLE",
                "survivor_observations": "ROS_AUXILIARY" if aux else "MANUAL_OR_NONE",
                "camera_video": "ROS_AUXILIARY" if aux else "LOCAL_SIM_OR_NONE",
                "sensor_health": "MIXED_SITL_AND_ROS" if aux else "EXTERNAL_SITL",
                "mission_events": "GCS_AUTHORITATIVE",
            }
        if src == "MOCK_ROS_INTERFACE":
            return {
                "fcu_telemetry": "MOCK_ROS_INTERFACE",
                "indoor_pose": "MOCK_ROS_INTERFACE",
                "occupancy_map": "MOCK_ROS_INTERFACE",
                "survivor_observations": "MOCK_ROS_INTERFACE",
                "camera_video": "MOCK_ROS_INTERFACE",
                "sensor_health": "MOCK_ROS_INTERFACE",
                "mission_events": "GCS_AUTHORITATIVE",
            }
        if src == "PHYSICAL_HARDWARE":
            return {
                "fcu_telemetry": "PHYSICAL_MAVLINK",
                "indoor_pose": "PHYSICAL_ROS",
                "occupancy_map": "PHYSICAL_ROS",
                "survivor_observations": "PHYSICAL_ROS_OR_SIK",
                "camera_video": "PHYSICAL_CAMERA",
                "sensor_health": "PHYSICAL_HEALTH_REGISTRY",
                "mission_events": "GCS_AUTHORITATIVE",
            }
        return {
            "fcu_telemetry": "INTERNAL_SIMULATION",
            "indoor_pose": "INTERNAL_SIMULATION",
            "occupancy_map": "INTERNAL_SIMULATION",
            "survivor_observations": "INTERNAL_SIMULATION",
            "camera_video": "INTERNAL_SIMULATION",
            "sensor_health": "INTERNAL_SIMULATION",
            "mission_events": "GCS_AUTHORITATIVE",
        }

    def _build_telemetry_source_snapshot(self) -> Dict[str, Any]:
        sitl_snap = self.sitl_provider.get_snapshot()
        ros_snap = self.ros2_manager.get_status_snapshot()
        if not self.allow_simulation_data:
            badge = "PHYSICAL HARDWARE (DISCONNECTED)" if not self.is_connected else "PHYSICAL HARDWARE"
        elif self.telemetry_source == "EXTERNAL_SITL":
            badge = sitl_snap.get("display_badge", "DISCONNECTED")
        elif self.telemetry_source == "MOCK_ROS_INTERFACE":
            badge = f"MOCK ROS DATA ({ros_snap.get('connection_state', 'DISCONNECTED')})"
        else:
            badge = "INTERNAL SIMULATION"

        return {
            "telemetry_source": self.telemetry_source,
            "operating_profile": self.operating_profile,
            "is_simulation": bool(self.allow_simulation_data),
            "display_badge": badge,
            "auxiliary_ros_mapping": bool(self._auxiliary_ros_mapping),
            "stream_ownership": self._build_stream_ownership_map(),
            "physical_hardware_verified": False,
            "physical_flight_ready": False,
            "outbound_commands_disabled": (
                (not self.allow_physical_commands)
                or (self.telemetry_source in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE"))
            ),
            "gps_denied_verified": False,
            "endpoint": sitl_snap["endpoint"],
            "sitl": {
                k: v for k, v in sitl_snap.items() if k != "telemetry"
            },
            "ros": ros_snap,
            "controls_locked": bool(
                self.competition_guard.operation_mode == "COMPETITION"
                and (
                    self.mission_state in (
                        MissionState.TAKEOFF, MissionState.ENTERING, MissionState.EXPLORING,
                        MissionState.SURVIVOR_DETECTED, MissionState.EXITING,
                    )
                    or (self.competition_timer.takeoff_epoch is not None and self.competition_timer.terminated_epoch is None)
                )
            ),
        }

    async def set_telemetry_source(
        self,
        *,
        telemetry_source: Optional[str] = None,
        endpoint: Optional[str] = None,
        action: Optional[str] = None,
        frame_transform: Optional[Dict[str, Any]] = None,
        auxiliary_ros_mapping: Optional[bool] = None,
    ) -> Tuple[bool, int, str, Dict[str, Any]]:
        """
        Safely configures telemetry source (INTERNAL_SIMULATION vs EXTERNAL_SITL in SIMULATION profile only).
        Clears stale prior-source telemetry on switches and preserves COMPETITION locks.
        """
        is_active = (
            self.mission_state in (
                MissionState.TAKEOFF, MissionState.ENTERING, MissionState.EXPLORING,
                MissionState.SURVIVOR_DETECTED, MissionState.EXITING,
            )
            or (self.competition_timer.takeoff_epoch is not None and self.competition_timer.terminated_epoch is None)
        )
        if self.competition_guard.operation_mode == "COMPETITION" and is_active:
            msg = "COMPETITION LOCK: Cannot alter telemetry source while COMPETITION mission is active."
            self._record_security_event("COMPETITION_LOCK", msg)
            return False, 409, msg, self._build_telemetry_source_snapshot()

        if telemetry_source is not None:
            norm_src = str(telemetry_source).upper().strip()
            if norm_src not in ("INTERNAL_SIMULATION", "EXTERNAL_SITL", "MOCK_ROS_INTERFACE", "PHYSICAL_HARDWARE"):
                return False, 400, f"Unsupported telemetry source '{telemetry_source}'.", self._build_telemetry_source_snapshot()
            if not self.allow_simulation_data and norm_src != "PHYSICAL_HARDWARE":
                msg = f"Telemetry source '{norm_src}' is blocked in HARDWARE operating profile."
                self._record_security_event("ISOLATION_VIOLATION", msg)
                return False, 403, msg, self._build_telemetry_source_snapshot()
            if self.allow_simulation_data and norm_src == "PHYSICAL_HARDWARE":
                return False, 403, "PHYSICAL_HARDWARE telemetry source requires HARDWARE operating profile.", self._build_telemetry_source_snapshot()
        else:
            norm_src = self.telemetry_source

        if endpoint is not None:
            ok_ep, err_or_clean = self.sitl_provider.configure(endpoint=str(endpoint))
            if not ok_ep:
                return False, 400, str(err_or_clean), self._build_telemetry_source_snapshot()
            self.config.communication.sitl_endpoint = self.sitl_provider.endpoint

        if isinstance(frame_transform, dict):
            off_x = float(frame_transform.get("origin_offset_x_m", self.sitl_provider.frame_transform.origin_offset_x_m))
            off_y = float(frame_transform.get("origin_offset_y_m", self.sitl_provider.frame_transform.origin_offset_y_m))
            yaw_d = float(frame_transform.get("yaw_offset_deg", self.sitl_provider.frame_transform.yaw_offset_deg))
            if not (math.isfinite(off_x) and math.isfinite(off_y) and math.isfinite(yaw_d)):
                return False, 400, "Frame transform offsets and yaw must be finite numbers.", self._build_telemetry_source_snapshot()

            want_verified = bool(frame_transform.get("verified", self.sitl_provider.frame_transform.verified))
            evidence_note: Optional[str] = None
            max_err_m: Optional[float] = None
            if want_verified:
                lm_pairs = frame_transform.get("landmark_checks")
                if str(frame_transform.get("verification_source", "")).upper() == "UI_CHECKBOX" or not lm_pairs:
                    return (
                        False,
                        400,
                        "Cannot mark sitl_frame_transform_verified=true from UI checkbox alone; supply >=2 landmark_checks matching geometry_manifest.",
                        self._build_telemetry_source_snapshot(),
                    )
                lm_ok, lm_errs, lm_rep = verify_landmark_transform(
                    origin_offset_x_m=off_x,
                    origin_offset_y_m=off_y,
                    yaw_offset_deg=yaw_d,
                    landmark_pairs=lm_pairs,
                )
                if not lm_ok:
                    return False, 400, "; ".join(lm_errs), self._build_telemetry_source_snapshot()
                max_err_m = lm_rep.get("max_error_m")
                evidence_note = f"LANDMARK_VERIFIED ({len(lm_pairs)} landmarks, max_err={max_err_m}m)"

            ft = SITLFrameTransform(
                verified=want_verified,
                origin_offset_x_m=off_x,
                origin_offset_y_m=off_y,
                yaw_offset_deg=yaw_d,
                verification_evidence=evidence_note,
                landmark_max_error_m=max_err_m,
            )
            self.sitl_provider.configure(frame_transform=ft)
            self.config.communication.sitl_frame_transform_verified = ft.verified
            self.config.communication.sitl_origin_offset_x_m = ft.origin_offset_x_m
            self.config.communication.sitl_origin_offset_y_m = ft.origin_offset_y_m
            self.config.communication.sitl_yaw_offset_deg = ft.yaw_offset_deg

        if auxiliary_ros_mapping is not None:
            if not self.allow_simulation_data and bool(auxiliary_ros_mapping):
                return False, 403, "auxiliary_ros_mapping is only permitted in SIMULATION mode.", self._build_telemetry_source_snapshot()
            self._auxiliary_ros_mapping = bool(auxiliary_ros_mapping)

        source_changed = norm_src != self.telemetry_source
        if source_changed:
            # Clear stale prior-source telemetry, map, ROS state & reset FCU health evidence
            self._latest_telemetry_dict = None
            self._latest_map_snapshot = None
            self._last_camera_frame_epoch = None
            self._last_camera_metadata_epoch = None
            self._last_camera_displayed_epoch = None
            self._camera_observed_fps = 0.0
            self.sitl_provider.clear_state()
            self.ros2_manager.clear_state()
            self.competition_grid.reset()
            self.telemetry_source = norm_src
            if norm_src != "EXTERNAL_SITL" and auxiliary_ros_mapping is None:
                self._auxiliary_ros_mapping = False
            if self.allow_simulation_data:
                self.config.simulation.telemetry_source = norm_src
            self.health_registry.reset(self.operating_profile)

            if norm_src == "EXTERNAL_SITL":
                if self.sim_telemetry is not None:
                    self.sim_telemetry.stop()
                    self.sim_telemetry.reset()
                if self.sim_map is not None:
                    self.sim_map.stop()
                    self.sim_map.reset()
                await self._log_event("INFO", "COMM", f"Telemetry source switched to EXTERNAL_SITL ({self.sitl_provider.endpoint}, read-only).")
            elif norm_src == "MOCK_ROS_INTERFACE":
                self.sitl_provider.stop()
                if self.sim_telemetry is not None:
                    self.sim_telemetry.stop()
                    self.sim_telemetry.reset()
                if self.sim_map is not None:
                    self.sim_map.stop()
                    self.sim_map.reset()
                await self._log_event("INFO", "COMM", "Telemetry source switched to MOCK_ROS_INTERFACE (local ROS contract fixture only; no physical hardware verified).")
            elif norm_src == "INTERNAL_SIMULATION":
                self.sitl_provider.stop()
                if self.is_connected and self.sim_telemetry is not None:
                    self.sim_telemetry.start()
                if self.is_connected and self.sim_map is not None:
                    self.sim_map.start()
                await self._log_event("INFO", "COMM", "Telemetry source switched to INTERNAL_SIMULATION.")

        norm_act = str(action or "").lower().strip()
        if norm_act == "connect":
            if self.telemetry_source != "EXTERNAL_SITL":
                return False, 409, "Select telemetry_source='EXTERNAL_SITL' before starting SITL receiver.", self._build_telemetry_source_snapshot()
            ok_start, start_err = self.sitl_provider.start()
            if not ok_start:
                return False, 400, str(start_err or "Failed to start SITL receiver"), self._build_telemetry_source_snapshot()
            await self._log_event("INFO", "COMM", f"Read-only SITL telemetry listener started on {self.sitl_provider.endpoint}.")
        elif norm_act == "disconnect":
            self.sitl_provider.stop()
            await self._log_event("WARNING", "COMM", "External SITL telemetry listener stopped.")

        snap = self._build_telemetry_source_snapshot()
        await self.queue.put_high({"type": "telemetry_source_status", **snap})
        await self.queue.put_normal(self._build_system_health_payload().to_dict())
        return True, 200, "OK", snap

    async def _telemetry_source_get_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/telemetry/source")
        if denied is not None:
            return denied
        return web.json_response(self._build_telemetry_source_snapshot())

    async def _telemetry_source_post_handler(self, request):
        if not self._is_origin_allowed(request):
            self._record_security_event("ORIGIN_REJECTED", "Blocked POST /api/telemetry/source origin", str(request.remote))
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/telemetry/source")
        if denied is not None:
            return denied
        try:
            body = await request.json()
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON body").to_dict(), status=400)
        if not isinstance(body, dict):
            return web.json_response(ErrorPayload(code="INVALID_SCHEMA", message="Payload must be JSON object").to_dict(), status=400)

        ok, status_code, msg, snap = await self.set_telemetry_source(
            telemetry_source=body.get("telemetry_source"),
            endpoint=body.get("endpoint"),
            action=body.get("action"),
            frame_transform=body.get("frame_transform"),
            auxiliary_ros_mapping=body.get("auxiliary_ros_mapping"),
        )
        if not ok:
            return web.json_response({"ok": False, "error": msg, **snap}, status=status_code)
        return web.json_response({"ok": True, **snap})

    async def _ros_contract_get_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/ros/contract")
        if denied is not None:
            return denied
        return web.json_response(get_ros_interface_contract_spec())

    async def _ros_status_get_handler(self, request):
        denied = self._require_auth_or_401(request, "/api/ros/status")
        if denied is not None:
            return denied
        return web.json_response({
            "telemetry_source": self.telemetry_source,
            "operating_profile": self.operating_profile,
            "auxiliary_ros_mapping": bool(self._auxiliary_ros_mapping),
            "stream_ownership": self._build_stream_ownership_map(),
            "physical_hardware_verified": False,
            "physical_flight_ready": False,
            **self.ros2_manager.get_status_snapshot(),
        })

    async def _ros_ingest_post_handler(self, request):
        if not self._is_origin_allowed(request):
            self._record_security_event("ORIGIN_REJECTED", "Blocked POST /api/ros/ingest origin", str(request.remote))
            return web.json_response(ErrorPayload(code="FORBIDDEN_ORIGIN", message="Origin not allowed").to_dict(), status=403)
        denied = self._require_auth_or_401(request, "/api/ros/ingest")
        if denied is not None:
            return denied

        # Per-client HTTP ingestion sliding-window rate limit (bounded remote key map)
        remote_key = str(request.remote or "local")
        now_rl = time.monotonic()
        if remote_key not in self._http_ros_rates and len(self._http_ros_rates) >= 256:
            stale_keys = [k for k, q in self._http_ros_rates.items() if not q or (now_rl - q[-1]) > 5.0]
            for k in stale_keys:
                self._http_ros_rates.pop(k, None)
            if len(self._http_ros_rates) >= 256:
                self._http_ros_rates.pop(next(iter(self._http_ros_rates)), None)
        rate_win = self._http_ros_rates.setdefault(remote_key, deque())
        while rate_win and (now_rl - rate_win[0]) > 1.0:
            rate_win.popleft()
        http_limit = max(60, self.ws_rate_limit_per_sec * 4)
        if len(rate_win) >= http_limit:
            self._record_security_event("ROS_HTTP_RATE_LIMITED", f"Rate limited POST /api/ros/ingest from {remote_key}")
            return web.json_response(ErrorPayload(code="RATE_LIMITED", message="ROS ingest rate limit exceeded").to_dict(), status=429)
        rate_win.append(now_rl)

        max_bytes = max(self.max_ws_message_bytes, 1_500_000)
        # Reject advertised Content-Length BEFORE reading/allocating request body
        if request.content_length is not None and request.content_length > max_bytes:
            self._record_security_event("OVERSIZED_ROS_INGEST", f"Rejected POST /api/ros/ingest Content-Length {request.content_length} > {max_bytes}")
            return web.json_response(ErrorPayload(code="PAYLOAD_TOO_LARGE", message=f"ROS payload exceeds max {max_bytes} bytes").to_dict(), status=413)

        chunks: List[bytes] = []
        total_read = 0
        try:
            while True:
                to_read = min(65536, max_bytes + 1 - total_read)
                if to_read <= 0:
                    break
                chunk = await request.content.read(to_read)
                if not chunk:
                    break
                chunks.append(chunk)
                total_read += len(chunk)
                if total_read > max_bytes:
                    self._record_security_event("OVERSIZED_ROS_INGEST", f"Rejected POST /api/ros/ingest size > {max_bytes}")
                    return web.json_response(ErrorPayload(code="PAYLOAD_TOO_LARGE", message=f"ROS payload exceeds max {max_bytes} bytes").to_dict(), status=413)
            raw_bytes = b"".join(chunks)
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_BODY", message="Failed to read request body").to_dict(), status=400)
        try:
            body = json.loads(raw_bytes.decode("utf-8"))
        except Exception:
            return web.json_response(ErrorPayload(code="INVALID_JSON", message="Malformed JSON body").to_dict(), status=400)
        if not isinstance(body, dict):
            return web.json_response(ErrorPayload(code="INVALID_SCHEMA", message="Payload must be a JSON object").to_dict(), status=400)

        ros_allowed_sources = {"MOCK_ROS_INTERFACE", "PHYSICAL_HARDWARE"}
        if self.telemetry_source == "EXTERNAL_SITL" and self._auxiliary_ros_mapping:
            ros_allowed_sources.add("EXTERNAL_SITL")
        if self.telemetry_source not in ros_allowed_sources:
            return web.json_response(
                ErrorPayload(
                    code="SOURCE_MISMATCH",
                    message=f"Active telemetry source '{self.telemetry_source}' does not accept ROS contract ingestion.",
                ).to_dict(),
                status=409,
            )

        messages = body.get("messages") if isinstance(body.get("messages"), list) else [body]
        if len(messages) > 200:
            return web.json_response(
                ErrorPayload(code="OVERSIZED_BATCH", message="ROS ingest batch exceeds 200 messages").to_dict(),
                status=400,
            )

        results = []
        accepted_count = 0
        rejected_count = 0
        for msg in messages:
            ok, err, detail = await self.ros2_manager.ingest_ros_envelope_async(msg)
            if ok:
                accepted_count += 1
            else:
                rejected_count += 1
            results.append({"ok": ok, "error": err, **detail})

        if accepted_count > 0 or rejected_count == 0:
            status_code = 200
        elif any(r.get("code") == "ISOLATION_VIOLATION" for r in results):
            status_code = 403
        elif any(r.get("code") in ("MISSION_ID_MISMATCH", "COMPETING_STREAM_OWNER") for r in results):
            status_code = 409
        else:
            status_code = 400
        return web.json_response({
            "ok": accepted_count > 0 and rejected_count == 0,
            "accepted": accepted_count,
            "rejected": rejected_count,
            "results": results,
            "telemetry_source": self.telemetry_source,
            "physical_hardware_verified": False,
        }, status=status_code)

    async def start_server(self):
        """Initializes and runs the web server and profile-appropriate background loops."""
        self.queue.start()
        if self.live_camera:
            self.live_camera.start()

        if self.allow_simulation_data:
            # Connect system and initialize profile/source-appropriate simulation loops
            self.is_connected = True
            await self.radio.connect()
            if self.telemetry_source == "EXTERNAL_SITL":
                if self.sim_telemetry:
                    self.sim_telemetry.stop()
                if self.sim_map:
                    self.sim_map.stop()
                self.sitl_provider.start()
            elif self.telemetry_source == "MOCK_ROS_INTERFACE":
                if self.sim_telemetry:
                    self.sim_telemetry.stop()
                if self.sim_map:
                    self.sim_map.stop()
            else:
                if self.sim_telemetry:
                    self.sim_telemetry.start()
                if self.sim_map:
                    self.sim_map.start()
                    self.sim_map.update_drone_pose(
                        self.grid_mgr.launch_zone_center[0],
                        self.grid_mgr.launch_zone_center[1],
                        0.0,
                    )
        else:
            # HARDWARE profile: never start simulators; attempt real radio link only
            connected = await self.radio.connect()
            self.is_connected = bool(connected)

        self.runner = web.AppRunner(self.app)
        await self.runner.setup()
        site = web.TCPSite(self.runner, self.host, self.port)
        await site.start()
        if self.port == 0 and getattr(site, "_server", None) and site._server.sockets:
            self.port = int(site._server.sockets[0].getsockname()[1])
        print(f"[GCSServer] Web Dashboard online at http://{self.host}:{self.port} (Profile: {self.operating_profile})")

        # Start core background async processing loops
        self._tasks.append(asyncio.create_task(self._telemetry_loop()))
        self._tasks.append(asyncio.create_task(self._video_loop()))
        self._tasks.append(asyncio.create_task(self._status_heartbeat_loop()))

    async def stop_server(self):
        """Gracefully tears down server, awaits background tasks, closes sockets & SQLite storage."""
        tasks = [t for t in self._tasks if not t.done()]
        self._tasks.clear()
        for t in tasks:
            t.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        if self.current_mission_id:
            mid = self.current_mission_id
            if self.mission_state not in (MissionState.MISSION_COMPLETE, MissionState.ABORTED):
                is_incomplete_flight = (
                    self.mission_state in (
                        MissionState.TAKEOFF,
                        MissionState.ENTERING,
                        MissionState.EXPLORING,
                        MissionState.SURVIVOR_DETECTED,
                        MissionState.EXITING,
                    )
                    or (self.competition_timer.takeoff_epoch is not None and self.competition_timer.terminated_epoch is None)
                )
                final_status = "INCOMPLETE_INTERRUPTED" if is_incomplete_flight else self.mission_state.value
                if is_incomplete_flight:
                    self.competition_timer.record_termination("INCOMPLETE_INTERRUPTED")
                    await self._freeze_and_persist_evidence("INCOMPLETE_INTERRUPTED")
                if self._latest_map_snapshot and str(self._latest_map_snapshot.get("mission_id")) == str(mid):
                    await self.mission_db.async_call(
                        self.mission_db.save_occupancy_map, mid, self._latest_map_snapshot, is_final=True
                    )
                await self.mission_db.async_call(
                    self.mission_db.finalize_mission_summary, mid, final_status=final_status
                )
            self.current_mission_id = None
        if getattr(self, "ros2_manager", None) is not None:
            try:
                self.ros2_manager.stop()
            except Exception:
                pass
        if getattr(self, "sitl_provider", None) is not None:
            try:
                self.sitl_provider.stop()
            except Exception:
                pass
        if getattr(self, "rf_ground_transport", None) is not None:
            try:
                self.rf_ground_transport.close()
            except Exception:
                pass
        if self.live_camera:
            self.live_camera.stop()
        await self.queue.close_all_clients()
        dispatch_task = getattr(self.queue, "_dispatch_task", None)
        self.queue.stop()
        if dispatch_task is not None:
            await asyncio.gather(dispatch_task, return_exceptions=True)
        if self.runner:
            await self.runner.cleanup()
        self.mission_db.close()

    async def _websocket_handler(self, request):
        """Manages WebSocket connections with Origin, Auth, Size, Rate, and Payload validation."""
        remote = str(request.remote or "")
        if not self._is_origin_allowed(request):
            origin = request.headers.get("Origin", "")
            self._record_security_event("ORIGIN_REJECTED", f"Blocked WebSocket origin '{origin}'", remote)
            return web.json_response(
                ErrorPayload(code="FORBIDDEN_ORIGIN", message="WebSocket origin not allowed").to_dict(),
                status=403,
            )

        if not self._is_request_authorized(request):
            self._record_security_event("UNAUTHORIZED_ACCESS", "Rejected unauthorized WebSocket connection", remote)
            return web.json_response(
                ErrorPayload(code="UNAUTHORIZED", message="Authentication token required").to_dict(),
                status=401,
            )

        ws = web.WebSocketResponse(heartbeat=15.0, max_msg_size=self.max_ws_message_bytes)
        await ws.prepare(request)

        self.queue.register_client(ws)
        self._ws_client_rates[ws] = deque()
        print(f"[GCSServer] Client connected. Active clients: {self.queue.client_count}")

        # Send initial full state snapshot
        await self._send_initial_state(ws)

        try:
            async for msg in ws:
                if msg.type == aiohttp.WSMsgType.TEXT:
                    if len(msg.data.encode("utf-8", errors="ignore")) > self.max_ws_message_bytes:
                        self._record_security_event("PAYLOAD_TOO_LARGE", "Oversized WebSocket text frame", remote)
                        await self._send_ws_error(ws, "PAYLOAD_TOO_LARGE", "WebSocket message exceeds maximum allowed size.")
                        continue

                    now_m = time.monotonic()
                    rate_q = self._ws_client_rates.setdefault(ws, deque())
                    while rate_q and (now_m - rate_q[0]) > 1.0:
                        rate_q.popleft()
                    if len(rate_q) >= self.ws_rate_limit_per_sec:
                        self._record_security_event("RATE_LIMITED", "WebSocket client exceeded command rate limit", remote)
                        await self._send_ws_error(ws, "RATE_LIMITED", "Too many commands; please slow down.")
                        continue
                    rate_q.append(now_m)

                    try:
                        data = json.loads(msg.data)
                    except json.JSONDecodeError:
                        self._record_security_event("INVALID_JSON", "Malformed JSON on WebSocket", remote)
                        await self._send_ws_error(ws, "INVALID_JSON", "Malformed JSON payload.")
                        continue

                    await self._handle_client_command(data, ws=ws)
                elif msg.type == aiohttp.WSMsgType.BINARY:
                    self._record_security_event("UNSUPPORTED_FRAME", "Rejected binary WebSocket frame", remote)
                    await self._send_ws_error(ws, "INVALID_TYPE", "Binary WebSocket frames are not supported.")
                elif msg.type == aiohttp.WSMsgType.ERROR:
                    print(f"[GCSServer] WebSocket connection closed with error: {ws.exception()}")
        finally:
            self._ws_client_rates.pop(ws, None)
            self.queue.unregister_client(ws)
            if not ws.closed:
                try:
                    await ws.close()
                except Exception:
                    pass
            print(f"[GCSServer] Client disconnected. Active clients: {self.queue.client_count}")

        return ws

    async def _send_initial_state(self, ws: web.WebSocketResponse):
        """Sends current state, survivors, and radio status to a newly connected client."""
        # 1. Mission Status
        st = MissionStatusPayload(
            state=self.mission_state.value,
            elapsed_time=self.elapsed_time_str,
            progress=self._calculate_progress(),
            survivor_count=self.survivor_engine.survivor_count,
            armed=self._is_armed(),
            is_simulation=(self.allow_simulation_data and self.slam_mode == "SIMULATION"),
            slam_mode=self.slam_mode,
        )
        await ws.send_json(st.to_dict())

        # 2. Radio Status
        rf = self._build_radio_status_snapshot()
        await ws.send_json(rf.to_dict())

        # 3. System Health Snapshot
        await ws.send_json(self._build_system_health_payload().to_dict())

        # 3.5 Grid Configuration & Authoritative Reference Frame
        await ws.send_json({"type": "grid_config", **self.get_grid_config_dict()})

        # 3.6 Calibration, PreFlight, Failsafe & Rulebook v2.2 Competition Snapshots
        await ws.send_json({"type": "calibration_status", "snapshot": self.calibration_mgr.get_snapshot()})
        await ws.send_json({"type": "preflight_readiness", **self._build_preflight_snapshot()})
        await ws.send_json(self._evaluate_failsafe_conditions())
        await ws.send_json({"type": "competition_status", **self._build_competition_snapshot(include_reference=True)})
        await ws.send_json({"type": "telemetry_source_status", **self._build_telemetry_source_snapshot()})

        # 4. Existing Survivors & Unconfirmed Observations
        for surv in self.survivor_engine.get_all_survivors():
            await ws.send_json(surv.to_dict())
        for unc in self.survivor_engine.get_unconfirmed_observations():
            await ws.send_json(unc.to_dict())

    def _is_armed(self) -> bool:
        if self.allow_simulation_data:
            if self.telemetry_source in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE"):
                return bool((self._latest_telemetry_dict or {}).get("armed", False))
            if self.sim_telemetry is not None:
                return bool(self.sim_telemetry._armed)
        return self._hw_armed

    def _optional_sensor_status(self, sensor_key: str, has_live_signal: bool = False) -> str:
        sensor_cfg = getattr(self.config.hardware.optional_sensors, sensor_key)
        avail = sensor_cfg.availability.upper().strip()
        if has_live_signal:
            return "HEALTHY"
        if avail == "UNCONFIRMED":
            return "UNVERIFIED"
        if avail == "DISABLED" or not sensor_cfg.enabled:
            return "DISABLED"
        return "DISCONNECTED"

    def _build_system_health_payload(self) -> SystemHealthPayload:
        now = time.time()
        res_summary = self.resource_monitor.sample() if self.config.resource_monitor.enabled else {}
        if res_summary:
            self.health_registry.update_resource_metrics(res_summary)
        self.health_registry.evaluate_freshness(now=now)
        subsystems_snap = self.health_registry.snapshot(now=now)

        if self.allow_simulation_data:
            rgb_live = bool(
                (self.webcam_provider and self.webcam_provider.is_live)
                or (self.live_camera and self.live_camera.is_live)
            )
            is_mock_ros = self.telemetry_source == "MOCK_ROS_INTERFACE"
            ros_snap = self.ros2_manager.get_status_snapshot(now=now)
            if self.telemetry_source == "EXTERNAL_SITL":
                fcu_sim_st = str(subsystems_snap.get("pixhawk_6c", {}).get("health_status", "DISCONNECTED"))
                sim_st = f"EXTERNAL_SITL:{self.sitl_provider.get_snapshot()['connection_state']}"
            elif is_mock_ros:
                fcu_sim_st = str(subsystems_snap.get("pixhawk_6c", {}).get("health_status", "DISCONNECTED"))
                sim_st = f"MOCK_ROS:{ros_snap['connection_state']}"
            else:
                fcu_sim_st = "SIMULATED" if self.is_connected else "DISCONNECTED"
                sim_st = "RUNNING" if self.is_connected else "IDLE"

            non_int_sim = self.telemetry_source in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE")
            return SystemHealthPayload(
                backend_status="CONNECTED",
                websocket_status="CONNECTED",
                simulator_status=sim_st,
                rgb_camera_status="LIVE" if rgb_live else ("SIMULATED" if (self.is_connected and self.telemetry_source == "INTERNAL_SIMULATION") else ("SIMULATED" if (is_mock_ros and "rgb" in ros_snap.get("latest_camera_metadata", {})) else "NO_SIGNAL")),
                thermal_camera_status="SIMULATED" if (self.is_connected and self.telemetry_source == "INTERNAL_SIMULATION") else ("SIMULATED" if (is_mock_ros and "thermal" in ros_snap.get("latest_camera_metadata", {})) else "NO_SIGNAL"),
                mapping_status="ACTIVE" if (self.is_connected and (self.telemetry_source == "INTERNAL_SIMULATION" or (is_mock_ros and self._latest_map_snapshot is not None))) else "UNAVAILABLE",
                ekf_status=(str(self.sitl_provider.get_snapshot().get("estimator_status") or "UNVERIFIED") if self.telemetry_source == "EXTERNAL_SITL" else ("UNVERIFIED" if is_mock_ros else "HEALTHY")),
                optical_flow_status="UNVERIFIED" if non_int_sim else "SIMULATED",
                lidar_status=str(subsystems_snap.get("lidar", {}).get("health_status", "UNVERIFIED")) if is_mock_ros else ("UNVERIFIED" if self.telemetry_source == "EXTERNAL_SITL" else "SIMULATED"),
                last_telemetry_time=now,
                last_map_time=now,
                last_survivor_time=now,
                profile=self.operating_profile,
                thermal_array_status=str(subsystems_snap.get("mlx90640_thermal", {}).get("health_status", "NO_SIGNAL")) if is_mock_ros else ("SIMULATED" if (self.is_connected and self.telemetry_source == "INTERNAL_SIMULATION") else "NO_SIGNAL"),
                stereo_camera_status="UNVERIFIED" if non_int_sim else ("SIMULATED" if self.is_connected else "UNVERIFIED"),
                rangefinder_status="UNVERIFIED" if non_int_sim else ("SIMULATED" if self.is_connected else "UNVERIFIED"),
                ai_accelerator_status=str(subsystems_snap.get("hailo_8l_npu", {}).get("health_status", "UNVERIFIED")) if is_mock_ros else ("UNVERIFIED" if self.telemetry_source == "EXTERNAL_SITL" else ("SIMULATED" if self.is_connected else "UNVERIFIED")),
                flight_controller_status=fcu_sim_st,
                radio_status="SIMULATED" if self.radio.is_connected else "DISCONNECTED",
                ai_backend_mode=self.config.hardware.compute.inference_backend,
                hardware_available=False,
                optional_sensors={
                    "lidar": "SIMULATED" if self.is_connected else "UNVERIFIED",
                    "rgb_camera": "LIVE" if rgb_live else ("SIMULATED" if self.is_connected else "UNVERIFIED"),
                    "stereo_camera": "SIMULATED" if self.is_connected else "UNVERIFIED",
                    "optical_flow": "SIMULATED" if self.is_connected else "UNVERIFIED",
                    "downward_rangefinder": "SIMULATED" if self.is_connected else "UNVERIFIED",
                },
                subsystems=subsystems_snap,
                hailo_status=dict(self.health_registry.hailo_status),
                thermal_status_detail=dict(self.health_registry.thermal_status_detail),
                pixhawk_status=dict(self.health_registry.pixhawk_status),
                resource_summary=res_summary,
            )

        # HARDWARE profile: strictly use recent, validated evidence (stale > timeout -> STALE/DISCONNECTED)
        telem_fresh = self._last_hw_telemetry_time > 0 and (now - self._last_hw_telemetry_time) < self.config.safety.telemetry_timeout_seconds
        map_fresh = self._last_hw_map_time > 0 and (now - self._last_hw_map_time) < self.config.safety.map_timeout_seconds
        thermal_fresh = self._last_hw_thermal_time > 0 and (now - self._last_hw_thermal_time) < self.config.safety.video_timeout_seconds
        rgb_live = bool(
            (self.webcam_provider and self.webcam_provider.is_live)
            or (self.live_camera and self.live_camera.is_live)
        )
        lidar_st = self._optional_sensor_status("lidar", has_live_signal=map_fresh)
        rgb_st = self._optional_sensor_status("rgb_camera", has_live_signal=rgb_live)
        stereo_st = self._optional_sensor_status("stereo_camera", has_live_signal=False)
        flow_st = self._optional_sensor_status("optical_flow", has_live_signal=False)
        range_st = self._optional_sensor_status("downward_rangefinder", has_live_signal=False)

        fcu_sub = subsystems_snap.get("pixhawk_6c", {})
        th_sub = subsystems_snap.get("mlx90640_thermal", {})
        hailo_sub = subsystems_snap.get("hailo_ai_hat", {})
        rf_sub = subsystems_snap.get("sik_rf_radio", {})

        fcu_state = str(fcu_sub.get("health_status", "DISCONNECTED"))
        if fcu_state not in ("CONNECTED", "STALE", "DEGRADED", "ERROR"):
            fcu_state = "CONNECTED" if telem_fresh else "DISCONNECTED"

        th_state = str(th_sub.get("health_status", "DISCONNECTED"))
        if th_state == "CONNECTED" and thermal_fresh:
            th_display = "LIVE"
        elif th_state in ("STALE", "ERROR", "DEGRADED"):
            th_display = th_state
        else:
            th_display = "LIVE" if thermal_fresh else "DISCONNECTED"

        return SystemHealthPayload(
            backend_status="CONNECTED",
            websocket_status="CONNECTED",
            simulator_status="DISABLED",
            rgb_camera_status=rgb_st,
            thermal_camera_status=th_display,
            mapping_status="ACTIVE" if map_fresh else ("STALE" if self._last_hw_map_time > 0 else "DISCONNECTED"),
            ekf_status="HEALTHY" if telem_fresh else ("STALE" if self._last_hw_telemetry_time > 0 else "DISCONNECTED"),
            optical_flow_status=flow_st,
            lidar_status=lidar_st,
            last_telemetry_time=self._last_hw_telemetry_time,
            last_map_time=self._last_hw_map_time,
            last_survivor_time=self._last_hw_survivor_time,
            profile=self.operating_profile,
            thermal_array_status=th_display,
            stereo_camera_status=stereo_st,
            rangefinder_status=range_st,
            ai_accelerator_status=str(hailo_sub.get("health_status", "UNVERIFIED")),
            flight_controller_status=fcu_state,
            radio_status=str(rf_sub.get("health_status", "CONNECTED" if self.radio.is_connected else "DISCONNECTED")),
            ai_backend_mode=self.config.hardware.compute.inference_backend,
            hardware_available=bool(telem_fresh or self.radio.is_connected or thermal_fresh or map_fresh),
            optional_sensors={
                "lidar": lidar_st,
                "rgb_camera": rgb_st,
                "stereo_camera": stereo_st,
                "optical_flow": flow_st,
                "downward_rangefinder": range_st,
            },
            subsystems=subsystems_snap,
            hailo_status=dict(self.health_registry.hailo_status),
            thermal_status_detail=dict(self.health_registry.thermal_status_detail),
            pixhawk_status=dict(self.health_registry.pixhawk_status),
            resource_summary=res_summary,
        )

    async def _handle_client_command(self, cmd_data: Any, ws: Optional[web.WebSocketResponse] = None):
        """Validates and processes operator commands from WebSocket or internal tests."""
        try:
            norm_action, params = validate_client_message(
                cmd_data,
                max_waypoints=int(self.config.map.max_draft_waypoints),
            )
        except ClientMessageValidationError as exc:
            self._record_security_event(exc.code, exc.message)
            await self._send_ws_error(ws, exc.code, exc.message, action=exc.action)
            return

        is_active_msn = self.mission_state in (
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        )
        comp_allowed, comp_reason, trig_penalty = self.competition_guard.check_client_action(
            norm_action,
            mission_active=is_active_msn,
            flight_started=(self.competition_timer.takeoff_epoch is not None),
        )
        if not comp_allowed:
            self._record_security_event("COMPETITION_LOCK", comp_reason or "Manual action prohibited")
            await self._log_event("WARNING", "SAFETY", comp_reason or "COMPETITION manual intervention rejected.")
            # Record rejected command for audit ONLY; never assess -50 unless an actual manual intervention executed
            self.penalty_tracker.record_blocked_attempt(
                norm_action,
                reason=comp_reason or f"Blocked operator action '{norm_action}' during COMPETITION mission",
            )
            if trig_penalty:
                self._manual_intervention_count += 1
                evt = self.penalty_tracker.record(
                    "MANUAL_INPUT_OR_RESET",
                    reason=f"Executed manual action '{norm_action}' during COMPETITION mission",
                )
                if self.current_mission_id:
                    await self.mission_db.async_call(self.mission_db.record_penalty_event, self.current_mission_id, evt)
            await self._send_ws_error(ws, "COMPETITION_LOCK", comp_reason or "Blocked in COMPETITION mode", action=norm_action)
            await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot()})
            return

        if norm_action == "set_competition_mode":
            mode = str(params.get("operation_mode", params.get("mode", ""))).upper().strip()
            flight_in_prog = bool(self.competition_timer.takeoff_epoch is not None and self.competition_timer.terminated_epoch is None)
            ok, err = self.competition_guard.set_mode(mode, mission_active=(is_active_msn or flight_in_prog))
            if not ok:
                await self._send_ws_error(ws, "COMPETITION_LOCK", err or "Cannot switch operation mode", action=norm_action)
                return
            self.config.competition.operation_mode = self.competition_guard.operation_mode
            if self.competition_timer.takeoff_epoch is None:
                self.competition_grid.reset()
            await self._log_event("INFO", "MISSION", f"Rulebook Operation Mode set to {self.competition_guard.operation_mode}")
            await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot(include_reference=False)})
            return
        elif norm_action == "record_penalty":
            try:
                evt = self.penalty_tracker.record(
                    str(params.get("penalty_type", "")),
                    reason=str(params.get("reason", "")),
                    exempt_reason=params.get("exempt_reason"),
                    category=params.get("category"),
                    dedup_key=params.get("dedup_key"),
                )
                if self.current_mission_id and not evt.get("deduplicated"):
                    await self.mission_db.async_call(self.mission_db.record_penalty_event, self.current_mission_id, evt)
                await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot()})
            except ValueError as exc:
                await self._send_ws_error(ws, "INVALID_PARAMS", str(exc), action=norm_action)
            return
        elif norm_action == "trigger_autonomous_exit":
            ok_exit = self.competition_timer.record_autonomous_exit()
            if ok_exit and self.current_mission_id:
                await self.mission_db.async_call(
                    self.mission_db.update_competition_state,
                    self.current_mission_id,
                    exit_timestamp=self.competition_timer.exit_epoch,
                    timer_state=self.competition_timer.to_dict(),
                )
            await self._freeze_and_persist_evidence("AUTONOMOUS_EXIT_COMPLETED" if ok_exit else "POST_CUTOFF_EXIT_ATTEMPT")
            await self.queue.put_high({"type": "competition_status", **self._build_competition_snapshot()})
            return
        elif norm_action == "freeze_competition_evidence":
            snap = await self._freeze_and_persist_evidence(str(params.get("reason", "OPERATOR_FREEZE")))
            await self.queue.put_high({"type": "competition_evidence", **snap})
            return

        if norm_action == "connect":
            await self._connect_system()
            return
        elif norm_action == "disconnect":
            await self._disconnect_system()
            return
        elif norm_action == "simulate_survivor":
            if not self.allow_simulation_data:
                self._record_security_event("SIMULATION_BLOCKED", "Blocked simulate_survivor in HARDWARE profile")
                await self._log_event("ERROR", "SAFETY", "Simulation survivor injection is blocked in HARDWARE profile.")
                await self._send_ws_error(ws, "SIMULATION_BLOCKED", "Simulation survivor injection is blocked in HARDWARE profile.", norm_action)
                return
            await self._inject_manual_survivor(params)
            return
        elif norm_action == "set_telemetry_source":
            ft_dict = None
            if any(k in params for k in ("frame_transform_verified", "origin_offset_x_m", "origin_offset_y_m", "yaw_offset_deg")):
                ft_dict = {
                    "verified": bool(params.get("frame_transform_verified", self.sitl_provider.frame_transform.verified)),
                    "origin_offset_x_m": float(params.get("origin_offset_x_m", self.sitl_provider.frame_transform.origin_offset_x_m)),
                    "origin_offset_y_m": float(params.get("origin_offset_y_m", self.sitl_provider.frame_transform.origin_offset_y_m)),
                    "yaw_offset_deg": float(params.get("yaw_offset_deg", self.sitl_provider.frame_transform.yaw_offset_deg)),
                }
            ok, code_num, err_msg, _ = await self.set_telemetry_source(
                telemetry_source=params.get("telemetry_source"),
                endpoint=params.get("endpoint"),
                action=params.get("action"),
                frame_transform=ft_dict,
            )
            if not ok:
                err_code = "COMPETITION_LOCK" if code_num == 409 else ("ISOLATION_VIOLATION" if code_num == 403 else "INVALID_PARAMS")
                await self._send_ws_error(ws, err_code, err_msg, action=norm_action)
            return
        elif norm_action == "connect_sitl":
            ok, code_num, err_msg, _ = await self.set_telemetry_source(
                telemetry_source="EXTERNAL_SITL",
                endpoint=params.get("endpoint"),
                action="connect",
            )
            if not ok:
                err_code = "COMPETITION_LOCK" if code_num == 409 else ("ISOLATION_VIOLATION" if code_num == 403 else "INVALID_PARAMS")
                await self._send_ws_error(ws, err_code, err_msg, action=norm_action)
            return
        elif norm_action == "disconnect_sitl":
            await self.set_telemetry_source(action="disconnect")
            return
        elif norm_action == "set_slam_mode":
            new_mode = str(params.get("mode", "SIMULATION")).upper()
            if not self.allow_simulation_data and new_mode == "SIMULATION":
                self._record_security_event("SIMULATION_BLOCKED", "Blocked SIMULATION SLAM mode in HARDWARE profile")
                await self._log_event("ERROR", "SAFETY", "SIMULATION SLAM mode is blocked in HARDWARE profile.")
                await self._send_ws_error(ws, "SIMULATION_BLOCKED", "SIMULATION SLAM mode is blocked in HARDWARE profile.", norm_action)
                return
            if new_mode in ["SIMULATION", "REALTIME"]:
                self.slam_mode = new_mode
                is_sim = (new_mode == "SIMULATION") and self.allow_simulation_data
                msg = f"SLAM Mode switched to {new_mode} ({'Dynamic 2D Raycasting Simulator' if is_sim else 'Live Hardware / Companion Pi Grid'})"
                await self._log_event("SUCCESS" if is_sim else "WARNING", "MAP", msg)
                await self._broadcast_status()
            return

        if not self.allow_simulation_data:
            await self._handle_hardware_command(norm_action, params, ws=ws)
            return

        if self.telemetry_source in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE") and norm_action in (
            "arm", "arm_drone", "disarm", "disarm_drone", "takeoff", "land",
            "set_mode", "rtl", "write_waypoints", "calibrate_imu", "calibrate_compass",
            "calibrate_radio", "calibrate_esc", "esc_calibration", "set_parameters",
            "reboot_autopilot", "reboot_fcu", "drop_payload", "trigger_servo",
            "set_speed", "set_return_alt", "save_flight_modes",
        ):
            src_name = self.telemetry_source
            err_code = "READ_ONLY_SITL" if src_name == "EXTERNAL_SITL" else "READ_ONLY_SOURCE"
            evt_code = "READ_ONLY_SITL_TX_BLOCKED" if src_name == "EXTERNAL_SITL" else "READ_ONLY_ROS_TX_BLOCKED"
            err_msg = f"Command '{norm_action}' blocked: {src_name} receiver is strictly READ-ONLY (outbound TX disabled)."
            self._record_security_event(evt_code, err_msg)
            await self._log_event("WARNING", "SAFETY", err_msg)
            await self._send_ws_error(ws, err_code, err_msg, action=norm_action)
            return

        if self.telemetry_source in ("EXTERNAL_SITL", "MOCK_ROS_INTERFACE") and norm_action in ("abort_mission", "abort"):
            reason = str(params.get("reason", "Operator Emergency Abort"))
            await self._abort_mission(reason)
            note = f"Local GCS mission aborted cleanly; {self.telemetry_source} is read-only so external vehicle was NOT commanded."
            await self._log_event("WARNING", "SAFETY", note)
            await self.queue.put_high({
                "type": "emergency_abort_notice",
                "action": norm_action,
                "local_gcs_aborted": True,
                "external_vehicle_commanded": False,
                "outbound_tx_count": (
                    self.ros2_manager.outbound_tx_count
                    if self.telemetry_source == "MOCK_ROS_INTERFACE"
                    else self.sitl_provider.get_snapshot()["outbound_tx_count"]
                ),
                "reason": note,
            })
            return

        if getattr(self, "rf_bridge", None) is not None and self.telemetry_source == "INTERNAL_SIMULATION" and norm_action in (
            "arm", "arm_drone", "disarm", "disarm_drone", "takeoff", "land",
            "set_mode", "rtl", "pause", "pause_autonomy", "resume", "resume_autonomy",
            "start_mission", "abort_mission", "abort",
        ):
            self.rf_bridge.send_command(norm_action, params)
            self.rf_bridge.flush_tx()
            if getattr(self, "rf_airside", None) is not None:
                self.rf_airside.process_incoming_commands()

        if norm_action in ("arm", "arm_drone"):
            self._explicit_disarm = False
            self.sim_telemetry.arm()
            await self._log_event("SUCCESS", "MOTORS", "Motors ARMED - System in GUIDED/ARMED mode")
            await self._broadcast_status()
        elif norm_action in ("disarm", "disarm_drone"):
            was_airborne = bool(
                self.sim_telemetry is not None
                and getattr(self.sim_telemetry, "_altitude", 0.0) > 0.3
                and self.mission_state in (
                    MissionState.TAKEOFF,
                    MissionState.ENTERING,
                    MissionState.EXPLORING,
                    MissionState.SURVIVOR_DETECTED,
                    MissionState.EXITING,
                )
            )
            self._explicit_disarm = True
            self.sim_telemetry.disarm()
            if was_airborne:
                await self._log_event(
                    "CRITICAL",
                    "SAFETY",
                    "IN-FLIGHT DISARM requested while airborne — unverified motor cutoff hazard! Use Emergency Abort / controlled landing unless immediate rotor kill is required.",
                )
            if self.mission_state in (
                MissionState.TAKEOFF,
                MissionState.ENTERING,
                MissionState.EXPLORING,
                MissionState.SURVIVOR_DETECTED,
                MissionState.EXITING,
            ):
                await self._set_mission_state(MissionState.READY, "Motors explicitly disarmed", force=True)
            else:
                await self._broadcast_status()
            await self._log_event("WARNING", "MOTORS", "Motors DISARMED - Rotor spin halted")
        elif norm_action == "takeoff":
            alt = float(params.get("altitude", 2.5))
            await self._ensure_active_mission(initial_status=MissionState.TAKEOFF.value)
            if not await self._set_mission_state(MissionState.TAKEOFF, f"Climbing to target altitude {alt}m", ws=ws):
                return
            self._explicit_disarm = False
            self.is_connected = True
            self.mission_start_time = self.mission_start_time or time.time()
            self.sim_telemetry.takeoff(alt)
            await self._log_event("SUCCESS", "NAV", f"Autonomous Takeoff initiated to {alt}m")
        elif norm_action == "land":
            self.sim_telemetry.land()
            await self._log_event("WARNING", "NAV", "LAND mode commanded - Vehicle descending to touchdown")
            await self._broadcast_status()
        elif norm_action == "set_mode":
            mode = str(params.get("mode", "GUIDED")).upper()
            self.sim_telemetry.set_mode(mode)
            await self._log_event("INFO", "MODE", f"Flight Mode updated to {mode}")
            await self._broadcast_status()
        elif norm_action == "rtl":
            self.sim_telemetry.rtl()
            await self._log_event("WARNING", "NAV", "RTL (Return To Launch) commanded - returning to home coordinate (1.25, 1.25)")
            await self._broadcast_status()
        elif norm_action in ("pause", "pause_autonomy"):
            self.is_paused = True
            self.sim_telemetry._ground_speed = 0.0
            await self._log_event("WARNING", "MISSION", "Mission and trajectory PAUSED (Holding position)")
            await self._broadcast_status()
        elif norm_action in ("resume", "resume_autonomy"):
            self.is_paused = False
            await self._log_event("SUCCESS", "MISSION", "Mission RESUMED - Continuing autonomous search")
            await self._broadcast_status()
        elif norm_action == "start_mission":
            await self._start_mission(ws=ws)
        elif norm_action in ("abort_mission", "abort"):
            reason = params.get("reason", "Operator Emergency Abort")
            await self._abort_mission(reason)
        elif norm_action == "reset":
            await self._reset_mission()
        elif norm_action == "simulate_survivor":
            await self._inject_manual_survivor(params)
        elif norm_action == "write_waypoints":
            wp_list = params.get("waypoints", [])
            coords = []
            lat_base = 4.2501500
            lon_base = 5.8998500
            max_x = float(self.grid_mgr.grid_width_meters)
            max_y = float(self.grid_mgr.grid_height_meters)
            for idx, wp in enumerate(wp_list):
                if not isinstance(wp, dict):
                    await self._send_ws_error(ws, "INVALID_PLAN", f"Waypoint #{idx + 1} must be an object.", action=norm_action)
                    return
                x = wp.get("x", wp.get("local_x"))
                y = wp.get("y", wp.get("local_y"))
                if x is None or y is None:
                    lat = float(wp.get("lat", lat_base))
                    lon = float(wp.get("lon", lon_base))
                    x = round(1.25 + (lon - lon_base) / 0.00008, 2)
                    y = round(1.25 + (lat - lat_base) / 0.00008, 2)
                else:
                    x = round(float(x), 3)
                    y = round(float(y), 3)
                if not math.isfinite(x) or not math.isfinite(y):
                    await self._send_ws_error(ws, "NON_FINITE_NUMBER", f"Waypoint #{idx + 1} coordinates must be finite.", action=norm_action)
                    return
                x = max(0.2, min(max_x - 0.2, x))
                y = max(0.2, min(max_y - 0.2, y))
                coords.append((float(x), float(y)))
            self.stored_waypoints = wp_list
            self._latest_draft_plan = {"coord_frame": "map", "waypoints": wp_list}
            if coords and self.sim_telemetry is not None:
                self.sim_telemetry.set_waypoints(coords)
                path_payload = {
                    "type": "path_update",
                    "path": coords,
                    "frontiers": []
                }
                await self.queue.put_high(path_payload)
            await self._log_event("SUCCESS", "MAVLINK", f"Stored {len(wp_list)} draft Waypoints to FCU (SIMULATION session)")
        elif norm_action == "read_waypoints":
            wps_out = getattr(self, "stored_waypoints", [])
            if not wps_out:
                wps_out = [
                    {
                        "id": idx + 1,
                        "name": "HOME" if idx == 0 else f"WAYPOINT {idx}",
                        "command": "WAYPOINT" if idx > 0 else "TAKEOFF",
                        "lat": 4.25015 + (pt[1] - 1.25) * 0.00008,
                        "lon": 5.89985 + (pt[0] - 1.25) * 0.00008,
                        "alt": 2.5,
                        "frame": "Relative",
                        "p1": 0, "p2": 2, "p3": 0, "p4": 0
                    }
                    for idx, pt in enumerate(self.sim_telemetry.waypoints)
                ]
            wp_payload = {
                "type": "waypoints",
                "waypoints": wps_out
            }
            await self.queue.put_high(wp_payload)
            await self._log_event("INFO", "MAVLINK", f"Read {len(wps_out)} active Waypoints from FCU")
        elif norm_action == "calibrate_imu":
            try:
                self.calibration_mgr.start_session("ACCELEROMETER", is_hardware_connected=False)
                await self._log_event("INFO", "CALIB", "[SIMULATION] Accel / IMU 6-point calibration started. Level vehicle...")
                await asyncio.sleep(0.15)
                self.calibration_mgr.complete_session("ACCELEROMETER", result={"offsets": [0.02, -0.01, 9.81], "is_simulated": True})
                await self._log_event("SUCCESS", "CALIB", "[SIMULATION] IMU 6-point calibration complete (virtual only). Offsets: X:+0.02 Y:-0.01 Z:+9.81 m/s²")
            except CalibrationTransitionError as exc:
                await self._send_ws_error(ws, "INVALID_CALIBRATION_STATE", str(exc), action=norm_action)
        elif norm_action == "calibrate_compass":
            try:
                self.calibration_mgr.start_session("COMPASS", is_hardware_connected=False)
                await self._log_event("INFO", "CALIB", "[SIMULATION] Compass live calibration started. Rotate vehicle around all axes...")
                await asyncio.sleep(0.15)
                self.calibration_mgr.complete_session("COMPASS", result={"fitness_pct": 99.4, "offsets": [12.4, -4.2, 8.1], "is_simulated": True})
                await self._log_event("SUCCESS", "CALIB", "[SIMULATION] Compass calibration SUCCESS (virtual only; not indoor heading certification). Fitness: 99.4%, Offsets: [12.4, -4.2, 8.1]")
            except CalibrationTransitionError as exc:
                await self._send_ws_error(ws, "INVALID_CALIBRATION_STATE", str(exc), action=norm_action)
        elif norm_action == "calibrate_radio":
            try:
                self.calibration_mgr.start_session("RADIO", is_hardware_connected=False)
                await self._log_event("INFO", "RADIO", "[SIMULATION] Calibrating virtual RC/RF link channels...")
                await asyncio.sleep(0.15)
                self.calibration_mgr.complete_session("RADIO", result={"channels": 8, "is_simulated": True})
                await self._log_event("SUCCESS", "RADIO", "[SIMULATION] Radio Calibration Nominal (virtual only; 433 MHz SiK configured)")
            except CalibrationTransitionError as exc:
                await self._send_ws_error(ws, "INVALID_CALIBRATION_STATE", str(exc), action=norm_action)
        elif norm_action in ("calibrate_esc", "esc_calibration"):
            confirm_props = bool(params.get("confirm_props_removed", False))
            respect_protocol = bool(params.get("respect_protocol_block", False))
            esc_compat = evaluate_esc_compatibility(self.config)
            if not confirm_props:
                try:
                    self.calibration_mgr.start_session("ESC", confirm_props_removed=False, respect_esc_protocol=True)
                except CalibrationTransitionError:
                    pass
                await self._log_event("ERROR", "SAFETY", "ESC Calibration REJECTED: Propellers must be confirmed removed!")
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "error",
                    "error": "Safety Interlock: Propellers must be confirmed removed before starting ESC calibration.",
                    "progress": 0,
                    "protocol_compatible": esc_compat["pwm_endpoint_calib_applicable"],
                    "esc_protocol": esc_compat["esc_protocol"],
                })
            elif respect_protocol and not esc_compat["pwm_endpoint_calib_applicable"]:
                try:
                    self.calibration_mgr.start_session("ESC", confirm_props_removed=True, respect_esc_protocol=True)
                except CalibrationTransitionError:
                    pass
                await self._log_event("ERROR", "ESC", esc_compat["explanation"])
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "error",
                    "error": esc_compat["explanation"],
                    "progress": 0,
                    "protocol_compatible": False,
                    "esc_protocol": esc_compat["esc_protocol"],
                })
            else:
                try:
                    self.calibration_mgr.start_session("ESC", confirm_props_removed=True, respect_esc_protocol=False)
                except CalibrationTransitionError:
                    pass
                proto_warn = (
                    f"[SIMULATION ONLY] {esc_compat['explanation']}"
                    if not esc_compat["pwm_endpoint_calib_applicable"]
                    else "ESC Calibration sequence initialized."
                )
                await self._log_event("WARNING", "ESC", f"{proto_warn} Safety interlock cleared.")
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "step_1",
                    "step": 1,
                    "message": "FCU Armed for ESC Calibration (SIMULATION). Setting ESC_CALIBRATION=3...",
                    "progress": 25,
                    "is_simulation": True,
                    "esc_protocol": esc_compat["esc_protocol"],
                    "protocol_compatible": esc_compat["pwm_endpoint_calib_applicable"],
                })
                await asyncio.sleep(0.7)
                await self._log_event("INFO", "ESC", "[SIMULATION] Simulating Max Throttle (2000µs PWM)...")
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "step_2",
                    "step": 2,
                    "message": "[SIMULATION] Max Throttle (2000µs PWM) simulated. Awaiting virtual tones...",
                    "progress": 55,
                    "pwm": 2000,
                    "is_simulation": True,
                })
                await asyncio.sleep(1.0)
                await self._log_event("INFO", "ESC", "[SIMULATION] Simulating Min Throttle (1000µs PWM)...")
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "step_3",
                    "step": 3,
                    "message": "[SIMULATION] Min Throttle (1000µs PWM) simulated...",
                    "progress": 85,
                    "pwm": 1000,
                    "is_simulation": True,
                })
                await asyncio.sleep(0.8)
                try:
                    self.calibration_mgr.complete_session("ESC", result={"is_simulated": True, "esc_protocol": esc_compat["esc_protocol"]})
                except CalibrationTransitionError:
                    pass
                await self._log_event("SUCCESS", "ESC", "[SIMULATION] ESC Calibration sequence complete (virtual only; physical DShot600 ESCs unchanged).")
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "success",
                    "step": 4,
                    "message": "Simulated Calibration Successful! (Physical T-Motor F55A Pro III DShot600 ESCs untouched).",
                    "progress": 100,
                    "is_simulation": True,
                    "esc_protocol": esc_compat["esc_protocol"],
                    "protocol_compatible": esc_compat["pwm_endpoint_calib_applicable"],
                    "motors": [
                        {"id": 1, "status": "SIMULATED", "min_pwm": 1000, "max_pwm": 2000},
                        {"id": 2, "status": "SIMULATED", "min_pwm": 1000, "max_pwm": 2000},
                        {"id": 3, "status": "SIMULATED", "min_pwm": 1000, "max_pwm": 2000},
                        {"id": 4, "status": "SIMULATED", "min_pwm": 1000, "max_pwm": 2000}
                    ]
                })
        elif norm_action == "set_parameters":
            p_dict = params.get("parameters", {})
            await self._log_event("SUCCESS", "PARAMS", f"Updated {len(p_dict)} parameters in FCU Non-Volatile Memory (RAM/EEPROM)")
        elif norm_action == "get_parameters":
            params_payload = {
                "type": "parameters",
                "operating_profile": self.operating_profile,
                "is_simulation": True,
                "source": "SIMULATION_DEFAULTS",
                "parameters": {
                    "EK3_SRC1_POSXY": 3,
                    "EK3_SRC1_VELXY": 5,
                    "FS_THR_ENABLE": 1,
                    "FS_BATT_VOLT": 20.4,
                    "WPNAV_SPEED": 70,
                    "RTL_ALT": 250,
                    "PILOT_SPEED_UP": 250,
                    "BATT_CAPACITY": 10000,
                    "MOT_SPIN_ARM": 0.15,
                    "INS_GYRO_FILTER": 20,
                    "ATC_RAT_RLL_P": 0.135,
                    "ATC_RAT_RLL_I": 0.090,
                    "ATC_RAT_RLL_D": 0.0036,
                    "ATC_RAT_PIT_P": 0.135,
                    "ATC_RAT_PIT_I": 0.090,
                    "ATC_RAT_PIT_D": 0.0036
                }
            }
            await self.queue.put_high(params_payload)
            await self._log_event("INFO", "PARAMS", "Simulated FCU parameters loaded (SIMULATION profile)")
        elif norm_action in ("reboot_autopilot", "reboot_fcu"):
            await self._log_event("WARNING", "SYS", "MAVLink command PREFLIGHT_REBOOT_SHUTDOWN dispatched")
            await asyncio.sleep(0.5)
            await self._log_event("SUCCESS", "SYS", "Autopilot reboot complete. Bootloader nominal.")
            await self._connect_system()
        elif norm_action in ("drop_payload", "trigger_servo"):
            pin = params.get("pin", 9)
            pwm = params.get("pwm", 1900)
            await self._log_event("SUCCESS", "PAYLOAD", f"Servo channel {pin} triggered at {pwm}us: First-aid payload deployed!")
        elif norm_action == "set_speed":
            spd = float(params.get("speed", 0.7))
            self.sim_telemetry.speed_mps = spd
            await self._log_event("INFO", "NAV", f"Exploration cruising speed set to {spd} m/s")
        elif norm_action == "set_return_alt":
            alt = float(params.get("alt", 2.5))
            await self._log_event("INFO", "NAV", f"RTL return altitude configured to {alt} m")
        elif norm_action == "save_flight_modes":
            modes = params.get("modes", [])
            await self._log_event("SUCCESS", "FCU", f"Saved 6-position flight modes to EEPROM: {', '.join(modes)}")

    async def _handle_hardware_command(
        self,
        norm_action: str,
        params: dict,
        ws: Optional[web.WebSocketResponse] = None,
    ):
        """Handles operator commands strictly in HARDWARE profile (physical commands remain disabled unless authorized & connected)."""
        if norm_action in ("abort_mission", "abort"):
            reason = str(params.get("reason", "Operator Emergency Abort"))
            await self._abort_mission(reason)
            if not self.is_connected or not self.allow_physical_commands:
                notice = (
                    "Emergency abort updated GCS local state only; physical FCU/RF command NOT transmitted "
                    "(allow_physical_commands=false or hardware link disconnected)."
                )
                self._record_security_event("LOCAL_ABORT_ONLY_NO_PHYSICAL_TX", notice)
                await self._log_event("WARNING", "SAFETY", notice)
                await self.queue.put_high({
                    "type": "emergency_abort_notice",
                    "action": norm_action,
                    "local_gcs_aborted": True,
                    "physical_command_dispatched": False,
                    "allow_physical_commands": bool(self.allow_physical_commands),
                    "hardware_connected": bool(self.is_connected),
                    "reason": notice,
                })
            return
        if norm_action == "reset":
            await self._reset_mission()
            return

        if not self.is_connected or not self.allow_physical_commands:
            if not self.is_connected:
                err_msg = f"Command '{norm_action}' rejected in HARDWARE profile: Pixhawk 6C / 433 MHz SiK link DISCONNECTED."
            else:
                err_msg = f"Command '{norm_action}' rejected: Physical hardware command execution is disabled."
            self._record_security_event("UNAUTHORIZED_HARDWARE", err_msg)
            await self._log_event("ERROR", "COMM", err_msg)
            await self._send_ws_error(ws, "UNAUTHORIZED_HARDWARE", err_msg, action=norm_action)
            await self.queue.put_high({
                "type": "command_blocked",
                "action": norm_action,
                "reason": err_msg,
                "profile": self.operating_profile,
            })
            if norm_action in ("calibrate_esc", "esc_calibration"):
                await self.queue.put_high({
                    "type": "esc_calibration_status",
                    "status": "error",
                    "error": err_msg,
                    "progress": 0,
                })
            await self._broadcast_status()
            return

        if norm_action in ("calibrate_esc", "esc_calibration") and not bool(params.get("confirm_props_removed", False)):
            await self._log_event("ERROR", "SAFETY", "ESC Calibration REJECTED: Propellers must be confirmed removed!")
            await self.queue.put_high({
                "type": "esc_calibration_status",
                "status": "error",
                "error": "Safety Interlock: Propellers must be confirmed removed before starting ESC calibration.",
                "progress": 0,
            })
        else:
            if getattr(self, "rf_bridge", None) is not None and norm_action not in ("set_slam_mode",):
                self.rf_bridge.send_command(norm_action, params)
                self.rf_bridge.flush_tx()
            await self._log_event("INFO", "HARDWARE", f"Dispatched '{norm_action}' to hardware command bridge.")
            await self._broadcast_status()

    def ingest_hardware_telemetry(self, telem_payload: Dict[str, Any]) -> bool:
        """Accepts validated real hardware telemetry ONLY in HARDWARE profile (rejects simulated/invalid payloads)."""
        if not isinstance(telem_payload, dict) or self.allow_simulation_data or bool(telem_payload.get("is_simulation", False)):
            self._record_security_event("ISOLATION_VIOLATION", "Rejected simulated telemetry in hardware health path")
            return False
        ok, err = self.health_registry.update_pixhawk_and_pm02(telem_payload, is_simulation_profile=False)
        if not ok:
            self._record_security_event("INVALID_HARDWARE_TELEMETRY", err or "Invalid hardware telemetry")
            return False
        self._last_hw_telemetry_time = self.health_registry.subsystems["pixhawk_6c"].last_valid_update or time.time()
        self._latest_telemetry_dict = dict(telem_payload)
        if "armed" in telem_payload:
            self._hw_armed = bool(telem_payload["armed"])
        if "flight_mode" in telem_payload:
            self._hw_flight_mode = str(telem_payload["flight_mode"])
        if self.current_mission_id:
            try:
                loop = asyncio.get_running_loop()
                loop.create_task(
                    self.mission_db.async_call(
                        self.mission_db.record_telemetry_dict,
                        self.current_mission_id,
                        dict(telem_payload),
                        operating_profile="HARDWARE",
                        is_simulation=False,
                    )
                )
            except RuntimeError:
                self.mission_db.record_telemetry_dict(
                    self.current_mission_id,
                    dict(telem_payload),
                    operating_profile="HARDWARE",
                    is_simulation=False,
                )
        return True

    def ingest_hardware_map(self, map_payload: Dict[str, Any]) -> bool:
        """Validates and timestamps incoming hardware occupancy map updates in HARDWARE mode."""
        if not isinstance(map_payload, dict) or self.allow_simulation_data or bool(map_payload.get("is_simulation", False)):
            self._record_security_event("ISOLATION_VIOLATION", "Rejected simulated map in hardware path")
            return False
        width = map_payload.get("width")
        height = map_payload.get("height")
        res = map_payload.get("resolution")
        if (
            isinstance(width, bool) or not isinstance(width, int) or width <= 0
            or isinstance(height, bool) or not isinstance(height, int) or height <= 0
            or isinstance(res, bool) or not isinstance(res, (int, float)) or not math.isfinite(float(res)) or float(res) <= 0
        ):
            self._record_security_event("INVALID_HARDWARE_MAP", "Invalid hardware map dimensions or resolution")
            return False
        now = time.time()
        self._last_hw_map_time = now
        self.health_registry.update_optional_sensor("lidar", active=True, is_simulation_profile=False, data_source="ROS2_MAP")
        if self.current_mission_id:
            snap = dict(map_payload)
            snap["mission_id"] = self.current_mission_id
            self._latest_map_snapshot = snap
        return True

    def ingest_hardware_thermal(self, thermal_payload: Dict[str, Any]) -> bool:
        """Validates 32x24 MLX90640 hardware thermal matrix and updates thermal health timestamp."""
        if not isinstance(thermal_payload, dict) or self.allow_simulation_data or bool(thermal_payload.get("is_simulation", False)):
            self._record_security_event("ISOLATION_VIOLATION", "Rejected simulated thermal data in hardware path")
            return False
        ok, err = self.health_registry.update_thermal(thermal_payload, is_simulation_profile=False)
        if not ok:
            self._record_security_event("INVALID_THERMAL_PAYLOAD", err or "Invalid MLX90640 thermal payload")
            return False
        self._last_hw_thermal_time = self.health_registry.subsystems["mlx90640_thermal"].last_valid_update or time.time()
        return True

    def _on_rf_telemetry_frame(self, telem_dict: Dict[str, Any]) -> bool:
        """Routes validated SiK RF telemetry into hardware health/timestamps when in HARDWARE profile."""
        if self.allow_simulation_data:
            return False
        if not isinstance(telem_dict, dict):
            return False
        bridge = getattr(self, "rf_bridge", None)
        is_sim = bool(bridge.is_virtual) if bridge is not None else False
        return self.ingest_hardware_telemetry({**telem_dict, "is_simulation": is_sim, "data_source": "SIK_RF"})

    def _on_rf_survivor_frame(self, raw_surv: Dict[str, Any]) -> bool:
        """Routes validated decoded SiK RF survivor frames through unified GCS survivor ingestion."""
        return self.ingest_survivor_observation(raw_surv, source_channel="SIK_RF")

    def ingest_survivor_observation(self, surv_payload: Dict[str, Any], *, source_channel: str = "API") -> bool:
        """Unified validated ingestion route for ROS 2, SiK RF, and simulation survivor records."""
        accepted, payload, _is_new, err = self.survivor_engine.ingest_observation(
            surv_payload,
            operating_profile=self.operating_profile,
            source_channel=source_channel,
        )
        if not accepted or payload is None:
            if err:
                code = (
                    "ISOLATION_VIOLATION"
                    if "SIMULATION" in err.upper() or "SIMULATED" in err.upper()
                    else ("UNVERIFIED_THERMAL_SURVIVOR" if "THERMAL" in err.upper() else "INVALID_SURVIVOR_PAYLOAD")
                )
                self._record_security_event(code, err)
            return False

        if not self.allow_simulation_data:
            self._last_hw_survivor_time = time.time()

        pdict = payload.to_dict()
        try:
            loop = asyncio.get_running_loop()
            loop.create_task(self.queue.put_high(pdict))
            if self.current_mission_id:
                loop.create_task(
                    self.mission_db.async_call(
                        self.mission_db.upsert_survivor,
                        self.current_mission_id,
                        pdict,
                        operating_profile=self.operating_profile,
                        is_simulation=bool(self.allow_simulation_data),
                    )
                )
        except RuntimeError:
            if self.current_mission_id:
                self.mission_db.upsert_survivor(
                    self.current_mission_id,
                    pdict,
                    operating_profile=self.operating_profile,
                    is_simulation=bool(self.allow_simulation_data),
                )
        return True

    def ingest_hardware_survivor(self, surv_payload: Dict[str, Any]) -> bool:
        """Routes incoming HARDWARE survivor messages through the unified SurvivorEngine registry."""
        if self.allow_simulation_data:
            self._record_security_event("ISOLATION_VIOLATION", "Rejected hardware survivor ingestion in SIMULATION mode")
            return False
        return self.ingest_survivor_observation(surv_payload, source_channel="ROS2")

    def ingest_hailo_status(self, hailo_payload: Dict[str, Any]) -> bool:
        """Records validated Hailo-8L NPU status in HardwareHealthRegistry."""
        ok, err = self.health_registry.update_hailo_status(
            hailo_payload,
            is_simulation_profile=self.allow_simulation_data,
        )
        if not ok:
            self._record_security_event("INVALID_HAILO_STATUS", err or "Rejected Hailo status payload")
            return False
        return True

    def _init_rf_subsystem(self) -> None:
        """Initializes profile-isolated RF transport, bridge, and simulator/serial modem."""
        radio_cfg = self.config.hardware.radio
        rf_transport_cfg = SerialTransportConfig(
            port=radio_cfg.serial_port,
            linux_port=radio_cfg.linux_serial_port,
            baud=radio_cfg.baud,
            frequency_mhz=radio_cfg.frequency_mhz,
            tx_power_mw=radio_cfg.tx_power_mw,
            air_data_rate_kbps=getattr(radio_cfg, "air_data_rate_kbps", 64),
            link_timeout_s=getattr(radio_cfg, "link_timeout_seconds", 2.5),
            reconnect_interval_s=getattr(radio_cfg, "reconnect_interval_seconds", 1.0),
            cmd_ack_timeout_s=getattr(radio_cfg, "cmd_ack_timeout_seconds", 1.5),
            allow_video_over_rf=False,
            is_virtual=self.allow_simulation_data,
        )
        if self.allow_simulation_data:
            self.radio: RadioInterface = SimulatedRadioLink(
                frequency_mhz=radio_cfg.frequency_mhz,
                tx_power_mw=radio_cfg.tx_power_mw,
            )
            rf_ground, rf_air, rf_chan = create_virtual_serial_pair(
                delay_ms=0.0,
                jitter_ms=0.0,
                drop_probability=0.0,
                corrupt_probability=0.0,
            )
            self.rf_channel = rf_chan
            self.rf_ground_transport = rf_ground
            self.rf_bridge = GroundSerialToWebSocketBridge(
                rf_ground,
                message_queue=self.queue,
                config=rf_transport_cfg,
                survivor_callback=self._on_rf_survivor_frame,
                operating_profile=self.operating_profile,
                telemetry_callback=self._on_rf_telemetry_frame,
            )
            self.rf_airside: Optional[SimulatedAirsideRFNode] = SimulatedAirsideRFNode(rf_air)
            self.sim_telemetry: Optional[SimulatedTelemetryProvider] = SimulatedTelemetryProvider()
            self.sim_map: Optional[SimulatedMapProvider] = SimulatedMapProvider(
                width_meters=self.config.map.grid_width_meters,
                height_meters=self.config.map.grid_height_meters,
            )
            self.sim_video: Optional[DualSimulatedVideoGenerator] = DualSimulatedVideoGenerator()
        else:
            rf_ground = PhysicalSerialTransport(rf_transport_cfg)
            self.rf_channel = None
            self.rf_ground_transport = rf_ground
            self.rf_bridge = GroundSerialToWebSocketBridge(
                rf_ground,
                message_queue=self.queue,
                config=rf_transport_cfg,
                survivor_callback=self._on_rf_survivor_frame,
                operating_profile=self.operating_profile,
                telemetry_callback=self._on_rf_telemetry_frame,
            )
            self.rf_airside = None
            self.radio = SerialRadioLink(
                port=rf_ground.configured_port,
                baud=radio_cfg.baud,
                radio_type=f"SIK_{radio_cfg.frequency_mhz}MHZ_{radio_cfg.tx_power_mw}MW",
                frequency_mhz=radio_cfg.frequency_mhz,
                tx_power_mw=radio_cfg.tx_power_mw,
                transport=rf_ground,
            )
            self.sim_telemetry = None
            self.sim_map = None
            self.sim_video = None

    def _build_radio_status_snapshot(self):
        """Combines modem status, SiK bridge diagnostics, and PriorityMessageQueue health."""
        rf = self.radio.get_status_payload()
        rf.operating_profile = self.operating_profile
        q_metrics = self.queue.get_metrics()
        if getattr(self, "rf_bridge", None) is not None:
            bridge_rf = self.rf_bridge.get_radio_status()
            rf.is_virtual = bridge_rf.is_virtual
            rf.transport_mode = bridge_rf.transport_mode
            rf.configured_port = bridge_rf.configured_port or rf.configured_port
            rf.corrupt_packets = bridge_rf.corrupt_packets
            rf.packets_lost = bridge_rf.packets_lost
            rf.duplicate_packets = bridge_rf.duplicate_packets
            rf.out_of_order_packets = bridge_rf.out_of_order_packets
            rf.reconnect_attempts = bridge_rf.reconnect_attempts
            rf.rejected_video_packets = bridge_rf.rejected_video_packets
            rf.pending_acks = bridge_rf.pending_acks
            rf.simulated_throughput_bps = bridge_rf.simulated_throughput_bps if bridge_rf.is_virtual else 0.0
            rf.last_error = bridge_rf.last_error or rf.last_error
            rf.data_stale = bridge_rf.data_stale
            rf.video_over_rf_supported = False
            rf.dropped_packets = bridge_rf.dropped_packets + int(q_metrics.get("dropped_non_video", 0))
            rf.rf_dropped_tx_packets = bridge_rf.dropped_packets
            rf.ws_dropped_video_frames = int(q_metrics.get("dropped_frames_count", 0))
            rf.critical_delivery_failures = (
                int(q_metrics.get("critical_delivery_failures", 0))
                + getattr(self.rf_bridge, "critical_tx_failures", 0)
            )
            rf.queue_dropped_by_category = {
                "ws": q_metrics.get("dropped_by_category", {}),
                "rf_tx": dict(getattr(self.rf_bridge, "dropped_tx_by_category", {})),
            }
            rf.queue_depth = bridge_rf.queue_depth + int(q_metrics.get("total_queued", 0))
            if bridge_rf.packets_received > 0 or bridge_rf.link_state in ("LINK_LOST", "RECONNECTING"):
                rf.packets_received = max(rf.packets_received, bridge_rf.packets_received)
                rf.link_state = bridge_rf.link_state
                if not self.allow_simulation_data:
                    rf.connected = bridge_rf.connected
                    rf.signal_quality = bridge_rf.signal_quality
                    rf.rssi_dbm = bridge_rf.rssi_dbm
                    rf.latency_ms = bridge_rf.latency_ms
                    rf.packet_loss_pct = bridge_rf.packet_loss_pct
                    rf.last_packet_timestamp = bridge_rf.last_packet_timestamp
        else:
            rf.dropped_packets = int(q_metrics.get("dropped_non_video", 0))
            rf.ws_dropped_video_frames = int(q_metrics.get("dropped_frames_count", 0))
            rf.critical_delivery_failures = int(q_metrics.get("critical_delivery_failures", 0))
            rf.queue_dropped_by_category = {"ws": q_metrics.get("dropped_by_category", {})}
            rf.queue_depth = int(q_metrics.get("total_queued", 0))
        return rf

    async def switch_profile(self, new_profile: str) -> bool:
        """Switches operating profile while strictly clearing stale simulated or hardware state."""
        target = str(new_profile or "").upper().strip()
        if target not in ("SIMULATION", "HARDWARE"):
            return False

        if self.current_mission_id:
            await self.mission_db.async_call(self.mission_db.finalize_mission_summary, self.current_mission_id)
            self.current_mission_id = None
            self._latest_map_snapshot = None

        # Stop any active simulation loops and tear down simulation/SITL providers
        if getattr(self, "ros2_manager", None) is not None:
            try:
                self.ros2_manager.stop()
            except Exception:
                pass
        if getattr(self, "sitl_provider", None) is not None:
            self.sitl_provider.stop()
            self.sitl_provider.clear_state()
        if self.sim_telemetry:
            self.sim_telemetry.stop()
            self.sim_telemetry.reset()
        if self.sim_map:
            self.sim_map.stop()
            self.sim_map.reset()
        if getattr(self, "rf_channel", None) is not None:
            self.rf_channel.set_link_down(True)
        if getattr(self, "ros2_manager", None) is not None:
            try:
                self.ros2_manager.stop()
            except Exception:
                pass
        if getattr(self, "sitl_provider", None) is not None:
            try:
                self.sitl_provider.stop()
            except Exception:
                pass
        if getattr(self, "rf_ground_transport", None) is not None:
            self.rf_ground_transport.close()
        await self.radio.disconnect()

        # Clear stale session/survivor/hardware state
        self.survivor_engine.reset()
        self._detected_targets.clear()
        self.stored_waypoints.clear()
        self.mission_start_time = None
        self.elapsed_time_str = "00:00"
        self.is_paused = False
        self._explicit_disarm = False
        self._hw_armed = False
        self._hw_flight_mode = "UNKNOWN"
        self._last_hw_telemetry_time = 0.0
        self._last_hw_map_time = 0.0
        self._last_hw_thermal_time = 0.0
        self._last_hw_survivor_time = 0.0
        self.is_connected = False

        self.config.general.mode = target
        if target == "HARDWARE":
            self.config.simulation.telemetry_source = "INTERNAL_SIMULATION"
            self._auxiliary_ros_mapping = False
        self.config_mgr.validate_or_raise(self.config)
        self.operating_profile = self.config.active_profile_name
        self.is_hardware_mode = self.config.is_hardware_mode
        self.allow_simulation_data = (
            (not self.is_hardware_mode)
            and self.config.active_profile.allow_simulation_data
        )
        self.telemetry_source = "INTERNAL_SIMULATION" if self.allow_simulation_data else "PHYSICAL_HARDWARE"
        self.slam_mode = "SIMULATION" if self.allow_simulation_data else "REALTIME"
        if getattr(self, "ros2_manager", None) is not None:
            self.ros2_manager.clear_state()
        self.health_registry.reset(self.operating_profile)
        self.calibration_mgr.set_operating_profile(self.operating_profile, self.config)
        self._latest_telemetry_dict = None
        self._active_failsafes.clear()
        self._last_readiness_signature = None

        self._init_rf_subsystem()
        if self.allow_simulation_data:
            await self._set_mission_state(MissionState.READY, f"Switched profile to {target}", force=True)
        else:
            await self._set_mission_state(MissionState.IDLE, f"Switched profile to {target}", force=True)

        await self.queue.put_normal(self._build_system_health_payload().to_dict())
        await self.queue.put_normal(self._build_radio_status_snapshot().to_dict())
        return True

    async def _broadcast_status(self):
        """Broadcasts immediate mission and arming status snapshot."""
        st = MissionStatusPayload(
            state=self.mission_state.value,
            elapsed_time=self.elapsed_time_str,
            progress=self._calculate_progress(),
            survivor_count=self.survivor_engine.survivor_count,
            armed=self._is_armed(),
            is_simulation=(self.allow_simulation_data and self.slam_mode == "SIMULATION"),
            slam_mode=self.slam_mode,
        )
        await self.queue.put_high(st.to_dict())

    async def _connect_system(self):
        if not self.allow_simulation_data:
            connected = await self.radio.connect()
            self.is_connected = bool(connected)
            if connected:
                await self._log_event("SUCCESS", "COMM", "Connected to 433 MHz SiK telemetry radio.")
                await self._set_mission_state(MissionState.SYSTEM_CHECK, "Verifying hardware sensors", force=True)
            else:
                await self._set_mission_state(MissionState.IDLE, "Hardware link disconnected", force=True)
                await self._log_event("WARNING", "COMM", "433 MHz SiK telemetry radio unavailable — reporting DISCONNECTED.")
            await self.queue.put_normal(self._build_system_health_payload().to_dict())
            return

        self.is_connected = True
        if getattr(self, "rf_channel", None) is not None:
            self.rf_channel.set_link_down(False)
        if getattr(self, "ros2_manager", None) is not None:
            try:
                self.ros2_manager.stop()
            except Exception:
                pass
        if getattr(self, "sitl_provider", None) is not None:
            try:
                self.sitl_provider.stop()
            except Exception:
                pass
        if getattr(self, "rf_ground_transport", None) is not None:
            self.rf_ground_transport.open()
        await self.radio.connect()
        if self.sim_telemetry:
            self.sim_telemetry.start()
        if self.sim_map:
            self.sim_map.start()

        await self._log_event("SUCCESS", "COMM", "Connected to simulated drone over RF link")
        await self._set_mission_state(MissionState.SYSTEM_CHECK, "Verifying sensor and estimator health", force=True)

        # Advance to READY after 1 sec check
        await asyncio.sleep(1.0)
        await self._set_mission_state(MissionState.READY, "Pre-flight checks nominal: Ready to launch", force=True)

    async def _disconnect_system(self):
        self.is_connected = False
        if getattr(self, "rf_channel", None) is not None:
            self.rf_channel.set_link_down(True)
        await self.radio.disconnect()
        if self.sim_telemetry:
            self.sim_telemetry.stop()
        if self.sim_map:
            self.sim_map.stop()
        await self._set_mission_state(MissionState.IDLE, "Disconnected from drone", force=True)
        await self._log_event("WARNING", "COMM", "RADIO LINK LOST: System disconnected")

    async def _ensure_active_mission(
        self,
        mission_name: Optional[str] = None,
        initial_status: Optional[str] = None,
    ) -> str:
        if self.current_mission_id:
            existing = await self.mission_db.async_call(self.mission_db.get_mission, self.current_mission_id)
            if existing and existing.get("status") not in ("MISSION_COMPLETE", "ABORTED", "INCOMPLETE_INTERRUPTED"):
                return self.current_mission_id
        mid = await self.mission_db.async_call(
            self.mission_db.start_mission,
            mission_name=mission_name,
            operating_profile=self.operating_profile,
            status=initial_status or self.mission_state.value,
            slam_mode=self.slam_mode,
            operation_mode=self.competition_guard.operation_mode,
            grid_metadata=self.get_grid_config_dict(),
            competition_timer=self.competition_timer.to_dict(),
        )
        self.current_mission_id = mid
        self._latest_map_snapshot = None
        self._competition_evidence = None
        return mid

    async def _start_mission(self, ws: Optional[web.WebSocketResponse] = None):
        if not self.allow_simulation_data:
            if not self.is_connected:
                await self._log_event("ERROR", "MISSION", "Cannot start mission in HARDWARE profile while DISCONNECTED.")
                return
            self.competition_timer.reset()
            self.competition_timer.start_setup()
            self.competition_timer.record_takeoff()
            self.competition_grid.reset()
            self.penalty_tracker.reset()
            self._manual_intervention_count = 0
            await self._ensure_active_mission(initial_status=MissionState.TAKEOFF.value)
            if not await self._set_mission_state(MissionState.TAKEOFF, "Hardware mission initiated", ws=ws):
                return
            self.mission_start_time = self.competition_timer.takeoff_epoch or time.time()
            self.is_paused = False
            return

        self.competition_timer.reset()
        self.competition_timer.start_setup()
        self.competition_timer.record_takeoff()
        self.competition_grid.reset()
        self.penalty_tracker.reset()
        self._manual_intervention_count = 0
        await self._ensure_active_mission(initial_status=MissionState.TAKEOFF.value)
        if not await self._set_mission_state(MissionState.TAKEOFF, "Autonomous takeoff initiated", ws=ws):
            return
        self._explicit_disarm = False
        self.is_connected = True
        if self.telemetry_source == "INTERNAL_SIMULATION":
            if self.sim_telemetry:
                self.sim_telemetry.start()
            if self.sim_map:
                self.sim_map.start()
            await self._log_event("SUCCESS", "MISSION", "Autonomous search and mapping mission started (30-min flight timer active)")
        else:
            await self._log_event("INFO", "MISSION", f"External SITL telemetry logging started ({self.sitl_provider.endpoint}, read-only)")
        self.mission_start_time = self.competition_timer.takeoff_epoch or time.time()
        self.is_paused = False

    async def _abort_mission(self, reason: str):
        mid = self.current_mission_id
        await self._set_mission_state(MissionState.ABORTED, f"EMERGENCY ABORT: {reason}")
        if mid:
            await self.mission_db.async_call(
                self.mission_db.record_failsafe_event,
                mid,
                "MISSION_ABORT",
                "CRITICAL",
                str(reason),
                {"operating_profile": self.operating_profile},
            )
        await self._log_event("CRITICAL", "SAFETY", f"EMERGENCY ABORT EXECUTED: {reason}")

    async def _reset_mission(self):
        if self.current_mission_id:
            await self.mission_db.async_call(self.mission_db.finalize_mission_summary, self.current_mission_id)
            self.current_mission_id = None
            self._latest_map_snapshot = None
        self._explicit_disarm = False
        if self.allow_simulation_data and self.telemetry_source == "INTERNAL_SIMULATION":
            if self.sim_telemetry:
                self.sim_telemetry.reset()
            if self.sim_map:
                self.sim_map.reset()
                self.sim_map.update_drone_pose(
                    self.grid_mgr.launch_zone_center[0],
                    self.grid_mgr.launch_zone_center[1],
                    0.0,
                )
        elif self.allow_simulation_data and self.telemetry_source == "EXTERNAL_SITL":
            self.sitl_provider.clear_state()
        elif self.allow_simulation_data and self.telemetry_source == "MOCK_ROS_INTERFACE":
            self.ros2_manager.clear_state()
        self.survivor_engine.reset()
        self.competition_grid.reset()
        self.competition_timer.reset()
        self.penalty_tracker.reset()
        self._competition_evidence = None
        self._manual_intervention_count = 0
        self._detected_targets.clear()
        self.mission_start_time = None
        self.elapsed_time_str = "00:00"
        self.is_paused = False
        next_state = MissionState.READY if self.allow_simulation_data else MissionState.IDLE
        await self._set_mission_state(next_state, "Mission reset", force=True)
        await self._log_event("INFO", "MISSION", "System reset to initial state")

    async def _inject_manual_survivor(self, params: dict):
        if not self.allow_simulation_data or self.sim_telemetry is None:
            return
        mid = await self._ensure_active_mission(
            mission_name="Simulated Detection Session",
            initial_status=self.mission_state.value if self.mission_state != MissionState.READY else "ACTIVE",
        )
        x = float(params.get("x", self.sim_telemetry._x))
        y = float(params.get("y", self.sim_telemetry._y))
        conf = float(params.get("confidence", 0.94))
        source = str(params.get("source", "MANUAL_SIM")).upper()
        payload, is_new = self.survivor_engine.process_detection(x, y, conf, source)
        await self.mission_db.async_call(
            self.mission_db.upsert_survivor,
            mid,
            payload.to_dict(),
            operating_profile=self.operating_profile,
            is_simulation=True,
        )
        if is_new:
            await self.queue.put_high(payload.to_dict())
            await self._log_event("SUCCESS", "SURVIVOR", f"Survivor {payload.id} detected at Grid {payload.grid_cell} (Confidence: {int(conf*100)}%)")

    async def _set_mission_state(
        self,
        new_state: MissionState,
        reason: str = "",
        force: bool = False,
        ws: Optional[web.WebSocketResponse] = None,
    ) -> bool:
        old_state = self.mission_state
        if not force and new_state != old_state:
            allowed = VALID_TRANSITIONS.get(old_state, set())
            if new_state != MissionState.ABORTED and new_state not in allowed:
                msg = f"Invalid state transition rejected: {old_state.value} -> {new_state.value}"
                self._record_security_event("INVALID_STATE_TRANSITION", msg)
                await self._log_event("WARNING", "MISSION", msg)
                await self._send_ws_error(ws, "INVALID_STATE_TRANSITION", msg)
                return False

        self.mission_state = new_state
        if self.allow_simulation_data and self.sim_telemetry is not None:
            self.sim_telemetry.set_mission_state(new_state)

        if new_state in (
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        ) and not self.current_mission_id:
            await self._ensure_active_mission(initial_status=new_state.value)

        if self.current_mission_id:
            mid = self.current_mission_id
            await self.mission_db.async_call(
                self.mission_db.update_mission_status, mid, new_state.value, slam_mode=self.slam_mode
            )
            if new_state in (MissionState.MISSION_COMPLETE, MissionState.ABORTED):
                if new_state == MissionState.MISSION_COMPLETE:
                    if self.competition_timer.takeoff_epoch is not None and not self.competition_timer.autonomous_exit_completed:
                        self.competition_timer.record_autonomous_exit()
                else:
                    self.competition_timer.record_termination(new_state.value)
                await self._freeze_and_persist_evidence(f"MISSION_{new_state.value}")
                if self._latest_map_snapshot and str(self._latest_map_snapshot.get("mission_id")) == str(mid):
                    await self.mission_db.async_call(
                        self.mission_db.save_occupancy_map, mid, self._latest_map_snapshot, is_final=True
                    )
                await self.mission_db.async_call(
                    self.mission_db.finalize_mission_summary, mid, final_status=new_state.value
                )

        st = MissionStatusPayload(
            state=new_state.value,
            elapsed_time=self.elapsed_time_str,
            progress=self._calculate_progress(),
            survivor_count=self.survivor_engine.survivor_count,
            armed=self._is_armed(),
            is_simulation=(self.allow_simulation_data and self.slam_mode == "SIMULATION"),
            slam_mode=self.slam_mode,
        )
        await self.queue.put_high(st.to_dict())
        if reason:
            await self._log_event("INFO", "MISSION", f"State: {new_state.value} ({reason})")
        return True

    def _calculate_progress(self) -> float:
        prog_map = {
            MissionState.IDLE: 0.0,
            MissionState.SYSTEM_CHECK: 0.05,
            MissionState.READY: 0.10,
            MissionState.TAKEOFF: 0.15,
            MissionState.ENTERING: 0.25,
            MissionState.EXPLORING: 0.55,
            MissionState.SURVIVOR_DETECTED: 0.70,
            MissionState.EXITING: 0.90,
            MissionState.MISSION_COMPLETE: 1.0,
            MissionState.ABORTED: 0.0,
        }
        return prog_map.get(self.mission_state, 0.0)

    async def _log_event(self, level: str, category: str, message: str):
        evt = EventPayload(
            timestamp=time.strftime("%H:%M:%S"),
            level=level,
            category=category,
            message=message,
        )
        await self.queue.put_high(evt.to_dict())
        await self.mission_db.async_call(
            self.mission_db.record_event_dict,
            self.current_mission_id,
            level,
            category,
            message,
        )

    async def _telemetry_loop(self):
        """10 Hz Telemetry & SLAM Map Kinematics update loop (INTERNAL_SIMULATION vs EXTERNAL_SITL)."""
        while True:
            try:
                if self.allow_simulation_data and self.telemetry_source == "EXTERNAL_SITL":
                    if not self.is_paused:
                        for ev in self.sitl_provider.drain_events(25):
                            if ev.get("type") == "STATUSTEXT":
                                await self._log_event("INFO", "MAVLINK", f"[SITL] {ev.get('info', '')}")
                        sitl_snap = self.sitl_provider.get_snapshot()
                        telem_dict = dict(sitl_snap["telemetry"])
                        telem_dict["type"] = "telemetry"
                        self._latest_telemetry_dict = telem_dict
                        self.health_registry.update_pixhawk_and_pm02(telem_dict, is_simulation_profile=True)
                        await self.queue.put_normal(telem_dict)
                        if self.current_mission_id and sitl_snap.get("packets_received", 0) > 0:
                            await self.mission_db.async_call(
                                self.mission_db.record_telemetry_dict,
                                self.current_mission_id,
                                telem_dict,
                                operating_profile=self.operating_profile,
                                is_simulation=True,
                            )
                elif (
                    self.allow_simulation_data
                    and self.telemetry_source == "INTERNAL_SIMULATION"
                    and self.sim_telemetry is not None
                    and self.sim_map is not None
                    and self.sim_video is not None
                    and self.is_connected
                    and not self.is_paused
                ):
                    # Advance simulated physics
                    self.sim_telemetry._step_physics()
                    x, y, yaw = self.sim_telemetry.get_current_pose()
                    alt = self.sim_telemetry._altitude

                    # Update RF distance & path loss relative to Launch Area
                    lz_cx, lz_cy = self.grid_mgr.launch_zone_center
                    dist_to_base = ((x - lz_cx)**2 + (y - lz_cy)**2)**0.5
                    self.radio.update_drone_distance(dist_to_base)
                    self.radio.record_incoming_packet()

                    # Check competition boundary / geofence (launch zone exempt during pre-entry / exit)
                    if (
                        self.sim_telemetry._armed
                        and not self.grid_mgr.is_in_arena_bounds(x, y)
                        and not self.grid_mgr.is_in_launch_zone(x, y)
                    ):
                        if not self._was_in_geofence_breach and (time.time() - self._last_geofence_breach_logged) > 5.0:
                            self._was_in_geofence_breach = True
                            self._last_geofence_breach_logged = time.time()
                            evt = self.penalty_tracker.record("GEOFENCE_BREACH", reason=f"Pose ({x:.2f}, {y:.2f}) exited arena boundary")
                            if self.current_mission_id:
                                await self.mission_db.async_call(self.mission_db.record_penalty_event, self.current_mission_id, evt)
                    else:
                        self._was_in_geofence_breach = False

                    # Update SLAM Map
                    self.sim_map.update_drone_pose(x, y, yaw)

                    # Check for survivor proximity
                    target_in_view = None
                    for t in self._sim_targets:
                        dist = ((t["x"] - x)**2 + (t["y"] - y)**2)**0.5
                        if dist <= t["radius"]:
                            target_in_view = t
                            if t["id"] not in self._detected_targets:
                                self._detected_targets.add(t["id"])
                                surv_payload, is_new = self.survivor_engine.process_detection(
                                    t["x"], t["y"], t["conf"], t["source"], survivor_id_hint=t["id"]
                                )
                                if self.current_mission_id:
                                    await self.mission_db.async_call(
                                        self.mission_db.upsert_survivor,
                                        self.current_mission_id,
                                        surv_payload.to_dict(),
                                        operating_profile=self.operating_profile,
                                        is_simulation=True,
                                    )
                                if is_new:
                                    await self.queue.put_high(surv_payload.to_dict())
                                    await self._log_event(
                                        "SUCCESS", "SURVIVOR",
                                        f"AUTONOMOUS TARGET {surv_payload.id} LOCALISED at Grid {surv_payload.grid_cell} ({surv_payload.source} CONF: {int(t['conf']*100)}%)"
                                    )
                                    if self.mission_state == MissionState.EXPLORING:
                                        await self._set_mission_state(MissionState.SURVIVOR_DETECTED, f"Target {surv_payload.id} in view")
                                        # Track scheduled task so shutdown cancels/awaits cleanly
                                        self._tasks = [t for t in self._tasks if not t.done()]
                                        self._tasks.append(asyncio.create_task(self._resume_exploring_after_delay(2.5)))

                    # Update video viewpoint
                    self.sim_video.update_pose(x, y, yaw, alt, target_in_view)

                    # Check state progression (never override explicit DISARM, RTL, or LAND)
                    if (
                        self.sim_telemetry._armed
                        and not self._explicit_disarm
                        and self.sim_telemetry._flight_mode not in ("RTL", "LAND", "DISARMED", "EMERGENCY_HOLD", "LANDED")
                    ):
                        if self.mission_state == MissionState.TAKEOFF and alt >= 1.1:
                            await self._set_mission_state(MissionState.ENTERING, "Cruising altitude reached; entering A1")
                        elif self.mission_state == MissionState.ENTERING and y >= 0.4:
                            await self._set_mission_state(MissionState.EXPLORING, "Inside 15m x 15m indoor search arena")
                        elif self.mission_state == MissionState.EXPLORING and self.sim_telemetry.is_at_exit():
                            self.competition_timer.record_autonomous_exit()
                            await self._set_mission_state(MissionState.EXITING, "Autonomously exited via designated A1 access point")
                        elif self.mission_state == MissionState.EXITING and alt <= 0.15:
                            await self._set_mission_state(MissionState.MISSION_COMPLETE, "Safely landed in external launch/recovery area")

                    # Build & enqueue Telemetry payload (routed via Virtual SiK Serial RF Bridge)
                    telem = TelemetryPayload(
                        timestamp=time.time(),
                        x=round(x, 2),
                        y=round(y, 2),
                        z=round(alt, 2),
                        altitude=round(alt, 2),
                        heading=round(yaw, 1),
                        velocity=round(self.sim_telemetry._ground_speed, 2),
                        roll=round(self.sim_telemetry._roll, 1),
                        pitch=round(self.sim_telemetry._pitch, 1),
                        yaw=round(yaw, 1),
                        battery_v=round(self.sim_telemetry._battery_v, 2),
                        battery_pct=round(self.sim_telemetry._battery_pct, 1),
                        battery_a=round(self.sim_telemetry._battery_a, 2),
                        flight_mode=self.sim_telemetry._flight_mode,
                        armed=self.sim_telemetry._armed,
                        grid_cell=self.grid_mgr.metric_to_grid(x, y),
                    )
                    self._latest_telemetry_dict = telem.to_dict()
                    if getattr(self, "rf_airside", None) is not None and getattr(self, "rf_bridge", None) is not None:
                        self.rf_airside.process_incoming_commands()
                        self.rf_airside.send_telemetry(telem)
                        self.rf_airside.send_heartbeat(rssi_dbm=self.radio.rssi_dbm)
                        decoded = await self.rf_bridge.poll_once()
                        if not any(f.msg_type == "T" for f in decoded):
                            await self.queue.put_normal(telem.to_dict())
                    else:
                        await self.queue.put_normal(telem.to_dict())

                    if self.current_mission_id:
                        await self.mission_db.async_call(
                            self.mission_db.record_telemetry_dict,
                            self.current_mission_id,
                            telem.to_dict(),
                            operating_profile=self.operating_profile,
                            is_simulation=True,
                        )

                    # Build & enqueue bandwidth-aware Map update
                    grid_arr = self.sim_map.occupancy_grid.grid
                    occ_indices = np.argwhere(grid_arr == OccupancyGrid.OCCUPIED)
                    free_indices = np.argwhere(grid_arr == OccupancyGrid.FREE)

                    # Subsample points for efficient WebSocket / RF transmission
                    res = self.sim_map.resolution
                    occ_points = [[round(c * res, 2), round(r * res, 2)] for r, c in occ_indices[::2]]
                    free_points = [[round(c * res, 2), round(r * res, 2)] for r, c in free_indices[::16]]

                    is_sim = (self.slam_mode == "SIMULATION")
                    if getattr(self, "rf_airside", None) is not None:
                        self.rf_airside.send_frame(
                            "M",
                            CompactRFCodec.pack_map_delta(
                                occ_points,
                                free_points,
                                resolution=res,
                                width=self.sim_map.width_cells,
                                height=self.sim_map.height_cells,
                                is_simulation=is_sim,
                                slam_mode=self.slam_mode,
                            ),
                        )
                    cutoff_now = self.competition_timer.check_cutoff()
                    if cutoff_now and self._competition_evidence is None:
                        await self._freeze_and_persist_evidence("MAX_FLIGHT_TIME_30M_CUTOFF")
                        await self._log_event("CRITICAL", "MISSION", "30-minute AirMouse flight limit expired; competition evidence frozen.")

                    if (
                        self.competition_timer.takeoff_epoch is not None
                        and not self.competition_timer.cutoff_reached
                        and self._competition_evidence is None
                    ):
                        self.competition_grid.ingest_occupancy_points(
                            occ_points,
                            free_points,
                            timestamp=time.time(),
                            source="SIM_SLAM",
                        )

                    map_payload = MapUpdatePayload(
                        timestamp=time.time(),
                        width=self.sim_map.width_cells,
                        height=self.sim_map.height_cells,
                        resolution=self.sim_map.resolution,
                        occupied_cells=occ_points,
                        free_cells=free_points,
                        explored_bounds={
                            "min_x": self.grid_mgr.origin_x,
                            "max_x": self.grid_mgr.origin_x + self.grid_mgr.grid_width_meters,
                            "min_y": self.grid_mgr.origin_y,
                            "max_y": self.grid_mgr.origin_y + self.grid_mgr.grid_height_meters,
                        },
                        is_simulation=is_sim,
                        slam_mode=self.slam_mode,
                        competition_cells_summary=self.competition_grid.export_grid_summary(),
                    )
                    map_dict = map_payload.to_dict()
                    await self.queue.put_normal(map_dict)
                    if self.current_mission_id:
                        snap = dict(map_dict)
                        snap["mission_id"] = self.current_mission_id
                        self._latest_map_snapshot = snap
                        now_map_ts = time.time()
                        if (now_map_ts - self._last_map_persist_time) >= 5.0:
                            self._last_map_persist_time = now_map_ts
                            await self.mission_db.async_call(
                                self.mission_db.save_occupancy_map,
                                self.current_mission_id,
                                snap,
                                is_final=False,
                            )
                elif self.allow_simulation_data and self.is_connected and self.is_paused:
                    if getattr(self, "rf_airside", None) is not None and getattr(self, "rf_bridge", None) is not None:
                        self.rf_airside.process_incoming_commands()
                        self.rf_airside.send_heartbeat(rssi_dbm=self.radio.rssi_dbm)
                        await self.rf_bridge.poll_once()
                elif not self.allow_simulation_data and getattr(self, "rf_bridge", None) is not None:
                    await self.rf_bridge.poll_once()

                await asyncio.sleep(0.1)  # 10 Hz

            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"[GCSServer] Telemetry loop exception: {e}")
                await asyncio.sleep(0.1)

    async def _resume_exploring_after_delay(self, delay: float):
        await asyncio.sleep(delay)
        if (
            self.mission_state == MissionState.SURVIVOR_DETECTED
            and not self._explicit_disarm
            and self._is_armed()
        ):
            await self._set_mission_state(MissionState.EXPLORING, "Target logged: Continuing corridor sweep")

    async def _video_loop(self):
        """12 FPS Dual Video Frame rendering and bounded queue dispatch."""
        while True:
            try:
                # Check for live camera stream frame (only if hardware feed is live)
                live_rgb_b64 = None
                if getattr(self, "webcam_provider", None) and self.webcam_provider.is_live:
                    live_rgb_b64 = self.webcam_provider.get_latest_frame_b64()
                elif self.live_camera and self.live_camera.is_live:
                    live_rgb_b64 = self.live_camera.get_latest_frame_b64()
                has_live_feed = live_rgb_b64 is not None

                if not self.allow_simulation_data:
                    # HARDWARE profile: strictly never synthesize simulated RGB or thermal frames
                    if has_live_feed:
                        self._last_camera_frame_epoch = time.time()
                        self._last_camera_fps = 12.0
                        self._last_camera_status = "LIVE"
                        rgb_payload = CameraFramePayload(
                            camera_id="rgb",
                            frame_base64=live_rgb_b64,
                            fps=12.0,
                            status="LIVE",
                        )
                        await self.queue.put_video_frame("rgb", rgb_payload.to_dict())
                elif (self.is_connected and self.telemetry_source == "INTERNAL_SIMULATION") or has_live_feed:
                    if self.telemetry_source == "INTERNAL_SIMULATION":
                        sim_th_packet = self.sim_video.get_simulated_thermal_packet()
                        self.health_registry.update_thermal(sim_th_packet, is_simulation_profile=True)
                    self._last_camera_frame_epoch = time.time()
                    self._last_camera_fps = 12.0
                    self._last_camera_status = "LIVE" if has_live_feed else "SIMULATED"

                    if self.queue.client_count > 0:
                        if has_live_feed:
                            rgb_b64 = live_rgb_b64
                            rgb_status = "LIVE"
                        else:
                            rgb_b64 = self.sim_video.render_rgb_frame()
                            rgb_status = "SIMULATED"

                        thermal_b64 = self.sim_video.render_thermal_frame()

                        rgb_payload = CameraFramePayload(
                            camera_id="rgb",
                            frame_base64=rgb_b64,
                            fps=12.0,
                            status=rgb_status,
                        )
                        thermal_payload = CameraFramePayload(
                            camera_id="thermal",
                            frame_base64=thermal_b64,
                            fps=12.0,
                            status="SIMULATED",
                        )

                        await self.queue.put_video_frame("rgb", rgb_payload.to_dict())
                        await self.queue.put_video_frame("thermal", thermal_payload.to_dict())

                await asyncio.sleep(0.08)  # ~12.5 FPS

            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"[GCSServer] Video loop error: {e}")
                await asyncio.sleep(0.1)

    async def _status_heartbeat_loop(self):
        """1 Hz Mission clock & RF link quality broadcast."""
        while True:
            try:
                # Check authoritative competition timer + 30-min cutoff
                if self.competition_timer.check_cutoff() and self._competition_evidence is None:
                    await self._freeze_and_persist_evidence("MAX_FLIGHT_TIME_30M_CUTOFF")
                    await self._log_event("CRITICAL", "MISSION", "30-minute AirMouse flight cutoff reached; evidence snapshot frozen.")
                t_snap = self.competition_timer.snapshot()
                if t_snap["flight_started"]:
                    self.elapsed_time_str = t_snap["flight_elapsed_str"]
                elif self.mission_start_time and self.mission_state not in {
                    MissionState.IDLE, MissionState.MISSION_COMPLETE, MissionState.ABORTED
                } and not self.is_paused:
                    elapsed = time.time() - self.mission_start_time
                    mins = int(elapsed // 60)
                    secs = int(elapsed % 60)
                    self.elapsed_time_str = f"{mins:02d}:{secs:02d}"

                await self.queue.put_normal({"type": "telemetry_source_status", **self._build_telemetry_source_snapshot()})
                await self.queue.put_normal({"type": "competition_status", **self._build_competition_snapshot()})

                # Broadcast Radio Status (include virtual/physical SiK serial metrics & queue health)
                rf = self._build_radio_status_snapshot()
                await self.queue.put_normal(rf.to_dict())
                self.health_registry.update_rf_status(rf.to_dict(), is_simulation_profile=self.allow_simulation_data)

                if self.allow_simulation_data and self.telemetry_source == "INTERNAL_SIMULATION" and self.sim_telemetry is not None and self.is_connected:
                    self.health_registry.update_pixhawk_and_pm02(
                        {
                            "battery_v": round(self.sim_telemetry._battery_v, 2),
                            "battery_pct": round(self.sim_telemetry._battery_pct, 1),
                            "battery_a": round(self.sim_telemetry._battery_a, 2),
                            "armed": self.sim_telemetry._armed,
                            "flight_mode": self.sim_telemetry._flight_mode,
                        },
                        is_simulation_profile=True,
                    )

                # Broadcast Configurable Host/RPi5 Resource Status first so SystemHealth includes latest snapshot
                res_payload = None
                if self.config.resource_monitor.enabled:
                    res_payload = self.resource_monitor.sample()
                    self.health_registry.update_resource_metrics(res_payload)

                # Broadcast System Health (profile-accurate: DISCONNECTED/STALE/UNVERIFIED in HARDWARE)
                health = self._build_system_health_payload()
                await self.queue.put_normal(health.to_dict())

                if res_payload is not None:
                    await self.queue.put_normal(res_payload)

                # Broadcast camera freshness snapshot periodically so STALE / NO_LIVE_FRAME surfaces accurately
                await self.queue.put_normal({"type": "camera_status", **self._build_camera_status_snapshot()})

                # Evaluate Failsafes & PreFlight Readiness (1 Hz)
                fs_snap = self._evaluate_failsafe_conditions()
                await self.queue.put_normal(fs_snap)

                pf_snap = self._build_preflight_snapshot()
                await self.queue.put_normal({"type": "preflight_readiness", **pf_snap})
                pf_sig = f"{pf_snap['physical_status']}|{pf_snap['simulation_ready']}|{len(pf_snap['blocking_conditions'])}"
                if pf_sig != self._last_readiness_signature:
                    self._last_readiness_signature = pf_sig
                    if self.current_mission_id:
                        await self.mission_db.async_call(
                            self.mission_db.record_event_dict,
                            self.current_mission_id,
                            "INFO",
                            "READINESS",
                            f"[{self.operating_profile}] {pf_snap['overall_banner']}",
                        )

                if self.current_mission_id:
                    await self.mission_db.async_call(
                        self.mission_db.record_comm_stats,
                        self.current_mission_id,
                        rf.to_dict(),
                    )
                    await self.mission_db.async_call(
                        self.mission_db.record_system_health,
                        self.current_mission_id,
                        health.to_dict(),
                    )

                # Broadcast Mission Status update
                st = MissionStatusPayload(
                    state=self.mission_state.value,
                    elapsed_time=self.elapsed_time_str,
                    progress=self._calculate_progress(),
                    survivor_count=self.survivor_engine.survivor_count,
                    armed=self._is_armed(),
                    is_simulation=(self.allow_simulation_data and self.slam_mode == "SIMULATION"),
                    slam_mode=self.slam_mode,
                )
                await self.queue.put_normal(st.to_dict())

                await asyncio.sleep(1.0)

            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"[GCSServer] Heartbeat error: {e}")
                await asyncio.sleep(1.0)
