"""
Versioned, Headless GCS-Side ROS 2 Interface Contract & Validation Layer.

Runs strictly without requiring `rclpy` or a live ROS 2 runtime on Windows.
Validates incoming ROS-facing envelopes, prevents malformed/stale/out-of-order
or non-finite data from corrupting GCS state, enforces SIMULATION/MOCK vs HARDWARE
source isolation, and normalizes payloads onto authoritative GCS contracts.
"""
from __future__ import annotations

from dataclasses import dataclass, field, asdict
import base64
import binascii
import math
import time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

import numpy as np
try:
    import cv2
    _CV2_AVAILABLE = True
except ImportError:
    cv2 = None  # type: ignore[assignment]
    _CV2_AVAILABLE = False

from communication.ros2_bridge import quaternion_to_euler

ROS_CONTRACT_SCHEMA_VERSION = "nidar.ros2.v1"

SUPPORTED_ROS_MESSAGE_TYPES: Tuple[str, ...] = (
    "drone_pose",
    "odometry",
    "occupancy_grid",
    "survivor_observation",
    "room_corridor_classification",
    "mission_status",
    "sensor_health",
    "comm_status",
    "camera_metadata",
    "camera_frame",
    "thermal_observation",
    "ai_inference_health",
    "failsafe_event",
)

# Canonical frames verified across src/backend/*.py
ALLOWED_ROS_COORD_FRAMES: Dict[str, Set[str]] = {
    "drone_pose": {"map", "odom", "arena", "local", "base_link"},
    "odometry": {"map", "odom", "arena", "local", "base_link"},
    "occupancy_grid": {"map", "odom", "arena"},
    "survivor_observation": {"map", "odom", "arena", "local", "camera_link", "mlx90640_optical_frame"},
    "room_corridor_classification": {"map", "odom", "arena"},
    "mission_status": {"map", "base_link", "arena", ""},
    "sensor_health": {"base_link", "map", "mlx90640_optical_frame", ""},
    "comm_status": {"base_link", "map", ""},
    "camera_metadata": {"camera_link", "rgb_camera_frame", "mlx90640_optical_frame", "base_link", "map"},
    "camera_frame": {"camera_link", "rgb_camera_frame", "mlx90640_optical_frame", "base_link"},
    "thermal_observation": {"mlx90640_optical_frame", "base_link", "map"},
    "ai_inference_health": {"base_link", "camera_link", "map", ""},
    "failsafe_event": {"map", "odom", "base_link", ""},
}

MAX_OCCUPANCY_GRID_DIM = 2000
MAX_OCCUPANCY_GRID_CELLS = 1_000_000
MAX_CAMERA_FRAME_B64_CHARS = 350_000  # ~262 KB decoded
DEFAULT_STALE_AGE_SEC = 10.0

CANONICAL_STRUCTURAL_TAG_MAP: Dict[str, str] = {
    "ROOM": "ROOM",
    "CORRIDOR": "CORRIDOR",
    "JUNCTION": "JUNCTION",
    "OPENING": "OPENING",
    "DOORWAY": "OPENING",
    "ENTRY_EXIT": "ENTRY_EXIT",
    "ENTRY": "ENTRY_EXIT",
    "EXIT": "ENTRY_EXIT",
    "OBSTACLE": "OBSTACLE",
    "UNKNOWN": "UNKNOWN",
    "UNCLASSIFIED": "UNKNOWN",
}


class ROSContractValidationError(ValueError):
    """Structured contract validation failure with stable error code."""

    def __init__(self, code: str, message: str, message_type: str = ""):
        super().__init__(message)
        self.code = code
        self.message = message
        self.message_type = message_type


def _is_finite_num(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    return math.isfinite(float(val))


def _ensure_all_finite(obj: Any, path: str = "payload", depth: int = 0) -> None:
    if depth > 10:
        raise ROSContractValidationError("INVALID_PAYLOAD", f"Payload nesting exceeds limit at '{path}'.")
    if isinstance(obj, bool) or obj is None or isinstance(obj, str):
        return
    if isinstance(obj, (int, float)):
        if not math.isfinite(float(obj)):
            raise ROSContractValidationError("NON_FINITE_VALUE", f"Non-finite numeric value at '{path}'.")
        return
    if isinstance(obj, dict):
        for k, v in obj.items():
            if not isinstance(k, str) or len(k) > 96:
                raise ROSContractValidationError("INVALID_PAYLOAD", f"Invalid dictionary key at '{path}'.")
            _ensure_all_finite(v, f"{path}.{k}", depth + 1)
        return
    if isinstance(obj, (list, tuple)):
        if len(obj) > MAX_OCCUPANCY_GRID_CELLS + 64:
            raise ROSContractValidationError("OVERSIZED_PAYLOAD", f"Sequence exceeds hard max length at '{path}'.")
        for idx, item in enumerate(obj):
            if isinstance(item, (int, float)) and not isinstance(item, bool):
                if not math.isfinite(float(item)):
                    raise ROSContractValidationError("NON_FINITE_VALUE", f"Non-finite value at '{path}[{idx}]'.")
            elif isinstance(item, (dict, list, tuple)):
                _ensure_all_finite(item, f"{path}[{idx}]", depth + 1)


@dataclass
class ROSContractEnvelope:
    """Versioned GCS-side ROS interface envelope preserving provenance and validity."""

    schema_version: str
    message_type: str
    source_id: str
    operating_profile: str
    mission_id: Optional[str]
    seq: int
    original_timestamp: float
    receive_timestamp: float
    coord_frame: str
    payload: Dict[str, Any]
    validity_status: str = "VALID"
    is_mock: bool = False
    topic_name: Optional[str] = None
    ros_msg_type: Optional[str] = None
    session_id: Optional[str] = None
    client_receive_timestamp: Optional[float] = None
    session_reset_applied: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def get_ros_interface_contract_spec() -> Dict[str, Any]:
    """Returns machine-readable contract documentation aligned with src/backend topics."""
    return {
        "schema_version": ROS_CONTRACT_SCHEMA_VERSION,
        "supported_message_types": list(SUPPORTED_ROS_MESSAGE_TYPES),
        "authoritative_topics": {
            "drone_pose": [
                {"topic": "/drone_pose", "ros_msg": "geometry_msgs/PoseStamped", "frame": "map", "owner": "slam_node"},
                {"topic": "/mavros/local_position/pose", "ros_msg": "geometry_msgs/PoseStamped", "frame": "map", "owner": "mavros"},
            ],
            "odometry": [
                {"topic": "/mavros/local_position/velocity_local", "ros_msg": "geometry_msgs/TwistStamped", "frame": "map|odom", "owner": "mavros"},
            ],
            "occupancy_grid": [
                {"topic": "/map", "ros_msg": "nav_msgs/OccupancyGrid", "frame": "map", "resolution_m": 0.05, "owner": "slam_node"},
                {"topic": "/grid_map_overlay", "ros_msg": "nav_msgs/OccupancyGrid", "frame": "map", "resolution_m": 1.0, "owner": "grid_mapper_node"},
            ],
            "survivor_observation": [
                {"topic": "/confirmed_survivors", "ros_msg": "nidar_msgs/SurvivorArray", "frame": "map", "owner": "fusion_node"},
                {"topic": "/survivor_grid_locations", "ros_msg": "nidar_msgs/SurvivorGridArray", "frame": "map", "owner": "grid_mapper_node"},
                {"topic": "/thermal_detections", "ros_msg": "nidar_msgs/SurvivorArray", "frame": "map", "owner": "mlx90640_thermal_node"},
            ],
            "room_corridor_classification": [
                {"topic": "/map_regions", "ros_msg": "std_msgs/String(JSON)", "frame": "map", "owner": "corridor_classifier_node"},
                {"topic": "/space_classification", "ros_msg": "nidar_msgs/SpaceClassification", "frame": "map", "owner": "corridor_classifier_node"},
            ],
            "mission_status": [
                {"topic": "/mission_status", "ros_msg": "nidar_msgs/MissionStatus", "frame": "map", "owner": "mission_manager_node"},
                {"topic": "/mission_manager/state", "ros_msg": "std_msgs/String(JSON)", "frame": "map", "owner": "mission_manager_node"},
                {"topic": "/exploration_status", "ros_msg": "std_msgs/String(JSON)", "frame": "map", "owner": "exploration_node"},
            ],
            "sensor_health": [
                {"topic": "/sensor_health", "ros_msg": "std_msgs/String(JSON)", "frame": "base_link", "owner": "mission_manager_node"},
                {"topic": "/thermal/health", "ros_msg": "std_msgs/String(JSON)", "frame": "mlx90640_optical_frame", "owner": "mlx90640_thermal_node"},
            ],
            "comm_status": [
                {"topic": "/mavros_bridge/state", "ros_msg": "std_msgs/String(JSON)", "frame": "base_link", "owner": "mavros_bridge_node"},
            ],
            "camera_metadata": [
                {"topic": "/camera/image_raw", "ros_msg": "sensor_msgs/Image", "frame": "camera_link", "rf_allowed": False},
                {"topic": "/camera/rgb/image_raw", "ros_msg": "sensor_msgs/Image", "frame": "camera_link", "rf_allowed": False},
                {"topic": "/thermal/image_raw", "ros_msg": "sensor_msgs/Image", "frame": "mlx90640_optical_frame", "rf_allowed": False},
            ],
            "thermal_observation": [
                {"topic": "/thermal/temperature_grid", "ros_msg": "std_msgs/String(JSON)", "frame": "mlx90640_optical_frame", "owner": "mlx90640_thermal_node"},
                {"topic": "/thermal/candidates", "ros_msg": "std_msgs/String(JSON)", "frame": "map", "owner": "mlx90640_thermal_node"},
            ],
            "ai_inference_health": [
                {"topic": "/detection/status", "ros_msg": "std_msgs/String(JSON)", "frame": "base_link", "owner": "detection_node"},
                {"topic": "/fusion_status", "ros_msg": "std_msgs/String(JSON)", "frame": "base_link", "owner": "fusion_node"},
            ],
            "failsafe_event": [
                {"topic": "/failsafe/status", "ros_msg": "std_msgs/String(JSON)", "frame": "map", "owner": "failsafe_node"},
                {"topic": "/failsafe/planned_path", "ros_msg": "nav_msgs/Path", "frame": "map", "owner": "failsafe_node"},
            ],
        },
        "limits": {
            "max_occupancy_grid_dim": MAX_OCCUPANCY_GRID_DIM,
            "max_occupancy_grid_cells": MAX_OCCUPANCY_GRID_CELLS,
            "max_camera_frame_b64_chars": MAX_CAMERA_FRAME_B64_CHARS,
            "default_stale_age_sec": DEFAULT_STALE_AGE_SEC,
        },
    }


class ROSContractValidator:
    """
    Stateful validator tracking per-source sequences, map revisions,
    stale timestamps, and strict payload normalization without rclpy.
    """

    def __init__(
        self,
        *,
        stale_timeout_sec: float = DEFAULT_STALE_AGE_SEC,
        now_fn: Optional[Callable[[], float]] = None,
    ):
        self.stale_timeout_sec = max(0.5, float(stale_timeout_sec))
        self._now_fn = now_fn or time.time
        self._last_seq: Dict[Tuple[str, str, str], int] = {}
        self._last_orig_ts: Dict[Tuple[str, str, str], float] = {}
        self._last_map_revision: int = -1
        self._last_map_ts: float = -1.0

    def reset(self) -> None:
        self._last_seq.clear()
        self._last_orig_ts.clear()
        self._last_map_revision = -1
        self._last_map_ts = -1.0

    def reset_source(self, source_id: str, *, session_id: Optional[str] = None) -> None:
        """Clears sequence state for a disconnected/reconnected ROS source cleanly."""
        src = str(source_id or "").strip()
        if not src:
            return
        keys_to_del = [
            k for k in self._last_seq
            if k[0] == src and (session_id is None or k[2] == session_id)
        ]
        for k in keys_to_del:
            del self._last_seq[k]

    def validate_envelope(
        self,
        raw_msg: Any,
        *,
        active_profile: str = "SIMULATION",
        allow_mock: bool = True,
        frame_transform: Any = None,
    ) -> ROSContractEnvelope:
        if not isinstance(raw_msg, dict):
            raise ROSContractValidationError("INVALID_SCHEMA", "ROS contract message must be a JSON object.")

        schema_ver = str(raw_msg.get("schema_version") or "").strip()
        if schema_ver != ROS_CONTRACT_SCHEMA_VERSION:
            raise ROSContractValidationError(
                "UNSUPPORTED_SCHEMA_VERSION",
                f"Unsupported ROS contract schema_version '{schema_ver}'; expected '{ROS_CONTRACT_SCHEMA_VERSION}'.",
            )

        msg_type = str(raw_msg.get("message_type") or "").strip().lower()
        if msg_type not in SUPPORTED_ROS_MESSAGE_TYPES:
            raise ROSContractValidationError(
                "UNSUPPORTED_MESSAGE_TYPE",
                f"Unsupported ROS message_type '{msg_type}'.",
                message_type=msg_type,
            )

        source_id = str(raw_msg.get("source_id") or "").strip()
        if not source_id or len(source_id) > 64:
            raise ROSContractValidationError(
                "MISSING_SOURCE_ID",
                "Field 'source_id' must be a non-empty string <= 64 chars.",
                message_type=msg_type,
            )

        msg_profile = str(raw_msg.get("operating_profile") or "").upper().strip()
        if msg_profile not in ("SIMULATION", "HARDWARE"):
            raise ROSContractValidationError(
                "INVALID_OPERATING_PROFILE",
                f"Invalid operating_profile '{msg_profile}'; must be 'SIMULATION' or 'HARDWARE'.",
                message_type=msg_type,
            )

        is_mock = bool(raw_msg.get("is_mock", False) or ("MOCK" in source_id.upper()))
        norm_active_profile = str(active_profile or "SIMULATION").upper().strip()

        # Strict isolation enforcement
        if norm_active_profile == "HARDWARE":
            if msg_profile != "HARDWARE" or is_mock or not allow_mock and is_mock:
                raise ROSContractValidationError(
                    "ISOLATION_VIOLATION",
                    "Mock or SIMULATION ROS messages are forbidden in HARDWARE operating profile.",
                    message_type=msg_type,
                )
        elif norm_active_profile == "SIMULATION":
            if msg_profile == "HARDWARE" and not is_mock:
                raise ROSContractValidationError(
                    "ISOLATION_VIOLATION",
                    "HARDWARE ROS envelope cannot enter SIMULATION profile without explicit mock flag.",
                    message_type=msg_type,
                )
            if is_mock and not allow_mock:
                raise ROSContractValidationError(
                    "SOURCE_MISMATCH",
                    "Mock ROS payloads rejected when active telemetry source does not accept mock ROS input.",
                    message_type=msg_type,
                )

        seq_raw = raw_msg.get("seq")
        if isinstance(seq_raw, bool) or not isinstance(seq_raw, int) or seq_raw < 0:
            raise ROSContractValidationError(
                "INVALID_SEQUENCE",
                "Field 'seq' must be a non-negative integer.",
                message_type=msg_type,
            )

        orig_ts_raw = raw_msg.get("original_timestamp")
        if not _is_finite_num(orig_ts_raw) or float(orig_ts_raw) <= 0.0:
            raise ROSContractValidationError(
                "INVALID_TIMESTAMP",
                "Field 'original_timestamp' must be a positive finite timestamp.",
                message_type=msg_type,
            )
        orig_ts = float(orig_ts_raw)

        now = float(self._now_fn())
        # Never trust client-supplied receive_timestamp as server arrival time; record authoritative server arrival
        client_recv_ts: Optional[float] = None
        if "receive_timestamp" in raw_msg and raw_msg["receive_timestamp"] is not None:
            recv_ts_raw = raw_msg["receive_timestamp"]
            if not _is_finite_num(recv_ts_raw) or float(recv_ts_raw) <= 0.0:
                raise ROSContractValidationError(
                    "INVALID_TIMESTAMP",
                    "Field 'receive_timestamp' must be positive finite when supplied.",
                    message_type=msg_type,
                )
            client_recv_ts = float(recv_ts_raw)
        recv_ts = now

        # Reject stale epoch-based messages cleanly (>1e9 distinguishes Unix epoch from small monotonic sim clock)
        if orig_ts > 1_000_000_000.0 and (now - orig_ts) > self.stale_timeout_sec:
            raise ROSContractValidationError(
                "STALE_MESSAGE",
                f"ROS message '{msg_type}' is stale ({now - orig_ts:.2f}s > {self.stale_timeout_sec:.2f}s).",
                message_type=msg_type,
            )

        mission_id = raw_msg.get("mission_id")
        if mission_id is not None and (not isinstance(mission_id, str) or len(mission_id) > 64):
            raise ROSContractValidationError("INVALID_MISSION_ID", "Invalid 'mission_id'.", message_type=msg_type)

        session_id = raw_msg.get("session_id")
        if session_id is not None and (not isinstance(session_id, str) or len(session_id) > 64):
            raise ROSContractValidationError("INVALID_SESSION_ID", "Invalid 'session_id'.", message_type=msg_type)
        session_key = str(session_id or mission_id or "default")

        session_reset_req = bool(raw_msg.get("session_reset", False))
        seq_key = (source_id, msg_type, session_key)
        prev_seq_before = self._last_seq.get(seq_key)
        if session_reset_req:
            # Never allow session_reset=True to replay backward or identical (seq, timestamp) on this stream
            prev_ts = self._last_orig_ts.get(seq_key)
            if prev_ts is not None and (orig_ts < prev_ts or (orig_ts == prev_ts and prev_seq_before == seq_raw)):
                raise ROSContractValidationError(
                    "REPLAY_RESET_BLOCKED",
                    "session_reset rejected: original_timestamp must advance past prior stream timestamp.",
                    message_type=msg_type,
                )
            self.reset_source(source_id, session_id=session_key)

        # Reject duplicate or out-of-order sequences scoped to (source_id, message_type, session_key)
        prev_seq = self._last_seq.get(seq_key)
        if prev_seq is not None and seq_raw <= prev_seq:
            raise ROSContractValidationError(
                "DUPLICATE_OR_OUT_OF_ORDER_SEQ",
                f"Out-of-order or duplicate sequence {seq_raw} <= {prev_seq} for {source_id}/{msg_type} ({session_key}).",
                message_type=msg_type,
            )

        coord_frame = str(raw_msg.get("coord_frame") if raw_msg.get("coord_frame") is not None else "").strip()
        allowed_frames = ALLOWED_ROS_COORD_FRAMES.get(msg_type, {"map"})
        if coord_frame not in allowed_frames:
            raise ROSContractValidationError(
                "INVALID_COORD_FRAME",
                f"Coordinate frame '{coord_frame}' is not valid for '{msg_type}' (allowed: {sorted(allowed_frames)}).",
                message_type=msg_type,
            )

        payload = raw_msg.get("payload")
        if not isinstance(payload, dict):
            raise ROSContractValidationError(
                "MISSING_PAYLOAD",
                "Field 'payload' must be a JSON object.",
                message_type=msg_type,
            )
        # Apply map/image size bounds BEFORE full recursive walks or Base64 decoding
        if msg_type == "occupancy_grid":
            gw = payload.get("width")
            gh = payload.get("height")
            if (
                isinstance(gw, bool) or not isinstance(gw, int) or gw <= 0 or gw > MAX_OCCUPANCY_GRID_DIM
                or isinstance(gh, bool) or not isinstance(gh, int) or gh <= 0 or gh > MAX_OCCUPANCY_GRID_DIM
            ):
                raise ROSContractValidationError(
                    "INVALID_MAP_DIMENSIONS",
                    f"Occupancy grid width/height must be integers in [1, {MAX_OCCUPANCY_GRID_DIM}].",
                    "occupancy_grid",
                )
            if gw * gh > MAX_OCCUPANCY_GRID_CELLS:
                raise ROSContractValidationError(
                    "OVERSIZED_MAP",
                    f"Occupancy grid cell count {gw * gh} exceeds max {MAX_OCCUPANCY_GRID_CELLS}.",
                    "occupancy_grid",
                )
        elif msg_type == "camera_frame":
            b64_raw = payload.get("frame_base64")
            if not isinstance(b64_raw, str) or len(b64_raw) == 0:
                raise ROSContractValidationError("MISSING_FRAME_DATA", "camera_frame requires non-empty 'frame_base64'.", msg_type)
            if len(b64_raw) > MAX_CAMERA_FRAME_B64_CHARS:
                raise ROSContractValidationError("OVERSIZED_FRAME", "camera_frame exceeds max allowed size.", msg_type)

        # Fast path for large int occupancy arrays (avoids pure Python 90k-element walk twice)
        if msg_type == "occupancy_grid" and isinstance(payload.get("data"), list):
            raw_grid_data = payload["data"]
            payload_rest = {k: v for k, v in payload.items() if k != "data"}
            _ensure_all_finite(payload_rest, "payload")
            if not set(map(type, raw_grid_data)).issubset({int}):
                raise ROSContractValidationError(
                    "INVALID_OCCUPANCY_VALUE",
                    "Occupancy grid 'data' must contain integer values (-1 or 0..100).",
                    "occupancy_grid",
                )
        else:
            _ensure_all_finite(payload, "payload")

        topic_name = raw_msg.get("topic_name")
        if topic_name is not None and (not isinstance(topic_name, str) or len(topic_name) > 128):
            raise ROSContractValidationError("INVALID_TOPIC_NAME", "Invalid 'topic_name'.", message_type=msg_type)

        # Payload-specific normalization & invariant validation
        norm_payload, validity_status = self._validate_and_normalize_payload(
            msg_type=msg_type,
            payload=payload,
            coord_frame=coord_frame,
            orig_ts=orig_ts,
            recv_ts=recv_ts,
            is_mock=is_mock,
            frame_transform=frame_transform,
        )

        # Commit monotonic sequence & timestamp counters cleanly (bounded LRU-style prune)
        if len(self._last_seq) > 2048:
            oldest_k = next(iter(self._last_seq))
            self._last_seq.pop(oldest_k, None)
            self._last_orig_ts.pop(oldest_k, None)
        self._last_seq[seq_key] = seq_raw
        self._last_orig_ts[seq_key] = max(orig_ts, self._last_orig_ts.get(seq_key, 0.0))

        return ROSContractEnvelope(
            schema_version=schema_ver,
            message_type=msg_type,
            source_id=source_id,
            operating_profile=msg_profile,
            mission_id=mission_id,
            seq=seq_raw,
            original_timestamp=orig_ts,
            receive_timestamp=recv_ts,
            coord_frame=coord_frame,
            payload=norm_payload,
            validity_status=validity_status,
            is_mock=is_mock,
            topic_name=topic_name,
            ros_msg_type=raw_msg.get("ros_msg_type"),
            session_id=session_key,
            client_receive_timestamp=client_recv_ts,
            session_reset_applied=session_reset_req,
        )

    def _validate_and_normalize_payload(
        self,
        *,
        msg_type: str,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
        recv_ts: float,
        is_mock: bool,
        frame_transform: Any,
    ) -> Tuple[Dict[str, Any], str]:
        if msg_type in ("drone_pose", "odometry"):
            return self._norm_pose_or_odom(msg_type, payload, coord_frame, orig_ts, recv_ts, frame_transform)
        if msg_type == "occupancy_grid":
            return self._norm_occupancy_grid(payload, coord_frame, orig_ts)
        if msg_type == "survivor_observation":
            return self._norm_survivor_observation(payload, coord_frame, orig_ts, is_mock)
        if msg_type == "room_corridor_classification":
            return self._norm_room_corridor(payload, coord_frame, orig_ts)
        if msg_type == "mission_status":
            return self._norm_mission_status(payload, orig_ts)
        if msg_type == "sensor_health":
            return self._norm_sensor_health(payload, orig_ts, is_mock)
        if msg_type == "comm_status":
            return self._norm_comm_status(payload, orig_ts)
        if msg_type in ("camera_metadata", "camera_frame"):
            return self._norm_camera(msg_type, payload, coord_frame, orig_ts, is_mock)
        if msg_type == "thermal_observation":
            return self._norm_thermal(payload, coord_frame, orig_ts, is_mock)
        if msg_type == "ai_inference_health":
            return self._norm_ai_health(payload, orig_ts, is_mock)
        if msg_type == "failsafe_event":
            return self._norm_failsafe(payload, coord_frame, orig_ts)
        return dict(payload), "VALID"

    def _norm_pose_or_odom(
        self,
        msg_type: str,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
        recv_ts: float,
        frame_transform: Any,
    ) -> Tuple[Dict[str, Any], str]:
        pos = payload.get("position") if isinstance(payload.get("position"), dict) else payload
        x_val = pos.get("x")
        y_val = pos.get("y")
        z_val = pos.get("z", payload.get("altitude", 0.0))
        if not (_is_finite_num(x_val) and _is_finite_num(y_val) and _is_finite_num(z_val)):
            raise ROSContractValidationError(
                "MISSING_POSE_COORDS",
                f"'{msg_type}' requires finite x, y, z coordinates.",
                message_type=msg_type,
            )

        raw_x = float(x_val)
        raw_y = float(y_val)
        raw_z = float(z_val)

        # Validate quaternion if supplied, else Euler angles
        ori = payload.get("orientation") if isinstance(payload.get("orientation"), dict) else None
        if ori is not None:
            qx = ori.get("x", 0.0)
            qy = ori.get("y", 0.0)
            qz = ori.get("z", 0.0)
            qw = ori.get("w", 1.0)
            if not (_is_finite_num(qx) and _is_finite_num(qy) and _is_finite_num(qz) and _is_finite_num(qw)):
                raise ROSContractValidationError("INVALID_QUATERNION", "Quaternion fields must be finite.", msg_type)
            norm = math.sqrt(float(qx) ** 2 + float(qy) ** 2 + float(qz) ** 2 + float(qw) ** 2)
            if norm < 0.5 or norm > 1.5:
                raise ROSContractValidationError(
                    "INVALID_QUATERNION",
                    f"Quaternion norm {norm:.4f} out of valid unit range [0.5, 1.5].",
                    msg_type,
                )
            r_rad, p_rad, y_rad = quaternion_to_euler(float(qx) / norm, float(qy) / norm, float(qz) / norm, float(qw) / norm)
            roll_deg = math.degrees(r_rad)
            pitch_deg = math.degrees(p_rad)
            heading_deg = (math.degrees(y_rad) + 360.0) % 360.0
        else:
            roll_deg = float(payload.get("roll", 0.0))
            pitch_deg = float(payload.get("pitch", 0.0))
            heading_raw = payload.get("heading", payload.get("yaw", 0.0))
            if not (_is_finite_num(roll_deg) and _is_finite_num(pitch_deg) and _is_finite_num(heading_raw)):
                raise ROSContractValidationError("INVALID_ORIENTATION", "Orientation angles must be finite.", msg_type)
            heading_deg = float(heading_raw) % 360.0

        # Velocity fields (optional twist)
        vx = payload.get("vx", 0.0)
        vy = payload.get("vy", 0.0)
        vz = payload.get("vz", 0.0)
        twist = payload.get("twist") if isinstance(payload.get("twist"), dict) else None
        if twist and isinstance(twist.get("linear"), dict):
            vx = twist["linear"].get("x", vx)
            vy = twist["linear"].get("y", vy)
            vz = twist["linear"].get("z", vz)
        vel = payload.get("velocity")
        if vel is not None:
            if not _is_finite_num(vel):
                raise ROSContractValidationError("INVALID_VELOCITY", "Velocity must be finite.", msg_type)
            speed_mps = float(vel)
        else:
            speed_mps = math.hypot(float(vx), float(vy))

        # Transform verification check (Objective 5): unverified non-map transform -> UNVERIFIED, no OOB clamping!
        explicit_verified = payload.get("transform_verified")
        tf_verified = True if coord_frame == "map" else False
        x_out, y_out = raw_x, raw_y
        if frame_transform is not None:
            ft_ok = bool(getattr(frame_transform, "verified", False))
            if coord_frame != "map":
                tf_verified = ft_ok
            if ft_ok and (
                getattr(frame_transform, "origin_offset_x_m", 0.0) != 0.0
                or getattr(frame_transform, "origin_offset_y_m", 0.0) != 0.0
                or getattr(frame_transform, "yaw_offset_deg", 0.0) != 0.0
            ):
                if hasattr(frame_transform, "transform_xy"):
                    x_out, y_out = frame_transform.transform_xy(raw_x, raw_y)

        if explicit_verified is False:
            tf_verified = False

        confidence = payload.get("confidence", 1.0 if tf_verified else 0.0)
        if not _is_finite_num(confidence) or not (0.0 <= float(confidence) <= 1.0):
            raise ROSContractValidationError("INVALID_CONFIDENCE", "Pose confidence must be within [0.0, 1.0].", msg_type)

        out = {
            "x": round(x_out, 4),
            "y": round(y_out, 4),
            "z": round(raw_z, 4),
            "altitude": round(raw_z, 4),
            "raw_x": round(raw_x, 4),
            "raw_y": round(raw_y, 4),
            "roll": round(roll_deg, 2),
            "pitch": round(pitch_deg, 2),
            "heading": round(heading_deg, 2),
            "yaw": round(heading_deg, 2),
            "velocity": round(speed_mps, 3),
            "vx": round(float(vx), 3),
            "vy": round(float(vy), 3),
            "vz": round(float(vz), 3),
            "coord_frame": coord_frame if tf_verified else f"{coord_frame}_UNVERIFIED",
            "localization_verified": bool(tf_verified),
            "confidence": round(float(confidence), 3),
            "original_timestamp": orig_ts,
            "receive_timestamp": recv_ts,
        }
        return out, ("VALID" if tf_verified else "UNVERIFIED")

    def _norm_occupancy_grid(
        self,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
    ) -> Tuple[Dict[str, Any], str]:
        width = payload.get("width")
        height = payload.get("height")
        resolution = payload.get("resolution")
        if (
            isinstance(width, bool) or not isinstance(width, int) or width <= 0 or width > MAX_OCCUPANCY_GRID_DIM
            or isinstance(height, bool) or not isinstance(height, int) or height <= 0 or height > MAX_OCCUPANCY_GRID_DIM
        ):
            raise ROSContractValidationError(
                "INVALID_MAP_DIMENSIONS",
                f"Occupancy grid width/height must be integers in [1, {MAX_OCCUPANCY_GRID_DIM}].",
                "occupancy_grid",
            )
        if width * height > MAX_OCCUPANCY_GRID_CELLS:
            raise ROSContractValidationError(
                "OVERSIZED_MAP",
                f"Occupancy grid cell count {width * height} exceeds max {MAX_OCCUPANCY_GRID_CELLS}.",
                "occupancy_grid",
            )
        if not _is_finite_num(resolution) or float(resolution) <= 0.0 or float(resolution) > 2.5:
            raise ROSContractValidationError(
                "INVALID_MAP_RESOLUTION",
                "Occupancy grid resolution must be finite in (0, 2.5] meters/cell.",
                "occupancy_grid",
            )
        res = float(resolution)
        origin_x = payload.get("origin_x", 0.0)
        origin_y = payload.get("origin_y", 0.0)
        origin_yaw_deg = payload.get("origin_yaw_deg", 0.0)
        if not (_is_finite_num(origin_x) and _is_finite_num(origin_y) and _is_finite_num(origin_yaw_deg)):
            raise ROSContractValidationError("INVALID_MAP_ORIGIN", "Map origin coordinates must be finite.", "occupancy_grid")
        ox = float(origin_x)
        oy = float(origin_y)

        rev = payload.get("map_revision")
        if rev is not None:
            if isinstance(rev, bool) or not isinstance(rev, int) or rev < 0:
                raise ROSContractValidationError("INVALID_MAP_REVISION", "map_revision must be a non-negative integer.", "occupancy_grid")
            if rev < self._last_map_revision:
                raise ROSContractValidationError(
                    "OUT_OF_ORDER_MAP",
                    f"Map revision {rev} < latest {self._last_map_revision}.",
                    "occupancy_grid",
                )
            self._last_map_revision = rev

        if self._last_map_ts > 0.0 and orig_ts < self._last_map_ts:
            raise ROSContractValidationError(
                "OUT_OF_ORDER_MAP",
                f"Map timestamp {orig_ts:.3f} < latest {self._last_map_ts:.3f}.",
                "occupancy_grid",
            )
        self._last_map_ts = max(self._last_map_ts, orig_ts)

        raw_data = payload.get("data")
        occupied_cells: List[List[float]] = []
        free_cells: List[List[float]] = []
        unknown_count = 0
        occupied_count = 0
        free_count = 0

        if raw_data is not None:
            if not isinstance(raw_data, list) or len(raw_data) != width * height:
                raise ROSContractValidationError(
                    "INVALID_MAP_DATA_LENGTH",
                    f"Occupancy grid data length {len(raw_data) if isinstance(raw_data, list) else 'N/A'} != {width * height}.",
                    "occupancy_grid",
                )
            arr = np.asarray(raw_data, dtype=np.int32).reshape((height, width))
            invalid_mask = (arr != -1) & ((arr < 0) | (arr > 100))
            if bool(np.any(invalid_mask)):
                bad_v = int(arr[invalid_mask][0])
                raise ROSContractValidationError(
                    "INVALID_OCCUPANCY_VALUE",
                    f"Occupancy cell value '{bad_v}' must be -1 (unknown) or 0..100.",
                    "occupancy_grid",
                )
            unknown_count = int(np.sum(arr == -1))
            occ_mask = arr >= 50
            occupied_count = int(np.sum(occ_mask))
            free_count = int(np.sum(arr == 0))
            occ_rc = np.argwhere(occ_mask)
            if occ_rc.size > 0:
                occ_xs = np.round(ox + (occ_rc[:, 1] + 0.5) * res, 3)
                occ_ys = np.round(oy + (occ_rc[:, 0] + 0.5) * res, 3)
                occupied_cells = [[float(x), float(y)] for x, y in zip(occ_xs.tolist(), occ_ys.tolist())]
            free_step = max(1, int(0.4 / res))
            sub = arr[::free_step, ::free_step]
            sub_free_rc = np.argwhere(sub == 0)
            if sub_free_rc.size > 0:
                free_xs = np.round(ox + (sub_free_rc[:, 1] * free_step + 0.5) * res, 3)
                free_ys = np.round(oy + (sub_free_rc[:, 0] * free_step + 0.5) * res, 3)
                free_cells = [[float(x), float(y)] for x, y in zip(free_xs.tolist(), free_ys.tolist())]
        else:
            occ_in = payload.get("occupied_cells")
            free_in = payload.get("free_cells")
            if not isinstance(occ_in, list) and not isinstance(free_in, list):
                raise ROSContractValidationError(
                    "MISSING_MAP_DATA",
                    "Occupancy grid requires either 'data' array or 'occupied_cells'/'free_cells'.",
                    "occupancy_grid",
                )
            for pt in (occ_in or []):
                if not isinstance(pt, (list, tuple)) or len(pt) < 2 or not (_is_finite_num(pt[0]) and _is_finite_num(pt[1])):
                    raise ROSContractValidationError("INVALID_MAP_POINTS", "Occupied cell entry must be [x, y].", "occupancy_grid")
                occupied_cells.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
            for pt in (free_in or []):
                if not isinstance(pt, (list, tuple)) or len(pt) < 2 or not (_is_finite_num(pt[0]) and _is_finite_num(pt[1])):
                    raise ROSContractValidationError("INVALID_MAP_POINTS", "Free cell entry must be [x, y].", "occupancy_grid")
                free_cells.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
            occupied_count = len(occupied_cells)
            free_count = len(free_cells)

        out = {
            "width": width,
            "height": height,
            "resolution": res,
            "origin_x": ox,
            "origin_y": oy,
            "origin_yaw_deg": float(origin_yaw_deg),
            "coord_frame": coord_frame,
            "map_revision": rev if rev is not None else self._last_map_revision,
            "timestamp": orig_ts,
            "occupied_cells": occupied_cells,
            "free_cells": free_cells,
            "counts": {
                "occupied": occupied_count,
                "free": free_count,
                "unknown": unknown_count,
            },
            "slam_mode": "REALTIME",
        }
        if raw_data is not None and len(raw_data) <= 250_000:
            out["data"] = list(raw_data)
        return out, "VALID"

    def _norm_survivor_observation(
        self,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
        is_mock: bool,
    ) -> Tuple[Dict[str, Any], str]:
        observations_in = payload.get("detections") or payload.get("locations")
        if observations_in is None:
            observations_in = [payload]
        if not isinstance(observations_in, list) or len(observations_in) > 100:
            raise ROSContractValidationError("INVALID_SURVIVOR_LIST", "Invalid detections list.", "survivor_observation")

        normalized: List[Dict[str, Any]] = []
        for idx, item in enumerate(observations_in):
            if not isinstance(item, dict):
                raise ROSContractValidationError("INVALID_SURVIVOR_ITEM", f"Survivor #{idx} must be an object.", "survivor_observation")
            raw_id = item.get("id", item.get("survivor_id"))
            if isinstance(raw_id, int) and not isinstance(raw_id, bool):
                if raw_id < 0:
                    sid = f"T{abs(raw_id):02d}"
                else:
                    sid = f"S{max(1, raw_id):02d}"
            elif isinstance(raw_id, str) and raw_id.strip():
                sid = raw_id.strip().upper()
            else:
                raise ROSContractValidationError("MISSING_SURVIVOR_ID", f"Survivor #{idx} requires an authoritative id.", "survivor_observation")

            pos = item.get("position") if isinstance(item.get("position"), dict) else {}
            lx = item.get("local_x", item.get("world_x", item.get("x", pos.get("x"))))
            ly = item.get("local_y", item.get("world_y", item.get("y", pos.get("y"))))
            if lx is not None and not _is_finite_num(lx):
                raise ROSContractValidationError("INVALID_COORDS", "Survivor coordinate x must be finite.", "survivor_observation")
            if ly is not None and not _is_finite_num(ly):
                raise ROSContractValidationError("INVALID_COORDS", "Survivor coordinate y must be finite.", "survivor_observation")

            conf = item.get("confidence")
            if not _is_finite_num(conf) or not (0.0 <= float(conf) <= 1.0):
                raise ROSContractValidationError("INVALID_CONFIDENCE", "Survivor confidence must be in [0.0, 1.0].", "survivor_observation")

            det_src = str(item.get("detection_source", item.get("source", "FUSED"))).upper().strip() or "FUSED"
            # Thermal-only must NEVER be treated as confirmed human
            is_thermal_only = ("THERMAL" in det_src or "MLX90640" in det_src) and ("FUSED" not in det_src and "RGB" not in det_src)
            req_confirmed = item.get("is_confirmed", item.get("confirmed_human"))
            raw_status = str(item.get("status", "UNCONFIRMED" if (is_thermal_only or req_confirmed is False) else "CONFIRMED")).upper().strip()
            if is_thermal_only and raw_status in ("CONFIRMED", "TRACKING"):
                raw_status = "UNCONFIRMED"

            norm_item = {
                "id": sid,
                "local_x": round(float(lx), 3) if lx is not None else None,
                "local_y": round(float(ly), 3) if ly is not None else None,
                "grid_cell": item.get("grid_box") or item.get("grid_cell"),
                "confidence": round(float(conf), 3),
                "source": det_src,
                "detection_source": det_src,
                "status": raw_status,
                "confirmed_human": bool(req_confirmed) if (req_confirmed is not None and not is_thermal_only) else (not is_thermal_only),
                "thermal_candidate_only": bool(is_thermal_only),
                "coord_frame": str(item.get("coord_frame") or coord_frame),
                "obs_timestamp": orig_ts,
                "source_timestamp": orig_ts,
                "bbox": item.get("bbox"),
                "localization_uncertainty_m": item.get("localization_uncertainty_m", item.get("uncertainty")),
                "is_simulation": is_mock,
            }
            normalized.append(norm_item)

        return {"observations": normalized}, "VALID"

    def _norm_room_corridor(
        self,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
    ) -> Tuple[Dict[str, Any], str]:
        regions_in = payload.get("regions")
        if regions_in is None:
            regions_in = [payload]
        if not isinstance(regions_in, list) or len(regions_in) > 300:
            raise ROSContractValidationError("INVALID_REGIONS", "Field 'regions' must be a bounded list.", "room_corridor_classification")

        normalized: List[Dict[str, Any]] = []
        counts = {"ROOM": 0, "CORRIDOR": 0, "JUNCTION": 0, "OPENING": 0, "ENTRY_EXIT": 0, "OBSTACLE": 0, "UNKNOWN": 0}
        for idx, reg in enumerate(regions_in):
            if not isinstance(reg, dict):
                raise ROSContractValidationError("INVALID_REGION_ITEM", f"Region #{idx} must be a dict.", "room_corridor_classification")
            raw_type = str(reg.get("space_type", reg.get("type", reg.get("classification", "")))).upper().strip()
            canon = CANONICAL_STRUCTURAL_TAG_MAP.get(raw_type)
            if canon is None:
                raise ROSContractValidationError(
                    "INVALID_SPACE_CLASS",
                    f"Unsupported room/corridor class '{raw_type}'.",
                    "room_corridor_classification",
                )
            conf = reg.get("confidence", 0.0)
            if not _is_finite_num(conf) or not (0.0 <= float(conf) <= 1.0):
                raise ROSContractValidationError("INVALID_CONFIDENCE", "Region confidence must be in [0.0, 1.0].", "room_corridor_classification")
            boxes = reg.get("grid_boxes")
            if boxes is None and reg.get("grid_cell"):
                boxes = [reg["grid_cell"]]
            if boxes is None:
                boxes = []
            if not isinstance(boxes, list):
                raise ROSContractValidationError("INVALID_GRID_BOXES", "'grid_boxes' must be a list of grid cell strings.", "room_corridor_classification")
            clean_boxes = [str(b).strip().upper() for b in boxes if isinstance(b, str) and b.strip()]
            counts[canon] = counts.get(canon, 0) + 1
            normalized.append({
                "region_id": reg.get("region_id", idx + 1),
                "classification": canon,
                "type": canon.lower() if canon in ("ROOM", "CORRIDOR", "JUNCTION") else canon.lower(),
                "label": str(reg.get("label") or f"{canon.title()} {counts[canon]}")[:48],
                "confidence": round(float(conf), 3),
                "grid_boxes": clean_boxes,
                "centroid": reg.get("centroid"),
                "bounds": reg.get("bounds"),
                "area_sqm": reg.get("area_sqm"),
            })

        return {
            "timestamp": orig_ts,
            "coord_frame": coord_frame,
            "regions": normalized,
            "total_regions": len(normalized),
            "rooms_count": counts["ROOM"],
            "corridors_count": counts["CORRIDOR"],
            "junctions_count": counts["JUNCTION"],
            "openings_count": counts["OPENING"] + counts["ENTRY_EXIT"],
            "unknown_count": counts["UNKNOWN"],
        }, "VALID"

    def _norm_mission_status(self, payload: Dict[str, Any], orig_ts: float) -> Tuple[Dict[str, Any], str]:
        state = str(payload.get("state") or "").upper().strip()
        if not state or len(state) > 48:
            raise ROSContractValidationError("MISSING_MISSION_STATE", "Onboard mission_status requires non-empty 'state'.", "mission_status")
        cov = payload.get("coverage_pct")
        if cov is not None and (not _is_finite_num(cov) or not (0.0 <= float(cov) <= 100.0)):
            raise ROSContractValidationError("INVALID_COVERAGE", "coverage_pct must be in [0.0, 100.0].", "mission_status")
        elapsed_sec = payload.get("time_elapsed_sec")
        if elapsed_sec is not None and (isinstance(elapsed_sec, bool) or not isinstance(elapsed_sec, (int, float)) or float(elapsed_sec) < 0):
            raise ROSContractValidationError("INVALID_ELAPSED", "time_elapsed_sec must be non-negative.", "mission_status")
        surv_found = payload.get("survivors_found")
        if surv_found is not None and (isinstance(surv_found, bool) or not isinstance(surv_found, int) or surv_found < 0):
            raise ROSContractValidationError("INVALID_COUNT", "survivors_found must be non-negative integer.", "mission_status")
        return {
            "state": state,
            "active": bool(payload.get("active", False)),
            "time_elapsed_sec": int(elapsed_sec) if elapsed_sec is not None else None,
            "survivors_found": int(surv_found) if surv_found is not None else None,
            "coverage_pct": round(float(cov), 2) if cov is not None else None,
            "battery_pct": payload.get("battery_pct"),
            "battery_voltage": payload.get("battery_voltage"),
            "flight_mode": str(payload.get("flight_mode") or "UNKNOWN"),
            "armed": bool(payload.get("armed", False)),
            "failsafe_active": bool(payload.get("failsafe_active", False)),
            "takeoff_confirmed": bool(payload.get("takeoff_confirmed", False)),
            "autonomous_exit_confirmed": bool(payload.get("autonomous_exit_confirmed", False)),
            "timestamp": orig_ts,
        }, "VALID"

    def _norm_sensor_health(self, payload: Dict[str, Any], orig_ts: float, is_mock: bool) -> Tuple[Dict[str, Any], str]:
        statuses = payload.get("sensor_statuses")
        if statuses is not None and not isinstance(statuses, dict):
            raise ROSContractValidationError("INVALID_SENSOR_STATUSES", "sensor_statuses must be an object.", "sensor_health")
        sys_res = payload.get("system_resources")
        if sys_res is not None and not isinstance(sys_res, dict):
            raise ROSContractValidationError("INVALID_SYSTEM_RESOURCES", "system_resources must be an object.", "sensor_health")
        out = dict(payload)
        out["timestamp"] = orig_ts
        out["is_mock"] = is_mock
        out["physical_flight_ready"] = False if is_mock else bool(payload.get("physical_flight_ready", False))
        return out, "VALID"

    def _norm_comm_status(self, payload: Dict[str, Any], orig_ts: float) -> Tuple[Dict[str, Any], str]:
        if "connected" not in payload:
            raise ROSContractValidationError("MISSING_FIELD", "comm_status requires boolean 'connected'.", "comm_status")
        out = dict(payload)
        out["connected"] = bool(payload.get("connected"))
        out["armed"] = bool(payload.get("armed", False))
        out["guided"] = bool(payload.get("guided", False))
        out["mode"] = str(payload.get("mode") or "UNKNOWN")
        out["timestamp"] = orig_ts
        return out, "VALID"

    def _norm_camera(
        self,
        msg_type: str,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
        is_mock: bool,
    ) -> Tuple[Dict[str, Any], str]:
        cam_id = str(payload.get("camera_id", payload.get("stream", "rgb"))).lower().strip()
        if cam_id not in ("rgb", "thermal", "depth", "stereo"):
            raise ROSContractValidationError("INVALID_CAMERA_ID", f"Unsupported camera_id '{cam_id}'.", msg_type)
        b64 = payload.get("frame_base64")
        decoded_dims: Optional[Tuple[int, int]] = None
        if msg_type == "camera_frame":
            if not isinstance(b64, str) or len(b64) == 0:
                raise ROSContractValidationError("MISSING_FRAME_DATA", "camera_frame requires non-empty 'frame_base64'.", msg_type)
            if len(b64) > MAX_CAMERA_FRAME_B64_CHARS:
                raise ROSContractValidationError("OVERSIZED_FRAME", "camera_frame exceeds max allowed size.", msg_type)
            try:
                decoded = base64.b64decode(b64, validate=True)
            except (binascii.Error, ValueError) as exc:
                raise ROSContractValidationError("INVALID_FRAME_ENCODING", f"Malformed Base64 camera frame: {exc}", msg_type)
            if len(decoded) == 0:
                raise ROSContractValidationError("MISSING_FRAME_DATA", "Decoded camera frame is empty.", msg_type)
            # Verify decoded image dimensions BEFORE rendering when real encoded image arrives
            if _CV2_AVAILABLE and cv2 is not None:
                is_img_magic = decoded.startswith(b"\xff\xd8") or decoded.startswith(b"\x89PNG\r\n\x1a\n")
                if not is_img_magic and len(decoded) >= 32:
                    raise ROSContractValidationError("INVALID_IMAGE_HEADER", "Decoded frame does not start with valid JPEG/PNG header.", msg_type)
                if is_img_magic:
                    img = cv2.imdecode(np.frombuffer(decoded, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
                    if img is None or img.size == 0:
                        raise ROSContractValidationError("CORRUPT_IMAGE_FRAME", "Failed to decode JPEG/PNG camera frame.", msg_type)
                    ih, iw = int(img.shape[0]), int(img.shape[1])
                    if iw <= 0 or ih <= 0 or iw > 4096 or ih > 4096:
                        raise ROSContractValidationError("INVALID_DIMENSIONS", f"Decoded image dimensions {iw}x{ih} out of bounds.", msg_type)
                    decoded_dims = (iw, ih)
        for dim_k in ("width", "height"):
            if dim_k in payload and payload[dim_k] is not None:
                v = payload[dim_k]
                if isinstance(v, bool) or not isinstance(v, int) or v <= 0 or v > 4096:
                    raise ROSContractValidationError("INVALID_DIMENSIONS", f"Invalid camera {dim_k}.", msg_type)
        out = dict(payload)
        out["camera_id"] = cam_id
        out["coord_frame"] = coord_frame
        out["timestamp"] = orig_ts
        if decoded_dims is not None:
            out["decoded_width"] = decoded_dims[0]
            out["decoded_height"] = decoded_dims[1]
        out["rf_transmission_allowed"] = False  # Never permit camera stream over 433 MHz SiK RF
        out["status"] = "SIMULATED" if is_mock else str(payload.get("status") or "LIVE")
        return out, "VALID"

    def _norm_thermal(
        self,
        payload: Dict[str, Any],
        coord_frame: str,
        orig_ts: float,
        is_mock: bool,
    ) -> Tuple[Dict[str, Any], str]:
        # Accept either temperature_c matrix (24x32) or thermal candidates summary
        matrix = payload.get("temperature_c", payload.get("matrix"))
        if matrix is not None:
            if not isinstance(matrix, list) or len(matrix) != 24:
                raise ROSContractValidationError("INVALID_THERMAL_MATRIX", "MLX90640 thermal matrix must have 24 rows.", "thermal_observation")
            for r_idx, row in enumerate(matrix):
                if not isinstance(row, list) or len(row) != 32:
                    raise ROSContractValidationError("INVALID_THERMAL_MATRIX", f"MLX90640 row {r_idx} must have 32 values.", "thermal_observation")
                for val in row:
                    if not _is_finite_num(val) or not (-40.0 <= float(val) <= 300.0):
                        raise ROSContractValidationError("INVALID_THERMAL_VALUE", "MLX90640 pixel out of [-40, 300] C.", "thermal_observation")
        out = dict(payload)
        out["sensor_model"] = str(payload.get("sensor_model") or "MLX90640")
        out["coord_frame"] = coord_frame
        out["timestamp"] = orig_ts
        out["is_simulation"] = is_mock
        out["confirmed_human"] = False  # MLX90640 temperature alone NEVER confirms human survivor
        return out, "VALID"

    def _norm_ai_health(self, payload: Dict[str, Any], orig_ts: float, is_mock: bool) -> Tuple[Dict[str, Any], str]:
        out = dict(payload)
        out["timestamp"] = orig_ts
        if is_mock:
            out["hardware_verified"] = False
        return out, "VALID"

    def _norm_failsafe(self, payload: Dict[str, Any], coord_frame: str, orig_ts: float) -> Tuple[Dict[str, Any], str]:
        state = str(payload.get("state") or "").upper().strip()
        if not state:
            raise ROSContractValidationError("MISSING_FAILSAFE_STATE", "failsafe_event requires 'state'.", "failsafe_event")
        out = dict(payload)
        out["state"] = state
        out["active"] = bool(payload.get("active", payload.get("triggered", state not in ("SAFE", "NORMAL"))))
        out["reason"] = str(payload.get("reason") or "NONE")
        out["action"] = str(payload.get("action") or ("RTL" if out["active"] else "NONE"))
        out["coord_frame"] = coord_frame
        out["timestamp"] = orig_ts
        return out, "VALID"
