"""
Structured Message Schemas for NIDAR AirMouse GCS.
Defines standard JSON payload schemas across Python Backend and HTML5/JS Frontend.
"""
from dataclasses import dataclass, field, asdict
from enum import Enum
import math
import time
from typing import Optional, List, Dict, Any, Tuple


class MessageType(str, Enum):
    TELEMETRY = "telemetry"
    MAP_UPDATE = "map_update"
    SURVIVOR_DETECTED = "survivor_detected"
    SURVIVOR_UPDATE = "survivor_update"
    CAMERA_FRAME = "camera_frame"
    CAMERA_STATUS = "camera_status"
    MISSION_STATUS = "mission_status"
    RADIO_STATUS = "radio_status"
    SYSTEM_HEALTH = "system_health"
    RESOURCE_STATUS = "resource_status"
    EVENT_LOG = "event_log"
    SAFETY_ALERT = "safety_alert"
    COMMAND = "command"
    COMMAND_ACK = "command_ack"
    HEARTBEAT = "heartbeat"


@dataclass
class TelemetryPayload:
    timestamp: float = field(default_factory=time.time)
    x: Optional[float] = 0.0
    y: Optional[float] = 0.0
    z: Optional[float] = 0.0
    altitude: Optional[float] = 0.0
    heading: Optional[float] = 0.0
    velocity: Optional[float] = 0.0
    roll: Optional[float] = 0.0
    pitch: Optional[float] = 0.0
    yaw: Optional[float] = 0.0
    battery_v: Optional[float] = 16.8
    battery_pct: Optional[float] = 100.0
    battery_a: Optional[float] = 0.0
    flight_mode: str = "DISARMED"
    armed: bool = False
    grid_cell: str = "A1"
    telemetry_source: str = "INTERNAL_SIMULATION"
    is_simulation: bool = True
    hardware_connected: bool = False
    mavlink_connected: bool = False
    mavlink_status: str = "SIMULATED"
    mav_sysid: Optional[int] = None
    mav_compid: Optional[int] = None
    coord_frame: str = "map"
    localization_verified: bool = True
    gps_denied_verified: bool = False
    gnss_sitl_present: bool = False
    system_status: Optional[str] = None
    estimator_status: Optional[str] = None
    heartbeat_age_s: Optional[float] = None
    last_packet_epoch: Optional[float] = None
    original_timestamp: Optional[float] = None
    receive_timestamp: Optional[float] = None
    vertical_speed: Optional[float] = 0.0
    armed_source_note: str = "SIMULATED_ARMED_NOT_PHYSICAL_MOTORS"

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.TELEMETRY.value
        return d


@dataclass
class MapUpdatePayload:
    timestamp: float = field(default_factory=time.time)
    width: int = 300
    height: int = 300
    resolution: float = 0.05
    origin_x: float = 0.0
    origin_y: float = 0.0
    # Compressed run-length or array of free/occupied coordinates for fast JSON transfer
    occupied_cells: List[Tuple[float, float]] = field(default_factory=list)
    free_cells: List[Tuple[float, float]] = field(default_factory=list)
    explored_bounds: Dict[str, float] = field(default_factory=lambda: {"min_x": 0, "max_x": 15, "min_y": 0, "max_y": 15})
    is_simulation: bool = True
    slam_mode: str = "SIMULATION"
    competition_cells_summary: Optional[Dict[str, Any]] = None

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.MAP_UPDATE.value
        return d


@dataclass
class SurvivorPayload:
    id: str                                  # e.g., "S01", "S02"
    local_x: Optional[float]                 # Local Cartesian X (m), None if unavailable
    local_y: Optional[float]                 # Local Cartesian Y (m), None if unavailable
    grid_x: Optional[int]                    # Grid column (1-based)
    grid_y: Optional[int]                    # Grid row (1-based)
    grid_cell: str                           # e.g., "B3", "F5", or "UNKNOWN"
    confidence: float                        # 0.0 - 1.0 (e.g. 0.95)
    source: str = "THERMAL"                  # "THERMAL", "RGB", "FUSED_AI", "MLX90640"
    status: str = "CONFIRMED"                # DETECTED, VERIFYING, CONFIRMED, TRACKING, LOST, REACQUIRED, UNCONFIRMED
    timestamp: str = field(default_factory=lambda: time.strftime("%H:%M:%S"))
    rgb_evidence_time: Optional[str] = None
    thermal_evidence_time: Optional[str] = None
    first_seen_ts: Optional[float] = None
    last_seen_ts: Optional[float] = None
    first_seen_str: Optional[str] = None
    last_seen_str: Optional[str] = None
    data_freshness: str = "FRESH"
    operating_profile: str = "SIMULATION"
    is_simulation: bool = True
    coord_frame: str = "map"
    uncertainty_m: Optional[float] = None
    confirmed_human: bool = True
    source_channel: str = "SIMULATION"

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = (
            MessageType.SURVIVOR_DETECTED.value
            if self.status in ("DETECTED", "CONFIRMED", "UNCONFIRMED")
            else MessageType.SURVIVOR_UPDATE.value
        )
        d["x"] = self.local_x
        d["y"] = self.local_y
        return d


@dataclass
class CameraFramePayload:
    camera_id: str                           # "rgb" or "thermal"
    frame_base64: str                        # Base64 encoded JPEG
    timestamp: float = field(default_factory=time.time)
    fps: float = 0.0
    status: str = "LIVE"                     # "LIVE", "SIMULATED", "NO_SIGNAL"

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.CAMERA_FRAME.value
        return d


@dataclass
class MissionStatusPayload:
    state: str = "IDLE"
    elapsed_time: str = "00:00"
    progress: float = 0.0
    survivor_count: int = 0
    armed: bool = False
    is_simulation: bool = True
    slam_mode: str = "SIMULATION"

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.MISSION_STATUS.value
        return d


@dataclass
class RadioStatusPayload:
    connected: bool = False
    signal_quality: str = "NO SIGNAL"        # "GOOD", "FAIR", "POOR", "NO SIGNAL"
    rssi_dbm: float = 0.0                    # e.g. -68 dBm
    packet_loss_pct: float = 0.0             # e.g. 0.5%
    latency_ms: float = 0.0                  # e.g. 24 ms
    packets_received: int = 0
    last_packet_timestamp: float = field(default_factory=time.time)
    radio_type: str = "SIMULATED_SIK_433MHZ_100MW"
    is_virtual: bool = True
    transport_mode: str = "VIRTUAL_SERIAL"   # "VIRTUAL_SERIAL" vs "PHYSICAL_SERIAL"
    corrupt_packets: int = 0
    packets_lost: int = 0
    reconnect_attempts: int = 0
    link_state: str = "DISCONNECTED"         # "CONNECTED", "LINK_LOST", "RECONNECTING", "DISCONNECTED"
    video_over_rf_supported: bool = False
    rejected_video_packets: int = 0
    configured_port: str = ""
    operating_profile: str = "SIMULATION"
    duplicate_packets: int = 0
    out_of_order_packets: int = 0
    dropped_packets: int = 0
    rf_dropped_tx_packets: int = 0
    ws_dropped_video_frames: int = 0
    critical_delivery_failures: int = 0
    queue_dropped_by_category: Dict[str, int] = field(default_factory=dict)
    pending_acks: int = 0
    queue_depth: int = 0
    simulated_throughput_bps: float = 0.0
    last_error: Optional[str] = None
    data_stale: bool = False

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.RADIO_STATUS.value
        return d


@dataclass
class SystemHealthPayload:
    backend_status: str = "CONNECTED"
    websocket_status: str = "CONNECTED"
    simulator_status: str = "RUNNING"
    rgb_camera_status: str = "SIMULATED"
    thermal_camera_status: str = "SIMULATED"
    mapping_status: str = "ACTIVE"
    ekf_status: str = "HEALTHY"
    optical_flow_status: str = "HEALTHY"
    lidar_status: str = "HEALTHY"
    last_telemetry_time: float = 0.0
    last_map_time: float = 0.0
    last_survivor_time: float = 0.0
    profile: str = "SIMULATION"
    thermal_array_status: str = "SIMULATED"
    stereo_camera_status: str = "UNVERIFIED"
    rangefinder_status: str = "UNVERIFIED"
    ai_accelerator_status: str = "UNVERIFIED"
    flight_controller_status: str = "SIMULATED"
    radio_status: str = "SIMULATED"
    compute_platform: str = "Raspberry Pi 5 (8GB)"
    thermal_sensor_model: str = "MLX90640 (32x24)"
    thermal_sensor_verified: bool = False
    ai_accelerator_model: str = "Hailo-8L (13 TOPS)"
    ai_backend_mode: str = "auto"
    flight_controller_model: str = "Pixhawk 6C"
    power_module_model: str = "PM02 (6S 10000mAh)"
    radio_model: str = "433 MHz SiK 100mW"
    hardware_available: bool = False
    optional_sensors: Dict[str, str] = field(default_factory=dict)
    subsystems: Dict[str, Any] = field(default_factory=dict)
    hailo_status: Dict[str, Any] = field(default_factory=dict)
    thermal_status_detail: Dict[str, Any] = field(default_factory=dict)
    pixhawk_status: Dict[str, Any] = field(default_factory=dict)
    resource_summary: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.SYSTEM_HEALTH.value
        return d


@dataclass
class EventPayload:
    timestamp: str = field(default_factory=lambda: time.strftime("%H:%M:%S"))
    level: str = "INFO"                      # "INFO", "SUCCESS", "WARNING", "ERROR", "CRITICAL"
    category: str = "SYSTEM"                 # "SYSTEM", "MISSION", "SURVIVOR", "RADIO", "SAFETY"
    message: str = ""

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["type"] = MessageType.EVENT_LOG.value
        return d


@dataclass
class CommandPayload:
    action: str                              # "connect", "start_mission", "abort_mission", "reset", "pause", "simulate_survivor"
    params: Dict[str, Any] = field(default_factory=dict)


@dataclass
class ErrorPayload:
    code: str
    message: str
    action: str = ""
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "type": "error",
            "code": self.code,
            "message": self.message,
            "action": self.action,
            "timestamp": self.timestamp,
        }


VALID_CLIENT_ACTIONS = frozenset({
    "connect",
    "disconnect",
    "arm",
    "arm_drone",
    "disarm",
    "disarm_drone",
    "takeoff",
    "land",
    "set_mode",
    "rtl",
    "pause",
    "pause_autonomy",
    "resume",
    "resume_autonomy",
    "start_mission",
    "abort_mission",
    "abort",
    "reset",
    "simulate_survivor",
    "set_slam_mode",
    "set_telemetry_source",
    "connect_sitl",
    "disconnect_sitl",
    "set_competition_mode",
    "record_penalty",
    "trigger_autonomous_exit",
    "freeze_competition_evidence",
    "write_waypoints",
    "read_waypoints",
    "calibrate_imu",
    "calibrate_compass",
    "calibrate_radio",
    "calibrate_esc",
    "esc_calibration",
    "set_parameters",
    "get_parameters",
    "reboot_autopilot",
    "reboot_fcu",
    "drop_payload",
    "trigger_servo",
    "set_speed",
    "set_return_alt",
    "save_flight_modes",
})

ALLOWED_FLIGHT_MODES = frozenset({
    "GUIDED",
    "GUIDED_NOGPS",
    "AUTO",
    "LOITER",
    "LAND",
    "RTL",
    "STABILIZE",
    "ALTHOLD",
    "BRAKE",
    "POSHOLD",
})


class ClientMessageValidationError(ValueError):
    """Raised when an incoming WebSocket/HTTP command fails schema validation."""

    def __init__(self, code: str, message: str, action: str = ""):
        super().__init__(message)
        self.code = code
        self.message = message
        self.action = action


def _ensure_finite_numbers(obj: Any, path: str = "params", depth: int = 0) -> None:
    if depth > 8:
        raise ClientMessageValidationError("INVALID_PARAMS", "Nested parameter depth exceeds limit (8).")
    if isinstance(obj, bool):
        return
    if isinstance(obj, (int, float)):
        if not math.isfinite(float(obj)):
            raise ClientMessageValidationError("NON_FINITE_NUMBER", f"Non-finite numeric value at '{path}'.")
        return
    if isinstance(obj, dict):
        if len(obj) > 250:
            raise ClientMessageValidationError("INVALID_PARAMS", f"Dictionary at '{path}' exceeds max entries (250).")
        for k, v in obj.items():
            if not isinstance(k, str) or len(k) > 64:
                raise ClientMessageValidationError("INVALID_PARAMS", f"Invalid key at '{path}'.")
            _ensure_finite_numbers(v, f"{path}.{k}", depth + 1)
    elif isinstance(obj, list):
        if len(obj) > 500:
            raise ClientMessageValidationError("INVALID_PARAMS", f"List at '{path}' exceeds max length (500).")
        for idx, item in enumerate(obj):
            _ensure_finite_numbers(item, f"{path}[{idx}]", depth + 1)


def _as_finite_float(val: Any, name: str, min_val: float, max_val: float, action: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ClientMessageValidationError("INVALID_TYPE", f"Parameter '{name}' must be a finite number.", action)
    fval = float(val)
    if not math.isfinite(fval):
        raise ClientMessageValidationError("NON_FINITE_NUMBER", f"Parameter '{name}' must be finite.", action)
    if fval < min_val or fval > max_val:
        raise ClientMessageValidationError(
            "OUT_OF_RANGE",
            f"Parameter '{name}' must be between {min_val} and {max_val}.",
            action,
        )
    return fval


MAX_DRAFT_WAYPOINTS = 200


def validate_client_message(raw_data: Any, *, max_waypoints: int = MAX_DRAFT_WAYPOINTS) -> Tuple[str, Dict[str, Any]]:
    """
    Validates an incoming client command payload.
    Returns normalized (action, params) or raises ClientMessageValidationError.
    """
    if not isinstance(raw_data, dict):
        raise ClientMessageValidationError("INVALID_SCHEMA", "Command payload must be a JSON object.")

    raw_action = raw_data.get("action")
    if raw_action is None:
        raw_action = raw_data.get("command")
    if not isinstance(raw_action, str) or not raw_action.strip():
        raise ClientMessageValidationError("MISSING_FIELD", "Missing required string field 'action'.")

    norm_action = raw_action.lower().strip()
    if len(norm_action) > 64:
        raise ClientMessageValidationError("UNKNOWN_ACTION", "Action name exceeds max length.", norm_action[:64])
    if norm_action not in VALID_CLIENT_ACTIONS:
        raise ClientMessageValidationError("UNKNOWN_ACTION", f"Unsupported action '{norm_action}'.", norm_action)

    if "params" in raw_data and raw_data["params"] is not None:
        if not isinstance(raw_data["params"], dict):
            raise ClientMessageValidationError("INVALID_TYPE", "Field 'params' must be a JSON object.", norm_action)
        params = dict(raw_data["params"])
    else:
        params = {k: v for k, v in raw_data.items() if k not in ("action", "command", "type")}

    _ensure_finite_numbers(params, "params")

    # Per-action field validation
    if norm_action == "takeoff" and "altitude" in params:
        params["altitude"] = _as_finite_float(params["altitude"], "altitude", 0.2, 50.0, norm_action)
    elif norm_action == "set_speed":
        if "speed" not in params:
            raise ClientMessageValidationError("MISSING_FIELD", "Parameter 'speed' is required.", norm_action)
        params["speed"] = _as_finite_float(params["speed"], "speed", 0.1, 15.0, norm_action)
    elif norm_action == "set_return_alt":
        if "alt" not in params:
            raise ClientMessageValidationError("MISSING_FIELD", "Parameter 'alt' is required.", norm_action)
        params["alt"] = _as_finite_float(params["alt"], "alt", 0.5, 50.0, norm_action)
    elif norm_action == "set_mode":
        mode = params.get("mode")
        if not isinstance(mode, str) or not mode.strip():
            raise ClientMessageValidationError("MISSING_FIELD", "Parameter 'mode' must be a non-empty string.", norm_action)
        norm_mode = mode.upper().strip()
        if norm_mode not in ALLOWED_FLIGHT_MODES:
            raise ClientMessageValidationError("INVALID_PARAMS", f"Unsupported flight mode '{norm_mode}'.", norm_action)
        params["mode"] = norm_mode
    elif norm_action == "set_slam_mode":
        mode = params.get("mode")
        if not isinstance(mode, str) or mode.upper().strip() not in ("SIMULATION", "REALTIME"):
            raise ClientMessageValidationError("INVALID_PARAMS", "SLAM mode must be 'SIMULATION' or 'REALTIME'.", norm_action)
        params["mode"] = mode.upper().strip()
    elif norm_action in ("set_telemetry_source", "connect_sitl"):
        if "telemetry_source" in params:
            tsrc = params.get("telemetry_source")
            if not isinstance(tsrc, str) or tsrc.upper().strip() not in ("INTERNAL_SIMULATION", "EXTERNAL_SITL", "MOCK_ROS_INTERFACE", "PHYSICAL_HARDWARE"):
                raise ClientMessageValidationError("INVALID_PARAMS", "Invalid telemetry_source.", norm_action)
            params["telemetry_source"] = tsrc.upper().strip()
        if "endpoint" in params and params["endpoint"] is not None:
            if not isinstance(params["endpoint"], str) or len(params["endpoint"]) > 128:
                raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'endpoint' must be a short string.", norm_action)
        for fk in ("origin_offset_x_m", "origin_offset_y_m", "yaw_offset_deg"):
            if fk in params and params[fk] is not None:
                params[fk] = _as_finite_float(params[fk], fk, -500.0, 500.0, norm_action)
    elif norm_action == "simulate_survivor":
        if "x" in params:
            params["x"] = _as_finite_float(params["x"], "x", -100.0, 200.0, norm_action)
        if "y" in params:
            params["y"] = _as_finite_float(params["y"], "y", -100.0, 200.0, norm_action)
        conf_key = "confidence" if "confidence" in params else ("conf" if "conf" in params else None)
        if conf_key is not None:
            params[conf_key] = _as_finite_float(params[conf_key], conf_key, 0.0, 1.0, norm_action)
        if "source" in params:
            if not isinstance(params["source"], str) or len(params["source"]) > 32:
                raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'source' must be a short string.", norm_action)
    elif norm_action == "write_waypoints":
        wps = params.get("waypoints")
        if not isinstance(wps, list):
            raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'waypoints' must be a list.", norm_action)
        limit = max(1, min(MAX_DRAFT_WAYPOINTS, int(max_waypoints or MAX_DRAFT_WAYPOINTS)))
        if len(wps) > limit:
            raise ClientMessageValidationError("OUT_OF_RANGE", f"Waypoint count exceeds limit ({limit}).", norm_action)
        for idx, wp in enumerate(wps):
            if not isinstance(wp, dict):
                raise ClientMessageValidationError("INVALID_TYPE", f"Waypoint #{idx} must be an object.", norm_action)
            if "alt" in wp and wp["alt"] is not None:
                _as_finite_float(wp["alt"], f"waypoints[{idx}].alt", -10.0, 100.0, norm_action)
            if "lat" in wp and wp["lat"] is not None:
                _as_finite_float(wp["lat"], f"waypoints[{idx}].lat", -90.0, 90.0, norm_action)
            if "lon" in wp and wp["lon"] is not None:
                _as_finite_float(wp["lon"], f"waypoints[{idx}].lon", -180.0, 180.0, norm_action)
            if "x" in wp and wp["x"] is not None:
                _as_finite_float(wp["x"], f"waypoints[{idx}].x", -200.0, 200.0, norm_action)
            if "y" in wp and wp["y"] is not None:
                _as_finite_float(wp["y"], f"waypoints[{idx}].y", -200.0, 200.0, norm_action)
    elif norm_action in ("calibrate_esc", "esc_calibration"):
        if "confirm_props_removed" in params and not isinstance(params["confirm_props_removed"], bool):
            raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'confirm_props_removed' must be boolean.", norm_action)
    elif norm_action == "set_parameters":
        p_dict = params.get("parameters")
        if not isinstance(p_dict, dict):
            raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'parameters' must be an object.", norm_action)
        for k, v in p_dict.items():
            if not isinstance(k, str) or not k.strip() or len(k) > 32:
                raise ClientMessageValidationError("INVALID_PARAMS", "Invalid parameter name.", norm_action)
            if isinstance(v, bool) or not isinstance(v, (int, float, str)):
                raise ClientMessageValidationError("INVALID_TYPE", f"Invalid parameter value type for '{k}'.", norm_action)
            if isinstance(v, (int, float)) and not math.isfinite(float(v)):
                raise ClientMessageValidationError("NON_FINITE_NUMBER", f"Parameter '{k}' must be finite.", norm_action)
    elif norm_action == "save_flight_modes":
        modes = params.get("modes")
        if not isinstance(modes, list) or len(modes) != 6 or not all(isinstance(m, str) and m.strip() for m in modes):
            raise ClientMessageValidationError("INVALID_PARAMS", "Parameter 'modes' must be a list of 6 mode names.", norm_action)
    elif norm_action in ("drop_payload", "trigger_servo"):
        if "pin" in params:
            pin = _as_finite_float(params["pin"], "pin", 1, 16, norm_action)
            params["pin"] = int(pin)
        if "pwm" in params:
            pwm = _as_finite_float(params["pwm"], "pwm", 800, 2200, norm_action)
            params["pwm"] = int(pwm)
    elif norm_action in ("abort_mission", "abort") and "reason" in params:
        if not isinstance(params["reason"], str) or len(params["reason"]) > 200:
            raise ClientMessageValidationError("INVALID_TYPE", "Parameter 'reason' must be a string <= 200 chars.", norm_action)

    return norm_action, params
