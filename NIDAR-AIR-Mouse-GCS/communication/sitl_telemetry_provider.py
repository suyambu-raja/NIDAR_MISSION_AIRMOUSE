"""
Headless, PySide6-Independent Read-Only ArduPilot SITL MAVLink Telemetry Adapter.

Design guarantees:
  - Zero PySide6 / Qt imports (safe for asyncio/aiohttp backend and headless CLI/tests).
  - Strictly passive / read-only: NEVER sends ARM, DISARM, TAKEOFF, LAND, RTL,
    SET_MODE, parameter writes, calibration, motor test, mission, or data-stream TX packets.
  - Rejects physical serial ports (COMx, /dev/tty*, serial:*); accepts simulated network
    UDP/TCP endpoints only.
  - Parses HEARTBEAT, ATTITUDE, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, SYS_STATUS,
    BATTERY_STATUS, VFR_HUD, GPS_RAW_INT, EKF_STATUS_REPORT, and STATUSTEXT with
    finite-number checks, MAVLink sentinel filtering, explicit unavailable fields (None),
    NED -> ENU validated frame transformation, and bounded staleness tracking.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
import re
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None  # type: ignore[assignment]

from mapping.grid_manager import GridManager

TARGET_MAVLINK_MESSAGES: Tuple[str, ...] = (
    "HEARTBEAT",
    "ATTITUDE",
    "LOCAL_POSITION_NED",
    "GLOBAL_POSITION_INT",
    "SYS_STATUS",
    "BATTERY_STATUS",
    "VFR_HUD",
    "GPS_RAW_INT",
    "EKF_STATUS_REPORT",
    "STATUSTEXT",
)

PHYSICAL_SERIAL_RE = re.compile(r"^(COM\d+|/dev/tty\S+)$", re.IGNORECASE)
NETWORK_ENDPOINT_RE = re.compile(r"^(udp|udpin|udpout|udpbcast|tcp|tcpin):[^\s]+:\d{1,5}$", re.IGNORECASE)


def validate_sitl_udp_endpoint(endpoint: str) -> Tuple[bool, str]:
    """
    Validates that the endpoint is a simulated network MAVLink connection string.
    Rejects physical serial paths (COMx, /dev/tty*, serial:...) and malformed URIs.
    """
    if not isinstance(endpoint, str) or not endpoint.strip():
        return False, "Endpoint must be a non-empty MAVLink simulation string (e.g. udpin:127.0.0.1:14550)."
    cleaned = endpoint.strip()
    if PHYSICAL_SERIAL_RE.match(cleaned) or cleaned.lower().startswith("serial"):
        return False, f"Physical serial endpoint '{cleaned}' is blocked in read-only SITL telemetry adapter."
    if not NETWORK_ENDPOINT_RE.match(cleaned):
        return False, f"Invalid SITL endpoint '{cleaned}'. Expected udp:/udpin:/udpout:/udpbcast:/tcp:host:port."
    try:
        port_num = int(cleaned.rsplit(":", 1)[1])
        if not (1 <= port_num <= 65535):
            return False, f"Invalid port {port_num}; must be 1..65535."
    except ValueError:
        return False, f"Invalid port in endpoint '{cleaned}'."
    return True, cleaned


def _finite_float_or_none(val: Any) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _finite_int_or_none(val: Any) -> Optional[int]:
    if val is None or isinstance(val, bool):
        return None
    try:
        return int(val)
    except (TypeError, ValueError):
        return None


def _mav_enum_name(group: str, value: int, fallback: str) -> str:
    if mavutil is None:
        return f"{fallback}_{value}"
    try:
        enum_map = mavutil.mavlink.enums.get(group, {})
        entry = enum_map.get(int(value))
        return str(entry.name) if entry is not None else f"{fallback}_{value}"
    except Exception:
        return f"{fallback}_{value}"


@dataclass
class SITLFrameTransform:
    """Explicit transform parameters mapping SITL ENU coordinates into GCS map coordinates."""

    verified: bool = True
    origin_offset_x_m: float = 0.0
    origin_offset_y_m: float = 0.0
    yaw_offset_deg: float = 0.0
    verification_evidence: Optional[str] = None
    landmark_max_error_m: Optional[float] = None

    def is_valid(self) -> bool:
        return (
            bool(self.verified)
            and math.isfinite(float(self.origin_offset_x_m))
            and math.isfinite(float(self.origin_offset_y_m))
            and math.isfinite(float(self.yaw_offset_deg))
        )

    def ned_to_gcs_map(self, north_m: float, east_m: float, down_m: float) -> Tuple[Optional[float], Optional[float], Optional[float], str, bool]:
        """
        Converts MAVLink LOCAL_POSITION_NED -> base ENU (east, north, -down), then applies
        the configured explicit map frame offset/rotation when verified.
        Returns (x_m, y_m, z_m, coord_frame, localization_verified).
        """
        if not (math.isfinite(north_m) and math.isfinite(east_m) and math.isfinite(down_m)):
            return None, None, None, "MAV_FRAME_LOCAL_NED_INVALID", False
        enu_x = east_m
        enu_y = north_m
        enu_z = -down_m
        if not self.is_valid():
            return None, None, round(enu_z, 3), "MAV_FRAME_LOCAL_NED_UNVERIFIED", False

        rad = math.radians(float(self.yaw_offset_deg))
        cos_a = math.cos(rad)
        sin_a = math.sin(rad)
        rx = enu_x * cos_a - enu_y * sin_a + float(self.origin_offset_x_m)
        ry = enu_x * sin_a + enu_y * cos_a + float(self.origin_offset_y_m)
        return round(rx, 3), round(ry, 3), round(enu_z, 3), "map", True


class HeadlessSITLTelemetryProvider:
    """
    Passive, thread-backed MAVLink telemetry adapter for external ArduPilot SITL.
    Strictly read-only (outbound MAVLink transmissions are structurally absent).
    """

    def __init__(
        self,
        endpoint: str = "udpin:127.0.0.1:14550",
        *,
        grid_manager: Optional[GridManager] = None,
        frame_transform: Optional[SITLFrameTransform] = None,
        heartbeat_timeout_s: float = 2.5,
        stale_timeout_s: float = 2.5,
        reconnect_delay_s: float = 1.0,
        queue_maxlen: int = 256,
        connection_factory: Optional[Callable[[str], Any]] = None,
        time_fn: Optional[Callable[[], float]] = None,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ):
        self.endpoint = str(endpoint or "udpin:127.0.0.1:14550").strip()
        self.grid_manager = grid_manager or GridManager(15.0, 15.0, 1.0)
        self.frame_transform = frame_transform or SITLFrameTransform()
        self.heartbeat_timeout_s = max(0.2, float(heartbeat_timeout_s))
        self.stale_timeout_s = max(0.2, float(stale_timeout_s))
        self.reconnect_delay_s = max(0.1, float(reconnect_delay_s))
        self._connection_factory = connection_factory
        self._time_fn: Callable[[], float] = time_fn or time.time
        self._mono_fn: Callable[[], float] = monotonic_fn or time.monotonic

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._mav: Any = None

        self._packet_queue: Deque[Dict[str, Any]] = deque(maxlen=max(16, int(queue_maxlen)))
        self._status_texts: Deque[Dict[str, Any]] = deque(maxlen=32)
        self._seen_signatures: Deque[Tuple[str, Optional[int], str]] = deque(maxlen=200)

        self._reset_state_locked()

    def _reset_state_locked(self) -> None:
        self._connection_state: str = "DISCONNECTED"
        self._last_error: Optional[str] = None
        self._reconnect_attempts: int = 0
        self._packets_received: int = 0
        self._bad_packets: int = 0
        self._duplicate_packets: int = 0
        self._outbound_tx_count: int = 0  # Architectural invariant: ALWAYS 0
        self._message_counts: Dict[str, int] = {}

        self._last_heartbeat_epoch: Optional[float] = None
        self._last_heartbeat_mono: Optional[float] = None
        self._last_packet_epoch: Optional[float] = None
        self._last_packet_mono: Optional[float] = None
        self._last_source_boot_ms: Dict[str, int] = {}

        self._mav_sysid: Optional[int] = None
        self._mav_compid: Optional[int] = None
        self._vehicle_type: Optional[str] = None
        self._autopilot_type: Optional[str] = None
        self._system_status: Optional[str] = None
        self._armed: Optional[bool] = None
        self._flight_mode: Optional[str] = None

        self._roll_deg: Optional[float] = None
        self._pitch_deg: Optional[float] = None
        self._yaw_deg: Optional[float] = None
        self._heading_deg: Optional[float] = None

        self._x_m: Optional[float] = None
        self._y_m: Optional[float] = None
        self._z_m: Optional[float] = None
        self._altitude_m: Optional[float] = None
        self._groundspeed_mps: Optional[float] = None
        self._vertical_speed_mps: Optional[float] = None
        self._coord_frame: str = "UNVERIFIED"
        self._localization_verified: bool = False
        self._grid_cell: str = "UNVERIFIED"
        self._raw_mavlink_ned: Optional[Dict[str, Any]] = None

        self._battery_v: Optional[float] = None
        self._battery_a: Optional[float] = None
        self._battery_pct: Optional[float] = None
        self._estimator_status: Optional[str] = None
        self._ekf_flags: Optional[int] = None
        self._gnss_reference: Optional[Dict[str, Any]] = None
        self._original_timestamp_ms: Optional[int] = None

        self._packet_queue.clear()
        self._status_texts.clear()
        self._seen_signatures.clear()

    def clear_state(self) -> None:
        with self._lock:
            self._reset_state_locked()

    def configure(
        self,
        *,
        endpoint: Optional[str] = None,
        frame_transform: Optional[SITLFrameTransform] = None,
        grid_manager: Optional[GridManager] = None,
    ) -> Tuple[bool, Optional[str]]:
        if endpoint is not None:
            ok, res = validate_sitl_udp_endpoint(endpoint)
            if not ok:
                return False, res
            with self._lock:
                self.endpoint = res
        if frame_transform is not None:
            with self._lock:
                self.frame_transform = frame_transform
        if grid_manager is not None:
            with self._lock:
                self.grid_manager = grid_manager
        return True, None

    def start(self, endpoint: Optional[str] = None) -> Tuple[bool, Optional[str]]:
        if endpoint is not None:
            ok, err = self.configure(endpoint=endpoint)
            if not ok:
                with self._lock:
                    self._connection_state = "ERROR"
                    self._last_error = err
                return False, err
        else:
            ok, clean_or_err = validate_sitl_udp_endpoint(self.endpoint)
            if not ok:
                with self._lock:
                    self._connection_state = "ERROR"
                    self._last_error = clean_or_err
                return False, clean_or_err
            self.endpoint = clean_or_err

        if self._connection_factory is None and mavutil is None:
            msg = "pymavlink is unavailable; cannot start external SITL listener."
            with self._lock:
                self._connection_state = "ERROR"
                self._last_error = msg
            return False, msg

        if self._thread is not None and self._thread.is_alive():
            return True, None

        self._stop_event.clear()
        with self._lock:
            self._reset_state_locked()
            self._connection_state = "CONNECTING"
        self._thread = threading.Thread(
            target=self._reader_loop,
            name="NIDAR-SITL-ReadOnly-RX",
            daemon=True,
        )
        self._thread.start()
        return True, None

    def stop(self, timeout_s: float = 1.5) -> None:
        self._stop_event.set()
        self._close_mav_socket()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None
        with self._lock:
            self._connection_state = "DISCONNECTED"

    def _close_mav_socket(self) -> None:
        mav_ref = self._mav
        self._mav = None
        if mav_ref is not None:
            try:
                mav_ref.close()
            except Exception:
                pass

    def _open_connection(self, ep: str) -> Any:
        if self._connection_factory is not None:
            return self._connection_factory(ep)
        # Passive read-only connection: never calls write/send/set_mode/request_data_stream
        return mavutil.mavlink_connection(ep, source_system=250, autoreconnect=False)

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                if self._mav is None:
                    with self._lock:
                        ep = self.endpoint
                        if self._connection_state not in ("CONNECTED", "STALE"):
                            self._connection_state = "CONNECTING"
                    self._mav = self._open_connection(ep)

                msg = self._mav.recv_match(blocking=True, timeout=0.1)
                if self._stop_event.is_set():
                    break
                if msg is None:
                    self._refresh_connection_liveness()
                    continue
                self.ingest_mavlink_message(msg)
            except Exception as exc:
                with self._lock:
                    self._last_error = f"{type(exc).__name__}: {exc}"
                    self._connection_state = "ERROR"
                    self._reconnect_attempts += 1
                self._close_mav_socket()
                if self._stop_event.wait(self.reconnect_delay_s):
                    break
        self._close_mav_socket()

    def _refresh_connection_liveness(self) -> None:
        now_m = self._mono_fn()
        with self._lock:
            if self._last_heartbeat_mono is not None:
                hb_age = max(0.0, now_m - self._last_heartbeat_mono)
                pkt_age = max(0.0, now_m - (self._last_packet_mono or self._last_heartbeat_mono))
                if hb_age > self.heartbeat_timeout_s or pkt_age > self.stale_timeout_s:
                    self._connection_state = "STALE"

    def ingest_mavlink_message(
        self,
        msg: Any,
        *,
        now_epoch: Optional[float] = None,
        now_mono: Optional[float] = None,
    ) -> Tuple[bool, str]:
        """
        Validates and normalizes a single decoded MAVLink message into GCS telemetry state.
        Returns (accepted, message_type_or_reason). Safe to call synchronously in unit tests
        or from the background UDP reader thread.
        """
        ts_wall = float(now_epoch if now_epoch is not None else self._time_fn())
        ts_mono = float(now_mono if now_mono is not None else self._mono_fn())

        try:
            mtype = str(msg.get_type())
        except Exception:
            with self._lock:
                self._bad_packets += 1
            return False, "INVALID_MESSAGE_OBJECT"

        if mtype == "BAD_DATA":
            with self._lock:
                self._bad_packets += 1
                self._last_error = f"BAD_DATA: {getattr(msg, 'reason', 'CRC/framing error')}"
            return False, "BAD_DATA"

        if mtype not in TARGET_MAVLINK_MESSAGES:
            return False, f"UNSUPPORTED_{mtype}"

        # Ignore our own hypothetical GCS heartbeat (250+) if loopback echoes exist
        try:
            src_sys = int(msg.get_srcSystem())
            src_comp = int(msg.get_srcComponent())
        except Exception:
            src_sys = 1
            src_comp = 1

        boot_ms = _finite_int_or_none(getattr(msg, "time_boot_ms", None))
        if boot_ms is not None and boot_ms < 0:
            boot_ms = None

        sig = (mtype, boot_ms, f"{src_sys}:{src_comp}")
        with self._lock:
            if boot_ms is not None and mtype in ("ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT"):
                if sig in self._seen_signatures:
                    self._duplicate_packets += 1
                    return False, f"DUPLICATE_{mtype}"
                self._seen_signatures.append(sig)
                self._original_timestamp_ms = boot_ms

            parsed_ok, info = self._apply_message_locked(msg, mtype, src_sys, src_comp, boot_ms, ts_wall, ts_mono)
            if not parsed_ok:
                self._bad_packets += 1
                self._last_error = info
                return False, info

            self._packets_received += 1
            self._message_counts[mtype] = self._message_counts.get(mtype, 0) + 1
            self._last_packet_epoch = ts_wall
            self._last_packet_mono = ts_mono
            if mtype == "HEARTBEAT":
                self._last_heartbeat_epoch = ts_wall
                self._last_heartbeat_mono = ts_mono
                self._connection_state = "CONNECTED"
            elif self._last_heartbeat_mono is not None:
                hb_age = max(0.0, ts_mono - self._last_heartbeat_mono)
                self._connection_state = "CONNECTED" if hb_age <= self.heartbeat_timeout_s else "STALE"

            self._packet_queue.append({
                "type": mtype,
                "timestamp": ts_wall,
                "src_system": src_sys,
                "src_component": src_comp,
                "info": info,
            })
            return True, mtype

    def _apply_message_locked(
        self,
        msg: Any,
        mtype: str,
        src_sys: int,
        src_comp: int,
        boot_ms: Optional[int],
        ts_wall: float,
        ts_mono: float,
    ) -> Tuple[bool, str]:
        if mtype == "HEARTBEAT":
            base_mode = _finite_int_or_none(getattr(msg, "base_mode", None))
            if base_mode is None:
                return False, "HEARTBEAT missing base_mode"
            armed = bool(mavutil and (base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
            if mavutil is not None:
                try:
                    flight_mode = str(mavutil.mode_string_v10(msg))
                except Exception:
                    flight_mode = str(getattr(msg, "custom_mode", "UNKNOWN"))
            else:
                flight_mode = str(getattr(msg, "custom_mode", "UNKNOWN"))

            sys_st_raw = _finite_int_or_none(getattr(msg, "system_status", None))
            sys_st = _mav_enum_name("MAV_STATE", sys_st_raw, "MAV_STATE") if sys_st_raw is not None else "UNKNOWN"
            vtype = _mav_enum_name("MAV_TYPE", int(getattr(msg, "type", 0)), "MAV_TYPE")
            aptype = _mav_enum_name("MAV_AUTOPILOT", int(getattr(msg, "autopilot", 0)), "MAV_AUTOPILOT")

            self._mav_sysid = src_sys
            self._mav_compid = src_comp
            self._vehicle_type = vtype
            self._autopilot_type = aptype
            self._system_status = sys_st
            self._armed = armed
            self._flight_mode = flight_mode
            self._last_error = None
            return True, f"{flight_mode} ({'ARMED' if armed else 'DISARMED'})"

        if mtype == "ATTITUDE":
            roll = _finite_float_or_none(getattr(msg, "roll", None))
            pitch = _finite_float_or_none(getattr(msg, "pitch", None))
            yaw = _finite_float_or_none(getattr(msg, "yaw", None))
            if roll is None or pitch is None or yaw is None:
                return False, "ATTITUDE contains non-finite or missing roll/pitch/yaw"
            self._roll_deg = round(math.degrees(roll), 2)
            self._pitch_deg = round(math.degrees(pitch), 2)
            self._yaw_deg = round((math.degrees(yaw) + 360.0) % 360.0, 2)
            if self._heading_deg is None:
                self._heading_deg = self._yaw_deg
            return True, f"R={self._roll_deg} P={self._pitch_deg} Y={self._yaw_deg}"

        if mtype == "LOCAL_POSITION_NED":
            nx = _finite_float_or_none(getattr(msg, "x", None))
            ey = _finite_float_or_none(getattr(msg, "y", None))
            dz = _finite_float_or_none(getattr(msg, "z", None))
            vx = _finite_float_or_none(getattr(msg, "vx", 0.0))
            vy = _finite_float_or_none(getattr(msg, "vy", 0.0))
            vz = _finite_float_or_none(getattr(msg, "vz", 0.0))
            if nx is None or ey is None or dz is None or vx is None or vy is None or vz is None:
                return False, "LOCAL_POSITION_NED contains non-finite coordinates or velocities"

            self._raw_mavlink_ned = {
                "frame": "MAV_FRAME_LOCAL_NED",
                "north_m": round(nx, 4),
                "east_m": round(ey, 4),
                "down_m": round(dz, 4),
                "vx_mps": round(vx, 3),
                "vy_mps": round(vy, 3),
                "vz_mps": round(vz, 3),
                "time_boot_ms": boot_ms,
            }
            gx, gy, gz, frame_name, loc_ok = self.frame_transform.ned_to_gcs_map(nx, ey, dz)
            self._coord_frame = frame_name
            self._localization_verified = loc_ok
            self._groundspeed_mps = round(math.hypot(vx, vy), 3)
            self._vertical_speed_mps = round(-vz, 3)

            if loc_ok and gx is not None and gy is not None:
                self._x_m = gx
                self._y_m = gy
                self._z_m = gz
                self._altitude_m = gz
                loc = self.grid_manager.localize_metric(gx, gy, coord_frame=frame_name)
                self._grid_cell = str(loc.get("grid_cell", "UNVERIFIED"))
            else:
                self._x_m = None
                self._y_m = None
                self._z_m = gz
                self._altitude_m = gz
                self._grid_cell = "UNVERIFIED"
            return True, f"frame={frame_name} cell={self._grid_cell}"

        if mtype == "GLOBAL_POSITION_INT":
            lat_raw = _finite_float_or_none(getattr(msg, "lat", None))
            lon_raw = _finite_float_or_none(getattr(msg, "lon", None))
            rel_alt = _finite_float_or_none(getattr(msg, "relative_alt", None))
            hdg_raw = _finite_float_or_none(getattr(msg, "hdg", None))
            if lat_raw is None or lon_raw is None:
                return False, "GLOBAL_POSITION_INT missing lat/lon"
            lat_deg = round(lat_raw / 1e7, 7)
            lon_deg = round(lon_raw / 1e7, 7)
            rel_m = round(rel_alt / 1000.0, 3) if rel_alt is not None else None
            hdg_deg = round(hdg_raw / 100.0, 2) if (hdg_raw is not None and int(hdg_raw) != 65535) else None
            prev = dict(self._gnss_reference or {})
            prev.update({
                "frame": "WGS84_GNSS_SITL_ONLY",
                "lat_deg": lat_deg,
                "lon_deg": lon_deg,
                "relative_alt_m": rel_m,
                "hdg_deg": hdg_deg,
                "note": "Geographic SITL coordinate only; NEVER used as indoor GCS map coordinate.",
            })
            self._gnss_reference = prev
            return True, f"lat={lat_deg:.5f},lon={lon_deg:.5f}"

        if mtype == "SYS_STATUS":
            vb = _finite_int_or_none(getattr(msg, "voltage_battery", None))
            ib = _finite_int_or_none(getattr(msg, "current_battery", None))
            rem = _finite_int_or_none(getattr(msg, "battery_remaining", None))
            health_mask = _finite_int_or_none(getattr(msg, "onboard_control_sensors_health", None))
            if vb is not None and vb != 65535 and vb >= 0:
                self._battery_v = round(vb / 1000.0, 2)
            if ib is not None and ib != -1:
                self._battery_a = round(ib / 100.0, 2)
            if rem is not None and 0 <= rem <= 100:
                self._battery_pct = round(float(rem), 1)
            if mavutil is not None and health_mask is not None:
                ahrs_ok = (health_mask & mavutil.mavlink.MAV_SYS_STATUS_AHRS) != 0
                if self._estimator_status is None:
                    self._estimator_status = "HEALTHY" if ahrs_ok else "DEGRADED"
            return True, f"batt_v={self._battery_v}V pct={self._battery_pct}%"

        if mtype == "BATTERY_STATUS":
            volts = getattr(msg, "voltages", None) or []
            valid_mv = [v for v in volts if isinstance(v, (int, float)) and not isinstance(v, bool) and 0 < int(v) < 65535]
            if valid_mv:
                # Standard ArduPilot BATTERY_STATUS puts pack voltage in voltages[0] when single monitor
                mv = valid_mv[0] if len(valid_mv) == 1 else sum(valid_mv)
                self._battery_v = round(float(mv) / 1000.0, 2)
            ib = _finite_int_or_none(getattr(msg, "current_battery", None))
            rem = _finite_int_or_none(getattr(msg, "battery_remaining", None))
            if ib is not None and ib != -1:
                self._battery_a = round(ib / 100.0, 2)
            if rem is not None and 0 <= rem <= 100:
                self._battery_pct = round(float(rem), 1)
            return True, f"batt_v={self._battery_v}V"

        if mtype == "VFR_HUD":
            gs = _finite_float_or_none(getattr(msg, "groundspeed", None))
            hdg = _finite_float_or_none(getattr(msg, "heading", None))
            alt = _finite_float_or_none(getattr(msg, "alt", None))
            climb = _finite_float_or_none(getattr(msg, "climb", None))
            if gs is None or hdg is None or alt is None:
                return False, "VFR_HUD contains non-finite values"
            self._groundspeed_mps = round(gs, 2)
            self._heading_deg = round(hdg % 360.0, 1)
            if self._altitude_m is None:
                self._altitude_m = round(alt, 2)
            if climb is not None:
                self._vertical_speed_mps = round(climb, 2)
            return True, f"gs={self._groundspeed_mps} hdg={self._heading_deg}"

        if mtype == "GPS_RAW_INT":
            fix = _finite_int_or_none(getattr(msg, "fix_type", None))
            sats = _finite_int_or_none(getattr(msg, "satellites_visible", None))
            eph = _finite_int_or_none(getattr(msg, "eph", None))
            prev = dict(self._gnss_reference or {})
            prev.update({
                "fix_type": fix,
                "satellites_visible": None if (sats is None or sats == 255) else sats,
                "hdop": round(eph / 100.0, 2) if (eph is not None and eph != 65535) else None,
                "gnss_sitl_only": True,
                "gps_denied_note": "GNSS-enabled SITL does NOT verify GPS-denied indoor navigation.",
            })
            self._gnss_reference = prev
            return True, f"fix={fix} sats={prev['satellites_visible']}"

        if mtype == "EKF_STATUS_REPORT":
            flags = _finite_int_or_none(getattr(msg, "flags", None))
            vel_v = _finite_float_or_none(getattr(msg, "velocity_variance", 0.0))
            pos_v = _finite_float_or_none(getattr(msg, "pos_horiz_variance", 0.0))
            if flags is None or vel_v is None or pos_v is None:
                return False, "EKF_STATUS_REPORT contains non-finite values"
            self._ekf_flags = flags
            if flags == 0 or vel_v > 1.0 or pos_v > 1.0:
                self._estimator_status = "DEGRADED"
            else:
                self._estimator_status = "HEALTHY"
            return True, f"flags={flags} status={self._estimator_status}"

        if mtype == "STATUSTEXT":
            raw_txt = getattr(msg, "text", "")
            if isinstance(raw_txt, bytes):
                raw_txt = raw_txt.decode("utf-8", errors="ignore")
            cleaned_txt = str(raw_txt).strip("\x00 ")
            sev = _finite_int_or_none(getattr(msg, "severity", 6))
            self._status_texts.append({
                "timestamp": ts_wall,
                "severity": sev if sev is not None else 6,
                "text": cleaned_txt,
            })
            return True, cleaned_txt

        return False, f"Unhandled message {mtype}"

    def drain_events(self, max_items: int = 50) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        with self._lock:
            while self._packet_queue and len(out) < max_items:
                out.append(self._packet_queue.popleft())
        return out

    def get_snapshot(
        self,
        *,
        now_epoch: Optional[float] = None,
        now_mono: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Returns normalized GCS telemetry dict plus SITL connection/freshness metadata."""
        ts_wall = float(now_epoch if now_epoch is not None else self._time_fn())
        ts_mono = float(now_mono if now_mono is not None else self._mono_fn())
        with self._lock:
            hb_age = round(max(0.0, ts_mono - self._last_heartbeat_mono), 2) if self._last_heartbeat_mono is not None else None
            pkt_age = round(max(0.0, ts_mono - self._last_packet_mono), 2) if self._last_packet_mono is not None else None

            state = self._connection_state
            if hb_age is not None and state in ("CONNECTED", "STALE"):
                if hb_age > self.heartbeat_timeout_s or (pkt_age is not None and pkt_age > self.stale_timeout_s):
                    state = "STALE"
                    self._connection_state = "STALE"

            is_live_sim = state == "CONNECTED"
            is_stale = state == "STALE"
            gnss_present = bool(
                self._gnss_reference is not None
                and ((self._gnss_reference.get("fix_type") or 0) >= 2 or self._gnss_reference.get("lat_deg") is not None)
            )

            telem_payload = {
                "timestamp": ts_wall,
                "original_timestamp": (self._original_timestamp_ms / 1000.0) if self._original_timestamp_ms is not None else None,
                "receive_timestamp": self._last_packet_epoch,
                "x": self._x_m if self._localization_verified else None,
                "y": self._y_m if self._localization_verified else None,
                "z": self._z_m,
                "altitude": self._altitude_m,
                "heading": self._heading_deg,
                "velocity": self._groundspeed_mps,
                "vertical_speed": self._vertical_speed_mps,
                "roll": self._roll_deg,
                "pitch": self._pitch_deg,
                "yaw": self._yaw_deg,
                "battery_v": self._battery_v,
                "battery_pct": self._battery_pct,
                "battery_a": self._battery_a,
                "flight_mode": self._flight_mode or "UNAVAILABLE",
                "armed": bool(self._armed) if self._armed is not None else False,
                "armed_available": self._armed is not None,
                "grid_cell": self._grid_cell if self._localization_verified else "UNVERIFIED",
                "telemetry_source": "EXTERNAL_SITL",
                "is_simulation": True,
                "hardware_connected": False,
                "mavlink_connected": is_live_sim,
                "mavlink_status": state,
                "mav_sysid": self._mav_sysid,
                "mav_compid": self._mav_compid,
                "coord_frame": self._coord_frame,
                "localization_verified": self._localization_verified,
                "gps_denied_verified": False,
                "gnss_sitl_present": gnss_present,
                "system_status": self._system_status or "UNAVAILABLE",
                "estimator_status": self._estimator_status or "UNVERIFIED",
                "ekf_flags": self._ekf_flags,
                "heartbeat_age_s": hb_age,
                "last_packet_epoch": self._last_packet_epoch,
                "packet_age_s": pkt_age,
                "raw_mavlink_ned": dict(self._raw_mavlink_ned) if self._raw_mavlink_ned else None,
                "gnss_reference": dict(self._gnss_reference) if self._gnss_reference else None,
                "armed_source_note": "SIMULATED_SITL_ARMED_NOT_PHYSICAL_MOTORS",
                "gps_denied_note": "External SITL telemetry does NOT verify GPS-denied indoor navigation.",
            }

            return {
                "telemetry_source": "EXTERNAL_SITL",
                "operating_profile": "SIMULATION",
                "is_simulation": True,
                "read_only": True,
                "hardware_connected": False,
                "endpoint": self.endpoint,
                "connection_state": state,
                "display_badge": (
                    "EXTERNAL SITL — SIMULATED"
                    if is_live_sim
                    else ("STALE TELEMETRY" if is_stale else state)
                ),
                "connected": is_live_sim,
                "stale": is_stale,
                "last_error": self._last_error,
                "reconnect_attempts": self._reconnect_attempts,
                "packets_received": self._packets_received,
                "bad_packets": self._bad_packets,
                "duplicate_packets": self._duplicate_packets,
                "outbound_tx_count": self._outbound_tx_count,
                "message_counts": dict(self._message_counts),
                "mav_sysid": self._mav_sysid,
                "mav_compid": self._mav_compid,
                "vehicle_type": self._vehicle_type or "UNAVAILABLE",
                "autopilot_type": self._autopilot_type or "UNAVAILABLE",
                "system_status": self._system_status or "UNAVAILABLE",
                "estimator_status": self._estimator_status or "UNVERIFIED",
                "last_heartbeat_epoch": self._last_heartbeat_epoch,
                "heartbeat_age_s": hb_age,
                "last_packet_epoch": self._last_packet_epoch,
                "packet_age_s": pkt_age,
                "frame_transform": {
                    "verified": self.frame_transform.verified,
                    "origin_offset_x_m": self.frame_transform.origin_offset_x_m,
                    "origin_offset_y_m": self.frame_transform.origin_offset_y_m,
                    "yaw_offset_deg": self.frame_transform.yaw_offset_deg,
                    "verification_evidence": self.frame_transform.verification_evidence,
                    "landmark_max_error_m": self.frame_transform.landmark_max_error_m,
                },
                "status_texts": list(self._status_texts)[-10:],
                "telemetry": telem_payload,
            }
