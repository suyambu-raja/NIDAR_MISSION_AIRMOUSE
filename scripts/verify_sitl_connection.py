#!/usr/bin/env python3
"""
verify_sitl_connection.py — Read-Only ArduPilot SITL MAVLink Diagnostic Utility
================================================================================
Passively listens for MAVLink telemetry from a simulated UDP/TCP endpoint
without transmitting arm, takeoff, motor, calibration, parameter-write, or
mission commands. Rejects physical serial ports by default.

Usage:
  python scripts/verify_sitl_connection.py --connect udp:127.0.0.1:14550
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import re
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
GCS_ROOT = REPO_ROOT / "NIDAR-AIR-Mouse-GCS"
for _p in (str(REPO_ROOT), str(GCS_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None

from backend.schemas import TelemetryPayload


TARGET_MESSAGE_TYPES: Tuple[str, ...] = (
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


def validate_sitl_endpoint(endpoint: str) -> Tuple[bool, str]:
    """
    Validates that the connection endpoint is a simulated network MAVLink endpoint
    and rejects physical serial devices (COMx, /dev/tty*).
    """
    if not isinstance(endpoint, str) or not endpoint.strip():
        return False, "Endpoint must be a non-empty MAVLink connection string."
    cleaned = endpoint.strip()
    if PHYSICAL_SERIAL_RE.match(cleaned) or cleaned.lower().startswith("serial"):
        return False, f"Physical serial port '{cleaned}' rejected in read-only SITL mode."
    if not NETWORK_ENDPOINT_RE.match(cleaned):
        return False, f"Invalid SITL network endpoint '{cleaned}'. Expected udp:/udpin:/udpout:/tcp:host:port."
    try:
        port_num = int(cleaned.rsplit(":", 1)[1])
        if not (1 <= port_num <= 65535):
            return False, f"Port out of range (1..65535): {port_num}"
    except ValueError:
        return False, f"Invalid port in endpoint '{cleaned}'."
    return True, cleaned


def _mav_enum_name(group: str, value: int, fallback: str) -> str:
    if mavutil is None:
        return f"{fallback}_{value}"
    try:
        enum_map = mavutil.mavlink.enums.get(group, {})
        entry = enum_map.get(int(value))
        return str(entry.name) if entry is not None else f"{fallback}_{value}"
    except Exception:
        return f"{fallback}_{value}"


def extract_telemetry_update(msg: Any, current: TelemetryPayload, now: float) -> Tuple[str, Dict[str, Any]]:
    """
    Extracts GCS-compatible fields from a decoded MAVLink message without mutating
    physical hardware readiness or issuing any outbound MAVLink commands.
    """
    mtype = str(msg.get_type())
    summary: Dict[str, Any] = {"type": mtype, "timestamp": now}

    if mtype == "HEARTBEAT":
        base_mode = int(getattr(msg, "base_mode", 0))
        armed = bool(mavutil and (base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
        flight_mode = str(mavutil.mode_string_v10(msg)) if mavutil else str(getattr(msg, "custom_mode", "UNKNOWN"))
        current.armed = armed
        current.flight_mode = flight_mode
        summary.update({
            "sysid": int(msg.get_srcSystem()),
            "compid": int(msg.get_srcComponent()),
            "vehicle_type": _mav_enum_name("MAV_TYPE", int(getattr(msg, "type", 0)), "MAV_TYPE"),
            "autopilot": _mav_enum_name("MAV_AUTOPILOT", int(getattr(msg, "autopilot", 0)), "MAV_AUTOPILOT"),
            "armed": armed,
            "flight_mode": flight_mode,
        })
    elif mtype == "ATTITUDE":
        roll_d = round(math.degrees(float(getattr(msg, "roll", 0.0))), 2)
        pitch_d = round(math.degrees(float(getattr(msg, "pitch", 0.0))), 2)
        yaw_d = round((math.degrees(float(getattr(msg, "yaw", 0.0))) + 360.0) % 360.0, 2)
        current.roll = roll_d
        current.pitch = pitch_d
        current.yaw = yaw_d
        current.heading = yaw_d
        summary.update({"roll_deg": roll_d, "pitch_deg": pitch_d, "yaw_deg": yaw_d, "units": "rad->deg"})
    elif mtype == "LOCAL_POSITION_NED":
        # NED (North, East, Down) -> ENU map local (East=y, North=x, Up=-z)
        x_m = round(float(getattr(msg, "y", 0.0)), 3)
        y_m = round(float(getattr(msg, "x", 0.0)), 3)
        z_m = round(-float(getattr(msg, "z", 0.0)), 3)
        spd = round(math.hypot(float(getattr(msg, "vx", 0.0)), float(getattr(msg, "vy", 0.0))), 3)
        current.x = x_m
        current.y = y_m
        current.z = z_m
        current.altitude = z_m
        current.velocity = spd
        summary.update({"frame": "MAV_FRAME_LOCAL_NED->GCS_ENU", "x_m": x_m, "y_m": y_m, "alt_m": z_m, "speed_mps": spd})
    elif mtype == "GLOBAL_POSITION_INT":
        lat = float(getattr(msg, "lat", 0)) / 1e7
        lon = float(getattr(msg, "lon", 0)) / 1e7
        rel_alt_m = round(float(getattr(msg, "relative_alt", 0)) / 1000.0, 3)
        summary.update({"lat": lat, "lon": lon, "relative_alt_m": rel_alt_m, "frame": "WGS84_GPS_SITL_ONLY"})
    elif mtype == "SYS_STATUS":
        vbatt = getattr(msg, "voltage_battery", 65535)
        ibatt = getattr(msg, "current_battery", -1)
        rem = getattr(msg, "battery_remaining", -1)
        if vbatt != 65535:
            current.battery_v = round(float(vbatt) / 1000.0, 2)
        if ibatt != -1:
            current.battery_a = round(float(ibatt) / 100.0, 2)
        if rem != -1:
            current.battery_pct = round(float(rem), 1)
        summary.update({"battery_v": current.battery_v, "battery_a": current.battery_a, "battery_pct": current.battery_pct})
    elif mtype == "BATTERY_STATUS":
        volts = getattr(msg, "voltages", [])
        if volts and volts[0] != 65535:
            current.battery_v = round(float(volts[0]) / 1000.0, 2)
        ibatt = getattr(msg, "current_battery", -1)
        rem = getattr(msg, "battery_remaining", -1)
        if ibatt != -1:
            current.battery_a = round(float(ibatt) / 100.0, 2)
        if rem != -1:
            current.battery_pct = round(float(rem), 1)
        summary.update({"battery_v": current.battery_v, "battery_pct": current.battery_pct})
    elif mtype == "VFR_HUD":
        gs = round(float(getattr(msg, "groundspeed", 0.0)), 2)
        hdg = round(float(getattr(msg, "heading", 0.0)), 1)
        alt = round(float(getattr(msg, "alt", 0.0)), 2)
        current.velocity = gs
        current.heading = hdg
        summary.update({"groundspeed_mps": gs, "heading_deg": hdg, "alt_m": alt})
    elif mtype == "GPS_RAW_INT":
        summary.update({
            "fix_type": int(getattr(msg, "fix_type", 0)),
            "satellites_visible": int(getattr(msg, "satellites_visible", 0)),
            "gps_note": "GPS-enabled SITL does not validate GPS-denied indoor navigation",
        })
    elif mtype == "EKF_STATUS_REPORT":
        summary.update({"flags": int(getattr(msg, "flags", 0))})
    elif mtype == "STATUSTEXT":
        raw_txt = getattr(msg, "text", "")
        if isinstance(raw_txt, bytes):
            raw_txt = raw_txt.decode("utf-8", errors="ignore")
        summary.update({"severity": int(getattr(msg, "severity", 6)), "text": str(raw_txt).strip("\x00 ")})

    current.timestamp = now
    return mtype, summary


def verify_sitl_connection(
    endpoint: str = "udp:127.0.0.1:14550",
    *,
    heartbeat_timeout_s: float = 5.0,
    sample_duration_s: float = 2.0,
    connection_factory: Optional[Any] = None,
) -> Dict[str, Any]:
    """
    Connects passively to a MAVLink simulation endpoint, waits for HEARTBEAT within
    heartbeat_timeout_s, samples telemetry for sample_duration_s, and closes cleanly.
    """
    ok_ep, clean_ep_or_err = validate_sitl_endpoint(endpoint)
    if not ok_ep:
        return {
            "ok": False,
            "read_only": True,
            "is_simulation": True,
            "hardware_connected": False,
            "endpoint": endpoint,
            "error": clean_ep_or_err,
            "heartbeat": None,
            "messages": {},
        }

    if connection_factory is None and mavutil is None:
        return {
            "ok": False,
            "read_only": True,
            "is_simulation": True,
            "hardware_connected": False,
            "endpoint": clean_ep_or_err,
            "error": "pymavlink is not installed.",
            "heartbeat": None,
            "messages": {},
        }

    mav = None
    msg_counts: Dict[str, int] = defaultdict(int)
    msg_samples: Dict[str, Dict[str, Any]] = {}
    errors: List[str] = []
    hb_info: Optional[Dict[str, Any]] = None
    last_hb_ts: Optional[float] = None
    telem_state = TelemetryPayload()

    try:
        factory = connection_factory or (lambda ep: mavutil.mavlink_connection(ep, source_system=250, autoreconnect=False))
        mav = factory(clean_ep_or_err)

        # Wait strictly read-only for initial HEARTBEAT (ignore GCS heartbeats >= 250 unless standalone mock)
        t_hb_deadline = time.monotonic() + max(0.1, float(heartbeat_timeout_s))
        while time.monotonic() < t_hb_deadline:
            remaining = max(0.05, t_hb_deadline - time.monotonic())
            msg = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=min(0.5, remaining))
            if msg is None:
                continue
            now = time.time()
            mtype = str(msg.get_type())
            if mtype == "BAD_DATA":
                errors.append(f"BAD_DATA encountered while awaiting HEARTBEAT: {getattr(msg, 'reason', '')}")
                continue
            if mtype == "HEARTBEAT":
                _, hb_info = extract_telemetry_update(msg, telem_state, now)
                last_hb_ts = now
                msg_counts["HEARTBEAT"] += 1
                msg_samples["HEARTBEAT"] = hb_info
                break

        if hb_info is None:
            return {
                "ok": False,
                "read_only": True,
                "is_simulation": True,
                "hardware_connected": False,
                "endpoint": clean_ep_or_err,
                "error": f"No MAVLink HEARTBEAT received within {heartbeat_timeout_s:.1f}s.",
                "heartbeat": None,
                "messages": {},
                "errors": errors,
            }

        # Sample telemetry passively
        t_sample_start = time.monotonic()
        t_sample_end = t_sample_start + max(0.0, float(sample_duration_s))
        while time.monotonic() < t_sample_end:
            msg = mav.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            now = time.time()
            mtype = str(msg.get_type())
            if mtype == "BAD_DATA":
                errors.append(f"BAD_DATA packet: {getattr(msg, 'reason', '')}")
                continue
            if mtype == "HEARTBEAT":
                last_hb_ts = now
            msg_counts[mtype] += 1
            _, summary = extract_telemetry_update(msg, telem_state, now)
            msg_samples[mtype] = summary

        span = max(0.1, time.monotonic() - t_sample_start)
        rates_hz = {k: round(v / span, 2) for k, v in sorted(msg_counts.items())}
        hb_freshness_s = round(max(0.0, time.time() - last_hb_ts), 3) if last_hb_ts else None

        return {
            "ok": True,
            "read_only": True,
            "is_simulation": True,
            "telemetry_source": "ARDUPILOT_SITL",
            "hardware_connected": False,
            "endpoint": clean_ep_or_err,
            "heartbeat": hb_info,
            "heartbeat_freshness_s": hb_freshness_s,
            "sample_window_s": round(span, 2),
            "message_counts": dict(msg_counts),
            "observed_rates_hz": rates_hz,
            "latest_messages": msg_samples,
            "mapped_telemetry": {
                **telem_state.to_dict(),
                "is_simulation": True,
                "source": "ARDUPILOT_SITL",
            },
            "target_inventory": {
                m: {"available": m in msg_counts, "count": msg_counts.get(m, 0), "rate_hz": rates_hz.get(m, 0.0)}
                for m in TARGET_MESSAGE_TYPES
            },
            "errors": errors,
        }
    except Exception as exc:
        return {
            "ok": False,
            "read_only": True,
            "is_simulation": True,
            "hardware_connected": False,
            "endpoint": clean_ep_or_err,
            "error": f"{type(exc).__name__}: {exc}",
            "heartbeat": hb_info,
            "messages": dict(msg_counts),
            "errors": errors,
        }
    finally:
        if mav is not None:
            try:
                mav.close()
            except Exception:
                pass


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only ArduPilot SITL MAVLink connection probe")
    parser.add_argument("--connect", default="udp:127.0.0.1:14550", help="MAVLink simulation endpoint (e.g. udp:127.0.0.1:14550)")
    parser.add_argument("--timeout", type=float, default=5.0, help="Heartbeat wait timeout in seconds")
    parser.add_argument("--sample", type=float, default=2.0, help="Telemetry sampling window in seconds")
    args = parser.parse_args()

    res = verify_sitl_connection(
        args.connect,
        heartbeat_timeout_s=args.timeout,
        sample_duration_s=args.sample,
    )
    print(json.dumps(res, indent=2))
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
