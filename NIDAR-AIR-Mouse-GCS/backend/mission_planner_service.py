"""
GCS Draft Mission Plan Validation & Authoritative Configuration Validation Service.
Supports local indoor metric mission draft checking (occupancy grid obstacles, arena
bounds, coordinate frames) and ConfigManager-backed draft validation without
modifying autonomous ROS 2 navigation or enabling physical FCU uploads.
"""
from __future__ import annotations

import copy
import math
import time
import uuid
from typing import Any, Dict, List, Optional, Tuple

from config.config_manager import ConfigManager, GCSConfig, VALID_PROFILES
from mapping.grid_manager import GridManager


ALLOWED_DRAFT_COMMANDS = frozenset({
    "WAYPOINT",
    "TAKEOFF",
    "LAND",
    "RETURN_TO_LAUNCH",
    "RTL",
    "LOITER_TIME",
    "SPLINE_WAYPOINT",
    "DO_SET_SPEED",
})

COMPATIBLE_LOCAL_FRAMES = frozenset({
    "map",
    "local",
    "arena",
    "odom",
    "relative",
    "local_enu",
    "local_ned",
})

MAX_IMPORT_BYTES = 512 * 1024
MAX_DRAFT_WAYPOINTS = 200
MAX_ARENA_ALT_M = 15.0


def _finite_float(val: Any) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _extract_metric_xy(
    wp: Dict[str, Any],
    home: Optional[Dict[str, Any]],
) -> Tuple[Optional[float], Optional[float], Optional[str]]:
    """
    Extracts local indoor metric (x_m, y_m).
    Accepts explicit (x/local_x, y/local_y), or legacy GCS .waypoints offset relative to
    an explicit home {lat, lon} anchor. Never fabricates missing home transforms.
    """
    raw_x = wp.get("x", wp.get("local_x"))
    raw_y = wp.get("y", wp.get("local_y"))
    if raw_x is not None or raw_y is not None:
        if raw_x is None or raw_y is None:
            return None, None, "Incomplete local metric coordinates (both x and y required)."
        fx = _finite_float(raw_x)
        fy = _finite_float(raw_y)
        if fx is None or fy is None:
            return None, None, "Waypoint local coordinates contain non-finite or non-numeric values."
        return round(fx, 3), round(fy, 3), None

    raw_lat = wp.get("lat")
    raw_lon = wp.get("lon")
    if raw_lat is not None or raw_lon is not None:
        if raw_lat is None or raw_lon is None:
            return None, None, "Incomplete lat/lon coordinates."
        flat = _finite_float(raw_lat)
        flon = _finite_float(raw_lon)
        if flat is None or flon is None:
            return None, None, "Waypoint lat/lon contains non-finite values."
        if not isinstance(home, dict):
            return None, None, "Legacy lat/lon waypoint requires explicit home reference for indoor metric conversion."
        h_lat = _finite_float(home.get("lat"))
        h_lon = _finite_float(home.get("lon"))
        hx = _finite_float(home.get("x", 0.5))
        hy = _finite_float(home.get("y", 0.5))
        if h_lat is None or h_lon is None or hx is None or hy is None:
            return None, None, "Home reference missing valid finite lat/lon or metric origin."
        mx = round(hx + (flon - h_lon) / 0.00008, 3)
        my = round(hy + (flat - h_lat) / 0.00008, 3)
        return mx, my, None

    return None, None, "Waypoint missing coordinate fields (x/y in meters required)."


def _occupied_lookup_set(occupancy_snapshot: Optional[Dict[str, Any]]) -> Tuple[bool, List[Tuple[float, float]], List[Tuple[float, float]], float]:
    """
    Returns (map_valid, occupied_pts_m, free_pts_m, clearance_m) without fabricating map data.
    Supports both metric [[x, y], ...] lists (GCSServer map_update format) and origin/res metadata.
    """
    if not isinstance(occupancy_snapshot, dict):
        return False, [], [], 0.25

    res = _finite_float(occupancy_snapshot.get("resolution"))
    width = occupancy_snapshot.get("width")
    height = occupancy_snapshot.get("height")
    ox = _finite_float(occupancy_snapshot.get("origin_x", 0.0))
    oy = _finite_float(occupancy_snapshot.get("origin_y", 0.0))
    if (
        res is None or res <= 0.0
        or isinstance(width, bool) or not isinstance(width, int) or width <= 0
        or isinstance(height, bool) or not isinstance(height, int) or height <= 0
        or ox is None or oy is None
    ):
        return False, [], [], 0.25

    occ_raw = occupancy_snapshot.get("occupied_cells")
    free_raw = occupancy_snapshot.get("free_cells")
    if not isinstance(occ_raw, list) and not isinstance(free_raw, list):
        return False, [], [], 0.25

    occ_pts: List[Tuple[float, float]] = []
    for c in (occ_raw or []):
        if isinstance(c, (list, tuple)) and len(c) >= 2:
            cx, cy = _finite_float(c[0]), _finite_float(c[1])
            if cx is not None and cy is not None:
                occ_pts.append((cx, cy))

    free_pts: List[Tuple[float, float]] = []
    for c in (free_raw or []):
        if isinstance(c, (list, tuple)) and len(c) >= 2:
            cx, cy = _finite_float(c[0]), _finite_float(c[1])
            if cx is not None and cy is not None:
                free_pts.append((cx, cy))

    if not occ_pts and not free_pts:
        return False, [], [], 0.25

    clearance_m = max(0.20, res * 2.5)
    return True, occ_pts, free_pts, clearance_m


def _point_hits_obstacle(x: float, y: float, occ_pts: List[Tuple[float, float]], clearance_m: float) -> Optional[Tuple[float, float]]:
    c_sq = clearance_m * clearance_m
    for ox, oy in occ_pts:
        dx = x - ox
        dy = y - oy
        if (dx * dx + dy * dy) <= c_sq:
            return ox, oy
    return None


def _segment_hits_obstacle(
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    occ_pts: List[Tuple[float, float]],
    clearance_m: float,
    step_m: float = 0.15,
) -> Optional[Tuple[float, float]]:
    if not occ_pts:
        return None
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(1, int(math.ceil(dist / max(0.05, step_m))))
    for i in range(steps + 1):
        t = i / steps
        sx = p1[0] + (p2[0] - p1[0]) * t
        sy = p1[1] + (p2[1] - p1[1]) * t
        hit = _point_hits_obstacle(sx, sy, occ_pts, clearance_m)
        if hit is not None:
            return hit
    return None


def validate_mission_plan(
    plan_data: Any,
    *,
    grid_mgr: GridManager,
    occupancy_snapshot: Optional[Dict[str, Any]] = None,
    payload_bytes: Optional[int] = None,
    max_waypoints: int = MAX_DRAFT_WAYPOINTS,
) -> Dict[str, Any]:
    """
    Validates a draft mission plan against configured indoor grid bounds,
    coordinate frame compatibility, waypoint uniqueness, and known occupancy map obstacles.

    Returns dict with:
      - status: "INVALID" | "UNVERIFIED" | "VALID_DRAFT"
      - valid: bool (True only if status != "INVALID")
      - errors: List[str]
      - warnings: List[str]
      - invalid_waypoint_indices: List[int]
      - unverified_waypoint_indices: List[int]
      - normalized_waypoints: List[Dict[str, Any]]
      - total_distance_m: float
      - grid_config: Dict[str, Any]
      - safety_notice: str
    """
    errors: List[str] = []
    warnings: List[str] = []
    invalid_indices: set[int] = set()
    unverified_indices: set[int] = set()
    normalized_wps: List[Dict[str, Any]] = []

    effective_max_wps = max(1, min(MAX_DRAFT_WAYPOINTS, int(max_waypoints or MAX_DRAFT_WAYPOINTS)))
    cols, rows, cell_sz = grid_mgr.get_grid_dimensions()
    grid_cfg = {
        "grid_width_meters": grid_mgr.grid_width_meters,
        "grid_height_meters": grid_mgr.grid_height_meters,
        "cell_size_meters": cell_sz,
        "origin_x": grid_mgr.origin_x,
        "origin_y": grid_mgr.origin_y,
        "num_cols": cols,
        "num_rows": rows,
        "max_draft_waypoints": effective_max_wps,
        "frame_id": "map",
    }

    if payload_bytes is not None and payload_bytes > MAX_IMPORT_BYTES:
        return {
            "status": "INVALID",
            "valid": False,
            "errors": [f"Mission plan file exceeds maximum allowed size ({MAX_IMPORT_BYTES} bytes)."],
            "warnings": [],
            "invalid_waypoint_indices": [],
            "unverified_waypoint_indices": [],
            "normalized_waypoints": [],
            "total_distance_m": 0.0,
            "grid_config": grid_cfg,
            "safety_notice": "Invalid mission draft.",
        }

    if not isinstance(plan_data, dict):
        return {
            "status": "INVALID",
            "valid": False,
            "errors": ["Mission plan payload must be a JSON object."],
            "warnings": [],
            "invalid_waypoint_indices": [],
            "unverified_waypoint_indices": [],
            "normalized_waypoints": [],
            "total_distance_m": 0.0,
            "grid_config": grid_cfg,
            "safety_notice": "Invalid mission draft.",
        }

    plan_frame_raw = str(plan_data.get("coord_frame", plan_data.get("coordinate_frame", "map")) or "map").strip().lower()
    if plan_frame_raw not in COMPATIBLE_LOCAL_FRAMES:
        errors.append(f"Incompatible plan coordinate frame '{plan_frame_raw}'; expected local indoor frame (e.g. 'map').")

    home = plan_data.get("home") if isinstance(plan_data.get("home"), dict) else None
    waypoints = plan_data.get("waypoints")
    if not isinstance(waypoints, list) or len(waypoints) == 0:
        errors.append("Mission plan contains no waypoints (empty plan).")
        return {
            "status": "INVALID",
            "valid": False,
            "errors": errors,
            "warnings": warnings,
            "invalid_waypoint_indices": [],
            "unverified_waypoint_indices": [],
            "normalized_waypoints": [],
            "total_distance_m": 0.0,
            "grid_config": grid_cfg,
            "safety_notice": "Empty mission draft cannot be validated.",
        }

    if len(waypoints) > effective_max_wps:
        errors.append(f"Mission plan exceeds maximum draft limit ({effective_max_wps} waypoints).")

    map_valid, occ_pts, free_pts, clearance_m = _occupied_lookup_set(occupancy_snapshot)
    if not map_valid:
        warnings.append("Valid occupancy map unavailable — obstacle clearance is UNVERIFIED.")

    seen_ids: set[int] = set()
    min_x = grid_mgr.origin_x
    min_y = grid_mgr.origin_y
    max_x = grid_mgr.origin_x + grid_mgr.grid_width_meters
    max_y = grid_mgr.origin_y + grid_mgr.grid_height_meters

    prev_xy: Optional[Tuple[float, float]] = None
    if home is not None:
        hx = _finite_float(home.get("x"))
        hy = _finite_float(home.get("y"))
        if hx is not None and hy is not None:
            prev_xy = (hx, hy)

    total_dist = 0.0

    for idx, wp in enumerate(waypoints):
        if not isinstance(wp, dict):
            errors.append(f"Waypoint index {idx} must be a JSON object.")
            invalid_indices.add(idx)
            continue

        raw_id = wp.get("id", idx + 1)
        if isinstance(raw_id, bool) or not isinstance(raw_id, int) or raw_id <= 0:
            errors.append(f"Waypoint #{idx + 1} has invalid identifier '{raw_id}'.")
            invalid_indices.add(idx)
        elif raw_id in seen_ids:
            errors.append(f"Duplicate waypoint identifier #{raw_id}.")
            invalid_indices.add(idx)
        else:
            seen_ids.add(raw_id)

        cmd = str(wp.get("command", "WAYPOINT") or "").upper().strip()
        if cmd not in ALLOWED_DRAFT_COMMANDS:
            errors.append(f"Waypoint #{raw_id}: unsupported mission action '{cmd}'.")
            invalid_indices.add(idx)

        wp_frame = str(wp.get("coord_frame", wp.get("frame", plan_frame_raw)) or plan_frame_raw).strip().lower()
        if wp_frame not in COMPATIBLE_LOCAL_FRAMES:
            errors.append(f"Waypoint #{raw_id}: incompatible coordinate frame '{wp_frame}'.")
            invalid_indices.add(idx)

        alt_val = _finite_float(wp.get("alt", 2.5))
        if alt_val is None or alt_val < 0.0 or alt_val > MAX_ARENA_ALT_M:
            errors.append(f"Waypoint #{raw_id}: altitude '{wp.get('alt')}' outside [0.0, {MAX_ARENA_ALT_M}] m.")
            invalid_indices.add(idx)

        xm, ym, coord_err = _extract_metric_xy(wp, home)
        if coord_err is not None or xm is None or ym is None:
            errors.append(f"Waypoint #{raw_id}: {coord_err or 'missing coordinates'}.")
            invalid_indices.add(idx)
            continue

        if not (min_x <= xm <= max_x and min_y <= ym <= max_y):
            errors.append(
                f"Waypoint #{raw_id} ({xm:.2f}m, {ym:.2f}m) outside configured arena bounds "
                f"[{min_x:.1f}..{max_x:.1f}, {min_y:.1f}..{max_y:.1f}] m."
            )
            invalid_indices.add(idx)
        else:
            if not map_valid:
                unverified_indices.add(idx)
            else:
                hit = _point_hits_obstacle(xm, ym, occ_pts, clearance_m)
                if hit is not None:
                    errors.append(
                        f"Waypoint #{raw_id} ({xm:.2f}m, {ym:.2f}m) falls inside known occupied obstacle cell near ({hit[0]:.2f}m, {hit[1]:.2f}m)."
                    )
                    invalid_indices.add(idx)
                elif prev_xy is not None:
                    seg_hit = _segment_hits_obstacle(prev_xy, (xm, ym), occ_pts, clearance_m)
                    if seg_hit is not None:
                        errors.append(
                            f"Path segment to Waypoint #{raw_id} intersects known obstacle near ({seg_hit[0]:.2f}m, {seg_hit[1]:.2f}m)."
                        )
                        invalid_indices.add(idx)

                if free_pts and not any(math.hypot(xm - fx, ym - fy) <= max(0.8, cell_sz * 0.5) for fx, fy in free_pts):
                    unverified_indices.add(idx)
                    warnings.append(f"Waypoint #{raw_id} lies outside currently explored free cells (unknown space).")

        leg = math.hypot(xm - prev_xy[0], ym - prev_xy[1]) if prev_xy is not None else 0.0
        total_dist += leg
        prev_xy = (xm, ym)

        grid_cell = grid_mgr.metric_to_grid(xm, ym)
        normalized_wps.append({
            "id": raw_id if isinstance(raw_id, int) else (idx + 1),
            "name": str(wp.get("name") or f"WAYPOINT {idx + 1}")[:48],
            "command": cmd,
            "x": xm,
            "y": ym,
            "alt": round(alt_val if alt_val is not None else 2.5, 2),
            "coord_frame": "map",
            "gcs_grid_cell": grid_cell,
            "leg_distance_m": round(leg, 2),
        })

    if errors:
        status = "INVALID"
        safety_notice = "Mission draft FAILED validation and cannot be accepted."
    elif not map_valid or unverified_indices:
        status = "UNVERIFIED"
        safety_notice = "Draft syntax valid, but occupancy map obstacle clearance is UNVERIFIED."
    else:
        status = "VALID_DRAFT"
        safety_notice = "VALID_DRAFT in GCS only — does NOT certify autonomous flight readiness without onboard A*/DWA validation."

    return {
        "status": status,
        "valid": status != "INVALID",
        "errors": errors,
        "warnings": warnings,
        "invalid_waypoint_indices": sorted(invalid_indices),
        "unverified_waypoint_indices": sorted(unverified_indices),
        "normalized_waypoints": normalized_wps,
        "total_distance_m": round(total_dist, 2),
        "grid_config": grid_cfg,
        "occupancy_map_verified": map_valid,
        "safety_notice": safety_notice,
    }


def build_authoritative_config_view(cfg: GCSConfig, *, is_hardware_connected: bool = False) -> Dict[str, Any]:
    """Builds structured authoritative configuration view from ConfigManager."""
    is_sim = not cfg.is_hardware_mode
    return {
        "operating_profile": cfg.active_profile_name,
        "is_simulation": is_sim,
        "physical_commands_enabled": False,
        "physical_hardware_connected": bool(is_hardware_connected),
        "fcu_params_status": "SIMULATED" if is_sim else ("CONNECTED" if is_hardware_connected else "UNVERIFIED_DISCONNECTED"),
        "grid_conflict_note": (
            f"GCS aligned to NIDAR Rulebook v2.2 AirMouse grid: {cfg.map.grid_width_meters}m x {cfg.map.grid_height_meters}m "
            f"@ {cfg.map.cell_size_meters}m/cell (matching 1.0m ROS 2 GRID_BOX_SIZE_M; proposed {cfg.map.grid_naming_proposal} labels)."
        ),
        "sections": {
            "general": {
                "app_name": cfg.general.app_name,
                "callsign": cfg.general.callsign,
                "mode": cfg.general.mode,
            },
            "hardware_compute": {
                "platform": cfg.hardware.compute.platform,
                "ram_gb": cfg.hardware.compute.ram_gb,
                "ai_accelerator": cfg.hardware.compute.ai_accelerator,
                "npu_chip": cfg.hardware.compute.npu_chip,
                "npu_tops": cfg.hardware.compute.npu_tops,
                "hailo_device": cfg.hardware.compute.hailo_device,
            },
            "flight_controller": {
                "model": cfg.hardware.flight_controller.model,
                "firmware": cfg.hardware.flight_controller.firmware,
                "fcu_url": cfg.hardware.flight_controller.fcu_url,
                "baud": cfg.hardware.flight_controller.baud,
            },
            "power_6s": {
                "power_module": cfg.hardware.power.power_module,
                "esc_model": cfg.hardware.power.esc_model,
                "esc_protocol": cfg.hardware.power.esc_protocol,
                "motor_model": cfg.hardware.power.motor_model,
                "battery_cells": cfg.hardware.power.battery_cells,
                "battery_capacity_mah": cfg.hardware.power.battery_capacity_mah,
                "voltage_full_v": cfg.hardware.power.voltage_full_v,
                "voltage_nominal_v": cfg.hardware.power.voltage_nominal_v,
                "voltage_warning_v": cfg.hardware.power.voltage_warning_v,
                "voltage_critical_v": cfg.hardware.power.voltage_critical_v,
            },
            "sik_radio": {
                "model": cfg.hardware.radio.model,
                "frequency_mhz": cfg.hardware.radio.frequency_mhz,
                "tx_power_mw": cfg.hardware.radio.tx_power_mw,
                "serial_port": cfg.hardware.radio.serial_port,
                "linux_serial_port": cfg.hardware.radio.linux_serial_port,
                "baud": cfg.hardware.radio.baud,
                "link_timeout_seconds": cfg.hardware.radio.link_timeout_seconds,
            },
            "mission_grid": {
                "grid_width_meters": cfg.map.grid_width_meters,
                "grid_height_meters": cfg.map.grid_height_meters,
                "cell_size_meters": cfg.map.cell_size_meters,
                "grid_origin_x": cfg.map.grid_origin_x,
                "grid_origin_y": cfg.map.grid_origin_y,
                "grid_orientation_deg": cfg.map.grid_orientation_deg,
                "grid_naming_proposal": cfg.map.grid_naming_proposal,
                "resolution_meters_per_pixel": cfg.map.resolution_meters_per_pixel,
                "max_draft_waypoints": cfg.map.max_draft_waypoints,
            },
            "competition": {
                "rulebook_version": cfg.competition.rulebook_version,
                "operation_mode": cfg.competition.operation_mode,
                "max_arena_width_m": cfg.competition.max_arena_width_m,
                "max_arena_height_m": cfg.competition.max_arena_height_m,
                "standard_room_size_m": cfg.competition.standard_room_size_m,
                "min_corridor_width_m": cfg.competition.min_corridor_width_m,
                "min_vertical_clearance_m": cfg.competition.min_vertical_clearance_m,
                "launch_zone_size_m": cfg.competition.launch_zone_size_m,
                "max_survivor_targets": cfg.competition.max_survivor_targets,
                "setup_duration_seconds": cfg.competition.setup_duration_seconds,
                "max_flight_duration_seconds": cfg.competition.max_flight_duration_seconds,
                "fast_completion_seconds": cfg.competition.fast_completion_seconds,
                "max_auw_kg": cfg.competition.max_auw_kg,
                "measured_auw_kg": cfg.competition.measured_auw_kg,
                "propeller_guards_verified": cfg.competition.propeller_guards_verified,
                "gnss_navigation_disabled": cfg.competition.gnss_navigation_disabled,
            },
            "safety": {
                "battery_warning_percent": cfg.safety.battery_warning_percent,
                "battery_critical_percent": cfg.safety.battery_critical_percent,
                "telemetry_timeout_seconds": cfg.safety.telemetry_timeout_seconds,
                "map_timeout_seconds": cfg.safety.map_timeout_seconds,
                "video_timeout_seconds": cfg.safety.video_timeout_seconds,
            },
            "communication": {
                "mavlink_connection": cfg.communication.mavlink_connection,
                "mavlink_baud": cfg.communication.mavlink_baud,
                "telemetry_rate_hz": cfg.communication.telemetry_rate_hz,
                "auto_reconnect": cfg.communication.auto_reconnect,
            },
            "simulation": {
                "drone_speed_mps": cfg.simulation.drone_speed_mps,
                "battery_drain_rate_percent_per_min": cfg.simulation.battery_drain_rate_percent_per_min,
                "noise_enabled": cfg.simulation.noise_enabled,
            },
        },
        "parameters_catalog": _build_parameter_rows(cfg),
    }


def _build_parameter_rows(cfg: GCSConfig) -> List[Dict[str, Any]]:
    """Derives displayable GCS configuration rows directly from ConfigManager (no invented FCU PIDs)."""
    return [
        {"key": "general.mode", "name": "OPERATING_PROFILE", "val": cfg.active_profile_name, "unit": "-", "cat": "standard", "source": "ACTIVE_CONFIG", "editable": False, "desc": "Active operating profile (SIMULATION vs HARDWARE)"},
        {"key": "hardware.compute.platform", "name": "ONBOARD_COMPUTE", "val": f"{cfg.hardware.compute.platform} ({cfg.hardware.compute.ram_gb}GB)", "unit": "-", "cat": "standard", "source": "HARDWARE_BASELINE", "editable": False, "desc": "Confirmed onboard companion computer"},
        {"key": "hardware.compute.npu_chip", "name": "AI_ACCELERATOR", "val": f"{cfg.hardware.compute.npu_chip} ({cfg.hardware.compute.npu_tops} TOPS)", "unit": "TOPS", "cat": "standard", "source": "HARDWARE_BASELINE", "editable": False, "desc": "Confirmed AI HAT+ NPU baseline"},
        {"key": "hardware.flight_controller.model", "name": "FCU_MODEL", "val": cfg.hardware.flight_controller.model, "unit": "-", "cat": "standard", "source": "HARDWARE_BASELINE", "editable": False, "desc": "Confirmed flight controller hardware"},
        {"key": "hardware.power.battery_cells", "name": "BATT_CELLS_6S", "val": str(cfg.hardware.power.battery_cells), "unit": "S", "cat": "standard", "source": "HARDWARE_BASELINE", "editable": False, "desc": "Confirmed 6S LiPo cell count (PM02 power module)"},
        {"key": "hardware.power.battery_capacity_mah", "name": "BATT_CAPACITY", "val": str(cfg.hardware.power.battery_capacity_mah), "unit": "mAh", "cat": "standard", "source": "HARDWARE_BASELINE", "editable": False, "desc": "6S 10000mAh LiPo rated capacity"},
        {"key": "hardware.power.voltage_warning_v", "name": "FS_BATT_WARN_V", "val": str(cfg.hardware.power.voltage_warning_v), "unit": "V", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "6S low-battery warning threshold (3.55V/cell)"},
        {"key": "hardware.power.voltage_critical_v", "name": "FS_BATT_CRIT_V", "val": str(cfg.hardware.power.voltage_critical_v), "unit": "V", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "6S critical-battery failsafe threshold (3.40V/cell)"},
        {"key": "safety.battery_warning_percent", "name": "BATT_WARN_PCT", "val": str(cfg.safety.battery_warning_percent), "unit": "%", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Battery warning state-of-charge percentage"},
        {"key": "safety.battery_critical_percent", "name": "BATT_CRIT_PCT", "val": str(cfg.safety.battery_critical_percent), "unit": "%", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Battery critical state-of-charge percentage"},
        {"key": "safety.telemetry_timeout_seconds", "name": "TELEM_TIMEOUT_S", "val": str(cfg.safety.telemetry_timeout_seconds), "unit": "s", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Stale telemetry watchdog timeout"},
        {"key": "safety.map_timeout_seconds", "name": "MAP_TIMEOUT_S", "val": str(cfg.safety.map_timeout_seconds), "unit": "s", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Stale SLAM map timeout"},
        {"key": "safety.video_timeout_seconds", "name": "VIDEO_TIMEOUT_S", "val": str(cfg.safety.video_timeout_seconds), "unit": "s", "cat": "failsafe", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Stale thermal/video timeout"},
        {"key": "map.grid_width_meters", "name": "ARENA_WIDTH_M", "val": str(cfg.map.grid_width_meters), "unit": "m", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Configured indoor GCS arena X extent (Rulebook v2.2 max 15m)"},
        {"key": "map.grid_height_meters", "name": "ARENA_HEIGHT_M", "val": str(cfg.map.grid_height_meters), "unit": "m", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Configured indoor GCS arena Y extent (Rulebook v2.2 max 15m)"},
        {"key": "map.cell_size_meters", "name": "GCS_GRID_CELL_M", "val": str(cfg.map.cell_size_meters), "unit": "m", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Competition reference grid cell size (1.0m aligned with ROS corridor_classifier)"},
        {"key": "map.grid_origin_x", "name": "ARENA_ORIGIN_X_M", "val": str(cfg.map.grid_origin_x), "unit": "m", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Arena origin X offset (meters, configurable prior to start)"},
        {"key": "map.grid_origin_y", "name": "ARENA_ORIGIN_Y_M", "val": str(cfg.map.grid_origin_y), "unit": "m", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Arena origin Y offset (meters, configurable prior to start)"},
        {"key": "map.grid_orientation_deg", "name": "ARENA_YAW_DEG", "val": str(cfg.map.grid_orientation_deg), "unit": "deg", "cat": "geofence", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Arena grid orientation angle (degrees, configurable prior to start)"},
        {"key": "competition.max_auw_kg", "name": "AIRMOUSE_MAX_AUW_KG", "val": str(cfg.competition.max_auw_kg), "unit": "kg", "cat": "standard", "source": "RULEBOOK_V2_2", "editable": False, "desc": "PS-2 AirMouse max all-up weight limit (10 kg)"},
        {"key": "competition.measured_auw_kg", "name": "MEASURED_AUW_KG", "val": str(cfg.competition.measured_auw_kg if cfg.competition.measured_auw_kg is not None else "UNVERIFIED"), "unit": "kg", "cat": "standard", "source": "PREFLIGHT_WEIGHT", "editable": True, "desc": "Pre-flight measured drone AUW (must be <= 10.0 kg)"},
        {"key": "hardware.radio.serial_port", "name": "SIK_WIN_PORT", "val": cfg.hardware.radio.serial_port, "unit": "-", "cat": "advanced", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Windows 433MHz SiK telemetry COM port"},
        {"key": "hardware.radio.linux_serial_port", "name": "SIK_LINUX_PORT", "val": cfg.hardware.radio.linux_serial_port, "unit": "-", "cat": "advanced", "source": "ACTIVE_CONFIG", "editable": True, "desc": "Linux/RPi5 433MHz SiK serial device path"},
        {"key": "hardware.radio.baud", "name": "SIK_BAUD", "val": str(cfg.hardware.radio.baud), "unit": "bps", "cat": "advanced", "source": "ACTIVE_CONFIG", "editable": True, "desc": "SiK radio serial baud rate"},
        {"key": "communication.telemetry_rate_hz", "name": "TELEM_RATE_HZ", "val": str(cfg.communication.telemetry_rate_hz), "unit": "Hz", "cat": "advanced", "source": "ACTIVE_CONFIG", "editable": True, "desc": "GCS target telemetry poll rate"},
        {"key": "simulation.drone_speed_mps", "name": "SIM_SPEED_MPS", "val": str(cfg.simulation.drone_speed_mps), "unit": "m/s", "cat": "simulation", "source": "SIMULATION_SETTING", "editable": True, "desc": "Simulator-only cruise speed (does not alter hardware FCU)"},
    ]


def validate_config_draft(
    cfg_mgr: ConfigManager,
    draft_updates: Any,
) -> Tuple[bool, List[str], List[str], Optional[GCSConfig]]:
    """
    Validates proposed GCS configuration edits on an isolated deep copy without
    mutating the active runtime ConfigManager on failure.
    Supports dotted config keys (e.g. 'safety.telemetry_timeout_seconds').
    """
    if not isinstance(draft_updates, dict) or not draft_updates:
        return False, ["Configuration draft must be a non-empty JSON object."], [], None

    candidate: GCSConfig = copy.deepcopy(cfg_mgr.config)
    errors: List[str] = []

    blocked_keys = {
        "server.allow_physical_commands",
        "profiles.hardware.allow_simulation_data",
        "profiles.hardware.enable_sim_radio",
        "profiles.hardware.enable_sim_telemetry",
        "profiles.hardware.enable_sim_map",
        "profiles.hardware.enable_sim_video",
        "general.mode",
    }

    editable_types = {
        "hardware.power.voltage_warning_v": ("float", 18.0, 26.0),
        "hardware.power.voltage_critical_v": ("float", 18.0, 25.2),
        "safety.battery_warning_percent": ("float", 5.0, 95.0),
        "safety.battery_critical_percent": ("float", 2.0, 90.0),
        "safety.telemetry_timeout_seconds": ("float", 0.2, 60.0),
        "safety.map_timeout_seconds": ("float", 0.2, 60.0),
        "safety.video_timeout_seconds": ("float", 0.2, 60.0),
        "map.grid_width_meters": ("float", 1.0, 200.0),
        "map.grid_height_meters": ("float", 1.0, 200.0),
        "map.cell_size_meters": ("float", 0.5, 25.0),
        "map.grid_origin_x": ("float", -100.0, 100.0),
        "map.grid_origin_y": ("float", -100.0, 100.0),
        "map.grid_orientation_deg": ("float", -180.0, 180.0),
        "competition.measured_auw_kg": ("float", 0.1, 20.0),
        "competition.propeller_guards_verified": ("bool", 0, 1),
        "competition.operation_mode": ("str", 3, 32),
        "hardware.radio.serial_port": ("str", 1, 64),
        "hardware.radio.linux_serial_port": ("str", 1, 64),
        "hardware.radio.baud": ("int", 9600, 921600),
        "communication.telemetry_rate_hz": ("int", 1, 50),
        "simulation.drone_speed_mps": ("float", 0.1, 15.0),
    }

    for k, raw_v in draft_updates.items():
        if not isinstance(k, str):
            errors.append("Configuration key must be a string.")
            continue
        if k in blocked_keys:
            errors.append(f"Protected configuration key '{k}' cannot be modified via CONFIG draft.")
            continue
        spec = editable_types.get(k)
        if spec is None:
            errors.append(f"Unsupported or read-only configuration key '{k}'.")
            continue

        kind, lo, hi = spec
        if kind == "float":
            fval = _finite_float(raw_v)
            if fval is None or fval < lo or fval > hi:
                errors.append(f"'{k}' must be a finite number between {lo} and {hi}.")
                continue
            parsed_val: Any = fval
        elif kind == "int":
            if isinstance(raw_v, bool):
                errors.append(f"'{k}' must be an integer between {lo} and {hi}.")
                continue
            try:
                fval = float(raw_v)
                if not math.isfinite(fval) or int(fval) != fval:
                    raise ValueError()
                ival = int(fval)
            except (TypeError, ValueError):
                errors.append(f"'{k}' must be an integer between {lo} and {hi}.")
                continue
            if ival < lo or ival > hi:
                errors.append(f"'{k}' must be between {lo} and {hi}.")
                continue
            parsed_val = ival
        elif kind == "bool":
            if not isinstance(raw_v, bool):
                errors.append(f"'{k}' must be a boolean.")
                continue
            parsed_val = raw_v
        else:
            sval = str(raw_v or "").strip()
            if not (lo <= len(sval) <= hi) or ".." in sval:
                errors.append(f"'{k}' must be a valid non-empty string.")
                continue
            parsed_val = sval.upper() if k == "competition.operation_mode" else sval

        # Assign onto deep-copied candidate
        obj: Any = candidate
        parts = k.split(".")
        for attr in parts[:-1]:
            obj = getattr(obj, attr)
        setattr(obj, parts[-1], parsed_val)

    if errors:
        return False, errors, [], None

    if float(candidate.safety.battery_critical_percent) >= float(candidate.safety.battery_warning_percent):
        errors.append("safety.battery_critical_percent must be < safety.battery_warning_percent.")
    if float(candidate.map.cell_size_meters) > min(float(candidate.map.grid_width_meters), float(candidate.map.grid_height_meters)):
        errors.append("map.cell_size_meters cannot exceed arena grid width or height.")
    if errors:
        return False, errors, [], None

    res = cfg_mgr.validate_config(candidate)
    if not res.valid:
        return False, list(res.errors), list(res.warnings), None

    return True, [], list(res.warnings), candidate
