"""
Read-Only Historical Mission Replay & Evidence-Based Performance Analysis Service.
Retrieves recorded SQLite mission artifacts without mutating stored records or interacting
with live flight, RF, survivor, calibration, or hardware-health pipelines.
"""
from __future__ import annotations

import bisect
import math
from typing import Any, Dict, List, Optional, Tuple

from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger


class ReplayValidationError(ValueError):
    """Raised when a replay query contains malformed parameters or out-of-range queries."""


def _finite_float(val: Any) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _compute_bounds(
    mission: Dict[str, Any],
    telemetry: List[Dict[str, Any]],
    events: List[Dict[str, Any]],
    survivors: List[Dict[str, Any]],
    surv_history: List[Dict[str, Any]],
    comm_stats: List[Dict[str, Any]],
    health_records: List[Dict[str, Any]],
    failsafes: List[Dict[str, Any]],
    maps: List[Dict[str, Any]],
) -> Tuple[float, float, float]:
    """Determines [t0, t_end, duration_sec] strictly from recorded timestamps."""
    all_ts: List[float] = []
    start_ts = _finite_float(mission.get("start_timestamp"))
    if start_ts is not None:
        all_ts.append(start_ts)
    end_ts = _finite_float(mission.get("end_timestamp"))
    if end_ts is not None:
        all_ts.append(end_ts)

    for seq in (telemetry, events, surv_history, comm_stats, health_records, failsafes, maps):
        for row in seq:
            t = _finite_float(row.get("timestamp"))
            if t is not None:
                all_ts.append(t)

    for sv in survivors:
        for key in ("first_seen_ts", "last_seen_ts", "timestamp"):
            t = _finite_float(sv.get(key))
            if t is not None:
                all_ts.append(t)

    if not all_ts:
        return 0.0, 0.0, 0.0

    t0 = start_ts if start_ts is not None else min(all_ts)
    # Never precede earlier recorded timestamps if mission header started later
    t0 = min(t0, min(all_ts))
    t_max = max(all_ts)
    dur_meta = _finite_float(mission.get("duration_sec")) or 0.0
    t_end = max(t_max, t0 + max(0.0, dur_meta))
    duration = math.ceil(max(0.0, t_end - t0) * 1000.0) / 1000.0
    return t0, t_end, duration


def compute_mission_performance_metrics(
    *,
    mission: Dict[str, Any],
    t0: float,
    duration_sec: float,
    telemetry: List[Dict[str, Any]],
    survivors_confirmed: List[Dict[str, Any]],
    unconfirmed_obs: List[Dict[str, Any]],
    comm_stats: List[Dict[str, Any]],
    events: List[Dict[str, Any]],
    failsafes: List[Dict[str, Any]],
    maps: List[Dict[str, Any]],
    arena_area_m2: float = 400.0,
) -> Dict[str, Any]:
    """
    Calculates quantitative performance metrics strictly from recorded SQLite evidence.
    Missing datasets yield None ('UNAVAILABLE' in UI) rather than fabricated estimates.
    """
    coords: List[Tuple[float, float]] = []
    alts: List[float] = []
    speeds: List[float] = []
    bat_pcts: List[float] = []

    for pt in telemetry:
        xm = _finite_float(pt.get("x_m"))
        ym = _finite_float(pt.get("y_m"))
        if xm is not None and ym is not None:
            coords.append((xm, ym))
        alt = _finite_float(pt.get("altitude_m"))
        if alt is not None:
            alts.append(alt)
        spd = _finite_float(pt.get("speed_mps"))
        if spd is not None:
            speeds.append(spd)
        bp = _finite_float(pt.get("battery_pct"))
        if bp is not None:
            bat_pcts.append(bp)

    dist_m: Optional[float] = None
    if len(coords) >= 2:
        total_d = 0.0
        for i in range(1, len(coords)):
            total_d += math.hypot(coords[i][0] - coords[i - 1][0], coords[i][1] - coords[i - 1][1])
        dist_m = round(total_d, 2)
    elif len(coords) == 1:
        dist_m = 0.0

    # Time to first confirmed survivor from mission start t0
    confirmed_statuses = {"CONFIRMED", "TRACKING", "LOST", "REACQUIRED"}
    confirmed_only = [
        s for s in survivors_confirmed
        if bool(s.get("confirmed_human", True)) and str(s.get("status", "")).upper() in confirmed_statuses
    ]
    first_surv_ts = None
    for s in confirmed_only:
        cand = _finite_float(s.get("first_seen_ts") or s.get("timestamp"))
        if cand is not None:
            first_surv_ts = cand if first_surv_ts is None else min(first_surv_ts, cand)
    time_to_first_surv = (
        round(max(0.0, first_surv_ts - t0), 2) if first_surv_ts is not None else None
    )

    # Communication interruptions (transitions into disconnected/link-lost state + TIMEOUT comm events)
    comm_interruptions = 0
    prev_conn: Optional[bool] = None
    for c in sorted(comm_stats, key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0))):
        conn = bool(c.get("connected", False))
        st = str(c.get("link_state", "")).upper()
        down = (not conn) or st in ("DISCONNECTED", "LINK_LOST")
        if down and (prev_conn is None or prev_conn is True):
            comm_interruptions += 1
        prev_conn = not down
    for ev in events:
        if str(ev.get("category", "")).upper() == "COMM" and (
            "LOST" in str(ev.get("message", "")).upper() or "TIMEOUT" in str(ev.get("message", "")).upper()
        ):
            comm_interruptions += 1

    # Explored area estimate from recorded occupancy map (subsampled cell area bound)
    explored_area_m2: Optional[float] = None
    explored_area_pct: Optional[float] = None
    map_coverage_note = "UNAVAILABLE (no occupancy map recorded)"
    if maps:
        latest_map = maps[-1]
        res = _finite_float(latest_map.get("resolution")) or 0.05
        free_cells = latest_map.get("free_cells") or []
        occ_cells = latest_map.get("occupied_cells") or []
        if free_cells or occ_cells:
            # MapUpdatePayload subsamples free_cells [::16] & occupied_cells [::2] for transport;
            # report subsampled known point footprint clearly instead of claiming full arena coverage.
            unique_cells = len({(round(float(c[0]), 2), round(float(c[1]), 2)) for c in free_cells if isinstance(c, (list, tuple)) and len(c) >= 2})
            est_m2 = round(min(arena_area_m2, unique_cells * (res * res * 16.0)), 2)
            explored_area_m2 = est_m2
            explored_area_pct = round(min(100.0, (est_m2 / max(1.0, arena_area_m2)) * 100.0), 1)
            map_coverage_note = (
                f"Approximate subsampled free-cell estimate ({unique_cells} sampled pts @ res={res}m); "
                "does NOT certify exhaustive physical arena coverage."
            )

    is_sim = bool(mission.get("is_simulation") or str(mission.get("operating_profile", "")).upper() == "SIMULATION")
    return {
        "operating_profile": mission.get("operating_profile", "SIMULATION"),
        "is_simulation": is_sim,
        "physical_performance_verified": False if is_sim else bool(telemetry),
        "total_duration_sec": round(duration_sec, 2),
        "recorded_distance_traveled_m": dist_m,
        "max_altitude_m": round(max(alts), 2) if alts else None,
        "avg_speed_mps": round(sum(speeds) / len(speeds), 2) if speeds else None,
        "min_battery_pct": round(min(bat_pcts), 1) if bat_pcts else None,
        "confirmed_survivor_count": len(confirmed_only),
        "unconfirmed_observation_count": len(unconfirmed_obs),
        "time_to_first_confirmed_survivor_sec": time_to_first_surv,
        "comm_interruptions": comm_interruptions,
        "failsafe_count": len(failsafes),
        "explored_area_m2": explored_area_m2,
        "explored_area_pct": explored_area_pct,
        "map_coverage_note": map_coverage_note,
        "telemetry_sample_count": len(telemetry),
        "formulas": {
            "total_duration_sec": "t_end - t_start across mission metadata & earliest/latest recorded samples",
            "recorded_distance_traveled_m": "sum_i hypot(x_i - x_{i-1}, y_i - y_{i-1}) over recorded telemetry samples",
            "max_altitude_m": "max(altitude_m) over non-null recorded telemetry samples",
            "avg_speed_mps": "mean(speed_mps) over non-null recorded telemetry samples",
            "min_battery_pct": "min(battery_pct) over non-null recorded telemetry samples",
            "time_to_first_confirmed_survivor_sec": "min(first_seen_ts of confirmed survivors) - t_start",
            "explored_area_m2": "min(arena_area, count(unique_sampled_free_pts) * (resolution^2 * 16))",
        },
    }


class MissionReplayService:
    """
    Strictly read-only SQLite mission replay orchestrator.
    Provides metadata, chronological timelines, event navigation, and state snapshots
    at arbitrary mission-relative timestamps without touching live GCS pipelines.
    """

    SUPPORTED_SPEEDS = (0.5, 1.0, 2.0, 4.0, 8.0)

    def __init__(self, logger: MissionLogger):
        self.logger = logger

    def _load_mission_records(self, mission_id: str) -> Optional[Dict[str, Any]]:
        mid = LogExporter.validate_mission_id(mission_id)
        mission = self.logger.get_mission(mid)
        if mission is None:
            return None

        telem_res = self.logger.get_mission_telemetry(mid, limit=5000, offset=0)
        telemetry = telem_res["telemetry"]
        telemetry.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        surv_res = self.logger.get_mission_survivors(mid, limit=500, offset=0)
        survivors_confirmed = surv_res["survivors"]
        unconfirmed_obs = surv_res.get("unconfirmed_observations", [])
        surv_history = self.logger.get_mission_survivor_history(mid, limit=5000)

        ev_res = self.logger.get_mission_events(mid, limit=1000, offset=0)
        events = list(ev_res["events"])
        events.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        failsafes = self.logger.get_mission_failsafes(mid)
        failsafes.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        comm_stats = self.logger.get_mission_comm_stats(mid, limit=500)
        comm_stats.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        health_records = self.logger.get_mission_health_records(mid, limit=500)
        health_records.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        maps = self.logger.get_mission_maps(mid, limit=500)
        maps.sort(key=lambda r: (float(r.get("timestamp") or 0.0), int(r.get("id") or 0)))

        t0, t_end, duration_sec = _compute_bounds(
            mission, telemetry, events, survivors_confirmed + unconfirmed_obs,
            surv_history, comm_stats, health_records, failsafes, maps
        )
        return {
            "mission_id": mid,
            "mission": mission,
            "telemetry_total": telem_res["total"],
            "telemetry": telemetry,
            "survivors_confirmed": survivors_confirmed,
            "unconfirmed_observations": unconfirmed_obs,
            "survivor_history": surv_history,
            "events": events,
            "failsafes": failsafes,
            "comm_stats": comm_stats,
            "health_records": health_records,
            "maps": maps,
            "t0": t0,
            "t_end": t_end,
            "duration_sec": duration_sec,
        }

    def get_replay_metadata(self, mission_id: str) -> Optional[Dict[str, Any]]:
        bundle = self._load_mission_records(mission_id)
        if bundle is None:
            return None

        m = bundle["mission"]
        maps = bundle["maps"]
        surv_history = bundle["survivor_history"]
        t0 = bundle["t0"]
        duration_sec = bundle["duration_sec"]
        grid_meta = m.get("grid_metadata") or {
            "grid_width_meters": 20.0,
            "grid_height_meters": 20.0,
            "cell_size_meters": 2.5,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "grid_naming": "LEGACY_A1_H8",
            "rulebook_version": "legacy",
            "is_legacy_grid": True,
        }
        gw = float(grid_meta.get("grid_width_meters") or 20.0)
        gh = float(grid_meta.get("grid_height_meters") or 20.0)
        cs = float(grid_meta.get("cell_size_meters") or 2.5)
        arena_area_m2 = max(1.0, gw * gh)

        limitations: List[str] = [
            f"Grid metadata preserved from recording: {gw}m x {gh}m @ {cs}m/cell ({grid_meta.get('grid_naming', 'A1-H8')}).",
        ]
        if grid_meta.get("is_legacy_grid"):
            limitations.append("Legacy pre-v2.2 mission preserved at original 2.5m grid scale without reinterpreting cell tags.")
        if m.get("is_simulation") or str(m.get("operating_profile", "")).upper() == "SIMULATION":
            limitations.append("SIMULATION recording: metrics and telemetry do not represent verified physical hardware performance.")
        if not maps:
            limitations.append("No occupancy map snapshots recorded for this mission.")
        elif len(maps) == 1 and maps[0].get("is_final"):
            limitations.append("FINAL MAP only: intermediate map evolution timestamps were not recorded; map labeled FINAL MAP.")
        if not surv_history and (bundle["survivors_confirmed"] or bundle["unconfirmed_observations"]):
            limitations.append("Survivor table holds latest state + first_seen_ts only; intermediate tracking transitions unrecorded.")
        if str(m.get("status", "")).upper() == "INCOMPLETE_INTERRUPTED":
            limitations.append("Mission was interrupted before completion (INCOMPLETE_INTERRUPTED); trailing records may be partial.")
        if not bundle["telemetry"]:
            limitations.append("No telemetry samples recorded for this mission.")

        metrics = compute_mission_performance_metrics(
            mission=m,
            t0=t0,
            duration_sec=duration_sec,
            telemetry=bundle["telemetry"],
            survivors_confirmed=bundle["survivors_confirmed"],
            unconfirmed_obs=bundle["unconfirmed_observations"],
            comm_stats=bundle["comm_stats"],
            events=bundle["events"],
            failsafes=bundle["failsafes"],
            maps=maps,
            arena_area_m2=arena_area_m2,
        )

        return {
            "replay_mode": "HISTORICAL_REPLAY",
            "read_only": True,
            "mission_id": bundle["mission_id"],
            "original_operating_profile": m["operating_profile"],
            "is_simulation": bool(m["is_simulation"]),
            "mission": m,
            "grid_metadata": grid_meta,
            "start_timestamp": t0,
            "end_timestamp": bundle["t_end"],
            "duration_sec": duration_sec,
            "supported_speeds": list(self.SUPPORTED_SPEEDS),
            "counts": {
                "telemetry": bundle["telemetry_total"],
                "events": len(bundle["events"]),
                "failsafes": len(bundle["failsafes"]),
                "survivors_confirmed": len(bundle["survivors_confirmed"]),
                "survivors_unconfirmed": len(bundle["unconfirmed_observations"]),
                "survivor_observations": len(surv_history),
                "comm_stats": len(bundle["comm_stats"]),
                "system_health_records": len(bundle["health_records"]),
                "occupancy_maps": len(maps),
            },
            "map_mode": (
                "NONE" if not maps else ("FINAL_MAP_ONLY" if (len(maps) == 1 and maps[0].get("is_final")) else "EVOLVING_SNAPSHOTS")
            ),
            "survivor_history_available": bool(surv_history),
            "performance_metrics": metrics,
            "limitations": limitations,
        }

    def get_replay_events(
        self,
        mission_id: str,
        *,
        start_sec: Optional[float] = None,
        end_sec: Optional[float] = None,
        limit: int = 500,
        offset: int = 0,
    ) -> Optional[Dict[str, Any]]:
        if limit < 1 or limit > 2000 or offset < 0:
            raise ReplayValidationError("Pagination must satisfy 1 <= limit <= 2000 and offset >= 0.")
        if start_sec is not None and (not math.isfinite(start_sec) or start_sec < 0.0):
            raise ReplayValidationError("start_sec must be finite and >= 0.")
        if end_sec is not None and (not math.isfinite(end_sec) or end_sec < 0.0):
            raise ReplayValidationError("end_sec must be finite and >= 0.")
        if start_sec is not None and end_sec is not None and start_sec > end_sec:
            raise ReplayValidationError("start_sec cannot exceed end_sec.")

        bundle = self._load_mission_records(mission_id)
        if bundle is None:
            return None
        t0 = bundle["t0"]

        unified: List[Tuple[float, int, int, Dict[str, Any]]] = []
        for idx, ev in enumerate(bundle["events"]):
            ts = _finite_float(ev.get("timestamp")) or t0
            el = round(max(0.0, ts - t0), 3)
            unified.append((el, 0, idx, {
                "kind": "EVENT",
                "elapsed_sec": el,
                "timestamp": ts,
                "level": ev.get("level", "INFO"),
                "category": ev.get("category", "SYSTEM"),
                "message": ev.get("message", ""),
            }))
        for idx, fs in enumerate(bundle["failsafes"]):
            ts = _finite_float(fs.get("timestamp")) or t0
            el = round(max(0.0, ts - t0), 3)
            unified.append((el, 1, idx, {
                "kind": "FAILSAFE",
                "elapsed_sec": el,
                "timestamp": ts,
                "level": fs.get("severity", "CRITICAL"),
                "category": str(fs.get("failsafe_type", "FAILSAFE")),
                "message": str(fs.get("action_taken") or fs.get("failsafe_type") or "Failsafe"),
            }))
        for idx, sv in enumerate(bundle["survivors_confirmed"] + bundle["unconfirmed_observations"]):
            ts = _finite_float(sv.get("first_seen_ts") or sv.get("timestamp"))
            if ts is None:
                continue
            el = round(max(0.0, ts - t0), 3)
            tag = "CONFIRMED" if sv.get("confirmed_human", True) else "UNCONFIRMED"
            unified.append((el, 2, idx, {
                "kind": "SURVIVOR",
                "elapsed_sec": el,
                "timestamp": ts,
                "level": "SUCCESS" if tag == "CONFIRMED" else "WARNING",
                "category": f"SURVIVOR_{tag}",
                "survivor_id": sv.get("survivor_id"),
                "x_m": sv.get("x_m"),
                "y_m": sv.get("y_m"),
                "grid_cell": sv.get("grid_cell"),
                "message": f"{sv.get('survivor_id')} [{tag}] ({sv.get('grid_cell')}, {sv.get('source')})",
            }))

        unified.sort(key=lambda item: (item[0], item[1], item[2]))
        filtered = [
            item[3] for item in unified
            if (start_sec is None or item[0] >= start_sec) and (end_sec is None or item[0] <= end_sec)
        ]
        total = len(filtered)
        return {
            "replay_mode": "HISTORICAL_REPLAY",
            "mission_id": bundle["mission_id"],
            "original_operating_profile": bundle["mission"]["operating_profile"],
            "events": filtered[offset : offset + limit],
            "total": total,
            "limit": limit,
            "offset": offset,
        }

    def get_replay_timeline(
        self,
        mission_id: str,
        *,
        start_sec: Optional[float] = None,
        end_sec: Optional[float] = None,
        limit: int = 1000,
        offset: int = 0,
    ) -> Optional[Dict[str, Any]]:
        if limit < 1 or limit > 5000 or offset < 0:
            raise ReplayValidationError("Pagination must satisfy 1 <= limit <= 5000 and offset >= 0.")
        if start_sec is not None and (not math.isfinite(start_sec) or start_sec < 0.0):
            raise ReplayValidationError("start_sec must be finite and >= 0.")
        if end_sec is not None and (not math.isfinite(end_sec) or end_sec < 0.0):
            raise ReplayValidationError("end_sec must be finite and >= 0.")
        if start_sec is not None and end_sec is not None and start_sec > end_sec:
            raise ReplayValidationError("start_sec cannot exceed end_sec.")

        bundle = self._load_mission_records(mission_id)
        if bundle is None:
            return None
        t0 = bundle["t0"]

        telem_out: List[Dict[str, Any]] = []
        for row in bundle["telemetry"]:
            ts = _finite_float(row.get("timestamp")) or t0
            el = round(max(0.0, ts - t0), 3)
            if start_sec is not None and el < start_sec:
                continue
            if end_sec is not None and el > end_sec:
                continue
            item = dict(row)
            item["elapsed_sec"] = el
            telem_out.append(item)

        paged_telem = telem_out[offset : offset + limit]
        trajectory = [
            {
                "elapsed_sec": r["elapsed_sec"],
                "timestamp": r["timestamp"],
                "x": r["x_m"],
                "y": r["y_m"],
                "z": r["z_m"],
                "altitude": r["altitude_m"],
                "heading": r["heading_deg"],
                "flight_mode": r["flight_mode"],
            }
            for r in paged_telem
            if r.get("x_m") is not None and r.get("y_m") is not None
        ]

        comm_out = []
        for c in bundle["comm_stats"]:
            ts = _finite_float(c.get("timestamp")) or t0
            el = round(max(0.0, ts - t0), 3)
            if (start_sec is None or el >= start_sec) and (end_sec is None or el <= end_sec):
                comm_out.append({**c, "elapsed_sec": el})

        return {
            "replay_mode": "HISTORICAL_REPLAY",
            "mission_id": bundle["mission_id"],
            "original_operating_profile": bundle["mission"]["operating_profile"],
            "is_simulation": bool(bundle["mission"]["is_simulation"]),
            "duration_sec": bundle["duration_sec"],
            "telemetry_total_in_range": len(telem_out),
            "telemetry": paged_telem,
            "trajectory": trajectory,
            "comm_stats": comm_out,
            "map_timestamps": [
                {
                    "id": mp["id"],
                    "timestamp": mp["timestamp"],
                    "elapsed_sec": round(max(0.0, (_finite_float(mp.get("timestamp")) or t0) - t0), 3),
                    "is_final": bool(mp.get("is_final")),
                }
                for mp in bundle["maps"]
            ],
            "limit": limit,
            "offset": offset,
        }

    def get_replay_snapshot(
        self,
        mission_id: str,
        *,
        target_sec: float = 0.0,
        interpolate: bool = False,
    ) -> Optional[Dict[str, Any]]:
        if not isinstance(target_sec, (int, float)) or isinstance(target_sec, bool) or not math.isfinite(float(target_sec)) or float(target_sec) < 0.0:
            raise ReplayValidationError("Parameter 't' (target_sec) must be a finite number >= 0.")

        bundle = self._load_mission_records(mission_id)
        if bundle is None:
            return None

        t0 = bundle["t0"]
        duration_sec = bundle["duration_sec"]
        clamped_sec = min(float(target_sec), duration_sec)
        target_ts = bundle["t_end"] if clamped_sec >= duration_sec and duration_sec > 0 else (t0 + clamped_sec)

        # 1. Telemetry & Trajectory reconstruction (distinguishing recorded vs interpolated display pose)
        telem_rows = bundle["telemetry"]
        telem_times = [_finite_float(r.get("timestamp")) or t0 for r in telem_rows]
        idx_after = bisect.bisect_right(telem_times, target_ts)
        recorded_up_to = telem_rows[:idx_after]
        latest_telem = recorded_up_to[-1] if recorded_up_to else None

        display_pose = None
        interpolated_flag = False
        if latest_telem is not None:
            actual_x = _finite_float(latest_telem.get("x_m"))
            actual_y = _finite_float(latest_telem.get("y_m"))
            actual_z = _finite_float(latest_telem.get("z_m"))
            actual_hdg = _finite_float(latest_telem.get("heading_deg"))

            if interpolate and idx_after < len(telem_rows):
                next_telem = telem_rows[idx_after]
                t_a = telem_times[idx_after - 1]
                t_b = telem_times[idx_after]
                nx = _finite_float(next_telem.get("x_m"))
                ny = _finite_float(next_telem.get("y_m"))
                if t_b > t_a and actual_x is not None and actual_y is not None and nx is not None and ny is not None:
                    alpha = max(0.0, min(1.0, (target_ts - t_a) / (t_b - t_a)))
                    if 0.0 < alpha < 1.0:
                        interpolated_flag = True
                        display_pose = {
                            "x": round(actual_x + (nx - actual_x) * alpha, 3),
                            "y": round(actual_y + (ny - actual_y) * alpha, 3),
                            "z": actual_z,
                            "heading": actual_hdg,
                            "interpolated": True,
                        }
            if display_pose is None and actual_x is not None and actual_y is not None:
                display_pose = {
                    "x": actual_x,
                    "y": actual_y,
                    "z": actual_z,
                    "heading": actual_hdg,
                    "interpolated": False,
                }

        telemetry_state = (
            {
                "timestamp": latest_telem["timestamp"],
                "elapsed_sec": round(max(0.0, (_finite_float(latest_telem.get("timestamp")) or t0) - t0), 3),
                "x_m": latest_telem.get("x_m"),
                "y_m": latest_telem.get("y_m"),
                "z_m": latest_telem.get("z_m"),
                "altitude_m": latest_telem.get("altitude_m"),
                "speed_mps": latest_telem.get("speed_mps"),
                "heading_deg": latest_telem.get("heading_deg"),
                "roll_deg": latest_telem.get("roll_deg"),
                "pitch_deg": latest_telem.get("pitch_deg"),
                "yaw_deg": latest_telem.get("yaw_deg"),
                "battery_v": latest_telem.get("battery_v"),
                "battery_pct": latest_telem.get("battery_pct"),
                "battery_a": latest_telem.get("battery_a"),
                "flight_mode": latest_telem.get("flight_mode") or "UNAVAILABLE",
                "recorded_armed": bool(latest_telem.get("armed", False)),
                "grid_cell": latest_telem.get("grid_cell") or "UNAVAILABLE",
                "telemetry_source": latest_telem.get("telemetry_source") or "INTERNAL_SIMULATION",
                "mav_sysid": latest_telem.get("mav_sysid"),
                "mav_compid": latest_telem.get("mav_compid"),
                "coord_frame": latest_telem.get("coord_frame") or "map",
                "localization_verified": bool(latest_telem.get("localization_verified", True)),
                "estimator_status": latest_telem.get("estimator_status"),
            }
            if latest_telem is not None
            else None
        )

        trajectory_to_t = [
            [r["x_m"], r["y_m"]]
            for r in recorded_up_to
            if r.get("x_m") is not None and r.get("y_m") is not None
        ]

        # 2. Historical Survivors at <= target_ts (never show before first_seen_ts!)
        all_final_survs = bundle["survivors_confirmed"] + bundle["unconfirmed_observations"]
        surv_hist = bundle["survivor_history"]
        history_limited = False
        visible_survivors: List[Dict[str, Any]] = []

        if surv_hist:
            latest_by_id: Dict[str, Dict[str, Any]] = {}
            first_seen_map: Dict[str, float] = {}
            for obs in surv_hist:
                ots = _finite_float(obs.get("timestamp"))
                sid = str(obs.get("survivor_id") or obs.get("id") or "")
                if not sid or ots is None:
                    continue
                if sid not in first_seen_map:
                    first_seen_map[sid] = ots
                if ots <= target_ts:
                    latest_by_id[sid] = obs
            for sid, obs in latest_by_id.items():
                visible_survivors.append({
                    **obs,
                    "first_seen_ts": first_seen_map.get(sid, obs.get("timestamp")),
                    "last_seen_ts": obs.get("timestamp"),
                    "history_limited": False,
                })
        else:
            history_limited = bool(all_final_survs)
            for sv in all_final_survs:
                f_ts = _finite_float(sv.get("first_seen_ts") or sv.get("timestamp"))
                if f_ts is not None and f_ts <= target_ts:
                    visible_survivors.append({
                        **sv,
                        "history_limited": True,
                    })

        # 3. Historical Occupancy Map Snapshot at <= target_ts (or explicit FINAL MAP labeling)
        maps = bundle["maps"]
        active_map: Optional[Dict[str, Any]] = None
        map_label = "UNAVAILABLE"
        if maps:
            maps_up_to = [mp for mp in maps if (_finite_float(mp.get("timestamp")) or t0) <= target_ts]
            if maps_up_to:
                active_map = maps_up_to[-1]
                if len(maps) == 1 and active_map.get("is_final"):
                    map_label = "FINAL MAP"
                else:
                    map_label = "HISTORICAL SNAPSHOT"
            elif len(maps) == 1 and maps[0].get("is_final"):
                # Single final map exists later in mission; never fake earlier intermediate obstacle map,
                # return as final_map_fallback only with clear FINAL MAP disclosure
                map_label = "UNAVAILABLE AT TIMESTAMP (FINAL MAP SAVED)"

        # 4. Comm stats, Health records, Failsafes, Mission State up to target_ts
        comm_up_to = [c for c in bundle["comm_stats"] if (_finite_float(c.get("timestamp")) or t0) <= target_ts]
        latest_comm = comm_up_to[-1] if comm_up_to else None

        health_up_to = [h for h in bundle["health_records"] if (_finite_float(h.get("timestamp")) or t0) <= target_ts]
        latest_health = health_up_to[-1] if health_up_to else None

        failsafes_up_to = [f for f in bundle["failsafes"] if (_finite_float(f.get("timestamp")) or t0) <= target_ts]

        events_up_to = [e for e in bundle["events"] if (_finite_float(e.get("timestamp")) or t0) <= target_ts]

        # Derive recorded mission state from latest state-bearing event or telemetry fallback
        recorded_mission_state = bundle["mission"].get("status", "UNKNOWN") if clamped_sec >= duration_sec else "RECORDED"
        for ev in reversed(events_up_to):
            cat = str(ev.get("category", "")).upper()
            msg = str(ev.get("message", ""))
            if cat == "MISSION" and "->" in msg:
                # Format from server.py: "State OLD -> NEW (reason)"
                parts = msg.split("->", 1)
                if len(parts) == 2:
                    recorded_mission_state = parts[1].split("(")[0].strip()
                    break

        grid_meta = bundle["mission"].get("grid_metadata") or {
            "grid_width_meters": 20.0,
            "grid_height_meters": 20.0,
            "cell_size_meters": 2.5,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "grid_naming": "LEGACY_A1_H8",
            "is_legacy_grid": True,
        }
        gw = float(grid_meta.get("grid_width_meters") or 20.0)
        gh = float(grid_meta.get("grid_height_meters") or 20.0)
        cs = float(grid_meta.get("cell_size_meters") or 2.5)
        return {
            "replay_mode": "HISTORICAL_REPLAY",
            "read_only": True,
            "mission_id": bundle["mission_id"],
            "original_operating_profile": bundle["mission"]["operating_profile"],
            "is_simulation": bool(bundle["mission"]["is_simulation"]),
            "coord_frame": "map",
            "grid_metadata": grid_meta,
            "grid_discrepancy_note": f"Recorded on {gw}m x {gh}m grid ({cs}m cells, {grid_meta.get('grid_naming', 'A1-H8')}).",
            "target_sec": round(clamped_sec, 3),
            "target_timestamp": target_ts,
            "duration_sec": duration_sec,
            "recorded_mission_state": recorded_mission_state,
            "telemetry": telemetry_state,
            "display_pose": display_pose,
            "display_position_interpolated": interpolated_flag,
            "trajectory_points": trajectory_to_t,
            "survivors": visible_survivors,
            "survivor_history_limited": history_limited,
            "map_label": map_label,
            "occupancy_map": active_map,
            "final_map_fallback": maps[-1] if (active_map is None and maps and maps[-1].get("is_final")) else None,
            "comm_status": latest_comm,
            "system_health": latest_health,
            "failsafes": failsafes_up_to,
            "events": events_up_to[-50:],
            "total_events_up_to_t": len(events_up_to),
        }
