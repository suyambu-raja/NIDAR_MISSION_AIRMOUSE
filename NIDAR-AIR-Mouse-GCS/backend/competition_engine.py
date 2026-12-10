"""
NIDAR AirMouse Rulebook v2.2 Competition Compliance, 1m Grid Aggregator,
Authoritative Timing, Operator Restrictions, Scoring/Penalty Tracking,
Camera Freshness, and Immutable Evidence Snapshot Engine.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import math
import time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple

from mapping.grid_manager import GridManager


EDGE_UNKNOWN = "UNKNOWN"
EDGE_WALL = "WALL"
EDGE_OPEN = "OPEN"
EDGE_CONFLICTING = "CONFLICTING"

CELL_UNKNOWN = "UNKNOWN"
CELL_FREE = "FREE"
CELL_OCCUPIED = "OCCUPIED"
CELL_PARTIAL = "PARTIAL"

EXEMPT_SAFETY_ACTIONS = frozenset({
    "abort",
    "abort_mission",
    "disarm",
    "disarm_drone",
    "emergency_stop",
    "emergency_recall",
})

BLOCKED_COMPETITION_ACTIONS = frozenset({
    "write_waypoints",
    "simulate_survivor",
    "set_parameters",
    "calibrate_imu",
    "calibrate_compass",
    "calibrate_radio",
    "calibrate_esc",
    "esc_calibration",
    "set_mode",
    "set_speed",
    "set_return_alt",
    "save_flight_modes",
    "drop_payload",
    "trigger_servo",
    "reset",
    "takeoff",  # Once airborne, operator cannot issue manual flight commands
    "land",
    "rtl",
})

PENALTY_DEFINITIONS: Dict[str, Dict[str, Any]] = {
    "LANDING_OUTSIDE_ZONE": {
        "label": "Landing outside designated launch/landing zone",
        "points": -10,
        "notes": "Exempt in an organiser-approved emergency landing.",
    },
    "GEOFENCE_BREACH": {
        "label": "Geofence / mission boundary breach",
        "points": -20,
        "notes": "Each instance crossing assigned indoor boundary.",
    },
    "REPEATED_GEOFENCE_BREACH": {
        "label": "Repeated geofence breach by same drone",
        "points": -20,
        "notes": "Additional -20 when drone breaches boundary more than once.",
    },
    "MANUAL_INPUT_OR_RESET": {
        "label": "Manual input or reset after mission start",
        "points": -50,
        "notes": "Safety abort and emergency recall are explicitly exempt.",
    },
    "CRASH": {
        "label": "Crash / uncontrolled ground impact",
        "points": -50,
        "notes": "Each instance of crash, collision loss of flight, or crash landing.",
    },
}


class CompetitionGridAggregator:
    """
    Aggregates fine-resolution SLAM occupancy points (e.g. 0.05m) into 1m x 1m
    competition grid cells (up to 15x15 = 225 cells) while preserving edge
    uncertainty (never marking unobserved edges as OPEN) and symmetric adjacent
    edge consistency.
    """

    def __init__(self, grid_mgr: GridManager):
        self.grid_mgr = grid_mgr
        self.num_cols, self.num_rows, self.cell_size = grid_mgr.get_grid_dimensions()
        # Shared edges guarantee symmetric consistency between adjacent cells:
        # h_edges[y][x] covers x in [0..cols-1], y in [0..rows] (south/north boundary)
        # v_edges[x][y] covers x in [0..cols], y in [0..rows-1] (west/east boundary)
        self.h_wall_hits: List[List[int]] = [[0] * self.num_cols for _ in range(self.num_rows + 1)]
        self.h_free_hits: List[List[int]] = [[0] * self.num_cols for _ in range(self.num_rows + 1)]
        self.v_wall_hits: List[List[int]] = [[0] * self.num_rows for _ in range(self.num_cols + 1)]
        self.v_free_hits: List[List[int]] = [[0] * self.num_rows for _ in range(self.num_cols + 1)]
        self.cell_occ_hits: List[List[int]] = [[0] * self.num_cols for _ in range(self.num_rows)]
        self.cell_free_hits: List[List[int]] = [[0] * self.num_cols for _ in range(self.num_rows)]
        self.cell_tags: Dict[str, Dict[str, Any]] = {}
        self.last_update_epoch: float = 0.0
        self.last_source: Optional[str] = None
        self.source_counts: Dict[str, int] = {}
        self.out_of_order_rejected_count: int = 0

    def reset(self) -> None:
        self.num_cols, self.num_rows, self.cell_size = self.grid_mgr.get_grid_dimensions()
        self.h_wall_hits = [[0] * self.num_cols for _ in range(self.num_rows + 1)]
        self.h_free_hits = [[0] * self.num_cols for _ in range(self.num_rows + 1)]
        self.v_wall_hits = [[0] * self.num_rows for _ in range(self.num_cols + 1)]
        self.v_free_hits = [[0] * self.num_rows for _ in range(self.num_cols + 1)]
        self.cell_occ_hits = [[0] * self.num_cols for _ in range(self.num_rows)]
        self.cell_free_hits = [[0] * self.num_cols for _ in range(self.num_rows)]
        self.cell_tags.clear()
        self.last_update_epoch = 0.0
        self.last_source = None
        self.source_counts.clear()
        self.out_of_order_rejected_count = 0

    def _edge_state(self, wall_hits: int, free_hits: int) -> str:
        if wall_hits == 0 and free_hits == 0:
            return EDGE_UNKNOWN
        if wall_hits >= 2 and free_hits >= 3 and (wall_hits / max(1, wall_hits + free_hits)) >= 0.25 and (free_hits / max(1, wall_hits + free_hits)) >= 0.25:
            return EDGE_CONFLICTING
        if wall_hits >= 1:
            # Wall evidence takes safety precedence unless overwhelmed? Wait: any strong wall near edge is WALL unless conflicting
            if free_hits >= 4 and wall_hits == 1:
                return EDGE_CONFLICTING
            return EDGE_WALL
        return EDGE_OPEN

    def ingest_occupancy_points(
        self,
        occupied_cells: Optional[List[Tuple[float, float]]],
        free_cells: Optional[List[Tuple[float, float]]],
        *,
        edge_band_m: float = 0.18,
        timestamp: Optional[float] = None,
        source: str = "SLAM",
    ) -> bool:
        """
        Accumulates SLAM occupied/free world points into 1m competition grid cells and edges.
        Never resets or fabricates unseen edges; rejects out-of-order timestamps when supplied.
        """
        if timestamp is not None:
            try:
                ts = float(timestamp)
            except (TypeError, ValueError):
                return False
            if not math.isfinite(ts) or ts < 0.0:
                return False
            if self.last_update_epoch > 0.0 and ts < self.last_update_epoch:
                self.out_of_order_rejected_count += 1
                return False
        else:
            ts = time.time()

        cs = self.cell_size
        w_m = self.grid_mgr.grid_width_meters
        h_m = self.grid_mgr.grid_height_meters

        # Process occupied points
        for pt in (occupied_cells or []):
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                continue
            try:
                rx, ry = self.grid_mgr._to_grid_relative(float(pt[0]), float(pt[1]))
            except (TypeError, ValueError):
                continue
            if not (math.isfinite(rx) and math.isfinite(ry)):
                continue
            if not (-edge_band_m <= rx <= w_m + edge_band_m and -edge_band_m <= ry <= h_m + edge_band_m):
                continue

            # Cell interior accumulator
            if 0.0 <= rx <= w_m and 0.0 <= ry <= h_m:
                c = max(0, min(self.num_cols - 1, int(math.floor(min(rx, w_m - 1e-6) / cs))))
                r = max(0, min(self.num_rows - 1, int(math.floor(min(ry, h_m - 1e-6) / cs))))
                self.cell_occ_hits[r][c] += 1

            # Horizontal edges y = k * cs
            ry_grid = round(ry / cs)
            if 0 <= ry_grid <= self.num_rows and abs(ry - ry_grid * cs) <= edge_band_m:
                c_edge = int(math.floor(rx / cs))
                if 0 <= c_edge < self.num_cols:
                    # Only middle 70% of cell edge prevents corner bleed onto perpendicular open edges
                    local_u = (rx - c_edge * cs) / cs
                    if 0.15 <= local_u <= 0.85:
                        self.h_wall_hits[ry_grid][c_edge] += 1

            # Vertical edges x = k * cs
            rx_grid = round(rx / cs)
            if 0 <= rx_grid <= self.num_cols and abs(rx - rx_grid * cs) <= edge_band_m:
                r_edge = int(math.floor(ry / cs))
                if 0 <= r_edge < self.num_rows:
                    local_v = (ry - r_edge * cs) / cs
                    if 0.15 <= local_v <= 0.85:
                        self.v_wall_hits[rx_grid][r_edge] += 1

        # Process free points
        for pt in (free_cells or []):
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                continue
            try:
                rx, ry = self.grid_mgr._to_grid_relative(float(pt[0]), float(pt[1]))
            except (TypeError, ValueError):
                continue
            if not (math.isfinite(rx) and math.isfinite(ry)):
                continue
            if not (0.0 <= rx <= w_m and 0.0 <= ry <= h_m):
                continue

            c = max(0, min(self.num_cols - 1, int(math.floor(min(rx, w_m - 1e-6) / cs))))
            r = max(0, min(self.num_rows - 1, int(math.floor(min(ry, h_m - 1e-6) / cs))))
            self.cell_free_hits[r][c] += 1

            ry_grid = round(ry / cs)
            if 0 <= ry_grid <= self.num_rows and abs(ry - ry_grid * cs) <= edge_band_m:
                c_edge = int(math.floor(rx / cs))
                if 0 <= c_edge < self.num_cols:
                    local_u = (rx - c_edge * cs) / cs
                    if 0.2 <= local_u <= 0.8:
                        self.h_free_hits[ry_grid][c_edge] += 1

            rx_grid = round(rx / cs)
            if 0 <= rx_grid <= self.num_cols and abs(rx - rx_grid * cs) <= edge_band_m:
                r_edge = int(math.floor(ry / cs))
                if 0 <= r_edge < self.num_rows:
                    local_v = (ry - r_edge * cs) / cs
                    if 0.2 <= local_v <= 0.8:
                        self.v_free_hits[rx_grid][r_edge] += 1

        norm_src = str(source or "SLAM").upper().strip() or "SLAM"
        self.last_source = norm_src
        self.source_counts[norm_src] = self.source_counts.get(norm_src, 0) + 1
        self.last_update_epoch = ts
        return True

    def set_structural_tag(
        self,
        grid_cell: str,
        tag: str,
        *,
        source: str = "ONBOARD",
        confidence: Optional[float] = None,
        timestamp: Optional[float] = None,
        is_mock: bool = False,
    ) -> bool:
        """Accepts authoritative onboard structural classification (room, corridor, junction, opening, entry_exit, unknown)."""
        label = str(grid_cell or "").strip().upper()
        if self.grid_mgr.grid_to_metric_center(label) is None:
            return False
        norm_tag = str(tag or "").strip().upper()
        if norm_tag == "UNCLASSIFIED":
            norm_tag = "UNKNOWN"
        elif norm_tag == "DOORWAY":
            norm_tag = "OPENING"
        if norm_tag not in ("ROOM", "CORRIDOR", "JUNCTION", "OPENING", "ENTRY_EXIT", "OBSTACLE", "UNKNOWN"):
            return False
        ts = float(timestamp) if timestamp is not None and math.isfinite(float(timestamp)) else None
        existing = self.cell_tags.get(label)
        if existing and ts is not None and existing.get("timestamp") is not None and ts < float(existing["timestamp"]):
            return False
        conf_val: Optional[float] = None
        if confidence is not None:
            try:
                f = float(confidence)
                if math.isfinite(f):
                    conf_val = round(max(0.0, min(1.0, f)), 3)
            except (TypeError, ValueError):
                conf_val = None
        self.cell_tags[label] = {
            "tag": norm_tag,
            "source": str(source),
            "confidence": conf_val,
            "timestamp": ts,
            "is_mock": bool(is_mock),
        }
        return True

    def get_cell_edges(self, col_idx: int, row_idx: int) -> Dict[str, str]:
        return {
            "south": self._edge_state(self.h_wall_hits[row_idx][col_idx], self.h_free_hits[row_idx][col_idx]),
            "north": self._edge_state(self.h_wall_hits[row_idx + 1][col_idx], self.h_free_hits[row_idx + 1][col_idx]),
            "west": self._edge_state(self.v_wall_hits[col_idx][row_idx], self.v_free_hits[col_idx][row_idx]),
            "east": self._edge_state(self.v_wall_hits[col_idx + 1][row_idx], self.v_free_hits[col_idx + 1][row_idx]),
        }

    def export_grid_summary(self, include_cells: bool = False) -> Dict[str, Any]:
        total_cells = self.num_cols * self.num_rows
        mapped_cells = 0
        free_cells = 0
        occupied_cells = 0
        partial_cells = 0
        wall_edges = 0
        open_edges = 0
        conflicting_edges = 0
        cells_list: List[Dict[str, Any]] = []

        # Count shared edges once
        h_states = [
            [self._edge_state(self.h_wall_hits[y][x], self.h_free_hits[y][x]) for x in range(self.num_cols)]
            for y in range(self.num_rows + 1)
        ]
        v_states = [
            [self._edge_state(self.v_wall_hits[x][y], self.v_free_hits[x][y]) for y in range(self.num_rows)]
            for x in range(self.num_cols + 1)
        ]
        for row_s in h_states + v_states:
            for st in row_s:
                if st == EDGE_WALL:
                    wall_edges += 1
                elif st == EDGE_OPEN:
                    open_edges += 1
                elif st == EDGE_CONFLICTING:
                    conflicting_edges += 1

        for r in range(self.num_rows):
            for c in range(self.num_cols):
                occ_h = self.cell_occ_hits[r][c]
                free_h = self.cell_free_hits[r][c]
                edges = {
                    "south": h_states[r][c],
                    "north": h_states[r + 1][c],
                    "west": v_states[c][r],
                    "east": v_states[c + 1][r],
                }
                known_edge = any(v != EDGE_UNKNOWN for v in edges.values())
                if occ_h == 0 and free_h == 0 and not known_edge:
                    state = CELL_UNKNOWN
                else:
                    mapped_cells += 1
                    if occ_h > 0 and free_h == 0:
                        state = CELL_OCCUPIED
                        occupied_cells += 1
                    elif occ_h > 0 and free_h > 0:
                        state = CELL_PARTIAL
                        partial_cells += 1
                    else:
                        state = CELL_FREE
                        free_cells += 1

                if include_cells:
                    col_letter = self.grid_mgr.ROW_LETTERS[c] if c < len(self.grid_mgr.ROW_LETTERS) else f"C{c + 1}"
                    label = f"{col_letter}{r + 1}"
                    accessible = [d for d, st in edges.items() if st == EDGE_OPEN]
                    tag_info = self.cell_tags.get(label)
                    cells_list.append({
                        "cell": label,
                        "col": c + 1,
                        "row": r + 1,
                        "state": state,
                        "edges": edges,
                        "accessible_directions": accessible,
                        "structure_tag": tag_info["tag"] if tag_info else None,
                    })

        res: Dict[str, Any] = {
            "num_cols": self.num_cols,
            "num_rows": self.num_rows,
            "cell_size_meters": self.cell_size,
            "total_cells": total_cells,
            "mapped_cells_count": mapped_cells,
            "unknown_cells_count": total_cells - mapped_cells,
            "free_cells_count": free_cells,
            "occupied_cells_count": occupied_cells,
            "partial_cells_count": partial_cells,
            "coverage_pct": round((mapped_cells / max(1, total_cells)) * 100.0, 1),
            "wall_edges_count": wall_edges,
            "open_edges_count": open_edges,
            "conflicting_edges_count": conflicting_edges,
            "tagged_structures_count": len(self.cell_tags),
            "last_update_epoch": self.last_update_epoch,
            "last_source": self.last_source,
            "source_counts": dict(self.source_counts),
            "out_of_order_rejected_count": self.out_of_order_rejected_count,
            "structural_tags": dict(self.cell_tags),
        }
        if include_cells:
            res["cells"] = cells_list
        return res

    def evaluate_against_reference(self, ref_data: Dict[str, Any]) -> Dict[str, Any]:
        """
        TRAINING/SIMULATION-ONLY accuracy estimate against structured reference maze edges.
        Never used as official jury score.
        """
        ref_edges = (ref_data or {}).get("grid_edges", {})
        h_ref = ref_edges.get("horizontal_cartesian_y0_to_y15", [])
        v_ref = ref_edges.get("vertical_cartesian_x0_to_x15", [])
        if len(h_ref) < self.num_rows + 1 or len(v_ref) < self.num_cols + 1:
            return {"evaluated": False, "reason": "Reference maze edges unavailable or dimension mismatch."}

        total_edges = 0
        explored_edges = 0
        matched_edges = 0
        matched_cells = 0
        explored_cells = 0

        for r in range(self.num_rows):
            for c in range(self.num_cols):
                edges = self.get_cell_edges(c, r)
                expected = {
                    "south": EDGE_WALL if h_ref[r][c] else EDGE_OPEN,
                    "north": EDGE_WALL if h_ref[r + 1][c] else EDGE_OPEN,
                    "west": EDGE_WALL if v_ref[c][r] else EDGE_OPEN,
                    "east": EDGE_WALL if v_ref[c + 1][r] else EDGE_OPEN,
                }
                cell_known = any(v != EDGE_UNKNOWN for v in edges.values()) or self.cell_free_hits[r][c] > 0 or self.cell_occ_hits[r][c] > 0
                if cell_known:
                    explored_cells += 1
                    cell_ok = True
                    for side, exp_val in expected.items():
                        obs = edges[side]
                        if obs == EDGE_UNKNOWN:
                            # Unknown edges are not counted as matched or fabricated open
                            cell_ok = False
                        elif obs == exp_val:
                            matched_edges += 1
                        else:
                            cell_ok = False
                        explored_edges += 1
                    if cell_ok:
                        matched_cells += 1
                total_edges += 4

        accuracy_ratio = matched_cells / max(1, self.num_cols * self.num_rows)
        return {
            "evaluated": True,
            "evaluation_scope": "TRAINING_VERIFIED_AGAINST_REFERENCE",
            "arena_id": ref_data.get("arena_id", "unknown"),
            "total_reference_cells": self.num_cols * self.num_rows,
            "explored_cells": explored_cells,
            "matched_cells": matched_cells,
            "matched_edges": matched_edges,
            "explored_edges": explored_edges,
            "accuracy_pct": round(accuracy_ratio * 100.0, 1),
            "estimated_mapping_score_220": round(accuracy_ratio * 220.0, 1),
            "disclaimer": "Training/Simulation comparison only against Annexure 5 reference fixture; NOT an official jury score.",
        }


class CompetitionTimer:
    """
    Authoritative PS-2 AirMouse setup & flight timing tracker.
    Persists wall-clock epochs across browser refresh, WS reconnect, and restarts,
    separates setup (<= 300s) from flight (<= 1800s from takeoff), and freezes
    evidence cleanly at cutoff (1800s) or autonomous exit/termination.
    """

    def __init__(
        self,
        *,
        setup_limit_s: int = 300,
        flight_limit_s: int = 1800,
        fast_bonus_s: int = 900,
        time_fn: Optional[Callable[[], float]] = None,
        monotonic_fn: Optional[Callable[[], float]] = None,
    ):
        self.setup_limit_s = max(1, int(setup_limit_s))
        self.flight_limit_s = max(1, int(flight_limit_s))
        self.fast_bonus_s = max(1, int(fast_bonus_s))
        self._time_fn: Callable[[], float] = time_fn or time.time
        self._mono_fn: Callable[[], float] = monotonic_fn or time.monotonic
        self.reset()

    def reset(self) -> None:
        self.setup_started_epoch: Optional[float] = None
        self.setup_ended_epoch: Optional[float] = None
        self.takeoff_epoch: Optional[float] = None
        self.exit_epoch: Optional[float] = None
        self.terminated_epoch: Optional[float] = None
        self.autonomous_exit_completed: bool = False
        self.cutoff_reached: bool = False
        self.cutoff_reason: Optional[str] = None
        self._setup_start_mono: Optional[float] = None
        self._takeoff_mono: Optional[float] = None
        self._frozen_setup_elapsed: Optional[float] = None
        self._frozen_flight_elapsed: Optional[float] = None

    def _compute_setup_elapsed(self, ts: float, *, use_mono: bool) -> float:
        if self._frozen_setup_elapsed is not None:
            return max(0.0, self._frozen_setup_elapsed)
        if self.setup_started_epoch is None:
            return 0.0
        if self.setup_ended_epoch is not None or self.takeoff_epoch is not None or self.terminated_epoch is not None:
            end_setup = self.setup_ended_epoch or self.takeoff_epoch or self.terminated_epoch or ts
            return max(0.0, float(end_setup) - float(self.setup_started_epoch))
        if use_mono and self._setup_start_mono is not None:
            return max(0.0, float(self._mono_fn()) - self._setup_start_mono)
        return max(0.0, ts - float(self.setup_started_epoch))

    def _compute_flight_elapsed(self, ts: float, *, use_mono: bool) -> float:
        if self._frozen_flight_elapsed is not None:
            return max(0.0, min(float(self.flight_limit_s), self._frozen_flight_elapsed))
        if self.takeoff_epoch is None:
            return 0.0
        if self.exit_epoch is not None or self.terminated_epoch is not None:
            end_flight = self.exit_epoch or self.terminated_epoch or ts
            return max(0.0, min(float(self.flight_limit_s), float(end_flight) - float(self.takeoff_epoch)))
        if use_mono and self._takeoff_mono is not None:
            return max(0.0, min(float(self.flight_limit_s), float(self._mono_fn()) - self._takeoff_mono))
        return max(0.0, min(float(self.flight_limit_s), ts - float(self.takeoff_epoch)))

    def start_setup(self, now: Optional[float] = None) -> None:
        ts = float(now if now is not None else self._time_fn())
        if self.setup_started_epoch is None:
            self.setup_started_epoch = ts
            if now is None:
                self._setup_start_mono = float(self._mono_fn())

    def record_takeoff(self, now: Optional[float] = None) -> bool:
        """Starts the 30-min (1800s) flight clock ONLY on authoritative takeoff."""
        ts = float(now if now is not None else self._time_fn())
        if self.takeoff_epoch is not None:
            return False
        if self.setup_started_epoch is not None and self.setup_ended_epoch is None:
            setup_elapsed = self._compute_setup_elapsed(ts, use_mono=(now is None))
            self._frozen_setup_elapsed = setup_elapsed
            self.setup_ended_epoch = (float(self.setup_started_epoch) + setup_elapsed) if now is None else ts
        self.takeoff_epoch = ts
        if now is None:
            self._takeoff_mono = float(self._mono_fn())
        return True

    def record_autonomous_exit(self, now: Optional[float] = None) -> bool:
        ts = float(now if now is not None else self._time_fn())
        if self.takeoff_epoch is None or self.cutoff_reached or self.terminated_epoch is not None:
            return False
        if now is None and self._takeoff_mono is not None:
            elapsed = max(0.0, float(self._mono_fn()) - self._takeoff_mono)
        else:
            elapsed = max(0.0, ts - float(self.takeoff_epoch))
        if elapsed > float(self.flight_limit_s):
            self.cutoff_reached = True
            self.cutoff_reason = "MAX_FLIGHT_TIME_30M_EXCEEDED"
            self._frozen_flight_elapsed = float(self.flight_limit_s)
            self.terminated_epoch = float(self.takeoff_epoch) + float(self.flight_limit_s)
            return False
        self._frozen_flight_elapsed = elapsed
        end_ts = (float(self.takeoff_epoch) + elapsed) if (now is None and self._takeoff_mono is not None) else ts
        self.exit_epoch = end_ts
        self.autonomous_exit_completed = True
        self.terminated_epoch = end_ts
        return True

    def record_termination(self, reason: str = "MISSION_ENDED", now: Optional[float] = None) -> None:
        ts = float(now if now is not None else self._time_fn())
        if self.terminated_epoch is None:
            if self.takeoff_epoch is not None:
                if now is None and self._takeoff_mono is not None:
                    elapsed = max(0.0, float(self._mono_fn()) - self._takeoff_mono)
                else:
                    elapsed = max(0.0, ts - float(self.takeoff_epoch))
                if elapsed >= float(self.flight_limit_s):
                    self._frozen_flight_elapsed = float(self.flight_limit_s)
                    self.terminated_epoch = float(self.takeoff_epoch) + float(self.flight_limit_s)
                    self.cutoff_reached = True
                    self.cutoff_reason = "MAX_FLIGHT_TIME_30M_EXCEEDED"
                else:
                    self._frozen_flight_elapsed = elapsed
                    self.terminated_epoch = (float(self.takeoff_epoch) + elapsed) if (now is None and self._takeoff_mono is not None) else ts
                    self.cutoff_reason = reason
            else:
                self.terminated_epoch = ts
                self.cutoff_reason = reason

    def check_cutoff(self, now: Optional[float] = None) -> bool:
        """Returns True if 1800s flight time limit has just expired or already expired."""
        if self.cutoff_reached:
            return True
        if self.takeoff_epoch is None or self.terminated_epoch is not None:
            return False
        ts = float(now if now is not None else self._time_fn())
        if now is None and self._takeoff_mono is not None:
            elapsed = max(0.0, float(self._mono_fn()) - self._takeoff_mono)
        else:
            elapsed = max(0.0, ts - float(self.takeoff_epoch))
        if elapsed >= float(self.flight_limit_s):
            self.cutoff_reached = True
            self.cutoff_reason = "MAX_FLIGHT_TIME_30M_EXCEEDED"
            self._frozen_flight_elapsed = float(self.flight_limit_s)
            self.terminated_epoch = float(self.takeoff_epoch) + float(self.flight_limit_s)
            return True
        return False

    def snapshot(self, now: Optional[float] = None) -> Dict[str, Any]:
        ts = float(now if now is not None else self._time_fn())
        use_mono = now is None
        self.check_cutoff(now)

        setup_elapsed = self._compute_setup_elapsed(ts, use_mono=use_mono)
        flight_elapsed = self._compute_flight_elapsed(ts, use_mono=use_mono)

        setup_remaining = max(0.0, float(self.setup_limit_s) - setup_elapsed)
        flight_remaining = max(0.0, float(self.flight_limit_s) - flight_elapsed)
        fast_remaining = max(0.0, float(self.fast_bonus_s) - flight_elapsed)
        fast_eligible = bool(
            (flight_elapsed <= float(self.fast_bonus_s))
            and (not self.cutoff_reached)
            and (self.terminated_epoch is None or self.autonomous_exit_completed)
        )

        mins, secs = divmod(int(round(flight_elapsed)), 60)
        return {
            "setup_started_epoch": self.setup_started_epoch,
            "setup_ended_epoch": self.setup_ended_epoch,
            "takeoff_epoch": self.takeoff_epoch,
            "exit_epoch": self.exit_epoch,
            "terminated_epoch": self.terminated_epoch,
            "setup_elapsed_s": round(setup_elapsed, 1),
            "setup_remaining_s": round(setup_remaining, 1),
            "setup_limit_s": self.setup_limit_s,
            "setup_expired": setup_elapsed > float(self.setup_limit_s),
            "flight_started": self.takeoff_epoch is not None,
            "flight_elapsed_s": round(flight_elapsed, 1),
            "flight_elapsed_str": f"{mins:02d}:{secs:02d}",
            "flight_remaining_s": round(flight_remaining, 1),
            "flight_limit_s": self.flight_limit_s,
            "fast_bonus_threshold_s": self.fast_bonus_s,
            "fast_bonus_remaining_s": round(fast_remaining, 1),
            "fast_bonus_eligible": fast_eligible,
            "autonomous_exit_completed": self.autonomous_exit_completed,
            "cutoff_reached": self.cutoff_reached,
            "cutoff_reason": self.cutoff_reason,
            "monotonic_protected": True,
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "setup_started_epoch": self.setup_started_epoch,
            "setup_ended_epoch": self.setup_ended_epoch,
            "takeoff_epoch": self.takeoff_epoch,
            "exit_epoch": self.exit_epoch,
            "terminated_epoch": self.terminated_epoch,
            "autonomous_exit_completed": self.autonomous_exit_completed,
            "cutoff_reached": self.cutoff_reached,
            "cutoff_reason": self.cutoff_reason,
        }

    def restore_from_dict(self, data: Optional[Dict[str, Any]]) -> None:
        if not isinstance(data, dict):
            return
        self.setup_started_epoch = data.get("setup_started_epoch")
        self.setup_ended_epoch = data.get("setup_ended_epoch")
        self.takeoff_epoch = data.get("takeoff_epoch")
        self.exit_epoch = data.get("exit_epoch")
        self.terminated_epoch = data.get("terminated_epoch")
        self.autonomous_exit_completed = bool(data.get("autonomous_exit_completed", False))
        self.cutoff_reached = bool(data.get("cutoff_reached", False))
        self.cutoff_reason = data.get("cutoff_reason")
        self._setup_start_mono = None
        self._takeoff_mono = None
        self._frozen_setup_elapsed = None
        self._frozen_flight_elapsed = None
        if self.setup_started_epoch is not None and (self.setup_ended_epoch or self.takeoff_epoch or self.terminated_epoch):
            end_s = self.setup_ended_epoch or self.takeoff_epoch or self.terminated_epoch
            self._frozen_setup_elapsed = max(0.0, float(end_s) - float(self.setup_started_epoch))
        if self.takeoff_epoch is not None and (self.exit_epoch or self.terminated_epoch):
            end_f = self.exit_epoch or self.terminated_epoch
            self._frozen_flight_elapsed = max(0.0, min(float(self.flight_limit_s), float(end_f) - float(self.takeoff_epoch)))


class CompetitionRestrictionGuard:
    """
    Enforces NIDAR Rulebook v2.2 PS-2 operator restrictions when running in COMPETITION
    mode during active mission execution. Safety abort / disarm remain exempt.
    """

    def __init__(self, operation_mode: str = "TRAINING_EVAL"):
        norm = str(operation_mode or "TRAINING_EVAL").upper().strip()
        self.operation_mode = norm if norm in ("TRAINING_EVAL", "COMPETITION") else "TRAINING_EVAL"

    def set_mode(self, mode: str, *, mission_active: bool = False) -> Tuple[bool, Optional[str]]:
        norm = str(mode or "").upper().strip()
        if norm not in ("TRAINING_EVAL", "COMPETITION"):
            return False, f"Unsupported competition operation mode '{mode}'."
        if mission_active and norm != self.operation_mode:
            return False, "Cannot switch COMPETITION / TRAINING_EVAL mode while a mission is active."
        self.operation_mode = norm
        return True, None

    def check_client_action(
        self,
        action: str,
        *,
        mission_active: bool,
        flight_started: bool = False,
    ) -> Tuple[bool, Optional[str], bool]:
        """
        Returns (allowed, rejection_reason, triggers_manual_intervention_penalty).
        In TRAINING_EVAL mode, training helpers remain available.
        In COMPETITION mode after mission start, manual edits/interventions are rejected
        at the GCS boundary and logged for audit WITHOUT automatically charging -50
        unless an actual manual intervention was executed onboard.
        Safety abort/disarm remain unconditionally allowed and never penalized.
        """
        norm = str(action or "").lower().strip()
        if norm in EXEMPT_SAFETY_ACTIONS:
            return True, None, False
        if self.operation_mode != "COMPETITION":
            return True, None, False
        if not (mission_active or flight_started):
            # Pre-mission start allows setup steps, EXCEPT synthetic survivor injection
            if norm == "simulate_survivor":
                return False, "Manual/synthetic survivor tagging is disabled in COMPETITION mode.", False
            return True, None, False
        if norm in BLOCKED_COMPETITION_ACTIONS:
            return (
                False,
                f"COMPETITION LOCK: '{norm}' is prohibited after mission start (Rulebook v2.2 Sec 8.28). Only Safety Abort / Emergency Stop are permitted.",
                False,
            )
        return True, None, False

    def allows_reference_maze_overlay(self) -> bool:
        return self.operation_mode != "COMPETITION"

    def allows_config_mutation_during_mission(self, mission_active: bool) -> bool:
        if self.operation_mode == "COMPETITION" and mission_active:
            return False
        return True


class PenaltyTracker:
    """
    Tracks observable Rulebook v2.2 PS-2 penalty events cleanly separating:
      - ATTEMPTED_BLOCKED (rejected GCS commands audited with 0 penalty marks)
      - CONFIRMED_ESTIMATED (actual observed manual execution / boundary breach)
      - JURY_CONFIRMED (official organiser-entered penalty/exemption)
      - EXEMPT_SAFETY (authorized safety interventions)
    and separating raw penalty totals from any jury-applied penalty cap.
    """

    def __init__(self, penalty_cap: int = 150):
        self.penalty_cap = max(0, int(penalty_cap))
        self.events: List[Dict[str, Any]] = []
        self.audit_events: List[Dict[str, Any]] = []
        self._dedup_seen: Dict[str, Dict[str, Any]] = {}
        self.geofence_breach_count: int = 0
        self.safety_critical_disqualification: bool = False

    def reset(self) -> None:
        self.events.clear()
        self.audit_events.clear()
        self._dedup_seen.clear()
        self.geofence_breach_count = 0
        self.safety_critical_disqualification = False

    def record_blocked_attempt(
        self,
        action: str,
        *,
        reason: str = "",
        timestamp: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Logs a rejected prohibited operator command as an audit event (0 penalty marks)."""
        ts = float(timestamp if timestamp is not None else time.time())
        evt = {
            "timestamp": ts,
            "penalty_type": "ATTEMPTED_BLOCKED_COMMAND",
            "category": "ATTEMPTED_BLOCKED",
            "label": "Blocked prohibited operator command (not executed)",
            "points": 0,
            "exempt": True,
            "exempt_reason": "Command rejected before execution; official penalty applies only to executed manual interventions",
            "action": str(action or "").lower().strip(),
            "reason": reason or f"Rejected prohibited action '{action}'",
        }
        self.audit_events.append(evt)
        return evt

    def record(
        self,
        penalty_type: str,
        *,
        reason: str = "",
        exempt_reason: Optional[str] = None,
        safety_critical: bool = False,
        timestamp: Optional[float] = None,
        category: Optional[str] = None,
        dedup_key: Optional[str] = None,
    ) -> Dict[str, Any]:
        norm = str(penalty_type or "").upper().strip()
        if norm not in PENALTY_DEFINITIONS:
            raise ValueError(f"Unknown penalty type '{penalty_type}'.")
        if dedup_key is not None:
            dk = f"{norm}:{dedup_key}"
            if dk in self._dedup_seen:
                return {**self._dedup_seen[dk], "deduplicated": True}

        ts = float(timestamp if timestamp is not None else time.time())
        defn = PENALTY_DEFINITIONS[norm]
        points = 0 if exempt_reason else int(defn["points"])
        resolved_cat = str(category or ("EXEMPT_SAFETY" if exempt_reason else "CONFIRMED_ESTIMATED")).upper().strip()
        if resolved_cat not in ("CONFIRMED_ESTIMATED", "JURY_CONFIRMED", "EXEMPT_SAFETY"):
            resolved_cat = "CONFIRMED_ESTIMATED"

        evt = {
            "timestamp": ts,
            "penalty_type": norm,
            "category": resolved_cat,
            "label": defn["label"],
            "points": points,
            "exempt": bool(exempt_reason),
            "exempt_reason": exempt_reason,
            "dedup_key": dedup_key,
            "reason": reason or defn["notes"],
        }
        if dedup_key is not None:
            self._dedup_seen[f"{norm}:{dedup_key}"] = evt
        self.events.append(evt)

        if norm == "GEOFENCE_BREACH" and not exempt_reason:
            self.geofence_breach_count += 1
            if self.geofence_breach_count >= 2:
                rep = PENALTY_DEFINITIONS["REPEATED_GEOFENCE_BREACH"]
                self.events.append({
                    "timestamp": ts,
                    "penalty_type": "REPEATED_GEOFENCE_BREACH",
                    "category": resolved_cat,
                    "label": rep["label"],
                    "points": int(rep["points"]),
                    "exempt": False,
                    "exempt_reason": None,
                    "reason": f"Automatic additional -20 on geofence breach #{self.geofence_breach_count}.",
                })
        if safety_critical:
            self.safety_critical_disqualification = True
        return evt

    def summary(self) -> Dict[str, Any]:
        raw_deduction = sum(abs(int(e["points"])) for e in self.events if int(e["points"]) < 0)
        capped_deduction = min(self.penalty_cap, raw_deduction)
        counts: Dict[str, int] = {}
        for e in self.events:
            k = e["penalty_type"]
            counts[k] = counts.get(k, 0) + 1
        return {
            "raw_penalty_marks": -raw_deduction,
            "capped_penalty_marks": -capped_deduction,
            "penalty_cap_marks": self.penalty_cap,
            "jury_cap_applied": bool(raw_deduction > self.penalty_cap),
            "jury_cap_note": "GCS estimates observed penalties separately; final penalty cap remains subject to official jury review.",
            "safety_critical_disqualification": self.safety_critical_disqualification,
            "event_count": len(self.events),
            "rejected_attempt_count": len(self.audit_events),
            "counts_by_type": counts,
            "events": list(self.events[-50:]),
            "audit_events": list(self.audit_events[-50:]),
        }


def evaluate_camera_freshness(
    *,
    operating_profile: str,
    video_source: str,
    last_frame_epoch: Optional[float],
    fps: float,
    rgb_optional_enabled: bool = False,
    timeout_s: float = 2.0,
    now: Optional[float] = None,
    last_metadata_epoch: Optional[float] = None,
    last_displayed_frame_epoch: Optional[float] = None,
    observed_fps: Optional[float] = None,
) -> Dict[str, Any]:
    """
    Computes live camera feed freshness while keeping SiK RF video disabled.
    Separates metadata arrival from decoded image arrival: metadata alone NEVER
    marks a dead/stalled image stream as live.
    """
    ts = float(now if now is not None else time.time())
    prof = str(operating_profile or "SIMULATION").upper().strip()
    t_lim = max(0.5, float(timeout_s))
    age_s = round(max(0.0, ts - float(last_frame_epoch)), 2) if (last_frame_epoch and last_frame_epoch > 0) else None
    meta_age_s = round(max(0.0, ts - float(last_metadata_epoch)), 2) if (last_metadata_epoch and last_metadata_epoch > 0) else None
    disp_age_s = round(max(0.0, ts - float(last_displayed_frame_epoch)), 2) if (last_displayed_frame_epoch and last_displayed_frame_epoch > 0) else None
    has_recent_frame = (age_s is not None) and (age_s <= t_lim)
    has_recent_meta = (meta_age_s is not None) and (meta_age_s <= t_lim)

    if prof == "SIMULATION":
        if has_recent_frame:
            status = "SIMULATED"
        elif last_frame_epoch and last_frame_epoch > 0:
            status = "STALE"
        elif has_recent_meta:
            status = "NO_LIVE_FRAME"
        else:
            status = "NO_SIGNAL"
    else:
        if not rgb_optional_enabled and str(video_source or "").lower() in ("", "none", "hardware"):
            status = "UNCONFIRMED"
        elif has_recent_frame:
            status = "LIVE"
        elif last_frame_epoch and last_frame_epoch > 0:
            status = "STALE"
        elif has_recent_meta:
            status = "NO_LIVE_FRAME"
        else:
            status = "DISCONNECTED"

    eff_obs_fps = round(float(observed_fps), 1) if (observed_fps is not None and math.isfinite(float(observed_fps))) else (
        round(float(fps or 0.0), 1) if has_recent_frame else 0.0
    )

    return {
        "status": status,
        "source": video_source or "unknown",
        "operating_profile": prof,
        "last_frame_epoch": last_frame_epoch,
        "last_decoded_frame_epoch": last_frame_epoch,
        "last_metadata_epoch": last_metadata_epoch,
        "last_displayed_frame_epoch": last_displayed_frame_epoch,
        "age_seconds": age_s,
        "frame_age_seconds": age_s,
        "metadata_age_seconds": meta_age_s,
        "displayed_age_seconds": disp_age_s,
        "fps": round(float(fps or 0.0), 1),
        "observed_fps": eff_obs_fps,
        "is_live": status in ("LIVE", "SIMULATED"),
        "is_stale": status in ("STALE", "NO_LIVE_FRAME", "NO_SIGNAL", "DISCONNECTED"),
        "timeout_seconds": float(timeout_s),
        "video_over_sik_rf_blocked": True,
        "transport_note": "Continuous video requires separate local RF/companion link; 433 MHz SiK RF rejects video frames.",
    }


def evaluate_airmouse_score(
    *,
    verified_survivor_count: int,
    max_survivors: int = 6,
    grid_eval: Optional[Dict[str, Any]],
    has_live_map_display: bool,
    has_drone_pose: bool,
    autonomous_exit_completed: bool,
    manual_intervention_count: int,
    flight_elapsed_s: float,
    fast_completion_limit_s: float = 900.0,
    safe_completion: Optional[bool] = None,
    penalty_summary: Optional[Dict[str, Any]] = None,
    operation_mode: str = "TRAINING_EVAL",
    is_simulation: bool = True,
) -> Dict[str, Any]:
    """
    Computes AirMouse 600-mark assessment panel cleanly separating live observable
    metrics, training reference estimates, and official jury verification.
    """
    capped_surv = min(max(0, int(verified_survivor_count)), int(max_survivors))
    surv_marks = capped_surv * 40  # 40 marks each, max 240

    if isinstance(grid_eval, dict) and grid_eval.get("evaluated"):
        map_marks: Optional[float] = float(grid_eval.get("estimated_mapping_score_220", 0.0))
        map_status = "TRAINING_ESTIMATED_AGAINST_REF"
    else:
        map_marks = None
        map_status = "UNVERIFIED_LIVE (requires organiser reference grid)"

    gcs_display_marks = 50 if (has_live_map_display and has_drone_pose) else 0
    exit_marks = 50 if (autonomous_exit_completed and manual_intervention_count == 0) else 0
    fast_marks = 25 if (autonomous_exit_completed and 0 < float(flight_elapsed_s) <= float(fast_completion_limit_s)) else 0

    if safe_completion is True:
        safe_marks: Optional[int] = 15
    elif safe_completion is False:
        safe_marks = 0
    else:
        safe_marks = None

    pen_deduction = int((penalty_summary or {}).get("capped_penalty_marks", 0))
    known_subtotal = surv_marks + (map_marks or 0.0) + gcs_display_marks + exit_marks + fast_marks + (safe_marks or 0)
    net_observable = max(0.0, known_subtotal + pen_deduction)

    if is_simulation:
        qualification = (
            "GROUND_TRUTH_VERIFIED_TRAINING"
            if (isinstance(grid_eval, dict) and grid_eval.get("evaluated"))
            else "TRAINING_ESTIMATED"
        )
    else:
        qualification = "LIVE_OBSERVABLE_PROGRESS (OFFICIAL_JURY_PENDING)"

    return {
        "rulebook_version": "2.2",
        "max_total_marks": 600,
        "qualification": qualification,
        "operation_mode": operation_mode,
        "is_official_jury_score": False,
        "criteria": {
            "survivor_detection_localisation": {
                "max": 240,
                "observable_marks": surv_marks,
                "verified_count": capped_surv,
                "max_count": int(max_survivors),
                "formula": "40 marks x correctly tagged unique survivors (max 6)",
            },
            "grid_mapping_accuracy": {
                "max": 220,
                "observable_marks": map_marks,
                "status": map_status,
                "details": grid_eval if isinstance(grid_eval, dict) else None,
            },
            "gcs_map_display": {
                "max": 50,
                "observable_marks": gcs_display_marks,
                "achieved": bool(gcs_display_marks == 50),
            },
            "autonomous_exit": {
                "max": 50,
                "observable_marks": exit_marks,
                "achieved": bool(exit_marks == 50),
            },
            "fast_completion_bonus": {
                "max": 25,
                "observable_marks": fast_marks,
                "achieved": bool(fast_marks == 25),
                "threshold_s": float(fast_completion_limit_s),
            },
            "safe_mission_completion": {
                "max": 15,
                "observable_marks": safe_marks,
                "status": "ACHIEVED" if safe_marks == 15 else ("NOT_ACHIEVED" if safe_marks == 0 else "PENDING_COMPLETION"),
            },
        },
        "penalties": penalty_summary or {"raw_penalty_marks": 0, "capped_penalty_marks": 0, "penalty_cap_marks": 150, "events": []},
        "observable_gross_marks": round(known_subtotal, 1),
        "observable_net_marks": round(net_observable, 1),
    }


def freeze_competition_evidence(
    *,
    mission_id: Optional[str],
    operating_profile: str,
    operation_mode: str,
    timer_snapshot: Dict[str, Any],
    grid_config: Dict[str, Any],
    grid_summary: Dict[str, Any],
    survivors: List[Dict[str, Any]],
    unconfirmed_observations: List[Dict[str, Any]],
    score_summary: Dict[str, Any],
    penalty_summary: Dict[str, Any],
    camera_status: Dict[str, Any],
    reason: str,
    frozen_epoch: Optional[float] = None,
) -> Dict[str, Any]:
    """Creates an immutable, hash-sealed competition evidence snapshot at flight end/cutoff."""
    ts = float(frozen_epoch if frozen_epoch is not None else time.time())
    body = {
        "evidence_version": "1.0",
        "rulebook_version": "2.2",
        "mission_id": mission_id,
        "operating_profile": operating_profile,
        "operation_mode": operation_mode,
        "frozen_at": ts,
        "freeze_reason": reason,
        "immutable": True,
        "tamper_scope_note": "SHA-256 detects JSON payload modification/corruption; does not prevent privileged host/SQLite root rewriting.",
        "timer": timer_snapshot,
        "grid_config": grid_config,
        "competition_grid_summary": grid_summary,
        "verified_survivors": survivors,
        "unconfirmed_observations": unconfirmed_observations,
        "score_assessment": score_summary,
        "penalties": penalty_summary,
        "camera_status": camera_status,
    }
    encoded = json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")
    body["evidence_sha256"] = hashlib.sha256(encoded).hexdigest()
    return body


def verify_evidence_integrity(evidence: Optional[Dict[str, Any]]) -> Tuple[bool, str]:
    """
    Recomputes canonical SHA-256 over a competition evidence snapshot (excluding evidence_sha256).
    Detects post-freeze JSON tampering or corruption.
    """
    if not isinstance(evidence, dict):
        return False, "Missing evidence payload"
    recorded_hash = str(evidence.get("evidence_sha256") or "").strip().lower()
    if len(recorded_hash) != 64:
        return False, "Missing or malformed evidence_sha256 digest"
    body = {k: v for k, v in evidence.items() if k != "evidence_sha256"}
    encoded = json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")
    computed = hashlib.sha256(encoded).hexdigest().lower()
    if hmac.compare_digest(recorded_hash, computed):
        return True, "SHA-256 evidence digest verified"
    return False, f"Tampering/mismatch detected: expected {computed[:12]}..., got {recorded_hash[:12]}..."
