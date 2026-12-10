"""
Unified Survivor Registry, Identity Preservation, and Multi-Channel Ingestion
for NIDAR AirMouse GCS.
Preserves onboard authoritative survivor IDs and coordinates, prevents duplicate
counting and stale overwrites, separates thermal-only unconfirmed observations,
and keeps SIMULATION and HARDWARE observations isolated.
"""
from __future__ import annotations

import math
import time
from typing import Any, Dict, List, Optional, Tuple

from backend.schemas import SurvivorPayload
from mapping.grid_manager import GridManager


VALID_SURVIVOR_STATUSES = frozenset({
    "DETECTED",
    "VERIFYING",
    "CONFIRMED",
    "TRACKING",
    "LOST",
    "REACQUIRED",
    "UNCONFIRMED",
})

CONFIRMED_COUNT_STATUSES = frozenset({
    "CONFIRMED",
    "TRACKING",
    "LOST",
    "REACQUIRED",
})

ALLOWED_STATUS_TRANSITIONS = {
    "UNCONFIRMED": {"UNCONFIRMED", "DETECTED", "VERIFYING", "LOST"},
    "DETECTED": {"DETECTED", "VERIFYING", "CONFIRMED", "TRACKING", "LOST", "REACQUIRED", "UNCONFIRMED"},
    "VERIFYING": {"VERIFYING", "CONFIRMED", "TRACKING", "LOST", "REACQUIRED", "UNCONFIRMED"},
    "CONFIRMED": {"CONFIRMED", "TRACKING", "LOST", "REACQUIRED"},
    "TRACKING": {"TRACKING", "CONFIRMED", "LOST", "REACQUIRED"},
    "LOST": {"LOST", "REACQUIRED", "TRACKING", "CONFIRMED"},
    "REACQUIRED": {"REACQUIRED", "TRACKING", "CONFIRMED", "LOST"},
}

ALLOWED_COORD_FRAMES = frozenset({"map", "odom", "arena", "local", "world"})


def _is_thermal_only_source(source: str) -> bool:
    s = str(source or "").upper().strip()
    if not s:
        return False
    has_thermal = ("THERMAL" in s) or ("MLX90640" in s)
    has_rgb_or_fused = ("RGB" in s) or ("FUSED" in s) or ("OAK" in s) or ("SIM" in s)
    return has_thermal and not has_rgb_or_fused


def _finite_float_or_none(val: Any) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


class SurvivorEngine:
    """
    Single authoritative GCS survivor registry for both SIMULATION and HARDWARE observations.
    """

    def __init__(self, grid_manager: GridManager, max_survivors: Optional[int] = None, stale_timeout_sec: float = 15.0):
        self.grid_manager = grid_manager
        self.max_survivors = max_survivors
        self.stale_timeout_sec = max(1.0, float(stale_timeout_sec))
        self.survivors: Dict[str, SurvivorPayload] = {}
        self.unconfirmed_observations: Dict[str, SurvivorPayload] = {}
        self.duplicate_distance_threshold_m = 1.8  # Used only for anonymous local simulation detections

    def reset(self) -> None:
        self.survivors.clear()
        self.unconfirmed_observations.clear()

    @property
    def survivor_count(self) -> int:
        return len(self.survivors)

    @property
    def confirmed_survivor_count(self) -> int:
        return sum(1 for s in self.survivors.values() if s.status in CONFIRMED_COUNT_STATUSES and s.confirmed_human)

    @property
    def unconfirmed_count(self) -> int:
        return len(self.unconfirmed_observations)

    def _compute_grid_info(
        self,
        local_x: Optional[float],
        local_y: Optional[float],
        authoritative_grid: Optional[str] = None,
    ) -> Tuple[str, Optional[int], Optional[int]]:
        if authoritative_grid and str(authoritative_grid).strip() not in ("", "?", "??", "--", "UNKNOWN"):
            g_str = str(authoritative_grid).strip().upper()
            if g_str in ("LAUNCH_ZONE", "OUT_OF_BOUNDS", "UNVERIFIED", "INVALID"):
                return g_str, None, None
            col_char = g_str[0]
            try:
                if col_char.isalpha():
                    gx = ord(col_char) - ord("A") + 1
                    gy = int(g_str[1:]) if len(g_str) > 1 else None
                    return g_str, gx, gy
            except Exception:
                return g_str, None, None
            return g_str, None, None

        if local_x is None or local_y is None:
            return "UNKNOWN", None, None

        loc = self.grid_manager.localize_metric(local_x, local_y, coord_frame=self.grid_manager.frame_id)
        return str(loc["grid_cell"]), loc["grid_x"], loc["grid_y"]

    def process_detection(
        self,
        local_x: float,
        local_y: float,
        confidence: float,
        source: str = "THERMAL",
        survivor_id_hint: Optional[str] = None,
        rgb_time: Optional[str] = None,
        thermal_time: Optional[str] = None,
    ) -> Tuple[SurvivorPayload, bool]:
        """
        Simulation & legacy helper preserving backward-compatible test behavior.
        If survivor_id_hint is provided, looks up strictly by ID (never merges distinct IDs).
        """
        now_epoch = time.time()
        now_str = time.strftime("%H:%M:%S")
        src_upper = str(source or "THERMAL").upper().strip()

        if survivor_id_hint:
            existing = self.survivors.get(survivor_id_hint)
            if existing is not None:
                if confidence > existing.confidence:
                    existing.confidence = round(float(confidence), 2)
                if existing.source != src_upper:
                    existing.source = "FUSED_AI"
                if src_upper == "RGB" and not existing.rgb_evidence_time:
                    existing.rgb_evidence_time = rgb_time or now_str
                elif src_upper == "THERMAL" and not existing.thermal_evidence_time:
                    existing.thermal_evidence_time = thermal_time or now_str
                existing.last_seen_ts = now_epoch
                existing.last_seen_str = now_str
                existing.status = "CONFIRMED"
                return existing, False
        else:
            for existing in self.survivors.values():
                if existing.local_x is not None and existing.local_y is not None:
                    dist = math.hypot(existing.local_x - local_x, existing.local_y - local_y)
                    if dist <= self.duplicate_distance_threshold_m:
                        if confidence > existing.confidence:
                            existing.confidence = round(float(confidence), 2)
                        if existing.source != src_upper:
                            existing.source = "FUSED_AI"
                        if src_upper == "RGB" and not existing.rgb_evidence_time:
                            existing.rgb_evidence_time = rgb_time or now_str
                        elif src_upper == "THERMAL" and not existing.thermal_evidence_time:
                            existing.thermal_evidence_time = thermal_time or now_str
                        existing.last_seen_ts = now_epoch
                        existing.last_seen_str = now_str
                        existing.status = "CONFIRMED"
                        return existing, False

        if survivor_id_hint and survivor_id_hint not in self.survivors:
            assigned_id = survivor_id_hint
        else:
            idx = len(self.survivors) + 1
            if self.max_survivors and idx > self.max_survivors:
                # Preserve existing IDs rather than overwriting the N-th survivor; return cap note via existing if same
                assigned_id = f"S{idx:02d}"
            else:
                assigned_id = f"S{idx:02d}"

        grid_cell, grid_x, grid_y = self._compute_grid_info(local_x, local_y)
        payload = SurvivorPayload(
            id=assigned_id,
            local_x=round(float(local_x), 2),
            local_y=round(float(local_y), 2),
            grid_x=grid_x,
            grid_y=grid_y,
            grid_cell=grid_cell,
            confidence=round(float(confidence), 2),
            source=src_upper,
            status="CONFIRMED",
            timestamp=now_str,
            rgb_evidence_time=rgb_time or (now_str if src_upper == "RGB" else None),
            thermal_evidence_time=thermal_time or (now_str if src_upper == "THERMAL" else None),
            first_seen_ts=now_epoch,
            last_seen_ts=now_epoch,
            first_seen_str=now_str,
            last_seen_str=now_str,
            data_freshness="SIMULATED",
            operating_profile="SIMULATION",
            is_simulation=True,
            coord_frame="map",
            uncertainty_m=0.35,
            confirmed_human=True,
            source_channel="SIMULATION",
        )
        self.survivors[assigned_id] = payload
        return payload, True

    def ingest_observation(
        self,
        raw_payload: Dict[str, Any],
        *,
        operating_profile: str = "SIMULATION",
        source_channel: str = "ROS2",
        now_epoch: Optional[float] = None,
    ) -> Tuple[bool, Optional[SurvivorPayload], bool, Optional[str]]:
        """
        Unified validated ingestion interface for onboard ROS 2, SiK RF, and simulation
        survivor / heat-candidate observations.
        Returns (accepted, payload, is_new, error_reason).
        """
        if not isinstance(raw_payload, dict):
            return False, None, False, "Survivor payload must be a JSON object."

        norm_profile = "HARDWARE" if str(operating_profile).upper().strip() == "HARDWARE" else "SIMULATION"
        is_sim_data = bool(raw_payload.get("is_simulation", norm_profile == "SIMULATION"))
        if norm_profile == "HARDWARE" and is_sim_data:
            return False, None, False, "Rejected simulated survivor observation in HARDWARE profile."

        sid = str(raw_payload.get("id") or raw_payload.get("survivor_id") or "").strip()
        if not sid or len(sid) > 32:
            return False, None, False, "Missing or invalid authoritative survivor 'id'."

        # Validate confidence
        conf_val = _finite_float_or_none(raw_payload.get("confidence", raw_payload.get("conf")))
        if conf_val is None or not (0.0 <= conf_val <= 1.0):
            return False, None, False, "Survivor confidence must be finite in [0.0, 1.0]."

        # Validate coordinate frame if specified
        raw_frame = raw_payload.get("coord_frame", raw_payload.get("frame_id", "map"))
        if not isinstance(raw_frame, str) or raw_frame.strip().lower() not in ALLOWED_COORD_FRAMES:
            return False, None, False, f"Invalid or unsupported coordinate frame '{raw_frame}'."
        coord_frame = raw_frame.strip().lower()

        # Coordinates may be absent/unavailable only for explicit unavailable markers; otherwise both must be finite
        raw_x = raw_payload.get("local_x", raw_payload.get("x"))
        raw_y = raw_payload.get("local_y", raw_payload.get("y"))
        if (raw_x is None) != (raw_y is None):
            return False, None, False, "Incomplete coordinate pair (both x and y required)."

        local_x: Optional[float] = None
        local_y: Optional[float] = None
        if raw_x is not None and raw_y is not None:
            lx = _finite_float_or_none(raw_x)
            ly = _finite_float_or_none(raw_y)
            if lx is None or ly is None or abs(lx) > 500.0 or abs(ly) > 500.0:
                return False, None, False, "Invalid or out-of-bounds survivor coordinates."
            local_x = round(lx, 2)
            local_y = round(ly, 2)

        now_ts = float(now_epoch if now_epoch is not None else time.time())
        obs_ts = _finite_float_or_none(
            raw_payload.get("obs_timestamp", raw_payload.get("source_timestamp", raw_payload.get("timestamp_epoch")))
        )
        if obs_ts is None and isinstance(raw_payload.get("timestamp"), (int, float)) and not isinstance(raw_payload.get("timestamp"), bool):
            obs_ts = float(raw_payload["timestamp"])
        if obs_ts is not None and not math.isfinite(obs_ts):
            return False, None, False, "Non-finite observation timestamp."
        effective_ts = obs_ts if obs_ts is not None else now_ts

        # Stale rejection for excessively old messages (> 60s old relative to current wall time when explicit obs_ts supplied)
        if obs_ts is not None and (now_ts - obs_ts) > 60.0 and raw_payload.get("status", "") not in CONFIRMED_COUNT_STATUSES:
            return False, None, False, "Rejected excessively stale observation timestamp."

        raw_source = str(raw_payload.get("source") or raw_payload.get("detection_source") or "UNKNOWN").upper().strip()
        raw_status = str(raw_payload.get("status") or "DETECTED").upper().strip()
        if raw_status not in VALID_SURVIVOR_STATUSES:
            return False, None, False, f"Invalid survivor status '{raw_status}'."

        # Thermal-only enforcement: heat source alone NEVER classifies as confirmed human
        thermal_only = _is_thermal_only_source(raw_source) or (raw_payload.get("confirmed_human") is False)
        if thermal_only and norm_profile == "HARDWARE":
            if raw_status == "CONFIRMED":
                return False, None, False, "Thermal-only observation cannot be classified as CONFIRMED survivor."
            raw_status = "UNCONFIRMED"

        is_unconfirmed_only = (raw_status == "UNCONFIRMED") or (thermal_only and norm_profile == "HARDWARE")
        store = self.unconfirmed_observations if is_unconfirmed_only else self.survivors
        existing = store.get(sid)

        # Prevent out-of-order older messages from overwriting newer valid state
        if existing is not None and existing.last_seen_ts is not None and obs_ts is not None:
            if obs_ts < existing.last_seen_ts:
                return False, existing, False, f"Rejected out-of-order older observation for {sid}."

        # Validate status state transition if existing record present
        if existing is not None:
            allowed_next = ALLOWED_STATUS_TRANSITIONS.get(existing.status, set(VALID_SURVIVOR_STATUSES))
            if raw_status not in allowed_next:
                return False, existing, False, f"Invalid status transition {existing.status} -> {raw_status} for {sid}."

        now_str = time.strftime("%H:%M:%S", time.localtime(effective_ts)) if effective_ts > 100000 else time.strftime("%H:%M:%S")
        auth_grid = raw_payload.get("grid_cell", raw_payload.get("grid_box"))
        if raw_frame is None or str(raw_payload.get("coord_frame", raw_payload.get("frame_id", ""))).strip() == "":
            # If caller omitted coord_frame AND gave no authoritative grid label, flag as UNVERIFIED rather than guessing
            if not auth_grid:
                grid_cell, grid_x, grid_y = "UNVERIFIED", None, None
            else:
                grid_cell, grid_x, grid_y = self._compute_grid_info(local_x, local_y, auth_grid)
        else:
            grid_cell, grid_x, grid_y = self._compute_grid_info(local_x, local_y, auth_grid)

        unc_val = _finite_float_or_none(raw_payload.get("uncertainty_m", raw_payload.get("uncertainty")))
        if unc_val is None:
            unc_val = 1.2 if is_unconfirmed_only else 0.35

        freshness = "SIMULATED" if (norm_profile == "SIMULATION" and is_sim_data) else "FRESH"

        if existing is not None:
            # Update existing record preserving authoritative ID & earliest first_seen timestamp
            if local_x is not None and local_y is not None:
                existing.local_x = local_x
                existing.local_y = local_y
                existing.grid_cell = grid_cell
                existing.grid_x = grid_x
                existing.grid_y = grid_y
            existing.confidence = round(max(existing.confidence, conf_val), 2) if raw_status == "CONFIRMED" else round(conf_val, 2)
            if existing.source != raw_source and ("THERMAL" in existing.source and "RGB" in raw_source):
                existing.source = "FUSED_AI"
            else:
                existing.source = raw_source
            existing.status = raw_status
            existing.timestamp = now_str
            existing.last_seen_ts = effective_ts
            existing.last_seen_str = now_str
            existing.data_freshness = freshness
            existing.operating_profile = norm_profile
            existing.is_simulation = (norm_profile == "SIMULATION")
            existing.coord_frame = coord_frame
            existing.uncertainty_m = round(unc_val, 2)
            existing.confirmed_human = (not is_unconfirmed_only) and (raw_status in CONFIRMED_COUNT_STATUSES)
            existing.source_channel = source_channel
            if "RGB" in raw_source or "FUSED" in raw_source:
                existing.rgb_evidence_time = existing.rgb_evidence_time or now_str
            if "THERMAL" in raw_source or "FUSED" in raw_source:
                existing.thermal_evidence_time = existing.thermal_evidence_time or now_str
            return True, existing, False, None

        # Promote from unconfirmed observation if authoritative RGB/FUSED confirmation arrives under same ID
        promoted_first_ts = effective_ts
        promoted_first_str = now_str
        promoted_thermal_time = now_str if ("THERMAL" in raw_source or "FUSED" in raw_source) else None
        if not is_unconfirmed_only and sid in self.unconfirmed_observations:
            prev_unconf = self.unconfirmed_observations.pop(sid)
            promoted_first_ts = prev_unconf.first_seen_ts or effective_ts
            promoted_first_str = prev_unconf.first_seen_str or now_str
            promoted_thermal_time = prev_unconf.thermal_evidence_time or promoted_thermal_time

        payload = SurvivorPayload(
            id=sid,
            local_x=local_x,
            local_y=local_y,
            grid_x=grid_x,
            grid_y=grid_y,
            grid_cell=grid_cell,
            confidence=round(conf_val, 2),
            source=raw_source,
            status=raw_status,
            timestamp=now_str,
            rgb_evidence_time=now_str if ("RGB" in raw_source or "FUSED" in raw_source) else None,
            thermal_evidence_time=promoted_thermal_time,
            first_seen_ts=promoted_first_ts,
            last_seen_ts=effective_ts,
            first_seen_str=promoted_first_str,
            last_seen_str=now_str,
            data_freshness=freshness,
            operating_profile=norm_profile,
            is_simulation=(norm_profile == "SIMULATION"),
            coord_frame=coord_frame,
            uncertainty_m=round(unc_val, 2),
            confirmed_human=(not is_unconfirmed_only) and (raw_status in CONFIRMED_COUNT_STATUSES),
            source_channel=source_channel,
        )
        store[sid] = payload
        return True, payload, True, None

    def get_all_survivors(self) -> List[SurvivorPayload]:
        return list(self.survivors.values())

    def get_unconfirmed_observations(self) -> List[SurvivorPayload]:
        return list(self.unconfirmed_observations.values())
