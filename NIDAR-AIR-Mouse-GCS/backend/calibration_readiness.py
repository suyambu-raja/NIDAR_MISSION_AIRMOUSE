"""
Centralized Calibration Session State Machine, ESC Protocol Compatibility Auditor,
and Read-Only PreFlight Readiness Evaluator for NIDAR AirMouse GCS.

Strict isolation rules:
- Simulated calibrations NEVER mark physical hardware as calibrated or flight-ready.
- DShot600 ESC configuration (T-Motor F55A Pro III 4-in-1 + F90 2806.5 KV1300)
  disables legacy PWM 1000-2000 us endpoint calibration with explicit reasoning.
- PreFlight readiness requires verified physical evidence for all mandatory checks
  before reporting physical readiness; optional unconfirmed sensors remain UNVERIFIED.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import time
import uuid
from typing import Any, Callable, Dict, List, Optional, Tuple

from backend.hardware_health import HardwareHealthRegistry
from backend.mission_planner_service import validate_mission_plan
from config.config_manager import ConfigManager, GCSConfig, UNCONFIRMED_SENSOR_KEYS
from mapping.grid_manager import GridManager


CALIBRATION_TYPES = ("ACCELEROMETER", "COMPASS", "RADIO", "ESC")

VALID_CALIBRATION_STATES = frozenset({
    "NOT_STARTED",
    "UNAVAILABLE",
    "UNVERIFIED",
    "IN_PROGRESS",
    "WAITING_FOR_USER",
    "COMPLETED",
    "FAILED",
    "CANCELLED",
    "TIMEOUT",
    "BLOCKED",
})

ACTIVE_CALIBRATION_STATES = frozenset({"IN_PROGRESS", "WAITING_FOR_USER"})

READINESS_STATES = frozenset({"PASS", "FAIL", "WARNING", "UNAVAILABLE", "UNVERIFIED"})

ACCEL_STEP_INSTRUCTIONS = (
    "1/6: Place vehicle LEVEL on surface and confirm.",
    "2/6: Place vehicle on its LEFT SIDE and confirm.",
    "3/6: Place vehicle on its RIGHT SIDE and confirm.",
    "4/6: Place vehicle NOSE DOWN and confirm.",
    "5/6: Place vehicle NOSE UP and confirm.",
    "6/6: Place vehicle INVERTED (on back) and confirm.",
)

ALLOWED_CALIBRATION_TRANSITIONS: Dict[str, frozenset[str]] = {
    "NOT_STARTED": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "BLOCKED", "FAILED"}),
    "UNAVAILABLE": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "BLOCKED", "NOT_STARTED"}),
    "UNVERIFIED": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "BLOCKED", "FAILED"}),
    "IN_PROGRESS": frozenset({"WAITING_FOR_USER", "IN_PROGRESS", "COMPLETED", "FAILED", "CANCELLED", "TIMEOUT", "BLOCKED"}),
    "WAITING_FOR_USER": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "COMPLETED", "FAILED", "CANCELLED", "TIMEOUT", "BLOCKED"}),
    "COMPLETED": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "UNVERIFIED", "NOT_STARTED"}),
    "FAILED": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "BLOCKED", "NOT_STARTED"}),
    "CANCELLED": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "BLOCKED", "NOT_STARTED"}),
    "TIMEOUT": frozenset({"IN_PROGRESS", "WAITING_FOR_USER", "UNAVAILABLE", "BLOCKED", "NOT_STARTED"}),
    "BLOCKED": frozenset({"NOT_STARTED", "UNAVAILABLE", "IN_PROGRESS", "WAITING_FOR_USER"}),
}


class CalibrationTransitionError(ValueError):
    """Raised when an invalid calibration state transition or concurrent conflict occurs."""


@dataclass
class CalibrationSession:
    calibration_type: str
    operating_profile: str
    session_id: Optional[str] = None
    status: str = "NOT_STARTED"
    progress_pct: float = 0.0
    current_step: int = 0
    total_steps: int = 1
    step_instruction: str = ""
    started_at: Optional[float] = None
    updated_at: Optional[float] = None
    completed_at: Optional[float] = None
    timeout_seconds: float = 60.0
    result: Optional[Dict[str, Any]] = None
    error_reason: Optional[str] = None
    is_simulated: bool = False
    physical_calibrated: bool = False
    protocol_compatible: bool = True
    notes: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def normalize_calibration_type(calib_type: str) -> str:
    norm = str(calib_type or "").strip().upper()
    aliases = {
        "ACCEL": "ACCELEROMETER",
        "IMU": "ACCELEROMETER",
        "MAG": "COMPASS",
        "RC": "RADIO",
    }
    norm = aliases.get(norm, norm)
    if norm not in CALIBRATION_TYPES:
        raise CalibrationTransitionError(f"Unsupported calibration type '{calib_type}'.")
    return norm


def evaluate_esc_compatibility(cfg: GCSConfig) -> Dict[str, Any]:
    """
    Audits legacy PWM throttle-endpoint ESC calibration against configured ESC/motor baseline.
    DShot600 uses digital frames and does NOT support PWM 1000-2000 us endpoint calibration.
    """
    pwr = cfg.hardware.power
    protocol = str(pwr.esc_protocol or "").strip()
    protocol_upper = protocol.upper()
    esc_model = str(pwr.esc_model or "T-Motor F55A Pro III 4-in-1")
    motor_model = str(getattr(pwr, "motor_model", "T-Motor F90 2806.5 KV1300"))
    is_digital_dshot = protocol_upper.startswith("DSHOT") or protocol_upper == "ONESHOT125" and False
    compatible = not is_digital_dshot and protocol_upper in ("PWM", "ONESHOT", "ONESHOT125", "STANDARD_PWM")

    if is_digital_dshot:
        reason = (
            f"Legacy PWM 1000-2000 us endpoint calibration is NOT APPLICABLE to {protocol} on "
            f"{esc_model} ({motor_model}). Digital DShot600 frames require no analog pulse-width calibration."
        )
    elif not compatible:
        reason = f"ESC protocol '{protocol or 'UNSET'}' has no verified GCS calibration procedure."
    else:
        reason = f"Analog PWM calibration compatible with {protocol} ({esc_model})."

    return {
        "esc_model": esc_model,
        "esc_protocol": protocol or "UNKNOWN",
        "motor_model": motor_model,
        "fcu_model": cfg.hardware.flight_controller.model,
        "pwm_endpoint_calib_applicable": compatible,
        "is_digital_protocol": is_digital_dshot,
        "recommended_action": "VERIFY_ESC_TELEMETRY_AND_ROTATION_BENCH_SAFE" if is_digital_dshot else "PWM_ENDPOINT_CALIB",
        "explanation": reason,
        "prop_removal_interlock_required": True,
    }


class CalibrationManager:
    """
    Authoritative GCS calibration state manager enforcing:
    - Explicit state machine transitions & concurrent session locks
    - Timeout tracking & recovery (release UI/session locks on fail/cancel/timeout)
    - Simulation vs physical calibration isolation (simulation never certifies physical HW)
    - ESC DShot600 compatibility enforcement
    """

    def __init__(
        self,
        config: GCSConfig,
        *,
        event_callback: Optional[Callable[[str, str, Dict[str, Any]], None]] = None,
    ):
        self.config = config
        self._event_callback = event_callback
        self._operating_profile: str = config.active_profile_name
        self._sessions: Dict[str, CalibrationSession] = {}
        # Physical calibration flags are ALWAYS False until verified non-simulated hardware evidence arrives
        self._physical_calibrated: Dict[str, bool] = {ct: False for ct in CALIBRATION_TYPES}
        self._reset_sessions_for_profile(self._operating_profile)

    def _emit_event(self, event_name: str, calib_type: str, session: CalibrationSession) -> None:
        if self._event_callback is not None:
            try:
                self._event_callback(event_name, calib_type, session.to_dict())
            except Exception:
                pass

    def _reset_sessions_for_profile(self, profile: str) -> None:
        prof = str(profile or "SIMULATION").upper()
        self._operating_profile = prof
        esc_compat = evaluate_esc_compatibility(self.config)
        for ct in CALIBRATION_TYPES:
            if ct == "ESC" and not esc_compat["pwm_endpoint_calib_applicable"]:
                self._sessions[ct] = CalibrationSession(
                    calibration_type=ct,
                    operating_profile=prof,
                    status="BLOCKED",
                    total_steps=4,
                    step_instruction=esc_compat["explanation"],
                    error_reason=esc_compat["explanation"],
                    is_simulated=False,
                    physical_calibrated=False,
                    protocol_compatible=False,
                    notes="Legacy PWM ESC endpoint procedure disabled for DShot600.",
                )
            else:
                init_state = "NOT_STARTED" if prof == "SIMULATION" else "UNAVAILABLE"
                self._sessions[ct] = CalibrationSession(
                    calibration_type=ct,
                    operating_profile=prof,
                    status=init_state,
                    total_steps=6 if ct == "ACCELEROMETER" else (4 if ct == "ESC" else 1),
                    step_instruction="Ready to run SIMULATED workflow." if prof == "SIMULATION" else "Physical hardware disconnected; calibration unavailable.",
                    is_simulated=(prof == "SIMULATION"),
                    physical_calibrated=self._physical_calibrated.get(ct, False),
                    protocol_compatible=True,
                )

    def set_operating_profile(self, profile: str, config: Optional[GCSConfig] = None) -> None:
        if config is not None:
            self.config = config
        self._physical_calibrated = {ct: False for ct in CALIBRATION_TYPES}
        self._reset_sessions_for_profile(profile)

    def active_session_type(self) -> Optional[str]:
        for ct, sess in self._sessions.items():
            if sess.status in ACTIVE_CALIBRATION_STATES:
                return ct
        return None

    def _transition_allowed(self, current: str, target: str) -> bool:
        return target in ALLOWED_CALIBRATION_TRANSITIONS.get(current, frozenset())

    def check_timeouts(self, now: Optional[float] = None) -> List[Dict[str, Any]]:
        ts = now if now is not None else time.time()
        timed_out: List[Dict[str, Any]] = []
        for ct, sess in self._sessions.items():
            if sess.status in ACTIVE_CALIBRATION_STATES and sess.updated_at is not None:
                if (ts - sess.updated_at) > max(1.0, float(sess.timeout_seconds)):
                    sess.status = "TIMEOUT"
                    sess.updated_at = ts
                    sess.completed_at = ts
                    sess.error_reason = f"{ct} calibration timed out after {sess.timeout_seconds:.0f}s."
                    self._emit_event("CALIBRATION_TIMEOUT", ct, sess)
                    timed_out.append(sess.to_dict())
        return timed_out

    def start_session(
        self,
        calib_type: str,
        *,
        is_hardware_connected: bool = False,
        confirm_props_removed: bool = False,
        respect_esc_protocol: bool = True,
        timeout_seconds: float = 60.0,
        now: Optional[float] = None,
    ) -> CalibrationSession:
        ts = now if now is not None else time.time()
        self.check_timeouts(ts)
        ct = normalize_calibration_type(calib_type)
        current = self._sessions[ct]

        # 1. Hardware execution guard: physical calibration commands remain blocked unless explicitly connected
        if self._operating_profile == "HARDWARE":
            if not is_hardware_connected:
                current.status = "UNAVAILABLE"
                current.updated_at = ts
                current.error_reason = f"Physical hardware disconnected; {ct} calibration blocked."
                current.is_simulated = False
                current.physical_calibrated = False
                self._emit_event("CALIBRATION_BLOCKED", ct, current)
                raise CalibrationTransitionError(current.error_reason)
            # Even with connection, physical calibration commands must remain disabled in Task 24 scope
            current.status = "BLOCKED"
            current.updated_at = ts
            current.error_reason = "Physical calibration command execution is disabled by Task 24 safety policy."
            current.physical_calibrated = False
            self._emit_event("CALIBRATION_BLOCKED", ct, current)
            raise CalibrationTransitionError(current.error_reason)

        # 2. Prevent concurrent active sessions of another type
        active_other = self.active_session_type()
        if active_other is not None and active_other != ct:
            raise CalibrationTransitionError(
                f"Concurrent calibration rejected: {active_other} session is already {self._sessions[active_other].status}."
            )

        # 3. ESC protocol compatibility & propeller removal safety interlock
        esc_compat = evaluate_esc_compatibility(self.config)
        if ct == "ESC":
            if not confirm_props_removed:
                current.status = "BLOCKED"
                current.updated_at = ts
                current.error_reason = "Safety Interlock: Propellers must be confirmed removed before ESC workflow."
                self._emit_event("CALIBRATION_BLOCKED", ct, current)
                raise CalibrationTransitionError(current.error_reason)
            if respect_esc_protocol and not esc_compat["pwm_endpoint_calib_applicable"]:
                current.status = "BLOCKED"
                current.updated_at = ts
                current.protocol_compatible = False
                current.error_reason = esc_compat["explanation"]
                self._emit_event("CALIBRATION_BLOCKED", ct, current)
                raise CalibrationTransitionError(esc_compat["explanation"])

        is_sim = self._operating_profile == "SIMULATION"
        total_steps = 6 if ct == "ACCELEROMETER" else (4 if ct == "ESC" else 1)
        initial_state = "WAITING_FOR_USER" if ct == "ACCELEROMETER" else "IN_PROGRESS"
        instruction = (
            ACCEL_STEP_INSTRUCTIONS[0]
            if ct == "ACCELEROMETER"
            else (f"[SIMULATED] Performing {ct} calibration in virtual environment..." if is_sim else f"Running {ct} calibration...")
        )

        new_sess = CalibrationSession(
            calibration_type=ct,
            operating_profile=self._operating_profile,
            session_id=f"CAL_{ct[:4]}_{uuid.uuid4().hex[:8].upper()}",
            status=initial_state,
            progress_pct=round((1 / total_steps) * 100.0, 1) if ct == "ACCELEROMETER" else 15.0,
            current_step=1 if ct == "ACCELEROMETER" else 0,
            total_steps=total_steps,
            step_instruction=instruction,
            started_at=ts,
            updated_at=ts,
            timeout_seconds=max(1.0, float(timeout_seconds)),
            result=None,
            error_reason=None,
            is_simulated=is_sim,
            physical_calibrated=False,
            protocol_compatible=(esc_compat["pwm_endpoint_calib_applicable"] if ct == "ESC" else True),
            notes="SIMULATION SESSION — never certifies physical hardware." if is_sim else "",
        )
        self._sessions[ct] = new_sess
        self._emit_event("CALIBRATION_STARTED", ct, new_sess)
        return new_sess

    def advance_step(self, calib_type: str, *, now: Optional[float] = None) -> CalibrationSession:
        ts = now if now is not None else time.time()
        self.check_timeouts(ts)
        ct = normalize_calibration_type(calib_type)
        sess = self._sessions[ct]
        if sess.status not in ACTIVE_CALIBRATION_STATES:
            raise CalibrationTransitionError(
                f"Cannot advance {ct} calibration from state '{sess.status}'."
            )

        if sess.current_step < sess.total_steps:
            sess.current_step += 1
            sess.updated_at = ts
            if ct == "ACCELEROMETER" and sess.current_step <= len(ACCEL_STEP_INSTRUCTIONS):
                sess.step_instruction = ACCEL_STEP_INSTRUCTIONS[sess.current_step - 1]
                sess.status = "WAITING_FOR_USER"
            else:
                sess.status = "IN_PROGRESS"
            sess.progress_pct = round((sess.current_step / max(1, sess.total_steps)) * 100.0, 1)
            return sess

        return self.complete_session(ct, now=ts)

    def complete_session(
        self,
        calib_type: str,
        *,
        result: Optional[Dict[str, Any]] = None,
        now: Optional[float] = None,
    ) -> CalibrationSession:
        ts = now if now is not None else time.time()
        self.check_timeouts(ts)
        ct = normalize_calibration_type(calib_type)
        sess = self._sessions[ct]
        if not self._transition_allowed(sess.status, "COMPLETED") or sess.status not in ACTIVE_CALIBRATION_STATES:
            raise CalibrationTransitionError(
                f"Cannot complete {ct} calibration from state '{sess.status}'."
            )

        # Simulated completion never marks physical hardware calibrated
        sess.status = "COMPLETED"
        sess.progress_pct = 100.0
        sess.current_step = sess.total_steps
        sess.updated_at = ts
        sess.completed_at = ts
        sess.physical_calibrated = False if sess.is_simulated else bool(self._physical_calibrated.get(ct, False))
        sess.result = dict(result or {})
        if sess.is_simulated:
            sess.result.setdefault("is_simulated", True)
            sess.result.setdefault("note", "SIMULATED calibration only — physical hardware remains UNVERIFIED.")
        sess.step_instruction = f"[SIMULATED] {ct} calibration complete (virtual only)." if sess.is_simulated else f"{ct} calibration completed."
        self._emit_event("CALIBRATION_COMPLETED", ct, sess)
        return sess

    def cancel_session(self, calib_type: str, reason: str = "Cancelled by operator", *, now: Optional[float] = None) -> CalibrationSession:
        ts = now if now is not None else time.time()
        ct = normalize_calibration_type(calib_type)
        sess = self._sessions[ct]
        if sess.status not in ACTIVE_CALIBRATION_STATES:
            raise CalibrationTransitionError(
                f"Cannot cancel {ct} calibration when status is '{sess.status}'."
            )
        sess.status = "CANCELLED"
        sess.updated_at = ts
        sess.completed_at = ts
        sess.error_reason = reason
        sess.step_instruction = f"{ct} calibration cancelled cleanly; interface unlocked."
        sess.physical_calibrated = False
        self._emit_event("CALIBRATION_CANCELLED", ct, sess)
        return sess

    def fail_session(self, calib_type: str, reason: str, *, now: Optional[float] = None) -> CalibrationSession:
        ts = now if now is not None else time.time()
        ct = normalize_calibration_type(calib_type)
        sess = self._sessions[ct]
        if not self._transition_allowed(sess.status, "FAILED"):
            raise CalibrationTransitionError(
                f"Cannot transition {ct} from '{sess.status}' to FAILED."
            )
        sess.status = "FAILED"
        sess.updated_at = ts
        sess.completed_at = ts
        sess.error_reason = str(reason or "Calibration error")
        sess.step_instruction = f"{ct} failed: {sess.error_reason}. Ready to retry."
        sess.physical_calibrated = False
        self._emit_event("CALIBRATION_FAILED", ct, sess)
        return sess

    def get_snapshot(self, now: Optional[float] = None) -> Dict[str, Any]:
        ts = now if now is not None else time.time()
        self.check_timeouts(ts)
        return {
            "operating_profile": self._operating_profile,
            "is_simulation": self._operating_profile == "SIMULATION",
            "active_session_type": self.active_session_type(),
            "physical_commands_enabled": False,
            "esc_compatibility": evaluate_esc_compatibility(self.config),
            "sessions": {ct: sess.to_dict() for ct, sess in self._sessions.items()},
            "physical_calibrated": dict(self._physical_calibrated),
        }


def _make_check(
    key: str,
    label: str,
    mandatory: bool,
    status: str,
    summary: str,
    last_valid_update: Optional[float] = None,
    details: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    norm_status = status if status in READINESS_STATES else "UNVERIFIED"
    return {
        "key": key,
        "label": label,
        "mandatory": mandatory,
        "status": norm_status,
        "summary": summary,
        "last_valid_update": last_valid_update,
        "details": details or {},
    }


def evaluate_preflight_readiness(
    *,
    cfg_mgr: ConfigManager,
    health_registry: HardwareHealthRegistry,
    calibration_mgr: CalibrationManager,
    grid_mgr: GridManager,
    latest_telemetry: Optional[Dict[str, Any]] = None,
    occupancy_snapshot: Optional[Dict[str, Any]] = None,
    mission_plan: Optional[Dict[str, Any]] = None,
    failsafe_state: Optional[Dict[str, Any]] = None,
    camera_status: Optional[Dict[str, Any]] = None,
    operation_mode: Optional[str] = None,
    reference_maze_preloaded: bool = False,
    is_hardware_connected: bool = False,
    now: Optional[float] = None,
) -> Dict[str, Any]:
    """
    Read-only PreFlight readiness evaluator reusing ConfigManager, HardwareHealthRegistry,
    CalibrationManager, and MissionPlanValidator.
    Never infers physical readiness from successful simulation checks.
    """
    ts = now if now is not None else time.time()
    cfg = cfg_mgr.config
    profile = cfg.active_profile_name
    is_sim = not cfg.is_hardware_mode
    subs = health_registry.snapshot(now=ts)
    cal_snap = calibration_mgr.get_snapshot(now=ts)

    checks: List[Dict[str, Any]] = []

    def _sub(name: str) -> Dict[str, Any]:
        return subs.get(name, {})

    # 1. Flight-controller heartbeat (Mandatory)
    pix = _sub("pixhawk_6c")
    pix_st = str(pix.get("health_status", "DISCONNECTED")).upper()
    telem_src = str((latest_telemetry or {}).get("telemetry_source") or pix.get("data_source") or "INTERNAL_SIMULATION").upper()
    is_sitl_src = "EXTERNAL_SITL" in telem_src
    is_mock_ros_src = "MOCK_ROS" in telem_src
    if is_sim:
        if is_sitl_src:
            fc_stat = "PASS" if pix_st == "SIMULATED" else ("WARNING" if pix_st == "STALE" else "UNAVAILABLE")
            fc_msg = (
                "External ArduPilot SITL MAVLink telemetry active (SIMULATED FCU only — physical Pixhawk 6C NOT verified)"
                if fc_stat == "PASS"
                else f"External SITL telemetry link: {pix_st} (physical Pixhawk 6C NOT verified)"
            )
        elif is_mock_ros_src:
            fc_stat = "PASS" if pix_st == "SIMULATED" else ("WARNING" if pix_st == "STALE" else "UNAVAILABLE")
            fc_msg = (
                "Mock ROS 2 interface active (MOCK ROS DATA only — physical Pixhawk 6C & ROS hardware NOT verified)"
                if fc_stat == "PASS"
                else f"Mock ROS 2 interface link: {pix_st} (physical Pixhawk 6C NOT verified)"
            )
        else:
            fc_stat = "PASS" if pix_st in ("SIMULATED", "CONNECTED") else "UNAVAILABLE"
            fc_msg = "Simulated FCU virtual heartbeat active" if fc_stat == "PASS" else "Simulator FCU disconnected"
    else:
        fc_stat = "PASS" if (is_hardware_connected and pix_st == "CONNECTED") else ("FAIL" if pix_st in ("STALE", "ERROR") else "UNAVAILABLE")
        fc_msg = f"Pixhawk 6C status: {pix_st}"
    checks.append(_make_check("flight_controller_heartbeat", "Pixhawk 6C FCU Heartbeat", True, fc_stat, fc_msg, pix.get("last_valid_update")))

    # 2. Battery telemetry availability (Mandatory)
    batt = _sub("pm02_power")
    batt_st = str(batt.get("health_status", "DISCONNECTED")).upper()
    telem_bv = latest_telemetry.get("battery_v") if isinstance(latest_telemetry, dict) else None
    if is_sim:
        bat_stat = "PASS" if batt_st in ("SIMULATED", "CONNECTED") else "UNAVAILABLE"
        bat_msg = f"Simulated PM02 telemetry ({telem_bv:.1f}V)" if (bat_stat == "PASS" and telem_bv is not None) else f"Simulated PM02: {batt_st}"
    else:
        if batt_st == "CONNECTED" and telem_bv is not None and float(telem_bv) >= cfg.hardware.power.voltage_critical_v:
            bat_stat = "PASS"
            bat_msg = f"PM02 telemetry {float(telem_bv):.1f}V nominal"
        elif batt_st == "ERROR" or (telem_bv is not None and float(telem_bv) < cfg.hardware.power.voltage_critical_v):
            bat_stat = "FAIL"
            bat_msg = f"PM02 battery threshold critical or invalid ({batt_st})"
        else:
            bat_stat = "UNAVAILABLE"
            bat_msg = f"PM02 battery telemetry {batt_st}"
    checks.append(_make_check("battery_telemetry", "PM02 6S Battery Telemetry", True, bat_stat, bat_msg, batt.get("last_valid_update")))

    # 3. Battery configuration consistency (Mandatory)
    pwr = cfg.hardware.power
    batt_cfg_ok = (
        pwr.battery_cells == 6
        and pwr.battery_capacity_mah >= 1000
        and pwr.voltage_critical_v < pwr.voltage_warning_v < pwr.voltage_nominal_v <= pwr.voltage_full_v
    )
    checks.append(_make_check(
        "battery_config_consistency",
        "6S 10000mAh Battery Configuration",
        True,
        "PASS" if batt_cfg_ok else "FAIL",
        f"6S {pwr.battery_capacity_mah}mAh ({pwr.voltage_critical_v}V crit / {pwr.voltage_warning_v}V warn)" if batt_cfg_ok else "Invalid 6S threshold ordering",
    ))

    # 4. SiK RF communication status (Mandatory)
    sik = _sub("sik_rf_radio")
    sik_st = str(sik.get("health_status", "DISCONNECTED")).upper()
    if is_sim:
        rf_stat = "PASS" if sik_st in ("SIMULATED", "CONNECTED") else ("WARNING" if sik_st == "DEGRADED" else "UNAVAILABLE")
        rf_msg = f"Virtual 433 MHz SiK bridge: {sik_st}"
    else:
        rf_stat = "PASS" if sik_st == "CONNECTED" else ("FAIL" if sik_st in ("STALE", "ERROR", "DEGRADED") else "UNAVAILABLE")
        rf_msg = f"Physical 433 MHz SiK link: {sik_st}"
    checks.append(_make_check("rf_communication", "433 MHz 100mW SiK RF Link", True, rf_stat, rf_msg, sik.get("last_valid_update")))

    # 5. Raspberry Pi 5 resource status (Mandatory on onboard, WARNING if running on dev host in HW)
    rpi = _sub("raspberry_pi_5")
    res_sum = rpi.get("details", {}) if isinstance(rpi.get("details"), dict) else {}
    is_rpi = bool(res_sum.get("is_raspberry_pi", False))
    res_status = str(res_sum.get("status", rpi.get("health_status", "UNKNOWN"))).upper()
    if res_status == "CRITICAL":
        rpi_stat, rpi_msg = "FAIL", f"Compute resources CRITICAL ({res_sum.get('data_source', 'HOST')})"
    elif is_sim:
        rpi_stat, rpi_msg = "PASS" if res_sum or rpi.get("health_status") == "SIMULATED" else "WARNING", f"Dev host monitor ({res_sum.get('data_source', 'HOST')}); RPi5 hardware not attached"
    else:
        if not is_rpi:
            rpi_stat, rpi_msg = "UNVERIFIED", "Running on non-Raspberry Pi host; onboard RPi 5 metrics unverified"
        else:
            rpi_stat = "PASS" if res_status == "NOMINAL" else "WARNING"
            rpi_msg = f"Raspberry Pi 5 8GB resource status: {res_status}"
    checks.append(_make_check("raspberry_pi_resources", "Raspberry Pi 5 (8GB) Resources", True, rpi_stat, rpi_msg, rpi.get("last_valid_update")))

    # 6. Hailo inference status
    hailo_s = dict(getattr(health_registry, "hailo_status", {}) or {})
    hailo_avail = bool(hailo_s.get("accelerator_available", False))
    hailo_hef = bool(hailo_s.get("model_artifact_available", False))
    if is_sim:
        h_stat = "WARNING" if not hailo_avail else "PASS"
        h_msg = "Hailo-8L unavailable on Windows dev host (simulation uses virtual survivor detections)" if not hailo_avail else "Hailo-8L hardware ready"
    else:
        if hailo_avail and hailo_hef:
            h_stat, h_msg = "PASS", "Hailo-8L NPU + HEF model ready"
        else:
            h_stat, h_msg = "UNVERIFIED", hailo_s.get("error_status") or "Hailo-8L NPU / .hef model unavailable"
    checks.append(_make_check("hailo_inference", "AI HAT+ (Hailo-8L 13 TOPS)", not is_sim, h_stat, h_msg))

    # 7. Thermal sensor availability (MLX90640 32x24)
    mlx = _sub("mlx90640_thermal")
    mlx_st = str(mlx.get("health_status", "DISCONNECTED")).upper()
    if is_sim:
        th_stat = "PASS" if mlx_st in ("SIMULATED", "CONNECTED") else "WARNING"
        th_msg = f"MLX90640 32x24: {mlx_st} (simulation only)"
    else:
        th_stat = "PASS" if mlx_st == "CONNECTED" else ("FAIL" if mlx_st in ("ERROR", "STALE") else "UNAVAILABLE")
        th_msg = f"MLX90640 32x24 hardware: {mlx_st}"
    checks.append(_make_check("thermal_sensor", "MLX90640 Thermal Array (32x24)", True, th_stat, th_msg, mlx.get("last_valid_update")))

    # 8. Optional navigation/vision sensors (never mark physical readiness PASS without validated evidence)
    opt_states = {}
    opt_unconfirmed = []
    for k in UNCONFIRMED_SENSOR_KEYS:
        sub_opt = _sub(k)
        cfg_opt = getattr(cfg.hardware.optional_sensors, k, None)
        cfg_avail = str(getattr(cfg_opt, "availability", "UNCONFIRMED")).upper().strip()
        sub_stat = str(sub_opt.get("health_status") or cfg_avail).upper()
        opt_states[k] = sub_stat if sub_stat == "CONNECTED" else f"{sub_stat} (HW:{cfg_avail})" if is_sim else sub_stat
        if sub_stat != "CONNECTED":
            opt_unconfirmed.append(k)
    checks.append(_make_check(
        "optional_navigation_sensors",
        "Optional Nav/Vision Sensors (LiDAR, RGB, Stereo, Flow, Range)",
        False,
        "UNVERIFIED" if opt_unconfirmed else "PASS",
        f"{len(opt_unconfirmed)}/5 optional sensors UNCONFIRMED physically" if opt_unconfirmed else "All optional sensors verified",
        details=opt_states,
    ))

    # 9. Localization freshness
    telem_age = pix.get("last_valid_update")
    if is_sim:
        loc_stat = "PASS" if latest_telemetry else "WARNING"
        loc_msg = "Simulated indoor pose stream active" if latest_telemetry else "Awaiting initial simulated pose packet"
    else:
        if not telem_age or not latest_telemetry:
            loc_stat, loc_msg = "UNAVAILABLE", "No validated localization telemetry received"
        elif (ts - float(telem_age)) > cfg.safety.telemetry_timeout_seconds:
            loc_stat, loc_msg = "FAIL", f"Localization telemetry stale ({ts - float(telem_age):.1f}s > {cfg.safety.telemetry_timeout_seconds}s)"
        else:
            loc_stat, loc_msg = "PASS", "Localization telemetry fresh"
    checks.append(_make_check("localization_freshness", "Localization Data Freshness", True, loc_stat, loc_msg, telem_age))

    # 10. Occupancy map availability
    has_occ = isinstance(occupancy_snapshot, dict) and bool(occupancy_snapshot.get("occupied_cells") or occupancy_snapshot.get("free_cells"))
    if is_sim:
        map_stat = "PASS" if has_occ else "WARNING"
        map_msg = "Simulated occupancy map available" if has_occ else "Occupancy map snapshot not yet populated"
    else:
        map_stat = "PASS" if (has_occ and not occupancy_snapshot.get("is_simulation", False)) else "UNVERIFIED"
        map_msg = "Live occupancy map available" if map_stat == "PASS" else "No verified hardware occupancy map available"
    checks.append(_make_check("occupancy_map", "Indoor Occupancy Map", not is_sim, map_stat, map_msg))

    # 11. Mission draft validation
    if isinstance(mission_plan, dict) and isinstance(mission_plan.get("waypoints"), list):
        mval = validate_mission_plan(
            mission_plan,
            grid_mgr=grid_mgr,
            occupancy_snapshot=occupancy_snapshot,
            max_waypoints=int(cfg.map.max_draft_waypoints),
        )
        m_status = "PASS" if mval["status"] == "VALID_DRAFT" else ("FAIL" if mval["status"] == "INVALID" else "UNVERIFIED")
        m_msg = mval["safety_notice"]
    else:
        m_status = "UNVERIFIED"
        m_msg = "No validated mission plan draft attached"
    checks.append(_make_check("mission_draft", "Mission Plan Draft Validation", False, m_status, m_msg))

    # 12. Calibration status (Simulation completion NEVER satisfies physical readiness!)
    esc_compat = cal_snap["esc_compatibility"]
    any_sim_calib_done = any(
        s.get("status") == "COMPLETED" and s.get("is_simulated")
        for s in cal_snap["sessions"].values()
    )
    all_hw_cal = all(bool(cal_snap["physical_calibrated"].get(ct, False)) for ct in ("ACCELEROMETER", "COMPASS", "RADIO"))
    if is_sim:
        cal_stat = "PASS" if any_sim_calib_done else "WARNING"
        cal_msg = (
            "Simulated calibration completed (physical Pixhawk calibration still UNVERIFIED)"
            if any_sim_calib_done
            else "No simulated calibration run yet; physical calibration UNVERIFIED"
        )
    else:
        cal_stat = "PASS" if all_hw_cal else "UNVERIFIED"
        cal_msg = "Hardware FCU sensors calibrated" if all_hw_cal else "Physical IMU/Compass/Radio calibration UNVERIFIED"
    checks.append(_make_check(
        "calibration_status",
        "Sensor & ESC Calibration Status",
        not is_sim,
        cal_stat,
        cal_msg,
        details={"esc_protocol": esc_compat["esc_protocol"], "pwm_calib_applicable": esc_compat["pwm_endpoint_calib_applicable"]},
    ))

    # 13. Configuration validity (ConfigManager)
    cfg_res = cfg_mgr.validate_config(cfg)
    checks.append(_make_check(
        "configuration_validity",
        "ConfigManager Configuration Validity",
        True,
        "PASS" if cfg_res.valid else "FAIL",
        "Configuration valid" if cfg_res.valid else "; ".join(cfg_res.errors[:2]),
    ))

    # 14. Safety interlock status
    phys_enabled = False
    active_failsafes = []
    if isinstance(failsafe_state, dict):
        active_failsafes = [k for k, v in failsafe_state.items() if isinstance(v, dict) and v.get("active")]
    if active_failsafes:
        saf_stat = "FAIL"
        saf_msg = f"Active failsafe condition(s): {', '.join(active_failsafes)}"
    else:
        saf_stat = "PASS"
        saf_msg = f"Physical FCU/motor commands LOCKED (allow_physical_commands={phys_enabled})"
    checks.append(_make_check("safety_interlocks", "Safety Interlocks & Failsafe Clear", True, saf_stat, saf_msg))

    # 15. Operating profile consistency
    prof_ok = (is_sim and not cfg.is_hardware_mode) or ((not is_sim) and cfg.is_hardware_mode and not cfg.profiles.hardware.allow_simulation_data)
    checks.append(_make_check(
        "operating_profile_consistency",
        "Simulation / Hardware Isolation",
        True,
        "PASS" if prof_ok else "FAIL",
        f"Operating profile {profile} isolation verified" if prof_ok else "Profile isolation violation detected",
    ))

    # 16. AirMouse Rulebook v2.2 All-Up Weight (<= 10.0 kg)
    comp = cfg.competition
    op_mode = str(operation_mode or comp.operation_mode or "TRAINING_EVAL").upper().strip()
    is_comp_mode = (op_mode == "COMPETITION")
    auw = comp.measured_auw_kg
    if auw is None:
        auw_stat = "UNVERIFIED"
        auw_msg = f"Measured drone AUW not recorded yet (Rulebook limit <= {comp.max_auw_kg} kg)."
    elif float(auw) > float(comp.max_auw_kg):
        auw_stat = "FAIL"
        auw_msg = f"Measured AUW {float(auw):.2f} kg EXCEEDS {comp.max_auw_kg:.1f} kg Rulebook limit!"
    else:
        auw_stat = "PASS"
        auw_msg = f"Measured AUW {float(auw):.2f} kg <= {comp.max_auw_kg:.1f} kg limit."
    checks.append(_make_check(
        "airmouse_auw_limit",
        "AirMouse Max AUW <= 10 kg (Rulebook v2.2)",
        bool((not is_sim) or is_comp_mode or (auw is not None and float(auw) > float(comp.max_auw_kg))),
        auw_stat,
        auw_msg,
    ))

    # 17. Mandatory Full Propeller Covers / Guards (Sec 8.30)
    guards_ok = bool(comp.propeller_guards_verified)
    checks.append(_make_check(
        "propeller_guards",
        "Full Propeller Guards / Covers (Sec 8.30)",
        bool((not is_sim) or is_comp_mode),
        "PASS" if guards_ok else "UNVERIFIED",
        "Full propeller guards verified" if guards_ok else "Propeller guard physical inspection UNVERIFIED",
    ))

    # 18. GPS/GNSS-Denied & No-External-Network Compliance (Sec 8.4 & 8.24)
    gnss_off = bool(comp.gnss_navigation_disabled)
    net_off = bool(comp.external_networks_disabled)
    gnss_sitl_active = bool((latest_telemetry or {}).get("gnss_sitl_present", False))
    gnss_net_ok = gnss_off and net_off
    if is_sitl_src or gnss_sitl_active:
        gnss_check_stat = "UNVERIFIED"
        gnss_msg = (
            "External SITL telemetry active (GNSS-enabled SITL does NOT verify GPS-denied onboard localisation)"
            if gnss_net_ok
            else "GNSS or external network compliance disabled in config!"
        )
    else:
        gnss_check_stat = "PASS" if gnss_net_ok else "FAIL"
        gnss_msg = "GNSS navigation disabled & external networks disallowed" if gnss_net_ok else "GNSS or external network compliance disabled in config!"
    checks.append(_make_check(
        "no_gnss_no_external_net",
        "GNSS-Denied & Local Link Only (Sec 8.4 / 8.24)",
        not is_sim,
        gnss_check_stat,
        gnss_msg,
    ))

    # 19. Arena Bounds, 1m Grid, 2ft Launch Zone & Competition Clean Map
    arena_ok = (
        0 < float(cfg.map.grid_width_meters) <= float(comp.max_arena_width_m)
        and 0 < float(cfg.map.grid_height_meters) <= float(comp.max_arena_height_m)
        and abs(float(cfg.map.cell_size_meters) - float(comp.cell_size_meters)) < 1e-6
    )
    if is_comp_mode and reference_maze_preloaded:
        arena_stat = "FAIL"
        arena_msg = "COMPETITION violation: Reference maze preloaded into active mission map!"
    elif not arena_ok:
        arena_stat = "WARNING" if not is_comp_mode else "FAIL"
        arena_msg = (
            f"Arena config {cfg.map.grid_width_meters}m x {cfg.map.grid_height_meters}m @ {cfg.map.cell_size_meters}m "
            f"(Rulebook max {comp.max_arena_width_m}m x {comp.max_arena_height_m}m @ {comp.cell_size_meters}m)."
        )
    else:
        arena_stat = "PASS"
        arena_msg = f"15m max / 1m grid & 2ft x 2ft launch area ({comp.launch_zone_size_m:.4f}m) ready."
    checks.append(_make_check(
        "arena_rulebook_compliance",
        "15m / 1m Grid & Launch/Exit Configuration",
        bool(is_comp_mode),
        arena_stat,
        arena_msg,
    ))

    # 20. Live Camera Feed Availability (Sec 8.27, separate from 433 MHz SiK RF)
    cam_st = str((camera_status or {}).get("status", "UNCONFIRMED")).upper()
    if is_sim:
        cam_check_stat = "PASS" if cam_st in ("SIMULATED", "LIVE") else "WARNING"
        cam_msg = f"Simulated camera feed: {cam_st} (SiK RF excluded)"
    else:
        cam_check_stat = "PASS" if cam_st == "LIVE" else ("FAIL" if cam_st == "STALE" else "UNVERIFIED")
        cam_msg = f"Onboard camera link: {cam_st} (SiK RF excluded)"
    checks.append(_make_check(
        "live_camera_feed",
        "Live Camera Feed Stream (Sec 8.27)",
        bool((not is_sim) and is_comp_mode),
        cam_check_stat,
        cam_msg,
    ))

    blocking_conditions = [
        f"{c['label']}: {c['summary']}"
        for c in checks
        if c["mandatory"] and c["status"] in ("FAIL", "UNAVAILABLE", "UNVERIFIED")
    ]
    warnings = [
        f"{c['label']}: {c['summary']}"
        for c in checks
        if c["status"] == "WARNING" or (not c["mandatory"] and c["status"] in ("UNAVAILABLE", "UNVERIFIED"))
    ]

    mandatory_all_pass = all(c["status"] == "PASS" for c in checks if c["mandatory"])
    simulation_ready = bool(is_sim and mandatory_all_pass and not active_failsafes and cfg_res.valid)
    physical_ready = bool((not is_sim) and is_hardware_connected and mandatory_all_pass and all_hw_cal and cfg_res.valid and not active_failsafes)

    if not is_sim:
        physical_status = "READY" if physical_ready else ("NOT READY" if any(c["status"] == "FAIL" for c in checks if c["mandatory"]) else "UNVERIFIED")
        overall_banner = (
            "✅ PHYSICAL HARDWARE VERIFIED — READY"
            if physical_ready
            else f"⛔ PHYSICAL FLIGHT {physical_status}: {len(blocking_conditions)} mandatory blocker(s)"
        )
    else:
        physical_status = "UNVERIFIED"
        overall_banner = (
            "🎮 SIMULATION READY (Physical Flight Readiness: UNVERIFIED / NOT READY — Hardware Unavailable)"
            if simulation_ready
            else "⚠️ SIMULATION PREFLIGHT CHECKS INCOMPLETE / BLOCKED (Physical Flight: NOT READY)"
        )

    return {
        "operating_profile": profile,
        "is_simulation": is_sim,
        "physical_hardware_available": bool(is_hardware_connected and not is_sim),
        "physical_commands_enabled": False,
        "physical_ready": physical_ready,
        "physical_status": physical_status,
        "simulation_ready": simulation_ready,
        "overall_banner": overall_banner,
        "blocking_conditions": blocking_conditions,
        "warnings": warnings,
        "last_evaluated_at": ts,
        "calibration_summary": {
            "active_session": cal_snap["active_session_type"],
            "esc_protocol": esc_compat["esc_protocol"],
            "esc_pwm_applicable": esc_compat["pwm_endpoint_calib_applicable"],
            "physical_calibrated": cal_snap["physical_calibrated"],
        },
        "failsafe_summary": failsafe_state or {},
        "checks": checks,
    }
