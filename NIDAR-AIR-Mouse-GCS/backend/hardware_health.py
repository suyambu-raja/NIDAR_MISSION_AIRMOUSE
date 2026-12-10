"""
Centralized Hardware Health Registry & Sensor Interface Validators for NIDAR AirMouse GCS.
Manages subsystem connectivity, freshness, Hailo-8L status, MLX90640 32x24 thermal
matrix validation, Pixhawk 6C / PM02 / 433 MHz SiK RF diagnostics, and host vs RPi 5
resource telemetry while preserving SIMULATION vs HARDWARE isolation.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import importlib.util
import math
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from config.config_manager import GCSConfig, UNCONFIRMED_SENSOR_KEYS

try:
    from detection_node.inference_backend import detect_hailo_hardware as _ros_detect_hailo_hardware
except Exception:
    _ros_detect_hailo_hardware = None


VALID_HEALTH_STATES = frozenset({
    "CONNECTED",
    "DISCONNECTED",
    "SIMULATED",
    "UNCONFIRMED",
    "UNVERIFIED",
    "DEGRADED",
    "STALE",
    "ERROR",
})

UNCONFIRMED_DEVICE_LABELS = {
    "lidar": ("2D LiDAR (Optional)", "RANGE_SCAN"),
    "rgb_camera": ("RGB Camera (Optional)", "RGB_CAMERA"),
    "stereo_camera": ("Stereo Camera (Optional)", "STEREO_DEPTH"),
    "optical_flow": ("Optical Flow (Optional)", "OPTICAL_FLOW"),
    "downward_rangefinder": ("Downward Rangefinder (Optional)", "RANGEFINDER"),
}


@dataclass
class SubsystemHealth:
    subsystem_name: str
    device_type: str
    operating_profile: str
    availability: str                # AVAILABLE | SIMULATED | UNAVAILABLE | UNCONFIRMED
    health_status: str               # CONNECTED | DISCONNECTED | SIMULATED | UNCONFIRMED | UNVERIFIED | DEGRADED | STALE | ERROR
    last_valid_update: Optional[float] = None
    data_freshness: str = "NO_DATA"  # FRESH | STALE | SIMULATED | NO_DATA | UNVERIFIED
    error_reason: Optional[str] = None
    validation_status: str = "UNVERIFIED"  # VALIDATED | UNVERIFIED | INVALID | SIMULATED
    data_source: str = "UNAVAILABLE"
    details: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self, now: Optional[float] = None) -> Dict[str, Any]:
        d = asdict(self)
        ts = now if now is not None else time.time()
        d["age_seconds"] = round(max(0.0, ts - self.last_valid_update), 2) if self.last_valid_update else None
        return d


def probe_hailo_status(
    device_path: str = "/dev/hailo0",
    model_path: str = "",
) -> Dict[str, Any]:
    """
    Read-only probe of Hailo-8L NPU & HailoRT availability.
    Reuses detection_node.inference_backend.detect_hailo_hardware when importable.
    Never fabricates /dev/hailo0, HailoRT bindings, or .hef files.
    """
    if _ros_detect_hailo_hardware is not None:
        try:
            hw = _ros_detect_hailo_hardware(device_path)
        except Exception as exc:
            hw = {
                "available": False,
                "hailort_installed": False,
                "device_path": device_path,
                "device_exists": False,
                "vdevice_count": 0,
                "reason": str(exc),
            }
    else:
        hailort_installed = importlib.util.find_spec("hailo_platform") is not None
        dev_exists = Path(device_path).exists() if device_path else False
        reason = (
            "hailo_platform (HailoRT) Python package not installed"
            if not hailort_installed
            else (f"No Hailo-8L device detected at {device_path}" if not dev_exists else "Hailo-8L hardware ready")
        )
        hw = {
            "available": bool(hailort_installed and dev_exists),
            "hailort_installed": hailort_installed,
            "device_path": device_path,
            "device_exists": dev_exists,
            "vdevice_count": 0,
            "reason": reason,
        }

    hef_str = str(model_path or "").strip()
    hef_exists = bool(hef_str and Path(hef_str).is_file() and Path(hef_str).suffix.lower() == ".hef")
    if not hef_str:
        hef_reason = "No HEF model artifact path configured"
    elif not Path(hef_str).exists():
        hef_reason = f"HEF model artifact missing: {hef_str}"
    elif Path(hef_str).suffix.lower() != ".hef":
        hef_reason = f"Configured artifact is not a .hef file: {hef_str}"
    else:
        hef_reason = None

    err = hw.get("reason") if not hw.get("available") else hef_reason
    return {
        "accelerator_available": bool(hw.get("available", False)),
        "hardware_detected": bool(hw.get("device_exists", False) or int(hw.get("vdevice_count", 0) or 0) > 0),
        "runtime_available": bool(hw.get("hailort_installed", False)),
        "device_path": device_path,
        "model_artifact_available": hef_exists,
        "model_loaded": False,
        "model_path": hef_str or None,
        "active_backend": "UNAVAILABLE" if not hw.get("available") else "HAILO-8L",
        "fps": None,
        "latency_ms": None,
        "last_successful_inference": None,
        "error_status": err,
        "verified": False,
    }


def validate_mlx90640_payload(
    payload: Dict[str, Any],
    *,
    expected_width: int = 32,
    expected_height: int = 24,
    valid_min_c: float = -40.0,
    valid_max_c: float = 300.0,
    max_invalid_ratio: float = 0.30,
) -> Tuple[bool, Dict[str, Any], Optional[str]]:
    """
    Validates an MLX90640 32x24 thermal frame/stats payload.
    Returns (valid, normalized_summary, error_reason).
    Never marks a thermal detection as a confirmed survivor from thermal data alone.
    """
    if not isinstance(payload, dict):
        return False, {}, "Thermal payload must be a JSON object."

    matrix_raw = payload.get("temperature_c")
    if matrix_raw is None:
        matrix_raw = payload.get("matrix")

    ts = payload.get("timestamp", time.time())
    if isinstance(ts, bool) or not isinstance(ts, (int, float)) or not math.isfinite(float(ts)):
        return False, {}, "Thermal timestamp must be a finite numeric epoch."
    ts_val = float(ts)

    min_temp = None
    max_temp = None
    ambient_temp = None
    invalid_pixels = 0
    total_pixels = expected_width * expected_height

    if matrix_raw is not None:
        try:
            arr = np.asarray(matrix_raw, dtype=float)
        except Exception:
            return False, {}, "Thermal matrix could not be converted to numeric array."

        if arr.ndim == 1 and arr.size == total_pixels:
            arr = arr.reshape((expected_height, expected_width))
        elif arr.shape != (expected_height, expected_width):
            return (
                False,
                {},
                f"Invalid MLX90640 matrix dimensions {arr.shape}; expected ({expected_height}, {expected_width}) [32x24].",
            )

        finite_mask = np.isfinite(arr) & (arr >= valid_min_c) & (arr <= valid_max_c)
        invalid_pixels = int(total_pixels - int(np.count_nonzero(finite_mask)))
        if (invalid_pixels / float(total_pixels)) > max_invalid_ratio:
            return (
                False,
                {},
                f"MLX90640 excessive invalid/out-of-range pixels: {invalid_pixels}/{total_pixels}.",
            )
        valid_vals = arr[finite_mask]
        if valid_vals.size == 0:
            return False, {}, "MLX90640 matrix contains zero valid pixels."

        min_temp = round(float(np.min(valid_vals)), 2)
        max_temp = round(float(np.max(valid_vals)), 2)
        ambient_raw = payload.get("ambient_temp_c", payload.get("background_temp_c"))
        if ambient_raw is not None:
            if isinstance(ambient_raw, bool) or not isinstance(ambient_raw, (int, float)) or not math.isfinite(float(ambient_raw)):
                return False, {}, "Thermal ambient_temp_c must be finite."
            ambient_temp = round(float(ambient_raw), 2)
        else:
            ambient_temp = round(float(np.median(valid_vals)), 2)
    else:
        return False, {}, "Thermal payload missing 32x24 'temperature_c' matrix."

    # Normalize candidate observations strictly as unconfirmed heat candidates
    raw_cands = payload.get("candidates") or payload.get("thermal_candidates") or []
    if not isinstance(raw_cands, list):
        return False, {}, "Thermal 'candidates' must be a list."

    safe_candidates: List[Dict[str, Any]] = []
    for idx, c in enumerate(raw_cands[:20]):
        if not isinstance(c, dict):
            continue
        peak = c.get("peak_temp_c")
        conf = c.get("confidence", 0.5)
        if isinstance(peak, (int, float)) and not isinstance(peak, bool) and not math.isfinite(float(peak)):
            return False, {}, f"Candidate #{idx} has non-finite peak_temp_c."
        if isinstance(conf, (int, float)) and not isinstance(conf, bool) and not math.isfinite(float(conf)):
            return False, {}, f"Candidate #{idx} has non-finite confidence."
        safe_candidates.append({
            "candidate_id": c.get("candidate_id", idx + 1),
            "peak_temp_c": round(float(peak), 2) if isinstance(peak, (int, float)) else max_temp,
            "confidence": round(max(0.0, min(1.0, float(conf))), 3),
            "uncertainty": round(float(c.get("uncertainty", 0.45)), 3),
            "confirmed_human": False,
            "classification": "heat_candidate",
            "requires_rgb_fusion": True,
        })

    return True, {
        "sensor_model": "MLX90640 (32x24)",
        "width": expected_width,
        "height": expected_height,
        "timestamp": ts_val,
        "min_temp_c": min_temp,
        "max_temp_c": max_temp,
        "ambient_temp_c": ambient_temp,
        "invalid_pixel_count": invalid_pixels,
        "candidate_count": len(safe_candidates),
        "candidates": safe_candidates,
        "confirmed_human_allowed": False,
        "sensor_verified": bool(payload.get("sensor_verified", False)),
    }, None


class HardwareHealthRegistry:
    """
    Single authoritative health registry for all NIDAR AirMouse hardware subsystems.
    Strictly separates SIMULATION vs HARDWARE evidence and evaluates staleness.
    """

    def __init__(self, config: GCSConfig):
        self.config = config
        self.subsystems: Dict[str, SubsystemHealth] = {}
        self.hailo_status: Dict[str, Any] = {}
        self.thermal_status_detail: Dict[str, Any] = {}
        self.pixhawk_status: Dict[str, Any] = {}
        self.reset(config.active_profile_name)

    def reset(self, operating_profile: str) -> None:
        profile = "HARDWARE" if str(operating_profile).upper().strip() == "HARDWARE" else "SIMULATION"
        is_sim = profile == "SIMULATION"

        self.hailo_status = probe_hailo_status(
            device_path=self.config.hardware.compute.hailo_device,
            model_path=self.config.hardware.compute.hailo_hef_path,
        )
        if is_sim:
            self.hailo_status["active_backend"] = "SIMULATED"

        self.thermal_status_detail = {
            "sensor_model": "MLX90640 (32x24)",
            "status": "SIMULATED" if is_sim else "DISCONNECTED",
            "min_temp_c": None,
            "max_temp_c": None,
            "ambient_temp_c": None,
            "candidate_count": 0,
            "candidates": [],
            "confirmed_human_allowed": False,
            "freshness": "SIMULATED" if is_sim else "NO_DATA",
            "last_update": None,
            "error_reason": None if is_sim else "No validated MLX90640 thermal frame received.",
        }

        self.pixhawk_status = {
            "heartbeat_available": False,
            "firmware_id": "SIMULATED_ARDUPILOT" if is_sim else "UNKNOWN",
            "battery_telemetry_available": False,
            "pm02_status": "SIMULATED" if is_sim else "DISCONNECTED",
            "flight_controller_status": "SIMULATED" if is_sim else "DISCONNECTED",
            "last_valid_telemetry": None,
            "battery_v": None,
            "battery_pct": None,
            "battery_a": None,
        }

        self.subsystems = {
            "raspberry_pi_5": SubsystemHealth(
                subsystem_name="raspberry_pi_5",
                device_type="Raspberry Pi 5 (8GB) + Active Cooler",
                operating_profile=profile,
                availability="AVAILABLE",
                health_status="UNVERIFIED" if not is_sim else "SIMULATED",
                data_freshness="NO_DATA",
                validation_status="UNVERIFIED",
                data_source="PENDING_SAMPLE",
            ),
            "hailo_ai_hat": SubsystemHealth(
                subsystem_name="hailo_ai_hat",
                device_type="Raspberry Pi AI HAT+ (Hailo-8L 13 TOPS)",
                operating_profile=profile,
                availability="SIMULATED" if is_sim else ("AVAILABLE" if self.hailo_status["accelerator_available"] else "UNAVAILABLE"),
                health_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_freshness="SIMULATED" if is_sim else "UNVERIFIED",
                error_reason=None if is_sim else self.hailo_status.get("error_status"),
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="SIMULATOR" if is_sim else "HAILO_PROBE",
                details=dict(self.hailo_status),
            ),
            "mlx90640_thermal": SubsystemHealth(
                subsystem_name="mlx90640_thermal",
                device_type="MLX90640 Thermal Array (32x24 I2C)",
                operating_profile=profile,
                availability="SIMULATED" if is_sim else "UNAVAILABLE",
                health_status="SIMULATED" if is_sim else "DISCONNECTED",
                data_freshness="SIMULATED" if is_sim else "NO_DATA",
                error_reason=None if is_sim else "Awaiting MLX90640 frames",
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="SIMULATOR" if is_sim else "UNAVAILABLE",
                details=dict(self.thermal_status_detail),
            ),
            "pixhawk_6c": SubsystemHealth(
                subsystem_name="pixhawk_6c",
                device_type="Holybro Pixhawk 6C (ArduPilot)",
                operating_profile=profile,
                availability="SIMULATED" if is_sim else "UNAVAILABLE",
                health_status="SIMULATED" if is_sim else "DISCONNECTED",
                data_freshness="SIMULATED" if is_sim else "NO_DATA",
                error_reason=None if is_sim else "Pixhawk 6C heartbeat unavailable",
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="SIMULATOR" if is_sim else "UNAVAILABLE",
                details=dict(self.pixhawk_status),
            ),
            "pm02_power": SubsystemHealth(
                subsystem_name="pm02_power",
                device_type="PM02 Power Module (6S 10000mAh LiPo + T-Motor F55A Pro III)",
                operating_profile=profile,
                availability="SIMULATED" if is_sim else "UNAVAILABLE",
                health_status="SIMULATED" if is_sim else "DISCONNECTED",
                data_freshness="SIMULATED" if is_sim else "NO_DATA",
                error_reason=None if is_sim else "PM02 battery telemetry unavailable",
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="SIMULATOR" if is_sim else "UNAVAILABLE",
            ),
            "sik_rf_radio": SubsystemHealth(
                subsystem_name="sik_rf_radio",
                device_type="433 MHz 100mW SiK Telemetry Radio",
                operating_profile=profile,
                availability="SIMULATED" if is_sim else "UNAVAILABLE",
                health_status="SIMULATED" if is_sim else "DISCONNECTED",
                data_freshness="SIMULATED" if is_sim else "NO_DATA",
                error_reason=None if is_sim else "433 MHz SiK serial link disconnected",
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="VIRTUAL_SERIAL" if is_sim else "UNAVAILABLE",
            ),
        }

        opt_cfg = self.config.hardware.optional_sensors
        for key in UNCONFIRMED_SENSOR_KEYS:
            sensor = getattr(opt_cfg, key)
            label, dev_type = UNCONFIRMED_DEVICE_LABELS[key]
            avail = sensor.availability.upper().strip()
            init_status = "SIMULATED" if is_sim else ("DISCONNECTED" if avail == "CONNECTED" else avail)
            self.subsystems[key] = SubsystemHealth(
                subsystem_name=key,
                device_type=label,
                operating_profile=profile,
                availability="SIMULATED" if is_sim else ("UNCONFIRMED" if avail == "UNCONFIRMED" else "UNAVAILABLE"),
                health_status=init_status,
                data_freshness="SIMULATED" if is_sim else "NO_DATA",
                error_reason=None if is_sim else f"Hardware presence {avail}",
                validation_status="SIMULATED" if is_sim else "UNVERIFIED",
                data_source="SIMULATOR" if is_sim else "UNCONFIRMED",
            )

    def update_resource_metrics(self, res_payload: Dict[str, Any]) -> None:
        sub = self.subsystems["raspberry_pi_5"]
        now = float(res_payload.get("timestamp") or time.time())
        is_rpi = bool(res_payload.get("is_raspberry_pi", False))
        sev = str(res_payload.get("status", "NOMINAL")).upper()

        sub.last_valid_update = now
        sub.data_freshness = "FRESH"
        sub.data_source = str(res_payload.get("data_source", "UNKNOWN"))
        sub.availability = "AVAILABLE"
        sub.validation_status = "VALIDATED" if is_rpi else "HOST_METRICS_ONLY"
        if sev == "CRITICAL":
            sub.health_status = "ERROR"
            sub.error_reason = "; ".join(res_payload.get("warnings", [])) or "Critical host resource usage"
        elif sev == "WARNING":
            sub.health_status = "DEGRADED"
            sub.error_reason = "; ".join(res_payload.get("warnings", [])) or "High host resource usage"
        else:
            sub.health_status = "CONNECTED" if is_rpi else "UNVERIFIED"
            sub.error_reason = None if is_rpi else f"Running on {res_payload.get('platform', 'dev host')}, not Raspberry Pi 5 hardware"
        sub.details = {
            "is_raspberry_pi": is_rpi,
            "data_source": sub.data_source,
            "os_platform": res_payload.get("os_platform"),
            "architecture": res_payload.get("architecture"),
            "uptime_sec": res_payload.get("uptime_sec"),
            "cpu_pct": res_payload.get("cpu_pct"),
            "ram_pct": res_payload.get("ram_pct"),
            "temperature_c": res_payload.get("temperature_c"),
            "storage_pct": res_payload.get("storage_pct"),
            "warnings": res_payload.get("warnings", []),
        }

    def update_hailo_status(self, payload: Dict[str, Any], *, is_simulation_profile: bool) -> Tuple[bool, Optional[str]]:
        if not isinstance(payload, dict):
            return False, "Hailo payload must be a JSON object."
        if not is_simulation_profile and bool(payload.get("is_simulation", False)):
            return False, "Rejected simulated Hailo status in HARDWARE profile."

        now = time.time()
        probe = probe_hailo_status(
            device_path=str(payload.get("device_path") or self.config.hardware.compute.hailo_device),
            model_path=str(payload.get("model_path") or self.config.hardware.compute.hailo_hef_path),
        )
        # Never claim hardware is physically present on a host where the probe is negative unless explicitly mocked in runtime test
        hw_avail = bool(payload.get("hardware_available", probe["accelerator_available"]))
        if not probe["runtime_available"] and "hardware_available" not in payload:
            hw_avail = False
        model_loaded = bool(payload.get("model_loaded", False)) and bool(payload.get("model_artifact_available", probe["model_artifact_available"]))
        err = payload.get("error_status") or payload.get("last_error") or probe.get("error_status")

        fps = payload.get("fps")
        latency = payload.get("latency_ms")
        last_inf = payload.get("last_successful_inference")

        self.hailo_status = {
            "accelerator_available": hw_avail,
            "hardware_detected": bool(payload.get("hardware_detected", probe["hardware_detected"])),
            "runtime_available": bool(payload.get("runtime_available", probe["runtime_available"])),
            "device_path": probe["device_path"],
            "model_artifact_available": bool(payload.get("model_artifact_available", probe["model_artifact_available"])),
            "model_loaded": model_loaded,
            "model_path": payload.get("model_path") or probe["model_path"],
            "active_backend": str(payload.get("backend_name") or payload.get("active_backend") or probe["active_backend"]),
            "fps": round(float(fps), 2) if isinstance(fps, (int, float)) and math.isfinite(float(fps)) else None,
            "latency_ms": round(float(latency), 2) if isinstance(latency, (int, float)) and math.isfinite(float(latency)) else None,
            "last_successful_inference": float(last_inf) if isinstance(last_inf, (int, float)) and math.isfinite(float(last_inf)) else None,
            "error_status": err,
            "verified": bool(hw_avail and model_loaded and last_inf is not None),
        }

        sub = self.subsystems["hailo_ai_hat"]
        sub.operating_profile = "SIMULATION" if is_simulation_profile else "HARDWARE"
        sub.last_valid_update = now
        sub.data_freshness = "SIMULATED" if is_simulation_profile else "FRESH"
        if is_simulation_profile:
            sub.health_status = "SIMULATED"
            sub.availability = "SIMULATED"
            sub.validation_status = "SIMULATED"
        elif hw_avail and model_loaded:
            sub.health_status = "CONNECTED"
            sub.availability = "AVAILABLE"
            sub.validation_status = "VALIDATED"
        elif err and "missing" not in str(err).lower() and not hw_avail:
            sub.health_status = "UNVERIFIED"
            sub.availability = "UNAVAILABLE"
            sub.validation_status = "UNVERIFIED"
        else:
            sub.health_status = "DISCONNECTED" if not hw_avail else "DEGRADED"
            sub.availability = "AVAILABLE" if hw_avail else "UNAVAILABLE"
            sub.validation_status = "UNVERIFIED"
        sub.error_reason = err
        sub.details = dict(self.hailo_status)
        return True, None

    def update_thermal(self, payload: Dict[str, Any], *, is_simulation_profile: bool) -> Tuple[bool, Optional[str]]:
        is_sim_data = bool(payload.get("is_simulation", payload.get("is_simulated", False)))
        if not is_simulation_profile and is_sim_data:
            return False, "Rejected simulated MLX90640 data in HARDWARE profile."

        th_cfg = self.config.hardware.thermal
        ok, summary, err = validate_mlx90640_payload(
            payload,
            expected_width=th_cfg.width,
            expected_height=th_cfg.height,
        )
        sub = self.subsystems["mlx90640_thermal"]
        if not ok:
            sub.health_status = "ERROR"
            sub.error_reason = err
            sub.validation_status = "INVALID"
            self.thermal_status_detail.update({
                "status": "ERROR",
                "error_reason": err,
                "confirmed_human_allowed": False,
            })
            return False, err

        ts_val = summary["timestamp"]
        status = "SIMULATED" if (is_simulation_profile or is_sim_data) else "CONNECTED"
        sub.operating_profile = "SIMULATION" if is_simulation_profile else "HARDWARE"
        sub.availability = "SIMULATED" if status == "SIMULATED" else "AVAILABLE"
        sub.health_status = status
        sub.last_valid_update = ts_val
        sub.data_freshness = "SIMULATED" if status == "SIMULATED" else "FRESH"
        sub.error_reason = None
        sub.validation_status = "SIMULATED" if status == "SIMULATED" else "VALIDATED"
        sub.data_source = "SIMULATOR_MLX90640" if status == "SIMULATED" else "I2C_MLX90640"

        self.thermal_status_detail = {
            "sensor_model": "MLX90640 (32x24)",
            "status": status,
            "min_temp_c": summary["min_temp_c"],
            "max_temp_c": summary["max_temp_c"],
            "ambient_temp_c": summary["ambient_temp_c"],
            "invalid_pixel_count": summary["invalid_pixel_count"],
            "candidate_count": summary["candidate_count"],
            "candidates": summary["candidates"],
            "confirmed_human_allowed": False,
            "freshness": sub.data_freshness,
            "last_update": ts_val,
            "error_reason": None,
        }
        sub.details = dict(self.thermal_status_detail)
        return True, None

    def update_pixhawk_and_pm02(
        self,
        telem_payload: Dict[str, Any],
        *,
        is_simulation_profile: bool,
    ) -> Tuple[bool, Optional[str]]:
        if not isinstance(telem_payload, dict):
            return False, "Telemetry payload must be a JSON object."
        is_sim_data = bool(telem_payload.get("is_simulation", False))
        if not is_simulation_profile and is_sim_data:
            return False, "Rejected simulated telemetry in HARDWARE profile."

        # Numeric validation before accepting timestamps
        for key in ("x", "y", "z", "altitude", "heading", "velocity", "roll", "pitch", "yaw", "battery_v", "battery_pct", "battery_a"):
            if key in telem_payload and telem_payload[key] is not None:
                v = telem_payload[key]
                if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)):
                    return False, f"Non-finite telemetry field '{key}'."

        now = time.time()
        bv = telem_payload.get("battery_v")
        bp = telem_payload.get("battery_pct")
        ba = telem_payload.get("battery_a")
        has_batt = bv is not None or bp is not None
        telem_src = str(telem_payload.get("telemetry_source") or ("INTERNAL_SIMULATION" if is_simulation_profile else "PHYSICAL_HARDWARE")).upper().strip()
        is_sitl = (telem_src == "EXTERNAL_SITL")
        mav_status = str(telem_payload.get("mavlink_status") or ("CONNECTED" if not is_simulation_profile else "SIMULATED")).upper().strip()
        if is_simulation_profile:
            status = "STALE" if (is_sitl and mav_status == "STALE") else ("DISCONNECTED" if (is_sitl and mav_status in ("DISCONNECTED", "ERROR")) else "SIMULATED")
        else:
            status = "CONNECTED"

        fcu = self.subsystems["pixhawk_6c"]
        fcu.operating_profile = "SIMULATION" if is_simulation_profile else "HARDWARE"
        fcu.availability = "SIMULATED" if is_simulation_profile else "AVAILABLE"
        fcu.health_status = status
        fcu.last_valid_update = now if (not is_sitl or status == "SIMULATED") else fcu.last_valid_update
        fcu.data_freshness = "STALE" if status == "STALE" else ("SIMULATED" if is_simulation_profile else "FRESH")
        fcu.error_reason = None if status in ("SIMULATED", "CONNECTED") else f"External SITL link {status}"
        fcu.validation_status = "SIMULATED" if is_simulation_profile else "VALIDATED"
        fcu.data_source = "EXTERNAL_SITL_MAVLINK" if is_sitl else ("SIMULATED_TELEM" if is_simulation_profile else "MAVLINK_PIXHAWK_6C")

        pm = self.subsystems["pm02_power"]
        pm.operating_profile = fcu.operating_profile
        if has_batt:
            is_crit = isinstance(bp, (int, float)) and float(bp) <= self.config.safety.battery_critical_percent
            pm.availability = fcu.availability
            pm.health_status = "DEGRADED" if (is_crit and not is_simulation_profile) else ("SIMULATED" if is_simulation_profile else status)
            pm.last_valid_update = now
            pm.data_freshness = "SIMULATED" if is_simulation_profile else "FRESH"
            pm.error_reason = "Critical 6S battery voltage/percentage" if is_crit else None
            pm.validation_status = fcu.validation_status
            pm.data_source = "EXTERNAL_SITL_BATTERY" if is_sitl else ("SIMULATED_PM02" if is_simulation_profile else "PM02_MAVLINK")
            pm.details = {"battery_v": bv, "battery_pct": bp, "battery_a": ba}
        elif is_sitl:
            pm.availability = "SIMULATED"
            pm.health_status = "UNVERIFIED"
            pm.data_freshness = "NO_DATA"
            pm.data_source = "EXTERNAL_SITL_BATTERY"

        fw_id = str(telem_payload.get("firmware_id") or ("EXTERNAL_SITL_ARDUPILOT" if is_sitl else ("SIMULATED_ARDUPILOT" if is_simulation_profile else "ARDUPILOT_MAVLINK")))
        self.pixhawk_status = {
            "heartbeat_available": bool(telem_payload.get("mavlink_connected", True)) if is_sitl else True,
            "firmware_id": fw_id,
            "telemetry_source": telem_src,
            "battery_telemetry_available": has_batt,
            "pm02_status": pm.health_status,
            "flight_controller_status": fcu.health_status,
            "last_valid_telemetry": now if status in ("SIMULATED", "CONNECTED") else self.pixhawk_status.get("last_valid_telemetry"),
            "battery_v": bv,
            "battery_pct": bp,
            "battery_a": ba,
        }
        fcu.details = dict(self.pixhawk_status)
        return True, None

    def update_rf_status(self, rf_payload: Dict[str, Any], *, is_simulation_profile: bool) -> None:
        if not isinstance(rf_payload, dict):
            return
        now = time.time()
        connected = bool(rf_payload.get("connected", False))
        is_virtual = bool(rf_payload.get("is_virtual", is_simulation_profile))
        link_state = str(rf_payload.get("link_state", "DISCONNECTED"))
        loss = float(rf_payload.get("packet_loss_pct", 0.0) or 0.0)
        sub = self.subsystems["sik_rf_radio"]
        sub.operating_profile = "SIMULATION" if is_simulation_profile else "HARDWARE"
        sub.data_source = str(rf_payload.get("transport_mode", "VIRTUAL_SERIAL" if is_virtual else "PHYSICAL_SERIAL"))

        if not connected:
            sub.availability = "SIMULATED" if is_simulation_profile else "UNAVAILABLE"
            sub.health_status = "DISCONNECTED"
            sub.error_reason = f"SiK RF link state: {link_state}"
        elif is_simulation_profile or is_virtual:
            sub.availability = "SIMULATED"
            sub.health_status = "SIMULATED"
            sub.last_valid_update = now
            sub.data_freshness = "SIMULATED"
            sub.error_reason = None
            sub.validation_status = "SIMULATED"
        else:
            sub.availability = "AVAILABLE"
            sub.health_status = "DEGRADED" if loss >= 5.0 or link_state == "LINK_LOST" else "CONNECTED"
            sub.last_valid_update = now
            sub.data_freshness = "FRESH"
            sub.error_reason = f"Elevated RF loss {loss}%" if loss >= 5.0 else None
            sub.validation_status = "VALIDATED"

        sub.details = {
            "connected": connected,
            "link_state": link_state,
            "rssi_dbm": rf_payload.get("rssi_dbm") if (connected or is_virtual) else None,
            "latency_ms": rf_payload.get("latency_ms"),
            "packet_loss_pct": loss,
            "packets_received": rf_payload.get("packets_received", 0),
            "packets_lost": rf_payload.get("packets_lost", 0),
            "corrupt_packets": rf_payload.get("corrupt_packets", 0),
            "dropped_packets": rf_payload.get("dropped_packets", 0),
            "reconnect_attempts": rf_payload.get("reconnect_attempts", 0),
            "pending_acks": rf_payload.get("pending_acks", 0),
            "queue_depth": rf_payload.get("queue_depth", 0),
            "configured_port": rf_payload.get("configured_port", ""),
            "last_error": rf_payload.get("last_error"),
            "data_stale": bool(rf_payload.get("data_stale", False)),
            "is_virtual": is_virtual,
        }

    def update_optional_sensor(self, key: str, *, active: bool, is_simulation_profile: bool, data_source: str = "ROS2") -> None:
        if key not in self.subsystems:
            return
        sub = self.subsystems[key]
        if is_simulation_profile:
            sub.health_status = "SIMULATED"
            sub.data_freshness = "SIMULATED"
            sub.validation_status = "SIMULATED"
            return
        now = time.time()
        opt_cfg = getattr(self.config.hardware.optional_sensors, key)
        if active and opt_cfg.availability.upper().strip() != "DISABLED":
            sub.availability = "AVAILABLE"
            sub.health_status = "CONNECTED"
            sub.last_valid_update = now
            sub.data_freshness = "FRESH"
            sub.validation_status = "VALIDATED"
            sub.data_source = data_source
            sub.error_reason = None

    def evaluate_freshness(self, now: Optional[float] = None) -> None:
        """Evaluates configurable stale-data thresholds on live HARDWARE subsystems."""
        ts = now if now is not None else time.time()
        if self.config.active_profile_name != "HARDWARE":
            return

        timeouts = {
            "pixhawk_6c": self.config.safety.telemetry_timeout_seconds,
            "pm02_power": self.config.safety.telemetry_timeout_seconds,
            "mlx90640_thermal": self.config.safety.video_timeout_seconds,
            "sik_rf_radio": self.config.safety.telemetry_timeout_seconds,
            "lidar": self.config.safety.map_timeout_seconds,
            "rgb_camera": self.config.safety.video_timeout_seconds,
        }
        for name, max_age in timeouts.items():
            sub = self.subsystems.get(name)
            if sub is None or sub.last_valid_update is None:
                continue
            age = ts - sub.last_valid_update
            if age > max_age:
                sub.data_freshness = "STALE"
                if sub.health_status in ("CONNECTED", "DEGRADED"):
                    sub.health_status = "STALE"
                    sub.error_reason = f"Last valid update {age:.1f}s ago (timeout {max_age:.1f}s)"
                if name == "mlx90640_thermal":
                    self.thermal_status_detail["status"] = "STALE"
                    self.thermal_status_detail["freshness"] = "STALE"
                    self.thermal_status_detail["error_reason"] = sub.error_reason
                elif name == "pixhawk_6c":
                    self.pixhawk_status["heartbeat_available"] = False
                    self.pixhawk_status["flight_controller_status"] = "STALE"
                elif name == "pm02_power":
                    self.pixhawk_status["pm02_status"] = "STALE"

    def snapshot(self, now: Optional[float] = None) -> Dict[str, Any]:
        ts = now if now is not None else time.time()
        self.evaluate_freshness(now=ts)
        return {k: v.to_dict(now=ts) for k, v in self.subsystems.items()}
