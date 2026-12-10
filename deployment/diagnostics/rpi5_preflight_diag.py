#!/usr/bin/env python3
"""
rpi5_preflight_diag.py — Read-Only Raspberry Pi 5 Target Diagnostics
===================================================================
Checks ARM64 OS, Hailo-8L (/dev/hailo0 & hailortcli), MLX90640 I2C (/dev/i2c-1
& smbus2 / adafruit_mlx90640), Pixhawk 6C / SiK serial ports, thermal zone,
and HEF model presence without sending motor/calibration/RF commands.
"""
import importlib.util
import json
import os
from pathlib import Path
import platform
import shutil
import sys
from typing import Any, Dict

REPO_ROOT = Path(__file__).resolve().parents[2]
GCS_ROOT = REPO_ROOT / "NIDAR-AIR-Mouse-GCS"
for _p in (str(REPO_ROOT), str(GCS_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def run_diagnostics() -> Dict[str, Any]:
    arch = platform.machine()
    sys_name = platform.system()
    is_linux = sys_name.lower() == "linux"
    is_arm64 = arch.lower() in ("aarch64", "arm64")

    dev_paths = {
        "hailo_npu": "/dev/hailo0",
        "mlx90640_i2c": "/dev/i2c-1",
        "pixhawk_6c": "/dev/ttyACM0",
        "sik_radio": "/dev/ttyUSB0",
        "cpu_thermal_zone": "/sys/class/thermal/thermal_zone0/temp",
    }
    devices = {k: ("PRESENT" if Path(v).exists() else "DISCONNECTED") for k, v in dev_paths.items()}

    mods = [
        "aiohttp",
        "numpy",
        "cv2",
        "yaml",
        "serial",
        "pymavlink",
        "psutil",
        "smbus2",
        "adafruit_mlx90640",
        "board",
        "hailo_platform",
        "rclpy",
    ]
    def _mod_installed(mod_name: str) -> bool:
        mod_obj = sys.modules.get(mod_name, ...)
        if mod_obj is None:
            return False
        if mod_obj is not ...:
            return True
        try:
            return importlib.util.find_spec(mod_name) is not None
        except (ValueError, ModuleNotFoundError):
            return False

    dependencies = {m: ("INSTALLED" if _mod_installed(m) else "MISSING") for m in mods}

    cli_tools = {
        "hailortcli": shutil.which("hailortcli") is not None,
        "i2cdetect": shutil.which("i2cdetect") is not None,
        "ros2": shutil.which("ros2") is not None,
    }

    hef_candidates = list((REPO_ROOT / "models").rglob("*.hef")) if (REPO_ROOT / "models").exists() else []
    model_audit: Dict[str, Any] = {"hef_ready_for_hailo8l": False, "missing_required_artifacts": []}
    try:
        from deployment.models.verify_model_artifacts import scan_repository_models
        model_audit = scan_repository_models(REPO_ROOT)
    except Exception:
        pass
    return {
        "os": platform.platform(),
        "system": sys_name,
        "machine": arch,
        "is_arm64_linux": bool(is_linux and is_arm64),
        "python": sys.version.split()[0],
        "profile_env": os.environ.get("NIDAR_PROFILE", "SIMULATION"),
        "devices": devices,
        "dependencies": dependencies,
        "cli_tools": cli_tools,
        "hef_models_found": [str(p.relative_to(REPO_ROOT)) for p in hef_candidates],
        "hef_ready_for_hailo8l": bool(model_audit.get("hef_ready_for_hailo8l", False)),
        "missing_required_artifacts": model_audit.get("missing_required_artifacts", []),
        "physical_flight_ready": False,
        "note": "Read-only diagnostics only; physical validation pending target hardware bench tests.",
    }


if __name__ == "__main__":
    print(json.dumps(run_diagnostics(), indent=2))
