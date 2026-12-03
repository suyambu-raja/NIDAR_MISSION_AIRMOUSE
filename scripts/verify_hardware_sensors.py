#!/usr/bin/env python3
"""
verify_hardware_sensors.py — NIDAR AirMouse Read-Only Hardware & Dependency Verifier
====================================================================================
Checks Raspberry Pi 5 hardware interfaces, device nodes, and Python/ROS 2 dependencies
without arming motors, calibrating ESCs, or transmitting over RF.
"""
import importlib.util
import json
import os
import platform
import sys
from pathlib import Path
from typing import Dict, Any


DEVICE_NODES = {
    "hailo8l_npu": "/dev/hailo0",
    "mlx90640_i2c_bus": "/dev/i2c-1",
    "pixhawk_6c_usb": "/dev/ttyACM0",
    "sik_433mhz_radio": "/dev/ttyUSB0",
}

PYTHON_DEPS = [
    "numpy",
    "cv2",
    "yaml",
    "aiohttp",
    "serial",
    "pymavlink",
    "smbus2",
    "hailo_platform",
    "rclpy",
]


def check_environment() -> Dict[str, Any]:
    devices = {
        name: ("PRESENT" if Path(path).exists() else "DISCONNECTED")
        for name, path in DEVICE_NODES.items()
    }
    deps = {
        mod: ("INSTALLED" if importlib.util.find_spec(mod) is not None else "MISSING")
        for mod in PYTHON_DEPS
    }
    return {
        "platform": platform.platform(),
        "machine": platform.machine(),
        "python": sys.version.split()[0],
        "profile_env": os.environ.get("NIDAR_PROFILE", "UNSET"),
        "devices": devices,
        "python_dependencies": deps,
        "flight_ready": False,
        "note": "Read-only check only. Physical bench validation required before flight.",
    }


if __name__ == "__main__":
    report = check_environment()
    print(json.dumps(report, indent=2))
