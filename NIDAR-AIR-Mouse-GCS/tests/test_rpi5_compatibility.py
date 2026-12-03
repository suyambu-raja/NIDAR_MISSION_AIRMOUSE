"""
Raspberry Pi 5 (8GB ARM64) compatibility, resource monitoring, deployment config,
and optional-NVIDIA dependency tests.
"""
import asyncio
import json
import sys
from pathlib import Path
import numpy as np
import pytest

GCS_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = GCS_DIR.parent
if str(GCS_DIR) not in sys.path:
    sys.path.insert(0, str(GCS_DIR))

from config.config_manager import ConfigManager, ResourceMonitorConfig
from backend.resource_monitor import ResourceMonitor
from backend.server import GCSServer


def test_rpi5_deployment_excludes_mandatory_nvidia():
    """Verify production RPi5 requirements & Docker configs exclude mandatory NVIDIA/Jetson deps."""
    backend_lines = [
        ln.strip().lower()
        for ln in (REPO_ROOT / "src" / "backend" / "requirements.txt").read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.strip().startswith("#")
    ]
    assert not any("nvidia-ml-py" in ln or "tensorrt" in ln or ln.startswith("torch") or "ultralytics" in ln for ln in backend_lines)

    nvidia_reqs = (REPO_ROOT / "src" / "backend" / "requirements-nvidia.txt").read_text(encoding="utf-8").lower()
    assert "nvidia-ml-py" in nvidia_reqs
    assert "ultralytics" in nvidia_reqs

    dockerfile = (REPO_ROOT / "Dockerfile").read_text(encoding="utf-8")
    assert "FROM ros:humble-ros-base-jammy" in dockerfile
    assert "dustynv/ros" not in dockerfile
    assert "ARG INSTALL_NVIDIA_EXTRAS=false" in dockerfile

    compose = (REPO_ROOT / "docker-compose.yml").read_text(encoding="utf-8")
    assert "runtime: nvidia" not in compose
    assert "NIDAR-AIR-Mouse-GCS" in compose


def test_offline_startup_and_shutdown_scripts_exist():
    """Verify offline ROS 2 startup and shutdown scripts exist without online package installs."""
    start_sh = (REPO_ROOT / "scripts" / "start_nidar_ros2.sh").read_text(encoding="utf-8")
    stop_sh = (REPO_ROOT / "scripts" / "stop_nidar_ros2.sh").read_text(encoding="utf-8")

    assert "ros2 launch nidar_bringup nidar_bringup_launch.py" in start_sh
    assert "apt-get" not in start_sh
    assert "pip install" not in start_sh
    assert "SIGINT" in stop_sh or "kill -INT" in stop_sh


def test_resource_monitor_sampling_and_thresholds(tmp_path):
    """Verify CPU, RAM, sysfs temperature, and storage monitoring with threshold alerts."""
    tz_file = tmp_path / "thermal_zone0_temp"
    tz_file.write_text("78500\n", encoding="utf-8")  # 78.5 C (RPi 5 millidegrees format)

    cfg = ResourceMonitorConfig(
        enabled=True,
        poll_interval_sec=0.01,
        cpu_warning_pct=80.0,
        cpu_critical_pct=95.0,
        ram_warning_pct=80.0,
        ram_critical_pct=92.0,
        temp_warning_c=75.0,
        temp_critical_c=82.0,
        storage_warning_pct=85.0,
        storage_critical_pct=95.0,
        storage_path=str(tmp_path),
        thermal_zone_path=str(tz_file),
    )
    mon = ResourceMonitor(cfg)
    snap = mon.sample(force=True)

    assert snap["type"] == "resource_status"
    assert snap["temperature_c"] == 78.5
    assert snap["storage_total_gb"] > 0.0
    assert 0.0 <= snap["storage_pct"] <= 100.0
    assert snap["status"] in ("WARNING", "CRITICAL")
    assert any(a["metric"] == "temperature_c" and a["level"] == "WARNING" for a in snap["alerts"])

    # Critical temperature trigger
    tz_file.write_text("83200\n", encoding="utf-8")
    snap_crit = mon.sample(force=True)
    assert snap_crit["temperature_c"] == 83.2
    assert snap_crit["status"] == "CRITICAL"
    assert any(a["metric"] == "temperature_c" and a["level"] == "CRITICAL" for a in snap_crit["alerts"])


def test_resource_monitor_config_validation():
    """Verify ConfigManager validates resource monitor thresholds."""
    mgr = ConfigManager()
    assert mgr.validate_config().valid is True

    mgr.config.resource_monitor.temp_warning_c = 90.0
    mgr.config.resource_monitor.temp_critical_c = 80.0
    res = mgr.validate_config()
    assert res.valid is False
    assert any("temperature" in e.lower() for e in res.errors)


@pytest.mark.asyncio
async def test_gcs_server_broadcasts_resource_status():
    """Verify GCSServer starts in SIMULATION profile and broadcasts resource_status."""
    import aiohttp

    server = GCSServer(host="127.0.0.1", port=8098)
    await server.start_server()
    try:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect("http://127.0.0.1:8098/ws") as ws:
                seen_types = set()
                for _ in range(30):
                    msg = await ws.receive_json(timeout=2.5)
                    seen_types.add(msg.get("type"))
                    if "resource_status" in seen_types:
                        break
                assert "resource_status" in seen_types
    finally:
        await server.stop_server()
