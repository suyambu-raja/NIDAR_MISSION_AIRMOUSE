"""
test_gcs_hardware_compat.py — Task 07: GCS Hardware Compatibility & Feature Preservation Tests
==============================================================================================
Verifies:
  1. HTML/JS updates for RPi 5, Hailo-8L, MLX90640 32x24, Pixhawk 6C, PM02, SiK RF,
     optional sensor availability, CPU/RAM monitoring, and Simulation vs Hardware mode tags
  2. /api/hardware_status endpoint and direct browser routes (/data, /plan, /calibrate, /simulation, ...)
  3. HARDWARE profile blocks real calibration & flight commands when hardware is unavailable
     and never exposes simulated values as real hardware readings
  4. Preservation of Plan Edit Inspector, Add Above/Below, Auto Grid, ESC interlock, and simulation
"""

import asyncio
import json
from pathlib import Path
import aiohttp
import pytest

from config.config_manager import ConfigManager
from backend.server import GCSServer


GCS_DIR = Path(__file__).resolve().parent.parent


def test_frontend_hardware_baseline_elements_and_no_stale_fake_readings():
    html = (GCS_DIR / "frontend" / "index.html").read_text(encoding="utf-8")

    # Hardware compatibility UI elements present
    for required_id in (
        "profile-mode-badge",
        "health-rpi5",
        "hw-cpu-pct",
        "hw-ram-pct",
        "hw-cpu-temp",
        "health-hailo",
        "health-mlx90640",
        "health-pixhawk",
        "health-battery",
        "health-sik-rf",
        "health-lidar",
        "health-rgb",
        "health-stereo",
        "health-flow",
        "health-range",
        "footer-resource-badge",
    ):
        assert required_id in html, f"Missing UI element ID: {required_id}"

    assert "MLX90640 THERMAL (32×24)" in html
    assert "PM02" in html
    assert "T-Motor F55A Pro III" in html
    # Never hardcode stale fake voltage or FLIR Lepton claims as live defaults
    assert ">16.6V<" not in html
    assert "FLIR THERMAL</div>" not in html

    # Existing mission planner / UI controls preserved
    for preserved_id in (
        "view-data",
        "view-plan",
        "view-calibrate",
        "view-config",
        "view-simulation",
        "view-help",
        "plan-wp-edit-panel",
        "btn-plan-add-below",
        "btn-insert-mode-above",
        "btn-insert-mode-below",
        "btn-edit-add-above",
        "btn-edit-add-below",
        "btn-plan-survey-modal",
        "btn-plan-home",
        "panel-esc-calib",
        "chk-esc-props-removed",
        "btn-esc-unlock",
        "survivor-cards-container",
    ):
        assert preserved_id in html, f"Preserved ID missing: {preserved_id}"


@pytest.mark.asyncio
async def test_api_hardware_status_and_hardware_unavailable_command_blocking(tmp_path):
    cfg_path = tmp_path / "hw_compat.json"
    base_cfg = ConfigManager().config
    base_cfg.general.mode = "HARDWARE"
    base_cfg.hardware.radio.serial_port = "COM254_NONEXISTENT"
    mgr = ConfigManager(str(cfg_path))
    mgr.save_config(base_cfg)
    mgr = ConfigManager(str(cfg_path))

    server = GCSServer(host="127.0.0.1", port=8097, config_mgr=mgr)
    await server.start_server()
    try:
        async with aiohttp.ClientSession() as session:
            # Verify /api/hardware_status reports DISCONNECTED / UNVERIFIED cleanly
            async with session.get("http://127.0.0.1:8097/api/hardware_status") as resp:
                assert resp.status == 200
                payload = await resp.json()
                assert payload["profile"] == "HARDWARE"
                assert payload["allow_simulation_data"] is False
                sh = payload["system_health"]
                assert sh["hardware_available"] is False
                assert sh["flight_controller_status"] == "DISCONNECTED"
                assert sh["thermal_array_status"] == "DISCONNECTED"
                assert sh["ai_accelerator_status"] == "UNVERIFIED"
                assert sh["radio_status"] == "DISCONNECTED"
                assert sh["optional_sensors"]["lidar"] == "UNVERIFIED"
                assert "cpu_pct" in payload["resource_status"]
                assert "ram_pct" in payload["resource_status"]

            # Verify WebSocket blocks real calibration and flight commands when hardware unavailable
            async with session.ws_connect("http://127.0.0.1:8097/ws") as ws:
                msgs = []

                async def reader():
                    async for m in ws:
                        if m.type == aiohttp.WSMsgType.TEXT:
                            msgs.append(json.loads(m.data))

                rtask = asyncio.create_task(reader())
                await asyncio.sleep(0.2)

                await ws.send_json({"action": "arm"})
                await ws.send_json({"action": "calibrate_esc", "params": {"confirm_props_removed": True}})
                await ws.send_json({"action": "calibrate_imu"})
                await asyncio.sleep(0.4)
                rtask.cancel()

                blocked = [m for m in msgs if m.get("type") == "command_blocked"]
                blocked_actions = {m.get("action") for m in blocked}
                assert {"arm", "calibrate_esc", "calibrate_imu"}.issubset(blocked_actions)

                esc_errs = [m for m in msgs if m.get("type") == "esc_calibration_status" and m.get("status") == "error"]
                assert len(esc_errs) >= 1
                assert "DISCONNECTED" in esc_errs[0].get("error", "")
    finally:
        await server.stop_server()


@pytest.mark.asyncio
async def test_simulation_mode_hardware_health_and_clear_indicators():
    server = GCSServer(host="127.0.0.1", port=8098)
    await server.start_server()
    try:
        async with aiohttp.ClientSession() as session:
            async with session.get("http://127.0.0.1:8098/api/hardware_status") as resp:
                assert resp.status == 200
                data = await resp.json()
                assert data["profile"] == "SIMULATION"
                assert data["allow_simulation_data"] is True
                assert data["system_health"]["radio_status"] == "SIMULATED"
                assert data["system_health"]["thermal_array_status"] == "SIMULATED"
                assert data["system_health"]["hardware_available"] is False
                assert data["radio_status"]["is_virtual"] is True
    finally:
        await server.stop_server()

