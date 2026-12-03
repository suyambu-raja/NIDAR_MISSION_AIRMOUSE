"""
Configuration validation and SIMULATION vs HARDWARE profile isolation tests
for the updated NIDAR AirMouse hardware baseline.
"""
import asyncio
import json
import sys
from pathlib import Path
import pytest

GCS_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = GCS_DIR.parent
if str(GCS_DIR) not in sys.path:
    sys.path.insert(0, str(GCS_DIR))

from config.config_manager import (
    ConfigManager,
    GCSConfig,
    UNCONFIRMED_SENSOR_KEYS,
)
from backend.server import GCSServer
from backend.radio_manager import SerialRadioLink, SimulatedRadioLink


def test_default_hardware_baseline_and_validation():
    """Verify default config matches the updated hardware baseline and passes validation."""
    cfg_mgr = ConfigManager()
    res = cfg_mgr.validate_config()
    assert res.valid is True, f"Validation failed: {res.errors}"

    hw = cfg_mgr.config.hardware
    assert hw.compute.platform == "Raspberry Pi 5"
    assert hw.compute.ram_gb == 8
    assert hw.compute.npu_chip == "Hailo-8L"
    assert hw.compute.npu_tops == 13.0

    assert hw.thermal.model == "MLX90640"
    assert (hw.thermal.width, hw.thermal.height) == (32, 24)

    assert hw.flight_controller.model == "Holybro Pixhawk 6C"
    assert hw.power.power_module == "PM02"
    assert hw.power.esc_model == "T-Motor F55A Pro III 4-in-1"
    assert hw.power.battery_cells == 6
    assert hw.power.battery_capacity_mah == 10000
    assert hw.power.voltage_nominal_v == 22.2

    assert hw.radio.model == "SiK Telemetry Radio"
    assert hw.radio.frequency_mhz == 433
    assert hw.radio.tx_power_mw == 100


def test_unconfirmed_optional_sensors_marked_correctly():
    """Verify unconfirmed sensors are explicitly marked UNCONFIRMED and not required."""
    cfg_mgr = ConfigManager()
    opt = cfg_mgr.config.hardware.optional_sensors

    for key in UNCONFIRMED_SENSOR_KEYS:
        sensor = getattr(opt, key)
        assert sensor.availability == "UNCONFIRMED"
        assert sensor.enabled is False
        assert sensor.required is False

    # Marking an UNCONFIRMED sensor as required must fail validation
    opt.lidar.required = True
    res = cfg_mgr.validate_config()
    assert res.valid is False
    assert any("lidar" in err and "required" in err for err in res.errors)


def test_profile_separation_and_simulation_leakage_rejected():
    """Verify SIMULATION vs HARDWARE profile separation and validation guards."""
    cfg_mgr = ConfigManager()
    assert cfg_mgr.config.active_profile_name == "SIMULATION"
    assert cfg_mgr.config.profiles.simulation.allow_simulation_data is True
    assert cfg_mgr.config.profiles.hardware.allow_simulation_data is False

    # Any attempt to enable simulation data inside HARDWARE profile must fail validation
    cfg_mgr.config.profiles.hardware.allow_simulation_data = True
    res = cfg_mgr.validate_config()
    assert res.valid is False
    assert any("allow_simulation_data" in e for e in res.errors)

    cfg_mgr = ConfigManager()
    cfg_mgr.config.profiles.hardware.enable_sim_video = True
    res = cfg_mgr.validate_config()
    assert res.valid is False

    cfg_mgr = ConfigManager()
    cfg_mgr.config.profiles.hardware.slam_mode = "SIMULATION"
    res = cfg_mgr.validate_config()
    assert res.valid is False


def test_invalid_hardware_baseline_values_caught():
    """Verify hardware baseline constraints are enforced by validate_config."""
    cfg_mgr = ConfigManager()
    cfg_mgr.config.hardware.thermal.width = 160
    cfg_mgr.config.hardware.power.battery_cells = 4
    cfg_mgr.config.hardware.radio.frequency_mhz = 915
    cfg_mgr.config.hardware.compute.ram_gb = 4

    res = cfg_mgr.validate_config()
    assert res.valid is False
    assert len(res.errors) >= 4


@pytest.mark.asyncio
async def test_hardware_profile_blocks_simulation_and_reports_disconnected(tmp_path):
    """Verify GCSServer in HARDWARE mode disables simulators and reports DISCONNECTED/UNVERIFIED."""
    cfg_path = tmp_path / "hw_config.json"
    base_cfg = ConfigManager().config
    base_cfg.general.mode = "HARDWARE"
    base_cfg.hardware.radio.serial_port = "COM254_NONEXISTENT"
    mgr = ConfigManager(str(cfg_path))
    mgr.save_config(base_cfg)
    mgr = ConfigManager(str(cfg_path))

    server = GCSServer(host="127.0.0.1", port=8096, config_mgr=mgr)
    assert server.is_hardware_mode is True
    assert server.allow_simulation_data is False
    assert server.sim_telemetry is None
    assert server.sim_map is None
    assert server.sim_video is None
    assert isinstance(server.radio, SerialRadioLink)
    assert server.slam_mode == "REALTIME"

    await server.start_server()
    try:
        # Without physical hardware, radio and FCU must report DISCONNECTED
        assert server.is_connected is False
        rf_status = server.radio.get_status_payload()
        assert rf_status.connected is False
        assert rf_status.signal_quality == "NO SIGNAL"
        assert "433MHZ" in rf_status.radio_type

        health = server._build_system_health_payload()
        assert health.profile == "HARDWARE"
        assert health.simulator_status == "DISABLED"
        assert health.flight_controller_status == "DISCONNECTED"
        assert health.thermal_camera_status == "DISCONNECTED"
        assert health.thermal_array_status == "DISCONNECTED"
        assert health.radio_status == "DISCONNECTED"
        assert health.ekf_status == "DISCONNECTED"
        assert health.mapping_status == "DISCONNECTED"
        assert health.lidar_status == "UNVERIFIED"
        assert health.rgb_camera_status == "UNVERIFIED"
        assert health.stereo_camera_status == "UNVERIFIED"
        assert health.optical_flow_status == "UNVERIFIED"
        assert health.rangefinder_status == "UNVERIFIED"
        assert health.ai_accelerator_status == "UNVERIFIED"

        # Attempting to inject simulation data or switch to SIMULATION SLAM must be blocked
        await server._handle_client_command({"action": "simulate_survivor", "params": {"x": 3.0, "y": 4.0}})
        assert server.survivor_engine.survivor_count == 0

        await server._handle_client_command({"action": "set_slam_mode", "params": {"mode": "SIMULATION"}})
        assert server.slam_mode == "REALTIME"
    finally:
        await server.stop_server()


def test_simulation_profile_preserves_simulated_radio():
    """Verify SIMULATION profile uses SimulatedRadioLink with 433 MHz SiK parameters."""
    cfg_mgr = ConfigManager(profile_override="SIMULATION")
    server = GCSServer(host="127.0.0.1", port=8097, config_mgr=cfg_mgr)
    assert server.is_hardware_mode is False
    assert server.allow_simulation_data is True
    assert isinstance(server.radio, SimulatedRadioLink)
    assert "433MHZ" in server.radio.radio_type

