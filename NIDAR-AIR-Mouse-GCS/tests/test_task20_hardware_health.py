import math
import platform
import sqlite3
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GCS_ROOT))

from backend.hardware_health import (
    HardwareHealthRegistry,
    VALID_HEALTH_STATES,
    probe_hailo_status,
    validate_mlx90640_payload,
)
from backend.resource_monitor import ResourceMonitor
from backend.server import GCSServer
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger


def _make_server(tmp_path: Path, *, profile: str = "HARDWARE", auth_token: str = "") -> GCSServer:
    cfg_path = tmp_path / "config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = auth_token
    cfg.safety.telemetry_timeout_seconds = 1.0
    cfg.safety.map_timeout_seconds = 1.0
    cfg.safety.video_timeout_seconds = 1.0
    cfg.storage.db_path = str(tmp_path / "hw_health.db")
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


def test_task19_interrupted_summary_consistency_regression(tmp_path):
    db_file = tmp_path / "interrupted_sync.db"
    logger = MissionLogger(db_path=str(db_file), recover_interrupted=False)
    try:
        mid = logger.start_mission(
            mission_id="MSN-SIM-INT-01",
            mission_name="Crash Consistency Test",
            operating_profile="SIMULATION",
            status="ACTIVE",
        )
        logger.record_telemetry_dict(
            mid,
            {"timestamp": time.time(), "x": 1.0, "y": 2.0, "altitude": 1.5, "battery_pct": 95.0},
            operating_profile="SIMULATION",
            is_simulation=True,
            force=True,
        )
        # Simulate pre-recovery summary written while still ACTIVE
        logger.finalize_mission_summary(mid, final_status="ACTIVE")
        # Leave mission status non-terminal before simulated crash
        with sqlite3.connect(db_file) as c:
            c.execute("UPDATE missions SET status = 'EXPLORING' WHERE mission_id = ?", (mid,))
            c.commit()
    finally:
        logger.close()

    reopened = MissionLogger(db_path=str(db_file), recover_interrupted=True)
    try:
        m = reopened.get_mission(mid)
        s = reopened.get_mission_summary(mid)
        bundle = LogExporter.build_mission_json_bundle(reopened, mid)
        assert m is not None and m["status"] == "INCOMPLETE_INTERRUPTED"
        assert s is not None and s["final_status"] == "INCOMPLETE_INTERRUPTED"
        assert m["summary"]["final_status"] == "INCOMPLETE_INTERRUPTED"
        assert bundle is not None
        assert bundle["mission"]["status"] == "INCOMPLETE_INTERRUPTED"
        assert bundle["summary"]["final_status"] == "INCOMPLETE_INTERRUPTED"
    finally:
        reopened.close()


def test_hardware_health_registry_and_unconfirmed_sensors(tmp_path):
    cfg = ConfigManager(str(tmp_path / "cfg.json")).config
    cfg.general.mode = "HARDWARE"
    reg = HardwareHealthRegistry(cfg)
    snap = reg.snapshot()

    expected_keys = {
        "raspberry_pi_5",
        "hailo_ai_hat",
        "mlx90640_thermal",
        "pixhawk_6c",
        "pm02_power",
        "sik_rf_radio",
        "lidar",
        "rgb_camera",
        "stereo_camera",
        "optical_flow",
        "downward_rangefinder",
    }
    assert expected_keys.issubset(set(snap.keys()))

    required_fields = {
        "subsystem_name",
        "device_type",
        "operating_profile",
        "availability",
        "health_status",
        "last_valid_update",
        "data_freshness",
        "error_reason",
        "validation_status",
        "data_source",
    }
    for name, item in snap.items():
        assert required_fields.issubset(set(item.keys())), f"Missing fields in {name}"
        assert item["health_status"] in VALID_HEALTH_STATES
        assert item["health_status"] != "CONNECTED"

    for opt_key in ("lidar", "rgb_camera", "stereo_camera", "optical_flow", "downward_rangefinder"):
        assert snap[opt_key]["health_status"] in ("UNVERIFIED", "UNCONFIRMED")
        assert snap[opt_key]["last_valid_update"] is None


def test_hailo_unavailable_and_missing_model_artifact(tmp_path):
    missing_hef = str(tmp_path / "does_not_exist.hef")
    probe = probe_hailo_status(device_path=str(tmp_path / "no_hailo0"), model_path=missing_hef)
    assert probe["accelerator_available"] is False
    assert probe["hardware_detected"] is False
    assert probe["model_artifact_available"] is False
    assert probe["model_loaded"] is False
    assert probe["verified"] is False
    assert probe["active_backend"] == "UNAVAILABLE"
    assert probe["error_status"] is not None

    # Even if runtime says installed on mocked check, missing .hef still keeps model_artifact_available=False
    server = _make_server(tmp_path, profile="HARDWARE")
    try:
        assert server.ingest_hailo_status({"is_simulation": True, "hardware_available": True}) is False
        assert server.ingest_hailo_status({
            "is_simulation": False,
            "model_path": missing_hef,
            "model_loaded": False,
        }) is True
        hs = server.health_registry.hailo_status
        assert hs["model_artifact_available"] is False
        assert hs["verified"] is False
        assert server.health_registry.subsystems["hailo_ai_hat"].health_status != "CONNECTED"
    finally:
        server.mission_db.close()


def test_mlx90640_matrix_validation_and_uncertainty(tmp_path):
    # Valid 24x32 Celsius matrix with hot region
    mat = [[23.5 for _ in range(32)] for _ in range(24)]
    mat[10][15] = 36.8
    mat[10][16] = 37.1
    ok, summary, err = validate_mlx90640_payload({
        "timestamp": 1700000100.0,
        "temperature_c": mat,
        "candidates": [{"candidate_id": 1, "peak_temp_c": 37.1, "confidence": 0.88, "confirmed_human": True}],
    })
    assert ok is True
    assert err is None
    assert summary["min_temp_c"] == pytest.approx(23.5)
    assert summary["max_temp_c"] == pytest.approx(37.1)
    assert summary["ambient_temp_c"] == pytest.approx(23.5)
    assert summary["confirmed_human_allowed"] is False
    assert summary["candidates"][0]["confirmed_human"] is False
    assert summary["candidates"][0]["requires_rgb_fusion"] is True

    # Invalid dimensions (16x16 instead of 24x32)
    bad_shape = [[25.0 for _ in range(16)] for _ in range(16)]
    ok_bad, _, err_bad = validate_mlx90640_payload({"temperature_c": bad_shape})
    assert ok_bad is False
    assert "32x24" in (err_bad or "")

    # Non-finite values exceeding invalid pixel threshold
    bad_nan = [[math.nan for _ in range(32)] for _ in range(24)]
    ok_nan, _, _ = validate_mlx90640_payload({"temperature_c": bad_nan})
    assert ok_nan is False

    # Thermal-only CONFIRMED survivor must be rejected in HARDWARE server ingestion
    server = _make_server(tmp_path, profile="HARDWARE")
    try:
        assert server.ingest_hardware_thermal({"is_simulation": False, "temperature_c": mat}) is True
        assert server._last_hw_thermal_time > 0.0
        assert server.ingest_hardware_thermal({"is_simulation": True, "temperature_c": mat}) is False
        assert server.ingest_hardware_thermal({"is_simulation": False, "temperature_c": bad_shape}) is False
        assert server.ingest_hardware_survivor({
            "id": "S01", "local_x": 3.0, "local_y": 4.0, "confidence": 0.9, "source": "THERMAL", "status": "CONFIRMED"
        }) is False
        assert server.ingest_hardware_survivor({
            "id": "S01", "local_x": 3.0, "local_y": 4.0, "confidence": 0.9, "source": "FUSED_AI", "status": "CONFIRMED"
        }) is True
        assert server._last_hw_survivor_time > 0.0
    finally:
        server.mission_db.close()


def test_hardware_timestamps_stale_detection_profile_switch_and_persistence(tmp_path):
    server = _make_server(tmp_path, profile="HARDWARE")
    try:
        # Invalid or simulated telemetry must NOT update _last_hw_*_time
        assert server.ingest_hardware_telemetry({"is_simulation": True, "battery_v": 22.2}) is False
        assert server.ingest_hardware_telemetry({"is_simulation": False, "battery_v": math.nan}) is False
        assert server._last_hw_telemetry_time == 0.0
        assert server.ingest_hardware_map({"width": -1, "height": 10, "resolution": 0.05}) is False
        assert server._last_hw_map_time == 0.0

        # Valid telemetry & map update timestamps + registry + SQLite persistence
        mid = server.mission_db.start_mission(
            mission_name="HW Bench Health Check",
            operating_profile="HARDWARE",
            status="ACTIVE",
            slam_mode="REALTIME",
        )
        server.current_mission_id = mid

        assert server.ingest_hardware_telemetry({
            "is_simulation": False,
            "armed": False,
            "flight_mode": "GUIDED",
            "firmware_id": "ArduCopter 4.5",
            "battery_v": 23.4,
            "battery_pct": 82.0,
            "battery_a": 1.2,
        }) is True
        assert server._last_hw_telemetry_time > 0.0
        assert server.ingest_hardware_map({"width": 200, "height": 200, "resolution": 0.05}) is True
        assert server._last_hw_map_time > 0.0

        h_fresh = server._build_system_health_payload().to_dict()
        assert h_fresh["hardware_available"] is True
        assert h_fresh["flight_controller_status"] == "CONNECTED"
        assert h_fresh["pixhawk_status"]["firmware_id"] == "ArduCopter 4.5"
        assert h_fresh["subsystems"]["pm02_power"]["health_status"] == "CONNECTED"

        # Persist health & comm stats to existing SQLite tables under HW mission ID
        assert server.mission_db.record_system_health(mid, h_fresh, force=True) is True
        assert server.mission_db.record_comm_stats(mid, {"connected": True, "link_state": "CONNECTED", "rssi_dbm": -62.0, "packet_loss_pct": 0.2, "latency_ms": 18.0, "transport_mode": "PHYSICAL_SERIAL", "is_virtual": False}, force=True) is True
        assert len(server.mission_db.get_mission_health_records(mid)) == 1
        assert len(server.mission_db.get_mission_comm_stats(mid)) == 1

        # Simulate stale telemetry timeout expiration -> STALE status
        server.health_registry.evaluate_freshness(now=time.time() + 5.0)
        assert server.health_registry.subsystems["pixhawk_6c"].health_status == "STALE"
        assert server.health_registry.subsystems["pixhawk_6c"].data_freshness == "STALE"
    finally:
        server.mission_db.close()


@pytest.mark.asyncio
async def test_profile_switching_api_and_resource_source_separation(tmp_path):
    # Resource monitor clearly distinguishes Windows/dev host from RPi 5
    mon = ResourceMonitor()
    sample = mon.sample(force=True)
    assert "data_source" in sample
    assert "os_name" in sample
    assert "architecture" in sample
    if platform.system() != "Linux":
        assert sample["is_raspberry_pi"] is False
        assert sample["data_source"].startswith("DEV_HOST_")

    with patch.object(ResourceMonitor, "_detect_raspberry_pi", return_value={
        "is_raspberry_pi": True,
        "board_model": "Raspberry Pi 5 Model B Rev 1.0",
        "data_source": "RASPBERRY_PI_ONBOARD",
    }):
        rpi_sample = mon.sample(force=True)
        assert rpi_sample["is_raspberry_pi"] is True
        assert rpi_sample["data_source"] == "RASPBERRY_PI_ONBOARD"

    server = _make_server(tmp_path, profile="SIMULATION", auth_token="tok-20")
    await server.start_server()
    try:
        # Switch SIMULATION -> HARDWARE and confirm simulated health state wiped
        assert await server.switch_profile("HARDWARE") is True
        assert server._last_hw_telemetry_time == 0.0
        assert server._last_hw_thermal_time == 0.0
        assert server.health_registry.subsystems["pixhawk_6c"].health_status == "DISCONNECTED"
        assert server.health_registry.thermal_status_detail["status"] == "DISCONNECTED"

        base = f"http://127.0.0.1:{server.port}"
        async with aiohttp.ClientSession() as session:
            async with session.get(f"{base}/api/hardware_health") as r:
                assert r.status == 401
            async with session.get(f"{base}/api/hardware_health", headers={"Authorization": "Bearer tok-20"}) as r:
                assert r.status == 200
                body = await r.json()
                assert body["profile"] == "HARDWARE"
                assert "subsystems" in body
                assert "hailo_status" in body
                assert "thermal_status_detail" in body
                assert "pixhawk_status" in body
                assert body["subsystems"]["pixhawk_6c"]["health_status"] == "DISCONNECTED"
                assert body["hailo_status"]["verified"] is False
    finally:
        await server.stop_server()


def test_frontend_health_rendering_and_xss_safety():
    html_text = (GCS_ROOT / "frontend" / "index.html").read_text(encoding="utf-8")
    for req_id in ("hw-host-meta", "hw-hailo-detail", "hw-mlx-detail", "hw-freshness-detail"):
        assert req_id in html_text

    node_script = r"""
const fs = require('fs');
const vm = require('vm');
const path = require('path');

function makeMockEl(tag) {
    return {
        tagName: String(tag || 'DIV').toUpperCase(),
        children: [],
        style: {},
        className: '',
        id: '',
        listeners: {},
        _textContent: '',
        _htmlWrites: 0,
        parentElement: { clientWidth: 370, clientHeight: 260 },
        getContext: () => new Proxy({}, {
            get: (_t, p) => p === 'createLinearGradient' ? () => ({ addColorStop: () => {} }) : p === 'measureText' ? () => ({ width: 20 }) : () => {},
        }),
        set textContent(v) { this.children = []; this._textContent = String(v); },
        get textContent() { return this._textContent; },
        set innerHTML(v) { this._htmlWrites += 1; },
        get innerHTML() { return ''; },
        addEventListener() {},
    };
}

const byId = new Map();
const reg = (id, tag='div') => { const el = makeMockEl(tag); el.id = id; byId.set(id, el); return el; };
[
    'attitude-canvas', 'profile-mode-badge', 'preflight-overall-status',
    'health-rpi5', 'hw-cpu-pct', 'hw-ram-pct', 'hw-cpu-temp', 'hw-host-meta',
    'health-hailo', 'hw-hailo-detail', 'health-mlx90640', 'hw-mlx-detail',
    'health-pixhawk', 'health-battery', 'health-sik-rf', 'health-imu',
    'health-flow', 'health-range', 'health-lidar', 'health-rgb', 'health-stereo',
    'hw-freshness-detail', 'footer-resource-badge', 'battery-text', 'battery-dial-readout',
    'battery-bar-fill', 'flight-mode-badge', 'compass-needle', 'gauge-heading-text',
    'val-altitude', 'val-speed', 'val-dist-wp', 'val-heading', 'val-vert-speed',
    'val-dist-mav', 'val-pose', 'val-grid', 'radio-badge',
].forEach(id => reg(id));

const documentObj = { getElementById: (id) => byId.get(id) || null };
const sandbox = {
    window: { addEventListener: () => {}, location: { search: '' } },
    document: documentObj,
    Date, Math, Number, String, Array, Object,
};
sandbox.window.window = sandbox.window;
vm.createContext(sandbox);

const jsDir = process.argv[1];
vm.runInContext(fs.readFileSync(path.join(jsDir, 'telemetry_view.js'), 'utf8'), sandbox);
vm.runInContext(fs.readFileSync(path.join(jsDir, 'radio_view.js'), 'utf8'), sandbox);

const tv = new sandbox.window.GCSTelemetryView();
const xss = '<img src=x onerror=alert(1)>';
tv.updateSystemHealth({
    profile: 'HARDWARE',
    hardware_available: false,
    ai_accelerator_status: 'UNVERIFIED',
    thermal_array_status: 'STALE',
    flight_controller_status: 'STALE',
    last_telemetry_time: 1700000000,
    hailo_status: { active_backend: 'UNAVAILABLE', runtime_available: false, model_artifact_available: false, error_status: xss },
    thermal_status_detail: { status: 'STALE', min_temp_c: 22.1, max_temp_c: 35.4, ambient_temp_c: 23.0, candidate_count: 1, freshness: 'STALE' },
    subsystems: { pixhawk_6c: { health_status: 'STALE' } },
    optional_sensors: { lidar: 'UNCONFIRMED', rgb_camera: 'UNCONFIRMED', stereo_camera: 'UNCONFIRMED', optical_flow: 'UNCONFIRMED', downward_rangefinder: 'UNCONFIRMED' },
    resource_summary: { is_raspberry_pi: false, data_source: 'DEV_HOST_WINDOWS', os_platform: 'Windows-11', architecture: 'AMD64', uptime_sec: 120, cpu_pct: 12, ram_pct: 40, ram_used_mb: 4000, ram_total_mb: 16000, temperature_c: null, status: 'NOMINAL', warnings: [] },
});

if (byId.get('health-pixhawk').className !== 'tag-stale') throw new Error('Expected STALE badge class');
if (!byId.get('health-rpi5').textContent.includes('DEV_HOST_WINDOWS')) throw new Error('Expected DEV_HOST_WINDOWS label');
if (!byId.get('hw-hailo-detail').textContent.includes(xss)) throw new Error('Missing Hailo literal text');
if (!byId.get('hw-mlx-detail').textContent.includes('Unconfirmed')) throw new Error('Missing thermal uncertainty indicator');
if ([...byId.values()].some(el => el._htmlWrites > 0)) throw new Error('Unexpected innerHTML write in health UI');
console.log('TASK20_HEALTH_UI_OK');
"""
    proc = subprocess.run(
        ["node", "-e", node_script, str(GCS_ROOT / "frontend" / "js")],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, f"STDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    assert "TASK20_HEALTH_UI_OK" in proc.stdout
