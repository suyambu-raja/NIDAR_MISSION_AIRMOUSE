"""
Task 24 Regression Tests — NIDAR GCS Calibration, PreFlight Readiness & Safety Validation.
Covers unified 200-waypoint bound, calibration state machine, ESC DShot600 audit,
PreFlight readiness evaluator, failsafe status contract & SQLite DB separation,
HTTP/WS calibration & readiness endpoints, and Node.js DOM/XSS/recovery verification.
"""
import asyncio
import copy
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.calibration_readiness import (
    CalibrationManager,
    CalibrationTransitionError,
    evaluate_esc_compatibility,
    evaluate_preflight_readiness,
)
from backend.hardware_health import HardwareHealthRegistry
from backend.mission_planner_service import validate_mission_plan
from backend.schemas import ClientMessageValidationError, validate_client_message
from backend.server import GCSServer
from config.config_manager import ConfigManager
from mapping.grid_manager import GridManager


def test_task24_unified_200_waypoint_limit():
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    assert cfg_mgr.config.map.max_draft_waypoints == 200

    grid_mgr = GridManager(20.0, 20.0, 2.5)
    wps_201 = [
        {"id": i + 1, "command": "WAYPOINT", "x": 2.0, "y": 2.0, "alt": 2.5, "frame": "map"}
        for i in range(201)
    ]

    with pytest.raises(ClientMessageValidationError) as exc_info:
        validate_client_message({"action": "write_waypoints", "params": {"waypoints": wps_201}})
    assert "200" in exc_info.value.message

    plan_res = validate_mission_plan({"coord_frame": "map", "waypoints": wps_201}, grid_mgr=grid_mgr)
    assert plan_res["status"] == "INVALID"
    assert any("200" in err for err in plan_res["errors"])


def test_task24_calibration_state_machine_transitions_timeout_cancel_and_recovery():
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    events = []
    cal_mgr = CalibrationManager(cfg_mgr.config, event_callback=lambda ev, ct, s: events.append((ev, ct, s["status"])))

    # ESC starts BLOCKED under DShot600
    snap0 = cal_mgr.get_snapshot()
    assert snap0["esc_compatibility"]["pwm_endpoint_calib_applicable"] is False
    assert snap0["esc_compatibility"]["esc_protocol"] == "DShot600"
    assert snap0["sessions"]["ESC"]["status"] == "BLOCKED"

    # Cannot complete before starting
    with pytest.raises(CalibrationTransitionError):
        cal_mgr.complete_session("ACCELEROMETER")

    # Start 6-point Accel walkthrough (SIMULATION)
    t0 = 1000.0
    sess = cal_mgr.start_session("ACCELEROMETER", timeout_seconds=30.0, now=t0)
    assert sess.status == "WAITING_FOR_USER"
    assert sess.current_step == 1 and sess.total_steps == 6
    assert sess.is_simulated is True and sess.physical_calibrated is False

    # Reject concurrent COMPASS while ACCELEROMETER is active
    with pytest.raises(CalibrationTransitionError) as conc_err:
        cal_mgr.start_session("COMPASS", now=t0 + 1.0)
    assert "Concurrent calibration rejected" in str(conc_err.value)

    # Cancel releases lock
    cancelled = cal_mgr.cancel_session("ACCELEROMETER", "Operator cancelled", now=t0 + 2.0)
    assert cancelled.status == "CANCELLED"
    assert cal_mgr.active_session_type() is None

    # Timeout transitions active session and releases lock
    comp_sess = cal_mgr.start_session("COMPASS", timeout_seconds=5.0, now=t0 + 10.0)
    assert comp_sess.status == "IN_PROGRESS"
    timed_out = cal_mgr.check_timeouts(now=t0 + 20.0)
    assert len(timed_out) == 1
    assert timed_out[0]["status"] == "TIMEOUT"
    assert cal_mgr.active_session_type() is None

    # Failure & clean recovery -> simulated completion never certifies physical HW
    rad = cal_mgr.start_session("RADIO", now=t0 + 25.0)
    assert rad.status == "IN_PROGRESS"
    failed = cal_mgr.fail_session("RADIO", "Simulated signal dropout", now=t0 + 26.0)
    assert failed.status == "FAILED"
    restarted = cal_mgr.start_session("RADIO", now=t0 + 27.0)
    completed = cal_mgr.complete_session("RADIO", now=t0 + 28.0)
    assert completed.status == "COMPLETED"
    assert completed.is_simulated is True
    assert completed.physical_calibrated is False
    assert cal_mgr.get_snapshot(now=t0 + 28.0)["physical_calibrated"]["RADIO"] is False


def test_task24_esc_dshot_compatibility_and_hardware_blocking():
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    cal_sim = CalibrationManager(cfg_mgr.config)

    # Prop removal interlock blocks ESC start
    with pytest.raises(CalibrationTransitionError) as exc_props:
        cal_sim.start_session("ESC", confirm_props_removed=False, respect_esc_protocol=True)
    assert "Propellers must be confirmed removed" in str(exc_props.value)

    # DShot600 blocks PWM endpoint calibration even with props removed
    with pytest.raises(CalibrationTransitionError) as exc_dshot:
        cal_sim.start_session("ESC", confirm_props_removed=True, respect_esc_protocol=True)
    assert "DShot600" in str(exc_dshot.value)

    # Switching to HARDWARE blocks calibration execution when disconnected
    hw_cfg = copy.deepcopy(cfg_mgr.config)
    hw_cfg.general.mode = "HARDWARE"
    cal_hw = CalibrationManager(hw_cfg)
    with pytest.raises(CalibrationTransitionError):
        cal_hw.start_session("ACCELEROMETER", is_hardware_connected=False)
    assert cal_hw.get_snapshot()["sessions"]["ACCELEROMETER"]["status"] == "UNAVAILABLE"


def test_task24_preflight_readiness_missing_stale_invalid_config_and_isolation():
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    grid_mgr = GridManager(20.0, 20.0, 2.5)
    health_reg = HardwareHealthRegistry(cfg_mgr.config)
    cal_mgr = CalibrationManager(cfg_mgr.config)

    # Complete all simulated calibrations in SIMULATION profile
    cal_mgr.start_session("COMPASS")
    cal_mgr.complete_session("COMPASS")
    pf_sim = evaluate_preflight_readiness(
        cfg_mgr=cfg_mgr,
        health_registry=health_reg,
        calibration_mgr=cal_mgr,
        grid_mgr=grid_mgr,
        latest_telemetry={"battery_v": 22.8},
        occupancy_snapshot={"occupied_cells": [[10.0, 10.0]]},
    )
    # Simulation must NEVER mark physical_ready True!
    assert pf_sim["physical_ready"] is False
    assert pf_sim["physical_status"] == "UNVERIFIED"

    # Switch to HARDWARE mode with missing hardware -> NOT READY / UNVERIFIED
    hw_cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"), profile_override="HARDWARE")
    hw_health = HardwareHealthRegistry(hw_cfg_mgr.config)
    hw_cal = CalibrationManager(hw_cfg_mgr.config)
    pf_hw_missing = evaluate_preflight_readiness(
        cfg_mgr=hw_cfg_mgr,
        health_registry=hw_health,
        calibration_mgr=hw_cal,
        grid_mgr=grid_mgr,
        is_hardware_connected=False,
    )
    assert pf_hw_missing["physical_ready"] is False
    assert len(pf_hw_missing["blocking_conditions"]) >= 4

    # Stale telemetry in HARDWARE mode -> FAIL check
    t_old = time.time() - 30.0
    hw_health.subsystems["pixhawk_6c"].health_status = "STALE"
    hw_health.subsystems["pixhawk_6c"].last_valid_update = t_old
    pf_stale = evaluate_preflight_readiness(
        cfg_mgr=hw_cfg_mgr,
        health_registry=hw_health,
        calibration_mgr=hw_cal,
        grid_mgr=grid_mgr,
        latest_telemetry={"battery_v": 23.0},
        is_hardware_connected=True,
    )
    loc_chk = next(c for c in pf_stale["checks"] if c["key"] == "localization_freshness")
    assert loc_chk["status"] == "FAIL"
    assert pf_stale["physical_ready"] is False

    # Invalid configuration & invalid mission draft reflected cleanly
    bad_cfg = copy.deepcopy(cfg_mgr)
    bad_cfg.config.safety.battery_critical_percent = 90.0
    bad_cfg.config.safety.battery_warning_percent = 20.0
    pf_bad = evaluate_preflight_readiness(
        cfg_mgr=bad_cfg,
        health_registry=health_reg,
        calibration_mgr=cal_mgr,
        grid_mgr=grid_mgr,
        mission_plan={"coord_frame": "WGS84", "waypoints": [{"id": 1, "command": "WAYPOINT", "x": 99.0, "y": 2.0}]},
    )
    assert next(c for c in pf_bad["checks"] if c["key"] == "configuration_validity")["status"] == "FAIL"
    assert next(c for c in pf_bad["checks"] if c["key"] == "mission_draft")["status"] == "FAIL"
    assert next(c for c in pf_bad["checks"] if c["key"] == "optional_navigation_sensors")["status"] == "UNVERIFIED"


@pytest.mark.asyncio
async def test_task24_server_endpoints_failsafes_and_sqlite_persistence(tmp_path):
    db_file = str(tmp_path / "task24_test.db")
    server = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await server.start_server()
    base = f"http://127.0.0.1:{server.port}"
    try:
        async with aiohttp.ClientSession() as session:
            # Verify /calibrate route & /api/calibration/* & /api/preflight/status & /api/failsafe/status
            r_cal_page = await session.get(f"{base}/calibrate")
            assert r_cal_page.status == 200
            html = await r_cal_page.text()
            assert "esc-protocol-audit-box" in html and "failsafe-status-panel" in html

            # Start & complete simulated accelerometer session during active mission -> persisted in DB
            await server._ensure_active_mission("Task 24 Calib Mission", initial_status="ACTIVE")
            r_start = await session.post(
                f"{base}/api/calibration/action",
                json={"operation": "start", "calibration_type": "COMPASS"},
            )
            assert r_start.status == 200
            r_comp = await session.post(
                f"{base}/api/calibration/action",
                json={"operation": "complete", "calibration_type": "COMPASS"},
            )
            assert r_comp.status == 200
            comp_json = await r_comp.json()
            assert comp_json["session"]["status"] == "COMPLETED"
            assert comp_json["session"]["physical_calibrated"] is False

            # ESC DShot600 block via REST API
            r_esc = await session.post(
                f"{base}/api/calibration/action",
                json={"operation": "start", "calibration_type": "ESC", "confirm_props_removed": True, "respect_esc_protocol": True},
            )
            assert r_esc.status == 400
            assert "DShot600" in (await r_esc.json())["error"]

            # Readiness endpoint -> simulation does not falsely certify physical ready
            r_pf = await session.get(f"{base}/api/preflight/status")
            assert r_pf.status == 200
            pf_json = await r_pf.json()
            assert pf_json["physical_ready"] is False
            assert pf_json["physical_commands_enabled"] is False

            # Low / critical battery failsafe condition updates failsafe endpoint + DB failsafe_events
            if server.sim_telemetry is not None:
                server.sim_telemetry._battery_v = 19.8
                server.sim_telemetry._battery_pct = 5.0
            server._latest_telemetry_dict = {"battery_v": 19.8, "battery_pct": 5.0}
            r_fs = await session.get(f"{base}/api/failsafe/status")
            assert r_fs.status == 200
            fs_json = await r_fs.json()
            assert fs_json["overall_severity"] == "CRITICAL"
            assert fs_json["failsafes"]["critical_battery"]["active"] is True
            assert fs_json["is_simulation"] is True

            await asyncio.sleep(0.05)
            await server.mission_db.async_call(lambda: None)
            events_in_db = server.mission_db.get_mission_events(server.current_mission_id)["events"]
            assert any(e["category"] == "CALIBRATION" for e in events_in_db)
            fs_in_db = server.mission_db.get_mission_failsafes(server.current_mission_id)
            assert any(f["failsafe_type"] == "CRITICAL_BATTERY" for f in fs_in_db)

            # Profile switch clears simulated calibration/failsafe state cleanly
            switched = await server.switch_profile("HARDWARE")
            assert switched is True
            r_pf_hw = await session.get(f"{base}/api/preflight/status")
            pf_hw = await r_pf_hw.json()
            assert pf_hw["operating_profile"] == "HARDWARE"
            assert pf_hw["physical_ready"] is False
            assert pf_hw["is_simulation"] is False
    finally:
        await server.stop_server()


def test_task24_frontend_calibration_esc_recovery_failsafe_xss_and_200_limit_in_node():
    node_script = r"""
const assert = require('assert');
const vm = require('vm');
const fs = require('fs');

const controlsSrc = fs.readFileSync(process.env.CONTROLS_PATH, 'utf8');
const mpSrc = fs.readFileSync(process.env.MP_PATH, 'utf8');
const telemSrc = fs.readFileSync(process.env.TELEM_PATH, 'utf8');

function makeElement(id) {
  const el = {
    id,
    tagName: 'DIV',
    value: '',
    checked: false,
    disabled: false,
    _textContent: '',
    children: [],
    listeners: {},
    style: {},
    dataset: {},
    classList: {
      set: new Set(),
      add(c) { this.set.add(c); },
      remove(c) { this.set.delete(c); },
      contains(c) { return this.set.has(c); },
      toggle(c, f) { if (f === undefined) { this.set.has(c) ? this.set.delete(c) : this.set.add(c); } else if (f) this.set.add(c); else this.set.delete(c); }
    },
    get textContent() {
      return this._textContent + this.children.map(c => c.textContent).join(' ');
    },
    set textContent(v) {
      this._textContent = String(v);
      if (v === '') this.children = [];
    },
    set innerHTML(v) {
      throw new Error('Unsafe innerHTML write blocked in Task 24 test!');
    },
    appendChild(child) { this.children.push(child); return child; },
    addEventListener(evt, fn) {
      if (!this.listeners[evt]) this.listeners[evt] = [];
      this.listeners[evt].push(fn);
    },
    trigger(evt) {
      (this.listeners[evt] || []).forEach(fn => fn({ target: el, preventDefault() {}, stopPropagation() {} }));
    },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    setAttribute() {},
    getAttribute() { return ''; },
    getContext() { return null; },
    getBoundingClientRect() { return { left: 0, top: 0, width: 400, height: 300 }; },
    parentElement: { clientWidth: 400, clientHeight: 300 },
  };
  return el;
}

const byId = new Map();
[
  'chk-esc-props-removed', 'chk-esc-power-ready', 'btn-esc-unlock', 'btn-esc-start', 'btn-esc-abort',
  'esc-status-badge', 'esc-status-message', 'esc-progress-bar', 'esc-progress-pct', 'esc-step-label',
  'm1-pwm', 'm2-pwm', 'm3-pwm', 'm4-pwm', 'esc-protocol-audit-box',
  'calib-profile-badge', 'calib-active-state', 'calib-last-result',
  'accel-calib-state-badge', 'compass-calib-state-badge', 'radio-calib-state-badge',
  'preflight-overall-status', 'preflight-physical-badge', 'preflight-sim-badge',
  'preflight-calib-badge', 'preflight-plan-badge', 'preflight-interlock-badge', 'preflight-checks-list',
  'failsafe-overall-badge', 'failsafe-alerts-list', 'calib-failsafe-summary',
  'plan-wp-tbody', 'plan-canvas', 'config-param-tbody',
  'btn-config-write', 'btn-config-write-pids'
].forEach(id => byId.set(id, makeElement(id)));

const sandbox = {
  console, Math, Date, Set, Map, JSON, Number, String, Boolean, Array, Object, RegExp,
  alert() {}, setTimeout() { return 0; }, setInterval() { return 0; }, confirm() { return true; },
  document: {
    getElementById(id) { return byId.get(id) || null; },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    createElement(tag) { const e = makeElement(tag + '_dyn'); e.tagName = tag.toUpperCase(); return e; },
    activeElement: null,
  },
  window: { location: { pathname: '/calibrate', hash: '' }, history: { pushState() {} }, addEventListener() {}, confirm() { return true; } },
};
sandbox.window.document = sandbox.document;
vm.createContext(sandbox);
vm.runInContext(telemSrc, sandbox);
vm.runInContext(controlsSrc, sandbox);
vm.runInContext(mpSrc, sandbox);

const mockWs = { authToken: 'tok', on() {}, send() {} };
const tv = new sandbox.window.GCSTelemetryView();
const ctrl = new sandbox.window.GCSControls(mockWs, null, null);
sandbox.window._gcsControls = ctrl;
const mp = new sandbox.window.MissionPlannerFeatureManager(mockWs);
sandbox.window._mpFeatures = mp;

// 1. Waypoint limit 200 in controls.js (rejects 201)
const wps201 = Array.from({ length: 201 }, (_, i) => ({ id: i + 1, x: 2.0, y: 2.0, alt: 2.5, frame: 'map' }));
assert.strictEqual(ctrl.importMissionPlanObject({ coordinate_frame: 'map', waypoints: wps201 }).ok, false);

// 2. ESC DShot600 lock & error recovery on btn-esc-start
mp.updateCalibrationSnapshot({
  operating_profile: 'SIMULATION',
  is_simulation: true,
  esc_compatibility: { pwm_endpoint_calib_applicable: false, explanation: 'DShot600 incompatible' },
  sessions: { ESC: { status: 'BLOCKED' } },
  physical_calibrated: { ACCELEROMETER: false, COMPASS: false, RADIO: false, ESC: false },
});
assert.strictEqual(byId.get('btn-esc-unlock').disabled, true, 'DShot600 ESC unlock must be disabled');

byId.get('btn-esc-start').disabled = true;
ctrl._handleEscStatus({ status: 'error', error: 'Simulated ESC fault', progress: 0 });
assert.strictEqual(byId.get('btn-esc-start').disabled, false, 'Failed ESC calibration must re-enable Retry button');

// 3. Failsafe & PreFlight XSS-safe rendering
const xss = '<img src=x onerror=alert(99)>';
tv.updateFailsafe({
  operating_profile: 'HARDWARE',
  overall_severity: 'CRITICAL',
  active_count: 1,
  active_failsafes: [{ severity: 'CRITICAL', source: xss, message: xss, time_str: '12:00:00' }],
});
assert(byId.get('failsafe-alerts-list').textContent.includes(xss));
assert.strictEqual(byId.get('failsafe-overall-badge').textContent, 'CRITICAL');

tv.updatePreflightReadiness({
  is_simulation: true,
  physical_ready: false,
  physical_status: 'UNVERIFIED',
  simulation_ready: true,
  physical_commands_enabled: false,
  overall_banner: 'SIMULATION ONLY — Physical Flight UNVERIFIED',
  calibration_summary: { physical_calibrated: { ACCELEROMETER: false } },
  checks: [{ key: 'battery_telemetry', label: xss, mandatory: true, status: 'FAIL', summary: xss }],
});
assert.strictEqual(byId.get('preflight-physical-badge').textContent, 'PHYSICAL: UNVERIFIED');
assert(byId.get('preflight-checks-list').textContent.includes(xss));
"""
    proc = subprocess.run(
        ["node", "-"],
        input=node_script,
        text=True,
        capture_output=True,
        timeout=20,
        env={
            **os.environ,
            "CONTROLS_PATH": str(GCS_ROOT / "frontend" / "js" / "controls.js"),
            "MP_PATH": str(GCS_ROOT / "frontend" / "js" / "mission_planner_features.js"),
            "TELEM_PATH": str(GCS_ROOT / "frontend" / "js" / "telemetry_view.js"),
        },
    )
    assert proc.returncode == 0, f"Node DOM test failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
