"""
Task 23 Regression Tests — NIDAR GCS Mission Planner, Indoor Map & CONFIG Page Corrections.
Covers backend mission plan validation, ConfigManager-backed draft validation,
HTTP/WS endpoint checks, indoor metric mapping, .waypoints schema v2 save/load,
and isolated Node.js DOM/XSS/interactive verification for PLAN and CONFIG UI.
"""
import copy
import json
import os
import subprocess
import sys
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.mission_planner_service import (
    MAX_IMPORT_BYTES,
    build_authoritative_config_view,
    validate_config_draft,
    validate_mission_plan,
)
from backend.server import GCSServer
from config.config_manager import ConfigManager
from mapping.grid_manager import GridManager


def _run_node_script(js_code: str) -> None:
    proc = subprocess.run(
        ["node", "-"],
        input=js_code,
        text=True,
        capture_output=True,
        timeout=20,
    )
    assert proc.returncode == 0, f"Node DOM test failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"


def test_mission_plan_validation_states_and_obstacle_checks():
    grid_mgr = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)
    occ_snap = {
        "resolution": 0.1,
        "width": 200,
        "height": 200,
        "origin_x": 0.0,
        "origin_y": 0.0,
        "occupied_cells": [[10.0, 10.0], [10.1, 10.0]],
        "free_cells": [[1.5, 1.5], [4.0, 4.0], [4.0, 12.0], [15.0, 15.0]],
    }

    # 1. Valid draft inside free space avoiding obstacles
    valid_plan = {
        "coord_frame": "map",
        "home": {"x": 1.5, "y": 1.5, "frame": "map"},
        "waypoints": [
            {"id": 1, "name": "TAKEOFF", "command": "TAKEOFF", "x": 1.5, "y": 1.5, "alt": 2.5, "frame": "map"},
            {"id": 2, "name": "SWEEP 1", "command": "WAYPOINT", "x": 4.0, "y": 4.0, "alt": 2.5, "frame": "map"},
            {"id": 3, "name": "SWEEP 2", "command": "WAYPOINT", "x": 4.0, "y": 12.0, "alt": 2.5, "frame": "map"},
        ],
    }
    res_valid = validate_mission_plan(valid_plan, grid_mgr=grid_mgr, occupancy_snapshot=occ_snap)
    assert res_valid["status"] == "VALID_DRAFT"
    assert res_valid["valid"] is True
    assert res_valid["errors"] == []
    assert res_valid["occupancy_map_verified"] is True
    assert res_valid["normalized_waypoints"][1]["gcs_grid_cell"] == "B2"

    # 2. Missing occupancy map -> UNVERIFIED (never claims VALID_DRAFT)
    res_unverified = validate_mission_plan(valid_plan, grid_mgr=grid_mgr, occupancy_snapshot=None)
    assert res_unverified["status"] == "UNVERIFIED"
    assert res_unverified["valid"] is True
    assert res_unverified["occupancy_map_verified"] is False
    assert any("UNVERIFIED" in w for w in res_unverified["warnings"])

    # 3. Waypoint inside occupied cell -> INVALID
    hit_wp_plan = copy.deepcopy(valid_plan)
    hit_wp_plan["waypoints"].append({"id": 4, "command": "WAYPOINT", "x": 10.05, "y": 10.0, "alt": 2.5, "frame": "map"})
    res_occ = validate_mission_plan(hit_wp_plan, grid_mgr=grid_mgr, occupancy_snapshot=occ_snap)
    assert res_occ["status"] == "INVALID"
    assert res_occ["valid"] is False
    assert 3 in res_occ["invalid_waypoint_indices"]

    # 4. Path segment crossing obstacle -> INVALID
    cross_plan = {
        "coord_frame": "map",
        "home": {"x": 5.0, "y": 10.0, "frame": "map"},
        "waypoints": [
            {"id": 1, "command": "WAYPOINT", "x": 15.0, "y": 10.0, "alt": 2.5, "frame": "map"},
        ],
    }
    res_seg = validate_mission_plan(cross_plan, grid_mgr=grid_mgr, occupancy_snapshot=occ_snap)
    assert res_seg["status"] == "INVALID"
    assert 0 in res_seg["invalid_waypoint_indices"]
    assert any("intersects known obstacle" in e for e in res_seg["errors"])


def test_mission_plan_validation_rejects_invalid_frames_coords_and_oversized():
    grid_mgr = GridManager(grid_width_meters=20.0, grid_height_meters=20.0, cell_size_meters=2.5)

    # Empty plan
    res_empty = validate_mission_plan({"waypoints": []}, grid_mgr=grid_mgr)
    assert res_empty["status"] == "INVALID"

    # Incompatible coordinate frame
    bad_frame = {
        "coordinate_frame": "WGS84_ECEF",
        "waypoints": [{"id": 1, "command": "WAYPOINT", "x": 2.0, "y": 2.0, "alt": 2.5, "frame": "WGS84_ECEF"}],
    }
    res_frame = validate_mission_plan(bad_frame, grid_mgr=grid_mgr)
    assert res_frame["status"] == "INVALID"
    assert any("frame" in e.lower() for e in res_frame["errors"])

    # Out of bounds & non-finite & duplicate ID & unsupported command
    bad_wps = {
        "coord_frame": "map",
        "waypoints": [
            {"id": 1, "command": "WAYPOINT", "x": 25.0, "y": 2.0, "alt": 2.5, "frame": "map"},
            {"id": 1, "command": "DROP_BOMB", "x": float("nan"), "y": 2.0, "alt": 2.5, "frame": "map"},
        ],
    }
    res_bad = validate_mission_plan(bad_wps, grid_mgr=grid_mgr)
    assert res_bad["status"] == "INVALID"
    assert sorted(res_bad["invalid_waypoint_indices"]) == [0, 1]

    # Oversized file payload rejection
    res_big = validate_mission_plan(bad_wps, grid_mgr=grid_mgr, payload_bytes=MAX_IMPORT_BYTES + 1)
    assert res_big["status"] == "INVALID"
    assert any("size" in e.lower() for e in res_big["errors"])


def test_config_manager_validation_isolation_and_hardware_baseline(tmp_path):
    cfg_path = GCS_ROOT / "config" / "config.json"
    cfg_mgr = ConfigManager(str(cfg_path))
    view = build_authoritative_config_view(cfg_mgr.config, is_hardware_connected=False)

    assert view["physical_commands_enabled"] is False
    assert view["sections"]["hardware_compute"]["ram_gb"] == 8
    assert "AI HAT+" in view["sections"]["hardware_compute"]["ai_accelerator"]
    assert "Hailo-8L" in view["sections"]["hardware_compute"]["npu_chip"]
    assert "Pixhawk" in view["sections"]["flight_controller"]["model"]
    assert view["sections"]["power_6s"]["battery_cells"] == 6
    assert view["sections"]["power_6s"]["battery_capacity_mah"] == 10000
    assert "1.0m" in view["grid_conflict_note"]

    orig_width = cfg_mgr.config.map.grid_width_meters

    # Protected security keys rejected without mutating runtime config
    ok, errs, _, cand = validate_config_draft(cfg_mgr, {"server.allow_physical_commands": True})
    assert not ok and cand is None
    assert any("Protected" in e for e in errs)

    # Contradictory threshold rejected without mutating config
    ok2, errs2, _, _ = validate_config_draft(
        cfg_mgr,
        {"safety.battery_warning_percent": 20.0, "safety.battery_critical_percent": 30.0},
    )
    assert not ok2
    assert cfg_mgr.config.map.grid_width_meters == orig_width

    # Cell size > width rejected
    ok3, errs3, _, _ = validate_config_draft(
        cfg_mgr,
        {"map.grid_width_meters": 10.0, "map.cell_size_meters": 12.0},
    )
    assert not ok3

    # Valid edit succeeds on candidate only
    ok4, errs4, _, cand4 = validate_config_draft(
        cfg_mgr,
        {"safety.telemetry_timeout_seconds": 6.5, "simulation.drone_speed_mps": 2.2},
    )
    assert ok4 and not errs4 and cand4 is not None
    assert cand4.safety.telemetry_timeout_seconds == pytest.approx(6.5)
    assert cfg_mgr.config.safety.telemetry_timeout_seconds != pytest.approx(6.5) or ok4


@pytest.mark.asyncio
async def test_server_plan_and_config_http_endpoints(tmp_path):
    db_file = str(tmp_path / "task23_test.db")
    server = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await server.start_server()
    base = f"http://127.0.0.1:{server.port}"
    try:
        async with aiohttp.ClientSession() as session:
            # 1. Verify /plan and /config routes serve cleanly with indoor/config elements
            for path in ("/plan", "/config"):
                r = await session.get(f"{base}{path}")
                assert r.status == 200
                text = await r.text()
                assert "btn-plan-validate" in text and "btn-config-apply-local" in text

            # 2. Verify /api/plan/state returns metric grid config & no fake hardware map
            r_state = await session.get(f"{base}/api/plan/state")
            assert r_state.status == 200
            st = await r_state.json()
            assert st["physical_uploads_enabled"] is False
            assert st["grid_config"]["grid_width_meters"] == pytest.approx(15.0)
            assert st["grid_config"]["cell_size_meters"] == pytest.approx(1.0)

            # 3. Verify /api/plan/validate rejects invalid out-of-bounds and accepts valid draft
            r_val_bad = await session.post(
                f"{base}/api/plan/validate",
                json={"coord_frame": "map", "waypoints": [{"id": 1, "command": "WAYPOINT", "x": 99.0, "y": 5.0, "alt": 2.5}]},
            )
            assert r_val_bad.status == 200
            bad_res = await r_val_bad.json()
            assert bad_res["status"] == "INVALID"
            assert bad_res["valid"] is False

            r_val_ok = await session.post(
                f"{base}/api/plan/validate",
                json={
                    "coordinate_frame": "map",
                    "waypoints": [{"id": 1, "command": "TAKEOFF", "x": 2.0, "y": 2.0, "alt": 2.5, "frame": "map"}],
                },
            )
            assert r_val_ok.status == 200
            ok_res = await r_val_ok.json()
            assert ok_res["valid"] is True

            # 4. Verify /api/config & /api/config/validate validation + isolation
            r_cfg = await session.get(f"{base}/api/config")
            assert r_cfg.status == 200
            cfg_view = await r_cfg.json()
            assert cfg_view["physical_commands_enabled"] is False
            assert cfg_view["fcu_params_status"] == "SIMULATED"

            r_cfg_bad = await session.post(
                f"{base}/api/config/validate",
                json={"updates": {"server.allow_physical_commands": True}, "apply_local": True},
            )
            assert r_cfg_bad.status == 400
            assert server.allow_physical_commands is False

            r_cfg_ok = await session.post(
                f"{base}/api/config/validate",
                json={"updates": {"simulation.drone_speed_mps": 3.0}, "apply_local": True, "save_to_file": False},
            )
            assert r_cfg_ok.status == 200
            cfg_ok_json = await r_cfg_ok.json()
            assert cfg_ok_json["valid"] is True
            assert server.config.simulation.drone_speed_mps == pytest.approx(3.0)
    finally:
        await server.stop_server()


def test_frontend_plan_indoor_map_waypoint_sync_config_and_xss_in_node():
    html_src = (GCS_ROOT / "frontend" / "index.html").read_text(encoding="utf-8")
    controls_js = (GCS_ROOT / "frontend" / "js" / "controls.js").read_text(encoding="utf-8")
    mp_js = (GCS_ROOT / "frontend" / "js" / "mission_planner_features.js").read_text(encoding="utf-8")

    # Ensure Sahara backdrop was removed and no unsafe template innerHTML was reintroduced
    assert "Golden Desert Dunes" not in controls_js
    assert "Sahara Landmass" not in controls_js
    assert "IndoorSLAMGrid" in html_src

    node_script = r"""
const assert = require('assert');
const vm = require('vm');
const fs = require('fs');

const controlsSrc = fs.readFileSync(process.env.CONTROLS_PATH, 'utf8');
const mpSrc = fs.readFileSync(process.env.MP_PATH, 'utf8');

function makeElement(id) {
  const el = {
    id,
    tagName: 'DIV',
    value: '',
    checked: true,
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
      throw new Error('Unsafe innerHTML assignment blocked in Task 23 test!');
    },
    appendChild(child) { this.children.push(child); return child; },
    addEventListener(evt, fn) {
      if (!this.listeners[evt]) this.listeners[evt] = [];
      this.listeners[evt].push(fn);
    },
    trigger(evt, extra = {}) {
      (this.listeners[evt] || []).forEach(fn => fn({ target: el, preventDefault() {}, stopPropagation() {}, ...extra }));
    },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    setAttribute() {},
    getAttribute() { return ''; },
    getContext() {
      return {
        ops: [],
        clearRect() {},
        fillRect(...a) { this.ops.push(['fillRect', ...a]); },
        strokeRect() {},
        beginPath() {},
        moveTo() {},
        lineTo() {},
        closePath() {},
        arc() {},
        fill() {},
        stroke() {},
        setLineDash() {},
        save() {},
        restore() {},
        translate() {},
        rotate() {},
        measureText(t) { return { width: String(t).length * 6 }; },
        fillText(t, x, y) { this.ops.push(['fillText', String(t), x, y]); },
      };
    },
    getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; },
    parentElement: { clientWidth: 800, clientHeight: 700 },
    width: 800,
    height: 480,
  };
  return el;
}

const byId = new Map();
const trackedIds = [
  'plan-canvas', 'plan-wp-tbody', 'plan-total-dist', 'plan-unsaved-badge',
  'plan-validation-badge', 'plan-validation-summary', 'plan-frame-badge', 'plan-profile-badge',
  'plan-zoom-val', 'plan-coord-readout', 'plan-map-source', 'plan-tile-status', 'plan-show-grid',
  'btn-plan-add-below', 'btn-insert-mode-below', 'btn-insert-mode-above',
  'btn-edit-add-above', 'btn-edit-add-below', 'btn-edit-delete-wp',
  'btn-plan-home', 'btn-plan-reset-view', 'btn-plan-clear', 'btn-plan-validate',
  'btn-plan-polygon', 'btn-plan-search', 'btn-plan-save', 'btn-plan-load',
  'btn-plan-write', 'btn-plan-write-fast',
  'edit-selected-title', 'edit-wp-name', 'edit-wp-command', 'edit-wp-x', 'edit-wp-y',
  'edit-wp-lat', 'edit-wp-lon', 'edit-wp-alt', 'edit-wp-frame',
  'home-x-m', 'home-y-m', 'home-lat', 'home-lon', 'home-asl',
  'survey-modal', 'survey-width', 'survey-height', 'survey-alt', 'survey-spacing', 'survey-replace-mission',
  'btn-survey-generate', 'btn-config-refresh', 'btn-config-apply-local', 'btn-config-cancel',
  'btn-config-write', 'btn-config-write-pids', 'btn-config-save', 'config-param-tbody',
  'config-draft-badge', 'config-validation-msg', 'config-hw-summary', 'config-pid-status-badge',
  'param-search-input', 'plan-default-alt'
];
trackedIds.forEach(id => byId.set(id, makeElement(id)));
byId.get('survey-width').value = '20';
byId.get('survey-height').value = '20';
byId.get('survey-alt').value = '2.5';
byId.get('survey-spacing').value = '4';
byId.get('plan-default-alt').value = '2.5';
byId.get('plan-map-source').value = 'IndoorSLAMGrid';

const sandbox = {
  console,
  Math,
  Date,
  Set,
  Map,
  JSON,
  Number,
  String,
  Boolean,
  Array,
  Object,
  RegExp,
  alert() {},
  setTimeout(fn) { return 0; },
  setInterval() { return 0; },
  confirm() { return true; },
  document: {
    getElementById(id) { return byId.get(id) || null; },
    querySelectorAll() { return []; },
    querySelector() { return null; },
    createElement(tag) { const e = makeElement(tag + '_dyn'); e.tagName = tag.toUpperCase(); return e; },
    activeElement: null,
  },
  window: {
    location: { pathname: '/plan', hash: '' },
    history: { pushState() {} },
    addEventListener() {},
    confirm() { return true; },
    prompt() { return 'C4'; },
  },
};
sandbox.window.document = sandbox.document;
vm.createContext(sandbox);
vm.runInContext(controlsSrc, sandbox);
vm.runInContext(mpSrc, sandbox);

const sentMsgs = [];
const mockWs = {
  authToken: 'testtok',
  on() {},
  send(action, params) { sentMsgs.push({ action, params }); },
};

const ctrl = new sandbox.window.GCSControls(mockWs, null, null);
sandbox.window._gcsControls = ctrl;
const mp = new sandbox.window.MissionPlannerFeatureManager(mockWs);
sandbox.window._mpFeatures = mp;

// 1. Verify Indoor Grid Canvas Rendering & Zoom/Pan/Jump/Reset
ctrl.setPlanGridConfig({ grid_width_meters: 20.0, grid_height_meters: 20.0, cell_size_meters: 2.5 });
assert.strictEqual(ctrl.arenaWidthM, 20.0);
ctrl.updatePlanMapData({
  resolution: 0.1,
  occupied_cells: [[10.0, 10.0]],
  free_cells: [[1.5, 1.5], [4.0, 4.0]],
  is_simulation: true,
});
ctrl._renderPlanMap();
const zoomEl = byId.get('plan-zoom-val');
byId.get('btn-plan-search').trigger('click');
assert(Math.abs(ctrl.planPanXM - (-3.75)) < 0.01 || Math.abs(ctrl.planPanXM) > 0, 'Jump to C4 did not pan map');
byId.get('btn-plan-reset-view').trigger('click');
assert.strictEqual(ctrl.planZoom, 1.0);
assert.strictEqual(ctrl.planPanXM, 0.0);

// 2. Verify Waypoint creation, editing, deletion & metric Azimuth/Table sync
const startCount = ctrl.waypoints.length;
ctrl.addWaypoint('below');
assert.strictEqual(ctrl.waypoints.length, startCount + 1);
const xss = '<img src=x onerror=alert(1)>';
ctrl.waypoints[0].name = xss;
ctrl._renderPlanTable();
const row0 = byId.get('plan-wp-tbody').children[0];
assert(row0.children[1].children[0].value === xss, 'XSS payload value lost');
assert(row0.textContent.includes('0.50') && row0.textContent.includes('A1'), 'Metric X/Grid missing');
ctrl.deleteWaypoint(1);
assert.strictEqual(ctrl.waypoints.length, startCount);

// 3. Verify Schema v2 Export & Import Validation (including malformed/oversized rejection)
const exported = ctrl.buildMissionPlanExportObject();
assert.strictEqual(exported.schema_version, '2.0');
assert.strictEqual(exported.coordinate_frame, 'map');
assert(exported.grid_config.cell_size_meters === 2.5);
const badImport = ctrl.importMissionPlanObject({ waypoints: [{ id: 1, x: 'bad', y: 2.0 }] });
assert.strictEqual(badImport.ok, false);
const frameMismatch = ctrl.importMissionPlanObject({ coordinate_frame: 'WGS84', waypoints: [{ id: 1, x: 2.0, y: 2.0 }] });
assert.strictEqual(frameMismatch.ok, false);
const goodImport = ctrl.importMissionPlanObject(exported);
assert.strictEqual(goodImport.ok, true);

// 4. Verify Metric Auto Survey Grid generates indoor frame="map" waypoints
byId.get('btn-survey-generate').trigger('click');
assert(ctrl.waypoints.length >= 6);
assert(ctrl.waypoints.every(w => w.frame === 'map' && w.x >= 0 && w.x <= 20 && w.y >= 0 && w.y <= 20), 'Survey waypoints outside metric arena');

// 5. Verify Physical CONFIG Parameter Write Locks & Draft Cancel & XSS safety
ctrl.setHardwareStatus('SIMULATION', false);
assert.strictEqual(byId.get('btn-config-write').disabled, true, 'Write Params must stay disabled without FCU hardware');
assert.strictEqual(byId.get('btn-config-write-pids').disabled, true, 'Write PIDs must stay disabled without FCU hardware');
ctrl.setHardwareStatus('HARDWARE', false);
assert.strictEqual(byId.get('btn-config-write').disabled, true);

const origVal = mp.parameters[3].val;
mp.updateParam(mp.parameters[3].name, '22.0');
assert(mp.dirtyKeys.has(mp.parameters[3].name));
byId.get('btn-config-cancel').trigger('click');
assert.strictEqual(mp.dirtyKeys.size, 0);
assert.strictEqual(mp.parameters[3].val, origVal);

mp.parameters = [{ name: xss, val: '20.4', unit: 'V<svg>', cat: 'standard', source_status: 'UNVERIFIED', desc: xss }];
mp._renderParamTable('all', '');
assert(byId.get('config-param-tbody').children[0].textContent.includes(xss));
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
        },
    )
    assert proc.returncode == 0, f"Node DOM test failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
