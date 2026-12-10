import asyncio
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GCS_ROOT))

from backend.schemas import ClientMessageValidationError, validate_client_message
from backend.server import GCSServer
from config.config_manager import ConfigManager, GCSConfig
from mission.mission_state import MissionState


def _make_server(
    tmp_path: Path,
    *,
    profile: str = "SIMULATION",
    auth_token: str = "",
    max_ws_message_bytes: int = 65536,
    ws_rate_limit_per_sec: int = 30,
    trusted_origins=None,
    allow_physical_commands: bool = False,
) -> GCSServer:
    cfg_path = tmp_path / "config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = auth_token
    cfg.server.max_ws_message_bytes = max_ws_message_bytes
    cfg.server.ws_rate_limit_per_sec = ws_rate_limit_per_sec
    cfg.server.allow_physical_commands = allow_physical_commands
    if trusted_origins is not None:
        cfg.server.trusted_origins = list(trusted_origins)
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


async def _recv_until_type(ws, target_types, timeout: float = 2.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while True:
        remaining = deadline - asyncio.get_running_loop().time()
        if remaining <= 0:
            raise TimeoutError(f"Timed out waiting for message types {target_types}")
        msg = await asyncio.wait_for(ws.receive(), timeout=remaining)
        if msg.type == aiohttp.WSMsgType.TEXT:
            payload = json.loads(msg.data)
            if payload.get("type") in target_types:
                return payload
        elif msg.type in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.ERROR):
            return {"type": "_ws_closed", "msg_type": str(msg.type)}


@pytest.mark.asyncio
async def test_simulation_disarm_authoritative_and_reset_regression(tmp_path):
    server = _make_server(tmp_path)
    await server.start_server()
    try:
        url = f"http://127.0.0.1:{server.port}/ws"
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(url) as ws:
                await ws.send_json({"action": "arm"})
                await ws.send_json({"action": "takeoff", "params": {"altitude": 1.2}})
                await asyncio.sleep(0.35)
                assert server.sim_telemetry._armed is True

                # Explicit disarm must stay authoritative across multiple 10 Hz telemetry ticks
                await ws.send_json({"action": "disarm"})
                await asyncio.sleep(0.45)
                assert server._explicit_disarm is True
                assert server.sim_telemetry._explicit_disarm is True
                assert server.sim_telemetry._armed is False
                assert server.sim_telemetry._flight_mode == "DISARMED"
                assert server.mission_state == MissionState.READY

                # Repeated disarm remains idempotent and disarmed
                await ws.send_json({"action": "disarm"})
                await asyncio.sleep(0.25)
                assert server.sim_telemetry._armed is False
                assert server.sim_telemetry._flight_mode == "DISARMED"

                # Mode switch to AUTO must not override explicit disarm
                await ws.send_json({"action": "set_mode", "params": {"mode": "AUTO"}})
                await asyncio.sleep(0.25)
                assert server.sim_telemetry._armed is False
                assert server.mission_state == MissionState.READY

                # Mission reset clears explicit disarm and restores READY for fresh arming
                await ws.send_json({"action": "reset"})
                await asyncio.sleep(0.2)
                assert server._explicit_disarm is False
                assert server.sim_telemetry._explicit_disarm is False
                assert server.mission_state == MissionState.READY

                await ws.send_json({"action": "arm"})
                await asyncio.sleep(0.15)
                assert server.sim_telemetry._armed is True
    finally:
        await server.stop_server()


@pytest.mark.asyncio
async def test_invalid_state_transitions_rejected(tmp_path):
    server = _make_server(tmp_path)
    await server.start_server()
    try:
        # READY -> MISSION_COMPLETE is invalid
        ok = await server._set_mission_state(MissionState.MISSION_COMPLETE, reason="illegal jump")
        assert ok is False
        assert server.mission_state == MissionState.READY

        # Move to ABORTED (allowed from any state), then verify ABORTED -> TAKEOFF is rejected
        ok_abort = await server._set_mission_state(MissionState.ABORTED, reason="test abort")
        assert ok_abort is True
        assert server.mission_state == MissionState.ABORTED

        ok_takeoff = await server._set_mission_state(MissionState.TAKEOFF, reason="illegal post-abort takeoff")
        assert ok_takeoff is False
        assert server.mission_state == MissionState.ABORTED
        assert any(evt["code"] == "INVALID_STATE_TRANSITION" for evt in server.security_events)
    finally:
        await server.stop_server()


@pytest.mark.asyncio
async def test_operating_profile_isolation_and_switching(tmp_path):
    server = _make_server(tmp_path, profile="SIMULATION", allow_physical_commands=False)
    await server.start_server()
    try:
        url = f"http://127.0.0.1:{server.port}/ws"
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(url) as ws:
                await ws.send_json({"action": "simulate_survivor", "params": {"x": 2.0, "y": 3.0}})
                await asyncio.sleep(0.2)
                assert server.survivor_engine.survivor_count >= 1

                # Switch SIMULATION -> HARDWARE must wipe simulated survivors and telemetry state
                switched = await server.switch_profile("HARDWARE")
                assert switched is True
                assert server.operating_profile == "HARDWARE"
                assert server.allow_simulation_data is False
                assert server.survivor_engine.survivor_count == 0
                assert server._explicit_disarm is False
                assert server.slam_mode == "REALTIME"
                assert server.is_connected is False

                # Health check in HARDWARE reports simulated sources as disconnected/OFFLINE
                async with session.get(f"http://127.0.0.1:{server.port}/api/hardware_status") as resp:
                    assert resp.status == 200
                    body = await resp.json()
                    assert body["profile"] == "HARDWARE"
                    assert body["allow_simulation_data"] is False
                    assert body["system_health"]["hardware_available"] is False
                    assert body["system_health"]["simulator_status"] == "DISABLED"

                # HARDWARE must reject simulation telemetry injection & sim survivor commands
                assert server.ingest_hardware_telemetry({"is_simulation": True, "armed": True}) is False
                assert server._hw_armed is False

                await ws.send_json({"action": "simulate_survivor", "params": {"x": 4.0, "y": 5.0}})
                err = await _recv_until_type(ws, {"error"})
                assert err["code"] == "SIMULATION_BLOCKED"
                assert server.survivor_engine.survivor_count == 0

                await ws.send_json({"action": "set_slam_mode", "params": {"mode": "SIMULATION"}})
                err = await _recv_until_type(ws, {"error"})
                assert err["code"] == "SIMULATION_BLOCKED"

                # Physical arm & parameter writes remain blocked while disconnected/disabled
                await ws.send_json({"action": "arm"})
                blocked = await _recv_until_type(ws, {"command_blocked"})
                assert blocked["action"] == "arm"

                await ws.send_json({"action": "set_parameters", "params": {"parameters": {"BATT_FS_LOW_VOLT": 20.4}}})
                blocked = await _recv_until_type(ws, {"command_blocked"})
                assert blocked["action"] == "set_parameters"

                # Even if connected, physical commands remain disabled when allow_physical_commands=False
                server.is_connected = True
                assert server.ingest_hardware_telemetry({"is_simulation": False, "armed": False, "flight_mode": "GUIDED"}) is True
                await ws.send_json({"action": "takeoff", "params": {"altitude": 1.2}})
                blocked = await _recv_until_type(ws, {"command_blocked"})
                assert "disabled" in blocked["reason"].lower() or "rejected" in blocked["reason"].lower()
    finally:
        await server.stop_server()


def test_schema_validation_edge_cases():
    # Valid command passes and normalizes
    action, params = validate_client_message({"action": "Set_Mode", "params": {"mode": "guided"}})
    assert action == "set_mode"
    assert params["mode"] == "GUIDED"

    # Non-dict schema rejected
    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message(["not", "an", "object"])
    assert exc.value.code == "INVALID_SCHEMA"

    # Unknown action rejected
    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message({"action": "self_destruct"})
    assert exc.value.code == "UNKNOWN_ACTION"

    # Non-finite numbers rejected
    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message({"action": "takeoff", "params": {"altitude": math.nan}})
    assert exc.value.code == "NON_FINITE_NUMBER"

    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message({"action": "set_speed", "params": {"speed": math.inf}})
    assert exc.value.code == "NON_FINITE_NUMBER"

    # Invalid types rejected
    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message({"action": "set_speed", "params": {"speed": "fast"}})
    assert exc.value.code == "INVALID_TYPE"

    # Out of range rejected
    with pytest.raises(ClientMessageValidationError) as exc:
        validate_client_message({"action": "takeoff", "params": {"altitude": 500.0}})
    assert exc.value.code == "OUT_OF_RANGE"


@pytest.mark.asyncio
async def test_websocket_validation_security_rate_limit_and_error_redaction(tmp_path):
    server = _make_server(
        tmp_path,
        auth_token="nidar-test-secret",
        max_ws_message_bytes=1024,
        ws_rate_limit_per_sec=4,
        trusted_origins=["http://127.0.0.1:8080"],
    )

    # Register a deliberately failing HTTP test route to confirm traceback redaction
    async def _boom(_request):
        raise RuntimeError("sensitive internal stack marker SECRET_PATH_XYZ")

    server.app.router.add_get("/api/test_boom", _boom)

    await server.start_server()
    try:
        base = f"http://127.0.0.1:{server.port}"
        ws_url = f"{base}/ws"
        async with aiohttp.ClientSession() as session:
            # 1. HTTP 500 redacts internal exception text
            async with session.get(f"{base}/api/test_boom") as resp:
                assert resp.status == 500
                text = await resp.text()
                assert "SECRET_PATH_XYZ" not in text
                assert "INTERNAL_ERROR" in text

            # 2. Protected REST endpoints enforce auth_token
            async with session.get(f"{base}/api/hardware_status") as resp:
                assert resp.status == 401
            async with session.get(
                f"{base}/api/hardware_status",
                headers={"Authorization": "Bearer nidar-test-secret"},
            ) as resp:
                assert resp.status == 200

            # 3. Untrusted Origin rejected with 403
            with pytest.raises(aiohttp.WSServerHandshakeError) as hs_origin:
                await session.ws_connect(
                    ws_url,
                    headers={"Origin": "https://evil.example", "Authorization": "Bearer nidar-test-secret"},
                )
            assert hs_origin.value.status == 403

            # 4. Missing/bad auth token rejected with 401
            with pytest.raises(aiohttp.WSServerHandshakeError) as hs_auth:
                await session.ws_connect(ws_url, headers={"Origin": base})
            assert hs_auth.value.status == 401

            # 5. Valid same-origin + token connects cleanly; tests invalid JSON, binary, oversized, unknown action, rate limit
            async with session.ws_connect(f"{ws_url}?token=nidar-test-secret", headers={"Origin": base}) as ws:
                assert server.queue.client_count == 1

                # Invalid JSON
                await ws.send_str("{bad-json")
                err = await _recv_until_type(ws, {"error"})
                assert err["code"] == "INVALID_JSON"

                # Unknown action
                await ws.send_json({"action": "launch_missiles"})
                err = await _recv_until_type(ws, {"error"})
                assert err["code"] == "UNKNOWN_ACTION"

                # Binary frame
                await ws.send_bytes(b"\x00\x01\x02")
                err = await _recv_until_type(ws, {"error"})
                assert err["code"] == "INVALID_TYPE"

                # Rate limit (limit=4/sec; burst 6 commands quickly)
                got_rate_limited = False
                for _ in range(6):
                    await ws.send_json({"action": "read_waypoints"})
                deadline = asyncio.get_running_loop().time() + 1.5
                while asyncio.get_running_loop().time() < deadline:
                    try:
                        msg = await _recv_until_type(ws, {"error"}, timeout=0.4)
                        if msg.get("code") == "RATE_LIMITED":
                            got_rate_limited = True
                            break
                    except TimeoutError:
                        break
                assert got_rate_limited is True

            # Wait briefly for cleanup on disconnect
            await asyncio.sleep(0.1)
            assert server.queue.client_count == 0
            assert len(server._ws_client_rates) == 0

            # 6. Oversized payload rejected by max_ws_message_bytes limit
            async with session.ws_connect(f"{ws_url}?token=nidar-test-secret", headers={"Origin": base}) as ws2:
                oversized = json.dumps({"action": "abort", "params": {"reason": "A" * 1500}})
                await ws2.send_str(oversized)
                resp = await _recv_until_type(ws2, {"error", "_ws_closed"}, timeout=1.5)
                assert resp["type"] in ("error", "_ws_closed")
                if resp["type"] == "error":
                    assert resp["code"] == "PAYLOAD_TOO_LARGE"
    finally:
        await server.stop_server()


def test_frontend_xss_and_config_safety_static_and_node_dom():
    frontend_dir = GCS_ROOT / "frontend"
    html_text = (frontend_dir / "index.html").read_text(encoding="utf-8")

    # No duplicate inline onclick handlers for CONFIG buttons
    for fn_name in ("refreshConfigParams", "writeConfigParams", "saveConfigParamsToFile", "writeConfigPids"):
        assert fn_name not in html_text, f"Inline onclick '{fn_name}' must not be present in index.html"
    for btn_id in ("btn-config-refresh", "btn-config-write", "btn-config-save", "btn-config-write-pids"):
        assert f'id="{btn_id}"' in html_text

    # No hardcoded 4S 14.8V threshold in controls.js; 6S 20.4V baseline used
    controls_js = (frontend_dir / "js" / "controls.js").read_text(encoding="utf-8")
    assert "14.8" not in controls_js
    assert "20.4" in controls_js
    assert '"btn-config-write"' in controls_js
    assert '"btn-config-write-pids"' in controls_js

    # Zero template-interpolated innerHTML assignments in hardened frontend modules
    for rel in ("event_log.js", "survivor_manager.js", "controls.js", "mission_planner_features.js"):
        src = (frontend_dir / "js" / rel).read_text(encoding="utf-8")
        assert re.search(r"innerHTML\s*=.*`", src) is None, f"Template innerHTML found in {rel}"

    # Verify actual JS DOM behavior under Node.js mock DOM with XSS payloads
    node_script = r"""
const fs = require('fs');
const vm = require('vm');
const path = require('path');

function makeMockEl(tag) {
    return {
        tagName: String(tag || 'DIV').toUpperCase(),
        children: [],
        style: {},
        dataset: {},
        className: '',
        id: '',
        type: '',
        value: '',
        min: '',
        max: '',
        step: '',
        disabled: false,
        title: '',
        listeners: {},
        _textContent: '',
        _innerHTML: '',
        _htmlWrites: 0,
        classList: {
            _set: new Set(),
            add(...cls) { cls.forEach(c => this._set.add(c)); },
            remove(...cls) { cls.forEach(c => this._set.delete(c)); },
            contains(c) { return this._set.has(c); }
        },
        set textContent(v) { this.children = []; this._textContent = String(v); },
        get textContent() {
            return this._textContent + this.children.map(c => c.textContent).join('');
        },
        set innerHTML(v) {
            this._htmlWrites += 1;
            this._innerHTML = String(v);
            if (v === '') this.children = [];
        },
        get innerHTML() { return this._innerHTML; },
        appendChild(child) { this.children.push(child); return child; },
        addEventListener(ev, fn) { this.listeners[ev] = fn; },
        querySelector() { return null; },
        querySelectorAll() { return []; },
        closest() { return null; },
        remove() {},
        scrollTop: 0,
        scrollHeight: 0,
    };
}

const byId = new Map();
const reg = (id, tag='div') => { const el = makeMockEl(tag); el.id = id; byId.set(id, el); return el; };
reg('event-terminal');
reg('btn-clear-log', 'button');
reg('survivor-cards-container');
reg('survivor-summary-count');
reg('survivor-toast');
reg('toast-details');
reg('btn-toast-dismiss', 'button');
reg('plan-wp-tbody', 'tbody');
reg('plan-wp-count');
reg('config-param-tbody', 'tbody');
reg('param-search', 'input');
reg('btn-config-refresh', 'button');
reg('btn-config-write', 'button');
reg('btn-config-save', 'button');
reg('btn-config-write-pids', 'button');

const documentObj = {
    createElement: (tag) => makeMockEl(tag),
    createTextNode: (t) => ({ _textContent: String(t), _htmlWrites: 0, children: [], get textContent() { return this._textContent; } }),
    getElementById: (id) => byId.get(id) || null,
    querySelector: () => null,
    querySelectorAll: () => [],
    addEventListener: () => {},
};

const sentCommands = [];
const mockWs = { send: (a, p) => sentCommands.push([a, p]), on: () => {} };
const sandbox = {
    window: {
        wsClient: mockWs,
        eventLog: null,
        mapEngine: null,
        _mpFeatures: null,
        document: documentObj,
        speechSynthesis: null,
        addEventListener: () => {},
        location: { pathname: '/', hash: '', search: '', host: '127.0.0.1:8080', protocol: 'http:' },
    },
    document: documentObj,
    console,
    Date,
    Math,
    Number,
    String,
    Array,
    Object,
    Blob: function() {},
    URL: { createObjectURL: () => 'blob:mock', revokeObjectURL: () => {} },
    alert: () => {},
    confirm: () => true,
    setTimeout: () => 0,
    clearTimeout: () => {},
};
sandbox.window.window = sandbox.window;
vm.createContext(sandbox);

const jsDir = process.argv[1];
for (const file of ['event_log.js', 'survivor_manager.js', 'controls.js', 'mission_planner_features.js']) {
    vm.runInContext(fs.readFileSync(path.join(jsDir, file), 'utf8'), sandbox, { filename: file });
}

const xss = '<img src=x onerror=alert(1)><script>alert("xss")</script>';

// 1. GCSEventLog XSS test
const evLog = new sandbox.window.GCSEventLog();
evLog.appendEvent({
    timestamp: '12:00:00',
    level: 'ERROR" onclick="alert(1)',
    category: 'MAL<b>CAT</b>',
    message: xss,
});
const evRow = byId.get('event-terminal').children[0];
if (!evRow.textContent.includes(xss)) throw new Error('EventLog did not preserve literal XSS payload as textContent');
const hasHtmlWrite = (node) => node._htmlWrites > 0 || (node.children || []).some(hasHtmlWrite);
if (hasHtmlWrite(evRow)) throw new Error('EventLog unexpectedly wrote innerHTML');
if (evRow.children[2].className !== 'log-level-INFO') throw new Error('EventLog allowed non-allowlisted level class');

// 2. GCSSurvivorManager XSS test
const survMgr = new sandbox.window.GCSSurvivorManager(null);
survMgr.addOrUpdateSurvivor({
    id: 'S01<script>',
    grid_cell: xss,
    source: 'THERMAL<b>',
    confidence: 0.92,
    status: 'CONFIRMED" onmouseover="alert(1)',
    local_x: 1.5,
    local_y: 2.5,
    timestamp: '12:00:00<img>',
});
const survCard = byId.get('survivor-cards-container').children.find(c => c.className === 'survivor-card');
if (!survCard || !survCard.textContent.includes(xss)) throw new Error('SurvivorManager did not preserve literal text safely');
if (hasHtmlWrite(survCard)) throw new Error('SurvivorManager wrote innerHTML inside card');

// 3. GCSControls._renderPlanTable XSS test + HARDWARE config lock + 6S parameter baseline test
const ctrl = new sandbox.window.GCSControls(mockWs, null, survMgr);
ctrl.waypoints = [{ id: 1, command: xss, name: xss, alt: 1.5, lat: 12.34567, lon: 77.65432 }];
ctrl._renderPlanTable();
const wpRow = byId.get('plan-wp-tbody').children[0];
if (!wpRow.textContent.includes(xss)) throw new Error('PlanTable missing literal payload');
if (hasHtmlWrite(wpRow)) throw new Error('PlanTable wrote innerHTML');

const defaultParams = ctrl._collectCurrentParameters();
if (defaultParams.FS_BATT_VOLT !== 20.4) throw new Error('Expected 6S 20.4V fallback parameter');

ctrl.setHardwareStatus('HARDWARE', false);
if (!byId.get('btn-config-write').disabled || !byId.get('btn-config-write-pids').disabled) {
    throw new Error('HARDWARE lock did not disable CONFIG write buttons');
}
byId.get('btn-config-write').listeners.click();
if (sentCommands.some(([a]) => a === 'set_parameters')) {
    throw new Error('Blocked HARDWARE CONFIG write still dispatched set_parameters');
}

// 4. MissionPlannerFeatureManager._renderParamTable XSS test
const mp = new sandbox.window.MissionPlannerFeatureManager(mockWs);
sandbox.window._mpFeatures = mp;
mp.parameters = [{ name: xss, val: 20.4, unit: 'V<svg>', cat: 'standard', desc: xss }];
mp._renderParamTable('all', '');
const pRow = byId.get('config-param-tbody').children[0];
if (!pRow.textContent.includes(xss)) throw new Error('ParamTable missing literal payload');
if (hasHtmlWrite(pRow)) throw new Error('ParamTable wrote innerHTML');
console.log('NODE_DOM_SECURITY_OK');
"""
    proc = subprocess.run(
        ["node", "-e", node_script, str(frontend_dir / "js")],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, f"Node DOM test failed:\nSTDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    assert "NODE_DOM_SECURITY_OK" in proc.stdout
