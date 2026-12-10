import asyncio
import csv
import io
import json
import sqlite3
import subprocess
import sys
import time
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GCS_ROOT))

from backend.server import GCSServer
from communication.message_models import MissionEvent, SurvivorDetection, TelemetryData
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import CURRENT_SCHEMA_VERSION, MissionLogger
from mission.mission_state import MissionState


def _make_server(
    tmp_path: Path,
    *,
    db_file: str = "missions.db",
    profile: str = "SIMULATION",
    auth_token: str = "",
) -> GCSServer:
    cfg_path = tmp_path / "config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = auth_token
    cfg.storage.db_path = str(tmp_path / db_file)
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    cfg.storage.telemetry_log_interval_sec = 0.05
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


def test_database_creation_migration_and_backup(tmp_path):
    db_file = tmp_path / "legacy_upgrade.db"
    # Create legacy v0 database pre-populated with a row
    with sqlite3.connect(db_file) as conn:
        conn.execute(
            "CREATE TABLE events (id INTEGER PRIMARY KEY AUTOINCREMENT, timestamp REAL NOT NULL, "
            "datetime_str TEXT NOT NULL, level TEXT NOT NULL, category TEXT NOT NULL, message TEXT NOT NULL)"
        )
        conn.execute(
            "INSERT INTO events (timestamp, datetime_str, level, category, message) VALUES (1000.0, '00:00:01', 'INFO', 'BOOT', 'Legacy event preserved')"
        )
        conn.commit()

    logger = MissionLogger(db_path=str(db_file), recover_interrupted=False)
    try:
        assert db_file.exists()
        assert logger.get_schema_version() == CURRENT_SCHEMA_VERSION
        recent = logger.get_recent_events(limit=10)
        assert any(r["message"] == "Legacy event preserved" for r in recent)

        # Verify WAL + all required tables exist
        with sqlite3.connect(db_file) as check_conn:
            tables = {
                r[0]
                for r in check_conn.execute(
                    "SELECT name FROM sqlite_master WHERE type='table'"
                ).fetchall()
            }
        expected = {
            "schema_migrations",
            "missions",
            "events",
            "telemetry",
            "survivors",
            "system_health_records",
            "comm_stats",
            "failsafe_events",
            "occupancy_maps",
            "mission_summaries",
            "metadata",
        }
        assert expected.issubset(tables)

        # Verify legacy slots remain decoupled from PySide6
        logger.log_event(MissionEvent(level="INFO", category="TEST", message="Legacy slot works"))
        logger.log_telemetry(TelemetryData(x_m=1.0, y_m=2.0, altitude_m=2.5))
        logger.log_survivor(SurvivorDetection(survivor_id="S99", x=2.0, y=3.0, grid_cell="A2", confidence=0.9, source="SIMULATION"))

        # Verify online backup creates a valid readable copy
        backup_path = tmp_path / "backups" / "backup.db"
        out = logger.backup_database(backup_path)
        assert out.exists()
        with sqlite3.connect(out) as bconn:
            cnt = bconn.execute("SELECT COUNT(*) FROM missions").fetchone()[0]
            assert cnt >= 1
    finally:
        logger.close()


def test_survivor_upsert_event_dedup_and_profile_isolation(tmp_path):
    db_file = tmp_path / "isolation.db"
    logger = MissionLogger(
        db_path=str(db_file),
        recover_interrupted=False,
        telemetry_min_interval_sec=0.0,
        event_dedup_window_sec=5.0,
    )
    try:
        hw_mid = logger.start_mission(
            mission_name="HW Bench Verification",
            operating_profile="HARDWARE",
            status="ACTIVE",
            slam_mode="REALTIME",
        )
        # Simulated data must NEVER be written under a HARDWARE mission
        assert logger.record_telemetry_dict(hw_mid, {"x": 1.0, "y": 2.0, "is_simulation": True}, operating_profile="SIMULATION", is_simulation=True) is False
        assert logger.upsert_survivor(hw_mid, {"id": "S01", "grid_cell": "B2", "local_x": 3.0, "local_y": 4.0}, operating_profile="HARDWARE", is_simulation=True) is False
        assert logger.save_occupancy_map(hw_mid, {"width": 100, "height": 100, "resolution": 0.1, "is_simulation": True, "occupied_cells": [], "free_cells": []}, is_final=True) is False
        assert logger.get_mission_telemetry(hw_mid)["total"] == 0
        assert logger.get_mission_survivors(hw_mid)["total"] == 0

        sim_mid = logger.start_mission(
            mission_name="Sim Run",
            operating_profile="SIMULATION",
            status="EXPLORING",
            slam_mode="SIMULATION",
        )
        # Repeated updates to S01 preserve authoritative ID and avoid duplicate rows
        assert logger.upsert_survivor(sim_mid, {"id": "S01", "grid_cell": "C4", "local_x": 6.0, "local_y": 8.0, "confidence": 0.72, "source": "THERMAL"}, operating_profile="SIMULATION", is_simulation=True) is True
        assert logger.upsert_survivor(sim_mid, {"id": "S01", "grid_cell": "C4", "local_x": 6.1, "local_y": 8.1, "confidence": 0.94, "source": "FUSED_AI"}, operating_profile="SIMULATION", is_simulation=True) is True
        surv_res = logger.get_mission_survivors(sim_mid)
        assert surv_res["total"] == 1
        assert surv_res["survivors"][0]["survivor_id"] == "S01"
        assert surv_res["survivors"][0]["confidence"] == pytest.approx(0.94)
        assert surv_res["survivors"][0]["source"] == "FUSED_AI"

        # Event deduplication suppresses repeated rapid duplicates
        assert logger.record_event_dict(sim_mid, "WARNING", "COMM", "Duplicate heartbeat alert", timestamp=100.0) is True
        assert logger.record_event_dict(sim_mid, "WARNING", "COMM", "Duplicate heartbeat alert", timestamp=100.5) is False
        assert logger.record_event_dict(sim_mid, "WARNING", "COMM", "Duplicate heartbeat alert", timestamp=106.5) is True
        ev_res = logger.get_mission_events(sim_mid)
        assert ev_res["total"] == 2
    finally:
        logger.close()


@pytest.mark.asyncio
async def test_lifecycle_abort_reset_restart_and_interrupted_recovery(tmp_path):
    # Run 1: Complete mission A, reset, start mission B & leave it active on crash
    s1 = _make_server(tmp_path, db_file="lifecycle.db")
    await s1.start_server()
    try:
        mid_a = await s1._ensure_active_mission(mission_name="Alpha Search", initial_status="TAKEOFF")
        await s1._set_mission_state(MissionState.TAKEOFF, "Launch")
        s1.sim_telemetry.arm()
        s1.sim_telemetry.takeoff(2.5)
        await asyncio.sleep(0.25)

        await s1._inject_manual_survivor({"x": 5.0, "y": 6.0, "confidence": 0.95, "source": "THERMAL"})
        await s1._set_mission_state(MissionState.ENTERING, "Entered")
        await s1._set_mission_state(MissionState.EXPLORING, "Sweeping")
        await s1._set_mission_state(MissionState.EXITING, "Returning")
        await s1._set_mission_state(MissionState.MISSION_COMPLETE, "Done")
        assert s1.mission_db.get_mission(mid_a)["status"] == "MISSION_COMPLETE"
        sum_a = s1.mission_db.get_mission_summary(mid_a)
        assert sum_a is not None
        assert sum_a["survivor_count"] >= 1

        # Reset must preserve Mission A in SQLite and clear active mission pointer
        await s1._reset_mission()
        assert s1.current_mission_id is None
        assert s1.mission_db.get_mission(mid_a) is not None

        # Start Mission B and abort it
        mid_b = await s1._ensure_active_mission(mission_name="Beta Aborted", initial_status="TAKEOFF")
        await s1._abort_mission("Low battery simulation")
        assert mid_b != mid_a
        assert s1.mission_db.get_mission(mid_b)["status"] == "ABORTED"
        assert len(s1.mission_db.get_mission_failsafes(mid_b)) >= 1
    finally:
        await s1.stop_server()

    # Simulate unexpected crash leaving an orphan ACTIVE mission in SQLite before restart
    crash_mid = "MSN-SIM-CRASH-001"
    orphan_logger = MissionLogger(db_path=str(tmp_path / "lifecycle.db"), recover_interrupted=False)
    try:
        orphan_logger.start_mission(mission_id=crash_mid, mission_name="Unclean Shutdown Run", status="EXPLORING")
    finally:
        orphan_logger.close()

    # Run 2 (Application Restart): verify Alpha & Beta survived AND interrupted session was recovered
    s2 = _make_server(tmp_path, db_file="lifecycle.db")
    try:
        assert s2.mission_db.get_mission(mid_a)["status"] == "MISSION_COMPLETE"
        assert s2.mission_db.get_mission(mid_b)["status"] == "ABORTED"
        assert s2.mission_db.get_mission(crash_mid)["status"] == "INCOMPLETE_INTERRUPTED"
    finally:
        s2.mission_db.close()


@pytest.mark.asyncio
async def test_mission_history_and_export_apis_and_security(tmp_path):
    server = _make_server(tmp_path, db_file="api_test.db", auth_token="secret-19")
    await server.start_server()
    try:
        mid1 = server.mission_db.start_mission(
            mission_name="Sim Rescue One",
            operating_profile="SIMULATION",
            status="TAKEOFF",
            slam_mode="SIMULATION",
        )
        server.mission_db.record_telemetry_dict(
            mid1,
            {"timestamp": 1000.0, "x": 1.0, "y": 2.0, "z": 1.2, "altitude": 1.2, "battery_pct": 92.0, "battery_v": 24.1, "flight_mode": "GUIDED", "armed": True, "grid_cell": "A1"},
            operating_profile="SIMULATION",
            is_simulation=True,
            force=True,
        )
        server.mission_db.record_telemetry_dict(
            mid1,
            {"timestamp": 1002.0, "x": 4.0, "y": 6.0, "z": 2.5, "altitude": 2.5, "battery_pct": 88.5, "battery_v": 23.8, "flight_mode": "AUTO", "armed": True, "grid_cell": "B3"},
            operating_profile="SIMULATION",
            is_simulation=True,
            force=True,
        )
        server.mission_db.upsert_survivor(
            mid1,
            {"id": "S01", "grid_cell": "B3", "local_x": 4.0, "local_y": 6.0, "confidence": 0.96, "source": "FUSED_AI", "status": "CONFIRMED"},
            operating_profile="SIMULATION",
            is_simulation=True,
        )
        server.mission_db.save_occupancy_map(
            mid1,
            {"width": 400, "height": 400, "resolution": 0.05, "occupied_cells": [[2.0, 2.0]], "free_cells": [[1.0, 2.0]], "slam_mode": "SIMULATION"},
            is_final=True,
        )
        server.mission_db.finalize_mission_summary(mid1, final_status="MISSION_COMPLETE")

        mid2 = server.mission_db.start_mission(
            mission_name="HW Static Check",
            operating_profile="HARDWARE",
            status="ABORTED",
            slam_mode="REALTIME",
        )
        server.mission_db.finalize_mission_summary(mid2, final_status="ABORTED")

        base = f"http://127.0.0.1:{server.port}"
        hdr = {"Authorization": "Bearer secret-19"}
        async with aiohttp.ClientSession() as session:
            # Auth required
            async with session.get(f"{base}/api/missions") as r:
                assert r.status == 401

            # Pagination & filtering
            async with session.get(f"{base}/api/missions?limit=1&offset=0&profile=SIMULATION", headers=hdr) as r:
                assert r.status == 200
                body = await r.json()
                assert body["total"] == 1
                assert len(body["missions"]) == 1
                assert body["missions"][0]["mission_id"] == mid1
                assert body["missions"][0]["operating_profile"] == "SIMULATION"

            # Detail, survivors, events, telemetry + trajectory, map, summary
            async with session.get(f"{base}/api/missions/{mid1}", headers=hdr) as r:
                assert r.status == 200
                d = await r.json()
                assert d["mission"]["mission_id"] == mid1
                assert d["occupancy_map_available"] is True

            async with session.get(f"{base}/api/missions/{mid1}/telemetry", headers=hdr) as r:
                assert r.status == 200
                td = await r.json()
                assert td["total"] == 2
                assert len(td["trajectory"]) == 2

            async with session.get(f"{base}/api/missions/{mid1}/map", headers=hdr) as r:
                assert r.status == 200
                mp = await r.json()
                assert mp["available"] is True
                assert mp["occupied_cells"] == [[2.0, 2.0]]

            async with session.get(f"{base}/api/missions/{mid2}/summary", headers=hdr) as r:
                assert r.status == 200
                sm = await r.json()
                assert sm["mission"]["operating_profile"] == "HARDWARE"
                # Unavailable hardware telemetry stays None (never fabricated)
                assert sm["summary"]["max_altitude_m"] is None

            # Backward-compatible /api/mission_report + ?mission_id=
            async with session.get(f"{base}/api/mission_report", headers=hdr) as r:
                assert r.status == 200
                rep = await r.json()
                assert "mission_state" in rep
                assert "operating_profile" in rep
            async with session.get(f"{base}/api/mission_report?mission_id={mid1}", headers=hdr) as r:
                assert r.status == 200
                rep2 = await r.json()
                assert rep2["mission"]["mission_id"] == mid1

            # JSON, CSV, Map, Printable exports
            async with session.get(f"{base}/api/missions/{mid1}/export?format=json", headers=hdr) as r:
                assert r.status == 200
                jdoc = json.loads(await r.text())
                assert jdoc["mission"]["mission_id"] == mid1
                assert len(jdoc["survivors"]) == 1
                assert len(jdoc["drone_trajectory"]) == 2

            async with session.get(f"{base}/api/missions/{mid1}/export?format=csv&dataset=all", headers=hdr) as r:
                assert r.status == 200
                csv_text = await r.text()
                rows = list(csv.reader(io.StringIO(csv_text)))
                assert any(row and row[0] == "Mission ID" and row[1] == mid1 for row in rows)
                assert any(row and row[0] == "S01" for row in rows)

            async with session.get(f"{base}/api/missions/{mid1}/export?format=summary", headers=hdr) as r:
                assert r.status == 200
                html_doc = await r.text()
                assert "SIMULATION" in html_doc
                assert mid1 in html_doc

            # Invalid export format / dataset / mission_id rejected cleanly
            async with session.get(f"{base}/api/missions/{mid1}/export?format=exe", headers=hdr) as r:
                assert r.status == 400
                err = await r.json()
                assert err["code"] == "INVALID_EXPORT_FORMAT"

            async with session.get(f"{base}/api/missions/..bad..path/export?format=json", headers=hdr) as r:
                assert r.status == 400

            async with session.get(f"{base}/api/missions/MSN-DOES-NOT-EXIST/export?format=json", headers=hdr) as r:
                assert r.status == 404

        # Safe export path traversal protection
        with pytest.raises(ValueError):
            LogExporter.validate_safe_export_path(tmp_path / "exports", "../escape.json")
        exported = LogExporter.export_mission_to_dir(server.mission_db, mid1, tmp_path / "exports", fmt="json")
        assert exported is not None and exported.exists()
    finally:
        await server.stop_server()


def test_database_error_handling_and_data_page_xss_dom(tmp_path):
    # Invalid / empty mission writes rejected gracefully without crashing
    logger = MissionLogger(db_path=str(tmp_path / "err_test.db"), recover_interrupted=False)
    try:
        assert logger.record_telemetry_dict("NONEXISTENT", {"x": 1.0}) is False
        assert logger.upsert_survivor("NONEXISTENT", {"id": "S01"}) is False
        assert logger.get_mission("NONEXISTENT") is None
        assert LogExporter.build_mission_json_bundle(logger, "NONEXISTENT") is None
    finally:
        logger.close()

    # Check DATA page HTML elements + run Node.js DOM XSS test on history_manager.js
    html_text = (GCS_ROOT / "frontend" / "index.html").read_text(encoding="utf-8")
    for req_id in (
        "tab-history",
        "history-search",
        "history-profile-filter",
        "history-status-filter",
        "btn-history-refresh",
        "history-missions-tbody",
        "history-detail-panel",
        "btn-history-export-json",
        "btn-history-export-csv",
        "btn-history-view-report",
    ):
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
        value: '',
        disabled: false,
        title: '',
        listeners: {},
        _textContent: '',
        _htmlWrites: 0,
        classList: {
            _set: new Set(),
            add(...c) { c.forEach(x => this._set.add(x)); },
            remove(...c) { c.forEach(x => this._set.delete(x)); },
        },
        set textContent(v) { this.children = []; this._textContent = String(v); },
        get textContent() { return this._textContent + this.children.map(c => c.textContent).join(''); },
        set innerHTML(v) { this._htmlWrites += 1; },
        get innerHTML() { return ''; },
        appendChild(c) { this.children.push(c); return c; },
        addEventListener(ev, fn) { this.listeners[ev] = fn; },
        remove() {},
    };
}

const byId = new Map();
const reg = (id, tag='div') => { const el = makeMockEl(tag); el.id = id; byId.set(id, el); return el; };
[
    ['history-missions-tbody', 'tbody'],
    ['history-state-banner', 'div'],
    ['history-search', 'input'],
    ['history-profile-filter', 'select'],
    ['history-status-filter', 'select'],
    ['btn-history-refresh', 'button'],
    ['history-prev-page', 'button'],
    ['history-next-page', 'button'],
    ['history-page-info', 'span'],
    ['history-detail-panel', 'div'],
    ['history-detail-title', 'span'],
    ['history-detail-summary', 'div'],
    ['history-detail-survivors', 'div'],
    ['history-detail-events', 'div'],
    ['btn-history-export-json', 'button'],
    ['btn-history-export-csv', 'button'],
    ['btn-history-export-map', 'button'],
    ['btn-history-view-report', 'button'],
].forEach(([id, tag]) => reg(id, tag));

const documentObj = {
    body: makeMockEl('body'),
    createElement: (t) => makeMockEl(t),
    getElementById: (id) => byId.get(id) || null,
    querySelector: () => null,
};

const sandbox = {
    window: { location: { search: '' }, open: () => {} },
    document: documentObj,
    URLSearchParams,
    Date, Math, Number, String, Array, Object,
    fetch: async () => ({ ok: true, json: async () => ({ missions: [], total: 0 }) }),
    setTimeout, clearTimeout,
};
sandbox.window.window = sandbox.window;
vm.createContext(sandbox);

const file = path.join(process.argv[1], 'history_manager.js');
vm.runInContext(fs.readFileSync(file, 'utf8'), sandbox, { filename: 'history_manager.js' });

const mgr = new sandbox.window.GCSHistoryManager();
const xss = '<img src=x onerror=alert(1)><script>alert("xss")</script>';
mgr.renderMissionRows([{
    mission_id: 'MSN-SIM-1',
    mission_name: xss,
    start_timestamp: 1700000000,
    duration_sec: 45,
    operating_profile: 'SIMULATION',
    is_simulation: true,
    status: 'MISSION_COMPLETE',
    survivor_count: 2,
}]);
mgr.renderMissionDetail({
    mission: {
        mission_id: 'MSN-SIM-1',
        mission_name: xss,
        operating_profile: 'SIMULATION',
        status: 'MISSION_COMPLETE',
        start_timestamp: 1700000000,
        end_timestamp: 1700000045,
        duration_sec: 45,
    },
    summary: { telemetry_samples: null, max_altitude_m: null },
    survivors: [{ survivor_id: 'S01', grid_cell: xss, x_m: 1.0, y_m: 2.0, confidence: 0.9, source: xss, status: 'CONFIRMED' }],
    events: [{ datetime_str: '12:00:00', level: 'INFO', category: 'MISSION', message: xss }],
    occupancy_map_available: false,
});

const hasHtmlWrite = (n) => n._htmlWrites > 0 || (n.children || []).some(hasHtmlWrite);
const tbody = byId.get('history-missions-tbody');
const detailSum = byId.get('history-detail-summary');
const detailEv = byId.get('history-detail-events');
if (hasHtmlWrite(tbody) || hasHtmlWrite(detailSum) || hasHtmlWrite(detailEv)) {
    throw new Error('History UI wrote innerHTML');
}
if (!detailSum.textContent.includes(xss) || !detailEv.textContent.includes(xss) || !detailSum.textContent.includes('UNAVAILABLE')) {
    throw new Error('History detail missing expected literal text or UNAVAILABLE marker');
}
console.log('HISTORY_DOM_OK');
"""
    proc = subprocess.run(
        ["node", "-e", node_script, str(GCS_ROOT / "frontend" / "js")],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, f"STDOUT: {proc.stdout}\nSTDERR: {proc.stderr}"
    assert "HISTORY_DOM_OK" in proc.stdout
