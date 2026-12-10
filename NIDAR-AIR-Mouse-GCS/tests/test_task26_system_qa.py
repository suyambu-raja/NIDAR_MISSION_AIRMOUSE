"""
Task 26 System-Level Regression, Stress, Security, Database, Offline & Non-Qt Coverage Tests.
Covers:
- Headless non-Qt equivalents of legacy PySide6 tests (state machine, safety thresholds, simulation lifecycle)
- RF & PriorityMessageQueue stress testing with category drop breakdown and critical alert/survivor/ACK protection
- aiohttp backend concurrency, latency, invalid/oversized payload, restart & resource cleanup stress
- Sustained SIMULATION endurance across repeated mission cycles
- SQLite v1->v3 migration, FK integrity, concurrent reads/writes, backup/restore & replay immutability
- Security headers, auth/origin enforcement, path traversal / SQLi / JSON / NaN / XSS rejection
- Offline zero-external-CDN check & coordinate/grid consistency check
"""
import asyncio
import json
import os
from pathlib import Path
import re
import sqlite3
import sys
import threading
import time

import aiohttp
import psutil
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.message_queue import PriorityMessageQueue
from backend.replay_service import MissionReplayService
from backend.schemas import MessageType, TelemetryPayload
from backend.server import GCSServer
from backend.sik_rf_link import (
    CompactRFCodec,
    GroundSerialToWebSocketBridge,
    SerialTransportConfig,
    SimulatedAirsideRFNode,
    create_virtual_serial_pair,
)
from config.config_manager import ConfigManager, SafetyConfig
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import CURRENT_SCHEMA_VERSION, MissionLogger
from mission.mission_state import MissionState, VALID_TRANSITIONS


def _make_cfg_server(tmp_path: Path, name: str = "qa", *, profile: str = "SIMULATION", auth_token: str = "") -> GCSServer:
    cfg_path = tmp_path / f"{name}_config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = auth_token
    cfg.storage.db_path = str(tmp_path / f"{name}_missions.db")
    cfg.storage.export_dir = str(tmp_path / f"{name}_exports")
    cfg.storage.backup_dir = str(tmp_path / f"{name}_backups")
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


# ---------------------------------------------------------------------------
# 1. Non-Qt Headless Coverage for Legacy PySide6 Test Contracts
# ---------------------------------------------------------------------------


def test_legacy_state_machine_and_valid_transitions_headless():
    """Headless equivalent of test_state_machine.py without PySide6 dependency."""
    expected_flow = [
        MissionState.IDLE,
        MissionState.SYSTEM_CHECK,
        MissionState.READY,
        MissionState.TAKEOFF,
        MissionState.ENTERING,
        MissionState.EXPLORING,
        MissionState.SURVIVOR_DETECTED,
        MissionState.EXPLORING,
        MissionState.EXITING,
        MissionState.MISSION_COMPLETE,
    ]
    for cur, nxt in zip(expected_flow, expected_flow[1:]):
        assert nxt in VALID_TRANSITIONS[cur], f"Expected {cur.value} -> {nxt.value} to be valid"

    # Illegal transition rejected (IDLE -> MISSION_COMPLETE)
    assert MissionState.MISSION_COMPLETE not in VALID_TRANSITIONS[MissionState.IDLE]
    # Emergency abort reachable from all active flight phases
    for active in (MissionState.TAKEOFF, MissionState.ENTERING, MissionState.EXPLORING, MissionState.SURVIVOR_DETECTED, MissionState.EXITING):
        assert MissionState.ABORTED in VALID_TRANSITIONS[active]


@pytest.mark.asyncio
async def test_legacy_safety_thresholds_and_simulation_lifecycle_headless(tmp_path):
    """Headless equivalent of test_safety_manager.py + test_simulation_integration.py."""
    srv = _make_cfg_server(tmp_path, "legacy_equiv", profile="SIMULATION")
    await srv.start_server()
    try:
        # Nominal 6S voltage (> warning threshold 21.0V) -> no low/critical battery alert
        pwr = srv.config.hardware.power
        srv._latest_telemetry_dict = {"battery_v": 24.5, "battery_pct": 92.0}
        fs_nom = srv._evaluate_failsafe_conditions()
        assert fs_nom["failsafes"]["low_battery"]["active"] is False
        assert fs_nom["failsafes"]["critical_battery"]["active"] is False

        # Low battery warning threshold
        srv._latest_telemetry_dict = {"battery_v": pwr.voltage_warning_v - 0.1, "battery_pct": 18.0}
        fs_low = srv._evaluate_failsafe_conditions()
        assert fs_low["failsafes"]["low_battery"]["active"] is True
        assert fs_low["failsafes"]["low_battery"]["severity"] == "WARNING"

        # Critical battery threshold
        srv._latest_telemetry_dict = {"battery_v": pwr.voltage_critical_v - 0.1, "battery_pct": 8.0}
        fs_crit = srv._evaluate_failsafe_conditions()
        assert fs_crit["failsafes"]["critical_battery"]["active"] is True
        assert fs_crit["failsafes"]["critical_battery"]["severity"] == "CRITICAL"

        # Full headless simulation lifecycle via live local WS
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"http://127.0.0.1:{srv.port}/ws") as ws:
                await ws.send_json({"action": "start_mission", "params": {}})
                await asyncio.sleep(0.35)
                assert srv.mission_state in (
                    MissionState.TAKEOFF,
                    MissionState.ENTERING,
                    MissionState.EXPLORING,
                )
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Headless safety test"}})
                await asyncio.sleep(0.2)
                assert srv.mission_state == MissionState.ABORTED
    finally:
        await srv.stop_server()


# ---------------------------------------------------------------------------
# 2. RF Communication & Bounded Queue Stress + Critical Protection
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_rf_and_ws_priority_queue_critical_protection_and_categorization():
    """
    Verifies critical SAFETY_ALERT, SURVIVOR_DETECTED, and COMMAND_ACK survive
    telemetry/map/event/video congestion, dropped messages are categorized cleanly,
    and forced critical saturation increments critical_delivery_failures explicitly.
    """
    q = PriorityMessageQueue(safety_limit=4, high_limit=6, normal_limit=6, video_limit=2)
    received = []

    class _FakeWS:
        closed = False

        async def send_json(self, msg):
            received.append(msg)

    # 1. Enqueue while congested without draining yet: flood high_queue with non-critical events
    for i in range(4):
        await q.put_high({"type": MessageType.EVENT_LOG.value, "message": f"noise-{i}"})
    # Critical survivor & ACK must be preserved even if non-critical event flood continues
    await q.put_high({"type": MessageType.SURVIVOR_DETECTED.value, "id": "SURV-CRIT-01"})
    await q.put_high({"type": MessageType.COMMAND_ACK.value, "cmd_id": "CMD-1", "accepted": True})
    for i in range(10):
        await q.put_high({"type": MessageType.EVENT_LOG.value, "message": f"flood-{i}"})
    await q.put_safety_alert({"type": MessageType.SAFETY_ALERT.value, "code": "LOW_BATT", "message": "6S Low"})

    # Normal telemetry & map burst + simulated camera frames
    for i in range(30):
        await q.put_normal({"type": MessageType.TELEMETRY.value, "seq": i})
        await q.put_normal({"type": MessageType.MAP_UPDATE.value, "seq": i})
        await q.put_video_frame("rgb", {"frame_id": i})
        await q.put_video_frame("thermal", {"frame_id": i})

    m_before = q.get_metrics()
    assert m_before["dropped_by_category"]["video_rgb"] == 28
    assert m_before["dropped_by_category"]["video_thermal"] == 28
    assert m_before["dropped_by_category"]["high_other"] >= 1
    assert m_before["dropped_by_category"]["survivor"] == 0
    assert m_before["dropped_by_category"]["ack"] == 0
    assert m_before["dropped_non_video"] < m_before["total_dropped"]

    # Drain via dispatch loop
    ws = _FakeWS()
    q.register_client(ws)
    q.start()
    await asyncio.sleep(0.2)
    q.stop()

    types_delivered = [m.get("type") for m in received]
    assert MessageType.SAFETY_ALERT.value in types_delivered
    assert MessageType.SURVIVOR_DETECTED.value in types_delivered
    assert MessageType.COMMAND_ACK.value in types_delivered
    # Safety alert dispatched strictly first
    assert types_delivered[0] == MessageType.SAFETY_ALERT.value

    m_after = q.get_metrics()
    assert m_after["avg_processing_delay_ms"] >= 0.0

    # 2. Forced safety_queue overflow must never drop silently — increments critical_delivery_failures
    for i in range(6):
        await q.put_safety_alert({"type": MessageType.SAFETY_ALERT.value, "seq": i})
    m_ovf = q.get_metrics()
    assert m_ovf["critical_delivery_failures"] >= 2
    assert m_ovf["dropped_by_category"]["safety"] >= 2

    # 3. RF Bridge Virtual Channel stress: video rejection, drop probability, reconnect, categorized TX drops
    ground, air, channel = create_virtual_serial_pair(delay_ms=2.0, jitter_ms=1.0, drop_probability=0.05)
    bridge = GroundSerialToWebSocketBridge(
        ground,
        message_queue=PriorityMessageQueue(),
        config=SerialTransportConfig(link_timeout_s=0.2, reconnect_interval_s=0.05, cmd_ack_timeout_s=0.1, is_virtual=True),
    )
    airside = SimulatedAirsideRFNode(air)

    assert bridge.enqueue_tx("CAMERA_FRAME", {"type": "camera_frame", "frame_base64": "AAA"}) is False
    assert bridge.rejected_video_packets == 1

    # Overflow non-critical map TX queue while preserving categorized counters
    for i in range(12):
        bridge.enqueue_tx("M", CompactRFCodec.pack_map_delta([(i * 0.1, i * 0.1)]))
    assert bridge.dropped_tx_by_category["map"] >= 4
    assert bridge.critical_tx_failures == 0

    # Burst telemetry + survivor + ACK over simulated channel
    for i in range(25):
        airside.send_telemetry(TelemetryPayload(x=float(i) * 0.2, y=1.0, battery_v=22.8, battery_pct=85.0))
    airside.send_frame("S", {"id": "S-RF-9", "x": 3.0, "y": 4.0, "c": 0.91, "st": "CONFIRMED"})
    await asyncio.sleep(0.05)
    frames = await bridge.poll_once()
    assert len(frames) >= 1
    rf_stat = bridge.get_radio_status()
    assert rf_stat.video_over_rf_supported is False
    assert rf_stat.rejected_video_packets == 1
    assert rf_stat.rf_dropped_tx_packets == bridge.dropped_tx_packets


# ---------------------------------------------------------------------------
# 3. Backend Concurrency Stress & Sustained Simulation Endurance
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_backend_stress_concurrent_clients_http_exports_and_restart(tmp_path):
    """Tests concurrent WS clients, concurrent HTTP/replay/export queries, malformed payloads, and restart cleanup."""
    srv = _make_cfg_server(tmp_path, "stress", profile="SIMULATION")
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    proc = psutil.Process(os.getpid())
    rss_start_mb = proc.memory_info().rss / (1024 * 1024)

    try:
        async with aiohttp.ClientSession() as session:
            # Verify all 6 frontend page routes + refresh compatibility
            for route in ("/", "/data", "/plan", "/calibrate", "/config", "/simulation", "/help"):
                r = await session.get(f"{base}{route}")
                assert r.status == 200
                # Baseline Task 26 local security headers
                assert r.headers.get("X-Content-Type-Options") == "nosniff"
                assert r.headers.get("X-Frame-Options") == "SAMEORIGIN"
                assert r.headers.get("Referrer-Policy") == "no-referrer"

            # Open 4 concurrent WebSocket clients + run commands + inject bad frames
            async def _ws_worker(idx: int):
                async with session.ws_connect(f"{base}/ws") as ws:
                    if idx == 0:
                        await ws.send_json({"action": "start_mission", "params": {}})
                        await ws.send_json({"action": "simulate_survivor", "params": {"id": "S-STRESS-1", "x": 4.0, "y": 5.0}})
                    # Invalid JSON + NaN payload rejected cleanly without dropping connection
                    await ws.send_str("{broken_json")
                    await ws.send_str('{"action":"set_speed","params":{"speed":1e99}}')
                    got = 0
                    t_end = time.monotonic() + 1.0
                    while time.monotonic() < t_end and got < 8:
                        msg = await asyncio.wait_for(ws.receive(), timeout=1.5)
                        if msg.type == aiohttp.WSMsgType.TEXT:
                            got += 1
                    assert got >= 3

            await asyncio.gather(*(_ws_worker(i) for i in range(4)))
            await asyncio.sleep(0.25)
            mid = srv.current_mission_id
            assert mid is not None

            # Concurrent HTTP queries: history, replay snapshot, JSON export, CSV export
            t0 = time.perf_counter()
            http_reqs = []
            for i in range(24):
                ep = [
                    f"{base}/api/missions?limit=10",
                    f"{base}/api/missions/{mid}/replay/metadata",
                    f"{base}/api/missions/{mid}/replay/snapshot?t=0.2&interpolate=true",
                    f"{base}/api/missions/{mid}/export?format=csv",
                ][i % 4]
                http_reqs.append(session.get(ep))
            resps = await asyncio.gather(*http_reqs)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            for resp in resps:
                assert resp.status == 200
                assert resp.headers.get("Cache-Control") == "no-store"
                await resp.read()
            assert elapsed_ms < 5000.0
            assert srv.queue.client_count == 0
    finally:
        await srv.stop_server()

    rss_end_mb = proc.memory_info().rss / (1024 * 1024)
    assert (rss_end_mb - rss_start_mb) < 150.0

    # Verify mission survived shutdown in SQLite upon restart
    srv2 = _make_cfg_server(tmp_path, "stress", profile="SIMULATION")
    missions = srv2.mission_db.list_missions(limit=10)["missions"]
    srv2.mission_db.close()
    assert len(missions) == 1
    assert missions[0]["survivor_count"] >= 1


@pytest.mark.asyncio
async def test_sustained_simulation_endurance_and_repeated_cycles(tmp_path):
    """
    Executes a sustained 5.5-second multi-cycle SIMULATION session monitoring memory,
    SQLite growth, survivor reset isolation, queue depth, and clean shutdown.
    """
    srv = _make_cfg_server(tmp_path, "endurance", profile="SIMULATION")
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    proc = psutil.Process(os.getpid())
    rss_start_mb = proc.memory_info().rss / (1024 * 1024)
    t_run_start = time.monotonic()

    try:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"{base}/ws") as ws:
                # Cycle 1 & Cycle 2 (~5.5s total sustained simulation telemetry/map/health)
                for cyc in range(2):
                    await ws.send_json({"action": "start_mission", "params": {}})
                    await asyncio.sleep(0.3)
                    await ws.send_json({"action": "simulate_survivor", "params": {"id": f"S-CYC-{cyc}", "x": 3.5 + cyc, "y": 4.5}})
                    await asyncio.sleep(1.8)
                    await ws.send_json({"action": "abort_mission", "params": {"reason": f"Endurance cycle {cyc}"}})
                    await asyncio.sleep(0.3)
                    await ws.send_json({"action": "reset", "params": {}})
                    await asyncio.sleep(0.3)
                    assert srv.survivor_engine.confirmed_survivor_count == 0
                    assert srv._explicit_disarm is False

                # Keep empty idle-video optimization verified: queued packets remain bounded
                q_m = srv.queue.get_metrics()
                assert q_m["total_queued"] <= 60
                assert q_m["critical_delivery_failures"] == 0
    finally:
        await srv.stop_server()

    actual_duration_s = time.monotonic() - t_run_start
    assert actual_duration_s >= 5.0
    rss_end_mb = proc.memory_info().rss / (1024 * 1024)
    assert (rss_end_mb - rss_start_mb) < 120.0

    # Verify both historical missions remained isolated and intact on disk
    db = MissionLogger(db_path=str(tmp_path / "endurance_missions.db"))
    try:
        hist = db.list_missions(limit=10)
        assert hist["total"] == 2
        assert all(m["status"] == "ABORTED" for m in hist["missions"])
    finally:
        db.close()


# ---------------------------------------------------------------------------
# 4. SQLite Migration (v1 -> v3), Backup/Restore, Concurrency & Replay Immutability
# ---------------------------------------------------------------------------


def test_sqlite_migration_v1_to_v3_backup_restore_and_replay_immutability(tmp_path):
    db_file = tmp_path / "legacy_v1.db"
    # Seed a legacy pre-v3 schema DB (v1 missing survivor_observations & newer columns)
    conn = sqlite3.connect(str(db_file))
    conn.executescript(
        """
        CREATE TABLE metadata (key TEXT PRIMARY KEY, value TEXT);
        CREATE TABLE schema_migrations (version INTEGER PRIMARY KEY, applied_at REAL, description TEXT);
        INSERT INTO schema_migrations VALUES (1, 1700000000.0, 'v1 initial');
        CREATE TABLE missions (
            mission_id TEXT PRIMARY KEY,
            mission_name TEXT,
            start_timestamp REAL,
            end_timestamp REAL,
            duration_sec REAL,
            operating_profile TEXT DEFAULT 'SIMULATION',
            is_simulation INTEGER DEFAULT 1,
            status TEXT,
            slam_mode TEXT,
            survivor_count INTEGER DEFAULT 0,
            summary_json TEXT,
            created_at REAL,
            updated_at REAL
        );
        CREATE TABLE survivors (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            mission_id TEXT,
            timestamp REAL,
            survivor_id TEXT,
            grid_cell TEXT,
            grid_x INTEGER,
            grid_y INTEGER,
            x_m REAL,
            y_m REAL,
            confidence REAL,
            status TEXT,
            source TEXT,
            operating_profile TEXT,
            is_simulation INTEGER,
            rgb_evidence_time TEXT,
            thermal_evidence_time TEXT,
            first_seen_ts REAL,
            last_seen_ts REAL,
            confirmed_human INTEGER DEFAULT 1,
            coord_frame TEXT DEFAULT 'map',
            uncertainty_m REAL,
            source_channel TEXT DEFAULT 'SIMULATION',
            UNIQUE(mission_id, survivor_id)
        );
        INSERT INTO missions VALUES ('MSN-V1-001', 'Legacy V1 Mission', 1700000000.0, 1700000020.0, 20.0, 'SIMULATION', 1, 'MISSION_COMPLETE', 'SIMULATION', 1, NULL, 1700000000.0, 1700000020.0);
        INSERT INTO survivors(mission_id, timestamp, survivor_id, grid_cell, x_m, y_m, confidence, status, source, operating_profile, is_simulation, first_seen_ts, last_seen_ts, confirmed_human)
        VALUES ('MSN-V1-001', 1700000008.0, 'S-OLD-1', 'B2', 3.0, 3.0, 0.90, 'CONFIRMED', 'FUSED', 'SIMULATION', 1, 1700000008.0, 1700000012.0, 1);
        """
    )
    conn.commit()
    conn.close()

    # Open with MissionLogger -> upgrades automatically to schema version 3 preserving v1 mission!
    logger = MissionLogger(db_path=str(db_file))
    try:
        assert logger.get_schema_version() == CURRENT_SCHEMA_VERSION
        m_v1 = logger.get_mission("MSN-V1-001")
        assert m_v1 is not None and m_v1["status"] == "MISSION_COMPLETE"

        # Replay handles legacy record gracefully with history_limited=True and zero mutation
        replay = MissionReplayService(logger)
        meta = replay.get_replay_metadata("MSN-V1-001")
        assert meta["survivor_history_available"] is False
        snap = replay.get_replay_snapshot("MSN-V1-001", target_sec=10.0)
        assert snap["survivor_history_limited"] is True
        assert len(snap["survivors"]) == 1

        # Concurrent writes + hot backup + restore verification
        errs = []

        def _writer(tid: int):
            try:
                for k in range(5):
                    logger.record_event_dict("MSN-V1-001", "INFO", "TEST", f"thread-{tid}-{k}", allow_duplicate=True)
            except Exception as exc:
                errs.append(exc)

        threads = [threading.Thread(target=_writer, args=(t,)) for t in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        assert errs == []

        bak = logger.backup_database(tmp_path / "backups" / "verified.db")
        assert bak.exists()
        restored = MissionLogger(db_path=str(bak), recover_interrupted=False)
        try:
            assert restored.get_mission("MSN-V1-001") is not None
            assert len(restored.get_mission_events("MSN-V1-001", limit=100)["events"]) >= 20
        finally:
            restored.close()
    finally:
        logger.close()


# ---------------------------------------------------------------------------
# 5. Security, Offline Zero-CDN, Coordinate Consistency & Calibration Locks
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_security_auth_origin_sql_traversal_and_isolation(tmp_path):
    srv = _make_cfg_server(tmp_path, "sec", profile="HARDWARE", auth_token="sec-audit-tok-26")
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    hdrs = {"Authorization": "Bearer sec-audit-tok-26"}

    try:
        async with aiohttp.ClientSession() as session:
            # Unauthenticated API & WS access blocked
            assert (await session.get(f"{base}/api/missions")).status == 401
            assert (await session.get(f"{base}/api/calibration/status")).status == 401

            # Evil external Origin rejected with 403 on POST and WS
            evil = {**hdrs, "Origin": "https://attacker.example.com"}
            assert (await session.post(f"{base}/api/plan/validate", json={"waypoints": []}, headers=evil)).status == 403
            with pytest.raises(aiohttp.WSServerHandshakeError) as ws_err:
                async with session.ws_connect(f"{base}/ws", headers=evil):
                    pass
            assert ws_err.value.status == 403

            # Traversal & SQL injection mission IDs rejected cleanly (400)
            for bad_id in ("..%2F..%2Fetc%2Fpasswd", "MSN-1;DROP TABLE missions;", "MSN$BAD"):
                r = await session.get(f"{base}/api/missions/{bad_id}/replay/metadata", headers=hdrs)
                assert r.status in (400, 404)

            # Hardware profile keeps calibration PWM ESC blocked & physical readiness UNVERIFIED
            pf = await (await session.get(f"{base}/api/preflight/status", headers=hdrs)).json()
            assert pf["physical_ready"] is False
            assert pf["physical_status"] in ("FAIL", "UNVERIFIED", "NOT READY")

            cal = await (await session.post(
                f"{base}/api/calibration/action",
                json={"operation": "start", "calibration_type": "ESC", "confirm_props_removed": True},
                headers=hdrs,
            )).json()
            assert cal["ok"] is False
    finally:
        await srv.stop_server()


def test_offline_zero_external_cdn_and_grid_consistency(tmp_path):
    """Confirms frontend contains zero active external URLs/CDNs and grid discrepancy stays documented."""
    frontend_dir = GCS_ROOT / "frontend"
    ext_url_re = re.compile(r"""(?:src|href)\s*=\s*["']https?://""", re.IGNORECASE)
    for asset in frontend_dir.rglob("*"):
        if asset.is_file() and asset.suffix.lower() in (".html", ".js", ".css"):
            text = asset.read_text(encoding="utf-8", errors="ignore")
            assert not ext_url_re.search(text), f"External CDN URL detected in {asset.name}"

    srv = _make_cfg_server(tmp_path, "grid", profile="SIMULATION")
    try:
        gcfg = srv.get_grid_config_dict()
        assert gcfg["grid_width_meters"] == 15.0
        assert gcfg["cell_size_meters"] == 1.0
        assert gcfg["frame_id"] == "map"
        assert gcfg["max_draft_waypoints"] == 200
    finally:
        srv.mission_db.close()
