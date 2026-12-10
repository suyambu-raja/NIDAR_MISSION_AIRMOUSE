"""
Task 25 Regression Tests — NIDAR GCS Mission Recording, Historical Replay & Performance Analysis.
Covers:
- Replay service initialization & recorded mission loading
- Chronological ordering across telemetry, events, failsafes, survivors, comm stats, health, and maps
- Duplicate timestamps, missing historical datasets, and INCOMPLETE_INTERRUPTED missions
- Seeking forward/backward, exact vs interpolated display pose distinction, no duplicate survivors on repeated seeks
- Historical map snapshots vs FINAL MAP fallback & grid discrepancy documentation
- Survivor first-detection gating, thermal-only UNCONFIRMED separation, legacy history_limited detection
- Recorded telemetry (armed separation), comm interruptions, health isolation (no laptop psutil leakage), failsafe history
- Evidence-based performance metrics & formulas
- Read-only SQLite access & live-vs-replay isolation
- Replay API endpoints, validation, auth, and existing export compatibility
- Isolated Node.js DOM + canvas verification of GCSReplayManager + GCSMapRenderer + XSS resistance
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

from backend.replay_service import MissionReplayService, ReplayValidationError
from backend.server import GCSServer
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import CURRENT_SCHEMA_VERSION, MissionLogger


def _seed_rich_mission(db: MissionLogger, *, start_ts: float = 1700000000.0) -> str:
    mid = db.start_mission(
        mission_id="MSN-SIM-REPLAY-001",
        mission_name="Task25 Replay Audit Mission",
        operating_profile="SIMULATION",
        status="MISSION_COMPLETE",
        slam_mode="SIMULATION",
        start_timestamp=start_ts,
    )

    # Telemetry at t+0, t+2, t+4, t+4 (duplicate ts), t+8, t+12
    telem_pts = [
        (start_ts + 0.0, "GUIDED", False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0),
        (start_ts + 2.0, "AUTO", True, 2.0, 0.0, 2.5, 2.5, 1.5, 90.0, 96.0),
        (start_ts + 4.0, "AUTO", True, 5.0, 4.0, 3.5, 3.5, 2.5, 45.0, 93.0),
        (start_ts + 4.0, "AUTO", True, 5.0, 4.0, 3.6, 3.6, 2.5, 45.0, 93.0),  # duplicate timestamp
        (start_ts + 8.0, "AUTO", True, 5.0, 8.0, 4.2, 4.2, 1.0, 0.0, 88.0),
        (start_ts + 12.0, "LAND", False, 1.0, 8.0, 0.2, 0.2, 0.5, 180.0, 84.0),
    ]
    for ts, fmode, armed, xm, ym, zm, alt, spd, hdg, batt in telem_pts:
        ok = db.record_telemetry_dict(
            mid,
            {
                "timestamp": ts,
                "flight_mode": fmode,
                "armed": armed,
                "x": xm,
                "y": ym,
                "z": zm,
                "altitude": alt,
                "velocity": spd,
                "heading": hdg,
                "roll": 1.0,
                "pitch": -0.5,
                "yaw": hdg,
                "battery_v": 22.8,
                "battery_pct": batt,
                "battery_a": 12.0,
                "grid_cell": "A1",
            },
            operating_profile="SIMULATION",
            is_simulation=True,
            force=True,
        )
        assert ok is True

    # Mission events
    db.record_event_dict(mid, "INFO", "MISSION", "Mission started", timestamp=start_ts + 0.5, allow_duplicate=True)
    db.record_event_dict(mid, "WARNING", "COMM", "Link jitter observed", timestamp=start_ts + 5.0, allow_duplicate=True)
    db.record_event_dict(mid, "INFO", "MISSION", "Landing complete", timestamp=start_ts + 12.0, allow_duplicate=True)

    # Survivors: confirmed S1 first seen at t+6, updated to CONFIRMED at t+7; thermal candidate T1 at t+9
    db.upsert_survivor(
        mid,
        {
            "survivor_id": "SURV-SIM-01",
            "status": "VERIFYING",
            "source": "FUSED",
            "confidence": 0.65,
            "local_x": 6.0,
            "local_y": 7.0,
            "grid_x": 2,
            "grid_y": 2,
            "grid_cell": "C3",
            "coord_frame": "map",
            "uncertainty_m": 0.8,
            "first_seen_ts": start_ts + 6.0,
            "last_seen_ts": start_ts + 6.0,
            "timestamp": start_ts + 6.0,
        },
        operating_profile="SIMULATION",
        is_simulation=True,
    )
    # Override survivor_observations timestamp to align cleanly with t+6 & t+7
    with db._lock:
        with db._conn:
            db._conn.execute(
                "UPDATE survivor_observations SET timestamp = ? WHERE mission_id = ? AND survivor_id = ?",
                (start_ts + 6.0, mid, "SURV-SIM-01"),
            )

    db.upsert_survivor(
        mid,
        {
            "survivor_id": "SURV-SIM-01",
            "status": "CONFIRMED",
            "source": "FUSED",
            "confidence": 0.92,
            "local_x": 6.1,
            "local_y": 7.1,
            "grid_x": 2,
            "grid_y": 2,
            "grid_cell": "C3",
            "coord_frame": "map",
            "uncertainty_m": 0.4,
            "first_seen_ts": start_ts + 6.0,
            "last_seen_ts": start_ts + 7.0,
            "timestamp": start_ts + 7.0,
        },
        operating_profile="SIMULATION",
        is_simulation=True,
    )
    db.upsert_survivor(
        mid,
        {
            "survivor_id": "THERM-CAND-01",
            "status": "UNCONFIRMED",
            "source": "THERMAL",
            "confidence": 0.45,
            "local_x": 3.0,
            "local_y": 3.0,
            "grid_x": 1,
            "grid_y": 1,
            "grid_cell": "B2",
            "coord_frame": "map",
            "uncertainty_m": 1.5,
            "first_seen_ts": start_ts + 9.0,
            "last_seen_ts": start_ts + 9.0,
            "timestamp": start_ts + 9.0,
        },
        operating_profile="SIMULATION",
        is_simulation=True,
    )
    # Normalize deterministic observation timestamps in DB for exact chronological testing
    with db._lock:
        with db._conn:
            db._conn.execute(
                "UPDATE survivor_observations SET timestamp = ? WHERE mission_id = ? AND survivor_id = 'SURV-SIM-01' AND status = 'CONFIRMED'",
                (start_ts + 7.0, mid),
            )
            db._conn.execute(
                "UPDATE survivor_observations SET timestamp = ? WHERE mission_id = ? AND survivor_id = 'THERM-CAND-01'",
                (start_ts + 9.0, mid),
            )
            db._conn.execute(
                "UPDATE survivors SET timestamp = ? WHERE mission_id = ? AND survivor_id = 'SURV-SIM-01'",
                (start_ts + 7.0, mid),
            )
            db._conn.execute(
                "UPDATE survivors SET timestamp = ? WHERE mission_id = ? AND survivor_id = 'THERM-CAND-01'",
                (start_ts + 9.0, mid),
            )

    # Comm stats (including a disconnection/interruption at t+5 and reconnect at t+8)
    db.record_comm_stats(
        mid,
        {
            "connected": True,
            "link_state": "CONNECTED",
            "packet_loss_pct": 1.0,
            "latency_ms": 25.0,
            "packets_received": 40,
            "packets_lost": 1,
            "dropped_packets": 0,
            "transport_mode": "VIRTUAL",
            "is_virtual": True,
        },
        force=True,
    )
    db.record_comm_stats(
        mid,
        {
            "connected": False,
            "link_state": "DISCONNECTED",
            "packet_loss_pct": 100.0,
            "latency_ms": None,
            "packets_received": 40,
            "packets_lost": 10,
            "dropped_packets": 2,
            "transport_mode": "VIRTUAL",
            "is_virtual": True,
            "last_error": "Simulated RF blackout",
        },
        force=True,
    )
    db.record_comm_stats(
        mid,
        {
            "connected": True,
            "link_state": "CONNECTED",
            "packet_loss_pct": 2.0,
            "latency_ms": 30.0,
            "packets_received": 80,
            "packets_lost": 10,
            "dropped_packets": 2,
            "transport_mode": "VIRTUAL",
            "is_virtual": True,
        },
        force=True,
    )
    with db._lock:
        with db._conn:
            rows = db._conn.execute("SELECT id FROM comm_stats WHERE mission_id = ? ORDER BY id ASC", (mid,)).fetchall()
            for idx, offset in enumerate([1.0, 5.0, 8.5]):
                db._conn.execute("UPDATE comm_stats SET timestamp = ? WHERE id = ?", (start_ts + offset, rows[idx]["id"]))

    # System health records (recorded onboard/mock source, distinct from live laptop psutil)
    db.record_system_health(
        mid,
        {
            "operating_profile": "SIMULATION",
            "hardware_available": False,
            "subsystems": {"raspberry_pi": {"status": "SIMULATED", "cpu_pct": 33.0}},
        },
        force=True,
    )
    with db._lock:
        with db._conn:
            db._conn.execute(
                "UPDATE system_health_records SET timestamp = ? WHERE mission_id = ?",
                (start_ts + 2.0, mid),
            )

    # Failsafe event at t+5.5
    db.record_failsafe_event(
        mid,
        "COMM_LOSS",
        "WARNING",
        "HOVER_ALERT_ONLY",
        details={"source": "RF_MONITOR", "message": "Simulated RF drop > 2s"},
    )
    with db._lock:
        with db._conn:
            db._conn.execute(
                "UPDATE failsafe_events SET timestamp = ? WHERE mission_id = ?",
                (start_ts + 5.5, mid),
            )

    # Occupancy maps: early snapshot at t+3, final snapshot at t+12
    db.save_occupancy_map(
        mid,
        {
            "width": 400,
            "height": 400,
            "resolution": 0.05,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "slam_mode": "SIMULATION",
            "occupied_cells": [[10, 10], [11, 10]],
            "free_cells": [[0, 0], [1, 0], [2, 0], [3, 0]],
            "explored_bounds": {"min_x": 0.0, "max_x": 6.0},
        },
        is_final=False,
    )
    db.save_occupancy_map(
        mid,
        {
            "width": 400,
            "height": 400,
            "resolution": 0.05,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "slam_mode": "SIMULATION",
            "occupied_cells": [[10, 10], [11, 10], [20, 20]],
            "free_cells": [[0, 0], [1, 0], [2, 0], [3, 0], [4, 0], [5, 0], [6, 0], [7, 0]],
            "explored_bounds": {"min_x": 0.0, "max_x": 10.0},
        },
        is_final=True,
    )
    with db._lock:
        with db._conn:
            m_rows = db._conn.execute(
                "SELECT id FROM occupancy_maps WHERE mission_id = ? ORDER BY id ASC",
                (mid,),
            ).fetchall()
            db._conn.execute("UPDATE occupancy_maps SET timestamp = ? WHERE id = ?", (start_ts + 3.0, m_rows[0]["id"]))
            db._conn.execute("UPDATE occupancy_maps SET timestamp = ? WHERE id = ?", (start_ts + 12.0, m_rows[1]["id"]))

    db.update_mission_status(mid, "MISSION_COMPLETE", end_timestamp=start_ts + 12.0, duration_sec=12.0)
    db.finalize_mission_summary(mid, final_status="MISSION_COMPLETE", end_timestamp=start_ts + 12.0)
    return mid


def test_task25_replay_service_timeline_seeking_and_metrics(tmp_path):
    db = MissionLogger(db_path=str(tmp_path / "replay_test.db"), telemetry_min_interval_sec=0.0, event_dedup_window_sec=0.0)
    try:
        assert db.get_schema_version() == CURRENT_SCHEMA_VERSION
        start_ts = 1700000000.0
        mid = _seed_rich_mission(db, start_ts=start_ts)
        summary_before = copy.deepcopy(db.get_mission(mid))

        svc = MissionReplayService(db)
        meta = svc.get_replay_metadata(mid)
        assert meta is not None
        assert meta["replay_mode"] == "HISTORICAL_REPLAY"
        assert meta["read_only"] is True
        assert meta["original_operating_profile"] == "SIMULATION"
        assert meta["is_simulation"] is True
        assert meta["duration_sec"] == 12.0
        assert meta["supported_speeds"] == [0.5, 1.0, 2.0, 4.0, 8.0]
        assert meta["map_mode"] == "EVOLVING_SNAPSHOTS"
        assert meta["survivor_history_available"] is True

        # Performance metrics verification from exact recorded inputs:
        # Distance: (0,0)->(2,0)=2, ->(5,4)=5, ->(5,4)=0, ->(5,8)=4, ->(1,8)=4 => total = 15.0 m
        pm = meta["performance_metrics"]
        assert pm["recorded_distance_traveled_m"] == 15.0
        assert pm["max_altitude_m"] == 4.2
        assert pm["min_battery_pct"] == 84.0
        assert pm["confirmed_survivor_count"] == 1
        assert pm["unconfirmed_observation_count"] == 1
        assert pm["time_to_first_confirmed_survivor_sec"] == 6.0  # first_seen_ts - start_timestamp
        assert pm["comm_interruptions"] == 1
        assert pm["failsafe_count"] == 1
        assert pm["physical_performance_verified"] is False
        assert "formulas" in pm and "total_duration_sec" in pm["formulas"]

        # Chronological timeline preserves duplicate timestamp stably
        tl = svc.get_replay_timeline(mid)
        assert tl["telemetry_total_in_range"] == 6
        ts_list = [p["elapsed_sec"] for p in tl["telemetry"]]
        assert ts_list == sorted(ts_list)
        assert ts_list.count(4.0) == 2

        # Snapshot BEFORE first survivor detection (t=3.5s) -> NO survivors yet, early map shown
        snap_early = svc.get_replay_snapshot(mid, target_sec=3.5, interpolate=False)
        assert snap_early["survivors"] == []
        assert snap_early["map_label"] == "HISTORICAL SNAPSHOT"
        assert len(snap_early["occupancy_map"]["free_cells"]) == 4
        assert snap_early["display_position_interpolated"] is False
        assert snap_early["telemetry"]["x_m"] == 2.0
        assert snap_early["telemetry"]["recorded_armed"] is True

        # Interpolated pose at t=3.0s between (2,0) at t=2 and (5,4) at t=4 => midpoint (3.5, 2.0)
        snap_interp = svc.get_replay_snapshot(mid, target_sec=3.0, interpolate=True)
        assert snap_interp["display_position_interpolated"] is True
        assert abs(snap_interp["display_pose"]["x"] - 3.5) < 1e-6
        assert abs(snap_interp["display_pose"]["y"] - 2.0) < 1e-6

        # Snapshot at t=6.2s -> SURV-SIM-01 is visible as VERIFYING, not yet CONFIRMED (confirmed at t=7.0), THERM-CAND-01 hidden!
        snap_mid = svc.get_replay_snapshot(mid, target_sec=6.2, interpolate=False)
        assert len(snap_mid["survivors"]) == 1
        assert snap_mid["survivors"][0]["survivor_id"] == "SURV-SIM-01"
        assert snap_mid["survivors"][0]["status"] == "VERIFYING"
        assert snap_mid["comm_status"]["link_state"] == "DISCONNECTED"
        assert len(snap_mid["failsafes"]) == 1

        # Snapshot at t=10.0s -> SURV-SIM-01 CONFIRMED + THERM-CAND-01 UNCONFIRMED (not merged/duplicated)
        snap_late = svc.get_replay_snapshot(mid, target_sec=10.0, interpolate=False)
        assert len(snap_late["survivors"]) == 2
        s1 = [s for s in snap_late["survivors"] if s["survivor_id"] == "SURV-SIM-01"][0]
        t1 = [s for s in snap_late["survivors"] if s["survivor_id"] == "THERM-CAND-01"][0]
        assert s1["status"] == "CONFIRMED" and s1["confirmed_human"] is True
        assert t1["status"] == "UNCONFIRMED" and t1["confirmed_human"] is False

        # Seeking backward returns cleanly to t=1.0s without lingering late survivors
        snap_back = svc.get_replay_snapshot(mid, target_sec=1.0, interpolate=False)
        assert snap_back["survivors"] == []
        assert snap_back["occupancy_map"] is None
        assert snap_back["map_label"] == "UNAVAILABLE"

        # Events chronological endpoint & kind coverage
        ev = svc.get_replay_events(mid)
        assert ev["total"] >= 6  # 3 events + 1 failsafe + survivor observations
        assert ev["events"] == sorted(ev["events"], key=lambda x: x["timestamp"])

        # Original SQLite mission summary & record remain completely untouched after replay reads
        summary_after = db.get_mission(mid)
        assert summary_after == summary_before
    finally:
        db.close()


def test_task25_interrupted_mission_missing_data_and_final_map_only(tmp_path):
    db = MissionLogger(db_path=str(tmp_path / "replay_incomplete.db"))
    try:
        start_ts = 1700010000.0
        mid = db.start_mission(
            mission_id="MSN-HW-PARTIAL-01",
            mission_name="Interrupted Empty Telemetry Hardware Run",
            operating_profile="HARDWARE",
            status="EXPLORING",
            slam_mode="ROS2",
            start_timestamp=start_ts,
        )
        # Legacy-like survivor without survivor_observations history (simulate pre-v3 record)
        db.upsert_survivor(
            mid,
            {
                "survivor_id": "SURV-HW-09",
                "status": "CONFIRMED",
                "source": "FUSED",
                "confidence": 0.88,
                "local_x": 4.0,
                "local_y": 5.0,
                "first_seen_ts": start_ts + 4.0,
                "last_seen_ts": start_ts + 4.0,
            },
            operating_profile="HARDWARE",
            is_simulation=False,
        )
        with db._lock:
            with db._conn:
                db._conn.execute("DELETE FROM survivor_observations WHERE mission_id = ?", (mid,))
                db._conn.execute("UPDATE missions SET updated_at = ? WHERE mission_id = ?", (start_ts + 15.0, mid))

        # Final map ONLY
        db.save_occupancy_map(
            mid,
            {
                "width": 400,
                "height": 400,
                "resolution": 0.05,
                "occupied_cells": [[1, 1]],
                "free_cells": [[0, 0]],
            },
            is_final=True,
        )

        # Simulate unexpected restart recovery -> INCOMPLETE_INTERRUPTED
        recovered = db.recover_interrupted_sessions()
        assert recovered == 1

        svc = MissionReplayService(db)
        meta = svc.get_replay_metadata(mid)
        assert meta["mission"]["status"] == "INCOMPLETE_INTERRUPTED"
        assert meta["original_operating_profile"] == "HARDWARE"
        assert meta["is_simulation"] is False
        assert meta["map_mode"] == "FINAL_MAP_ONLY"
        assert meta["survivor_history_available"] is False

        # Missing telemetry yields None (rendered UNAVAILABLE, never fabricated)
        pm = meta["performance_metrics"]
        assert pm["recorded_distance_traveled_m"] is None
        assert pm["max_altitude_m"] is None
        assert pm["avg_speed_mps"] is None
        assert pm["min_battery_pct"] is None

        snap = svc.get_replay_snapshot(mid, target_sec=5.0)
        assert snap["telemetry"] is None
        assert snap["system_health"] is None  # no laptop psutil fallback
        assert snap["map_label"] == "UNAVAILABLE AT TIMESTAMP (FINAL MAP SAVED)"
        assert snap["final_map_fallback"] is not None
        assert snap["survivor_history_limited"] is True
        assert len(snap["survivors"]) == 1
        assert snap["survivors"][0]["survivor_id"] == "SURV-HW-09"

        snap_end = svc.get_replay_snapshot(mid, target_sec=meta["duration_sec"])
        assert snap_end["map_label"] == "FINAL MAP"
        assert snap_end["occupancy_map"] is not None
    finally:
        db.close()


def test_task25_replay_http_api_validation_auth_and_export_compatibility(tmp_path):
    async def _run():
        srv = GCSServer(host="127.0.0.1", port=0, db_path=str(tmp_path / "api_replay.db"))
        db = srv.mission_db
        db.telemetry_min_interval_sec = 0.0
        db.event_dedup_window_sec = 0.0
        mid = _seed_rich_mission(db, start_ts=1700005000.0)
        srv.auth_token = "replay-secret-token"

        runner = aiohttp.web.AppRunner(srv.app)
        await runner.setup()
        site = aiohttp.web.TCPSite(runner, "127.0.0.1", 0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        base = f"http://127.0.0.1:{port}"
        headers = {"Authorization": "Bearer replay-secret-token"}

        try:
            async with aiohttp.ClientSession() as session:
                # 1. Auth enforcement: missing token -> 401
                r_unauth = await session.get(f"{base}/api/missions/{mid}/replay/metadata")
                assert r_unauth.status == 401

                # 2. Invalid mission_id / path traversal -> 400
                r_bad_id = await session.get(f"{base}/api/missions/..bad..id/replay/metadata", headers=headers)
                assert r_bad_id.status == 400

                # 3. Unknown mission -> 404
                r_404 = await session.get(f"{base}/api/missions/MSN-DOES-NOT-EXIST/replay/metadata", headers=headers)
                assert r_404.status == 404

                # 4. Metadata OK
                r_meta = await session.get(f"{base}/api/missions/{mid}/replay/metadata", headers=headers)
                assert r_meta.status == 200
                meta = await r_meta.json()
                assert meta["replay_mode"] == "HISTORICAL_REPLAY"
                assert meta["performance_metrics"]["confirmed_survivor_count"] == 1

                # 5. Timeline & Events bounded pagination + invalid time ranges rejected (400)
                r_tl = await session.get(f"{base}/api/missions/{mid}/replay/timeline?start_sec=0&end_sec=10&limit=50", headers=headers)
                assert r_tl.status == 200
                tl = await r_tl.json()
                assert tl["telemetry_total_in_range"] >= 4

                r_bad_range = await session.get(f"{base}/api/missions/{mid}/replay/timeline?start_sec=10&end_sec=2", headers=headers)
                assert r_bad_range.status == 400

                r_bad_snap = await session.get(f"{base}/api/missions/{mid}/replay/snapshot?t=-5", headers=headers)
                assert r_bad_snap.status == 400

                r_bad_float = await session.get(f"{base}/api/missions/{mid}/replay/snapshot?t=NaN", headers=headers)
                assert r_bad_float.status == 400

                r_snap = await session.get(f"{base}/api/missions/{mid}/replay/snapshot?t=7.5&interpolate=true", headers=headers)
                assert r_snap.status == 200
                snap = await r_snap.json()
                assert snap["replay_mode"] == "HISTORICAL_REPLAY"
                assert snap["read_only"] is True
                assert len(snap["survivors"]) == 1

                r_ev = await session.get(f"{base}/api/missions/{mid}/replay/events?limit=10&offset=0", headers=headers)
                assert r_ev.status == 200
                ev_data = await r_ev.json()
                assert len(ev_data["events"]) >= 1

                # 6. Export compatibility preserved (JSON, CSV, map, summary) + replay_compatible flag
                r_exp_json = await session.get(f"{base}/api/missions/{mid}/export?format=json", headers=headers)
                assert r_exp_json.status == 200
                bundle = json.loads(await r_exp_json.text())
                assert bundle["replay_compatible"] is True
                assert bundle["mission"]["operating_profile"] == "SIMULATION"

                r_exp_csv = await session.get(f"{base}/api/missions/{mid}/export?format=csv", headers=headers)
                assert r_exp_csv.status == 200
                assert "MISSION SUMMARY" in await r_exp_csv.text()
        finally:
            await runner.cleanup()
            db.close()

    asyncio.run(_run())


def test_task25_frontend_replay_dom_isolation_and_xss_protection():
    node_script = r"""
const fs = require('fs');
const vm = require('vm');
const assert = require('assert');

const mapSrc = fs.readFileSync(process.env.MAP_PATH, 'utf8');
const replaySrc = fs.readFileSync(process.env.REPLAY_PATH, 'utf8');

function makeElement(id) {
  const el = {
    id,
    tagName: 'DIV',
    className: '',
    disabled: false,
    hidden: false,
    value: '',
    min: '0',
    max: '0',
    step: '0.1',
    style: {},
    children: [],
    listeners: {},
    dataset: {},
    _text: '',
    classList: {
      _set: new Set(),
      add(...c) { c.forEach(x => this._set.add(x)); },
      remove(...c) { c.forEach(x => this._set.delete(x)); },
      contains(c) { return this._set.has(c); },
      toggle(c, f) { if (f === undefined ? !this._set.has(c) : f) this._set.add(c); else this._set.delete(c); },
    },
    get textContent() {
      if (this.children.length > 0) return this._text + this.children.map(c => c.textContent).join(' ');
      return this._text;
    },
    set textContent(v) { this.children = []; this._text = String(v == null ? '' : v); },
    get innerHTML() { return ''; },
    set innerHTML(v) {
      if (String(v).trim() !== '') throw new Error('Unsafe non-empty innerHTML assignment forbidden in replay UI: ' + v);
      this.children = [];
      this._text = '';
    },
    appendChild(c) { this.children.push(c); return c; },
    addEventListener(evt, fn) { (this.listeners[evt] = this.listeners[evt] || []).push(fn); },
    click() { (this.listeners.click || []).forEach(fn => fn({ target: el })); },
    getContext() {
      const grad = { addColorStop(){} };
      return {
        save(){}, restore(){}, clearRect(){}, fillRect(){}, strokeRect(){}, beginPath(){},
        closePath(){}, moveTo(){}, lineTo(){}, arc(){}, ellipse(){}, quadraticCurveTo(){},
        bezierCurveTo(){}, clip(){}, drawImage(){}, fill(){}, stroke(){}, translate(){},
        scale(){}, rotate(){}, fillText(){}, setLineDash(){},
        createRadialGradient(){ return grad; }, createLinearGradient(){ return grad; },
        createPattern(){ return {}; }, measureText(){ return { width: 10 }; },
      };
    },
    getBoundingClientRect() { return { left: 0, top: 0, width: 400, height: 300 }; },
    parentElement: { clientWidth: 400, clientHeight: 300 },
  };
  return el;
}

const byId = new Map();
[
  'nav-canvas', 'history-replay-panel', 'replay-map-banner', 'replay-origin-profile-badge',
  'replay-mission-title', 'replay-limitations-banner', 'replay-time-readout',
  'replay-state-badge', 'replay-pose-kind', 'replay-scrubber', 'replay-event-markers',
  'replay-speed-select', 'chk-replay-interpolate', 'replay-telemetry-grid',
  'replay-metrics-grid', 'replay-survivors-list', 'replay-comm-failsafe-box',
  'replay-mission-state-lbl', 'replay-map-label-lbl',
  'btn-replay-play', 'btn-replay-pause', 'btn-replay-stop', 'btn-replay-restart',
  'btn-replay-back', 'btn-replay-fwd', 'btn-replay-prev-evt', 'btn-replay-next-evt',
  'btn-replay-exit'
].forEach(id => byId.set(id, makeElement(id)));

const xss = '<img src=x onerror=alert(1337)>';
const mockSnap = (sec) => ({
  replay_mode: 'HISTORICAL_REPLAY',
  original_operating_profile: 'SIMULATION',
  target_sec: sec,
  duration_sec: 15.0,
  recorded_mission_state: 'SEARCHING',
  display_pose: { x: 9.5, y: 8.5, heading: 90.0, interpolated: true },
  display_position_interpolated: true,
  trajectory_points: [[0, 0], [9.5, 8.5]],
  telemetry: {
    altitude_m: 3.5, speed_mps: 2.0, battery_v: 22.8, battery_pct: 90.0,
    flight_mode: 'AUTO', recorded_armed: true, heading_deg: 90.0,
    x_m: 9.5, y_m: 8.5, z_m: 3.5
  },
  survivors: sec >= 6.0 ? [
    { survivor_id: 'SURV-HIST-1', status: 'CONFIRMED', source: xss, confidence: 0.91, local_x: 9.0, local_y: 8.0, grid_cell: 'C3', first_seen_ts: 1700000006, last_seen_ts: 1700000006 }
  ] : [],
  survivor_history_limited: false,
  map_label: 'FINAL MAP',
  occupancy_map: { resolution: 0.05, origin_x: 0, origin_y: 0, occupied_cells: [[1, 1]], free_cells: [[0, 0]] },
  comm_status: { link_state: 'DISCONNECTED', packet_loss_pct: 100.0, latency_ms: null, packets_received: 40, dropped_packets: 2, last_error: xss },
  failsafes: [{ failsafe_type: xss, severity: 'WARNING', action_taken: 'HOLD', details: { message: xss } }],
  events: [{ elapsed_sec: 6.0, kind: 'SURVIVOR', category: 'SURVIVOR', message: xss }],
});

const fetchMock = async (url) => {
  if (url.includes('/replay/metadata')) {
    return {
      ok: true,
      async json() {
        return {
          mission_id: 'MSN-SIM-99',
          original_operating_profile: 'SIMULATION',
          is_simulation: true,
          duration_sec: 15.0,
          mission: { status: 'MISSION_COMPLETE' },
          performance_metrics: {
            total_duration_sec: 15.0,
            recorded_distance_traveled_m: 15.0,
            max_altitude_m: 4.2,
            avg_speed_mps: 1.25,
            min_battery_pct: 84.0,
            confirmed_survivor_count: 1,
            unconfirmed_observation_count: 1,
            time_to_first_confirmed_survivor_sec: 6.0,
            comm_interruptions: 1,
            failsafe_count: 1,
            explored_area_m2: 12.5,
            explored_area_pct: 3.1,
          },
          limitations: ['Final map only'],
        };
      },
    };
  }
  if (url.includes('/replay/events')) {
    return {
      ok: true,
      async json() {
        return { events: [{ elapsed_sec: 2.0, kind: 'EVENT', category: 'TAKEOFF', message: 'Takeoff' }, { elapsed_sec: 6.0, kind: 'SURVIVOR', category: 'SURVIVOR', message: xss }] };
      },
    };
  }
  if (url.includes('/replay/snapshot')) {
    const m = url.match(/t=([^&]+)/);
    const sec = m ? parseFloat(decodeURIComponent(m[1])) : 0.0;
    return { ok: true, async json() { return mockSnap(sec); } };
  }
  return { ok: false };
};

const sandbox = {
  console, Math, Date, Set, Map, JSON, Number, String, Boolean, Array, Object, RegExp, URLSearchParams,
  requestAnimationFrame() { return 0; }, setInterval() { return 1; }, clearInterval() {},
  setTimeout() { return 0; }, clearTimeout() {},
  fetch: fetchMock,
  document: {
    getElementById(id) { return byId.get(id) || null; },
    createElement(tag) { const e = makeElement(tag + '_dyn'); e.tagName = tag.toUpperCase(); return e; },
    querySelectorAll() { return []; },
  },
  window: { location: { pathname: '/data', hash: '', search: '' }, _gcsAuthToken: 'tok', devicePixelRatio: 1, addEventListener() {}, removeEventListener() {}, fetch: fetchMock },
};
sandbox.window.document = sandbox.document;
vm.createContext(sandbox);
vm.runInContext(mapSrc, sandbox);
vm.runInContext(replaySrc, sandbox);

(async () => {
  const mapRenderer = new sandbox.window.GCSMapRenderer('nav-canvas');
  // Seed live mission state before entering replay
  mapRenderer.updateDronePose(1.23, 4.56, 0.5);
  mapRenderer.addSurvivor({ id: 'LIVE-SURV-99', x_m: 1.5, y_m: 1.5, status: 'CONFIRMED', confidence: 0.99 });

  const replayMgr = new sandbox.window.GCSReplayManager(mapRenderer);
  await replayMgr.openMission('MSN-SIM-99');
  assert.strictEqual(mapRenderer.replayMode, true);
  // Step forward to t=6.0 event so survivor & XSS payloads render
  await replayMgr.stepNextEvent(); // t=2.0
  await replayMgr.stepNextEvent(); // t=6.0

  // Assert XSS payloads escaped cleanly into textContent & map label populated
  assert(byId.get('replay-survivors-list').textContent.includes(xss));
  assert(byId.get('replay-comm-failsafe-box').textContent.includes(xss));
  assert(byId.get('replay-map-label-lbl').textContent.includes('FINAL MAP'));

  // Seeking backward hides survivor before first_seen_ts without duplicating anything
  await replayMgr.stepPreviousEvent(); // back to t=2.0
  assert(!byId.get('replay-survivors-list').textContent.includes('SURV-HIST-1'));

  // Live drone coordinates & live survivor MUST remain completely intact during & after replay exit!
  assert.strictEqual(mapRenderer.droneX, 1.23);
  assert.strictEqual(mapRenderer.droneY, 4.56);
  assert.strictEqual(mapRenderer.survivors.has('LIVE-SURV-99'), true);
  assert.strictEqual(mapRenderer.survivors.has('SURV-HIST-1'), false);

  replayMgr.exitReplay();
  assert.strictEqual(mapRenderer.replayMode, false);
  assert.strictEqual(mapRenderer.droneX, 1.23);
  assert.strictEqual(mapRenderer.survivors.has('LIVE-SURV-99'), true);
})().catch(err => {
  console.error(err);
  process.exit(1);
});
"""
    proc = subprocess.run(
        ["node", "-"],
        input=node_script,
        text=True,
        capture_output=True,
        timeout=20,
        env={
            **os.environ,
            "MAP_PATH": str(GCS_ROOT / "frontend" / "js" / "map_renderer.js"),
            "REPLAY_PATH": str(GCS_ROOT / "frontend" / "js" / "replay_manager.js"),
        },
    )
    assert proc.returncode == 0, f"Node replay DOM test failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
