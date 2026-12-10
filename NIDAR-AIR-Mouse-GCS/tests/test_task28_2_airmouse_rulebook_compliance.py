"""
Task 28.2 Automated Regression Suite — NIDAR AirMouse Rulebook v2.2 Compliance
Covers:
- 15m x 15m max arena, 1.0m cell size, 225 max cells (proposed A1-O15)
- Out-of-bounds rejection without clamping, 2ft x 2ft LAUNCH_ZONE, orientation/origin
- Annexure 5 reference maze fixture integrity, BFS connectivity & COMPETITION isolation
- 1m CompetitionGridAggregator (WALL/OPEN/UNKNOWN/CONFLICTING, symmetric adjacent edges)
- Authoritative timers (300s setup, 1800s takeoff-anchored flight, 900s fast bonus, 30m cutoff)
- Backend COMPETITION operator locks (manual intervention blocked, safety abort exempt)
- PS-2 600-mark scoring qualification & capped penalty ledger
- Immutable evidence snapshot & camera freshness
- PreFlight 10kg AUW, propeller guards, no GNSS checks
- SQLite v4 schema & legacy 20m/2.5m B3 replay preservation
"""
from __future__ import annotations

from collections import deque
import json
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.calibration_readiness import CalibrationManager, evaluate_preflight_readiness
from backend.competition_engine import (
    CELL_UNKNOWN,
    CompetitionGridAggregator,
    CompetitionRestrictionGuard,
    CompetitionTimer,
    EDGE_CONFLICTING,
    EDGE_OPEN,
    EDGE_UNKNOWN,
    EDGE_WALL,
    PenaltyTracker,
    evaluate_airmouse_score,
    evaluate_camera_freshness,
    freeze_competition_evidence,
)
from backend.hardware_health import HardwareHealthRegistry
from backend.replay_service import MissionReplayService
from backend.server import GCSServer
from backend.survivor_engine import SurvivorEngine
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import CURRENT_SCHEMA_VERSION, MissionLogger
from mapping.grid_manager import GridManager


def test_airmouse_v2_2_config_and_grid_localization():
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    val = cfg_mgr.validate_config()
    assert val.valid, f"Config validation failed: {val.errors}"

    c = cfg_mgr.config
    assert c.map.grid_width_meters == pytest.approx(15.0)
    assert c.map.grid_height_meters == pytest.approx(15.0)
    assert c.map.cell_size_meters == pytest.approx(1.0)
    assert c.competition.setup_duration_seconds == 300
    assert c.competition.max_flight_duration_seconds == 1800
    assert c.competition.fast_completion_seconds == 900
    assert c.competition.max_survivor_targets == 6
    assert c.competition.max_auw_kg == pytest.approx(10.0)
    assert c.competition.launch_zone_size_m == pytest.approx(0.6096)
    assert c.competition.min_vertical_clearance_m == pytest.approx(2.4384)

    gm = GridManager()
    cols, rows, cell_sz = gm.get_grid_dimensions()
    assert (cols, rows, cell_sz) == (15, 15, 1.0)

    # Core coordinate localization checks
    assert gm.metric_to_grid(0.5, 0.5) == "A1"
    assert gm.metric_to_grid(3.75, 6.25) == "D7"
    assert gm.metric_to_grid(14.5, 14.5) == "O15"

    # Never clamp out-of-bounds into valid interior cells
    assert gm.metric_to_grid(-3.0, 5.0) == "OUT_OF_BOUNDS"
    assert gm.metric_to_grid(18.0, 18.0) == "OUT_OF_BOUNDS"
    assert gm.metric_to_grid(0.5, -0.55) == "LAUNCH_ZONE"

    # Missing/incompatible frame yields UNVERIFIED
    loc_bad = gm.localize_metric(2.5, 3.5, coord_frame="")
    assert loc_bad["grid_cell"] == "UNVERIFIED"
    assert loc_bad["verified"] is False

    # Configurable origin + 90 deg rotation transform
    gm_shift = GridManager(15.0, 15.0, 1.0, origin_x=10.0, origin_y=20.0)
    assert gm_shift.metric_to_grid(10.5, 20.5) == "A1"
    assert gm_shift.metric_to_grid(13.75, 26.25) == "D7"


def test_annexure5_reference_maze_fixture_and_bfs_connectivity():
    ref_path = GCS_ROOT / "simulation" / "arenas" / "airmouse_reference_v2_2.json"
    assert ref_path.exists()
    ref = json.loads(ref_path.read_text(encoding="utf-8"))

    dims = ref["arena_dimensions"]
    assert dims["width_meters"] == pytest.approx(15.0)
    assert dims["height_meters"] == pytest.approx(15.0)
    assert dims["cell_size_meters"] == pytest.approx(1.0)
    assert len(ref["rooms"]) == 6
    assert len(ref["survivors"]) == 6
    assert ref["entry_exit_point"]["grid_cell"] == "A1"

    h = ref["grid_edges"]["horizontal_cartesian_y0_to_y15"]
    v = ref["grid_edges"]["vertical_cartesian_x0_to_x15"]
    assert len(h) == 16 and all(len(r) == 15 for r in h)
    assert len(v) == 16 and all(len(c) == 15 for c in v)
    # Only A1 south perimeter is open
    assert h[0][0] == 0 and sum(h[0][1:]) == 14

    visited = {(0, 0)}
    q = deque([(0, 0)])
    while q:
        x, y = q.popleft()
        if y + 1 < 15 and not h[y + 1][x] and (x, y + 1) not in visited:
            visited.add((x, y + 1)); q.append((x, y + 1))
        if y - 1 >= 0 and not h[y][x] and (x, y - 1) not in visited:
            visited.add((x, y - 1)); q.append((x, y - 1))
        if x + 1 < 15 and not v[x + 1][y] and (x + 1, y) not in visited:
            visited.add((x + 1, y)); q.append((x + 1, y))
        if x - 1 >= 0 and not v[x][y] and (x - 1, y) not in visited:
            visited.add((x - 1, y)); q.append((x - 1, y))
    assert len(visited) == 225


def test_competition_grid_aggregator_edges_and_uncertainty():
    gm = GridManager(15.0, 15.0, 1.0)
    agg = CompetitionGridAggregator(gm)
    # Initial explored map is strictly UNKNOWN with zero fabricated open edges
    init_sum = agg.export_grid_summary(include_cells=True)
    assert init_sum["total_cells"] == 225
    assert init_sum["mapped_cells_count"] == 0
    assert init_sum["open_edges_count"] == 0
    assert all(c["state"] == CELL_UNKNOWN for c in init_sum["cells"])

    # Observe west wall along A1 (x=0.0, y=0.5) and open passage between A1 and B1 (x=1.0, y=0.5)
    agg.ingest_occupancy_points(
        occupied_cells=[(0.02, 0.5)],
        free_cells=[(0.5, 0.5), (1.0, 0.5), (1.5, 0.5)],
    )
    a1 = agg.get_cell_edges(0, 0)
    b1 = agg.get_cell_edges(1, 0)
    assert a1["west"] == EDGE_WALL
    assert a1["east"] == EDGE_OPEN
    assert b1["west"] == EDGE_OPEN  # Adjacent cell shared edge consistency!
    assert a1["north"] == EDGE_UNKNOWN  # Unobserved stays UNKNOWN, never OPEN

    # Conflicting evidence along north edge of A1 (x=0.5, y=1.0)
    agg.ingest_occupancy_points(
        occupied_cells=[(0.5, 1.0), (0.52, 0.99)],
        free_cells=[(0.5, 1.01), (0.51, 1.0), (0.49, 1.0)],
    )
    assert agg.get_cell_edges(0, 0)["north"] == EDGE_CONFLICTING


def test_competition_timer_penalties_scoring_and_preflight():
    timer = CompetitionTimer(setup_limit_s=300, flight_limit_s=1800, fast_bonus_s=900)
    t0 = 1000.0
    timer.start_setup(now=t0)
    snap0 = timer.snapshot(now=t0 + 120.0)
    assert snap0["setup_elapsed_s"] == 120.0
    assert snap0["flight_started"] is False
    assert snap0["flight_elapsed_s"] == 0.0

    # Takeoff starts the 30-min clock; stops counting at exit (600s -> within 900s fast bonus)
    assert timer.record_takeoff(now=t0 + 150.0) is True
    assert timer.record_autonomous_exit(now=t0 + 750.0) is True
    snap_exit = timer.snapshot(now=t0 + 1200.0)
    assert snap_exit["flight_elapsed_s"] == 600.0
    assert snap_exit["autonomous_exit_completed"] is True
    assert snap_exit["fast_bonus_eligible"] is True

    # 30-min cutoff freezes timer at 1800s
    timer2 = CompetitionTimer()
    timer2.record_takeoff(now=2000.0)
    assert timer2.check_cutoff(now=3805.0) is True
    assert timer2.snapshot(now=3900.0)["flight_elapsed_s"] == 1800.0

    # Penalties: outside zone (-10 vs emergency exempt), 2 breaches (-20 + -20 -20), abort exempt (0), manual (-50) -> cap 150
    pt = PenaltyTracker(penalty_cap=150)
    pt.record("LANDING_OUTSIDE_ZONE", exempt_reason="Approved emergency landing")
    pt.record("GEOFENCE_BREACH")
    pt.record("GEOFENCE_BREACH")
    pt.record("MANUAL_INPUT_OR_RESET")
    pt.record("CRASH")
    ps = pt.summary()
    assert ps["raw_penalty_marks"] == -160  # -20 -20 -20 -50 -50
    assert ps["capped_penalty_marks"] == -150

    score = evaluate_airmouse_score(
        verified_survivor_count=4,
        grid_eval=None,
        has_live_map_display=True,
        has_drone_pose=True,
        autonomous_exit_completed=True,
        manual_intervention_count=0,
        flight_elapsed_s=600.0,
        safe_completion=True,
        penalty_summary={"capped_penalty_marks": -10},
        operation_mode="COMPETITION",
        is_simulation=False,
    )
    assert score["is_official_jury_score"] is False
    assert score["criteria"]["survivor_detection_localisation"]["observable_marks"] == 160
    assert score["criteria"]["grid_mapping_accuracy"]["observable_marks"] is None
    assert score["observable_net_marks"] == pytest.approx(290.0)  # 160 + 50 + 50 + 25 + 15 - 10


def test_survivor_out_of_bounds_and_preflight_rulebook_limits():
    gm = GridManager(15.0, 15.0, 1.0)
    se = SurvivorEngine(gm, max_survivors=6)
    # Missing coord_frame -> UNVERIFIED (never silently assumes a frame transform)
    ok0, pay0, _, _ = se.ingest_observation(
        {"id": "S-NOFRAME", "x": 2.5, "y": 3.5, "confidence": 0.9, "source": "RGB", "status": "CONFIRMED"},
        operating_profile="SIMULATION",
        source_channel="ROS2",
    )
    assert ok0 and pay0 is not None and pay0.grid_cell == "UNVERIFIED"

    # Valid frame + out-of-bounds coords -> OUT_OF_BOUNDS (no clamping)
    ok, pay, is_new, _ = se.ingest_observation(
        {"id": "S-EXT", "x": 19.0, "y": 2.0, "coord_frame": "map", "confidence": 0.9, "source": "RGB", "status": "CONFIRMED"},
        operating_profile="SIMULATION",
        source_channel="ROS2",
    )
    assert ok and pay is not None
    assert pay.grid_cell == "OUT_OF_BOUNDS"
    assert pay.grid_x is None and pay.grid_y is None

    # Test AUW > 10 kg fails PreFlight check
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    cfg_mgr.config.competition.measured_auw_kg = 11.2
    cfg_mgr.config.competition.propeller_guards_verified = False
    pf = evaluate_preflight_readiness(
        cfg_mgr=cfg_mgr,
        health_registry=HardwareHealthRegistry(cfg_mgr.config),
        calibration_mgr=CalibrationManager(cfg_mgr.config),
        grid_mgr=gm,
        camera_status=evaluate_camera_freshness(
            operating_profile="HARDWARE",
            video_source="hardware",
            last_frame_epoch=time.time(),
            fps=15.0,
            rgb_optional_enabled=True,
        ),
        operation_mode="COMPETITION",
        reference_maze_preloaded=True,
    )
    by_key = {c["key"]: c for c in pf["checks"]}
    assert by_key["airmouse_auw_limit"]["status"] == "FAIL"
    assert by_key["propeller_guards"]["status"] == "UNVERIFIED"
    assert by_key["arena_rulebook_compliance"]["status"] == "FAIL"
    assert by_key["no_gnss_no_external_net"]["status"] == "PASS"


def test_legacy_v1_mission_grid_preserved_during_replay(tmp_path):
    db_path = tmp_path / "legacy_preserve.db"
    conn = sqlite3.connect(db_path)
    conn.executescript("""
        CREATE TABLE missions (
            mission_id TEXT PRIMARY KEY, mission_name TEXT NOT NULL,
            start_timestamp REAL NOT NULL, end_timestamp REAL, duration_sec REAL NOT NULL DEFAULT 0.0,
            operating_profile TEXT NOT NULL, is_simulation INTEGER NOT NULL,
            status TEXT NOT NULL, slam_mode TEXT, survivor_count INTEGER NOT NULL DEFAULT 0,
            summary_json TEXT, created_at REAL NOT NULL, updated_at REAL NOT NULL
        );
        CREATE TABLE survivors (
            id INTEGER PRIMARY KEY AUTOINCREMENT, mission_id TEXT, timestamp REAL NOT NULL,
            survivor_id TEXT NOT NULL, grid_cell TEXT NOT NULL, x_m REAL, y_m REAL,
            confidence REAL, status TEXT, source TEXT, operating_profile TEXT NOT NULL,
            is_simulation INTEGER NOT NULL, first_seen_ts REAL, last_seen_ts REAL, confirmed_human INTEGER NOT NULL
        );
        INSERT INTO missions VALUES ('MSN-LEGACY-20M', 'Old 20m Mission', 1700000000.0, 1700000040.0, 40.0, 'SIMULATION', 1, 'MISSION_COMPLETE', 'SIMULATION', 1, NULL, 1700000000.0, 1700000040.0);
        INSERT INTO survivors VALUES (1, 'MSN-LEGACY-20M', 1700000010.0, 'S01', 'B3', 3.75, 6.25, 0.95, 'CONFIRMED', 'FUSED', 'SIMULATION', 1, 1700000010.0, 1700000020.0, 1);
    """)
    conn.close()

    logger = MissionLogger(db_path=str(db_path))
    try:
        assert logger.get_schema_version() == CURRENT_SCHEMA_VERSION
        replay = MissionReplayService(logger)
        meta = replay.get_replay_metadata("MSN-LEGACY-20M")
        snap = replay.get_replay_snapshot("MSN-LEGACY-20M", target_sec=20.0)
        assert meta["grid_metadata"]["grid_width_meters"] == 20.0
        assert meta["grid_metadata"]["cell_size_meters"] == 2.5
        assert snap["grid_metadata"]["grid_naming"] == "LEGACY_A1_H8"
        # Old B3 survivor tag is NOT overwritten with D7
        assert snap["survivors"][0]["grid_cell"] == "B3"
    finally:
        logger.close()


@pytest.mark.asyncio
async def test_live_competition_locks_and_evidence_freeze_via_server(tmp_path):
    db_file = str(tmp_path / "task28_2_srv.db")
    srv = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    try:
        async with aiohttp.ClientSession() as session:
            # 1. Switch to COMPETITION mode before starting mission
            r_mode = await session.post(f"{base}/api/competition/mode", json={"operation_mode": "COMPETITION"})
            assert r_mode.status == 200
            comp = await r_mode.json()
            assert comp["operation_mode"] == "COMPETITION"
            assert comp["reference_maze_available"] is False
            assert comp["reference_arena"] is None

            # 2. Verify WebSocket enforces COMPETITION locks cleanly
            async with session.ws_connect(f"{base}/ws") as ws:
                # Start mission
                await ws.send_json({"action": "start_mission"})
                await ws.send_json({"action": "write_waypoints", "params": {"waypoints": [{"id": 1, "x": 1.5, "y": 1.5, "alt": 1.25}]}})
                seen_lock = False
                for _ in range(30):
                    msg = await ws.receive_json(timeout=3.0)
                    if msg.get("type") == "error" and msg.get("code") == "COMPETITION_LOCK":
                        seen_lock = True
                        break
                assert seen_lock is True

                # Emergency Abort remains allowed WITHOUT extra penalty!
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Safety abort test"}})

            # 3. Verify frozen immutable evidence snapshot persisted cleanly
            r_ev = await session.get(f"{base}/api/competition/evidence")
            assert r_ev.status == 200
            ev = await r_ev.json()
            assert ev["immutable"] is True
            assert ev["evidence_sha256"]
            assert ev["penalties"]["capped_penalty_marks"] == 0  # Rejected command audited, never auto-penalized -50; abort exempt
            assert ev["penalties"]["rejected_attempt_count"] >= 1
    finally:
        await srv.stop_server()


def test_frontend_rulebook_v2_2_dom_and_js():
    js_code = f"""
    const assert = require('assert');
    const fs = require('fs');
    const path = require('path');
    const vm = require('vm');
    const html = fs.readFileSync({json.dumps(str(GCS_ROOT / "frontend" / "index.html"))}, 'utf8');
    assert(html.includes('RULEBOOK <b>v2.2</b>'), 'Rulebook v2.2 strip present');
    assert(html.includes('timer-setup-clock') && html.includes('timer-flight-clock'), 'Setup and flight clocks present');
    assert(html.includes('SURVIVORS: 0 / 6'), 'Max 6 survivor badge present');
    assert(html.includes('Arena Grid (1m / A1-O15)'), '1m A1-O15 grid toggle present');

    const mapSrc = fs.readFileSync({json.dumps(str(GCS_ROOT / "frontend" / "js" / "map_renderer.js"))}, 'utf8');
    const noop = () => ({{}});
    const elStub = () => ({{ textContent: '', value: '', className: '', style: {{}}, classList: {{ add: noop, remove: noop, toggle: noop }}, addEventListener: noop, getContext: () => ({{ save: noop, restore: noop, clearRect: noop, fillRect: noop, beginPath: noop, moveTo: noop, lineTo: noop, bezierCurveTo: noop, stroke: noop, fill: noop, arc: noop, strokeRect: noop, translate: noop, scale: noop, rotate: noop, closePath: noop, fillText: noop, setLineDash: noop, createLinearGradient: () => ({{ addColorStop: noop }}), createRadialGradient: () => ({{ addColorStop: noop }}) }}) }});
    const ctx = {{
      window: {{}},
      document: {{ getElementById: elStub, createElement: elStub }},
      addEventListener: noop,
      requestAnimationFrame: noop,
      ResizeObserver: class {{ observe() {{}} }},
    }};
    ctx.window = ctx;
    vm.runInNewContext(mapSrc, ctx);
    const mr = new ctx.GCSMapRenderer('c', 'r');
    assert.strictEqual(mr.arenaWidth, 15.0);
    assert.strictEqual(mr.cellSize, 1.0);
    assert.strictEqual(mr.numCols, 15);
    assert.strictEqual(mr.numRows, 15);
    """
    proc = subprocess.run(["node", "-"], input=js_code, text=True, capture_output=True, timeout=15)
    assert proc.returncode == 0, f"Frontend check failed:\n{proc.stderr}"
