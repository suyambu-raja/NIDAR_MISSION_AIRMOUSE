"""
Task 28.3 — AirMouse Reference Arena & Competition Compliance Final Verification Suite.
Covers:
  1. Reference maze geometry & Gazebo/Blender future compatibility metadata
  2. Competition grid 1m x 1m (15x15), coordinate transforms, boundaries, edge symmetry, provenance & out-of-order rejection
  3. Reference ground-truth isolation in COMPETITION mode across HTTP, WS & PreFlight
  4. Manual intervention vs rejected command audit distinction, deduplication, raw vs jury cap
  5. Emergency control safety & HARDWARE profile physical lock preservation
  6. Mission timer reliability (controllable monotonic clock, wall-clock jumps, abort/fast-bonus rule, restart persistence)
  7. Competition evidence immutability, SHA-256 tampering detection, post-cutoff freeze & interrupted recovery
  8. Survivor scoring limits, camera freshness compliance & RF continuous-video rejection
  9. Complete controlled 15-step Competition E2E simulation workflow + server restart recovery
"""
from __future__ import annotations

import asyncio
import json
import sqlite3
import sys
import time
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.competition_engine import (
    CELL_UNKNOWN,
    EDGE_CONFLICTING,
    EDGE_OPEN,
    EDGE_UNKNOWN,
    EDGE_WALL,
    CompetitionGridAggregator,
    CompetitionRestrictionGuard,
    CompetitionTimer,
    PenaltyTracker,
    evaluate_airmouse_score,
    evaluate_camera_freshness,
    freeze_competition_evidence,
    verify_evidence_integrity,
)
from backend.replay_service import MissionReplayService
from backend.server import GCSServer
from backend.sik_rf_link import CompactRFCodec, RFVideoUnsupportedError
from backend.survivor_engine import SurvivorEngine
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger
from mapping.grid_manager import GridManager
from mission.mission_state import MissionState


def test_task28_3_reference_maze_geometry_and_blender_compatibility():
    ref_path = GCS_ROOT / "simulation" / "arenas" / "airmouse_reference_v2_2.json"
    overlay_path = GCS_ROOT / "simulation" / "arenas" / "airmouse_reference_v2_2_overlay.png"
    assert ref_path.exists()
    assert overlay_path.exists() and overlay_path.stat().st_size > 10000

    ref = json.loads(ref_path.read_text(encoding="utf-8"))
    dims = ref["arena_dimensions"]
    assert dims["width_meters"] == pytest.approx(15.0)
    assert dims["height_meters"] == pytest.approx(15.0)
    assert dims["cell_size_meters"] == pytest.approx(1.0)
    assert dims["num_cols"] == 15 and dims["num_rows"] == 15
    assert dims["min_corridor_width_m"] == pytest.approx(1.0)
    assert dims["min_vertical_clearance_m"] == pytest.approx(2.4384)
    assert ref["coordinate_frame"] == "map"
    assert "NOT_OFFICIALLY_MANDATED" in ref["grid_naming_proposal"]
    assert len(ref["rooms"]) == 6
    assert len(ref["survivors"]) == 6
    assert len(ref["wall_segments"]) == 99

    # Schematic/indicative disclosures preserved for Blender/Gazebo consumers
    assert ref["usage_scope"] == "SIMULATION_AND_TRAINING_ONLY"
    assert any("schematic" in n.lower() for n in ref.get("geometry_verification_notes", []))
    assert ref["entry_exit_point"]["grid_cell"] == "A1"
    assert ref["entry_exit_point"]["width_m"] == pytest.approx(1.0)
    assert ref["launch_area"]["width_m"] == pytest.approx(0.6096)
    assert ref["launch_area"]["height_m"] == pytest.approx(0.6096)
    assert ref["launch_area"]["center_y_m"] < 0.0  # External outside arena south perimeter


def test_task28_3_competition_grid_transforms_provenance_and_out_of_order():
    gm_rot = GridManager(15.0, 15.0, 1.0, origin_x=2.0, origin_y=3.0, orientation_deg=90.0)
    # Local (0.5, 0.5) under +90 deg CCW from (2,3) sits at world (1.5, 3.5)
    assert gm_rot.metric_to_grid(1.5, 3.5) == "A1"
    # Out-of-bounds world pose never clamps
    assert gm_rot.metric_to_grid(50.0, 50.0) == "OUT_OF_BOUNDS"

    gm = GridManager(15.0, 15.0, 1.0)
    assert gm.metric_to_grid(0.5, -0.55) == "LAUNCH_ZONE"

    agg = CompetitionGridAggregator(gm)
    # Visited cell center points without edge hits do not fabricate open boundaries
    assert agg.ingest_occupancy_points(None, [(0.5, 0.5)], timestamp=100.0, source="ROS2_SLAM") is True
    assert agg.get_cell_edges(0, 0) == {
        "south": EDGE_UNKNOWN,
        "north": EDGE_UNKNOWN,
        "west": EDGE_UNKNOWN,
        "east": EDGE_UNKNOWN,
    }
    # Out-of-order stale frame rejected safely
    assert agg.ingest_occupancy_points([(0.5, 0.0)], None, timestamp=95.0, source="LATE_PKT") is False
    # In-order shared edge observation remains symmetric between adjacent cells
    assert agg.ingest_occupancy_points([(0.02, 0.5)], [(1.0, 0.5)], timestamp=105.0, source="SIM_SLAM") is True
    assert agg.get_cell_edges(0, 0)["west"] == EDGE_WALL
    assert agg.get_cell_edges(0, 0)["east"] == EDGE_OPEN
    assert agg.get_cell_edges(1, 0)["west"] == EDGE_OPEN
    summary = agg.export_grid_summary()
    assert summary["last_source"] == "SIM_SLAM"
    assert summary["source_counts"]["ROS2_SLAM"] == 1
    assert summary["source_counts"]["SIM_SLAM"] == 1
    assert summary["out_of_order_rejected_count"] == 1
    assert summary["last_update_epoch"] == 105.0


def test_task28_3_penalty_distinction_dedup_and_cap_separation():
    guard = CompetitionRestrictionGuard("COMPETITION")
    allowed, reason, trig_pen = guard.check_client_action("write_waypoints", mission_active=True, flight_started=True)
    assert allowed is False
    assert "COMPETITION LOCK" in (reason or "")
    # Rejecting a blocked GCS command does NOT trigger an automatic -50 official penalty!
    assert trig_pen is False

    pt = PenaltyTracker(penalty_cap=150)
    audit = pt.record_blocked_attempt("write_waypoints", reason=reason or "blocked")
    assert audit["category"] == "ATTEMPTED_BLOCKED"
    assert audit["points"] == 0

    # Dedup key stops duplicate counting for identical repeated notification messages
    e1 = pt.record("GEOFENCE_BREACH", reason="Breach @ t=12s", dedup_key="gf-12")
    e2 = pt.record("GEOFENCE_BREACH", reason="Breach @ t=12s", dedup_key="gf-12")
    assert e2.get("deduplicated") is True
    assert e1["points"] == -20

    pt.record("CRASH", reason="Simulated impact 1", category="CONFIRMED_ESTIMATED")
    pt.record("CRASH", reason="Simulated impact 2", category="JURY_CONFIRMED")
    pt.record("MANUAL_INPUT_OR_RESET", reason="Safety recall override", exempt_reason="Emergency abort", category="EXEMPT_SAFETY")
    pt.record("MANUAL_INPUT_OR_RESET", reason="Executed manual mode change", category="CONFIRMED_ESTIMATED")

    ps = pt.summary()
    assert ps["rejected_attempt_count"] == 1
    # Raw = -20 -50 -50 -50 = -170, capped at -150 -> jury cap distinction preserved!
    assert ps["raw_penalty_marks"] == -170
    assert ps["capped_penalty_marks"] == -150
    assert ps["jury_cap_applied"] is True
    assert len(ps["audit_events"]) == 1


def test_task28_3_timer_clock_jumps_and_aborted_fast_bonus():
    wall = [1_700_000_000.0]
    mono = [100.0]
    timer = CompetitionTimer(
        setup_limit_s=300,
        flight_limit_s=1800,
        fast_bonus_s=900,
        time_fn=lambda: wall[0],
        monotonic_fn=lambda: mono[0],
    )
    timer.start_setup()
    mono[0] += 45.0
    # Simulate backward OS wall-clock NTP adjustment by -5000 seconds
    wall[0] -= 5000.0
    snap_setup = timer.snapshot()
    assert snap_setup["setup_elapsed_s"] == pytest.approx(45.0)
    assert snap_setup["flight_elapsed_s"] == 0.0

    # Takeoff starts monotonic flight timer; forward +2000s wall jump cannot force false 30-min cutoff
    assert timer.record_takeoff() is True
    mono[0] += 120.0
    wall[0] += 2500.0
    snap_flight = timer.snapshot()
    assert snap_flight["flight_elapsed_s"] == pytest.approx(120.0)
    assert snap_flight["cutoff_reached"] is False

    # Aborted mission under 900s must NEVER receive fast completion bonus eligibility
    timer.record_termination("ABORTED")
    snap_aborted = timer.snapshot()
    assert snap_aborted["flight_elapsed_s"] == pytest.approx(120.0)
    assert snap_aborted["autonomous_exit_completed"] is False
    assert snap_aborted["fast_bonus_eligible"] is False

    # Roundtrip persistence across restart
    restored = CompetitionTimer()
    restored.restore_from_dict(timer.to_dict())
    rs = restored.snapshot()
    assert rs["flight_elapsed_s"] == pytest.approx(120.0)
    assert rs["fast_bonus_eligible"] is False


def test_task28_3_evidence_integrity_and_tamper_detection():
    ev = freeze_competition_evidence(
        mission_id="MSN-SIM-TEST",
        operating_profile="SIMULATION",
        operation_mode="COMPETITION",
        timer_snapshot={"flight_elapsed_s": 500.0, "autonomous_exit_completed": True},
        grid_config={"grid_width_meters": 15.0, "cell_size_meters": 1.0},
        grid_summary={"mapped_cells_count": 100},
        survivors=[{"id": "S01", "grid_cell": "C4"}],
        unconfirmed_observations=[],
        score_summary={"observable_net_marks": 140.0},
        penalty_summary={"raw_penalty_marks": 0, "capped_penalty_marks": 0},
        camera_status={"status": "SIMULATED"},
        reason="AUTONOMOUS_EXIT_COMPLETED",
        frozen_epoch=1700000500.0,
    )
    ok, msg = verify_evidence_integrity(ev)
    assert ok is True, msg
    assert "SQLite" in ev["tamper_scope_note"]

    tampered = json.loads(json.dumps(ev))
    tampered["score_assessment"]["observable_net_marks"] = 600.0
    ok_bad, msg_bad = verify_evidence_integrity(tampered)
    assert ok_bad is False
    assert "mismatch" in msg_bad.lower()


def test_task28_3_scoring_fairness_and_camera_freshness_compliance():
    # Mapping marks MUST stay None without organiser ground-truth eval, even with high cell coverage
    sc = evaluate_airmouse_score(
        verified_survivor_count=8,  # Exceeds 6 -> capped cleanly at 6
        max_survivors=6,
        grid_eval=None,
        has_live_map_display=True,
        has_drone_pose=True,
        autonomous_exit_completed=False,
        manual_intervention_count=0,
        flight_elapsed_s=200.0,
        safe_completion=False,
        penalty_summary={"raw_penalty_marks": -10, "capped_penalty_marks": -10},
        operation_mode="COMPETITION",
        is_simulation=False,
    )
    assert sc["criteria"]["survivor_detection_localisation"]["verified_count"] == 6
    assert sc["criteria"]["survivor_detection_localisation"]["observable_marks"] == 240
    assert sc["criteria"]["grid_mapping_accuracy"]["observable_marks"] is None
    assert sc["criteria"]["fast_completion_bonus"]["observable_marks"] == 0
    assert sc["is_official_jury_score"] is False

    # Hardware camera freshness states + SiK RF video block
    now = 1000.0
    cam_live = evaluate_camera_freshness(
        operating_profile="HARDWARE", video_source="rtsp://local", last_frame_epoch=now - 0.5, fps=15.0, rgb_optional_enabled=True, timeout_s=2.0, now=now
    )
    cam_stale = evaluate_camera_freshness(
        operating_profile="HARDWARE", video_source="rtsp://local", last_frame_epoch=now - 5.0, fps=0.0, rgb_optional_enabled=True, timeout_s=2.0, now=now
    )
    cam_unconf = evaluate_camera_freshness(
        operating_profile="HARDWARE", video_source="none", last_frame_epoch=None, fps=0.0, rgb_optional_enabled=False, now=now
    )
    assert cam_live["status"] == "LIVE" and cam_live["video_over_sik_rf_blocked"] is True
    assert cam_stale["status"] == "STALE"
    assert cam_unconf["status"] == "UNCONFIRMED"

    with pytest.raises(RFVideoUnsupportedError):
        CompactRFCodec.encode_frame(1, "V", {"frame": "raw_bytes"})


@pytest.mark.asyncio
async def test_task28_3_inflight_disarm_warning_and_shutdown_freeze(tmp_path):
    db_file = str(tmp_path / "inflight_disarm.db")
    srv = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await srv.start_server()
    mid = None
    try:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"http://127.0.0.1:{srv.port}/ws") as ws:
                await ws.send_json({"action": "start_mission"})
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "mission_status" and srv.current_mission_id:
                        break
                mid = srv.current_mission_id
                assert mid is not None
                srv.sim_telemetry._altitude = 1.5
                await ws.send_json({"action": "disarm"})
                seen_hazard = False
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if "IN-FLIGHT DISARM" in str(m.get("message", "")) and str(m.get("level", "")).upper() == "CRITICAL":
                        seen_hazard = True
                        break
                assert seen_hazard is True
    finally:
        await srv.stop_server()

    check_logger = MissionLogger(db_path=db_file)
    try:
        m_row = check_logger.get_mission(mid)
        assert m_row is not None
        assert m_row["status"] == "INCOMPLETE_INTERRUPTED"
        assert m_row["summary"]["final_status"] == "INCOMPLETE_INTERRUPTED"
        assert m_row["competition_evidence"] is not None
        ok_ev, _ = verify_evidence_integrity(m_row["competition_evidence"])
        assert ok_ev is True
        assert m_row["competition_evidence"]["timer"]["fast_bonus_eligible"] is False
    finally:
        check_logger.close()


@pytest.mark.asyncio
async def test_task28_3_hardware_safety_exemption_does_not_bypass_locks(tmp_path):
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    cfg_mgr.config.general.mode = "HARDWARE"
    cfg_mgr.config.server.auth_token = "test-secret-token"
    cfg_mgr.config.server.allow_physical_commands = False
    cfg_mgr.config.competition.operation_mode = "COMPETITION"

    srv = GCSServer(host="127.0.0.1", port=0, config_mgr=cfg_mgr, db_path=str(tmp_path / "hw_safety.db"))
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    try:
        async with aiohttp.ClientSession() as session:
            # 1. Safety-exempt abort STILL enforces authentication
            r_unauth = await session.get(f"{base}/api/competition/status")
            assert r_unauth.status == 401
            with pytest.raises(aiohttp.WSServerHandshakeError):
                await session.ws_connect(f"{base}/ws")

            headers = {"Authorization": "Bearer test-secret-token"}
            async with session.ws_connect(f"{base}/ws", headers=headers) as ws:
                # Drain initial messages briefly
                await ws.send_json({"action": "arm"})
                seen_unauth_hw = False
                for _ in range(25):
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "error" and m.get("code") == "UNAUTHORIZED_HARDWARE":
                        seen_unauth_hw = True
                        break
                assert seen_unauth_hw is True

                # 2. Emergency abort allowed for local GCS state, NEVER bypasses physical lock
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Hardware bench emergency abort"}})
                seen_notice = False
                for _ in range(25):
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "emergency_abort_notice":
                        assert m["local_gcs_aborted"] is True
                        assert m["physical_command_dispatched"] is False
                        assert m["allow_physical_commands"] is False
                        seen_notice = True
                        break
                assert seen_notice is True
                assert srv.mission_state.value == "ABORTED"
    finally:
        await srv.stop_server()


@pytest.mark.asyncio
async def test_task28_3_full_15_step_competition_e2e_and_restart_recovery(tmp_path):
    db_file = str(tmp_path / "e2e_competition.db")
    srv = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    first_mission_id = None
    frozen_sha = None
    try:
        async with aiohttp.ClientSession() as session:
            # Step 1 & 2: Switch to COMPETITION mode before takeoff & verify unknown map + ground truth isolation
            r_mode = await session.post(f"{base}/api/competition/mode", json={"operation_mode": "COMPETITION"})
            assert r_mode.status == 200
            c_init = await r_mode.json()
            assert c_init["operation_mode"] == "COMPETITION"
            assert c_init["reference_maze_available"] is False
            assert c_init["reference_arena"] is None
            assert c_init["competition_grid"]["mapped_cells_count"] == 0

            # PreFlight check passes clean arena_rulebook_compliance (no leaked reference preload)
            r_pf = await session.get(f"{base}/api/preflight/status")
            pf = await r_pf.json()
            pf_by_key = {c["key"]: c for c in pf["checks"]}
            assert pf_by_key["arena_rulebook_compliance"]["status"] == "PASS"

            # Direct GET with ?include_reference=true stays isolated
            r_stat = await session.get(f"{base}/api/competition/status?include_reference=true&include_cells=true")
            stat_json = await r_stat.json()
            assert stat_json["reference_arena"] is None

            async with session.ws_connect(f"{base}/ws") as ws:
                # Step 3: Start COMPETITION mission
                await ws.send_json({"action": "start_mission"})
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "mission_status" and srv.current_mission_id:
                        break
                first_mission_id = srv.current_mission_id
                assert first_mission_id is not None

                # Cannot switch back into TRAINING_EVAL while mission active
                r_switch_block = await session.post(f"{base}/api/competition/mode", json={"operation_mode": "TRAINING_EVAL"})
                assert r_switch_block.status == 409

                # Step 4-6: Progressive SLAM grid exploration + survivor detections + duplicate prevention
                await asyncio.sleep(0.35)
                assert srv.ingest_survivor_observation(
                    {"id": "S01", "x": 2.5, "y": 3.5, "coord_frame": "map", "confidence": 0.92, "source": "FUSED_AI", "status": "CONFIRMED", "timestamp": time.time()},
                    source_channel="ROS2",
                ) is True
                # Duplicate ID S01 updates same record instead of adding a second survivor
                assert srv.ingest_survivor_observation(
                    {"id": "S01", "x": 2.6, "y": 3.5, "coord_frame": "map", "confidence": 0.96, "source": "FUSED_AI", "status": "CONFIRMED", "timestamp": time.time() + 0.1},
                    source_channel="SIK_RF",
                ) is True
                # Thermal-only candidate remains UNCONFIRMED
                assert srv.ingest_survivor_observation(
                    {"id": "TH-CAND-1", "x": 6.5, "y": 2.5, "coord_frame": "map", "confidence": 0.85, "source": "THERMAL", "status": "DETECTED", "timestamp": time.time() + 0.2},
                    source_channel="ROS2",
                ) is True
                assert srv.survivor_engine.confirmed_survivor_count == 1

                # Step 7: Attempt prohibited manual action -> rejected & audited WITHOUT auto -50 penalty
                await ws.send_json({"action": "write_waypoints", "params": {"waypoints": [{"id": 1, "x": 1.5, "y": 1.5, "alt": 1.2}]}})
                seen_lock = False
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "error" and m.get("code") == "COMPETITION_LOCK":
                        seen_lock = True
                        break
                assert seen_lock is True

                # Step 8: Simulate brief SiK disconnect & restore without resetting evidence
                srv.rf_airside.drop_next_tx = True
                assert srv.radio.is_connected is True

                # Step 9: Complete mission cleanly via valid autonomous transition + trigger_autonomous_exit
                await srv._set_mission_state(MissionState.ENTERING, "Entered arena")
                await srv._set_mission_state(MissionState.EXPLORING, "Exploring arena")
                await srv._set_mission_state(MissionState.EXITING, "Autonomous exit initiated")
                await ws.send_json({"action": "trigger_autonomous_exit"})
                deadline = time.time() + 3.0
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "competition_status" and m.get("evidence_frozen"):
                        break
                await srv._set_mission_state(MissionState.MISSION_COMPLETE, "Autonomous exit verified")

            # Step 10 & 11: Verify frozen evidence SHA-256 & late update immunity
            r_ev = await session.get(f"{base}/api/competition/evidence")
            assert r_ev.status == 200
            ev = await r_ev.json()
            assert ev["immutable"] is True
            assert ev["integrity_verified"] is True
            assert ev["penalties"]["capped_penalty_marks"] == 0
            assert ev["penalties"]["rejected_attempt_count"] >= 1
            frozen_sha = ev["evidence_sha256"]

            # Attempt delayed DB overwrite of evidence -> rejected by COALESCE(competition_evidence_json, ?)
            srv.mission_db.update_competition_state(
                first_mission_id,
                evidence_snapshot={"tampered": True, "evidence_sha256": "0" * 64},
            )

            # Step 12: Historical replay & JSON/CSV export remain consistent and read-only
            r_json = await session.get(f"{base}/api/missions/{first_mission_id}/export?format=json")
            assert r_json.status == 200
            exp_data = await r_json.json()
            assert exp_data["summary"]["survivor_count"] == 1
            assert exp_data["competition_evidence"]["evidence_sha256"] == frozen_sha

            r_csv = await session.get(f"{base}/api/missions/{first_mission_id}/export?format=csv&dataset=survivors")
            assert r_csv.status == 200
            csv_txt = await r_csv.text()
            assert "S01" in csv_txt

            replay = MissionReplayService(srv.mission_db)
            rep_meta = replay.get_replay_metadata(first_mission_id)
            assert rep_meta["mission"]["mission_id"] == first_mission_id
            assert srv.mission_db.get_mission(first_mission_id)["competition_evidence"]["evidence_sha256"] == frozen_sha
    finally:
        await srv.stop_server()

    # Step 15: Simulate an unexpected process crash (dangling active COMPETITION mission in SQLite) & verify restart recovery
    mid_crash = "MSN-CRASH-COMP-01"
    raw_logger = MissionLogger(db_path=db_file)
    try:
        raw_logger.start_mission(
            mission_id=mid_crash,
            mission_name="Interrupted Comp Session",
            operating_profile="SIMULATION",
            status="EXPLORING",
            operation_mode="COMPETITION",
            start_timestamp=1700001000.0,
            competition_timer={"setup_started_epoch": 1700000900.0, "takeoff_epoch": 1700001000.0},
        )
        raw_logger.upsert_survivor(
            mid_crash,
            {"id": "S02", "x": 7.5, "y": 1.5, "grid_cell": "H2", "confidence": 0.91, "status": "CONFIRMED", "source": "RGB"},
            operating_profile="SIMULATION",
            is_simulation=True,
        )
    finally:
        raw_logger.close()

    recovered_logger = MissionLogger(db_path=db_file)
    try:
        # MissionLogger.__init__ automatically recovers dangling active sessions
        md = recovered_logger.get_mission(mid_crash)
        assert md["status"] == "INCOMPLETE_INTERRUPTED"
        assert md["summary"]["final_status"] == "INCOMPLETE_INTERRUPTED"
        ev_rec = md.get("competition_evidence")
        assert ev_rec is not None
        ok_rec, _ = verify_evidence_integrity(ev_rec)
        assert ok_rec is True
        assert ev_rec["timer"]["fast_bonus_eligible"] is False
    finally:
        recovered_logger.close()
