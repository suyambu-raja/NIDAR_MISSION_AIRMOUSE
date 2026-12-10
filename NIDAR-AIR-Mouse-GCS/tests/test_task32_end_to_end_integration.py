"""
Task 32 Complete End-to-End Integration Tests for NIDAR AirMouse GCS.

Covers:
- Module consistency, single ownership & profile/source isolation (Objectives 1, 5, 13)
- All 13 ROS 2 contract streams & server-authoritative timestamps/seq/auth (Objectives 4, 13)
- Scenarios A through L across Mission Lifecycle, 15m/1m Competition Grid, 6 Survivors,
  Structural Classifications, Timers & Restrictions, Comm Failures & Recovery,
  Safety Abort, Shutdown Recovery, Evidence Integrity, Replay & Legacy Preservation (Objectives 3–16, 18–19)
"""
from __future__ import annotations

import asyncio
import json
import math
import time
from pathlib import Path
import sys

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for _p in (str(GCS_ROOT), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from backend.competition_engine import (
    EDGE_CONFLICTING,
    EDGE_OPEN,
    EDGE_UNKNOWN,
    EDGE_WALL,
    evaluate_airmouse_score,
    verify_evidence_integrity,
)
from backend.message_queue import PriorityMessageQueue
from backend.server import GCSServer
from communication.ros2_contract import (
    ROS_CONTRACT_SCHEMA_VERSION,
    ROSContractValidationError,
    ROSContractValidator,
    SUPPORTED_ROS_MESSAGE_TYPES,
)
from communication.sitl_telemetry_provider import SITLFrameTransform
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger
from mission.mission_state import MissionState
from simulation.e2e_harness import (
    ControllableClock,
    DeterministicE2EHarness,
    reserve_free_udp_port,
)
from simulation.mock_ros_fixture import (
    DeterministicMockROSFixture,
    build_ros_envelope,
)


@pytest.mark.asyncio
async def test_task32_all_13_ros_streams_timestamp_sequence_and_security(tmp_path, monkeypatch):
    """Objectives 4, 12, 13: All 13 streams consumed; server timestamp, scoped seq, limits & auth."""
    monkeypatch.setenv("NIDAR_GCS_TOKEN", "task32-secret-token")
    db_file = tmp_path / "task32_13streams.db"
    harness = DeterministicE2EHarness(db_file, auth_token="task32-secret-token")
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            # Switch cleanly to MOCK_ROS_INTERFACE
            st, sw = await harness.post_json(
                session,
                "/api/telemetry/source",
                {"telemetry_source": "MOCK_ROS_INTERFACE"},
            )
            assert st == 200 and sw["telemetry_source"] == "MOCK_ROS_INTERFACE"
            mid = await srv._ensure_active_mission(mission_name="Task32 13-Stream Audit", initial_status="ACTIVE")

            # 1. Pre-allocation Content-Length rejection (>1.5 MB)
            async with session.post(
                f"{harness.base_url}/api/ros/ingest",
                data=b"{" + b" " * 1_550_000 + b"}",
                headers=harness.headers(),
            ) as resp_big:
                assert resp_big.status == 413

            # 2. Server MUST ignore forged client receive_timestamp and record authoritative server arrival
            forged_recv = 1_500_000_000.0
            now_t = time.time()
            pose_env = build_ros_envelope(
                "drone_pose",
                {"position": {"x": 2.2, "y": 3.4, "z": 1.2}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
                seq=1,
                mission_id=mid,
                timestamp=now_t,
            )
            pose_env["receive_timestamp"] = forged_recv
            st_p, _ = await harness.post_json(session, "/api/ros/ingest", pose_env)
            assert st_p == 200
            assert srv._latest_telemetry_dict is not None
            assert srv._latest_telemetry_dict["receive_timestamp"] >= now_t - 5.0
            assert srv._latest_telemetry_dict["receive_timestamp"] != pytest.approx(forged_recv)

            # 3. Connect WS and verify all remaining 12 contract streams (13 total) + malformed camera rejection
            ws_types = set()
            async with session.ws_connect(harness.ws_url, headers={"Origin": harness.base_url}) as ws:
                for _ in range(15):
                    try:
                        m = await ws.receive_json(timeout=0.15)
                        ws_types.add(m.get("type"))
                    except Exception:
                        break

                fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())
                fixture._seq = 10
                all_13 = [
                    fixture.make_Pose if False else fixture.make_pose(x=2.5, y=3.5, z=1.2, offset_s=0.01),
                    fixture.make_odometry(x=2.7, y=3.7, z=1.25, offset_s=0.02),
                    fixture.make_partial_occupancy_grid(offset_s=0.03, revision=1),
                    fixture.make_confirmed_survivor(survivor_id=1, x=2.8, y=3.8, grid_box="C4", offset_s=0.04),
                    fixture.make_room_corridor_classification(offset_s=0.05),
                    fixture.make_mission_status(state="EXPLORE", offset_s=0.06),
                    *fixture.make_sensor_and_ai_health(offset_s=0.07),
                    fixture.make_comm_status(connected=True, armed=False, mode="GUIDED_NOGPS", offset_s=0.08),
                    fixture.make_camera_metadata(camera_id="rgb", offset_s=0.09),
                    fixture.make_camera_frame(camera_id="rgb", offset_s=0.10),
                    build_ros_envelope(
                        "thermal_observation",
                        {
                            "sensor_model": "MLX90640",
                            "temperature_c": [[25.0] * 32 for _ in range(24)],
                            "candidates": [{"id": "THM-1", "x": 3.0, "y": 3.0, "confidence": 0.65}],
                        },
                        seq=fixture._next_seq(),
                        source_id=fixture.source_id,
                        mission_id=mid,
                        coord_frame="mlx90640_optical_frame",
                        timestamp=time.time(),
                    ),
                    fixture.make_failsafe_event(state="WARN", active=True, reason="LOW_SIGNAL", action="HOLD", offset_s=0.12),
                ]
                st_b, b_res = await harness.ingest_ros_batch(session, all_13)
                assert st_b == 200 and b_res["accepted"] == len(all_13)

                # Malformed Base64 camera_frame rejected cleanly with INVALID_FRAME_ENCODING
                bad_cam = build_ros_envelope(
                    "camera_frame",
                    {"camera_id": "rgb", "frame_base64": "!!!not-base64!!!"},
                    seq=fixture._next_seq(),
                    mission_id=mid,
                    coord_frame="camera_link",
                    timestamp=time.time(),
                )
                st_bc, res_bc = await harness.post_json(session, "/api/ros/ingest", bad_cam)
                assert st_bc == 400 and res_bc["results"][0]["code"] == "INVALID_FRAME_ENCODING"

                # Legitimate reconnect sequence reset (`session_reset=True`) allows seq=1 again
                reconn_pose = build_ros_envelope(
                    "drone_pose",
                    {"position": {"x": 2.9, "y": 3.9, "z": 1.2}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
                    seq=1,
                    mission_id=mid,
                    timestamp=time.time(),
                )
                reconn_pose["session_reset"] = True
                st_rc, _ = await harness.post_json(session, "/api/ros/ingest", reconn_pose)
                assert st_rc == 200

                # Drain live WS events
                deadline = time.time() + 2.5
                while time.time() < deadline:
                    try:
                        m = await ws.receive_json(timeout=0.25)
                        ws_types.add(m.get("type"))
                    except Exception:
                        break

            # Verify every stream reached its downstream GCS consumer & UI channel
            st_ros, ros_snap = await harness.get_json(session, "/api/ros/status")
            assert st_ros == 200
            for mtype in SUPPORTED_ROS_MESSAGE_TYPES:
                assert ros_snap["packet_counts_by_type"].get(mtype, 0) >= 1, f"Stream '{mtype}' not consumed"
            for expected_ws in ("telemetry", "map_update", "survivor_detected", "map_regions", "ros_mission_status", "system_health", "fcu_state", "camera_status", "camera_frame", "failsafe_status"):
                assert expected_ws in ws_types, f"Missing WS consumer message '{expected_ws}'"
            # Camera freshness updated on server, thermal candidate kept unconfirmed, RF queue free of video
            assert srv._last_camera_frame_epoch is not None
            assert srv._last_camera_status == "SIMULATED"
            assert srv.survivor_engine.survivor_count == 1
            assert srv.survivor_engine.unconfirmed_count >= 1
            assert srv.ros2_manager.latest_camera_metadata["rgb"]["rf_transmission_allowed"] is False
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task32_scenario_a_nominal_six_survivors_lifecycle_evidence_export_replay(tmp_path):
    """Scenario A + Objectives 3, 6, 7, 8, 9, 14, 15, 19: Complete 17-step 6-target COMPETITION mission."""
    db_file = tmp_path / "task32_scenario_a.db"
    harness = DeterministicE2EHarness(db_file)
    srv = await harness.start()

    try:
        # Official Score Weights sum cleanly to 600 marks and stay non-official jury estimate
        sc_check = evaluate_airmouse_score(
            verified_survivor_count=6,
            grid_eval=None,
            has_live_map_display=True,
            has_drone_pose=True,
            autonomous_exit_completed=True,
            manual_intervention_count=0,
            flight_elapsed_s=340.0,
            safe_completion=True,
            operation_mode="COMPETITION",
            is_simulation=True,
        )
        crit = sc_check["criteria"]
        assert sc_check["max_total_marks"] == 600
        assert sc_check["is_official_jury_score"] is False
        assert crit["survivor_detection_localisation"]["max"] == 240
        assert crit["grid_mapping_accuracy"]["max"] == 220
        assert crit["grid_mapping_accuracy"]["observable_marks"] is None
        assert crit["gcs_map_display"]["max"] == 50
        assert crit["autonomous_exit"]["max"] == 50
        assert crit["fast_completion_bonus"]["max"] == 25
        assert crit["safe_mission_completion"]["max"] == 15
        assert sum(v["max"] for v in crit.values()) == 600

        async with aiohttp.ClientSession() as session:
            # 1-3: Simulation source MOCK_ROS_INTERFACE & COMPETITION setup phase (reference overlay hidden)
            assert (await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"}))[0] == 200
            assert (await harness.post_json(session, "/api/competition/mode", {"operation_mode": "COMPETITION"}))[0] == 200
            _, comp_init = await harness.get_json(session, "/api/competition/status?include_reference=true")
            assert comp_init["operation_mode"] == "COMPETITION"
            assert comp_init["reference_arena"] is None  # Ground truth maze isolated in COMPETITION
            assert comp_init["competition_grid"]["mapped_cells_count"] == 0
            assert comp_init["competition_grid"]["unknown_cells_count"] == 225

            # 4-5: PreFlight evaluation & mission initialization
            st_pf, pf = await harness.get_json(session, "/api/preflight/status")
            assert st_pf == 200 and pf["physical_ready"] is False
            mid = await srv._ensure_active_mission(mission_name="Scenario A 6-Target Competition", initial_status="READY")

            fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())
            phases = harness.build_six_survivor_scenario(fixture)

            # 6-7: Simulated explicit takeoff confirmation + arena entry + exploring
            assert (await harness.ingest_ros_batch(session, phases["init"]))[0] == 200
            await asyncio.sleep(0.15)
            assert srv.mission_state == MissionState.EXPLORING
            assert srv.competition_timer.takeoff_epoch is not None

            # 8-10: Progressive SLAM + structural tags (including all 7 categories) + 6 survivors
            # Add extra structural region testing ENTRY_EXIT, OBSTACLE, UNKNOWN alongside ROOM/CORRIDOR/JUNCTION/OPENING
            extra_struct = build_ros_envelope(
                "room_corridor_classification",
                {
                    "regions": [
                        {"region_id": 10, "space_type": "entry_exit", "confidence": 0.95, "grid_boxes": ["A1"]},
                        {"region_id": 11, "space_type": "obstacle", "confidence": 0.88, "grid_boxes": ["D4"]},
                        {"region_id": 12, "space_type": "unclassified", "confidence": 0.50, "grid_boxes": ["E5"]},
                    ]
                },
                seq=900,
                source_id=fixture.source_id,
                mission_id=mid,
                coord_frame="map",
                timestamp=time.time(),
            )
            assert (await harness.ingest_ros_batch(session, phases["explore"] + [extra_struct]))[0] == 200
            await asyncio.sleep(0.15)
            assert srv.survivor_engine.confirmed_survivor_count == 6
            assert srv.survivor_engine.unconfirmed_count >= 1  # thermal candidate kept separate

            # Conflicting wall & opening evidence near shared cell edge x=5.0m (cols E/F)
            srv.competition_grid.ingest_occupancy_points(
                [[5.0, 2.5]] * 2,
                [[5.0, 2.5]] * 4,
                timestamp=time.time() + 5.0,
                source="CONFLICT_CHECK",
            )
            e_edges = srv.competition_grid.get_cell_edges(4, 2)
            assert e_edges["east"] == EDGE_CONFLICTING
            assert srv.competition_grid.export_grid_summary()["conflicting_edges_count"] >= 1

            # 11-14: Return-to-exit + autonomous exit confirmation + MISSION_COMPLETE -> evidence freeze
            assert (await harness.ingest_ros_batch(session, phases["exit"]))[0] == 200
            await asyncio.sleep(0.25)
            assert srv.mission_state == MissionState.MISSION_COMPLETE
            assert srv.competition_timer.autonomous_exit_completed is True
            assert srv._competition_evidence is not None
            ev_ok, ev_msg = verify_evidence_integrity(srv._competition_evidence)
            assert ev_ok is True, ev_msg
            frozen_sha = srv._competition_evidence["evidence_sha256"]

            # Delayed post-mission survivor MUST NOT alter frozen evidence or SHA-256!
            delayed = fixture.make_confirmed_survivor(survivor_id=7, x=14.0, y=14.0, grid_box="O15", offset_s=2.0)
            await harness.post_json(session, "/api/ros/ingest", delayed)
            _, ev_after = await harness.get_json(session, "/api/competition/evidence")
            assert ev_after["evidence_sha256"] == frozen_sha
            assert len(ev_after["verified_survivors"]) == 6

            # 15-17: SQLite persistence, JSON/CSV/Map/Printable exports & Historical Replay
            await srv.mission_db.async_call(srv.mission_db.finalize_mission_summary, mid, final_status="MISSION_COMPLETE")
            bundle = LogExporter.build_mission_json_bundle(srv.mission_db, mid)
            assert bundle is not None and len(bundle["survivors"]) >= 6
            assert bundle["competition_evidence"]["evidence_sha256"] == frozen_sha
            assert len(bundle["competition_evidence"]["verified_survivors"]) == 6
            assert ev_after["score_assessment"]["criteria"]["survivor_detection_localisation"]["verified_count"] == 6
            for fmt in ("json", "csv", "map", "html"):
                st_e, _ = (resp_status := (await session.get(f"{harness.base_url}/api/missions/{mid}/export?format={fmt}", headers=harness.headers())).status, {})
                assert st_e == 200
            _, rep_meta = await harness.get_json(session, f"/api/missions/{mid}/replay/metadata")
            assert rep_meta["replay_mode"] == "HISTORICAL_REPLAY"
            _, rep_snap = await harness.get_json(session, f"/api/missions/{mid}/replay/snapshot?t=0.5")
            assert rep_snap["mission_id"] == mid

            # Capture bounded performance baseline metrics cleanly
            perf = harness.collect_performance_metrics()
            assert perf["http_requests_measured"] > 0
            assert perf["sqlite_db_bytes"] > 0
            assert perf["queue_stats"].get("critical_delivery_failures", 0) == 0
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task32_scenarios_b_and_c_survivor_counts_duplicates_lost_reacquired_and_oob(tmp_path):
    """Scenarios B & C: <6 targets, duplicate suppression, older-ts reject, LOST/REACQUIRED, OOB no-clamp."""
    harness = DeterministicE2EHarness(tmp_path / "task32_bc.db")
    srv = await harness.start()
    try:
        async with aiohttp.ClientSession() as session:
            await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"})

            # Scenario B: Mission with 2 confirmed survivors (<6) + thermal candidate
            mid_b = await srv._ensure_active_mission(mission_name="Scenario B Two Survivors", initial_status="ACTIVE")
            fix_b = DeterministicMockROSFixture(mission_id=mid_b, base_timestamp=time.time())
            msgs_b = [
                fix_b.make_confirmed_survivor(survivor_id=1, x=2.5, y=3.2, grid_box="C4", offset_s=0.0),
                fix_b.make_confirmed_survivor(survivor_id=2, x=7.5, y=1.4, grid_box="H2", offset_s=0.05),
                fix_b.make_thermal_candidate_only(candidate_id=-1, x=5.0, y=5.0, offset_s=0.1),
            ]
            assert (await harness.ingest_ros_batch(session, msgs_b))[0] == 200
            assert srv.survivor_engine.confirmed_survivor_count == 2
            assert srv.survivor_engine.unconfirmed_count == 1

            # Scenario C: 6 distinct targets, duplicates, delayed/older ts, LOST -> REACQUIRED, and OOB observation
            await srv._reset_mission()
            mid_c = await srv._ensure_active_mission(mission_name="Scenario C Duplicates & Tracking", initial_status="ACTIVE")
            t0 = time.time()
            fix_c = DeterministicMockROSFixture(mission_id=mid_c, base_timestamp=t0)
            targets_c = [
                (1, 2.5, 3.2, "C4"),
                (2, 7.5, 1.4, "H2"),
                (3, 11.5, 2.5, "L3"),
                (4, 2.5, 9.5, "C10"),
                (5, 7.6, 8.3, "H9"),
                (6, 13.4, 9.6, "N10"),
            ]
            batch_c = [
                fix_c.make_confirmed_survivor(survivor_id=sid, x=x, y=y, grid_box=gb, confidence=0.90, offset_s=0.01 * sid)
                for sid, x, y, gb in targets_c
            ]
            # Duplicate higher-timestamp observations for S01 & S02 + LOST -> REACQUIRED for S03
            batch_c.append(fix_c.make_confirmed_survivor(survivor_id=1, x=2.55, y=3.22, grid_box="C4", confidence=0.95, offset_s=0.5))
            batch_c.append(fix_c.make_confirmed_survivor(survivor_id=3, x=11.5, y=2.5, grid_box="L3", confidence=0.91, status="LOST", offset_s=0.6))
            batch_c.append(fix_c.make_confirmed_survivor(survivor_id=3, x=11.52, y=2.51, grid_box="L3", confidence=0.94, status="REACQUIRED", offset_s=0.7))
            assert (await harness.ingest_ros_batch(session, batch_c))[0] == 200
            assert srv.survivor_engine.confirmed_survivor_count == 6
            assert srv.survivor_engine.survivors["S03"].status == "REACQUIRED"

            # Older delayed update for S01 MUST be rejected by SurvivorEngine without overwriting newer state
            older = fix_c.make_confirmed_survivor(survivor_id=1, x=2.1, y=2.1, grid_box="C3", confidence=0.70, offset_s=0.2)
            assert srv.ros2_manager.ingest_ros_envelope(older)[0] is True  # Transport valid, SurvivorEngine rejects stale overwrite
            assert srv.survivor_engine.survivors["S01"].local_x == pytest.approx(2.55, abs=0.05)

            # Out-of-bounds observation MUST report OUT_OF_BOUNDS cleanly without clamping into A1..O15
            oob_env = build_ros_envelope(
                "survivor_observation",
                {
                    "detections": [{
                        "survivor_id": 88,
                        "position": {"x": 35.0, "y": -4.0, "z": 0.0},
                        "confidence": 0.90,
                        "detection_source": "FUSED",
                        "status": "DETECTED",
                        "is_confirmed": True,
                    }]
                },
                seq=fix_c._next_seq(),
                source_id=fix_c.source_id,
                mission_id=mid_c,
                coord_frame="map",
                timestamp=t0 + 0.8,
            )
            await harness.post_json(session, "/api/ros/ingest", oob_env)
            assert srv.survivor_engine.survivors["S88"].grid_cell == "OUT_OF_BOUNDS"
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task32_scenarios_d_e_f_comm_recovery_transform_and_stale_streams(tmp_path):
    """Scenarios D, E, F: Interruption & recovery, unverified transform, stale map/camera, critical queue protection."""
    harness = DeterministicE2EHarness(tmp_path / "task32_def.db")
    srv = await harness.start()
    try:
        async with aiohttp.ClientSession() as session:
            # Scenario D (Part 1): MAVLink loopback interruption -> STALE -> recovery
            udp_port = reserve_free_udp_port()
            st_sitl, _ = await harness.post_json(
                session,
                "/api/telemetry/source",
                {
                    "telemetry_source": "EXTERNAL_SITL",
                    "endpoint": f"udpin:127.0.0.1:{udp_port}",
                    "action": "connect",
                    "frame_transform": {
                        "verified": True,
                        "origin_offset_x_m": 0.0,
                        "origin_offset_y_m": 0.0,
                        "yaw_offset_deg": 0.0,
                        "landmark_checks": [
                            {"id": "LAUNCH_CENTER", "ned": [-0.55, 0.5, 0.0], "expected_map": [0.5, -0.55]},
                            {"id": "ENTRY_EXIT_A1", "ned": [0.0, 0.5, 0.0], "expected_map": [0.5, 0.0]},
                        ],
                    },
                },
            )
            assert st_sitl == 200
            assert harness.send_mavlink_loopback_burst(udp_port, ticks=3) > 0
            await asyncio.sleep(0.25)
            assert srv.sitl_provider.get_snapshot()["connection_state"] == "CONNECTED"
            # Simulate stream stall cleanly via controllable stale clock check
            srv.sitl_provider._last_heartbeat_mono -= 10.0
            assert srv.sitl_provider.get_snapshot()["connection_state"] == "STALE"
            assert srv.telemetry_source == "EXTERNAL_SITL"  # Never auto-falls back to INTERNAL_SIMULATION

            # Scenario D (Part 2): PriorityMessageQueue protection under burst saturation
            pq = PriorityMessageQueue()
            for i in range(40):
                await pq.put_safety_alert({"type": "safety_alert", "id": f"crit-{i}"})
            for i in range(25):
                await pq.put_high({"type": "survivor_detected", "id": f"S{i:02d}"})
            for i in range(200):
                await pq.put_normal({"type": "telemetry", "seq": i})
            for i in range(100):
                await pq.put_normal({"type": "normal_burst", "seq": i})
            q_metrics = pq.get_metrics()
            assert q_metrics["critical_delivery_failures"] == 0
            assert q_metrics["dropped_safety_count"] == 0
            assert q_metrics["dropped_by_category"]["survivor"] == 0
            assert q_metrics["throttled_by_category"]["telemetry"] > 0
            assert q_metrics["dropped_normal_count"] > 0

            # Scenario E: Invalid / unverified odom transform + Scenario F: stale streams & Mock ROS interrupt/recovery
            assert (await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"}))[0] == 200
            srv.ros2_manager.contract_validator.stale_timeout_sec = 0.25
            t_now = time.time()
            fix = DeterministicMockROSFixture(base_timestamp=t_now)

            # Unverified odom transform -> grid_cell="UNVERIFIED", localization_verified=False
            unv_odom = build_ros_envelope(
                "odometry",
                {"position": {"x": 3.0, "y": 3.0, "z": 1.2}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
                seq=1,
                coord_frame="odom",
                timestamp=t_now,
            )
            st_u, _ = await harness.post_json(session, "/api/ros/ingest", unv_odom)
            assert st_u == 200
            assert srv._latest_telemetry_dict["localization_verified"] is False
            assert srv._latest_telemetry_dict["grid_cell"] == "UNVERIFIED"

            # Stale ROS stream -> connection_state becomes STALE after timeout, recovers on session_reset reconnect
            srv.ros2_manager.last_packet_epoch = t_now - 2.0
            _, st_snap = await harness.get_json(session, "/api/ros/status")
            assert st_snap["connection_state"] == "STALE"

            stale_map = build_ros_envelope(
                "occupancy_grid",
                {"width": 10, "height": 10, "resolution": 0.05, "occupied_cells": [], "free_cells": [[1.0, 1.0]]},
                seq=2,
                timestamp=t_now - 5.0,
            )
            st_sm, res_sm = await harness.post_json(session, "/api/ros/ingest", stale_map)
            assert st_sm == 400 and res_sm["results"][0]["code"] == "STALE_MESSAGE"

            # Recover via fresh reconnect
            fresh_cam = build_ros_envelope(
                "camera_metadata",
                {"camera_id": "rgb", "width": 640, "height": 480, "fps": 12.0},
                seq=1,
                coord_frame="camera_link",
                timestamp=time.time(),
            )
            fresh_cam["session_reset"] = True
            assert (await harness.post_json(session, "/api/ros/ingest", fresh_cam))[0] == 200
            assert srv.ros2_manager.get_status_snapshot()["connection_state"] == "MOCK_ACTIVE"
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task32_scenarios_g_h_i_restrictions_abort_and_time_expiry(tmp_path):
    """Scenarios G, H, I: COMPETITION locks without fake -50 penalty, safe abort, clock limits 300/900/1800."""
    harness = DeterministicE2EHarness(tmp_path / "task32_ghi.db")
    srv = await harness.start()
    try:
        async with aiohttp.ClientSession() as session:
            await harness.post_json(session, "/api/competition/mode", {"operation_mode": "COMPETITION"})
            mid = await srv._ensure_active_mission(mission_name="Scenario GHI Restrictions", initial_status="EXPLORING")
            srv.competition_timer.record_takeoff(now=1_700_000_000.0)

            # Scenario G: Attempted prohibited commands during locked COMPETITION
            assert (await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"}))[0] == 409
            _, st_comp = await harness.get_json(session, "/api/competition/status?include_reference=true")
            assert st_comp["reference_arena"] is None

            async with session.ws_connect(harness.ws_url, headers={"Origin": harness.base_url}) as ws:
                # Try forbidden manual survivor tagging, waypoint edit & mission reset
                await ws.send_json({"action": "simulate_survivor", "params": {"x": 2.0, "y": 2.0}})
                await ws.send_json({"action": "write_waypoints", "params": {"waypoints": [{"x": 1.0, "y": 1.0}]}})
                await ws.send_json({"action": "reset"})
                await asyncio.sleep(0.2)
                # Blocked requests become audit events WITHOUT applying automatic -50 official penalty!
                p_sum = srv.penalty_tracker.summary()
                assert p_sum["raw_penalty_marks"] == 0
                assert p_sum["rejected_attempt_count"] >= 3
                assert srv.survivor_engine.survivor_count == 0
                assert srv.current_mission_id == mid

                # Scenario H: Emergency abort MUST remain allowed and freeze evidence as ABORTED
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Scenario H emergency safety test"}})
                await asyncio.sleep(0.25)
                assert srv.mission_state == MissionState.ABORTED
                assert srv._competition_evidence is not None
                assert srv.allow_physical_commands is False

            # Scenario I: Controllable timer checks (300s setup, 900s fast threshold, 1800s max flight cutoff)
            await srv._reset_mission()
            await harness.post_json(session, "/api/competition/mode", {"operation_mode": "COMPETITION"})
            await srv._ensure_active_mission(mission_name="Scenario I Time Expiry", initial_status="EXPLORING")
            t0 = 1_700_001_000.0
            srv.competition_timer.start_setup(now=t0 - 300.0)
            assert srv.competition_timer.snapshot(now=t0)["setup_remaining_s"] == 0.0
            srv.competition_timer.record_takeoff(now=t0)
            assert srv.competition_timer.snapshot(now=t0 + 899.0)["fast_bonus_eligible"] is True
            assert srv.competition_timer.snapshot(now=t0 + 901.0)["fast_bonus_eligible"] is False
            assert srv.competition_timer.check_cutoff(now=t0 + 1801.0) is True
            ev_exp = await srv._freeze_and_persist_evidence("MAX_FLIGHT_TIME_30M_CUTOFF")
            assert ev_exp["freeze_reason"] == "MAX_FLIGHT_TIME_30M_CUTOFF"
            assert verify_evidence_integrity(ev_exp)[0] is True
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task32_scenarios_j_k_l_restart_replay_isolation_and_legacy_preservation(tmp_path):
    """Scenarios J, K, L: Interrupted shutdown recovery, read-only replay during live mission, legacy 20m/2.5m."""
    db_file = tmp_path / "task32_jkl.db"

    # 0. Seed a legacy 20m / 2.5m historical mission BEFORE testing Scenario J/K/L
    seed_logger = MissionLogger(db_path=str(db_file), recover_interrupted=False)
    seed_logger.start_mission(
        mission_id="LEGACY-20M-01",
        mission_name="Legacy 2.5m Test",
        operating_profile="SIMULATION",
        grid_metadata={"grid_width_meters": 20.0, "grid_height_meters": 20.0, "cell_size_meters": 2.5, "grid_naming": "A1_H8"},
    )
    seed_logger.record_telemetry_dict("LEGACY-20M-01", {"x": 5.0, "y": 5.0, "z": 1.5, "grid_cell": "B2", "telemetry_source": "INTERNAL_SIMULATION"}, force=True)
    seed_logger.finalize_mission_summary("LEGACY-20M-01", final_status="MISSION_COMPLETE")

    # 1. Simulate interrupted active mission (unexpected shutdown without finalize) -> Scenario J
    crash_logger = MissionLogger(db_path=str(db_file), recover_interrupted=False)
    crash_logger.start_mission(mission_id="CRASH-SIM-01", mission_name="Interrupted Flight", operating_profile="SIMULATION")
    crash_logger.update_mission_status("CRASH-SIM-01", "EXPLORING")
    crash_logger.update_competition_state(
        "CRASH-SIM-01",
        operation_mode="COMPETITION",
        timer_state={"takeoff_epoch": time.time() - 45.0, "flight_limit_s": 1800, "setup_limit_s": 300, "fast_bonus_s": 900},
    )
    crash_logger.close()

    # Boot fresh GCSServer -> recover_interrupted_sessions() runs automatically
    harness = DeterministicE2EHarness(db_file)
    srv = await harness.start()
    try:
        rec_m = srv.mission_db.get_mission("CRASH-SIM-01")
        assert rec_m["status"] == "INCOMPLETE_INTERRUPTED"
        rec_sum = srv.mission_db.get_mission_summary("CRASH-SIM-01")
        assert rec_sum["final_status"] == "INCOMPLETE_INTERRUPTED"
        assert rec_m["competition_evidence"] is not None
        assert verify_evidence_integrity(rec_m["competition_evidence"])[0] is True

        async with aiohttp.ClientSession() as session:
            # Scenario K: Start live mission WHILE replaying LEGACY-20M-01 -> zero cross-mutation
            await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"})
            live_mid = await srv._ensure_active_mission(mission_name="Scenario K Concurrent Live", initial_status="ACTIVE")
            _, rep_leg = await harness.get_json(session, "/api/missions/LEGACY-20M-01/replay/metadata")
            assert rep_leg["replay_mode"] == "HISTORICAL_REPLAY"
            assert any("2.5m/cell" in lim for lim in rep_leg.get("limitations", [])) or rep_leg.get("grid_metadata", {}).get("cell_size_meters") == 2.5
            # Replay must leave active live mission & survivors untouched
            assert srv.current_mission_id == live_mid
            assert srv.survivor_engine.survivor_count == 0
            assert srv.mission_state != MissionState.MISSION_COMPLETE

            # Scenario L (1): Cross-mission contamination blocked (wrong mission_id rejected with 409)
            wrong_mid_env = build_ros_envelope(
                "drone_pose",
                {"position": {"x": 2.0, "y": 2.0, "z": 1.2}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
                seq=1,
                mission_id="WRONG-MISSION-999",
                timestamp=time.time(),
            )
            st_wm, res_wm = await harness.post_json(session, "/api/ros/ingest", wrong_mid_env)
            assert st_wm == 409 and res_wm["results"][0]["code"] == "MISSION_ID_MISMATCH"

            # Scenario L (2): Hardware profile blocks MOCK_ROS_INTERFACE & mock ROS envelopes (403)
            await srv.switch_profile("HARDWARE")
            st_hw_sw, _ = await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"})
            assert st_hw_sw == 403
            st_hw_ing, _ = await harness.post_json(session, "/api/ros/ingest", build_ros_envelope("drone_pose", {"position": {"x": 1.0, "y": 1.0, "z": 1.0}}, seq=1, is_mock=True, timestamp=time.time()))
            assert st_hw_ing == 403
            assert srv.allow_physical_commands is False
            assert srv._build_preflight_snapshot()["physical_ready"] is False
    finally:
        await harness.stop()
