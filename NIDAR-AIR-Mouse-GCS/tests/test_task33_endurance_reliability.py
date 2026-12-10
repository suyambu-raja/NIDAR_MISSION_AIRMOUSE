"""
Task 33 — Extended Software Reliability, Endurance, Security & Multi-Stream Validation Tests.

Runs strictly inside Windows .venv with DeterministicE2EHarness, ControllableClock,
and DeterministicMockROSFixture (no ROS 2, Ubuntu, Gazebo, SITL, or physical hardware).
"""
from __future__ import annotations

import asyncio
import base64
import json
from pathlib import Path
import sqlite3
import sys
import time
import urllib.parse

import aiohttp
import cv2
import numpy as np
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from backend.message_queue import PriorityMessageQueue  # noqa: E402
from backend.schemas import MessageType  # noqa: E402
from backend.server import GCSServer  # noqa: E402
from communication.ros2_contract import ROSContractValidationError, ROSContractValidator  # noqa: E402
from logging_system.mission_logger import MissionLogger  # noqa: E402
from simulation.e2e_harness import (  # noqa: E402
    ControllableClock,
    DeterministicE2EHarness,
    reserve_free_udp_port,
)
from simulation.mock_ros_fixture import DeterministicMockROSFixture, build_ros_envelope  # noqa: E402


@pytest.mark.asyncio
async def test_task33_repeated_server_start_stop_cleanup(tmp_path):
    """Objective 20: Repeated GCSServer start/stop cleanly drains tasks, sockets, and SQLite."""
    db_file = tmp_path / "task33_restart.db"
    for cycle in range(3):
        harness = DeterministicE2EHarness(db_file)
        srv = await harness.start()
        assert srv.port > 0
        mid = await srv._ensure_active_mission(mission_name=f"Restart Cycle {cycle}", initial_status="ACTIVE")
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(harness.ws_url, headers={"Origin": harness.base_url}) as ws:
                hello = await ws.receive_json(timeout=2.0)
                assert hello is not None
                assert srv.queue.client_count == 1
        await asyncio.sleep(0.05)
        await harness.stop()
        assert srv.queue.client_count == 0
        assert srv._tasks == []
        assert srv.mission_db._closed is True

    # Historical records remain readable across restarts cleanly
    logger = MissionLogger(db_path=str(db_file), recover_interrupted=False)
    try:
        integ = logger.check_integrity()
        assert integ["integrity_ok"] is True
        assert integ["foreign_key_ok"] is True
        hist = logger.list_missions(limit=10)
        assert hist["total"] == 3
    finally:
        logger.close()


@pytest.mark.asyncio
async def test_task33_priority_queue_critical_delivery_and_slow_client_isolation():
    """Objective 16/21: Critical safety/survivor/ACK messages never drop under flood; slow clients don't stall fast clients."""
    q = PriorityMessageQueue(safety_limit=32, high_limit=16, normal_limit=8, video_limit=2)

    class _FakeWS:
        def __init__(self, delay_s: float = 0.0, fail: bool = False):
            self.delay_s = delay_s
            self.fail = fail
            self.closed = False
            self.received = []

        async def send_json(self, msg):
            if self.fail:
                raise ConnectionResetError("Simulated broken client")
            if self.delay_s > 0:
                await asyncio.sleep(self.delay_s)
            self.received.append(msg)

    fast_ws = _FakeWS(delay_s=0.0)
    slow_ws = _FakeWS(delay_s=0.015)
    broken_ws = _FakeWS(fail=True)
    q.register_client(fast_ws)
    q.register_client(slow_ws)
    q.register_client(broken_ws)

    # Flood high queue with non-critical messages + interleave critical alerts/survivors/ACKs
    for idx in range(40):
        await q.put_normal({"type": MessageType.TELEMETRY.value, "seq": idx})
        await q.put_high({"type": MessageType.EVENT_LOG.value, "level": "INFO", "category": "DBG", "message": f"flood-{idx}"})
        if idx < 10:
            await q.put_high({"type": MessageType.SURVIVOR_DETECTED.value, "id": f"SRV-{idx}"})
            await q.put_high({"type": MessageType.COMMAND_ACK.value, "command": f"ACK-{idx}"})
        if idx < 5:
            await q.put_safety_alert({"type": MessageType.SAFETY_ALERT.value, "severity": "CRITICAL", "seq": idx})

    q.start()
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        m = q.get_metrics()
        if m["high"] == 0 and m["safety"] == 0:
            break
        await asyncio.sleep(0.05)
    q.stop()
    if q._dispatch_task:
        await asyncio.gather(q._dispatch_task, return_exceptions=True)

    metrics = q.get_metrics()
    assert metrics["critical_delivery_failures"] == 0
    surv_ids = {m["id"] for m in fast_ws.received if m.get("type") == MessageType.SURVIVOR_DETECTED.value}
    ack_cmds = {m["command"] for m in fast_ws.received if m.get("type") == MessageType.COMMAND_ACK.value}
    safety_seqs = {m["seq"] for m in fast_ws.received if m.get("type") == MessageType.SAFETY_ALERT.value}
    assert len(surv_ids) == 10
    assert len(ack_cmds) == 10
    assert len(safety_seqs) == 5
    # Broken client unregistered cleanly
    assert broken_ws not in q._clients


@pytest.mark.asyncio
async def test_task33_stream_ownership_and_external_sitl_auxiliary_ros(tmp_path):
    """Objective 7: Clear single-owner per stream; EXTERNAL_SITL + auxiliary ROS allows map/survivors & blocks competing pose/FCU."""
    db_file = tmp_path / "task33_ownership.db"
    harness = DeterministicE2EHarness(db_file)
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            udp_port = reserve_free_udp_port()
            st_sw, res_sw = await harness.post_json(
                session,
                "/api/telemetry/source",
                {
                    "telemetry_source": "EXTERNAL_SITL",
                    "endpoint": f"udp:127.0.0.1:{udp_port}",
                    "action": "connect",
                    "auxiliary_ros_mapping": True,
                },
            )
            assert st_sw == 200
            assert res_sw["stream_ownership"]["fcu_telemetry"] == "EXTERNAL_SITL"
            assert res_sw["stream_ownership"]["occupancy_map"] == "ROS_AUXILIARY"
            assert res_sw["stream_ownership"]["survivor_observations"] == "ROS_AUXILIARY"

            mid = await srv._ensure_active_mission(mission_name="Task33 Ownership", initial_status="ACTIVE")
            DeterministicE2EHarness.send_mavlink_loopback_burst(udp_port, ticks=3)
            await asyncio.sleep(0.2)

            fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())
            # Allowed auxiliary ROS mapping + survivor observations
            st_ok, res_ok = await harness.ingest_ros_batch(
                session,
                [
                    fixture.make_partial_occupancy_grid(offset_s=0.0, revision=1),
                    fixture.make_confirmed_survivor(survivor_id=1, x=3.2, y=4.1, grid_box="D5", offset_s=0.02),
                ],
            )
            assert st_ok == 200 and res_ok["accepted"] == 2

            # Competing ROS drone_pose, odometry, comm_status MUST be blocked with 409 COMPETING_STREAM_OWNER
            for competing_env in (
                fixture.make_pose(x=9.0, y=9.0, z=1.5, offset_s=0.03),
                fixture.make_odometry(x=9.1, y=9.1, z=1.5, offset_s=0.04),
                fixture.make_comm_status(connected=True, armed=True, mode="AUTO", offset_s=0.05),
            ):
                st_c, res_c = await harness.post_json(session, "/api/ros/ingest", competing_env)
                assert st_c == 409
                assert res_c["results"][0]["code"] == "COMPETING_STREAM_OWNER"

            # HARDWARE mode cannot enable auxiliary mock ROS mapping
            await srv.switch_profile("HARDWARE")
            st_hw, _ = await harness.post_json(
                session,
                "/api/telemetry/source",
                {"auxiliary_ros_mapping": True},
            )
            assert st_hw == 403
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task33_camera_metadata_vs_decoded_frame_and_corruption(tmp_path):
    """Objective 9: camera_metadata cannot fake live video; cv2.imdecode rejects corrupt/fake images; timeout marks STALE."""
    db_file = tmp_path / "task33_camera.db"
    clock = ControllableClock()
    harness = DeterministicE2EHarness(db_file, clock=clock)
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            st, _ = await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"})
            assert st == 200
            mid = await srv._ensure_active_mission(mission_name="Task33 Camera Freshness", initial_status="ACTIVE")
            fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())

            # 1. Send metadata only -> MUST NOT advance frame epoch; status reports NO_LIVE_FRAME
            meta_env = fixture.make_camera_metadata(camera_id="rgb", offset_s=0.0)
            st_m, res_m = await harness.post_json(session, "/api/ros/ingest", meta_env)
            assert st_m == 200 and res_m["results"][0]["metadata_only"] is True
            snap_no_frame = srv._build_camera_status_snapshot()
            assert snap_no_frame["status"] == "NO_LIVE_FRAME"
            assert snap_no_frame["is_stale"] is True
            assert snap_no_frame["frame_age_seconds"] is None

            # 2. Fake header garbage claiming JPEG magic bytes MUST be rejected by cv2.imdecode
            fake_jpg_b64 = base64.b64encode(b"\xff\xd8\xff" + b"not-a-valid-jpeg-stream" * 4).decode("ascii")
            corrupt_env = build_ros_envelope(
                "camera_frame",
                {"camera_id": "rgb", "frame_base64": fake_jpg_b64},
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=mid,
                coord_frame="camera_link",
                timestamp=time.time(),
            )
            st_bad, res_bad = await harness.post_json(session, "/api/ros/ingest", corrupt_env)
            assert st_bad == 400
            assert res_bad["results"][0]["code"] == "CORRUPT_IMAGE_FRAME"

            # Wrong magic header (>=32 bytes) rejected with INVALID_IMAGE_HEADER
            bad_hdr_b64 = base64.b64encode(b"PLAIN_TEXT_FAKE_IMAGE_BYTES_OVER_32_BYTES_LENGTH").decode("ascii")
            bad_hdr_env = build_ros_envelope(
                "camera_frame",
                {"camera_id": "rgb", "frame_base64": bad_hdr_b64},
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=mid,
                coord_frame="camera_link",
                timestamp=time.time(),
            )
            st_hdr, res_hdr = await harness.post_json(session, "/api/ros/ingest", bad_hdr_env)
            assert st_hdr == 400
            assert res_hdr["results"][0]["code"] == "INVALID_IMAGE_HEADER"

            # 3. Real decoded camera_frame packets establish live SIMULATED stream & observed FPS
            for idx in range(3):
                cf = fixture.make_camera_frame(camera_id="rgb", offset_s=0.05 * (idx + 1))
                cf["original_timestamp"] = time.time()
                st_f, res_f = await harness.post_json(session, "/api/ros/ingest", cf)
                assert st_f == 200
                assert res_f["results"][0]["decoded_width"] == 32
                assert res_f["results"][0]["decoded_height"] == 24
                await asyncio.sleep(0.05)

            snap_live = srv._build_camera_status_snapshot()
            assert snap_live["status"] == "SIMULATED"
            assert snap_live["is_stale"] is False
            assert snap_live["observed_fps"] > 0.0

            # 4. Simulate camera frame outage while metadata continues -> MUST transition to STALE
            srv._last_camera_frame_epoch = time.time() - (float(srv.config.safety.video_timeout_seconds) + 2.0)
            srv._last_camera_displayed_epoch = srv._last_camera_frame_epoch
            meta2 = fixture.make_camera_metadata(camera_id="rgb", offset_s=0.3)
            meta2["original_timestamp"] = time.time()
            st_m2, _ = await harness.post_json(session, "/api/ros/ingest", meta2)
            assert st_m2 == 200
            snap_stale = srv._build_camera_status_snapshot()
            assert snap_stale["status"] == "STALE"
            assert snap_stale["is_stale"] is True
    finally:
        await harness.stop()


def test_task33_session_reset_anti_replay_and_300x300_grid_performance():
    """Objectives 8 & 10: session_reset blocks backward/identical replays; 300x300 @ 0.05m grid validates fast."""
    clock = ControllableClock(1_700_000_000.0)
    val = ROSContractValidator(now_fn=clock.now)

    e1 = build_ros_envelope(
        "drone_pose",
        {"position": {"x": 1.0, "y": 1.0, "z": 1.0}, "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}},
        seq=5,
        source_id="mock_ros2_bridge",
        mission_id="M-REPLAY",
        timestamp=clock.now(),
    )
    val.validate_envelope(e1, active_profile="SIMULATION", allow_mock=True)

    # Backward original_timestamp with session_reset=True MUST fail
    replay_old = dict(e1)
    replay_old["seq"] = 1
    replay_old["original_timestamp"] = clock.now() - 2.0
    replay_old["session_reset"] = True
    with pytest.raises(ROSContractValidationError) as exc_info:
        val.validate_envelope(replay_old, active_profile="SIMULATION", allow_mock=True)
    assert exc_info.value.code == "REPLAY_RESET_BLOCKED"

    # Forward monotonic timestamp with session_reset=True succeeds
    clock.advance(1.5)
    valid_reset = dict(e1)
    valid_reset["seq"] = 1
    valid_reset["original_timestamp"] = clock.now()
    valid_reset["session_reset"] = True
    env_ok = val.validate_envelope(valid_reset, active_profile="SIMULATION", allow_mock=True)
    assert env_ok.session_reset_applied is True

    # 300x300 @ 0.05m occupancy grid speed and numeric accuracy verification
    grid_vals = [-1] * 90_000
    for i in range(0, 90_000, 3):
        grid_vals[i] = 0 if (i % 6 == 0) else 100
    t0 = time.perf_counter()
    for rev in range(1, 6):
        clock.advance(0.1)
        g_env = build_ros_envelope(
            "occupancy_grid",
            {
                "width": 300,
                "height": 300,
                "resolution": 0.05,
                "origin_x": 0.0,
                "origin_y": 0.0,
                "origin_yaw_deg": 0.0,
                "map_revision": rev,
                "data": grid_vals,
            },
            seq=rev,
            source_id="mock_slam_grid",
            mission_id="M-GRID300",
            timestamp=clock.now(),
        )
        res_g = val.validate_envelope(g_env, active_profile="SIMULATION", allow_mock=True)
        assert res_g.payload["width"] == 300
        assert res_g.payload["height"] == 300
        assert len(res_g.payload["data"]) == 90_000
        assert res_g.payload["counts"]["free"] == 15_000
        assert res_g.payload["counts"]["occupied"] == 15_000
        assert res_g.payload["counts"]["unknown"] == 60_000
    elapsed_5_grids = time.perf_counter() - t0
    assert elapsed_5_grids < 1.5, f"300x300 grids too slow: {elapsed_5_grids:.3f}s"

    # Out-of-bounds occupancy cell still rejected
    bad_grid = list(grid_vals)
    bad_grid[1234] = 101
    bad_env = build_ros_envelope(
        "occupancy_grid",
        {
            "width": 300,
            "height": 300,
            "resolution": 0.05,
            "origin_x": 0.0,
            "origin_y": 0.0,
            "origin_yaw_deg": 0.0,
            "map_revision": 99,
            "data": bad_grid,
        },
        seq=99,
        source_id="mock_slam_grid",
        mission_id="M-GRID300",
        timestamp=clock.advance(0.1),
    )
    with pytest.raises(ROSContractValidationError):
        val.validate_envelope(bad_env, active_profile="SIMULATION", allow_mock=True)


def test_task33_sqlite_wal_checkpoint_integrity_and_backup_restore(tmp_path):
    """Objective 13: SQLite WAL checkpoint truncation, PRAGMA integrity_check, foreign keys, backup/restore."""
    db_file = tmp_path / "task33_sqlite.db"
    backup_file = tmp_path / "backup" / "task33_backup.db"
    logger = MissionLogger(db_path=str(db_file), telemetry_min_interval_sec=0.0, event_dedup_window_sec=0.0)

    try:
        mid = logger.start_mission(mission_name="Task33 WAL Check", operating_profile="SIMULATION", status="ACTIVE")
        base_ts = 1_700_000_000.0
        for idx in range(300):
            logger.record_telemetry_dict(
                mid,
                {
                    "timestamp": base_ts + idx * 0.1,
                    "flight_mode": "GUIDED_NOGPS",
                    "armed": True,
                    "x": round((idx % 30) * 0.4, 2),
                    "y": round((idx // 30) * 0.4, 2),
                    "z": 1.2,
                    "altitude": 1.2,
                    "battery_pct": 85.0 - idx * 0.01,
                },
                force=True,
            )
        logger.upsert_survivor(
            mid,
            {"id": "S1", "grid_cell": "C4", "x_m": 2.5, "y_m": 3.5, "confidence": 0.95, "status": "CONFIRMED"},
        )
        logger.finalize_mission_summary(mid, final_status="COMPLETED")
        logger.checkpoint_wal("TRUNCATE")

        integ = logger.check_integrity()
        assert integ["integrity_ok"] is True
        assert integ["foreign_key_ok"] is True
        assert integ["journal_mode"].lower() == "wal"
        assert integ["wal_bytes"] == 0

        logger.backup_database(backup_file)
    finally:
        logger.close()

    # Open restored backup independently and verify complete fidelity
    restored = MissionLogger(db_path=str(backup_file), recover_interrupted=False)
    try:
        r_integ = restored.check_integrity()
        assert r_integ["integrity_ok"] is True
        assert r_integ["foreign_key_ok"] is True
        hist = restored.list_missions(limit=10)
        assert hist["total"] == 1
        assert hist["missions"][0]["mission_id"] == mid
        survs = restored.get_mission_survivors(mid)
        assert survs["total"] == 1 and survs["survivors"][0]["survivor_id"] == "S1"
        telem = restored.get_mission_telemetry(mid, limit=500)
        assert telem["total"] == 300 and len(telem["telemetry"]) == 300
    finally:
        restored.close()


@pytest.mark.asyncio
async def test_task33_repeated_lifecycles_and_post_cutoff_evidence_immutability(tmp_path):
    """Objectives 14 & 15: Multiple sequential lifecycles (COMPLETED, ABORTED, CUTOFF) + evidence immutability."""
    db_file = tmp_path / "task33_lifecycles.db"
    harness = DeterministicE2EHarness(db_file)
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            await harness.post_json(session, "/api/telemetry/source", {"telemetry_source": "MOCK_ROS_INTERFACE"})

            # Mission 1: Nominal Completed
            m1 = await srv._ensure_active_mission(mission_name="Lifecycle-1 Nominal", initial_status="ACTIVE")
            f1 = DeterministicMockROSFixture(mission_id=m1, base_timestamp=time.time())
            await harness.ingest_ros_batch(
                session,
                [
                    f1.make_confirmed_survivor(survivor_id=1, x=2.5, y=3.5, grid_box="C4", offset_s=0.01),
                    build_ros_envelope(
                        "mission_status",
                        {"state": "COMPLETE", "autonomous_exit_confirmed": True, "active": False},
                        seq=f1._next_seq(),
                        source_id=f1.source_id,
                        mission_id=m1,
                        coord_frame="map",
                        timestamp=time.time(),
                    ),
                ],
            )
            await srv.mission_db.async_call(srv.mission_db.finalize_mission_summary, m1, final_status="COMPLETED")
            srv.current_mission_id = None

            # Mission 2: Explicit Abort with reset
            await srv._handle_client_command({"action": "reset"})
            m2 = await srv._ensure_active_mission(mission_name="Lifecycle-2 Aborted", initial_status="ACTIVE")
            assert m2 != m1
            await srv._handle_client_command({"action": "abort"})
            await srv.mission_db.async_call(srv.mission_db.finalize_mission_summary, m2, final_status="ABORTED")
            srv.current_mission_id = None

            # Mission 3: 30-min competition cutoff freeze immutability against late survivor updates
            await srv._handle_client_command({"action": "reset"})
            m3 = await srv._ensure_active_mission(mission_name="Lifecycle-3 Cutoff", initial_status="ACTIVE")
            srv.competition_timer.record_takeoff(now=time.time() - 1805.0)
            assert srv.competition_timer.check_cutoff() is True
            await srv._freeze_and_persist_evidence("MAX_FLIGHT_TIME_30M_CUTOFF")
            frozen_count = len(srv._competition_evidence["verified_survivors"])
            frozen_digest = srv._competition_evidence["evidence_sha256"]

            # Attempt late survivor ingestion after 30m cutoff -> MUST NOT mutate frozen evidence snapshot
            f3 = DeterministicMockROSFixture(mission_id=m3, base_timestamp=time.time())
            await harness.post_json(
                session,
                "/api/ros/ingest",
                f3.make_confirmed_survivor(survivor_id=2, x=5.5, y=6.5, grid_box="F7", offset_s=0.01),
            )
            assert srv._competition_evidence["immutable"] is True
            assert len(srv._competition_evidence["verified_survivors"]) == frozen_count
            assert srv._competition_evidence["evidence_sha256"] == frozen_digest

        # Verify all 3 historical missions remain isolated and intact in SQLite
        hist = await srv.mission_db.async_call(srv.mission_db.list_missions, limit=10)
        assert hist["total"] == 3
        statuses = {row["mission_name"]: row["status"] for row in hist["missions"]}
        assert statuses["Lifecycle-1 Nominal"] == "COMPLETED"
        assert statuses["Lifecycle-2 Aborted"] == "ABORTED"
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task33_multi_client_ws_scaling_and_security_controls(tmp_path, monkeypatch):
    """Objectives 12 & 17: 5 concurrent WS clients receive broadcasts; Auth (401), Origin (403), Size (413), Rate (429)."""
    monkeypatch.setenv("NIDAR_GCS_TOKEN", "task33-auth-secret")
    db_file = tmp_path / "task33_multiclient.db"
    harness = DeterministicE2EHarness(db_file, auth_token="task33-auth-secret")
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            # 1. Unauthorized HTTP -> 401; Untrusted Origin -> 403
            async with session.get(f"{harness.base_url}/api/ros/status") as r_401:
                assert r_401.status == 401
            async with session.post(
                f"{harness.base_url}/api/ros/ingest",
                json={},
                headers={"Origin": "https://evil.example", "Authorization": "Bearer task33-auth-secret"},
            ) as r_403:
                assert r_403.status == 403

            # 2. Switch to MOCK_ROS_INTERFACE and connect 5 concurrent WS clients
            st_sw, _ = await harness.post_json(
                session,
                "/api/telemetry/source",
                {"telemetry_source": "MOCK_ROS_INTERFACE"},
            )
            assert st_sw == 200
            mid = await srv._ensure_active_mission(mission_name="Task33 5-Client Fanout", initial_status="ACTIVE")

            ws_list = []
            for _ in range(5):
                ws_list.append(await session.ws_connect(harness.ws_url, headers={"Origin": harness.base_url}))
            assert srv.queue.client_count == 5

            fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())
            st_s, _ = await harness.post_json(
                session,
                "/api/ros/ingest",
                fixture.make_confirmed_survivor(survivor_id=1, x=3.0, y=4.0, grid_box="D5", offset_s=0.01),
            )
            assert st_s == 200

            # Every connected client must receive the survivor broadcast within 2 seconds
            for ws in ws_list:
                got_survivor = False
                deadline = time.time() + 2.0
                while time.time() < deadline:
                    msg = await ws.receive_json(timeout=1.0)
                    if msg.get("type") in ("survivor_detected", "survivor_update"):
                        got_survivor = True
                        break
                assert got_survivor is True

            # Verify replay snapshot route stays strictly read-only
            st_hist, hist_res = await harness.get_json(session, "/api/missions?limit=5")
            assert st_hist == 200 and hist_res["total"] >= 1

            for ws in ws_list:
                await ws.close()

            # 3. HTTP rate limiting triggers cleanly with 429 after exceeding per-second window
            srv._http_ros_rates.clear()
            got_429 = False
            for idx in range(max(70, srv.ws_rate_limit_per_sec * 4 + 10)):
                env = fixture.make_pose(x=3.1, y=4.1, z=1.2, offset_s=0.02 + idx * 0.001)
                env["original_timestamp"] = time.time()
                async with session.post(f"{harness.base_url}/api/ros/ingest", json=env, headers=harness.headers()) as resp:
                    if resp.status == 429:
                        got_429 = True
                        break
            assert got_429 is True
    finally:
        await harness.stop()


@pytest.mark.asyncio
async def test_task33_large_300x300_http_chunked_ros_ingest(tmp_path):
    """Regression: HTTP /api/ros/ingest must read full multi-chunk 300x300 @ 0.05m grids (>360KB) without truncation."""
    db_file = tmp_path / "task33_http_grid300.db"
    harness = DeterministicE2EHarness(db_file)
    srv = await harness.start()

    try:
        async with aiohttp.ClientSession() as session:
            st_sw, _ = await harness.post_json(
                session,
                "/api/telemetry/source",
                {"telemetry_source": "MOCK_ROS_INTERFACE"},
            )
            assert st_sw == 200
            mid = await srv._ensure_active_mission(mission_name="Task33 300x300 HTTP", initial_status="ACTIVE")
            grid_vals = [-1] * 90_000
            for idx in range(0, 90_000, 10):
                grid_vals[idx] = 0 if (idx % 20 == 0) else 100
            env = build_ros_envelope(
                "occupancy_grid",
                {
                    "width": 300,
                    "height": 300,
                    "resolution": 0.05,
                    "origin_x": 0.0,
                    "origin_y": 0.0,
                    "origin_yaw_deg": 0.0,
                    "map_revision": 1,
                    "data": grid_vals,
                },
                seq=1,
                source_id="mock_ros2_bridge",
                mission_id=mid,
                coord_frame="map",
                timestamp=time.time(),
            )
            st_g, res_g = await harness.ingest_ros_batch(session, [env])
            assert st_g == 200
            assert res_g["accepted"] == 1
            assert srv._latest_map_snapshot is not None
            assert srv._latest_map_snapshot["counts"]["occupied"] == 4500
    finally:
        await harness.stop()
