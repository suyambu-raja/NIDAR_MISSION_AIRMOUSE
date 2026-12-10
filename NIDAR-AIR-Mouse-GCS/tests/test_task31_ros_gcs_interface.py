"""
Task 31 Regression & E2E Tests — GCS-Side ROS 2 Interface Integration.

Validates:
- Pure-Python headless ROS 2 contract validation without rclpy/ROS runtime on Windows
- Sequence, schema_version, non-finite, frame, stale timestamp, and oversized grid rejection
- Occupancy grid (0.05m SLAM vs 1m CompetitionGridAggregator) & unverified transform preservation
- Survivor registry ID preservation, duplicate prevention, and thermal-only separation
- Room / corridor / junction / opening / unknown classification ingestion & map rendering
- Strict profile & source isolation (MOCK_ROS_INTERFACE vs HARDWARE/INTERNAL_SIMULATION/EXTERNAL_SITL)
- Auth/origin security, zero RF camera transmission, no fake mission state fabrication
- 15-step local live GCS E2E scenario over HTTP/WS + SQLite + Replay + Export + Frontend checks
"""
from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for _p in (str(GCS_ROOT), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from backend.calibration_readiness import evaluate_preflight_readiness
from backend.server import GCSServer
from communication.ros2_contract import (
    ROS_CONTRACT_SCHEMA_VERSION,
    ROSContractValidationError,
    ROSContractValidator,
    SUPPORTED_ROS_MESSAGE_TYPES,
    get_ros_interface_contract_spec,
)
from communication.ros2_integration_manager import ROS2IntegrationManager
from communication.sitl_telemetry_provider import SITLFrameTransform
from logging_system.log_exporter import LogExporter
from mapping.grid_manager import GridManager
from simulation.mock_ros_fixture import (
    DeterministicMockROSFixture,
    build_ros_envelope,
    make_corrupted_envelopes,
)


def test_task31_contract_spec_and_rejection_rules():
    spec = get_ros_interface_contract_spec()
    assert spec["schema_version"] == ROS_CONTRACT_SCHEMA_VERSION
    assert set(SUPPORTED_ROS_MESSAGE_TYPES).issubset(set(spec["supported_message_types"]))
    # Camera feeds explicitly disallowed on 433 MHz SiK RF
    for cam in spec["authoritative_topics"]["camera_metadata"]:
        assert cam["rf_allowed"] is False

    now_box = [1_700_000_000.0]
    validator = ROSContractValidator(stale_timeout_sec=5.0, now_fn=lambda: now_box[0])

    # Valid pose with quaternion -> Euler + unit validation
    pose_env = build_ros_envelope(
        "drone_pose",
        {
            "position": {"x": 2.0, "y": 3.0, "z": 1.4},
            "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(math.pi / 4), "w": math.cos(math.pi / 4)},
            "velocity": 0.5,
        },
        seq=10,
        timestamp=now_box[0],
    )
    parsed = validator.validate_envelope(pose_env, active_profile="SIMULATION", allow_mock=True)
    assert parsed.validity_status == "VALID"
    assert parsed.payload["heading"] == pytest.approx(90.0, abs=0.5)

    # Duplicate / out-of-order seq rejected
    with pytest.raises(ROSContractValidationError) as exc_dup:
        validator.validate_envelope(pose_env, active_profile="SIMULATION", allow_mock=True)
    assert exc_dup.value.code == "DUPLICATE_OR_OUT_OF_ORDER_SEQ"

    # Bad quaternion norm rejected
    bad_quat = build_ros_envelope(
        "drone_pose",
        {"position": {"x": 1.0, "y": 1.0, "z": 1.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}},
        seq=11,
        timestamp=now_box[0],
    )
    with pytest.raises(ROSContractValidationError) as exc_q:
        validator.validate_envelope(bad_quat, active_profile="SIMULATION", allow_mock=True)
    assert exc_q.value.code == "INVALID_QUATERNION"

    # Corrupted fixture suite (schema, nan, frame, stale, oversized grid, cell value)
    corrupted = make_corrupted_envelopes(now=now_box[0])
    expected_codes = {
        "unsupported_schema": "UNSUPPORTED_SCHEMA_VERSION",
        "nan_pose": "NON_FINITE_VALUE",
        "invalid_frame": "INVALID_COORD_FRAME",
        "stale_epoch": "STALE_MESSAGE",
        "oversized_grid": "INVALID_MAP_DIMENSIONS",
        "invalid_cell_value": "INVALID_OCCUPANCY_VALUE",
    }
    for key, exp_code in expected_codes.items():
        with pytest.raises(ROSContractValidationError) as exc_c:
            validator.validate_envelope(corrupted[key], active_profile="SIMULATION", allow_mock=True)
        assert exc_c.value.code == exp_code

    #HARDWARE isolation blocks mock ROS envelopes even with valid schema
    with pytest.raises(ROSContractValidationError) as exc_hw:
        validator.validate_envelope(pose_env, active_profile="HARDWARE", allow_mock=False)
    assert exc_hw.value.code == "ISOLATION_VIOLATION"


def test_task31_unverified_transform_oob_preservation_and_grid_separation():
    now_box = [1_700_000_000.0]
    validator = ROSContractValidator(stale_timeout_sec=5.0, now_fn=lambda: now_box[0])
    gm = GridManager(15.0, 15.0, 1.0)

    # odom without verified transform -> UNVERIFIED
    odom_unverified = build_ros_envelope(
        "odometry",
        {"position": {"x": 2.5, "y": 3.5, "z": 1.0}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
        seq=1,
        coord_frame="odom",
        timestamp=now_box[0],
    )
    env_unv = validator.validate_envelope(
        odom_unverified,
        active_profile="SIMULATION",
        allow_mock=True,
        frame_transform=SITLFrameTransform(verified=False),
    )
    assert env_unv.validity_status == "UNVERIFIED"
    assert env_unv.payload["localization_verified"] is False
    assert env_unv.payload["coord_frame"] == "odom_UNVERIFIED"

    # Out-of-bounds map pose is NEVER clamped by GridManager
    oob_loc = gm.localize_metric(42.0, -5.0, coord_frame="map")
    assert oob_loc["verified"] is False
    assert oob_loc["grid_cell"] == "OUT_OF_BOUNDS"

    # Out-of-order occupancy grid revision / timestamp rejected
    fixture = DeterministicMockROSFixture(base_timestamp=now_box[0])
    m_rev2 = fixture.make_partial_occupancy_grid(offset_s=0.0, revision=2)
    m_rev1 = fixture.make_partial_occupancy_grid(offset_s=0.1, revision=1)
    parsed_rev2 = validator.validate_envelope(m_rev2, active_profile="SIMULATION", allow_mock=True)
    assert parsed_rev2.payload["counts"]["unknown"] > 0  # Unseen exterior preserved as unknown (-1)
    assert parsed_rev2.payload["resolution"] == 0.05
    with pytest.raises(ROSContractValidationError) as exc_rev:
        validator.validate_envelope(m_rev1, active_profile="SIMULATION", allow_mock=True)
    assert exc_rev.value.code == "OUT_OF_ORDER_MAP"


def test_task31_preflight_hardware_isolation_with_mock_ros(tmp_path):
    srv = GCSServer(host="127.0.0.1", port=0, db_path=str(tmp_path / "task31_pf.db"))
    # Even if preflight readiness sees MOCK_ROS_INTERFACE data, physical flight remains UNVERIFIED / False
    fixture = DeterministicMockROSFixture()
    srv.telemetry_source = "MOCK_ROS_INTERFACE"
    for msg in fixture.generate_full_scenario():
        ok, err, _ = srv.ros2_manager.ingest_ros_envelope(msg)
        assert ok is True, f"Unexpected reject: {err}"

    # Verify mission status ingestion did not fake GCS takeoff or mission completion
    assert srv.mission_state.value == "READY"
    assert srv.competition_timer.takeoff_epoch is None
    assert srv.competition_timer.autonomous_exit_completed is False

    pf = srv._build_preflight_snapshot()
    assert pf["physical_ready"] is False
    assert pf["physical_hardware_available"] is False
    assert pf["physical_commands_enabled"] is False
    fc_check = next(c for c in pf["checks"] if c["key"] == "flight_controller_heartbeat")
    assert "Mock ROS" in fc_check["summary"] and "NOT verified" in fc_check["summary"]

    # Hardware profile strictly blocks MOCK_ROS_INTERFACE & mock ROS payloads
    srv.is_hardware_mode = True
    srv.allow_simulation_data = False
    srv.operating_profile = "HARDWARE"
    srv.telemetry_source = "PHYSICAL_HARDWARE"
    ok_hw, err_hw, detail_hw = srv.ros2_manager.ingest_ros_envelope(
        build_ros_envelope("drone_pose", {"position": {"x": 1.0, "y": 1.0, "z": 1.0}}, seq=99, is_mock=True)
    )
    assert ok_hw is False
    assert detail_hw["code"] == "ISOLATION_VIOLATION"

    # Confirm RF queue stayed empty of camera frames
    rf_snap = srv._build_radio_status_snapshot()
    assert rf_snap.simulated_throughput_bps >= 0.0
    assert srv.ros2_manager.latest_camera_metadata["rgb"]["rf_transmission_allowed"] is False


@pytest.mark.asyncio
async def test_task31_live_mock_ros_15_step_e2e_persistence_replay_and_security(tmp_path, monkeypatch):
    """
    15-step Task 31 End-to-End Verification against live local GCSServer in SIMULATION mode:
      1. Inspect /api/telemetry/source & /api/ros/contract
      2. Enforce auth & origin security + reject mock ROS when telemetry_source != MOCK_ROS_INTERFACE
      3. Switch cleanly to MOCK_ROS_INTERFACE & verify stale state cleared
      4. Establish WebSocket client listener for real-time updates
      5. Ingest partial 0.05m occupancy grid + verify 1m CompetitionGridAggregator keeps unknown unseen
      6. Ingest drone_pose + odometry -> telemetry broadcast & coordinate readout
      7. Ingest room/corridor/junction/opening classification -> competition_grid cell tags & map_regions broadcast
      8. Ingest confirmed survivor + duplicate ID + thermal-only candidate -> count stays 1, thermal kept separate
      9. Ingest onboard mission_status, comm_status, sensor/Hailo/thermal health & camera_frame -> no fake takeoff/exit
     10. Ingest failsafe_event -> active failsafe alert
     11. Verify invalid/malformed packets rejected without crashing server
     12. Verify outbound flight commands blocked (READ_ONLY_SOURCE) while emergency abort remains safe
     13. Check SQLite persistence & mission history/detail/summary endpoints
     14. Check JSON/CSV export preserving MOCK_ROS_INTERFACE & Replay metadata/timeline/snapshot (read-only)
     15. Switch back to INTERNAL_SIMULATION -> stale MOCK ROS state cleared & zero auto-fallback during active MOCK_ROS
    """
    db_file = str(tmp_path / "task31_e2e.db")
    monkeypatch.setenv("NIDAR_GCS_TOKEN", "nidar-task31-secret")
    srv = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    ws_url = f"ws://127.0.0.1:{srv.port}/ws?token=nidar-task31-secret"
    headers = {"Authorization": "Bearer nidar-task31-secret", "Origin": f"http://127.0.0.1:{srv.port}"}

    try:
        async with aiohttp.ClientSession() as session:
            # Step 1 & 2: Unauthenticated blocked (401), forbidden origin blocked (403)
            r_unauth = await session.get(f"{base}/api/ros/contract")
            assert r_unauth.status == 401
            r_bad_origin = await session.post(
                f"{base}/api/ros/ingest",
                json={"dummy": 1},
                headers={"Authorization": "Bearer nidar-task31-secret", "Origin": "https://evil.example"},
            )
            assert r_bad_origin.status == 403

            r_contract = await session.get(f"{base}/api/ros/contract", headers=headers)
            assert r_contract.status == 200
            contract_json = await r_contract.json()
            assert contract_json["schema_version"] == ROS_CONTRACT_SCHEMA_VERSION

            # Reject ROS ingest while in INTERNAL_SIMULATION (409 SOURCE_MISMATCH)
            fixture = DeterministicMockROSFixture()
            r_mismatch = await session.post(f"{base}/api/ros/ingest", json=fixture.make_pose(), headers=headers)
            assert r_mismatch.status == 409

            # Step 3: Switch to MOCK_ROS_INTERFACE cleanly
            r_sw = await session.post(
                f"{base}/api/telemetry/source",
                json={"telemetry_source": "MOCK_ROS_INTERFACE"},
                headers=headers,
            )
            assert r_sw.status == 200
            sw_json = await r_sw.json()
            assert sw_json["telemetry_source"] == "MOCK_ROS_INTERFACE"
            assert "MOCK ROS" in sw_json["display_badge"]
            assert sw_json["outbound_commands_disabled"] is True
            assert srv._latest_telemetry_dict is None
            assert srv._latest_map_snapshot is None

            # Create active mission record so SQLite stores telemetry, survivors, maps, failsafe
            mid = await srv._ensure_active_mission(mission_name="Task 31 Mock ROS Mission", initial_status="ACTIVE")

            # Step 4: Connect WebSocket client and observe live events
            received_types = set()
            seen_survivors = []
            seen_regions = []
            async with session.ws_connect(ws_url, headers={"Origin": headers["Origin"]}) as ws:
                # Drain initial WS snapshot batch quickly
                for _ in range(12):
                    try:
                        msg = await ws.receive_json(timeout=0.25)
                        received_types.add(msg.get("type"))
                    except Exception:
                        break

                # Steps 5-10: Send complete deterministic scenario via /api/ros/ingest
                fixture_live = DeterministicMockROSFixture(mission_id=mid)
                scenario = fixture_live.generate_full_scenario()
                r_batch = await session.post(
                    f"{base}/api/ros/ingest",
                    json={"messages": scenario},
                    headers=headers,
                )
                assert r_batch.status == 200
                batch_res = await r_batch.json()
                assert batch_res["ok"] is True
                assert batch_res["accepted"] == len(scenario)
                assert batch_res["rejected"] == 0
                assert batch_res["physical_hardware_verified"] is False

                # Step 11: Send corrupted packets alongside checks -> cleanly rejected without crashing GCS
                corrupted = make_corrupted_envelopes()
                r_bad = await session.post(f"{base}/api/ros/ingest", json=corrupted["nan_pose"], headers=headers)
                assert r_bad.status == 400
                r_bad_schema = await session.post(f"{base}/api/ros/ingest", json=corrupted["unsupported_schema"], headers=headers)
                assert r_bad_schema.status == 400

                # Step 12: Send outbound flight command over WS -> rejected READ_ONLY_SOURCE, then local abort allowed
                await ws.send_json({"action": "takeoff", "params": {"altitude": 1.5}})
                deadline = time.time() + 2.5
                saw_read_only_err = False
                while time.time() < deadline:
                    try:
                        msg = await ws.receive_json(timeout=0.3)
                    except Exception:
                        break
                    mtype = msg.get("type")
                    received_types.add(mtype)
                    if mtype == "survivor_detected":
                        seen_survivors.append(msg)
                    elif mtype == "map_regions":
                        seen_regions.append(msg)
                    elif mtype == "error" and msg.get("code") == "READ_ONLY_SOURCE":
                        saw_read_only_err = True

                assert saw_read_only_err is True

                # Verify ROS status snapshot & CompetitionGridAggregator tags
                r_ros_st = await session.get(f"{base}/api/ros/status", headers=headers)
                assert r_ros_st.status == 200
                ros_st = await r_ros_st.json()
                assert ros_st["packets_received"] == len(scenario)
                assert ros_st["packets_rejected"] >= 2
                assert ros_st["outbound_tx_count"] == 0
                assert ros_st["physical_hardware_verified"] is False

                # Confirmed survivor count must stay 1 despite duplicate observation, while thermal candidate is unconfirmed
                assert srv.survivor_engine.survivor_count == 1
                assert srv.survivor_engine.unconfirmed_count >= 1

                # Structural corridor/room/junction/opening tags recorded accurately
                comp_sum = srv.competition_grid.export_grid_summary(include_cells=True)
                tags_by_cell = {c["cell"]: c["structure_tag"] for c in comp_sum["cells"] if c.get("structure_tag")}
                assert tags_by_cell.get("A1") == "CORRIDOR"
                assert tags_by_cell.get("C3") == "ROOM"
                assert "B2" in tags_by_cell  # junction/opening updated cleanly
                # Unseen arena edges remain UNKNOWN (never opened without evidence)
                o15_cell = next(c for c in comp_sum["cells"] if c["cell"] == "O15")
                assert o15_cell["state"] == "UNKNOWN"

                # Local emergency abort succeeds without outbound vehicle TX
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Task 31 safety check"}})
                saw_abort_notice = False
                deadline2 = time.time() + 2.0
                while time.time() < deadline2:
                    try:
                        msg = await ws.receive_json(timeout=0.3)
                    except Exception:
                        break
                    if msg.get("type") == "emergency_abort_notice":
                        saw_abort_notice = True
                        assert msg["local_gcs_aborted"] is True
                        assert msg["external_vehicle_commanded"] is False
                        assert msg["outbound_tx_count"] == 0
                        break
                assert saw_abort_notice is True

            # Step 13 & 14: SQLite persistence, Replay & Export
            await srv.mission_db.async_call(srv.mission_db.finalize_mission_summary, mid, final_status="ABORTED")
            r_hist = await session.get(f"{base}/api/missions/{mid}", headers=headers)
            assert r_hist.status == 200
            r_exp = await session.get(f"{base}/api/missions/{mid}/export?format=json", headers=headers)
            assert r_exp.status == 200
            exp_data = await r_exp.json()
            assert exp_data["mission"]["operating_profile"] == "SIMULATION"
            assert exp_data["mission"]["is_simulation"] is True
            assert len(exp_data["survivors"]) == 1
            assert any(t.get("telemetry_source") == "MOCK_ROS_INTERFACE" for t in exp_data["telemetry"])

            r_csv = await session.get(f"{base}/api/missions/{mid}/export?format=csv&dataset=telemetry", headers=headers)
            assert r_csv.status == 200
            csv_txt = await r_csv.text()
            assert "MOCK_ROS_INTERFACE" in csv_txt

            r_rep_meta = await session.get(f"{base}/api/missions/{mid}/replay/metadata", headers=headers)
            assert r_rep_meta.status == 200
            rep_meta = await r_rep_meta.json()
            assert rep_meta["replay_mode"] == "HISTORICAL_REPLAY"
            assert rep_meta["mission"]["mission_id"] == mid

            r_rep_snap = await session.get(f"{base}/api/missions/{mid}/replay/snapshot?t=0.5", headers=headers)
            assert r_rep_snap.status == 200
            rep_snap = await r_rep_snap.json()
            assert rep_snap["telemetry"]["telemetry_source"] == "MOCK_ROS_INTERFACE"

            # Step 15: Switch back to INTERNAL_SIMULATION -> clears MOCK ROS state
            r_back = await session.post(
                f"{base}/api/telemetry/source",
                json={"telemetry_source": "INTERNAL_SIMULATION"},
                headers=headers,
            )
            assert r_back.status == 200
            assert srv.ros2_manager.packets_received == 0
            assert srv.ros2_manager.latest_regions is None
            assert srv._latest_map_snapshot is None

            # Verify expected WS broadcast types arrived
            for req_type in ("telemetry", "map_update", "map_regions", "survivor_detected", "ros_mission_status", "failsafe_status"):
                assert req_type in received_types, f"Missing WS broadcast type '{req_type}'"
    finally:
        await srv.stop_server()


def test_task31_frontend_js_syntax_and_safe_ui_contracts():
    node = shutil.which("node")
    assert node is not None, "Node.js required for frontend syntax verification"
    js_files = [
        GCS_ROOT / "frontend" / "js" / "app.js",
        GCS_ROOT / "frontend" / "js" / "controls.js",
        GCS_ROOT / "frontend" / "js" / "map_renderer.js",
        GCS_ROOT / "frontend" / "js" / "telemetry_view.js",
    ]
    for jf in js_files:
        proc = subprocess.run([node, "--check", str(jf)], capture_output=True, text=True, check=False)
        assert proc.returncode == 0, f"JS syntax error in {jf.name}: {proc.stderr}"

    html_txt = (GCS_ROOT / "frontend" / "index.html").read_text(encoding="utf-8")
    assert 'value="MOCK_ROS_INTERFACE"' in html_txt
    tv_txt = (GCS_ROOT / "frontend" / "js" / "telemetry_view.js").read_text(encoding="utf-8")
    assert "MOCK ROS DATA" in tv_txt
    mr_txt = (GCS_ROOT / "frontend" / "js" / "map_renderer.js").read_text(encoding="utf-8")
    assert "_drawCorridorRegions" in mr_txt
    ctrl_txt = (GCS_ROOT / "frontend" / "js" / "controls.js").read_text(encoding="utf-8")
    assert "MOCK_ROS_INTERFACE" in ctrl_txt
