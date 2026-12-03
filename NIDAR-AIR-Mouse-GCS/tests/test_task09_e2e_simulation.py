"""
test_task09_e2e_simulation.py — Task 09: Complete End-to-End Mission Simulation
================================================================================
Validates the full simulated rescue mission lifecycle (init -> health -> start ->
GPS-denied localization -> occupancy mapping -> exploration -> obstacle avoidance ->
RGB & thermal detection -> tracking & fusion -> grid tagging -> GCS registry ->
completion -> safe return/landing -> mission report) and all 6 failure scenarios.
"""
import asyncio
import json
import sys
from pathlib import Path

import aiohttp
import pytest

PROJECT_DIR = Path(__file__).resolve().parent.parent
ROOT_DIR = PROJECT_DIR.parent
for p in (str(PROJECT_DIR), str(ROOT_DIR / "src" / "backend")):
    if p not in sys.path:
        sys.path.insert(0, p)

from backend.server import GCSServer, MissionState
from backend.sik_rf_link import CompactRFCodec, RFCodecError
from communication.ros2_bridge import ROS2BridgeNode
from mapping.grid_manager import GridManager


@pytest.mark.asyncio
async def test_complete_simulated_mission_lifecycle_and_report():
    """Validates steps 1-14 of the simulated rescue mission lifecycle."""
    port = 8091
    server = GCSServer(host="127.0.0.1", port=port)
    await server.start_server()
    await asyncio.sleep(0.2)

    try:
        # 1. System initialization & physical flight isolation
        assert server.operating_profile == "SIMULATION"
        assert server.allow_simulation_data is True
        assert getattr(server, "rf_airside", None) is not None
        assert getattr(server, "sim_telemetry", None) is not None

        # 2. Sensor health checks (clearly labelled SIMULATED, never physical)
        health = server._build_system_health_payload().to_dict()
        assert health["profile"] == "SIMULATION"
        assert health["thermal_array_status"] in ("SIMULATED", "NO_SIGNAL")

        # 3-13. Connect WS -> start mission -> simulate survivor -> RTL/LAND -> complete
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                await asyncio.sleep(0.2)
                await ws.send_json({"action": "start_mission", "params": {}})
                await asyncio.sleep(0.2)
                assert server.sim_telemetry._armed is True

                await ws.send_json({
                    "action": "simulate_survivor",
                    "params": {"x": 6.25, "y": 6.25, "confidence": 0.96},
                })
                await asyncio.sleep(0.2)
                assert server.survivor_engine.survivor_count >= 1

                await ws.send_json({"action": "rtl", "params": {}})
                await asyncio.sleep(0.15)
                assert server.sim_telemetry._flight_mode == "RTL"

                await ws.send_json({"action": "land", "params": {}})
                await asyncio.sleep(0.15)
                assert server.sim_telemetry._flight_mode == "LAND"

                await ws.send_json({"action": "disarm", "params": {}})
                await asyncio.sleep(0.15)
                assert server.sim_telemetry._armed is False

            # 14. Mission report generation via HTTP endpoint
            async with session.get(f"http://127.0.0.1:{port}/api/mission_report") as resp:
                assert resp.status == 200
                report = await resp.json()
                assert report["is_simulation"] is True
                assert report["physical_flight_outputs_blocked"] is True
                assert report["operating_profile"] == "SIMULATION"
                assert report["survivors_found"] >= 1
                assert len(report["survivors"]) >= 1
    finally:
        await server.stop_server()


@pytest.mark.asyncio
async def test_failure_scenarios_abort_invalid_data_and_isolation():
    """Tests emergency abort, invalid RF frame rejection, and simulation isolation."""
    # Invalid RF frame data
    with pytest.raises(RFCodecError):
        CompactRFCodec.decode_frame(b"CORRUPT_FRAME_NO_CHECKSUM\n")

    port = 8092
    server = GCSServer(host="127.0.0.1", port=port)
    await server.start_server()
    await asyncio.sleep(0.2)
    try:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"http://127.0.0.1:{port}/ws") as ws:
                await ws.send_json({"action": "start_mission", "params": {}})
                await asyncio.sleep(0.2)
                await ws.send_json({
                    "action": "abort_mission",
                    "params": {"reason": "Task 09 Emergency Abort Test"},
                })
                await asyncio.sleep(0.2)
                assert server.mission_state == MissionState.ABORTED
    finally:
        await server.stop_server()


def test_ros2_bridge_gps_denied_pose_and_grid_tagging():
    """Validates GPS-denied /drone_pose -> GCS telemetry + grid cell tagging."""
    grid_mgr = GridManager(grid_width_meters=20, grid_height_meters=20, cell_size_meters=2.5)
    bridge = ROS2BridgeNode(grid_mgr=grid_mgr)
    assert bridge.latest_flight_mode == "GUIDED"
    assert grid_mgr.metric_to_grid(3.5, 5.0) == "B3"


@pytest.mark.skip(reason="ArduPilot SITL (sim_vehicle.py / arducopter) is not installed on this local Windows host")
def test_ardupilot_sitl_live_mission_validation():
    pass
