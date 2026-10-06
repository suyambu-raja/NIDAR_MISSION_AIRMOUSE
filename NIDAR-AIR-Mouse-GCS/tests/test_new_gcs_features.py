"""
Automated validation test for new NIDAR AirMouse GCS features:
1. Routing for SIMULATION, PLAN, CALIBRATE, SETUP, CONFIG, HELP
2. ESC Calibration WebSocket command with safety interlock
3. Waypoints with custom names (HOME, ENTRY, ROOM 1, SURVIVOR 1, etc.)
4. HTML verification for CALIBRATE navigation, ESC Calibration panel, Edit mode inspector, contextual Add button
"""
import asyncio
import json
import pytest
from pathlib import Path
import sys

PROJECT_DIR = Path(__file__).resolve().parent.parent
if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))

import aiohttp
from backend.server import GCSServer


@pytest.mark.asyncio
async def test_new_routes_and_html_elements():
    test_port = 8094
    server = GCSServer(host="127.0.0.1", port=test_port)
    await server.start_server()
    await asyncio.sleep(0.3)

    try:
        async with aiohttp.ClientSession() as session:
            # 1. Direct browser URL access & refresh for all routes
            routes = ["/", "/index.html", "/data", "/plan", "/calibrate", "/setup", "/config", "/simulation", "/help"]
            for route in routes:
                async with session.get(f"http://127.0.0.1:{test_port}{route}") as resp:
                    assert resp.status == 200, f"Route {route} failed with status {resp.status}"
                    content = await resp.text()
                    assert "TEAM HANTRAMANAV GCS" in content
                    assert "CALIBRATE" in content
                    assert "view-calibrate" in content
                    assert "panel-esc-calib" in content
                    assert "plan-wp-edit-panel" in content
                    assert "btn-plan-add-below" in content
                    assert "btn-insert-mode-above" in content
                    assert "btn-insert-mode-below" in content
    finally:
        await server.stop_server()


@pytest.mark.asyncio
async def test_esc_calibration_and_waypoint_names_over_websocket():
    test_port = 8095
    server = GCSServer(host="127.0.0.1", port=test_port)
    await server.start_server()
    await asyncio.sleep(0.3)

    try:
        url = f"http://127.0.0.1:{test_port}/ws"
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(url) as ws:
                received_msgs = []

                async def reader():
                    async for msg in ws:
                        if msg.type == aiohttp.WSMsgType.TEXT:
                            data = json.loads(msg.data)
                            received_msgs.append(data)

                reader_task = asyncio.create_task(reader())
                await asyncio.sleep(0.2)

                # 1. ESC Calibration without props removed confirmation -> MUST BE BLOCKED
                await ws.send_json({"action": "calibrate_esc", "params": {"confirm_props_removed": False}})
                await asyncio.sleep(0.3)
                esc_errors = [m for m in received_msgs if m.get("type") == "esc_calibration_status" and m.get("status") == "error"]
                assert len(esc_errors) > 0, "Safety interlock failed: ESC calibration ran without confirmation"
                assert "Safety Interlock" in esc_errors[0].get("error", "")

                # 2. ESC Calibration WITH props removed confirmation -> MUST SUCCEED WITH STEPS
                await ws.send_json({"action": "calibrate_esc", "params": {"confirm_props_removed": True}})
                await asyncio.sleep(3.0) # allow steps to run
                esc_success = [m for m in received_msgs if m.get("type") == "esc_calibration_status" and m.get("status") == "success"]
                assert len(esc_success) > 0, "ESC calibration failed to complete with success status"
                assert esc_success[0].get("progress") == 100
                assert len(esc_success[0].get("motors", [])) == 4

                # 3. Write waypoints with custom names and verify read back
                named_wps = [
                    {"id": 1, "name": "HOME", "command": "TAKEOFF", "lat": 4.25015, "lon": 5.89985, "alt": 2.5},
                    {"id": 2, "name": "ENTRY", "command": "WAYPOINT", "lat": 4.25035, "lon": 5.90015, "alt": 2.5},
                    {"id": 3, "name": "ROOM 1", "command": "WAYPOINT", "lat": 4.25065, "lon": 5.90045, "alt": 2.5},
                    {"id": 4, "name": "SURVIVOR 1", "command": "WAYPOINT", "lat": 4.25095, "lon": 5.90085, "alt": 2.5},
                    {"id": 5, "name": "EXIT", "command": "RETURN_TO_LAUNCH", "lat": 4.25015, "lon": 5.89985, "alt": 2.5}
                ]
                await ws.send_json({"action": "write_waypoints", "params": {"waypoints": named_wps}})
                await asyncio.sleep(0.3)

                await ws.send_json({"action": "read_waypoints", "params": {}})
                await asyncio.sleep(0.5)

                wp_responses = [m for m in received_msgs if m.get("type") == "waypoints"]
                assert len(wp_responses) > 0, "Failed to read waypoints back"
                returned_wps = wp_responses[-1].get("waypoints", [])
                assert len(returned_wps) == 5
                assert returned_wps[0].get("name") == "HOME"
                assert returned_wps[1].get("name") == "ENTRY"
                assert returned_wps[2].get("name") == "ROOM 1"
                assert returned_wps[3].get("name") == "SURVIVOR 1"
                assert returned_wps[4].get("name") == "EXIT"

                reader_task.cancel()
    finally:
        await server.stop_server()
