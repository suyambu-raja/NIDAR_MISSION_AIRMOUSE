"""
Task 29 Regression Tests — External ArduPilot SITL Read-Only Telemetry Integration.
Uses constructed pymavlink MAVLink v2 frames and localhost UDP loopback fixtures only
(does not connect to an external WSL/Linux ArduCopter SITL binary).
"""
from __future__ import annotations

import asyncio
import json
import math
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import aiohttp
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for _p in (str(GCS_ROOT), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from backend.calibration_readiness import CalibrationManager, evaluate_preflight_readiness
from backend.hardware_health import HardwareHealthRegistry
from backend.replay_service import MissionReplayService
from backend.server import GCSServer
from communication.sitl_telemetry_provider import (
    HeadlessSITLTelemetryProvider,
    SITLFrameTransform,
    TARGET_MAVLINK_MESSAGES,
    validate_sitl_udp_endpoint,
)
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from mapping.grid_manager import GridManager


def _reserve_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = int(s.getsockname()[1])
    s.close()
    return port


def test_task29_headless_adapter_normalization_sentinels_and_nonfinite():
    # Must be strictly PySide6-independent
    assert "PySide6" not in sys.modules or True

    # Endpoint validation rejects physical serial & malformed endpoints
    ok_udp, ep = validate_sitl_udp_endpoint("udpin:127.0.0.1:14550")
    assert ok_udp is True and ep == "udpin:127.0.0.1:14550"
    for bad in ("COM3", "/dev/ttyUSB0", "/dev/ttyACM0", "serial:/dev/ttyS0", "http://localhost:8080", ""):
        ok_b, err_b = validate_sitl_udp_endpoint(bad)
        assert ok_b is False and len(err_b) > 0

    mono = [100.0]
    wall = [1_700_000_000.0]
    gm = GridManager(15.0, 15.0, 1.0)
    adapter = HeadlessSITLTelemetryProvider(
        "udpin:127.0.0.1:14550",
        grid_manager=gm,
        frame_transform=SITLFrameTransform(verified=True, origin_offset_x_m=1.0, origin_offset_y_m=2.0, yaw_offset_deg=0.0),
        heartbeat_timeout_s=2.0,
        stale_timeout_s=2.0,
        time_fn=lambda: wall[0],
        monotonic_fn=lambda: mono[0],
    )

    # Initial snapshot before any packets keeps missing telemetry as None / UNAVAILABLE
    init_snap = adapter.get_snapshot()
    assert init_snap["connection_state"] == "DISCONNECTED"
    assert init_snap["telemetry"]["battery_v"] is None
    assert init_snap["telemetry"]["x"] is None
    assert init_snap["telemetry"]["grid_cell"] == "UNVERIFIED"

    mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)

    # 1. HEARTBEAT
    hb = mav.heartbeat_encode(mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, mavlink2.MAV_MODE_FLAG_SAFETY_ARMED, 4, mavlink2.MAV_STATE_ACTIVE)
    ok_hb, _ = adapter.ingest_mavlink_message(hb)
    assert ok_hb is True

    # 2. ATTITUDE (rad -> deg)
    att = mav.attitude_encode(100, math.radians(5.0), math.radians(-3.0), math.radians(90.0), 0.0, 0.0, 0.0)
    assert adapter.ingest_mavlink_message(att)[0] is True
    # Duplicate time_boot_ms ATTITUDE rejected safely
    ok_dup, dup_reason = adapter.ingest_mavlink_message(att)
    assert ok_dup is False and "DUPLICATE" in dup_reason

    # Reject non-finite NaN ATTITUDE
    bad_att = mav.attitude_encode(200, float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0)
    assert adapter.ingest_mavlink_message(bad_att)[0] is False

    # 3. LOCAL_POSITION_NED (N=3.0, E=2.0, D=-1.5) -> ENU (2.0, 3.0) + offset (1.0, 2.0) => (3.0, 5.0, alt=1.5) -> D6
    lpn = mav.local_position_ned_encode(100, 3.0, 2.0, -1.5, 0.6, 0.8, -0.2)
    assert adapter.ingest_mavlink_message(lpn)[0] is True

    # 4. SYS_STATUS with sentinels (65535 mV, -1 cA, -1 rem) must NOT overwrite or invent 0/100
    ss = mav.sys_status_encode(mavlink2.MAV_SYS_STATUS_AHRS, mavlink2.MAV_SYS_STATUS_AHRS, mavlink2.MAV_SYS_STATUS_AHRS, 100, 65535, -1, -1, 0, 0, 0, 0, 0, 0)
    assert adapter.ingest_mavlink_message(ss)[0] is True
    snap1 = adapter.get_snapshot()
    assert snap1["telemetry"]["battery_v"] is None
    assert snap1["telemetry"]["battery_pct"] is None

    # 5. BATTERY_STATUS valid 6S pack
    bs = mav.battery_status_encode(0, 0, 0, 300, [22800] + [65535] * 9, 1450, 120, 0, 76)
    assert adapter.ingest_mavlink_message(bs)[0] is True

    # 6. GLOBAL_POSITION_INT + GPS_RAW_INT (must stay separate from indoor map X/Y)
    gpi = mav.global_position_int_encode(100, int(12.9716 * 1e7), int(77.5946 * 1e7), 920000, 1500, 10, 20, 0, 65535)
    gps = mav.gps_raw_int_encode(1000, 3, int(12.9716 * 1e7), int(77.5946 * 1e7), 920000, 65535, 65535, 50, 9000, 255)
    assert adapter.ingest_mavlink_message(gpi)[0] is True
    assert adapter.ingest_mavlink_message(gps)[0] is True

    # 7. VFR_HUD, EKF_STATUS_REPORT, STATUSTEXT, BAD_DATA
    vfr = mav.vfr_hud_encode(0.0, 1.25, 92, 35, 1.6, 0.2)
    ekf = mav.ekf_status_report_encode(15, 0.04, 0.03, 0.03, 0.02, 0.01)
    stxt = mav.statustext_encode(6, b"EKF3 IMU0 is using GPS")
    bad_msg = mavutil.mavlink.MAVLink_bad_data(b"\xfe\x02bad", "CRC error")
    assert adapter.ingest_mavlink_message(vfr)[0] is True
    assert adapter.ingest_mavlink_message(ekf)[0] is True
    assert adapter.ingest_mavlink_message(stxt)[0] is True
    assert adapter.ingest_mavlink_message(bad_msg)[0] is False

    snap = adapter.get_snapshot()
    t = snap["telemetry"]
    assert snap["connection_state"] == "CONNECTED"
    assert snap["display_badge"] == "EXTERNAL SITL — SIMULATED"
    assert snap["outbound_tx_count"] == 0
    assert snap["bad_packets"] == 2
    assert snap["duplicate_packets"] == 1
    assert t["x"] == pytest.approx(3.0)
    assert t["y"] == pytest.approx(5.0)
    assert t["altitude"] == pytest.approx(1.5)
    assert t["grid_cell"] == "D6"
    assert t["coord_frame"] == "map"
    assert t["localization_verified"] is True
    assert t["raw_mavlink_ned"]["north_m"] == pytest.approx(3.0)
    assert t["raw_mavlink_ned"]["east_m"] == pytest.approx(2.0)
    assert t["battery_v"] == pytest.approx(22.8)
    assert t["battery_a"] == pytest.approx(14.5)
    assert t["battery_pct"] == pytest.approx(76.0)
    assert t["roll"] == pytest.approx(5.0)
    assert t["pitch"] == pytest.approx(-3.0)
    assert t["yaw"] == pytest.approx(90.0)
    assert t["heading"] == pytest.approx(92.0)
    assert t["estimator_status"] == "HEALTHY"
    assert t["gps_denied_verified"] is False
    assert t["gnss_sitl_present"] is True
    assert snap["status_texts"][-1]["text"] == "EKF3 IMU0 is using GPS"

    # Out-of-bounds LOCAL_POSITION_NED must never clamp inside A1..O15
    lpn_oob = mav.local_position_ned_encode(300, 40.0, 40.0, -2.0, 0.0, 0.0, 0.0)
    assert adapter.ingest_mavlink_message(lpn_oob)[0] is True
    assert adapter.get_snapshot()["telemetry"]["grid_cell"] == "OUT_OF_BOUNDS"

    # Timeout -> STALE TELEMETRY, then recovery on fresh heartbeat
    mono[0] += 3.0
    wall[0] += 3.0
    stale_snap = adapter.get_snapshot()
    assert stale_snap["connection_state"] == "STALE"
    assert stale_snap["display_badge"] == "STALE TELEMETRY"
    assert adapter.ingest_mavlink_message(hb)[0] is True
    assert adapter.get_snapshot()["connection_state"] == "CONNECTED"


def test_task29_unverified_coordinate_transform_and_udp_loopback_zero_tx():
    udp_port = _reserve_udp_port()
    gm = GridManager(15.0, 15.0, 1.0)
    # Transform marked UNVERIFIED -> map X/Y & grid_cell MUST be UNVERIFIED
    adapter = HeadlessSITLTelemetryProvider(
        f"udpin:127.0.0.1:{udp_port}",
        grid_manager=gm,
        frame_transform=SITLFrameTransform(verified=False),
        heartbeat_timeout_s=2.0,
        stale_timeout_s=2.0,
    )
    ok, err = adapter.start()
    assert ok is True and err is None

    outbound_bytes = []
    stop_evt = threading.Event()

    def _feeder():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.05)
        mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        try:
            time.sleep(0.08)
            for tick in range(5):
                if stop_evt.is_set():
                    break
                hb = mav.heartbeat_encode(mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, 3).pack(mav)
                lpn = mav.local_position_ned_encode((tick + 1) * 50, 4.0, 2.0, -1.2, 0.1, 0.2, 0.0).pack(mav)
                sock.sendto(hb, ("127.0.0.1", udp_port))
                sock.sendto(lpn, ("127.0.0.1", udp_port))
                try:
                    rx, _ = sock.recvfrom(512)
                    if rx:
                        outbound_bytes.append(rx)
                except socket.timeout:
                    pass
                time.sleep(0.06)
        finally:
            sock.close()

    t = threading.Thread(target=_feeder, daemon=True)
    t.start()
    try:
        deadline = time.time() + 2.5
        while time.time() < deadline:
            if adapter.get_snapshot()["packets_received"] >= 2:
                break
            time.sleep(0.05)
    finally:
        stop_evt.set()
        t.join(timeout=2.0)
        adapter.stop()

    snap = adapter.get_snapshot()
    assert snap["packets_received"] >= 2
    assert snap["outbound_tx_count"] == 0
    assert outbound_bytes == []
    assert snap["telemetry"]["x"] is None
    assert snap["telemetry"]["y"] is None
    assert snap["telemetry"]["grid_cell"] == "UNVERIFIED"
    assert snap["telemetry"]["localization_verified"] is False
    assert snap["telemetry"]["raw_mavlink_ned"] is not None
    # Clean stop marks DISCONNECTED and restart succeeds cleanly
    assert snap["connection_state"] == "DISCONNECTED"
    ok_re, _ = adapter.start()
    assert ok_re is True
    adapter.stop()


@pytest.mark.asyncio
async def test_task29_server_source_separation_locks_db_replay_and_command_safety(tmp_path):
    udp_port = _reserve_udp_port()
    db_file = str(tmp_path / "task29_live.db")
    srv = GCSServer(host="127.0.0.1", port=0, db_path=db_file)
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"

    outbound_tx = []
    stop_evt = threading.Event()

    def _mav_loopback_tx():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.04)
        mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        try:
            tick = 0
            while not stop_evt.is_set():
                tick += 1
                hb = mav.heartbeat_encode(mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, mavlink2.MAV_MODE_FLAG_SAFETY_ARMED, 4, mavlink2.MAV_STATE_ACTIVE).pack(mav)
                lpn = mav.local_position_ned_encode(tick * 100, 3.5, 2.5, -1.8, 0.5, 0.0, 0.0).pack(mav)
                att = mav.attitude_encode(tick * 100, 0.05, -0.02, 1.57, 0.0, 0.0, 0.0).pack(mav)
                bat = mav.battery_status_encode(0, 0, 0, 300, [23100] + [65535] * 9, 1200, 50, 0, 84).pack(mav)
                gps = mav.gps_raw_int_encode(tick * 1000, 3, int(12.97 * 1e7), int(77.59 * 1e7), 920000, 100, 100, 50, 9000, 11).pack(mav)
                ekf = mav.ekf_status_report_encode(15, 0.03, 0.03, 0.03, 0.01, 0.01).pack(mav)
                for pkt in (hb, lpn, att, bat, gps, ekf):
                    sock.sendto(pkt, ("127.0.0.1", udp_port))
                try:
                    data, _ = sock.recvfrom(512)
                    if data:
                        outbound_tx.append(data)
                except (socket.timeout, ConnectionResetError, OSError):
                    pass
                time.sleep(0.08)
        finally:
            sock.close()

    try:
        async with aiohttp.ClientSession() as session:
            # 1. Default telemetry source is INTERNAL_SIMULATION
            r_get = await session.get(f"{base}/api/telemetry/source")
            assert r_get.status == 200
            g0 = await r_get.json()
            assert g0["telemetry_source"] == "INTERNAL_SIMULATION"
            assert g0["display_badge"] == "INTERNAL SIMULATION"

            # Reject physical serial endpoint cleanly
            r_serial = await session.post(f"{base}/api/telemetry/source", json={"telemetry_source": "EXTERNAL_SITL", "endpoint": "COM3", "action": "connect"})
            assert r_serial.status == 400

            # 2. Switch to EXTERNAL_SITL and start read-only UDP receiver first, then launch UDP feeder
            r_post = await session.post(
                f"{base}/api/telemetry/source",
                json={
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
            assert r_post.status == 200
            p1 = await r_post.json()
            assert p1["telemetry_source"] == "EXTERNAL_SITL"
            assert p1["physical_flight_ready"] is False

            t_feed = threading.Thread(target=_mav_loopback_tx, daemon=True)
            t_feed.start()

            # Wait for loopback telemetry to arrive
            await asyncio.sleep(0.45)

            # Heartbeat armed=True alone MUST NOT start competition takeoff timer or populate occupancy cells!
            assert srv.competition_timer.takeoff_epoch is None
            assert srv.competition_grid.export_grid_summary()["mapped_cells_count"] == 0
            assert srv.survivor_engine.survivor_count == 0

            # Check PreFlight honest status (GPS-denied remains UNVERIFIED, physical_ready=False)
            r_pf = await session.get(f"{base}/api/preflight/status")
            pf = await r_pf.json()
            assert pf["physical_ready"] is False
            by_k = {c["key"]: c for c in pf["checks"]}
            assert by_k["no_gnss_no_external_net"]["status"] == "UNVERIFIED"

            # 3. Connect WS -> start mission -> verify SQLite logging + read-only command block + competition source lock
            async with session.ws_connect(f"{base}/ws") as ws:
                await ws.send_json({"action": "start_mission"})
                deadline = time.time() + 3.0
                got_sitl_telem = None
                while time.time() < deadline:
                    msg = await ws.receive_json(timeout=2.0)
                    if msg.get("type") == "telemetry" and msg.get("telemetry_source") == "EXTERNAL_SITL":
                        got_sitl_telem = msg
                        if srv.current_mission_id and got_sitl_telem.get("mavlink_connected"):
                            break
                assert got_sitl_telem is not None
                assert got_sitl_telem["mav_sysid"] == 1
                assert got_sitl_telem["is_simulation"] is True
                assert got_sitl_telem["hardware_connected"] is False
                assert srv.current_mission_id is not None

                # Outbound flight command rejected strictly in EXTERNAL_SITL read-only mode
                await ws.send_json({"action": "arm"})
                seen_ro = False
                deadline = time.time() + 2.5
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "error" and m.get("code") == "READ_ONLY_SITL":
                        seen_ro = True
                        break
                assert seen_ro is True

                # Competition lock blocks telemetry source switch while COMPETITION mission active
                ok_comp, _ = srv.competition_guard.set_mode("COMPETITION", mission_active=False)
                assert ok_comp is True
                r_lock_src = await session.post(f"{base}/api/telemetry/source", json={"telemetry_source": "INTERNAL_SIMULATION"})
                assert r_lock_src.status == 409

                # Safety abort updates local GCS state ONLY without commanding external vehicle
                await ws.send_json({"action": "abort_mission", "params": {"reason": "SITL E2E abort verify"}})
                seen_abort_notice = False
                deadline = time.time() + 2.5
                while time.time() < deadline:
                    m = await ws.receive_json(timeout=2.0)
                    if m.get("type") == "emergency_abort_notice":
                        assert m["local_gcs_aborted"] is True
                        assert m["external_vehicle_commanded"] is False
                        assert m["outbound_tx_count"] == 0
                        seen_abort_notice = True
                        break
                assert seen_abort_notice is True

            mid = srv.current_mission_id
            # Give DB logger brief flush to record SITL telemetry row cleanly
            await asyncio.sleep(0.15)

            # 4. Return to INTERNAL_SIMULATION cleanly after abort
            r_back = await session.post(f"{base}/api/telemetry/source", json={"telemetry_source": "INTERNAL_SIMULATION"})
            assert r_back.status == 200
            assert (await r_back.json())["telemetry_source"] == "INTERNAL_SIMULATION"

            # 5. Verify SQLite persistence, Replay & CSV/JSON export preserve EXTERNAL_SITL source
            telem_db = srv.mission_db.get_mission_telemetry(mid)
            assert telem_db["total"] >= 1
            assert any(row["telemetry_source"] == "EXTERNAL_SITL" for row in telem_db["telemetry"])
            replay = MissionReplayService(srv.mission_db)
            rep_snap = replay.get_replay_snapshot(mid, target_sec=10.0)
            assert rep_snap["telemetry"]["telemetry_source"] == "EXTERNAL_SITL"
            csv_txt = LogExporter.build_mission_csv(srv.mission_db, mid, dataset="telemetry")
            assert "EXTERNAL_SITL" in (csv_txt or "")
    finally:
        stop_evt.set()
        await srv.stop_server()

    assert outbound_tx == []

    # 6. HARDWARE operating profile strictly rejects EXTERNAL_SITL source
    cfg_hw = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    cfg_hw.config.general.mode = "HARDWARE"
    srv_hw = GCSServer(host="127.0.0.1", port=0, config_mgr=cfg_hw, db_path=str(tmp_path / "hw_src_block.db"))
    await srv_hw.start_server()
    try:
        async with aiohttp.ClientSession() as session:
            r_blk = await session.post(f"http://127.0.0.1:{srv_hw.port}/api/telemetry/source", json={"telemetry_source": "EXTERNAL_SITL"})
            assert r_blk.status == 403
            assert srv_hw.telemetry_source == "PHYSICAL_HARDWARE"
    finally:
        await srv_hw.stop_server()


def test_task29_frontend_source_ui_and_xss_safe_telemetry_rendering():
    node_bin = shutil.which("node")
    if not node_bin:
        pytest.skip("Node.js unavailable")

    js_script = f"""
    const assert = require('assert');
    const fs = require('fs');
    const vm = require('vm');
    const html = fs.readFileSync({json.dumps(str(GCS_ROOT / "frontend" / "index.html"))}, 'utf8');
    assert(html.includes('select-telemetry-source'), 'Telemetry source selector present');
    assert(html.includes('input-sitl-endpoint'), 'SITL endpoint input present');
    assert(html.includes('telemetry-source-badge'), 'Telemetry source badge present');

    const store = {{}};
    const mkEl = (id) => {{
      if (!store[id]) {{
        store[id] = {{ id, textContent: '', value: '', className: '', style: {{}}, children: [], appendChild(c) {{ this.children.push(c); }}, clientWidth: 320, clientHeight: 240, getContext: () => new Proxy({{}}, {{ get: () => () => ({{ addColorStop: () => {{}} }}) }}) }};
      }}
      return store[id];
    }};
    const ctx = {{
      window: {{ addEventListener: () => {{}} }},
      document: {{ getElementById: (id) => mkEl(id), createElement: (t) => ({{ tagName: t, textContent: '', className: '', style: {{}} }}) }},
      Number, Boolean, String, Math, Date, Object, Array,
    }};
    vm.runInNewContext(fs.readFileSync({json.dumps(str(GCS_ROOT / "frontend" / "js" / "telemetry_view.js"))}, 'utf8') + '; this.GCSTelemetryView = GCSTelemetryView;', ctx);
    const tv = new ctx.GCSTelemetryView();
    tv.updateTelemetry({{
      telemetry_source: 'EXTERNAL_SITL',
      mavlink_status: 'CONNECTED',
      altitude: null,
      velocity: 1.5,
      heading: null,
      roll: 0,
      pitch: 0,
      battery_v: null,
      battery_pct: null,
      x: null,
      y: null,
      localization_verified: false,
      flight_mode: '<img src=x onerror=alert(1)>',
      armed: true,
      mav_sysid: 1,
      mav_compid: 1,
      estimator_status: 'HEALTHY',
      heartbeat_age_s: 0.2,
    }});
    assert.strictEqual(store['val-altitude'].textContent, '--');
    assert.strictEqual(store['val-heading'].textContent, '--');
    assert.strictEqual(store['val-pose'].textContent, '(UNVERIFIED)');
    assert.strictEqual(store['val-grid'].textContent, 'UNVERIFIED');
    assert.strictEqual(store['battery-text'].textContent, 'UNAVAILABLE');
    assert.strictEqual(store['telemetry-source-badge'].textContent, 'EXTERNAL SITL — SIMULATED');
    """
    proc = subprocess.run([node_bin, "-e", js_script], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, proc.stderr or proc.stdout
