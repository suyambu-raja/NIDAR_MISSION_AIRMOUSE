"""
Task 28 Regression Tests — ArduPilot SITL Configuration, Read-Only MAVLink Parsing,
Timeouts, Error Handling & Profile Isolation.
Uses locally generated MAVLink v2 binary frames over loopback UDP and mocked
connections only — clearly distinguished from an external ArduCopter SITL binary.
"""
import math
from pathlib import Path
import socket
import sys
import threading
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for p in (str(GCS_ROOT), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from backend.calibration_readiness import CalibrationManager, evaluate_preflight_readiness
from backend.hardware_health import HardwareHealthRegistry
from config.config_manager import ConfigManager
from mapping.grid_manager import GridManager
from scripts.verify_sitl_connection import (
    TARGET_MESSAGE_TYPES,
    validate_sitl_endpoint,
    verify_sitl_connection,
)


def test_task28_endpoint_validation_rejects_physical_serial_and_malformed():
    """Accepts valid UDP/TCP simulation endpoints; blocks physical serial ports and invalid strings."""
    for valid_ep in ("udp:127.0.0.1:14550", "udpin:0.0.0.0:14550", "tcp:127.0.0.1:5760"):
        ok, cleaned = validate_sitl_endpoint(valid_ep)
        assert ok is True and cleaned == valid_ep

    for bad_ep in ("", "COM3", "COM12", "/dev/ttyACM0", "/dev/ttyUSB0", "serial:/dev/ttyUSB0", "udp:127.0.0.1:99999", "http://127.0.0.1:8080"):
        ok, err = validate_sitl_endpoint(bad_ep)
        assert ok is False and len(err) > 0

    # Running probe with physical serial endpoint must reject cleanly before opening any port
    res = verify_sitl_connection("COM3", heartbeat_timeout_s=0.2, sample_duration_s=0.1)
    assert res["ok"] is False
    assert "rejected" in res["error"].lower()
    assert res["hardware_connected"] is False


def test_task28_loopback_udp_mavlink_v2_readonly_heartbeat_and_all_telemetry_messages():
    """
    Encodes real pymavlink MAVLink v2 frames over a loopback UDP socket to test
    read-only heartbeat detection, all 10 target message types, rate/freshness tracking,
    NED->ENU coordinate mapping, and zero outbound command transmission.
    """
    # Reserve ephemeral localhost UDP port
    rx_probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx_probe.bind(("127.0.0.1", 0))
    udp_port = rx_probe.getsockname()[1]
    rx_probe.close()

    outbound_captured = []
    stop_evt = threading.Event()

    def _mock_sitl_udp_feeder():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.05)
        mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        try:
            # Wait briefly so verify_sitl_connection binds udpin socket first
            time.sleep(0.1)
            for tick in range(6):
                if stop_evt.is_set():
                    break
                # 1. HEARTBEAT (ArduCopter quad, GUIDED=4, armed=False)
                hb_bytes = mav.heartbeat_encode(
                    mavlink2.MAV_TYPE_QUADROTOR,
                    mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    4,  # GUIDED
                    mavlink2.MAV_STATE_STANDBY,
                ).pack(mav)
                # 2. ATTITUDE
                att_bytes = mav.attitude_encode(
                    tick * 100, math.radians(2.0), math.radians(-1.0), math.radians(90.0), 0.0, 0.0, 0.0
                ).pack(mav)
                # 3. LOCAL_POSITION_NED (North=5.0, East=3.0, Down=-2.5 -> GCS ENU x=3.0, y=5.0, alt=2.5)
                lpn_bytes = mav.local_position_ned_encode(
                    tick * 100, 5.0, 3.0, -2.5, 0.3, 0.4, 0.0
                ).pack(mav)
                # 4. GLOBAL_POSITION_INT
                gpi_bytes = mav.global_position_int_encode(
                    tick * 100, int(12.9716 * 1e7), int(77.5946 * 1e7), 920000, 2500, 30, 40, 0, 9000
                ).pack(mav)
                # 5. SYS_STATUS
                sys_bytes = mav.sys_status_encode(
                    mavlink2.MAV_SYS_STATUS_AHRS,
                    mavlink2.MAV_SYS_STATUS_AHRS,
                    mavlink2.MAV_SYS_STATUS_AHRS,
                    250, 23200, 1250, 88, 0, 0, 0, 0, 0, 0
                ).pack(mav)
                # 6. BATTERY_STATUS
                bat_vols = [23200] + [65535] * 9
                bat_bytes = mav.battery_status_encode(
                    0, 0, 0, 300, bat_vols, 1250, 100, 0, 88
                ).pack(mav)
                # 7. VFR_HUD
                vfr_bytes = mav.vfr_hud_encode(0.0, 0.5, 90, 40, 2.5, 0.0).pack(mav)
                # 8. GPS_RAW_INT
                gps_bytes = mav.gps_raw_int_encode(
                    tick * 1000, 3, int(12.9716 * 1e7), int(77.5946 * 1e7), 920000, 100, 100, 50, 9000, 12
                ).pack(mav)
                # 9. EKF_STATUS_REPORT
                ekf_bytes = mav.ekf_status_report_encode(15, 0.05, 0.05, 0.05, 0.02, 0.01).pack(mav)
                # 10. STATUSTEXT
                st_bytes = mav.statustext_encode(6, b"ArduCopter SITL Mock Telemetry").pack(mav)

                for pkt in (hb_bytes, att_bytes, lpn_bytes, gpi_bytes, sys_bytes, bat_bytes, vfr_bytes, gps_bytes, ekf_bytes, st_bytes):
                    sock.sendto(pkt, ("127.0.0.1", udp_port))
                # Inject corrupt non-MAVLink bytes once to verify crash resistance
                if tick == 2:
                    sock.sendto(b"\xfe\x05corrupt_frame", ("127.0.0.1", udp_port))

                # Check if probe sent anything back (read-only verification!)
                try:
                    data, _ = sock.recvfrom(1024)
                    if data:
                        outbound_captured.append(data)
                except socket.timeout:
                    pass
                time.sleep(0.08)
        finally:
            sock.close()

    t = threading.Thread(target=_mock_sitl_udp_feeder, daemon=True)
    t.start()
    try:
        res = verify_sitl_connection(
            f"udpin:127.0.0.1:{udp_port}",
            heartbeat_timeout_s=2.0,
            sample_duration_s=0.45,
        )
    finally:
        stop_evt.set()
        t.join(timeout=2.0)

    assert res["ok"] is True
    assert res["read_only"] is True
    assert res["is_simulation"] is True
    assert res["telemetry_source"] == "ARDUPILOT_SITL"
    assert res["hardware_connected"] is False
    assert res["heartbeat"]["sysid"] == 1
    assert res["heartbeat"]["compid"] == 1
    assert "QUADROTOR" in res["heartbeat"]["vehicle_type"]
    assert "ARDUPILOTMEGA" in res["heartbeat"]["autopilot"]
    assert res["heartbeat_freshness_s"] is not None

    # All 10 target message types observed
    for mtype in TARGET_MESSAGE_TYPES:
        assert res["target_inventory"][mtype]["available"] is True, f"Missing {mtype}"
        assert res["target_inventory"][mtype]["count"] >= 1

    # Verify NED (5.0N, 3.0E, -2.5D) -> GCS ENU (x=3.0, y=5.0, z=2.5)
    mt = res["mapped_telemetry"]
    assert abs(mt["x"] - 3.0) < 0.01
    assert abs(mt["y"] - 5.0) < 0.01
    assert abs(mt["altitude"] - 2.5) < 0.01
    assert mt["battery_v"] == 23.2
    assert mt["battery_pct"] == 88.0

    # Zero outbound commands/frames sent by passive listener
    assert outbound_captured == []


def test_task28_missing_heartbeat_timeout_and_cleanup():
    """Bounded timeout exits cleanly when no SITL heartbeat arrives and closes socket cleanly."""
    res = verify_sitl_connection("udp:127.0.0.1:14599", heartbeat_timeout_s=0.3, sample_duration_s=0.1)
    assert res["ok"] is False
    assert "HEARTBEAT" in res["error"]
    assert res["hardware_connected"] is False


def test_task28_malformed_messages_and_sitl_profile_isolation(tmp_path):
    """Corrupt MAVLink frames are safely skipped; SITL telemetry never marks HARDWARE Pixhawk connected/ready."""
    class _BadAndGoodConn:
        def __init__(self):
            self.closed = False
            mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
            hb_msg = mav.heartbeat_encode(
                mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, 3
            )
            bad_msg = mavutil.mavlink.MAVLink_bad_data(b"\xff\x00bad", "CRC error")
            self._queue = [bad_msg, hb_msg, bad_msg]

        def recv_match(self, type=None, blocking=False, timeout=0.1):
            if not self._queue:
                time.sleep(0.02)
                return None
            return self._queue.pop(0)

        def close(self):
            self.closed = True

    conn = _BadAndGoodConn()
    res = verify_sitl_connection(
        "udp:127.0.0.1:14550",
        heartbeat_timeout_s=1.0,
        sample_duration_s=0.1,
        connection_factory=lambda _ep: conn,
    )
    assert conn.closed is True
    assert res["ok"] is True
    assert any("BAD_DATA" in e for e in res["errors"])

    # SITL telemetry is strictly isolated from HARDWARE Pixhawk readiness & health
    cfg_mgr = ConfigManager(str(tmp_path / "hw_iso_cfg.json"))
    cfg_mgr.config.general.mode = "HARDWARE"
    reg = HardwareHealthRegistry(cfg_mgr.config)
    # Passing is_simulation_profile=False with simulated payload OR True must never verify physical FCU
    accepted, reject_reason = reg.update_pixhawk_and_pm02(
        {**res["mapped_telemetry"], "is_simulation": True},
        is_simulation_profile=False,
    )
    assert accepted is False
    assert "Rejected simulated telemetry" in reject_reason
    snap = reg.snapshot()
    assert snap["pixhawk_6c"]["health_status"] == "DISCONNECTED"

    cal_mgr = CalibrationManager(cfg_mgr.config)
    grid_mgr = GridManager(20.0, 20.0, 2.5)
    pf = evaluate_preflight_readiness(
        cfg_mgr=cfg_mgr,
        health_registry=reg,
        calibration_mgr=cal_mgr,
        grid_mgr=grid_mgr,
        latest_telemetry=None,
        occupancy_snapshot=None,
        mission_plan=None,
        failsafe_state={},
        is_hardware_connected=False,
    )
    assert pf["physical_ready"] is False
    assert pf["physical_status"] in ("FAIL", "UNVERIFIED", "NOT READY")
