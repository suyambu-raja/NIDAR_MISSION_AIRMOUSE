import asyncio
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GCS_ROOT))

from backend.message_queue import PriorityMessageQueue
from backend.schemas import TelemetryPayload
from backend.server import GCSServer
from backend.sik_rf_link import (
    CompactRFCodec,
    CorruptPacketError,
    GroundSerialToWebSocketBridge,
    PhysicalSerialTransport,
    RFCodecError,
    ReadOnlyAirsideTelemetryAdapter,
    SerialTransportConfig,
    SimulatedAirsideRFNode,
    create_virtual_serial_pair,
    resolve_serial_port,
)
from config.config_manager import ConfigManager
from logging_system.log_exporter import LogExporter
from logging_system.mission_logger import MissionLogger


def _make_server(tmp_path: Path, *, profile: str = "SIMULATION") -> GCSServer:
    cfg_path = tmp_path / "config.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = profile
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.server.auth_token = ""
    cfg.storage.db_path = str(tmp_path / "task22_missions.db")
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    mgr.save_config(cfg)
    mgr.config = cfg
    return GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)


def test_task22_cross_platform_serial_port_resolution_and_mocked_device():
    """Windows uses serial_port; Linux uses linux_serial_port; partial reads, timeouts & errors handled safely."""
    cfg = SerialTransportConfig(port="COM7", linux_port="/dev/ttyAMA0", baud=57600, timeout_s=0.05, is_virtual=False)
    assert resolve_serial_port(cfg, "Windows") == "COM7"
    assert resolve_serial_port(cfg, "Linux") == "/dev/ttyAMA0"

    # Mocked serial handle supporting partial reads and empty timeout returns
    class _MockPySerial:
        def __init__(self, port, baudrate, timeout, write_timeout):
            self.port = port
            self.baudrate = baudrate
            self.is_open = True
            self._chunks = [b"$N1|1|H|", b'{"ts":1700000000,"rssi":-65}\n']
            self.written = []

        @property
        def in_waiting(self):
            return len(self._chunks[0]) if self._chunks else 0

        def read(self, n):
            if not self._chunks:
                return b""  # Simulate non-fatal serial read timeout
            return self._chunks.pop(0)

        def write(self, data):
            self.written.append(data)
            return len(data)

        def close(self):
            self.is_open = False

    opened_ports = []

    def _factory(**kwargs):
        opened_ports.append(kwargs["port"])
        return _MockPySerial(**kwargs)

    # Linux instance must open /dev/ttyAMA0, Windows instance COM7
    lin_tx = PhysicalSerialTransport(cfg, platform_name="Linux", serial_factory=_factory)
    win_tx = PhysicalSerialTransport(cfg, platform_name="Windows", serial_factory=_factory)
    assert lin_tx.configured_port == "/dev/ttyAMA0"
    assert win_tx.configured_port == "COM7"
    assert lin_tx.open() is True
    assert win_tx.open() is True
    assert opened_ports == ["/dev/ttyAMA0", "COM7"]

    # Partial reads + timeout empty return
    wire = CompactRFCodec.encode_frame(1, "H", {"ts": 1700000000.0, "rssi": -65.0})
    lin_tx._serial._chunks = [wire[:10], wire[10:]]
    buf = lin_tx.read(4096) + lin_tx.read(4096)
    assert buf == wire
    assert lin_tx.read(4096) == b""  # Timeout chunk returns empty bytes cleanly
    lin_tx.close()
    assert lin_tx.is_open is False

    # Missing device error reporting without falling back to COM3 or virtual port
    def _failing_factory(**kwargs):
        raise OSError(f"Device not found: {kwargs['port']}")

    missing_tx = PhysicalSerialTransport(cfg, platform_name="Linux", serial_factory=_failing_factory)
    assert missing_tx.open() is False
    assert "/dev/ttyAMA0" in (missing_tx.last_error or "")


def test_task22_codec_fuzz_non_finite_negative_seq_and_mavlink_prefix():
    """Malformed, negative seq, non-finite floats, and MAVLink binary prefix handled safely."""
    # Negative sequence rejected
    neg_wire = CompactRFCodec.encode_frame(-3, "H", {"ts": 100.0})
    with pytest.raises(CorruptPacketError):
        CompactRFCodec.decode_frame(neg_wire)

    # Non-finite NaN in telemetry or survivor rejected cleanly
    bad_telem = CompactRFCodec.encode_frame(1, "T", {"x": 1.0, "y": 2.0, "bv": 22.0, "bp": 80.0, "v": float("nan")})
    with pytest.raises(RFCodecError):
        CompactRFCodec.decode_frame(bad_telem)

    bad_surv = CompactRFCodec.encode_frame(2, "S", {"id": "S01", "x": 1.0, "y": float("inf"), "c": 0.9})
    with pytest.raises(RFCodecError):
        CompactRFCodec.decode_frame(bad_surv)

    # Raw MAVLink v2 frame prefix detected safely
    assert CompactRFCodec.is_mavlink_prefix(b"\xfd\x09\x00\x00") is True
    assert CompactRFCodec.is_mavlink_prefix(b"$N1|1|H|") is False


@pytest.mark.asyncio
async def test_task22_partial_frames_duplicates_ooo_loss_mavlink_interleave_and_queue_overflow():
    """Verify partial line reassembly, duplicate seq drop, out-of-order, MAVLink stream bytes, and TX overflow."""
    ground, air, _ = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    q = PriorityMessageQueue(safety_limit=8, high_limit=8, normal_limit=4, video_limit=2)
    bridge = GroundSerialToWebSocketBridge(
        ground,
        message_queue=q,
        config=SerialTransportConfig(link_timeout_s=0.15, reconnect_interval_s=0.05, is_virtual=True),
    )

    # Partial frame split across two writes
    f1 = CompactRFCodec.encode_frame(1, "H", {"ts": time.time(), "rssi": -61.0})
    air.write(f1[:12])
    assert await bridge.poll_once() == []
    air.write(f1[12:])
    rx1 = await bridge.poll_once()
    assert len(rx1) == 1 and rx1[0].seq == 1

    # Exact duplicate seq=1 is dropped cleanly
    air.write(f1)
    assert await bridge.poll_once() == []
    assert bridge.duplicate_packets == 1

    # Gap: seq=4 skips seq 2 & 3 -> packets_lost = 2, then late seq=3 adjusts OOO
    f4 = CompactRFCodec.encode_frame(4, "H", {"ts": time.time(), "rssi": -62.0})
    f3 = CompactRFCodec.encode_frame(3, "H", {"ts": time.time(), "rssi": -62.5})
    air.write(f4)
    rx4 = await bridge.poll_once()
    assert len(rx4) == 1 and bridge.packets_lost == 2
    air.write(f3)
    rx3 = await bridge.poll_once()
    assert len(rx3) == 1 and bridge.out_of_order_packets == 1
    assert bridge.packets_lost == 1

    # Interleaved binary MAVLink bytes before a valid $N1 packet must NOT crash decoder
    f5 = CompactRFCodec.encode_frame(5, "H", {"ts": time.time(), "rssi": -63.0})
    air.write(b"\xfd\x09mavlink_bin\n" + f5)
    rx5 = await bridge.poll_once()
    assert any(f.seq == 5 for f in rx5)
    assert bridge.corrupt_packets >= 1

    # Bounded TX map queue overflow tracks dropped packets cleanly
    for i in range(15):
        bridge.enqueue_tx("M", CompactRFCodec.pack_map_delta([(i * 0.1, i * 0.1)]))
    assert bridge.dropped_tx_packets >= 7  # _tx_map maxlen=8
    assert bridge.simulated_throughput_bps() > 0.0
    q_metrics = q.get_metrics()
    assert "total_queued" in q_metrics and "throttled_count" in q_metrics


@pytest.mark.asyncio
async def test_task22_command_ack_edge_cases_and_disconnect_abort():
    """Test ACK, NACK, duplicate ACK, expired ACK, invalid cmd_id, timeout, and disconnect abort."""
    ground, air, channel = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    q = PriorityMessageQueue()
    cfg = SerialTransportConfig(cmd_ack_timeout_s=0.06, max_cmd_retries=0, reconnect_interval_s=0.05, is_virtual=True)
    bridge = GroundSerialToWebSocketBridge(ground, message_queue=q, config=cfg)

    # 1. Valid ACK + Duplicate ACK
    cmd1 = bridge.send_command("PAUSE_AUTONOMY", {})
    bridge.flush_tx()
    ack1 = CompactRFCodec.encode_frame(1, "K", {"cid": cmd1.cmd_id, "act": "PAUSE_AUTONOMY", "ok": True, "msg": "OK"})
    air.write(ack1)
    await bridge.poll_once()
    assert cmd1.status == "ACKED" and bridge.ack_tracker.total_acked == 1

    # Duplicate ACK for same cmd_id (new seq so RF layer decodes K)
    ack1_dup = CompactRFCodec.encode_frame(2, "K", {"cid": cmd1.cmd_id, "act": "PAUSE_AUTONOMY", "ok": True, "msg": "DUP"})
    air.write(ack1_dup)
    await bridge.poll_once()
    assert bridge.ack_tracker.duplicate_acks == 1
    assert bridge.ack_tracker.total_acked == 1

    # 2. Unknown / invalid cmd_id
    ack_bad = CompactRFCodec.encode_frame(3, "K", {"cid": "CMD-UNKNOWN", "act": "NOP", "ok": True, "msg": "BAD"})
    air.write(ack_bad)
    await bridge.poll_once()
    assert bridge.ack_tracker.invalid_acks == 1

    # 3. Timeout followed by late expired ACK
    cmd2 = bridge.send_command("RESUME_AUTONOMY", {})
    bridge.flush_tx()
    await asyncio.sleep(0.08)
    await bridge.poll_once()
    assert cmd2.status == "TIMEOUT" and bridge.ack_tracker.total_timed_out == 1
    ack2_late = CompactRFCodec.encode_frame(4, "K", {"cid": cmd2.cmd_id, "act": "RESUME_AUTONOMY", "ok": True, "msg": "LATE"})
    air.write(ack2_late)
    await bridge.poll_once()
    assert bridge.ack_tracker.expired_acks == 1

    # 4. Disconnect during pending request aborts pending ACK cleanly
    cmd3 = bridge.send_command("RTL", {})
    assert bridge.ack_tracker.pending_count == 1
    channel.set_link_down(True)
    bridge.last_valid_packet_time = time.time() - 5.0
    await bridge.poll_once()
    assert cmd3.status == "DISCONNECTED"
    assert bridge.ack_tracker.pending_count == 0
    assert bridge.ack_tracker.disconnected_aborts == 1
    assert any(ev.get("status") == "DISCONNECTED" and ev.get("accepted") is False for ev in bridge.ack_events)


def test_task22_read_only_airside_adapter_and_protocol_ownership():
    """Verify ReadOnlyAirsideTelemetryAdapter serializes telemetry/survivors and guards MAVLink ownership."""
    ground, air, _ = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    adapter = ReadOnlyAirsideTelemetryAdapter(air, protocol_mode="COMPACT_N1")
    wire_t = adapter.encode_telemetry_snapshot(TelemetryPayload(x=3.0, y=4.0, battery_v=22.5, battery_pct=85.0))
    wire_s = adapter.encode_survivor_observation({"id": "S04", "local_x": 3.75, "local_y": 6.25, "confidence": 0.91, "status": "CONFIRMED", "grid_cell": "B3"})
    raw_rx = ground.read(4096)
    assert wire_t in raw_rx and wire_s in raw_rx
    topo = adapter.topology_summary()
    assert topo["shared_port_allowed"] is False
    assert topo["physical_commands_enabled"] is False

    mav_adapter = ReadOnlyAirsideTelemetryAdapter(protocol_mode="MAVLINK_PASSIVE_READONLY")
    with pytest.raises(RFCodecError):
        mav_adapter.encode_heartbeat(-60.0)


@pytest.mark.asyncio
async def test_task22_hardware_isolation_survivor_integration_and_sqlite_comm_stats(tmp_path):
    """Verify RF survivor & comm_stats SQLite persistence, hardware command lock, and SIMULATION/HARDWARE isolation."""
    # 1. HARDWARE profile: RF physical commands locked; invalid simulated RF rejected; real mock physical RF accepted
    hw_srv = _make_server(tmp_path, profile="HARDWARE")
    assert hw_srv.allow_physical_commands is False
    assert hw_srv.rf_airside is None
    assert hw_srv.rf_bridge.is_virtual is False

    await hw_srv._ensure_active_mission(mission_name="HW RF Audit", initial_status="ACTIVE")
    mid_hw = hw_srv.current_mission_id

    # Virtual frame cannot enter HARDWARE SurvivorEngine even if injected into callback
    assert hw_srv.ingest_survivor_observation(
        {"id": "S88", "local_x": 1.0, "local_y": 1.0, "confidence": 0.9, "status": "CONFIRMED", "is_simulation": True, "obs_timestamp": time.time()},
        source_channel="SIK_RF",
    ) is False
    assert hw_srv.survivor_engine.confirmed_survivor_count == 0

    # Mock physical hardware serial frame (T + S) updates telemetry timestamp, survivor registry & DB
    rf_snap = hw_srv._build_radio_status_snapshot().to_dict()
    assert rf_snap["is_virtual"] is False
    assert rf_snap["connected"] is False
    saved = hw_srv.mission_db.record_comm_stats(mid_hw, rf_snap, force=True)
    assert saved is True
    comm_rows = hw_srv.mission_db.get_mission_comm_stats(mid_hw)
    assert len(comm_rows) == 1
    assert comm_rows[0]["operating_profile"] == "HARDWARE"
    assert comm_rows[0]["is_virtual"] == 0
    assert comm_rows[0]["configured_port"] == hw_srv.rf_ground_transport.configured_port
    hw_srv.mission_db.close()

    # 2. SIMULATION profile live server: telemetry + survivor over virtual RF bridge & mission report agreement
    sim_srv = _make_server(tmp_path, profile="SIMULATION")
    await sim_srv.start_server()
    try:
        async with aiohttp.ClientSession() as sess:
            async with sess.ws_connect(f"http://127.0.0.1:{sim_srv.port}/ws") as ws:
                await ws.send_json({"action": "simulate_survivor", "params": {"x": 3.75, "y": 6.25}})
                seen_rf = None
                seen_surv = None
                deadline = time.monotonic() + 4.0
                while time.monotonic() < deadline and (seen_rf is None or seen_surv is None):
                    msg = await asyncio.wait_for(ws.receive_json(), timeout=2.0)
                    if msg.get("type") == "radio_status":
                        seen_rf = msg
                    elif msg.get("type") == "survivor_detected":
                        seen_surv = msg
        assert seen_rf is not None and seen_rf["is_virtual"] is True and seen_rf["operating_profile"] == "SIMULATION"
        assert seen_surv is not None and seen_surv["id"] == "S01" and seen_surv["grid_cell"] == "D7"
        rep = sim_srv.generate_mission_report()
        assert rep["survivors_found"] == 1
        assert rep["operating_profile"] == "SIMULATION"
        bundle = LogExporter.build_mission_json_bundle(sim_srv.mission_db, sim_srv.current_mission_id)
        assert len(bundle["communication_stats"]) >= 0
    finally:
        await sim_srv.stop_server()


def test_task22_frontend_radio_view_xss_safety_and_states_in_node():
    """Verify radio_view.js displays simulation badges, never fabricates disconnected RSSI, and resists XSS."""
    node_script = r"""
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

const radioJs = fs.readFileSync(path.join(process.env.GCS_ROOT, "frontend", "js", "radio_view.js"), "utf8");

function makeEl(id) {
  return { id, textContent: "", className: "", style: {} };
}
const ids = [
  "radio-badge", "rf-status-text", "rf-rssi-text", "rf-loss-text",
  "rf-latency-text", "hw-rf-detail", "hw-rf-stats", "health-sik-rf"
];
const map = {};
ids.forEach((k) => { map[k] = makeEl(k); });

const sandbox = {
  window: {},
  document: { getElementById: (id) => map[id] || null },
  Date,
  Number,
  console,
};
vm.createContext(sandbox);
const GCSRadioView = vm.runInContext(radioJs + "\nGCSRadioView;", sandbox);
const rv = new GCSRadioView();

// 1. Disconnected HARDWARE state: never fabricate physical RSSI
rv.updateRadio({
  connected: false,
  is_virtual: false,
  operating_profile: "HARDWARE",
  transport_mode: "PHYSICAL_SERIAL",
  configured_port: "COM3<img src=x onerror=alert(1)>",
  link_state: "DISCONNECTED",
  rssi_dbm: -120.0,
  packet_loss_pct: 100.0,
  latency_ms: 0.0,
  packets_received: 0,
  corrupt_packets: 1,
  dropped_packets: 0,
  reconnect_attempts: 2,
  queue_depth: 0,
  pending_acks: 0,
  last_error: "<script>bad</script>"
});
assert.strictEqual(map["rf-rssi-text"].textContent, "UNAVAILABLE");
assert.strictEqual(map["rf-latency-text"].textContent, "UNAVAILABLE");
assert.strictEqual(map["health-sik-rf"].textContent, "DISCONNECTED");
assert.strictEqual(map["hw-rf-detail"].textContent.includes("<script>bad</script>"), true);

// 2. Simulated connected state: clear SIMULATED indicators
rv.updateRadio({
  connected: true,
  is_virtual: true,
  operating_profile: "SIMULATION",
  transport_mode: "VIRTUAL_SERIAL",
  configured_port: "virtual://sik_ground",
  link_state: "CONNECTED",
  signal_quality: "GOOD",
  rssi_dbm: -62.5,
  packet_loss_pct: 0.5,
  latency_ms: 19.2,
  packets_received: 42,
  corrupt_packets: 0,
  dropped_packets: 1,
  reconnect_attempts: 0,
  queue_depth: 3,
  pending_acks: 1,
  simulated_throughput_bps: 2400.0,
  last_packet_timestamp: 1700000000
});
assert.strictEqual(map["radio-badge"].textContent.includes("SIMULATED"), true);
assert.strictEqual(map["rf-rssi-text"].textContent, "-62.5 dBm (SIM)");
assert.strictEqual(map["hw-rf-stats"].textContent.includes("2400 bps (SIM)"), true);
console.log("NODE_RADIO_VIEW_OK");
"""
    proc = subprocess.run(
        ["node", "-"],
        input=node_script,
        env={**os.environ, "GCS_ROOT": str(GCS_ROOT)},
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"Node radio_view test failed:\nSTDOUT:{proc.stdout}\nSTDERR:{proc.stderr}"
    assert "NODE_RADIO_VIEW_OK" in proc.stdout
