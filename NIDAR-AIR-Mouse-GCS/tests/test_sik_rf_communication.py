"""
test_sik_rf_communication.py — Automated Tests for 433 MHz SiK RF Link (Task 06)
===================================================================================
Simulates and verifies without physical hardware or real radio transmissions:
  1. Configurable SerialTransport (Physical vs Virtual separation)
  2. Compact RF message framing, CRC-16 validation & bounds checks
  3. Explicit rejection of continuous RGB/thermal video over RF
  4. Bounded queues & strict Safety Alert prioritization
  5. Normal packet delivery, delayed packets, packet corruption, and packet-loss metrics
  6. Connection-loss monitoring & automatic reconnection
  7. Command ACK, RTT measurement, retry & timeout alerting
  8. Bandwidth-aware map delta & survivor throttling
  9. End-to-end GCSServer WebSocket telemetry over virtual serial link
"""

import asyncio
import time
import aiohttp
import pytest

from config.config_manager import ConfigManager
from backend.message_queue import PriorityMessageQueue
from backend.radio_manager import SerialRadioLink, SimulatedRadioLink
from backend.schemas import TelemetryPayload
from backend.server import GCSServer
from backend.sik_rf_link import (
    CompactRFCodec,
    CorruptPacketError,
    GroundSerialToWebSocketBridge,
    PhysicalSerialTransport,
    RFCodecError,
    RFVideoUnsupportedError,
    SerialTransportConfig,
    SimulatedAirsideRFNode,
    create_virtual_serial_pair,
)


def test_physical_vs_virtual_transport_distinction():
    phys_cfg = SerialTransportConfig(port="COM99", baud=57600, is_virtual=False)
    phys = PhysicalSerialTransport(phys_cfg)
    assert phys.is_virtual is False
    # Never fakes open hardware port
    assert phys.open() is False
    assert phys.last_error is not None

    sim_radio = SimulatedRadioLink(frequency_mhz=433, tx_power_mw=100)
    assert sim_radio.is_virtual is True
    assert sim_radio.get_status_payload().transport_mode == "VIRTUAL_SERIAL"

    hw_radio = SerialRadioLink(port="COM99", baud=57600, transport=phys)
    assert hw_radio.is_virtual is False
    assert hw_radio.get_status_payload().transport_mode == "PHYSICAL_SERIAL"
    assert hw_radio.get_status_payload().video_over_rf_supported is False


def test_compact_codec_validation_and_video_rejection():
    telem = TelemetryPayload(
        x=3.25, y=4.5, z=1.8, altitude=1.8, heading=90.0,
        velocity=0.65, battery_v=22.4, battery_pct=84.0, battery_a=12.5,
        flight_mode="GUIDED", armed=True, grid_cell="B3",
    )
    compact = CompactRFCodec.pack_telemetry(telem)
    wire = CompactRFCodec.encode_frame(1, "T", compact)
    assert len(wire) < 160  # Compact telemetry fits well below 1024-byte MTU

    decoded = CompactRFCodec.decode_frame(wire)
    assert decoded.seq == 1
    assert decoded.msg_type == "T"
    unpacked = CompactRFCodec.unpack_telemetry(decoded.payload)
    assert unpacked.x == pytest.approx(3.25, abs=0.01)
    assert unpacked.battery_v == pytest.approx(22.4, abs=0.01)
    assert unpacked.armed is True

    # Corrupted byte fails CRC-16 check
    bad = bytearray(wire)
    bad[10] ^= 0xFF
    with pytest.raises(CorruptPacketError):
        CompactRFCodec.decode_frame(bytes(bad))

    # Schema validation catches invalid telemetry battery percentage
    invalid_wire = CompactRFCodec.encode_frame(2, "T", {"x": 1.0, "y": 2.0, "bv": 22.0, "bp": 150.0})
    with pytest.raises(RFCodecError):
        CompactRFCodec.decode_frame(invalid_wire)

    # Video over 433 MHz SiK RF is strictly rejected
    with pytest.raises(RFVideoUnsupportedError):
        CompactRFCodec.encode_frame(3, "V", {"frame_base64": "AAAA"})
    with pytest.raises(RFVideoUnsupportedError):
        CompactRFCodec.encode_frame(4, "T", {"type": "camera_frame", "x": 0, "y": 0, "bv": 22, "bp": 90})


@pytest.mark.asyncio
async def test_safety_alert_priority_over_normal_and_video():
    q = PriorityMessageQueue(safety_limit=10, high_limit=10, normal_limit=10, video_limit=2)
    q.start()
    delivered = []

    class DummyWS:
        closed = False
        async def send_json(self, msg):
            delivered.append(msg)

    ws = DummyWS()
    q.register_client(ws)

    # Enqueue in reverse priority order: video, normal, high, critical safety alert
    await q.put_video_frame("rgb", {"type": "camera_frame", "camera_id": "rgb"})
    await q.put_normal({"type": "telemetry", "x": 1.0})
    await q.put_high({"type": "survivor_detected", "id": "S01"})
    await q.put_safety_alert({"type": "safety_alert", "code": "LOW_BATT", "level": "CRITICAL", "message": "Battery Critical"})

    await asyncio.sleep(0.08)
    q.stop()

    assert len(delivered) >= 4
    assert delivered[0]["type"] == "safety_alert"
    assert delivered[1]["type"] == "survivor_detected"


@pytest.mark.asyncio
async def test_normal_delayed_corrupt_and_packet_loss_simulation():
    ground, air, channel = create_virtual_serial_pair(delay_ms=45.0, jitter_ms=0.0, seed=11)
    q = PriorityMessageQueue()
    bridge = GroundSerialToWebSocketBridge(
        ground,
        message_queue=q,
        config=SerialTransportConfig(link_timeout_s=1.0, reconnect_interval_s=0.1, is_virtual=True),
    )
    airside = SimulatedAirsideRFNode(air)

    # Video enqueue through RF bridge is rejected
    assert bridge.enqueue_tx("V", {"frame_base64": "fake"}) is False
    assert bridge.rejected_video_packets == 1

    # 1. Delayed packet arrives after delay_ms passes
    airside.send_telemetry(TelemetryPayload(x=4.0, y=5.0, battery_v=22.1, battery_pct=80.0))
    early = await bridge.poll_once()
    assert len(early) == 0  # Still in flight due to 45 ms RF propagation delay
    await asyncio.sleep(0.06)
    delayed_rx = await bridge.poll_once()
    assert len(delayed_rx) == 1
    assert bridge.latency_ms >= 30.0

    # 2. Packet corruption + sequence gap detection
    channel.delay_ms = 0.0
    corrupt_wire = CompactRFCodec.encode_frame(
        2, "T", CompactRFCodec.pack_telemetry(TelemetryPayload(x=4.5, y=5.0, battery_v=22.1, battery_pct=79.0))
    )
    bad = bytearray(corrupt_wire)
    bad[14] ^= 0x33
    air.write(bytes(bad))

    # Send seq=5 directly (seq 2 corrupt + seqs 3,4 skipped -> lost count += 3)
    good_seq5 = CompactRFCodec.encode_frame(
        5, "T", CompactRFCodec.pack_telemetry(TelemetryPayload(x=5.0, y=5.5, battery_v=22.0, battery_pct=78.0))
    )
    air.write(good_seq5)
    rx2 = await bridge.poll_once()
    assert len(rx2) == 1
    assert rx2[0].seq == 5
    assert bridge.corrupt_packets == 1
    assert bridge.packets_lost >= 3
    status = bridge.get_radio_status()
    assert status.is_virtual is True
    assert status.corrupt_packets == 1
    assert status.packet_loss_pct > 0.0


@pytest.mark.asyncio
async def test_connection_loss_monitoring_and_auto_reconnect():
    ground, air, channel = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    q = PriorityMessageQueue()
    cfg = SerialTransportConfig(link_timeout_s=0.12, reconnect_interval_s=0.05, is_virtual=True)
    bridge = GroundSerialToWebSocketBridge(ground, message_queue=q, config=cfg)
    airside = SimulatedAirsideRFNode(air)

    airside.send_heartbeat(rssi_dbm=-64.0)
    await bridge.poll_once()
    assert bridge.link_state == "CONNECTED"

    # Sever RF link and wait beyond link_timeout_s
    channel.set_link_down(True)
    await asyncio.sleep(0.18)
    await bridge.poll_once()
    assert bridge.link_state in ("LINK_LOST", "RECONNECTING")
    assert bridge.get_radio_status().connected is False
    assert any(a["code"] == "LINK_LOSS" for a in bridge.safety_alerts)

    # Restore RF link -> bridge automatically reconnects cleanly
    channel.set_link_down(False)
    await asyncio.sleep(0.08)
    await bridge.poll_once()
    airside.send_heartbeat(rssi_dbm=-66.0)
    await bridge.poll_once()
    assert bridge.link_state == "CONNECTED"
    assert bridge.reconnect_attempts >= 1
    assert bridge.get_radio_status().connected is True


@pytest.mark.asyncio
async def test_command_ack_and_timeout_handling():
    ground, air, _ = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    q = PriorityMessageQueue()
    cfg = SerialTransportConfig(cmd_ack_timeout_s=0.08, max_cmd_retries=1, reconnect_interval_s=0.05, is_virtual=True)
    bridge = GroundSerialToWebSocketBridge(ground, message_queue=q, config=cfg)
    airside = SimulatedAirsideRFNode(air)

    # 1. Successful ACK round trip
    cmd_ok = bridge.send_command("TAKEOFF", {"altitude": 2.5})
    bridge.flush_tx()
    airside.process_incoming_commands()
    await bridge.poll_once()
    assert cmd_ok.status == "ACKED"
    assert cmd_ok.ack_rtt_ms is not None
    assert bridge.ack_tracker.total_acked == 1

    # 2. Dropped ACK -> retry -> final TIMEOUT safety alert
    airside.drop_next_ack = True
    cmd_timeout = bridge.send_command("RTL", {})
    bridge.flush_tx()
    airside.process_incoming_commands()  # drops 1st ACK
    await asyncio.sleep(0.10)
    await bridge.poll_once()  # triggers retry #1
    assert cmd_timeout.retries == 1

    airside.drop_next_ack = True
    airside.process_incoming_commands()  # drops retry ACK too
    await asyncio.sleep(0.10)
    await bridge.poll_once()  # marks TIMEOUT
    assert cmd_timeout.status == "TIMEOUT"
    assert bridge.ack_tracker.total_timed_out == 1
    assert any(a["code"] == "TIMEOUT" for a in bridge.safety_alerts)


@pytest.mark.asyncio
async def test_bandwidth_aware_map_and_survivor_throttling():
    ground, air, _ = create_virtual_serial_pair(delay_ms=0.0, jitter_ms=0.0)
    q = PriorityMessageQueue()
    bridge = GroundSerialToWebSocketBridge(ground, message_queue=q)
    airside = SimulatedAirsideRFNode(air)

    # Large occupied cell list must be decimated to fit SiK MTU
    dense_occ = [(i * 0.05, i * 0.05) for i in range(400)]
    compact_map = CompactRFCodec.pack_map_delta(dense_occ, max_occupied=24)
    assert len(compact_map["o"]) <= 24
    wire = CompactRFCodec.encode_frame(1, "M", compact_map)
    assert len(wire) <= CompactRFCodec.MAX_FRAME_BYTES

    # Rapid duplicate survivor updates throttled inside 2s window
    airside.send_frame("S", {"id": "S01", "x": 4.0, "y": 6.0, "c": 0.91, "gx": 2, "gy": 3, "gc": "B3", "st": "CONFIRMED"})
    airside.send_frame("S", {"id": "S01", "x": 4.0, "y": 6.0, "c": 0.91, "gx": 2, "gy": 3, "gc": "B3", "st": "CONFIRMED"})
    await bridge.poll_once()
    assert q.high_queue.qsize() == 1


@pytest.mark.asyncio
async def test_gcs_server_receives_simulated_telemetry_over_virtual_rf_and_hardware_isolation(tmp_path):
    # 1. HARDWARE profile uses PhysicalSerialTransport (never instantiates virtual airside simulator)
    cfg_path = tmp_path / "hw_cfg.json"
    base_cfg = ConfigManager().config
    base_cfg.general.mode = "HARDWARE"
    base_cfg.hardware.radio.serial_port = "COM254_NONEXISTENT"
    hw_cfg_mgr = ConfigManager(str(cfg_path))
    hw_cfg_mgr.save_config(base_cfg)
    hw_cfg_mgr = ConfigManager(str(cfg_path))

    hw_server = GCSServer(host="127.0.0.1", port=8093, config_mgr=hw_cfg_mgr)
    assert hw_server.rf_airside is None
    assert hw_server.rf_bridge.is_virtual is False
    assert hw_server.rf_bridge.transport_mode == "PHYSICAL_SERIAL"

    # 2. SIMULATION profile streams telemetry over VirtualSerialTransport -> WebSocket
    sim_server = GCSServer(host="127.0.0.1", port=8092)
    assert sim_server.rf_airside is not None
    assert sim_server.rf_bridge.is_virtual is True
    await sim_server.start_server()

    received_types = set()
    radio_msgs = []
    try:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect("http://127.0.0.1:8092/ws") as ws:
                await ws.send_json({"action": "start_mission"})
                for _ in range(40):
                    msg = await ws.receive_json(timeout=2.0)
                    received_types.add(msg.get("type"))
                    if msg.get("type") == "radio_status":
                        radio_msgs.append(msg)
                    if "telemetry" in received_types and "radio_status" in received_types and sim_server.rf_bridge.packets_received >= 1:
                        break
        assert "telemetry" in received_types
        assert sim_server.rf_bridge.packets_received >= 1
        assert radio_msgs[-1]["is_virtual"] is True
        assert radio_msgs[-1]["video_over_rf_supported"] is False
    finally:
        await sim_server.stop_server()
