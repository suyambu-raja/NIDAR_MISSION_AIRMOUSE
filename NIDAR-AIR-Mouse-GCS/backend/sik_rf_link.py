"""
sik_rf_link.py — 433 MHz SiK RF Telemetry, Virtual Serial & Ground Serial-to-WebSocket Bridge
=============================================================================================
Implements:
  1. Configurable Serial Transport Interface (PhysicalSerialTransport & VirtualSerialTransport)
  2. VirtualRFChannel with delay/jitter, packet drops, byte corruption, and disconnect/reconnect
  3. CompactRFCodec with CRC-16-CCITT, sequence numbers, schema checks, and video-over-RF rejection
  4. CommandAckTracker with timeout, retry, and RTT measurement
  5. GroundSerialToWebSocketBridge with bounded priority TX/RX, safety alert prioritization,
     bandwidth-aware map/survivor decimation, link-loss detection, and auto-reconnection
  6. SimulatedAirsideRFNode generating compact telemetry, survivors, map deltas, and command ACKs
     over VirtualSerialTransport (no physical radio required)
"""

from __future__ import annotations

import asyncio
from collections import deque
from dataclasses import dataclass, field
import json
import math
import platform
import random
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from backend.message_queue import PriorityMessageQueue
from backend.schemas import (
    EventPayload,
    MapUpdatePayload,
    MessageType,
    RadioStatusPayload,
    SurvivorPayload,
    TelemetryPayload,
)


class RFCodecError(ValueError):
    """Base validation error for RF frames."""


class CorruptPacketError(RFCodecError):
    """Raised when CRC-16 checksum or wire framing fails."""


class RFVideoUnsupportedError(RFCodecError):
    """Raised when continuous RGB or thermal video is pushed over the 433 MHz SiK RF link."""


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """Computes standard CRC-16-CCITT checksum for compact SiK RF frame validation."""
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class SerialTransportConfig:
    port: str = "COM3"
    linux_port: str = "/dev/ttyUSB0"
    baud: int = 57600
    timeout_s: float = 0.05
    frequency_mhz: int = 433
    tx_power_mw: int = 100
    air_data_rate_kbps: int = 64
    link_timeout_s: float = 2.5
    reconnect_interval_s: float = 1.0
    cmd_ack_timeout_s: float = 1.5
    max_cmd_retries: int = 2
    allow_video_over_rf: bool = False
    is_virtual: bool = True


def resolve_serial_port(config: SerialTransportConfig, platform_name: Optional[str] = None) -> str:
    """Selects OS-appropriate configured serial port (Windows COM* vs Linux /dev/tty*)."""
    sys_name = str(platform_name if platform_name is not None else platform.system()).lower()
    if sys_name.startswith("win"):
        return str(config.port or "").strip()
    return str(config.linux_port or config.port or "").strip()


class BaseSerialTransport:
    """Configurable serial byte-stream interface shared by hardware and virtual RF modems."""

    def __init__(self, config: Optional[SerialTransportConfig] = None) -> None:
        self.config = config or SerialTransportConfig()
        self.is_virtual: bool = bool(self.config.is_virtual)
        self._last_error: Optional[str] = None

    @property
    def configured_port(self) -> str:
        return str(self.config.port or "")

    @property
    def is_open(self) -> bool:
        return False

    @property
    def last_error(self) -> Optional[str]:
        return self._last_error

    def open(self) -> bool:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError

    def write(self, data: bytes) -> int:
        raise NotImplementedError

    def read(self, max_bytes: int = 4096) -> bytes:
        raise NotImplementedError

    def configure(self, baud: Optional[int] = None, timeout_s: Optional[float] = None) -> None:
        if baud is not None:
            self.config.baud = int(baud)
        if timeout_s is not None:
            self.config.timeout_s = float(timeout_s)


class PhysicalSerialTransport(BaseSerialTransport):
    """Real hardware serial port adapter for 433 MHz 100 mW SiK telemetry radio."""

    def __init__(
        self,
        config: Optional[SerialTransportConfig] = None,
        *,
        platform_name: Optional[str] = None,
        serial_factory: Optional[Callable[..., Any]] = None,
    ) -> None:
        cfg = config or SerialTransportConfig(is_virtual=False)
        cfg.is_virtual = False
        super().__init__(cfg)
        self.is_virtual = False
        self._platform_name = platform_name
        self._serial_factory = serial_factory
        self._serial = None

    @property
    def configured_port(self) -> str:
        return resolve_serial_port(self.config, platform_name=self._platform_name)

    @property
    def is_open(self) -> bool:
        return bool(self._serial is not None and getattr(self._serial, "is_open", False))

    def open(self) -> bool:
        self._last_error = None
        target_port = self.configured_port
        if not target_port or target_port.startswith("virtual://"):
            self._serial = None
            self._last_error = f"Invalid hardware serial port configuration: '{target_port}'"
            return False
        try:
            factory = self._serial_factory
            if factory is None:
                import serial  # type: ignore
                factory = serial.Serial

            self._serial = factory(
                port=target_port,
                baudrate=int(self.config.baud),
                timeout=float(self.config.timeout_s),
                write_timeout=float(max(0.1, self.config.timeout_s)),
            )
            if not self.is_open:
                self._last_error = f"Serial device did not report open state ({target_port})"
                self.close()
                return False
            return True
        except Exception as exc:
            self._serial = None
            self._last_error = f"Serial open failed ({target_port} @ {self.config.baud}): {exc}"
            return False

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def write(self, data: bytes) -> int:
        if not self.is_open or self._serial is None:
            self._last_error = "Physical serial port not open"
            return 0
        try:
            written = self._serial.write(data)
            return int(written or 0)
        except Exception as exc:
            self._last_error = f"Serial write error ({self.configured_port}): {exc}"
            self.close()
            return 0

    def read(self, max_bytes: int = 4096) -> bytes:
        if not self.is_open or self._serial is None:
            return b""
        try:
            waiting_raw = getattr(self._serial, "in_waiting", 0)
            waiting = 0 if (isinstance(waiting_raw, bool) or waiting_raw is None) else int(waiting_raw)
            to_read = min(max_bytes, waiting if waiting > 0 else 64)
            chunk = self._serial.read(max(1, to_read))
            return bytes(chunk or b"")
        except Exception as exc:
            self._last_error = f"Serial read error ({self.configured_port}): {exc}"
            self.close()
            return b""


class VirtualRFChannel:
    """
    In-memory RF propagation channel connecting two VirtualSerialTransport ends.
    Supports configurable delay, jitter, packet drop, payload corruption, and disconnect.
    """

    def __init__(
        self,
        delay_ms: float = 18.0,
        jitter_ms: float = 4.0,
        drop_probability: float = 0.0,
        corrupt_probability: float = 0.0,
        seed: Optional[int] = 42,
    ) -> None:
        self.delay_ms = max(0.0, float(delay_ms))
        self.jitter_ms = max(0.0, float(jitter_ms))
        self.drop_probability = max(0.0, min(1.0, float(drop_probability)))
        self.corrupt_probability = max(0.0, min(1.0, float(corrupt_probability)))
        self.link_down: bool = False
        self._rng = random.Random(seed)
        self._a_to_b: Deque[Tuple[float, bytes]] = deque(maxlen=512)
        self._b_to_a: Deque[Tuple[float, bytes]] = deque(maxlen=512)
        self.total_dropped_by_rf: int = 0
        self.total_corrupted_by_rf: int = 0
        self.total_bytes_transferred: int = 0

    def set_link_down(self, down: bool) -> None:
        self.link_down = bool(down)

    def _maybe_corrupt(self, payload: bytes) -> bytes:
        if len(payload) < 12 or self._rng.random() >= self.corrupt_probability:
            return payload
        buf = bytearray(payload)
        # Corrupt a byte inside frame body (preserve trailing newline delimiter)
        idx = self._rng.randint(4, max(4, len(buf) - 2))
        buf[idx] ^= 0x5A
        if buf[idx] == ord("\n"):
            buf[idx] = ord("X")
        self.total_corrupted_by_rf += 1
        return bytes(buf)

    def transmit(self, direction: str, data: bytes) -> int:
        if self.link_down or not data:
            return 0
        self.total_bytes_transferred += len(data)
        if self.drop_probability > 0.0 and self._rng.random() < self.drop_probability:
            self.total_dropped_by_rf += 1
            return len(data)  # Serial write succeeds locally, RF packet lost in air

        jitter = self._rng.uniform(-self.jitter_ms, self.jitter_ms) if self.jitter_ms > 0 else 0.0
        deliver_at = time.monotonic() + max(0.0, self.delay_ms + jitter) / 1000.0
        mutated = self._maybe_corrupt(data)
        target = self._a_to_b if direction == "a_to_b" else self._b_to_a
        target.append((deliver_at, mutated))
        return len(data)

    def receive(self, direction: str, max_bytes: int = 4096) -> bytes:
        if self.link_down:
            return b""
        q = self._a_to_b if direction == "a_to_b" else self._b_to_a
        now = time.monotonic()
        chunks: List[bytes] = []
        total = 0
        while q and q[0][0] <= now and total < max_bytes:
            _, pkt = q.popleft()
            chunks.append(pkt)
            total += len(pkt)
        return b"".join(chunks)


class VirtualSerialTransport(BaseSerialTransport):
    """Virtual serial modem bound to one side ('ground' or 'air') of a VirtualRFChannel."""

    def __init__(
        self,
        channel: VirtualRFChannel,
        side: str = "ground",
        config: Optional[SerialTransportConfig] = None,
    ) -> None:
        cfg = config or SerialTransportConfig(port=f"virtual://sik_{side}", is_virtual=True)
        cfg.is_virtual = True
        super().__init__(cfg)
        self.channel = channel
        self.side = side
        self.is_virtual = True
        self._opened = False

    @property
    def is_open(self) -> bool:
        return bool(self._opened and not self.channel.link_down)

    def open(self) -> bool:
        if self.channel.link_down:
            self._opened = False
            self._last_error = "Virtual RF channel is disconnected"
            return False
        self._opened = True
        self._last_error = None
        return True

    def close(self) -> None:
        self._opened = False

    def write(self, data: bytes) -> int:
        if not self._opened or self.channel.link_down:
            self._last_error = "Virtual serial link down"
            return 0
        direction = "a_to_b" if self.side == "ground" else "b_to_a"
        return self.channel.transmit(direction, data)

    def read(self, max_bytes: int = 4096) -> bytes:
        if not self._opened or self.channel.link_down:
            return b""
        direction = "b_to_a" if self.side == "ground" else "a_to_b"
        return self.channel.receive(direction, max_bytes=max_bytes)


def create_virtual_serial_pair(
    delay_ms: float = 18.0,
    jitter_ms: float = 4.0,
    drop_probability: float = 0.0,
    corrupt_probability: float = 0.0,
    seed: Optional[int] = 42,
) -> Tuple[VirtualSerialTransport, VirtualSerialTransport, VirtualRFChannel]:
    """Creates a connected (ground_transport, air_transport, channel) simulation tuple."""
    channel = VirtualRFChannel(
        delay_ms=delay_ms,
        jitter_ms=jitter_ms,
        drop_probability=drop_probability,
        corrupt_probability=corrupt_probability,
        seed=seed,
    )
    ground = VirtualSerialTransport(channel, side="ground")
    air = VirtualSerialTransport(channel, side="air")
    ground.open()
    air.open()
    return ground, air, channel


@dataclass
class CompactFrame:
    seq: int
    msg_type: str  # "T", "A", "S", "M", "C", "K", "H"
    payload: Dict[str, Any]
    raw_bytes: int


class CompactRFCodec:
    """
    Compact framed protocol for 433 MHz 100 mW SiK telemetry radio (57600 baud):
        $N1|<seq>|<type>|<crc16_hex>|<compact_json>\n
    Continuous RGB or thermal video frames are explicitly forbidden over RF.
    """

    HEADER = "$N1"
    MAX_FRAME_BYTES = 1024
    VALID_TYPES = {"T", "A", "S", "M", "C", "K", "H"}

    @classmethod
    def encode_frame(cls, seq: int, msg_type: str, payload: Dict[str, Any]) -> bytes:
        msg_type = str(msg_type).upper().strip()
        if msg_type in ("V", "CAMERA_FRAME", "VIDEO") or payload.get("type") == MessageType.CAMERA_FRAME.value:
            raise RFVideoUnsupportedError(
                "Continuous RGB or thermal video transmission is not supported over 433 MHz SiK RF."
            )
        if msg_type not in cls.VALID_TYPES:
            raise RFCodecError(f"Unsupported RF frame type: {msg_type}")

        compact_json = json.dumps(payload, separators=(",", ":"), ensure_ascii=True)
        body = f"{int(seq)}|{msg_type}|{compact_json}".encode("ascii")
        crc = crc16_ccitt(body)
        frame = f"{cls.HEADER}|{int(seq)}|{msg_type}|{crc:04X}|{compact_json}\n".encode("ascii")
        if len(frame) > cls.MAX_FRAME_BYTES:
            raise RFCodecError(
                f"Encoded RF frame exceeds SiK MTU ({len(frame)} > {cls.MAX_FRAME_BYTES} bytes)"
            )
        return frame

    @classmethod
    def decode_frame(cls, raw_line: bytes) -> CompactFrame:
        line = raw_line.strip()
        if not line:
            raise CorruptPacketError("Empty RF frame")
        if len(line) > cls.MAX_FRAME_BYTES:
            raise CorruptPacketError(f"Oversized RF frame ({len(line)} bytes)")
        try:
            text = line.decode("ascii")
        except UnicodeDecodeError as exc:
            raise CorruptPacketError(f"Non-ASCII RF corruption: {exc}") from exc

        parts = text.split("|", 4)
        if len(parts) != 5 or parts[0] != cls.HEADER:
            raise CorruptPacketError("Invalid RF frame header")

        _, seq_str, msg_type, crc_hex, json_str = parts
        try:
            seq = int(seq_str)
            expected_crc = int(crc_hex, 16)
        except ValueError as exc:
            raise CorruptPacketError(f"Invalid seq/CRC field: {exc}") from exc

        if seq < 0:
            raise CorruptPacketError(f"Negative sequence number rejected: {seq}")

        if msg_type not in cls.VALID_TYPES:
            raise RFCodecError(f"Unknown RF message type: {msg_type}")

        actual_crc = crc16_ccitt(f"{seq}|{msg_type}|{json_str}".encode("ascii"))
        if actual_crc != expected_crc:
            raise CorruptPacketError(
                f"CRC-16 mismatch on seq={seq} (expected={expected_crc:04X}, got={actual_crc:04X})"
            )

        try:
            payload = json.loads(json_str)
        except json.JSONDecodeError as exc:
            raise CorruptPacketError(f"Corrupt JSON payload: {exc}") from exc

        if not isinstance(payload, dict):
            raise RFCodecError("Decoded RF payload must be a JSON object")

        cls.validate_payload(msg_type, payload)
        return CompactFrame(seq=seq, msg_type=msg_type, payload=payload, raw_bytes=len(raw_line))

    @staticmethod
    def is_mavlink_prefix(raw_bytes: bytes) -> bool:
        return bool(raw_bytes and raw_bytes[0] in (0xFD, 0xFE))

    @staticmethod
    def _require_finite(val: Any, field_name: str) -> float:
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            raise RFCodecError(f"Field '{field_name}' must be numeric")
        f = float(val)
        if not math.isfinite(f):
            raise RFCodecError(f"Non-finite numeric field '{field_name}'")
        return f

    @classmethod
    def validate_payload(cls, msg_type: str, p: Dict[str, Any]) -> None:
        if msg_type == "T":
            for req in ("x", "y", "bv", "bp"):
                if req not in p:
                    raise RFCodecError(f"Telemetry frame missing '{req}'")
                cls._require_finite(p[req], req)
            for opt in ("z", "h", "v", "ba", "t"):
                if opt in p and p[opt] is not None:
                    fval = cls._require_finite(p[opt], opt)
                    if opt == "t" and fval < 0.0:
                        raise RFCodecError("Telemetry timestamp cannot be negative")
            if not (0.0 <= float(p["bp"]) <= 100.0):
                raise RFCodecError(f"Battery percentage out of range: {p['bp']}")
            if float(p["bv"]) < 0.0:
                raise RFCodecError(f"Battery voltage negative: {p['bv']}")
        elif msg_type == "A":
            if "msg" not in p or not str(p["msg"]).strip():
                raise RFCodecError("Safety alert missing message")
            if "ts" in p and p["ts"] is not None:
                if cls._require_finite(p["ts"], "ts") < 0.0:
                    raise RFCodecError("Alert timestamp cannot be negative")
        elif msg_type == "S":
            for req in ("id", "x", "y", "c"):
                if req not in p:
                    raise RFCodecError(f"Survivor frame missing '{req}'")
            if not str(p["id"]).strip():
                raise RFCodecError("Survivor frame empty 'id'")
            cls._require_finite(p["x"], "x")
            cls._require_finite(p["y"], "y")
            conf = cls._require_finite(p["c"], "c")
            if not (0.0 <= conf <= 1.0):
                raise RFCodecError("Survivor confidence out of [0,1]")
            if "t" in p and p["t"] is not None:
                if cls._require_finite(p["t"], "t") < 0.0:
                    raise RFCodecError("Survivor timestamp cannot be negative")
        elif msg_type == "M":
            if "o" not in p or not isinstance(p["o"], list):
                raise RFCodecError("Map delta missing occupied cell list 'o'")
            for opt in ("w", "h", "r", "t"):
                if opt in p and p[opt] is not None:
                    cls._require_finite(p[opt], opt)
        elif msg_type == "C":
            if "id" not in p or "act" not in p:
                raise RFCodecError("Command frame missing 'id' or 'act'")
            if not str(p["id"]).strip() or not str(p["act"]).strip():
                raise RFCodecError("Command frame empty 'id' or 'act'")
        elif msg_type == "K":
            if "cid" not in p or "ok" not in p or not str(p["cid"]).strip():
                raise RFCodecError("ACK frame missing 'cid' or 'ok'")
            if "ts" in p and p["ts"] is not None:
                if cls._require_finite(p["ts"], "ts") < 0.0:
                    raise RFCodecError("ACK timestamp cannot be negative")
        elif msg_type == "H":
            if "ts" not in p:
                raise RFCodecError("Heartbeat missing 'ts'")
            if cls._require_finite(p["ts"], "ts") < 0.0:
                raise RFCodecError("Heartbeat timestamp cannot be negative")
            if "rssi" in p and p["rssi"] is not None:
                cls._require_finite(p["rssi"], "rssi")

    @staticmethod
    def pack_telemetry(telem: TelemetryPayload) -> Dict[str, Any]:
        return {
            "t": round(float(telem.timestamp), 2),
            "x": round(float(telem.x), 2),
            "y": round(float(telem.y), 2),
            "z": round(float(telem.z), 2),
            "h": round(float(telem.heading), 1),
            "v": round(float(telem.velocity), 2),
            "bv": round(float(telem.battery_v), 2),
            "bp": round(float(telem.battery_pct), 1),
            "ba": round(float(telem.battery_a), 2),
            "m": str(telem.flight_mode)[:12],
            "a": int(bool(telem.armed)),
            "gc": str(telem.grid_cell)[:6],
        }

    @staticmethod
    def unpack_telemetry(p: Dict[str, Any]) -> TelemetryPayload:
        z_val = float(p.get("z", 0.0))
        h_val = float(p.get("h", 0.0))
        return TelemetryPayload(
            timestamp=float(p.get("t", time.time())),
            x=float(p["x"]),
            y=float(p["y"]),
            z=z_val,
            altitude=z_val,
            heading=h_val,
            yaw=h_val,
            velocity=float(p.get("v", 0.0)),
            battery_v=float(p["bv"]),
            battery_pct=float(p["bp"]),
            battery_a=float(p.get("ba", 0.0)),
            flight_mode=str(p.get("m", "UNKNOWN")),
            armed=bool(p.get("a", False)),
            grid_cell=str(p.get("gc", "A1")),
        )

    @staticmethod
    def pack_map_delta(
        occupied_cells: List[Tuple[float, float]],
        free_cells: Optional[List[Tuple[float, float]]] = None,
        resolution: float = 0.05,
        width: int = 400,
        height: int = 400,
        max_occupied: int = 24,
        max_free: int = 16,
        is_simulation: bool = True,
        slam_mode: str = "SIMULATION",
    ) -> Dict[str, Any]:
        """Bandwidth-aware map quantization & decimation sized to fit SiK RF MTU."""
        step_occ = max(1, math.ceil(len(occupied_cells) / max(1, max_occupied)))
        occ_compact = [
            [round(float(c[0]), 1), round(float(c[1]), 1)]
            for c in occupied_cells[::step_occ][:max_occupied]
        ]
        free_list = free_cells or []
        step_free = max(1, math.ceil(len(free_list) / max(1, max_free)))
        free_compact = [
            [round(float(c[0]), 1), round(float(c[1]), 1)]
            for c in free_list[::step_free][:max_free]
        ]
        return {
            "t": round(time.time(), 2),
            "w": int(width),
            "h": int(height),
            "r": round(float(resolution), 3),
            "o": occ_compact,
            "f": free_compact,
            "sim": int(bool(is_simulation)),
            "sm": str(slam_mode)[:10],
        }


@dataclass
class PendingCommand:
    cmd_id: str
    action: str
    params: Dict[str, Any]
    sent_at: float
    timeout_s: float
    retries: int = 0
    max_retries: int = 2
    status: str = "PENDING"  # "PENDING", "ACKED", "NACKED", "TIMEOUT"
    ack_rtt_ms: Optional[float] = None
    ack_message: str = ""


class CommandAckTracker:
    """Tracks ground-to-air RF commands, matches COMMAND_ACK replies, and handles timeouts/retries."""

    def __init__(self, default_timeout_s: float = 1.5, max_retries: int = 2) -> None:
        self.default_timeout_s = float(default_timeout_s)
        self.max_retries = int(max_retries)
        self._pending: Dict[str, PendingCommand] = {}
        self._history: Deque[PendingCommand] = deque(maxlen=100)
        self._next_id = 1
        self.total_acked = 0
        self.total_nacked = 0
        self.total_timed_out = 0
        self.duplicate_acks = 0
        self.expired_acks = 0
        self.invalid_acks = 0
        self.disconnected_aborts = 0
        self.last_rtt_ms: float = 0.0

    def create_command(
        self,
        action: str,
        params: Optional[Dict[str, Any]] = None,
        timeout_s: Optional[float] = None,
    ) -> PendingCommand:
        cmd_id = f"CMD-{self._next_id:04d}"
        self._next_id += 1
        cmd = PendingCommand(
            cmd_id=cmd_id,
            action=str(action),
            params=dict(params or {}),
            sent_at=time.monotonic(),
            timeout_s=float(timeout_s if timeout_s is not None else self.default_timeout_s),
            max_retries=self.max_retries,
        )
        self._pending[cmd_id] = cmd
        return cmd

    def on_ack(self, cmd_id: str, ok: bool, message: str = "") -> Optional[PendingCommand]:
        cmd = self._pending.pop(cmd_id, None)
        if cmd is None:
            prev = next((h for h in reversed(self._history) if h.cmd_id == cmd_id), None)
            if prev is None:
                self.invalid_acks += 1
            elif prev.status == "TIMEOUT":
                self.expired_acks += 1
            else:
                self.duplicate_acks += 1
            return None
        cmd.ack_rtt_ms = round((time.monotonic() - cmd.sent_at) * 1000.0, 2)
        self.last_rtt_ms = cmd.ack_rtt_ms
        cmd.ack_message = message
        if ok:
            cmd.status = "ACKED"
            self.total_acked += 1
        else:
            cmd.status = "NACKED"
            self.total_nacked += 1
        self._history.append(cmd)
        return cmd

    def fail_pending_on_disconnect(self, reason: str = "RF link disconnected during pending request") -> List[PendingCommand]:
        aborted: List[PendingCommand] = []
        for cmd_id in list(self._pending.keys()):
            cmd = self._pending.pop(cmd_id)
            cmd.status = "DISCONNECTED"
            cmd.ack_message = reason
            self.disconnected_aborts += 1
            self._history.append(cmd)
            aborted.append(cmd)
        return aborted

    def check_timeouts(self, now: Optional[float] = None) -> Tuple[List[PendingCommand], List[PendingCommand]]:
        """Returns (commands_to_retry, permanently_timed_out_commands)."""
        t = now if now is not None else time.monotonic()
        to_retry: List[PendingCommand] = []
        expired: List[PendingCommand] = []

        for cmd_id, cmd in list(self._pending.items()):
            if (t - cmd.sent_at) < cmd.timeout_s:
                continue
            if cmd.retries < cmd.max_retries:
                cmd.retries += 1
                cmd.sent_at = t
                to_retry.append(cmd)
            else:
                cmd.status = "TIMEOUT"
                cmd.ack_message = f"No ACK after {cmd.max_retries + 1} attempts"
                self._pending.pop(cmd_id, None)
                self._history.append(cmd)
                self.total_timed_out += 1
                expired.append(cmd)
        return to_retry, expired

    @property
    def pending_count(self) -> int:
        return len(self._pending)


class GroundSerialToWebSocketBridge:
    """
    Ground-side 433 MHz SiK serial-to-WebSocket bridge.
    - Reads compact CRC-protected frames from a SerialTransport
    - Monitors sequence gaps (packet loss), RTT latency, corruption, and link loss
    - Enforces safety prioritization and bounded queues without buffer bloat
    - Supports automatic reconnection on serial/RF link drop
    - Rejects unsupported continuous video payloads over RF
    """

    def __init__(
        self,
        transport: BaseSerialTransport,
        message_queue: Optional[PriorityMessageQueue] = None,
        config: Optional[SerialTransportConfig] = None,
        survivor_callback: Optional[Any] = None,
        operating_profile: Optional[str] = None,
        telemetry_callback: Optional[Any] = None,
    ) -> None:
        self.transport = transport
        self.config = config or transport.config
        self.queue = message_queue
        self.survivor_callback = survivor_callback
        self.telemetry_callback = telemetry_callback

        # Bounded TX priority queues (Safety > Command/ACK > Telemetry/Survivor > Map)
        self._tx_safety: Deque[Tuple[str, Dict[str, Any]]] = deque(maxlen=32)
        self._tx_command: Deque[Tuple[str, Dict[str, Any]]] = deque(maxlen=64)
        self._tx_normal: Deque[Tuple[str, Dict[str, Any]]] = deque(maxlen=32)
        self._tx_map: Deque[Tuple[str, Dict[str, Any]]] = deque(maxlen=8)

        self.ack_tracker = CommandAckTracker(
            default_timeout_s=self.config.cmd_ack_timeout_s,
            max_retries=self.config.max_cmd_retries,
        )

        self._rx_buffer = bytearray()
        self._tx_seq = 0
        self._last_rx_seq: Optional[int] = None
        self._seen_rx_seqs: Deque[int] = deque(maxlen=128)

        # Link telemetry & health metrics
        self.operating_profile: str = str(operating_profile or ("SIMULATION" if self.is_virtual else "HARDWARE")).upper()
        self.link_state: str = "CONNECTED" if transport.is_open else "DISCONNECTED"
        self.rssi_dbm: float = -62.0 if (transport.is_open and self.is_virtual) else -120.0
        self.latency_ms: float = 0.0
        self.packets_received: int = 0
        self.packets_sent: int = 0
        self.packets_lost: int = 0
        self.corrupt_packets: int = 0
        self.duplicate_packets: int = 0
        self.out_of_order_packets: int = 0
        self.dropped_tx_packets: int = 0
        self.critical_tx_failures: int = 0
        self.dropped_tx_by_category: Dict[str, int] = {
            "safety": 0,
            "command_ack": 0,
            "survivor": 0,
            "telemetry": 0,
            "map": 0,
            "other": 0,
        }
        self.rejected_video_packets: int = 0
        self.reconnect_attempts: int = 0
        self.rx_bytes_total: int = 0
        self.tx_bytes_total: int = 0
        self._throughput_window: Deque[Tuple[float, int]] = deque(maxlen=256)
        self.last_valid_packet_time: float = time.time() if transport.is_open else 0.0
        self._last_reconnect_try: float = 0.0
        self._link_lost_alerted: bool = False
        self._last_error: Optional[str] = transport.last_error

        # Bandwidth-aware map/survivor throttles
        self._last_map_rx_time: float = 0.0
        self._min_map_forward_s: float = 0.25
        self._survivor_digest: Dict[str, Tuple[float, str]] = {}

        # Optional telemetry capture hooks for GCSServer / offline verification
        self.received_frames: Deque[CompactFrame] = deque(maxlen=200)
        self.safety_alerts: Deque[Dict[str, Any]] = deque(maxlen=50)
        self.ack_events: Deque[Dict[str, Any]] = deque(maxlen=50)

    @property
    def configured_port(self) -> str:
        return getattr(self.transport, "configured_port", str(self.config.port or ""))

    @property
    def tx_queue_depth(self) -> int:
        return len(self._tx_safety) + len(self._tx_command) + len(self._tx_normal) + len(self._tx_map)

    @property
    def is_stale(self) -> bool:
        if self.last_valid_packet_time <= 0.0:
            return not self.is_virtual
        return (time.time() - self.last_valid_packet_time) > float(self.config.link_timeout_s)

    def simulated_throughput_bps(self, now: Optional[float] = None) -> float:
        ts = now if now is not None else time.monotonic()
        cutoff = ts - 5.0
        while self._throughput_window and self._throughput_window[0][0] < cutoff:
            self._throughput_window.popleft()
        if not self._throughput_window:
            return 0.0
        total_bytes = sum(b for _, b in self._throughput_window)
        span = max(1.0, ts - self._throughput_window[0][0])
        return round((total_bytes * 8.0) / span, 1)

    @property
    def is_virtual(self) -> bool:
        return bool(self.transport.is_virtual)

    @property
    def transport_mode(self) -> str:
        return "VIRTUAL_SERIAL" if self.is_virtual else "PHYSICAL_SERIAL"

    @property
    def packet_loss_pct(self) -> float:
        total_expected = self.packets_received + self.packets_lost + self.corrupt_packets
        if total_expected <= 0:
            return 100.0 if self.link_state in ("DISCONNECTED", "LINK_LOST") else 0.0
        return round((self.packets_lost + self.corrupt_packets) * 100.0 / total_expected, 2)

    def _bounded_tx_append(
        self,
        queue_obj: Deque[Tuple[str, Dict[str, Any]]],
        item: Tuple[str, Dict[str, Any]],
        *,
        category: str = "other",
        critical: bool = False,
    ) -> bool:
        if queue_obj.maxlen is not None and len(queue_obj) >= queue_obj.maxlen:
            if critical:
                self.critical_tx_failures += 1
                self.dropped_tx_packets += 1
                self.dropped_tx_by_category[category] = self.dropped_tx_by_category.get(category, 0) + 1
                self._last_error = f"CRITICAL RF TX overflow on category '{category}' ({item[0]})"
                print(f"[SiKRFBridge] {self._last_error}")
                queue_obj.popleft()
            else:
                queue_obj.popleft()
                self.dropped_tx_packets += 1
                self.dropped_tx_by_category[category] = self.dropped_tx_by_category.get(category, 0) + 1
        queue_obj.append(item)
        return True

    def enqueue_tx(self, msg_type: str, payload: Dict[str, Any]) -> bool:
        """Queues a message onto bounded RF priority TX queue; rejects video over RF."""
        t = str(msg_type).upper().strip()
        if t in ("V", "CAMERA_FRAME", "VIDEO") or payload.get("type") == MessageType.CAMERA_FRAME.value:
            self.rejected_video_packets += 1
            return False

        if t == "A":
            return self._bounded_tx_append(self._tx_safety, (t, payload), category="safety", critical=True)
        elif t in ("C", "K"):
            return self._bounded_tx_append(self._tx_command, (t, payload), category="command_ack", critical=True)
        elif t == "M":
            return self._bounded_tx_append(self._tx_map, (t, payload), category="map", critical=False)
        elif t == "S":
            return self._bounded_tx_append(self._tx_normal, (t, payload), category="survivor", critical=True)
        elif t == "T":
            return self._bounded_tx_append(self._tx_normal, (t, payload), category="telemetry", critical=False)
        else:
            return self._bounded_tx_append(self._tx_normal, (t, payload), category="other", critical=False)

    def send_command(self, action: str, params: Optional[Dict[str, Any]] = None) -> PendingCommand:
        """Queues a command over SiK RF and tracks its ACK & timeout."""
        cmd = self.ack_tracker.create_command(action=action, params=params)
        self.enqueue_tx("C", {"id": cmd.cmd_id, "act": cmd.action, "p": cmd.params})
        return cmd

    def flush_tx(self, max_frames: int = 8) -> int:
        """Drains priority TX queues onto serial transport (safety first)."""
        if not self.transport.is_open:
            return 0
        sent = 0
        for _ in range(max_frames):
            item = None
            if self._tx_safety:
                item = self._tx_safety.popleft()
            elif self._tx_command:
                item = self._tx_command.popleft()
            elif self._tx_normal:
                item = self._tx_normal.popleft()
            elif self._tx_map:
                item = self._tx_map.popleft()

            if item is None:
                break

            msg_type, payload = item
            self._tx_seq += 1
            wire = CompactRFCodec.encode_frame(self._tx_seq, msg_type, payload)
            written = self.transport.write(wire)
            if written > 0:
                self.packets_sent += 1
                self.tx_bytes_total += written
                self._throughput_window.append((time.monotonic(), written))
                sent += 1
            else:
                self._on_link_drop(self.transport.last_error or "Serial write returned 0 bytes")
                break
        return sent

    async def poll_once(self) -> List[CompactFrame]:
        """Performs one non-blocking RX read, CRC decode, timeout check, and WS dispatch."""
        now = time.time()
        decoded_list: List[CompactFrame] = []

        # 1. Read available serial bytes safely when transport is open
        if self.transport.is_open:
            chunk = self.transport.read(4096)
            if chunk:
                self.rx_bytes_total += len(chunk)
                self._throughput_window.append((time.monotonic(), len(chunk)))
                self._rx_buffer.extend(chunk)
                # Bound buffer size against unframed noise bursts
                if len(self._rx_buffer) > 8192:
                    del self._rx_buffer[: len(self._rx_buffer) - 4096]
                if CompactRFCodec.is_mavlink_prefix(bytes(self._rx_buffer)) and b"$N1|" in self._rx_buffer:
                    # Skip leading binary MAVLink bytes up to the next valid $N1 delimiter
                    idx_n1 = self._rx_buffer.index(b"$N1|")
                    if idx_n1 > 0:
                        del self._rx_buffer[:idx_n1]
                        self.corrupt_packets += 1
                        self._last_error = "Non-$N1 MAVLink binary stream bytes skipped on shared serial stream"

                while b"\n" in self._rx_buffer:
                    nl = self._rx_buffer.index(b"\n")
                    line = bytes(self._rx_buffer[: nl + 1])
                    del self._rx_buffer[: nl + 1]
                    if CompactRFCodec.is_mavlink_prefix(line):
                        self.corrupt_packets += 1
                        self._last_error = "MAVLink binary frame encountered on $N1 serial interface (verify port ownership)"
                        await self._emit_event("WARNING", "RADIO", self._last_error)
                        continue
                    try:
                        frame = CompactRFCodec.decode_frame(line)
                    except RFCodecError as exc:
                        self.corrupt_packets += 1
                        self._last_error = str(exc)
                        await self._emit_event("WARNING", "RADIO", f"Dropped corrupt RF frame: {exc}")
                        continue

                    if not self._record_valid_frame(frame, now):
                        continue
                    decoded_list.append(frame)
                    await self._dispatch_decoded_frame(frame)

        # 2. Connection-loss detection (before reconnect transition so safety alert fires reliably)
        timed_out = self.last_valid_packet_time > 0 and (now - self.last_valid_packet_time) > self.config.link_timeout_s
        if (not self.transport.is_open or timed_out) and self.link_state == "CONNECTED":
            await self._handle_connection_loss(now)

        # 3. Attempt auto-reconnect if disconnected/lost
        if not self.transport.is_open or self.link_state in ("DISCONNECTED", "LINK_LOST", "RECONNECTING"):
            if (now - self._last_reconnect_try) >= self.config.reconnect_interval_s:
                self._last_reconnect_try = now
                self.reconnect_attempts += 1
                self.link_state = "RECONNECTING"
                if self.transport.open():
                    self.link_state = "CONNECTED"
                    self.last_valid_packet_time = now
                    self._last_error = None
                    if self._link_lost_alerted:
                        self._link_lost_alerted = False
                        await self._emit_event(
                            "SUCCESS",
                            "RADIO",
                            f"433 MHz SiK {self.transport_mode} link RECONNECTED after {self.reconnect_attempts} attempt(s).",
                        )
                elif self.transport.last_error:
                    self._last_error = self.transport.last_error

        # Command timeout & retry handling
        to_retry, expired = self.ack_tracker.check_timeouts()
        for cmd in to_retry:
            self.enqueue_tx("C", {"id": cmd.cmd_id, "act": cmd.action, "p": cmd.params})
            await self._emit_event(
                "WARNING",
                "COMM",
                f"Command {cmd.cmd_id} ({cmd.action}) ACK timeout — retrying ({cmd.retries}/{cmd.max_retries}).",
            )
        for cmd in expired:
            ack_evt = {
                "type": MessageType.COMMAND_ACK.value,
                "cmd_id": cmd.cmd_id,
                "action": cmd.action,
                "status": "TIMEOUT",
                "accepted": False,
                "message": cmd.ack_message,
                "timestamp": now,
            }
            self.ack_events.append(ack_evt)
            if self.queue:
                await self.queue.put_high(ack_evt)
            await self._emit_safety_alert("TIMEOUT", f"Command {cmd.cmd_id} ({cmd.action}) failed ACK: {cmd.ack_message}")

        # Flush outbound commands/ACKs
        self.flush_tx()
        return decoded_list

    def _record_valid_frame(self, frame: CompactFrame, now: float) -> bool:
        # Handle airside restart (seq drops well below last_rx_seq) vs duplicate/out-of-order
        if self._last_rx_seq is not None and frame.seq < max(0, self._last_rx_seq - 64):
            self._seen_rx_seqs.clear()
            self._last_rx_seq = None
        if frame.seq in self._seen_rx_seqs:
            self.duplicate_packets += 1
            return False
        self._seen_rx_seqs.append(frame.seq)

        if self._last_rx_seq is not None:
            if frame.seq > self._last_rx_seq + 1:
                self.packets_lost += frame.seq - (self._last_rx_seq + 1)
            elif frame.seq < self._last_rx_seq:
                self.out_of_order_packets += 1
                if self.packets_lost > 0:
                    self.packets_lost -= 1
        if self._last_rx_seq is None or frame.seq > self._last_rx_seq:
            self._last_rx_seq = frame.seq

        self.packets_received += 1
        self.last_valid_packet_time = now
        self.link_state = "CONNECTED"
        self._link_lost_alerted = False
        self._last_error = None
        self.received_frames.append(frame)
        return True

    def _on_link_drop(self, reason: str) -> None:
        self._last_error = reason
        if self.link_state == "CONNECTED":
            self.link_state = "LINK_LOST"
        aborted = self.ack_tracker.fail_pending_on_disconnect(reason)
        now = time.time()
        for cmd in aborted:
            self.ack_events.append({
                "type": MessageType.COMMAND_ACK.value,
                "cmd_id": cmd.cmd_id,
                "action": cmd.action,
                "status": "DISCONNECTED",
                "accepted": False,
                "rtt_ms": None,
                "message": cmd.ack_message,
                "timestamp": now,
            })
        self.transport.close()

    async def _handle_connection_loss(self, now: float) -> None:
        self.link_state = "LINK_LOST"
        self.rssi_dbm = -120.0
        reason = f"433 MHz SiK RF connection lost ({self.transport_mode}): no telemetry for >{self.config.link_timeout_s:.1f}s."
        self._last_error = self.transport.last_error or reason
        aborted = self.ack_tracker.fail_pending_on_disconnect("RF link lost during pending command")
        for cmd in aborted:
            ack_evt = {
                "type": MessageType.COMMAND_ACK.value,
                "cmd_id": cmd.cmd_id,
                "action": cmd.action,
                "status": "DISCONNECTED",
                "accepted": False,
                "rtt_ms": None,
                "message": cmd.ack_message,
                "timestamp": now,
            }
            self.ack_events.append(ack_evt)
            if self.queue:
                await self.queue.put_high(ack_evt)
        if not self._link_lost_alerted:
            self._link_lost_alerted = True
            await self._emit_safety_alert("LINK_LOSS", reason)

    async def _dispatch_decoded_frame(self, frame: CompactFrame) -> None:
        p = frame.payload
        now = time.time()

        if frame.msg_type == "A":
            await self._emit_safety_alert(str(p.get("code", "RF_ALERT")), str(p["msg"]))
        elif frame.msg_type == "T":
            telem = CompactRFCodec.unpack_telemetry(p)
            pkt_age_ms = max(0.0, (now - telem.timestamp) * 1000.0)
            if pkt_age_ms < 10000.0:
                self.latency_ms = round(pkt_age_ms, 1)
            telem_dict = telem.to_dict()
            if callable(self.telemetry_callback):
                self.telemetry_callback(telem_dict)
            if self.queue:
                await self.queue.put_normal(telem_dict)
        elif frame.msg_type == "S":
            sid = str(p["id"])
            conf = float(p["c"])
            status = str(p.get("st", "DETECTED"))
            # Bandwidth-aware duplicate suppression: drop identical survivor status bursts within 2s
            prev = self._survivor_digest.get(sid)
            if prev and (now - prev[0]) < 2.0 and prev[1] == status:
                return
            self._survivor_digest[sid] = (now, status)
            raw_obs = {
                "id": sid,
                "local_x": float(p["x"]),
                "local_y": float(p["y"]),
                "grid_x": p.get("gx"),
                "grid_y": p.get("gy"),
                "grid_cell": p.get("gc") or p.get("g"),
                "confidence": conf,
                "source": str(p.get("src", "FUSED")),
                "status": status,
                "is_simulation": bool(self.is_virtual),
                "coord_frame": str(p.get("cf", "map")),
                "obs_timestamp": float(p.get("t", now)),
            }
            if callable(self.survivor_callback):
                self.survivor_callback(raw_obs)
                return
            surv = SurvivorPayload(
                id=sid,
                local_x=raw_obs["local_x"],
                local_y=raw_obs["local_y"],
                grid_x=int(raw_obs["grid_x"] or 1),
                grid_y=int(raw_obs["grid_y"] or 1),
                grid_cell=str(raw_obs["grid_cell"] or "A1"),
                confidence=conf,
                source=raw_obs["source"],
                status=status,
                is_simulation=bool(self.is_virtual),
                operating_profile="SIMULATION" if self.is_virtual else "HARDWARE",
                source_channel="SIK_RF",
            )
            if self.queue:
                await self.queue.put_high(surv.to_dict())
        elif frame.msg_type == "M":
            # Bandwidth-aware map update throttling
            if (now - self._last_map_rx_time) < self._min_map_forward_s:
                return
            self._last_map_rx_time = now
            map_payload = MapUpdatePayload(
                timestamp=float(p.get("t", now)),
                width=int(p.get("w", 400)),
                height=int(p.get("h", 400)),
                resolution=float(p.get("r", 0.05)),
                occupied_cells=[tuple(c) for c in p.get("o", [])],
                free_cells=[tuple(c) for c in p.get("f", [])],
                is_simulation=bool(p.get("sim", self.is_virtual)),
                slam_mode=str(p.get("sm", "SIMULATION" if self.is_virtual else "REALTIME")),
            )
            if self.queue:
                await self.queue.put_normal(map_payload.to_dict())
        elif frame.msg_type == "K":
            cmd_id = str(p["cid"])
            ok = bool(p["ok"])
            msg = str(p.get("msg", "ACK"))
            cmd = self.ack_tracker.on_ack(cmd_id, ok=ok, message=msg)
            if cmd and cmd.ack_rtt_ms is not None:
                self.latency_ms = cmd.ack_rtt_ms
            ack_evt = {
                "type": MessageType.COMMAND_ACK.value,
                "cmd_id": cmd_id,
                "action": cmd.action if cmd else str(p.get("act", "UNKNOWN")),
                "status": "ACKED" if ok else "NACKED",
                "accepted": ok,
                "rtt_ms": cmd.ack_rtt_ms if cmd else None,
                "message": msg,
                "timestamp": now,
            }
            self.ack_events.append(ack_evt)
            if self.queue:
                await self.queue.put_high(ack_evt)
        elif frame.msg_type == "H":
            if "rssi" in p:
                self.rssi_dbm = float(p["rssi"])
            ts_sent = float(p.get("ts", now))
            rtt = max(0.0, (now - ts_sent) * 1000.0)
            if rtt < 10000.0:
                self.latency_ms = round(rtt, 1)

    async def _emit_safety_alert(self, code: str, message: str) -> None:
        alert = {
            "type": MessageType.SAFETY_ALERT.value,
            "code": code,
            "level": "CRITICAL",
            "category": "SAFETY",
            "message": message,
            "transport_mode": self.transport_mode,
            "is_virtual": self.is_virtual,
            "timestamp": time.time(),
        }
        self.safety_alerts.append(alert)
        if self.queue:
            await self.queue.put_safety_alert(alert)

    async def _emit_event(self, level: str, category: str, message: str) -> None:
        if self.queue:
            evt = EventPayload(level=level, category=category, message=message)
            await self.queue.put_high(evt.to_dict())

    def get_radio_status(self) -> RadioStatusPayload:
        connected = self.link_state == "CONNECTED" and self.transport.is_open
        if not connected:
            quality = "NO SIGNAL"
        elif self.rssi_dbm > -70:
            quality = "GOOD"
        elif self.rssi_dbm > -85:
            quality = "FAIR"
        else:
            quality = "POOR"

        radio_label = (
            f"SIMULATED_SIK_{self.config.frequency_mhz}MHZ_{self.config.tx_power_mw}MW"
            if self.is_virtual
            else f"SIK_{self.config.frequency_mhz}MHZ_{self.config.tx_power_mw}MW"
        )
        return RadioStatusPayload(
            connected=connected,
            signal_quality=quality,
            rssi_dbm=round(self.rssi_dbm, 1) if (connected or self.is_virtual) else -120.0,
            packet_loss_pct=round(self.packet_loss_pct, 2),
            latency_ms=round(self.latency_ms, 1),
            packets_received=self.packets_received,
            last_packet_timestamp=self.last_valid_packet_time,
            radio_type=radio_label,
            is_virtual=self.is_virtual,
            transport_mode=self.transport_mode,
            corrupt_packets=self.corrupt_packets,
            packets_lost=self.packets_lost,
            reconnect_attempts=self.reconnect_attempts,
            link_state=self.link_state,
            video_over_rf_supported=False,
            rejected_video_packets=self.rejected_video_packets,
            configured_port=self.configured_port,
            operating_profile=self.operating_profile,
            duplicate_packets=self.duplicate_packets,
            out_of_order_packets=self.out_of_order_packets,
            dropped_packets=self.dropped_tx_packets,
            rf_dropped_tx_packets=self.dropped_tx_packets,
            critical_delivery_failures=self.critical_tx_failures,
            queue_dropped_by_category=dict(self.dropped_tx_by_category),
            pending_acks=self.ack_tracker.pending_count,
            queue_depth=self.tx_queue_depth,
            simulated_throughput_bps=self.simulated_throughput_bps(),
            last_error=self._last_error or self.transport.last_error,
            data_stale=self.is_stale,
        )


class SimulatedAirsideRFNode:
    """
    Air-side companion/FCU endpoint running over VirtualSerialTransport.
    Encodes compact telemetry, map deltas, survivors, and command ACKs
    so the ground bridge receives genuine framed bytes without radio hardware.
    """

    def __init__(self, transport: VirtualSerialTransport) -> None:
        self.transport = transport
        self._seq = 0
        self._rx_buf = bytearray()
        self.received_commands: List[Dict[str, Any]] = []
        self.drop_next_ack: bool = False

    def send_frame(self, msg_type: str, payload: Dict[str, Any]) -> bool:
        if not self.transport.is_open:
            return False
        self._seq += 1
        wire = CompactRFCodec.encode_frame(self._seq, msg_type, payload)
        return self.transport.write(wire) > 0

    def send_telemetry(self, telem: TelemetryPayload) -> bool:
        return self.send_frame("T", CompactRFCodec.pack_telemetry(telem))

    def send_safety_alert(self, code: str, message: str) -> bool:
        return self.send_frame("A", {"code": code, "msg": message, "ts": round(time.time(), 2)})

    def send_heartbeat(self, rssi_dbm: float = -62.0) -> bool:
        return self.send_frame("H", {"ts": time.time(), "rssi": round(rssi_dbm, 1)})

    def process_incoming_commands(self) -> List[Dict[str, Any]]:
        if not self.transport.is_open:
            return []
        chunk = self.transport.read(4096)
        if not chunk:
            return []
        self._rx_buf.extend(chunk)
        acked: List[Dict[str, Any]] = []
        while b"\n" in self._rx_buf:
            nl = self._rx_buf.index(b"\n")
            line = bytes(self._rx_buf[: nl + 1])
            del self._rx_buf[: nl + 1]
            try:
                frame = CompactRFCodec.decode_frame(line)
            except RFCodecError:
                continue
            if frame.msg_type == "C":
                self.received_commands.append(frame.payload)
                acked.append(frame.payload)
                if self.drop_next_ack:
                    self.drop_next_ack = False
                    continue
                self.send_frame(
                    "K",
                    {
                        "cid": frame.payload["id"],
                        "act": frame.payload["act"],
                        "ok": True,
                        "msg": f"{frame.payload['act']} accepted",
                        "ts": round(time.time(), 2),
                    },
                )
        return acked


class ReadOnlyAirsideTelemetryAdapter:
    """
    Read-only Raspberry Pi 5 air-side SiK RF telemetry serializer & topology descriptor.

    Protocol & serial ownership contract:
    - Air-side companion Pi 5 connects to Holybro Pixhawk 6C via dedicated USB/UART (/dev/ttyACM0 @ 921600).
    - Air-side 433 MHz 100 mW SiK dongle (/dev/ttyUSB0 @ 57600) should be owned either by this
      companion-Pi $N1 telemetry broker OR by Pixhawk TELEM1 running standard MAVLink-only framing
      (the two protocols must NOT blindly share the same raw serial port simultaneously).
    - Read-only telemetry interface: never translates incoming bytes into physical flight/motor commands.
    """

    ALLOWED_PROTOCOL_MODES = ("COMPACT_N1", "MAVLINK_PASSIVE_READONLY")

    def __init__(
        self,
        transport: Optional[BaseSerialTransport] = None,
        *,
        protocol_mode: str = "COMPACT_N1",
    ) -> None:
        mode = str(protocol_mode or "COMPACT_N1").upper().strip()
        if mode not in self.ALLOWED_PROTOCOL_MODES:
            raise ValueError(f"Unsupported airside RF protocol mode: {protocol_mode}")
        self.protocol_mode = mode
        self.transport = transport
        self._seq = 0

    def next_frame(self, msg_type: str, payload: Dict[str, Any]) -> bytes:
        if self.protocol_mode != "COMPACT_N1":
            raise RFCodecError("Cannot emit $N1 frame when serial port is owned by MAVLINK_PASSIVE_READONLY.")
        self._seq += 1
        wire = CompactRFCodec.encode_frame(self._seq, msg_type, payload)
        if self.transport is not None and self.transport.is_open:
            self.transport.write(wire)
        return wire

    def encode_telemetry_snapshot(self, telem: TelemetryPayload) -> bytes:
        return self.next_frame("T", CompactRFCodec.pack_telemetry(telem))

    def encode_survivor_observation(self, obs: Dict[str, Any]) -> bytes:
        payload = {
            "id": str(obs["id"]),
            "x": round(float(obs["local_x"]), 2),
            "y": round(float(obs["local_y"]), 2),
            "c": round(float(obs["confidence"]), 2),
            "src": str(obs.get("source", "FUSED_AI"))[:16],
            "st": str(obs.get("status", "DETECTED"))[:16],
            "cf": str(obs.get("coord_frame", "map"))[:12],
            "t": round(float(obs.get("obs_timestamp", time.time())), 2),
        }
        if obs.get("grid_cell"):
            payload["gc"] = str(obs["grid_cell"])[:6]
        return self.next_frame("S", payload)

    def encode_heartbeat(self, rssi_dbm: Optional[float] = None) -> bytes:
        body: Dict[str, Any] = {"ts": round(time.time(), 2)}
        if rssi_dbm is not None and math.isfinite(float(rssi_dbm)):
            body["rssi"] = round(float(rssi_dbm), 1)
        return self.next_frame("H", body)

    @staticmethod
    def topology_summary() -> Dict[str, Any]:
        return {
            "airside_compute": "Raspberry Pi 5 (8GB)",
            "flight_controller": "Holybro Pixhawk 6C (/dev/ttyACM0 @ 921600)",
            "rf_link": "433 MHz 100 mW SiK Telemetry Radio (57600 baud, no continuous video)",
            "shared_port_allowed": False,
            "recommended_owner": "Companion Pi 5 airside service owns SiK /dev/ttyUSB0 using $N1 or dedicated MAVLink channel",
            "physical_commands_enabled": False,
        }
