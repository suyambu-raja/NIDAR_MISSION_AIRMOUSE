"""
Bounded Priority Message Queue and Buffer Overflow Prevention for NIDAR AirMouse GCS.
Guarantees zero buffer bloat, zero memory leaks, and deterministic priority message delivery.
"""
import asyncio
from collections import deque
from enum import IntEnum
import time
from typing import Dict, Any, Deque, List, Optional, Set, Tuple
import aiohttp
import aiohttp.web
from backend.schemas import MessageType


class MessagePriority(IntEnum):
    SAFETY = -1  # Critical safety alerts, connection loss, emergency aborts
    HIGH = 0     # Survivor detections, Emergency Abort, State changes, Safety alerts
    NORMAL = 1   # Telemetry updates, 2D SLAM Map updates, Radio link status
    LOW = 2      # Camera video frames, Debug logs


class PriorityMessageQueue:
    """
    Asynchronous bounded priority queue manager.
    Implements strict safety prioritization plus drop-oldest policies on
    normal/video channels to eliminate WebSocket BufferErrors.
    """

    def __init__(
        self,
        safety_limit: int = 50,
        high_limit: int = 100,
        normal_limit: int = 50,
        video_limit: int = 2,
    ):
        self.safety_queue: asyncio.Queue = asyncio.Queue(maxsize=safety_limit)
        self.high_queue: asyncio.Queue = asyncio.Queue(maxsize=high_limit)
        self.normal_queue: asyncio.Queue = asyncio.Queue(maxsize=normal_limit)
        self.video_rgb_queue: asyncio.Queue = asyncio.Queue(maxsize=video_limit)
        self.video_thermal_queue: asyncio.Queue = asyncio.Queue(maxsize=video_limit)

        # Clients registry
        self._clients: Set[aiohttp.web.WebSocketResponse] = set()
        self._running = False
        self._dispatch_task: Optional[asyncio.Task] = None

        # Rate control timestamps
        self._last_telem_broadcast = 0.0
        self._last_map_broadcast = 0.0
        self._telem_min_interval = 0.08   # Max 12.5 Hz
        self._map_min_interval = 0.15     # Max 6.6 Hz

        # Metrics
        self.dropped_frames_count = 0
        self.dropped_normal_count = 0
        self.dropped_high_count = 0
        self.dropped_safety_count = 0
        self.critical_delivery_failures = 0
        self.throttled_count = 0
        self.safety_alerts_count = 0
        self.messages_sent_count = 0
        self._last_enqueue_ts: Optional[float] = None
        self.dropped_by_category: Dict[str, int] = {
            "safety": 0,
            "survivor": 0,
            "ack": 0,
            "high_other": 0,
            "telemetry": 0,
            "map": 0,
            "normal_other": 0,
            "video_rgb": 0,
            "video_thermal": 0,
        }
        self.throttled_by_category: Dict[str, int] = {
            "telemetry": 0,
            "map": 0,
        }
        self._dispatch_latencies_ms: Deque[float] = deque(maxlen=256)
        self._critical_high_types = frozenset({
            MessageType.SURVIVOR_DETECTED.value,
            MessageType.SURVIVOR_UPDATE.value,
            MessageType.COMMAND_ACK.value,
            MessageType.MISSION_STATUS.value,
            MessageType.SAFETY_ALERT.value,
        })
        self._critical_overflow_buffer: Deque[Dict[str, Any]] = deque(maxlen=128)
        self._enqueue_mono_queue: Deque[float] = deque(maxlen=512)

    def get_metrics(self, now: Optional[float] = None) -> Dict[str, Any]:
        ts = now if now is not None else time.time()
        age = round(max(0.0, ts - self._last_enqueue_ts), 3) if self._last_enqueue_ts else None
        q_sizes = {
            "safety": self.safety_queue.qsize(),
            "high": self.high_queue.qsize() + len(self._critical_overflow_buffer),
            "normal": self.normal_queue.qsize(),
            "video_rgb": self.video_rgb_queue.qsize(),
            "video_thermal": self.video_thermal_queue.qsize(),
        }
        avg_delay_ms = (
            round(sum(self._dispatch_latencies_ms) / len(self._dispatch_latencies_ms), 2)
            if self._dispatch_latencies_ms
            else 0.0
        )
        max_delay_ms = round(max(self._dispatch_latencies_ms), 2) if self._dispatch_latencies_ms else 0.0
        dropped_non_video = self.dropped_safety_count + self.dropped_high_count + self.dropped_normal_count
        return {
            **q_sizes,
            "total_queued": sum(q_sizes.values()),
            "dropped_safety_count": self.dropped_safety_count,
            "dropped_high_count": self.dropped_high_count,
            "dropped_normal_count": self.dropped_normal_count,
            "dropped_frames_count": self.dropped_frames_count,
            "dropped_non_video": dropped_non_video,
            "total_dropped": dropped_non_video + self.dropped_frames_count,
            "critical_delivery_failures": self.critical_delivery_failures,
            "dropped_by_category": dict(self.dropped_by_category),
            "throttled_by_category": dict(self.throttled_by_category),
            "throttled_count": self.throttled_count,
            "safety_alerts_count": self.safety_alerts_count,
            "messages_sent_count": self.messages_sent_count,
            "last_message_age_s": age,
            "avg_processing_delay_ms": avg_delay_ms,
            "max_processing_delay_ms": max_delay_ms,
        }

    def register_client(self, ws: aiohttp.web.WebSocketResponse):
        self._clients.add(ws)

    def unregister_client(self, ws: aiohttp.web.WebSocketResponse):
        self._clients.discard(ws)

    @property
    def client_count(self) -> int:
        return len(self._clients)

    async def put_safety_alert(self, message: Dict[str, Any]):
        """Pushes a critical safety alert ahead of all other queues without silent loss."""
        self.safety_alerts_count += 1
        try:
            self._last_enqueue_ts = time.time()
            self._enqueue_mono_queue.append(time.monotonic())
            if self.safety_queue.full():
                _ = self.safety_queue.get_nowait()
                self.dropped_safety_count += 1
                self.critical_delivery_failures += 1
                self.dropped_by_category["safety"] += 1
                print("[PriorityQueue] CRITICAL_DELIVERY_FAILURE: safety_queue overflow forced eviction")
            self.safety_queue.put_nowait(message)
        except Exception as e:
            self.critical_delivery_failures += 1
            print(f"[PriorityQueue] Safety queue error: {e}")

    def _categorize_high(self, msg_type: Optional[str]) -> str:
        if msg_type in (MessageType.SURVIVOR_DETECTED.value, MessageType.SURVIVOR_UPDATE.value):
            return "survivor"
        if msg_type == MessageType.COMMAND_ACK.value:
            return "ack"
        return "high_other"

    async def put_high(self, message: Dict[str, Any]):
        """Pushes a high-priority message, protecting survivors & ACKs against eviction by log/event floods."""
        msg_type = str(message.get("type") or "")
        if (
            msg_type == MessageType.SAFETY_ALERT.value
            or str(message.get("level", "")).upper() == "CRITICAL"
            or str(message.get("category", "")).upper() == "SAFETY"
        ):
            await self.put_safety_alert(message)
            return
        is_critical = msg_type in self._critical_high_types
        try:
            self._last_enqueue_ts = time.time()
            self._enqueue_mono_queue.append(time.monotonic())
            if self.high_queue.full():
                if is_critical:
                    # Try evicting an oldest non-critical item first so critical survivor/ACK is preserved
                    drained: List[Dict[str, Any]] = []
                    evicted_non_critical = False
                    while not self.high_queue.empty():
                        item = self.high_queue.get_nowait()
                        if (not evicted_non_critical) and (str(item.get("type") or "") not in self._critical_high_types):
                            evicted_non_critical = True
                            self.dropped_high_count += 1
                            self.dropped_by_category[self._categorize_high(str(item.get("type") or ""))] += 1
                            continue
                        drained.append(item)
                    for item in drained:
                        self.high_queue.put_nowait(item)
                    if not self.high_queue.full():
                        self.high_queue.put_nowait(message)
                        return
                    # All slots hold critical items: route to bounded critical overflow buffer before ever dropping
                    if self._critical_overflow_buffer.maxlen is not None and len(self._critical_overflow_buffer) >= self._critical_overflow_buffer.maxlen:
                        evicted = self._critical_overflow_buffer.popleft()
                        self.dropped_high_count += 1
                        self.critical_delivery_failures += 1
                        self.dropped_by_category[self._categorize_high(str(evicted.get("type") or ""))] += 1
                        print(f"[PriorityQueue] CRITICAL_DELIVERY_FAILURE: critical overflow dropped {evicted.get('type')}")
                    self._critical_overflow_buffer.append(message)
                    return

                evicted_item = self.high_queue.get_nowait()
                ev_type = str(evicted_item.get("type") or "")
                if ev_type in self._critical_high_types:
                    # Preserve critical queued item rather than letting a non-critical log evict it
                    self.high_queue.put_nowait(evicted_item)
                    self.dropped_high_count += 1
                    self.dropped_by_category[self._categorize_high(msg_type)] += 1
                    return
                self.dropped_high_count += 1
                self.dropped_by_category[self._categorize_high(ev_type)] += 1
            self.high_queue.put_nowait(message)
        except Exception as e:
            if is_critical:
                self.critical_delivery_failures += 1
            print(f"[PriorityQueue] High queue error: {e}")

    async def put_normal(self, message: Dict[str, Any]):
        """Pushes a normal-priority message with rate throttling and drop-oldest on congestion."""
        msg_type = message.get("type")
        now = time.time()

        if msg_type == MessageType.TELEMETRY.value:
            if now - self._last_telem_broadcast < self._telem_min_interval:
                self.throttled_count += 1
                self.throttled_by_category["telemetry"] += 1
                return  # Throttle redundant high-frequency telemetry
            self._last_telem_broadcast = now
        elif msg_type == MessageType.MAP_UPDATE.value:
            if now - self._last_map_broadcast < self._map_min_interval:
                self.throttled_count += 1
                self.throttled_by_category["map"] += 1
                return  # Throttle dense map raycasting packets
            self._last_map_broadcast = now

        try:
            self._last_enqueue_ts = now
            self._enqueue_mono_queue.append(time.monotonic())
            if self.normal_queue.full():
                evicted = self.normal_queue.get_nowait()
                self.dropped_normal_count += 1
                ev_type = evicted.get("type") if isinstance(evicted, dict) else None
                cat = "telemetry" if ev_type == MessageType.TELEMETRY.value else ("map" if ev_type == MessageType.MAP_UPDATE.value else "normal_other")
                self.dropped_by_category[cat] += 1
            self.normal_queue.put_nowait(message)
        except Exception:
            pass

    async def put_video_frame(self, camera_id: str, frame_payload: Dict[str, Any]):
        """Pushes camera frame with strict drop-oldest policy (prevents WebSocket backpressure)."""
        is_thermal = camera_id == "thermal"
        target_queue = self.video_thermal_queue if is_thermal else self.video_rgb_queue
        try:
            if target_queue.full():
                _ = target_queue.get_nowait()
                self.dropped_frames_count += 1
                self.dropped_by_category["video_thermal" if is_thermal else "video_rgb"] += 1
            target_queue.put_nowait(frame_payload)
        except Exception:
            pass

    def start(self):
        if not self._running:
            self._running = True
            self._dispatch_task = asyncio.create_task(self._dispatch_loop())

    def stop(self):
        self._running = False
        if self._dispatch_task:
            self._dispatch_task.cancel()
            self._dispatch_task = None

    async def close_all_clients(self, code: int = 1001, message: str = "Server shutting down"):
        """Gracefully closes all active WebSocket clients and clears registry."""
        clients = list(self._clients)
        self._clients.clear()
        for ws in clients:
            try:
                if not ws.closed:
                    await asyncio.wait_for(ws.close(code=code, message=message.encode("utf-8")), timeout=0.5)
            except Exception:
                pass
        self._enqueue_mono_queue.clear()
        self._critical_overflow_buffer.clear()

    async def _dispatch_loop(self):
        """Dispatches queued messages to all connected WebSockets in priority order."""
        while self._running:
            try:
                if not self._clients:
                    await asyncio.sleep(0.05)
                    continue

                dispatched = False

                # 0. Drain all critical SAFETY alerts first
                while not self.safety_queue.empty():
                    msg = self.safety_queue.get_nowait()
                    await self._broadcast_json(msg)
                    dispatched = True

                # 1. Process all pending HIGH priority messages next (plus critical overflow buffer)
                while self._critical_overflow_buffer:
                    msg = self._critical_overflow_buffer.popleft()
                    await self._broadcast_json(msg)
                    dispatched = True

                while not self.high_queue.empty():
                    msg = self.high_queue.get_nowait()
                    await self._broadcast_json(msg)
                    dispatched = True

                # 2. Process pending NORMAL priority messages (telemetry / map)
                if not self.normal_queue.empty():
                    msg = self.normal_queue.get_nowait()
                    await self._broadcast_json(msg)
                    dispatched = True

                # 3. Process video frames
                if not self.video_rgb_queue.empty():
                    rgb_msg = self.video_rgb_queue.get_nowait()
                    await self._broadcast_json(rgb_msg)
                    dispatched = True

                if not self.video_thermal_queue.empty():
                    thermal_msg = self.video_thermal_queue.get_nowait()
                    await self._broadcast_json(thermal_msg)
                    dispatched = True

                if not dispatched:
                    await asyncio.sleep(0.01)
                else:
                    await asyncio.sleep(0.005)

            except asyncio.CancelledError:
                break
            except Exception as e:
                print(f"[PriorityQueue] Dispatch loop error: {e}")
                await asyncio.sleep(0.05)

    async def _send_to_client(
        self,
        ws: aiohttp.web.WebSocketResponse,
        message: Dict[str, Any],
        send_timeout: float = 1.0,
    ) -> bool:
        if getattr(ws, "closed", False):
            return False
        try:
            await asyncio.wait_for(ws.send_json(message), timeout=send_timeout)
            self.messages_sent_count += 1
            return True
        except Exception:
            return False

    async def _broadcast_json(self, message: Dict[str, Any]):
        """Broadcasts JSON payload to all active clients concurrently; isolates slow/dead clients."""
        if not self._clients:
            return

        if self._enqueue_mono_queue:
            enq_m = self._enqueue_mono_queue.popleft()
            self._dispatch_latencies_ms.append(max(0.0, (time.monotonic() - enq_m) * 1000.0))

        is_critical = isinstance(message, dict) and str(message.get("type") or "") in self._critical_high_types
        clients = list(self._clients)
        results = await asyncio.gather(
            *(self._send_to_client(ws, message) for ws in clients),
            return_exceptions=True,
        )
        delivered = 0
        for idx, res in enumerate(results):
            if res is True:
                delivered += 1
            else:
                self.unregister_client(clients[idx])
        if is_critical and delivered == 0 and clients:
            self.critical_delivery_failures += 1
