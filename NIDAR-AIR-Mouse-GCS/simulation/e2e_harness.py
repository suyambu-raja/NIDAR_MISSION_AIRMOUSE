"""
Deterministic End-to-End Integration Test Harness for NIDAR AirMouse GCS.

Runs strictly inside the local Windows .venv without requiring ROS 2, Ubuntu,
WSL, ArduPilot SITL, Gazebo, or physical hardware. Combines:
- Local aiohttp GCSServer with isolated temporary SQLite database
- Controllable simulation / competition clock
- DeterministicMockROSFixture (nidar.ros2.v1 envelopes)
- Constructed pymavlink MAVLink v2 loopback UDP packets
- Authenticated HTTP & WebSocket client helpers
- Bounded performance metrics capture (latency, throughput, CPU/RAM, SQLite size)
"""
from __future__ import annotations

import asyncio
from pathlib import Path
import socket
import statistics
import time
from typing import Any, Dict, List, Optional, Tuple

import aiohttp
import psutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from backend.server import GCSServer
from communication.sitl_telemetry_provider import SITLFrameTransform
from simulation.mock_ros_fixture import DeterministicMockROSFixture, build_ros_envelope


def reserve_free_udp_port() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    port = int(sock.getsockname()[1])
    sock.close()
    return port


class ControllableClock:
    """Deterministic controllable monotonic/epoch clock for timer and stale tests."""

    def __init__(self, initial_epoch: float = 1_700_000_000.0):
        self.epoch = float(initial_epoch)

    def now(self) -> float:
        return self.epoch

    def advance(self, seconds: float) -> float:
        self.epoch += float(seconds)
        return self.epoch


class DeterministicE2EHarness:
    """
    Reusable E2E test runner wrapping GCSServer, HTTP/WS sessions, mock ROS
    envelopes, constructed MAVLink loopback bursts, and performance telemetry.
    """

    def __init__(self, db_path: Path, *, auth_token: Optional[str] = None, clock: Optional[ControllableClock] = None):
        self.db_path = Path(db_path)
        self.auth_token = auth_token
        self.clock = clock or ControllableClock()
        self.server: Optional[GCSServer] = None
        self.http_latencies_ms: List[float] = []
        self.ws_latencies_ms: List[float] = []
        self.ingested_messages = 0
        self.rejected_messages = 0

    @property
    def base_url(self) -> str:
        assert self.server is not None
        return f"http://127.0.0.1:{self.server.port}"

    @property
    def ws_url(self) -> str:
        assert self.server is not None
        suffix = f"?token={self.auth_token}" if self.auth_token else ""
        return f"ws://127.0.0.1:{self.server.port}/ws{suffix}"

    def headers(self, origin: Optional[str] = None) -> Dict[str, str]:
        h: Dict[str, str] = {"Origin": origin or self.base_url}
        if self.auth_token:
            h["Authorization"] = f"Bearer {self.auth_token}"
        return h

    async def start(self) -> GCSServer:
        self.server = GCSServer(host="127.0.0.1", port=0, db_path=str(self.db_path))
        await self.server.start_server()
        return self.server

    async def stop(self) -> None:
        if self.server is not None:
            await self.server.stop_server()

    async def post_json(
        self,
        session: aiohttp.ClientSession,
        path: str,
        payload: Dict[str, Any],
        *,
        origin: Optional[str] = None,
    ) -> Tuple[int, Dict[str, Any]]:
        t0 = time.perf_counter()
        async with session.post(f"{self.base_url}{path}", json=payload, headers=self.headers(origin)) as resp:
            self.http_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            data = await resp.json()
            return resp.status, data

    async def get_json(self, session: aiohttp.ClientSession, path: str) -> Tuple[int, Dict[str, Any]]:
        t0 = time.perf_counter()
        async with session.get(f"{self.base_url}{path}", headers=self.headers()) as resp:
            self.http_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
            data = await resp.json()
            return resp.status, data

    async def ingest_ros_batch(
        self,
        session: aiohttp.ClientSession,
        messages: List[Dict[str, Any]],
    ) -> Tuple[int, Dict[str, Any]]:
        status, data = await self.post_json(session, "/api/ros/ingest", {"messages": messages})
        self.ingested_messages += int(data.get("accepted", 0))
        self.rejected_messages += int(data.get("rejected", 0))
        return status, data

    @staticmethod
    def build_six_survivor_scenario(
        fixture: DeterministicMockROSFixture,
        *,
        ref_targets: Optional[List[Dict[str, Any]]] = None,
    ) -> Dict[str, List[Dict[str, Any]]]:
        """Builds phased deterministic ROS envelopes for a full 17-step nominal 6-survivor mission."""
        targets = ref_targets or [
            {"id": 1, "x": 2.54, "y": 3.21, "grid_box": "C4", "conf": 0.94, "src": "FUSED"},
            {"id": 2, "x": 7.54, "y": 1.39, "grid_box": "H2", "conf": 0.93, "src": "RGB"},
            {"id": 3, "x": 11.50, "y": 2.49, "grid_box": "L3", "conf": 0.96, "src": "FUSED"},
            {"id": 4, "x": 2.54, "y": 9.50, "grid_box": "C10", "conf": 0.91, "src": "FUSED"},
            {"id": 5, "x": 7.60, "y": 8.30, "grid_box": "H9", "conf": 0.95, "src": "RGB"},
            {"id": 6, "x": 13.43, "y": 9.60, "grid_box": "N10", "conf": 0.97, "src": "FUSED"},
        ]

        phase_init = [
            fixture.make_comm_status(connected=True, armed=False, mode="GUIDED_NOGPS", offset_s=0.0),
            *fixture.make_sensor_and_ai_health(offset_s=0.02),
            fixture.make_camera_metadata(camera_id="rgb", offset_s=0.04),
            fixture.make_camera_frame(camera_id="rgb", offset_s=0.05),
            fixture.make_thermal_grid_32x24(offset_s=0.06),
            # Explicit takeoff confirmation triggers READY -> TAKEOFF & timer
            build_ros_envelope(
                "mission_status",
                {
                    "state": "TAKEOFF",
                    "active": True,
                    "takeoff_confirmed": True,
                    "time_elapsed_sec": 1,
                    "survivors_found": 0,
                    "coverage_pct": 0.0,
                    "flight_mode": "GUIDED_NOGPS",
                    "armed": True,
                },
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=fixture.mission_id,
                coord_frame="map",
                timestamp=fixture._ts(0.1),
            ),
            build_ros_envelope(
                "mission_status",
                {
                    "state": "ENTERING",
                    "active": True,
                    "time_elapsed_sec": 4,
                    "survivors_found": 0,
                    "coverage_pct": 2.0,
                    "flight_mode": "GUIDED_NOGPS",
                    "armed": True,
                },
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=fixture.mission_id,
                coord_frame="map",
                timestamp=fixture._ts(0.15),
            ),
            build_ros_envelope(
                "mission_status",
                {
                    "state": "EXPLORING",
                    "active": True,
                    "time_elapsed_sec": 6,
                    "survivors_found": 0,
                    "coverage_pct": 5.0,
                    "flight_mode": "GUIDED_NOGPS",
                    "armed": True,
                },
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=fixture.mission_id,
                coord_frame="map",
                timestamp=fixture._ts(0.2),
            ),
        ]

        phase_explore = [
            fixture.make_partial_occupancy_grid(offset_s=0.3, revision=1),
            fixture.make_pose(x=2.5, y=3.0, z=1.25, yaw_deg=35.0, velocity=0.7, offset_s=0.35),
            fixture.make_odometry(x=3.5, y=3.2, z=1.25, yaw_deg=45.0, vx=0.5, vy=0.4, offset_s=0.4),
            fixture.make_room_corridor_classification(offset_s=0.45),
        ]
        # Progressive 6-target discoveries + thermal candidate
        for idx, tgt in enumerate(targets):
            phase_explore.append(
                fixture.make_confirmed_survivor(
                    survivor_id=tgt["id"],
                    x=tgt["x"],
                    y=tgt["y"],
                    grid_box=tgt["grid_box"],
                    confidence=tgt["conf"],
                    detection_source=tgt["src"],
                    offset_s=0.5 + idx * 0.05,
                )
            )
        phase_explore.append(
            fixture.make_thermal_candidate_only(candidate_id=-9, x=4.1, y=4.1, confidence=0.62, offset_s=0.85)
        )

        phase_exit = [
            fixture.make_pose(x=0.5, y=0.2, z=1.1, yaw_deg=180.0, velocity=0.5, offset_s=0.9),
            build_ros_envelope(
                "mission_status",
                {
                    "state": "EXITING",
                    "active": True,
                    "time_elapsed_sec": 320,
                    "survivors_found": len(targets),
                    "coverage_pct": 64.0,
                    "flight_mode": "GUIDED_NOGPS",
                    "armed": True,
                },
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=fixture.mission_id,
                coord_frame="map",
                timestamp=fixture._ts(0.95),
            ),
            build_ros_envelope(
                "mission_status",
                {
                    "state": "MISSION_COMPLETE",
                    "active": False,
                    "autonomous_exit_confirmed": True,
                    "time_elapsed_sec": 340,
                    "survivors_found": len(targets),
                    "coverage_pct": 68.0,
                    "flight_mode": "LAND",
                    "armed": False,
                },
                seq=fixture._next_seq(),
                source_id=fixture.source_id,
                mission_id=fixture.mission_id,
                coord_frame="map",
                timestamp=fixture._ts(1.0),
            ),
        ]
        return {"init": phase_init, "explore": phase_explore, "exit": phase_exit}

    @staticmethod
    def send_mavlink_loopback_burst(udp_port: int, *, ticks: int = 4) -> int:
        """Sends constructed MAVLink v2 heartbeat/position/attitude/battery packets to localhost UDP."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        mav = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        sent = 0
        try:
            for idx in range(ticks):
                ms = (idx + 1) * 100
                pkts = (
                    mav.heartbeat_encode(mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 4, 3).pack(mav),
                    mav.local_position_ned_encode(ms, 2.0 + idx * 0.2, 1.5, -1.2, 0.3, 0.1, 0.0).pack(mav),
                    mav.attitude_encode(ms, 0.02, -0.01, 0.5, 0.0, 0.0, 0.0).pack(mav),
                    mav.battery_status_encode(0, 0, 0, 300, [22900] + [65535] * 9, 1000, 40, 0, 82).pack(mav),
                )
                for p in pkts:
                    sock.sendto(p, ("127.0.0.1", udp_port))
                    sent += 1
                time.sleep(0.03)
        finally:
            sock.close()
        return sent

    def collect_performance_metrics(self) -> Dict[str, Any]:
        proc = psutil.Process()
        mem = proc.memory_info()
        db_bytes = self.db_path.stat().st_size if self.db_path.exists() else 0
        wal_path = Path(f"{self.db_path}-wal")
        wal_bytes = wal_path.stat().st_size if wal_path.exists() else 0
        q_stats = self.server.queue.get_metrics() if (self.server and hasattr(self.server, "queue")) else {}
        http_p50 = round(statistics.median(self.http_latencies_ms), 2) if self.http_latencies_ms else 0.0
        http_max = round(max(self.http_latencies_ms), 2) if self.http_latencies_ms else 0.0
        return {
            "cpu_percent": round(proc.cpu_percent(interval=None), 2),
            "rss_mb": round(mem.rss / (1024.0 * 1024.0), 2),
            "http_requests_measured": len(self.http_latencies_ms),
            "http_latency_p50_ms": http_p50,
            "http_latency_max_ms": http_max,
            "ingested_ros_messages": self.ingested_messages,
            "rejected_ros_messages": self.rejected_messages,
            "sqlite_db_bytes": db_bytes,
            "sqlite_wal_bytes": wal_bytes,
            "queue_stats": q_stats,
        }
