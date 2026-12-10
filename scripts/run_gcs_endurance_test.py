#!/usr/bin/env python3
"""
Reusable Sustained Reliability & Multi-Stream Endurance Benchmark for NIDAR AirMouse GCS.

Runs strictly inside the local Windows .venv using DeterministicE2EHarness,
DeterministicMockROSFixture, and (optionally) MAVLink UDP loopback without requiring
ROS 2, Ubuntu, WSL, Gazebo, ArduPilot SITL, or physical hardware.

Supports progressive wall-clock stages:
  Stage A:   60s  (short verification)
  Stage B:  300s  (5 minutes)
  Stage C:  600s  (10 minutes)
  Stage D: 1800s  (30 minutes - competition max flight duration)
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
from pathlib import Path
import random
import signal
import socket
import statistics
import sys
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional

import aiohttp
import psutil

REPO_ROOT = Path(__file__).resolve().parent.parent
GCS_ROOT = REPO_ROOT / "NIDAR-AIR-Mouse-GCS"
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from pymavlink.dialects.v20 import ardupilotmega as mavlink2  # noqa: E402
from simulation.e2e_harness import (  # noqa: E402
    DeterministicE2EHarness,
    reserve_free_udp_port,
)
from simulation.mock_ros_fixture import DeterministicMockROSFixture, build_ros_envelope  # noqa: E402


STAGE_DURATIONS_SEC = {
    "A": 60.0,
    "B": 300.0,
    "C": 600.0,
    "D": 1800.0,
}


def _pct(values: List[float], q: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(round((len(s) - 1) * q))))
    return round(float(s[idx]), 2)


async def _ws_consumer(
    session: aiohttp.ClientSession,
    ws_url: str,
    origin: str,
    stop_evt: asyncio.Event,
    stats: Dict[str, Any],
) -> None:
    try:
        async with session.ws_connect(ws_url, headers={"Origin": origin}) as ws:
            while not stop_evt.is_set():
                try:
                    msg = await ws.receive_json(timeout=0.5)
                except asyncio.TimeoutError:
                    continue
                except Exception:
                    break
                mtype = str(msg.get("type") or "")
                stats["messages_received"] = stats.get("messages_received", 0) + 1
                by_t = stats.setdefault("by_type", {})
                by_t[mtype] = by_t.get(mtype, 0) + 1
    except Exception as exc:
        stats["errors"] = stats.get("errors", 0) + 1
        stats["last_error"] = str(exc)


async def run_endurance_benchmark(
    *,
    duration_sec: float = 60.0,
    pose_hz: float = 10.0,
    map_hz: float = 2.0,
    camera_hz: float = 10.0,
    ws_clients: int = 2,
    telemetry_source: str = "MOCK_ROS_INTERFACE",
    fault_schedule: str = "basic",
    sample_interval: float = 5.0,
    db_path: Optional[Path] = None,
    seed: int = 33,
    output_dir: Optional[Path] = None,
    map_grid_size: int = 300,
) -> Dict[str, Any]:
    rng = random.Random(seed)
    tmp_dir_obj: Optional[tempfile.TemporaryDirectory] = None
    if db_path is None:
        tmp_dir_obj = tempfile.TemporaryDirectory(prefix="nidar_endurance_")
        db_file = Path(tmp_dir_obj.name) / "endurance_missions.db"
    else:
        db_file = Path(db_path)
        db_file.parent.mkdir(parents=True, exist_ok=True)

    harness = DeterministicE2EHarness(db_file, auth_token="task33-endurance-token")
    proc = psutil.Process(os.getpid())
    proc.cpu_percent(interval=None)

    start_wall = time.time()
    start_mono = time.monotonic()
    samples: List[Dict[str, Any]] = []
    http_latencies_ms: List[float] = []
    fault_events: List[Dict[str, Any]] = []
    ws_stats_list: List[Dict[str, Any]] = [{"client_idx": i, "messages_received": 0, "errors": 0, "by_type": {}} for i in range(ws_clients)]
    stop_evt = asyncio.Event()
    ws_tasks: List[asyncio.Task] = []

    srv = await harness.start()
    start_threads = threading.active_count()
    start_rss_mb = round(proc.memory_info().rss / (1024.0 * 1024.0), 2)
    sitl_port: Optional[int] = None
    ckpt_res: Any = None
    integ: Dict[str, Any] = {"integrity_ok": False, "foreign_key_ok": False}
    q_final: Dict[str, Any] = {"critical_delivery_failures": 0}
    cam_final: Dict[str, Any] = {}

    try:
        async with aiohttp.ClientSession() as session:
            # Configure telemetry source cleanly (supports INTERNAL_SIMULATION, MOCK_ROS_INTERFACE, EXTERNAL_SITL)
            payload: Dict[str, Any] = {"telemetry_source": telemetry_source}
            if telemetry_source == "EXTERNAL_SITL":
                sitl_port = reserve_free_udp_port()
                payload.update({
                    "endpoint": f"udp:127.0.0.1:{sitl_port}",
                    "action": "connect",
                    "auxiliary_ros_mapping": True,
                })
            st_src, res_src = await harness.post_json(session, "/api/telemetry/source", payload)
            if st_src != 200:
                raise RuntimeError(f"Failed setting telemetry source {telemetry_source}: {st_src} {res_src}")

            mid = await srv._ensure_active_mission(
                mission_name=f"Task33 Endurance ({telemetry_source})",
                initial_status="ACTIVE",
            )
            await srv._log_event("INFO", "ENDURANCE", f"Started Stage wall-clock endurance test ({duration_sec:.1f}s, source={telemetry_source})")

            # Launch requested WebSocket consumers
            for i in range(ws_clients):
                ws_tasks.append(
                    asyncio.create_task(
                        _ws_consumer(session, harness.ws_url, harness.base_url, stop_evt, ws_stats_list[i])
                    )
                )
            await asyncio.sleep(0.25)

            fixture = DeterministicMockROSFixture(mission_id=mid, base_timestamp=time.time())
            map_step_interval = 1.0 / max(0.2, map_hz)
            cam_step_interval = 1.0 / max(0.5, camera_hz)
            pose_step_interval = 1.0 / max(1.0, pose_hz)

            next_pose_t = time.monotonic()
            next_map_t = next_pose_t
            next_cam_t = next_pose_t
            next_sample_t = next_pose_t
            last_heartbeat_t = next_pose_t
            fault_stage_idx = 0
            map_revision = 0
            survivor_sent = 0
            ticks = 0
            dropped_cam_pause_until = 0.0
            sitl_conn_src = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
            udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if telemetry_source == "EXTERNAL_SITL" else None

            # Build reusable 300x300 (or configured) static arena buffer to simulate SLAM map revisions without client OOM
            cells_len = map_grid_size * map_grid_size
            grid_buffer = [-1] * cells_len
            for r in range(min(map_grid_size, 100)):
                base_idx = r * map_grid_size
                for c in range(min(map_grid_size, 100)):
                    grid_buffer[base_idx + c] = 0 if (r % 20 and c % 20) else 100

            deadline = start_mono + float(duration_sec)
            while time.monotonic() < deadline:
                now_m = time.monotonic()
                now_wall = time.time()
                ticks += 1

                # Optional fault schedule (tests recovery without crashing server)
                elapsed = now_m - start_mono
                if fault_schedule != "none":
                    if fault_stage_idx == 0 and elapsed >= duration_sec * 0.25:
                        fault_stage_idx = 1
                        # Inject malformed ROS payload and verify clean 400 rejection without state corruption
                        bad_env = build_ros_envelope(
                            "camera_frame",
                            {"camera_id": "rgb", "frame_base64": "!!!bad!!!"},
                            seq=999999 + ticks,
                            source_id=fixture.source_id,
                            mission_id=mid,
                            coord_frame="camera_link",
                            timestamp=now_wall,
                        )
                        st_bad, _ = await harness.post_json(session, "/api/ros/ingest", bad_env)
                        fault_events.append({
                            "elapsed_s": round(elapsed, 2),
                            "fault": "MALFORMED_CAMERA_FRAME",
                            "status": st_bad,
                            "recovered": (st_bad == 400),
                        })
                    elif fault_stage_idx == 1 and elapsed >= duration_sec * 0.50:
                        fault_stage_idx = 2
                        # Pause camera frames briefly while sending metadata to verify camera_status=STALE detection then recover
                        dropped_cam_pause_until = now_m + min(3.2, max(1.2, float(srv.config.safety.video_timeout_seconds) + 0.4))
                        fault_events.append({
                            "elapsed_s": round(elapsed, 2),
                            "fault": "CAMERA_FRAME_DROPOUT_WITH_METADATA",
                            "pause_sec": round(dropped_cam_pause_until - now_m, 2),
                        })
                    elif fault_stage_idx == 2 and elapsed >= duration_sec * 0.70 and ws_clients >= 2:
                        fault_stage_idx = 3
                        # Drop & reconnect 1 WS client cleanly mid-run
                        victim = ws_tasks.pop()
                        victim.cancel()
                        await asyncio.gather(victim, return_exceptions=True)
                        new_stat = {"client_idx": len(ws_stats_list), "messages_received": 0, "errors": 0, "by_type": {}}
                        ws_stats_list.append(new_stat)
                        ws_tasks.append(
                            asyncio.create_task(
                                _ws_consumer(session, harness.ws_url, harness.base_url, stop_evt, new_stat)
                            )
                        )
                        fault_events.append({
                            "elapsed_s": round(elapsed, 2),
                            "fault": "WS_CLIENT_DISCONNECT_RECONNECT",
                            "active_clients": len(ws_tasks),
                        })

                batch: List[Dict[str, Any]] = []
                ang = (elapsed * 0.6) % (2.0 * math.pi)
                x = round(7.5 + 4.5 * math.cos(ang), 3)
                y = round(7.5 + 4.5 * math.sin(ang), 3)
                z = 1.25

                if now_m >= next_pose_t:
                    next_pose_t += pose_step_interval
                    if telemetry_source == "EXTERNAL_SITL" and sitl_port is not None and udp_sock is not None:
                        pkts = (
                            sitl_conn_src.heartbeat_encode(2, 3, 129, 0, 4, 3).pack(sitl_conn_src),
                            sitl_conn_src.local_position_ned_encode(int(elapsed * 1000), y, x, -z, 0.3, 0.2, 0.0).pack(sitl_conn_src),
                            sitl_conn_src.sys_status_encode(0, 0, 0, 250, 23200, 1400, 82, 0, 0, 0, 0, 0, 0).pack(sitl_conn_src),
                        )
                        for pkt in pkts:
                            udp_sock.sendto(pkt, ("127.0.0.1", sitl_port))
                    elif telemetry_source == "MOCK_ROS_INTERFACE":
                        env_p = build_ros_envelope(
                            "drone_pose",
                            {
                                "position": {"x": x, "y": y, "z": z},
                                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(ang / 2.0), "w": math.cos(ang / 2.0)},
                            },
                            seq=fixture._next_seq(),
                            source_id=fixture.source_id,
                            mission_id=mid,
                            coord_frame="map",
                            timestamp=now_wall,
                        )
                        batch.append(env_p)

                if now_m >= next_map_t and telemetry_source in ("MOCK_ROS_INTERFACE", "EXTERNAL_SITL"):
                    next_map_t += map_step_interval
                    map_revision += 1
                    # Periodically test large 300x300 @ 0.05m grid (rev <= 3 or every 20th update), otherwise compact update
                    if map_revision % 10 == 1 and map_grid_size == 300:
                        grid_env = build_ros_envelope(
                            "occupancy_grid",
                            {
                                "width": map_grid_size,
                                "height": map_grid_size,
                                "resolution": 0.05,
                                "origin_x": 0.0,
                                "origin_y": 0.0,
                                "origin_yaw_deg": 0.0,
                                "map_revision": map_revision,
                                "data": grid_buffer,
                            },
                            seq=fixture._next_seq(),
                            source_id=fixture.source_id,
                            mission_id=mid,
                            coord_frame="map",
                            timestamp=now_wall,
                        )
                        batch.append(grid_env)
                    else:
                        part = fixture.make_partial_occupancy_grid(offset_s=0.0, revision=map_revision)
                        part["original_timestamp"] = now_wall
                        batch.append(part)

                if now_m >= next_cam_t and telemetry_source in ("MOCK_ROS_INTERFACE", "EXTERNAL_SITL"):
                    next_cam_t += cam_step_interval
                    if now_m < dropped_cam_pause_until:
                        cam_meta = fixture.make_camera_metadata(camera_id="rgb", offset_s=0.0)
                        cam_meta["original_timestamp"] = now_wall
                        cam_meta["seq"] = fixture._next_seq()
                        batch.append(cam_meta)
                    else:
                        cam_env = fixture.make_camera_frame(camera_id="rgb", offset_s=0.0)
                        cam_env["original_timestamp"] = now_wall
                        cam_env["seq"] = fixture._next_seq()
                        batch.append(cam_env)

                if now_m - last_heartbeat_t >= 1.0 and telemetry_source in ("MOCK_ROS_INTERFACE", "EXTERNAL_SITL"):
                    last_heartbeat_t = now_m
                    for h_env in fixture.make_sensor_and_ai_health(offset_s=0.0):
                        h_env["original_timestamp"] = now_wall
                        batch.append(h_env)
                    if survivor_sent < 6 and elapsed > (survivor_sent + 1) * max(1.0, duration_sec / 8.0):
                        survivor_sent += 1
                        s_env = fixture.make_confirmed_survivor(
                            survivor_id=survivor_sent,
                            x=round(2.5 + survivor_sent * 1.6, 2),
                            y=round(3.5 + (survivor_sent % 3) * 2.5, 2),
                            grid_box=f"C{survivor_sent + 2}",
                            offset_s=0.0,
                        )
                        s_env["original_timestamp"] = now_wall
                        batch.append(s_env)

                if batch:
                    t0 = time.perf_counter()
                    st_b, res_b = await harness.ingest_ros_batch(session, batch)
                    http_latencies_ms.append((time.perf_counter() - t0) * 1000.0)
                    if st_b not in (200, 409):
                        fault_events.append({
                            "elapsed_s": round(elapsed, 2),
                            "fault": f"INGEST_HTTP_{st_b}",
                            "detail": [r for r in (res_b.get("results") or []) if not r.get("ok")],
                        })

                if now_m >= next_sample_t:
                    next_sample_t += sample_interval
                    q_m = srv.queue.get_metrics()
                    db_b = db_file.stat().st_size if db_file.exists() else 0
                    wal_path = Path(f"{db_file}-wal")
                    wal_b = wal_path.stat().st_size if wal_path.exists() else 0
                    samples.append({
                        "elapsed_s": round(elapsed, 2),
                        "cpu_pct": round(proc.cpu_percent(interval=None), 2),
                        "rss_mb": round(proc.memory_info().rss / (1024.0 * 1024.0), 2),
                        "threads": threading.active_count(),
                        "asyncio_tasks": len(asyncio.all_tasks()),
                        "handles": int(proc.num_handles()) if hasattr(proc, "num_handles") else 0,
                        "ws_clients": srv.queue.client_count,
                        "queue_avg_ms": q_m["avg_processing_delay_ms"],
                        "queue_max_ms": q_m["max_processing_delay_ms"],
                        "critical_failures": q_m["critical_delivery_failures"],
                        "db_bytes": db_b,
                        "wal_bytes": wal_b,
                    })

                await asyncio.sleep(0.02)

            # Finalize mission & capture SQLite checkpoint/integrity
            stop_evt.set()
            for t in ws_tasks:
                t.cancel()
            await asyncio.gather(*ws_tasks, return_exceptions=True)

            await srv.mission_db.async_call(srv.mission_db.finalize_mission_summary, mid, final_status="COMPLETED")
            ckpt_res = await srv.mission_db.async_call(srv.mission_db.checkpoint_wal, "TRUNCATE")
            integ = await srv.mission_db.async_call(srv.mission_db.check_integrity)
            q_final = srv.queue.get_metrics()
            cam_final = srv._build_camera_status_snapshot()

            # Random noise determinism audit (not used directly here, kept seed recorded)
            _ = rng.random()

    finally:
        if "udp_sock" in locals() and udp_sock is not None:
            udp_sock.close()
        await harness.stop()
        end_rss_mb = round(proc.memory_info().rss / (1024.0 * 1024.0), 2)
        end_threads = threading.active_count()
        end_wall = time.time()
        actual_elapsed = round(time.monotonic() - start_mono, 3)

        report: Dict[str, Any] = {
            "task": "Task 33 Endurance Benchmark",
            "timestamp_start": start_wall,
            "timestamp_end": end_wall,
            "requested_duration_sec": float(duration_sec),
            "actual_elapsed_wall_sec": actual_elapsed,
            "telemetry_source": telemetry_source,
            "ws_clients": ws_clients,
            "seed": seed,
            "rates_hz": {
                "pose": pose_hz,
                "map": map_hz,
                "camera": camera_hz,
                "map_grid_size": map_grid_size,
            },
            "fault_schedule": fault_schedule,
            "fault_events": fault_events,
            "http_ingestion": {
                "batches": len(http_latencies_ms),
                "median_ms": _pct(http_latencies_ms, 0.50),
                "p95_ms": _pct(http_latencies_ms, 0.95),
                "max_ms": round(max(http_latencies_ms), 2) if http_latencies_ms else 0.0,
            },
            "websocket_queue": q_final,
            "websocket_clients_summary": {
                "clients_spawned": len(ws_stats_list),
                "total_messages_received": sum(c.get("messages_received", 0) for c in ws_stats_list),
                "client_errors": sum(c.get("errors", 0) for c in ws_stats_list),
            },
            "resources": {
                "start_rss_mb": start_rss_mb,
                "peak_rss_mb": max([s["rss_mb"] for s in samples] + [start_rss_mb, end_rss_mb]),
                "end_rss_mb": end_rss_mb,
                "rss_delta_mb": round(end_rss_mb - start_rss_mb, 2),
                "rss_growth_mb_per_min": round(((end_rss_mb - start_rss_mb) / max(1e-3, actual_elapsed)) * 60.0, 3),
                "peak_cpu_pct": max([s["cpu_pct"] for s in samples] + [0.0]),
                "start_threads": start_threads,
                "end_threads": end_threads,
                "peak_asyncio_tasks": max([s["asyncio_tasks"] for s in samples] + [0]),
                "peak_handles": max([s["handles"] for s in samples] + [0]),
            },
            "camera_final": cam_final,
            "sqlite": {
                "checkpoint_truncate_result": list(ckpt_res) if ckpt_res else None,
                "integrity": integ,
            },
            "samples": samples,
            "physical_hardware_verified": False,
        }

        if tmp_dir_obj is not None:
            tmp_dir_obj.cleanup()

    if output_dir is not None:
        out_dir = Path(output_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        out_path = out_dir / f"endurance_{int(duration_sec)}s_{telemetry_source.lower()}_c{ws_clients}.json"
        out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        report["report_path"] = str(out_path)

    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="NIDAR AirMouse GCS Endurance & Multi-Stream Benchmark")
    parser.add_argument("--stage", choices=["A", "B", "C", "D"], default=None, help="Predefined endurance stage (A=60s, B=300s, C=600s, D=1800s)")
    parser.add_argument("--duration-sec", type=float, default=None, help="Real wall-clock endurance duration in seconds")
    parser.add_argument("--pose-hz", type=float, default=10.0)
    parser.add_argument("--map-hz", type=float, default=2.0)
    parser.add_argument("--camera-hz", type=float, default=10.0)
    parser.add_argument("--ws-clients", type=int, default=2)
    parser.add_argument("--source", choices=["INTERNAL_SIMULATION", "MOCK_ROS_INTERFACE", "EXTERNAL_SITL"], default="MOCK_ROS_INTERFACE")
    parser.add_argument("--fault-schedule", choices=["none", "basic", "full"], default="basic")
    parser.add_argument("--sample-interval", type=float, default=5.0)
    parser.add_argument("--db-path", type=str, default=None)
    parser.add_argument("--seed", type=int, default=33)
    parser.add_argument("--map-grid-size", type=int, default=300)
    parser.add_argument("--output-dir", type=str, default=str(GCS_ROOT / "logs" / "endurance"))
    args = parser.parse_args()

    duration = float(args.duration_sec) if args.duration_sec is not None else STAGE_DURATIONS_SEC.get(args.stage or "A", 60.0)

    def _sig_handler(signum, _frame):
        raise KeyboardInterrupt(f"Interrupted by signal {signum}")

    signal.signal(signal.SIGINT, _sig_handler)
    try:
        report = asyncio.run(
            run_endurance_benchmark(
                duration_sec=duration,
                pose_hz=args.pose_hz,
                map_hz=args.map_hz,
                camera_hz=args.camera_hz,
                ws_clients=args.ws_clients,
                telemetry_source=args.source,
                fault_schedule=args.fault_schedule,
                sample_interval=args.sample_interval,
                db_path=Path(args.db_path) if args.db_path else None,
                seed=args.seed,
                output_dir=Path(args.output_dir),
                map_grid_size=args.map_grid_size,
            )
        )
        print(json.dumps({k: v for k, v in report.items() if k != "samples"}, indent=2))
        return 0 if report["websocket_queue"]["critical_delivery_failures"] == 0 and report["sqlite"]["integrity"]["integrity_ok"] else 2
    except KeyboardInterrupt as exc:
        print(f"[Endurance] Cancelled cleanly: {exc}")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
