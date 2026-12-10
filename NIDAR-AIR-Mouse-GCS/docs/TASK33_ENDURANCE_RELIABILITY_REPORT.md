# TASK 33 — NIDAR AIRMOUSE EXTENDED SOFTWARE RELIABILITY, ENDURANCE AND MULTI-STREAM VALIDATION REPORT

**Date:** 2026-12-10  
**Project:** NIDAR Mission 2 — AirMouse (Team HANTRAMANAV)  
**Environment:** Windows development host, Python `3.13.8`, project-local `.venv`, `http://127.0.0.1:8080`, SQLite schema v5  
**Scope & Restrictions:** All tests and benchmarks executed against internal simulation engines, constructed `pymavlink` UDP loopback packets, and `DeterministicMockROSFixture` (`nidar.ros2.v1`). **No Raspberry Pi 5 / Pixhawk / Hailo / MLX90640 hardware, physical RF hardware, ArduPilot SITL runtime, Gazebo runtime, or live Chrome browser DevTools testing is claimed as physically verified.**

---

## 1. Sustained Endurance Benchmark Harness & Stage Results

Reusable benchmark script: [`scripts/run_gcs_endurance_test.py`](../../scripts/run_gcs_endurance_test.py)

Supports configurable `--stage {A,B,C,D}`, `--duration-sec`, `--pose-hz`, `--map-hz`, `--camera-hz`, `--ws-clients`, `--source`, `--fault-schedule`, `--sample-interval`, `--db-path`, `--seed`, and `--output-dir`.

### Progressive Wall-Clock Endurance Status

| Stage | Target Wall-Clock Duration | Execution Status | Actual Elapsed Wall Sec | Notes |
| --- | --- | --- | --- | --- |
| **Stage A** | `60s` (`1 min`) | **COMPLETED (PASSED)** | `60.055s` | Seed `33`, `MOCK_ROS_INTERFACE`, `pose=10Hz`, `map=2Hz` (with periodic `300x300 @ 0.05m` grids), `camera=10Hz`, `ws_clients=2`, `fault_schedule=basic` |
| **Stage B** | `300s` (`5 min`) | **PENDING** | — | Ready to execute offline in host terminal via command below |
| **Stage C** | `600s` (`10 min`) | **PENDING** | — | Ready to execute offline in host terminal via command below |
| **Stage D** | `1800s` (`30 min`) | **PENDING** | — | Ready to execute offline in host terminal via command below |

> **Honesty & Clock Separation Notice:** Accelerated `ControllableClock` tests validate competition 30-minute (`1800s`) cutoff state/evidence freezes only and are **never** counted as real wall-clock Stage B–D endurance.

### Reusable Benchmark Commands

```powershell
# Stage A (60s - executed & verified)
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage A --ws-clients 2 --source MOCK_ROS_INTERFACE --fault-schedule basic --sample-interval 5 --seed 33

# Stage B (5 min - pending)
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage B --ws-clients 2 --source MOCK_ROS_INTERFACE --fault-schedule basic --sample-interval 10 --seed 33

# Stage C (10 min - pending)
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage C --ws-clients 5 --source MOCK_ROS_INTERFACE --fault-schedule full --sample-interval 15 --seed 33

# Stage D (30 min - pending)
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage D --ws-clients 2 --source EXTERNAL_SITL --fault-schedule full --sample-interval 15 --seed 33
```

---

## 2. Measured Stage A (60.055s Wall-Clock) Results & Telemetry Curves

Source artifact: `NIDAR-AIR-Mouse-GCS/logs/endurance/endurance_60s_mock_ros_interface_c2.json`

### Summary Metrics

- **HTTP Ingestion:** `635` batches, median latency `2.88 ms`, p95 `8.49 ms`, max `57.23 ms` (includes full `300x300 @ 0.05m` JSON payloads of `~360.5 KB`)
- **WebSocket Queue:** `5064` sent, `0` dropped frames, `0` dropped non-video, `0` critical delivery failures (`avg_processing_delay_ms = 33.68 ms`, `max_processing_delay_ms = 138.74 ms`, `throttled_count = 10` telemetry throttling)
- **WebSocket Consumers:** `3` spawned (including scheduled mid-run client disconnect/reconnect at `42.03s`), `5096` total messages received, `0` client errors
- **Host Process Resources (Windows laptop):**
  - Start RSS: `73.0 MB`, Peak RSS: `80.46 MB`, End RSS: `79.06 MB` (`+6.06 MB` total; stabilized around `79.6–80.4 MB` from `10s..60s`)
  - Peak CPU: `35.4%` (steady-state `8.5%–15.3%`)
  - Threads: `1 -> 1` (steady `2` during active SQLite executor, returning cleanly to `1` on shutdown)
  - Peak `asyncio` tasks: `15` (steady flat across entire `60s` window)
  - Peak Windows OS handles: `258` (flat `258` from `0.4s` to `55.4s`, zero handle leak)
- **Fault Injection Verification (`fault_schedule=basic`):**
  1. `15.01s`: `MALFORMED_CAMERA_FRAME` -> rejected with HTTP `400`, zero server interruption
  2. `30.03s`: `CAMERA_FRAME_DROPOUT_WITH_METADATA` (`2.4s` pause) -> `camera_metadata` prevented from faking live frame; recovered automatically when frames resumed
  3. `42.03s`: `WS_CLIENT_DISCONNECT_RECONNECT` -> client unregistered cleanly and new client reconnected to `active_clients = 2`
- **SQLite Integrity & WAL Truncation:**
  - `PRAGMA journal_mode` = `wal`
  - Periodic automatic `PASSIVE` checkpoint flushed `~4.14 MB` WAL into `794,624` bytes main DB mid-run (`50.4s`)
  - Final `TRUNCATE` checkpoint on shutdown: `wal_bytes = 0`, `db_bytes = 970,752`
  - `PRAGMA integrity_check` = `ok`, `PRAGMA foreign_key_check` violations = `0`

---

## 3. Multi-Client WebSocket Scaling Benchmark (`1, 2, 5, 10` Clients)

Measured on `127.0.0.1` (`4.0s` sustained ingestion per step, `fault_schedule=none`):

| WS Clients | HTTP Batches | HTTP p50 (ms) | HTTP Max (ms) | WS Sent | WS Received | WS Avg Delay (ms) | WS Max Delay (ms) | Critical Failures | End RSS (MB) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `1` | `36` | `2.54` | `34.52` | `167` | `176` | `44.06` | `233.14` | `0` | `77.28` |
| `2` | `38` | `2.80` | `32.87` | `338` | `356` | `37.32` | `203.03` | `0` | `78.59` |
| `5` | `38` | `3.20` | `33.54` | `850` | `895` | `38.99` | `202.17` | `0` | `79.34` |
| `10` | `37` | `3.25` | `33.82` | `1672` | `1762` | `41.75` | `245.50` | `0` | `82.74` |

Concurrent per-client WebSocket dispatch (`asyncio.gather` + bounded `1.0s` timeout) keeps HTTP p50 below `3.3 ms` and WS average dispatch delay between `37–44 ms` up to 10 concurrent dashboards.

---

## 4. Confirmed Software Defects Identified & Fixed in Task 33

1. **Multi-Chunk HTTP Request Truncation (`NIDAR-AIR-Mouse-GCS/backend/server.py`):**
   - *Defect:* `_ros_ingest_post_handler` called single-read `await request.content.read(max_bytes + 1)`, which in `aiohttp` only reads one socket chunk (`~64 KB`). Real `300x300 @ 0.05m` occupancy grids (`~360.5 KB` JSON) were truncated and rejected as `INVALID_JSON` (`HTTP 400`).
   - *Fix:* Replaced with bounded chunked loop reading up to `max_bytes + 1` before enforcing `413 PAYLOAD_TOO_LARGE` and parsing JSON.
2. **Profile Switch Validation Crash (`NIDAR-AIR-Mouse-GCS/backend/server.py`):**
   - *Defect:* `switch_profile("HARDWARE")` called `config_mgr.validate_or_raise()` before resetting `config.simulation.telemetry_source` from `EXTERNAL_SITL` / `MOCK_ROS_INTERFACE` to `INTERNAL_SIMULATION`, raising `ValueError`.
   - *Fix:* Reset `config.simulation.telemetry_source = "INTERNAL_SIMULATION"` and `self._auxiliary_ros_mapping = False` before `validate_or_raise()`.
3. **Camera Metadata vs. Decoded Frame Freshness Separation (`NIDAR-AIR-Mouse-GCS/backend/competition_engine.py`, `NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py`, `NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py`, `NIDAR-AIR-Mouse-GCS/frontend/js/camera_view.js`, `NIDAR-AIR-Mouse-GCS/frontend/js/app.js`):**
   - *Defect:* `camera_metadata` messages updated `_last_camera_frame_epoch`, masking stalled/absent live video frames; incoming `camera_frame` images were not decoded to verify image dimensions.
   - *Fix:* Metadata updates only `_last_camera_metadata_epoch` and emits `NO_LIVE_FRAME` / `STALE` cleanly while real `camera_frame` packets are validated with JPEG/PNG header + `cv2.imdecode` bounds check (`1..4096`) and tracked via bounded `deque(maxlen=30)` for observed FPS. `GCSCameraView.updateStatus()` displays `STALE` / `NO_LIVE_FRAME` via safe `textContent`.
4. **`session_reset` Anti-Replay Bypass (`NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py`, `ros2_integration_manager.py`):**
   - *Defect:* Setting `session_reset=True` reset per-stream sequence numbers even when carrying an older/replayed `original_timestamp`.
   - *Fix:* Reject backward or identical `(seq, timestamp)` `session_reset` envelopes per `(source_id, message_type, session_key)` with `REPLAY_RESET_BLOCKED` and log `ROS_SESSION_RESET` security events cleanly.
5. **Slow/Dead WebSocket Client Isolation (`NIDAR-AIR-Mouse-GCS/backend/message_queue.py`):**
   - *Defect:* Sequential `ws.send_json()` broadcasts allowed one stalled client to block healthy clients and counted single dead-tab disconnects as critical failures even when other clients received the payload.
   - *Fix:* Switched `_broadcast_json` to concurrent `asyncio.gather` with `1.0s` send timeout and clean dead-client eviction; `critical_delivery_failures` increments only when zero connected clients receive a critical message or critical queue overflow evicts one.
6. **300x300 @ 0.05m Occupancy Validation Performance & Memory (`NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py`):**
   - *Defect:* Nested Python loops parsed/validated `90,000`-cell grids redundantly on every update.
   - *Fix:* Vectorized cell validation and coordinate extraction with `numpy` (all 5 consecutive `300x300 @ 0.05m` grids passed well below the `1.5s` bound in unit regression, and live HTTP ingest batches completed at `2.88 ms` median / `57.23 ms` max).
7. **Multi-Stream Source Ownership & Shutdown Cleanup (`NIDAR-AIR-Mouse-GCS/backend/server.py`, `ros2_integration_manager.py`, `logging_system/mission_logger.py`):**
   - *Added:* Explicit `stream_ownership` mapping exposed by `/api/telemetry/source` and `/api/ros/status`; optional `auxiliary_ros_mapping` in `EXTERNAL_SITL` blocking competing `drone_pose`, `odometry`, and `comm_status` (`409 COMPETING_STREAM_OWNER`); bounded `_http_ros_rates` dict (`<= 256` keys); tracked `_resume_exploring` tasks; awaited task/WS shutdown cleanup; automatic `PASSIVE` SQLite WAL checkpoints every `250` telemetry/event writes + `check_integrity()`.

---

## 5. Multi-Stream Source Ownership Matrix

| Stream | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `EXTERNAL_SITL` (Solo) | `EXTERNAL_SITL` + `auxiliary_ros_mapping=True` | `HARDWARE` |
| --- | --- | --- | --- | --- | --- |
| `fcu_telemetry` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `EXTERNAL_SITL` | `EXTERNAL_SITL` | `PHYSICAL_MAVLINK` |
| `indoor_pose` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `EXTERNAL_SITL` | `ROS_AUXILIARY` | `PHYSICAL_ROS` |
| `occupancy_map` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `UNAVAILABLE` | `ROS_AUXILIARY` | `PHYSICAL_ROS` |
| `survivor_observations` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `MANUAL_OR_NONE` | `ROS_AUXILIARY` | `PHYSICAL_ROS_OR_SIK` |
| `camera_video` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `LOCAL_SIM_OR_NONE` | `ROS_AUXILIARY` | `PHYSICAL_CAMERA` |
| `sensor_health` | `INTERNAL_SIMULATION` | `MOCK_ROS_INTERFACE` | `EXTERNAL_SITL` | `MIXED_SITL_AND_ROS` | `PHYSICAL_HEALTH_REGISTRY` |
| `mission_events` | `GCS_AUTHORITATIVE` | `GCS_AUTHORITATIVE` | `GCS_AUTHORITATIVE` | `GCS_AUTHORITATIVE` | `GCS_AUTHORITATIVE` |

---

## 6. Remaining Operational Limitations & Manual Browser Checklist

- **Physical Hardware:** Raspberry Pi 5, AI HAT+ (Hailo-8L), MLX90640, Pixhawk 6C, PM02, and 433 MHz SiK RF remain disconnected and unverified on target hardware (`physical_hardware_verified = false`, `physical_flight_ready = false`, `gps_denied_verified = false`).
- **ArduPilot SITL / Gazebo / ROS 2 Runtime:** Not installed or executed inside the Antigravity Windows `.venv`; verified via constructed UDP loopback packets and mock ROS contracts only.
- **Interactive Chrome Browser UI Verification:** Chrome remote debugging (`DevToolsActivePort`) was unavailable in this host environment; all JS syntax checks (`node --check`) and WebSocket fanout/DOM payload shapes succeeded programmatically. Operators should run the local GCS (`.\scripts\start_nidar_gcs.ps1`) and confirm visually in a desktop browser:
  1. `DATA`, `PLAN`, `CALIBRATE`, `CONFIG`, `SIMULATION`, and `HELP` tabs render cleanly without console errors.
  2. Live/simulated `camera_status` updates (`SIM`, `STALE`, `NO_LIVE_FRAME`) reflect in `#rgb-status-badge`.
  3. Switching telemetry sources clears map/survivor overlays cleanly without stale cross-source data.
  4. `30:00` competition evidence freeze banner displays cleanly when cutoff is reached.
