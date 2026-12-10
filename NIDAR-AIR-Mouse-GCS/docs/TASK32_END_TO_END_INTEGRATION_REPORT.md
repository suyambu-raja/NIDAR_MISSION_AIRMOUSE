# Task 32 — NIDAR AirMouse Complete End-to-End GCS Software Integration Report

**Document Version:** 1.0  
**Project:** NIDAR 2026–27 Problem Statement 2 (AirMouse) — Team HANTRAMANAV  
**Rulebook Baseline:** `NIDAR-26-27-Rulebook-Ver_2_2.pdf`  
**Contract Schema Version:** `nidar.ros2.v1`  
**Host Environment:** Windows 11, Python 3.13.8 (`.venv`), `allow_physical_commands=false`

---

## 1. Software Integration Architecture & Verdict

- **Verdict:** **Software Integration Verified in Simulation / Loopback / Deterministic Mock Modes (Physical Hardware, Live ROS 2 Runtime, ArduPilot SITL, and Gazebo Runtime Remain External Dependencies).**
- All GCS backend, security, mapping, survivor, competition governance, SiK RF, persistence, historical replay, and ROS 2 contract validation modules run end-to-end inside `.venv` via HTTP, WebSocket, constructed pymavlink UDP loopback, and the `nidar.ros2.v1` contract adapter in [ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py).
- **Reusable Deterministic E2E Harness:** [e2e_harness.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/e2e_harness.py) (`DeterministicE2EHarness`, `ControllableClock`) combines isolated temporary SQLite DBs, `DeterministicMockROSFixture`, constructed MAVLink v2 UDP loopback bursts, authenticated HTTP/WS clients, and performance sampling.

---

## 2. Confirmed Integration Defects Audit & Applied Fixes

1. **Client-Supplied `receive_timestamp` Trust Defect ([ros2_contract.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py)):**
   - **Defect:** `ROSContractValidator.validate_envelope()` previously trusted caller-provided `receive_timestamp` verbatim.
   - **Fix:** Records authoritative server arrival `now = float(self._now_fn())` into `ROSContractEnvelope.receive_timestamp`, retaining optional validated caller value separately as `client_receive_timestamp`.
2. **ROS Sequence Scoping & Reconnect Reset Defect ([ros2_contract.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py)):**
   - **Defect:** `_last_seq` keyed only on `(source_id, message_type)` without `session_id`/`mission_id` scoping or explicit reconnect reset.
   - **Fix:** Scoped sequence tracking to `(source_id, message_type, session_key)` (`session_id or mission_id or "default"`) and added `reset_source()` plus explicit `session_reset=True` support while retaining duplicate/out-of-order rejection within an active session.
3. **Cross-Mission Contamination Guard ([ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py), [server.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/backend/server.py)):**
   - **Defect:** Active missions did not reject envelopes carrying a mismatched `mission_id`.
   - **Fix:** Rejects envelopes where `env.mission_id != srv.current_mission_id` with `MISSION_ID_MISMATCH` (`HTTP 409`).
4. **Cross-Source Transform Bleed (`EXTERNAL_SITL` → `MOCK_ROS_INTERFACE`) ([ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py)):**
   - **Defect:** Switching from verified `EXTERNAL_SITL` to `MOCK_ROS_INTERFACE` could inherit `sitl_provider.frame_transform` (`verified=True`) for non-`map` `odom` frames.
   - **Fix:** `ROS2IntegrationManager` uses its own independent `ros_frame_transform` (default `None` / unverified, cleared on source resets).
5. **Delayed Survivor Overwrite From Missing Timestamp Mapping ([ros2_contract.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py), [survivor_engine.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/backend/survivor_engine.py)):**
   - **Defect:** `_norm_survivor_observation()` emitted `source_timestamp`, while `SurvivorEngine.ingest_observation()` read `obs_timestamp`/`timestamp_epoch`, letting delayed older observations overwrite newer state.
   - **Fix:** `_norm_survivor_observation()` sets `obs_timestamp: orig_ts`, and `SurvivorEngine` checks `obs_timestamp`, `source_timestamp`, and `timestamp_epoch`.
6. **Batch Mission-State Transition Ordering ([ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py), [ros2_contract.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py), [server.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/backend/server.py)):**
   - **Defect:** Synchronous `loop.create_task()` calls inside HTTP batch ingestion could race across sequential transitions, and `_norm_mission_status()` stripped `takeoff_confirmed` and `autonomous_exit_confirmed`.
   - **Fix:** Preserved explicit confirmation flags in `_norm_mission_status()` and added sequential `ingest_ros_envelope_async()` awaited by `_ros_ingest_post_handler`.
7. **Thermal Candidate Frame & Camera/Health Consumption Gaps ([ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py), [competition_engine.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/backend/competition_engine.py)):**
   - **Fixes:** Updated `_last_camera_frame_epoch` / `_last_camera_status` on camera metadata/frames, broadcast & persisted `system_health` on `sensor_health`/`ai_inference_health`, routed `thermal_observation` candidates safely as `UNCONFIRMED` in `map` frame without confirming humans, persisted structural topology events/summary (`structural_tags`), enforced pre-allocation `Content-Length` / bounded stream read (`413`), sliding-window HTTP rate limit (`429`), and pre-decode Base64 validation (`INVALID_FRAME_ENCODING`).

---

## 3. All 13 ROS Contract Streams Verification (`nidar.ros2.v1`)

| # | Contract `message_type` | Validated Topic Alignment | Consumed Target Module(s) & Channel(s) | Status |
| :--- | :--- | :--- | :--- | :--- |
| 1 | `drone_pose` | `/drone_pose`, `/mavros/local_position/pose` | `GridManager`, `HardwareHealthRegistry`, `MissionLogger`, WS `telemetry` | Verified |
| 2 | `odometry` | `/mavros/local_position/velocity_local` | `ROS2IntegrationManager`, unverified transform check (`UNVERIFIED`), WS `telemetry` | Verified |
| 3 | `occupancy_grid` | `/map` (`0.05m`), `/grid_map_overlay` (`1.0m`) | `CompetitionGridAggregator`, `HardwareHealthRegistry`, `MissionLogger`, WS `map_update` | Verified |
| 4 | `survivor_observation` | `/confirmed_survivors`, `/survivor_grid_locations`, `/thermal_detections` | `SurvivorEngine`, `MissionLogger`, WS `survivor_detected` | Verified |
| 5 | `room_corridor_classification` | `/map_regions`, `SpaceClassification` | `CompetitionGridAggregator.set_structural_tag`, `MissionLogger` `TOPOLOGY`, WS `map_regions` | Verified |
| 6 | `mission_status` | `/mission_status`, `/mission_manager/state`, `/exploration_status` | `ROS2IntegrationManager` (explicit takeoff/exit only), WS `ros_mission_status` | Verified |
| 7 | `sensor_health` | `/sensor_health`, `/thermal/health` | `HardwareHealthRegistry`, `MissionLogger.record_system_health`, WS `system_health` | Verified |
| 8 | `comm_status` | `/mavros_bridge/state` | `HardwareHealthRegistry.update_pixhawk_and_pm02`, WS `fcu_state` | Verified |
| 9 | `camera_metadata` | `/camera/*`, `/thermal/image_raw` | `GCSServer._last_camera_*` freshness, `rf_transmission_allowed=False`, WS `camera_status` | Verified |
| 10 | `camera_frame` | `/camera/*` bounded Base64 JPEG | `PriorityMessageQueue` (`video_rgb_queue`), strictly excluded from SiK RF, WS `camera_frame` | Verified |
| 11 | `thermal_observation` | `/thermal/temperature_grid`, `/thermal/candidates` | `HardwareHealthRegistry.update_thermal` + `UNCONFIRMED` candidate ingestion | Verified |
| 12 | `ai_inference_health` | `/detection/status`, `/fusion_status` | `GCSServer.ingest_hailo_status`, `HardwareHealthRegistry`, `MissionLogger`, WS `system_health` | Verified |
| 13 | `failsafe_event` | `/failsafe/status`, `/failsafe/planned_path` | `GCSServer._active_failsafes`, `MissionLogger.record_failsafe_event`, WS `failsafe_status` | Verified |

---

## 4. End-to-End Integration Scenario Matrix (Scenarios A–L)

| Scenario | Covered Requirements | Result | Notes / Non-Physical Caveats |
| :--- | :--- | :--- | :--- |
| **A** — Nominal 6-target mission | 17-step lifecycle, `15m`/`1m` grid, unknown start, conflicting edges, 7 structural tags, 600-mark weights (`240/220/50/50/25/15`), evidence freeze, SQLite/export/replay | PASS | Simulation/mock fixture only; post-completion delayed observation blocked from changing frozen SHA-256 |
| **B** — Fewer than 6 targets | Partial target count (`2` confirmed + `1` thermal candidate) | PASS | Verified count stays `2` |
| **C** — Duplicate, delayed & tracking | Duplicate updates, older delayed reject, `LOST -> REACQUIRED`, OOB (`OUT_OF_BOUNDS`), distinct ID preservation | PASS | Fixed `obs_timestamp` propagation defect in Task 32 |
| **D** — Comm failure & recovery | MAVLink loopback stall (`STALE`), burst queue critical preservation (`0` critical drops), WS reconnect, `session_reset=True`, zero auto-fallback | PASS | Loopback UDP & controlled stale clock |
| **E** — Invalid coord transform | `odom` with unverified transform → `grid_cell="UNVERIFIED"`, `localization_verified=False` | PASS | Fixed cross-source transform bleed defect in Task 32 |
| **F** — Stale occupancy & camera | Stale stream status `STALE`, stale map rejection (`STALE_MESSAGE`), oversized/malformed camera rejection, zero RF video | PASS | `SiK RF` video exclusion verified |
| **G** — Rejected manual interventions | Active `COMPETITION` blocks manual waypoint, survivor tag, reset, source switch (`409`), reference maze (`null`), logs audit events (`0` automatic `-50` marks) | PASS | Preserves jury boundary |
| **H** — Safety abort | Emergency `abort_mission` allowed during `COMPETITION` lock, freezes evidence (`ABORTED`), `allow_physical_commands=False` | PASS | No physical TX emitted |
| **I** — Mission time expiry | Controllable clock: `300s` setup, `900s` fast bonus boundary, `1800s` cutoff triggers evidence freeze | PASS | Deterministic `ControllableClock` |
| **J** — App restart during active mission | Interrupted mission recovered as `INCOMPLETE_INTERRUPTED` consistently across `missions`, `mission_summaries`, and frozen evidence | PASS | Verified via `MissionLogger.recover_interrupted_sessions()` |
| **K** — Concurrent replay & live session | Replay `/api/missions/{id}/replay/*` while live mission runs without mutating live or historical state | PASS | Strictly read-only `HISTORICAL_REPLAY` |
| **L** — Cross-profile / cross-mission / legacy | `HARDWARE` blocks `MOCK_ROS_INTERFACE` (`403`), wrong `mission_id` rejected (`409`), `20m/2.5m` legacy record exports & replays intact | PASS | Isolated temporary SQLite DBs |

---

## 5. Multi-Stream Source Separation Findings (Objective 5)

- Simultaneous combination of independent simulated external MAVLink telemetry and ROS mapping (`MOCK_ROS_INTERFACE` + `EXTERNAL_SITL` concurrently overwriting pose) is currently **not enabled as a blended dual-pose runtime mode**; instead, `GCSServer.telemetry_source` selects a single authoritative telemetry source (`INTERNAL_SIMULATION`, `EXTERNAL_SITL`, `MOCK_ROS_INTERFACE`, or `PHYSICAL_HARDWARE`) while `ROS2IntegrationManager` preserves independent `ros_frame_transform` isolation. Switching clears stale prior-source telemetry, maps, and ROS sequence state without automatic synthetic fallback.

---

## 6. Performance Baseline Measurements (Bounded Windows Dev Host)

Measured on Windows 11 development laptop (`Python 3.13.8`, NOT representative of Raspberry Pi 5 ARM64 Linux) executing a full 23-message 6-target Scenario A ROS lifecycle over HTTP + WebSocket + SQLite WAL:
- **Scenario execution duration:** `0.426 s`
- **ROS contract ingestion throughput:** `54.0 msg/s` (`23` accepted, `0` rejected; `50` WS messages received)
- **HTTP latency:** median (p50) `12.36 ms`, max `20.94 ms` across measured requests (`/data`, `/plan`, `/calibrate`, `/config`, `/simulation`, `/help` all `HTTP 200`)
- **WebSocket queue processing delay:** avg `60.13 ms`, max `118.02 ms` (`critical_delivery_failures = 0`, `dropped_safety_count = 0`, `dropped_normal_count = 0`, `throttled_count = 3`)
- **Process resource footprint:** CPU `38.2%` (short burst), RSS memory `76.27 MB`
- **SQLite file sizes:** `4,096` bytes `.db` + `959,992` bytes `-wal`

---

## 7. Interactive Browser Verification Status & Manual Checklist (Objective 17)

- **Limitation Recorded:** Interactive Chrome DevTools verification via the browser subagent could not run because Google Chrome remote debugging (`DevToolsActivePort` at `C:\Users\jragh\AppData\Local\Google\Chrome\User Data\DevToolsActivePort`) was unavailable on the host during this session. Node.js syntax checks (`node --check`) and HTTP `200` SPA route checks ran cleanly, and **browser click-through testing is NOT claimed from Node.js/HTTP checks**.
- **Manual Browser Testing Checklist (run `.\.venv\Scripts\python.exe NIDAR-AIR-Mouse-GCS\main.py --profile SIMULATION --host 127.0.0.1 --port 8080` and open `http://127.0.0.1:8080`):**
  1. Confirm WebSocket badge connects and zero DevTools console errors appear across `DATA`, `PLAN`, `CALIBRATE`, `CONFIG`, `SIMULATION`, and `HELP`.
  2. Switch source selector (`#select-telemetry-source`) to `MOCK_ROS_INTERFACE`, verify `MOCK ROS` badge and disabled outbound flight controls (with emergency Stop/Abort remaining active), then switch back to `INTERNAL_SIMULATION`.
  3. Reload (`/simulation` and `/data`) and confirm WebSocket reconnects cleanly and replay/history cards render without layout issues.

---

## 8. Remaining Software Limitations & External Blockers

1. **External Runtime & Hardware Blockers:** Live ROS 2 (`rclpy` on Ubuntu 22.04 / Raspberry Pi 5), live ArduPilot SITL, Gazebo world/drone SDF execution, physical Raspberry Pi 5 + Hailo-8L NPU + MLX90640 + Pixhawk 6C + PM02 + 433 MHz SiK radio bench tests remain pending physical hardware / Linux target bringup.
2. **Legacy Desktop Suite:** 3 legacy PySide6 test files (`test_safety_manager.py`, `test_simulation_integration.py`, `test_state_machine.py`) remain isolated with `ModuleNotFoundError: No module named 'PySide6'` in the headless web `.venv`.
3. **Interactive Chrome Verification:** Pending local Chrome remote-debugging or manual operator click-through.
