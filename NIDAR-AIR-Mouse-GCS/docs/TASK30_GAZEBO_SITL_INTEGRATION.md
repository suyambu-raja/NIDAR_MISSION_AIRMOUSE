# Task 30 — NIDAR AirMouse Blender, Gazebo, SITL, and GCS Integration Audit & Architecture

**Document Version:** 1.0  
**Project:** NIDAR 2026–27 Problem Statement 2 (AirMouse) — Team HANTRAMANAV  
**Rulebook Baseline:** `NIDAR-26-27-Rulebook-Ver_2_2.pdf` (Annexure 2 & Annexure 5)

## 1. Existing Simulation Environment Inventory

Inspected on `Microsoft Windows NT 10.0.26300.0` via [verify_gazebo_sitl_env.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/scripts/verify_gazebo_sitl_env.py):
- `wsl.exe` (`C:\Windows\system32\wsl.EXE`): Present on host, returns `Wsl/E_ACCESSDENIED` inside the sandboxed agent environment (previous Task 28 host output showed `docker-desktop` Stopped without an Ubuntu distro). Run `wsl -l -v` in a regular Windows PowerShell terminal to confirm Ubuntu / ArduPilot installation status outside the sandbox.
- Windows PATH binaries (`blender`, `gz`, `gazebo`, `ign`, `sim_vehicle.py`, `mavproxy.py`, `arducopter`, `ros2`): Not installed (`null`).
- Container & ROS 2 Launch Assets present in repository:
  - [docker-compose.yml](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/docker-compose.yml) & [Dockerfile.dev](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/Dockerfile.dev) (ROS 2 Humble offline base)
  - [nidar_bringup_launch.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/src/backend/nidar_bringup/launch/nidar_bringup_launch.py) (`use_sim_time`, `profile`, `fcu_url`, unconfirmed sensor flags)
  - [slam_params.yaml](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/src/backend/slam_node/slam_params.yaml) (`slam_toolbox` `0.05m` grid, `map -> odom -> base_link`)
  - [ardupilot_params.param](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/config/ardupilot_params.param) (Pixhawk 6C / ArduCopter 4.5.x candidate)

## 2. Blender V8 & Gazebo Asset Audit

- **Present in Workspace:**
  - Schematic GCS arena fixture [airmouse_reference_v2_2.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/airmouse_reference_v2_2.json) (SHA-256 `48cbe3caadf7244a300595edc3805b69d7b27d60d8a38648be18f1bf8f8c31bc`, `99` centerline walls, `6` `2m×2m` rooms, `6` survivor fixtures)
  - Schematic overlay [airmouse_reference_v2_2_overlay.png](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/airmouse_reference_v2_2_overlay.png) (SHA-256 `6e727272955fd71f48c7d50ca9c7061f7cf2546777a4586292139103ce901d19`)
  - Shared governance manifest [geometry_manifest.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/geometry_manifest.json)
- **Missing From Current Workspace (`MISSING_IN_WORKSPACE` — Not Fabricated):**
  - `AirMouse_V8_Plane_Wall_Conversion*.py`
  - `AirMouse_V8_Plane_Final_Geometry*.json`
  - Source Blender scene `.blend`
  - Exported maze meshes (`.dae` / `.stl` / `.obj`)
  - Gazebo world file (`.world` / `.sdf`)
  - AirMouse drone simulation SDF / URDF (`airmouse_drone.sdf` / `.urdf`)

## 3. Geometry Discrepancies & Corridor Clear-Width Governance

- `airmouse_reference_v2_2.json` represents walls as zero-thickness line segments on `1.0m` grid lines (`15m × 15m`, `225` cells).
- Under finite wall thickness `t` centered on `1.0m` grid edges, clear collision corridor width shrinks to `1.0m - t` (e.g., `t = 0.12m` gives `0.88m < 1.0m` minimum!).
- Therefore, [arena_geometry.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arena_geometry.py) (`compare_arena_geometries`) flags finite wall thickness and V8 missing diffs with `requires_team_approval=true`, preserving approved Blender V8 geometry rather than overwriting it with GCS schematic assumptions.

## 4. Gazebo World, Drone Model & ArduPilot Plugin Compatibility

- `inspect_sdf_model_or_world()` in [arena_geometry.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arena_geometry.py) validates SDF files for visual/collision parity, missing `<uri>` mesh/texture references, non-zero inertial mass, sensor definitions, and Gazebo generation consistency (rejecting mixed Gazebo Classic `libArduPilotPlugin.so` and Modern Gazebo Harmonic `ArduPilotPlugin` JSON interface definitions).
- Drone physical CAD mass, thrust curve, and moments of inertia remain unverified until the approved V8/SDF drone model is placed in the workspace. Simulation values must never be reported as measured bench weight/inertia.

## 5. Coordinate Frame & Landmark Transform Verification

| Frame | Convention | Origin / Notes |
| :--- | :--- | :--- |
| Blender V8 | `+Z Up`, meters | Must export aligned to bottom-left `A1` `(0, 0, 0)` or record explicit offset in `geometry_manifest.json`. |
| Gazebo `world` | ENU (`+X East, +Y North, +Z Up`) | Metric collision/visual geometry aligned with arena manifest landmarks. |
| ArduPilot `LOCAL_POSITION_NED` | NED (`+X North, +Y East, +Z Down`) | Converted to ENU `(E, N, -D)` inside [sitl_telemetry_provider.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/sitl_telemetry_provider.py). |
| ROS 2 (`map`, `odom`, `base_link`) | REP-103 ENU (`+X East, +Y North, +Z Up`) | SLAM computes `map -> odom`; EKF/VO provides `odom -> base_link`. |
| GCS Competition Grid | `A1–O15` (`1m`), `LAUNCH_ZONE` `(0.5, -0.55)`, `OUT_OF_BOUNDS` | Unverified transforms keep `grid_cell="UNVERIFIED"`; OOB poses never clamp into `A1–O15`. |

- **Landmark Enforcement:** `sitl_frame_transform_verified` now defaults to `false` in [config.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/config/config.json), is read-only in the SIMULATION UI checkbox, and requires `>= 2` spatially distinct `landmark_checks` validated via `verify_landmark_transform()` in `POST /api/telemetry/source`.

## 6. GCS Telemetry, Sensor & Reference Map Isolation

- Telemetry flows strictly read-only into `HeadlessSITLTelemetryProvider` (`outbound_tx_count == 0`).
- `EXTERNAL_SITL` remains isolated from `INTERNAL_SIMULATION`, `PHYSICAL_HARDWARE` (`HTTP 403`), and `HISTORICAL_REPLAY`.
- `CompetitionGridAggregator` never marks cells occupied from vehicle pose alone and `COMPETITION` mode blocks reference maze exposure.
- Sensor inventory readiness for Task 31 (ROS 2): `/scan` (2D LiDAR in `slam_params.yaml`), MAVROS `/mavros/local_position/pose`, `/battery_status`, `detection_node` (`/rgb`, `/thermal` MLX90640 `32×24` — hardware sensors remain `UNCONFIRMED`).

## 7. Manual 4-Terminal Startup & Shutdown Procedure (Once External Assets & WSL Ubuntu/Gazebo Are Installed)

1. **Terminal 0 (Windows PowerShell host check outside sandbox):**
   - `wsl -l -v`
2. **Terminal 1 (WSL Ubuntu — Gazebo Sim):**
   - `gz sim -v4 -r <path/to/airmouse_v8_world.sdf>`
3. **Terminal 2 (WSL Ubuntu — ArduPilot SITL with JSON plugin):**
   - `sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --out=udp:<WINDOWS_HOST_OR_127_0_0_1>:14550 --no-mavproxy`
4. **Terminal 3 (Windows `.venv` — Read-Only MAVLink Verification):**
   - `.venv\Scripts\python.exe scripts\verify_sitl_connection.py --connect udpin:127.0.0.1:14550`
5. **Terminal 4 (Windows `.venv` — Web GCS):**
   - `.venv\Scripts\python.exe NIDAR-AIR-Mouse-GCS\main.py --profile SIMULATION --host 127.0.0.1 --port 8080`
6. **Clean Shutdown:** Stop GCS (`Ctrl+C`), stop probe, stop SITL (`Ctrl+C`), stop Gazebo cleanly.

## 8. Remaining Blockers & ROS 2 Team Handoff Requirements

- Provide external `AirMouse_V8` assets (script, geometry JSON, `.blend`, meshes, maze `.world`/`.sdf`, drone `.sdf`) into a workspace directory (`simulation/gazebo/` or `models/`) so geometry diff & SDF checks run against the actual team design.
- Install/verify WSL Ubuntu 22.04 + Gazebo Harmonic (`gz-sim`) + `ardupilot_gazebo` + ArduPilot SITL outside the sandbox and verify MAVProxy UDP telemetry delivery into Windows `14550`.
- Task 31 ROS 2 team handoff: bridge Gazebo LiDAR (`/scan`), IMU, camera, and thermal topics into existing ROS 2 nodes (`slam_node`, `detection_node`, `ros2_bridge`) without altering autonomous navigation logic or competition isolation.

## 9. Automated Verification Results

- `scripts/check_gcs_integration.py`: **24/24 PASSED**
- `scripts/verify_gazebo_sitl_env.py`: `geometry_manifest.ok == true`, `live_gazebo_available == false`, `live_ardupilot_sitl_available == false`
- `tests/test_task30_gazebo_integration.py`: **5/5 PASSED** (manifest/asset/SDF/landmark fixture checks; live Gazebo/SITL runtime kept separate/pending)
- Complete non-PySide6 suite (`pytest NIDAR-AIR-Mouse-GCS/tests --ignore=...` excluding 3 legacy PySide6 files): **163 passed, 0 failed, 1 skipped** (`test_task09_e2e_simulation.py` ArduPilot SITL runtime check) out of `164` collected tests in `68.54s`.
- Legacy PySide6 collection check (`test_safety_manager.py`, `test_simulation_integration.py`, `test_state_machine.py`): **3 collection errors** (`ModuleNotFoundError: No module named 'PySide6'`).

