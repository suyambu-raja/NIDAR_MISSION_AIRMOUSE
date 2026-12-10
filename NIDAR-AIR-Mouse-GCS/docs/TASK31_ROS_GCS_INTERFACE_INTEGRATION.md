# Task 31 — NIDAR AirMouse GCS-Side ROS 2 Interface Integration & Contract

**Document Version:** 1.0  
**Project:** NIDAR 2026–27 Problem Statement 2 (AirMouse) — Team HANTRAMANAV  
**Rulebook Baseline:** `NIDAR-26-27-Rulebook-Ver_2_2.pdf`  
**Contract Schema Version:** `nidar.ros2.v1`

---

## 1. Read-Only ROS 2 Package Audit (`src/backend/`)

All existing ROS 2 packages under `src/backend/` remain **unmodified**. The GCS-side integration aligns strictly with the actual topic names, frames, and message structures verified in `src/backend/`:

| Topic | Message Type | Owner Node | Frame | GCS Target Contract |
| :--- | :--- | :--- | :--- | :--- |
| `/drone_pose` | `geometry_msgs/PoseStamped` | `slam_node` | `map` | `drone_pose` |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | `mavros` | `map` | `drone_pose` |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | `mavros` | `map\|odom` | `odometry` |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_node` | `map` (`0.05m`) | `occupancy_grid` |
| `/grid_map_overlay` | `nav_msgs/OccupancyGrid` | `grid_mapper_node` | `map` (`1.0m`) | `occupancy_grid` |
| `/confirmed_survivors` | `nidar_msgs/SurvivorArray` | `fusion_node` | `map` | `survivor_observation` |
| `/survivor_grid_locations` | `nidar_msgs/SurvivorGridArray` | `grid_mapper_node` | `map` | `survivor_observation` |
| `/thermal_detections` | `nidar_msgs/SurvivorArray` | `mlx90640_thermal_node` | `map` (`is_confirmed=false`) | `survivor_observation` |
| `/map_regions` | `std_msgs/String` (JSON) | `corridor_classifier_node` | `map` | `room_corridor_classification` |
| `/space_classification` | `nidar_msgs/SpaceClassification` | `corridor_classifier_node` | `map` | `room_corridor_classification` |
| `/mission_status` | `nidar_msgs/MissionStatus` | `mission_manager_node` | `map` | `mission_status` |
| `/mission_manager/state` | `std_msgs/String` (JSON) | `mission_manager_node` | `map` | `mission_status` |
| `/exploration_status` | `std_msgs/String` (JSON) | `exploration_node` | `map` | `mission_status` |
| `/sensor_health` | `std_msgs/String` (JSON) | `mission_manager_node` | `base_link` | `sensor_health` |
| `/thermal/health` | `std_msgs/String` (JSON) | `mlx90640_thermal_node` | `mlx90640_optical_frame` | `sensor_health` |
| `/mavros_bridge/state` | `std_msgs/String` (JSON) | `mavros_bridge_node` | `base_link` | `comm_status` |
| `/detection/status` | `std_msgs/String` (JSON) | `detection_node` | `base_link` | `ai_inference_health` |
| `/fusion_status` | `std_msgs/String` (JSON) | `fusion_node` | `base_link` | `ai_inference_health` |
| `/thermal/temperature_grid` | `std_msgs/String` (JSON) | `mlx90640_thermal_node` | `mlx90640_optical_frame` | `thermal_observation` |
| `/failsafe/status` | `std_msgs/String` (JSON) | `failsafe_node` | `map` | `failsafe_event` |
| `/failsafe/planned_path` | `nav_msgs/Path` | `failsafe_node` | `map` | `failsafe_event` |
| `/camera/image_raw`, `/camera/rgb/image_raw` | `sensor_msgs/Image` | Camera Driver | `camera_link` | `camera_metadata` / `camera_frame` (SiK RF excluded) |
| `/thermal/image_raw` | `sensor_msgs/Image` | `mlx90640_thermal_node` | `mlx90640_optical_frame` | `camera_metadata` / `camera_frame` (SiK RF excluded) |

---

## 2. Centralized Headless Adapter (`rclpy`-Free)

- [ros2_contract.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py) defines `ROS_CONTRACT_SCHEMA_VERSION = "nidar.ros2.v1"`, per-type allowed frames, unit quaternion checks, bounded map dimensions (`<= 2000 x 2000`, `<= 1,000,000` cells), bounded camera frames (`<= 350,000` Base64 chars), finite numeric checks, sequence monotonicity, and stale-age rejection.
- [ros2_integration_manager.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_integration_manager.py) provides `ROS2IntegrationManager.ingest_ros_envelope(...)`, working identically on Windows Python 3.13 without `rclpy` (for `MOCK_ROS_INTERFACE` / HTTP test fixtures) and on Ubuntu/Raspberry Pi 5 with `rclpy` + [ros2_bridge.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/ros2_bridge.py).

---

## 3. Standard Envelope Schema & Examples

Every GCS-side ROS contract envelope retains:
- `schema_version`: `"nidar.ros2.v1"`
- `message_type`: one of `drone_pose`, `odometry`, `occupancy_grid`, `survivor_observation`, `room_corridor_classification`, `mission_status`, `sensor_health`, `comm_status`, `camera_metadata`, `camera_frame`, `thermal_observation`, `ai_inference_health`, `failsafe_event`
- `source_id`: non-empty publisher identifier (e.g., `"mock_ros_fixture"`, `"slam_node"`)
- `operating_profile`: `"SIMULATION"` or `"HARDWARE"`
- `mission_id`: optional active mission UUID/slug
- `seq`: non-negative strictly increasing integer per `(source_id, message_type)`
- `original_timestamp`, `receive_timestamp`: positive finite Unix epoch timestamps
- `coord_frame`: verified frame identifier matching `message_type`
- `payload`: message-specific dictionary

### Example Payloads

#### A. `/drone_pose` (`drone_pose`)
```json
{
  "schema_version": "nidar.ros2.v1",
  "message_type": "drone_pose",
  "source_id": "slam_node",
  "operating_profile": "SIMULATION",
  "seq": 12,
  "original_timestamp": 1700000000.1,
  "coord_frame": "map",
  "is_mock": true,
  "payload": {
    "position": {"x": 2.5, "y": 3.2, "z": 1.2},
    "orientation": {"x": 0.0, "y": 0.0, "z": 0.707107, "w": 0.707107},
    "velocity": 0.65,
    "confidence": 0.94
  }
}
```

#### B. `/map` (`occupancy_grid`)
- Keeps `0.05m` SLAM grid separate from the `1.0m` `CompetitionGridAggregator` (`A1–O15`), preserves unseen `-1` values, and rejects out-of-order `map_revision` / timestamps.
```json
{
  "schema_version": "nidar.ros2.v1",
  "message_type": "occupancy_grid",
  "source_id": "slam_node",
  "operating_profile": "SIMULATION",
  "seq": 3,
  "original_timestamp": 1700000000.2,
  "coord_frame": "map",
  "is_mock": true,
  "payload": {
    "width": 80,
    "height": 80,
    "resolution": 0.05,
    "origin_x": 0.0,
    "origin_y": 0.0,
    "map_revision": 1,
    "data": [-1, 0, 100]
  }
}
```

#### C. `/map_regions` (`room_corridor_classification`)
- Supports `ROOM`, `CORRIDOR`, `JUNCTION`, `OPENING`, `ENTRY_EXIT`, `OBSTACLE`, `UNKNOWN` (normalizing ROS `unclassified` -> `UNKNOWN`).

#### D. `/confirmed_survivors` & `/thermal_detections` (`survivor_observation`)
- Routed exclusively through `SurvivorEngine.ingest_observation(...)`. Preserves onboard `survivor_id`, merges duplicate reports, and keeps thermal-only detections (`thermal`, `MLX90640`) unconfirmed.

---

## 4. Operating Profile & Data Source Separation

| Data Source | Allowed Profile | Outbound Flight TX | Mock HW Verification | Automatic Fallback |
| :--- | :--- | :--- | :--- | :--- |
| `INTERNAL_SIMULATION` | `SIMULATION` only | Virtual SiK only | Never | N/A |
| `EXTERNAL_SITL` | `SIMULATION` only | Disabled (Read-Only) | Never | None |
| `MOCK_ROS_INTERFACE` | `SIMULATION` only | Disabled (Read-Only) | Never (`physical_ready=False`) | None |
| `PHYSICAL_HARDWARE` | `HARDWARE` only | Guarded (`allow_physical_commands=false`) | Requires validated hardware | None |
| `HISTORICAL_REPLAY` | Read-Only View | Completely Blocked | Never | N/A |

- Switching sources via `POST /api/telemetry/source` is blocked (`HTTP 409`) during locked `COMPETITION` missions and clears stale prior telemetry, maps, region classifications, and ROS counters.
- `POST /api/ros/ingest`, `GET /api/ros/status`, and `GET /api/ros/contract` enforce server origin validation (`HTTP 403`) and bearer token authorization (`HTTP 401`) when configured.
- Camera frames (`camera_frame` / `camera_metadata`) carry `rf_transmission_allowed: false` and never enter `SiK` radio queues.

---

## 5. Local Deterministic Mock Verification (Windows)

- Fixture generator: [mock_ros_fixture.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/mock_ros_fixture.py) (`DeterministicMockROSFixture`, `make_corrupted_envelopes`)
- Regression & 15-step E2E test suite: [test_task31_ros_gcs_interface.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/tests/test_task31_ros_gcs_interface.py)

```powershell
.\.venv\Scripts\python.exe -m pytest NIDAR-AIR-Mouse-GCS\tests\test_task31_ros_gcs_interface.py NIDAR-AIR-Mouse-GCS\tests\test_ros2_integration.py -v
```
