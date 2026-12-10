# NIDAR AirMouse — Final ROS 2 Team GCS Interface Contract Handoff (`nidar.ros2.v1`)

- **GCS Adapter Modules (Unmodified `src/backend/`):** `NIDAR-AIR-Mouse-GCS/communication/ros2_contract.py`, `ros2_integration_manager.py`, `ros2_bridge.py`
- **Transport Mode:** Headless HTTP/JSON batch ingestion (`POST /api/ros/ingest`, <= 200 messages/call, <= 1.5 MB/body) or native `rclpy` node (`ROS2BridgeNode` on Pi 5).

---

## 1. Audited ROS 2 Topic -> GCS Contract Mapping (`13` Streams)

| ROS 2 Topic (`src/backend/`) | ROS 2 Message Type | Owning Node | GCS `message_type` | Required `coord_frame` | Notes & Safety Rules |
| --- | --- | --- | --- | --- | --- |
| `/drone_pose`, `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | `slam_node` / `mavros` | `drone_pose` | `map` \| `odom` | Rejected (`409 COMPETING_STREAM_OWNER`) when `EXTERNAL_SITL` owns FCU |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | `mavros` | `odometry` | `map` \| `odom` | Rejected (`409`) when `EXTERNAL_SITL` owns FCU |
| `/map`, `/grid_map_overlay` | `nav_msgs/OccupancyGrid` | `slam_node` / `grid_mapper` | `occupancy_grid` | `map` | Supports `0.05m` (`<=300x300+` via NumPy vectorization) & `1.0m`; keeps `-1` unknown |
| `/confirmed_survivors`, `/survivor_grid_locations`, `/thermal_detections` | `nidar_msgs/SurvivorArray` / `GridArray` | `fusion_node` / `grid_mapper` / `mlx90640_thermal_node` | `survivor_observation` | `map` | Preserves onboard IDs (`S01..S06`, `Txx`); thermal-only forced `confirmed_human=False` |
| `/map_regions`, `/space_classification` | `std_msgs/String` / `SpaceClassification` | `corridor_classifier_node` | `room_corridor_classification` | `map` | Topology regions (`corridor`, `room`, `junction`) |
| `/mission_status`, `/exploration_status` | `nidar_msgs/MissionStatus` / JSON | `mission_manager` / `exploration` | `mission_status` | `map` | Takeoff/autonomous exit transitions require explicit event flags |
| `/sensor_health`, `/thermal/health` | `std_msgs/String` (JSON) | `mission_manager` / `mlx90640` | `sensor_health` | `base_link` \| `mlx90640_optical_frame` | Feeds `HardwareHealthRegistry` (`STALE` timeout guarded) |
| `/mavros_bridge/state` | `std_msgs/String` (JSON) | `mavros_bridge` | `comm_status` | `base_link` | Rejected (`409`) when `EXTERNAL_SITL` owns FCU |
| `/camera/rgb/image_raw` metadata | JSON metadata | Camera Driver | `camera_metadata` | `camera_link` | Metadata only; never refreshes video frame freshness (`NO_LIVE_FRAME`/`STALE`) |
| `/camera/rgb/image_raw` encoded frame | Base64 JPEG/PNG | Camera Driver | `camera_frame` | `camera_link` \| `mlx90640_optical_frame` | Decoded via `cv2.imdecode` (`1..4096px`); `rf_transmission_allowed=false` |
| `/thermal/temperature_grid` | `std_msgs/String` (JSON) | `mlx90640_thermal_node` | `thermal_observation` | `mlx90640_optical_frame` | Strictly `24x32` float matrix + candidate coords |
| `/detection/status`, `/fusion_status` | `std_msgs/String` (JSON) | `detection_node` / `fusion_node` | `ai_inference_health` | `base_link` | Reports backend (`hailo`/`cpu`/`mock`), FPS, HEF status |
| `/failsafe/status`, `/failsafe/planned_path` | JSON / `nav_msgs/Path` | `failsafe_node` | `failsafe_event` | `map` | High-priority safety queue delivery |

---

## 2. Envelope Security & Replay Contract
- **Mandatory Envelope Fields:** `schema_version="nidar.ros2.v1"`, `message_type`, `source_id`, `operating_profile` (`SIMULATION` or `HARDWARE`), `seq` (strictly monotonic per `(source_id, message_type, session_key)`), `original_timestamp`, `coord_frame`, `payload`, optional `mission_id` (must match active mission if set).
- **Anti-Replay Session Reset:** Setting `session_reset=true` requires `original_timestamp` strictly advancing (or advancing past exact prior `(seq, ts)`) and logs `ROS_SESSION_RESET`.
- **Multi-Stream Coexistence (`EXTERNAL_SITL` + `auxiliary_ros_mapping=true`):** Permitted in `SIMULATION` mode so MAVLink SITL drives `fcu_telemetry` while ROS streams feed `occupancy_map`, `survivor_observations`, `camera_video`, and `thermal_observation` with zero pose conflict.

## 3. Verification Fixture for ROS Developers
Test any ROS bridge payload generator against `GCSServer` without hardware or `rclpy` via `simulation/mock_ros_fixture.py` and `POST /api/ros/ingest`, inspecting live routing on `GET /api/ros/status` (`stream_ownership` + rejection counts).
