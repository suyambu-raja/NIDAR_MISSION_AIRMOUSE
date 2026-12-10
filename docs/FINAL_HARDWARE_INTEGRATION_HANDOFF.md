# NIDAR AirMouse — Final Hardware, Model & Simulator Integration Handoff

> **Safety Gate:** `server.allow_physical_commands` is **`false`**. Physical telemetry, flight commands, motor arming, Pixhawk parameter writes, and RF TX remain **disabled** until bench verification is explicitly completed and authorized.

---

## 1. Authoritative Target Hardware Baseline & Software Interface Status

| Subsystem | Confirmed Spec | Expected Interface / Port | GCS Module / Health Tracking | Verification Status | Remaining Handoff Work |
| --- | --- | --- | --- | --- | --- |
| **Companion Compute & Cooling** | Raspberry Pi 5 8GB RAM + Official Active Cooler | ARM64 Linux, `/sys/class/thermal/thermal_zone0/temp` | `backend/resource_monitor.py`, `hardware_health.py` | `IMPLEMENTED_RUNTIME_UNVERIFIED` | Resolve Ubuntu 22.04 Py3.10 vs RPi OS Bookworm Py3.11; run `prepare_rpi5_env.sh` + `rpi5_preflight_diag.py` on Pi 5 |
| **AI NPU Accelerator** | Raspberry Pi AI HAT+ 13 TOPS (`Hailo-8L`) | PCIe `/dev/hailo0`, `hailo-all` / `hailo_platform` | `HailoInferenceBackend` (`detection_node`), `hardware_health.py` | `BLOCKED_BY_DEPENDENCY` | Install `hailo-all`; provide/compile `--hw-arch hailo8l` `yolov8n.hef` (`640x640` INT8); bench-test FPS & mAP |
| **Thermal Array** | `MLX90640` `32x24` pixels | Linux `/dev/i2c-1`, `0x33` @ `8 Hz` (`smbus2`, Blinka) | `MLX90640Processor`, `ingest_hardware_thermal()`, `confirmed_human=False` | `IMPLEMENTED_MOCK_VERIFIED` | Physical `sudo i2cdetect -y 1`, thermal matrix calibration & noise validation on target Linux |
| **Flight Controller** | Holybro Pixhawk 6C (ArduPilot) | USB `/dev/ttyACM0` @ `921600` / MAVROS | `HeadlessSITLTelemetryProvider` (UDP), `config/ardupilot_params.param` | `IMPLEMENTED_MOCK_VERIFIED` | Resolve direct MAVLink vs `mavros_bridge` serial ownership; live bench telemetry verification |
| **Power & Propulsion** | `PM02` + `T-Motor F55A Pro III` (`DShot600`) + `T-Motor F90 2806.5 KV1300` + `6S 10000mAh LiPo` | MAVLink `SYS_STATUS`/`BATTERY_STATUS` (`25.2V/22.2V/21.3V/20.4V`) | `config.hardware.power`, `failsafe` & `health_registry` | `IMPLEMENTED_AND_TESTED` | Bench voltage/current PM02 calibration & restrained thrust test |
| **Telemetry Radio** | 433 MHz `100 mW` SiK Radio Kit | Win `COMx` / Linux `/dev/ttyUSB0` @ `57600`, `$N1` codec / MAVLink | `PhysicalSerialTransport`, `CompactRFCodec`, `CommandAckTracker` | `IMPLEMENTED_MOCK_VERIFIED` | Decide MAVLink vs custom `$N1` muxing, build missing RPi air-side RF daemon, live 2-radio range test |
| **Live Video Transport** | Dedicated local RF / Wi-Fi / companion IP (NOT SiK 433 MHz) | WebSocket / companion link (`camera_frame`) | `camera_view.js`, `ros2_contract.py` (`cv2.imdecode`), `video_timeout_seconds` | `IMPLEMENTED_MOCK_VERIFIED` | Approve non-SiK physical video hardware & test live bitrate/latency in covered maze |
| **Optional Sensors (Unconfirmed)** | 2D LiDAR, RGB Cam, Stereo Depth, Optical Flow, Downward Rangefinder | `UNCONFIRMED`, `enabled: false` (`config.json`) | `OptionalSensorsConfig` (`hardware_health.py`) | `DEFERRED` | Confirm physical sensors installed, wire drivers, update `config.json` with validated evidence |

---

## 2. AI Model Handoff Checklist (`verify_model_artifacts.py`)
- Current state: **0** `.pt` / `.onnx` / `.hef` model weights exist in workspace (`hef_ready_for_hailo8l: false`).
- Required steps for AI / Vision team:
  1. Export trained/COCO weights (`opset=11`, `imgsz=640`, static batch=1) or pull official Raspberry Pi `hailo-models` (`yolov8n_h8l.hef`).
  2. Never assume generic `hailo8` binaries work on **Hailo-8L** — compile strictly with `--hw-arch hailo8l` (`scripts/convert_yolov8_to_hailo_hef.sh`) using `64–128` calibration frames matching indoor lighting/altitude.
  3. Record SHA-256 and validate metadata read-only with:
     ```bash
     python deployment/models/verify_model_artifacts.py --model-path models/hailo8l/yolov8n.hef --expected-format hef
     ```

---

## 3. Blender V8 & Gazebo / ArduPilot SITL Handoff Checklist
- Existing workspace geometry governance: [geometry_manifest.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/geometry_manifest.json), [airmouse_reference_v2_2.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/airmouse_reference_v2_2.json) (schematic zero-thickness centerlines).
- Missing external assets (`MISSING_IN_WORKSPACE` — do not fabricate): `AirMouse_V8_Plane_Wall_Conversion*.py`, `AirMouse_V8_Plane_Final_Geometry*.json`, `.blend`, maze meshes (`.dae`/`.stl`), Gazebo maze `.world`/`.sdf`, and drone `.sdf`/`.urdf`.
- Simulator bringup checks (when WSL Ubuntu 22.04 + Gazebo Harmonic + `ardupilot_gazebo` + ArduPilot SITL are installed externally):
  1. Verify V8 finite-thickness walls keep corridor collision gap `>= 1.0m`.
  2. Supply `>= 2` landmark transform checks to `POST /api/telemetry/source` before setting `sitl_frame_transform_verified=true`.
  3. Verify `scripts/verify_sitl_connection.py` + `test_task09_e2e_simulation.py` (currently explicitly skipped until live SITL runs).
