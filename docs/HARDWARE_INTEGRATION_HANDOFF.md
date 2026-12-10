# Hardware & ROS Team Integration Handoff

## 1. Unconfirmed Communication & Sensor Topology
All physical hardware interfaces remain **UNVERIFIED** without bench testing.

### Ground-Station Laptop Responsibilities
- Runs Web GCS (`NIDAR-AIR-Mouse-GCS/main.py`) on `127.0.0.1:8080`.
- Owns `GroundSerialToWebSocketBridge` (`COMx` on Windows / `/dev/ttyUSB0` on Linux @ `57600` baud) and `CommandAckTracker`.
- Persists SQLite mission logs (`schema v3`), survivor observations, occupancy maps, health/comm records, and exports.

### Raspberry Pi 5 (8GB ARM64) Onboard Responsibilities
- Connects to Holybro Pixhawk 6C via USB/UART (`/dev/ttyACM0` @ `921600` baud) running ArduPilot + MAVROS (`src/backend/mavros_bridge`).
- Reads `MLX90640` thermal matrix over `/dev/i2c-1` (`0x33`, `8 Hz`, candidate-only `confirmed_human=False`).
- Runs `HailoInferenceBackend` on `/dev/hailo0` (`yolov8n.hef` pending staging/compilation) + `tracker_node` + `fusion_node`.

### Holybro Pixhawk 6C + PM02 + ESC Responsibilities
- Executes `GUIDED_NOGPS` setpoints (`mavros_bridge`), battery/voltage monitoring (`PM02`, 6S `21.3V` warn / `20.4V` crit), and `T-Motor F55A Pro III` (`DShot600` protocol; PWM endpoint calibration disabled).

## 2. Protocol Ownership & SiK Serial Link Contract (`$N1` vs. MAVLink)
- **Serial Port Conflict Warning:** Custom `$N1|seq|type|payload*crc\n` telemetry frames (`CompactRFCodec`) and binary MAVLink v1/v2 packets **must NOT** blindly share the same raw serial port (`ReadOnlyAirsideTelemetryAdapter.topology_summary()["shared_port_allowed"] == False`).
- **Required ROS / Hardware Decision:** Confirm either:
  1. Companion Pi 5 owns `/dev/ttyUSB0` via an air-side `$N1` broker wrapping `ReadOnlyAirsideTelemetryAdapter` (`backend/sik_rf_link.py`), OR
  2. Pixhawk `TELEM1` owns the SiK radio for raw MAVLink-only telemetry (`MAVLINK_PASSIVE_READONLY`), without mixing `$N1` frames on the same UART.
- **Missing Air-Side Daemon:** `ReadOnlyAirsideTelemetryAdapter` is implemented as a validated read-only framing helper in Python (`backend/sik_rf_link.py`), but an executable standalone Raspberry Pi systemd/ROS air-side SiK telemetry relay daemon is pending final topology sign-off.
- **Safety Lock:** Physical flight, parameter write, motor test, and PWM ESC calibration commands remain **disabled** until bench validation and explicit configuration sign-off.

## 3. Unresolved Coordinate & Grid Discrepancy
- **Unresolved Discrepancy:** Active GCS map & grid manager use a `20m × 20m` arena with `2.5m` grid cells (`A1–H8`), whereas onboard ROS 2 `corridor_classifier` uses `1.0m` cells. Coordinate frame (`frame="map"`) and `grid_discrepancy_note` are preserved explicitly in configs, mission exports, and replay views until mission-level rules confirm one authoritative resolution.
