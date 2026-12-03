# Physical Hardware Integration Review

> **SAFETY NOTICE: NOT FLIGHT-READY**
> Do **not** automatically write flight-controller parameters, arm motors, perform ESC calibration, or initiate flight. Every hardware configuration change requires explicit human review.

## 1. Read-Only Host Diagnostics (Observed)
Executed `python scripts/verify_hardware_sensors.py` and `serial.tools.list_ports.comports()` on the local Windows AMD64 host:
- **Serial COM Ports**: `[]` (no Pixhawk 6C or 433 MHz SiK radio detected on this host)
- **Device Nodes**: `hailo8l_npu=DISCONNECTED`, `mlx90640_i2c_bus=DISCONNECTED`, `pixhawk_6c_usb=DISCONNECTED`, `sik_433mhz_radio=DISCONNECTED`
- **Python Dependencies**: `numpy`, `cv2`, `aiohttp`, `serial`, `pymavlink` `INSTALLED`; `yaml`, `smbus2`, `hailo_platform`, `rclpy` `MISSING` (expected on Windows dev host; installed on Raspberry Pi 5 ARM64 target)
- **Flight Ready**: `false`

## 2. Incremental Hardware Verification Procedure (On Raspberry Pi 5)
1. **Raspberry Pi 5 OS & Dependencies**: Run `./setup.sh` and `python3 scripts/verify_hardware_sensors.py` (read-only).
2. **AI HAT+ (Hailo-8L)**: Run `hailortcli fw-control identify` and verify `/dev/hailo0` + `.hef` model load.
3. **MLX90640 (`32x24`)**: Run `i2cdetect -y 1` and verify `0x33` readout via `mlx90640_thermal_node`.
4. **Pixhawk 6C & PM02**: Connect via USB-C/`TELEM2` (`/dev/ttyACM0`), back up factory parameters in Mission Planner, verify ArduCopter 4.5.x, and check `/mavros/state` + PM02 6S voltage (`~22.2V` nominal).
5. **433 MHz SiK Radio**: Verify ground `/dev/ttyUSB0` <-> air `TELEM1` (`57600` baud) link & GCS WebSocket bridge.
6. **Navigation Sensors**: Verify LiDAR (`/scan`), optical flow, stereo/RGB camera, and rangefinder availability before enabling `HARDWARE` readiness.

## 3. Simulation vs. Hardware Comparison
| Subsystem | Simulation Baseline | Local Hardware Check | Status |
| :--- | :--- | :--- | :--- |
| Raspberry Pi 5 + ROS 2 | Mocked/stubbed (`185 passed`) | Windows host (`rclpy` missing) | **Pending validation** |
| AI HAT+ Hailo-8L | `MockInferenceBackend` / CPU | `/dev/hailo0` `DISCONNECTED` | **Pending validation** |
| MLX90640 Thermal Array | Synthetic `32x24` provider | `/dev/i2c-1` `DISCONNECTED` | **Pending validation** |
| Pixhawk 6C + PM02 | `SimulatedTelemetryProvider` | `COM_PORTS: []` | **Pending validation** |
| 433 MHz SiK Radio | `SimulatedAirsideRFNode` | `/dev/ttyUSB0` `DISCONNECTED` | **Pending validation** |
| Navigation Sensors | Mock `OccupancyGrid` / pose | Unconfirmed / disconnected | **Pending validation** |
| GCS Communication | Localhost HTTP/WS (`SIMULATION`) | Verified in `SIMULATION` | **Verified (Simulation)** |

## 4. Operator-Supervised Bench Checklist (Props Removed)
- [ ] Confirm all propellers are **removed**.
- [ ] Human review of `config/ardupilot_params.param` diff against factory backup.
- [ ] Calibrate PM02 `BATT_VOLT_MULT` & `BATT_AMP_PERVLT`, accelerometer, compass, and T-Motor F55A Pro III ESCs.
- [ ] Verify `MissionManagerNode` blocks `/mission/start` when any required sensor is `DISCONNECTED`.
- [ ] Verify `FailsafeNode` triggers `LOW_BATTERY` and `LINK_LOST` safely.
