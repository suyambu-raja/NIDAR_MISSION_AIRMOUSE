# First Hardware Connection & Bench Validation Checklist

> **WARNING: SYSTEM IS NOT FLIGHT-READY**
> Do **not** mark the vehicle as flight-ready until every hardware, safety, and props-off bench check below is completed and signed off.

## 1. Pre-Power Checks (Props Removed)
- [ ] Confirm all propellers are **removed** before powering ESCs or Pixhawk 6C.
- [ ] Verify 6S 10000mAh LiPo voltage (nominal `22.2V`, critical `20.4V`) and PM02 power module polarity.
- [ ] Verify Raspberry Pi 5 (8GB) + AI HAT+ (Hailo-8L, 13 TOPS) seating and active cooling.
- [ ] Verify MLX90640 (`32x24`) I2C wiring (`SDA`, `SCL`, `3.3V`, `GND`) on I2C bus `1` (`0x33`).
- [ ] Verify 433 MHz 100mW SiK telemetry radio antenna is attached before powering radio.

## 2. Raspberry Pi 5 OS & ROS 2 Verification
- [ ] Run `python3 scripts/verify_hardware_sensors.py` and confirm `/dev/hailo0`, `/dev/i2c-1`, `/dev/ttyACM0`, and `/dev/ttyUSB0` are `PRESENT`.
- [ ] Verify `NIDAR_PROFILE=HARDWARE` is set in `.env` before production launch.
- [ ] Verify `hailortcli fw-control identify` detects the Hailo-8L NPU and `.hef` model artifact path is valid.

## 3. Sensor & Telemetry Bench Verification
- [ ] Verify Pixhawk 6C MAVROS heartbeat on `/mavros/state` and PM02 battery telemetry on `/battery_status`.
- [ ] Verify MLX90640 thermal matrix publishing on `/thermal_detections` and heatmap rendering on the GCS.
- [ ] Verify 433 MHz SiK radio serial-to-WebSocket bridge and command acknowledgement/timeout handling.
- [ ] Verify localization & obstacle-detection sensors (LiDAR / optical flow / rangefinder / stereo camera) are confirmed before enabling autonomous flight.

## 4. Safety & Failsafe Bench Verification (Props Off)
- [ ] Verify GCS `HARDWARE` mode blocks simulation data injection.
- [ ] Verify `MissionManagerNode` blocks `/mission/start` if any required localization or obstacle sensor is `DISCONNECTED` or `UNVERIFIED`.
- [ ] Verify `FailsafeNode` triggers `LOW_BATTERY` (`< 20.4V` or `< critical %`) and `LINK_LOST` (`> 3.0s`).
- [ ] Collect diagnostic bundle with `python3 scripts/collect_diagnostics.py`.
