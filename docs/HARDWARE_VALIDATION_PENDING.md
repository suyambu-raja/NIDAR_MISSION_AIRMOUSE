# Hardware Validation Pending (**PRE-HARDWARE RELEASE**)

The following items remain **unverified** or **blocked** until physical hardware arrives:
- **Raspberry Pi 5 (8GB) + AI HAT+ (Hailo-8L)**: `/dev/hailo0` detection, `.hef` model compilation & NPU inference latency.
- **MLX90640 (`32x24`)**: `/dev/i2c-1` (`0x33`) live thermal readout and human-vs-background calibration.
- **Holybro Pixhawk 6C + PM02 + T-Motor F55A Pro III ESC**: ArduCopter 4.5.x flashing, `BATT_VOLT_MULT`/`BATT_AMP_PERVLT` calibration, accelerometer/compass/ESC calibration, and `GUIDED_NOGPS` / `RTL` / `LAND` verification.
- **433 MHz SiK Radio**: Physical RF range, packet-loss, and latency testing.
- **Optional Sensors (Unconfirmed)**: LiDAR, RGB camera, stereo camera, optical flow, downward rangefinder, and live ArduPilot SITL (`sim_vehicle.py` / `arducopter` not installed on Windows host).
