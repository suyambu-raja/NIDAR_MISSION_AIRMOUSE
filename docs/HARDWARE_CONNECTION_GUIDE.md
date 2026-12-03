# Hardware Connection Guide (**PRE-HARDWARE RELEASE**)

> **WARNING**: Do not power ESCs or Pixhawk 6C with propellers installed.

| Component | Interface / Port | Parameters |
| :--- | :--- | :--- |
| Raspberry Pi AI HAT+ (Hailo-8L) | PCIe / `/dev/hailo0` | `hailort` driver + `.hef` model |
| MLX90640 Thermal Array | I2C Bus 1 (`/dev/i2c-1`) | Address `0x33`, `3.3V`, `SDA`, `SCL`, `GND` |
| Holybro Pixhawk 6C | USB-C / `TELEM2` (`/dev/ttyACM0`) | MAVROS `921600` baud |
| 433 MHz 100mW SiK Radio | `TELEM1` / Ground `/dev/ttyUSB0` | `57600` baud, antenna attached |
| PM02 Power Module | Pixhawk `POWER1` | 6S `22.2V` nominal (`20.4V` low, `19.8V` crit) |
| T-Motor F55A Pro III 4-in-1 ESC | Pixhawk `MAIN OUT 1-4` | Props-off calibration required |
