# Pixhawk 6C Configuration & Mission Planner Guide

> **STATUS: REVIEW-REQUIRED CANDIDATE — NOT FLIGHT-READY**
> Physical Pixhawk 6C hardware has not arrived. Do **not** flash firmware, write parameters, arm motors, or execute calibration until physical bench validation is completed with propellers removed.

## 1. Firmware Compatibility
- **Target Hardware**: Holybro Pixhawk 6C (`Pixhawk6C` board target)
- **Intended Firmware**: Stable **ArduCopter 4.5.x**
- **Candidate Parameter File**: `config/ardupilot_params.param`

## 2. Verified Baseline vs. Physical Calibration Required
- **Verified Baseline**: `ARMING_CHECK=1`, `SERIAL1_PROTOCOL=2` (`57600` baud for 433 MHz SiK), `SERIAL2_PROTOCOL=2` (`921600` baud for Pi 5 MAVROS), `BATT_MONITOR=4`, `BATT_CAPACITY=10000`, `BATT_LOW_VOLT=20.4`, `BATT_CRT_VOLT=19.8`, `EK3_ENABLE=1`, `EK3_SRC1_POSXY=6`, `EK3_SRC1_VELXY=6`, `VISO_TYPE=1`.
- **Requires Physical Calibration**: `BATT_VOLT_MULT`, `BATT_AMP_PERVLT`, `INS_ACCOFFS_*`, `COMPASS_OFS_*`, `MOT_PWM_TYPE` / DShot ESC calibration, and RC/radio failsafe thresholds.

## 3. Mission Planner Workflow (Future Hardware Integration)
1. **Firmware Installation**: Connect Pixhawk 6C via USB-C -> *Setup -> Install Firmware -> ArduCopter* (stable 4.5.x).
2. **Parameter Backup**: *Config -> Full Parameter List -> Save to File* (store `backup_factory_<date>.param`).
3. **Parameter Comparison**: Use *Compare Params* against `config/ardupilot_params.param` and review every diff.
4. **Approved Parameter Loading**: *Load from File* -> *Write Params* -> reboot Pixhawk 6C.
5. **Configuration Verification**: Confirm `ARMING_CHECK=1`, `BATT_MONITOR=4`, `EK3_ENABLE=1`, and serial rates.

## 4. Checklists (Pre-Flight / Bench, Props Off)
- **Serial**: `TELEM1` -> 433 MHz SiK (`57600` baud); `TELEM2`/USB -> Pi 5 MAVROS (`921600` baud).
- **PM02**: Measure 6S LiPo with multimeter and calibrate `BATT_VOLT_MULT` & `BATT_AMP_PERVLT`.
- **T-Motor F55A Pro III ESC**: Verify DShot/PWM protocol and motor spin direction with **props removed**.
- **GPS-Denied Localization**: Verify `/mavros/vision_pose/pose` or optical flow + rangefinder before `GUIDED` / `GUIDED_NOGPS`.
- **Failsafe**: Verify `FS_GCS_ENABLE=1`, `BATT_FS_LOW_ACT=2` (RTL), `BATT_FS_CRT_ACT=1` (LAND).

## 5. Flight-Mode Compatibility (`mavros_bridge_node.py`)
`SUPPORTED_ARDUPILOT_MODES`: `GUIDED`, `GUIDED_NOGPS`, `LOITER`, `ALT_HOLD`, `STABILIZE`, `LAND`, `RTL`, `BRAKE`, `POSHOLD`.
