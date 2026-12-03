# Propeller-Removed Bench Test Checklist (**PRE-HARDWARE RELEASE**)

- [ ] **Props Removed**: Confirm all 4 propellers are physically removed.
- [ ] **Power Check**: Verify 6S LiPo polarity and PM02 voltage with a multimeter.
- [ ] **Pi 5 Sensor Check**: Run `python3 scripts/verify_hardware_sensors.py` -> `/dev/hailo0`, `/dev/i2c-1`, `/dev/ttyACM0`, `/dev/ttyUSB0` `PRESENT`.
- [ ] **Pixhawk Backup**: Save factory parameters in Mission Planner before loading `config/ardupilot_params.param`.
- [ ] **Calibrations**: Perform accelerometer, compass, PM02 voltage/current, and ESC calibration.
- [ ] **Failsafe Check**: Verify `LOW_BATTERY` (`< 20.4V`) and `LINK_LOST` (`> 3.0s`) triggers without arming motors.
- [ ] **Diagnostics**: Run `python3 scripts/collect_diagnostics.py` and archive logs.
