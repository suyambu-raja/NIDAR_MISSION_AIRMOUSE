# NIDAR GCS Final Testing & Interactive Browser Checklist

## 1. Automated Verification Commands (Windows Dev `.venv`)
```powershell
$env:PYTHONPATH = "c:\Users\jragh\NIDAR_MISSION_AIRMOUSE\NIDAR-AIR-Mouse-GCS;c:\Users\jragh\NIDAR_MISSION_AIRMOUSE\src\backend"
.\.venv\Scripts\python.exe scripts\check_gcs_integration.py
.\.venv\Scripts\python.exe -m pytest NIDAR-AIR-Mouse-GCS\tests\ --ignore=NIDAR-AIR-Mouse-GCS\tests\test_safety_manager.py --ignore=NIDAR-AIR-Mouse-GCS\tests\test_simulation_integration.py --ignore=NIDAR-AIR-Mouse-GCS\tests\test_state_machine.py -rs
```

## 2. Manual Desktop Browser Verification Checklist (`http://127.0.0.1:8080`)
Launch `.\scripts\start_nidar_gcs.ps1` and verify with Browser DevTools (`F12`) open:
- [ ] **Offline & Console Cleanliness:** Console shows `0` uncaught errors; Network tab shows `0` external CDN/font/tile requests.
- [ ] **Direct Routing & Refresh:** Direct load & browser refresh succeed (`HTTP 200`) on `/data`, `/plan`, `/calibrate`, `/config`, `/simulation`, `/help`.
- [ ] **WebSocket Reconnect:** Restart backend and verify `GCSWebSocketClient` automatically reconnects and repopulates health/telemetry.
- [ ] **DATA View & PreFlight:** Verify telemetry HUD, dual simulated cameras, `SIMULATED` badges, `PHYSICAL: UNVERIFIED` readiness banner, and failsafe list.
- [ ] **Survivor Cards & Map Markers:** Spawn simulated survivor on `/simulation`, confirm survivor card renders with `SIMULATION` label and clicking card pans map cleanly without duplicate cards/markers.
- [ ] **PLAN View:** Verify indoor metric occupancy grid (`frame="map"`, `2.5m` sectors), add/edit/drag/delete waypoints, Auto Survey Grid (`<= 200` waypoints), occupied-cell validation, and JSON `.waypoints` import/export.
- [ ] **CALIBRATE View:** Step through simulated Accelerometer/Compass/RC calibration UI, test cancel/error recovery, and confirm **ESC DShot600 PWM calibration** displays locked incompatibility notice.
- [ ] **CONFIG View:** Verify 6S (`10000mAh`) + Pixhawk 6C + Raspberry Pi 5 baseline values match `config.json`, test draft validation errors, and confirm `Write Params` hardware write remains disabled.
- [ ] **History, Exports & Replay:** Open `DATA -> History`, filter/search recorded mission, export `JSON`/`CSV`/`Map`/`Printable Report`, click **Replay**, test `Play`/`Pause`/`Stop`/`Restart`/`-5s`/`+5s`/`Prev Evt`/`Next Evt`/`0.5x–8x`/`Smooth Pose`, and click **Return to Live GCS** verifying live telemetry resumes cleanly.

## 3. Target Hardware Bench Checks (Pending Physical Hardware Arrival)
- [ ] Run `python3 deployment/diagnostics/rpi5_preflight_diag.py` on Raspberry Pi 5 (`aarch64`).
- [ ] Verify Hailo-8L (`hailortcli fw-control identify`) + `.hef` model latency measurements.
- [ ] Verify MLX90640 (`i2cdetect -y 1` -> `0x33`) calibrated thermal range & false-positive rejection.
- [ ] Verify Holybro Pixhawk 6C + PM02 6S telemetry & 433 MHz SiK RF link range/loss without propellers installed.
- [ ] Run `test_task09_e2e_simulation.py::test_ardupilot_sitl_live_mission_validation` in Linux/WSL SITL environment.
- [ ] Complete >= 10-minute (`600s+`) continuous endurance test on target hardware.
