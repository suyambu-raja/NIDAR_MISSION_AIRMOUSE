# NIDAR AirMouse — Final Testing & Acceptance Checklist

## 1. Automated Verification Commands (Windows `.venv`)

```powershell
# 1. Start local GCS cleanly in SIMULATION mode (http://127.0.0.1:8080)
.\scripts\start_nidar_gcs.ps1

# 2. Integration checker (24/24 expected)
.\.venv\Scripts\python.exe scripts\check_gcs_integration.py

# 3. Complete non-PySide6 regression suite (188+ passed, 1 explicit SITL skip)
.\.venv\Scripts\python.exe -m pytest NIDAR-AIR-Mouse-GCS/tests --ignore=NIDAR-AIR-Mouse-GCS/tests/test_safety_manager.py --ignore=NIDAR-AIR-Mouse-GCS/tests/test_simulation_integration.py --ignore=NIDAR-AIR-Mouse-GCS/tests/test_state_machine.py -q

# 4. Separate legacy PySide6 collection check (expected 3 ModuleNotFoundError in web venv)
.\.venv\Scripts\python.exe -m pytest NIDAR-AIR-Mouse-GCS/tests/test_safety_manager.py NIDAR-AIR-Mouse-GCS/tests/test_simulation_integration.py NIDAR-AIR-Mouse-GCS/tests/test_state_machine.py --collect-only -q

# 5. JavaScript syntax verification (all 11 JS modules)
foreach ($f in (Get-ChildItem NIDAR-AIR-Mouse-GCS\frontend\js\*.js)) { node --check $f.FullName }

# 6. Read-only diagnostics & model validation
.\.venv\Scripts\python.exe deployment\models\verify_model_artifacts.py
.\.venv\Scripts\python.exe deployment\diagnostics\rpi5_preflight_diag.py

# 7. Endurance benchmarks (Stage A 60s completed; Stages B/C/D pending)
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage B --ws-clients 2 --source MOCK_ROS_INTERFACE --fault-schedule basic --sample-interval 10 --seed 33
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage C --ws-clients 5 --source MOCK_ROS_INTERFACE --fault-schedule full --sample-interval 15 --seed 33
.\.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage D --ws-clients 2 --source EXTERNAL_SITL --fault-schedule full --sample-interval 15 --seed 33
```

---

## 2. Manual Browser & Hardware Acceptance Checklists

### A. Interactive Desktop Browser UI Checklist (Pending Live Click-Through)
- [ ] Open `http://127.0.0.1:8080` in Chrome/Edge with DevTools console clean (`0` JS exceptions).
- [ ] Switch cleanly across **DATA**, **PLAN**, **CALIBRATE**, **CONFIG**, **SIMULATION**, and **HELP** pages and test browser reload / direct routes.
- [ ] On **DATA**: confirm artificial horizon/gauges, indoor `1m` (`A1–O15`) & `0.05m` occupancy canvas pan/zoom, live/simulated `camera_status` (`SIM` / `STALE` / `NO_LIVE_FRAME`), survivor cards, mission history pagination, report modal, and historical replay timeline (`0.5x–8x`, Return to Live).
- [ ] On **PLAN**: verify waypoint table sync, `Add Above`/`Add Below`/canvas drag, plan validation (`max 200` waypoints), and disabled physical upload while disconnected.
- [ ] On **CALIBRATE / CONFIG / SIMULATION**: verify 6-axis accel/compass simulated labelling, `Write Params` hardware disabled lock, read-only SITL transform verification gate, and `COMPETITION` mode lock hiding training reference maze.

### B. Target Hardware & Simulator Acceptance Checklist (Pending External Setup)
- [ ] Resolve Raspberry Pi 5 OS (`Ubuntu 22.04 Py3.10` vs `RPi OS Bookworm Py3.11`), stage `arm64` + `win_amd64` wheels, and run `install_windows_offline.ps1` / `prepare_rpi5_env.sh`.
- [ ] Compile/obtain valid `--hw-arch hailo8l` `yolov8n.hef` and verify on `/dev/hailo0` (`hailortcli fw-control identify`).
- [ ] Verify MLX90640 `0x33` on `/dev/i2c-1`, Pixhawk 6C telemetry, 433 MHz SiK RF air-side daemon + range test, and dedicated non-SiK live video transport.
- [ ] Measure physical aircraft AUW (`<= 10.0 kg`) and inspect propeller guards before clearing `measured_auw_kg` / `propeller_guards_verified` in config.
