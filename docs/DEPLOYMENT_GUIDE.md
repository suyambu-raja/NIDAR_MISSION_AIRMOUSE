# Deployment Guide (**PRE-HARDWARE RELEASE**)

## 1. Raspberry Pi 5 Autonomy Software
1. Transfer `airmouse_autonomy.zip` via USB or `scp airmouse_autonomy.zip pi@<PI_IP>:~/`.
2. Extract: `unzip airmouse_autonomy.zip -d ~/nidar_airmouse && cd ~/nidar_airmouse`.
3. Install (requires initial internet): `chmod +x setup.sh scripts/*.sh && ./setup.sh`.
4. Offline simulation run: `NIDAR_PROFILE=SIMULATION ./scripts/start_nidar_ros2.sh`.
5. Emergency stop: `./scripts/stop_nidar_ros2.sh`.

## 2. Pixhawk 6C Firmware & Parameters
- Use Mission Planner with `config/ardupilot_params.param` and `docs/pixhawk_6c_configuration_guide.md`.

## 3. GCS Monitoring & Communication
- Start local GCS from `NIDAR-AIR-Mouse-GCS/`: `python main.py` (defaults to `SIMULATION` profile).
