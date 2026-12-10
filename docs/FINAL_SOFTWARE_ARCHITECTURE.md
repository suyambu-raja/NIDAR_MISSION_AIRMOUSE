# NIDAR AirMouse GCS — Final Software Architecture (`AIRMOUSE-GCS-SOFTWARE-RC1`)

## 1. Active Runtime vs. Legacy Components

| Track | Entry Point | Modules | Status |
| --- | --- | --- | --- |
| **Active Web GCS** | `NIDAR-AIR-Mouse-GCS/main.py` | `backend/*`, `communication/ros2_contract.py`, `ros2_integration_manager.py`, `sitl_telemetry_provider.py`, `config/config_manager.py`, `mapping/*`, `mission/mission_state.py`, `logging_system/*`, `simulation/*`, `frontend/*` | Active, headless (`aiohttp` + Vanilla JS + SQLite v5) |
| **Legacy Desktop UI (Preserved, Excluded from Web Runtime)** | `ui/main_window.py` | `ui/*.py`, `mavlink_provider.py`, `connection_manager.py`, `mission_manager.py`, `safety_manager.py` | Optional `PySide6` (`>=6.6.0`); 3 Qt test files isolated cleanly |
| **Onboard ROS 2 Autonomy Stack (Separate Team)** | `src/backend/nidar_bringup` | `slam_node`, `detection_node`, `tracker_node`, `fusion_node`, `corridor_classifier`, `exploration_node`, `grid_mapper_node`, `failsafe_node`, `mavros_bridge`, `mission_manager` | Read-only audited; unmodified |

**No circular dependencies** exist among active backend modules; every runtime package imports cleanly headless on Windows `Python 3.13.8`.

---

## 2. Implemented Architecture & Multi-Stream Data Flow

```mermaid
flowchart LR
  subgraph Sources["Telemetry & Sensor Sources (Strictly Isolated per Active Source)"]
    SIM["Internal Sim Loops (sim_telemetry, sim_map, sim_video, VirtualRFChannel)"]
    SITL["External SITL UDP Listener (HeadlessSITLTelemetryProvider - Read-Only)"]
    ROS["ROS 2 Contract Endpoint (/api/ros/ingest & ROS2BridgeNode - nidar.ros2.v1)"]
    RPT["MissionReplayService (Read-Only Historical Timeline)"]
  end

  subgraph Core["GCSServer Asyncio Core (127.0.0.1:8080)"]
    CFG["ConfigManager + Rulebook V2.2 Bounds"]
    GOV["CompetitionTimer + CompetitionRestrictionGuard + PenaltyTracker"]
    VAL["ROSContractValidator (Monotonic Seq/TS, Frame, cv2.imdecode, 300x300 NumPy)"]
    OWN["Stream Ownership Router (fcu_telemetry / indoor_pose / map / survivor / cam)"]
    SURV["SurvivorEngine (Authoritative IDs, Dedup, Thermal Candidate Separation)"]
    GRID["GridManager + OccupancyGrid + CompetitionGridAggregator (1m A1-O15)"]
    HEALTH["HardwareHealthRegistry + ResourceMonitor + CalibrationManager"]
    DB["MissionLogger (SQLite WAL Schema v5, Auto-Checkpoint, Integrity/Backup)"]
    Q["PriorityMessageQueue (SAFETY > HIGH > NORMAL > VIDEO Concurrent Fanout)"]
  end

  subgraph Clients["Browser UI (Zero External CDNs)"]
    UI["DATA | PLAN | CALIBRATE | CONFIG | SIMULATION | HELP (ws_client + 11 JS Views)"]
  end

  subgraph Future["Future Physical Links (Currently Disabled: allow_physical_commands=false)"]
    SIK["433 MHz 100mW SiK Radio (PhysicalSerialTransport + CompactRFCodec)"]
    RPI["Raspberry Pi 5 + AI HAT+ Hailo-8L + MLX90640 + Pixhawk 6C"]
  end

  SIM --> OWN
  SITL --> OWN
  ROS --> VAL --> OWN
  OWN --> SURV & GRID & HEALTH & GOV
  SURV & GRID & HEALTH & GOV --> DB
  OWN & SURV & GRID & HEALTH & GOV --> Q --> UI
  RPT -. Read-Only Playback .-> UI
  SIK -. Blocked/Mocked Only .-> RPI
```

---

## 3. Authoritative Single-Owner State Rules
- **Competition Mission Clock:** `CompetitionTimer` owns Setup (`<= 300s`) and Flight (`<= 1800s` starting strictly on confirmed takeoff).
- **Survivor Records:** Onboard software (`fusion_node` / `SimulatedSurvivorProvider`) assigns IDs (`S01..S06`, `Txx` thermal candidates); `SurvivorEngine` owns GCS deduplication and SQLite sync.
- **Competition Grid vs. Fine SLAM Grid:** `OccupancyGrid` (`0.05m` up to `300x300`) stays separate from `CompetitionGridAggregator` (`1.0m` `15x15` `A1–O15`), preserving unknown `-1` cells without wall inference from trajectory alone.
- **Camera Freshness:** `camera_metadata` updates metadata epochs only (`NO_LIVE_FRAME` if frames never arrive); decoded `camera_frame` JPEGs/PNGs alone advance frame freshness (`STALE` after `video_timeout_seconds`).
