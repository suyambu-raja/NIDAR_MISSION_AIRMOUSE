# NIDAR AirMouse Ground Control Station Software Architecture

```
+-----------------------------------------------------------------------+
|  Browser UI (HTML5 / CSS3 / Vanilla JS — Offline, zero external CDNs) |
|  Views: DATA | PLAN | CALIBRATE | CONFIG | SIMULATION | HELP           |
|  app.js -> ws_client.js, map_renderer.js, telemetry_view.js,          |
|            survivor_manager.js, radio_view.js, camera_view.js,        |
|            controls.js, mission_planner_features.js,                  |
|            history_manager.js, replay_manager.js, event_log.js        |
+-------------------------------+---------------------------------------+
                                | HTTP REST (/api/*) + WebSocket (/ws)
                                v
+-----------------------------------------------------------------------+
|  aiohttp Backend (NIDAR-AIR-Mouse-GCS/backend/server.py — GCSServer)  |
|  Security: Origin check, Token auth, Rate/Size limits, Safe Headers   |
|  Services:                                                            |
|   - schemas.py                (Telemetry/Map/Survivor/Action schemas) |
|   - message_queue.py          (PriorityMessageQueue w/ crit protect)  |
|   - hardware_health.py        (Central HardwareHealthRegistry)        |
|   - survivor_engine.py        (Unified SurvivorRegistry + dedup)      |
|   - calibration_readiness.py  (CalibrationManager + PreFlight eval)   |
|   - mission_planner_service.py(Draft waypoint/obstacle validation)    |
|   - replay_service.py         (Read-only timeline + performance)      |
|   - resource_monitor.py       (Host/Pi5 psutil + thermal_zone0)       |
|   - sik_rf_link.py            (CompactRFCodec $N1, Virtual/Physical)  |
+-------------------+---------------------------+-----------------------+
                    |                           |
                    v                           v
+-------------------------------+   +-----------------------------------+
| SQLite Storage (Schema v3)    |   | Communication & Simulation        |
| mission_logger.py             |   | SIMULATION profile:               |
|  - missions, telemetry        |   |  simulated_telemetry / map / video|
|  - survivors & observations   |   |  VirtualRFChannel + AirsideRFNode |
|  - events, failsafe_events    |   | HARDWARE profile:                 |
|  - comm_stats, health_records |   |  PhysicalSerialTransport (read-   |
|  - occupancy_maps, summaries  |   |  only until bench sign-off)       |
| log_exporter.py (JSON/CSV/Map)|   |  ROS2BridgeNode (rclpy optional)  |
+-------------------------------+   +-----------------------------------+
```

## Key Architectural Invariants
1. **Profile Isolation:** `SIMULATION`, `HARDWARE`, and `HISTORICAL_REPLAY` never leak simulated or historical observations into hardware readiness or physical flight queues.
2. **Safety Interlocks:** `allow_physical_commands` defaults to `false`; DShot600 ESC PWM endpoint calibration is blocked; physical readiness requires verified live hardware evidence.
3. **Thermal Candidate Policy:** MLX90640 (`32×24`) detections remain unconfirmed thermal candidates (`confirmed_human=False`) without RGB/fused confirmation.
4. **Coordinate Frame:** Local metric coordinates (`frame="map"`, `m`). GCS `2.5m` sector grid vs ROS 2 `1.0m` corridor classifier resolution remains documented via `grid_discrepancy_note`.
