# TASK 28.2 — NIDAR AirMouse Rulebook v2.2 Compliance & Reference Arena Architecture

**Status:** Implemented & Software-Verified (SIMULATION / Offline)  
**Authoritative Document:** `NIDAR-26-27-Rulebook-Ver_2_2.pdf` (Sections 4.34–4.41, 8.20–8.31, Scoring pp. 24–25, Annexure 2 pp. 34–37, Annexure 5 pp. 47–48)

---

## 1. AirMouse v2.2 Competition Configuration

Legacy GCS assumptions (`20m x 20m`, `2.5m` sectors `A1–H8`, `600s` duration) have been replaced by centralized `ConfigManager` / `GridManager` defaults aligned with Rulebook v2.2:

| Parameter | Value | Rulebook Source |
| :--- | :--- | :--- |
| Max Arena Size | `15.0 m × 15.0 m` | Sec 8.22 / Annexure 2 Sec 3 |
| Reference Grid Cell Size | `1.0 m × 1.0 m` (max `15 × 15 = 225` cells) | Scoring p. 24 (aligned with ROS `corridor_classifier`) |
| Proposed Grid Naming | Columns `A–O` (+X), Rows `1–15` (+Y) | GCS convention (`grid_naming_proposal`, configurable) |
| Standard Room Size | `2.0 m × 2.0 m` | Sec 8.22 |
| Min Corridor Width | `1.0 m` | Sec 8.22 |
| Min Vertical Clearance | `8 ft` (`2.4384 m`) | Sec 8.22 |
| External Launch Area | `2 ft × 2 ft` (`0.6096 m × 0.6096 m`) outside entry/exit | Sec 8.23 / Annexure 5 |
| Max Survivor Targets | `6` | Sec 8.25 |
| Max Setup Duration | `300 s` (5 min) | Sec 4.36 / Annexure 2 Sec 4 |
| Max Flight Duration | `1800 s` (30 min from takeoff) | Sec 4.41 / Annexure 2 Sec 4 |
| Fast Completion Bonus | `<= 900 s` (15 min) | Scoring p. 24 (`+25` marks) |
| Max All-Up Weight (AUW) | `<= 10.0 kg` | Annexure 2 Sec 2 |
| Safety Guards & Comms | Mandatory full prop guards, GNSS disabled, local links only | Sec 8.4, 8.24, 8.30 |

Out-of-bounds localization never clamps coordinates into valid cells (`OUT_OF_BOUNDS`); the external `2ft × 2ft` launch square is classified as `LAUNCH_ZONE`; missing/incompatible frames yield `UNVERIFIED`.

---

## 2. Annexure 5 Reference Maze & Competition Isolation

- Structured fixture: [airmouse_reference_v2_2.json](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/airmouse_reference_v2_2.json)
- Visual overlay verification: [airmouse_reference_v2_2_overlay.png](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/simulation/arenas/airmouse_reference_v2_2_overlay.png)
- Contains 99 wall segments, single south `A1` common entry/exit gap, 6 green `2m × 2m` rooms, and 6 simulation survivor positions (`S01..S06` at `C4`, `H2`, `L3`, `C10`, `H9`, `N10`), mathematically verified via BFS (`225 / 225` cells reachable).
- **Strict Isolation (`COMPETITION` mode):** Exploration begins strictly `UNKNOWN`. `CompetitionRestrictionGuard` ensures the reference maze, wall geometry, and survivor positions are **never** returned by `/api/competition/status` or rendered when `operation_mode == "COMPETITION"`.

---

## 3. Competition Grid Processor, Timing, Restrictions & Evidence

- **Grid Aggregator (`backend/competition_engine.py` -> `CompetitionGridAggregator`):** Aggregates 0.05m SLAM occupancy evidence onto `1.0m × 1.0m` cells and shared edges (`WALL`, `OPEN`, `UNKNOWN`, `CONFLICTING`), guaranteeing adjacent edge symmetry and never marking unobserved edges open.
- **Authoritative Timing (`CompetitionTimer`):** Setup countdown (`300s`) and takeoff-triggered flight timer (`1800s`, fast bonus `900s`) persist across refreshes/restarts in SQLite schema `v4` (`grid_metadata_json`, `takeoff_timestamp`, `exit_timestamp`, `competition_timer_json`, `competition_evidence_json`).
- **Operator Locks (`CompetitionRestrictionGuard`):** In `COMPETITION` mode after mission start, backend rejects manual waypoints, manual survivor tagging, flight parameter mutations, mode changes, and resets (recording `-50` `MANUAL_INPUT_OR_RESET` if attempted), while **always allowing** `abort`, `abort_mission`, `disarm`, `disarm_drone` with zero penalty.
- **Scoring & Evidence:** 600-mark assessment separates live observable metrics (`LIVE_OBSERVABLE_PROGRESS`), simulation training comparison (`GROUND_TRUTH_VERIFIED_TRAINING`), and official jury evaluation (`is_official_jury_score = False`). At autonomous exit or 30-min cutoff, `freeze_competition_evidence()` writes an immutable SHA-256 sealed snapshot to SQLite.
- **Live Camera Freshness:** Tracks camera stream age/status (`LIVE`, `SIMULATED`, `STALE`, `DISCONNECTED`, `UNCONFIRMED`), noting that continuous onboard video uses a local high-bandwidth link separate from 433 MHz SiK RF (`allow_video_over_rf = False`).

---

## 4. Legacy Data & Schema Migration v4 Backward Compatibility

- Historical missions recorded prior to Task 28.2 (`schema v1/v2/v3`) have `grid_metadata_json = NULL`. At read/replay/export time, `MissionLogger` and `MissionReplayService` preserve `LEGACY_GRID_METADATA` (`20.0m × 20.0m`, `2.5m` cell size, `LEGACY_A1_H8`) so archived tags such as `B3` are never silently reinterpreted as `D7`.
