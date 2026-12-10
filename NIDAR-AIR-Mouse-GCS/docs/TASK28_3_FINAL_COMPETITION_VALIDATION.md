# Task 28.3 — NIDAR AirMouse Rulebook v2.2 & Reference Arena Final Validation Report

**Document Version:** 1.0  
**Target Competition:** NIDAR 2026–27 Problem Statement 2 (AirMouse) — Team HANTRAMANAV  
**Rulebook Baseline:** `NIDAR-26-27-Rulebook-Ver_2_2.pdf` (Sec 8.20–8.31, pp. 23–25, Annexure 2 pp. 34–37, Annexure 5 Figs 1–2 pp. 47–48)

## 1. Audited Systems & Compliance Scope

This validation document verifies the competition readiness, operational safety boundaries, reference ground-truth isolation, timing reliability, evidence immutability, and SQLite persistence of `NIDAR-AIR-Mouse-GCS` under `SIMULATION` and `HARDWARE` operating profiles (`allow_physical_commands=false`).

- **Physical hardware status:** Unavailable during development (no Raspberry Pi 5, Hailo-8L, MLX90640, Pixhawk 6C, or 433 MHz SiK radio bench attached).
- **ROS 2 / Gazebo / Blender:** Excluded from modification in Task 28.3; reference arena schema retains geometric compatibility for future Blender/Gazebo arena export.

## 2. Reference Maze Geometry & Caveats

- Fixture: `simulation/arenas/airmouse_reference_v2_2.json` and overlay `simulation/arenas/airmouse_reference_v2_2_overlay.png`
- Outer envelope: `15.0 m × 15.0 m` divided on `1.0 m × 1.0 m` modular grid (`15 × 15 = 225` cells).
- Internal topology: `99` wall segments traced schematically from Annexure 5 Figure 2 (p. 48), `6` `2.0 m × 2.0 m` rooms (`ROOM_S1`–`ROOM_S6`), `6` simulated survivor fixtures (`S01`–`S06`), single south `A1` `entry_exit` opening (`1.0 m` wide), and external `2 ft × 2 ft` (`0.6096 m × 0.6096 m`) launch area.
- **Indicative caveats:**
  - Annexure 5 is schematic; individual wall thicknesses and external GCS/launch placement offsets are inferred rather than official survey tolerances.
  - Graph BFS reachability (`225/225` cells) confirms topological continuity only and **does not** establish physical aerodynamic clearance or flight path safety.
  - The proposed `A–O` / `1–15` grid labels are GCS-configurable and not claimed to be officially mandated unless adopted by organisers.

## 3. Defects Audited and Remediated in Task 28.3

1. **Rejected Command Penalty Inflation (Fixed):**
   - Previously, `CompetitionRestrictionGuard` returned `trig_penalty=True` for blocked operator clicks during `COMPETITION` mode, causing `-50` marks to be charged whenever the GCS itself rejected `write_waypoints` or other locked actions.
   - Now, blocked GCS attempts return `trig_penalty=False` and are logged cleanly via `PenaltyTracker.record_blocked_attempt()` (`category="ATTEMPTED_BLOCKED"`, `points=0`), separating rejected operator attempts from actual executed manual interventions (`CONFIRMED_ESTIMATED`), jury-entered penalties (`JURY_CONFIRMED`), safety exemptions (`EXEMPT_SAFETY`), and raw vs. `150`-mark jury-capped totals.
   - `PenaltyTracker.record()` also supports `dedup_key` suppression so repeated RF/WebSocket notifications for the same incident are not double-counted.
2. **Pre-Takeoff Grid Leakage & Provenance (Fixed):**
   - `CompetitionGridAggregator.ingest_occupancy_points()` now accepts `source` provenance tags and rejects out-of-order stale frames (`timestamp < last_update_epoch`).
   - `GCSServer` now resets `competition_grid` when switching to `COMPETITION` pre-takeoff and accumulates SLAM cells only after authoritative takeoff (`takeoff_epoch is not None`) while stopped prior to cutoff/freeze.
3. **Reference Ground-Truth Isolation in `COMPETITION` PreFlight (Fixed):**
   - `GCSServer._build_preflight_snapshot()` previously evaluated `self._reference_arena_data is not None` (the simulation wall-raycaster fixture), falsely failing `arena_rulebook_compliance` even when `COMPETITION` mode ran cleanly with zero preloaded map knowledge.
   - Ground-truth `reference_arena` exposure stays strictly disabled across HTTP (`/api/competition/status`, `/api/competition/mode`), WebSocket broadcasts, PreFlight, and runtime mode-switching locks during active flight.
4. **Monotonic Clock Resilience & Aborted Fast-Bonus Rule (Fixed):**
   - `CompetitionTimer` now isolates in-session setup/flight elapsed duration from OS wall-clock NTP adjustments using configurable `monotonic_fn` / `time_fn` hooks and preserves persisted wall-clock epochs cleanly across restarts.
   - `fast_bonus_eligible` now explicitly requires `autonomous_exit_completed` when a mission has terminated (`ABORTED` or `INCOMPLETE_INTERRUPTED` flights under `900s` never report `fast_bonus_eligible=True`).
5. **Emergency Control Safety & Hardware Profile Locks (Verified):**
   - Safety actions (`abort`, `abort_mission`, `disarm`, `disarm_drone`, `emergency_stop`, `emergency_recall`) are exempt from `COMPETITION` locks but still enforce HTTP/WS authentication, operating-profile isolation, and `allow_physical_commands=false`.
   - Airborne `disarm` emits a `CRITICAL SAFETY` in-flight motor cutoff hazard alert.
   - In `HARDWARE` mode with `allow_physical_commands=false`, `abort_mission` sets GCS state locally while dispatching no physical FCU/RF command (`physical_command_dispatched=False`).
6. **Immutable Competition Evidence & Interrupted Recovery (Fixed):**
   - `verify_evidence_integrity()` validates canonical SHA-256 hashes over frozen evidence JSON snapshots and detects post-freeze tampering (noting explicitly that SHA-256 detects JSON payload modification rather than privileged host/SQLite root rewriting).
   - `MissionLogger.update_competition_state()` uses `COALESCE(competition_evidence_json, ?)` to guarantee write-once persistence in SQLite.
   - Clean interrupted shutdowns (`GCSServer.stop_server`) and unexpected crash recovery (`MissionLogger.recover_interrupted_sessions()`) both seal `INCOMPLETE_INTERRUPTED` evidence snapshots consistently with `missions.status` and `mission_summaries.final_status`.

## 4. Competition Operator Checklist & Limitations

- Confirm actual arena boundaries, origin `(origin_x, origin_y)`, orientation (`orientation_deg`), and launch zone center in `CONFIG` prior to entering `COMPETITION` mode.
- Switch to `COMPETITION` mode before takeoff (`TRAINING_EVAL` reference overlays remain hidden and mode switching locks upon takeoff).
- Verify all physical AUW (`<= 10.0 kg`), propeller guard, live video transport (non-SiK), and Pixhawk/companion-computer bench telemetry before field deployment; simulated checks never verify flightworthy hardware.
