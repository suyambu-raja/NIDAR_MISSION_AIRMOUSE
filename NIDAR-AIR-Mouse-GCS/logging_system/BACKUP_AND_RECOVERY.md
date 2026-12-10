# NIDAR AirMouse GCS — Mission Database Backup & Recovery

## Storage Location & Configuration
- Default database path: `NIDAR-AIR-Mouse-GCS/logs/nidar_missions.db` (configurable via `storage.db_path` in `config/config.json`).
- Export directory: `NIDAR-AIR-Mouse-GCS/logs/exports` (`storage.export_dir`).
- Backup directory: `NIDAR-AIR-Mouse-GCS/logs/backups` (`storage.backup_dir`).
- Journal mode: SQLite `WAL` with `foreign_keys=ON` and `busy_timeout=5000`.

## Hot Online Backup
Use SQLite's online backup API (`MissionLogger.backup_database`) so backups remain consistent even while the GCS server is running:

```python
from pathlib import Path
from logging_system.mission_logger import MissionLogger

logger = MissionLogger(db_path="NIDAR-AIR-Mouse-GCS/logs/nidar_missions.db", recover_interrupted=False)
try:
    logger.backup_database(Path("NIDAR-AIR-Mouse-GCS/logs/backups/nidar_missions_backup.db"))
finally:
    logger.close()
```

Or using the sqlite3 CLI:
```powershell
sqlite3 NIDAR-AIR-Mouse-GCS\logs\nidar_missions.db ".backup 'NIDAR-AIR-Mouse-GCS\logs\backups\nidar_missions_backup.db'"
```

## Recovery After Unexpected Shutdown
- On startup, `MissionLogger(..., recover_interrupted=True)` automatically inspects the `missions` table for active non-terminal sessions (`ACTIVE`, `SYSTEM_CHECK`, `TAKEOFF`, `ENTERING`, `EXPLORING`, `SURVIVOR_DETECTED`, `EXITING`, `PAUSED`).
- Interrupted sessions are transitioned to `status = 'INCOMPLETE_INTERRUPTED'` with `end_timestamp` and `duration_sec` reconstructed from `updated_at`, and a warning event is appended to `events`.
- Historical completed or aborted missions remain intact across restarts and schema migrations (`schema_migrations`).

## Restore From Backup
1. Stop the GCS server (`scripts/stop_gcs.sh` or process termination).
2. Remove stale `-wal` / `-shm` sidecar files if replacing the primary file completely.
3. Copy the verified backup file to `storage.db_path` and start the GCS normally.
