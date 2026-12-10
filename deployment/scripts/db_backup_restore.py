#!/usr/bin/env python3
"""
db_backup_restore.py — SQLite Mission Database Backup, Integrity & Restore CLI
==============================================================================
Uses MissionLogger.backup_database() hot backup and SQLite PRAGMA integrity_check.
"""
import argparse
from pathlib import Path
import sqlite3
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
GCS_ROOT = REPO_ROOT / "NIDAR-AIR-Mouse-GCS"
if str(GCS_ROOT) not in sys.path:
    sys.path.insert(0, str(GCS_ROOT))

from logging_system.mission_logger import MissionLogger


def check_integrity(db_file: Path) -> str:
    if not db_file.exists():
        raise FileNotFoundError(f"Database not found: {db_file}")
    conn = sqlite3.connect(str(db_file), timeout=10.0)
    try:
        conn.execute("PRAGMA wal_checkpoint(TRUNCATE);")
        res = conn.execute("PRAGMA integrity_check").fetchone()
        fk = conn.execute("PRAGMA foreign_key_check").fetchall()
        status = str(res[0] if res else "unknown")
        if status.lower() == "ok" and fk:
            return f"foreign_key_violations:{len(fk)}"
        return status
    finally:
        conn.close()


def backup_db(src_db: Path, out_dir: Path) -> Path:
    if not src_db.exists():
        raise FileNotFoundError(f"Source database does not exist: {src_db}")
    out_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    dst = out_dir / f"{src_db.stem}_backup_{stamp}.db"
    logger = MissionLogger(db_path=str(src_db), recover_interrupted=False)
    try:
        logger.backup_database(dst)
    finally:
        logger.close()
    status = check_integrity(dst)
    if status.lower() != "ok":
        raise RuntimeError(f"Backup failed integrity check: {status}")
    return dst


def restore_db(backup_file: Path, target_db: Path) -> Path:
    status = check_integrity(backup_file)
    if status.lower() != "ok":
        raise RuntimeError(f"Refusing to restore corrupt backup ({status}): {backup_file}")
    target_db.parent.mkdir(parents=True, exist_ok=True)
    src = sqlite3.connect(str(backup_file), timeout=10.0)
    dst = sqlite3.connect(str(target_db), timeout=10.0)
    try:
        src.backup(dst)
        dst.commit()
    finally:
        dst.close()
        src.close()
    if check_integrity(target_db).lower() != "ok":
        raise RuntimeError("Restored database failed integrity check")
    return target_db


def main() -> int:
    parser = argparse.ArgumentParser(description="NIDAR SQLite Backup/Restore Utility")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_bak = sub.add_parser("backup")
    p_bak.add_argument("--db", default=str(GCS_ROOT / "logs" / "nidar_missions.db"))
    p_bak.add_argument("--out-dir", default=str(GCS_ROOT / "logs" / "backups"))

    p_res = sub.add_parser("restore")
    p_res.add_argument("--backup", required=True)
    p_res.add_argument("--db", default=str(GCS_ROOT / "logs" / "nidar_missions.db"))

    p_chk = sub.add_parser("check")
    p_chk.add_argument("--db", default=str(GCS_ROOT / "logs" / "nidar_missions.db"))

    args = parser.parse_args()
    if args.cmd == "backup":
        out = backup_db(Path(args.db), Path(args.out_dir))
        print(f"BACKUP_OK: {out}")
    elif args.cmd == "restore":
        out = restore_db(Path(args.backup), Path(args.db))
        print(f"RESTORE_OK: {out}")
    elif args.cmd == "check":
        print(f"INTEGRITY: {check_integrity(Path(args.db))}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
