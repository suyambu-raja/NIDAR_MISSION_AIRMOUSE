"""
Persistent SQLite Mission Database & Logger for NIDAR AirMouse GCS.
Decoupled from PySide6 so both the aiohttp web GCS backend and legacy UI tools
can record, recover, query, and back up local mission histories without blocking.
"""
from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import uuid

try:
    from PySide6.QtCore import QObject, Slot
except ImportError:
    class QObject:  # type: ignore[no-redef]
        def __init__(self, parent=None):
            pass

    def Slot(*_args, **_kwargs):  # type: ignore[no-redef]
        def _decorator(fn):
            return fn
        return _decorator

from communication.message_models import MissionEvent, SurvivorDetection, TelemetryData


ACTIVE_NONTERMINAL_STATES = frozenset({
    "ACTIVE",
    "SYSTEM_CHECK",
    "TAKEOFF",
    "ENTERING",
    "EXPLORING",
    "SURVIVOR_DETECTED",
    "EXITING",
    "PAUSED",
})

CURRENT_SCHEMA_VERSION = 5

LEGACY_GRID_METADATA: Dict[str, Any] = {
    "grid_width_meters": 20.0,
    "grid_height_meters": 20.0,
    "cell_size_meters": 2.5,
    "origin_x": 0.0,
    "origin_y": 0.0,
    "orientation_deg": 0.0,
    "grid_naming": "LEGACY_A1_H8",
    "rulebook_version": "legacy",
    "map_source": "HISTORICAL",
    "is_legacy_grid": True,
}


def _finite_or_none(val: Any) -> Optional[float]:
    if val is None or isinstance(val, bool):
        return None
    try:
        f = float(val)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _finite_float(val: Any, default: float = 0.0) -> float:
    f = _finite_or_none(val)
    return f if f is not None else default


class MissionLogger(QObject):
    """
    SQLite-backed mission persistence engine.
    Thread-safe, schema-versioned, WAL-enabled, and non-blocking via asyncio executor.
    """

    def __init__(
        self,
        log_dir: Optional[str] = None,
        parent=None,
        *,
        db_path: Optional[str] = None,
        recover_interrupted: bool = True,
        telemetry_min_interval_sec: float = 0.25,
        event_dedup_window_sec: float = 2.0,
        wal_auto_checkpoint_writes: int = 250,
    ):
        super().__init__(parent)
        self._lock = threading.RLock()
        self._closed = False
        self.telemetry_min_interval_sec = max(0.0, float(telemetry_min_interval_sec))
        self.event_dedup_window_sec = max(0.0, float(event_dedup_window_sec))
        self.wal_auto_checkpoint_writes = max(1, int(wal_auto_checkpoint_writes))
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="nidar-sqlite")

        if db_path:
            self.db_path = Path(db_path)
            self.log_dir = self.db_path.parent
        else:
            self.log_dir = Path(log_dir) if log_dir else Path(__file__).resolve().parent.parent / "logs"
            self.db_path = self.log_dir / "nidar_missions.db"

        self.log_dir.mkdir(parents=True, exist_ok=True)
        self._conn = self._open_connection()
        self._active_mission_id: Optional[str] = None
        self._last_telemetry_ts_by_mission: Dict[str, float] = {}
        self._last_event_by_hash: Dict[Tuple[Optional[str], str], float] = {}
        self._last_health_ts_by_mission: Dict[str, float] = {}
        self._last_comm_ts_by_mission: Dict[str, float] = {}
        self._write_ops_since_ckpt: int = 0

        self._init_and_migrate_db()
        if recover_interrupted:
            self.recover_interrupted_sessions()

    def _open_connection(self) -> sqlite3.Connection:
        conn = sqlite3.connect(str(self.db_path), check_same_thread=False, timeout=10.0)
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA journal_mode=WAL;")
        conn.execute("PRAGMA foreign_keys=ON;")
        conn.execute("PRAGMA synchronous=NORMAL;")
        conn.execute("PRAGMA busy_timeout=5000;")
        return conn

    def _ensure_column(self, cursor: sqlite3.Cursor, table: str, column: str, definition: str) -> None:
        cursor.execute(f"PRAGMA table_info({table})")
        existing = {row[1] for row in cursor.fetchall()}
        if column not in existing:
            cursor.execute(f"ALTER TABLE {table} ADD COLUMN {column} {definition}")

    def _init_and_migrate_db(self) -> None:
        """Creates all core tables, migrates legacy schemas safely, and adds indexes."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("""
                CREATE TABLE IF NOT EXISTS schema_migrations (
                    version INTEGER PRIMARY KEY,
                    applied_at REAL NOT NULL,
                    description TEXT NOT NULL
                )
            """)
            cur.execute("SELECT COALESCE(MAX(version), 0) FROM schema_migrations")
            current_ver = int(cur.fetchone()[0] or 0)

            # Base tables (idempotent creation preserves existing rows)
            cur.execute("""
                CREATE TABLE IF NOT EXISTS missions (
                    mission_id TEXT PRIMARY KEY,
                    mission_name TEXT NOT NULL,
                    start_timestamp REAL NOT NULL,
                    end_timestamp REAL,
                    duration_sec REAL NOT NULL DEFAULT 0.0,
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    status TEXT NOT NULL,
                    slam_mode TEXT,
                    survivor_count INTEGER NOT NULL DEFAULT 0,
                    summary_json TEXT,
                    created_at REAL NOT NULL,
                    updated_at REAL NOT NULL
                )
            """)
            self._ensure_column(cur, "missions", "operation_mode", "TEXT DEFAULT 'TRAINING_EVAL'")
            self._ensure_column(cur, "missions", "grid_metadata_json", "TEXT")
            self._ensure_column(cur, "missions", "takeoff_timestamp", "REAL")
            self._ensure_column(cur, "missions", "exit_timestamp", "REAL")
            self._ensure_column(cur, "missions", "competition_timer_json", "TEXT")
            self._ensure_column(cur, "missions", "competition_evidence_json", "TEXT")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT,
                    timestamp REAL NOT NULL,
                    datetime_str TEXT NOT NULL,
                    level TEXT NOT NULL,
                    category TEXT NOT NULL,
                    message TEXT NOT NULL,
                    dedup_hash TEXT,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            self._ensure_column(cur, "events", "mission_id", "TEXT")
            self._ensure_column(cur, "events", "dedup_hash", "TEXT")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS telemetry (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT,
                    timestamp REAL NOT NULL,
                    flight_mode TEXT,
                    armed INTEGER,
                    x_m REAL,
                    y_m REAL,
                    z_m REAL,
                    altitude_m REAL,
                    speed_mps REAL,
                    heading_deg REAL,
                    roll_deg REAL,
                    pitch_deg REAL,
                    yaw_deg REAL,
                    battery_v REAL,
                    battery_pct REAL,
                    battery_a REAL,
                    grid_cell TEXT,
                    operating_profile TEXT NOT NULL DEFAULT 'SIMULATION',
                    is_simulation INTEGER NOT NULL DEFAULT 1,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            self._ensure_column(cur, "telemetry", "mission_id", "TEXT")
            self._ensure_column(cur, "telemetry", "battery_a", "REAL")
            self._ensure_column(cur, "telemetry", "grid_cell", "TEXT")
            self._ensure_column(cur, "telemetry", "operating_profile", "TEXT NOT NULL DEFAULT 'SIMULATION'")
            self._ensure_column(cur, "telemetry", "is_simulation", "INTEGER NOT NULL DEFAULT 1")
            self._ensure_column(cur, "telemetry", "telemetry_source", "TEXT DEFAULT 'INTERNAL_SIMULATION'")
            self._ensure_column(cur, "telemetry", "mav_sysid", "INTEGER")
            self._ensure_column(cur, "telemetry", "mav_compid", "INTEGER")
            self._ensure_column(cur, "telemetry", "original_timestamp", "REAL")
            self._ensure_column(cur, "telemetry", "receive_timestamp", "REAL")
            self._ensure_column(cur, "telemetry", "coord_frame", "TEXT DEFAULT 'map'")
            self._ensure_column(cur, "telemetry", "localization_verified", "INTEGER DEFAULT 1")
            self._ensure_column(cur, "telemetry", "estimator_status", "TEXT")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS survivors (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT,
                    timestamp REAL NOT NULL,
                    survivor_id TEXT NOT NULL,
                    grid_cell TEXT NOT NULL,
                    grid_x INTEGER,
                    grid_y INTEGER,
                    x_m REAL,
                    y_m REAL,
                    confidence REAL,
                    status TEXT,
                    source TEXT,
                    operating_profile TEXT NOT NULL DEFAULT 'SIMULATION',
                    is_simulation INTEGER NOT NULL DEFAULT 1,
                    rgb_evidence_time TEXT,
                    thermal_evidence_time TEXT,
                    first_seen_ts REAL,
                    last_seen_ts REAL,
                    confirmed_human INTEGER NOT NULL DEFAULT 1,
                    coord_frame TEXT DEFAULT 'map',
                    uncertainty_m REAL,
                    source_channel TEXT DEFAULT 'ROS2',
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            self._ensure_column(cur, "survivors", "mission_id", "TEXT")
            self._ensure_column(cur, "survivors", "grid_x", "INTEGER")
            self._ensure_column(cur, "survivors", "grid_y", "INTEGER")
            self._ensure_column(cur, "survivors", "operating_profile", "TEXT NOT NULL DEFAULT 'SIMULATION'")
            self._ensure_column(cur, "survivors", "is_simulation", "INTEGER NOT NULL DEFAULT 1")
            self._ensure_column(cur, "survivors", "rgb_evidence_time", "TEXT")
            self._ensure_column(cur, "survivors", "thermal_evidence_time", "TEXT")
            self._ensure_column(cur, "survivors", "first_seen_ts", "REAL")
            self._ensure_column(cur, "survivors", "last_seen_ts", "REAL")
            self._ensure_column(cur, "survivors", "confirmed_human", "INTEGER NOT NULL DEFAULT 1")
            self._ensure_column(cur, "survivors", "coord_frame", "TEXT DEFAULT 'map'")
            self._ensure_column(cur, "survivors", "uncertainty_m", "REAL")
            self._ensure_column(cur, "survivors", "source_channel", "TEXT DEFAULT 'ROS2'")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS system_health_records (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    hardware_available INTEGER NOT NULL,
                    payload_json TEXT NOT NULL,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)

            cur.execute("""
                CREATE TABLE IF NOT EXISTS comm_stats (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    connected INTEGER,
                    link_state TEXT,
                    rssi_dbm REAL,
                    packet_loss_pct REAL,
                    latency_ms REAL,
                    packets_received INTEGER,
                    packets_lost INTEGER,
                    corrupt_packets INTEGER,
                    reconnect_attempts INTEGER,
                    rejected_video_packets INTEGER,
                    transport_mode TEXT,
                    is_virtual INTEGER,
                    configured_port TEXT,
                    duplicate_packets INTEGER DEFAULT 0,
                    dropped_packets INTEGER DEFAULT 0,
                    pending_acks INTEGER DEFAULT 0,
                    queue_depth INTEGER DEFAULT 0,
                    last_error TEXT,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            self._ensure_column(cur, "comm_stats", "configured_port", "TEXT")
            self._ensure_column(cur, "comm_stats", "duplicate_packets", "INTEGER DEFAULT 0")
            self._ensure_column(cur, "comm_stats", "dropped_packets", "INTEGER DEFAULT 0")
            self._ensure_column(cur, "comm_stats", "pending_acks", "INTEGER DEFAULT 0")
            self._ensure_column(cur, "comm_stats", "queue_depth", "INTEGER DEFAULT 0")
            self._ensure_column(cur, "comm_stats", "last_error", "TEXT")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS failsafe_events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    failsafe_type TEXT NOT NULL,
                    severity TEXT NOT NULL,
                    action_taken TEXT,
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    details_json TEXT,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)

            cur.execute("""
                CREATE TABLE IF NOT EXISTS occupancy_maps (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    width INTEGER NOT NULL,
                    height INTEGER NOT NULL,
                    resolution REAL NOT NULL,
                    origin_x REAL NOT NULL DEFAULT 0.0,
                    origin_y REAL NOT NULL DEFAULT 0.0,
                    is_simulation INTEGER NOT NULL,
                    slam_mode TEXT,
                    occupied_cells_json TEXT NOT NULL,
                    free_cells_json TEXT NOT NULL,
                    explored_bounds_json TEXT,
                    is_final INTEGER NOT NULL DEFAULT 0,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)

            cur.execute("""
                CREATE TABLE IF NOT EXISTS mission_summaries (
                    mission_id TEXT PRIMARY KEY,
                    generated_at REAL NOT NULL,
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    final_status TEXT NOT NULL,
                    duration_sec REAL NOT NULL,
                    survivor_count INTEGER NOT NULL,
                    telemetry_samples INTEGER NOT NULL,
                    event_count INTEGER NOT NULL,
                    failsafe_count INTEGER NOT NULL,
                    max_altitude_m REAL,
                    distance_traveled_m REAL,
                    min_battery_pct REAL,
                    summary_json TEXT NOT NULL,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)

            cur.execute("""
                CREATE TABLE IF NOT EXISTS survivor_observations (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    survivor_id TEXT NOT NULL,
                    grid_cell TEXT,
                    x_m REAL,
                    y_m REAL,
                    confidence REAL,
                    status TEXT NOT NULL,
                    source TEXT,
                    confirmed_human INTEGER NOT NULL DEFAULT 1,
                    coord_frame TEXT DEFAULT 'map',
                    uncertainty_m REAL,
                    source_channel TEXT DEFAULT 'ROS2',
                    operating_profile TEXT NOT NULL,
                    is_simulation INTEGER NOT NULL,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            cur.execute("CREATE INDEX IF NOT EXISTS idx_surv_obs_mission_ts ON survivor_observations(mission_id, timestamp, id)")

            cur.execute("""
                CREATE TABLE IF NOT EXISTS metadata (
                    key TEXT PRIMARY KEY,
                    value TEXT
                )
            """)

            cur.execute("""
                CREATE TABLE IF NOT EXISTS penalty_events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT NOT NULL,
                    timestamp REAL NOT NULL,
                    penalty_type TEXT NOT NULL,
                    points INTEGER NOT NULL,
                    exempt INTEGER NOT NULL DEFAULT 0,
                    exempt_reason TEXT,
                    reason TEXT,
                    FOREIGN KEY(mission_id) REFERENCES missions(mission_id) ON DELETE CASCADE
                )
            """)
            cur.execute("CREATE INDEX IF NOT EXISTS idx_penalties_mission_ts ON penalty_events(mission_id, timestamp)")

            # Indexes & deduplication constraints
            cur.execute("CREATE INDEX IF NOT EXISTS idx_missions_profile_time ON missions(operating_profile, start_timestamp DESC)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_missions_status ON missions(status)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_events_mission_ts ON events(mission_id, timestamp)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_telemetry_mission_ts ON telemetry(mission_id, timestamp)")
            cur.execute("SELECT sql FROM sqlite_master WHERE type='index' AND name='idx_survivors_mission_sid'")
            idx_row = cur.fetchone()
            if idx_row and idx_row[0] and "WHERE" in idx_row[0].upper():
                cur.execute("DROP INDEX idx_survivors_mission_sid")
            cur.execute(
                "CREATE UNIQUE INDEX IF NOT EXISTS idx_survivors_mission_sid "
                "ON survivors(mission_id, survivor_id)"
            )
            cur.execute("CREATE INDEX IF NOT EXISTS idx_health_mission_ts ON system_health_records(mission_id, timestamp)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_comm_mission_ts ON comm_stats(mission_id, timestamp)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_failsafe_mission_ts ON failsafe_events(mission_id, timestamp)")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_maps_mission_final ON occupancy_maps(mission_id, is_final DESC, timestamp DESC)")

            now = time.time()
            if current_ver < 1:
                cur.execute(
                    "INSERT OR REPLACE INTO schema_migrations(version, applied_at, description) VALUES (?, ?, ?)",
                    (1, now, "Initial core mission logging schema"),
                )
            if current_ver < CURRENT_SCHEMA_VERSION:
                cur.execute(
                    "INSERT OR REPLACE INTO schema_migrations(version, applied_at, description) VALUES (?, ?, ?)",
                    (CURRENT_SCHEMA_VERSION, now, "Rulebook v2.2 grid metadata, timer/evidence, and Task 29 SITL telemetry source columns"),
                )
            cur.execute("INSERT OR REPLACE INTO metadata(key, value) VALUES ('schema_version', ?)", (str(CURRENT_SCHEMA_VERSION),))
            self._conn.commit()

    def get_schema_version(self) -> int:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT COALESCE(MAX(version), 0) FROM schema_migrations")
            return int(cur.fetchone()[0] or 0)

    def recover_interrupted_sessions(self) -> int:
        """
        Marks dangling active missions from prior crashed/killed runs as INCOMPLETE_INTERRUPTED,
        and synchronizes mission_summaries / summary_json so mission status and summaries always agree.
        """
        with self._lock:
            now = time.time()
            placeholders = ",".join("?" for _ in ACTIVE_NONTERMINAL_STATES)
            cur = self._conn.cursor()
            cur.execute(
                f"SELECT mission_id, start_timestamp, updated_at, operating_profile FROM missions WHERE status IN ({placeholders})",
                tuple(ACTIVE_NONTERMINAL_STATES),
            )
            rows = cur.fetchall()
            recovered_ids = []
            for row in rows:
                mid = row["mission_id"]
                end_ts = float(row["updated_at"] or now)
                dur = max(0.0, end_ts - float(row["start_timestamp"] or end_ts))
                cur.execute(
                    "UPDATE missions SET status = 'INCOMPLETE_INTERRUPTED', end_timestamp = COALESCE(end_timestamp, ?), "
                    "duration_sec = CASE WHEN duration_sec <= 0 THEN ? ELSE duration_sec END, updated_at = ? "
                    "WHERE mission_id = ?",
                    (end_ts, round(dur, 2), now, mid),
                )
                cur.execute(
                    "SELECT operation_mode, grid_metadata_json, competition_timer_json, competition_evidence_json FROM missions WHERE mission_id = ?",
                    (mid,),
                )
                extra_row = cur.fetchone()
                self._insert_event_locked(
                    mid,
                    now,
                    "WARNING",
                    "SYSTEM",
                    f"Mission session {mid} did not shut down cleanly and was recovered as INCOMPLETE_INTERRUPTED.",
                    allow_duplicate=True,
                )
                recovered_ids.append((mid, end_ts, extra_row))

            # Repair any pre-existing INCOMPLETE_INTERRUPTED missions whose summary final_status disagrees
            cur.execute(
                """
                SELECT m.mission_id, m.end_timestamp
                FROM missions m
                LEFT JOIN mission_summaries ms ON ms.mission_id = m.mission_id
                WHERE m.status = 'INCOMPLETE_INTERRUPTED'
                  AND (ms.final_status IS NULL OR ms.final_status != 'INCOMPLETE_INTERRUPTED')
                """
            )
            desynced = [(r["mission_id"], r["end_timestamp"], None) for r in cur.fetchall()]
            self._conn.commit()

            synced = set()
            for mid, end_ts, extra_row in recovered_ids + desynced:
                if mid not in synced:
                    synced.add(mid)
                    summary = self.finalize_mission_summary(
                        mid,
                        final_status="INCOMPLETE_INTERRUPTED",
                        end_timestamp=end_ts,
                    )
                    if extra_row is not None and extra_row["competition_evidence_json"] is None:
                        try:
                            from backend.competition_engine import CompetitionTimer, evaluate_airmouse_score, freeze_competition_evidence
                            timer_raw = json.loads(extra_row["competition_timer_json"]) if extra_row["competition_timer_json"] else None
                            grid_meta = json.loads(extra_row["grid_metadata_json"]) if extra_row["grid_metadata_json"] else {}
                            op_mode = str(extra_row["operation_mode"] or "TRAINING_EVAL").upper()
                            if timer_raw or op_mode == "COMPETITION":
                                tm = CompetitionTimer()
                                if isinstance(timer_raw, dict):
                                    tm.restore_from_dict(timer_raw)
                                tm.record_termination("INCOMPLETE_INTERRUPTED", now=end_ts)
                                tm_snap = tm.snapshot(now=end_ts)
                                cur2 = self._conn.cursor()
                                cur2.execute("SELECT * FROM survivors WHERE mission_id = ? AND confirmed_human = 1", (mid,))
                                survs = [dict(r) for r in cur2.fetchall()]
                                cur2.execute("SELECT * FROM survivors WHERE mission_id = ? AND confirmed_human = 0", (mid,))
                                unconf = [dict(r) for r in cur2.fetchall()]
                                cur2.execute("SELECT * FROM penalty_events WHERE mission_id = ?", (mid,))
                                pevs = [dict(r) for r in cur2.fetchall()]
                                raw_pen = sum(abs(int(p.get("points") or 0)) for p in pevs if int(p.get("points") or 0) < 0)
                                cap_marks = min(150, raw_pen)
                                pen_sum = {
                                    "raw_penalty_marks": -raw_pen,
                                    "capped_penalty_marks": -cap_marks,
                                    "penalty_cap_marks": 150,
                                    "jury_cap_applied": raw_pen > 150,
                                    "events": pevs,
                                }
                                sc_sum = evaluate_airmouse_score(
                                    verified_survivor_count=len(survs),
                                    grid_eval=None,
                                    has_live_map_display=True,
                                    has_drone_pose=True,
                                    autonomous_exit_completed=False,
                                    manual_intervention_count=0,
                                    flight_elapsed_s=float(tm_snap.get("flight_elapsed_s") or 0.0),
                                    safe_completion=False,
                                    penalty_summary=pen_sum,
                                    operation_mode=op_mode,
                                    is_simulation=bool((summary or {}).get("is_simulation", True)),
                                )
                                ev_snap = freeze_competition_evidence(
                                    mission_id=mid,
                                    operating_profile=str((summary or {}).get("operating_profile") or "SIMULATION"),
                                    operation_mode=op_mode,
                                    timer_snapshot=tm_snap,
                                    grid_config=grid_meta,
                                    grid_summary={},
                                    survivors=survs,
                                    unconfirmed_observations=unconf,
                                    score_summary=sc_sum,
                                    penalty_summary=pen_sum,
                                    camera_status={"status": "DISCONNECTED"},
                                    reason="INCOMPLETE_INTERRUPTED_RECOVERY",
                                    frozen_epoch=end_ts,
                                )
                                self.update_competition_state(
                                    mid,
                                    timer_state=tm.to_dict(),
                                    evidence_snapshot=ev_snap,
                                )
                        except Exception:
                            pass
            return len(recovered_ids)

    # ------------------------------------------------------------------
    # Mission Lifecycle Operations
    # ------------------------------------------------------------------

    @staticmethod
    def generate_mission_id(operating_profile: str = "SIMULATION") -> str:
        prefix = "SIM" if str(operating_profile).upper().strip() != "HARDWARE" else "HW"
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        short = uuid.uuid4().hex[:6].upper()
        return f"MSN-{prefix}-{stamp}-{short}"

    def start_mission(
        self,
        *,
        mission_id: Optional[str] = None,
        mission_name: Optional[str] = None,
        operating_profile: str = "SIMULATION",
        status: str = "TAKEOFF",
        slam_mode: str = "SIMULATION",
        start_timestamp: Optional[float] = None,
        operation_mode: str = "TRAINING_EVAL",
        grid_metadata: Optional[Dict[str, Any]] = None,
        competition_timer: Optional[Dict[str, Any]] = None,
    ) -> str:
        norm_profile = "HARDWARE" if str(operating_profile).upper().strip() == "HARDWARE" else "SIMULATION"
        is_sim = 0 if norm_profile == "HARDWARE" else 1
        mid = mission_id or self.generate_mission_id(norm_profile)
        now = float(start_timestamp if start_timestamp is not None else time.time())
        name = (mission_name or f"{norm_profile} Mission {datetime.fromtimestamp(now).strftime('%Y-%m-%d %H:%M:%S')}").strip()
        op_mode = str(operation_mode or "TRAINING_EVAL").upper().strip()
        grid_json = json.dumps(grid_metadata) if isinstance(grid_metadata, dict) else None
        timer_json = json.dumps(competition_timer) if isinstance(competition_timer, dict) else None

        with self._lock:
            with self._conn:
                self._conn.execute(
                    """
                    INSERT INTO missions (
                        mission_id, mission_name, start_timestamp, end_timestamp, duration_sec,
                        operating_profile, is_simulation, status, slam_mode, survivor_count,
                        summary_json, created_at, updated_at,
                        operation_mode, grid_metadata_json, competition_timer_json
                    ) VALUES (?, ?, ?, NULL, 0.0, ?, ?, ?, ?, 0, NULL, ?, ?, ?, ?, ?)
                    """,
                    (mid, name, now, norm_profile, is_sim, str(status), str(slam_mode), now, now, op_mode, grid_json, timer_json),
                )
            self._active_mission_id = mid
            return mid

    def update_competition_state(
        self,
        mission_id: str,
        *,
        operation_mode: Optional[str] = None,
        grid_metadata: Optional[Dict[str, Any]] = None,
        timer_state: Optional[Dict[str, Any]] = None,
        takeoff_timestamp: Optional[float] = None,
        exit_timestamp: Optional[float] = None,
        evidence_snapshot: Optional[Dict[str, Any]] = None,
    ) -> bool:
        if not mission_id:
            return False
        now = time.time()
        with self._lock:
            with self._conn:
                self._conn.execute(
                    """
                    UPDATE missions
                    SET operation_mode = COALESCE(?, operation_mode),
                        grid_metadata_json = COALESCE(?, grid_metadata_json),
                        competition_timer_json = COALESCE(?, competition_timer_json),
                        takeoff_timestamp = COALESCE(?, takeoff_timestamp),
                        exit_timestamp = COALESCE(?, exit_timestamp),
                        competition_evidence_json = COALESCE(competition_evidence_json, ?),
                        updated_at = ?
                    WHERE mission_id = ?
                    """,
                    (
                        str(operation_mode).upper().strip() if operation_mode else None,
                        json.dumps(grid_metadata) if isinstance(grid_metadata, dict) else None,
                        json.dumps(timer_state) if isinstance(timer_state, dict) else None,
                        _finite_or_none(takeoff_timestamp),
                        _finite_or_none(exit_timestamp),
                        json.dumps(evidence_snapshot) if isinstance(evidence_snapshot, dict) else None,
                        now,
                        mission_id,
                    ),
                )
            return True

    def record_penalty_event(self, mission_id: str, evt: Dict[str, Any]) -> bool:
        if not mission_id or not isinstance(evt, dict):
            return False
        with self._lock:
            with self._conn:
                self._conn.execute(
                    """
                    INSERT INTO penalty_events (
                        mission_id, timestamp, penalty_type, points, exempt, exempt_reason, reason
                    ) VALUES (?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        mission_id,
                        _finite_float(evt.get("timestamp"), time.time()),
                        str(evt.get("penalty_type", "UNKNOWN")),
                        int(evt.get("points", 0)),
                        1 if evt.get("exempt") else 0,
                        evt.get("exempt_reason"),
                        str(evt.get("reason", "")),
                    ),
                )
            return True

    def get_mission_penalties(self, mission_id: str) -> List[Dict[str, Any]]:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                "SELECT id, timestamp, penalty_type, points, exempt, exempt_reason, reason "
                "FROM penalty_events WHERE mission_id = ? ORDER BY id ASC",
                (mission_id,),
            )
            out = []
            for r in cur.fetchall():
                d = dict(r)
                d["exempt"] = bool(d["exempt"])
                out.append(d)
            return out

    def update_mission_status(
        self,
        mission_id: str,
        status: str,
        *,
        end_timestamp: Optional[float] = None,
        duration_sec: Optional[float] = None,
        slam_mode: Optional[str] = None,
    ) -> None:
        if not mission_id:
            return
        now = time.time()
        with self._lock:
            with self._conn:
                cur = self._conn.cursor()
                cur.execute(
                    "SELECT start_timestamp FROM missions WHERE mission_id = ?",
                    (mission_id,),
                )
                row = cur.fetchone()
                if row is None:
                    return
                start_ts = float(row["start_timestamp"])
                computed_end = end_timestamp
                computed_dur = duration_sec
                if status in ("MISSION_COMPLETE", "ABORTED", "INCOMPLETE_INTERRUPTED"):
                    if computed_end is None:
                        computed_end = now
                    if computed_dur is None:
                        computed_dur = max(0.0, computed_end - start_ts)
                else:
                    if computed_dur is None:
                        computed_dur = max(0.0, now - start_ts)

                self._conn.execute(
                    """
                    UPDATE missions
                    SET status = ?,
                        end_timestamp = COALESCE(?, end_timestamp),
                        duration_sec = ?,
                        slam_mode = COALESCE(?, slam_mode),
                        updated_at = ?
                    WHERE mission_id = ?
                    """,
                    (str(status), computed_end, round(float(computed_dur), 2), slam_mode, now, mission_id),
                )

    def _get_mission_profile_locked(self, mission_id: str) -> Optional[Tuple[str, int]]:
        cur = self._conn.cursor()
        cur.execute("SELECT operating_profile, is_simulation FROM missions WHERE mission_id = ?", (mission_id,))
        row = cur.fetchone()
        if row is None:
            return None
        return str(row["operating_profile"]), int(row["is_simulation"])

    def record_telemetry_dict(
        self,
        mission_id: str,
        payload: Dict[str, Any],
        *,
        operating_profile: str = "SIMULATION",
        is_simulation: Optional[bool] = None,
        force: bool = False,
    ) -> bool:
        if not mission_id or not isinstance(payload, dict):
            return False
        ts = _finite_float(payload.get("timestamp"), time.time())
        norm_profile = "HARDWARE" if str(operating_profile).upper().strip() == "HARDWARE" else "SIMULATION"
        sim_flag = (norm_profile != "HARDWARE") if is_simulation is None else bool(is_simulation)

        # Reject simulated telemetry contamination into HARDWARE mission
        if norm_profile == "HARDWARE" and sim_flag:
            return False

        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            if m_meta[0] == "HARDWARE" and sim_flag:
                return False

            if not force and self.telemetry_min_interval_sec > 0.0:
                last_ts = self._last_telemetry_ts_by_mission.get(mission_id, 0.0)
                if (ts - last_ts) < self.telemetry_min_interval_sec:
                    return False

            try:
                with self._conn:
                    self._conn.execute(
                        """
                        INSERT INTO telemetry (
                            mission_id, timestamp, flight_mode, armed,
                            x_m, y_m, z_m, altitude_m, speed_mps, heading_deg,
                            roll_deg, pitch_deg, yaw_deg, battery_v, battery_pct, battery_a,
                            grid_cell, operating_profile, is_simulation,
                            telemetry_source, mav_sysid, mav_compid,
                            original_timestamp, receive_timestamp, coord_frame,
                            localization_verified, estimator_status
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            ts,
                            str(payload.get("flight_mode", "UNKNOWN")),
                            1 if bool(payload.get("armed", False)) else 0,
                            _finite_or_none(payload.get("x")),
                            _finite_or_none(payload.get("y")),
                            _finite_or_none(payload.get("z")),
                            _finite_or_none(payload.get("altitude")),
                            _finite_or_none(payload.get("velocity")),
                            _finite_or_none(payload.get("heading")),
                            _finite_or_none(payload.get("roll")),
                            _finite_or_none(payload.get("pitch")),
                            _finite_or_none(payload.get("yaw")),
                            _finite_or_none(payload.get("battery_v")),
                            _finite_or_none(payload.get("battery_pct")),
                            _finite_or_none(payload.get("battery_a")),
                            str(payload.get("grid_cell", "")) or None,
                            m_meta[0],
                            m_meta[1],
                            str(payload.get("telemetry_source") or ("PHYSICAL_HARDWARE" if m_meta[0] == "HARDWARE" else "INTERNAL_SIMULATION")),
                            int(payload["mav_sysid"]) if payload.get("mav_sysid") is not None else None,
                            int(payload["mav_compid"]) if payload.get("mav_compid") is not None else None,
                            _finite_or_none(payload.get("original_timestamp")),
                            _finite_or_none(payload.get("receive_timestamp")) or ts,
                            str(payload.get("coord_frame") or "map"),
                            1 if bool(payload.get("localization_verified", True)) else 0,
                            str(payload.get("estimator_status")) if payload.get("estimator_status") else None,
                        ),
                    )
                self._last_telemetry_ts_by_mission[mission_id] = ts
                self._write_ops_since_ckpt += 1
                if self._write_ops_since_ckpt >= self.wal_auto_checkpoint_writes:
                    self._prune_rate_caches(ts)
                    self.checkpoint_wal("PASSIVE")
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error recording telemetry: {e}")
                return False

    def upsert_survivor(
        self,
        mission_id: str,
        payload: Dict[str, Any],
        *,
        operating_profile: str = "SIMULATION",
        is_simulation: Optional[bool] = None,
    ) -> bool:
        if not mission_id or not isinstance(payload, dict):
            return False
        survivor_id = str(payload.get("id") or payload.get("survivor_id") or "").strip()
        if not survivor_id:
            return False
        norm_profile = "HARDWARE" if str(operating_profile).upper().strip() == "HARDWARE" else "SIMULATION"
        sim_flag = (norm_profile != "HARDWARE") if is_simulation is None else bool(is_simulation)
        if norm_profile == "HARDWARE" and sim_flag:
            return False

        now = time.time()
        raw_status = str(payload.get("status", "CONFIRMED")).upper().strip()
        conf_flag = payload.get("confirmed_human")
        if conf_flag is None:
            is_confirmed = raw_status in ("CONFIRMED", "TRACKING", "LOST", "REACQUIRED")
        else:
            is_confirmed = bool(conf_flag) and (raw_status != "UNCONFIRMED")
        first_ts = _finite_or_none(payload.get("first_seen_ts")) or now
        last_ts = _finite_or_none(payload.get("last_seen_ts")) or now

        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            if m_meta[0] == "HARDWARE" and sim_flag:
                return False
            try:
                with self._conn:
                    self._conn.execute(
                        """
                        INSERT INTO survivors (
                            mission_id, timestamp, survivor_id, grid_cell, grid_x, grid_y,
                            x_m, y_m, confidence, status, source,
                            operating_profile, is_simulation, rgb_evidence_time, thermal_evidence_time,
                            first_seen_ts, last_seen_ts, confirmed_human, coord_frame, uncertainty_m, source_channel
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        ON CONFLICT(mission_id, survivor_id) DO UPDATE SET
                            grid_cell = excluded.grid_cell,
                            grid_x = COALESCE(excluded.grid_x, survivors.grid_x),
                            grid_y = COALESCE(excluded.grid_y, survivors.grid_y),
                            x_m = COALESCE(excluded.x_m, survivors.x_m),
                            y_m = COALESCE(excluded.y_m, survivors.y_m),
                            confidence = CASE
                                WHEN excluded.status = 'CONFIRMED' THEN MAX(COALESCE(survivors.confidence, 0.0), COALESCE(excluded.confidence, 0.0))
                                ELSE COALESCE(excluded.confidence, survivors.confidence)
                            END,
                            status = excluded.status,
                            source = excluded.source,
                            rgb_evidence_time = COALESCE(survivors.rgb_evidence_time, excluded.rgb_evidence_time),
                            thermal_evidence_time = COALESCE(survivors.thermal_evidence_time, excluded.thermal_evidence_time),
                            last_seen_ts = MAX(COALESCE(survivors.last_seen_ts, 0.0), excluded.last_seen_ts),
                            confirmed_human = excluded.confirmed_human,
                            coord_frame = COALESCE(excluded.coord_frame, survivors.coord_frame),
                            uncertainty_m = COALESCE(excluded.uncertainty_m, survivors.uncertainty_m),
                            source_channel = excluded.source_channel,
                            timestamp = excluded.timestamp
                        """,
                        (
                            mission_id,
                            now,
                            survivor_id,
                            str(payload.get("grid_cell", "UNKNOWN")),
                            int(payload["grid_x"]) if payload.get("grid_x") is not None else None,
                            int(payload["grid_y"]) if payload.get("grid_y") is not None else None,
                            _finite_or_none(payload.get("local_x", payload.get("x_m"))),
                            _finite_or_none(payload.get("local_y", payload.get("y_m"))),
                            _finite_or_none(payload.get("confidence")),
                            raw_status,
                            str(payload.get("source", "THERMAL")).upper().strip(),
                            m_meta[0],
                            m_meta[1],
                            payload.get("rgb_evidence_time"),
                            payload.get("thermal_evidence_time"),
                            first_ts,
                            last_ts,
                            1 if is_confirmed else 0,
                            str(payload.get("coord_frame", "map")),
                            _finite_or_none(payload.get("uncertainty_m")),
                            str(payload.get("source_channel", "ROS2")),
                        ),
                    )
                    self._conn.execute(
                        "UPDATE missions SET survivor_count = ("
                        "SELECT COUNT(*) FROM survivors WHERE mission_id = ? AND confirmed_human = 1 "
                        "AND status IN ('CONFIRMED', 'TRACKING', 'LOST', 'REACQUIRED')"
                        "), updated_at = ? WHERE mission_id = ?",
                        (mission_id, now, mission_id),
                    )
                    self._conn.execute(
                        """
                        INSERT INTO survivor_observations (
                            mission_id, timestamp, survivor_id, grid_cell, x_m, y_m, confidence,
                            status, source, confirmed_human, coord_frame, uncertainty_m,
                            source_channel, operating_profile, is_simulation
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            now,
                            survivor_id,
                            str(payload.get("grid_cell", "UNKNOWN")),
                            _finite_or_none(payload.get("local_x", payload.get("x_m"))),
                            _finite_or_none(payload.get("local_y", payload.get("y_m"))),
                            _finite_or_none(payload.get("confidence")),
                            raw_status,
                            str(payload.get("source", "THERMAL")).upper().strip(),
                            1 if is_confirmed else 0,
                            str(payload.get("coord_frame", "map")),
                            _finite_or_none(payload.get("uncertainty_m")),
                            str(payload.get("source_channel", "ROS2")),
                            m_meta[0],
                            m_meta[1],
                        ),
                    )
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error upserting survivor: {e}")
                return False

    def _insert_event_locked(
        self,
        mission_id: Optional[str],
        ts: float,
        level: str,
        category: str,
        message: str,
        *,
        allow_duplicate: bool = False,
    ) -> bool:
        dedup_hash = hashlib.sha256(f"{level}|{category}|{message}".encode("utf-8")).hexdigest()[:16]
        if not allow_duplicate and self.event_dedup_window_sec > 0.0:
            prev_ts = self._last_event_by_hash.get((mission_id, dedup_hash))
            if prev_ts is not None and (ts - prev_ts) < self.event_dedup_window_sec:
                return False

        if mission_id is not None and self._get_mission_profile_locked(mission_id) is None:
            mission_id = None

        dt_str = datetime.fromtimestamp(ts).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        self._conn.execute(
            "INSERT INTO events (mission_id, timestamp, datetime_str, level, category, message, dedup_hash) "
            "VALUES (?, ?, ?, ?, ?, ?, ?)",
            (mission_id, ts, dt_str, str(level), str(category), str(message), dedup_hash),
        )
        self._last_event_by_hash[(mission_id, dedup_hash)] = ts
        return True

    def record_event_dict(
        self,
        mission_id: Optional[str],
        level: str,
        category: str,
        message: str,
        *,
        timestamp: Optional[float] = None,
        allow_duplicate: bool = False,
    ) -> bool:
        ts = _finite_float(timestamp, time.time())
        with self._lock:
            try:
                with self._conn:
                    ok = self._insert_event_locked(
                        mission_id, ts, level, category, message, allow_duplicate=allow_duplicate
                    )
                if ok:
                    self._write_ops_since_ckpt += 1
                    if self._write_ops_since_ckpt >= self.wal_auto_checkpoint_writes:
                        self._prune_rate_caches(ts)
                        self.checkpoint_wal("PASSIVE")
                return ok
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error recording event: {e}")
                return False

    def record_failsafe_event(
        self,
        mission_id: str,
        failsafe_type: str,
        severity: str,
        action_taken: str,
        details: Optional[Dict[str, Any]] = None,
    ) -> bool:
        if not mission_id:
            return False
        now = time.time()
        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            try:
                with self._conn:
                    self._conn.execute(
                        """
                        INSERT INTO failsafe_events (
                            mission_id, timestamp, failsafe_type, severity, action_taken,
                            operating_profile, is_simulation, details_json
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            now,
                            str(failsafe_type),
                            str(severity),
                            str(action_taken),
                            m_meta[0],
                            m_meta[1],
                            json.dumps(details or {}),
                        ),
                    )
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error recording failsafe: {e}")
                return False

    def record_system_health(self, mission_id: str, health_payload: Dict[str, Any], *, force: bool = False) -> bool:
        if not mission_id or not isinstance(health_payload, dict):
            return False
        now = time.time()
        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            if not force and (now - self._last_health_ts_by_mission.get(mission_id, 0.0)) < 5.0:
                return False
            try:
                with self._conn:
                    self._conn.execute(
                        """
                        INSERT INTO system_health_records (
                            mission_id, timestamp, operating_profile, is_simulation, hardware_available, payload_json
                        ) VALUES (?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            now,
                            m_meta[0],
                            m_meta[1],
                            1 if bool(health_payload.get("hardware_available", False)) else 0,
                            json.dumps(health_payload),
                        ),
                    )
                self._last_health_ts_by_mission[mission_id] = now
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error recording system health: {e}")
                return False

    def record_comm_stats(self, mission_id: str, rf_payload: Dict[str, Any], *, force: bool = False) -> bool:
        if not mission_id or not isinstance(rf_payload, dict):
            return False
        now = time.time()
        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            if not force and (now - self._last_comm_ts_by_mission.get(mission_id, 0.0)) < 5.0:
                return False
            try:
                with self._conn:
                    self._conn.execute(
                        """
                        INSERT INTO comm_stats (
                            mission_id, timestamp, operating_profile, is_simulation,
                            connected, link_state, rssi_dbm, packet_loss_pct, latency_ms,
                            packets_received, packets_lost, corrupt_packets,
                            reconnect_attempts, rejected_video_packets, transport_mode, is_virtual,
                            configured_port, duplicate_packets, dropped_packets, pending_acks,
                            queue_depth, last_error
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            now,
                            m_meta[0],
                            m_meta[1],
                            1 if bool(rf_payload.get("connected", False)) else 0,
                            str(rf_payload.get("link_state", "UNKNOWN")),
                            _finite_or_none(rf_payload.get("rssi_dbm")),
                            _finite_or_none(rf_payload.get("packet_loss_pct")),
                            _finite_or_none(rf_payload.get("latency_ms")),
                            int(rf_payload.get("packets_received", 0) or 0),
                            int(rf_payload.get("packets_lost", 0) or 0),
                            int(rf_payload.get("corrupt_packets", 0) or 0),
                            int(rf_payload.get("reconnect_attempts", 0) or 0),
                            int(rf_payload.get("rejected_video_packets", 0) or 0),
                            str(rf_payload.get("transport_mode", "UNKNOWN")),
                            1 if bool(rf_payload.get("is_virtual", m_meta[1] == 1)) else 0,
                            str(rf_payload.get("configured_port", "") or ""),
                            int(rf_payload.get("duplicate_packets", 0) or 0),
                            int(rf_payload.get("dropped_packets", 0) or 0),
                            int(rf_payload.get("pending_acks", 0) or 0),
                            int(rf_payload.get("queue_depth", 0) or 0),
                            str(rf_payload.get("last_error", "") or "") or None,
                        ),
                    )
                self._last_comm_ts_by_mission[mission_id] = now
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error recording comm stats: {e}")
                return False

    def save_occupancy_map(self, mission_id: str, map_payload: Dict[str, Any], *, is_final: bool = False) -> bool:
        if not mission_id or not isinstance(map_payload, dict):
            return False
        now = _finite_float(map_payload.get("timestamp"), time.time())
        with self._lock:
            m_meta = self._get_mission_profile_locked(mission_id)
            if m_meta is None:
                return False
            if m_meta[0] == "HARDWARE" and bool(map_payload.get("is_simulation", False)):
                return False
            try:
                with self._conn:
                    if is_final:
                        self._conn.execute(
                            "UPDATE occupancy_maps SET is_final = 0 WHERE mission_id = ?",
                            (mission_id,),
                        )
                    self._conn.execute(
                        """
                        INSERT INTO occupancy_maps (
                            mission_id, timestamp, width, height, resolution, origin_x, origin_y,
                            is_simulation, slam_mode, occupied_cells_json, free_cells_json,
                            explored_bounds_json, is_final
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission_id,
                            now,
                            int(map_payload.get("width", 400)),
                            int(map_payload.get("height", 400)),
                            _finite_float(map_payload.get("resolution"), 0.05),
                            _finite_float(map_payload.get("origin_x"), 0.0),
                            _finite_float(map_payload.get("origin_y"), 0.0),
                            m_meta[1],
                            str(map_payload.get("slam_mode", "")),
                            json.dumps(map_payload.get("occupied_cells", [])),
                            json.dumps(map_payload.get("free_cells", [])),
                            json.dumps(map_payload.get("explored_bounds", {})),
                            1 if is_final else 0,
                        ),
                    )
                    # Keep bounded storage per mission (retain up to 120 intermediate snapshots + final)
                    self._conn.execute(
                        """
                        DELETE FROM occupancy_maps
                        WHERE mission_id = ? AND is_final = 0 AND id NOT IN (
                            SELECT id FROM occupancy_maps
                            WHERE mission_id = ? AND is_final = 0
                            ORDER BY timestamp DESC, id DESC LIMIT 120
                        )
                        """,
                        (mission_id, mission_id),
                    )
                return True
            except sqlite3.Error as e:
                print(f"[MissionLogger] Error saving occupancy map: {e}")
                return False

    def finalize_mission_summary(
        self,
        mission_id: str,
        *,
        final_status: Optional[str] = None,
        end_timestamp: Optional[float] = None,
    ) -> Optional[Dict[str, Any]]:
        if not mission_id:
            return None
        now = float(end_timestamp if end_timestamp is not None else time.time())
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM missions WHERE mission_id = ?", (mission_id,))
            m_row = cur.fetchone()
            if m_row is None:
                return None

            status = final_status or str(m_row["status"])
            start_ts = float(m_row["start_timestamp"])
            end_ts = float(m_row["end_timestamp"] or now)
            dur = round(max(0.0, end_ts - start_ts), 2)

            cur.execute(
                "SELECT COUNT(*) FROM survivors WHERE mission_id = ? AND confirmed_human = 1 "
                "AND status IN ('CONFIRMED', 'TRACKING', 'LOST', 'REACQUIRED')",
                (mission_id,),
            )
            surv_count = int(cur.fetchone()[0] or 0)
            cur.execute(
                "SELECT COUNT(*) FROM survivors WHERE mission_id = ? AND (confirmed_human = 0 OR status = 'UNCONFIRMED')",
                (mission_id,),
            )
            unconfirmed_count = int(cur.fetchone()[0] or 0)
            cur.execute("SELECT COUNT(*) FROM events WHERE mission_id = ?", (mission_id,))
            evt_count = int(cur.fetchone()[0] or 0)
            cur.execute("SELECT COUNT(*) FROM failsafe_events WHERE mission_id = ?", (mission_id,))
            fs_count = int(cur.fetchone()[0] or 0)

            cur.execute(
                "SELECT x_m, y_m, altitude_m, battery_pct FROM telemetry WHERE mission_id = ? ORDER BY timestamp ASC",
                (mission_id,),
            )
            t_rows = cur.fetchall()
            telem_samples = len(t_rows)
            max_alt = None
            min_batt = None
            dist_traveled = 0.0 if telem_samples > 0 else None
            prev_xy = None
            for tr in t_rows:
                alt = _finite_or_none(tr["altitude_m"])
                if alt is not None:
                    max_alt = alt if max_alt is None else max(max_alt, alt)
                bp = _finite_or_none(tr["battery_pct"])
                if bp is not None:
                    min_batt = bp if min_batt is None else min(min_batt, bp)
                tx, ty = _finite_or_none(tr["x_m"]), _finite_or_none(tr["y_m"])
                if tx is not None and ty is not None:
                    if prev_xy is not None:
                        dist_traveled = (dist_traveled or 0.0) + math.hypot(tx - prev_xy[0], ty - prev_xy[1])
                    prev_xy = (tx, ty)

            summary = {
                "mission_id": mission_id,
                "mission_name": str(m_row["mission_name"]),
                "operating_profile": str(m_row["operating_profile"]),
                "is_simulation": bool(m_row["is_simulation"]),
                "final_status": status,
                "start_timestamp": start_ts,
                "end_timestamp": end_ts,
                "duration_sec": dur,
                "survivor_count": surv_count,
                "unconfirmed_count": unconfirmed_count,
                "telemetry_samples": telem_samples,
                "event_count": evt_count,
                "failsafe_count": fs_count,
                "max_altitude_m": round(max_alt, 2) if max_alt is not None else None,
                "distance_traveled_m": round(dist_traveled, 2) if dist_traveled is not None else None,
                "min_battery_pct": round(min_batt, 1) if min_batt is not None else None,
                "generated_at": now,
            }
            summary_json = json.dumps(summary)
            with self._conn:
                self._conn.execute(
                    """
                    UPDATE missions
                    SET status = ?, end_timestamp = ?, duration_sec = ?, survivor_count = ?,
                        summary_json = ?, updated_at = ?
                    WHERE mission_id = ?
                    """,
                    (status, end_ts, dur, surv_count, summary_json, now, mission_id),
                )
                self._conn.execute(
                    """
                    INSERT OR REPLACE INTO mission_summaries (
                        mission_id, generated_at, operating_profile, is_simulation,
                        final_status, duration_sec, survivor_count, telemetry_samples,
                        event_count, failsafe_count, max_altitude_m, distance_traveled_m,
                        min_battery_pct, summary_json
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        mission_id,
                        now,
                        summary["operating_profile"],
                        1 if summary["is_simulation"] else 0,
                        status,
                        dur,
                        surv_count,
                        telem_samples,
                        evt_count,
                        fs_count,
                        summary["max_altitude_m"],
                        summary["distance_traveled_m"],
                        summary["min_battery_pct"],
                        summary_json,
                    ),
                )
            return summary

    # ------------------------------------------------------------------
    # Legacy PySide6/Test-Compatible Synchronous Slots
    # ------------------------------------------------------------------

    @Slot(object)
    def log_event(self, event: MissionEvent):
        self.record_event_dict(
            self._active_mission_id,
            event.level,
            event.category,
            event.message,
            timestamp=event.timestamp,
        )

    @Slot(object)
    def log_telemetry(self, telem: TelemetryData):
        with self._lock:
            if self._active_mission_id is None:
                self.start_mission(mission_name="Legacy Session", operating_profile="SIMULATION", status="ACTIVE")
            assert self._active_mission_id is not None
            self.record_telemetry_dict(
                self._active_mission_id,
                {
                    "timestamp": telem.timestamp,
                    "flight_mode": telem.flight_mode,
                    "armed": telem.armed,
                    "x": telem.x_m,
                    "y": telem.y_m,
                    "z": telem.z_m,
                    "altitude": telem.altitude_m,
                    "velocity": telem.ground_speed_mps,
                    "heading": telem.heading_deg,
                    "roll": telem.roll_deg,
                    "pitch": telem.pitch_deg,
                    "yaw": telem.yaw_deg,
                    "battery_v": telem.battery_voltage_v,
                    "battery_pct": telem.battery_percentage,
                    "battery_a": telem.battery_current_a,
                },
                force=True,
            )

    @Slot(object)
    def log_survivor(self, detection: SurvivorDetection):
        with self._lock:
            if self._active_mission_id is None:
                self.start_mission(mission_name="Legacy Session", operating_profile="SIMULATION", status="ACTIVE")
            assert self._active_mission_id is not None
            is_sim = "SIM" in str(detection.source).upper()
            self.upsert_survivor(
                self._active_mission_id,
                {
                    "id": detection.survivor_id,
                    "grid_cell": detection.grid_cell,
                    "local_x": detection.x,
                    "local_y": detection.y,
                    "confidence": detection.confidence,
                    "status": detection.status,
                    "source": detection.source,
                },
                operating_profile="SIMULATION" if is_sim else "HARDWARE",
                is_simulation=is_sim,
            )

    def get_recent_events(self, limit: int = 100) -> List[Dict[str, Any]]:
        try:
            with self._lock:
                cur = self._conn.cursor()
                cur.execute(
                    "SELECT mission_id, timestamp, datetime_str, level, category, message FROM events ORDER BY id DESC LIMIT ?",
                    (max(1, min(1000, int(limit))),),
                )
                return [dict(r) for r in reversed(cur.fetchall())]
        except sqlite3.Error as e:
            print(f"[MissionLogger] Error reading events: {e}")
            return []

    # ------------------------------------------------------------------
    # Read-Only Query APIs (Pagination & Filtering)
    # ------------------------------------------------------------------

    def list_missions(
        self,
        *,
        limit: int = 25,
        offset: int = 0,
        profile: Optional[str] = None,
        status: Optional[str] = None,
        search: Optional[str] = None,
    ) -> Dict[str, Any]:
        safe_limit = max(1, min(200, int(limit)))
        safe_offset = max(0, int(offset))
        clauses = []
        params: List[Any] = []
        if profile and profile.upper().strip() in ("SIMULATION", "HARDWARE"):
            clauses.append("operating_profile = ?")
            params.append(profile.upper().strip())
        if status and status.strip() and status.upper().strip() != "ALL":
            clauses.append("status = ?")
            params.append(status.upper().strip())
        if search and search.strip():
            like = f"%{search.strip()}%"
            clauses.append("(mission_id LIKE ? OR mission_name LIKE ? OR status LIKE ?)")
            params.extend([like, like, like])

        where_sql = (" WHERE " + " AND ".join(clauses)) if clauses else ""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(f"SELECT COUNT(*) FROM missions{where_sql}", tuple(params))
            total = int(cur.fetchone()[0] or 0)
            cur.execute(
                f"""
                SELECT mission_id, mission_name, start_timestamp, end_timestamp, duration_sec,
                       operating_profile, is_simulation, status, slam_mode, survivor_count,
                       summary_json, created_at, updated_at
                FROM missions{where_sql}
                ORDER BY start_timestamp DESC
                LIMIT ? OFFSET ?
                """,
                tuple(params) + (safe_limit, safe_offset),
            )
            items = []
            for row in cur.fetchall():
                item = dict(row)
                item["is_simulation"] = bool(item["is_simulation"])
                raw_sum = item.pop("summary_json", None)
                item["summary"] = json.loads(raw_sum) if raw_sum else None
                raw_gm = item.pop("grid_metadata_json", None)
                item["grid_metadata"] = json.loads(raw_gm) if raw_gm else dict(LEGACY_GRID_METADATA)
                raw_tm = item.pop("competition_timer_json", None)
                item["competition_timer"] = json.loads(raw_tm) if raw_tm else None
                raw_ev = item.pop("competition_evidence_json", None)
                item["has_competition_evidence"] = bool(raw_ev)
                items.append(item)
            return {
                "missions": items,
                "total": total,
                "limit": safe_limit,
                "offset": safe_offset,
            }

    def get_mission(self, mission_id: str) -> Optional[Dict[str, Any]]:
        if not mission_id:
            return None
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM missions WHERE mission_id = ?", (mission_id,))
            row = cur.fetchone()
            if row is None:
                return None
            data = dict(row)
            data["is_simulation"] = bool(data["is_simulation"])
            raw_sum = data.pop("summary_json", None)
            data["summary"] = json.loads(raw_sum) if raw_sum else None
            raw_gm = data.pop("grid_metadata_json", None)
            data["grid_metadata"] = json.loads(raw_gm) if raw_gm else dict(LEGACY_GRID_METADATA)
            raw_tm = data.pop("competition_timer_json", None)
            data["competition_timer"] = json.loads(raw_tm) if raw_tm else None
            raw_ev = data.pop("competition_evidence_json", None)
            data["competition_evidence"] = json.loads(raw_ev) if raw_ev else None
            return data

    def get_mission_survivors(self, mission_id: str, *, limit: int = 200, offset: int = 0) -> Dict[str, Any]:
        safe_limit = max(1, min(500, int(limit)))
        safe_offset = max(0, int(offset))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT COUNT(*) FROM survivors WHERE mission_id = ?", (mission_id,))
            total = int(cur.fetchone()[0] or 0)
            cur.execute(
                """
                SELECT survivor_id, grid_cell, grid_x, grid_y, x_m, y_m, confidence,
                       status, source, operating_profile, is_simulation,
                       rgb_evidence_time, thermal_evidence_time, first_seen_ts, last_seen_ts,
                       confirmed_human, coord_frame, uncertainty_m, source_channel, timestamp
                FROM survivors
                WHERE mission_id = ?
                ORDER BY confirmed_human DESC, survivor_id ASC, id ASC
                LIMIT ? OFFSET ?
                """,
                (mission_id, safe_limit, safe_offset),
            )
            confirmed_list = []
            unconfirmed_list = []
            for r in cur.fetchall():
                d = dict(r)
                d["id"] = d["survivor_id"]
                d["local_x"] = d["x_m"]
                d["local_y"] = d["y_m"]
                d["is_simulation"] = bool(d["is_simulation"])
                d["confirmed_human"] = bool(d.get("confirmed_human", 1))
                if not d["confirmed_human"] or str(d.get("status", "")).upper() == "UNCONFIRMED":
                    unconfirmed_list.append(d)
                else:
                    confirmed_list.append(d)
            confirmed_count = sum(
                1 for d in confirmed_list
                if str(d.get("status", "")).upper() in ("CONFIRMED", "TRACKING", "LOST", "REACQUIRED")
            )
            return {
                "survivors": confirmed_list,
                "unconfirmed_observations": unconfirmed_list,
                "confirmed_count": confirmed_count,
                "unconfirmed_count": len(unconfirmed_list),
                "total": total,
                "limit": safe_limit,
                "offset": safe_offset,
            }

    def get_mission_events(
        self,
        mission_id: str,
        *,
        limit: int = 200,
        offset: int = 0,
        level: Optional[str] = None,
    ) -> Dict[str, Any]:
        safe_limit = max(1, min(1000, int(limit)))
        safe_offset = max(0, int(offset))
        clauses = ["mission_id = ?"]
        params: List[Any] = [mission_id]
        if level and level.strip():
            clauses.append("level = ?")
            params.append(level.upper().strip())
        where_sql = " WHERE " + " AND ".join(clauses)
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(f"SELECT COUNT(*) FROM events{where_sql}", tuple(params))
            total = int(cur.fetchone()[0] or 0)
            cur.execute(
                f"SELECT id, timestamp, datetime_str, level, category, message FROM events{where_sql} "
                "ORDER BY id ASC LIMIT ? OFFSET ?",
                tuple(params) + (safe_limit, safe_offset),
            )
            return {
                "events": [dict(r) for r in cur.fetchall()],
                "total": total,
                "limit": safe_limit,
                "offset": safe_offset,
            }

    def get_mission_failsafes(self, mission_id: str) -> List[Dict[str, Any]]:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                "SELECT id, timestamp, failsafe_type, severity, action_taken, operating_profile, is_simulation, details_json "
                "FROM failsafe_events WHERE mission_id = ? ORDER BY id ASC",
                (mission_id,),
            )
            out = []
            for r in cur.fetchall():
                d = dict(r)
                d["is_simulation"] = bool(d["is_simulation"])
                raw = d.pop("details_json", None)
                d["details"] = json.loads(raw) if raw else {}
                out.append(d)
            return out

    def get_mission_telemetry(self, mission_id: str, *, limit: int = 500, offset: int = 0) -> Dict[str, Any]:
        safe_limit = max(1, min(5000, int(limit)))
        safe_offset = max(0, int(offset))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT COUNT(*) FROM telemetry WHERE mission_id = ?", (mission_id,))
            total = int(cur.fetchone()[0] or 0)
            cur.execute(
                """
                SELECT id, timestamp, flight_mode, armed, x_m, y_m, z_m, altitude_m,
                       speed_mps, heading_deg, roll_deg, pitch_deg, yaw_deg,
                       battery_v, battery_pct, battery_a, grid_cell, operating_profile, is_simulation,
                       telemetry_source, mav_sysid, mav_compid, original_timestamp,
                       receive_timestamp, coord_frame, localization_verified, estimator_status
                FROM telemetry
                WHERE mission_id = ?
                ORDER BY timestamp ASC, id ASC
                LIMIT ? OFFSET ?
                """,
                (mission_id, safe_limit, safe_offset),
            )
            items = []
            for r in cur.fetchall():
                d = dict(r)
                d["armed"] = bool(d["armed"])
                d["is_simulation"] = bool(d["is_simulation"])
                d["localization_verified"] = bool(d["localization_verified"]) if d.get("localization_verified") is not None else True
                items.append(d)
            trajectory = [
                {
                    "timestamp": it["timestamp"],
                    "x": it["x_m"],
                    "y": it["y_m"],
                    "z": it["z_m"],
                    "altitude": it["altitude_m"],
                    "flight_mode": it["flight_mode"],
                }
                for it in items
                if it["x_m"] is not None and it["y_m"] is not None
            ]
            return {
                "telemetry": items,
                "trajectory": trajectory,
                "total": total,
                "limit": safe_limit,
                "offset": safe_offset,
            }

    def get_mission_map(self, mission_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT id, mission_id, timestamp, width, height, resolution, origin_x, origin_y,
                       is_simulation, slam_mode, occupied_cells_json, free_cells_json,
                       explored_bounds_json, is_final
                FROM occupancy_maps
                WHERE mission_id = ?
                ORDER BY is_final DESC, id DESC
                LIMIT 1
                """,
                (mission_id,),
            )
            row = cur.fetchone()
            if row is None:
                return None
            return {
                "mission_id": row["mission_id"],
                "timestamp": row["timestamp"],
                "width": row["width"],
                "height": row["height"],
                "resolution": row["resolution"],
                "origin_x": row["origin_x"],
                "origin_y": row["origin_y"],
                "is_simulation": bool(row["is_simulation"]),
                "slam_mode": row["slam_mode"],
                "occupied_cells": json.loads(row["occupied_cells_json"]),
                "free_cells": json.loads(row["free_cells_json"]),
                "explored_bounds": json.loads(row["explored_bounds_json"] or "{}"),
                "is_final": bool(row["is_final"]),
            }

    def get_mission_maps(self, mission_id: str, *, limit: int = 120) -> List[Dict[str, Any]]:
        """Returns recorded occupancy map snapshots chronologically (oldest to newest)."""
        safe_limit = max(1, min(500, int(limit)))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT id, mission_id, timestamp, width, height, resolution, origin_x, origin_y,
                       is_simulation, slam_mode, occupied_cells_json, free_cells_json,
                       explored_bounds_json, is_final
                FROM occupancy_maps
                WHERE mission_id = ?
                ORDER BY timestamp ASC, id ASC
                LIMIT ?
                """,
                (mission_id, safe_limit),
            )
            out = []
            for row in cur.fetchall():
                out.append({
                    "id": row["id"],
                    "mission_id": row["mission_id"],
                    "timestamp": row["timestamp"],
                    "width": row["width"],
                    "height": row["height"],
                    "resolution": row["resolution"],
                    "origin_x": row["origin_x"],
                    "origin_y": row["origin_y"],
                    "is_simulation": bool(row["is_simulation"]),
                    "slam_mode": row["slam_mode"],
                    "occupied_cells": json.loads(row["occupied_cells_json"]),
                    "free_cells": json.loads(row["free_cells_json"]),
                    "explored_bounds": json.loads(row["explored_bounds_json"] or "{}"),
                    "is_final": bool(row["is_final"]),
                })
            return out

    def get_mission_survivor_history(self, mission_id: str, *, limit: int = 1000) -> List[Dict[str, Any]]:
        """Returns chronological survivor observation history when recorded."""
        safe_limit = max(1, min(5000, int(limit)))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT id, timestamp, survivor_id, grid_cell, x_m, y_m, confidence,
                       status, source, confirmed_human, coord_frame, uncertainty_m,
                       source_channel, operating_profile, is_simulation
                FROM survivor_observations
                WHERE mission_id = ?
                ORDER BY timestamp ASC, id ASC
                LIMIT ?
                """,
                (mission_id, safe_limit),
            )
            out = []
            for r in cur.fetchall():
                d = dict(r)
                d["id"] = d["survivor_id"]
                d["local_x"] = d["x_m"]
                d["local_y"] = d["y_m"]
                d["confirmed_human"] = bool(d["confirmed_human"])
                d["is_simulation"] = bool(d["is_simulation"])
                out.append(d)
            return out

    def get_mission_comm_stats(self, mission_id: str, *, limit: int = 50) -> List[Dict[str, Any]]:
        safe_limit = max(1, min(500, int(limit)))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                "SELECT * FROM comm_stats WHERE mission_id = ? ORDER BY id DESC LIMIT ?",
                (mission_id, safe_limit),
            )
            out = []
            for r in reversed(cur.fetchall()):
                d = dict(r)
                d["connected"] = bool(d["connected"])
                d["is_simulation"] = bool(d["is_simulation"])
                d["is_virtual"] = bool(d["is_virtual"])
                out.append(d)
            return out

    def get_mission_health_records(self, mission_id: str, *, limit: int = 50) -> List[Dict[str, Any]]:
        safe_limit = max(1, min(500, int(limit)))
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                "SELECT id, timestamp, operating_profile, is_simulation, hardware_available, payload_json "
                "FROM system_health_records WHERE mission_id = ? ORDER BY id DESC LIMIT ?",
                (mission_id, safe_limit),
            )
            out = []
            for r in reversed(cur.fetchall()):
                d = dict(r)
                d["is_simulation"] = bool(d["is_simulation"])
                d["hardware_available"] = bool(d["hardware_available"])
                d["payload"] = json.loads(d.pop("payload_json"))
                out.append(d)
            return out

    def get_mission_summary(self, mission_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT summary_json FROM mission_summaries WHERE mission_id = ?", (mission_id,))
            row = cur.fetchone()
            if row is not None and row["summary_json"]:
                return json.loads(row["summary_json"])
            return self.finalize_mission_summary(mission_id)

    def backup_database(self, backup_path: Path) -> Path:
        """Creates a hot SQLite backup safely using sqlite3 Connection.backup."""
        target = Path(backup_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        with self._lock:
            dst = sqlite3.connect(str(target), timeout=10.0)
            try:
                self._conn.backup(dst)
                dst.commit()
            finally:
                dst.close()
        return target

    # ------------------------------------------------------------------
    # Non-Blocking Asyncio Wrappers (used by GCSServer)
    # ------------------------------------------------------------------

    async def async_call(self, fn, *args, **kwargs):
        if self._closed:
            return None
        loop = asyncio.get_running_loop()
        return await loop.run_in_executor(self._executor, lambda: fn(*args, **kwargs))

    def _prune_rate_caches(self, now: float) -> None:
        if len(self._last_event_by_hash) > 512:
            cutoff = now - max(60.0, self.event_dedup_window_sec * 10.0)
            self._last_event_by_hash = {k: v for k, v in self._last_event_by_hash.items() if v >= cutoff}
            if len(self._last_event_by_hash) > 512:
                self._last_event_by_hash.clear()
        for mp in (self._last_telemetry_ts_by_mission, self._last_health_ts_by_mission, self._last_comm_ts_by_mission):
            if len(mp) > 256:
                oldest = sorted(mp.items(), key=lambda kv: kv[1])[:len(mp) - 128]
                for k, _ in oldest:
                    mp.pop(k, None)

    def checkpoint_wal(self, mode: str = "PASSIVE") -> Tuple[int, int, int]:
        """Executes SQLite WAL checkpoint safely (PASSIVE, FULL, RESTART, or TRUNCATE)."""
        norm_mode = str(mode or "PASSIVE").upper().strip()
        if norm_mode not in ("PASSIVE", "FULL", "RESTART", "TRUNCATE"):
            norm_mode = "PASSIVE"
        with self._lock:
            if self._closed:
                return (0, 0, 0)
            cur = self._conn.cursor()
            cur.execute(f"PRAGMA wal_checkpoint({norm_mode});")
            row = cur.fetchone()
            self._write_ops_since_ckpt = 0
            return (int(row[0]), int(row[1]), int(row[2])) if row else (0, 0, 0)

    def check_integrity(self) -> Dict[str, Any]:
        """Runs SQLite PRAGMA integrity_check and foreign_key_check safely."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("PRAGMA integrity_check;")
            ic_rows = [str(r[0]) for r in cur.fetchall()]
            cur.execute("PRAGMA foreign_key_check;")
            fk_rows = [tuple(r) for r in cur.fetchall()]
            cur.execute("PRAGMA journal_mode;")
            jm = str(cur.fetchone()[0])
            wal_path = Path(f"{self.db_path}-wal")
            return {
                "integrity_ok": (ic_rows == ["ok"]),
                "integrity_messages": ic_rows,
                "foreign_key_ok": (len(fk_rows) == 0),
                "foreign_key_violations": len(fk_rows),
                "journal_mode": jm,
                "db_bytes": self.db_path.stat().st_size if self.db_path.exists() else 0,
                "wal_bytes": wal_path.stat().st_size if wal_path.exists() else 0,
            }

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            try:
                self._conn.commit()
                self._conn.execute("PRAGMA wal_checkpoint(TRUNCATE);")
            except Exception:
                pass
            self._closed = True
            try:
                self._conn.close()
            except Exception:
                pass
        try:
            self._executor.shutdown(wait=True, cancel_futures=False)
        except Exception:
            pass
