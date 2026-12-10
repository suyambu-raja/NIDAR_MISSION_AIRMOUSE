"""
Mission Data & Report Exporter for NIDAR AirMouse GCS.
Exports SQLite mission records to CSV, JSON, occupancy map JSON, and printable HTML summaries,
with strict path-traversal protection and HTML escaping.
"""
from __future__ import annotations

import csv
from datetime import datetime
import html
import io
import json
from pathlib import Path
import re
import sqlite3
from typing import Any, Dict, List, Optional


SAFE_ID_RE = re.compile(r"^[A-Za-z0-9._-]{1,80}$")
VALID_EXPORT_FORMATS = frozenset({"json", "csv", "summary", "map", "html", "printable", "evidence"})
VALID_CSV_DATASETS = frozenset({"summary", "telemetry", "survivors", "events", "all"})


def _fmt_ts(ts: Optional[float]) -> str:
    if ts is None:
        return "UNAVAILABLE"
    try:
        return datetime.fromtimestamp(float(ts)).strftime("%Y-%m-%d %H:%M:%S")
    except (TypeError, ValueError, OSError):
        return "UNAVAILABLE"


def _fmt_val(val: Any, suffix: str = "") -> str:
    if val is None or val == "":
        return "UNAVAILABLE"
    return f"{val}{suffix}"


class LogExporter:
    """Utility to validate, format, and export mission telemetry, events, survivors, and maps."""

    @staticmethod
    def validate_safe_export_path(base_dir: Path, filename: str) -> Path:
        if not filename or "/" in filename or "\\" in filename or ".." in filename:
            raise ValueError("Unsafe export filename.")
        clean_name = filename.strip()
        if not SAFE_ID_RE.match(clean_name):
            raise ValueError("Export filename contains disallowed characters.")
        resolved_base = Path(base_dir).resolve()
        candidate = (resolved_base / clean_name).resolve()
        if resolved_base not in candidate.parents:
            raise ValueError("Export path escapes configured export directory.")
        return candidate

    @staticmethod
    def validate_mission_id(mission_id: str) -> str:
        if not isinstance(mission_id, str):
            raise ValueError("Invalid mission_id format.")
        cleaned = mission_id.strip()
        if ".." in cleaned or not SAFE_ID_RE.match(cleaned):
            raise ValueError("Invalid mission_id format.")
        return cleaned

    @staticmethod
    def build_mission_json_bundle(logger: Any, mission_id: str) -> Optional[Dict[str, Any]]:
        mid = LogExporter.validate_mission_id(mission_id)
        mission = logger.get_mission(mid)
        if mission is None:
            return None

        summary = logger.get_mission_summary(mid)
        surv_res = logger.get_mission_survivors(mid, limit=500)
        survivors = surv_res["survivors"]
        unconfirmed = surv_res.get("unconfirmed_observations", [])
        confirmed_count = int(surv_res.get("confirmed_count", len(survivors)))
        events = logger.get_mission_events(mid, limit=1000)["events"]
        failsafes = logger.get_mission_failsafes(mid)
        telem_data = logger.get_mission_telemetry(mid, limit=5000)
        comm_stats = logger.get_mission_comm_stats(mid, limit=50)
        health_records = logger.get_mission_health_records(mid, limit=50)
        saved_map = logger.get_mission_map(mid)
        penalties = logger.get_mission_penalties(mid) if hasattr(logger, "get_mission_penalties") else []
        grid_meta = mission.get("grid_metadata") or {}
        cell_sz = grid_meta.get("cell_size_meters", 2.5)
        w_m = grid_meta.get("grid_width_meters", 20.0)
        h_m = grid_meta.get("grid_height_meters", 20.0)
        grid_note = (
            f"Mission recorded on {w_m}m x {h_m}m grid @ {cell_sz}m/cell "
            f"({grid_meta.get('grid_naming', 'UNKNOWN')}; rulebook {grid_meta.get('rulebook_version', 'legacy')})."
        )

        return {
            "export_schema_version": 3,
            "replay_compatible": True,
            "grid_discrepancy_note": grid_note,
            "grid_metadata": grid_meta,
            "exported_at": datetime.now().isoformat(timespec="seconds"),
            "mission": {
                "mission_id": mission["mission_id"],
                "mission_name": mission["mission_name"],
                "operating_profile": mission["operating_profile"],
                "operation_mode": mission.get("operation_mode") or "TRAINING_EVAL",
                "is_simulation": mission["is_simulation"],
                "status": mission["status"],
                "slam_mode": mission.get("slam_mode") or "UNAVAILABLE",
                "start_timestamp": mission["start_timestamp"],
                "start_datetime": _fmt_ts(mission["start_timestamp"]),
                "takeoff_timestamp": mission.get("takeoff_timestamp"),
                "exit_timestamp": mission.get("exit_timestamp"),
                "end_timestamp": mission.get("end_timestamp"),
                "end_datetime": _fmt_ts(mission.get("end_timestamp")),
                "duration_sec": mission.get("duration_sec", 0.0),
                "survivor_count": confirmed_count,
                "unconfirmed_count": len(unconfirmed),
            },
            "summary": summary,
            "survivors": survivors,
            "unconfirmed_observations": unconfirmed,
            "events": events,
            "failsafes": failsafes,
            "penalties": penalties,
            "competition_timer": mission.get("competition_timer"),
            "competition_evidence": mission.get("competition_evidence"),
            "telemetry_total": telem_data["total"],
            "telemetry": telem_data["telemetry"],
            "drone_trajectory": telem_data["trajectory"],
            "communication_stats": comm_stats,
            "system_health_records": health_records,
            "occupancy_map": saved_map,
        }

    @staticmethod
    def build_mission_csv(logger: Any, mission_id: str, dataset: str = "all") -> Optional[str]:
        ds = (dataset or "all").lower().strip()
        if ds not in VALID_CSV_DATASETS:
            raise ValueError(f"Unsupported CSV dataset '{dataset}'.")
        bundle = LogExporter.build_mission_json_bundle(logger, mission_id)
        if bundle is None:
            return None

        buf = io.StringIO()
        writer = csv.writer(buf)
        m = bundle["mission"]
        s = bundle["summary"] or {}

        if ds in ("summary", "all"):
            writer.writerow(["# MISSION SUMMARY"])
            writer.writerow(["Field", "Value"])
            for k, v in (
                ("Mission ID", m["mission_id"]),
                ("Mission Name", m["mission_name"]),
                ("Operating Profile", m["operating_profile"]),
                ("Simulation Data", str(m["is_simulation"])),
                ("Status", m["status"]),
                ("Start Time", m["start_datetime"]),
                ("End Time", m["end_datetime"]),
                ("Duration (s)", _fmt_val(m.get("duration_sec"))),
                ("Confirmed Survivors Found", str(m.get("survivor_count", 0))),
                ("Unconfirmed Observations", str(m.get("unconfirmed_count", 0))),
                ("Final Occupancy Map", "SAVED" if bundle.get("occupancy_map") else "UNAVAILABLE"),
                ("Telemetry Samples", _fmt_val(s.get("telemetry_samples"))),
                ("Max Altitude (m)", _fmt_val(s.get("max_altitude_m"))),
                ("Distance Traveled (m)", _fmt_val(s.get("distance_traveled_m"))),
                ("Min Battery (%)", _fmt_val(s.get("min_battery_pct"))),
                ("Failsafe Count", _fmt_val(s.get("failsafe_count"))),
            ):
                writer.writerow([k, v])
            if ds == "all":
                writer.writerow([])

        if ds in ("survivors", "all"):
            writer.writerow(["# SURVIVOR RECORDS"])
            writer.writerow([
                "SurvivorID", "ConfirmedHuman", "GridCell", "X_m", "Y_m", "CoordFrame",
                "Uncertainty_m", "Confidence", "Status", "Source", "OperatingProfile",
                "FirstSeen", "LastSeen", "RGB_Time", "Thermal_Time"
            ])
            for surv in bundle["survivors"] + bundle.get("unconfirmed_observations", []):
                writer.writerow([
                    surv.get("survivor_id", ""),
                    str(bool(surv.get("confirmed_human", True))),
                    surv.get("grid_cell", ""),
                    _fmt_val(surv.get("x_m")),
                    _fmt_val(surv.get("y_m")),
                    surv.get("coord_frame") or "map",
                    _fmt_val(surv.get("uncertainty_m")),
                    _fmt_val(surv.get("confidence")),
                    surv.get("status", ""),
                    surv.get("source", ""),
                    surv.get("operating_profile", ""),
                    _fmt_ts(surv.get("first_seen_ts")),
                    _fmt_ts(surv.get("last_seen_ts")),
                    _fmt_val(surv.get("rgb_evidence_time")),
                    _fmt_val(surv.get("thermal_evidence_time")),
                ])
            if ds == "all":
                writer.writerow([])

        if ds in ("events", "all"):
            writer.writerow(["# MISSION EVENTS"])
            writer.writerow(["ID", "Timestamp", "DateTime", "Level", "Category", "Message"])
            for ev in bundle["events"]:
                writer.writerow([
                    ev.get("id", ""),
                    ev.get("timestamp", ""),
                    ev.get("datetime_str", ""),
                    ev.get("level", ""),
                    ev.get("category", ""),
                    ev.get("message", ""),
                ])
            if ds == "all":
                writer.writerow([])

        if ds in ("telemetry", "all"):
            writer.writerow(["# TELEMETRY HISTORY"])
            writer.writerow([
                "Timestamp", "FlightMode", "Armed", "X_m", "Y_m", "Z_m",
                "Altitude_m", "Speed_mps", "Heading_deg", "Battery_V", "Battery_Pct",
                "GridCell", "OperatingProfile", "TelemetrySource", "CoordFrame",
                "SysID", "CompID", "OriginalTimestamp", "ReceiveTimestamp"
            ])
            for t in bundle["telemetry"]:
                writer.writerow([
                    t.get("timestamp", ""),
                    t.get("flight_mode", ""),
                    t.get("armed", False),
                    _fmt_val(t.get("x_m")),
                    _fmt_val(t.get("y_m")),
                    _fmt_val(t.get("z_m")),
                    _fmt_val(t.get("altitude_m")),
                    _fmt_val(t.get("speed_mps")),
                    _fmt_val(t.get("heading_deg")),
                    _fmt_val(t.get("battery_v")),
                    _fmt_val(t.get("battery_pct")),
                    _fmt_val(t.get("grid_cell")),
                    t.get("operating_profile", ""),
                    _fmt_val(t.get("telemetry_source")),
                    _fmt_val(t.get("coord_frame")),
                    _fmt_val(t.get("mav_sysid")),
                    _fmt_val(t.get("mav_compid")),
                    _fmt_val(t.get("original_timestamp")),
                    _fmt_val(t.get("receive_timestamp")),
                ])

        return buf.getvalue()

    @staticmethod
    def build_occupancy_map_json(logger: Any, mission_id: str) -> Optional[Dict[str, Any]]:
        mid = LogExporter.validate_mission_id(mission_id)
        mission = logger.get_mission(mid)
        if mission is None:
            return None
        saved_map = logger.get_mission_map(mid)
        if saved_map is None:
            return {
                "mission_id": mid,
                "operating_profile": mission["operating_profile"],
                "is_simulation": mission["is_simulation"],
                "available": False,
                "message": "No occupancy map recorded for this mission.",
            }
        return {
            "available": True,
            "operating_profile": mission["operating_profile"],
            **saved_map,
        }

    @staticmethod
    def build_printable_summary_html(logger: Any, mission_id: str) -> Optional[str]:
        bundle = LogExporter.build_mission_json_bundle(logger, mission_id)
        if bundle is None:
            return None
        m = bundle["mission"]
        s = bundle["summary"] or {}
        esc = html.escape

        all_obs = bundle["survivors"] + bundle.get("unconfirmed_observations", [])
        surv_rows = "".join(
            "<tr>"
            f"<td>{esc(str(r.get('survivor_id', '')))}</td>"
            f"<td>{esc('YES' if r.get('confirmed_human', True) else 'NO (Candidate)')}</td>"
            f"<td>{esc(str(r.get('grid_cell', '')))}</td>"
            f"<td>{esc(_fmt_val(r.get('x_m')))}</td>"
            f"<td>{esc(_fmt_val(r.get('y_m')))}</td>"
            f"<td>{esc(str(r.get('coord_frame') or 'map'))}</td>"
            f"<td>{esc(_fmt_val(r.get('uncertainty_m'), ' m'))}</td>"
            f"<td>{esc(_fmt_val(r.get('confidence')))}</td>"
            f"<td>{esc(str(r.get('source', '')))}</td>"
            f"<td>{esc(str(r.get('status', '')))}</td>"
            f"<td>{esc(_fmt_ts(r.get('first_seen_ts')))}</td>"
            f"<td>{esc(_fmt_ts(r.get('last_seen_ts')))}</td>"
            "</tr>"
            for r in all_obs
        ) or '<tr><td colspan="12">No survivor detections recorded.</td></tr>'

        evt_rows = "".join(
            "<tr>"
            f"<td>{esc(str(e.get('datetime_str', '')))}</td>"
            f"<td>{esc(str(e.get('level', '')))}</td>"
            f"<td>{esc(str(e.get('category', '')))}</td>"
            f"<td>{esc(str(e.get('message', '')))}</td>"
            "</tr>"
            for e in bundle["events"][:200]
        ) or '<tr><td colspan="4">No mission events recorded.</td></tr>'

        profile_label = "SIMULATION (Synthetic / SITL)" if m["is_simulation"] else "HARDWARE (Live System)"
        return (
            "<!DOCTYPE html><html lang='en'><head><meta charset='UTF-8'>"
            f"<title>NIDAR Mission Report — {esc(m['mission_id'])}</title>"
            "<style>"
            "body{font-family:Segoe UI,Arial,sans-serif;margin:24px;color:#111;background:#fff;}"
            "h1,h2{margin:8px 0;color:#0f172a;} .badge{display:inline-block;padding:3px 8px;border-radius:4px;"
            "font-weight:700;font-size:12px;background:#fef3c7;color:#92400e;border:1px solid #f59e0b;}"
            ".badge.hw{background:#dcfce7;color:#166534;border-color:#22c55e;}"
            "table{border-collapse:collapse;width:100%;margin:10px 0 20px;font-size:12px;}"
            "th,td{border:1px solid #cbd5e1;padding:6px 8px;text-align:left;} th{background:#f1f5f9;}"
            "@media print{.no-print{display:none;}}"
            "</style></head><body>"
            "<div class='no-print'><button onclick='window.print()'>Print Report</button></div>"
            f"<h1>NIDAR AirMouse Mission Report</h1>"
            f"<p><span class='badge {'hw' if not m['is_simulation'] else ''}'>{esc(profile_label)}</span></p>"
            "<table><tbody>"
            f"<tr><th>Mission ID</th><td>{esc(m['mission_id'])}</td><th>Mission Name</th><td>{esc(m['mission_name'])}</td></tr>"
            f"<tr><th>Status</th><td>{esc(m['status'])}</td><th>Operating Profile</th><td>{esc(m['operating_profile'])}</td></tr>"
            f"<tr><th>Start Time</th><td>{esc(m['start_datetime'])}</td><th>End Time</th><td>{esc(m['end_datetime'])}</td></tr>"
            f"<tr><th>Duration</th><td>{esc(_fmt_val(m.get('duration_sec'), ' s'))}</td><th>SLAM Mode</th><td>{esc(str(m.get('slam_mode')))}</td></tr>"
            f"<tr><th>Confirmed Survivors</th><td>{esc(str(m.get('survivor_count', 0)))}</td><th>Unconfirmed Candidates</th><td>{esc(str(m.get('unconfirmed_count', 0)))}</td></tr>"
            f"<tr><th>Telemetry Samples</th><td>{esc(_fmt_val(s.get('telemetry_samples')))}</td><th>Final Occupancy Map</th><td>{esc('SAVED' if bundle.get('occupancy_map') else 'UNAVAILABLE')}</td></tr>"
            f"<tr><th>Max Altitude</th><td>{esc(_fmt_val(s.get('max_altitude_m'), ' m'))}</td><th>Distance Traveled</th><td>{esc(_fmt_val(s.get('distance_traveled_m'), ' m'))}</td></tr>"
            f"<tr><th>Min Battery</th><td>{esc(_fmt_val(s.get('min_battery_pct'), '%'))}</td><th>Failsafes</th><td>{esc(_fmt_val(s.get('failsafe_count')))}</td></tr>"
            "</tbody></table>"
            "<h2>Survivor &amp; Thermal Candidate Records</h2>"
            "<table><thead><tr><th>ID</th><th>Confirmed</th><th>Grid</th><th>X (m)</th><th>Y (m)</th><th>Frame</th><th>Uncertainty</th><th>Confidence</th><th>Source</th><th>Status</th><th>First Seen</th><th>Last Seen</th></tr></thead>"
            f"<tbody>{surv_rows}</tbody></table>"
            "<h2>Event Log</h2>"
            "<table><thead><tr><th>Time</th><th>Level</th><th>Category</th><th>Message</th></tr></thead>"
            f"<tbody>{evt_rows}</tbody></table>"
            "</body></html>"
        )

    @staticmethod
    def export_mission_to_dir(
        logger: Any,
        mission_id: str,
        export_dir: Path,
        fmt: str = "json",
        dataset: str = "all",
    ) -> Optional[Path]:
        norm_fmt = (fmt or "json").lower().strip()
        if norm_fmt not in VALID_EXPORT_FORMATS:
            raise ValueError(f"Unsupported export format '{fmt}'.")
        mid = LogExporter.validate_mission_id(mission_id)

        if norm_fmt == "json":
            payload = LogExporter.build_mission_json_bundle(logger, mid)
            if payload is None:
                return None
            out = LogExporter.validate_safe_export_path(export_dir, f"{mid}.json")
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(payload, indent=2), encoding="utf-8")
            return out
        if norm_fmt == "map":
            payload = LogExporter.build_occupancy_map_json(logger, mid)
            if payload is None:
                return None
            out = LogExporter.validate_safe_export_path(export_dir, f"{mid}_map.json")
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(payload, indent=2), encoding="utf-8")
            return out
        if norm_fmt == "evidence":
            bundle = LogExporter.build_mission_json_bundle(logger, mid)
            if bundle is None or not bundle.get("competition_evidence"):
                return None
            out = LogExporter.validate_safe_export_path(export_dir, f"{mid}_evidence.json")
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(bundle["competition_evidence"], indent=2), encoding="utf-8")
            return out
        if norm_fmt in ("html", "printable", "summary"):
            doc = LogExporter.build_printable_summary_html(logger, mid)
            if doc is None:
                return None
            out = LogExporter.validate_safe_export_path(export_dir, f"{mid}_summary.html")
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(doc, encoding="utf-8")
            return out

        csv_text = LogExporter.build_mission_csv(logger, mid, dataset=dataset)
        if csv_text is None:
            return None
        out = LogExporter.validate_safe_export_path(export_dir, f"{mid}_{dataset}.csv")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(csv_text, encoding="utf-8")
        return out

    # ------------------------------------------------------------------
    # Legacy Static Methods (kept compatible for PySide6 desktop dialog)
    # ------------------------------------------------------------------

    @staticmethod
    def export_events_to_csv(db_path: Path, output_file: Path, mission_id: Optional[str] = None) -> bool:
        """Exports the events table (optionally filtered by mission_id) to CSV."""
        try:
            with sqlite3.connect(db_path) as conn:
                cursor = conn.cursor()
                if mission_id:
                    cursor.execute(
                        "SELECT id, timestamp, datetime_str, level, category, message FROM events WHERE mission_id = ? ORDER BY id ASC",
                        (mission_id,),
                    )
                else:
                    cursor.execute("SELECT id, timestamp, datetime_str, level, category, message FROM events ORDER BY id ASC")
                rows = cursor.fetchall()

            output_file.parent.mkdir(parents=True, exist_ok=True)
            with open(output_file, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["ID", "Timestamp", "DateTime", "Level", "Category", "Message"])
                writer.writerows(rows)
            return True
        except Exception as e:
            print(f"[LogExporter] Failed to export events CSV: {e}")
            return False

    @staticmethod
    def export_survivors_to_json(db_path: Path, output_file: Path, mission_id: Optional[str] = None) -> bool:
        """Exports detected survivors to formatted JSON for competition scorekeeping."""
        try:
            with sqlite3.connect(db_path) as conn:
                conn.row_factory = sqlite3.Row
                cursor = conn.cursor()
                if mission_id:
                    cursor.execute(
                        "SELECT survivor_id, grid_cell, x_m, y_m, confidence, status, source, operating_profile, is_simulation, timestamp "
                        "FROM survivors WHERE mission_id = ? ORDER BY id ASC",
                        (mission_id,),
                    )
                else:
                    cursor.execute(
                        "SELECT survivor_id, grid_cell, x_m, y_m, confidence, status, source, operating_profile, is_simulation, timestamp "
                        "FROM survivors ORDER BY id ASC"
                    )
                rows = cursor.fetchall()

            data = [dict(row) for row in rows]
            output_file.parent.mkdir(parents=True, exist_ok=True)
            with open(output_file, "w", encoding="utf-8") as f:
                json.dump({"survivor_detections": data}, f, indent=2)
            return True
        except Exception as e:
            print(f"[LogExporter] Failed to export survivors JSON: {e}")
            return False

    @staticmethod
    def export_telemetry_to_csv(db_path: Path, output_file: Path, mission_id: Optional[str] = None) -> bool:
        """Exports flight telemetry to CSV."""
        try:
            with sqlite3.connect(db_path) as conn:
                cursor = conn.cursor()
                if mission_id:
                    cursor.execute(
                        """
                        SELECT id, timestamp, flight_mode, armed, x_m, y_m, z_m,
                               altitude_m, speed_mps, heading_deg, roll_deg,
                               pitch_deg, yaw_deg, battery_v, battery_pct
                        FROM telemetry WHERE mission_id = ? ORDER BY id ASC
                        """,
                        (mission_id,),
                    )
                else:
                    cursor.execute("""
                        SELECT id, timestamp, flight_mode, armed, x_m, y_m, z_m,
                               altitude_m, speed_mps, heading_deg, roll_deg,
                               pitch_deg, yaw_deg, battery_v, battery_pct
                        FROM telemetry ORDER BY id ASC
                    """)
                rows = cursor.fetchall()

            output_file.parent.mkdir(parents=True, exist_ok=True)
            with open(output_file, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "ID", "Timestamp", "FlightMode", "Armed", "X_m", "Y_m", "Z_m",
                    "Altitude_m", "Speed_mps", "Heading_deg", "Roll_deg",
                    "Pitch_deg", "Yaw_deg", "Battery_V", "Battery_Pct"
                ])
                writer.writerows(rows)
            return True
        except Exception as e:
            print(f"[LogExporter] Failed to export telemetry CSV: {e}")
            return False
