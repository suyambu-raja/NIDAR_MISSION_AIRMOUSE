#!/usr/bin/env python3
"""
collect_diagnostics.py — NIDAR AirMouse Log & Diagnostic Collector
==================================================================
Collects system health metrics, hardware sensor check output, and recent logs
into a local timestamped folder under logs/diagnostics_<timestamp>/.
"""
import json
import os
import platform
import shutil
import time
from pathlib import Path

from verify_hardware_sensors import check_environment


def collect_diagnostics(root_dir: Path) -> Path:
    ts = time.strftime("%Y%m%d_%H%M%S")
    out_dir = root_dir / "logs" / f"diagnostics_{ts}"
    out_dir.mkdir(parents=True, exist_ok=True)

    summary = {
        "timestamp": ts,
        "hostname": platform.node(),
        "os": platform.platform(),
        "hardware_check": check_environment(),
    }
    (out_dir / "diagnostic_summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8"
    )

    logs_dir = root_dir / "logs"
    if logs_dir.exists():
        for log_file in logs_dir.glob("*.log"):
            shutil.copy2(log_file, out_dir / log_file.name)

    return out_dir


if __name__ == "__main__":
    repo_root = Path(__file__).resolve().parents[1]
    bundle = collect_diagnostics(repo_root)
    print(f"Diagnostics collected at: {bundle}")
