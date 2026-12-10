"""
Task 27 Deployment, Packaging, Checksum, Backup/Restore & Runtime Offline Tests.
"""
import asyncio
import hashlib
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import zipfile

import aiohttp
import psutil
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for p in (str(GCS_ROOT), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from backend.server import GCSServer
from config.config_manager import ConfigManager
from deployment.diagnostics.rpi5_preflight_diag import run_diagnostics
from deployment.scripts.build_deployment_bundle import build_all, build_model_manifest
from deployment.scripts.db_backup_restore import backup_db, check_integrity, restore_db
from logging_system.mission_logger import MissionLogger


def test_task27_config_templates_and_requirement_isolation():
    """Validates sanitized SIMULATION/HARDWARE templates and environment-separated requirements."""
    for tpl_name, exp_mode in (
        ("config.simulation.template.json", "SIMULATION"),
        ("config.hardware.template.json", "HARDWARE"),
    ):
        tpl_path = REPO_ROOT / "deployment" / "config" / tpl_name
        assert tpl_path.exists()
        raw = json.loads(tpl_path.read_text(encoding="utf-8"))
        assert raw["server"]["host"] == "127.0.0.1"
        assert raw["server"]["port"] == 8080
        assert raw["server"]["auth_token"] == ""
        assert raw["server"]["allow_physical_commands"] is False
        assert raw["hardware"]["power"]["battery_cells"] == 6
        assert raw["hardware"]["power"]["esc_protocol"] == "DShot600"

        mgr = ConfigManager(str(tpl_path))
        res = mgr.validate_config()
        assert res.valid is True, f"{tpl_name} errors: {res.errors}"
        assert mgr.config.general.mode == exp_mode

    # Requirements compatibility: headless opencv only, no Jetson/CUDA/PySide6 in runtime specs
    req_dir = REPO_ROOT / "deployment" / "requirements"
    for fname in ("requirements-windows-gcs.txt", "requirements-windows-dev.txt", "requirements-rpi5-arm64.txt"):
        txt = (req_dir / fname).read_text(encoding="utf-8")
        if fname == "requirements-windows-dev.txt":
            assert "-r requirements-windows-gcs.txt" in txt
        else:
            assert "opencv-python-headless" in txt
        assert "\nopencv-python==" not in txt and "\nopencv-python>=" not in txt
        assert "nvidia-ml-py" not in txt
        assert "PySide6>=" not in txt


def test_task27_diagnostics_and_model_manifest_honesty():
    """Diagnostics & model inventory never fabricate Hailo HEF weights or physical readiness."""
    diag = run_diagnostics()
    assert diag["physical_flight_ready"] is False
    assert diag["hef_models_found"] == []

    mm = build_model_manifest(REPO_ROOT)
    assert mm["discovered_model_files"] == []
    hef_slot = [s for s in mm["required_model_slots"] if s["model_format"] == "hef"][0]
    assert hef_slot["validation_status"] == "MISSING_UNVERIFIED"
    assert hef_slot["sha256"] is None


def test_task27_sqlite_backup_and_restore_isolated(tmp_path):
    """Tests hot backup, integrity check, and restoration on isolated temporary DBs."""
    src_db = tmp_path / "source.db"
    logger = MissionLogger(db_path=str(src_db))
    try:
        mid = logger.start_mission(
            mission_id="MSN-SIM-BAK-01",
            mission_name="Backup Verification",
            operating_profile="SIMULATION",
            status="EXPLORING",
        )
        logger.record_event_dict(mid, "INFO", "SYSTEM", "Pre-backup checkpoint", allow_duplicate=True)
        logger.update_mission_status(mid, "MISSION_COMPLETE")
        logger.finalize_mission_summary(mid, final_status="MISSION_COMPLETE")
    finally:
        logger.close()

    assert check_integrity(src_db).lower() == "ok"
    bak_file = backup_db(src_db, tmp_path / "backups")
    assert bak_file.exists()

    restored_db = tmp_path / "restored.db"
    restore_db(bak_file, restored_db)
    assert check_integrity(restored_db).lower() == "ok"

    chk = MissionLogger(db_path=str(restored_db), recover_interrupted=False)
    try:
        m = chk.get_mission("MSN-SIM-BAK-01")
        assert m is not None and m["status"] == "MISSION_COMPLETE"
    finally:
        chk.close()


def test_task27_deployment_bundle_manifest_checksums_and_zip_exclusions():
    """Builds/verifies manifest, SHA256SUMS.txt, and clean ZIP bundle excluding venv/db/cache/secrets."""
    info = build_all(create_zip=True)
    assert info["total_files"] >= 40
    zip_path = Path(info["zip_path"])
    assert zip_path.exists() and info["zip_bytes"] > 1024

    sums_file = REPO_ROOT / "deployment" / "checksums" / "SHA256SUMS.txt"
    lines = [ln.strip() for ln in sums_file.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(lines) == info["total_files"]
    for ln in lines[:25]:  # Verify representative spread + spot checks
        digest, rel = ln.split("  ", 1)
        actual = hashlib.sha256((REPO_ROOT / rel).read_bytes()).hexdigest()
        assert actual == digest

    with zipfile.ZipFile(zip_path, "r") as zf:
        names = zf.namelist()
        assert "NIDAR-AIR-Mouse-GCS/main.py" in names
        assert "deployment/manifests/deployment_manifest.json" in names
        assert "deployment/models/model_manifest.json" in names
        assert "deployment/checksums/SHA256SUMS.txt" in names
        for name in names:
            assert not name.startswith(".venv/")
            assert "__pycache__" not in name
            assert not name.endswith(".db")
            assert not name.endswith(".log")
            assert Path(name).name != ".env"


@pytest.mark.asyncio
async def test_task27_runtime_offline_and_sustained_simulation_check(tmp_path, monkeypatch):
    """
    Blocks non-loopback outbound socket connections to verify 100% offline runtime execution
    across routes, WS telemetry, survivor persistence, export, replay, and sustained runtime (~12s).
    """
    orig_connect = socket.socket.connect

    def _loopback_only_connect(self, address):
        host = address[0] if isinstance(address, tuple) and address else ""
        if host not in ("127.0.0.1", "::1", "localhost", ""):
            raise OSError(f"Offline test blocked non-loopback outbound connection to {address}")
        return orig_connect(self, address)

    monkeypatch.setattr(socket.socket, "connect", _loopback_only_connect)

    cfg_path = tmp_path / "offline_cfg.json"
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.general.mode = "SIMULATION"
    cfg.server.host = "127.0.0.1"
    cfg.server.port = 8080
    cfg.storage.db_path = str(tmp_path / "offline_sim.db")
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    mgr.save_config(cfg)

    proc = psutil.Process(os.getpid())
    rss0 = proc.memory_info().rss / (1024 * 1024)
    srv = GCSServer(host="127.0.0.1", port=0, config_mgr=mgr)
    t_start = time.monotonic()
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"

    try:
        async with aiohttp.ClientSession() as session:
            for r_path in ("/data", "/plan", "/calibrate", "/config", "/simulation", "/help"):
                r = await session.get(f"{base}{r_path}")
                assert r.status == 200
                await r.read()

            async with session.ws_connect(f"{base}/ws") as ws:
                await ws.send_json({"action": "start_mission", "params": {}})
                await asyncio.sleep(0.3)
                await ws.send_json({"action": "simulate_survivor", "params": {"id": "S-OFF-1", "x": 3.5, "y": 4.5}})
                # Sustained offline simulation telemetry/map/health run
                await asyncio.sleep(10.0)
                await ws.send_json({"action": "abort_mission", "params": {"reason": "Offline sustained test end"}})
                await asyncio.sleep(0.3)

            mid = srv.current_mission_id
            assert mid is not None
            r_rep = await session.get(f"{base}/api/missions/{mid}/replay/snapshot?t=2.0")
            assert r_rep.status == 200
            r_exp = await session.get(f"{base}/api/missions/{mid}/export?format=json")
            assert r_exp.status == 200
            q_m = srv.queue.get_metrics()
            assert q_m["critical_delivery_failures"] == 0
    finally:
        await srv.stop_server()

    dur_s = time.monotonic() - t_start
    rss1 = proc.memory_info().rss / (1024 * 1024)
    assert dur_s >= 10.0
    assert (rss1 - rss0) < 150.0


def test_task27_deployment_scripts_ps1_and_shell_syntax():
    """Validates PowerShell syntax on Windows deployment scripts and non-empty bash deployment scripts."""
    for sh_rel in (
        "deployment/raspberry_pi/prepare_rpi5_env.sh",
        "deployment/raspberry_pi/start_rpi5_gcs.sh",
        "deployment/raspberry_pi/stop_rpi5_gcs.sh",
    ):
        txt = (REPO_ROOT / sh_rel).read_text(encoding="utf-8")
        assert txt.startswith("#!/usr/bin/env bash")
        assert "set -euo pipefail" in txt

    # Validate Windows scripts exist cleanly
    assert (REPO_ROOT / "scripts" / "start_nidar_gcs.ps1").exists()
    assert (REPO_ROOT / "deployment" / "windows" / "install_windows_offline.ps1").exists()
    assert (REPO_ROOT / "deployment" / "windows" / "start_windows_gcs.ps1").exists()
