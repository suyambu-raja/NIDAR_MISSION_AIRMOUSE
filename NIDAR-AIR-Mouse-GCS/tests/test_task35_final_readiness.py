"""
Task 35 — Final Software Readiness Audit, Release Validation (AIRMOUSE-GCS-SOFTWARE-RC1),
Config Consumption, Safety Lock, Frontend Route & Package Integrity Tests.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys
import zipfile

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for p in (str(GCS_ROOT), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from backend.server import GCSServer  # noqa: E402
from config.config_manager import ConfigManager  # noqa: E402
from deployment.scripts.build_deployment_bundle import build_all  # noqa: E402


TASK35_REQUIRED_DOCS = (
    "docs/TASK35_FINAL_SOFTWARE_READINESS_REPORT.md",
    "docs/FINAL_SOFTWARE_ARCHITECTURE.md",
    "docs/FINAL_RULEBOOK_COMPLIANCE_MATRIX.md",
    "docs/FINAL_HARDWARE_INTEGRATION_HANDOFF.md",
    "docs/FINAL_ROS_GCS_INTERFACE_HANDOFF.md",
    "docs/FINAL_TESTING_AND_ACCEPTANCE_CHECKLIST.md",
    "docs/REMAINING_BLOCKERS.md",
    "docs/RELEASE_NOTES.md",
)


def test_task35_final_documentation_and_rc_identifier():
    """Objective 18 & 19: All consolidated handoff docs & proposed RC1 identifier exist without false claims."""
    for rel in TASK35_REQUIRED_DOCS:
        fp = REPO_ROOT / rel
        assert fp.exists() and fp.stat().st_size > 200, f"Missing or empty handoff doc: {rel}"

    notes = (REPO_ROOT / "docs" / "RELEASE_NOTES.md").read_text(encoding="utf-8")
    assert "AIRMOUSE-GCS-SOFTWARE-RC1" in notes
    assert "allow_physical_commands=false" in notes

    readiness = (REPO_ROOT / "docs" / "TASK35_FINAL_SOFTWARE_READINESS_REPORT.md").read_text(encoding="utf-8")
    for gate in ("GATE A", "GATE B", "GATE C", "GATE D", "GATE E", "GATE F", "GATE G", "GATE H", "GATE I", "GATE J", "GATE K", "GATE L"):
        assert gate in readiness


def test_task35_config_consumption_and_invalid_bounds(tmp_path):
    """Objective 11: Task 33/34 config fields must be validated by ConfigManager AND consumed by GCSServer."""
    cfg_path = tmp_path / "custom_cfg.json"
    cfg_path.write_text((GCS_ROOT / "config" / "config.json").read_text(encoding="utf-8"), encoding="utf-8")
    mgr = ConfigManager(str(cfg_path))
    cfg = mgr.config
    cfg.storage.db_path = str(tmp_path / "rc1.db")
    cfg.storage.export_dir = str(tmp_path / "exports")
    cfg.storage.backup_dir = str(tmp_path / "backups")
    cfg.storage.sqlite_wal_auto_checkpoint_writes = 75
    cfg.simulation.auxiliary_ros_mapping = True
    assert mgr.validate_config(cfg).valid is True

    # Write custom JSON into tmp_path and verify GCSServer consumes both config settings cleanly
    assert mgr.save_config(cfg) is True
    srv = GCSServer(host="127.0.0.1", port=0, config_mgr=ConfigManager(str(cfg_path)))
    try:
        assert srv.mission_db.wal_auto_checkpoint_writes == 75
        assert srv._auxiliary_ros_mapping is True
        assert srv.allow_physical_commands is False
    finally:
        srv.mission_db.close()

    # Invalid sqlite_wal_auto_checkpoint_writes <= 0 fails validation safely
    cfg.storage.sqlite_wal_auto_checkpoint_writes = 0
    bad = mgr.validate_config(cfg)
    assert bad.valid is False
    assert any("sqlite_wal_auto_checkpoint_writes" in e for e in bad.errors)


@pytest.mark.asyncio
async def test_task35_live_gcs_six_pages_safety_locks_and_ws_handshake(tmp_path):
    """Objectives 6, 7, 8 & 17: Live localhost server serves 6 pages, locks physical commands, accepts WS, cleans shutdown."""
    db_file = tmp_path / "task35_live.db"
    srv = GCSServer(host="127.0.0.1", port=0, db_path=str(db_file))
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"

    try:
        async with aiohttp.ClientSession() as session:
            # Verify all 6 SPA navigation buttons render in HTML and core API routes respond cleanly
            async with session.get(f"{base}/") as resp:
                assert resp.status == 200
                html = await resp.text()
                for nav_id in (
                    "btn-nav-data",
                    "btn-nav-plan",
                    "btn-nav-calibrate",
                    "btn-nav-config",
                    "btn-nav-simulation",
                    "btn-nav-help",
                ):
                    assert nav_id in html

            async with session.get(f"{base}/api/preflight/status") as r_pf:
                assert r_pf.status == 200
                pf = await r_pf.json()
                assert pf["physical_status"] != "READY"

            async with session.get(f"{base}/api/telemetry/source") as r_src:
                assert r_src.status == 200
                src = await r_src.json()
                assert src["physical_flight_ready"] is False
                assert src["physical_hardware_verified"] is False
                assert src["gps_denied_verified"] is False
                assert src["outbound_commands_disabled"] is True

            # Verify HARDWARE mode refuses motor/arm commands while disconnected and locked
            assert await srv.switch_profile("HARDWARE") is True
            async with session.ws_connect(f"ws://127.0.0.1:{srv.port}/ws", headers={"Origin": base}) as ws:
                first_msg = await ws.receive_json(timeout=2.0)
                assert first_msg is not None
                await ws.send_json({"action": "arm"})
                err_msg = None
                for _ in range(10):
                    m = await ws.receive_json(timeout=1.5)
                    if m.get("type") == "error":
                        err_msg = m
                        break
                assert err_msg is not None
                assert err_msg["code"] in ("UNAUTHORIZED_HARDWARE", "COMMAND_REJECTED")
    finally:
        await srv.stop_server()
    assert srv.mission_db._closed is True
    assert srv._tasks == []


def test_task35_rc1_deployment_archives_contain_handoff_docs():
    """Objective 18: Final QA and source bundles include Task 35 release docs with verified SHA-256."""
    res = build_all(create_zip=True)
    qa_zip = REPO_ROOT / res["archives"]["qa_evidence"]["archive_path"]
    assert qa_zip.exists()
    with zipfile.ZipFile(qa_zip, "r") as zf:
        names = set(zf.namelist())
        for rel in TASK35_REQUIRED_DOCS:
            assert rel in names, f"Missing {rel} inside QA evidence bundle"

    arch_sums = REPO_ROOT / "deployment" / "checksums" / "ARCHIVES_SHA256SUMS.txt"
    for ln in [s.strip() for s in arch_sums.read_text(encoding="utf-8").splitlines() if s.strip()]:
        digest, rel = ln.split("  ", 1)
        assert hashlib.sha256((REPO_ROOT / rel).read_bytes()).hexdigest() == digest
