"""
Task 34 — Final Offline Deployment, Dependency Locking, AI Model Inventory,
Separated Archives & Checksum Verification Regression Tests.
"""
from __future__ import annotations

import hashlib
import importlib.metadata
import json
from pathlib import Path
import re
import subprocess
import sys
import zipfile

import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for p in (str(GCS_ROOT), str(REPO_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from config.config_manager import ConfigManager  # noqa: E402
from deployment.diagnostics.rpi5_preflight_diag import run_diagnostics  # noqa: E402
from deployment.models.verify_model_artifacts import (  # noqa: E402
    inspect_model_file,
    scan_repository_models,
    validate_class_labels,
    validate_input_spec,
)
from deployment.scripts.build_deployment_bundle import build_all  # noqa: E402


def test_task34_windows_dependency_lock_and_isolation():
    """Objectives 2 & 3: Locked Windows runtime dependencies match verified .venv closure without dev/Pi conflicts."""
    lock_path = REPO_ROOT / "deployment" / "requirements" / "requirements-windows-gcs.lock.txt"
    dev_path = REPO_ROOT / "deployment" / "requirements" / "requirements-windows-dev.txt"
    rpi_path = REPO_ROOT / "deployment" / "requirements" / "requirements-rpi5-arm64.txt"
    assert lock_path.exists() and dev_path.exists() and rpi_path.exists()

    lock_lines = [
        ln.split("#", 1)[0].strip()
        for ln in lock_path.read_text(encoding="utf-8").splitlines()
        if ln.strip() and not ln.strip().startswith("#")
    ]
    assert len(lock_lines) == 17
    pinned = {}
    for ln in lock_lines:
        assert "==" in ln
        pkg, ver = ln.split("==", 1)
        pinned[pkg.strip().lower()] = ver.strip()

    for req_pkg in ("aiohttp", "numpy", "opencv-python-headless", "psutil", "pymavlink", "pyserial", "pyyaml"):
        assert req_pkg in pinned
        installed_ver = importlib.metadata.version(req_pkg if req_pkg != "pyyaml" else "PyYAML")
        assert installed_ver == pinned[req_pkg]

    for excluded in ("pytest", "pytest-asyncio", "pyside6", "opencv-python", "smbus2", "hailo-platform", "rclpy"):
        assert excluded not in pinned

    # Dev file strictly layers pytest on top of runtime without leaking into production lock
    dev_txt = dev_path.read_text(encoding="utf-8")
    assert "pytest==" in dev_txt and "pytest-asyncio==" in dev_txt

    # ARM64 file declares unresolved target OS/ABI clearly and separates apt system libs
    rpi_txt = rpi_path.read_text(encoding="utf-8")
    assert "linux_aarch64" in rpi_txt and "UNRESOLVED" in rpi_txt and "hailo-all" in rpi_txt


def test_task34_model_artifact_validator_and_missing_hef_honesty(tmp_path):
    """Objectives 8, 9, 10: Safe read-only validation, checksum mismatch, corrupt HEF, and missing HEF honesty."""
    scan = scan_repository_models(REPO_ROOT)
    assert scan["hef_ready_for_hailo8l"] is False
    assert scan["hardware_accuracy_verified"] is False
    assert any("yolov8n" in p for p in scan["missing_required_artifacts"])
    assert scan["expected_classes_check"]["valid"] is True
    assert scan["expected_input_check"]["valid"] is True

    # Missing path returns MISSING_UNVERIFIED without throwing
    miss = inspect_model_file(tmp_path / "does_not_exist.hef")
    assert miss["exists"] is False and miss["validation_status"] == "MISSING_UNVERIFIED"

    # Tiny/corrupt HEF file (<4 bytes) fails validation
    bad_hef = tmp_path / "yolov8n.hef"
    bad_hef.write_bytes(b"\x00\x01")
    bad_res = inspect_model_file(bad_hef, expected_format="hef")
    assert bad_res["validation_status"] == "INVALID_ARTIFACT"

    # Valid-header arbitrary HEF without hailo8l tag triggers explicit compatibility warning & detects bad SHA
    arb_hef = tmp_path / "yolov8n_generic.hef"
    arb_hef.write_bytes(b"HEF_DUMMY_HEADER_FOR_TEST_ONLY")
    arb_res = inspect_model_file(arb_hef, expected_sha256="0" * 64, expected_format="hef")
    assert arb_res["checksum_verified"] is False
    assert arb_res["validation_status"] == "INVALID_ARTIFACT"
    assert any("hailo8l" in w.lower() for w in arb_res["warnings"])

    # Class label & dimension boundary checks
    assert validate_class_labels({0: "person", 1: "bicycle"})["valid"] is True
    assert validate_class_labels({0: "car"})["valid"] is False
    assert validate_input_spec(640, 640, 3)["valid"] is True
    assert validate_input_spec(416, 416, 3)["valid"] is False

    # RPi5 preflight diagnostics surfaces missing HEF cleanly
    diag = run_diagnostics()
    assert diag["hef_ready_for_hailo8l"] is False
    assert len(diag["missing_required_artifacts"]) >= 1


def test_task34_rulebook_and_multistream_templates_and_hardmode_guard():
    """Objectives 12 & 13: Deployment templates stay locked to Rulebook V2.2, Task 33 defaults, and safe limits."""
    sim_tpl = REPO_ROOT / "deployment" / "config" / "config.simulation.template.json"
    hw_tpl = REPO_ROOT / "deployment" / "config" / "config.hardware.template.json"

    for tpl_path, expected_mode in ((sim_tpl, "SIMULATION"), (hw_tpl, "HARDWARE")):
        mgr = ConfigManager(str(tpl_path))
        res = mgr.validate_config()
        assert res.valid is True, f"{tpl_path.name} invalid: {res.errors}"
        c = mgr.config
        assert c.general.mode == expected_mode
        assert c.server.host == "127.0.0.1"
        assert c.server.allow_physical_commands is False
        assert c.communication.sitl_frame_transform_verified is False
        assert c.simulation.auxiliary_ros_mapping is False
        assert c.competition.max_arena_width_m == 15.0
        assert c.competition.max_arena_height_m == 15.0
        assert c.competition.cell_size_meters == 1.0
        assert c.competition.max_survivor_targets == 6
        assert c.competition.setup_duration_seconds == 300
        assert c.competition.max_flight_duration_seconds == 1800
        assert c.competition.fast_completion_seconds == 900

    # HARDWARE mode cannot permit auxiliary mock ROS mapping
    hw_mgr = ConfigManager(str(hw_tpl))
    hw_mgr.config.simulation.auxiliary_ros_mapping = True
    bad_res = hw_mgr.validate_config()
    assert bad_res.valid is False


def test_task34_offline_zero_external_cdn_and_blocked_empty_wheelhouse(tmp_path):
    """Objectives 4, 5, 19: Frontend uses zero external URLs; offline installer cleanly blocks empty wheelhouse."""
    fe_files = [REPO_ROOT / "NIDAR-AIR-Mouse-GCS" / "frontend" / "index.html"]
    fe_files += sorted((REPO_ROOT / "NIDAR-AIR-Mouse-GCS" / "frontend" / "js").glob("*.js"))
    fe_files += sorted((REPO_ROOT / "NIDAR-AIR-Mouse-GCS" / "frontend" / "css").glob("*.css"))
    for fp in fe_files:
        content = fp.read_text(encoding="utf-8")
        urls = re.findall(r"https?://[^\s'\"<>]+", content)
        # Allow SVG xmlns URI in inline data icon if matched? Filter only http/https excluding w3.org xmlns if any
        ext_urls = [u for u in urls if not u.startswith("http://www.w3.org/")]
        assert ext_urls == [], f"External runtime URL found in {fp.name}: {ext_urls}"

    # Verify offline installer fails honestly (BLOCKED) against an empty wheelhouse directory cleanly
    empty_wheels = tmp_path / "empty_wheels"
    empty_wheels.mkdir()
    installer = REPO_ROOT / "deployment" / "windows" / "install_windows_offline.ps1"
    proc = subprocess.run(
        [
            "powershell",
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-File",
            str(installer),
            "-TargetVenv",
            str(tmp_path / "unused_venv"),
            "-WheelDir",
            str(empty_wheels),
        ],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert proc.returncode != 0
    assert "0 .whl files" in (proc.stdout + proc.stderr) or "BLOCKED" in (proc.stdout + proc.stderr)


def test_task34_separated_archives_checksums_and_clean_extraction(tmp_path):
    """Objectives 20 & 21: All separated deployment archives build cleanly, verify SHA-256, and extract safely."""
    res = build_all(create_zip=True)
    archives = res["archives"]
    for key in ("windows_runtime_prep", "rpi5_arm64_prep", "ai_model_handoff", "qa_evidence", "source_bundle"):
        assert key in archives, f"Missing separated archive key: {key}"
        arc_path = REPO_ROOT / archives[key]["archive_path"]
        assert arc_path.exists()
        assert archives[key]["file_count"] > 0

        # Verify archive integrity, safe paths, and absence of secrets/DB/venv/pycache
        with zipfile.ZipFile(arc_path, "r") as zf:
            assert zf.testzip() is None
            for member in zf.namelist():
                assert not member.startswith("/") and ".." not in member.split("/")
                assert ".venv/" not in member and "__pycache__" not in member
                assert not member.endswith(".db") and Path(member).name != ".env"

    # Verify ARCHIVES_SHA256SUMS.txt matches every built archive on disk
    arch_sums = REPO_ROOT / "deployment" / "checksums" / "ARCHIVES_SHA256SUMS.txt"
    assert arch_sums.exists()
    for ln in [s.strip() for s in arch_sums.read_text(encoding="utf-8").splitlines() if s.strip()]:
        digest, rel = ln.split("  ", 1)
        actual = hashlib.sha256((REPO_ROOT / rel).read_bytes()).hexdigest()
        assert actual == digest, f"Archive checksum mismatch for {rel}"

    # Extract clean source bundle into an isolated temp directory and verify SHA256SUMS.txt + config loading
    extract_dir = tmp_path / "extracted_nidar"
    src_zip = REPO_ROOT / "deployment" / "nidar_gcs_source_bundle.zip"
    with zipfile.ZipFile(src_zip, "r") as zf:
        zf.extractall(extract_dir)

    sums_file = extract_dir / "deployment" / "checksums" / "SHA256SUMS.txt"
    assert sums_file.exists()
    for ln in [s.strip() for s in sums_file.read_text(encoding="utf-8").splitlines() if s.strip()]:
        digest, rel = ln.split("  ", 1)
        extracted_file = extract_dir / rel
        assert extracted_file.exists(), f"Missing extracted file {rel}"
        assert hashlib.sha256(extracted_file.read_bytes()).hexdigest() == digest

    ext_cfg = ConfigManager(str(extract_dir / "NIDAR-AIR-Mouse-GCS" / "config" / "config.json"))
    assert ext_cfg.validate_config().valid is True
