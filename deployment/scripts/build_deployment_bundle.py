#!/usr/bin/env python3
"""
build_deployment_bundle.py — Deterministic NIDAR GCS Deployment Manifest,
Model Artifact Inventory, Separated Deployment Archives & SHA-256 Generator.
==============================================================================
Strictly excludes .venv, __pycache__, .pytest_cache, logs, SQLite *.db files,
wheelhouse, bundles, and private tokens/credentials. Does NOT fabricate missing
HEF models or Python binary wheels.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time
from typing import Any, Dict, List
import zipfile

REPO_ROOT = Path(__file__).resolve().parents[2]
DEPLOY_ROOT = REPO_ROOT / "deployment"
BUNDLES_DIR = DEPLOY_ROOT / "bundles"

EXCLUDED_DIRS = frozenset({
    ".venv",
    ".git",
    ".pytest_cache",
    "__pycache__",
    "logs",
    "wheelhouse",
    "bundles",
    "node_modules",
})
EXCLUDED_SUFFIXES = frozenset({".pyc", ".pyo", ".db", ".db-wal", ".db-shm", ".log", ".zip"})
EXCLUDED_EXACT = frozenset({".env"})

REQUIRED_PREFIXES = (
    "NIDAR-AIR-Mouse-GCS/",
    "config/",
    "scripts/",
    "deployment/",
    "docs/",
    "requirements.txt",
    "pyproject.toml",
    "Dockerfile",
    "Dockerfile.dev",
    "docker-compose.yml",
    "docker-entrypoint.sh",
    ".env.example",
    "README.md",
)


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _should_include(rel_posix: str) -> bool:
    if any(part in EXCLUDED_DIRS for part in rel_posix.split("/")):
        return False
    p = Path(rel_posix)
    if p.name in EXCLUDED_EXACT or p.suffix.lower() in EXCLUDED_SUFFIXES:
        return False
    if rel_posix.startswith("deployment/checksums/") or rel_posix.startswith("deployment/manifests/") or rel_posix.startswith("deployment/models/model_manifest.json"):
        return False
    return rel_posix.startswith(REQUIRED_PREFIXES)


def _categorize_file(rel_posix: str) -> str:
    if rel_posix.startswith("NIDAR-AIR-Mouse-GCS/tests/"):
        return "test_suite"
    if rel_posix.startswith("NIDAR-AIR-Mouse-GCS/ui/"):
        return "legacy_desktop_ui"
    if rel_posix.startswith("NIDAR-AIR-Mouse-GCS/frontend/"):
        return "gcs_frontend_asset"
    if rel_posix.startswith("NIDAR-AIR-Mouse-GCS/config/") or rel_posix.startswith("config/"):
        return "configuration"
    if rel_posix.startswith("NIDAR-AIR-Mouse-GCS/"):
        return "gcs_production_python"
    if rel_posix.startswith("deployment/"):
        return "deployment_tooling"
    if rel_posix.startswith("scripts/"):
        return "operations_script"
    if rel_posix.startswith("docs/"):
        return "documentation"
    return "root_metadata"


def build_model_manifest(repo_root: Path = REPO_ROOT) -> Dict[str, Any]:
    discovered: List[Dict[str, Any]] = []
    for ext in ("*.pt", "*.pth", "*.onnx", "*.hef", "*.tflite", "*.torchscript"):
        for f in sorted(repo_root.rglob(ext)):
            if any(part in EXCLUDED_DIRS for part in f.parts):
                continue
            rel = f.relative_to(repo_root).as_posix()
            discovered.append({
                "model_name": f.stem,
                "model_format": f.suffix.lstrip("."),
                "model_path": rel,
                "sha256": _sha256(f),
                "size_bytes": f.stat().st_size,
                "validation_status": "PRESENT_UNVERIFIED_ON_HARDWARE",
            })

    return {
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "target_npu": "Raspberry Pi AI HAT+ 13 TOPS (Hailo-8L, --hw-arch hailo8l)",
        "discovered_model_files": discovered,
        "required_model_slots": [
            {
                "model_name": "yolov8n (COCO person class_id=0)",
                "model_format": "hef",
                "expected_model_path": "models/hailo8l/yolov8n.hef (or /usr/share/hailo-models/yolov8n_h8l.hef on RPi OS)",
                "model_version": "YOLOv8n opset=11 INT8 calibrated",
                "target_detector_classes": {"0": "person"},
                "input_dimensions": "640x640x3 (RGB uint8 letterbox)",
                "input_tensor_format": "NHWC UINT8 (640x640x3)",
                "preprocessing_requirements": "Letterbox resize preserving aspect ratio (114 gray pad) + BGR->RGB uint8",
                "postprocessing_requirements": "Hailo NMS [y1_n, x1_n, y2_n, x2_n, score] or flat Nx6 un-letterboxed back to frame",
                "target_inference_backend": "HailoInferenceBackend (src/backend/detection_node/detection_node/inference_backend.py)",
                "required_runtime": "hailo-all / hailo_platform (HailoRT) + /dev/hailo0 on ARM64 Linux",
                "conversion_status": "PENDING_OFFLINE_TOOLCHAIN_OR_RPI_PACKAGE",
                "validation_status": "MISSING_UNVERIFIED",
                "sha256": None,
                "conversion_script": "scripts/convert_yolov8_to_hailo_hef.sh",
            },
            {
                "model_name": "mlx90640_thermal_processor (non-ML calibrated matrix thresholding)",
                "model_format": "algorithmic_python",
                "expected_model_path": "src/backend/detection_node/detection_node/mlx90640_thermal.py",
                "model_version": "32x24 adaptive thermal foreground candidate detector",
                "target_detector_classes": {"candidate": "thermal_hotspot (confirmed_human=False)"},
                "input_dimensions": "24x32 float32 Celsius matrix (I2C 0x33 @ 8Hz)",
                "input_tensor_format": "float32 NumPy array (24, 32) degC",
                "preprocessing_requirements": "Invalid-pixel repair + median3 spatial filter + adaptive EMA background subtraction",
                "postprocessing_requirements": "8-connected component filtering + multi-frame persistence (candidate only)",
                "target_inference_backend": "MLX90640Processor (confirmed_human=False; candidate only)",
                "required_runtime": "smbus2 / adafruit-circuitpython-mlx90640 on /dev/i2c-1",
                "conversion_status": "NOT_APPLICABLE_LEGACY_FLIR_YOLO11N_EXCLUDED",
                "validation_status": "SOFTWARE_UNIT_TESTED_HARDWARE_UNVERIFIED",
                "sha256": _sha256(repo_root / "src" / "backend" / "detection_node" / "detection_node" / "mlx90640_thermal.py"),
            },
        ],
    }


def _write_archive(zip_path: Path, rel_paths: List[str], *, repo_root: Path = REPO_ROOT) -> Dict[str, Any]:
    zip_path.parent.mkdir(parents=True, exist_ok=True)
    kept: List[str] = []
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for rel in sorted(set(rel_paths)):
            src = repo_root / rel
            if src.exists() and src.is_file():
                zf.write(src, arcname=rel)
                kept.append(rel)
    return {
        "archive_path": zip_path.relative_to(repo_root).as_posix(),
        "file_count": len(kept),
        "size_bytes": zip_path.stat().st_size,
        "sha256": _sha256(zip_path),
    }


def build_all(create_zip: bool = True) -> Dict[str, Any]:
    (DEPLOY_ROOT / "manifests").mkdir(parents=True, exist_ok=True)
    (DEPLOY_ROOT / "models").mkdir(parents=True, exist_ok=True)
    (DEPLOY_ROOT / "checksums").mkdir(parents=True, exist_ok=True)
    BUNDLES_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Model Artifact Inventory
    model_manifest = build_model_manifest(REPO_ROOT)
    (DEPLOY_ROOT / "models" / "model_manifest.json").write_text(
        json.dumps(model_manifest, indent=2) + "\n", encoding="utf-8"
    )

    # 2. Deployment File Inventory & Checksums
    entries: List[Dict[str, Any]] = []
    checksum_lines: List[str] = []
    for path in sorted(REPO_ROOT.rglob("*")):
        if not path.is_file():
            continue
        rel = path.relative_to(REPO_ROOT).as_posix()
        if not _should_include(rel):
            continue
        digest = _sha256(path)
        size = path.stat().st_size
        entries.append({
            "path": rel,
            "category": _categorize_file(rel),
            "size_bytes": size,
            "sha256": digest,
        })
        checksum_lines.append(f"{digest}  {rel}")

    src_paths = [item["path"] for item in entries]
    meta_files = [
        "deployment/models/model_manifest.json",
        "deployment/manifests/deployment_manifest.json",
        "deployment/checksums/SHA256SUMS.txt",
    ]

    archives_summary: Dict[str, Any] = {}
    if create_zip:
        # Separated Archives (Objective 20)
        win_prep_files = [
            "deployment/requirements/requirements-windows-gcs.txt",
            "deployment/requirements/requirements-windows-gcs.lock.txt",
            "deployment/requirements/requirements-windows-dev.txt",
            "deployment/config/config.simulation.template.json",
            "deployment/windows/install_windows_offline.ps1",
            "deployment/windows/start_windows_gcs.ps1",
            "deployment/scripts/db_backup_restore.py",
            "deployment/notices/THIRD_PARTY_NOTICES.md",
            "scripts/start_nidar_gcs.ps1",
            "docs/WINDOWS_GCS_INSTALLATION.md",
            "docs/OFFLINE_INSTALLATION_GUIDE.md",
        ]
        archives_summary["windows_runtime_prep"] = {
            **_write_archive(BUNDLES_DIR / "nidar_windows_runtime_prep_bundle.zip", win_prep_files),
            "wheelhouse_complete": False,
            "note": "INCOMPLETE_OFFLINE_INSTALLER_PREP_ONLY: requires staging cp313-win_amd64 wheels cleanly.",
        }

        rpi_prep_files = [
            "deployment/requirements/requirements-rpi5-arm64.txt",
            "deployment/config/config.hardware.template.json",
            "deployment/raspberry_pi/prepare_rpi5_env.sh",
            "deployment/raspberry_pi/start_rpi5_gcs.sh",
            "deployment/raspberry_pi/stop_rpi5_gcs.sh",
            "deployment/diagnostics/rpi5_preflight_diag.py",
            "deployment/models/verify_model_artifacts.py",
            "deployment/models/model_manifest.json",
            "deployment/notices/THIRD_PARTY_NOTICES.md",
            "scripts/convert_yolov8_to_hailo_hef.sh",
            "scripts/verify_hardware_sensors.py",
            "docs/RASPBERRY_PI5_DEPLOYMENT.md",
            "docs/hailo8l_model_workflow.md",
        ]
        archives_summary["rpi5_arm64_prep"] = {
            **_write_archive(BUNDLES_DIR / "nidar_rpi5_arm64_prep_bundle.zip", rpi_prep_files),
            "target_verified": False,
            "note": "ARM64 prep scripts & manifest; unverified on physical Raspberry Pi 5 target.",
        }

        model_handoff_files = [
            "deployment/models/model_manifest.json",
            "deployment/models/verify_model_artifacts.py",
            "deployment/notices/THIRD_PARTY_NOTICES.md",
            "scripts/convert_yolov8_to_hailo_hef.sh",
            "docs/hailo8l_model_workflow.md",
        ]
        archives_summary["ai_model_handoff"] = {
            **_write_archive(BUNDLES_DIR / "nidar_ai_model_handoff_bundle.zip", model_handoff_files),
            "hef_binary_included": False,
            "note": "Read-only model inventory, validation tool & conversion workflow (no .pt/.onnx/.hef bundled).",
        }

        qa_files = [
            "scripts/run_gcs_endurance_test.py",
            "scripts/check_gcs_integration.py",
            "deployment/notices/THIRD_PARTY_NOTICES.md",
            "NIDAR-AIR-Mouse-GCS/logs/endurance/endurance_60s_mock_ros_interface_c2.json",
            "docs/TASK26_FINAL_SOFTWARE_VALIDATION.md",
            "docs/TASK27_FINAL_DEPLOYMENT_REPORT.md",
            "docs/TASK28_SITL_CONNECTIVITY_REPORT.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK28_2_AIRMOUSE_RULEBOOK_COMPLIANCE.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK28_3_FINAL_COMPETITION_VALIDATION.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK29_SITL_TELEMETRY_INTEGRATION.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK30_GAZEBO_SITL_INTEGRATION.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK31_ROS_GCS_INTERFACE_INTEGRATION.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK32_END_TO_END_INTEGRATION_REPORT.md",
            "NIDAR-AIR-Mouse-GCS/docs/TASK33_ENDURANCE_RELIABILITY_REPORT.md",
            "docs/TASK34_FINAL_OFFLINE_DEPLOYMENT_REPORT.md",
            "docs/TASK35_FINAL_SOFTWARE_READINESS_REPORT.md",
            "docs/FINAL_SOFTWARE_ARCHITECTURE.md",
            "docs/FINAL_RULEBOOK_COMPLIANCE_MATRIX.md",
            "docs/FINAL_HARDWARE_INTEGRATION_HANDOFF.md",
            "docs/FINAL_ROS_GCS_INTERFACE_HANDOFF.md",
            "docs/FINAL_TESTING_AND_ACCEPTANCE_CHECKLIST.md",
            "docs/REMAINING_BLOCKERS.md",
            "docs/RELEASE_NOTES.md",
        ]
        archives_summary["qa_evidence"] = {
            **_write_archive(BUNDLES_DIR / "nidar_qa_evidence_bundle.zip", qa_files),
            "stage_a_60s_verified": True,
            "stages_b_c_d_status": "PENDING",
        }

    manifest_doc = {
        "package_name": "nidar-airmouse-gcs-source-deployment",
        "package_type": "SOURCE_AND_CONFIG_DEPLOYMENT_BUNDLE (excludes offline wheelhouse binaries and HEF weights)",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "python_dev_verified": "3.13.8 (Windows)",
        "rpi5_target_os": "UNRESOLVED: Ubuntu 22.04 LTS ARM64 (ROS 2 Humble / Python 3.10) vs Raspberry Pi OS Bookworm 64-bit (Python 3.11 + Docker)",
        "excluded_artifacts": sorted(EXCLUDED_DIRS | EXCLUDED_SUFFIXES | EXCLUDED_EXACT),
        "total_files": len(entries),
        "separated_archives": archives_summary,
        "files": entries,
    }
    (DEPLOY_ROOT / "manifests" / "deployment_manifest.json").write_text(
        json.dumps(manifest_doc, indent=2) + "\n", encoding="utf-8"
    )
    # Write deterministic SHA256SUMS.txt (1 line per source manifest file, matching info["total_files"])
    (DEPLOY_ROOT / "checksums" / "SHA256SUMS.txt").write_text(
        "\n".join(checksum_lines) + "\n", encoding="utf-8"
    )

    zip_path = DEPLOY_ROOT / "nidar_gcs_source_bundle.zip"
    if create_zip:
        with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for item_path in src_paths:
                zf.write(REPO_ROOT / item_path, arcname=item_path)
            for meta_rel in meta_files:
                meta_p = REPO_ROOT / meta_rel
                if meta_p.exists():
                    zf.write(meta_p, arcname=meta_rel)

        archives_summary["source_bundle"] = {
            "archive_path": "deployment/nidar_gcs_source_bundle.zip",
            "file_count": len(src_paths) + len(meta_files),
            "size_bytes": zip_path.stat().st_size,
            "sha256": _sha256(zip_path),
        }
        archive_lines = [
            f"{_sha256(REPO_ROOT / 'deployment/models/model_manifest.json')}  deployment/models/model_manifest.json",
            f"{_sha256(REPO_ROOT / 'deployment/manifests/deployment_manifest.json')}  deployment/manifests/deployment_manifest.json",
        ] + [
            f"{arc_info['sha256']}  {arc_info['archive_path']}"
            for arc_info in archives_summary.values()
        ]
        (DEPLOY_ROOT / "checksums" / "ARCHIVES_SHA256SUMS.txt").write_text(
            "\n".join(archive_lines) + "\n", encoding="utf-8"
        )

    return {
        "total_files": len(entries),
        "zip_path": str(zip_path) if create_zip else None,
        "zip_bytes": zip_path.stat().st_size if (create_zip and zip_path.exists()) else 0,
        "archives": archives_summary,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-zip", action="store_true")
    args = parser.parse_args()
    res = build_all(create_zip=not args.no_zip)
    print(json.dumps(res, indent=2))
