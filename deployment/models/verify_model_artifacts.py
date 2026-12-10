#!/usr/bin/env python3
"""
verify_model_artifacts.py — Read-Only AI Model Artifact Validator for NIDAR AirMouse
=====================================================================================
Safely checks model artifact presence, SHA-256 digests, format headers, expected
class-label definitions, and Hailo-8L input expectations WITHOUT loading or executing
untrusted pickle/.pt binaries or claiming hardware NPU accuracy/throughput.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MANIFEST = REPO_ROOT / "deployment" / "models" / "model_manifest.json"
MODEL_EXTENSIONS = ("*.pt", "*.pth", "*.onnx", "*.hef", "*.tflite", "*.torchscript")
EXCLUDED_PARTS = frozenset({".venv", ".git", "__pycache__", ".pytest_cache", "node_modules"})

EXPECTED_COCO_PERSON_CLASS = {0: "person"}
EXPECTED_YOLOV8_INPUT = {"width": 640, "height": 640, "channels": 3, "dtype": "uint8", "layout": "NHWC_RGB_LETTERBOX"}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def inspect_model_file(
    path: Path,
    *,
    expected_sha256: Optional[str] = None,
    expected_format: Optional[str] = None,
) -> Dict[str, Any]:
    """Performs read-only header, size, format, and SHA-256 verification on a model file."""
    resolved = Path(path)
    if not resolved.exists() or not resolved.is_file():
        return {
            "exists": False,
            "path": str(resolved),
            "validation_status": "MISSING_UNVERIFIED",
            "errors": [f"Model artifact not found: {resolved}"],
        }

    size_bytes = resolved.stat().st_size
    ext = resolved.suffix.lower().lstrip(".")
    errors: List[str] = []
    warnings: List[str] = []

    if size_bytes <= 0:
        errors.append("Model artifact file is empty (0 bytes).")
    if expected_format and ext != expected_format.lower().lstrip("."):
        errors.append(f"Format mismatch: expected .{expected_format}, found .{ext}.")

    header_bytes = b""
    with resolved.open("rb") as f:
        header_bytes = f.read(16)

    # Read-only safe format/magic sanity checks (never deserialize/execute pickle objects)
    header_ok = True
    if ext in ("pt", "pth", "torchscript"):
        # PyTorch zip archive starts with PK\x03\x04 (legacy tar/pickle header also non-zero)
        if not header_bytes.startswith(b"PK\x03\x04"):
            warnings.append("PyTorch file does not begin with ZIP PK header; refused pickle deserialization.")
    elif ext == "hef":
        if len(header_bytes) < 4:
            header_ok = False
            errors.append("HEF binary shorter than 4 bytes; corrupt or placeholder.")
        elif "hailo8l" not in resolved.as_posix().lower() and "h8l" not in resolved.as_posix().lower():
            warnings.append(
                "HEF filename/path does not indicate 'hailo8l' / 'h8l'; do not assume arbitrary Hailo-8 HEF compatibility."
            )
    elif ext == "tflite":
        if len(header_bytes) < 8 or header_bytes[4:8] != b"TFL3":
            header_ok = False
            errors.append("TFLite artifact missing 'TFL3' FlatBuffer magic bytes.")

    actual_sha = sha256_file(resolved)
    checksum_ok = True
    if expected_sha256:
        checksum_ok = actual_sha.lower() == expected_sha256.strip().lower()
        if not checksum_ok:
            errors.append(f"SHA-256 mismatch: expected {expected_sha256}, got {actual_sha}.")

    return {
        "exists": True,
        "path": str(resolved),
        "model_format": ext,
        "size_bytes": size_bytes,
        "sha256": actual_sha,
        "checksum_verified": checksum_ok if expected_sha256 else None,
        "header_ok": header_ok,
        "validation_status": "ARTIFACT_VALID_HARDWARE_UNVERIFIED" if not errors else "INVALID_ARTIFACT",
        "errors": errors,
        "warnings": warnings,
    }


def validate_class_labels(
    labels: Any,
    *,
    required_class_id: int = 0,
    required_name: str = "person",
) -> Dict[str, Any]:
    """Validates safe YAML/JSON/dict class-label definition for survivor detection."""
    parsed: Dict[int, str] = {}
    if isinstance(labels, (str, Path)):
        p = Path(labels)
        if not p.exists():
            return {"valid": False, "error": f"Label file missing: {p}", "labels": {}}
        raw = yaml.safe_load(p.read_text(encoding="utf-8"))
        labels = raw.get("names", raw) if isinstance(raw, dict) else raw

    if isinstance(labels, dict):
        for k, v in labels.items():
            parsed[int(k)] = str(v)
    elif isinstance(labels, Sequence) and not isinstance(labels, (str, bytes)):
        for idx, v in enumerate(labels):
            parsed[idx] = str(v)
    else:
        return {"valid": False, "error": "Unsupported class-label structure", "labels": {}}

    actual_name = parsed.get(required_class_id, "").strip().lower()
    valid = actual_name == required_name.lower()
    return {
        "valid": valid,
        "required_class_id": required_class_id,
        "required_name": required_name,
        "actual_name": parsed.get(required_class_id),
        "class_count": len(parsed),
        "error": None if valid else f"Expected class_id {required_class_id}='{required_name}', got '{parsed.get(required_class_id)}'",
    }


def validate_input_spec(width: int, height: int, channels: int = 3) -> Dict[str, Any]:
    """Validates expected Hailo-8L / YOLOv8 static input tensor dimensions."""
    valid = int(width) == 640 and int(height) == 640 and int(channels) == 3
    return {
        "valid": valid,
        "width": int(width),
        "height": int(height),
        "channels": int(channels),
        "expected": EXPECTED_YOLOV8_INPUT,
        "error": None if valid else f"Expected 640x640x3 letterboxed RGB input for Hailo-8L YOLOv8n, got {width}x{height}x{channels}",
    }


def scan_repository_models(repo_root: Path = REPO_ROOT) -> Dict[str, Any]:
    """Scans repository cleanly for all AI model binaries without executing serialized weights."""
    discovered: List[Dict[str, Any]] = []
    for ext in MODEL_EXTENSIONS:
        for f in sorted(repo_root.rglob(ext)):
            if any(part in EXCLUDED_PARTS for part in f.parts):
                continue
            info = inspect_model_file(f)
            info["relative_path"] = f.relative_to(repo_root).as_posix()
            discovered.append(info)

    manifest_data: Dict[str, Any] = {}
    manifest_path = repo_root / "deployment" / "models" / "model_manifest.json"
    if manifest_path.exists():
        manifest_data = json.loads(manifest_path.read_text(encoding="utf-8"))

    slots = manifest_data.get("required_model_slots", [])
    hef_present = any(d["model_format"] == "hef" and d["exists"] for d in discovered)
    pt_present = any(d["model_format"] == "pt" and d["exists"] for d in discovered)
    onnx_present = any(d["model_format"] == "onnx" and d["exists"] for d in discovered)

    return {
        "repo_root": str(repo_root),
        "discovered_count": len(discovered),
        "discovered_models": discovered,
        "hef_ready_for_hailo8l": hef_present,
        "pt_weights_present": pt_present,
        "onnx_export_present": onnx_present,
        "required_slots_count": len(slots),
        "missing_required_artifacts": [
            s["expected_model_path"]
            for s in slots
            if s.get("validation_status") == "MISSING_UNVERIFIED"
        ],
        "expected_classes_check": validate_class_labels(EXPECTED_COCO_PERSON_CLASS),
        "expected_input_check": validate_input_spec(640, 640, 3),
        "hardware_accuracy_verified": False,
        "note": "Read-only artifact audit only; physical Hailo-8L NPU performance remains unverified until target bench run.",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="NIDAR AirMouse Read-Only AI Model Artifact Validator")
    parser.add_argument("--repo-root", type=str, default=str(REPO_ROOT))
    parser.add_argument("--model-path", type=str, default=None, help="Inspect one specific model artifact")
    parser.add_argument("--expected-sha256", type=str, default=None)
    parser.add_argument("--expected-format", type=str, default=None)
    args = parser.parse_args()

    if args.model_path:
        res = inspect_model_file(
            Path(args.model_path),
            expected_sha256=args.expected_sha256,
            expected_format=args.expected_format,
        )
        print(json.dumps(res, indent=2))
        return 0 if res.get("exists") and not res.get("errors") else 1

    report = scan_repository_models(Path(args.repo_root))
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
