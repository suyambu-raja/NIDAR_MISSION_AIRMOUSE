"""
Geometry Consistency, Gazebo SDF/World Audit, and Coordinate Landmark Validator.
Validates existing NIDAR AirMouse arena definitions, detects discrepancies against
external Blender V8 exports without fabricating missing assets, audits Gazebo SDF/URDF
files when supplied, and enforces landmark-based SITL coordinate-frame verification.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET


MIN_VERTICAL_CLEARANCE_M = 2.4384
MIN_CORRIDOR_CLEAR_WIDTH_M = 1.0
MAX_ARENA_WIDTH_M = 15.0
MAX_ARENA_HEIGHT_M = 15.0
LAUNCH_ZONE_SIZE_M = 0.6096


def compute_sha256(file_path: Path) -> str:
    h = hashlib.sha256()
    with open(file_path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def validate_geometry_manifest(
    manifest_path: Optional[Path] = None,
    *,
    repo_root: Optional[Path] = None,
) -> Dict[str, Any]:
    """
    Validates geometry_manifest.json checksums, Rulebook v2.2 dimensions, and
    reports missing external Blender V8 / Gazebo assets honestly.
    """
    gcs_root = Path(__file__).resolve().parent.parent
    root = repo_root or gcs_root.parent
    mpath = manifest_path or (gcs_root / "simulation" / "arenas" / "geometry_manifest.json")
    if not mpath.exists():
        return {
            "ok": False,
            "error": f"Geometry manifest missing at {mpath}",
            "workspace_assets_valid": False,
            "missing_external_assets": [],
        }

    manifest = json.loads(mpath.read_text(encoding="utf-8"))
    errors: List[str] = []
    warnings: List[str] = []
    verified_assets: Dict[str, Any] = {}

    for key, entry in (manifest.get("workspace_assets") or {}).items():
        rel_p = str(entry.get("path", ""))
        full_p = root / rel_p
        if not full_p.exists():
            errors.append(f"Missing workspace asset '{key}': {rel_p}")
            verified_assets[key] = {"exists": False, "path": rel_p}
            continue
        actual_sha = compute_sha256(full_p)
        expected_sha = str(entry.get("sha256") or "").lower().strip()
        sha_match = bool(expected_sha and actual_sha == expected_sha)
        if expected_sha and not sha_match:
            errors.append(f"SHA-256 mismatch on '{key}' ({rel_p}): expected {expected_sha[:12]}, got {actual_sha[:12]}")
        verified_assets[key] = {
            "exists": True,
            "path": rel_p,
            "sha256": actual_sha,
            "sha256_match": sha_match,
        }

    missing_external = [
        {
            "asset_id": item.get("asset_id"),
            "expected_name": item.get("expected_name"),
            "status": item.get("status", "MISSING_IN_WORKSPACE"),
        }
        for item in (manifest.get("external_required_assets") or [])
        if str(item.get("status", "")).upper() != "AVAILABLE"
    ]
    if missing_external:
        warnings.append(
            f"{len(missing_external)} external Blender V8 / Gazebo assets not present in workspace; live Gazebo simulation pending."
        )

    rules = manifest.get("official_rulebook_constraints") or {}
    if float(rules.get("max_arena_width_m", 0.0)) > MAX_ARENA_WIDTH_M or float(rules.get("max_arena_height_m", 0.0)) > MAX_ARENA_HEIGHT_M:
        errors.append("Rulebook max arena dimensions cannot exceed 15.0m x 15.0m.")
    if float(rules.get("min_vertical_clearance_m", 0.0)) < MIN_VERTICAL_CLEARANCE_M - 1e-4:
        errors.append("min_vertical_clearance_m must be >= 2.4384m (8 ft).")

    return {
        "ok": len(errors) == 0,
        "manifest_version": manifest.get("manifest_version"),
        "rulebook_version": manifest.get("rulebook_version"),
        "workspace_assets_valid": len(errors) == 0,
        "verified_assets": verified_assets,
        "missing_external_assets": missing_external,
        "landmarks": manifest.get("landmarks", []),
        "errors": errors,
        "warnings": warnings,
    }


def compare_arena_geometries(
    gcs_ref: Dict[str, Any],
    external_v8: Optional[Dict[str, Any]] = None,
    *,
    v8_wall_thickness_m: Optional[float] = None,
) -> Dict[str, Any]:
    """
    Compares GCS schematic airmouse_reference_v2_2.json against an external Blender V8 geometry JSON
    (if available) and audits corridor clear width (centerline_spacing - wall_thickness_m).
    Never overwrites V8 geometry with GCS schematic assumptions.
    """
    gcs_dims = gcs_ref.get("arena_dimensions", {})
    gcs_walls = gcs_ref.get("wall_segments", [])
    gcs_rooms = gcs_ref.get("rooms", [])
    gcs_w = float(gcs_dims.get("width_meters", 15.0))
    gcs_h = float(gcs_dims.get("height_meters", 15.0))
    gcs_cell = float(gcs_dims.get("cell_size_meters", 1.0))

    discrepancies: List[Dict[str, Any]] = []
    thickness = float(v8_wall_thickness_m) if (v8_wall_thickness_m is not None and math.isfinite(v8_wall_thickness_m)) else 0.0
    nominal_clear = round(gcs_cell - max(0.0, thickness), 4)
    if thickness <= 0.0:
        discrepancies.append({
            "category": "WALL_THICKNESS_SCHEMATIC",
            "severity": "WARNING",
            "message": "GCS reference fixture uses zero-thickness wall centerlines; clear face-to-face width requires Blender V8 collision thickness verification.",
            "requires_team_approval": True,
        })
    elif nominal_clear < MIN_CORRIDOR_CLEAR_WIDTH_M:
        discrepancies.append({
            "category": "CORRIDOR_CLEAR_WIDTH_VIOLATION",
            "severity": "CRITICAL",
            "message": (
                f"Centerline 1.0m walls with thickness {thickness:.3f}m yield {nominal_clear:.3f}m clear corridor width "
                f"(< {MIN_CORRIDOR_CLEAR_WIDTH_M:.1f}m Rulebook V2.2 minimum)."
            ),
            "requires_team_approval": True,
        })

    if external_v8 is None:
        discrepancies.append({
            "category": "EXTERNAL_V8_MISSING",
            "severity": "WARNING",
            "message": "External Blender V8 geometry JSON (AirMouse_V8_Plane_Final_Geometry) is not present in workspace for automated diff.",
            "requires_team_approval": True,
        })
        return {
            "compared": False,
            "gcs_wall_segments": len(gcs_walls),
            "gcs_rooms": len(gcs_rooms),
            "gcs_arena_m": [gcs_w, gcs_h],
            "estimated_clear_corridor_m": nominal_clear if thickness > 0 else None,
            "discrepancies": discrepancies,
            "approval_required_before_sync": True,
        }

    v8_dims = external_v8.get("arena_dimensions", external_v8)
    v8_w = float(v8_dims.get("width_meters", external_v8.get("width", gcs_w)))
    v8_h = float(v8_dims.get("height_meters", external_v8.get("height", gcs_h)))
    v8_walls = external_v8.get("wall_segments", external_v8.get("walls", []))
    v8_thick = float(v8_dims.get("wall_thickness_m", thickness or 0.0))
    v8_height_z = float(v8_dims.get("wall_height_m", MIN_VERTICAL_CLEARANCE_M))

    if abs(v8_w - gcs_w) > 1e-3 or abs(v8_h - gcs_h) > 1e-3:
        discrepancies.append({
            "category": "ARENA_DIMENSIONS",
            "severity": "ERROR",
            "gcs_value": [gcs_w, gcs_h],
            "v8_value": [v8_w, v8_h],
            "message": f"Arena dimensions differ: GCS={gcs_w}x{gcs_h}m vs Blender V8={v8_w}x{v8_h}m.",
            "requires_team_approval": True,
        })
    if len(v8_walls) != len(gcs_walls):
        discrepancies.append({
            "category": "WALL_SEGMENT_COUNT",
            "severity": "WARNING",
            "gcs_value": len(gcs_walls),
            "v8_value": len(v8_walls),
            "message": f"Wall segment count differs: GCS={len(gcs_walls)} vs Blender V8={len(v8_walls)}.",
            "requires_team_approval": True,
        })
    if v8_height_z < MIN_VERTICAL_CLEARANCE_M - 1e-4:
        discrepancies.append({
            "category": "VERTICAL_CLEARANCE",
            "severity": "ERROR",
            "v8_value": v8_height_z,
            "message": f"Blender V8 wall/ceiling height {v8_height_z:.4f}m is below Rulebook minimum {MIN_VERTICAL_CLEARANCE_M}m.",
            "requires_team_approval": True,
        })

    return {
        "compared": True,
        "gcs_wall_segments": len(gcs_walls),
        "v8_wall_segments": len(v8_walls),
        "gcs_arena_m": [gcs_w, gcs_h],
        "v8_arena_m": [v8_w, v8_h],
        "v8_wall_thickness_m": v8_thick,
        "estimated_clear_corridor_m": round(gcs_cell - max(0.0, v8_thick), 4),
        "discrepancies": discrepancies,
        "approval_required_before_sync": len(discrepancies) > 0,
    }


def inspect_sdf_model_or_world(
    sdf_path: Path,
    *,
    asset_search_roots: Optional[List[Path]] = None,
) -> Dict[str, Any]:
    """
    Validates a Gazebo SDF/World file for asset existence, visual/collision correspondence,
    inertial properties, Gazebo Classic vs Modern gz-sim plugin compatibility, and sensors.
    """
    if not sdf_path.exists():
        return {
            "exists": False,
            "valid": False,
            "status": "ASSET_MISSING",
            "path": str(sdf_path),
            "error": f"SDF/World file does not exist: {sdf_path}",
        }

    try:
        tree = ET.parse(sdf_path)
        root = tree.getroot()
    except ET.ParseError as exc:
        return {
            "exists": True,
            "valid": False,
            "status": "INVALID_XML",
            "path": str(sdf_path),
            "error": f"XML parse error: {exc}",
        }

    sdf_ver = root.attrib.get("version", "UNKNOWN")
    roots = [sdf_path.parent] + list(asset_search_roots or [])
    missing_uris: List[str] = []
    mesh_scales: List[str] = []
    visual_count = 0
    collision_count = 0
    inertial_masses: List[float] = []
    plugins: List[str] = []
    sensors: List[Dict[str, str]] = []

    for elem in root.iter():
        tag = elem.tag.split("}")[-1]
        if tag == "visual":
            visual_count += 1
        elif tag == "collision":
            collision_count += 1
        elif tag == "uri" and elem.text:
            uri = elem.text.strip()
            if uri.startswith(("model://", "package://")):
                rel = uri.split("://", 1)[1]
                if not any((r / rel).exists() for r in roots):
                    missing_uris.append(uri)
            elif not uri.startswith(("http://", "https://")):
                if not any((r / uri).exists() for r in roots):
                    missing_uris.append(uri)
        elif tag == "scale" and elem.text:
            mesh_scales.append(elem.text.strip())
        elif tag == "mass" and elem.text:
            try:
                mval = float(elem.text.strip())
                if math.isfinite(mval):
                    inertial_masses.append(mval)
            except ValueError:
                pass
        elif tag == "plugin":
            fname = elem.attrib.get("filename", "")
            pname = elem.attrib.get("name", "")
            plugins.append(f"{pname}:{fname}")
        elif tag == "sensor":
            sensors.append({
                "name": elem.attrib.get("name", ""),
                "type": elem.attrib.get("type", ""),
            })

    has_classic_ardupilot = any("libArduPilotPlugin.so" in p or "gazebo_ros" in p for p in plugins)
    has_modern_gz_ardupilot = any("ArduPilotPlugin" in p and ".so" not in p.split(":")[0] or "ardupilot-gazebo" in p or "gz-sim" in p for p in plugins)
    mixed_plugins = has_classic_ardupilot and has_modern_gz_ardupilot

    errors: List[str] = []
    warnings: List[str] = []
    if visual_count > 0 and collision_count == 0:
        errors.append("SDF contains visual geometry without corresponding collision geometry.")
    elif visual_count != collision_count:
        warnings.append(f"Visual count ({visual_count}) differs from collision count ({collision_count}); inspect collision parity.")
    if missing_uris:
        errors.append(f"Missing referenced asset URIs: {', '.join(missing_uris)}")
    if mixed_plugins:
        errors.append("Mixed Gazebo Classic and modern gz-sim plugins detected in SDF.")
    if any(m <= 0 for m in inertial_masses):
        errors.append("Non-positive inertial mass encountered in SDF.")

    return {
        "exists": True,
        "valid": len(errors) == 0,
        "status": "VALIDATED_STRUCTURE" if len(errors) == 0 else "VALIDATION_FAILED",
        "path": str(sdf_path),
        "sdf_version": sdf_ver,
        "visual_count": visual_count,
        "collision_count": collision_count,
        "inertial_masses_kg": inertial_masses,
        "mesh_scales": mesh_scales,
        "missing_uris": missing_uris,
        "plugins": plugins,
        "sensors": sensors,
        "mixed_gazebo_generations": mixed_plugins,
        "errors": errors,
        "warnings": warnings,
    }


def verify_landmark_transform(
    *,
    origin_offset_x_m: float,
    origin_offset_y_m: float,
    yaw_offset_deg: float,
    landmark_pairs: List[Dict[str, Any]],
    tolerance_m: float = 0.15,
) -> Tuple[bool, List[str], Dict[str, Any]]:
    """
    Validates that SITL NED -> ENU -> GCS map transformation aligns known reference landmarks
    (e.g. LAUNCH_CENTER, ENTRY_EXIT_A1) within tolerance_m.
    Returns (verified, errors, report). Requires >= 2 non-collinear/distinct landmarks.
    """
    if not isinstance(landmark_pairs, list) or len(landmark_pairs) < 2:
        return False, ["At least 2 distinct landmark coordinate pairs are required for transform verification."], {}

    for nm, val in (("origin_offset_x_m", origin_offset_x_m), ("origin_offset_y_m", origin_offset_y_m), ("yaw_offset_deg", yaw_offset_deg)):
        if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
            return False, [f"Transform parameter '{nm}' must be finite."], {}

    rad = math.radians(float(yaw_offset_deg))
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    errors: List[str] = []
    residuals: List[Dict[str, Any]] = []
    unique_expected = set()

    for idx, pair in enumerate(landmark_pairs):
        if not isinstance(pair, dict):
            return False, [f"Landmark entry #{idx} must be an object."], {}
        ned = pair.get("ned")
        exp = pair.get("expected_map")
        if not (isinstance(ned, (list, tuple)) and len(ned) >= 2 and isinstance(exp, (list, tuple)) and len(exp) >= 2):
            return False, [f"Landmark entry #{idx} must contain 'ned': [N, E, ...] and 'expected_map': [X, Y]."], {}
        try:
            n_val = float(ned[0])
            e_val = float(ned[1])
            tx = float(exp[0])
            ty = float(exp[1])
        except (TypeError, ValueError):
            return False, [f"Landmark entry #{idx} contains non-numeric coordinates."], {}
        if not all(math.isfinite(v) for v in (n_val, e_val, tx, ty)):
            return False, [f"Landmark entry #{idx} contains non-finite coordinates."], {}

        unique_expected.add((round(tx, 3), round(ty, 3)))
        # Base ENU from NED: enu_x = E, enu_y = N
        gx = e_val * cos_a - n_val * sin_a + float(origin_offset_x_m)
        gy = e_val * sin_a + n_val * cos_a + float(origin_offset_y_m)
        err_m = round(math.hypot(gx - tx, gy - ty), 4)
        residuals.append({
            "id": str(pair.get("id", f"LM_{idx + 1}")),
            "computed_map": [round(gx, 4), round(gy, 4)],
            "expected_map": [tx, ty],
            "error_m": err_m,
        })
        if err_m > float(tolerance_m):
            errors.append(f"Landmark '{pair.get('id', idx)}' error {err_m:.3f}m exceeds tolerance {tolerance_m:.3f}m.")

    if len(unique_expected) < 2:
        errors.append("Landmarks must represent at least 2 spatially distinct reference coordinates.")

    max_err = max((r["error_m"] for r in residuals), default=None)
    ok = len(errors) == 0 and max_err is not None
    return ok, errors, {
        "verified": ok,
        "tolerance_m": float(tolerance_m),
        "max_error_m": max_err,
        "residuals": residuals,
    }
