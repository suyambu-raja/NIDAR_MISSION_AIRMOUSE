#!/usr/bin/env python3
"""
verify_gazebo_sitl_env.py — Read-Only Gazebo / ArduPilot SITL / Blender V8 Environment Audit
=============================================================================================
Inspects local runtime binaries, geometry manifest integrity, missing Blender V8 / Gazebo assets,
optional SDF world/drone XML files, and emits exact non-destructive 4-terminal launch instructions.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import sys
from typing import Any, Dict, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
GCS_ROOT = REPO_ROOT / "NIDAR-AIR-Mouse-GCS"
for _p in (str(REPO_ROOT), str(GCS_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from simulation.arena_geometry import (
    compare_arena_geometries,
    inspect_sdf_model_or_world,
    validate_geometry_manifest,
)


def audit_simulation_environment(
    *,
    world_sdf: Optional[Path] = None,
    drone_sdf: Optional[Path] = None,
    v8_geometry_json: Optional[Path] = None,
) -> Dict[str, Any]:
    bins = {
        name: shutil.which(name)
        for name in ("wsl", "blender", "gz", "gazebo", "ign", "sim_vehicle.py", "mavproxy.py", "arducopter", "ros2")
    }
    manifest_res = validate_geometry_manifest(repo_root=REPO_ROOT)

    ref_path = GCS_ROOT / "simulation" / "arenas" / "airmouse_reference_v2_2.json"
    gcs_ref = json.loads(ref_path.read_text(encoding="utf-8")) if ref_path.exists() else {}
    v8_data = json.loads(v8_geometry_json.read_text(encoding="utf-8")) if (v8_geometry_json and v8_geometry_json.exists()) else None
    diff_res = compare_arena_geometries(gcs_ref, v8_data)

    world_audit = inspect_sdf_model_or_world(world_sdf) if world_sdf else {"exists": False, "status": "NOT_SUPPLIED_OR_MISSING_IN_WORKSPACE"}
    drone_audit = inspect_sdf_model_or_world(drone_sdf) if drone_sdf else {"exists": False, "status": "NOT_SUPPLIED_OR_MISSING_IN_WORKSPACE"}

    return {
        "repo_root": str(REPO_ROOT),
        "binaries": bins,
        "geometry_manifest": manifest_res,
        "geometry_comparison": diff_res,
        "world_sdf_audit": world_audit,
        "drone_sdf_audit": drone_audit,
        "live_gazebo_available": bool(bins["gz"] or bins["gazebo"] or bins["ign"]),
        "live_ardupilot_sitl_available": bool(bins["sim_vehicle.py"] or bins["arducopter"]),
        "terminal_commands_reference": {
            "powershell_check_wsl": "wsl -l -v",
            "wsl_gazebo_world": "gz sim -v4 -r <path/to/airmouse_v8_world.sdf>",
            "wsl_ardupilot_sitl_mirrored": "sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --out=udp:127.0.0.1:14550 --no-mavproxy",
            "windows_mavlink_probe": ".venv\\Scripts\\python.exe scripts\\verify_sitl_connection.py --connect udpin:127.0.0.1:14550",
            "windows_gcs": ".venv\\Scripts\\python.exe NIDAR-AIR-Mouse-GCS\\main.py --profile SIMULATION --host 127.0.0.1 --port 8080",
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only audit for Blender V8, Gazebo, ArduPilot SITL, and GCS integration.")
    parser.add_argument("--world-sdf", type=Path, default=None, help="Optional path to Gazebo world SDF")
    parser.add_argument("--drone-sdf", type=Path, default=None, help="Optional path to AirMouse drone SDF")
    parser.add_argument("--v8-json", type=Path, default=None, help="Optional path to AirMouse_V8_Plane_Final_Geometry JSON")
    args = parser.parse_args()

    res = audit_simulation_environment(
        world_sdf=args.world_sdf,
        drone_sdf=args.drone_sdf,
        v8_geometry_json=args.v8_json,
    )
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
