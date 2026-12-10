"""
Task 30 Regression Tests — NIDAR AirMouse Blender V8, Gazebo, SITL & GCS Governance.
Note: External Blender V8 assets, Gazebo simulator, and ArduPilot SITL runtime are absent
in this workspace; all SDF/world/V8 checks below use isolated temporary XML/JSON test
fixtures and explicitly keep live Gazebo/SITL verification separate.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import aiohttp
import pytest

GCS_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = GCS_ROOT.parent
for _p in (str(GCS_ROOT), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from backend.server import GCSServer
from config.config_manager import ConfigManager
from mapping.grid_manager import GridManager
from scripts.verify_gazebo_sitl_env import audit_simulation_environment
from simulation.arena_geometry import (
    compare_arena_geometries,
    inspect_sdf_model_or_world,
    validate_geometry_manifest,
    verify_landmark_transform,
)


def test_task30_geometry_manifest_checksums_and_missing_assets_report():
    res = validate_geometry_manifest(repo_root=REPO_ROOT)
    assert res["ok"] is True
    assert res["workspace_assets_valid"] is True
    assert res["verified_assets"]["gcs_reference_arena"]["sha256_match"] is True
    assert res["verified_assets"]["gcs_reference_overlay"]["sha256_match"] is True

    # External Blender V8 & Gazebo assets are absent in workspace and flagged honestly
    missing_ids = {m["asset_id"] for m in res["missing_external_assets"]}
    assert "blender_v8_script" in missing_ids
    assert "blender_v8_geometry_json" in missing_ids
    assert "gazebo_world_sdf" in missing_ids
    assert "airmouse_drone_sdf" in missing_ids
    assert len(res["landmarks"]) >= 4


def test_task30_geometry_discrepancy_and_finite_corridor_clearance():
    ref_path = GCS_ROOT / "simulation" / "arenas" / "airmouse_reference_v2_2.json"
    gcs_ref = json.loads(ref_path.read_text(encoding="utf-8"))

    # Centerline 1.0m corridor with 0.12m thick walls narrows face-to-face clear width to 0.88m (< 1.0m)
    diff_thin = compare_arena_geometries(gcs_ref, None, v8_wall_thickness_m=0.12)
    cats_thin = {d["category"] for d in diff_thin["discrepancies"]}
    assert "CORRIDOR_CLEAR_WIDTH_VIOLATION" in cats_thin
    assert diff_thin["estimated_clear_corridor_m"] == pytest.approx(0.88)
    assert diff_thin["approval_required_before_sync"] is True

    # Compare against synthetic V8 export fixture differing in wall count & vertical clearance
    mock_v8 = {
        "arena_dimensions": {
            "width_meters": 15.0,
            "height_meters": 14.0,
            "wall_thickness_m": 0.08,
            "wall_height_m": 2.1,
        },
        "wall_segments": [{"id": i} for i in range(105)],
    }
    diff_v8 = compare_arena_geometries(gcs_ref, mock_v8)
    assert diff_v8["compared"] is True
    cats_v8 = {d["category"] for d in diff_v8["discrepancies"]}
    assert "ARENA_DIMENSIONS" in cats_v8
    assert "WALL_SEGMENT_COUNT" in cats_v8
    assert "VERTICAL_CLEARANCE" in cats_v8
    assert diff_v8["approval_required_before_sync"] is True


def test_task30_sdf_parsing_missing_assets_and_plugin_compatibility(tmp_path):
    # 1. Missing SDF file fails cleanly without fabricating geometry
    miss = inspect_sdf_model_or_world(tmp_path / "nonexistent_world.sdf")
    assert miss["exists"] is False and miss["status"] == "ASSET_MISSING"

    # 2. Valid temporary Gazebo Harmonic / ArduPilot drone SDF
    mesh_file = tmp_path / "airmouse_frame.stl"
    mesh_file.write_text("solid mock\nendsolid mock\n", encoding="utf-8")
    valid_sdf = tmp_path / "airmouse_drone.sdf"
    valid_sdf.write_text(f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="airmouse_drone">
    <link name="base_link">
      <inertial><mass>2.4</mass></inertial>
      <visual name="v1"><geometry><mesh><uri>{mesh_file.name}</uri><scale>1 1 1</scale></mesh></geometry></visual>
      <collision name="c1"><geometry><mesh><uri>{mesh_file.name}</uri><scale>1 1 1</scale></mesh></geometry></collision>
      <sensor name="imu_sensor" type="imu"></sensor>
      <sensor name="rplidar" type="gpu_lidar"></sensor>
    </link>
    <plugin filename="ArduPilotPlugin" name="ardupilot_plugin"/>
  </model>
</sdf>
""", encoding="utf-8")
    ok_res = inspect_sdf_model_or_world(valid_sdf)
    assert ok_res["valid"] is True
    assert ok_res["inertial_masses_kg"] == [2.4]
    assert len(ok_res["sensors"]) == 2
    assert ok_res["mixed_gazebo_generations"] is False

    # 3. Mixed plugins + missing URI + visual without collision detection
    bad_sdf = tmp_path / "broken_world.sdf"
    bad_sdf.write_text("""<?xml version="1.0" ?>
<sdf version="1.7">
  <model name="broken">
    <link name="wall_link">
      <visual name="v1"><geometry><mesh><uri>model://missing_maze/meshes/v8.dae</uri></mesh></geometry></visual>
    </link>
    <plugin filename="libArduPilotPlugin.so" name="classic"/>
    <plugin filename="ArduPilotPlugin" name="modern"/>
  </model>
</sdf>
""", encoding="utf-8")
    bad_res = inspect_sdf_model_or_world(bad_sdf)
    assert bad_res["valid"] is False
    assert bad_res["mixed_gazebo_generations"] is True
    assert "model://missing_maze/meshes/v8.dae" in bad_res["missing_uris"]
    assert any("collision" in e.lower() for e in bad_res["errors"])


@pytest.mark.asyncio
async def test_task30_coordinate_transform_requires_landmark_evidence_and_isolation(tmp_path):
    # Default config keeps sitl_frame_transform_verified=False until proven with landmarks
    cfg_mgr = ConfigManager(str(GCS_ROOT / "config" / "config.json"))
    assert cfg_mgr.config.communication.sitl_frame_transform_verified is False

    # Direct landmark check rejects mismatched coordinates and accepts exact A1/launch alignment
    ok_bad, errs_bad, _ = verify_landmark_transform(
        origin_offset_x_m=0.0,
        origin_offset_y_m=0.0,
        yaw_offset_deg=0.0,
        landmark_pairs=[
            {"id": "LAUNCH_CENTER", "ned": [-0.55, 0.5, 0.0], "expected_map": [5.0, 5.0]},
            {"id": "ENTRY_EXIT_A1", "ned": [0.0, 0.5, 0.0], "expected_map": [0.5, 0.0]},
        ],
    )
    assert ok_bad is False and len(errs_bad) >= 1

    # Grid launch-zone & out-of-bounds boundaries remain intact
    gm = GridManager(15.0, 15.0, 1.0)
    assert gm.metric_to_grid(0.5, -0.55) == "LAUNCH_ZONE"
    assert gm.metric_to_grid(0.5, 0.5) == "A1"
    assert gm.metric_to_grid(18.0, 18.0) == "OUT_OF_BOUNDS"

    srv = GCSServer(host="127.0.0.1", port=0, db_path=str(tmp_path / "task30_srv.db"))
    await srv.start_server()
    base = f"http://127.0.0.1:{srv.port}"
    try:
        async with aiohttp.ClientSession() as session:
            # Reject verifying transform via checkbox / bare verified=True without landmark evidence
            r_bare = await session.post(
                f"{base}/api/telemetry/source",
                json={
                    "telemetry_source": "EXTERNAL_SITL",
                    "frame_transform": {"verified": True, "verification_source": "UI_CHECKBOX"},
                },
            )
            assert r_bare.status == 400
            assert "landmark" in (await r_bare.json())["error"].lower()

            # Accept verified transform ONLY when backed by matching landmark correspondence
            r_good = await session.post(
                f"{base}/api/telemetry/source",
                json={
                    "telemetry_source": "EXTERNAL_SITL",
                    "frame_transform": {
                        "verified": True,
                        "origin_offset_x_m": 0.0,
                        "origin_offset_y_m": 0.0,
                        "yaw_offset_deg": 0.0,
                        "landmark_checks": [
                            {"id": "LAUNCH_CENTER", "ned": [-0.55, 0.5, 0.0], "expected_map": [0.5, -0.55]},
                            {"id": "ENTRY_EXIT_A1", "ned": [0.0, 0.5, 0.0], "expected_map": [0.5, 0.0]},
                        ],
                    },
                },
            )
            assert r_good.status == 200
            g_json = await r_good.json()
            assert g_json["sitl"]["frame_transform"]["verified"] is True
            assert "LANDMARK_VERIFIED" in str(g_json["sitl"]["frame_transform"]["verification_evidence"])
            assert g_json["physical_flight_ready"] is False
            assert g_json["outbound_commands_disabled"] is True

            # COMPETITION mode keeps reference walls isolated and occupancy grid untouched
            r_comp = await session.post(f"{base}/api/competition/mode", json={"operation_mode": "COMPETITION"})
            assert r_comp.status == 200
            comp_snap = await r_comp.json()
            assert comp_snap["reference_arena"] is None
            assert comp_snap["competition_grid"]["mapped_cells_count"] == 0
    finally:
        await srv.stop_server()


def test_task30_missing_env_honest_reporting():
    audit = audit_simulation_environment()
    assert audit["geometry_manifest"]["ok"] is True
    assert "terminal_commands_reference" in audit
    assert isinstance(audit["live_gazebo_available"], bool)
    assert isinstance(audit["live_ardupilot_sitl_available"], bool)
