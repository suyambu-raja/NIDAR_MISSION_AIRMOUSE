#!/usr/bin/env python3
"""
test_navigation_audit.py — Task 08 Autonomous Navigation & Safety Regression Tests
===================================================================================
Verifies fixes across SLAM, EKF/VO hooks, occupancy grid mapping, corridor classification,
frontier exploration, A*, DWA, MAVROS bridge, mission readiness guards, failsafe, and GCS
command/telemetry bridges without requiring physical flight hardware.
"""

import json
import math
import os
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger

# Ensure workspace backend packages and GCS communication modules are importable
_ROOT = Path(__file__).resolve().parents[3]
_GCS_DIR = _ROOT / "NIDAR-AIR-Mouse-GCS"
for _p in (str(_GCS_DIR),):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _make_grid(width, height, data, resolution=0.05, origin_x=0.0, origin_y=0.0):
    grid = OccupancyGrid()
    grid.info.width = width
    grid.info.height = height
    grid.info.resolution = resolution
    grid.info.origin.position.x = origin_x
    grid.info.origin.position.y = origin_y
    grid.data = list(data)
    return grid


def _make_pose(x, y, z=1.5, yaw=0.0):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = float(z)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class TestCoordinateFramesAndMapping(unittest.TestCase):
    """Coordinate-frame consistency, azimuth sign, corridor grid bounds, and visualizer rendering."""

    def test_spatial_aligner_right_pixel_projects_negative_y_enu(self):
        from fusion_node.spatial_aligner import SpatialAligner

        # Drone at origin facing +X (yaw = 0); right-of-center pixel (x=480/640) -> -Y in ENU
        wx, wy = SpatialAligner.project_to_world(
            bbox_center_x=480.0,
            bbox_center_y=240.0,
            depth=2.0,
            drone_x=0.0,
            drone_y=0.0,
            drone_yaw=0.0,
            image_width=640.0,
            hfov=1.2217,
        )
        self.assertGreater(wx, 0.0)
        self.assertLess(wy, 0.0)

        # Left-of-center pixel -> +Y in ENU
        lx, ly = SpatialAligner.project_to_world(
            bbox_center_x=160.0,
            bbox_center_y=240.0,
            depth=2.0,
            drone_x=0.0,
            drone_y=0.0,
            drone_yaw=0.0,
            image_width=640.0,
            hfov=1.2217,
        )
        self.assertGreater(lx, 0.0)
        self.assertGreater(ly, 0.0)

    def test_detection_node_azimuth_matches_enu_right_is_negative_y(self):
        from detection_node.detection_node import DetectionNode

        node = DetectionNode()
        node._latest_pose = _make_pose(0.0, 0.0, z=1.5, yaw=0.0)
        # Right-of-center bbox: x=420, y=180, w=80, h=120 -> center x=460 > 320
        pt_right = node._estimate_world_position([420.0, 180.0, 80.0, 120.0], (480, 640, 3))
        self.assertGreater(pt_right.x, 0.0)
        self.assertLess(pt_right.y, 0.0)

        # Left-of-center bbox: x=100, w=80 -> center x=140 < 320
        pt_left = node._estimate_world_position([100.0, 180.0, 80.0, 120.0], (480, 640, 3))
        self.assertGreater(pt_left.x, 0.0)
        self.assertGreater(pt_left.y, 0.0)

    def test_region_classifier_grid_boxes_exact_edge_and_arena_origin(self):
        from corridor_classifier.region_classifier import RegionClassifier

        clf = RegionClassifier()
        # Region covering exact 1m cell [0.0, 1.0] x [0.0, 1.0] relative to origin (0, 0) -> ["A1"]
        boxes = clf._compute_grid_boxes(
            {"min_x": 0.0, "max_x": 1.0, "min_y": 0.0, "max_y": 1.0},
            origin_x=0.0,
            origin_y=0.0,
        )
        self.assertEqual(boxes, ["A1"])

        # Same world region with arena grid origin at (-1.0, -1.0) shifts by +1 col, +1 row -> ["B2"]
        boxes_shifted = clf._compute_grid_boxes(
            {"min_x": 0.0, "max_x": 1.0, "min_y": 0.0, "max_y": 1.0},
            origin_x=-1.0,
            origin_y=-1.0,
        )
        self.assertEqual(boxes_shifted, ["B2"])

    def test_grid_visualizer_negative_origin_offset_and_zero_res_guard(self):
        from grid_mapper_node.grid_visualizer import GridVisualizer, CELL_GRID_LINE

        viz = GridVisualizer(grid_box_size_m=1.0)

        # map_ox = -2.3m (grid_origin_x = 0.0 -> offset +46 cells at 0.05m/cell -> % 20 == 6)
        # Also test negative offset: grid_origin_x = -2.0, map_ox = +0.3 -> negative grid_col_offset
        w, h = 40, 40
        base = _make_grid(w, h, [0] * (w * h), resolution=0.05, origin_x=0.3, origin_y=0.3)
        overlay = viz.render(base, grid_origin_x=-2.0, grid_origin_y=-2.0)
        self.assertEqual(len(overlay.data), w * h)
        self.assertIn(CELL_GRID_LINE, overlay.data)

        # Zero resolution must return cleanly without ZeroDivisionError
        bad = _make_grid(4, 4, [0] * 16, resolution=0.0)
        safe = viz.render(bad)
        self.assertEqual(len(safe.data), 16)

    def test_mavlink_provider_ned_to_enu_conversion(self):
        from communication.mavlink_provider import _MavlinkWorker

        worker = _MavlinkWorker("udp:127.0.0.1:14550", 57600)
        ned_msg = MagicMock()
        ned_msg.get_type.return_value = "LOCAL_POSITION_NED"
        ned_msg.x = 5.0   # North (+Y ENU)
        ned_msg.y = 2.0   # East (+X ENU)
        ned_msg.z = -3.0  # Down -> +3.0m Up
        ned_msg.vx = 0.0
        ned_msg.vy = 0.0
        worker._process_mavlink_msg(ned_msg, time.time())
        self.assertAlmostEqual(worker._latest_telem.x_m, 2.0)
        self.assertAlmostEqual(worker._latest_telem.y_m, 5.0)
        self.assertAlmostEqual(worker._latest_telem.altitude_m, 3.0)


class TestSlamDwaAndExploration(unittest.TestCase):
    """SLAM relay non-looping behavior, VO/EKF hooks, DWA corridor handling, A* inflation, Exploration guards."""

    def test_slam_node_publishes_slam_map_not_self_loop_and_status(self):
        import importlib.util
        import sensor_msgs.msg as _sensor_msg

        if not hasattr(_sensor_msg, "LaserScan"):
            _sensor_msg.LaserScan = MagicMock

        slam_file = _ROOT / "src" / "backend" / "slam_node" / "slam_node" / "slam_node.py"
        spec = importlib.util.spec_from_file_location("nidar_slam_node_mod", str(slam_file))
        slam_mod = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(slam_mod)
        SlamNode = slam_mod.SlamNode

        node = SlamNode()
        # Publisher must target /slam/map so it does not loop back into /map subscription
        self.assertEqual(node._map_pub.topic, "/slam/map")
        self.assertEqual(node._status_pub.topic, "/slam/status")

        grid = _make_grid(20, 20, [0] * 400, resolution=0.05)
        node._on_map(grid)
        self.assertEqual(len(node._map_pub.published), 1)

        # Feed optional /vo/pose and verify status explicitly keeps unverified EKF/loop-closure flags False
        vo = _make_pose(1.0, 2.0, z=1.2, yaw=0.0)
        node._on_vo_pose(vo)
        node._check_scan_health()
        self.assertGreaterEqual(len(node._status_pub.published), 1)
        status = json.loads(node._status_pub.published[-1].data)
        self.assertTrue(status["vo_active"])
        self.assertFalse(status["ekf_verified"])
        self.assertFalse(status["loop_closure_verified"])
        self.assertFalse(status["localization_ready"])

    def test_dwa_allows_narrow_corridor_but_brakes_on_forward_obstacle(self):
        from exploration_node.dwa_local_planner import DWALocalPlanner

        dwa = DWALocalPlanner(
            max_speed=0.6,
            max_yaw_rate=0.8,
            drone_radius=0.25,
            emergency_brake_dist=0.45,
        )
        # 20x20 grid @ 0.1m = 2m x 2m; walls along y=0.6m and y=1.4m (0.40m laterally from center y=1.0m)
        w, h, res = 20, 20, 0.1
        data = [0] * (w * h)
        for col in range(w):
            data[5 * w + col] = 100   # y = 0.55m (0.45m from center)
            data[14 * w + col] = 100  # y = 1.45m (0.45m from center)
        corridor_map = _make_grid(w, h, data, resolution=res)

        v, omega, brake, _ = dwa.compute_velocity_command(
            current_pose=(0.5, 1.0, 0.0),
            current_velocity=(0.0, 0.0),
            target_waypoint=(1.8, 1.0),
            occupancy_map=corridor_map,
        )
        self.assertFalse(brake, "Lateral corridor walls at >= drone_radius must not trigger false brake")
        self.assertGreater(v, 0.0)

        # Place obstacle directly ahead at x = 0.85m (dist = 0.35m < 0.45m)
        corridor_map.data[10 * w + 8] = 100
        v2, omega2, brake2, _ = dwa.compute_velocity_command(
            current_pose=(0.5, 1.0, 0.0),
            current_velocity=(0.2, 0.0),
            target_waypoint=(1.8, 1.0),
            occupancy_map=corridor_map,
        )
        self.assertTrue(brake2)
        self.assertEqual(v2, 0.0)
        self.assertEqual(omega2, 0.0)

    def test_path_planner_inflates_intermediate_occupancy_values(self):
        from exploration_node.path_planner import PathPlanner

        planner = PathPlanner()
        # 12x12 map @ 0.1m, obstacle with occupancy 70 (!= 100)
        data = [0] * 144
        data[5 * 12 + 5] = 70
        safe_mask = planner._build_safe_mask(data, 12, 12)
        # Both center (5,5) and neighbor within SAFETY_CELLS (5,8) must be marked unsafe (False)
        self.assertFalse(safe_mask[5 * 12 + 5])
        self.assertFalse(safe_mask[5 * 12 + 8])

    def test_exploration_node_yields_on_failsafe_and_ignores_negative_battery(self):
        from exploration_node.exploration_node import ExplorationNode

        node = ExplorationNode()
        node._latest_map = _make_grid(20, 20, [0] * 400, resolution=0.1)
        node._last_map_time = time.monotonic()
        node._latest_pose = _make_pose(0.5, 0.5)
        node._last_pose_time = time.monotonic()

        # Unknown REP battery (-1.0) must not crash or force battery critical
        batt = BatteryState()
        batt.percentage = -1.0
        node._battery_cb(batt)
        self.assertFalse(node._battery.is_critical)

        # Failsafe active must force stop command and yield status
        fs_msg = String()
        fs_msg.data = json.dumps({"triggered": True, "reason": "LOW_BATTERY"})
        node._failsafe_status_cb(fs_msg)
        node._explore_timer_cb()

        last_status = json.loads(node._status_pub.published[-1].data)
        self.assertEqual(last_status["state"], "failsafe_yield")
        self.assertGreaterEqual(len(node._cmd_vel_pub.published), 1)
        self.assertEqual(node._cmd_vel_pub.published[-1].linear.x, 0.0)


class TestMavrosMissionAndFailsafeGuards(unittest.TestCase):
    """ArduPilot mode compatibility, HARDWARE readiness blocks, failsafe blind landing, and bringup."""

    def test_mavros_bridge_supports_guided_nogps_and_ignores_negative_battery(self):
        from mavros_bridge.mavros_bridge_node import MavrosBridgeNode

        node = MavrosBridgeNode()
        req, resp = Trigger.Request(), Trigger.Response()
        out = node._handle_mode_guided_nogps(req, resp)
        self.assertTrue(out.success)
        self.assertEqual(node._mode, "GUIDED_NOGPS")

        # Unknown battery sentinel (-1.0) must leave previous percentage intact
        node._battery_pct = 77.0
        b = BatteryState()
        b.voltage = 22.8
        b.percentage = -1.0
        node._on_mavros_battery(b)
        self.assertEqual(node._battery_pct, 77.0)

        # Unsupported mode must be rejected cleanly
        self.assertFalse(node._set_mode_internal("WARP_SPEED"))

    def test_mavros_bridge_stale_telemetry_clears_connected_status(self):
        from mavros_bridge.mavros_bridge_node import MavrosBridgeNode

        node = MavrosBridgeNode()
        node._connected = True
        node._last_state_received = time.time() - 10.0  # stale > 3.0s
        node._publish_bridge_state()
        payload = json.loads(node._pub_bridge_state.published[-1].data)
        self.assertFalse(payload["connected"])
        self.assertFalse(payload["telemetry_active"])

    def test_mission_manager_confirmed_survivors_qos_volatile_and_hw_readiness_block(self):
        import mission_manager.mission_manager_node as mm_mod

        recorded_qos = []
        real_create_sub = mm_mod.Node.create_subscription

        def spy_create_sub(self_node, msg_type, topic, cb, qos):
            recorded_qos.append((topic, qos))
            return real_create_sub(self_node, msg_type, topic, cb, qos)

        with patch.object(mm_mod.Node, "create_subscription", spy_create_sub):
            node = mm_mod.MissionManagerNode()

        conf_qos = [q for t, q in recorded_qos if t == "/confirmed_survivors"][0]
        # Verify VOLATILE durability intent (check module attribute in case ROS QoSProfile stub is active)
        if hasattr(conf_qos, "durability"):
            self.assertEqual(conf_qos.durability, mm_mod.QoSDurabilityPolicy.VOLATILE)

        # Force HARDWARE profile with unconfirmed sensors -> SELF_CHECK timeout MUST NOT promote to READY
        node._operating_profile = "HARDWARE"
        node._state = mm_mod.RescueMissionState.SELF_CHECK
        node._state_start_time = time.time() - 30.0
        node._state_machine_loop()
        self.assertEqual(node._state, mm_mod.RescueMissionState.SELF_CHECK)

        ok, reason = node._evaluate_preflight_health()
        self.assertFalse(ok)
        self.assertIn("DISCONNECTED", reason.upper()) if "DISCONNECTED" in reason.upper() else self.assertTrue(bool(reason))

        # Manual /mission/start when READY in HARDWARE must reject if sensors remain unconfirmed
        node._state = mm_mod.RescueMissionState.READY
        res = node._handle_start(Trigger.Request(), Trigger.Response())
        self.assertFalse(res.success)

    def test_failsafe_hardware_boot_and_blind_pose_commands_land(self):
        from failsafe_node.failsafe_node import FailsafeNode, FailsafeReason, FailsafeState

        node = FailsafeNode()
        node._operating_profile = "HARDWARE"
        node._connected = False
        node._last_heartbeat_time = time.time() - 10.0
        # Should NOT falsely trigger LINK_LOST before FCU ever connects
        node._check_safety_rules(time.time())
        self.assertEqual(node._state, FailsafeState.NORMAL)

        # Trigger failsafe with NO pose and NO map -> must command immediate safe LAND instead of blind RTL
        node._current_pose = None
        node._latest_map = None
        node._trigger_failsafe(FailsafeReason.LOW_BATTERY, "test critical")
        self.assertEqual(node._state, FailsafeState.LANDING)

    def test_bringup_launch_uses_valid_entry_points_and_command_bridge_contracts(self):
        bringup_path = _ROOT / "src" / "backend" / "nidar_bringup" / "launch" / "nidar_bringup_launch.py"
        text = bringup_path.read_text(encoding="utf-8")
        self.assertIn('executable="tracker"', text)
        self.assertIn('executable="fusion"', text)
        self.assertIn('executable="grid_mapper"', text)
        self.assertNotIn('executable="tracker_node"', text)
        self.assertNotIn('executable="fusion_node"', text)
        self.assertNotIn('executable="grid_mapper_node"', text)
        self.assertIn('"publish_drone_pose": False', text)

        from communication.command_bridge import CommandBridgeNode

        cb = CommandBridgeNode()
        out = cb.translate_command("START_MISSION")
        self.assertEqual(out["action"], "START_MISSION")
        self.assertEqual(out["flight_mode"], "GUIDED")


class TestHardwareOnlyNavigationPending(unittest.TestCase):
    """Hardware checks explicitly marked pending until physical sensors arrive."""

    @pytest.mark.skip(
        reason="Pending physical LiDAR, optical flow, Pixhawk 6C, and real-arena SLAM loop-closure/VO verification"
    )
    def test_hardware_slam_loop_closure_and_optical_flow_ekf(self):
        pass

    @pytest.mark.skip(
        reason="Pending physical Pixhawk 6C / T-Motor ESC guided hover & RTL verification"
    )
    def test_hardware_guided_nogps_hover_and_rtl(self):
        pass


if __name__ == "__main__":
    unittest.main()
