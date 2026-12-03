#!/usr/bin/env python3
"""
slam_node.py — NIDAR AirMouse SLAM Node
========================================
Wraps slam_toolbox to provide:
  - Pose estimation (/drone_pose) consumed by grid_mapper_node and fusion_node
  - Occupancy map (/map) consumed by grid_mapper_node and exploration_node

Hardware: RPLIDAR A2M8 on Raspberry Pi 4 (8 GB), ROS 2 Humble
Arena:    Indoor maze, max 15×15m, corridors ≥1m, rooms ≥2×2m

This node does NOT start slam_toolbox itself — that is done by rplidar_launch.py.
Instead it:
  1. Re-publishes /map from slam_toolbox on our canonical topic (same name, same type,
     but we relay through here so other nodes only depend on this node's contract).
  2. Extracts the drone pose from the TF tree (map → base_link) at a fixed rate and
     publishes it on /drone_pose as PoseStamped.
  3. Monitors /scan for dropout and emits a WARN when the LiDAR goes silent.

Why relay instead of directly subscribing to slam_toolbox?
  If we ever swap slam_toolbox for Cartographer or another backend, only this file
  needs changing — all consumers stay untouched.
"""

import os
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

# Message types
import json
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# TF2 — used to extract map→base_link transform and re-publish as PoseStamped
try:
    import tf2_ros
    from tf2_ros import Buffer, TransformListener
    TF2_AVAILABLE = True
except ImportError:
    tf2_ros = None
    Buffer = None
    TransformListener = None
    TF2_AVAILABLE = False


# =============================================================================
# QoS Profiles
# =============================================================================

# Latched-like QoS for /map — new subscribers receive the last published map
# immediately (transient local durability mirrors the slam_toolbox default).
MAP_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)

# Best-effort for high-rate pose — we prefer low latency over guaranteed delivery
POSE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)

# Scan subscriber QoS — must match RPLIDAR driver's publisher (best-effort)
SCAN_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)


class SlamNode(Node):
    """
    SLAM relay + pose extraction node.

    Subscriptions
    -------------
    /scan               (sensor_msgs/LaserScan)      — from RPLIDAR driver
    /map                (nav_msgs/OccupancyGrid)     — from slam_toolbox

    Publications
    ------------
    /map                (nav_msgs/OccupancyGrid)     — re-published (same topic,
                                                       slam_toolbox already publishes
                                                       here; we just validate + forward)
    /drone_pose         (geometry_msgs/PoseStamped)  — extracted from TF map→base_link

    NOTE: slam_toolbox publishes /map itself.  We subscribe to it so we can do
    health-checks (e.g. detect if mapping stalls) and re-publish for any consumer
    that wants SLAM-node-guaranteed delivery semantics.  The relay adds negligible
    overhead on Pi4.
    """

    # -------------------------------------------------------------------------
    # Tunable constants (not ROS params — kept simple for Pi4 resource budget)
    # -------------------------------------------------------------------------
    # How often (seconds) to extract pose from TF and publish /drone_pose
    POSE_PUBLISH_RATE_HZ: float = 10.0

    # How long (seconds) without a /scan message before we log a dropout warning
    SCAN_DROPOUT_TIMEOUT_SEC: float = 2.0

    # TF lookup timeout — keep short to avoid blocking the pose timer
    TF_TIMEOUT_SEC: float = 0.1

    # Frame IDs — must match slam_params.yaml and the static transform in launch
    MAP_FRAME: str = "map"
    BASE_LINK_FRAME: str = "base_link"

    def __init__(self) -> None:
        super().__init__("slam_node")

        self.declare_parameter("operating_profile", os.environ.get("NIDAR_PROFILE", "SIMULATION"))
        self.declare_parameter("relay_vision_pose", True)
        self.declare_parameter("loop_closure_enabled", True)

        self._operating_profile = str(self.get_parameter("operating_profile").value).upper()
        self._relay_vision_pose = bool(self.get_parameter("relay_vision_pose").value)
        self._loop_closure_enabled = bool(self.get_parameter("loop_closure_enabled").value)

        self.get_logger().info(f"slam_node starting — NIDAR AirMouse SLAM relay (profile={self._operating_profile})")

        # ------------------------------------------------------------------ #
        # TF2 buffer + listener                                               #
        # ------------------------------------------------------------------ #
        if TF2_AVAILABLE and Buffer is not None and TransformListener is not None:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
        else:
            self._tf_buffer = None
            self._tf_listener = None

        # ------------------------------------------------------------------ #
        # Subscribers                                                         #
        # ------------------------------------------------------------------ #
        self._scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            SCAN_QOS,
        )
        self._last_scan_time: float = 0.0

        # Subscribe to /map from slam_toolbox (do NOT republish back onto /map)
        self._map_sub = self.create_subscription(
            OccupancyGrid,
            "/map",
            self._on_map,
            MAP_QOS,
        )
        self._last_map: OccupancyGrid | None = None
        self._last_map_time: float = 0.0

        # Optional Visual Odometry / external odometry pose hook (unverified until active)
        self._vo_sub = self.create_subscription(
            PoseStamped,
            "/vo/pose",
            self._on_vo_pose,
            POSE_QOS,
        )
        self._last_vo_pose: PoseStamped | None = None
        self._last_vo_time: float = 0.0

        self._last_tf_pose_time: float = 0.0
        self._odom_tf_available: bool = False

        # ------------------------------------------------------------------ #
        # Publishers                                                          #
        # ------------------------------------------------------------------ #
        # Publish monitored map on /slam/map (avoids self-loop on /map)
        self._map_pub = self.create_publisher(
            OccupancyGrid,
            "/slam/map",
            MAP_QOS,
        )

        # /drone_pose — extracted from TF tree, published at ~10 Hz
        self._pose_pub = self.create_publisher(
            PoseStamped,
            "/drone_pose",
            POSE_QOS,
        )

        # /mavros/vision_pose/pose — optional relay into ArduPilot EKF3 vision input
        self._vision_pose_pub = self.create_publisher(
            PoseStamped,
            "/mavros/vision_pose/pose",
            POSE_QOS,
        )

        # /slam/status — localization, VO, EKF, and loop-closure readiness JSON
        self._status_pub = self.create_publisher(
            String,
            "/slam/status",
            MAP_QOS,
        )

        # ------------------------------------------------------------------ #
        # Timers                                                              #
        # ------------------------------------------------------------------ #
        pose_period = 1.0 / self.POSE_PUBLISH_RATE_HZ
        self._pose_timer = self.create_timer(pose_period, self._publish_pose)

        # Dropout watchdog — check every second, warn if no scan received
        self._watchdog_timer = self.create_timer(1.0, self._check_scan_health)

        self.get_logger().info(
            f"slam_node ready — pose @ {self.POSE_PUBLISH_RATE_HZ} Hz, "
            f"dropout threshold = {self.SCAN_DROPOUT_TIMEOUT_SEC}s"
        )

    # =========================================================================
    # Callbacks
    # =========================================================================

    def _on_scan(self, msg: LaserScan) -> None:
        """
        Receives every LiDAR scan.
        We only update a timestamp here — slam_toolbox does the real processing.
        This is sufficient for dropout detection with minimal CPU overhead.
        """
        self._last_scan_time = time.monotonic()

    def _on_map(self, msg: OccupancyGrid) -> None:
        """
        Receives updated occupancy grid from slam_toolbox, caches it,
        and republishes on /slam/map without creating a self-loop on /map.
        """
        if self._last_map is None:
            width_m = msg.info.width * msg.info.resolution
            height_m = msg.info.height * msg.info.resolution
            self.get_logger().info(
                f"First map received: {msg.info.width}×{msg.info.height} cells "
                f"({width_m:.1f}×{height_m:.1f}m) @ {msg.info.resolution}m/cell"
            )

        self._last_map = msg
        self._last_map_time = time.monotonic()
        self._map_pub.publish(msg)

    def _on_vo_pose(self, msg: PoseStamped) -> None:
        """Receives optional visual/optical-flow odometry input (/vo/pose)."""
        self._last_vo_pose = msg
        self._last_vo_time = time.monotonic()

    # =========================================================================
    # Timers
    # =========================================================================

    def _publish_pose(self) -> None:
        """
        Extracts map->base_link from TF2 (or active VO fallback when allowed)
        and publishes PoseStamped on /drone_pose and optionally /mavros/vision_pose/pose.
        """
        if self._tf_buffer is None or tf2_ros is None:
            return

        try:
            transform = self._tf_buffer.lookup_transform(
                self.MAP_FRAME,
                self.BASE_LINK_FRAME,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=self.TF_TIMEOUT_SEC),
            )
            # Probe odom->base_link existence for readiness status
            try:
                self._tf_buffer.lookup_transform(
                    "odom",
                    self.BASE_LINK_FRAME,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.02),
                )
                self._odom_tf_available = True
            except Exception:
                self._odom_tf_available = False
        except tf2_ros.LookupException:
            return
        except tf2_ros.ExtrapolationException as e:
            self.get_logger().debug(f"TF extrapolation error: {e}")
            return
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return

        self._last_tf_pose_time = time.monotonic()

        pose_msg = PoseStamped()
        pose_msg.header.stamp = transform.header.stamp
        pose_msg.header.frame_id = self.MAP_FRAME
        pose_msg.pose.position.x = transform.transform.translation.x
        pose_msg.pose.position.y = transform.transform.translation.y
        pose_msg.pose.position.z = transform.transform.translation.z
        pose_msg.pose.orientation = transform.transform.rotation

        self._pose_pub.publish(pose_msg)
        if self._relay_vision_pose:
            self._vision_pose_pub.publish(pose_msg)

    def _check_scan_health(self) -> None:
        """Monitors LiDAR /scan, TF, VO, and publishes /slam/status JSON."""
        now = time.monotonic()
        scan_active = self._last_scan_time > 0.0 and (now - self._last_scan_time) <= self.SCAN_DROPOUT_TIMEOUT_SEC
        map_active = self._last_map is not None and (now - self._last_map_time) <= 5.0
        tf_active = self._last_tf_pose_time > 0.0 and (now - self._last_tf_pose_time) <= 2.0
        vo_active = self._last_vo_time > 0.0 and (now - self._last_vo_time) <= 2.0

        if self._last_scan_time > 0.0 and not scan_active:
            elapsed = now - self._last_scan_time
            self.get_logger().warn(
                f"LiDAR scan dropout detected — no /scan for {elapsed:.1f}s. "
                f"Check RPLIDAR connection on {os.environ.get('RPLIDAR_PORT', '/dev/ttyUSB0')}."
            )

        status_msg = String()
        status_msg.data = json.dumps({
            "operating_profile": self._operating_profile,
            "scan_active": scan_active,
            "map_received": self._last_map is not None,
            "map_active": map_active,
            "tf_map_base_available": tf_active,
            "tf_odom_base_available": self._odom_tf_available,
            "vo_active": vo_active,
            "ekf_verified": False,
            "loop_closure_enabled": self._loop_closure_enabled,
            "loop_closure_verified": False,
            "localization_ready": bool(scan_active and map_active and tf_active),
        })
        self._status_pub.publish(status_msg)


def main(args=None) -> None:
    """ROS 2 entry point — called by the colcon-generated console script."""
    rclpy.init(args=args)

    node = SlamNode()

    try:
        # spin_once with timeout keeps the node responsive while blocking minimally
        # rclpy.spin() is equivalent but blocks indefinitely — fine for production
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("slam_node shutting down (KeyboardInterrupt)")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
