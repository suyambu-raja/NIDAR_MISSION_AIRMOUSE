#!/usr/bin/env python3
"""
mlx90640_node.py — NIDAR AirMouse ROS 2 MLX90640 (32x24) Thermal Detection Node
===============================================================================
Publishes:
  - /thermal_detections      (nidar_msgs/SurvivorArray): Unconfirmed heat candidates
  - /thermal/candidates      (std_msgs/String JSON): Candidate metadata + uncertainty
  - /thermal/image_raw       (sensor_msgs/Image): Pseudocolor heatmap (bgr8)
  - /thermal/temperature_grid(std_msgs/String JSON): 32x24 Celsius matrix + stats
  - /thermal/health          (std_msgs/String JSON): Sensor connectivity & health

Profile Enforcement:
  - In HARDWARE profile, simulated thermal frames are strictly forbidden.
    If physical MLX90640 drivers or /dev/i2c-* are missing, the sensor is
    reported as disconnected and unverified.
"""

import json
import math
import os
import time
from typing import Any, Callable, Optional

import rclpy
from rclpy.node import Node
try:
    from rclpy.qos import (
        QoSProfile,
        QoSReliabilityPolicy,
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
    )
except ImportError:
    from rclpy.qos import QoSProfile
    QoSReliabilityPolicy = None
    QoSDurabilityPolicy = None
    QoSHistoryPolicy = None

from geometry_msgs.msg import Point, PoseStamped
from nidar_msgs.msg import SurvivorArray, SurvivorDetection
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from .mlx90640_thermal import (
        BaseThermalProvider,
        MLX90640I2CProvider,
        MLX90640Processor,
        SimulatedMLX90640Provider,
        ThermalConfig,
        ThermalFrame,
        ThermalProcessResult,
        generate_thermal_heatmap,
    )
except ImportError:
    from detection_node.mlx90640_thermal import (
        BaseThermalProvider,
        MLX90640I2CProvider,
        MLX90640Processor,
        SimulatedMLX90640Provider,
        ThermalConfig,
        ThermalFrame,
        ThermalProcessResult,
        generate_thermal_heatmap,
    )


class MLX90640ThermalNode(Node):
    """Dedicated ROS 2 thermal capture, processing, heatmap, and health node."""

    def __init__(
        self,
        provider: Optional[BaseThermalProvider] = None,
        driver_factory: Optional[Callable[[ThermalConfig], Any]] = None,
    ) -> None:
        super().__init__("mlx90640_thermal_node")

        default_profile = os.environ.get("NIDAR_PROFILE", "SIMULATION").upper()
        self.declare_parameter("operating_profile", default_profile)
        self.declare_parameter("sensor_mode", os.environ.get("MLX90640_MODE", "auto"))  # auto | i2c | simulated
        self.declare_parameter("i2c_bus", int(os.environ.get("MLX90640_I2C_BUS", "1")))
        self.declare_parameter("i2c_address", os.environ.get("MLX90640_I2C_ADDRESS", "0x33"))
        self.declare_parameter("refresh_rate_hz", 8.0)
        self.declare_parameter("emissivity", 0.95)
        self.declare_parameter("human_temp_min_c", 32.0)
        self.declare_parameter("human_temp_max_c", 42.0)
        self.declare_parameter("delta_temp_thresh_c", 3.5)
        self.declare_parameter("persistence_frames", 3)
        self.declare_parameter("publish_heatmap", True)
        self.declare_parameter("publish_temperature_grid", True)
        self.declare_parameter("heatmap_width", 320)
        self.declare_parameter("heatmap_height", 240)

        self._profile = str(self.get_parameter("operating_profile").value).upper()
        self._sensor_mode = str(self.get_parameter("sensor_mode").value).lower()
        self._publish_heatmap = bool(self.get_parameter("publish_heatmap").value)
        self._publish_grid = bool(self.get_parameter("publish_temperature_grid").value)

        self.config = ThermalConfig(
            i2c_bus=int(self.get_parameter("i2c_bus").value),
            i2c_address=str(self.get_parameter("i2c_address").value),
            refresh_rate_hz=float(self.get_parameter("refresh_rate_hz").value),
            emissivity=float(self.get_parameter("emissivity").value),
            human_temp_min_c=float(self.get_parameter("human_temp_min_c").value),
            human_temp_max_c=float(self.get_parameter("human_temp_max_c").value),
            delta_temp_thresh_c=float(self.get_parameter("delta_temp_thresh_c").value),
            persistence_frames=int(self.get_parameter("persistence_frames").value),
            heatmap_size=(
                int(self.get_parameter("heatmap_width").value),
                int(self.get_parameter("heatmap_height").value),
            ),
        )
        self.processor = MLX90640Processor(self.config)
        self._latest_pose: Optional[PoseStamped] = None
        self._last_result: Optional[ThermalProcessResult] = None

        self.provider: BaseThermalProvider = self._init_provider(provider, driver_factory)

        best_effort_qos = QoSProfile(
            reliability=getattr(QoSReliabilityPolicy, "BEST_EFFORT", 2),
            durability=getattr(QoSDurabilityPolicy, "VOLATILE", 4),
            history=getattr(QoSHistoryPolicy, "KEEP_LAST", 5),
            depth=5,
        )
        reliable_qos = QoSProfile(
            reliability=getattr(QoSReliabilityPolicy, "RELIABLE", 1),
            durability=getattr(QoSDurabilityPolicy, "VOLATILE", 4),
            history=getattr(QoSHistoryPolicy, "KEEP_LAST", 5),
            depth=10,
        )

        self.create_subscription(PoseStamped, "/drone_pose", self._on_drone_pose, best_effort_qos)

        self._pub_detections = self.create_publisher(SurvivorArray, "/thermal_detections", reliable_qos)
        self._pub_candidates = self.create_publisher(String, "/thermal/candidates", reliable_qos)
        self._pub_image = self.create_publisher(Image, "/thermal/image_raw", best_effort_qos)
        self._pub_grid = self.create_publisher(String, "/thermal/temperature_grid", best_effort_qos)
        self._pub_health = self.create_publisher(String, "/thermal/health", reliable_qos)

        period_sec = 1.0 / max(1.0, float(self.config.refresh_rate_hz))
        self.create_timer(period_sec, self.step_once)
        self.create_timer(1.0, self.publish_health)

        health = self.provider.get_health()
        self.get_logger().info(
            f"mlx90640_thermal_node ready | profile={self._profile} | "
            f"provider={health.provider_type} | i2c={health.i2c_bus}:{health.i2c_address} | "
            f"connected={health.connected}"
        )

    def _init_provider(
        self,
        injected_provider: Optional[BaseThermalProvider],
        driver_factory: Optional[Callable[[ThermalConfig], Any]],
    ) -> BaseThermalProvider:
        if injected_provider is not None:
            if self._profile == "HARDWARE" and isinstance(injected_provider, SimulatedMLX90640Provider):
                self.get_logger().error(
                    "HARDWARE profile blocks SimulatedMLX90640Provider; switching to disconnected I2C probe."
                )
                return MLX90640I2CProvider(self.config)
            return injected_provider

        if self._profile == "HARDWARE":
            if self._sensor_mode == "simulated":
                self.get_logger().warn(
                    "sensor_mode=simulated ignored in HARDWARE profile; using MLX90640 I2C interface only."
                )
            return MLX90640I2CProvider(self.config, driver_factory=driver_factory)

        if self._sensor_mode == "i2c":
            return MLX90640I2CProvider(self.config, driver_factory=driver_factory)
        if self._sensor_mode == "simulated":
            return SimulatedMLX90640Provider(self.config)

        # 'auto' in SIMULATION: try I2C if driver factory explicitly supplied, otherwise simulated
        if driver_factory is not None:
            return MLX90640I2CProvider(self.config, driver_factory=driver_factory)
        return SimulatedMLX90640Provider(self.config)

    def _on_drone_pose(self, msg: PoseStamped) -> None:
        self._latest_pose = msg

    def _project_bbox(self, bbox_ref: list) -> Point:
        pt = Point(x=0.0, y=0.0, z=0.0)
        if self._latest_pose is None:
            return pt
        drone_x = float(self._latest_pose.pose.position.x)
        drone_y = float(self._latest_pose.pose.position.y)
        ori = self._latest_pose.pose.orientation
        siny = 2.0 * (ori.w * ori.z + ori.x * ori.y)
        cosy = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
        yaw = math.atan2(siny, cosy)

        ref_w = float(self.config.reference_image_size[0])
        cx = bbox_ref[0] + bbox_ref[2] / 2.0
        # MLX90640 standard 55 deg horizontal FOV
        fov_h = math.radians(55.0)
        angle_offset = ((cx / max(1.0, ref_w)) - 0.5) * fov_h
        bearing = yaw + angle_offset
        dist = 2.5
        pt.x = round(drone_x + dist * math.cos(bearing), 2)
        pt.y = round(drone_y + dist * math.sin(bearing), 2)
        return pt

    def step_once(self) -> Optional[ThermalProcessResult]:
        """Captures one MLX90640 matrix, processes candidates, and publishes ROS 2 outputs."""
        frame = self.provider.read_frame()
        if frame is None:
            self.publish_health()
            return None

        result = self.processor.process_frame(frame)
        self._last_result = result
        stamp_msg = self.get_clock().now().to_msg()

        # 1. Publish heat candidates on /thermal_detections (ALWAYS is_confirmed=False)
        array_msg = SurvivorArray()
        array_msg.header.stamp = stamp_msg
        array_msg.header.frame_id = "map"
        for cand in result.candidates:
            det = SurvivorDetection()
            det.survivor_id = int(cand.candidate_id)
            det.confidence = float(cand.confidence)
            det.detection_source = "thermal"
            det.bbox = [float(v) for v in cand.bbox_ref]
            det.position = self._project_bbox(cand.bbox_ref)
            det.detection_stamp = stamp_msg
            det.is_confirmed = False  # Never confirm human solely from temperature
            array_msg.detections.append(det)
        self._pub_detections.publish(array_msg)

        # 2. Publish rich candidate payload with explicit uncertainty
        cand_payload = {
            "sensor_model": "MLX90640",
            "sensor_verified": False,
            "is_simulated": frame.is_simulated,
            "timestamp_sec": result.timestamp_sec,
            "background_temp_c": round(result.background_temp_c, 2),
            "degraded": result.degraded,
            "candidates": [c.to_dict() for c in result.candidates],
        }
        cand_msg = String()
        cand_msg.data = json.dumps(cand_payload)
        self._pub_candidates.publish(cand_msg)

        # 3. Publish raw temperature grid JSON
        if self._publish_grid:
            grid_msg = String()
            grid_msg.data = json.dumps({
                "sensor_model": "MLX90640",
                "sensor_verified": False,
                "is_simulated": frame.is_simulated,
                "width": self.config.width,
                "height": self.config.height,
                "timestamp_sec": result.timestamp_sec,
                "ambient_temp_c": round(result.background_temp_c, 2),
                "min_temp_c": round(result.min_temp_c, 2),
                "max_temp_c": round(result.max_temp_c, 2),
                "invalid_pixel_count": result.invalid_pixel_count,
                "matrix_c": [
                    [round(float(val), 2) for val in row] for row in result.cleaned_temp_c
                ],
            })
            self._pub_grid.publish(grid_msg)

        # 4. Publish interpolated heatmap image on /thermal/image_raw
        if self._publish_heatmap:
            heatmap = generate_thermal_heatmap(
                result.filtered_temp_c,
                output_size=self.config.heatmap_size,
                min_c=result.min_temp_c,
                max_c=result.max_temp_c,
                candidates=result.candidates,
                is_simulated=frame.is_simulated,
            )
            img_msg = Image()
            img_msg.header.stamp = stamp_msg
            img_msg.header.frame_id = "mlx90640_optical_frame"
            img_msg.height = int(heatmap.shape[0])
            img_msg.width = int(heatmap.shape[1])
            img_msg.encoding = "bgr8"
            img_msg.data = heatmap.tobytes()
            self._pub_image.publish(img_msg)

        return result

    def publish_health(self) -> None:
        health = self.provider.get_health().to_dict()
        health["operating_profile"] = self._profile
        health["timestamp"] = time.time()
        msg = String()
        msg.data = json.dumps(health)
        self._pub_health.publish(msg)

    def destroy_node(self) -> None:
        try:
            self.provider.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MLX90640ThermalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
