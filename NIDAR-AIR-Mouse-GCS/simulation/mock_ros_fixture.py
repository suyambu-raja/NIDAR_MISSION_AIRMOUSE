"""
Deterministic Local Mock ROS 2 Telemetry & Perception Fixture for NIDAR AirMouse GCS.

Runs cleanly on Windows Python without rclpy, Ubuntu, WSL, Gazebo, or ROS 2 runtime.
Generates valid ROS 2 contract envelopes aligned with src/backend/ nodes as well as
deterministic fault-injection payloads for testing validation, isolation, and UI behavior.
"""
from __future__ import annotations

import base64
import math
import time
from typing import Any, Dict, List, Optional

from communication.ros2_contract import ROS_CONTRACT_SCHEMA_VERSION


def build_ros_envelope(
    message_type: str,
    payload: Dict[str, Any],
    *,
    seq: int,
    source_id: str = "mock_ros_fixture",
    operating_profile: str = "SIMULATION",
    mission_id: Optional[str] = None,
    coord_frame: str = "map",
    timestamp: Optional[float] = None,
    is_mock: bool = True,
    topic_name: Optional[str] = None,
    ros_msg_type: Optional[str] = None,
) -> Dict[str, Any]:
    now = float(timestamp if timestamp is not None else time.time())
    return {
        "schema_version": ROS_CONTRACT_SCHEMA_VERSION,
        "message_type": message_type,
        "source_id": source_id,
        "operating_profile": operating_profile,
        "mission_id": mission_id,
        "seq": int(seq),
        "original_timestamp": now,
        "receive_timestamp": now,
        "coord_frame": coord_frame,
        "is_mock": bool(is_mock),
        "topic_name": topic_name,
        "ros_msg_type": ros_msg_type,
        "payload": payload,
    }


def _yaw_to_quat(yaw_deg: float) -> Dict[str, float]:
    half = math.radians(yaw_deg) * 0.5
    return {
        "x": 0.0,
        "y": 0.0,
        "z": round(math.sin(half), 6),
        "w": round(math.cos(half), 6),
    }


class DeterministicMockROSFixture:
    """
    Deterministic multi-topic mock publisher fixture matching actual src/backend ROS 2 topics:
      - /drone_pose, /mavros/local_position/velocity_local
      - /map (0.05m OccupancyGrid with unknown/-1, free/0, occupied/100)
      - /map_regions (room/corridor/junction/opening)
      - /confirmed_survivors & /survivor_grid_locations + /thermal_detections (unconfirmed)
      - /mission_manager/state, /mavros_bridge/state, /sensor_health, /detection/status
      - /thermal/temperature_grid (32x24 MLX90640), /failsafe/status, camera_metadata/camera_frame
    """

    def __init__(
        self,
        *,
        source_id: str = "mock_ros_fixture",
        mission_id: Optional[str] = None,
        base_timestamp: Optional[float] = None,
    ):
        self.source_id = source_id
        self.mission_id = mission_id
        self.base_timestamp = float(base_timestamp if base_timestamp is not None else time.time())
        self._seq = 0

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _ts(self, offset_s: float) -> float:
        return self.base_timestamp + float(offset_s)

    def make_partial_occupancy_grid(self, *, offset_s: float = 0.0, revision: int = 1) -> Dict[str, Any]:
        """Builds a 0.05m SLAM grid (80x80 = 4m x 4m local explored window inside unknown exterior)."""
        width, height, res = 80, 80, 0.05
        data = [-1] * (width * height)
        # Explored 1.0m corridor (x in [0.5, 1.5], y in [0.5, 3.5]) -> rows 10..69, cols 10..29
        for r in range(10, 70):
            for c in range(10, 30):
                data[r * width + c] = 0
        # Side room (x in [1.5, 3.5], y in [1.5, 3.5]) -> rows 30..69, cols 30..69
        for r in range(30, 70):
            for c in range(30, 70):
                data[r * width + c] = 0
        # Corridor/room wall along x=1.5 (col 30), with a 1.0m doorway opening in rows 30..49
        for r in range(10, 30):
            data[r * width + 30] = 100
        for r in range(50, 70):
            data[r * width + 30] = 100
        # Top boundary wall explored along y=3.5 (row 70)
        for c in range(10, 70):
            data[70 * width + c] = 100

        return build_ros_envelope(
            "occupancy_grid",
            {
                "width": width,
                "height": height,
                "resolution": res,
                "origin_x": 0.0,
                "origin_y": 0.0,
                "map_revision": revision,
                "data": data,
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/map",
            ros_msg_type="nav_msgs/OccupancyGrid",
        )

    def make_pose(
        self,
        *,
        x: float = 1.0,
        y: float = 1.2,
        z: float = 1.2,
        yaw_deg: float = 45.0,
        velocity: float = 0.65,
        coord_frame: str = "map",
        transform_verified: Optional[bool] = None,
        offset_s: float = 0.1,
    ) -> Dict[str, Any]:
        payload: Dict[str, Any] = {
            "position": {"x": x, "y": y, "z": z},
            "orientation": _yaw_to_quat(yaw_deg),
            "velocity": velocity,
            "confidence": 0.94 if (transform_verified is not False and coord_frame == "map") else 0.0,
        }
        if transform_verified is not None:
            payload["transform_verified"] = transform_verified
        return build_ros_envelope(
            "drone_pose",
            payload,
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame=coord_frame,
            timestamp=self._ts(offset_s),
            topic_name="/drone_pose",
            ros_msg_type="geometry_msgs/PoseStamped",
        )

    def make_odometry(
        self,
        *,
        x: float = 1.8,
        y: float = 2.4,
        z: float = 1.25,
        yaw_deg: float = 15.0,
        vx: float = 0.4,
        vy: float = 0.3,
        offset_s: float = 0.2,
    ) -> Dict[str, Any]:
        return build_ros_envelope(
            "odometry",
            {
                "position": {"x": x, "y": y, "z": z},
                "orientation": _yaw_to_quat(yaw_deg),
                "twist": {"linear": {"x": vx, "y": vy, "z": 0.0}},
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/mavros/local_position/velocity_local",
            ros_msg_type="geometry_msgs/TwistStamped",
        )

    def make_room_corridor_classification(self, *, offset_s: float = 0.3) -> Dict[str, Any]:
        return build_ros_envelope(
            "room_corridor_classification",
            {
                "regions": [
                    {
                        "region_id": 1,
                        "space_type": "corridor",
                        "label": "Corridor 1",
                        "confidence": 0.91,
                        "grid_boxes": ["A1", "A2", "A3"],
                        "centroid": [1.0, 2.0],
                        "bounds": {"min_x": 0.5, "max_x": 1.5, "min_y": 0.5, "max_y": 3.5},
                        "area_sqm": 3.0,
                    },
                    {
                        "region_id": 2,
                        "space_type": "room",
                        "label": "Room 1",
                        "confidence": 0.89,
                        "grid_boxes": ["B2", "B3", "C2", "C3"],
                        "centroid": [2.5, 2.5],
                        "bounds": {"min_x": 1.5, "max_x": 3.5, "min_y": 1.5, "max_y": 3.5},
                        "area_sqm": 4.0,
                    },
                    {
                        "region_id": 3,
                        "space_type": "junction",
                        "label": "Junction 1",
                        "confidence": 0.84,
                        "grid_boxes": ["B2"],
                        "centroid": [1.4, 2.0],
                        "bounds": {"min_x": 1.2, "max_x": 1.6, "min_y": 1.5, "max_y": 2.5},
                        "area_sqm": 0.4,
                    },
                    {
                        "region_id": 4,
                        "space_type": "opening",
                        "label": "Opening 1",
                        "confidence": 0.88,
                        "grid_boxes": ["B2"],
                        "centroid": [1.5, 2.0],
                    },
                ]
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/map_regions",
            ros_msg_type="std_msgs/String",
        )

    def make_confirmed_survivor(
        self,
        *,
        survivor_id: int = 1,
        x: float = 2.6,
        y: float = 2.4,
        grid_box: str = "C3",
        confidence: float = 0.95,
        detection_source: str = "FUSED",
        status: str = "CONFIRMED",
        offset_s: float = 0.4,
    ) -> Dict[str, Any]:
        return build_ros_envelope(
            "survivor_observation",
            {
                "detections": [
                    {
                        "survivor_id": survivor_id,
                        "position": {"x": x, "y": y, "z": 0.0},
                        "grid_box": grid_box,
                        "confidence": confidence,
                        "detection_source": detection_source,
                        "status": status,
                        "is_confirmed": True,
                    }
                ]
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/confirmed_survivors",
            ros_msg_type="nidar_msgs/SurvivorArray",
        )

    def make_thermal_candidate_only(
        self,
        *,
        candidate_id: int = -1,
        x: float = 3.1,
        y: float = 2.8,
        confidence: float = 0.68,
        offset_s: float = 0.45,
    ) -> Dict[str, Any]:
        return build_ros_envelope(
            "survivor_observation",
            {
                "detections": [
                    {
                        "survivor_id": candidate_id,
                        "position": {"x": x, "y": y, "z": 0.0},
                        "confidence": confidence,
                        "detection_source": "thermal",
                        "is_confirmed": False,
                    }
                ]
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/thermal_detections",
            ros_msg_type="nidar_msgs/SurvivorArray",
        )

    def make_thermal_grid_32x24(self, *, offset_s: float = 0.5) -> Dict[str, Any]:
        matrix = [[24.5 for _ in range(32)] for _ in range(24)]
        # Localized warm spot in center (still unconfirmed heat signature!)
        for r in range(10, 14):
            for c in range(14, 18):
                matrix[r][c] = 35.8
        return build_ros_envelope(
            "thermal_observation",
            {
                "sensor_model": "MLX90640",
                "temperature_c": matrix,
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="mlx90640_optical_frame",
            timestamp=self._ts(offset_s),
            topic_name="/thermal/temperature_grid",
            ros_msg_type="std_msgs/String",
        )

    def make_mission_status(self, *, state: str = "EXPLORE", coverage_pct: float = 18.5, survivors_found: int = 1, offset_s: float = 0.55) -> Dict[str, Any]:
        return build_ros_envelope(
            "mission_status",
            {
                "state": state,
                "active": True,
                "time_elapsed_sec": 42,
                "survivors_found": survivors_found,
                "coverage_pct": coverage_pct,
                "battery_pct": 88.5,
                "battery_voltage": 22.8,
                "flight_mode": "GUIDED_NOGPS",
                "armed": False,
                "failsafe_active": False,
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/mission_manager/state",
            ros_msg_type="std_msgs/String",
        )

    def make_comm_status(self, *, connected: bool = True, armed: bool = False, mode: str = "GUIDED_NOGPS", offset_s: float = 0.6) -> Dict[str, Any]:
        return build_ros_envelope(
            "comm_status",
            {
                "connected": connected,
                "armed": armed,
                "guided": True,
                "mode": mode,
                "health": "SIMULATED",
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="base_link",
            timestamp=self._ts(offset_s),
            topic_name="/mavros_bridge/state",
            ros_msg_type="std_msgs/String",
        )

    def make_sensor_and_ai_health(self, *, offset_s: float = 0.65) -> List[Dict[str, Any]]:
        sh = build_ros_envelope(
            "sensor_health",
            {
                "sensor_statuses": {
                    "lidar": "SIMULATED",
                    "rgb_camera": "SIMULATED",
                    "thermal_array_mlx90640": "SIMULATED",
                    "stereo_camera": "UNVERIFIED",
                    "optical_flow": "UNVERIFIED",
                    "downward_rangefinder": "UNVERIFIED",
                },
                "system_resources": {
                    "cpu_pct": 24.5,
                    "ram_pct": 41.2,
                    "temperature_c": 46.8,
                    "storage_pct": 19.0,
                    "alerts": [],
                },
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="base_link",
            timestamp=self._ts(offset_s),
            topic_name="/sensor_health",
            ros_msg_type="std_msgs/String",
        )
        ai = build_ros_envelope(
            "ai_inference_health",
            {
                "accelerator_available": False,
                "hardware_detected": False,
                "runtime_available": False,
                "model_artifact_available": False,
                "model_loaded": False,
                "active_backend": "SIMULATED_MOCK",
                "fps": 12.0,
                "latency_ms": 18.4,
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="base_link",
            timestamp=self._ts(offset_s + 0.02),
            topic_name="/detection/status",
            ros_msg_type="std_msgs/String",
        )
        return [sh, ai]

    def make_camera_metadata(self, *, camera_id: str = "rgb", offset_s: float = 0.7) -> Dict[str, Any]:
        return build_ros_envelope(
            "camera_metadata",
            {
                "camera_id": camera_id,
                "width": 640,
                "height": 480,
                "fps": 12.0,
                "encoding": "bgr8",
                "status": "SIMULATED",
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="camera_link" if camera_id == "rgb" else "mlx90640_optical_frame",
            timestamp=self._ts(offset_s),
            topic_name="/camera/image_raw",
            ros_msg_type="sensor_msgs/Image",
        )

    def make_camera_frame(self, *, camera_id: str = "rgb", offset_s: float = 0.72) -> Dict[str, Any]:
        # Generate a tiny valid 32x24 JPEG frame cleanly (falls back to minimal JPEG bytes if cv2 unavailable)
        frame_bytes = b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00\xff\xd9"
        try:
            import cv2
            import numpy as np
            img = np.full((24, 32, 3), 64 if camera_id == "rgb" else 140, dtype=np.uint8)
            ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
            if ok:
                frame_bytes = bytes(buf)
        except Exception:
            pass
        tiny_b64 = base64.b64encode(frame_bytes).decode("ascii")
        return build_ros_envelope(
            "camera_frame",
            {
                "camera_id": camera_id,
                "width": 32,
                "height": 24,
                "fps": 12.0,
                "frame_base64": tiny_b64,
                "status": "SIMULATED",
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="camera_link" if camera_id == "rgb" else "mlx90640_optical_frame",
            timestamp=self._ts(offset_s),
            topic_name="/camera/image_raw",
            ros_msg_type="sensor_msgs/Image",
        )

    def make_failsafe_event(self, *, state: str = "WARN", active: bool = True, reason: str = "MOCK_LINK_LOSS", action: str = "HOLD", offset_s: float = 0.8) -> Dict[str, Any]:
        return build_ros_envelope(
            "failsafe_event",
            {
                "state": state,
                "active": active,
                "reason": reason,
                "action": action,
            },
            seq=self._next_seq(),
            source_id=self.source_id,
            mission_id=self.mission_id,
            coord_frame="map",
            timestamp=self._ts(offset_s),
            topic_name="/failsafe/status",
            ros_msg_type="std_msgs/String",
        )

    def generate_full_scenario(self) -> List[Dict[str, Any]]:
        """Generates an ordered deterministic sequence covering all core Task 31 streams."""
        msgs: List[Dict[str, Any]] = [
            self.make_comm_status(connected=True, armed=False, mode="GUIDED_NOGPS", offset_s=0.0),
            self.make_partial_occupancy_grid(offset_s=0.05, revision=1),
            self.make_pose(x=1.0, y=1.2, z=1.2, yaw_deg=45.0, velocity=0.65, offset_s=0.1),
            self.make_odometry(x=1.5, y=2.0, z=1.2, yaw_deg=0.0, vx=0.5, vy=0.0, offset_s=0.15),
            self.make_room_corridor_classification(offset_s=0.2),
            self.make_confirmed_survivor(survivor_id=1, x=2.6, y=2.4, grid_box="C3", confidence=0.95, offset_s=0.25),
            # Duplicate authoritative ID update -> updates existing S01, never increments count
            self.make_confirmed_survivor(survivor_id=1, x=2.65, y=2.42, grid_box="C3", confidence=0.96, offset_s=0.3),
            # Thermal-only candidate -> kept unconfirmed & separate
            self.make_thermal_candidate_only(candidate_id=-2, x=3.1, y=2.8, confidence=0.66, offset_s=0.35),
            self.make_thermal_grid_32x24(offset_s=0.4),
            self.make_mission_status(state="EXPLORE", coverage_pct=18.5, survivors_found=1, offset_s=0.45),
        ]
        msgs.extend(self.make_sensor_and_ai_health(offset_s=0.5))
        msgs.append(self.make_camera_metadata(camera_id="rgb", offset_s=0.55))
        msgs.append(self.make_camera_frame(camera_id="rgb", offset_s=0.6))
        msgs.append(self.make_failsafe_event(state="WARN", active=True, reason="MOCK_RF_LOW_MARGIN", action="HOLD", offset_s=0.65))
        return msgs


def make_corrupted_envelopes(now: Optional[float] = None, *, seq_start: int = 100) -> Dict[str, Dict[str, Any]]:
    """Returns named invalid envelopes for strict contract rejection regression testing."""
    ts = float(now if now is not None else time.time())
    return {
        "unsupported_schema": {
            "schema_version": "nidar.ros2.v99",
            "message_type": "drone_pose",
            "source_id": "mock_ros_fixture",
            "operating_profile": "SIMULATION",
            "seq": seq_start + 1,
            "original_timestamp": ts,
            "coord_frame": "map",
            "payload": {"position": {"x": 1.0, "y": 1.0, "z": 1.0}},
        },
        "nan_pose": build_ros_envelope(
            "drone_pose",
            {"position": {"x": float("nan"), "y": 1.0, "z": 1.0}},
            seq=seq_start + 2,
            timestamp=ts,
        ),
        "invalid_frame": build_ros_envelope(
            "drone_pose",
            {"position": {"x": 1.0, "y": 1.0, "z": 1.0}},
            seq=seq_start + 3,
            coord_frame="wgs84_gps_fake",
            timestamp=ts,
        ),
        "stale_epoch": build_ros_envelope(
            "drone_pose",
            {"position": {"x": 1.0, "y": 1.0, "z": 1.0}},
            seq=seq_start + 4,
            timestamp=ts - 120.0,
        ),
        "oversized_grid": build_ros_envelope(
            "occupancy_grid",
            {"width": 5000, "height": 5000, "resolution": 0.05, "occupied_cells": [], "free_cells": []},
            seq=seq_start + 5,
            timestamp=ts,
        ),
        "invalid_cell_value": build_ros_envelope(
            "occupancy_grid",
            {"width": 2, "height": 2, "resolution": 0.05, "data": [0, 100, -1, 250]},
            seq=seq_start + 6,
            timestamp=ts,
        ),
    }
