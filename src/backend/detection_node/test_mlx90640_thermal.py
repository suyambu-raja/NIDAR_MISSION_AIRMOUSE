#!/usr/bin/env python3
"""
test_mlx90640_thermal.py — Unit & Integration Tests for NIDAR Task 05 (MLX90640)
=================================================================================
Tests:
  1. Configurable I2C address parsing, disconnected fallback, and mocked I2C reads/errors
  2. SimulatedMLX90640Provider & synthetic matrix generator (noise, warm object, human sig)
  3. Invalid-pixel interpolation (NaN, Inf, out-of-range) & degraded frame flag
  4. Thermal noise filtering, adaptive background estimation, and 8-connected components
  5. Multi-frame candidate persistence & never confirming human from temperature alone
  6. Thermal heatmap generation (320x240 bgr8)
  7. MLX90640ThermalNode ROS publishing, health monitoring & HARDWARE profile isolation
  8. DetectionNode disabling incompatible FLIR YOLO weights on MLX90640
  9. FusionNode accepting thermal candidates with uncertainty without solo-confirming
"""

import json
import os
import sys
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_BACKEND_DIR = os.path.dirname(_THIS_DIR)
_FUSION_PKG_DIR = os.path.join(_BACKEND_DIR, "fusion_node")
for p in [_THIS_DIR, _BACKEND_DIR, _FUSION_PKG_DIR]:
    if p not in sys.path:
        sys.path.insert(0, p)

import conftest  # noqa: F401

if "rcl_interfaces.msg" not in sys.modules:
    _rcl_int = types.ModuleType("rcl_interfaces")
    _rcl_int_msg = types.ModuleType("rcl_interfaces.msg")
    _rcl_int_msg.SetParametersResult = type(
        "SetParametersResult",
        (),
        {"__init__": lambda self, successful=True: setattr(self, "successful", successful)},
    )
    sys.modules["rcl_interfaces"] = _rcl_int
    sys.modules["rcl_interfaces.msg"] = _rcl_int_msg

import rclpy.qos as _rclpy_qos
if not hasattr(_rclpy_qos, "ReliabilityPolicy"):
    _rclpy_qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE=1, BEST_EFFORT=2)
if not hasattr(_rclpy_qos, "DurabilityPolicy"):
    _rclpy_qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=4, TRANSIENT_LOCAL=1)

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from nidar_msgs.msg import SurvivorArray, SurvivorDetection

from detection_node.mlx90640_thermal import (
    MLX90640I2CProvider,
    MLX90640Processor,
    SimulatedMLX90640Provider,
    ThermalConfig,
    ThermalFrame,
    generate_synthetic_thermal_matrix,
    generate_thermal_heatmap,
    parse_i2c_address,
)
from detection_node.mlx90640_node import MLX90640ThermalNode
from detection_node.detection_node import DetectionNode
from fusion_node.fusion_node import FusionNode
from fusion_node.confidence_fuser import ConfidenceFuser
from fusion_node.visibility_estimator import VisibilityState


def test_i2c_config_and_disconnected_error_handling():
    assert parse_i2c_address("0x33") == 0x33
    assert parse_i2c_address(0x34) == 0x34
    with pytest.raises(ValueError):
        parse_i2c_address("0x01")

    cfg = ThermalConfig(i2c_bus=1, i2c_address="0x33", refresh_rate_hz=8)
    provider = MLX90640I2CProvider(cfg)
    health = provider.get_health()
    assert health.sensor_model == "MLX90640"
    assert health.i2c_bus == 1
    assert health.i2c_address == "0x33"
    assert health.sensor_verified is False
    # On local Windows/dev host without /dev/i2c-1 or adafruit driver, must fail cleanly
    if not health.connected:
        assert health.healthy is False
        assert provider.read_frame() is None
        assert health.last_error is not None


def test_i2c_provider_with_mocked_driver_and_read_error():
    cfg = ThermalConfig(i2c_bus=1, i2c_address="0x33", refresh_rate_hz=8)
    synthetic = generate_synthetic_thermal_matrix(
        human_signatures=[{"row": 12, "col": 16, "rad_r": 1.5, "rad_c": 1.5, "temp_c": 36.5}],
        seed=7,
    )

    class FakeMLX:
        def __init__(self):
            self.fail = False
        def getFrame(self, out_list):
            if self.fail:
                raise OSError("I2C NACK")
            flat = synthetic.flatten().tolist()
            out_list[:] = flat

    fake_dev = FakeMLX()
    provider = MLX90640I2CProvider(cfg, driver_factory=lambda _c: fake_dev)
    frame = provider.read_frame()
    assert frame is not None
    assert frame.temperature_c.shape == (24, 32)
    assert frame.is_simulated is False
    assert frame.sensor_verified is False
    assert provider.get_health().healthy is True

    # Simulate transient I2C read failure
    fake_dev.fail = True
    assert provider.read_frame() is None
    err_health = provider.get_health()
    assert err_health.error_count == 1
    assert err_health.healthy is False
    assert "I2C NACK" in (err_health.last_error or "")


def test_invalid_pixel_repair_and_degraded_detection():
    cfg = ThermalConfig()
    proc = MLX90640Processor(cfg)

    matrix = generate_synthetic_thermal_matrix(
        ambient_c=24.0,
        noise_std_c=0.1,
        invalid_pixels=[(5, 5, float("nan")), (10, 10, float("inf")), (15, 20, -350.0), (2, 2, 999.0)],
        seed=1,
    )
    res = proc.process_frame(matrix, timestamp_sec=100.0)
    assert res.invalid_pixel_count == 4
    assert np.all(np.isfinite(res.cleaned_temp_c))
    assert res.degraded is False
    assert 20.0 < float(res.cleaned_temp_c[5, 5]) < 28.0

    # Inject >35% invalid pixels -> must mark degraded
    corrupt = matrix.copy()
    corrupt[:10, :] = np.nan
    res_bad = proc.process_frame(corrupt, timestamp_sec=101.0)
    assert res_bad.degraded is True
    assert res_bad.invalid_pixel_ratio > 0.30


def test_synthetic_warm_vs_human_candidates_noise_and_persistence():
    cfg = ThermalConfig(
        persistence_frames=3,
        delta_temp_thresh_c=3.5,
        human_temp_min_c=32.0,
        human_temp_max_c=42.0,
    )
    proc = MLX90640Processor(cfg)

    # Frame matrix with background noise, 58 C non-human warm pipe, and 36.8 C human signature
    # Also includes a single hot-pixel spike at (20, 28) which median3 should suppress
    candidates_per_frame = []
    for i in range(4):
        mat = generate_synthetic_thermal_matrix(
            ambient_c=23.0,
            noise_std_c=0.3,
            human_signatures=[{"row": 14, "col": 18, "rad_r": 1.6, "rad_c": 1.6, "temp_c": 36.8}],
            warm_objects=[{"row": 5, "col": 6, "rad_r": 1.4, "rad_c": 1.4, "temp_c": 58.0}],
            invalid_pixels=[(20, 28, 75.0)] if i == 0 else None,
            seed=10 + i,
        )
        res = proc.process_frame(mat, timestamp_sec=200.0 + i * 0.125)
        candidates_per_frame.append(res.candidates)

    last_cands = candidates_per_frame[-1]
    assert len(last_cands) >= 2

    human_cands = [c for c in last_cands if c.in_human_temp_band]
    warm_cands = [c for c in last_cands if not c.in_human_temp_band]
    assert len(human_cands) == 1
    assert len(warm_cands) == 1

    # Single-pixel spike should not produce a third candidate
    hc = human_cands[0]
    wc = warm_cands[0]
    assert hc.confirmed_human is False  # Never confirm human solely from temperature
    assert hc.sensor_verified is False
    assert hc.persistence_frames >= 3
    assert hc.is_persistent is True
    assert 0.2 <= hc.uncertainty <= 0.95
    assert hc.confidence > wc.confidence  # Hot pipe >42 C is down-weighted vs human band
    assert wc.classification == "non_human_warm_object"


def test_simulated_provider_and_heatmap_generation():
    cfg = ThermalConfig(heatmap_size=(320, 240))
    sim = SimulatedMLX90640Provider(cfg, seed=99)
    proc = MLX90640Processor(cfg)

    frame = sim.read_frame()
    assert frame.is_simulated is True
    assert frame.temperature_c.shape == (24, 32)
    res = proc.process_frame(frame)
    heatmap = generate_thermal_heatmap(
        res.filtered_temp_c,
        output_size=(320, 240),
        candidates=res.candidates,
        is_simulated=True,
    )
    assert heatmap.shape == (240, 320, 3)
    assert heatmap.dtype == np.uint8
    assert sim.get_health().provider_type == "simulated"


def test_mlx90640_node_publishing_and_hardware_profile_isolation(monkeypatch):
    # HARDWARE mode must refuse simulated provider and report disconnected/unverified
    monkeypatch.setenv("NIDAR_PROFILE", "HARDWARE")
    monkeypatch.setenv("MLX90640_MODE", "simulated")
    hw_node = MLX90640ThermalNode()
    assert not isinstance(hw_node.provider, SimulatedMLX90640Provider)
    hw_health = hw_node.provider.get_health()
    assert hw_health.sensor_verified is False
    if not hw_health.connected:
        assert hw_health.healthy is False
        assert hw_node.step_once() is None
    hw_node.destroy_node()

    # SIMULATION mode publishes candidates, heatmap image, temperature grid, and health
    monkeypatch.setenv("NIDAR_PROFILE", "SIMULATION")
    monkeypatch.setenv("MLX90640_MODE", "simulated")
    sim_node = MLX90640ThermalNode()

    pose = PoseStamped()
    pose.pose.position.x = 1.0
    pose.pose.position.y = 2.0
    pose.pose.orientation.w = 1.0
    sim_node._on_drone_pose(pose)

    pub_det = []
    pub_cand = []
    pub_img = []
    pub_grid = []
    pub_health = []
    sim_node._pub_detections.publish = lambda m: pub_det.append(m)
    sim_node._pub_candidates.publish = lambda m: pub_cand.append(m)
    sim_node._pub_image.publish = lambda m: pub_img.append(m)
    sim_node._pub_grid.publish = lambda m: pub_grid.append(m)
    sim_node._pub_health.publish = lambda m: pub_health.append(m)

    res = sim_node.step_once()
    sim_node.publish_health()
    assert res is not None
    assert len(pub_det) == 1
    assert all(d.is_confirmed is False for d in pub_det[0].detections)
    assert len(pub_cand) == 1
    cand_json = json.loads(pub_cand[0].data)
    assert cand_json["sensor_model"] == "MLX90640"
    assert cand_json["sensor_verified"] is False
    assert all(c["confirmed_human"] is False for c in cand_json["candidates"])
    assert len(pub_img) == 1
    assert pub_img[0].width == 320 and pub_img[0].height == 240 and pub_img[0].encoding == "bgr8"
    assert len(pub_grid) == 1
    grid_json = json.loads(pub_grid[0].data)
    assert grid_json["width"] == 32 and grid_json["height"] == 24
    assert len(grid_json["matrix_c"]) == 24
    assert len(pub_health) >= 1
    assert json.loads(pub_health[-1].data)["provider_type"] == "simulated"
    sim_node.destroy_node()


def test_detection_node_rejects_flir_yolo_for_mlx90640():
    node = DetectionNode()
    assert node._thermal_sensor_model == "MLX90640"
    assert node.thermal_model is None
    assert node.thermal_backend is None

    # Feed a 32FC1 24x32 MLX90640 temperature Image frame
    mat = generate_synthetic_thermal_matrix(
        human_signatures=[{"row": 12, "col": 16, "rad_r": 1.6, "rad_c": 1.6, "temp_c": 37.0}],
        seed=5,
    )
    msg = Image()
    msg.height = 24
    msg.width = 32
    msg.encoding = "32FC1"
    msg.data = mat.astype(np.float32).tobytes()

    pub_det = []
    pub_cand = []
    pub_status = []
    node._pub_thermal_detections.publish = lambda m: pub_det.append(m)
    node._pub_thermal_candidates.publish = lambda m: pub_cand.append(m)
    node._pub_status.publish = lambda m: pub_status.append(m)

    node._on_thermal_frame(msg)
    node._publish_status()

    assert len(pub_det) == 1
    assert len(pub_det[0].detections) >= 1
    assert all(d.is_confirmed is False for d in pub_det[0].detections)
    assert len(pub_cand) == 1
    status_json = json.loads(pub_status[0].data)
    assert status_json["thermal_sensor_model"] == "MLX90640"
    assert status_json["thermal_flir_yolo_disabled_for_mlx90640"] is True
    assert status_json["thermal_sensor_verified"] is False


def test_fusion_accepts_uncertain_thermal_candidates_without_solo_confirmation(monkeypatch):
    # ConfidenceFuser directly attenuates uncertain thermal candidates and caps solo candidates
    fuser = ConfidenceFuser(ema_alpha=1.0)
    capped = fuser.fuse(
        rgb_confidence=None,
        thermal_confidence=0.95,
        source="thermal",
        visibility=VisibilityState.DEGRADED,
        world_x=2.0,
        world_y=2.0,
        thermal_uncertainty=0.45,
        thermal_candidate_only=True,
    )
    assert capped < 0.65

    # Full FusionNode must NOT confirm a survivor from unmatched thermal alone
    monkeypatch.setattr(FusionNode, "add_on_set_parameters_callback", lambda self, cb: None, raising=False)
    fusion = FusionNode()
    if not hasattr(fusion.get_clock().now(), "nanoseconds"):
        fusion.get_clock().now().nanoseconds = int(1_700_000_000 * 1e9)

    confirmed_msgs = []
    fusion.pub_confirmed.publish = lambda m: confirmed_msgs.append(m)

    pose = PoseStamped()
    pose.pose.position.x = 0.0
    pose.pose.position.y = 0.0
    pose.pose.orientation.w = 1.0
    fusion._pose_callback(pose)

    # Send dark frame to switch visibility to DEGRADED
    dark_img = Image()
    dark_img.width = 100
    dark_img.height = 100
    dark_img.encoding = "mono8"
    dark_img.data = bytes(np.full((100, 100), 10, dtype=np.uint8).tobytes())
    for _ in range(10):
        fusion._camera_callback(dark_img)

    # Publish candidate uncertainty metadata + 10 frames of high-temp unmatched thermal
    cand_msg = types.SimpleNamespace(
        data=json.dumps({
            "sensor_model": "MLX90640",
            "sensor_verified": False,
            "candidates": [{"candidate_id": 7, "uncertainty": 0.45, "in_human_temp_band": True}],
        })
    )
    fusion._thermal_candidates_callback(cand_msg)

    therm_det = SurvivorDetection(
        survivor_id=7,
        confidence=0.82,
        detection_source="thermal",
        bbox=[280.0, 200.0, 80.0, 80.0],
        is_confirmed=False,
    )
    therm_det.position.x = 4.0
    therm_det.position.y = 2.0
    therm_arr = SurvivorArray(detections=[therm_det])

    for _ in range(10):
        fusion._thermal_callback(therm_arr)
        fusion._fusion_pipeline()

    assert confirmed_msgs == [], "Heat source alone must never confirm a human survivor"

    # Now corroborate with an RGB detection at the same location -> MUST confirm as 'fused'
    rgb_det = SurvivorDetection(
        survivor_id=1,
        confidence=0.90,
        detection_source="rgb",
        bbox=[270.0, 170.0, 90.0, 180.0],
        is_confirmed=False,
    )
    rgb_det.position.x = 4.05
    rgb_det.position.y = 2.02
    rgb_arr = SurvivorArray(detections=[rgb_det])

    for _ in range(9):
        fusion._thermal_callback(therm_arr)
        fusion._tracked_callback(rgb_arr)
        fusion._fusion_pipeline()

    assert len(confirmed_msgs) >= 1
    latest = confirmed_msgs[-1].detections[-1]
    assert latest.is_confirmed is True
    assert latest.detection_source == "fused"

