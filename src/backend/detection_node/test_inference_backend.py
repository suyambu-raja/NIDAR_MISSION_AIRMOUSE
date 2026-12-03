#!/usr/bin/env python3
"""
test_inference_backend.py — Regression tests for NIDAR Task 04 (Hailo-8L & CPU Backends)
========================================================================================
Covers:
  1. Hailo hardware detection when HailoRT / /dev/hailo0 are absent or mocked
  2. HailoInferenceBackend model-loading error handling (missing HW, missing/bad/corrupt .hef)
  3. HailoInferenceBackend YOLOv8 output decoding (Hailo NMS & flat (N,6)) + letterbox inverse
  4. CPUInferenceBackend missing artifact/ultralytics handling & mocked CPU inference
  5. MockInferenceBackend (is_mock=True), latency/FPS stats tracking, and factory routing
  6. DetectionNode -> TrackerNode -> FusionNode pipeline compatibility with MockInferenceBackend
  7. YOLOv8n -> Hailo-8L conversion workflow script integrity (LF line endings)
"""

import json
import os
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_BACKEND_DIR = os.path.dirname(_THIS_DIR)
_TRACKER_PKG_DIR = os.path.join(_BACKEND_DIR, "tracker_node")
_FUSION_PKG_DIR = os.path.join(_BACKEND_DIR, "fusion_node")
for p in [_THIS_DIR, _BACKEND_DIR, _TRACKER_PKG_DIR, _FUSION_PKG_DIR]:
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

from sensor_msgs.msg import Image
from nidar_msgs.msg import SurvivorArray

from detection_node.inference_backend import (
    CPUInferenceBackend,
    DetectionResult,
    HailoInferenceBackend,
    MockInferenceBackend,
    create_inference_backend,
    detect_hailo_hardware,
    preprocess_letterbox,
)
import detection_node.inference_backend as ib_mod
from detection_node.detection_node import DetectionNode
from tracker_node.tracker_node import TrackerNode
from fusion_node.fusion_node import FusionNode


def _make_rgb_image(width: int = 640, height: int = 480) -> Image:
    msg = Image()
    msg.width = width
    msg.height = height
    msg.encoding = "rgb8"
    msg.data = bytes(np.zeros((height, width, 3), dtype=np.uint8).tobytes())
    return msg


def test_detect_hailo_hardware_unavailable_on_dev_host(tmp_path):
    missing_dev = str(tmp_path / "nonexistent_hailo0")
    info = detect_hailo_hardware(missing_dev)
    assert info["device_path"] == missing_dev
    assert info["device_exists"] is False
    if not info["hailort_installed"]:
        assert info["available"] is False
        assert "hailo_platform" in info["reason"]


def test_detect_hailo_hardware_with_mocked_hailort(tmp_path):
    fake_dev = tmp_path / "hailo0"
    fake_dev.write_text("device")

    fake_hpf = types.SimpleNamespace(
        Device=types.SimpleNamespace(scan=lambda: ["0000:01:00.0"])
    )
    with patch.object(ib_mod, "HAILORT_AVAILABLE", True), patch.object(ib_mod, "hpf", fake_hpf):
        info = detect_hailo_hardware(str(fake_dev))
        assert info["available"] is True
        assert info["hailort_installed"] is True
        assert info["device_exists"] is True
        assert info["vdevice_count"] == 1


def test_hailo_backend_error_handling(tmp_path):
    backend = HailoInferenceBackend(device_path=str(tmp_path / "hailo0"))

    # Missing hailo_platform
    with patch.object(ib_mod, "HAILORT_AVAILABLE", False):
        assert backend.load_model(str(tmp_path / "yolov8n.hef")) is False
        assert backend.model_loaded is False
        assert "HailoRT" in (backend.last_error or "")

    # Mocked hardware present, missing .hef file
    fake_hpf = types.SimpleNamespace(Device=types.SimpleNamespace(scan=lambda: ["dev0"]))
    with patch.object(ib_mod, "HAILORT_AVAILABLE", True), patch.object(ib_mod, "hpf", fake_hpf):
        assert backend.load_model(str(tmp_path / "missing.hef")) is False
        assert "not found" in (backend.last_error or "")

        # Wrong artifact extension
        wrong_ext = tmp_path / "yolov8n.pt"
        wrong_ext.write_bytes(b"pt-bytes")
        assert backend.load_model(str(wrong_ext)) is False
        assert ".hef" in (backend.last_error or "")

        # Corrupt .hef causing HailoRT HEF() failure
        bad_hef = tmp_path / "corrupt.hef"
        bad_hef.write_bytes(b"not-a-valid-hef")
        fake_hpf_fail = types.SimpleNamespace(
            Device=types.SimpleNamespace(scan=lambda: ["dev0"]),
            HEF=MagicMock(side_effect=RuntimeError("invalid HEF header")),
        )
        with patch.object(ib_mod, "hpf", fake_hpf_fail):
            assert backend.load_model(str(bad_hef)) is False
            assert backend.model_loaded is False
            assert "invalid HEF header" in (backend.last_error or "")


def test_hailo_decode_nms_and_flat_outputs_with_letterbox():
    frame = np.zeros((720, 1280, 3), dtype=np.uint8)
    padded, scale, (pad_x, pad_y) = preprocess_letterbox(frame, (640, 640))
    assert padded.shape == (640, 640, 3)
    # 1280x720 scaled to fit 640 -> scale = 0.5, new = (640, 360), pad_x=0, pad_y=140
    assert pytest.approx(scale, rel=1e-4) == 0.5
    assert (pad_x, pad_y) == (0, 140)

    backend = HailoInferenceBackend(input_size=(640, 640), target_classes=(0,))

    # Case A: Hailo NMS per-class normalized output [y1, x1, y2, x2, score]
    # Box in original coords: (200, 100) to (400, 500) -> letterboxed px:
    # x: [100, 200] -> norm [100/640, 200/640]
    # y: [100*0.5+140, 500*0.5+140] = [190, 390] -> norm [190/640, 390/640]
    person_det = np.array([
        [190.0 / 640.0, 100.0 / 640.0, 390.0 / 640.0, 200.0 / 640.0, 0.88],
        [190.0 / 640.0, 100.0 / 640.0, 390.0 / 640.0, 200.0 / 640.0, 0.20],  # below conf
    ], dtype=np.float32)
    car_det = np.array([
        [0.1, 0.1, 0.5, 0.5, 0.95],  # class 1 -> filtered out by target_classes=(0,) when via infer or post
    ], dtype=np.float32)

    decoded = backend.decode_yolo_outputs(
        raw_outputs={"yolov8n/yolov8_nms_postprocess": [[person_det, car_det]]},
        orig_shape=(720, 1280),
        scale=scale,
        pad=(pad_x, pad_y),
        conf_threshold=0.50,
    )
    person_only = [d for d in decoded if d.class_id == 0]
    assert len(person_only) == 1
    x, y, w, h = person_only[0].bbox
    assert pytest.approx(x, abs=1.0) == 200.0
    assert pytest.approx(y, abs=1.0) == 100.0
    assert pytest.approx(w, abs=1.0) == 200.0
    assert pytest.approx(h, abs=1.0) == 400.0
    assert pytest.approx(person_only[0].confidence, abs=1e-3) == 0.88

    # Case B: Flat tensor (1, N, 6) [x1, y1, x2, y2, score, class_id]
    flat_tensor = np.array([
        [[100.0, 190.0, 200.0, 390.0, 0.81, 0.0]],
    ], dtype=np.float32)
    flat_decoded = backend.decode_yolo_outputs(
        raw_outputs={"output0": flat_tensor},
        orig_shape=(720, 1280),
        scale=scale,
        pad=(pad_x, pad_y),
        conf_threshold=0.50,
    )
    assert len(flat_decoded) == 1
    assert flat_decoded[0].class_id == 0
    assert pytest.approx(flat_decoded[0].bbox[0], abs=1.0) == 200.0
    assert pytest.approx(flat_decoded[0].bbox[3], abs=1.0) == 400.0


def test_cpu_inference_backend_error_and_mocked_yolo(tmp_path):
    cpu_missing = CPUInferenceBackend()
    with patch.object(ib_mod, "ULTRALYTICS_AVAILABLE", False):
        assert cpu_missing.load_model(str(tmp_path / "yolov8n.pt")) is False
        assert "ultralytics" in (cpu_missing.last_error or "")

    pt_file = tmp_path / "yolov8n.pt"
    pt_file.write_bytes(b"fake-pt")

    fake_box_person = types.SimpleNamespace(
        cls=[np.array(0)],
        xyxy=[MagicMock(cpu=lambda: MagicMock(numpy=lambda: np.array([50.0, 60.0, 150.0, 260.0])))],
        conf=[MagicMock(cpu=lambda: MagicMock(numpy=lambda: np.array(0.84)))],
    )
    fake_box_chair = types.SimpleNamespace(
        cls=[np.array(56)],
        xyxy=[MagicMock(cpu=lambda: MagicMock(numpy=lambda: np.array([10.0, 10.0, 40.0, 40.0])))],
        conf=[MagicMock(cpu=lambda: MagicMock(numpy=lambda: np.array(0.92)))],
    )
    fake_pred = types.SimpleNamespace(boxes=[fake_box_person, fake_box_chair])
    fake_yolo_instance = MagicMock(return_value=[fake_pred])
    fake_yolo_cls = MagicMock(return_value=fake_yolo_instance)

    with patch.object(ib_mod, "ULTRALYTICS_AVAILABLE", True), patch.object(ib_mod, "YOLO", fake_yolo_cls):
        cpu_backend = CPUInferenceBackend(target_classes=(0,))
        assert cpu_backend.load_model(str(pt_file)) is True
        assert cpu_backend.model_loaded is True

        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        dets = cpu_backend.infer(frame, conf_threshold=0.50)
        fake_yolo_instance.assert_called_once()
        assert fake_yolo_instance.call_args.kwargs["device"] == "cpu"
        assert len(dets) == 1
        assert dets[0].class_id == 0
        assert dets[0].bbox == [50.0, 60.0, 100.0, 200.0]


def test_mock_backend_stats_and_factory_modes(tmp_path):
    mock_backend = create_inference_backend(backend_mode="mock")
    assert isinstance(mock_backend, MockInferenceBackend)
    assert mock_backend.is_mock is True
    assert mock_backend.model_loaded is True

    mock_backend.set_mock_detections([
        DetectionResult(bbox=[100.0, 80.0, 60.0, 140.0], confidence=0.87, class_id=0),
        DetectionResult(bbox=[200.0, 80.0, 60.0, 140.0], confidence=0.30, class_id=0),
        DetectionResult(bbox=[300.0, 80.0, 60.0, 140.0], confidence=0.91, class_id=2),
    ])

    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    for _ in range(3):
        out = mock_backend.infer(frame, conf_threshold=0.45)
        assert len(out) == 1
        assert out[0].confidence == pytest.approx(0.87)

    stats = mock_backend.get_stats()
    assert stats.backend_name == "mock"
    assert stats.is_mock is True
    assert stats.frames_processed == 3
    assert stats.last_latency_ms >= 0.0
    assert stats.fps > 0.0

    # Forced 'hailo' mode without hardware must fail cleanly and NOT silently switch to mock
    hailo_forced = create_inference_backend(
        backend_mode="hailo",
        device_path=str(tmp_path / "missing_hailo0"),
        hef_path=str(tmp_path / "missing.hef"),
    )
    assert isinstance(hailo_forced, HailoInferenceBackend)
    assert hailo_forced.is_mock is False
    assert hailo_forced.model_loaded is False
    assert hailo_forced.last_error is not None


def test_detection_to_tracker_to_fusion_pipeline_with_mock_backend(monkeypatch):
    monkeypatch.setenv("HAILO_INFERENCE_BACKEND", "mock")
    monkeypatch.setattr(TrackerNode, "add_on_set_parameters_callback", lambda self, cb: None, raising=False)
    monkeypatch.setattr(FusionNode, "add_on_set_parameters_callback", lambda self, cb: None, raising=False)
    det_node = DetectionNode()
    tracker_node = TrackerNode()
    fusion_node = FusionNode()
    if not hasattr(fusion_node.get_clock().now(), "nanoseconds"):
        fusion_node.get_clock().now().nanoseconds = int(1_700_000_000 * 1e9)

    assert det_node.rgb_backend is not None
    assert det_node.rgb_backend.backend_name == "mock"
    assert det_node.rgb_backend.is_mock is True

    det_node.rgb_backend.set_mock_detections([
        DetectionResult(bbox=[280.0, 180.0, 80.0, 160.0], confidence=0.86, class_id=0),
        DetectionResult(bbox=[20.0, 20.0, 40.0, 80.0], confidence=0.25, class_id=0),  # filtered < 0.45
    ])

    published_raw = []
    published_tracked = []
    published_status = []
    det_node._pub_rgb_detections.publish = lambda m: published_raw.append(m)
    det_node._pub_status.publish = lambda m: published_status.append(m)
    tracker_node.pub_tracked.publish = lambda m: published_tracked.append(m)

    det_node._on_rgb_frame(_make_rgb_image(640, 480))
    assert len(published_raw) == 1
    raw_array: SurvivorArray = published_raw[0]
    assert len(raw_array.detections) == 1
    assert raw_array.detections[0].detection_source == "rgb"
    assert raw_array.detections[0].bbox == [280.0, 180.0, 80.0, 160.0]

    # Forward SurvivorArray into TrackerNode -> FusionNode
    tracker_node.detections_callback(raw_array)
    assert len(published_tracked) == 1
    tracked_array: SurvivorArray = published_tracked[0]
    assert len(tracked_array.detections) == 1
    assert tracked_array.detections[0].survivor_id >= 1

    fusion_node._tracked_callback(tracked_array)
    assert len(fusion_node._rgb_buffer) == 1

    # Verify /detection/status JSON diagnostics
    det_node._publish_status()
    assert len(published_status) == 1
    status = json.loads(published_status[0].data)
    assert status["inference_backend"] == "mock"
    assert "hailo_hardware_available" in status
    assert "rgb_fps" in status
    assert "rgb_avg_infer_ms" in status
    assert status["total_rgb_detections"] == 1


def test_hailo_conversion_script_present_and_lf_normalized():
    repo_root = Path(_THIS_DIR).resolve().parents[2]
    script_path = repo_root / "scripts" / "convert_yolov8_to_hailo_hef.sh"
    doc_path = repo_root / "docs" / "hailo8l_model_workflow.md"

    assert script_path.exists()
    assert doc_path.exists()
    raw_bytes = script_path.read_bytes()
    assert b"\r" not in raw_bytes, "convert_yolov8_to_hailo_hef.sh must use LF line endings"
    text = raw_bytes.decode("utf-8")
    assert "hailo8l" in text
    assert "hailomz" in text
    assert "hailo compiler" in text
