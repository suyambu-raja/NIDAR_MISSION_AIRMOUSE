#!/usr/bin/env python3
"""
inference_backend.py — Modular AI Inference Backends for NIDAR AirMouse
=======================================================================
Supports:
  1. CPUInferenceBackend  — Ultralytics YOLO (.pt / .onnx) on CPU for local dev
  2. HailoInferenceBackend — Hailo-8L 13 TOPS NPU (.hef) via HailoRT for RPi AI HAT+
  3. MockInferenceBackend — Explicitly labelled deterministic mock for unit tests

All backends return standardized DetectionResult records ([x_min, y_min, w, h])
with confidence filtering, class filtering, latency tracking, and FPS metrics,
preserving downstream ByteTrack (tracker_node) and fusion_node contracts.
"""

from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from pathlib import Path
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

try:
    import cv2
    CV2_AVAILABLE = True
except ImportError:
    cv2 = None
    CV2_AVAILABLE = False

try:
    from ultralytics import YOLO
    ULTRALYTICS_AVAILABLE = True
except ImportError:
    YOLO = None
    ULTRALYTICS_AVAILABLE = False

try:
    import hailo_platform as hpf
    HAILORT_AVAILABLE = True
except ImportError:
    hpf = None
    HAILORT_AVAILABLE = False


@dataclass
class DetectionResult:
    """Standardized 2D detection bounding box in pixel coordinates."""
    bbox: List[float]       # [x_min, y_min, width, height]
    confidence: float
    class_id: int = 0
    class_name: str = "person"


@dataclass
class InferenceStats:
    """Runtime diagnostics and throughput metrics for an inference backend."""
    backend_name: str
    hardware_available: bool
    model_loaded: bool
    model_path: Optional[str] = None
    last_latency_ms: float = 0.0
    avg_latency_ms: float = 0.0
    fps: float = 0.0
    frames_processed: int = 0
    last_error: Optional[str] = None
    is_mock: bool = False


def detect_hailo_hardware(device_path: str = "/dev/hailo0") -> Dict[str, Any]:
    """
    Detects whether HailoRT Python bindings and physical Hailo-8L device are present.
    Never throws on systems without Hailo drivers.
    """
    dev_exists = Path(device_path).exists()
    vdevice_count = 0
    scan_error: Optional[str] = None

    if HAILORT_AVAILABLE and hpf is not None:
        try:
            if hasattr(hpf, "Device") and hasattr(hpf.Device, "scan"):
                devices = hpf.Device.scan()
                vdevice_count = len(devices) if devices is not None else 0
        except Exception as exc:
            scan_error = str(exc)

    available = bool(HAILORT_AVAILABLE and (dev_exists or vdevice_count > 0))
    if not HAILORT_AVAILABLE:
        reason = "hailo_platform (HailoRT) Python package not installed"
    elif not dev_exists and vdevice_count == 0:
        reason = f"No Hailo-8L device detected at {device_path}" + (f" ({scan_error})" if scan_error else "")
    else:
        reason = "Hailo-8L hardware ready"

    return {
        "available": available,
        "hailort_installed": HAILORT_AVAILABLE,
        "device_path": device_path,
        "device_exists": dev_exists,
        "vdevice_count": vdevice_count,
        "reason": reason,
    }


def compute_iou_xyxy(box_a: np.ndarray, boxes_b: np.ndarray) -> np.ndarray:
    """Computes IoU between one [x1,y1,x2,y2] box and an array (N, 4)."""
    x1 = np.maximum(box_a[0], boxes_b[:, 0])
    y1 = np.maximum(box_a[1], boxes_b[:, 1])
    x2 = np.minimum(box_a[2], boxes_b[:, 2])
    y2 = np.minimum(box_a[3], boxes_b[:, 3])
    inter = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    area_a = np.maximum(0.0, box_a[2] - box_a[0]) * np.maximum(0.0, box_a[3] - box_a[1])
    area_b = np.maximum(0.0, boxes_b[:, 2] - boxes_b[:, 0]) * np.maximum(0.0, boxes_b[:, 3] - boxes_b[:, 1])
    union = area_a + area_b - inter
    return np.where(union > 0.0, inter / union, 0.0)


def nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float = 0.45) -> List[int]:
    """Pure-NumPy Non-Maximum Suppression returning kept indices."""
    if len(boxes) == 0:
        return []
    order = np.argsort(scores)[::-1]
    keep: List[int] = []
    while order.size > 0:
        idx = int(order[0])
        keep.append(idx)
        if order.size == 1:
            break
        ious = compute_iou_xyxy(boxes[idx], boxes[order[1:]])
        remaining = np.where(ious <= iou_threshold)[0]
        order = order[remaining + 1]
    return keep


def preprocess_letterbox(
    frame: np.ndarray,
    target_size: Tuple[int, int] = (640, 640),
) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    """
    Resizes/pads an HxWxC or HxW frame to target_size (width, height) preserving aspect ratio.
    Returns (padded_rgb_uint8, scale, (pad_x, pad_y)).
    """
    target_w, target_h = target_size
    if frame.ndim == 2:
        rgb = np.stack([frame, frame, frame], axis=-1)
    else:
        rgb = frame

    src_h, src_w = rgb.shape[:2]
    scale = min(target_w / max(1, src_w), target_h / max(1, src_h))
    new_w = max(1, int(round(src_w * scale)))
    new_h = max(1, int(round(src_h * scale)))

    if CV2_AVAILABLE and cv2 is not None:
        resized = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        # Pure-NumPy nearest-neighbor fallback when OpenCV is absent
        y_idx = (np.arange(new_h) * src_h / new_h).astype(int)
        x_idx = (np.arange(new_w) * src_w / new_w).astype(int)
        resized = rgb[np.ix_(y_idx, x_idx)]

    pad_x = (target_w - new_w) // 2
    pad_y = (target_h - new_h) // 2
    canvas = np.full((target_h, target_w, 3), 114, dtype=np.uint8)
    canvas[pad_y:pad_y + new_h, pad_x:pad_x + new_w] = resized.astype(np.uint8)
    return canvas, scale, (pad_x, pad_y)


class BaseInferenceBackend(ABC):
    """Abstract interface shared by CPU, Hailo-8L, and Mock inference backends."""

    def __init__(
        self,
        backend_name: str,
        target_classes: Sequence[int] = (0,),
        window_size: int = 30,
    ) -> None:
        self.backend_name = backend_name
        self.target_classes = set(int(c) for c in target_classes)
        self.model_loaded: bool = False
        self.model_path: Optional[str] = None
        self.last_error: Optional[str] = None
        self.is_mock: bool = False

        self._latencies_ms: Deque[float] = deque(maxlen=max(1, window_size))
        self._frame_times: Deque[float] = deque(maxlen=max(2, window_size))
        self._last_latency_ms: float = 0.0
        self._frames_processed: int = 0

    @abstractmethod
    def is_hardware_available(self) -> bool:
        """Returns True if execution target hardware/runtime is available."""

    @abstractmethod
    def load_model(self, model_path: Optional[str]) -> bool:
        """Loads model artifact; handles errors gracefully and sets last_error."""

    @abstractmethod
    def _run_inference(self, frame: np.ndarray, conf_threshold: float) -> List[DetectionResult]:
        """Executes backend-specific forward pass and post-processing."""

    def infer(self, frame: np.ndarray, conf_threshold: float = 0.45) -> List[DetectionResult]:
        """Runs confidence-filtered inference and updates latency & FPS telemetry."""
        if frame is None or frame.size == 0 or not self.model_loaded:
            return []

        t0 = time.perf_counter()
        try:
            raw = self._run_inference(frame, conf_threshold)
            filtered = [
                d for d in raw
                if d.confidence >= conf_threshold
                and (not self.target_classes or d.class_id in self.target_classes)
            ]
        except Exception as exc:
            self.last_error = f"Inference error ({self.backend_name}): {exc}"
            filtered = []

        dt_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        self._last_latency_ms = dt_ms
        self._latencies_ms.append(dt_ms)
        self._frame_times.append(time.perf_counter())
        self._frames_processed += 1
        return filtered

    def get_stats(self) -> InferenceStats:
        avg_ms = round(sum(self._latencies_ms) / len(self._latencies_ms), 2) if self._latencies_ms else 0.0
        fps = 0.0
        if len(self._frame_times) >= 2:
            span = self._frame_times[-1] - self._frame_times[0]
            if span > 0:
                fps = round((len(self._frame_times) - 1) / span, 2)
        elif avg_ms > 0:
            fps = round(1000.0 / avg_ms, 2)

        return InferenceStats(
            backend_name=self.backend_name,
            hardware_available=self.is_hardware_available(),
            model_loaded=self.model_loaded,
            model_path=self.model_path,
            last_latency_ms=self._last_latency_ms,
            avg_latency_ms=avg_ms,
            fps=fps,
            frames_processed=self._frames_processed,
            last_error=self.last_error,
            is_mock=self.is_mock,
        )


class CPUInferenceBackend(BaseInferenceBackend):
    """CPU/local Ultralytics YOLO inference backend (.pt / .onnx)."""

    def __init__(self, target_classes: Sequence[int] = (0,)) -> None:
        super().__init__(backend_name="cpu", target_classes=target_classes)
        self.model = None

    def is_hardware_available(self) -> bool:
        return ULTRALYTICS_AVAILABLE

    def load_model(self, model_path: Optional[str]) -> bool:
        self.model = None
        self.model_loaded = False
        self.model_path = model_path

        if not ULTRALYTICS_AVAILABLE or YOLO is None:
            self.last_error = "ultralytics package not installed"
            return False

        if not model_path or not Path(model_path).exists():
            self.last_error = f"Model artifact not found: {model_path}"
            return False

        try:
            self.model = YOLO(str(Path(model_path).resolve()))
            self.model_path = str(Path(model_path).resolve())
            self.model_loaded = True
            self.last_error = None
            return True
        except Exception as exc:
            self.last_error = f"Failed to load CPU YOLO model '{model_path}': {exc}"
            self.model = None
            self.model_loaded = False
            return False

    def _run_inference(self, frame: np.ndarray, conf_threshold: float) -> List[DetectionResult]:
        if self.model is None:
            return []
        preds = self.model(frame, conf=conf_threshold, device="cpu", verbose=False)
        results: List[DetectionResult] = []
        if preds and len(preds) > 0:
            for box in preds[0].boxes:
                cls_id = int(box.cls[0])
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                conf = float(box.conf[0].cpu().numpy())
                results.append(
                    DetectionResult(
                        bbox=[float(x1), float(y1), float(x2 - x1), float(y2 - y1)],
                        confidence=conf,
                        class_id=cls_id,
                        class_name="person" if cls_id == 0 else str(cls_id),
                    )
                )
        return results


class HailoInferenceBackend(BaseInferenceBackend):
    """
    Raspberry Pi AI HAT+ (13 TOPS Hailo-8L) inference backend using HailoRT (.hef).
    Explicitly verifies Hailo hardware & .hef file existence; never fabricates .hef files.
    """

    def __init__(
        self,
        device_path: str = "/dev/hailo0",
        input_size: Tuple[int, int] = (640, 640),
        iou_threshold: float = 0.45,
        target_classes: Sequence[int] = (0,),
    ) -> None:
        super().__init__(backend_name="hailo", target_classes=target_classes)
        self.device_path = device_path
        self.input_size = input_size
        self.iou_threshold = iou_threshold
        self._hef = None
        self._vdevice = None
        self._network_group = None
        self._input_vstream_info = None
        self._output_vstream_info = None

    def is_hardware_available(self) -> bool:
        return bool(detect_hailo_hardware(self.device_path)["available"])

    def load_model(self, model_path: Optional[str]) -> bool:
        self.release()
        self.model_loaded = False
        self.model_path = model_path

        hw = detect_hailo_hardware(self.device_path)
        if not hw["available"]:
            self.last_error = f"Hailo-8L hardware unavailable: {hw['reason']}"
            return False

        if not model_path or not Path(model_path).exists():
            self.last_error = f"Hailo HEF artifact not found: {model_path}"
            return False

        if Path(model_path).suffix.lower() != ".hef":
            self.last_error = f"Expected .hef model artifact for Hailo-8L, got: {model_path}"
            return False

        try:
            resolved = str(Path(model_path).resolve())
            self._hef = hpf.HEF(resolved)
            self._vdevice = hpf.VDevice()
            configure_params = hpf.ConfigureParams.create_from_hef(
                hef=self._hef, interface=hpf.HailoStreamInterface.PCIe
            )
            network_groups = self._vdevice.configure(self._hef, configure_params)
            self._network_group = network_groups[0]
            self._input_vstream_info = self._hef.get_input_vstream_infos()
            self._output_vstream_info = self._hef.get_output_vstream_infos()
            if self._input_vstream_info:
                shape = self._input_vstream_info[0].shape
                if len(shape) >= 2:
                    self.input_size = (int(shape[1]), int(shape[0]))
            self.model_path = resolved
            self.model_loaded = True
            self.last_error = None
            return True
        except Exception as exc:
            self.last_error = f"Failed to load Hailo HEF '{model_path}': {exc}"
            self.release()
            return False

    def release(self) -> None:
        self._network_group = None
        self._vdevice = None
        self._hef = None
        self.model_loaded = False

    def _run_inference(self, frame: np.ndarray, conf_threshold: float) -> List[DetectionResult]:
        if self._network_group is None or not HAILORT_AVAILABLE or hpf is None:
            return []

        padded, scale, (pad_x, pad_y) = preprocess_letterbox(frame, self.input_size)
        in_name = self._input_vstream_info[0].name
        input_params = hpf.InputVStreamParams.make(self._network_group, format_type=hpf.FormatType.UINT8)
        output_params = hpf.OutputVStreamParams.make(self._network_group, format_type=hpf.FormatType.FLOAT32)

        with self._network_group.activate(self._network_group.create_params()):
            with hpf.InferVStreams(self._network_group, input_params, output_params) as infer_pipeline:
                raw_outputs = infer_pipeline.infer({in_name: np.expand_dims(padded, axis=0)})

        return self.decode_yolo_outputs(
            raw_outputs=raw_outputs,
            orig_shape=frame.shape[:2],
            scale=scale,
            pad=(pad_x, pad_y),
            conf_threshold=conf_threshold,
        )

    def decode_yolo_outputs(
        self,
        raw_outputs: Dict[str, Any],
        orig_shape: Tuple[int, int],
        scale: float,
        pad: Tuple[int, int],
        conf_threshold: float,
    ) -> List[DetectionResult]:
        """
        Decodes HailoRT YOLOv8 NMS postprocessed outputs back into original-frame
        [x_min, y_min, width, height] DetectionResult objects.
        Supports Hailo NMS per-class output ([y_min, x_min, y_max, x_max, score])
        and flat (N, 6) [x1, y1, x2, y2, score, class_id] tensors.
        """
        orig_h, orig_w = orig_shape
        in_w, in_h = self.input_size
        pad_x, pad_y = pad

        boxes_xyxy: List[List[float]] = []
        scores: List[float] = []
        classes: List[int] = []

        for out_val in raw_outputs.values():
            # Case A: Hailo YOLOv8 NMS output list indexed by class_id
            if isinstance(out_val, (list, tuple)):
                batch_item = out_val[0] if (len(out_val) > 0 and isinstance(out_val[0], (list, tuple))) else out_val
                for cls_id, cls_dets in enumerate(batch_item):
                    arr = np.asarray(cls_dets, dtype=np.float32)
                    if arr.size == 0:
                        continue
                    arr = arr.reshape(-1, 5) if arr.ndim == 1 else arr
                    for row in arr:
                        y1_n, x1_n, y2_n, x2_n, score = [float(v) for v in row[:5]]
                        if score < conf_threshold:
                            continue
                        # Hailo NMS coordinates are normalized [0..1] in letterboxed space
                        x1 = (x1_n * in_w - pad_x) / max(1e-6, scale)
                        y1 = (y1_n * in_h - pad_y) / max(1e-6, scale)
                        x2 = (x2_n * in_w - pad_x) / max(1e-6, scale)
                        y2 = (y2_n * in_h - pad_y) / max(1e-6, scale)
                        boxes_xyxy.append([
                            max(0.0, min(float(orig_w), x1)),
                            max(0.0, min(float(orig_h), y1)),
                            max(0.0, min(float(orig_w), x2)),
                            max(0.0, min(float(orig_h), y2)),
                        ])
                        scores.append(score)
                        classes.append(cls_id)
            else:
                # Case B: Flat tensor (B, N, 6) or (N, 6) [x1, y1, x2, y2, score, cls]
                arr = np.asarray(out_val, dtype=np.float32)
                if arr.ndim == 3:
                    arr = arr[0]
                if arr.ndim == 2 and arr.shape[1] >= 6:
                    for row in arr:
                        x1_p, y1_p, x2_p, y2_p, score, cls_id = [float(v) for v in row[:6]]
                        if score < conf_threshold:
                            continue
                        x1 = (x1_p - pad_x) / max(1e-6, scale)
                        y1 = (y1_p - pad_y) / max(1e-6, scale)
                        x2 = (x2_p - pad_x) / max(1e-6, scale)
                        y2 = (y2_p - pad_y) / max(1e-6, scale)
                        boxes_xyxy.append([
                            max(0.0, min(float(orig_w), x1)),
                            max(0.0, min(float(orig_h), y1)),
                            max(0.0, min(float(orig_w), x2)),
                            max(0.0, min(float(orig_h), y2)),
                        ])
                        scores.append(score)
                        classes.append(int(cls_id))

        if not boxes_xyxy:
            return []

        boxes_arr = np.asarray(boxes_xyxy, dtype=np.float32)
        scores_arr = np.asarray(scores, dtype=np.float32)
        keep = nms_xyxy(boxes_arr, scores_arr, self.iou_threshold)

        results: List[DetectionResult] = []
        for idx in keep:
            x1, y1, x2, y2 = [float(v) for v in boxes_arr[idx]]
            w = max(0.0, x2 - x1)
            h = max(0.0, y2 - y1)
            if w <= 1.0 or h <= 1.0:
                continue
            cls_id = classes[idx]
            results.append(
                DetectionResult(
                    bbox=[round(x1, 2), round(y1, 2), round(w, 2), round(h, 2)],
                    confidence=round(float(scores_arr[idx]), 4),
                    class_id=cls_id,
                    class_name="person" if cls_id == 0 else str(cls_id),
                )
            )
        return results


class MockInferenceBackend(BaseInferenceBackend):
    """
    Explicitly labelled deterministic mock backend for offline local testing.
    Never selected in 'auto' mode.
    """

    def __init__(
        self,
        mock_detections: Optional[List[DetectionResult]] = None,
        target_classes: Sequence[int] = (0,),
    ) -> None:
        super().__init__(backend_name="mock", target_classes=target_classes)
        self.is_mock = True
        self._mock_detections = list(mock_detections) if mock_detections is not None else []

    def is_hardware_available(self) -> bool:
        return True

    def load_model(self, model_path: Optional[str]) -> bool:
        self.model_path = model_path or "mock://yolov8n"
        self.model_loaded = True
        self.last_error = None
        return True

    def set_mock_detections(self, detections: List[DetectionResult]) -> None:
        self._mock_detections = list(detections)

    def _run_inference(self, frame: np.ndarray, conf_threshold: float) -> List[DetectionResult]:
        return [d for d in self._mock_detections if d.confidence >= conf_threshold]


def create_inference_backend(
    backend_mode: str = "auto",
    device_path: str = "/dev/hailo0",
    hef_path: Optional[str] = None,
    cpu_model_path: Optional[str] = None,
    input_size: Tuple[int, int] = (640, 640),
    target_classes: Sequence[int] = (0,),
) -> BaseInferenceBackend:
    """
    Creates and initializes the requested inference backend:
      - 'hailo': HailoInferenceBackend (fails cleanly if hardware/.hef absent)
      - 'cpu':   CPUInferenceBackend (Ultralytics CPU)
      - 'mock':  MockInferenceBackend (testing only)
      - 'auto':  Uses Hailo if hardware + valid .hef exist; otherwise CPU
    """
    mode = (backend_mode or "auto").lower().strip()

    if mode == "mock":
        backend = MockInferenceBackend(target_classes=target_classes)
        backend.load_model("mock://yolov8n")
        return backend

    if mode == "hailo":
        backend = HailoInferenceBackend(
            device_path=device_path,
            input_size=input_size,
            target_classes=target_classes,
        )
        backend.load_model(hef_path)
        return backend

    if mode == "auto":
        hw = detect_hailo_hardware(device_path)
        if hw["available"] and hef_path and Path(hef_path).exists():
            hailo_backend = HailoInferenceBackend(
                device_path=device_path,
                input_size=input_size,
                target_classes=target_classes,
            )
            if hailo_backend.load_model(hef_path):
                return hailo_backend

    cpu_backend = CPUInferenceBackend(target_classes=target_classes)
    if cpu_model_path:
        cpu_backend.load_model(cpu_model_path)
    return cpu_backend

