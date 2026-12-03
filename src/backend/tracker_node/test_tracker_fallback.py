"""Unit tests for FallbackIoUTracker (Raspberry Pi 5 profile without ultralytics)."""
import argparse
import sys
import types
from pathlib import Path
import numpy as np

_THIS_DIR = Path(__file__).resolve().parent
_BACKEND_DIR = _THIS_DIR.parent
for p in [str(_THIS_DIR), str(_BACKEND_DIR), str(_BACKEND_DIR.parent)]:
    if p not in sys.path:
        sys.path.insert(0, p)
import conftest  # noqa: F401

if "rcl_interfaces.msg" not in sys.modules:
    rcl_int = types.ModuleType("rcl_interfaces")
    rcl_int_msg = types.ModuleType("rcl_interfaces.msg")
    rcl_int_msg.SetParametersResult = type("SetParametersResult", (), {"__init__": lambda self, successful=True: setattr(self, "successful", successful)})
    sys.modules["rcl_interfaces"] = rcl_int
    sys.modules["rcl_interfaces.msg"] = rcl_int_msg

from tracker_node.tracker_node import FallbackIoUTracker, TrackerDetections


def test_fallback_iou_tracker_preserves_id():
    args = argparse.Namespace(track_buffer=30, match_thresh=0.7, new_track_thresh=0.45)
    tracker = FallbackIoUTracker(args)

    det1 = TrackerDetections(
        xywh=np.array([[100.0, 120.0, 40.0, 80.0]], dtype=np.float32),
        conf=np.array([0.9], dtype=np.float32),
        cls=np.array([0], dtype=np.int32),
    )
    out1 = tracker.update(det1)
    assert len(out1) == 1
    tid1 = int(out1[0, 4])

    det2 = TrackerDetections(
        xywh=np.array([[104.0, 122.0, 40.0, 80.0]], dtype=np.float32),
        conf=np.array([0.88], dtype=np.float32),
        cls=np.array([0], dtype=np.int32),
    )
    out2 = tracker.update(det2)
    assert len(out2) == 1
    assert int(out2[0, 4]) == tid1
