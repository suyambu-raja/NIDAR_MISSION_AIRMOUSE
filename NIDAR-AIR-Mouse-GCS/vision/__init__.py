"""Vision package for NIDAR AirMouse GCS."""
from .webcam_provider import WebcamProvider, WebcamWithDetection

__all__ = ["WebcamProvider", "WebcamWithDetection"]

try:
    from .video_provider import BaseVideoProvider, OpenCVVideoProvider
    from .survivor_provider import BaseSurvivorProvider

    __all__.extend(["BaseVideoProvider", "OpenCVVideoProvider", "BaseSurvivorProvider"])
except ImportError:
    pass
