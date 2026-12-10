"""Mission package for NIDAR AirMouse GCS."""
from .mission_state import MissionState, VALID_TRANSITIONS

__all__ = ["MissionState", "VALID_TRANSITIONS"]

try:
    from .mission_manager import MissionManager
    from .safety_manager import SafetyManager

    __all__.extend(["MissionManager", "SafetyManager"])
except ImportError:
    pass
