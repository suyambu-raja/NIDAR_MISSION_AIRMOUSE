"""Simulation package for NIDAR AirMouse GCS."""
from .simulated_telemetry import SimulatedTelemetryProvider
from .simulated_map import SimulatedMapProvider
from .simulated_video import DualSimulatedVideoGenerator

__all__ = [
    "SimulatedTelemetryProvider",
    "SimulatedMapProvider",
    "DualSimulatedVideoGenerator",
]

try:
    from .simulated_survivors import SimulatedSurvivorProvider
    from .simulated_video import SimulatedVideoProvider
    from .simulator_engine import SimulatorEngine

    __all__.extend([
        "SimulatedSurvivorProvider",
        "SimulatedVideoProvider",
        "SimulatorEngine",
    ])
except ImportError:
    pass
