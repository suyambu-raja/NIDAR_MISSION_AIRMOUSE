"""Configuration package for NIDAR AirMouse GCS."""
from .config_manager import (
    ConfigManager,
    ConfigValidationResult,
    GCSConfig,
    HardwareBaselineConfig,
    OperatingProfileConfig,
    OptionalSensorConfig,
    OptionalSensorsConfig,
    ProfilesConfig,
    ResourceMonitorConfig,
    VALID_PROFILES,
    VALID_AVAILABILITY_STATES,
    UNCONFIRMED_SENSOR_KEYS,
)

__all__ = [
    "ConfigManager",
    "ConfigValidationResult",
    "GCSConfig",
    "HardwareBaselineConfig",
    "OperatingProfileConfig",
    "OptionalSensorConfig",
    "OptionalSensorsConfig",
    "ProfilesConfig",
    "ResourceMonitorConfig",
    "VALID_PROFILES",
    "VALID_AVAILABILITY_STATES",
    "UNCONFIRMED_SENSOR_KEYS",
]
