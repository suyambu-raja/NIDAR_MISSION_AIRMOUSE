"""
Configuration Manager for NIDAR AirMouse Ground Control Station (GCS).
Provides centralized hardware baseline definitions, separate SIMULATION and HARDWARE
operating profiles, unconfirmed sensor dependency tracking, and validation.
"""
from dataclasses import dataclass, field, asdict
import json
from pathlib import Path
from typing import Any, Dict, List, Optional


VALID_PROFILES = ("SIMULATION", "HARDWARE")
VALID_TELEMETRY_SOURCES = ("INTERNAL_SIMULATION", "EXTERNAL_SITL", "MOCK_ROS_INTERFACE", "PHYSICAL_HARDWARE")
VALID_SIM_TELEMETRY_SOURCES = ("INTERNAL_SIMULATION", "EXTERNAL_SITL", "MOCK_ROS_INTERFACE")
VALID_COMPETITION_MODES = ("TRAINING_EVAL", "COMPETITION")
VALID_AVAILABILITY_STATES = ("UNCONFIRMED", "CONNECTED", "DISABLED")
UNCONFIRMED_SENSOR_KEYS = (
    "lidar",
    "rgb_camera",
    "stereo_camera",
    "optical_flow",
    "downward_rangefinder",
)


@dataclass
class GeneralConfig:
    app_name: str = "NIDAR AirMouse GCS"
    callsign: str = "AIRMOUSE-ALPHA"
    version: str = "2.0.0"
    mode: str = "SIMULATION"  # "SIMULATION" or "HARDWARE"


@dataclass
class CommConfig:
    mavlink_connection: str = "udp:127.0.0.1:14550"
    mavlink_baud: int = 57600
    telemetry_rate_hz: int = 10
    companion_pi_ip: str = "192.168.1.50"
    companion_pi_port: int = 5555
    auto_reconnect: bool = True
    sitl_endpoint: str = "udpin:127.0.0.1:14550"
    sitl_frame_transform_verified: bool = False
    sitl_origin_offset_x_m: float = 0.0
    sitl_origin_offset_y_m: float = 0.0
    sitl_yaw_offset_deg: float = 0.0


@dataclass
class MapConfig:
    grid_width_meters: float = 15.0
    grid_height_meters: float = 15.0
    cell_size_meters: float = 1.0
    grid_origin_x: float = 0.0
    grid_origin_y: float = 0.0
    grid_orientation_deg: float = 0.0
    resolution_meters_per_pixel: float = 0.05
    grid_cols: int = 15
    grid_rows: int = 15
    max_draft_waypoints: int = 200
    grid_naming_proposal: str = "PROPOSED_A1_O15"


@dataclass
class SafetyConfig:
    battery_warning_percent: float = 25.0
    battery_critical_percent: float = 15.0
    telemetry_timeout_seconds: float = 2.0
    map_timeout_seconds: float = 3.0
    video_timeout_seconds: float = 2.0
    max_mission_time_seconds: int = 1800


@dataclass
class VideoConfig:
    source: str = "simulation"  # "simulation", "webcam", "rtsp", "ros2", "hardware", "none"
    fps: int = 30
    width: int = 640
    height: int = 480
    webcam_index: int = 0
    webcam_width: int = 640
    webcam_height: int = 480
    yolo_model_path: str = ""
    yolo_confidence: float = 0.45
    rtsp_url: str = ""


@dataclass
class SimulationConfig:
    drone_speed_mps: float = 0.7
    battery_drain_rate_percent_per_min: float = 3.5
    noise_enabled: bool = True
    arena_fixture: str = "airmouse_reference_v2_2"
    telemetry_source: str = "INTERNAL_SIMULATION"  # "INTERNAL_SIMULATION" or "EXTERNAL_SITL"
    auxiliary_ros_mapping: bool = False


@dataclass
class CompetitionConfig:
    rulebook_version: str = "2.2"
    problem_statement: str = "PS2_AIRMOUSE"
    operation_mode: str = "TRAINING_EVAL"  # "TRAINING_EVAL" or "COMPETITION"
    max_arena_width_m: float = 15.0
    max_arena_height_m: float = 15.0
    cell_size_meters: float = 1.0
    standard_room_size_m: float = 2.0
    min_corridor_width_m: float = 1.0
    min_vertical_clearance_m: float = 2.4384  # 8 ft
    launch_zone_size_m: float = 0.6096       # 2 ft x 2 ft
    launch_zone_x_m: float = 0.5
    launch_zone_y_m: float = -0.55
    entry_exit_x_m: float = 0.5
    entry_exit_y_m: float = 0.0
    entry_exit_cell: str = "A1"
    max_survivor_targets: int = 6
    setup_duration_seconds: int = 300        # 5 min max setup
    max_flight_duration_seconds: int = 1800  # 30 min max flight
    fast_completion_seconds: int = 900       # 15 min bonus threshold
    max_auw_kg: float = 10.0
    measured_auw_kg: Optional[float] = None
    propeller_guards_verified: bool = False
    gnss_navigation_disabled: bool = True
    external_networks_disabled: bool = True
    allow_reference_maze_in_sim: bool = True
    active_sim_arena_id: str = "airmouse_reference_v2_2"
    total_marks: int = 600
    penalty_cap_marks: int = 150


@dataclass
class ComputeHardwareConfig:
    platform: str = "Raspberry Pi 5"
    ram_gb: int = 8
    ai_accelerator: str = "Raspberry Pi AI HAT+ 13 TOPS"
    npu_chip: str = "Hailo-8L"
    npu_tops: float = 13.0
    inference_backend: str = "auto"
    hailo_device: str = "/dev/hailo0"
    hailo_hef_path: str = ""


@dataclass
class ThermalHardwareConfig:
    model: str = "MLX90640"
    interface: str = "I2C"
    i2c_bus: int = 1
    i2c_address: str = "0x33"
    width: int = 32
    height: int = 24
    refresh_rate_hz: int = 8
    emissivity: float = 0.95
    human_temp_min_c: float = 32.0
    human_temp_max_c: float = 42.0


@dataclass
class FlightControllerHardwareConfig:
    model: str = "Holybro Pixhawk 6C"
    firmware: str = "ArduPilot"
    fcu_url: str = "/dev/ttyACM0"
    baud: int = 921600
    mavlink_sysid: int = 1
    mavlink_compid: int = 1


@dataclass
class PowerHardwareConfig:
    power_module: str = "PM02"
    esc_model: str = "T-Motor F55A Pro III 4-in-1"
    esc_protocol: str = "DShot600"
    motor_model: str = "T-Motor F90 2806.5 KV1300"
    battery_chemistry: str = "LiPo"
    battery_cells: int = 6
    battery_capacity_mah: int = 10000
    cell_full_v: float = 4.20
    cell_nominal_v: float = 3.70
    cell_warning_v: float = 3.55
    cell_critical_v: float = 3.40
    voltage_full_v: float = 25.2
    voltage_nominal_v: float = 22.2
    voltage_warning_v: float = 21.3
    voltage_critical_v: float = 20.4


@dataclass
class RadioHardwareConfig:
    model: str = "SiK Telemetry Radio"
    frequency_mhz: int = 433
    tx_power_mw: int = 100
    serial_port: str = "COM3"
    linux_serial_port: str = "/dev/ttyUSB0"
    baud: int = 57600
    air_data_rate_kbps: int = 64
    link_timeout_seconds: float = 2.5
    reconnect_interval_seconds: float = 1.0
    cmd_ack_timeout_seconds: float = 1.5
    allow_video_over_rf: bool = False


@dataclass
class OptionalSensorConfig:
    availability: str = "UNCONFIRMED"  # "UNCONFIRMED", "CONNECTED", "DISABLED"
    enabled: bool = False
    required: bool = False
    interface: str = "unconfirmed"
    device: str = ""
    driver: str = ""
    topic: str = ""
    notes: str = "Hardware availability unconfirmed"


@dataclass
class OptionalSensorsConfig:
    lidar: OptionalSensorConfig = field(
        default_factory=lambda: OptionalSensorConfig(
            availability="UNCONFIRMED",
            enabled=False,
            required=False,
            interface="unconfirmed",
            topic="/scan",
            notes="2D LiDAR availability unconfirmed; SLAM scan dependency is optional",
        )
    )
    rgb_camera: OptionalSensorConfig = field(
        default_factory=lambda: OptionalSensorConfig(
            availability="UNCONFIRMED",
            enabled=False,
            required=False,
            interface="unconfirmed",
            topic="/camera/image_raw",
            notes="RGB camera availability unconfirmed",
        )
    )
    stereo_camera: OptionalSensorConfig = field(
        default_factory=lambda: OptionalSensorConfig(
            availability="UNCONFIRMED",
            enabled=False,
            required=False,
            interface="unconfirmed",
            topic="/camera/depth/image_raw",
            notes="Stereo depth camera availability unconfirmed",
        )
    )
    optical_flow: OptionalSensorConfig = field(
        default_factory=lambda: OptionalSensorConfig(
            availability="UNCONFIRMED",
            enabled=False,
            required=False,
            interface="unconfirmed",
            topic="/mavros/px4flow/raw/optical_flow_rad",
            notes="Optical flow sensor availability unconfirmed",
        )
    )
    downward_rangefinder: OptionalSensorConfig = field(
        default_factory=lambda: OptionalSensorConfig(
            availability="UNCONFIRMED",
            enabled=False,
            required=False,
            interface="unconfirmed",
            topic="/mavros/rangefinder/rangefinder",
            notes="Downward rangefinder availability unconfirmed",
        )
    )


@dataclass
class HardwareBaselineConfig:
    compute: ComputeHardwareConfig = field(default_factory=ComputeHardwareConfig)
    thermal: ThermalHardwareConfig = field(default_factory=ThermalHardwareConfig)
    flight_controller: FlightControllerHardwareConfig = field(default_factory=FlightControllerHardwareConfig)
    power: PowerHardwareConfig = field(default_factory=PowerHardwareConfig)
    radio: RadioHardwareConfig = field(default_factory=RadioHardwareConfig)
    optional_sensors: OptionalSensorsConfig = field(default_factory=OptionalSensorsConfig)


@dataclass
class OperatingProfileConfig:
    name: str = "SIMULATION"
    allow_simulation_data: bool = True
    enable_sim_telemetry: bool = True
    enable_sim_map: bool = True
    enable_sim_video: bool = True
    enable_sim_radio: bool = True
    mavlink_connection: str = "udp:127.0.0.1:14550"
    video_source: str = "simulation"
    slam_mode: str = "SIMULATION"


@dataclass
class ProfilesConfig:
    simulation: OperatingProfileConfig = field(
        default_factory=lambda: OperatingProfileConfig(
            name="SIMULATION",
            allow_simulation_data=True,
            enable_sim_telemetry=True,
            enable_sim_map=True,
            enable_sim_video=True,
            enable_sim_radio=True,
            mavlink_connection="udp:127.0.0.1:14550",
            video_source="simulation",
            slam_mode="SIMULATION",
        )
    )
    hardware: OperatingProfileConfig = field(
        default_factory=lambda: OperatingProfileConfig(
            name="HARDWARE",
            allow_simulation_data=False,
            enable_sim_telemetry=False,
            enable_sim_map=False,
            enable_sim_video=False,
            enable_sim_radio=False,
            mavlink_connection="serial",
            video_source="hardware",
            slam_mode="REALTIME",
        )
    )


@dataclass
class ConfigValidationResult:
    valid: bool
    errors: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)


@dataclass
class ResourceMonitorConfig:
    enabled: bool = True
    poll_interval_sec: float = 2.0
    cpu_warning_pct: float = 80.0
    cpu_critical_pct: float = 95.0
    ram_warning_pct: float = 80.0
    ram_critical_pct: float = 92.0
    temp_warning_c: float = 75.0
    temp_critical_c: float = 82.0
    storage_warning_pct: float = 85.0
    storage_critical_pct: float = 95.0
    storage_path: str = "/"
    thermal_zone_path: str = "/sys/class/thermal/thermal_zone0/temp"


@dataclass
class ServerConfig:
    host: str = "127.0.0.1"
    port: int = 8080
    ws_path: str = "/ws"
    trusted_origins: List[str] = field(
        default_factory=lambda: [
            "http://127.0.0.1:8080",
            "http://localhost:8080",
        ]
    )
    allow_empty_origin: bool = True
    auth_token: str = ""
    max_ws_message_bytes: int = 65536
    ws_rate_limit_per_sec: int = 30
    allow_physical_commands: bool = False


@dataclass
class StorageConfig:
    db_path: str = "logs/nidar_missions.db"
    export_dir: str = "logs/exports"
    backup_dir: str = "logs/backups"
    telemetry_log_interval_sec: float = 0.5
    sqlite_wal_auto_checkpoint_writes: int = 250


@dataclass
class GCSConfig:
    general: GeneralConfig = field(default_factory=GeneralConfig)
    server: ServerConfig = field(default_factory=ServerConfig)
    communication: CommConfig = field(default_factory=CommConfig)
    map: MapConfig = field(default_factory=MapConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    video: VideoConfig = field(default_factory=VideoConfig)
    simulation: SimulationConfig = field(default_factory=SimulationConfig)
    hardware: HardwareBaselineConfig = field(default_factory=HardwareBaselineConfig)
    profiles: ProfilesConfig = field(default_factory=ProfilesConfig)
    resource_monitor: ResourceMonitorConfig = field(default_factory=ResourceMonitorConfig)
    storage: StorageConfig = field(default_factory=StorageConfig)
    competition: CompetitionConfig = field(default_factory=CompetitionConfig)

    @property
    def active_profile_name(self) -> str:
        mode = (self.general.mode or "SIMULATION").upper().strip()
        return mode if mode in VALID_PROFILES else "SIMULATION"

    @property
    def active_profile(self) -> OperatingProfileConfig:
        if self.active_profile_name == "HARDWARE":
            return self.profiles.hardware
        return self.profiles.simulation

    @property
    def is_hardware_mode(self) -> bool:
        return self.active_profile_name == "HARDWARE"

    @property
    def is_simulation_mode(self) -> bool:
        return self.active_profile_name == "SIMULATION"


def _build_optional_sensors(raw: Dict[str, Any]) -> OptionalSensorsConfig:
    defaults = OptionalSensorsConfig()
    kwargs = {}
    for key in UNCONFIRMED_SENSOR_KEYS:
        default_item = getattr(defaults, key)
        merged = {**asdict(default_item), **dict(raw.get(key, {}))}
        kwargs[key] = OptionalSensorConfig(**merged)
    return OptionalSensorsConfig(**kwargs)


def _build_hardware_config(raw: Dict[str, Any]) -> HardwareBaselineConfig:
    return HardwareBaselineConfig(
        compute=ComputeHardwareConfig(**raw.get("compute", {})),
        thermal=ThermalHardwareConfig(**raw.get("thermal", {})),
        flight_controller=FlightControllerHardwareConfig(**raw.get("flight_controller", {})),
        power=PowerHardwareConfig(**raw.get("power", {})),
        radio=RadioHardwareConfig(**raw.get("radio", {})),
        optional_sensors=_build_optional_sensors(raw.get("optional_sensors", {})),
    )


def _build_profiles_config(raw: Dict[str, Any]) -> ProfilesConfig:
    defaults = ProfilesConfig()
    sim_data = {**asdict(defaults.simulation), **dict(raw.get("simulation", {}))}
    hw_data = {**asdict(defaults.hardware), **dict(raw.get("hardware", {}))}
    return ProfilesConfig(
        simulation=OperatingProfileConfig(**sim_data),
        hardware=OperatingProfileConfig(**hw_data),
    )


class ConfigManager:
    """Manages loading, validating, profile enforcement, and saving the GCS configuration."""

    DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "config.json"

    def __init__(self, config_path: Optional[str] = None, profile_override: Optional[str] = None):
        self.config_path = Path(config_path) if config_path else self.DEFAULT_CONFIG_PATH
        self.raw_data: Dict[str, Any] = {}
        self.config: GCSConfig = self.load_config(profile_override=profile_override)

    def get(self, key: str, default: Any = None) -> Any:
        """Helper to get key from top-level raw config, or video section, or default."""
        if key in self.raw_data:
            return self.raw_data[key]
        if "video" in self.raw_data and isinstance(self.raw_data["video"], dict) and key in self.raw_data["video"]:
            return self.raw_data["video"][key]
        if hasattr(self.config.video, key):
            return getattr(self.config.video, key)
        return default

    def load_config(self, profile_override: Optional[str] = None) -> GCSConfig:
        """Loads configuration from JSON file or returns default if not found."""
        if not self.config_path.exists():
            default_cfg = GCSConfig()
            if profile_override:
                default_cfg.general.mode = profile_override.upper().strip()
            self.save_config(default_cfg)
            return default_cfg

        try:
            with open(self.config_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.raw_data = data

            # Sync top-level video_source into video section if present
            video_data = dict(data.get("video", {}))
            if "video_source" in data and "source" not in video_data:
                video_data["source"] = data["video_source"]
            for k in ["webcam_index", "webcam_width", "webcam_height", "yolo_model_path", "yolo_confidence", "rtsp_url"]:
                if k in data and k not in video_data:
                    video_data[k] = data[k]

            general_cfg = GeneralConfig(**data.get("general", {}))
            if profile_override:
                general_cfg.mode = profile_override.upper().strip()

            cfg = GCSConfig(
                general=general_cfg,
                server=ServerConfig(**data.get("server", {})),
                communication=CommConfig(**data.get("communication", {})),
                map=MapConfig(**data.get("map", {})),
                safety=SafetyConfig(**data.get("safety", {})),
                video=VideoConfig(**video_data),
                simulation=SimulationConfig(**data.get("simulation", {})),
                hardware=_build_hardware_config(data.get("hardware", {})),
                profiles=_build_profiles_config(data.get("profiles", {})),
                resource_monitor=ResourceMonitorConfig(**data.get("resource_monitor", {})),
                storage=StorageConfig(**data.get("storage", {})),
                competition=CompetitionConfig(**data.get("competition", {})),
            )
            return cfg
        except Exception as e:
            print(f"[ConfigManager] Warning: Error parsing config file ({e}). Using defaults.")
            cfg = GCSConfig()
            if profile_override:
                cfg.general.mode = profile_override.upper().strip()
            return cfg

    def validate_config(self, cfg: Optional[GCSConfig] = None) -> ConfigValidationResult:
        """
        Validates hardware baseline constraints, unconfirmed sensor flags,
        and strict isolation between SIMULATION and HARDWARE operating profiles.
        """
        c = cfg or self.config
        errors: List[str] = []
        warnings: List[str] = []

        # 1. Operating mode check
        mode = (c.general.mode or "").upper().strip()
        if mode not in VALID_PROFILES:
            errors.append(f"Invalid general.mode '{c.general.mode}'; must be one of {VALID_PROFILES}.")

        # 2. Hardware profile strict isolation checks
        hw_prof = c.profiles.hardware
        if hw_prof.allow_simulation_data:
            errors.append("profiles.hardware.allow_simulation_data must be False.")
        if hw_prof.enable_sim_telemetry or hw_prof.enable_sim_map or hw_prof.enable_sim_video or hw_prof.enable_sim_radio:
            errors.append("profiles.hardware cannot enable any sim_* data generators.")
        if hw_prof.slam_mode.upper() == "SIMULATION":
            errors.append("profiles.hardware.slam_mode cannot be 'SIMULATION'.")
        if hw_prof.video_source.lower() in ("simulation", "simulated"):
            errors.append("profiles.hardware.video_source cannot be 'simulation' or 'simulated'.")

        if mode == "HARDWARE":
            if c.video.source.lower() in ("simulation", "simulated"):
                warnings.append(
                    "video.source is set to simulation in config while mode=HARDWARE; "
                    "runtime will force simulation video off."
                )
            if str(getattr(c.simulation, "telemetry_source", "INTERNAL_SIMULATION")).upper().strip() == "EXTERNAL_SITL":
                errors.append("simulation.telemetry_source cannot be 'EXTERNAL_SITL' when general.mode is 'HARDWARE'.")
            if bool(getattr(c.simulation, "auxiliary_ros_mapping", False)):
                errors.append("simulation.auxiliary_ros_mapping cannot be True when general.mode is 'HARDWARE'.")

        sim_src = str(getattr(c.simulation, "telemetry_source", "INTERNAL_SIMULATION")).upper().strip()
        if sim_src not in VALID_SIM_TELEMETRY_SOURCES:
            errors.append(f"simulation.telemetry_source '{sim_src}' must be one of {VALID_SIM_TELEMETRY_SOURCES}.")
        sitl_ep = str(getattr(c.communication, "sitl_endpoint", "udpin:127.0.0.1:14550")).strip()
        if not sitl_ep or sitl_ep.upper().startswith("COM") or sitl_ep.startswith("/dev/tty") or sitl_ep.lower().startswith("serial"):
            errors.append(f"communication.sitl_endpoint '{sitl_ep}' cannot target a physical serial port.")
        import math as _math
        for f_name, f_val in (
            ("communication.sitl_origin_offset_x_m", getattr(c.communication, "sitl_origin_offset_x_m", 0.0)),
            ("communication.sitl_origin_offset_y_m", getattr(c.communication, "sitl_origin_offset_y_m", 0.0)),
            ("communication.sitl_yaw_offset_deg", getattr(c.communication, "sitl_yaw_offset_deg", 0.0)),
        ):
            if not _math.isfinite(float(f_val)):
                errors.append(f"{f_name} must be finite.")

        if int(getattr(c.storage, "sqlite_wal_auto_checkpoint_writes", 250)) <= 0:
            errors.append("storage.sqlite_wal_auto_checkpoint_writes must be > 0.")

        # 3. Compute & AI HAT+ baseline checks
        if c.hardware.compute.ram_gb < 8:
            errors.append(f"Compute RAM must be >= 8GB for RPi 5 8GB baseline (got {c.hardware.compute.ram_gb}GB).")
        if c.hardware.compute.npu_tops <= 0:
            errors.append("Compute NPU TOPS must be > 0 (Hailo-8L 13 TOPS).")

        # 4. MLX90640 32x24 thermal array checks
        if c.hardware.thermal.width != 32 or c.hardware.thermal.height != 24:
            errors.append(
                f"MLX90640 thermal array resolution must be 32x24 (got {c.hardware.thermal.width}x{c.hardware.thermal.height})."
            )
        if c.hardware.thermal.human_temp_min_c >= c.hardware.thermal.human_temp_max_c:
            errors.append("thermal.human_temp_min_c must be < thermal.human_temp_max_c.")

        # 5. Pixhawk 6C, PM02, T-Motor F55A Pro III & 6S 10000mAh LiPo checks
        pwr = c.hardware.power
        if pwr.battery_cells != 6:
            errors.append(f"Battery cell count must be 6 for 6S LiPo baseline (got {pwr.battery_cells}S).")
        if pwr.battery_capacity_mah <= 0:
            errors.append("power.battery_capacity_mah must be > 0.")
        if not (pwr.voltage_critical_v < pwr.voltage_warning_v < pwr.voltage_nominal_v <= pwr.voltage_full_v):
            errors.append(
                "Battery voltage thresholds must satisfy critical < warning < nominal <= full."
            )

        # 6. 433 MHz 100mW SiK telemetry radio checks
        radio = c.hardware.radio
        if radio.frequency_mhz != 433:
            errors.append(f"Radio frequency must be 433 MHz for SiK baseline (got {radio.frequency_mhz} MHz).")
        if radio.tx_power_mw <= 0 or radio.tx_power_mw > 100:
            errors.append(f"SiK radio tx_power_mw must be in (0, 100] mW (got {radio.tx_power_mw} mW).")
        if radio.baud <= 0:
            errors.append("radio.baud must be > 0.")

        # 7. Unconfirmed optional sensors check
        opt = c.hardware.optional_sensors
        for key in UNCONFIRMED_SENSOR_KEYS:
            sensor: OptionalSensorConfig = getattr(opt, key)
            avail = sensor.availability.upper().strip()
            if avail not in VALID_AVAILABILITY_STATES:
                errors.append(f"optional_sensors.{key}.availability '{sensor.availability}' invalid.")
            if avail == "UNCONFIRMED":
                if sensor.required:
                    errors.append(f"optional_sensors.{key} is UNCONFIRMED and cannot be marked required=True.")
                if sensor.enabled:
                    warnings.append(f"optional_sensors.{key} is UNCONFIRMED; runtime treats it as unverified.")
                else:
                    warnings.append(f"optional_sensors.{key} availability is UNCONFIRMED (disabled).")

        rm = c.resource_monitor
        if rm.poll_interval_sec <= 0:
            errors.append("resource_monitor.poll_interval_sec must be > 0.")
        if not (0 < rm.cpu_warning_pct < rm.cpu_critical_pct <= 100):
            errors.append("resource_monitor CPU thresholds must satisfy 0 < warning < critical <= 100.")
        if not (0 < rm.ram_warning_pct < rm.ram_critical_pct <= 100):
            errors.append("resource_monitor RAM thresholds must satisfy 0 < warning < critical <= 100.")
        if not (0 < rm.temp_warning_c < rm.temp_critical_c <= 125):
            errors.append("resource_monitor temperature thresholds must satisfy 0 < warning < critical <= 125.")
        if not (0 < rm.storage_warning_pct < rm.storage_critical_pct <= 100):
            errors.append("resource_monitor storage thresholds must satisfy 0 < warning < critical <= 100.")
        if not (1 <= int(c.server.port) <= 65535):
            errors.append(f"server.port must be in 1..65535 (got {c.server.port}).")
        if not str(c.server.ws_path).startswith("/"):
            errors.append(f"server.ws_path must start with '/' (got {c.server.ws_path}).")
        if int(c.server.max_ws_message_bytes) < 1024:
            errors.append("server.max_ws_message_bytes must be >= 1024.")
        if int(c.server.ws_rate_limit_per_sec) < 1:
            errors.append("server.ws_rate_limit_per_sec must be >= 1.")
        if float(c.storage.telemetry_log_interval_sec) < 0:
            errors.append("storage.telemetry_log_interval_sec must be >= 0.")
        if not str(c.storage.db_path).strip():
            errors.append("storage.db_path cannot be empty.")
        if not (1 <= int(c.map.max_draft_waypoints) <= 200):
            errors.append("map.max_draft_waypoints must be in 1..200.")
        if float(c.safety.battery_critical_percent) >= float(c.safety.battery_warning_percent):
            errors.append("safety.battery_critical_percent must be < safety.battery_warning_percent.")

        comp = c.competition
        if str(comp.operation_mode or "").upper().strip() not in VALID_COMPETITION_MODES:
            errors.append(f"competition.operation_mode '{comp.operation_mode}' must be one of {VALID_COMPETITION_MODES}.")
        if float(c.map.grid_width_meters) <= 0 or float(c.map.grid_height_meters) <= 0:
            errors.append("map.grid_width_meters and map.grid_height_meters must be > 0.")
        if float(c.map.cell_size_meters) <= 0:
            errors.append("map.cell_size_meters must be > 0.")
        elif float(c.map.cell_size_meters) > min(float(c.map.grid_width_meters), float(c.map.grid_height_meters)):
            errors.append("map.cell_size_meters cannot exceed configured arena width or height.")
        if float(c.map.grid_width_meters) > float(comp.max_arena_width_m) or float(c.map.grid_height_meters) > float(comp.max_arena_height_m):
            warnings.append(
                f"Configured arena ({c.map.grid_width_meters}m x {c.map.grid_height_meters}m) exceeds AirMouse v2.2 limit ({comp.max_arena_width_m}m x {comp.max_arena_height_m}m)."
            )
        if int(comp.max_survivor_targets) < 1 or int(comp.max_survivor_targets) > 6:
            errors.append(f"competition.max_survivor_targets must be in 1..6 (got {comp.max_survivor_targets}).")
        if int(comp.setup_duration_seconds) <= 0 or int(comp.max_flight_duration_seconds) <= 0:
            errors.append("Competition setup and flight durations must be positive.")
        if float(comp.max_auw_kg) <= 0 or float(comp.max_auw_kg) > 10.0:
            errors.append(f"competition.max_auw_kg must not exceed Rulebook 10.0 kg limit (got {comp.max_auw_kg}).")
        if comp.measured_auw_kg is not None and float(comp.measured_auw_kg) > float(comp.max_auw_kg):
            errors.append(f"Measured drone AUW {comp.measured_auw_kg} kg exceeds max {comp.max_auw_kg} kg.")

        return ConfigValidationResult(valid=(len(errors) == 0), errors=errors, warnings=warnings)

    def validate_or_raise(self, cfg: Optional[GCSConfig] = None) -> ConfigValidationResult:
        """Validates configuration and raises ValueError if invalid."""
        res = self.validate_config(cfg)
        if not res.valid:
            raise ValueError("Invalid NIDAR configuration: " + "; ".join(res.errors))
        return res

    def save_config(self, cfg: Optional[GCSConfig] = None) -> bool:
        """Saves current configuration to JSON file."""
        if cfg:
            self.config = cfg

        try:
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            data = {
                "general": asdict(self.config.general),
                "server": asdict(self.config.server),
                "communication": asdict(self.config.communication),
                "map": asdict(self.config.map),
                "safety": asdict(self.config.safety),
                "video": asdict(self.config.video),
                "simulation": asdict(self.config.simulation),
                "hardware": asdict(self.config.hardware),
                "profiles": asdict(self.config.profiles),
                "resource_monitor": asdict(self.config.resource_monitor),
                "storage": asdict(self.config.storage),
                "competition": asdict(self.config.competition),
            }
            with open(self.config_path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
            return True
        except Exception as e:
            print(f"[ConfigManager] Error saving config: {e}")
            return False
