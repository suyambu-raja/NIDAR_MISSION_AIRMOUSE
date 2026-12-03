#!/usr/bin/env python3
"""
mlx90640_thermal.py — NIDAR AirMouse MLX90640 (32x24) Thermal Detection Module
==============================================================================
Replaces legacy FLIR Lepton assumptions with configurable MLX90640 support:
  1. MLX90640I2CProvider       — Configurable Linux I2C interface (bus/addr/Hz)
  2. SimulatedMLX90640Provider — Deterministic & noisy synthetic 32x24 matrices
  3. MLX90640Processor         — Invalid-pixel repair, noise filtering, adaptive
                                 background estimation, 8-connected components,
                                 multi-frame candidate persistence & uncertainty
  4. generate_thermal_heatmap  — Upscaled pseudocolor heatmap with annotations

Safety / Accuracy Policy:
  - A thermal blob alone NEVER confirms a human survivor (`confirmed_human=False`).
  - Physical MLX90640 calibration/accuracy remains unverified (`sensor_verified=False`)
    until validated on real hardware.
  - Legacy FLIR-trained YOLO11n models are NOT assumed compatible with 32x24 grids.
"""

from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

try:
    import cv2
    CV2_AVAILABLE = True
except ImportError:
    cv2 = None
    CV2_AVAILABLE = False

try:
    import board  # type: ignore
    import busio  # type: ignore
    import adafruit_mlx90640  # type: ignore
    ADAFRUIT_MLX90640_AVAILABLE = True
except Exception:
    board = None
    busio = None
    adafruit_mlx90640 = None
    ADAFRUIT_MLX90640_AVAILABLE = False


VALID_REFRESH_RATES_HZ = (0.5, 1, 2, 4, 8, 16, 32, 64)


def parse_i2c_address(addr: Union[int, str]) -> int:
    """Parses I2C 7-bit address from int or hex/decimal string (e.g. '0x33')."""
    if isinstance(addr, str):
        val = int(addr.strip(), 0)
    else:
        val = int(addr)
    if not (0x08 <= val <= 0x77):
        raise ValueError(f"MLX90640 I2C address out of valid 7-bit range (0x08..0x77): {hex(val)}")
    return val


@dataclass
class ThermalConfig:
    """Configuration for MLX90640 sensor interface and candidate detector."""
    model: str = "MLX90640"
    i2c_bus: int = 1
    i2c_address: Union[int, str] = "0x33"
    width: int = 32
    height: int = 24
    refresh_rate_hz: float = 8.0
    emissivity: float = 0.95
    human_temp_min_c: float = 32.0
    human_temp_max_c: float = 42.0
    valid_temp_min_c: float = -40.0
    valid_temp_max_c: float = 300.0
    spatial_filter: str = "median3"       # "median3", "gaussian3", or "none"
    temporal_alpha: float = 0.45          # 1.0 disables temporal blending
    bg_alpha: float = 0.08                # Adaptive background EMA rate
    delta_temp_thresh_c: float = 3.5      # Foreground excess over adaptive background
    candidate_temp_margin_c: float = 1.5  # Lower margin below human_temp_min_c
    min_area_px: int = 2
    max_area_px: int = 220
    persistence_frames: int = 3
    max_age_frames: int = 2
    match_radius_px: float = 3.5
    max_invalid_ratio: float = 0.30
    base_uncertainty: float = 0.45        # Low-resolution 32x24 inherent uncertainty
    reference_image_size: Tuple[int, int] = (640, 480)
    heatmap_size: Tuple[int, int] = (320, 240)

    def address_int(self) -> int:
        return parse_i2c_address(self.i2c_address)

    def address_hex(self) -> str:
        return f"0x{self.address_int():02X}".lower()


@dataclass
class ThermalFrame:
    """Timestamped 24x32 MLX90640 temperature matrix in degrees Celsius."""
    temperature_c: np.ndarray
    timestamp_sec: float
    sequence_id: int
    invalid_pixel_count: int = 0
    invalid_mask: Optional[np.ndarray] = None
    is_simulated: bool = False
    sensor_verified: bool = False


@dataclass
class ThermalCandidate:
    """Heat-signature candidate extracted from MLX90640 matrix with uncertainty."""
    candidate_id: int
    bbox: List[float]                # [x_min, y_min, width, height] in 32x24 grid pixels
    bbox_ref: List[float]            # [x_min, y_min, width, height] scaled to reference_image_size
    centroid_rc: Tuple[float, float]
    area_px: int
    peak_temp_c: float
    mean_temp_c: float
    background_temp_c: float
    delta_temp_c: float
    confidence: float                # Candidate heat likelihood (0..1), uncertainty-attenuated
    uncertainty: float               # Explicit epistemic/sensor uncertainty (0..1)
    persistence_frames: int
    is_persistent: bool
    in_human_temp_band: bool
    confirmed_human: bool = False    # Never True from temperature alone
    classification: str = "heat_candidate"
    sensor_model: str = "MLX90640"
    sensor_verified: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "candidate_id": self.candidate_id,
            "bbox": [round(float(v), 2) for v in self.bbox],
            "bbox_ref": [round(float(v), 2) for v in self.bbox_ref],
            "centroid_rc": [round(float(self.centroid_rc[0]), 2), round(float(self.centroid_rc[1]), 2)],
            "area_px": int(self.area_px),
            "peak_temp_c": round(float(self.peak_temp_c), 2),
            "mean_temp_c": round(float(self.mean_temp_c), 2),
            "background_temp_c": round(float(self.background_temp_c), 2),
            "delta_temp_c": round(float(self.delta_temp_c), 2),
            "confidence": round(float(self.confidence), 4),
            "uncertainty": round(float(self.uncertainty), 4),
            "persistence_frames": int(self.persistence_frames),
            "is_persistent": bool(self.is_persistent),
            "in_human_temp_band": bool(self.in_human_temp_band),
            "confirmed_human": False,
            "classification": self.classification,
            "sensor_model": self.sensor_model,
            "sensor_verified": bool(self.sensor_verified),
        }


@dataclass
class ThermalHealth:
    """Health & connectivity status of MLX90640 sensor or simulator."""
    sensor_model: str = "MLX90640"
    provider_type: str = "disconnected"  # "i2c", "simulated", "disconnected"
    connected: bool = False
    healthy: bool = False
    sensor_verified: bool = False
    i2c_bus: int = 1
    i2c_address: str = "0x33"
    refresh_rate_hz: float = 8.0
    frame_count: int = 0
    error_count: int = 0
    invalid_pixel_ratio: float = 0.0
    ambient_temp_c: float = 0.0
    min_temp_c: float = 0.0
    max_temp_c: float = 0.0
    last_frame_timestamp: float = 0.0
    last_error: Optional[str] = None
    driver_available: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "sensor_model": self.sensor_model,
            "provider_type": self.provider_type,
            "connected": self.connected,
            "healthy": self.healthy,
            "sensor_verified": self.sensor_verified,
            "i2c_bus": self.i2c_bus,
            "i2c_address": self.i2c_address,
            "refresh_rate_hz": self.refresh_rate_hz,
            "frame_count": self.frame_count,
            "error_count": self.error_count,
            "invalid_pixel_ratio": round(self.invalid_pixel_ratio, 4),
            "ambient_temp_c": round(self.ambient_temp_c, 2),
            "min_temp_c": round(self.min_temp_c, 2),
            "max_temp_c": round(self.max_temp_c, 2),
            "last_frame_timestamp": self.last_frame_timestamp,
            "last_error": self.last_error,
            "driver_available": self.driver_available,
        }


@dataclass
class ThermalProcessResult:
    """Complete output of processing a single MLX90640 matrix."""
    cleaned_temp_c: np.ndarray
    filtered_temp_c: np.ndarray
    background_map_c: np.ndarray
    foreground_mask: np.ndarray
    background_temp_c: float
    min_temp_c: float
    max_temp_c: float
    invalid_pixel_count: int
    invalid_pixel_ratio: float
    degraded: bool
    timestamp_sec: float
    candidates: List[ThermalCandidate] = field(default_factory=list)


class BaseThermalProvider(ABC):
    """Abstract sensor interface shared by MLX90640 I2C hardware & simulator."""

    @abstractmethod
    def read_frame(self) -> Optional[ThermalFrame]:
        """Reads a 24x32 timestamped Celsius matrix or returns None on fault."""

    @abstractmethod
    def get_health(self) -> ThermalHealth:
        """Returns sensor connectivity, error counters, and thermal stats."""

    def close(self) -> None:
        """Releases any open I2C handles."""


class MLX90640I2CProvider(BaseThermalProvider):
    """
    Configurable Raspberry Pi / Linux I2C interface for MLX90640 (32x24).
    Supports dependency injection (`driver_factory`) for deterministic tests
    without requiring physical I2C hardware or Raspberry Pi drivers on dev PCs.
    """

    def __init__(
        self,
        config: Optional[ThermalConfig] = None,
        driver_factory: Optional[Callable[[ThermalConfig], Any]] = None,
    ) -> None:
        self.config = config or ThermalConfig()
        self._addr_int = self.config.address_int()
        self._driver_factory = driver_factory
        self._mlx = None
        self._i2c = None
        self._connected = False
        self._sequence = 0
        self._error_count = 0
        self._last_error: Optional[str] = None
        self._last_timestamp = 0.0
        self._last_invalid_ratio = 0.0
        self._last_stats = (0.0, 0.0, 0.0)
        self._driver_available = bool(ADAFRUIT_MLX90640_AVAILABLE or driver_factory is not None)
        self._connect()

    def _connect(self) -> None:
        self._connected = False
        if self._driver_factory is not None:
            try:
                self._mlx = self._driver_factory(self.config)
                self._connected = self._mlx is not None
                if not self._connected:
                    self._last_error = "MLX90640 driver factory returned None"
                else:
                    self._last_error = None
            except Exception as exc:
                self._error_count += 1
                self._last_error = f"MLX90640 I2C initialization failed: {exc}"
            return

        dev_node = Path(f"/dev/i2c-{self.config.i2c_bus}")
        if not ADAFRUIT_MLX90640_AVAILABLE:
            self._last_error = (
                "adafruit_mlx90640 / board / busio not installed; "
                f"MLX90640 disconnected on I2C bus {self.config.i2c_bus} ({self.config.address_hex()})"
            )
            return

        if not dev_node.exists():
            self._last_error = (
                f"I2C bus device {dev_node} not found; MLX90640 hardware disconnected"
            )
            return

        try:
            try:
                from adafruit_extended_bus import ExtendedI2C  # type: ignore
                self._i2c = ExtendedI2C(self.config.i2c_bus)
            except Exception:
                self._i2c = busio.I2C(board.SCL, board.SDA, frequency=800000)

            self._mlx = adafruit_mlx90640.MLX90640(self._i2c, address=self._addr_int)
            rate_enum = self._resolve_refresh_rate_enum(self.config.refresh_rate_hz)
            if rate_enum is not None:
                self._mlx.refresh_rate = rate_enum
            self._connected = True
            self._last_error = None
        except Exception as exc:
            self._error_count += 1
            self._connected = False
            self._mlx = None
            self._last_error = (
                f"Failed to open MLX90640 on bus {self.config.i2c_bus} "
                f"address {self.config.address_hex()}: {exc}"
            )

    @staticmethod
    def _resolve_refresh_rate_enum(hz: float) -> Any:
        if adafruit_mlx90640 is None:
            return None
        mapping = {
            0.5: "REFRESH_0_5_HZ",
            1: "REFRESH_1_HZ",
            2: "REFRESH_2_HZ",
            4: "REFRESH_4_HZ",
            8: "REFRESH_8_HZ",
            16: "REFRESH_16_HZ",
            32: "REFRESH_32_HZ",
            64: "REFRESH_64_HZ",
        }
        closest = min(mapping.keys(), key=lambda k: abs(k - float(hz)))
        return getattr(adafruit_mlx90640.RefreshRate, mapping[closest], None)

    def read_frame(self) -> Optional[ThermalFrame]:
        if not self._connected or self._mlx is None:
            return None

        buf = np.zeros(self.config.height * self.config.width, dtype=np.float32)
        try:
            frame_list = [0.0] * (self.config.height * self.config.width)
            self._mlx.getFrame(frame_list)
            buf = np.asarray(frame_list, dtype=np.float32)
            if buf.size != self.config.height * self.config.width:
                raise ValueError(
                    f"Expected {self.config.height * self.config.width} pixels, got {buf.size}"
                )
            matrix = buf.reshape((self.config.height, self.config.width))
        except Exception as exc:
            self._error_count += 1
            self._last_error = f"MLX90640 frame read error: {exc}"
            return None

        self._sequence += 1
        ts = time.time()
        self._last_timestamp = ts

        invalid_mask = (
            ~np.isfinite(matrix)
            | (matrix < self.config.valid_temp_min_c)
            | (matrix > self.config.valid_temp_max_c)
        )
        invalid_count = int(np.sum(invalid_mask))
        self._last_invalid_ratio = invalid_count / float(matrix.size)

        valid_vals = matrix[~invalid_mask]
        if valid_vals.size > 0:
            self._last_stats = (
                float(np.median(valid_vals)),
                float(np.min(valid_vals)),
                float(np.max(valid_vals)),
            )

        return ThermalFrame(
            temperature_c=matrix,
            timestamp_sec=ts,
            sequence_id=self._sequence,
            invalid_pixel_count=invalid_count,
            invalid_mask=invalid_mask,
            is_simulated=False,
            sensor_verified=False,  # Physical MLX90640 remains unverified until field calibration
        )

    def get_health(self) -> ThermalHealth:
        healthy = bool(
            self._connected
            and self._last_error is None
            and self._last_invalid_ratio <= self.config.max_invalid_ratio
        )
        return ThermalHealth(
            sensor_model="MLX90640",
            provider_type="i2c" if self._connected else "disconnected",
            connected=self._connected,
            healthy=healthy,
            sensor_verified=False,
            i2c_bus=self.config.i2c_bus,
            i2c_address=self.config.address_hex(),
            refresh_rate_hz=self.config.refresh_rate_hz,
            frame_count=self._sequence,
            error_count=self._error_count,
            invalid_pixel_ratio=self._last_invalid_ratio,
            ambient_temp_c=self._last_stats[0],
            min_temp_c=self._last_stats[1],
            max_temp_c=self._last_stats[2],
            last_frame_timestamp=self._last_timestamp,
            last_error=self._last_error,
            driver_available=self._driver_available,
        )

    def close(self) -> None:
        if self._i2c is not None and hasattr(self._i2c, "deinit"):
            try:
                self._i2c.deinit()
            except Exception:
                pass
        self._i2c = None
        self._mlx = None
        self._connected = False


def generate_synthetic_thermal_matrix(
    height: int = 24,
    width: int = 32,
    ambient_c: float = 23.0,
    noise_std_c: float = 0.25,
    gradient_c: float = 1.2,
    human_signatures: Optional[Sequence[Dict[str, float]]] = None,
    warm_objects: Optional[Sequence[Dict[str, float]]] = None,
    invalid_pixels: Optional[Sequence[Tuple[int, int, float]]] = None,
    seed: Optional[int] = None,
) -> np.ndarray:
    """
    Generates a synthetic MLX90640 24x32 Celsius temperature matrix containing:
      - smooth ambient background + sensor noise
      - human-temperature heat signatures (e.g. ~35-38 C compact blob)
      - non-human warm distractors (e.g. >45 C pipe/motor or broad warm spot)
      - optional invalid/corrupted pixels (NaN, Inf, -999, +999)
    """
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:height, 0:width]

    # Ambient room temperature with slight spatial drift and thermal noise
    grad = gradient_c * ((xx / max(1.0, width - 1.0)) - 0.5)
    matrix = np.full((height, width), ambient_c, dtype=np.float32) + grad.astype(np.float32)
    if noise_std_c > 0:
        matrix += rng.normal(0.0, noise_std_c, size=(height, width)).astype(np.float32)

    def _paint_gaussian_blob(center_r: float, center_c: float, rad_r: float, rad_c: float, peak_c: float) -> None:
        dist_sq = ((yy - center_r) / max(0.5, rad_r)) ** 2 + ((xx - center_c) / max(0.5, rad_c)) ** 2
        weights = np.exp(-0.5 * dist_sq)
        blob = ambient_c + (peak_c - ambient_c) * weights
        np.maximum(matrix, blob.astype(np.float32), out=matrix)

    if warm_objects:
        for obj in warm_objects:
            _paint_gaussian_blob(
                center_r=float(obj.get("row", height * 0.25)),
                center_c=float(obj.get("col", width * 0.25)),
                rad_r=float(obj.get("rad_r", 1.2)),
                rad_c=float(obj.get("rad_c", 1.2)),
                peak_c=float(obj.get("temp_c", 54.0)),
            )

    if human_signatures:
        for sig in human_signatures:
            _paint_gaussian_blob(
                center_r=float(sig.get("row", height * 0.55)),
                center_c=float(sig.get("col", width * 0.55)),
                rad_r=float(sig.get("rad_r", 1.4)),
                rad_c=float(sig.get("rad_c", 1.4)),
                peak_c=float(sig.get("temp_c", 36.6)),
            )

    if invalid_pixels:
        for r, c, val in invalid_pixels:
            if 0 <= r < height and 0 <= c < width:
                matrix[r, c] = np.float32(val)

    return matrix.astype(np.float32)


class SimulatedMLX90640Provider(BaseThermalProvider):
    """
    Simulated MLX90640 32x24 sensor provider for offline development and tests.
    Produces moving human-range heat signatures, non-human hot distractors,
    sensor readout noise, and occasional invalid pixels.
    """

    def __init__(
        self,
        config: Optional[ThermalConfig] = None,
        seed: int = 42,
        include_warm_distractor: bool = True,
        include_human_candidate: bool = True,
        noise_std_c: float = 0.25,
    ) -> None:
        self.config = config or ThermalConfig()
        self.seed = seed
        self.include_warm_distractor = include_warm_distractor
        self.include_human_candidate = include_human_candidate
        self.noise_std_c = noise_std_c
        self._sequence = 0
        self._last_timestamp = 0.0
        self._last_stats = (23.0, 22.0, 37.0)
        self._last_invalid_ratio = 0.0

    def read_frame(self) -> ThermalFrame:
        idx = self._sequence
        self._sequence += 1
        ts = time.time()
        self._last_timestamp = ts

        humans = []
        if self.include_human_candidate:
            col = 14.0 + 3.0 * math.sin(idx * 0.20)
            row = 12.0 + 1.5 * math.cos(idx * 0.15)
            humans.append({"row": row, "col": col, "rad_r": 1.5, "rad_c": 1.6, "temp_c": 36.8})

        warm_objs = []
        if self.include_warm_distractor:
            warm_objs.append({"row": 5.0, "col": 6.0, "rad_r": 1.1, "rad_c": 1.1, "temp_c": 56.0})

        invalid = [(0, 0, float("nan"))] if (idx % 5 == 0) else []
        matrix = generate_synthetic_thermal_matrix(
            height=self.config.height,
            width=self.config.width,
            ambient_c=23.5,
            noise_std_c=self.noise_std_c,
            human_signatures=humans,
            warm_objects=warm_objs,
            invalid_pixels=invalid,
            seed=self.seed + idx,
        )

        invalid_mask = ~np.isfinite(matrix)
        invalid_count = int(np.sum(invalid_mask))
        self._last_invalid_ratio = invalid_count / float(matrix.size)
        valid_vals = matrix[~invalid_mask]
        if valid_vals.size > 0:
            self._last_stats = (
                float(np.median(valid_vals)),
                float(np.min(valid_vals)),
                float(np.max(valid_vals)),
            )

        return ThermalFrame(
            temperature_c=matrix,
            timestamp_sec=ts,
            sequence_id=self._sequence,
            invalid_pixel_count=invalid_count,
            invalid_mask=invalid_mask,
            is_simulated=True,
            sensor_verified=False,
        )

    def get_health(self) -> ThermalHealth:
        return ThermalHealth(
            sensor_model="MLX90640",
            provider_type="simulated",
            connected=True,
            healthy=True,
            sensor_verified=False,
            i2c_bus=self.config.i2c_bus,
            i2c_address=self.config.address_hex(),
            refresh_rate_hz=self.config.refresh_rate_hz,
            frame_count=self._sequence,
            error_count=0,
            invalid_pixel_ratio=self._last_invalid_ratio,
            ambient_temp_c=self._last_stats[0],
            min_temp_c=self._last_stats[1],
            max_temp_c=self._last_stats[2],
            last_frame_timestamp=self._last_timestamp,
            last_error=None,
            driver_available=False,
        )


@dataclass
class _TrackedHeatBlob:
    track_id: int
    centroid_rc: Tuple[float, float]
    persistence_frames: int
    last_frame_idx: int


class MLX90640Processor:
    """
    Processes 24x32 MLX90640 Celsius matrices into multi-frame heat candidates
    with explicit uncertainty, never self-confirming humans by temperature alone.
    """

    def __init__(self, config: Optional[ThermalConfig] = None) -> None:
        self.config = config or ThermalConfig()
        self._ema_temp: Optional[np.ndarray] = None
        self._bg_map: Optional[np.ndarray] = None
        self._frame_idx = 0
        self._next_candidate_id = 1
        self._tracks: List[_TrackedHeatBlob] = []

    def reset(self) -> None:
        self._ema_temp = None
        self._bg_map = None
        self._frame_idx = 0
        self._next_candidate_id = 1
        self._tracks.clear()

    def handle_invalid_pixels(self, matrix: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
        """Replaces NaN, Inf, and out-of-range pixels via 3x3 valid-neighbor median."""
        arr = np.array(matrix, dtype=np.float32, copy=True)
        invalid_mask = (
            ~np.isfinite(arr)
            | (arr < self.config.valid_temp_min_c)
            | (arr > self.config.valid_temp_max_c)
        )
        invalid_count = int(np.sum(invalid_mask))
        if invalid_count == 0:
            return arr, invalid_mask, 0

        valid_vals = arr[~invalid_mask]
        global_fallback = float(np.median(valid_vals)) if valid_vals.size > 0 else 24.0
        h, w = arr.shape
        bad_coords = np.argwhere(invalid_mask)
        for r, c in bad_coords:
            r0, r1 = max(0, r - 1), min(h, r + 2)
            c0, c1 = max(0, c - 1), min(w, c + 2)
            patch = arr[r0:r1, c0:c1]
            patch_mask = ~invalid_mask[r0:r1, c0:c1]
            patch_valid = patch[patch_mask]
            arr[r, c] = float(np.median(patch_valid)) if patch_valid.size > 0 else global_fallback
        return arr, invalid_mask, invalid_count

    def filter_thermal_noise(self, matrix: np.ndarray) -> np.ndarray:
        """Applies spatial salt-and-pepper / Gaussian noise filtering + temporal EMA."""
        mode = (self.config.spatial_filter or "median3").lower()
        h, w = matrix.shape

        if mode == "median3":
            if CV2_AVAILABLE and cv2 is not None:
                spatial = cv2.medianBlur(matrix.astype(np.float32), 3)
            else:
                padded = np.pad(matrix, 1, mode="edge")
                windows = np.stack([
                    padded[dr:dr + h, dc:dc + w]
                    for dr in range(3)
                    for dc in range(3)
                ], axis=0)
                spatial = np.median(windows, axis=0).astype(np.float32)
        elif mode == "gaussian3":
            if CV2_AVAILABLE and cv2 is not None:
                spatial = cv2.GaussianBlur(matrix.astype(np.float32), (3, 3), 0.8)
            else:
                padded = np.pad(matrix, 1, mode="edge")
                spatial = (
                    4 * padded[1:h + 1, 1:w + 1]
                    + 2 * (padded[0:h, 1:w + 1] + padded[2:h + 2, 1:w + 1] + padded[1:h + 1, 0:w] + padded[1:h + 1, 2:w + 2])
                    + padded[0:h, 0:w] + padded[0:h, 2:w + 2] + padded[2:h + 2, 0:w] + padded[2:h + 2, 2:w + 2]
                ) / 16.0
                spatial = spatial.astype(np.float32)
        else:
            spatial = matrix.astype(np.float32)

        alpha = max(0.05, min(1.0, float(self.config.temporal_alpha)))
        if self._ema_temp is None or self._ema_temp.shape != spatial.shape or alpha >= 1.0:
            self._ema_temp = spatial.copy()
        else:
            self._ema_temp = (alpha * spatial + (1.0 - alpha) * self._ema_temp).astype(np.float32)
        return self._ema_temp.copy()

    def update_adaptive_background(self, filtered: np.ndarray) -> Tuple[np.ndarray, float]:
        """
        Maintains adaptive background temperature estimation using foreground masking
        and lower-percentile spatial baseline so persistent targets do not vanish quickly.
        """
        scene_baseline = float(np.percentile(filtered, 35))
        if self._bg_map is None or self._bg_map.shape != filtered.shape:
            # Initialize per-pixel background conservatively at smoothed baseline
            self._bg_map = np.minimum(filtered, scene_baseline + 1.5).astype(np.float32)
            return self._bg_map.copy(), scene_baseline

        fg_candidate = (filtered - self._bg_map) >= self.config.delta_temp_thresh_c
        bg_alpha = max(0.01, min(0.5, float(self.config.bg_alpha)))
        updated = self._bg_map.copy()
        bg_pixels = ~fg_candidate
        updated[bg_pixels] = (
            bg_alpha * filtered[bg_pixels] + (1.0 - bg_alpha) * self._bg_map[bg_pixels]
        )
        self._bg_map = updated.astype(np.float32)
        return self._bg_map.copy(), float(np.median(self._bg_map))

    def _connected_components(self, mask: np.ndarray) -> List[Dict[str, Any]]:
        """Extracts 8-connected components using OpenCV or pure-NumPy BFS fallback."""
        h, w = mask.shape
        components: List[Dict[str, Any]] = []

        if CV2_AVAILABLE and cv2 is not None:
            num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(
                mask.astype(np.uint8), connectivity=8
            )
            for lbl in range(1, num_labels):
                x, y, bw, bh, area = [int(v) for v in stats[lbl]]
                cx, cy = float(centroids[lbl][0]), float(centroids[lbl][1])
                comp_mask = labels == lbl
                components.append({
                    "bbox": [float(x), float(y), float(bw), float(bh)],
                    "area": area,
                    "centroid_rc": (cy, cx),
                    "mask": comp_mask,
                })
            return components

        visited = np.zeros((h, w), dtype=bool)
        for r in range(h):
            for c in range(w):
                if not mask[r, c] or visited[r, c]:
                    continue
                q = deque([(r, c)])
                visited[r, c] = True
                pixels: List[Tuple[int, int]] = []
                while q:
                    cr, cc = q.popleft()
                    pixels.append((cr, cc))
                    for nr in range(max(0, cr - 1), min(h, cr + 2)):
                        for nc in range(max(0, cc - 1), min(w, cc + 2)):
                            if mask[nr, nc] and not visited[nr, nc]:
                                visited[nr, nc] = True
                                q.append((nr, nc))
                rows = [p[0] for p in pixels]
                cols = [p[1] for p in pixels]
                r_min, r_max = min(rows), max(rows)
                c_min, c_max = min(cols), max(cols)
                comp_mask = np.zeros((h, w), dtype=bool)
                comp_mask[rows, cols] = True
                components.append({
                    "bbox": [float(c_min), float(r_min), float(c_max - c_min + 1), float(r_max - r_min + 1)],
                    "area": len(pixels),
                    "centroid_rc": (float(sum(rows)) / len(pixels), float(sum(cols)) / len(pixels)),
                    "mask": comp_mask,
                })
        return components

    def _associate_persistence(self, centroid_rc: Tuple[float, float]) -> Tuple[int, int]:
        best_track: Optional[_TrackedHeatBlob] = None
        best_dist = float("inf")
        for trk in self._tracks:
            if self._frame_idx - trk.last_frame_idx > self.config.max_age_frames + 1:
                continue
            dist = math.hypot(centroid_rc[0] - trk.centroid_rc[0], centroid_rc[1] - trk.centroid_rc[1])
            if dist <= self.config.match_radius_px and dist < best_dist:
                best_dist = dist
                best_track = trk

        if best_track is not None:
            best_track.centroid_rc = centroid_rc
            best_track.persistence_frames += 1
            best_track.last_frame_idx = self._frame_idx
            return best_track.track_id, best_track.persistence_frames

        new_track = _TrackedHeatBlob(
            track_id=self._next_candidate_id,
            centroid_rc=centroid_rc,
            persistence_frames=1,
            last_frame_idx=self._frame_idx,
        )
        self._next_candidate_id += 1
        self._tracks.append(new_track)
        return new_track.track_id, new_track.persistence_frames

    def process_frame(self, frame_or_matrix: Union[ThermalFrame, np.ndarray], timestamp_sec: Optional[float] = None) -> ThermalProcessResult:
        if isinstance(frame_or_matrix, ThermalFrame):
            raw_matrix = frame_or_matrix.temperature_c
            ts = frame_or_matrix.timestamp_sec
            sensor_verified = frame_or_matrix.sensor_verified
        else:
            raw_matrix = np.asarray(frame_or_matrix, dtype=np.float32)
            ts = float(timestamp_sec if timestamp_sec is not None else time.time())
            sensor_verified = False

        if raw_matrix.shape != (self.config.height, self.config.width):
            raise ValueError(
                f"Expected MLX90640 shape ({self.config.height}, {self.config.width}), got {raw_matrix.shape}"
            )

        self._frame_idx += 1
        cleaned, _, invalid_count = self.handle_invalid_pixels(raw_matrix)
        invalid_ratio = invalid_count / float(cleaned.size)
        degraded = invalid_ratio > self.config.max_invalid_ratio

        filtered = self.filter_thermal_noise(cleaned)
        bg_map, bg_scalar = self.update_adaptive_background(filtered)

        # Hot-spot foreground detection: significant thermal contrast + above plausible warm floor
        floor_c = self.config.human_temp_min_c - self.config.candidate_temp_margin_c
        fg_mask = ((filtered - bg_map) >= self.config.delta_temp_thresh_c) & (filtered >= floor_c)

        components = self._connected_components(fg_mask)
        ref_w, ref_h = self.config.reference_image_size
        sx = ref_w / float(self.config.width)
        sy = ref_h / float(self.config.height)

        candidates: List[ThermalCandidate] = []
        for comp in components:
            area = int(comp["area"])
            if area < self.config.min_area_px or area > self.config.max_area_px:
                continue

            comp_mask = comp["mask"]
            comp_vals = filtered[comp_mask]
            comp_bg = bg_map[comp_mask]
            peak_c = float(np.max(comp_vals))
            mean_c = float(np.mean(comp_vals))
            local_bg_c = float(np.mean(comp_bg))
            delta_c = peak_c - local_bg_c

            in_human_band = self.config.human_temp_min_c <= peak_c <= self.config.human_temp_max_c
            cand_id, persist_count = self._associate_persistence(comp["centroid_rc"])
            is_persistent = persist_count >= self.config.persistence_frames

            # Compute explicit uncertainty: MLX90640 32x24 resolution has high spatial uncertainty,
            # increased further by out-of-band temps (machinery/fires), tiny blobs, or invalid pixels
            uncertainty = self.config.base_uncertainty + invalid_ratio * 0.5
            if not in_human_band:
                uncertainty += 0.30
            if area <= 3:
                uncertainty += 0.12
            if is_persistent:
                uncertainty = max(0.25, uncertainty - 0.10)
            uncertainty = float(min(0.95, max(0.20, uncertainty)))

            # Candidate confidence reflects heat-signature plausibility ONLY (never human confirmation)
            if in_human_band:
                band_center = 0.5 * (self.config.human_temp_min_c + self.config.human_temp_max_c)
                temp_score = max(0.35, 1.0 - abs(peak_c - band_center) / 10.0)
            elif peak_c > self.config.human_temp_max_c:
                # Non-human hot object (>42 C) receives strongly penalized candidate confidence
                temp_score = max(0.15, 0.45 - 0.02 * (peak_c - self.config.human_temp_max_c))
            else:
                temp_score = max(0.20, 0.55 - 0.10 * (self.config.human_temp_min_c - peak_c))

            contrast_score = min(1.0, delta_c / max(1.0, self.config.delta_temp_thresh_c * 2.5))
            persistence_bonus = 0.10 if is_persistent else 0.0
            raw_conf = 0.55 * temp_score + 0.35 * contrast_score + persistence_bonus
            # Penalize by thermal uncertainty & keep below full certainty
            candidate_conf = min(0.85, max(0.05, raw_conf * (1.0 - 0.35 * uncertainty)))

            gx, gy, gw, gh = comp["bbox"]
            bbox_ref = [round(gx * sx, 2), round(gy * sy, 2), round(gw * sx, 2), round(gh * sy, 2)]

            candidates.append(
                ThermalCandidate(
                    candidate_id=cand_id,
                    bbox=comp["bbox"],
                    bbox_ref=bbox_ref,
                    centroid_rc=comp["centroid_rc"],
                    area_px=area,
                    peak_temp_c=peak_c,
                    mean_temp_c=mean_c,
                    background_temp_c=local_bg_c,
                    delta_temp_c=delta_c,
                    confidence=round(float(candidate_conf), 4),
                    uncertainty=round(uncertainty, 4),
                    persistence_frames=persist_count,
                    is_persistent=is_persistent,
                    in_human_temp_band=in_human_band,
                    confirmed_human=False,
                    classification="heat_candidate" if in_human_band else "non_human_warm_object",
                    sensor_model="MLX90640",
                    sensor_verified=sensor_verified,
                )
            )

        # Prune expired tracks
        self._tracks = [
            t for t in self._tracks if (self._frame_idx - t.last_frame_idx) <= self.config.max_age_frames
        ]

        return ThermalProcessResult(
            cleaned_temp_c=cleaned,
            filtered_temp_c=filtered,
            background_map_c=bg_map,
            foreground_mask=fg_mask,
            background_temp_c=bg_scalar,
            min_temp_c=float(np.min(filtered)),
            max_temp_c=float(np.max(filtered)),
            invalid_pixel_count=invalid_count,
            invalid_pixel_ratio=invalid_ratio,
            degraded=degraded,
            timestamp_sec=ts,
            candidates=candidates,
        )


def generate_thermal_heatmap(
    temp_matrix_c: np.ndarray,
    output_size: Tuple[int, int] = (320, 240),
    min_c: Optional[float] = None,
    max_c: Optional[float] = None,
    candidates: Optional[Sequence[ThermalCandidate]] = None,
    is_simulated: bool = False,
) -> np.ndarray:
    """
    Renders a 32x24 Celsius temperature matrix into a BGR pseudocolor heatmap
    with optional candidate overlays (explicitly marked as unconfirmed heat candidates).
    """
    arr = np.asarray(temp_matrix_c, dtype=np.float32)
    finite = arr[np.isfinite(arr)]
    lo = float(min_c if min_c is not None else (np.min(finite) if finite.size else 20.0))
    hi = float(max_c if max_c is not None else (np.max(finite) if finite.size else 40.0))
    span = max(1.0, hi - lo)

    safe_arr = np.where(np.isfinite(arr), arr, lo)
    norm = np.clip((safe_arr - lo) / span * 255.0, 0.0, 255.0).astype(np.uint8)
    out_w, out_h = output_size

    if CV2_AVAILABLE and cv2 is not None:
        upscaled = cv2.resize(norm, (out_w, out_h), interpolation=cv2.INTER_CUBIC)
        heatmap = cv2.applyColorMap(upscaled, cv2.COLORMAP_INFERNO)
    else:
        # Pure-NumPy bilinear index resize + thermal BGR LUT fallback
        h, w = norm.shape
        y_idx = np.clip((np.arange(out_h) * h) // max(1, out_h), 0, h - 1)
        x_idx = np.clip((np.arange(out_w) * w) // max(1, out_w), 0, w - 1)
        upscaled = norm[np.ix_(y_idx, x_idx)]
        heatmap = np.zeros((out_h, out_w, 3), dtype=np.uint8)
        heatmap[:, :, 2] = np.clip(upscaled * 1.4, 0, 255).astype(np.uint8)          # R
        heatmap[:, :, 1] = np.clip((upscaled.astype(np.int16) - 80) * 1.6, 0, 255).astype(np.uint8)  # G
        heatmap[:, :, 0] = np.clip(255 - upscaled, 0, 180).astype(np.uint8)         # B

    sx = out_w / float(max(1, arr.shape[1]))
    sy = out_h / float(max(1, arr.shape[0]))

    if CV2_AVAILABLE and cv2 is not None:
        if candidates:
            for cand in candidates:
                gx, gy, gw, gh = cand.bbox
                x1, y1 = int(gx * sx), int(gy * sy)
                x2, y2 = int((gx + gw) * sx), int((gy + gh) * sy)
                color = (0, 220, 255) if cand.in_human_temp_band else (180, 180, 180)
                cv2.rectangle(heatmap, (x1, y1), (x2, y2), color, 1)
                label = f"HEAT #{cand.candidate_id} {cand.peak_temp_c:.1f}C u={cand.uncertainty:.2f}"
                cv2.putText(
                    heatmap,
                    label,
                    (max(2, x1), max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.34,
                    (255, 255, 255),
                    1,
                )

        tag = "MLX90640 32x24 [SIMULATED]" if is_simulated else "MLX90640 32x24 [UNVERIFIED]"
        cv2.putText(heatmap, tag, (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 220, 120), 1)
        cv2.putText(
            heatmap,
            f"TEMP: {lo:.1f}C - {hi:.1f}C",
            (8, out_h - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (255, 255, 255),
            1,
        )

    return heatmap

