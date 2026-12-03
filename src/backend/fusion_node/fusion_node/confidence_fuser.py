#!/usr/bin/env python3
"""
NIDAR AirMouse — Confidence Fuser
Implements Weighted Evidence Fusion + Exponential Moving Average (EMA)
to calculate a combined confidence score for each detection.

Algorithm (Weighted Evidence Fusion):
    NORMAL visibility:
        matched pair:       fused = (RGB_conf × 0.7) + (thermal_conf × 0.3)
        unmatched RGB:      fused = RGB_conf × 0.8
        unmatched thermal:  fused = thermal_conf × 0.4   (low trust in NORMAL)

    DEGRADED visibility:
        matched pair:       fused = (RGB_conf × 0.3) + (thermal_conf × 0.7)
        unmatched thermal:  fused = thermal_conf × 0.8
        unmatched RGB:      fused = RGB_conf × 0.4       (low trust in DEGRADED)

Algorithm (EMA Smoothing):
    smoothed = (alpha × new_score) + ((1 - alpha) × previous_score)
    alpha = 0.3 (default) — heavy smoothing to reduce jitter

Design rationale:
    - Visibility-dependent weights reflect sensor reliability
    - Penalty factor (0.8) for unmatched primary sensor
    - Heavy penalty (0.4) for unmatched secondary sensor
    - EMA smoothing prevents single-frame spikes from triggering false confirms
"""

from typing import Optional, Tuple
from .visibility_estimator import VisibilityState


class ConfidenceFuser:
    """
    Fuses confidence scores from RGB and thermal detections using
    visibility-dependent weighting and EMA smoothing.
    """

    def __init__(
        self,
        rgb_weight_normal: float = 0.7,
        thermal_weight_normal: float = 0.3,
        rgb_weight_degraded: float = 0.3,
        thermal_weight_degraded: float = 0.7,
        unmatched_primary_factor: float = 0.8,
        unmatched_secondary_factor: float = 0.4,
        ema_alpha: float = 0.3,
        position_quantize: float = 0.3,
        unmatched_candidate_cap: float = 0.55,
    ):
        """
        Args:
            rgb_weight_normal: RGB weight when visibility is NORMAL
            thermal_weight_normal: Thermal weight when visibility is NORMAL
            rgb_weight_degraded: RGB weight when visibility is DEGRADED
            thermal_weight_degraded: Thermal weight when visibility is DEGRADED
            unmatched_primary_factor: Multiplier for unmatched primary sensor
                                      (RGB in NORMAL, thermal in DEGRADED)
            unmatched_secondary_factor: Multiplier for unmatched secondary sensor
                                         (thermal in NORMAL, RGB in DEGRADED)
            ema_alpha: Weight for new observation in EMA (0-1).
                       Lower = more smoothing. 0.3 means 30% new, 70% history.
            position_quantize: Grid size for EMA history keys (metres).
                               Detections within this distance share EMA state.
        """
        # Visibility-dependent fusion weights
        self.rgb_weight_normal = rgb_weight_normal
        self.thermal_weight_normal = thermal_weight_normal
        self.rgb_weight_degraded = rgb_weight_degraded
        self.thermal_weight_degraded = thermal_weight_degraded

        # Penalty factors for single-sensor detections
        self.unmatched_primary_factor = unmatched_primary_factor
        self.unmatched_secondary_factor = unmatched_secondary_factor

        # EMA smoothing parameter
        self.ema_alpha = ema_alpha

        # Position quantization for EMA history lookup
        self.position_quantize = position_quantize
        self.unmatched_candidate_cap = float(unmatched_candidate_cap)

        # EMA history: maps quantized (x, y) → previous smoothed confidence
        # This allows EMA to track confidence evolution per spatial location
        self._ema_history: dict[Tuple[int, int], float] = {}

    def _quantize_position(self, x: float, y: float) -> Tuple[int, int]:
        """
        Quantize a world position to a grid cell for EMA history lookup.
        Detections within `position_quantize` metres share the same EMA state.

        Args:
            x: World X position (metres)
            y: World Y position (metres)

        Returns:
            (grid_x, grid_y) integer grid cell
        """
        return (
            int(round(x / self.position_quantize)),
            int(round(y / self.position_quantize))
        )

    def fuse_matched(
        self,
        rgb_confidence: float,
        thermal_confidence: float,
        visibility: VisibilityState,
        thermal_uncertainty: float = 0.0,
    ) -> float:
        """
        Fuse confidence from a matched RGB + thermal detection pair.
        Uses reliability-weighted renormalization when thermal uncertainty > 0
        so uncertain thermal blobs shift trust toward corroborated RGB evidence
        while remaining strictly monotonic in uncertainty.
        """
        if visibility == VisibilityState.NORMAL:
            w_rgb = self.rgb_weight_normal
            w_therm = self.thermal_weight_normal
        else:
            w_rgb = self.rgb_weight_degraded
            w_therm = self.thermal_weight_degraded

        u = max(0.0, min(1.0, float(thermal_uncertainty)))
        if u <= 0.0:
            return (rgb_confidence * w_rgb) + (thermal_confidence * w_therm)

        eff_w_therm = w_therm * max(0.05, 1.0 - u)
        w_sum = max(1e-6, w_rgb + eff_w_therm)
        weighted = ((rgb_confidence * w_rgb) + (thermal_confidence * eff_w_therm)) / w_sum
        # Mild conservative attenuation reflecting unverified thermal modality
        return weighted * (1.0 - 0.15 * u)

    def fuse_unmatched(
        self,
        confidence: float,
        source: str,
        visibility: VisibilityState,
        uncertainty: float = 0.0,
        candidate_only: bool = False,
    ) -> float:
        """
        Calculate fused confidence for an unmatched single-sensor detection.
        When `candidate_only=True` (e.g., MLX90640 heat-signature candidate
        without RGB corroboration), score is attenuated by uncertainty and
        capped strictly below human confirmation threshold.
        """
        u = max(0.0, min(1.0, float(uncertainty)))
        effective_conf = confidence * (1.0 - u)

        is_primary = (
            (source == "rgb" and visibility == VisibilityState.NORMAL) or
            (source == "thermal" and visibility == VisibilityState.DEGRADED)
        )

        if is_primary:
            score = effective_conf * self.unmatched_primary_factor
        else:
            score = effective_conf * self.unmatched_secondary_factor

        if candidate_only:
            return min(score, self.unmatched_candidate_cap)
        return score

    def apply_ema(
        self,
        raw_confidence: float,
        world_x: float,
        world_y: float
    ) -> float:
        """
        Apply Exponential Moving Average smoothing to a confidence score.

        Formula: smoothed = (alpha × new) + ((1 - alpha) × previous)

        EMA state is tracked per quantized world position, so the same
        physical location accumulates smoothing history across frames.

        Args:
            raw_confidence: New (un-smoothed) fused confidence score
            world_x: World X position (for EMA history lookup)
            world_y: World Y position (for EMA history lookup)

        Returns:
            EMA-smoothed confidence score
        """
        # Quantize position to find matching EMA history entry
        key = self._quantize_position(world_x, world_y)

        if key in self._ema_history:
            # Apply EMA: blend new score with historical score
            previous = self._ema_history[key]
            smoothed = (self.ema_alpha * raw_confidence +
                        (1.0 - self.ema_alpha) * previous)
        else:
            # First observation at this position — no history to blend with
            smoothed = raw_confidence

        # Store updated EMA value for next frame
        self._ema_history[key] = smoothed

        return smoothed

    def fuse(
        self,
        rgb_confidence: Optional[float],
        thermal_confidence: Optional[float],
        source: str,
        visibility: VisibilityState,
        world_x: float,
        world_y: float,
        thermal_uncertainty: float = 0.0,
        thermal_candidate_only: bool = False,
    ) -> float:
        """
        Complete fusion pipeline: weighted fusion → EMA smoothing.

        This is the main entry point. Handles matched pairs and
        unmatched single-sensor detections.
        """
        # Step 1: Weighted evidence fusion
        if source == "fused" and rgb_confidence is not None and thermal_confidence is not None:
            raw = self.fuse_matched(
                rgb_confidence,
                thermal_confidence,
                visibility,
                thermal_uncertainty=thermal_uncertainty,
            )
        elif rgb_confidence is not None:
            raw = self.fuse_unmatched(rgb_confidence, "rgb", visibility)
        elif thermal_confidence is not None:
            raw = self.fuse_unmatched(
                thermal_confidence,
                "thermal",
                visibility,
                uncertainty=thermal_uncertainty,
                candidate_only=thermal_candidate_only,
            )
        else:
            raw = 0.0

        # Step 2: EMA smoothing across frames
        smoothed = self.apply_ema(raw, world_x, world_y)

        return smoothed

    def reset(self):
        """Clear EMA history. Useful for testing or mission restart."""
        self._ema_history.clear()
