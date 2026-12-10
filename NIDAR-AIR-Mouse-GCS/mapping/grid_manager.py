"""
Grid Manager for NIDAR AirMouse GCS.
Handles conversion between continuous local metric Cartesian coordinates (X, Y in meters)
and discrete search grid boxes (default Rulebook v2.2: 1m x 1m, up to 15m x 15m, A1-O15).
"""
import math
from typing import Any, Dict, Optional, Tuple


class GridManager:
    """
    Manages the search grid coordinate system for GPS-denied indoor search missions.

    Proposed GCS labeling convention (configurable prior to mission start):
    - Columns: Letters 'A'..'O' (left to right / along local +X)
    - Rows: Numbers '1'..'15' (bottom to top / along local +Y)

    For the AirMouse Rulebook v2.2 maximum 15m x 15m arena with 1.0m cell size:
    - 15 columns (A-O)
    - 15 rows (1-15)
    - 225 search grid cells (A1 to O15)
    """

    ROW_LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
    COMPATIBLE_LOCAL_FRAMES = frozenset({"map", "local", "arena", "odom", "local_enu", "relative"})

    def __init__(
        self,
        grid_width_meters: float = 15.0,
        grid_height_meters: float = 15.0,
        cell_size_meters: float = 1.0,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        orientation_deg: float = 0.0,
        launch_zone_center: Tuple[float, float] = (0.5, -0.55),
        launch_zone_size_m: float = 0.6096,
        frame_id: str = "map",
    ):
        self.grid_width_meters = max(1.0, float(grid_width_meters))
        self.grid_height_meters = max(1.0, float(grid_height_meters))
        self.cell_size_meters = max(0.1, float(cell_size_meters))
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.orientation_deg = float(orientation_deg)
        self._cos_rot = math.cos(math.radians(-self.orientation_deg))
        self._sin_rot = math.sin(math.radians(-self.orientation_deg))
        self.frame_id = str(frame_id or "map").strip().lower()

        half_lz = max(0.1, float(launch_zone_size_m) * 0.5)
        self.launch_zone_center = (float(launch_zone_center[0]), float(launch_zone_center[1]))
        self.launch_zone_size_m = float(launch_zone_size_m)
        self.launch_zone_bounds = (
            self.launch_zone_center[0] - half_lz,
            self.launch_zone_center[1] - half_lz,
            self.launch_zone_center[0] + half_lz,
            self.launch_zone_center[1] + half_lz,
        )

        self.num_cols = max(1, int(math.ceil(self.grid_width_meters / self.cell_size_meters)))
        self.num_rows = max(1, int(math.ceil(self.grid_height_meters / self.cell_size_meters)))

    def _to_grid_relative(self, x_m: float, y_m: float) -> Tuple[float, float]:
        dx = float(x_m) - self.origin_x
        dy = float(y_m) - self.origin_y
        if self.orientation_deg == 0.0:
            return dx, dy
        return (
            dx * self._cos_rot - dy * self._sin_rot,
            dx * self._sin_rot + dy * self._cos_rot,
        )

    def is_in_launch_zone(self, x_m: float, y_m: float) -> bool:
        if not (math.isfinite(x_m) and math.isfinite(y_m)):
            return False
        lx0, ly0, lx1, ly1 = self.launch_zone_bounds
        return (lx0 - 1e-6) <= x_m <= (lx1 + 1e-6) and (ly0 - 1e-6) <= y_m <= (ly1 + 1e-6)

    def is_in_arena_bounds(self, x_m: float, y_m: float) -> bool:
        if not (math.isfinite(x_m) and math.isfinite(y_m)):
            return False
        rel_x, rel_y = self._to_grid_relative(x_m, y_m)
        return (-1e-4 <= rel_x <= self.grid_width_meters + 1e-4) and (-1e-4 <= rel_y <= self.grid_height_meters + 1e-4)

    def localize_metric(
        self,
        x_m: Optional[float],
        y_m: Optional[float],
        coord_frame: Optional[str] = "map",
    ) -> Dict[str, Any]:
        """
        Converts continuous local coordinates to structured grid localization metadata.
        Never clamps out-of-bounds coordinates into interior cells.
        """
        if x_m is None or y_m is None or isinstance(x_m, bool) or isinstance(y_m, bool):
            return {"grid_cell": "UNVERIFIED", "grid_x": None, "grid_y": None, "in_bounds": False, "in_launch_zone": False, "verified": False, "reason": "Missing coordinates"}
        try:
            fx, fy = float(x_m), float(y_m)
        except (TypeError, ValueError):
            return {"grid_cell": "INVALID", "grid_x": None, "grid_y": None, "in_bounds": False, "in_launch_zone": False, "verified": False, "reason": "Non-numeric coordinates"}

        if not (math.isfinite(fx) and math.isfinite(fy)):
            return {"grid_cell": "INVALID", "grid_x": None, "grid_y": None, "in_bounds": False, "in_launch_zone": False, "verified": False, "reason": "Non-finite coordinates"}

        norm_frame = str(coord_frame or "").strip().lower()
        if not norm_frame or norm_frame not in self.COMPATIBLE_LOCAL_FRAMES:
            return {
                "grid_cell": "UNVERIFIED",
                "grid_x": None,
                "grid_y": None,
                "in_bounds": False,
                "in_launch_zone": False,
                "verified": False,
                "reason": f"Missing or incompatible coordinate frame '{coord_frame}'",
            }

        rel_x, rel_y = self._to_grid_relative(fx, fy)
        if self.is_in_launch_zone(fx, fy) and not (0.0 <= rel_x <= self.grid_width_meters and 0.0 <= rel_y <= self.grid_height_meters):
            return {"grid_cell": "LAUNCH_ZONE", "grid_x": None, "grid_y": None, "in_bounds": False, "in_launch_zone": True, "verified": True, "reason": "Inside external 2ft x 2ft launch area"}

        if rel_x < -1e-4 or rel_x > self.grid_width_meters + 1e-4 or rel_y < -1e-4 or rel_y > self.grid_height_meters + 1e-4:
            return {"grid_cell": "OUT_OF_BOUNDS", "grid_x": None, "grid_y": None, "in_bounds": False, "in_launch_zone": False, "verified": False, "reason": f"({fx:.2f}, {fy:.2f}) outside {self.grid_width_meters}m x {self.grid_height_meters}m arena"}

        adj_x = min(max(0.0, rel_x), self.grid_width_meters - 1e-6)
        adj_y = min(max(0.0, rel_y), self.grid_height_meters - 1e-6)

        col_idx = max(0, min(self.num_cols - 1, int(math.floor(adj_x / self.cell_size_meters))))
        row_idx = max(0, min(self.num_rows - 1, int(math.floor(adj_y / self.cell_size_meters))))
        col_letter = self.ROW_LETTERS[col_idx] if col_idx < len(self.ROW_LETTERS) else f"C{col_idx + 1}"
        row_number = row_idx + 1
        return {
            "grid_cell": f"{col_letter}{row_number}",
            "grid_x": col_idx + 1,
            "grid_y": row_number,
            "in_bounds": True,
            "in_launch_zone": False,
            "verified": True,
            "reason": None,
        }

    def metric_to_grid(self, x_m: float, y_m: float) -> str:
        """
        Converts a continuous metric coordinate (x, y in meters) to a grid box label (e.g. 'D7'),
        'LAUNCH_ZONE', or 'OUT_OF_BOUNDS'. Never silently clamps out-of-bounds coordinates.
        """
        return str(self.localize_metric(x_m, y_m, coord_frame=self.frame_id)["grid_cell"])

    def grid_to_metric_center(self, grid_label: str) -> Optional[Tuple[float, float]]:
        """
        Converts a grid label (e.g. 'D7') to the metric center coordinate (x, y in meters).
        """
        if not isinstance(grid_label, str):
            return None
        grid_label = grid_label.strip().upper()
        if grid_label in ("LAUNCH_ZONE", "OUT_OF_BOUNDS", "INVALID", "UNVERIFIED", "UNKNOWN"):
            return self.launch_zone_center if grid_label == "LAUNCH_ZONE" else None
        if len(grid_label) < 2:
            return None

        col_char = grid_label[0]
        row_str = grid_label[1:]
        if col_char not in self.ROW_LETTERS:
            return None

        try:
            row_num = int(row_str)
        except ValueError:
            return None

        col_idx = self.ROW_LETTERS.index(col_char)
        row_idx = row_num - 1
        if col_idx < 0 or col_idx >= self.num_cols or row_idx < 0 or row_idx >= self.num_rows:
            return None

        rel_cx = (col_idx + 0.5) * self.cell_size_meters
        rel_cy = (row_idx + 0.5) * self.cell_size_meters
        if self.orientation_deg == 0.0:
            return (round(self.origin_x + rel_cx, 4), round(self.origin_y + rel_cy, 4))
        cos_f = math.cos(math.radians(self.orientation_deg))
        sin_f = math.sin(math.radians(self.orientation_deg))
        return (
            round(self.origin_x + rel_cx * cos_f - rel_cy * sin_f, 4),
            round(self.origin_y + rel_cx * sin_f + rel_cy * cos_f, 4),
        )

    def get_cell_bounds(self, grid_label: str) -> Optional[Tuple[float, float, float, float]]:
        center = self.grid_to_metric_center(grid_label)
        if center is None or grid_label.strip().upper() == "LAUNCH_ZONE":
            return None
        half = 0.5 * self.cell_size_meters
        return (center[0] - half, center[1] - half, center[0] + half, center[1] + half)

    def get_grid_dimensions(self) -> Tuple[int, int, float]:
        """Returns (num_cols, num_rows, cell_size_meters)."""
        return (self.num_cols, self.num_rows, self.cell_size_meters)
