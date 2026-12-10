"""
Simulated Map and SLAM Provider for NIDAR AirMouse GCS.
Simulates progressive indoor 2D laser mapping of an indoor maze arena.
"""
import math
import time
from typing import List, Tuple, Optional
import numpy as np
try:
    from PySide6.QtCore import QTimer
except ImportError:
    class QTimer:  # type: ignore[no-redef]
        def __init__(self, parent=None):
            pass
        def setInterval(self, ms): pass
        @property
        def timeout(self):
            class _Sig:
                def connect(self, fn): pass
            return _Sig()
        def start(self): pass
        def stop(self): pass
from mapping.occupancy_grid import OccupancyGrid
from mapping.map_provider import BaseMapProvider
from communication.message_models import MapData


class SimulatedMapProvider(BaseMapProvider):
    """
    Generates dynamic SLAM occupancy grid updates as the drone navigates the indoor arena.
    """

    def __init__(
        self,
        width_meters: float = 15.0,
        height_meters: float = 15.0,
        resolution: float = 0.05,
        arena_json_path: Optional[str] = None,
        parent=None,
    ):
        super().__init__(parent)
        self.width_meters = width_meters
        self.height_meters = height_meters
        self.resolution = resolution
        self.arena_id = "custom"
        self.arena_fixture_data = None

        self.width_cells = int(math.ceil(width_meters / resolution))
        self.height_cells = int(math.ceil(height_meters / resolution))

        self.occupancy_grid = OccupancyGrid(
            width_cells=self.width_cells,
            height_cells=self.height_cells,
            resolution=self.resolution,
            origin_x=0.0,
            origin_y=0.0,
        )

        # Build indoor maze wall segments [(x1, y1, x2, y2), ...]
        self._walls: List[Tuple[float, float, float, float]] = []
        if arena_json_path:
            self.load_reference_arena(arena_json_path)
        else:
            self._generate_maze_walls()

        # Update timer (e.g. 5 Hz map publishing)
        self._timer = QTimer(self)
        self._timer.setInterval(200)
        self._timer.timeout.connect(self._publish_map)

        self._drone_x = 0.5
        self._drone_y = 0.5
        self._drone_yaw = 0.0

    def load_reference_arena(self, json_path: str) -> bool:
        """Loads structured training arena geometry for raycast simulation ONLY (isolated from COMPETITION map)."""
        import json
        from pathlib import Path
        p = Path(json_path)
        if not p.exists():
            self._generate_maze_walls()
            return False
        data = json.loads(p.read_text(encoding="utf-8"))
        dims = data.get("arena_dimensions", {})
        self.width_meters = float(dims.get("width_meters", self.width_meters))
        self.height_meters = float(dims.get("height_meters", self.height_meters))
        self.width_cells = int(math.ceil(self.width_meters / self.resolution))
        self.height_cells = int(math.ceil(self.height_meters / self.resolution))
        self.occupancy_grid = OccupancyGrid(
            width_cells=self.width_cells,
            height_cells=self.height_cells,
            resolution=self.resolution,
            origin_x=float(dims.get("origin_x", 0.0)),
            origin_y=float(dims.get("origin_y", 0.0)),
        )
        self._walls = [
            (float(s["x1"]), float(s["y1"]), float(s["x2"]), float(s["y2"]))
            for s in data.get("wall_segments", [])
        ]
        self.arena_id = str(data.get("arena_id", p.stem))
        self.arena_fixture_data = data
        return True

    def _generate_maze_walls(self):
        """Constructs a fallback indoor layout within the configured arena dimensions."""
        from pathlib import Path
        default_ref = Path(__file__).resolve().parent / "arenas" / "airmouse_reference_v2_2.json"
        if abs(self.width_meters - 15.0) <= 0.1 and abs(self.height_meters - 15.0) <= 0.1 and default_ref.exists():
            self.load_reference_arena(str(default_ref))
            return

        W = self.width_meters
        H = self.height_meters
        self._walls.extend([
            (0.0, 0.0, 0.0, H),
            (W, 0.0, W, H),
            (0.0, H, W, H),
            (1.0, 0.0, W, 0.0),  # Open entry at A1 (x=0..1, y=0)
            (W * 0.33, 0.0, W * 0.33, H * 0.35),
            (W * 0.33, H * 0.55, W * 0.33, H),
            (W * 0.66, H * 0.2, W * 0.66, H * 0.8),
            (0.0, H * 0.5, W * 0.25, H * 0.5),
            (W * 0.72, H * 0.5, W, H * 0.5),
        ])

    def update_drone_pose(self, x_m: float, y_m: float, yaw_deg: float):
        """Updates drone position and simulates 360-degree LiDAR raycasting."""
        self._drone_x = x_m
        self._drone_y = y_m
        self._drone_yaw = yaw_deg

        # Clear immediate vicinity around drone
        self.occupancy_grid.mark_circle_free(x_m, y_m, radius_m=0.75)

        # Cast 90 simulated LiDAR rays in 360 degrees
        num_rays = 90
        max_lidar_range = 6.0  # RPLIDAR indoor usable range ~ 6m

        for i in range(num_rays):
            angle = math.radians(i * (360.0 / num_rays))
            ray_dir_x = math.cos(angle)
            ray_dir_y = math.sin(angle)

            # Find closest wall intersection along ray
            min_dist = max_lidar_range
            hit_wall = False

            for wx1, wy1, wx2, wy2 in self._walls:
                dist = self._ray_segment_intersect(x_m, y_m, ray_dir_x, ray_dir_y, wx1, wy1, wx2, wy2)
                if dist is not None and 0.05 < dist < min_dist:
                    min_dist = dist
                    hit_wall = True

            hit_x = x_m + ray_dir_x * min_dist
            hit_y = y_m + ray_dir_y * min_dist

            self.occupancy_grid.update_ray(x_m, y_m, hit_x, hit_y, hit_obstacle=hit_wall)

    def _ray_segment_intersect(
        self,
        rx: float, ry: float, rdx: float, rdy: float,
        x1: float, y1: float, x2: float, y2: float
    ) -> Optional[float]:
        """Calculates distance along ray (rx, ry) + t*(rdx, rdy) to line segment (x1, y1)-(x2, y2)."""
        sx = x2 - x1
        sy = y2 - y1
        denom = rdx * sy - rdy * sx
        if abs(denom) < 1e-6:
            return None

        t = ((x1 - rx) * sy - (y1 - ry) * sx) / denom
        u = ((x1 - rx) * rdy - (y1 - ry) * rdx) / denom

        if t > 0.0 and 0.0 <= u <= 1.0:
            return t
        return None

    def start(self):
        super().start()
        self._timer.start()

    def stop(self):
        super().stop()
        self._timer.stop()

    def reset(self):
        self.occupancy_grid.reset()
        self._publish_map()

    def _publish_map(self):
        """Emits map_updated signal with latest occupancy grid."""
        if self._is_running:
            self.map_updated.emit(self.occupancy_grid.to_map_data())
