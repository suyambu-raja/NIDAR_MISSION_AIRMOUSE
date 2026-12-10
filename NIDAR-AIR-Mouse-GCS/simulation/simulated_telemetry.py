"""
Simulated Telemetry Provider for NIDAR AirMouse GCS.
Generates realistic 10 Hz telemetry for GPS-denied indoor autonomous navigation.
"""
import math
import random
import time
from typing import List, Tuple, Optional
try:
    from PySide6.QtCore import QObject, Signal, QTimer
except ImportError:
    class Signal:  # type: ignore[no-redef]
        def __init__(self, *args, **kwargs):
            self._callbacks = []
        def connect(self, fn):
            self._callbacks.append(fn)
        def emit(self, *args, **kwargs):
            for fn in list(self._callbacks):
                fn(*args, **kwargs)

    class QObject:  # type: ignore[no-redef]
        def __init__(self, parent=None):
            pass

    class QTimer:  # type: ignore[no-redef]
        def __init__(self, parent=None):
            self.timeout = Signal()
        def setInterval(self, ms): pass
        def start(self): pass
        def stop(self): pass
from communication.message_models import TelemetryData
from mission.mission_state import MissionState


class SimulatedTelemetryProvider(QObject):
    """
    Simulates Pixhawk 6C MAVLink telemetry and companion computer odometry.
    Follows an indoor waypoint trajectory through corridors and rooms.
    """
    telemetry_updated = Signal(object)  # Emits TelemetryData

    def __init__(
        self,
        speed_mps: float = 0.7,
        battery_drain_rate_pct_per_min: float = 3.5,
        parent=None,
    ):
        super().__init__(parent)
        self.speed_mps = speed_mps
        self.battery_drain_rate = battery_drain_rate_pct_per_min

        # Indoor Waypoint Path following Rulebook v2.2 Annexure 5 Reference Maze (entry A1 -> rooms -> exit A1)
        self.waypoints: List[Tuple[float, float]] = [
            (0.50, -0.55),  # External 2ft x 2ft Launch Area
            (0.50, 0.50),   # A1 Entry/Exit
            (0.50, 1.50),   # A2
            (1.50, 1.50),   # B2
            (1.50, 3.50),   # B4
            (2.50, 3.50),   # C4 (S01 Room)
            (2.50, 1.50),   # C2
            (2.50, 0.50),   # C1
            (3.50, 0.50),   # D1
            (3.50, 1.50),   # D2
            (5.50, 1.50),   # F2
            (7.50, 1.50),   # H2 (S02 Room)
            (9.50, 1.50),   # J2
            (11.50, 1.50),  # L2
            (11.50, 3.50),  # L4
            (13.50, 3.50),  # N4
            (14.50, 3.50),  # O4
            (14.50, 5.50),  # O6
            (13.50, 5.50),  # N6
            (13.50, 6.50),  # N7
            (14.50, 6.50),  # O7
            (14.50, 8.50),  # O9
            (13.50, 8.50),  # N9
            (13.50, 9.50),  # N10 (S06 Room)
            (12.50, 9.50),  # M10
            (12.50, 8.50),  # M9
            (10.50, 8.50),  # K9
            (8.50, 8.50),   # I9
            (7.50, 8.50),   # H9 (S05 Room)
            (7.50, 7.50),   # H8
            (5.50, 7.50),   # F8
            (5.50, 8.50),   # F9
            (3.50, 8.50),   # D9
            (3.50, 9.50),   # D10
            (2.50, 9.50),   # C10 (S04 Room)
            (3.50, 9.50),   # D10
            (3.50, 8.50),   # D9
            (5.50, 8.50),   # F9
            (5.50, 7.50),   # F8
            (7.50, 7.50),   # H8
            (7.50, 8.50),   # H9
            (10.50, 8.50),  # K9
            (10.50, 7.50),  # K8
            (13.50, 7.50),  # N8
            (13.50, 8.50),  # N9
            (14.50, 8.50),  # O9
            (14.50, 6.50),  # O7
            (13.50, 6.50),  # N7
            (13.50, 5.50),  # N6
            (14.50, 5.50),  # O6
            (14.50, 3.50),  # O4
            (12.50, 3.50),  # M4
            (12.50, 2.50),  # M3
            (11.50, 2.50),  # L3 (S03 Room)
            (11.50, 1.50),  # L2
            (7.50, 1.50),   # H2
            (7.50, 2.50),   # H3
            (5.50, 2.50),   # F3
            (5.50, 3.50),   # F4
            (4.50, 3.50),   # E4
            (4.50, 2.50),   # E3
            (3.50, 2.50),   # D3
            (3.50, 3.50),   # D4
            (1.50, 3.50),   # B4
            (1.50, 1.50),   # B2
            (0.50, 1.50),   # A2
            (0.50, 0.50),   # A1 Exit
            (0.50, -0.55),  # Return to Launch Area
        ]

        self._curr_wp_idx = 0
        self._x = self.waypoints[0][0]
        self._y = self.waypoints[0][1]
        self._z = 0.0
        self._altitude = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._ground_speed = 0.0

        self._battery_pct = 98.0
        self._battery_v = 25.1
        self._battery_a = 0.5
        self._armed = False
        self._explicit_disarm = False
        self._flight_mode = "DISARMED"
        self.target_altitude = 1.25
        self.home_pose = (0.50, -0.55)

        self._mission_state = MissionState.IDLE
        self._is_running = False

        # 10 Hz Telemetry Loop
        self._timer = QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._step_physics)

    def arm(self):
        """Arms drone motors."""
        self._explicit_disarm = False
        self._armed = True
        if self._flight_mode == "DISARMED":
            self._flight_mode = "ARMED"

    def disarm(self):
        """Disarms drone motors explicitly; prevents automatic re-arming."""
        self._explicit_disarm = True
        self._armed = False
        self._flight_mode = "DISARMED"
        self._ground_speed = 0.0
        self.target_altitude = 0.0

    def takeoff(self, target_alt: float = 2.5):
        """Commands drone to arm and climb to target altitude."""
        self._explicit_disarm = False
        self._armed = True
        self.target_altitude = target_alt
        self._flight_mode = "GUIDED"
        self.set_mission_state(MissionState.TAKEOFF)

    def land(self):
        """Commands drone to land at current location."""
        self._flight_mode = "LAND"
        self.target_altitude = 0.0

    def set_mode(self, mode: str):
        """Changes MAVLink / FCU flight mode (never overrides an explicit disarm)."""
        norm_mode = mode.upper()
        if self._explicit_disarm and norm_mode in ("AUTO", "AUTO_EXPLORE"):
            self._flight_mode = "DISARMED"
            self._armed = False
            return
        self._flight_mode = norm_mode
        if self._flight_mode in ("AUTO", "AUTO_EXPLORE"):
            if not self._armed:
                self._armed = True
            if self._mission_state == MissionState.IDLE or self._mission_state == MissionState.READY:
                self.set_mission_state(MissionState.EXPLORING)

    def rtl(self):
        """Commands Return To Launch (Home coordinate)."""
        self._flight_mode = "RTL"
        self.waypoints.append(self.home_pose)
        self._curr_wp_idx = len(self.waypoints) - 1

    def set_waypoints(self, wps: List[Tuple[float, float]]):
        """Updates autonomous trajectory waypoints."""
        if wps:
            self.waypoints = list(wps)
            self._curr_wp_idx = 0

    def set_mission_state(self, state: MissionState):
        """Updates internal flight dynamics based on current mission state."""
        self._mission_state = state

        if state in {
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        } and self._explicit_disarm:
            self._armed = False
            self._flight_mode = "DISARMED"
            self._ground_speed = 0.0
            self.target_altitude = 0.0
            return

        if state == MissionState.TAKEOFF:
            self._armed = True
            self._flight_mode = "AUTO_TAKEOFF"
            if not getattr(self, "target_altitude", 0.0):
                self.target_altitude = 1.25
        elif state in {MissionState.ENTERING, MissionState.EXPLORING, MissionState.SURVIVOR_DETECTED}:
            self._armed = True
            self._flight_mode = "AUTO_EXPLORE"
            self.target_altitude = 1.25
        elif state == MissionState.EXITING:
            self._armed = True
            self._flight_mode = "AUTO_EXIT"
            self.target_altitude = 1.25
        elif state == MissionState.MISSION_COMPLETE:
            self._flight_mode = "LANDED"
            self._armed = False
            self._ground_speed = 0.0
            self.target_altitude = 0.0
        elif state == MissionState.ABORTED:
            self._flight_mode = "EMERGENCY_HOLD"
            self._ground_speed = 0.0
            self.target_altitude = 0.0

    def start(self):
        self._is_running = True
        self._timer.start()

    def stop(self):
        self._is_running = False
        self._timer.stop()

    def reset(self):
        """Resets drone to initial staging coordinate."""
        self._curr_wp_idx = 0
        self._x = self.waypoints[0][0] if self.waypoints else 0.50
        self._y = self.waypoints[0][1] if self.waypoints else -0.55
        self._z = 0.0
        self._altitude = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._ground_speed = 0.0
        self._battery_pct = 98.0
        self._battery_v = 25.1
        self._battery_a = 0.5
        self._armed = False
        self._explicit_disarm = False
        self._flight_mode = "DISARMED"
        self._mission_state = MissionState.IDLE
        self.target_altitude = 1.25

    def _step_physics(self):
        """Advances simulated drone kinematics by dt = 0.1s."""
        dt = 0.1

        # Battery consumption simulation
        if self._armed:
            drain_per_sec = (self.battery_drain_rate / 60.0)
            self._battery_pct = max(0.0, self._battery_pct - drain_per_sec * dt)
            self._battery_v = 20.4 + (self._battery_pct / 100.0) * 4.8  # 6S LiPo: 20.4V to 25.2V
            self._battery_a = 14.5 + random.uniform(-0.5, 0.5)
        else:
            self._battery_a = 0.8 + random.uniform(-0.05, 0.05)

        # Altitude Dynamics
        target_alt = 0.0
        if self._flight_mode == "LAND":
            target_alt = 0.0
        elif self._mission_state in {
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        }:
            target_alt = getattr(self, "target_altitude", 1.25)
        elif self._mission_state == MissionState.ABORTED:
            target_alt = 0.0  # Land on abort
        elif self._mission_state == MissionState.MISSION_COMPLETE:
            target_alt = 0.0  # Land on completion
        elif self._flight_mode in ("GUIDED", "AUTO", "LOITER", "GUIDED_NOGPS", "ARMED") and self._armed:
            target_alt = getattr(self, "target_altitude", 1.25)

        # Smooth vertical climb/descent
        alt_err = target_alt - self._altitude
        self._altitude += max(-0.6 * dt, min(0.6 * dt, alt_err * 0.5))
        if self._altitude < 0.02:
            self._altitude = 0.0

        if self._flight_mode == "LAND" and self._altitude <= 0.05:
            self._armed = False
            self._flight_mode = "DISARMED"
            self._ground_speed = 0.0
        self._z = self._altitude

        # Horizontal Trajectory Dynamics (Only during active navigation)
        if self._mission_state in {
            MissionState.TAKEOFF,
            MissionState.ENTERING,
            MissionState.EXPLORING,
            MissionState.SURVIVOR_DETECTED,
            MissionState.EXITING,
        } and self._altitude > 0.4:
            target_wp = self.waypoints[self._curr_wp_idx]
            dx = target_wp[0] - self._x
            dy = target_wp[1] - self._y
            dist = math.hypot(dx, dy)

            if dist < 0.25:
                # Advance to next waypoint
                if self._curr_wp_idx < len(self.waypoints) - 1:
                    self._curr_wp_idx += 1
            else:
                target_yaw_rad = math.atan2(dy, dx)
                target_yaw_deg = math.degrees(target_yaw_rad) % 360.0

                # Smooth heading rotation
                yaw_diff = (target_yaw_deg - self._yaw + 180.0) % 360.0 - 180.0
                self._yaw = (self._yaw + max(-90.0 * dt, min(90.0 * dt, yaw_diff * 0.8))) % 360.0

                # Move forward along target vector
                move_dist = min(self.speed_mps * dt, dist)
                self._x += math.cos(math.radians(self._yaw)) * move_dist
                self._y += math.sin(math.radians(self._yaw)) * move_dist
                self._ground_speed = self.speed_mps + random.uniform(-0.02, 0.02)

                # Tilt (Roll / Pitch) slight natural bank
                self._pitch = -3.5 + random.uniform(-0.5, 0.5)
                self._roll = math.sin(time.time() * 2.0) * 1.5
        else:
            self._ground_speed = 0.0
            self._pitch = random.uniform(-0.2, 0.2)
            self._roll = random.uniform(-0.2, 0.2)

        # Build Telemetry snapshot
        telem = TelemetryData(
            timestamp=time.time(),
            armed=self._armed,
            flight_mode=self._flight_mode,
            x_m=self._x,
            y_m=self._y,
            z_m=self._z,
            altitude_m=self._altitude + (random.uniform(-0.015, 0.015) if self._armed else 0.0),
            ground_speed_mps=self._ground_speed,
            heading_deg=self._yaw,
            roll_deg=self._roll,
            pitch_deg=self._pitch,
            yaw_deg=self._yaw,
            battery_voltage_v=self._battery_v,
            battery_current_a=self._battery_a,
            battery_percentage=self._battery_pct,
            ekf_healthy=True,
            optical_flow_healthy=True,
            rangefinder_healthy=True,
            lidar_healthy=True,
            oak_d_healthy=True,
            thermal_healthy=True,
            mavlink_connected=True,
            video_connected=True,
        )

        self.telemetry_updated.emit(telem)

    def get_current_pose(self) -> Tuple[float, float, float]:
        """Returns (x_m, y_m, yaw_deg)."""
        return self._x, self._y, self._yaw

    def is_at_exit(self) -> bool:
        """Returns True if drone reached the final waypoint near exit."""
        return self._curr_wp_idx >= len(self.waypoints) - 1 and math.hypot(
            self.waypoints[-1][0] - self._x,
            self.waypoints[-1][1] - self._y
        ) < 0.4
