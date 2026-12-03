"""
Command Bridge for NIDAR AirMouse GCS.
Translates GCS operator dashboard commands into ROS 2 topic publishes
and MAVROS flight control service/topic calls.
"""
from typing import Dict, Any, Optional

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, Bool
    from std_srvs.srv import SetBool, Trigger
    ROS2_AVAILABLE = True
except ImportError:
    Node = object
    SetBool = None  # type: ignore[assignment]
    Trigger = None  # type: ignore[assignment]
    ROS2_AVAILABLE = False


class CommandBridgeNode(Node if ROS2_AVAILABLE else object):
    """
    Translates UI WebSocket commands (START_MISSION, ABORT_MISSION, CHANGE_SLAM_MODE)
    into ROS 2 topic and service calls.
    """

    def __init__(self):
        if ROS2_AVAILABLE:
            super().__init__("gcs_command_bridge")
        self.last_executed_command: Optional[Dict[str, Any]] = None

        if ROS2_AVAILABLE:
            self._setup_publishers()

    def _setup_publishers(self):
        """Initializes ROS 2 command publishers."""
        # Arming & flight mode commands
        self.arm_pub = self.create_publisher(Bool, "/mavros/cmd/arming", 10)
        self.mode_pub = self.create_publisher(String, "/mavros/set_mode", 10)

        # Failsafe emergency abort
        self.abort_pub = self.create_publisher(Bool, "/abort", 10)
        self.abort_str_pub = self.create_publisher(String, "/failsafe/abort", 10)

        # SLAM Mode change
        self.slam_mode_pub = self.create_publisher(String, "/slam_mode_change", 10)

        # ROS 2 Service Clients (authoritative MAVROS bridge, mission manager, failsafe)
        self.service_clients: Dict[str, Any] = {}
        if SetBool is not None and Trigger is not None:
            self.service_clients = {
                "/arm": self.create_client(SetBool, "/arm"),
                "/takeoff": self.create_client(Trigger, "/takeoff"),
                "/land": self.create_client(Trigger, "/land"),
                "/rtl": self.create_client(Trigger, "/rtl"),
                "/set_mode_guided": self.create_client(Trigger, "/set_mode_guided"),
                "/set_mode_loiter": self.create_client(Trigger, "/set_mode_loiter"),
                "/failsafe/abort": self.create_client(Trigger, "/failsafe/abort"),
                "/failsafe/reset": self.create_client(Trigger, "/failsafe/reset"),
                "/mission/start": self.create_client(Trigger, "/mission/start"),
                "/mission/abort": self.create_client(Trigger, "/mission/abort"),
            }

    def _call_service_async(self, service_name: str, data: Optional[bool] = None) -> bool:
        """Calls an authoritative ROS 2 service client if available and ready."""
        client = getattr(self, "service_clients", {}).get(service_name)
        if client is None or not client.service_is_ready():
            return False
        if data is not None and SetBool is not None:
            req = SetBool.Request()
            req.data = bool(data)
        elif Trigger is not None:
            req = Trigger.Request()
        else:
            return False
        client.call_async(req)
        return True

    def translate_command(self, action: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """
        Translates a raw UI action and parameters into normalized flight operations.
        Returns a dictionary detailing the translation.
        """
        params = params or {}
        norm_action = action.strip().upper()

        if norm_action in ("START_MISSION", "START"):
            return {
                "action": "START_MISSION",
                "arming": True,
                "flight_mode": "GUIDED",
                "topics": {
                    "/mavros/cmd/arming": True,
                    "/mavros/set_mode": "GUIDED"
                }
            }
        elif norm_action in ("ABORT_MISSION", "ABORT", "EMERGENCY_ABORT"):
            reason = params.get("reason", "Operator Emergency Abort")
            return {
                "action": "ABORT_MISSION",
                "abort": True,
                "reason": reason,
                "flight_mode": "LOITER",
                "topics": {
                    "/abort": True,
                    "/failsafe/abort": reason,
                    "/mavros/set_mode": "LOITER"
                }
            }
        elif norm_action in ("ARM",):
            return {
                "action": "ARM",
                "arming": True,
                "topics": {"/mavros/cmd/arming": True}
            }
        elif norm_action in ("DISARM",):
            return {
                "action": "DISARM",
                "arming": False,
                "topics": {"/mavros/cmd/arming": False}
            }
        elif norm_action in ("TAKEOFF",):
            alt = float(params.get("altitude", 2.5))
            return {
                "action": "TAKEOFF",
                "altitude": alt,
                "flight_mode": "GUIDED",
                "topics": {"/takeoff": True, "/mavros/set_mode": "GUIDED"}
            }
        elif norm_action in ("LAND",):
            return {
                "action": "LAND",
                "flight_mode": "LAND",
                "topics": {"/land": True, "/mavros/set_mode": "LAND"}
            }
        elif norm_action in ("RTL", "RETURN", "RETURN_HOME", "SAFE_ACTION"):
            return {
                "action": "RTL",
                "flight_mode": "RTL",
                "topics": {"/rtl": True, "/mavros/set_mode": "RTL"}
            }
        elif norm_action in ("PAUSE_AUTONOMY", "PAUSE"):
            return {
                "action": "PAUSE_AUTONOMY",
                "flight_mode": "LOITER",
                "topics": {"/mavros/set_mode": "LOITER"}
            }
        elif norm_action in ("RESUME_AUTONOMY", "RESUME"):
            return {
                "action": "RESUME_AUTONOMY",
                "flight_mode": "GUIDED",
                "topics": {"/mavros/set_mode": "GUIDED"}
            }
        elif norm_action in ("RESET_MISSION", "RESET"):
            return {
                "action": "RESET_MISSION",
                "reset": True,
                "topics": {"/failsafe/reset": True}
            }
        elif norm_action in ("SET_MODE", "CHANGE_MODE"):
            mode = str(params.get("mode", "GUIDED")).upper()
            return {
                "action": "SET_MODE",
                "flight_mode": mode,
                "topics": {"/mavros/set_mode": mode}
            }
        elif norm_action in ("WRITE_WAYPOINTS", "UPLOAD_WAYPOINTS"):
            return {
                "action": "WRITE_WAYPOINTS",
                "waypoints": params.get("waypoints", []),
                "topics": {"/mavros/mission/push": True}
            }
        elif norm_action in ("READ_WAYPOINTS", "DOWNLOAD_WAYPOINTS"):
            return {
                "action": "READ_WAYPOINTS",
                "topics": {"/mavros/mission/pull": True}
            }
        elif norm_action in ("CALIBRATE_IMU", "CALIBRATE_COMPASS", "CALIBRATE_RADIO"):
            return {
                "action": norm_action,
                "topics": {"/mavros/cmd/trigger_control": True}
            }
        elif norm_action in ("SET_PARAMETERS", "GET_PARAMETERS"):
            return {
                "action": norm_action,
                "topics": {"/mavros/param/param_value": True}
            }
        elif norm_action in ("CHANGE_SLAM_MODE", "SET_SLAM_MODE"):
            mode = str(params.get("mode", "REALTIME")).upper()
            return {
                "action": "CHANGE_SLAM_MODE",
                "slam_mode": mode,
                "topics": {
                    "/slam_mode_change": mode
                }
            }
        else:
            return {
                "action": norm_action,
                "status": "UNHANDLED",
                "params": params
            }

    def handle_command(self, cmd_data: Dict[str, Any]) -> Dict[str, Any]:
        """
        Receives command payload from WebSocket client and dispatches to ROS 2.
        Fails gracefully if ROS 2 is not initialized or connected.
        """
        action = cmd_data.get("action", "")
        params = cmd_data.get("params", {})

        trans = self.translate_command(action, params)
        self.last_executed_command = trans

        if not ROS2_AVAILABLE:
            print(f"[CommandBridge] ROS 2 not available. Logged command: {trans['action']}")
            return trans

        try:
            if trans["action"] == "START_MISSION":
                # 1. Invoke authoritative mission / bridge services when available
                self._call_service_async("/set_mode_guided")
                self._call_service_async("/arm", data=True)
                self._call_service_async("/mission/start")

                # 2. Preserve legacy topic broadcasts for compatibility listeners
                arm_msg = Bool()
                arm_msg.data = True
                self.arm_pub.publish(arm_msg)

                mode_msg = String()
                mode_msg.data = "GUIDED"
                self.mode_pub.publish(mode_msg)
                print("[CommandBridge] Dispatched START_MISSION: Armed=True, Mode=GUIDED")

            elif trans["action"] == "ABORT_MISSION":
                # 1. Invoke authoritative failsafe & flight services when available
                self._call_service_async("/failsafe/abort")
                self._call_service_async("/mission/abort")
                self._call_service_async("/set_mode_loiter")

                # 2. Preserve legacy topic broadcasts for compatibility listeners
                abort_msg = Bool()
                abort_msg.data = True
                self.abort_pub.publish(abort_msg)

                reason_msg = String()
                reason_msg.data = trans.get("reason", "Operator Emergency Abort")
                self.abort_str_pub.publish(reason_msg)

                mode_msg = String()
                mode_msg.data = "LOITER"
                self.mode_pub.publish(mode_msg)
                print(f"[CommandBridge] Dispatched ABORT_MISSION: {reason_msg.data}, Mode=LOITER")

            elif trans["action"] == "CHANGE_SLAM_MODE":
                mode_msg = String()
                mode_msg.data = trans.get("slam_mode", "REALTIME")
                self.slam_mode_pub.publish(mode_msg)
                print(f"[CommandBridge] Dispatched CHANGE_SLAM_MODE: {mode_msg.data}")

            elif trans["action"] in ("LAND", "RTL", "ARM", "DISARM", "TAKEOFF", "FAILSAFE_RESET"):
                service_map = {
                    "LAND": ("/land", None),
                    "RTL": ("/rtl", None),
                    "ARM": ("/arm", True),
                    "DISARM": ("/arm", False),
                    "TAKEOFF": ("/takeoff", None),
                    "FAILSAFE_RESET": ("/failsafe/reset", None),
                }
                srv_name, srv_data = service_map[trans["action"]]
                self._call_service_async(srv_name, data=srv_data)

        except Exception as e:
            print(f"[CommandBridge] Warning: Error publishing command {trans['action']}: {e}")

        return trans
