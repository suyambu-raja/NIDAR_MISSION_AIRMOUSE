#!/usr/bin/env python3
"""
nidar_bringup_launch.py
========================
Master launch script for the NIDAR AirMouse Search-and-Rescue UAV autonomy system.
Brings up all core ROS 2 nodes:
  1. slam_node               - 2D LiDAR SLAM & GPS-denied state estimation
  2. mavros_bridge_node      - ArduPilot MAVLink / MAVROS flight control interface
  3. detection_node          - Dual RGB + Thermal survivor detection
  4. tracker_node            - Multi-target tracking & spatial estimation
  5. fusion_node             - Multi-modal RGB/Thermal/Depth consensus fusion
  6. grid_mapper_node        - Global probability grid mapping
  7. corridor_classifier_node- Spatial architecture & corridor analysis
  8. exploration_node        - Autonomous frontier exploration & DWA planning
  9. failsafe_node           - Real-time safety supervisor & emergency RTL
 10. mission_manager_node    - 13-state rescue mission orchestrator
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # -------------------------------------------------------------------------
    # Launch Arguments
    # -------------------------------------------------------------------------
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )
    auto_start_arg = DeclareLaunchArgument(
        "auto_start",
        default_value="false",
        description="Automatically start mission execution without GCS command",
    )
    max_survivors_arg = DeclareLaunchArgument(
        "max_survivors",
        default_value="6",
        description="Target number of survivors to locate",
    )
    profile_arg = DeclareLaunchArgument(
        "profile",
        default_value="SIMULATION",
        description="Operating profile: SIMULATION or HARDWARE",
    )
    fcu_url_arg = DeclareLaunchArgument(
        "fcu_url",
        default_value="/dev/ttyACM0:921600",
        description="Pixhawk 6C MAVROS connection URL",
    )
    lidar_availability_arg = DeclareLaunchArgument("lidar_availability", default_value="UNCONFIRMED")
    rgb_availability_arg = DeclareLaunchArgument("rgb_camera_availability", default_value="UNCONFIRMED")
    stereo_availability_arg = DeclareLaunchArgument("stereo_camera_availability", default_value="UNCONFIRMED")
    flow_availability_arg = DeclareLaunchArgument("optical_flow_availability", default_value="UNCONFIRMED")
    rangefinder_availability_arg = DeclareLaunchArgument("rangefinder_availability", default_value="UNCONFIRMED")
    inference_backend_arg = DeclareLaunchArgument("inference_backend", default_value="auto")
    hailo_device_arg = DeclareLaunchArgument("hailo_device", default_value="/dev/hailo0")
    hailo_hef_path_arg = DeclareLaunchArgument("hailo_hef_path", default_value="")
    thermal_sensor_mode_arg = DeclareLaunchArgument("thermal_sensor_mode", default_value="auto")
    mlx90640_i2c_bus_arg = DeclareLaunchArgument("mlx90640_i2c_bus", default_value="1")
    mlx90640_i2c_address_arg = DeclareLaunchArgument("mlx90640_i2c_address", default_value="0x33")

    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_start = LaunchConfiguration("auto_start")
    max_survivors = LaunchConfiguration("max_survivors")
    profile = LaunchConfiguration("profile")
    fcu_url = LaunchConfiguration("fcu_url")
    lidar_availability = LaunchConfiguration("lidar_availability")
    rgb_availability = LaunchConfiguration("rgb_camera_availability")
    stereo_availability = LaunchConfiguration("stereo_camera_availability")
    flow_availability = LaunchConfiguration("optical_flow_availability")
    rangefinder_availability = LaunchConfiguration("rangefinder_availability")
    inference_backend = LaunchConfiguration("inference_backend")
    hailo_device = LaunchConfiguration("hailo_device")
    hailo_hef_path = LaunchConfiguration("hailo_hef_path")
    thermal_sensor_mode = LaunchConfiguration("thermal_sensor_mode")
    mlx90640_i2c_bus = LaunchConfiguration("mlx90640_i2c_bus")
    mlx90640_i2c_address = LaunchConfiguration("mlx90640_i2c_address")

    # -------------------------------------------------------------------------
    # Node Definitions
    # -------------------------------------------------------------------------
    slam_node = Node(
        package="slam_node",
        executable="slam_node",
        name="slam_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
        }],
    )

    mavros_bridge_node = Node(
        package="mavros_bridge",
        executable="mavros_bridge_node",
        name="mavros_bridge_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
            "fcu_url": fcu_url,
            "publish_drone_pose": False,
            "power_module": "PM02",
            "esc_model": "T-Motor F55A Pro III 4-in-1",
            "battery_cells": 6,
            "battery_capacity_mah": 10000,
            "battery_nominal_voltage": 22.2,
        }],
    )

    detection_node = Node(
        package="detection_node",
        executable="detection_node",
        name="detection_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "inference_backend": inference_backend,
            "hailo_device": hailo_device,
            "hailo_hef_path": hailo_hef_path,
            "rgb_confidence_threshold": 0.50,
            "thermal_confidence_threshold": 0.55,
            "thermal_sensor_model": "MLX90640",
            "use_flir_yolo_for_mlx90640": False,
            "thermal_topic": "/thermal_yolo_detections",
        }],
    )

    mlx90640_thermal_node = Node(
        package="detection_node",
        executable="mlx90640_thermal_node",
        name="mlx90640_thermal_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
            "sensor_mode": thermal_sensor_mode,
            "i2c_bus": mlx90640_i2c_bus,
            "i2c_address": mlx90640_i2c_address,
            "refresh_rate_hz": 8.0,
            "emissivity": 0.95,
        }],
    )

    tracker_node = Node(
        package="tracker_node",
        executable="tracker",
        name="tracker_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    fusion_node = Node(
        package="fusion_node",
        executable="fusion",
        name="fusion_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    grid_mapper_node = Node(
        package="grid_mapper_node",
        executable="grid_mapper",
        name="grid_mapper_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    corridor_classifier_node = Node(
        package="corridor_classifier",
        executable="corridor_classifier_node",
        name="corridor_classifier_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    exploration_node = Node(
        package="exploration_node",
        executable="exploration_node",
        name="exploration_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
            "max_linear_speed": 0.6,
            "max_yaw_rate": 0.8,
        }],
    )

    failsafe_node = Node(
        package="failsafe_node",
        executable="failsafe_node",
        name="failsafe_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
            "battery_nominal_voltage": 22.2,
            "battery_critical_voltage": 20.4,
        }],
    )

    mission_manager_node = Node(
        package="mission_manager",
        executable="mission_manager_node",
        name="mission_manager_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "operating_profile": profile,
            "auto_start": auto_start,
            "max_survivors": max_survivors,
            "battery_nominal_voltage": 22.2,
            "lidar_availability": lidar_availability,
            "rgb_camera_availability": rgb_availability,
            "stereo_camera_availability": stereo_availability,
            "optical_flow_availability": flow_availability,
            "rangefinder_availability": rangefinder_availability,
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        auto_start_arg,
        max_survivors_arg,
        profile_arg,
        fcu_url_arg,
        lidar_availability_arg,
        rgb_availability_arg,
        stereo_availability_arg,
        flow_availability_arg,
        rangefinder_availability_arg,
        inference_backend_arg,
        hailo_device_arg,
        hailo_hef_path_arg,
        thermal_sensor_mode_arg,
        mlx90640_i2c_bus_arg,
        mlx90640_i2c_address_arg,
        slam_node,
        mavros_bridge_node,
        detection_node,
        mlx90640_thermal_node,
        tracker_node,
        fusion_node,
        grid_mapper_node,
        corridor_classifier_node,
        exploration_node,
        failsafe_node,
        mission_manager_node,
    ])
