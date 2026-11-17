"""Laser projection node with the hand-measured four-corner calibration.

Defaults reproduce the command from the README notes. Examples:
  ros2 launch laser_projection_ros laser_projection.launch.py
  ros2 launch laser_projection_ros laser_projection.launch.py render_rate_hz:=30
  ros2 launch laser_projection_ros laser_projection.launch.py render_rate_hz:=30 stream_frames:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    "backend": "helios",
    "helios_library": "/home/agx/helios_dac/sdk/cpp/shared_library/libHeliosDacAPI.so.timeoutfix",
    "scan_rate": "20000",
    "point_spacing": "0.01",
    "robot_width": "0.45",
    "render_rate_hz": "0",       # 0 = draw once per /plan (original behaviour)
    "stream_frames": "false",    # true needs render_rate_hz > 0
    # Experimental intent indicators
    "path_style": "rails",       # rails | chevrons | none
    "turn_arrow": "false",       # curved arrow when the path turns > turn_threshold_deg
    "stop_line": "false",        # bar across the goal once it is within stop_line_range
}


def generate_launch_description():
    calibration = os.path.join(
        get_package_share_directory("laser_projection_ros"), "calibration", "calibration.yaml")
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in ARGS.items()]
        + [DeclareLaunchArgument("calibration_file", default_value=calibration),
           Node(
               package="laser_projection_ros",
               executable="laser_projection_node",
               output="screen",
               parameters=[LaunchConfiguration("calibration_file"),
                           {name: LaunchConfiguration(name) for name in ARGS}],
           )])
