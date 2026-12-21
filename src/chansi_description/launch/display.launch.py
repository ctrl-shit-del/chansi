"""Inspect the robot model with sliders for every joint (no Gazebo):
   ros2 launch chansi_description display.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory("chansi_description"), "urdf", "chansi.urdf.xacro")
    desc = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2",
             additional_env={"QT_QPA_PLATFORM": "xcb"}),   # RViz cannot render natively on Wayland
    ])
