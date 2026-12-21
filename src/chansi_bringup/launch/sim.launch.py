"""Gazebo Harmonic + CHANSI robot + ROS bridge.

  ros2 launch chansi_bringup sim.launch.py            # GUI
  ros2 launch chansi_bringup sim.launch.py gui:=false # server only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("chansi_description")
    gzpkg = get_package_share_directory("chansi_gazebo")
    bring = get_package_share_directory("chansi_bringup")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    x, y, yaw = LaunchConfiguration("x"), LaunchConfiguration("y"), LaunchConfiguration("yaw")

    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(desc, "urdf", "chansi.urdf.xacro")]), value_type=str)

    # Server and GUI are started separately. A combined `gz sim <world>` waits for its GUI to announce
    # the world in a single message; when that message is lost the server hangs and never loads it.
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": "-g -v 2", "on_exit_shutdown": "true"}.items(),
        condition=IfCondition(gui))
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": ["-r -s -v 2 ", world], "on_exit_shutdown": "true"}.items())

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(gzpkg, "worlds", "hospital.sdf")),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("x", default_value="-11.25"),
        DeclareLaunchArgument("y", default_value="-6.55"),
        DeclareLaunchArgument("yaw", default_value="1.5708"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(gzpkg, "worlds")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(desc)),
        gz_server,
        gz_gui,
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", "hospital", "-topic", "robot_description", "-name", "chansi",
                        "-x", x, "-y", y, "-z", "0.02", "-Y", yaw]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(bring, "config", "bridge.yaml"),
                          "use_sim_time": True}]),
        Node(package="chansi_mission", executable="mecanum_kinematics", output="screen",
             parameters=[{"use_sim_time": True}]),
    ])
