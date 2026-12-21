"""One-shot video demo: Gazebo + Nav2 + HUD + RViz + scripted CHANSI mission.

  ros2 launch chansi_bringup demo.launch.py                       # full story
  ros2 launch chansi_bringup demo.launch.py scenario:=delivery
  ros2 launch chansi_bringup demo.launch.py scenario:=codeblue
  ros2 launch chansi_bringup demo.launch.py scenario:=evacuation
  ros2 launch chansi_bringup demo.launch.py inject_dose_error:=true auto_auth:=false
  ros2 launch chansi_bringup demo.launch.py mission:=false        # just the sim + nav (teleop / RViz goals)
  ros2 launch chansi_bringup demo.launch.py rviz_isolated:=true   # flicker-free RViz for recording
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_rviz(context):
    config = os.path.join(get_package_share_directory("chansi_bringup"), "rviz", "chansi.rviz")
    env = {"QT_QPA_PLATFORM": "xcb"}   # RViz cannot render natively on Wayland
    isolated = IfCondition(LaunchConfiguration("rviz_isolated")).evaluate(context)
    if isolated:
        # On a Wayland desktop the 3D view flashes black when RViz shares the desktop's Xwayland.
        # Give it an X server of its own, in a window exactly the size of the recording.
        width, height = LaunchConfiguration("rviz_size").perform(context).split("x")
        display = next(f":{n}" for n in range(7, 100) if not os.path.exists(f"/tmp/.X11-unix/X{n}"))
        env["DISPLAY"] = display
        with open(config) as f:
            text = f.read().split("Window Geometry:")[0]
        text += f"Window Geometry:\n  X: 0\n  Y: 0\n  Width: {width}\n  Height: {height}\n"
        config = os.path.join(tempfile.mkdtemp(prefix="chansi_rviz_"), "chansi.rviz")
        with open(config, "w") as f:
            f.write(text)
    rviz = Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", config],
                parameters=[{"use_sim_time": True}], additional_env=env)
    if not isolated:
        return [rviz]
    xwayland = ExecuteProcess(cmd=["Xwayland", display, "-geometry", f"{width}x{height}", "-decorate"],
                              output="log")
    return [xwayland, TimerAction(period=2.0, actions=[rviz])]


def generate_launch_description():
    bring = get_package_share_directory("chansi_bringup")
    L = LaunchConfiguration
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bring, "launch", "sim.launch.py")),
        launch_arguments={"gui": L("gui")}.items())
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bring, "launch", "nav.launch.py")))
    st = {"use_sim_time": True}
    helpers = [
        Node(package="chansi_mission", executable="vitals_sim", output="screen", parameters=[st]),
        Node(package="chansi_mission", executable="uvc_dose", output="screen", parameters=[st]),
        Node(package="chansi_mission", executable="hud", output="screen", parameters=[st]),
        OpaqueFunction(function=start_rviz, condition=IfCondition(L("rviz"))),
    ]
    mission = Node(
        package="chansi_mission", executable="mission", output="screen",
        condition=IfCondition(L("mission")),
        parameters=[st, {
            "scenario": L("scenario"),
            "auto_auth": ParameterValue(L("auto_auth"), value_type=bool),
            "inject_dose_error": ParameterValue(L("inject_dose_error"), value_type=bool),
            "tts": ParameterValue(L("tts"), value_type=bool),
        }])
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rviz_isolated", default_value="false"),
        DeclareLaunchArgument("rviz_size", default_value="1920x1080"),   # used by rviz_isolated
        DeclareLaunchArgument("mission", default_value="true"),
        DeclareLaunchArgument("scenario", default_value="full",
                              choices=["full", "delivery", "codeblue", "evacuation"]),
        DeclareLaunchArgument("auto_auth", default_value="true"),
        DeclareLaunchArgument("inject_dose_error", default_value="false"),
        DeclareLaunchArgument("tts", default_value="false"),
        sim,
        TimerAction(period=6.0, actions=[nav]),
        TimerAction(period=4.0, actions=helpers),
        TimerAction(period=15.0, actions=[mission]),
    ])
