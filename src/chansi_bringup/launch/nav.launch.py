"""Localization (map_server + AMCL) and Nav2 navigation servers for CHANSI.

Starts only the servers the demo needs (no docking/route/collision-monitor servers), so the
params file stays small and the same launch works across Jazzy point releases.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bring = get_package_share_directory("chansi_bringup")
    gzpkg = get_package_share_directory("chansi_gazebo")
    params = LaunchConfiguration("params")
    map_yaml = LaunchConfiguration("map")
    common = [params, {"use_sim_time": True}]
    remap_tf = [("/tf", "tf"), ("/tf_static", "tf_static")]

    def lnode(pkg, exe, name, extra_params=None, remaps=None):
        return Node(package=pkg, executable=exe, name=name, output="screen",
                    parameters=common + ([extra_params] if extra_params else []),
                    remappings=remap_tf + (remaps or []))

    loc_nodes = ["map_server", "amcl"]
    nav_nodes = ["controller_server", "planner_server", "behavior_server", "velocity_smoother",
                 "bt_navigator"]
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=os.path.join(bring, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("map", default_value=os.path.join(gzpkg, "maps", "hospital.yaml")),

        lnode("nav2_map_server", "map_server", "map_server", {"yaml_filename": map_yaml}),
        lnode("nav2_amcl", "amcl", "amcl"),

        lnode("nav2_controller", "controller_server", "controller_server",
              remaps=[("cmd_vel", "cmd_vel_nav")]),
        lnode("nav2_planner", "planner_server", "planner_server"),
        lnode("nav2_behaviors", "behavior_server", "behavior_server",
              remaps=[("cmd_vel", "cmd_vel_nav")]),
        lnode("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother",
              remaps=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]),
        lnode("nav2_bt_navigator", "bt_navigator", "bt_navigator"),

        # Give DDS discovery time to settle first: a manager that calls change_state right after its
        # servers start can miss the reply and then hang the whole bringup.
        TimerAction(period=3.0, actions=[
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_localization", output="screen",
                 parameters=[{"use_sim_time": True, "autostart": True, "node_names": loc_nodes}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_navigation", output="screen",
                 parameters=[{"use_sim_time": True, "autostart": True, "node_names": nav_nodes}]),
        ]),
    ])
