"""Everything for a demo in one launch: bringup (walking, guard, depth, camera view), Nav2 with
the 2D map, and the dashboard. Ctrl-C stops all of it (the bridge sends a final stop).

    ros2 launch g1_autonomy demo.launch.py
    ros2 launch g1_autonomy demo.launch.py backend:=dry_run      # page and planning, no walking
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("g1_autonomy")
    lc = LaunchConfiguration

    def include(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="unitree"),
        DeclareLaunchArgument("network_interface", default_value="eth0"),
        DeclareLaunchArgument("map", default_value=os.path.expanduser("~/maps/room.yaml")),
        DeclareLaunchArgument("map_pcd", default_value=os.path.expanduser("~/maps/mapping_points.pcd")),
        DeclareLaunchArgument("camera_view", default_value="true"),
        DeclareLaunchArgument("bt", default_value="retry"),
        include("bringup.launch.py", {"backend": lc("backend"),
                                      "network_interface": lc("network_interface"),
                                      "use_depth": "true", "camera_view": lc("camera_view")}),
        include("dashboard.launch.py", {"map_pcd": lc("map_pcd")}),
        # Nav2 a few seconds later, once the robot pose (TF) is flowing: starting it at the same
        # time is what caused "Failed to change state ... Aborting bringup" before.
        TimerAction(period=6.0, actions=[include("nav.launch.py", {"map": lc("map"), "bt": lc("bt")})]),
    ])
