"""Demo dashboard: open http://<robot-ip>:8080 in a browser on the same network.

    ros2 launch g1_autonomy dashboard.launch.py map_pcd:=~/maps/<map>.pcd
    ros2 launch g1_autonomy dashboard.launch.py allow_control:=false   # view only
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        "port": "8080",
        "map_pcd": "none",
        "map_pcd_floor": "auto",
        "allow_control": "true",
        "people": "true",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
            Node(package="g1_autonomy", executable="dashboard", name="dashboard",
                 output="screen",
                 parameters=[{"port": LaunchConfiguration("port"),
                              "map_pcd": LaunchConfiguration("map_pcd"),
                              "map_pcd_floor": LaunchConfiguration("map_pcd_floor"),
                              "allow_control": LaunchConfiguration("allow_control"),
                              "people": LaunchConfiguration("people")}]),
        ])
