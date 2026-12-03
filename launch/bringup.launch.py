"""SLAM adapter + safety layers. Unitree's SLAM service must be in relocation (or mapping)
mode first: python3 tools/slam_tool.py reloc /home/unitree/<map>.pcd

Chain:  Unitree SLAM -> slam_adapter -> TF map->base_link, /g1/odom, /g1/points_base
        Nav2 /cmd_vel -> obstacle_guard -> /cmd_vel_guarded -> cmd_vel_bridge -> robot
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    use_guard = arg("use_guard").lower() == "true"
    mode = arg("slam_mode")
    if mode not in ("relocation", "mapping"):
        raise RuntimeError("slam_mode must be 'relocation' or 'mapping'")
    cfg = os.path.join(get_package_share_directory("g1_autonomy"), "config", "g1_safety.yaml")

    # slam_adapter parameters: defaults < calibration file < explicit sensor_height argument
    adapter = [{"odom_topic": "/unitree/slam_%s/odom" % mode,
                "cloud_topic": "/unitree/slam_%s/points" % mode}]
    calib = os.path.expanduser(arg("calibration_file"))
    if os.path.isfile(calib):
        adapter.append(calib)
    if arg("sensor_height"):
        adapter.append({"sensor_height": float(arg("sensor_height"))})

    actions = [
        Node(package="g1_autonomy", executable="slam_adapter", name="slam_adapter",
             output="screen", parameters=adapter),
        Node(package="g1_autonomy", executable="cmd_vel_bridge", name="cmd_vel_bridge",
             output="screen",
             parameters=[cfg, {"backend": arg("backend"),
                               "network_interface": arg("network_interface"),
                               "input_topic": "/cmd_vel_guarded" if use_guard else "/cmd_vel"}]),
    ]
    if arg("use_depth").lower() == "true":
        actions.append(
            Node(package="g1_autonomy", executable="depth_obstacles", name="depth_obstacles",
                 output="screen", parameters=[cfg]))
    if arg("camera_view").lower() == "true":
        # pictures come from Unitree's videohub service (it owns the colour camera)
        actions.append(
            Node(package="g1_autonomy", executable="camera_sender", output="screen",
                 arguments=["--iface", arg("network_interface")]))
    if arg("backend") == "unitree":
        # Unitree SDK in its own process: it cannot share a process with ROS 2 Foxy
        actions.append(
            Node(package="g1_autonomy", executable="loco_sender", output="screen",
                 arguments=["--iface", arg("network_interface")]))
    if use_guard:
        actions.append(
            Node(package="g1_autonomy", executable="obstacle_guard", name="obstacle_guard",
                 output="screen", parameters=[cfg]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="dry_run",
                              description="dry_run (log only) or unitree (drives the robot)"),
        DeclareLaunchArgument("network_interface", default_value="eth0"),
        DeclareLaunchArgument("use_guard", default_value="true"),
        DeclareLaunchArgument("use_depth", default_value="false",
                              description="true = head depth camera for near and low obstacles"),
        DeclareLaunchArgument("camera_view", default_value="false",
                              description="true = also stream the colour camera to the dashboard"),
        DeclareLaunchArgument("slam_mode", default_value="relocation",
                              description="relocation (saved map) or mapping"),
        DeclareLaunchArgument("sensor_height", default_value="",
                              description="override; normally taken from the calibration file"),
        DeclareLaunchArgument("calibration_file",
                              default_value="~/.g1_autonomy/lidar_calibration.yaml",
                              description="written by tools/calibrate_lidar.py"),
        OpaqueFunction(function=_setup),
    ])
