"""Nav2 for ROS 2 Foxy without nav2_bringup: controller, planner, bt_navigator + lifecycle.

No recoveries server on purpose: the behaviour tree has no back-up / spin recoveries.
Output is /cmd_vel, read by obstacle_guard and then cmd_vel_bridge (bringup.launch.py).

map:=<file>.yaml (optional, made with `pcd_tool.py to2d`) adds the room's walls to the
global (planning) costmap through a static layer and starts a map server. Without it the
global costmap is a rolling window of what the LiDAR sees now, as before.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def add_static_map(params):
    """Turn the rolling global costmap into one sized by the static map. Returns params."""
    gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
    gc["plugins"] = ["static_layer", "obstacle_layer", "inflation_layer"]
    gc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer",
                          "map_subscribe_transient_local": True}
    gc["rolling_window"] = False
    gc.pop("width", None)
    gc.pop("height", None)
    return params


def _setup(context):
    share = get_package_share_directory("g1_autonomy")
    params = LaunchConfiguration("params_file").perform(context) or \
        os.path.join(share, "config", "nav2_params.yaml")
    bt = LaunchConfiguration("bt").perform(context)
    bt_xml = os.path.join(share, "behavior_trees", "g1_nav_%s.xml" % bt)
    if not os.path.isfile(bt_xml):
        raise RuntimeError("unknown bt:=%s (use retry or simple)" % bt)
    map_yaml = os.path.expanduser(LaunchConfiguration("map").perform(context))

    with open(params) as f:
        data = yaml.safe_load(f.read().replace("__BT_XML__", bt_xml))
    managed = ["controller_server", "planner_server", "bt_navigator"]
    actions = []
    if map_yaml:
        if not os.path.isfile(map_yaml):
            raise RuntimeError("map file not found: %s" % map_yaml)
        data = add_static_map(data)
        managed = ["map_server"] + managed
        actions.append(
            Node(package="nav2_map_server", executable="map_server", name="map_server",
                 output="screen",
                 parameters=[{"yaml_filename": map_yaml, "use_sim_time": False}]))

    tmp = tempfile.NamedTemporaryFile("w", suffix="_nav2_params.yaml", delete=False)
    yaml.safe_dump(data, tmp, default_flow_style=False)
    tmp.close()
    p = tmp.name

    return actions + [
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             output="screen", parameters=[p], remappings=[("odom", "/g1/odom")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             output="screen", parameters=[p]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             output="screen", parameters=[p]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True, "node_names": managed}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value="",
                              description="override the default nav2_params.yaml"),
        DeclareLaunchArgument("bt", default_value="retry",
                              description="behaviour tree: retry (default, clears costmaps and retries 3x) or simple"),
        DeclareLaunchArgument("map", default_value="",
                              description="2D map .yaml from pcd_tool.py to2d (optional)"),
        OpaqueFunction(function=_setup),
    ])
