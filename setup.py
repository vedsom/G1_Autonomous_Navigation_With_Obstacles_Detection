import os
from glob import glob

from setuptools import find_packages, setup

package_name = "g1_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "behavior_trees"), glob("behavior_trees/*.xml")),
        (os.path.join("share", package_name, "web"), glob("web/*.html")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="G1 Developer",
    maintainer_email="you@example.com",
    description="Autonomous navigation with obstacle detection for the Unitree G1 EDU",
    license="All rights reserved",
    entry_points={
        "console_scripts": [
            "cmd_vel_bridge = g1_autonomy.cmd_vel_bridge:main",
            "obstacle_guard = g1_autonomy.obstacle_guard:main",
            "slam_adapter = g1_autonomy.slam_adapter:main",
            "loco_sender = g1_autonomy.loco_sender:main",
            "depth_obstacles = g1_autonomy.depth_obstacles:main",
            "dashboard = g1_autonomy.dashboard:main",
            "camera_sender = g1_autonomy.camera_sender:main",
        ],
    },
)
