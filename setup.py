import os
from glob import glob

from setuptools import setup

package_name = "autodrive_roboracer_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share", package_name, "waypoints"), glob("waypoints/*")),
    ],
    install_requires=["setuptools", "numpy", "PyYAML", "casadi"],
    zip_safe=True,
    maintainer="kimjunha",
    maintainer_email="kimjunha@example.com",
    description="AutoDRIVE RoboRacer waypoint tools and pure pursuit controller.",
    license="BSD-2-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "map_calibrator = autodrive_roboracer_navigation.map_calibrator:main",
            "waypoint_recorder = autodrive_roboracer_navigation.waypoint_recorder:main",
            "smooth_waypoints = autodrive_roboracer_navigation.smooth_waypoints:main",
            "waypoint_editor = autodrive_roboracer_navigation.waypoint_editor:main",
            "pure_pursuit_controller = autodrive_roboracer_navigation.pure_pursuit_controller:main",
            "waypoint_visualizer = autodrive_roboracer_navigation.waypoint_visualizer:main",
            "ghost_opponent_node = autodrive_roboracer_navigation.ghost_opponent_node:main",
            "overtaking_controller = autodrive_roboracer_navigation.overtaking_controller:main",
            "benchmark_monitor = autodrive_roboracer_navigation.benchmark_monitor:main",
            "roboracer_tf_bridge = autodrive_roboracer_navigation.roboracer_tf_bridge:main",
        ],
    },
)
