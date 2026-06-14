from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "image",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "maps",
                "practice_topdown.png",
            ]),
        ),
        DeclareLaunchArgument("calibration", default_value="maps/practice_calibration.yaml"),
        DeclareLaunchArgument("output", default_value="waypoints/practice_centerline.csv"),
        DeclareLaunchArgument("spacing", default_value="0.25"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="waypoint_editor",
            name="waypoint_editor",
            output="screen",
            arguments=[
                "--image", LaunchConfiguration("image"),
                "--calibration", LaunchConfiguration("calibration"),
                "--output", LaunchConfiguration("output"),
                "--spacing", LaunchConfiguration("spacing"),
            ],
        ),
    ])
