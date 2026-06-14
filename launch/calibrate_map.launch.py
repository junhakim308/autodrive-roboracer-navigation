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
        DeclareLaunchArgument("output", default_value="maps/practice_calibration.yaml"),
        DeclareLaunchArgument("odom_topic", default_value="/autodrive/roboracer_1/odom"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="map_calibrator",
            name="map_calibrator",
            output="screen",
            arguments=[
                "--image", LaunchConfiguration("image"),
                "--output", LaunchConfiguration("output"),
                "--odom-topic", LaunchConfiguration("odom_topic"),
            ],
        ),
    ])
