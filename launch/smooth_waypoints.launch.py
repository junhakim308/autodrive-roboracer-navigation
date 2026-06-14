from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("input", default_value="waypoints/practice_manual_raw.csv"),
        DeclareLaunchArgument("output", default_value="waypoints/practice_centerline.csv"),
        DeclareLaunchArgument("spacing", default_value="0.25"),
        DeclareLaunchArgument("min_input_distance", default_value="0.10"),
        DeclareLaunchArgument("smooth_passes", default_value="3"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="smooth_waypoints",
            name="autodrive_smooth_waypoints",
            output="screen",
            arguments=[
                "--input", LaunchConfiguration("input"),
                "--output", LaunchConfiguration("output"),
                "--spacing", LaunchConfiguration("spacing"),
                "--min-input-distance", LaunchConfiguration("min_input_distance"),
                "--smooth-passes", LaunchConfiguration("smooth_passes"),
            ],
        ),
    ])
