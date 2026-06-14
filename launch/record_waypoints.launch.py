from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle_id", default_value="1"),
        DeclareLaunchArgument("output_csv", default_value="waypoints/practice_manual_raw.csv"),
        DeclareLaunchArgument("min_distance", default_value="0.05"),
        DeclareLaunchArgument("record_hz", default_value="20.0"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="waypoint_recorder",
            name="autodrive_waypoint_recorder",
            output="screen",
            parameters=[{
                "vehicle_id": ParameterValue(LaunchConfiguration("vehicle_id"), value_type=int),
                "output_csv": LaunchConfiguration("output_csv"),
                "min_distance": ParameterValue(LaunchConfiguration("min_distance"), value_type=float),
                "record_hz": ParameterValue(LaunchConfiguration("record_hz"), value_type=float),
            }],
        ),
    ])
