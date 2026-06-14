from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle_id", default_value="1"),
        DeclareLaunchArgument(
            "waypoint_csv",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "waypoints",
                "practice_centerline.csv",
            ]),
        ),
        DeclareLaunchArgument("lookahead_distance", default_value="1.2"),
        DeclareLaunchArgument("target_throttle", default_value="0.25"),
        DeclareLaunchArgument("steering_gain", default_value="1.0"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="pure_pursuit_controller",
            name="autodrive_pure_pursuit_controller",
            output="screen",
            parameters=[{
                "vehicle_id": ParameterValue(LaunchConfiguration("vehicle_id"), value_type=int),
                "waypoint_csv": LaunchConfiguration("waypoint_csv"),
                "lookahead_distance": ParameterValue(LaunchConfiguration("lookahead_distance"), value_type=float),
                "target_throttle": ParameterValue(LaunchConfiguration("target_throttle"), value_type=float),
                "steering_gain": ParameterValue(LaunchConfiguration("steering_gain"), value_type=float),
            }],
        ),
    ])
