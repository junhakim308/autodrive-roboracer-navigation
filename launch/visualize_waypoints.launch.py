from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "waypoint_csv",
            default_value=PathJoinSubstitution([
                FindPackageShare("autodrive_roboracer_navigation"),
                "waypoints",
                "practice_centerline.csv",
            ]),
        ),
        DeclareLaunchArgument("frame_id", default_value="world"),
        Node(
            package="autodrive_roboracer_navigation",
            executable="waypoint_visualizer",
            name="autodrive_waypoint_visualizer",
            output="screen",
            parameters=[{
                "waypoint_csv": LaunchConfiguration("waypoint_csv"),
                "frame_id": LaunchConfiguration("frame_id"),
            }],
        ),
    ])
