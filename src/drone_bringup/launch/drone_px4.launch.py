from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=""),
        Node(
            package="drone_px4_node",
            executable="drone_px4_node",
            name="drone_px4_node",
            output="screen",
            parameters=[config],
        ),
    ])
