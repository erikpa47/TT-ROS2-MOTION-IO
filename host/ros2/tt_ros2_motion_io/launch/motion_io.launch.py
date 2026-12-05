import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("tt_ros2_motion_io")
    config_file = os.path.join(package_share, "config", "motion_io.yaml")
    return LaunchDescription(
        [
            Node(
                package="tt_ros2_motion_io",
                executable="motion_io_node",
                name="tt_ros2_motion_io",
                output="screen",
                parameters=[config_file],
            )
        ]
    )
