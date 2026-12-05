from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="tt_ros2_motion_io",
                executable="motion_io_node",
                name="tt_ros2_motion_io",
                output="screen",
                parameters=["config/motion_io.yaml"],
            )
        ]
    )
