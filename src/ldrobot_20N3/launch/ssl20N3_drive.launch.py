import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('ssl20N3_drive'),
        'config',
        'param.yaml'
    )

    return LaunchDescription([
        Node(
            package='ssl20N3_drive',
            executable='ssl20N3_drive_node',
            name='ssl20N3_drive_node',
            output='screen',
            parameters=[config]
        )
    ])