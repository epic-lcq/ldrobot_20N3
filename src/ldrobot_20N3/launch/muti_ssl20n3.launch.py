import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_lidar_node(*, name: str, port: str, frame_id: str, scan_topic: str, lidar_model):

    pkg_share = get_package_share_directory("ssl20N3_drive")
    config = os.path.join(pkg_share, "config", "param.yaml")

    return Node(
        package="ssl20N3_drive",
        executable="ssl20N3_drive_node",
        name=name,
        output="screen",
        parameters=[
            config,
            {
                "line_laser_port_name": port,
                "line_laser_frame_id": frame_id,
                "lidar_model": lidar_model,
            },
        ],
        # 避免多实例话题冲突：li_scan -> li_scan_1 / li_scan_2 / ...
        remappings=[("li_scan", scan_topic)],
    )


def generate_launch_description():
    # 可用 launch 参数统一控制型号；串口/话题等一般按设备静态配置更直观
    lidar_model = LaunchConfiguration("lidar_model")

    # ===== 在这里按需增加/修改设备（复制一段即可）=====
    lidar1_node = _make_lidar_node(
        name="ssl20N3_drive_node_1",
        port="/dev/ttyCH9344USB1",
        frame_id="line_drive_frame_1",
        scan_topic="li_scan_1",
        lidar_model="ssl20_n",
    )

    lidar2_node = _make_lidar_node(
        name="ssl20N3_drive_node_2",
        port="/dev/ttyCH9344USB2",
        frame_id="line_drive_frame_2",
        scan_topic="li_scan_2",
        lidar_model="ssl20_n3",
    )


    ld = LaunchDescription(
        [
            DeclareLaunchArgument(
                "lidar_model",
                default_value="auto",
                description="可选：auto / ssl20_n3 / ssl20_n",
            ),
            GroupAction([lidar1_node]),
            GroupAction([lidar2_node]),
        ]
    )

    return ld
