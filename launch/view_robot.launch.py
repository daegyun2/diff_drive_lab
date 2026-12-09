import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")
    urdf_path = os.path.join(pkg_share, "urdf", "diff_drive_robot.urdf")
    param_path = os.path.join(pkg_share, "config", "diff_drive_params.yaml")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description_content = f.read()

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description_content}],
    )

    diff_drive_node = Node(
        package="diff_drive_lab",
        executable="diff_drive_node",
        name="diff_drive_node",
        output="screen",
        parameters=[param_path],
    )

    return LaunchDescription([rsp_node, diff_drive_node])