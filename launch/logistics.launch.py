import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")
    logistics_config = os.path.join(pkg_share, "config", "logistics_locations.yaml")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation /clock",
    )
    keep_box_attached_arg = DeclareLaunchArgument(
        "keep_box_attached",
        default_value="false",
        description="Keep box kinematically synced to cargo_deck during transit (false = pure Gazebo physics)",
    )
    return_home_arg = DeclareLaunchArgument(
        "return_home_after_drop",
        default_value="false",
        description="Automatically return AMMR to home pose after unloading at Drop_Station",
    )

    logistics_node = Node(
        package="diff_drive_lab",
        executable="logistics_task_manager_node",
        name="logistics_task_manager",
        output="screen",
        parameters=[
            logistics_config,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "keep_box_attached": LaunchConfiguration("keep_box_attached"),
                "return_home_after_drop": LaunchConfiguration("return_home_after_drop"),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        keep_box_attached_arg,
        return_home_arg,
        logistics_node,
    ])
