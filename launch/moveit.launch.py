import os
import re

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")
    xacro_file = os.path.join(pkg_share, "urdf", "xacro", "ammr.urdf.xacro")
    controllers_yaml = os.path.join(pkg_share, "config", "ammr_controllers.yaml")
    moveit_dir = os.path.join(pkg_share, "config", "moveit")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation /clock",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch an additional RViz2 window for MoveIt MotionPlanning",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")

    set_qt_qpa_platform = SetEnvironmentVariable(
        name="QT_QPA_PLATFORM",
        value="xcb",
    )

    # Expand URDF (with UR5e arm enabled)
    doc = xacro.process_file(
        xacro_file,
        mappings={
            "use_3d_lidar": "false",
            "use_arm": "true",
            "controllers_yaml": controllers_yaml,
        },
    )
    robot_description_xml = re.sub(r"<!--.*?-->", "", doc.toxml(), flags=re.DOTALL)

    with open(os.path.join(moveit_dir, "ammr.srdf"), "r", encoding="utf-8") as f:
        robot_description_semantic_xml = f.read()

    kinematics_yaml = _load_yaml(os.path.join(moveit_dir, "kinematics.yaml"))
    joint_limits_yaml = _load_yaml(os.path.join(moveit_dir, "joint_limits.yaml"))
    ompl_yaml = _load_yaml(os.path.join(moveit_dir, "ompl_planning.yaml"))
    moveit_controllers_yaml = _load_yaml(os.path.join(moveit_dir, "moveit_controllers.yaml"))

    move_group_params = {
        "use_sim_time": use_sim_time,
        "robot_description": robot_description_xml,
        "robot_description_semantic": robot_description_semantic_xml,
        "robot_description_kinematics": kinematics_yaml,
        "robot_description_planning": joint_limits_yaml,
        "planning_pipelines": ["ompl"],
        "ompl": ompl_yaml,
        "trajectory_execution": {
            "manage_controllers": False,
            "allowed_execution_duration_scaling": 3.0,
            "allowed_goal_duration_margin": 2.0,
            "allowed_start_tolerance": 0.15,
        },
        "planning_scene_monitor": {
            "publish_planning_scene": True,
            "publish_geometry_updates": True,
            "publish_state_updates": True,
            "publish_transforms_updates": True,
        },
    }
    move_group_params.update(moveit_controllers_yaml)

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="moveit_rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        parameters=[{
            "use_sim_time": use_sim_time,
            "robot_description": robot_description_xml,
            "robot_description_semantic": robot_description_semantic_xml,
            "robot_description_kinematics": kinematics_yaml,
        }],
    )

    return LaunchDescription([
        set_qt_qpa_platform,
        use_sim_time_arg,
        use_rviz_arg,
        move_group_node,
        rviz_node,
    ])
