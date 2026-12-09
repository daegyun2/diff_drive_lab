import os
import re

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _create_robot_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory("diff_drive_lab")
    xacro_file = os.path.join(pkg_share, "urdf", "xacro", "ammr.urdf.xacro")
    controllers_yaml = os.path.join(pkg_share, "config", "ammr_controllers.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_3d_lidar = LaunchConfiguration("use_3d_lidar").perform(context)
    use_arm = LaunchConfiguration("use_arm").perform(context)
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    # Expand Xacro and strip XML comments so third-party UR comments containing ': '
    # never break gazebo_ros2_control's rcl_parse_arguments in ROS 2 Humble.
    doc = xacro.process_file(
        xacro_file,
        mappings={
            "use_3d_lidar": use_3d_lidar,
            "use_arm": use_arm,
            "controllers_yaml": controllers_yaml,
        },
    )
    robot_description_xml = re.sub(r"<!--.*?-->", "", doc.toxml(), flags=re.DOTALL)

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "robot_description": robot_description_xml,
        }],
    )

    spawn_entity_node = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", "u_shaped_ammr",
            "-x", x_pose,
            "-y", y_pose,
            "-z", z_pose,
            "-Y", yaw,
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_base_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    actions = [
        robot_state_publisher_node,
        spawn_entity_node,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity_node,
                on_exit=[joint_state_broadcaster_spawner],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[diff_drive_controller_spawner],
            )
        ),
    ]

    if use_arm.lower() == "true":
        arm_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "arm_controller",
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        )
        gripper_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "gripper_controller",
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        )
        actions.extend([
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=diff_drive_controller_spawner,
                    on_exit=[arm_controller_spawner],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=arm_controller_spawner,
                    on_exit=[gripper_controller_spawner],
                )
            ),
        ])

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    merger_yaml = os.path.join(pkg_share, "config", "dual_lidar_merger.yaml")
    default_world = os.path.join(pkg_share, "worlds", "factory_rack.world")

    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation /clock",
    )
    use_3d_lidar_arg = DeclareLaunchArgument(
        "use_3d_lidar",
        default_value="false",
        description="Enable top 3D LiDAR plugin (disabled by default to preserve RTF on iGPU)",
    )
    use_arm_arg = DeclareLaunchArgument(
        "use_arm",
        default_value="true",
        description="Mount UR5e 6-DOF manipulator + parallel gripper on rear arm_mount_link",
    )
    use_lidar_merger_arg = DeclareLaunchArgument(
        "use_lidar_merger",
        default_value="true",
        description="Launch dual_lidar_merger_node to publish 360-degree merged /scan",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Set to false to run Gazebo Classic headless",
    )
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=default_world,
        description="Full path to Gazebo Classic world file",
    )
    x_pose_arg = DeclareLaunchArgument("x_pose", default_value="0.0", description="Initial X pose (m)")
    y_pose_arg = DeclareLaunchArgument("y_pose", default_value="0.0", description="Initial Y pose (m)")
    z_pose_arg = DeclareLaunchArgument("z_pose", default_value="0.05", description="Initial Z pose (m)")
    yaw_arg = DeclareLaunchArgument("yaw", default_value="0.0", description="Initial yaw angle (rad)")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_lidar_merger = LaunchConfiguration("use_lidar_merger")
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")

    # Force Qt XCB backend and Gazebo Classic 11 system resource paths
    set_qt_qpa_platform = SetEnvironmentVariable(
        name="QT_QPA_PLATFORM",
        value="xcb",
    )
    append_gazebo_resource_path = AppendEnvironmentVariable(
        name="GAZEBO_RESOURCE_PATH",
        value="/usr/share/gazebo-11",
    )
    append_gazebo_plugin_path = AppendEnvironmentVariable(
        name="GAZEBO_PLUGIN_PATH",
        value=os.path.join(get_package_prefix("diff_drive_lab"), "lib")
        + ":/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
    )
    append_gazebo_model_path = AppendEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value="/usr/share/gazebo-11/models",
    )
    set_ogre_resource_path = SetEnvironmentVariable(
        name="OGRE_RESOURCE_PATH",
        value="/usr/lib/x86_64-linux-gnu/OGRE-1.9.0",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world,
            "gui": gui,
        }.items(),
    )

    dual_lidar_merger_node = Node(
        package="diff_drive_lab",
        executable="dual_lidar_merger_node",
        name="dual_lidar_merger_node",
        output="screen",
        condition=IfCondition(use_lidar_merger),
        parameters=[
            merger_yaml,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        set_qt_qpa_platform,
        append_gazebo_resource_path,
        append_gazebo_plugin_path,
        append_gazebo_model_path,
        set_ogre_resource_path,
        use_sim_time_arg,
        use_3d_lidar_arg,
        use_arm_arg,
        use_lidar_merger_arg,
        gui_arg,
        world_arg,
        x_pose_arg,
        y_pose_arg,
        z_pose_arg,
        yaw_arg,
        gazebo,
        OpaqueFunction(function=_create_robot_nodes),
        dual_lidar_merger_node,
    ])
