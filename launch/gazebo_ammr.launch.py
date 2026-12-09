import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    xacro_file = os.path.join(pkg_share, "urdf", "xacro", "ammr.urdf.xacro")
    controllers_yaml = os.path.join(pkg_share, "config", "ammr_controllers.yaml")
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
    use_3d_lidar = LaunchConfiguration("use_3d_lidar")
    use_lidar_merger = LaunchConfiguration("use_lidar_merger")
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")
    z_pose = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    # Process Xacro into URDF XML
    robot_description_content = ParameterValue(
        Command([
            "xacro ",
            xacro_file,
            " use_3d_lidar:=",
            use_3d_lidar,
            " controllers_yaml:=",
            controllers_yaml,
        ]),
        value_type=str,
    )

    # Force Qt XCB backend and Gazebo Classic 11 system resource paths
    # (prevents Wayland/OGRE crash and missing Gazebo/shadow_caster / RTShaderLib
    # when /usr/share/gazebo/setup.sh has not been sourced manually)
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
        value="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
    )
    append_gazebo_model_path = AppendEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value="/usr/share/gazebo-11/models",
    )
    set_ogre_resource_path = SetEnvironmentVariable(
        name="OGRE_RESOURCE_PATH",
        value="/usr/lib/x86_64-linux-gnu/OGRE-1.9.0",
    )

    # Launch Gazebo Classic 11
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world,
            "gui": gui,
        }.items(),
    )

    # Robot State Publisher (synchronized with /clock)
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "robot_description": robot_description_content,
        }],
    )

    # Spawn AMMR entity in Gazebo Classic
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

    # Spawn ros2_control controllers sequentially after robot entity spawns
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

    load_jsb_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity_node,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    load_diff_drive_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    # Dual 2D LiDAR 360-degree Merger Node (base_link frame, self-hit filtered)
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
        use_lidar_merger_arg,
        gui_arg,
        world_arg,
        x_pose_arg,
        y_pose_arg,
        z_pose_arg,
        yaw_arg,
        gazebo,
        robot_state_publisher_node,
        spawn_entity_node,
        load_jsb_after_spawn,
        load_diff_drive_after_jsb,
        dual_lidar_merger_node,
    ])
