import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nav2_actions(context, *args, **kwargs):
    pkg_share = get_package_share_directory("diff_drive_lab")
    nav2_bringup_share = get_package_share_directory("nav2_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    slam = LaunchConfiguration("slam").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    planner = LaunchConfiguration("planner").perform(context).strip()
    controller = LaunchConfiguration("controller").perform(context).strip()
    base_params_path = LaunchConfiguration("params_file").perform(context)
    use_composition = LaunchConfiguration("use_composition").perform(context)

    overrides_dir = os.path.join(pkg_share, "config", "nav2_overrides")

    # Resolve final Nav2 parameter YAML (default uses base_params_path directly;
    # non-default planner/controller cleanly swaps GridBased / FollowPath blocks)
    resolved_params_path = base_params_path
    needs_merge = (planner not in ("", "smac2d")) or (controller not in ("", "rpp"))

    if needs_merge:
        with open(base_params_path, "r", encoding="utf-8") as f:
            merged_cfg = yaml.safe_load(f)

        if planner not in ("", "smac2d"):
            planner_override = os.path.join(overrides_dir, f"planner_{planner}.yaml")
            if not os.path.isfile(planner_override):
                raise RuntimeError(
                    f"Unknown planner override '{planner}'. "
                    f"Expected file: {planner_override}"
                )
            with open(planner_override, "r", encoding="utf-8") as f:
                p_cfg = yaml.safe_load(f)
            merged_cfg["planner_server"]["ros__parameters"]["GridBased"] = (
                p_cfg["planner_server"]["ros__parameters"]["GridBased"]
            )

        if controller not in ("", "rpp"):
            controller_override = os.path.join(overrides_dir, f"controller_{controller}.yaml")
            if not os.path.isfile(controller_override):
                raise RuntimeError(
                    f"Unknown controller override '{controller}'. "
                    f"Expected file: {controller_override}"
                )
            with open(controller_override, "r", encoding="utf-8") as f:
                c_cfg = yaml.safe_load(f)
            merged_cfg["controller_server"]["ros__parameters"]["FollowPath"] = (
                c_cfg["controller_server"]["ros__parameters"]["FollowPath"]
            )

        tmp_file = tempfile.NamedTemporaryFile(
            mode="w",
            prefix=f"ammr_nav2_{planner}_{controller}_",
            suffix=".yaml",
            delete=False,
            encoding="utf-8",
        )
        yaml.safe_dump(merged_cfg, tmp_file, sort_keys=False)
        tmp_file.close()
        resolved_params_path = tmp_file.name

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "slam": slam,
            "map": map_yaml,
            "use_sim_time": use_sim_time,
            "params_file": resolved_params_path,
            "autostart": "true",
            "use_composition": use_composition,
        }.items(),
    )

    return [nav2_bringup_launch]


def generate_launch_description():
    pkg_share = get_package_share_directory("diff_drive_lab")

    default_params = os.path.join(pkg_share, "config", "nav2_params.yaml")
    default_map = os.path.join(pkg_share, "maps", "factory_map.yaml")
    rviz_config_file = os.path.join(pkg_share, "rviz", "ammr_nav.rviz")

    set_qt_qpa_platform = SetEnvironmentVariable(
        name="QT_QPA_PLATFORM",
        value="xcb",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use Gazebo simulation /clock",
    )
    slam_arg = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Set True to run live slam_toolbox alongside Nav2 instead of static map + AMCL",
    )
    map_arg = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Full path to static map YAML file (used when slam:=False)",
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Full path to base Nav2 parameters YAML file",
    )
    planner_arg = DeclareLaunchArgument(
        "planner",
        default_value="smac2d",
        description="Global planner preset: smac2d (default) | navfn | theta_star | smac_hybrid | <custom>",
    )
    controller_arg = DeclareLaunchArgument(
        "controller",
        default_value="rpp",
        description="Local controller preset: rpp (default) | dwb | mppi | <custom>",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz2 with AMMR Nav2 visualization config",
    )
    use_composition_arg = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Use Nav2 composed container (recommended on Humble FastDDS to prevent lifecycle RPC timeouts)",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    return LaunchDescription([
        set_qt_qpa_platform,
        use_sim_time_arg,
        slam_arg,
        map_arg,
        params_file_arg,
        planner_arg,
        controller_arg,
        use_rviz_arg,
        use_composition_arg,
        OpaqueFunction(function=_build_nav2_actions),
        rviz_node,
    ])
