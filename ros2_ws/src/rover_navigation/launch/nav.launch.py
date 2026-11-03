"""Simulation + Nav2 for the inspection rover in the industrial world.

  mode:=slam   SLAM Toolbox mapping while Nav2 navigates (Stage 5 mapping run)
  mode:=amcl   saved map + AMCL localisation (default)

ros2 launch rover_navigation nav.launch.py [mode:=amcl] [map:=<yaml>] [rviz:=false] [gui:=false] [payload:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare

import yaml
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav = FindPackageShare("rover_navigation")
    stations = yaml.safe_load(
        (Path(get_package_share_directory("rover_navigation")) / "config" / "stations.yaml").read_text())
    home = stations["home"]["world"]
    mode = LaunchConfiguration("mode")
    params = PathJoinSubstitution([nav, "config", "nav2_params.yaml"])
    # nav2_bringup starts the lifecycle managers without the params file; apply the generated bond timeout to every
    # node in the Nav2 group (nodes that do not declare it ignore it)
    nav2_yaml = yaml.safe_load((Path(get_package_share_directory("rover_navigation")) / "config" / "nav2_params.yaml").read_text())
    bond_timeout = float(nav2_yaml["lifecycle_manager_navigation"]["ros__parameters"]["bond_timeout"])

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("rover_bringup"), "launch", "sim.launch.py"])),
        launch_arguments={"world": "industrial_plant.sdf", "x": str(home["x"]), "y": str(home["y"]), "yaw": str(home["yaw"]),
                          "cameras": LaunchConfiguration("cameras"), "thermal": "false", "gui": LaunchConfiguration("gui"),
                          "rviz": LaunchConfiguration("rviz"), "payload": LaunchConfiguration("payload")}.items())

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"])),
        launch_arguments={"slam": PythonExpression(["'True' if '", mode, "' == 'slam' else 'False'"]),
                          "map": LaunchConfiguration("map"), "params_file": params, "use_sim_time": "True",
                          "autostart": "True", "use_composition": "False", "use_respawn": "False"}.items())

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="amcl", description="slam | amcl"),
        DeclareLaunchArgument("map", default_value=PathJoinSubstitution([nav, "maps", "industrial_plant.yaml"])),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("cameras", default_value="false"),
        DeclareLaunchArgument("payload", default_value="false"),
        DeclareLaunchArgument("initial_soc", default_value="0.9", description="sim battery state of charge at start"),
        DeclareLaunchArgument("drain_scale", default_value="1.0", description="sim battery drain multiplier (fault tests)"),
        sim,
        TimerAction(period=20.0, actions=[GroupAction([SetParameter("bond_timeout", bond_timeout), nav2,
            # keepout zones (D-084): mask server + filter info for the costmaps' KeepoutFilter
            Node(package="nav2_map_server", executable="map_server", name="filter_mask_server", output="screen",
                 parameters=[params, {"yaml_filename": PathJoinSubstitution([nav, "maps", "keepout_mask.yaml"])}]),
            Node(package="nav2_map_server", executable="costmap_filter_info_server", name="costmap_filter_info_server",
                 output="screen", parameters=[params]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_costmap_filters",
                 output="screen", parameters=[{"use_sim_time": True, "autostart": True, "bond_timeout": bond_timeout,
                                               "node_names": ["filter_mask_server", "costmap_filter_info_server"]}]),
        ])]),  # after Gazebo/EKF
        # F5: LiDAR dock target -> /detected_dock_pose for opennav_docking (tested alone: dock_detector_test.py)
        Node(package="rover_navigation", executable="dock_detector.py", name="dock_detector", output="screen",
             parameters=[{"use_sim_time": True}]),
        # SIM-ONLY: battery model (SoC from the Stage 1 power budget) + charging on dock contact closure -> /battery_state
        Node(package="rover_gazebo", executable="sim_battery.py", name="sim_battery", output="screen",
             parameters=[PathJoinSubstitution([FindPackageShare("rover_gazebo"), "config", "sim_battery.yaml"]),
                         {"initial_soc": LaunchConfiguration("initial_soc"), "drain_scale": LaunchConfiguration("drain_scale")}]),
    ])
