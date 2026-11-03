"""Full inspection mission (Stage 7): sim + Nav2 + battery + aim + perception (camera) + mission executive.

ros2 launch rover_mission mission.launch.py label:=nominal [initial_soc:=0.9 drain_scale:=1.0]
    [inject_fail:="IP-03:1"] [inject_delay_s:="IP-05:200"] [blocker:="6.0,5.45"] [bag:=true] [out_root:=<dir>]
    [cameras:=false perception_source:=replay [replay_dir:=<dir>]]
cameras:=false + perception_source:=replay (fault tests on a slow host): no camera rendering (about twice the sim
speed); inspections replay held-out real test photos and are labelled "image-replay on simulated assets" (Stage 6).
blocker (fault test): a static box spawned at world "x,y[,sx,sy]" (0.6 m tall, default 0.6 x 0.6 m) so that station
becomes unreachable; the fault mission uses blocker:=6.0,5.30,0.6,1.9, a full-width barrier across the IP-02 corridor (D-099).
Outputs: <out_root>/<label>/ (mission_report.json, inspection records/images) and, with bag:=true, a rosbag (mcap).
The launch shuts down when the executive exits.
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

VENV_SITE = str(Path(os.environ.get("PERCEPTION_VENV", str(Path.home() / "perception_venv")))
                / "lib" / "python3.12" / "site-packages")
BAG_TOPICS = ["/mission/state", "/battery_state", "/odometry/filtered", "/amcl_pose", "/ground_truth/odom", "/tf",
              "/tf_static", "/scan", "/joint_states", "/cmd_vel", "/plan", "/detected_dock_pose", "/clock"]


def generate_launch_description():
    lc = LaunchConfiguration
    run_dir = PathJoinSubstitution([lc("out_root"), lc("label")])
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("rover_navigation"), "launch", "nav.launch.py"])),
        launch_arguments={"mode": "amcl", "cameras": lc("cameras"), "initial_soc": lc("initial_soc"),
                          "drain_scale": lc("drain_scale")}.items())
    aim = Node(package="rover_perception", executable="aim_server.py", name="pan_tilt_aim", output="screen")
    perception = Node(package="rover_perception", executable="perception_node.py", name="corrosion_perception",
                      output="screen", additional_env={"PYTHONPATH": os.environ.get("PYTHONPATH", "") + ":" + VENV_SITE},
                      parameters=[{"use_sim_time": True, "source": lc("perception_source"), "replay_dir": lc("replay_dir"), "output_dir": run_dir, "max_image_age_s": 3.0,
                                   "inject_fail": lc("inject_fail"), "inject_delay_s": lc("inject_delay_s")}])
    executive = Node(package="rover_mission", executable="mission_executive.py", name="mission_executive",
                     output="screen", parameters=[{"output_dir": run_dir}])
    bag = ExecuteProcess(cmd=["ros2", "bag", "record", "-s", "mcap", "--use-sim-time", "-o",
                              PathJoinSubstitution([run_dir, "rosbag"])] + BAG_TOPICS,
                         output="log", condition=IfCondition(lc("bag")))
    blocker = Node(package="rover_mission", executable="spawn_blocker.py", arguments=[lc("blocker")], output="screen",
                   condition=IfCondition(PythonExpression(["'", lc("blocker"), "' != ''"])))
    return LaunchDescription([
        DeclareLaunchArgument("label", default_value="mission"),
        DeclareLaunchArgument("out_root", default_value=str(Path.home() / "missions")),
        DeclareLaunchArgument("initial_soc", default_value="0.9"),
        DeclareLaunchArgument("drain_scale", default_value="1.0"),
        DeclareLaunchArgument("inject_fail", default_value=""),
        DeclareLaunchArgument("inject_delay_s", default_value=""),
        DeclareLaunchArgument("bag", default_value="false"),
        DeclareLaunchArgument("cameras", default_value="true"),
        DeclareLaunchArgument("perception_source", default_value="camera", description="camera | replay"),
        DeclareLaunchArgument("replay_dir", default_value=str(Path.home() / "perception_data" / "prepared" / "test" / "images")),
        DeclareLaunchArgument("blocker", default_value="", description="fault test: 'x,y' world position of a blocking box"),
        nav,
        TimerAction(period=22.0, actions=[blocker]),
        TimerAction(period=25.0, actions=[aim, perception, bag, executive]),
        RegisterEventHandler(OnProcessExit(target_action=executive, on_exit=[EmitEvent(event=Shutdown(reason="mission done"))])),
    ])
