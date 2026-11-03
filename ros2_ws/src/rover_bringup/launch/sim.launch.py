"""Full Stage 2 simulation: Gazebo (headless by default) + robot + controllers + bridge + EKF.

ros2 launch rover_bringup sim.launch.py [gui:=true] [rviz:=true] [world:=test_course.sdf] [thermal:=true]
"""
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare("rover_description")
    gz = FindPackageShare("rover_gazebo")
    controllers = PathJoinSubstitution([FindPackageShare("rover_control"), "config", "controllers.yaml"])
    gui, rviz, world, thermal, cameras, payload = (LaunchConfiguration(n) for n in
                                                   ("gui", "rviz", "world", "thermal", "cameras", "payload"))

    robot_description = ParameterValue(Command([
        "xacro ", PathJoinSubstitution([desc, "urdf", "rover.urdf.xacro"]),
        " use_sim:=true controllers_file:=", controllers, " enable_thermal:=", thermal,
        " enable_cameras:=", cameras, " payload:=", payload]), value_type=str)

    gz_args = PythonExpression([
        "'-r -v 2 ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '",
        PathJoinSubstitution([gz, "worlds", world]), "'"])

    spawner = lambda name: Node(package="controller_manager", executable="spawner",  # noqa: E731
                                arguments=[name, "--controller-manager-timeout", "60",
                                       # 5 s default switch timeout expired during slow sim start-up (Stage 4 + 5 logs); 30 s in Stage 7 (D-097)
                                       "--switch-timeout", "180",
                                       # 10 s default service-call timeout: load_controller took ~100 s under load and
                                       # joint_state_broadcaster was left unconfigured (Stage 7, D-097)
                                       "--service-call-timeout", "180"], output="screen")
    spawn_robot = Node(package="ros_gz_sim", executable="create", output="screen",
                       arguments=["-topic", "robot_description", "-name", "inspection_rover",
                                  "-x", LaunchConfiguration("x"), "-y", LaunchConfiguration("y"),
                                  "-z", "0.02", "-Y", LaunchConfiguration("yaw")])
    jsb = spawner("joint_state_broadcaster")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world", default_value="test_course.sdf"),
        DeclareLaunchArgument("payload", default_value="false",
                              description="true adds the 11 kg spare-payload ballast (fully loaded robot)"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("thermal", default_value="true"),
        DeclareLaunchArgument("cameras", default_value="true",
                              description="false disables RGB + thermal rendering (faster drive/nav runs)"),
        SetEnvironmentVariable("GALLIUM_DRIVER", "d3d12"),
        # ros_gz_sim turns package://rover_description/... into model://rover_description/...; Gazebo resolves
        # that against GZ_SIM_RESOURCE_PATH (without it the CAD visual meshes failed to load, Stage 4-5 logs)
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", PathJoinSubstitution([desc, ".."])),
        # world textures: model://rover_gazebo/worlds/textures/*.jpg (real-photo corrosion textures, D-090)
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", PathJoinSubstitution([gz, ".."])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": PathJoinSubstitution([gz, "config", "bridge.yaml"]),
                          "use_sim_time": True}]),
        # gpu_lidar render-seam beams -> NaN, /scan_raw -> /scan (simulation only, D-106)
        Node(package="rover_gazebo", executable="scan_seam_filter.py", name="scan_seam_filter", output="screen",
             parameters=[PathJoinSubstitution([gz, "config", "scan_seam_filter.yaml"])]),
        spawn_robot,
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[
            Node(package="controller_manager", executable="spawner", output="screen",
                 arguments=["diff_drive_controller", "--controller-manager-timeout", "60",
                                       # 5 s default switch timeout expired during slow sim start-up (Stage 4 + 5 logs); 30 s in Stage 7 (D-097)
                                       "--switch-timeout", "180", "--service-call-timeout", "180",
                            # Nav2 (collision monitor, docking) publishes stamped commands on /cmd_vel
                            "--controller-ros-args", "-r /diff_drive_controller/cmd_vel:=/cmd_vel"]),
            spawner("pan_tilt_controller")])),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[PathJoinSubstitution([FindPackageShare("rover_localization"), "config", "ekf.yaml"])]),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(rviz),
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "rover.rviz"])],
             parameters=[{"use_sim_time": True}]),
    ])
