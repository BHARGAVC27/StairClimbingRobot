from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = "stair_climber_description"
    pkg_share = FindPackageShare(package_name)

    use_sim_time = LaunchConfiguration("use_sim_time")
    xacro_file = PathJoinSubstitution([pkg_share, "urdf", "stair_climber.urdf.xacro"])
    world_file = PathJoinSubstitution([pkg_share, "worlds", "stairs.world"])
    controllers_file = PathJoinSubstitution([pkg_share, "config", "controllers.yaml"])

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " controllers_file:=", controllers_file]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])
        ),
        launch_arguments={"world": world_file}.items(),
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )

    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity",
            "stair_climber",
            "-topic",
            "robot_description",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.35",
        ],
        output="screen",
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_base_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    front_flippers_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["front_flippers_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    rear_flippers_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rear_flippers_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            SetEnvironmentVariable("ROS_LOG_DIR", "/tmp/ros_logs"),
            SetEnvironmentVariable("GAZEBO_LOG_PATH", "/tmp/gazebo_logs"),
            gazebo,
            state_publisher,
            spawn_robot,
            joint_state_broadcaster,
            diff_drive_controller,
            front_flippers_controller,
            rear_flippers_controller,
        ]
    )
