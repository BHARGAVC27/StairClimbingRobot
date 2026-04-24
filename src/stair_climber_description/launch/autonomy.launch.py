from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = "stair_climber_description"
    pkg_share = FindPackageShare(package_name)

    use_sim_time = LaunchConfiguration("use_sim_time")
    autonomy_delay = LaunchConfiguration("autonomy_delay")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_share, "launch", "sim.launch.py"])),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            PathJoinSubstitution([pkg_share, "config", "ekf.yaml"]),
            {"use_sim_time": use_sim_time},
        ],
    )

    autonomy_node = Node(
        package=package_name,
        executable="stair_autonomy.py",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("autonomy_delay", default_value="8.0"),
            sim_launch,
            ekf_node,
            TimerAction(period=autonomy_delay, actions=[autonomy_node]),
        ]
    )
