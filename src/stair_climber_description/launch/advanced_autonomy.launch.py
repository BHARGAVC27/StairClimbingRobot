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
    climbing_delay = LaunchConfiguration("climbing_delay")

    # Include basic simulation
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_share, "launch", "sim.launch.py"])),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    # Advanced Climbing Node
    climbing_node = Node(
        package=package_name,
        executable="advanced_climbing.py",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    # RViz
    rviz_config_file = PathJoinSubstitution([pkg_share, "rviz", "view_robot.rviz"])
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("climbing_delay", default_value="10.0"),
            sim_launch,
            rviz_node,
            # Wait for Gazebo to stabilize before starting the autonomy logic
            TimerAction(period=climbing_delay, actions=[climbing_node]),
        ]
    )
