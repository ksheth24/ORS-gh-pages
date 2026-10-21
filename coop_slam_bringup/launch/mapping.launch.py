from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    backend = LaunchConfiguration("backend")
    use_sim_time = LaunchConfiguration("use_sim_time")
    bringup_share = FindPackageShare("coop_slam_bringup")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "backend",
                default_value="nav2",
                choices=["nav2", "octomap"],
                description="Mapping backend to run",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time for the selected mapping backend",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [bringup_share, "launch", "nav2_mapping.launch.py"]
                    )
                ),
                condition=IfCondition(
                    PythonExpression(["'", backend, "' == 'nav2'"])
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [bringup_share, "launch", "octomap_mapping.launch.py"]
                    )
                ),
                condition=IfCondition(
                    PythonExpression(["'", backend, "' == 'octomap'"])
                ),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            ),
        ]
    )
