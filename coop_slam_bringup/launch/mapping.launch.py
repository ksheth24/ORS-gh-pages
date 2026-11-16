from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    backend = LaunchConfiguration("backend")
    use_sim_time = LaunchConfiguration("use_sim_time")
    odometry_topic = LaunchConfiguration("odometry_topic")
    bringup_share = FindPackageShare("coop_slam_bringup")
    rviz_config = PathJoinSubstitution(
        [bringup_share, "config", "mapping.rviz"]
    )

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
            DeclareLaunchArgument(
                "odometry_topic",
                default_value="/ground_truth/stinger/odometry",
                description="Ground-truth odometry topic published by the simulator bridge",
            ),
            Node(
                package="coop_slam_mapping",
                executable="ground_truth_tf",
                name="ground_truth_tf",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "odometry_topic": odometry_topic,
                }],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_footprint_to_base_link",
                arguments=[
                    "0", "0", "0", "0", "0", "0", "1",
                    "stinger/base_footprint", "base_link",
                ],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="mapping_visualizer",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
            ),
            TimerAction(
                period=2.0,
                actions=[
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
                ],
            ),
        ]
    )
