from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = PathJoinSubstitution(
        [
            FindPackageShare("coop_slam_bringup"),
            "config",
            "nav2_costmap.yaml",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time for the costmap and lifecycle manager",
            ),
            Node(
                package="coop_slam_mapping",
                executable="ground_truth_tf",
                name="ground_truth_tf",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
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
                package="nav2_costmap_2d",
                executable="nav2_costmap_2d",
                name="costmap",
                namespace="baseline",
                output="screen",
                parameters=[params_file, {"use_sim_time": use_sim_time}],
                remappings=[("costmap", "/baseline/map")],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_costmap",
                output="screen",
                parameters=[
                    {
                        "autostart": True,
                        "node_names": ["/baseline/costmap"],
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
        ]
    )
