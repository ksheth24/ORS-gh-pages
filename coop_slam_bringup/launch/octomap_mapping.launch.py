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
            "octomap.yaml",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time for scan conversion and OctoMap",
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
                package="coop_slam_mapping",
                executable="scan_to_cloud",
                name="scan_to_cloud",
                output="screen",
                parameters=[params_file, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="octomap_server",
                executable="octomap_server_node",
                name="octomap_server",
                output="screen",
                parameters=[params_file, {"use_sim_time": use_sim_time}],
                remappings=[
                    ("cloud_in", "/baseline/scan_cloud"),
                    ("projected_map", "/baseline/map"),
                ],
            ),
        ]
    )
