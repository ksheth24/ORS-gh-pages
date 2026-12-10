from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_frame = LaunchConfiguration("map_frame")
    base_frame = LaunchConfiguration("base_frame")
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
            DeclareLaunchArgument(
                "map_frame",
                default_value="map",
                description="OctoMap fixed frame (prefix-aware, e.g. stinger_1/map)",
            ),
            DeclareLaunchArgument(
                "base_frame",
                default_value="base_link",
                description="Robot base frame (prefix-aware, e.g. stinger_1/base_link)",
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
                # dict after params_file overrides the yaml defaults with prefix-aware frames
                parameters=[
                    params_file,
                    {
                        "use_sim_time": use_sim_time,
                        "frame_id": map_frame,
                        "base_frame_id": base_frame,
                    },
                ],
                remappings=[
                    ("cloud_in", "/baseline/scan_cloud"),
                    ("projected_map", "/baseline/map"),
                ],
            ),
        ]
    )
