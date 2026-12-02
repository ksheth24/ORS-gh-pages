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
            "nav2_costmap.yaml",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use simulation time for the costmap",
            ),
            DeclareLaunchArgument(
                "map_frame",
                default_value="map",
                description="Costmap global frame (prefix-aware, e.g. stinger_1/map)",
            ),
            DeclareLaunchArgument(
                "base_frame",
                default_value="base_link",
                description="Robot base frame (prefix-aware, e.g. stinger_1/base_link)",
            ),
            Node(
                package="nav2_costmap_2d",
                executable="nav2_costmap_2d",
                name="costmap",
                namespace="baseline",
                output="screen",
                # dict after params_file overrides the yaml's global_frame/robot_base_frame
                # with the prefix-aware frames from the selector.
                parameters=[
                    params_file,
                    {
                        "use_sim_time": use_sim_time,
                        "global_frame": map_frame,
                        "robot_base_frame": base_frame,
                    },
                ],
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
