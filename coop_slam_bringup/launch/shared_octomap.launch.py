from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    share = FindPackageShare("coop_slam_bringup")
    params_file = PathJoinSubstitution([share, "config", "octomap.yaml"])
    rviz_config = PathJoinSubstitution([share, "config", "shared_octomap.rviz"])

    actions = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument(
            "pose_source", default_value="ground_truth", choices=["ground_truth", "ekf"],
            description="Use simulator poses or align each Stinger EKF once at startup",
        ),
    ]
    for boat in ("stinger", "stinger2"):
        namespace = f"mapping/{boat}"
        pose_frame = f"{namespace}/base"
        lidar_frame = f"{namespace}/lidar"
        ekf_frame_prefix = LaunchConfiguration(f"{boat}_ekf_frame_prefix")
        actions.extend([
            DeclareLaunchArgument(f"{boat}_ekf_frame_prefix", default_value=f"{boat}_"),
            DeclareLaunchArgument(
                f"{boat}_scan_topic", default_value=f"/{boat}/laser/scan",
            ),
            DeclareLaunchArgument(
                f"{boat}_odometry_topic",
                default_value=f"/ground_truth/{boat}/odometry",
            ),
            Node(
                package="coop_slam_mapping",
                executable="ground_truth_tf",
                namespace=namespace,
                name="ground_truth_tf",
                condition=LaunchConfigurationEquals("pose_source", "ground_truth"),
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "odometry_topic": LaunchConfiguration(f"{boat}_odometry_topic"),
                    "child_frame_override": pose_frame,
                }],
            ),
            Node(
                package="coop_slam_mapping",
                executable="align_odometry",
                namespace=namespace,
                name="align_odometry",
                condition=LaunchConfigurationEquals("pose_source", "ekf"),
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "ground_truth_topic": LaunchConfiguration(f"{boat}_odometry_topic"),
                    "odom_frame": [ekf_frame_prefix, "odom"],
                    "base_frame": [ekf_frame_prefix, "base_link"],
                }],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                namespace=namespace,
                name="lidar_mount",
                condition=LaunchConfigurationEquals("pose_source", "ground_truth"),
                # Stinger tug's lidar is 0.1 m forward and 0.1 m above its base origin.
                arguments=[
                    "--x", "0.1", "--z", "0.1",
                    "--frame-id", pose_frame, "--child-frame-id", lidar_frame,
                ],
            ),
            Node(
                package="coop_slam_mapping",
                executable="scan_to_cloud",
                namespace=namespace,
                name="scan_to_cloud",
                condition=LaunchConfigurationEquals("pose_source", "ground_truth"),
                output="screen",
                parameters=[params_file, {
                    "use_sim_time": use_sim_time,
                    "scan_topic": LaunchConfiguration(f"{boat}_scan_topic"),
                    "cloud_frame_override": lidar_frame,
                }],
            ),
            Node(
                package="coop_slam_mapping",
                executable="scan_to_cloud",
                namespace=namespace,
                name="scan_to_cloud",
                condition=LaunchConfigurationEquals("pose_source", "ekf"),
                output="screen",
                parameters=[params_file, {
                    "use_sim_time": use_sim_time,
                    "scan_topic": LaunchConfiguration(f"{boat}_scan_topic"),
                    "cloud_frame_override": [ekf_frame_prefix, "lidar"],
                }],
            ),
        ])

    actions.extend([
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
        Node(
            package="rviz2",
            executable="rviz2",
            name="mapping_visualizer",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
    ])
    return LaunchDescription(actions)
