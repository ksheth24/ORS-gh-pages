from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    actions = [
        DeclareLaunchArgument("tug06_x", description="Tug06 odom X in Tug05 odom (m)"),
        DeclareLaunchArgument("tug06_y", description="Tug06 odom Y in Tug05 odom (m)"),
        DeclareLaunchArgument(
            "tug06_yaw", description="Tug06 odom yaw relative to Tug05 odom (rad)"
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tug05_map_alignment",
            arguments=["--frame-id", "shared_map", "--child-frame-id", "odom"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tug06_map_alignment",
            arguments=[
                "--x", LaunchConfiguration("tug06_x"),
                "--y", LaunchConfiguration("tug06_y"),
                "--yaw", LaunchConfiguration("tug06_yaw"),
                "--frame-id", "shared_map",
                "--child-frame-id", "tug06/odom",
            ],
        ),
    ]

    for boat, scan_topic, lidar_frame in (
        ("tug05", "/scan", "lidar"),
        ("tug06", "/tug06/scan", "tug06/lidar"),
    ):
        actions.append(
            Node(
                package="coop_slam_mapping",
                executable="scan_to_cloud",
                name=f"{boat}_scan_to_cloud",
                parameters=[{
                    "scan_topic": scan_topic,
                    "cloud_topic": "/shared/scan_cloud",
                    "cloud_frame_override": lidar_frame,
                }],
            )
        )

    actions.append(
        Node(
            package="octomap_server",
            executable="octomap_server_node",
            parameters=[{
                "use_sim_time": False,
                "frame_id": "shared_map",
                "resolution": 0.1,
                "sensor_model.max_range": 12.0,
            }],
            remappings=[
                ("cloud_in", "/shared/scan_cloud"),
                ("projected_map", "/shared/map"),
            ],
        )
    )
    return LaunchDescription(actions)
