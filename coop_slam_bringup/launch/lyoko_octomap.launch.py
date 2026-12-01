"""Run shared mapping against Lyoko's two_stingers experiment."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    actions = [
        DeclareLaunchArgument(
            "pose_source", default_value="ekf", choices=["ground_truth", "ekf"],
        ),
    ]
    mapper_arguments = {
        "use_sim_time": "true",
        "pose_source": LaunchConfiguration("pose_source"),
    }
    for mapper_boat, lyoko_boat in (("stinger", "stinger_1"), ("stinger2", "stinger_2")):
        mapper_arguments[f"{mapper_boat}_ekf_frame_prefix"] = f"{lyoko_boat}_"
        for suffix, default_topic in (
            ("scan_topic", f"/{lyoko_boat}/laser/scan"),
            ("odometry_topic", f"/ground_truth/{lyoko_boat}/odometry"),
        ):
            argument = f"{lyoko_boat}_{suffix}"
            actions.append(DeclareLaunchArgument(argument, default_value=default_topic))
            mapper_arguments[f"{mapper_boat}_{suffix}"] = LaunchConfiguration(argument)

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("coop_slam_bringup"), "launch", "shared_octomap.launch.py",
        ])),
        launch_arguments=mapper_arguments.items(),
    ))
    return LaunchDescription(actions)
