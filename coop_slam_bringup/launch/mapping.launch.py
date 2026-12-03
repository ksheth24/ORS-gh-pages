from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _setup(context, *args, **kwargs):
    backend = LaunchConfiguration("backend")
    use_sim_time = LaunchConfiguration("use_sim_time")
    odometry_topic = LaunchConfiguration("odometry_topic")
    use_ground_truth = LaunchConfiguration("use_ground_truth")
    save_prefix = LaunchConfiguration("save_prefix")

    # One prefix drives every frame, matching the URDF (frame_prefix) and the EKF
    # (localization.launch.py uses <prefix>map/odom/base_link). Empty for a single boat;
    # e.g. "stinger_1_" under Lyoko's per-vehicle namespace (per_boat_startup uses
    # prefix=f'{vehicle_namespace}_').
    prefix = LaunchConfiguration("frame_prefix").perform(context)
    map_frame = prefix + "map"
    odom_frame = prefix + "odom"
    base_frame = prefix + "base_link"

    bringup_share = FindPackageShare("coop_slam_bringup")
    rviz_config = PathJoinSubstitution([bringup_share, "config", "mapping.rviz"])

    nodes = [
        # Shared infra for nav2/octomap only. These backends consume TF from the sim, so a
        # ground-truth localizer stands in for the real map->odom source (GPS/navsat EKF).
        # On hardware set use_ground_truth:=false and let the real localizer publish map->odom.
        # REP-105 layering: map->odom here; sim/EKF already provides odom->base_link, so we
        # must NOT re-parent base_link. The python backend publishes its own map->base_link
        # from ground truth inside python_grid, so it does not use ground_truth_tf.
        Node(
            package="coop_slam_mapping",
            executable="ground_truth_tf",
            name="ground_truth_tf",
            output="screen",
            condition=IfCondition(
                PythonExpression(["'", use_ground_truth, "' == 'true' and '", backend,
                                  "' in ('nav2', 'octomap')"])
            ),
            parameters=[{
                "use_sim_time": use_sim_time,
                "odometry_topic": odometry_topic,
                "map_frame": map_frame,
                "child_frame_override": odom_frame,
            }],
        ),
        # RViz for all backends.
        Node(
            package="rviz2",
            executable="rviz2",
            name="mapping_visualizer",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        # python backend: known-pose mapper; publishes its own map->base_link TF.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([bringup_share, "launch", "python_mapping.launch.py"])
            ),
            condition=IfCondition(PythonExpression(["'", backend, "' == 'python'"])),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "save_prefix": save_prefix,
            }.items(),
        ),
        # nav2 / octomap wait 2 s so ground_truth_tf is up first.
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
                    launch_arguments={
                        "use_sim_time": use_sim_time,
                        "map_frame": map_frame,
                        "base_frame": base_frame,
                    }.items(),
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
                    launch_arguments={
                        "use_sim_time": use_sim_time,
                        "map_frame": map_frame,
                        "base_frame": base_frame,
                    }.items(),
                ),
            ],
        ),
    ]
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "backend", default_value="python", choices=["python", "nav2", "octomap"],
            description="Mapping backend to run",
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="Use simulation time for the selected mapping backend",
        ),
        DeclareLaunchArgument(
            "odometry_topic", default_value="/ground_truth/stinger/odometry",
            description="Ground-truth odometry topic (nav2/octomap backends, sim only)",
        ),
        DeclareLaunchArgument(
            "frame_prefix", default_value="",
            description="TF frame prefix, e.g. '' (single boat) or 'stinger_1_' under Lyoko. "
                        "Must match the URDF frame_prefix and the EKF frames.",
        ),
        DeclareLaunchArgument(
            "use_ground_truth", default_value="true",
            description="Run ground_truth_tf (map->odom) for nav2/octomap in sim. Set false "
                        "on hardware and let the real GPS/navsat localizer publish map->odom.",
        ),
        DeclareLaunchArgument(
            "save_prefix", default_value="",
            description="python backend: write <prefix>.pgm/.yaml/_manifest.json on shutdown",
        ),
        OpaqueFunction(function=_setup),
    ])
