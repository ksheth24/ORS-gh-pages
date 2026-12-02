# Mapping selector: backend:=python|nav2|octomap includes <backend>_mapping.launch.py
#
# Shared infrastructure (ground-truth TF + base_footprint->base_link static TF) is
# launched only for the nav2 and octomap backends, which consume TF from the sim.
# The python backend (python_grid) consumes odometry directly and publishes its own
# map->base_link TF, so starting ground_truth_tf there would double-publish and conflict.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

BACKENDS = ['python', 'nav2', 'octomap']


def generate_launch_description() -> LaunchDescription:
    backend = LaunchConfiguration('backend')
    use_sim_time = LaunchConfiguration('use_sim_time')
    odometry_topic = LaunchConfiguration('odometry_topic')
    save_prefix = LaunchConfiguration('save_prefix')
    config = LaunchConfiguration('config')

    bringup_share = FindPackageShare('coop_slam_bringup')
    rviz_config = PathJoinSubstitution([bringup_share, 'config', 'mapping.rviz'])
    python_config = PathJoinSubstitution([bringup_share, 'config', 'python_grid.yaml'])

    def include(name, launch_arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([bringup_share, 'launch', name])
            ),
            condition=IfCondition(PythonExpression(["'", backend, "' == '", name.split('_')[0], "'"])),
            launch_arguments=launch_arguments.items(),
        )

    uses_tf = IfCondition(PythonExpression(["'", backend, "' in ('nav2', 'octomap')"]))

    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='python', choices=BACKENDS,
                              description='Mapping backend to run'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use simulation time for the selected backend'),
        DeclareLaunchArgument('odometry_topic', default_value='/ground_truth/stinger/odometry',
                              description='Ground-truth odometry topic (nav2/octomap backends)'),
        DeclareLaunchArgument('save_prefix', default_value='',
                              description='python backend: write <prefix>.pgm/.yaml/_manifest.json on shutdown'),
        DeclareLaunchArgument('config', default_value=python_config,
                              description='python backend: parameter file for python_grid'),

        # Shared infra for nav2/octomap only.
        GroupAction(condition=uses_tf, actions=[
            Node(
                package='coop_slam_mapping', executable='ground_truth_tf', name='ground_truth_tf',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'odometry_topic': odometry_topic}],
            ),
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name='base_footprint_to_base_link', output='screen',
                arguments=['0', '0', '0', '0', '0', '0', '1',
                           'stinger/base_footprint', 'base_link'],
            ),
        ]),

        # RViz for all backends.
        Node(
            package='rviz2', executable='rviz2', name='mapping_visualizer', output='screen',
            arguments=['-d', rviz_config], parameters=[{'use_sim_time': use_sim_time}],
        ),

        # Backend selection. nav2/octomap wait for ground_truth_tf to come up first.
        include('python_mapping.launch.py', {
            'use_sim_time': use_sim_time, 'save_prefix': save_prefix, 'config': config,
        }),
        TimerAction(period=2.0, actions=[
            include('nav2_mapping.launch.py', {'use_sim_time': use_sim_time}),
            include('octomap_mapping.launch.py', {'use_sim_time': use_sim_time}),
        ]),
    ])
