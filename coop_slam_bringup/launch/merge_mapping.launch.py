"""One known-pose mapper per boat: boats:=stinger,stinger2 starts mapper_<boat> for each."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def boat_nodes(context):
    config = Path(get_package_share_directory('coop_slam_bringup')) / 'config' / 'python_grid.yaml'
    with open(config) as f:
        base = yaml.safe_load(f)['python_grid']['ros__parameters']
    boats = [b.strip() for b in LaunchConfiguration('boats').perform(context).split(',') if b.strip()]
    save_dir = LaunchConfiguration('save_dir').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    publish_gt_tf = LaunchConfiguration('publish_gt_tf').perform(context).lower() == 'true'
    nodes = []
    for boat in boats:
        frame_prefix = '' if boat == 'stinger' else f'{boat}_'  # Stinger: the default boat's frames have no prefix
        nodes.append(Node(
            package='coop_slam_mapping',
            executable='python_grid',
            name=f'mapper_{boat}',
            parameters=[{
                **base,
                'use_sim_time': use_sim_time,
                'publish_gt_tf': publish_gt_tf,
                'scan_topic': f'/{boat}/laser/scan',
                'pose_topic': f'/ground_truth/{boat}/odometry',
                'body_frame': f'{frame_prefix}base_link',
                'map_topic': f'/baseline/{boat}/map',
                'save_prefix': f'{save_dir}/{boat}' if save_dir else '',
            }],
            output='screen',
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('boats', default_value='stinger,stinger2'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'publish_gt_tf', default_value='false',
            description="true only if nothing else (e.g. an EKF) publishes each boat's base_link"),
        DeclareLaunchArgument(
            'save_dir', default_value='',
            description='Folder for <boat>.pgm/.yaml/_manifest.json/_scores.npz on shutdown; empty disables'),
        OpaqueFunction(function=boat_nodes),
    ])