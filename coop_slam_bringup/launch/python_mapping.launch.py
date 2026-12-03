# Known-pose LaserScan mapper with Gazebo ground-truth poses 

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(
        Path(get_package_share_directory('coop_slam_bringup'))
        / 'config' / 'python_grid.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument(
            'save_prefix', default_value='',
            description='Write <prefix>.pgm/.yaml/_manifest.json on shutdown; empty disables',
        ),
        Node(
            package='coop_slam_mapping',
            executable='python_grid',
            name='python_grid',
            parameters=[LaunchConfiguration('config'), {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'save_prefix': ParameterValue(
                    LaunchConfiguration('save_prefix'), value_type=str
                ),
            }],
            output='screen',
        ),
    ])
