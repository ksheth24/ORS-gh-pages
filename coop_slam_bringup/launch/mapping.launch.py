#Shared mapping selector: backend:=<name> includes <name>_mapping.launch.py

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

BACKENDS = ['python']

def generate_launch_description():
    backend = LaunchConfiguration('backend')
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='python', choices=BACKENDS),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('save_prefix', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                get_package_share_directory('coop_slam_bringup'),
                'launch', [backend, '_mapping.launch.py'],
            ])),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'save_prefix': LaunchConfiguration('save_prefix'),
            }.items(),
        ),
    ])
