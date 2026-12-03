"""Run the zigzag follower in Gazebo with config/zigzag_sim.yaml.

Any parameter can be overridden from the command line, e.g.
  ros2 launch coop_slam_missionplan zigzag_sim.launch.py lane_spacing:=3.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDABLE = ['x_min', 'x_max', 'y_min', 'y_max', 'lane_spacing', 'lookahead',
               'start_corner', 'odom_topic']


def generate_launch_description():
    config = os.path.join(get_package_share_directory('coop_slam_missionplan'),
                          'config', 'zigzag_sim.yaml')
    args = [DeclareLaunchArgument('params_file', default_value=config)]
    args += [DeclareLaunchArgument(name, default_value='') for name in OVERRIDABLE]

    # Only pass overrides the user actually set (empty string = keep YAML value).
    def make_node(context):
        overrides = {}
        for name in OVERRIDABLE:
            value = LaunchConfiguration(name).perform(context)
            if value != '':
                try:
                    overrides[name] = float(value)
                except ValueError:
                    overrides[name] = value
        params = [LaunchConfiguration('params_file').perform(context)]
        if overrides:
            params.append(overrides)
        return [Node(package='coop_slam_missionplan', executable='follow_path',
                     name='follow_path', output='screen', emulate_tty=True,
                     parameters=params)]

    return LaunchDescription(args + [OpaqueFunction(function=make_node)])
