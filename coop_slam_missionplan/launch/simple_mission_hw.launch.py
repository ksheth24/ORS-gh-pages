"""Real boat, one Stinger: lab controller chain + simple_mission.

Run AFTER hardware.launch.py is up and GPS has a fix:
  ros2 launch coop_slam_missionplan simple_mission_hw.launch.py
  ros2 service call /simple_mission/start std_srvs/srv/Trigger
Stop at any time:
  ros2 service call /simple_mission/stop std_srvs/srv/Trigger
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = LaunchConfiguration('params')
    no_sim = {'use_sim_time': False}
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution(
            [FindPackageShare('coop_slam_missionplan'), 'config', 'simple_mission_hw.yaml'])),

        # Lab nodes, unchanged. Only the output topics are remapped to what motor-node listens to.
        Node(package='stinger_controller', executable='direct_thrust_controller',
             name='direct_thrust_controller', output='screen', parameters=[no_sim]),
        Node(package='stinger_controller', executable='throttle_controller',
             name='throttle_controller', output='screen', parameters=[no_sim],
             remappings=[('/stinger/thruster_port/cmd_thrust', '/thrusters/left/thrust'),
                         ('/stinger/thruster_stbd/cmd_thrust', '/thrusters/right/thrust')]),

        Node(package='coop_slam_missionplan', executable='simple_mission',
             name='simple_mission', output='screen', parameters=[params, no_sim]),
    ])
