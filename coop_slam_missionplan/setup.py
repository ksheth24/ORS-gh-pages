from glob import glob
from setuptools import setup

package_name = 'coop_slam_missionplan'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cooperative mapping maintainers',
    description='Mission planning for Stinger boats: waypoint and zigzag (coverage) '
                'navigation, and a simple relative-waypoint mission for hardware tests.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go_to_point = coop_slam_missionplan.go_to_point:main',
            'follow_path = coop_slam_missionplan.follow_path:main',
            'simple_mission = coop_slam_missionplan.simple_mission:main',
        ],
    },
)
