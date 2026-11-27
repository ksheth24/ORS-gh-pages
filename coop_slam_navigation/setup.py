from glob import glob
from setuptools import setup

package_name = 'coop_slam_navigation'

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
    description='Waypoint and zigzag (coverage) navigation for Stinger boats.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go_to_point = coop_slam_navigation.go_to_point:main',
            'follow_path = coop_slam_navigation.follow_path:main',
        ],
    },
)
