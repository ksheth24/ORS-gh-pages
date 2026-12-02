from glob import glob

from setuptools import find_packages, setup

package_name = 'coop_slam_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.rviz'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cooperative mapping maintainers',
    maintainer_email='maintainer@example.com',
    description='Launch and configuration for cooperative Stinger experiments.',
    license='TODO: License declaration',
)
