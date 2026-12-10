from setuptools import find_packages, setup

package_name = 'coop_slam_mapping'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cooperative mapping maintainers',
    maintainer_email='maintainer@example.com',
    description='Mapping nodes for cooperative Stinger experiments.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'scan_to_cloud = coop_slam_mapping.scan_to_cloud:main',
            'boat_mapping_relay = coop_slam_mapping.boat_mapping_relay:main',
        ],
    },
)
