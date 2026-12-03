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
            'python_grid = coop_slam_mapping.python_grid:main',
            'merge_maps = coop_slam_mapping.merge_maps:main',
            'map_merger = coop_slam_mapping.map_merger:main',            
        ],
    },
)
