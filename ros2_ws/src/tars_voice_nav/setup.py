from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'tars_voice_nav'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world') + glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models', 'tars_robot'),
         glob('models/tars_robot/*')),
        (os.path.join('share', package_name, 'models', 'tars_ward_signs'),
         ['models/tars_ward_signs/model.config']),
        (os.path.join('share', package_name, 'models', 'tars_ward_signs', 'materials', 'textures'),
         glob('models/tars_ward_signs/materials/textures/*.png')),
        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'maps'),
         glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'),
         glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='TARS Robotics Project',
    maintainer_email='student@university.edu',
    description=(
        'TARS: Voice-Controlled Navigation with Obstacle Avoidance '
        'for TurtleBot3 in ROS 2, Gazebo, Nav2, and Vosk.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'voice_command_node = tars_voice_nav.nodes.voice_command_node:main',
            'obstacle_avoidance_node = tars_voice_nav.nodes.obstacle_avoidance_node:main',
            'nav2_commander_node = tars_voice_nav.nodes.nav2_commander_node:main',
            'voice_cli = tars_voice_nav.nodes.voice_cli_node:main',
            'telemetry_monitor_node = tars_voice_nav.nodes.telemetry_monitor_node:main',
        ],
    },
)
