from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'can_fusion_odom'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Include config files
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'python-can'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='ROS2 driver for CAN-based encoder+IMU sensor fusion odometry system',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'can_fusion_odom_node = can_fusion_odom.can_fusion_odom_node:main',
            'can_fusion_odom_pid_node = can_fusion_odom.can_fusion_odom_pid_node:main',
            'can_fusion_chassis_node = can_fusion_odom.can_fusion_chassis_integration:main',
        ],
    },
)
