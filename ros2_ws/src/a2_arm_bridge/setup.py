from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'a2_arm_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Unitree A2 Maintainer',
    maintainer_email='a2-nav@local',
    description='Safety-gated ROS 2 arm control bridge for AgileX PiPER on Unitree A2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'a2_arm_bridge = a2_arm_bridge.a2_arm_bridge_node:main',
        ],
    },
)
