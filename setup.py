import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'dc_motor_arm'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'),
            glob('worlds/*')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*')),
        (os.path.join('share', package_name, 'web'),
            glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vaishnavi_muse',
    maintainer_email='vaishnavi.singhhbr@gmail.com',
    description='DC motor robotic arm simulation using ROS 2 Jazzy and Gazebo Harmonic',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'dc_motor_model = dc_motor_arm.dc_motor_model:main',
            'keyboard_arm_control = dc_motor_arm.keyboard_arm_control:main',
            'dashboard_node = dc_motor_arm.dashboard_node:main',
        ],
    },
)
