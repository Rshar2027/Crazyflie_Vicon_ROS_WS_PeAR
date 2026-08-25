import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'crazyflie_vicon'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='manoj',
    maintainer_email='rshar272k@gmail.com',
    description='Vicon-guided Crazyflie teleoperation and bench diagnostics.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # --- flight ------------------------------------------------------
            'teleop = crazyflie_vicon.nodes.teleop:main',
            'version = crazyflie_vicon.nodes.version:main',
            # --- bench tests, no motors -------------------------------------
            'preflight_check = crazyflie_vicon.nodes.preflight_check:main',
            'frame_test = crazyflie_vicon.nodes.frame_test:main',
            'vicon_probe = crazyflie_vicon.nodes.vicon_probe:main',
            'vicon_monitor = crazyflie_vicon.nodes.vicon_monitor:main',
            'tilt_origin_check = crazyflie_vicon.nodes.tilt_origin_check:main',
            'imu_tilt = crazyflie_vicon.nodes.imu_tilt:main',
            # --- bench test, MOTORS SPIN ------------------------------------
            'motor_test = crazyflie_vicon.nodes.motor_test:main',
            # --- offline / machine-level ------------------------------------
            'hover_analyze = crazyflie_vicon.nodes.hover_analyze:main',
            'radio_doctor = crazyflie_vicon.nodes.radio_doctor:main',
            # --- bridges -----------------------------------------------------
            'ground_sender = crazyflie_vicon.nodes.ground_sender:main',
        ],
    },
)
