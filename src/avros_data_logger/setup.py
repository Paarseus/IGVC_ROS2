import os

from glob import glob

from setuptools import find_packages, setup


package_name = 'avros_data_logger'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AV Lab',
    maintainer_email='avlab@cpp.edu',
    description='Synchronized RGB, thermal, and vehicle-state data logging',
    license='MIT',
    entry_points={
        'console_scripts': [
            'avros_camera_bridge = avros_data_logger.camera_bridge_node:main',
            'avros_bronze_recorder = avros_data_logger.recording_manager_node:main',
        ],
    },
)
