"""Install camera runtime, launch files, and parameters."""

from glob import glob

from setuptools import find_packages, setup

setup(
    name='gait_monitor', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/gait_monitor']),
        ('share/gait_monitor', ['package.xml']),
        ('share/gait_monitor/config', glob('config/*.yaml')),
        ('share/gait_monitor/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True, extras_require={'test': ['pytest']},
    maintainer='Leonid Pomortsev',
    maintainer_email='pomortu3@gmail.com',
    description='Counts the steps of the walker in the frames of the camera', license='Apache-2.0',
    entry_points={'console_scripts': ['monitor_node = gait_monitor.monitor_node:main']},
)
