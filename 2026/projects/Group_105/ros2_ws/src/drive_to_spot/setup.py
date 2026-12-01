from glob import glob

from setuptools import find_packages, setup

package_name = 'drive_to_spot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ] + [('share/' + package_name + '/' + folder, glob(folder + '/*'))
         for folder in glob('maps/*')],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leonid Pomortsev',
    maintainer_email='pomortu3@gmail.com',
    description='Maps a room and drives the robot to a named spot in it, with Nav2',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'go_to_spot = drive_to_spot.go_to_spot:main',
        ],
    },
)
