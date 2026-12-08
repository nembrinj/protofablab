from setuptools import find_packages, setup

package_name = "lidar_person_detection"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ubuntu",
    maintainer_email="ubuntu@localhost",
    description="LiDAR geometric person detection and cautious following for TurtleBot3",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "lidar_node = lidar_person_detection.lidar_node:main",
        ],
    },
)
