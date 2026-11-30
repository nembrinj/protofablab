"""Expose the existing library to colcon without copying its source."""

from setuptools import setup

setup(data_files=[
    ('share/ament_index/resource_index/packages', ['resource/walk_analysis']),
    ('share/walk_analysis', ['package.xml']),
])
