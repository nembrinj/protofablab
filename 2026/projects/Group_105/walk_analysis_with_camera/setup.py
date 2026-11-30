"""Expose the existing library to colcon without copying its source."""

import sys

from setuptools import setup

distribution = setup(data_files=[
    ('share/ament_index/resource_index/packages', ['resource/walk_analysis']),
    ('share/walk_analysis', ['package.xml']),
])

# Colcon reads the dry-run metadata with ast.literal_eval, which requires strings
# for version constraints. Keep setuptools' normal metadata for package builds.
if sys.argv[1:] == ['--dry-run']:
    distribution.python_requires = str(distribution.python_requires)
    distribution.metadata.python_requires = str(distribution.metadata.python_requires)
