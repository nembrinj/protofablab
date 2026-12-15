"""The RViz views of the session: full, to run a session, and demo, for an audience."""

import os
from pathlib import Path
import tempfile

import yaml

VIEWS = ('full', 'demo')


def rviz_config(rviz_dir, view, camera=False):
    """
    Return the RViz configuration file of the view: rviz_dir/<view>.rviz.

    The full view has the camera's frames off until ticked, since each viewer
    gets its own copy of them over the Wi-Fi. With camera=True they are on, in
    a copy of the view in the temporary folder. The demo view always shows them.
    """
    if view not in VIEWS:
        raise ValueError(f"No RViz view '{view}': {' or '.join(VIEWS)}")
    path = Path(rviz_dir) / f'{view}.rviz'
    config = yaml.safe_load(path.read_text())
    cameras = [display for display in config['Visualization Manager']['Displays']
               if display['Class'] == 'rviz_default_plugins/Image']
    if not cameras:
        raise ValueError(f'{path} has no camera display')
    if not camera or all(display['Enabled'] for display in cameras):
        return path
    for display in cameras:
        display['Enabled'] = True
    handle, copy = tempfile.mkstemp(prefix=f'walk_session_{view}_', suffix='.rviz')
    with os.fdopen(handle, 'w') as file:
        yaml.safe_dump(config, file, sort_keys=False)
    return Path(copy)
