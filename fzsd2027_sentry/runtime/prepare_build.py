#!/usr/bin/env python3
"""Discard only generated native outputs when the folder/architecture changes."""
import json
import os
from pathlib import Path
import platform
import shutil

root=Path(__file__).resolve().parents[1]
stamp=root/'.native_build.json'
current={'root':str(root),'architecture':platform.machine(),'ros':os.environ.get('ROS_DISTRO','humble')}
if stamp.exists():
    previous=json.loads(stamp.read_text())
    if previous!=current:
        for name in ('build','install','log'):
            path=root/name
            if path.is_symlink():
                raise RuntimeError(f'Refusing to clear generated path that is a symlink: {path}')
            if path.exists():shutil.rmtree(path)
        print('Folder/architecture changed; rebuilding native packages from source')
stamp.write_text(json.dumps(current,indent=2)+'\n')

