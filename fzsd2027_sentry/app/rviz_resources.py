#!/usr/bin/env python3
"""Launch RViz with a local map-shader resource fix when the driver supports it.

OGRE 1.12 validates the linked shader before uploading material sampler units.
Explicit bindings avoid that invalid initial state. Other assets/libraries and
all logging remain unchanged. Set NEUPAN_RVIZ_RESOURCE_FIX=off to use stock RViz.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
FRAGMENT = Path('ogre_media/materials/glsl120/indexed_8bit_image.frag')
EXTENSION = 'GL_ARB_shading_language_420pack'


def graphics_capability(text):
    """Require the compatibility context and extension needed by this shader."""
    gl = re.findall(r'^OpenGL version string:\s*(\d+)\.(\d+)', text, re.M)
    glsl = re.findall(r'^OpenGL shading language version string:\s*(\d+)\.(\d+)', text, re.M)
    renderers = re.findall(r'^OpenGL renderer string:\s*(.*)$', text, re.M)
    report = {'gl': gl, 'glsl': glsl, 'renderers': renderers,
              'binding_extension': EXTENSION in set(re.findall(r'\bGL_[A-Za-z0-9_]+\b', text))}
    if not gl or not glsl:
        return False, 'cannot identify the active compatibility GL/GLSL versions', report
    if min(tuple(map(int, version)) for version in gl) < (3, 0):
        return False, 'the active context is older than OpenGL 3.0', report
    if min(tuple(map(int, version)) for version in glsl) < (1, 30):
        return False, 'the active context is older than GLSL 1.30', report
    if not report['binding_extension']:
        return False, 'the active driver does not advertise sampler binding support', report
    return True, 'OpenGL/GLSL and explicit sampler bindings are supported', report


def patch_fragment(source):
    """Patch only the known upstream shader; reject an unfamiliar program."""
    substitutions = [
        (r'^#version 120\s*$', '#version 130\n#extension '+EXTENSION+' : require'),
        (r'^uniform sampler2D eight_bit_image;\s*$',
         'layout(binding=0) uniform sampler2D eight_bit_image;'),
        (r'^uniform sampler1D palette;\s*$',
         'layout(binding=1) uniform sampler1D palette;'),
    ]
    for pattern, replacement in substitutions:
        source, count = re.subn(pattern, replacement, source, flags=re.M)
        if count != 1:
            raise ValueError('map shader differs from the supported upstream GLSL120 source')
    return source


def resource_share(environment):
    for prefix in environment.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if not prefix:
            continue
        root = Path(prefix)
        marker = root/'share/ament_index/resource_index/packages/rviz_rendering'
        share = root/'share/rviz_rendering'
        if marker.is_file() and (share/FRAGMENT).is_file():
            return share.resolve()
    raise FileNotFoundError('rviz_rendering is absent from AMENT_PREFIX_PATH')


def make_overlay(source_share, cache):
    """Mirror installed resources with links; copy/modify only the fragment."""
    source_share = Path(source_share).resolve()
    original = (source_share/FRAGMENT).read_text()
    fixed = patch_fragment(original)
    fingerprint = hashlib.sha256((str(source_share)+'\0'+original+'\0'+fixed).encode()).hexdigest()[:24]
    cache = Path(cache);cache.mkdir(parents=True, exist_ok=True)
    target = cache/fingerprint
    if target.is_dir() and (target/'share/rviz_rendering'/FRAGMENT).read_text() == fixed:
        return target
    with tempfile.TemporaryDirectory(prefix='prepare-', dir=cache) as temporary:
        prefix = Path(temporary)/'prefix'
        share = prefix/'share/rviz_rendering'
        shutil.copytree(source_share, share, copy_function=os.symlink, symlinks=True)
        fragment = share/FRAGMENT
        fragment.unlink()  # Do not follow the mirror link into /opt.
        fragment.write_text(fixed)
        marker = prefix/'share/ament_index/resource_index/packages/rviz_rendering'
        marker.parent.mkdir(parents=True, exist_ok=True);marker.touch()
        (prefix/'resource_fix.json').write_text(json.dumps({
            'source_share': str(source_share), 'fragment': str(FRAGMENT),
            'original_sha256': hashlib.sha256(original.encode()).hexdigest(),
            'fixed_sha256': hashlib.sha256(fixed.encode()).hexdigest(),
            'scope': 'resources only; no libraries or system files replaced'}, indent=2)+'\n')
        try:
            prefix.rename(target)
        except OSError:
            if (target/'share/rviz_rendering'/FRAGMENT).read_text() != fixed:
                raise
    return target


def prepare_environment(environment=None, cache=None, probe=None):
    environment = dict(os.environ if environment is None else environment)
    result = {'status': 'stock', 'reason': '', 'overlay': None}
    if environment.get('NEUPAN_RVIZ_RESOURCE_FIX', 'auto').lower() == 'off':
        own_cache = Path(cache or HERE/'.cache/rviz_resources').resolve()
        prefixes = environment.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
        environment['AMENT_PREFIX_PATH'] = os.pathsep.join(prefix for prefix in prefixes
            if not (Path(prefix).resolve().parent == own_cache
                    and (Path(prefix)/'resource_fix.json').is_file()))
        result['reason'] = 'disabled by NEUPAN_RVIZ_RESOURCE_FIX=off'
        return environment, result
    try:
        if probe is None:
            # mesa-utils is not installed on every robot. Probe the same desktop
            # context with Qt rather than silently losing the map shader fix.
            command = (['glxinfo'] if shutil.which('glxinfo', path=environment.get('PATH'))
                       else [sys.executable, str(HERE/'rviz_gl_probe.py')])
            completed = subprocess.run(command, env=environment, capture_output=True,
                                       text=True, timeout=5, check=True)
            probe = completed.stdout
        supported, reason, graphics = graphics_capability(probe)
        result.update(reason=reason, graphics=graphics)
        if not supported:
            return environment, result
        source = resource_share(environment)
        result['source_share'] = str(source)
        if 'layout(binding=1) uniform sampler1D palette;' in (source/FRAGMENT).read_text():
            result.update(status='already_fixed', reason='the selected resources already declare sampler units')
            return environment, result
        overlay = make_overlay(source, cache or HERE/'.cache/rviz_resources')
        environment['AMENT_PREFIX_PATH'] = str(overlay)+os.pathsep+environment.get('AMENT_PREFIX_PATH', '')
        result.update(status='explicit_bindings', overlay=str(overlay))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        result['reason'] = f'preflight unavailable; keeping original resources: {exc}'
    return environment, result


def main():
    environment, result = prepare_environment()
    print('[neupan_rviz_resources] '+json.dumps(result, ensure_ascii=False), file=sys.stderr, flush=True)
    executable = shutil.which('rviz2', path=environment.get('PATH'))
    if executable is None:
        raise SystemExit('rviz2 is not on PATH; source the ROS setup first')
    os.execve(executable, [executable, *sys.argv[1:]], environment)


if __name__ == '__main__':
    main()
