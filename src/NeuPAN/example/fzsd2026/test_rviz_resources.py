"""Launcher/resource fallback tests; no GUI, ROS context or GL is started."""
from pathlib import Path

import pytest

from rviz_resources import EXTENSION, FRAGMENT, graphics_capability, make_overlay, prepare_environment


CAPABLE = '''OpenGL renderer string: test GPU
OpenGL version string: 3.3 (Compatibility Profile) Mesa
OpenGL shading language version string: 3.30
    GL_ARB_shading_language_420pack GL_ARB_multitexture
'''
STOCK = '''#version 120
varying vec2 UV;
uniform sampler2D eight_bit_image;
uniform sampler1D palette;
uniform float alpha;
void main() {gl_FragColor=texture1D(palette,0.999*texture2D(eight_bit_image,UV).x);}
'''


@pytest.fixture
def resources(tmp_path):
    prefix=tmp_path/'ros';share=prefix/'share/rviz_rendering'
    shader=share/FRAGMENT;shader.parent.mkdir(parents=True);shader.write_text(STOCK)
    (share/'untouched.txt').write_text('original asset')
    marker=prefix/'share/ament_index/resource_index/packages/rviz_rendering'
    marker.parent.mkdir(parents=True);marker.touch()
    env={'AMENT_PREFIX_PATH':str(prefix),'PATH':'/usr/bin','DISPLAY':':42'}
    return share,env


@pytest.mark.parametrize('probe', ['',CAPABLE.replace('GL_ARB_shading_language_420pack',''),
                                 CAPABLE.replace('3.3 (Compatibility','2.1 (Compatibility'),
                                 CAPABLE.replace('3.30','1.20')])
def test_unsupported_or_unknown_driver_retains_stock_environment(resources,tmp_path,probe):
    share,env=resources
    selected,report=prepare_environment(env,tmp_path/'cache',probe)
    assert selected==env and report['status']=='stock' and report['overlay'] is None
    assert (share/FRAGMENT).read_text()==STOCK
    assert not (tmp_path/'cache').exists()


def test_supported_driver_only_overrides_this_process_resources(resources,tmp_path):
    share,env=resources;before=env.copy()
    selected,report=prepare_environment(env,tmp_path/'cache',CAPABLE)
    assert env==before and selected['DISPLAY']==env['DISPLAY']
    assert selected['PATH']==env['PATH'] and report['status']=='explicit_bindings'
    prefix=Path(report['overlay']);shader=prefix/'share/rviz_rendering'/FRAGMENT
    assert selected['AMENT_PREFIX_PATH'].split(':')==[str(prefix),env['AMENT_PREFIX_PATH']]
    assert not shader.is_symlink() and 'layout(binding=1)' in shader.read_text()
    assert (share/FRAGMENT).read_text()==STOCK
    assert (prefix/'share/rviz_rendering/untouched.txt').is_symlink()
    assert (prefix/'share/ament_index/resource_index/packages/rviz_rendering').is_file()
    assert 'void main() {gl_FragColor=texture1D(palette,0.999*texture2D(eight_bit_image,UV).x);}' in shader.read_text()


def test_explicit_disable_preserves_stock(resources,tmp_path):
    share,env=resources;env['NEUPAN_RVIZ_RESOURCE_FIX']='off'
    selected,report=prepare_environment(env,tmp_path/'cache',CAPABLE)
    assert selected==env and report['status']=='stock'
    assert not (tmp_path/'cache').exists()


def test_unfamiliar_shader_falls_back_without_rewriting_it(resources,tmp_path):
    share,env=resources;unknown=STOCK.replace('#version 120','#version 330')
    (share/FRAGMENT).write_text(unknown)
    selected,report=prepare_environment(env,tmp_path/'cache',CAPABLE)
    assert selected==env and report['status']=='stock'
    assert (share/FRAGMENT).read_text()==unknown


def test_overlay_is_reused_and_never_double_patched(resources,tmp_path):
    share,env=resources;cache=tmp_path/'cache'
    first=make_overlay(share,cache);second=make_overlay(share,cache)
    assert first==second
    selected,report=prepare_environment({'AMENT_PREFIX_PATH':str(first)},cache,CAPABLE)
    assert selected['AMENT_PREFIX_PATH']==str(first) and report['status']=='already_fixed'


def test_explicit_disable_removes_an_inherited_owned_overlay(resources,tmp_path):
    share,env=resources;cache=tmp_path/'cache'
    inherited,_=prepare_environment(env,cache,CAPABLE)
    inherited['NEUPAN_RVIZ_RESOURCE_FIX']='off'
    selected,report=prepare_environment(inherited,cache,CAPABLE)
    assert selected['AMENT_PREFIX_PATH']==env['AMENT_PREFIX_PATH']
    assert report['status']=='stock' and (share/FRAGMENT).read_text()==STOCK


def test_capability_query_reports_active_compatibility_context():
    supported,reason,report=graphics_capability(CAPABLE)
    assert supported and report['binding_extension']
    assert report['gl']==[('3','3')] and report['glsl']==[('3','30')]


def test_glxinfo_comma_separated_extension_list_is_recognised():
    supported,_,report=graphics_capability(CAPABLE.replace(EXTENSION,EXTENSION+','))
    assert supported and report['binding_extension']
