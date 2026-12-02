"""Compile and exercise the exact force-integral helper used by Gazebo."""
from pathlib import Path
import subprocess
import shutil
import pytest


def test_production_integrator_against_friction_stop_and_rotating_frames(tmp_path):
    here=Path(__file__).resolve().parent
    include=here.parents[3]/'src/fzsd2026_gazebo_simulator/rmoss_gazebo/rmoss_gz_plugins/plugins/mecanum_drive2'
    if not (include/'PlanarIntegral.hh').is_file() or shutil.which('g++') is None:
        pytest.skip('requires the sibling Gazebo plugin source and a C++ compiler')
    executable=tmp_path/'test_mecanum_integral'
    subprocess.run(['g++','-std=c++14','-O2','-Wall','-Wextra','-pedantic',
                    '-I',str(include),str(here/'test_mecanum_integral.cpp'),'-o',str(executable)],check=True)
    result=subprocess.run([str(executable)],text=True,capture_output=True,check=True)
    assert 'All production PlanarIntegral checks passed' in result.stdout
