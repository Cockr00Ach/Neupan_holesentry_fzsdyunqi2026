"""UI startup is optional; GUI failures must not stop the robot services."""
import itertools
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import urllib.error

import pytest
import yaml

import open_webpage
import rviz_resources

RUNTIME = Path(__file__).resolve().parents[1] / 'runtime'
sys.path.insert(0, str(RUNTIME))
import run_robot


@pytest.mark.parametrize('mapping', [False, True])
@pytest.mark.parametrize('flags', [[], ['--rviz'], ['--webpage'], ['--rviz', '--webpage'], ['--no-web']])
@pytest.mark.parametrize('core_failure', [False, True])
def test_robot_ui_selection_and_optional_exit(monkeypatch, tmp_path, capsys, mapping, flags, core_failure):
    config = run_robot.ROOT / 'config/robot.yaml'
    io = run_robot.ROOT / 'config/robot_io.yaml'
    monkeypatch.setattr(run_robot, 'ROOT', tmp_path)
    monkeypatch.setattr(run_robot, 'STATE', tmp_path / 'robot.json')
    monkeypatch.setattr(run_robot, 'living', lambda _: [])
    monkeypatch.setattr(run_robot, 'command_publishers', lambda _: [])
    monkeypatch.setattr(run_robot, 'record', lambda *_: None)
    monkeypatch.setattr(run_robot, 'stop', lambda _: 0)
    monkeypatch.setattr(run_robot, 'send_stop', lambda _: None)
    monkeypatch.setattr(run_robot.subprocess, 'run', lambda *_: SimpleNamespace(returncode=0))
    ticks = itertools.count(0, .1)
    monkeypatch.setattr(run_robot, 'time', SimpleNamespace(monotonic=lambda: next(ticks), sleep=lambda _: None))
    launched = {}

    def spawn(arguments, **kwargs):
        name = Path(kwargs['stdout'].name).stem
        launched[name] = arguments
        # A failed/closed GUI must be forgotten, while all core services stay alive.
        code = 1 if name in ('rviz', 'webpage') or (core_failure and name == 'bridge') else None
        return SimpleNamespace(pid=99999, returncode=code, poll=lambda: code)

    monkeypatch.setattr(run_robot.subprocess, 'Popen', spawn)
    monkeypatch.setattr(sys, 'argv', ['run_robot.py', '--config', str(config),
        '--io-config', str(io), '--seconds', '.35', *(['--mapping'] if mapping else []), *flags])
    if core_failure:
        with pytest.raises(RuntimeError, match='bridge exited'):
            run_robot.main()
    else:
        assert run_robot.main() == 0
    assert ('rviz' in launched) == ('--rviz' in flags)
    assert ('webpage' in launched) == ('--webpage' in flags)
    assert ('web' in launched) == ('--no-web' not in flags)
    assert 'use_live_global_map:='+str(mapping).lower() in launched['bridge']
    if '--rviz' in flags:
        assert str(run_robot.APP / ('mapping.rviz' if mapping else 'neupan.rviz')) in launched['rviz']
        if not core_failure:
            assert 'navigation continues' in capsys.readouterr().out
    if '--webpage' in flags:
        assert launched['webpage'][-1] == 'http://127.0.0.1:8088/' + ('mapping' if mapping else 'nav')


def test_conflicting_browser_flags_are_rejected(monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['run_robot.py', '--webpage', '--no-web'])
    with pytest.raises(SystemExit) as error:
        run_robot.main()
    assert error.value.code == 2


def test_browser_waits_for_page_then_opens(monkeypatch):
    calls = []
    attempts = iter([urllib.error.URLError('not ready'), SimpleNamespace(status=200)])

    class Opener:
        def open(self, url, timeout):
            item = next(attempts)
            calls.append(url)
            if isinstance(item, Exception):
                raise item
            class Response:
                status = item.status
                def __enter__(self): return self
                def __exit__(self, *_): pass
            return Response()

    monkeypatch.setattr(open_webpage.urllib.request, 'build_opener', lambda *_: Opener())
    monkeypatch.setenv('DISPLAY', ':test')
    monkeypatch.setattr(open_webpage.shutil, 'which', lambda _: '/test/xdg-open')
    monkeypatch.setattr(open_webpage.subprocess, 'run', lambda args, **kw:
        calls.append(args) or SimpleNamespace(returncode=0))
    assert open_webpage.open_when_ready('http://127.0.0.1:8088/mapping') == 0
    assert len(calls) == 3
    assert calls[-1] == ['/test/xdg-open', 'http://127.0.0.1:8088/mapping']


def test_browser_readiness_timeout_does_not_open(monkeypatch):
    monkeypatch.setattr(open_webpage.subprocess, 'run', lambda *_, **kw: pytest.fail('browser must not open'))
    assert open_webpage.open_when_ready('http://127.0.0.1:8088/nav', timeout=0) == 1


def test_browser_launcher_has_a_deadline(monkeypatch):
    class Response:
        status = 200
        def __enter__(self): return self
        def __exit__(self, *_): pass
    opener = SimpleNamespace(open=lambda *_, **kw: Response())
    monkeypatch.setattr(open_webpage.urllib.request, 'build_opener', lambda *_: opener)
    monkeypatch.setenv('DISPLAY', ':test')
    monkeypatch.setattr(open_webpage.shutil, 'which', lambda _: '/test/xdg-open')
    def hang(args, **kwargs):
        assert kwargs['timeout'] == 10.
        raise subprocess.TimeoutExpired(args, 10.)
    monkeypatch.setattr(open_webpage.subprocess, 'run', hang)
    assert open_webpage.open_when_ready('http://127.0.0.1:8088/nav') == 1


@pytest.mark.parametrize('name', ['mapping.rviz', 'neupan.rviz'])
def test_default_profiles_avoid_camera_transformer_crash(name):
    config = yaml.safe_load((Path(__file__).parent / name).read_text())
    displays = config['Visualization Manager']['Displays']
    # A disabled CameraDisplay still receives transformerChanged during load.
    assert not any(d['Class'] == 'rviz_default_plugins/Camera' for d in displays)
    assert any(d['Class'] == 'rviz_default_plugins/Map' and d['Enabled'] for d in displays)
    assert any(d['Name'] == 'NeuPAN Obstacles' and d['Enabled'] for d in displays)


def test_missing_glxinfo_uses_bounded_qt_probe(monkeypatch, tmp_path):
    commands = []
    monkeypatch.setattr(rviz_resources.shutil, 'which', lambda *_, **kw: None)
    def probe(command, **kwargs):
        commands.append(command)
        assert kwargs['timeout'] == 5
        return SimpleNamespace(stdout='')
    monkeypatch.setattr(rviz_resources.subprocess, 'run', probe)
    _, report = rviz_resources.prepare_environment({'PATH': '/usr/bin'}, tmp_path)
    assert Path(commands[0][1]).name == 'rviz_gl_probe.py'
    assert report['status'] == 'stock'
