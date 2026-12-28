"""実機やROSを起動せず，ボタンからGUIに渡る指令を確認する．"""
import sys
from pathlib import Path
from queue import Queue
from unittest.mock import Mock, call

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'host'))
import chair_gui
import pad


def test_start_edges(monkeypatch):
    pg = pytest.importorskip('pygame')
    monkeypatch.setattr(pad, 'sdl_ctl', Mock())
    p = pad.Pad()
    p.ctl = Mock()
    p.ctl.get_axis.return_value = 0
    keys = {pg.CONTROLLER_BUTTON_LEFTSHOULDER, pg.CONTROLLER_BUTTON_START}
    p.ctl.get_button.side_effect = lambda k: k in keys
    assert not p.poll().auto
    keys.remove(pg.CONTROLLER_BUTTON_START)
    assert not p.poll().auto
    keys.add(pg.CONTROLLER_BUTTON_START)
    assert p.poll().auto
    assert not p.poll().auto
    keys.clear()
    p.poll()
    keys.add(pg.CONTROLLER_BUTTON_START)
    assert not p.poll().auto
    keys.add(pg.CONTROLLER_BUTTON_LEFTSHOULDER)
    assert not p.poll().auto
    keys.remove(pg.CONTROLLER_BUTTON_START)
    p.poll()
    keys.add(pg.CONTROLLER_BUTTON_START)
    p.ctl.get_axis.return_value = 20000
    assert not p.poll().auto
    keys.add(pg.CONTROLLER_BUTTON_BACK)
    assert p.poll().manual


@pytest.fixture
def app():
    g = chair_gui.App.__new__(chair_gui.App)
    g.auto = Mock(stop_t=None, alive=True, q=Queue(), state_t=10, hw_t=10)
    g.auto.state = dict(state='MANUAL', path='ROOT/MANUAL', t=1, last='', cushions=4, ejected=False)
    g.auto.hw = dict(state=['DRIVE_POWER'], alarm=[], armed=True, sequence='')
    g.auto_pending = None
    g.pad_block, g.pad_cyl, g.auto_drive_until = False, 0, 0.0
    g.auto_btns = {k: Mock() for k in ('auto', 'manual', 'reset', 'ejector_reload', 'reload', 'ejector_arm')}
    g.auto_label = g.auto_sub = g._show_status = g.logline = Mock()
    return g


def test_first_press_only_launches(app):
    app.auto = app.cam = app.voice = app.seq = app.jog = app.test_gen = None
    app.last_tick = 0
    app.pad_block = False
    app.pad = Mock()
    app.pad.poll.return_value = pad.PadState(auto=True, deadman=True)
    app.link = Mock(alive=True)
    app.auto_toggle = Mock()
    app._tick()
    app.auto_toggle.assert_called_once()
    app.link.drive.assert_not_called()


@pytest.mark.parametrize('block', ['stale', 'estop', 'alarm', 'busy', 'emergency', 'starting', 'stopping', None])
def test_second_press(app, block):
    a = app.auto
    if block == 'stale':
        a.hw_t = 8
    elif block == 'estop':
        a.hw['state'].append('ESTOP')
    elif block == 'alarm':
        a.hw['alarm'] = ['DRV_L']
    elif block == 'busy':
        a.hw['sequence'] = 'arm'
    elif block == 'emergency':
        a.state['path'] = 'ROOT/EMERGENCY'
    elif block == 'starting':
        a.state = None
    elif block == 'stopping':
        a.stop_t = 10
    app._tick_auto(10, pad.PadState(auto=True))
    assert a.send.call_args_list == ([call('ping')] if block else [call('ping'), call('auto')])


@pytest.mark.parametrize('cancel', ['back', 'stale', None])
def test_arm_before_auto(app, cancel):
    a = app.auto
    a.hw['armed'] = False
    app._tick_auto(10, pad.PadState(auto=True))
    a.send.assert_called_with('ejector_arm')
    a.hw['armed'] = True
    if cancel != 'stale':
        a.hw_t = a.state_t = 12
    app._tick_auto(12, pad.PadState(manual=cancel == 'back'))
    assert app.auto_pending is None
    assert (call('auto') in a.send.call_args_list) == (cancel is None)
    if cancel == 'back':
        a.send.assert_called_with('manual')


@pytest.mark.parametrize('button, cmd', [('A', 'ejector_reload'), ('X', 'reload'), ('Y', 'ejector_arm')])
def test_cushion_press_once(app, monkeypatch, button, cmd):
    pg = pytest.importorskip('pygame')
    monkeypatch.setattr(pad, 'sdl_ctl', Mock())
    p = pad.Pad()
    p.ctl = Mock()
    p.ctl.get_axis.return_value = 0
    key = getattr(pg, 'CONTROLLER_BUTTON_' + button)
    keys = {key}
    if button != 'X':
        keys.add(pg.CONTROLLER_BUTTON_LEFTSHOULDER)
    p.ctl.get_button.side_effect = lambda k: k in keys
    assert not p.poll().cushion
    keys.remove(key)
    p.poll()
    keys.add(key)
    app.auto.hw.update(connected=True, armed=False)
    app._tick_auto(10, p.poll())
    app._tick_auto(10, p.poll())
    sent = [c for c in app.auto.send.call_args_list if not c.args[0].startswith('drive ')]  # LB を押している間は走行の指令（0）も送る
    assert sent == [call('ping'), call(cmd), call('ping')]
    p.poll()
    keys.clear()
    p.poll()
    keys.add(key)
    p.ctl.get_axis.return_value = 20000
    assert p.poll().cushion == 'blocked'


@pytest.mark.parametrize('block, kind', [('AUTO', 15), ('EMERGENCY', 17), ('busy', 18),
                                        ('stale', 16), ('no_lb', 19), ('alarm', 16),
                                        ('empty', 20), ('armed', 21)])
def test_cushion_refused_not_deferred(app, block, kind):
    a = app.auto
    app._auto_logline = Mock()
    a.hw.update(connected=True, armed=block == 'armed', sequence='arm' if block == 'busy' else '')
    if block in ('AUTO', 'EMERGENCY'):
        a.state['path'] = 'ROOT/' + block
    if block == 'stale':
        a.hw_t = 8
    if block == 'alarm':
        a.hw['alarm'] = ['DRV_L']
    if block == 'empty':
        a.state['cushions'] = 0
    app._tick_auto(10, pad.PadState(deadman=block != 'no_lb', cushion='ejector_arm'))
    app._tick_auto(10, pad.PadState())
    sent = [c for c in a.send.call_args_list if not c.args[0].startswith('drive')]  # LB を押している間は速さ 0 も送る
    assert sent == [call('ping'), call(f'say {kind}'), call('ping')]


def _manual_app(app):
    app.pad_block = False
    app.pad_cyl = 0
    app.auto_drive_until = 0.0
    return app


@pytest.mark.parametrize('path', ['ROOT/MANUAL', 'ROOT/AUTO/WATCH'])
def test_manual_drive_after_auto(app, path):
    """AUTO から MANUAL に戻したあと，LB＋スティックで走る（AUTO 中は送らない）．"""
    _manual_app(app)
    a = app.auto
    a.state['path'] = path
    app._tick_auto(10, pad.PadState(deadman=True, linear=1.0, angular=0.0))
    drives = [c for c in a.send.call_args_list if c.args[0].startswith('drive')]
    if path != 'ROOT/MANUAL':
        assert drives == []
        return
    assert drives == [call('drive 1.000 0.000 0')]
    a.send.reset_mock()
    app._tick_auto(10.1, pad.PadState())
    assert call('drive 0 0 0') in a.send.call_args_list
    a.send.reset_mock()
    app._tick_auto(10.5, pad.PadState())
    assert not [c for c in a.send.call_args_list if c.args[0].startswith('drive')]


def test_manual_drive_blocked_after_stop_all(app):
    _manual_app(app).pad_block = True
    app._tick_auto(10, pad.PadState(deadman=True, linear=1.0))
    assert not [c for c in app.auto.send.call_args_list if c.args[0].startswith('drive')]


def test_manual_cyl_and_fire(app):
    _manual_app(app)
    a = app.auto
    app._tick_auto(10, pad.PadState(cyl=1))
    app._tick_auto(10.05, pad.PadState(cyl=1))
    app._tick_auto(10.1, pad.PadState(fire=True))
    sent = [c.args[0] for c in a.send.call_args_list if c.args[0] != 'ping']
    assert sent == ['cyl 1', 'cyl 1', 'cyl 0', 'fire']
    a.send.reset_mock()
    a.hw['sequence'] = 'fire'   # 射出機構が動いている間は送らない
    app._tick_auto(10.2, pad.PadState(cyl=1, fire=True))
    assert [c.args[0] for c in a.send.call_args_list if c.args[0] != 'ping'] == []


def test_reconnect_after_auto(app, monkeypatch):
    app.auto = None
    app.link = None
    app.port_var = Mock(get=Mock(return_value='/dev/null'))
    app.root = Mock()
    monkeypatch.setattr(chair_gui, 'port_users', lambda p: ['1: ros2 launch'])
    app.toggle_connect = Mock()
    app._reconnect_after_auto(2)       # ROS がまだ Pico を開いている → 待つ
    app.toggle_connect.assert_not_called()
    app.root.after.assert_called_once_with(500, app._reconnect_after_auto, 1)
    monkeypatch.setattr(chair_gui, 'port_users', lambda p: [])
    app.toggle_connect.side_effect = lambda: setattr(app, 'link', Mock())
    app._reconnect_after_auto(1)
    app.toggle_connect.assert_called_once()


def test_auto_run_drive_twist():
    import auto_run
    c = Mock(sign_linear=1.0, sign_angular=-1.0, max_linear_mps=0.2, max_angular_rps=1.0,
             turbo_linear_mps=0.62, turbo_angular_rps=2.0)
    assert auto_run.drive_twist(c, 0.5, 1.0, False) == (0.1, -1.0)
    assert auto_run.drive_twist(c, 2.0, 0.0, True) == (0.62, 0.0)   # -1〜1 に切る
