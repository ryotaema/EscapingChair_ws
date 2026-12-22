"""実機やROSを起動せず、ボタンからGUIに渡る指令を確認する。"""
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
    assert app.auto.send.call_args_list == [call('ping'), call(cmd), call('ping')]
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
    assert a.send.call_args_list == [call('ping'), call(f'say {kind}'), call('ping')]
