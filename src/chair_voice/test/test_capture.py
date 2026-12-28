"""ROSメッセージを使うが，実機・モデル・音声出力は不要．"""
import threading
import time
from unittest.mock import Mock

import pytest

pytest.importorskip('chair_interfaces.msg')
from chair_interfaces.msg import PersonDetection, PersonDetections, RobotState
from sensor_msgs.msg import CompressedImage

from chair_voice import voice_node as voice
from chair_voice.core import Plan


def frame(n):
    img = CompressedImage(data=[n])
    img.header.stamp.sec = n
    person = PersonDetection(track_id=1, scores=[n / 10.] * 17,
                             bbox_x_min=15., bbox_x_max=85., bbox_y_min=10., bbox_y_max=90.)
    det = PersonDetections(header=img.header, people=[person], target_index=0,
                           image_width=100, image_height=100)
    return img, det


@pytest.fixture
def node(monkeypatch):
    n = voice.VoiceNode.__new__(voice.VoiceNode)
    n.frames = voice.deque(maxlen=30)
    n.keeper = voice.SnapshotKeeper(8)
    n.snapshot = None
    n.thinking = False
    n.think_timeout_s = 6
    n.lock = threading.Condition()
    n.once = n.use_vlm = True
    n.cancel = n.reloading = False
    n.cycle = n.broken = 0
    n.state = n.save_dir = ''
    n.image = n.image_sub = n.capture = None
    n.image_max_age_s = 1
    n.image_size = 336
    n.color_template = ''
    n.crop_margin = .2
    n.vlm_mode = 'feature'
    n.single_prompt = n.feature_prompt = n.held_prompt = n.head_prompt = 'test'
    n.head_words = n.held_words = {}
    n._images = n.get_logger = Mock()
    n.player, n.planner, n.ollama = Mock(), Mock(), Mock()
    n._say = Mock()
    n._fill = Mock(return_value='test')
    n.ollama.generate.return_value = '{"top":"赤い服"}'
    monkeypatch.setattr(voice, 'decode_jpeg', Mock(return_value=Mock(shape=(100, 100))))
    monkeypatch.setattr(voice, 'prepare_image', Mock(return_value='image'))
    return n


def speak(n, kind='escaped'):
    n.planner.plan.return_value = Plan(kind, templates=True, fallback='fixed')
    n._speak(4, time.monotonic(), n.cycle)


@pytest.mark.parametrize('once, calls, chosen', [(False, 3, 2), (True, 1, 8)])
def test_compare(node, once, calls, chosen):
    node.once = once
    if once:
        node._on_state(RobotState(state='WARY'))
    for i in (1, 8, 3, 4, 2):
        image, det = frame(i)
        node._on_dets(det)
        node._on_image(image)
    if once:
        node._on_state(RobotState(state='ESCAPE'))
        node.ollama.generate.assert_not_called()
        node._on_state(RobotState(state='OBSERVE'))
    speak(node)
    voice.decode_jpeg.assert_called_once_with(bytes([chosen]))
    assert node.ollama.generate.call_count == calls
    if once:
        assert 'num_predict' not in node.ollama.generate.call_args.kwargs
        speak(node, 'failed_sit')
        speak(node)
        assert node.ollama.generate.call_count == 1


def test_abort_and_direct_escape(node):
    node._on_state(RobotState(state='WARY'))
    img, det = frame(8)
    node._on_image(img)
    node._on_dets(det)
    node._on_state(RobotState(state='WATCH'))
    assert node.capture is None
    node._on_state(RobotState(state='ESCAPE'))
    img, det = frame(2)
    node._on_image(img)
    node._on_dets(frame(3)[1])
    assert node.capture.best is None
    node._on_dets(det)
    node._on_state(RobotState(state='OBSERVE'))
    node.ollama.generate.return_value = 'invalid'
    speak(node)
    voice.decode_jpeg.assert_called_once_with(bytes([2]))
    node._say.assert_called_once_with('fixed', node.cycle)


def test_next_approach_discards_old_answer(node):
    node._on_state(RobotState(state='ESCAPE'))
    img, det = frame(4)
    node._on_image(img)
    node._on_dets(det)
    node._on_state(RobotState(state='OBSERVE'))

    def delayed(*args, **kwargs):
        node._on_state(RobotState(state='WARY'))
        return '{"held":"phone"}'

    node.ollama.generate.side_effect = delayed
    speak(node)
    node._say.assert_not_called()
    assert node.capture.best is None


def test_startup_then_auto_again(node, monkeypatch):
    node.startup_line = 'おはよう！'
    node.startup_pending = True
    node.pending = None
    node.event_max_age_s = 3
    node.voicevox = Mock()
    node.planner.plan.return_value = Plan('ready', fallback='自動運転開始')
    for index in range(3):
        if index:
            node._on_taunt(voice.TauntEvent(kind=voice.KIND_READY))
        monkeypatch.setattr(voice.rclpy, 'ok', Mock(side_effect=[True, False]))
        node._worker()
        assert not node.startup_pending
    assert [c.args[0] for c in node._say.call_args_list] == ['おはよう！', '自動運転開始', '自動運転開始']
    node.ollama.generate.assert_not_called()


def test_auto_interrupts_startup_but_not_robot_lost(node):
    node.busy = True
    node.active_kind = None
    node.pending = None
    node._on_taunt(voice.TauntEvent(kind=voice.KIND_READY))
    node.player.interrupt.assert_called_once()
    node._on_taunt(voice.TauntEvent(kind=0))
    assert node.pending[0] == voice.KIND_READY
    node._on_taunt(voice.TauntEvent(kind=voice.KIND_ROBOT_LOST))
    node._on_taunt(voice.TauntEvent(kind=voice.KIND_READY))
    assert node.pending[0] == voice.KIND_ROBOT_LOST


def test_warming_uses_fixed_line_without_waiting(node):
    node.reloading = True
    node._snapshot = Mock(return_value=object())
    speak(node)
    node.ollama.generate.assert_not_called()
    node._say.assert_called_once_with('fixed', node.cycle)


@pytest.mark.parametrize('level,cached,expected', [
    (240, True, '白い服！'), (160, True, 'fixed'), (30, True, '黒い服！'), (240, False, 'fixed'),
])
def test_color_escape_no_ollama(node, level, cached, expected):
    import numpy as np
    img, det = frame(9)
    person = det.people[0]
    for idx, x, y in [(5, 20, 10), (6, 80, 10), (11, 20, 90), (12, 80, 90)]:
        person.keypoints[2 * idx] = x
        person.keypoints[2 * idx + 1] = y
    node._snapshot = Mock(return_value=((bytes(img.data), 0), (det, 0)))
    voice.decode_jpeg.return_value = np.full((100, 100, 3), level, np.uint8)
    node.color_template = '{f}！'
    node.voicevox = Mock()
    node.voicevox.load.return_value = cached
    node.planner.plan.return_value = Plan('escaped', first_line='first', templates=True, fallback='fixed')
    node._speak(4, time.monotonic(), node.cycle)
    node.ollama.generate.assert_not_called()
    node._say.assert_called_once_with(expected, node.cycle)
    person.scores[5] = 0.
    assert voice.shirt_color(voice.decode_jpeg.return_value, det) == ''


@pytest.mark.parametrize('once,fail', [(True, False), (False, True)])
def test_warmup_releases_worker(node, once, fail):
    node.once = once
    node.reloading = True
    node.single_prompt = 'single'
    if fail:
        node.ollama.warm_up.side_effect = TimeoutError()
    node._warm_up()
    node.ollama.warm_up.assert_called_once_with(image_size=336, feature_prompt='single' if once else 'test')
    assert not node.reloading
    assert node.get_logger().error.called == fail


def test_warmup_request(monkeypatch):
    import base64
    from chair_voice import clients
    post = Mock()
    post.return_value.json.return_value = {'done': True}
    monkeypatch.setattr(clients.requests, 'post', post)
    get = Mock()
    get.return_value.json.return_value = {'models': [
        dict(name='model:latest', size=100, size_vram=100, context_length=4096)]}
    monkeypatch.setattr(clients.requests, 'get', get)
    client = clients.Ollama('http://localhost:11434', 'model', 'system', keep_alive='24h')
    client.warm_up(feature_prompt='feature', image_size=256)
    assert post.call_count == 2
    assert 'images' not in post.call_args_list[0].kwargs['json']
    data = post.call_args.kwargs['json']
    assert data['prompt'] == 'feature' and data['system'] == ''
    assert data['keep_alive'] == '24h' and data['options']['num_predict'] == 2
    assert clients.decode_jpeg(base64.b64decode(data['images'][0])).shape == (256, 192, 3)


@pytest.mark.parametrize('change', [
    {'size_vram': 999}, {'name': 'model:7b'}, {'context_length': 4096},
    {'size_vram': None}, {'size': 0, 'size_vram': 0},
])
def test_gpu_required_before_every_image(monkeypatch, change):
    from chair_voice import clients
    get, post = Mock(), Mock()
    monkeypatch.setattr(clients.requests, 'get', get)
    monkeypatch.setattr(clients.requests, 'post', post)
    post.return_value.json.return_value = {'done': True, 'response': 'ok'}
    model = dict(name='model:3b', size=1000, size_vram=1000, context_length=2048)
    get.return_value.json.return_value = {'models': [dict(model, **change)]}
    client = clients.Ollama('http://localhost', 'model:3b', '', num_ctx=2048)
    with pytest.raises(RuntimeError):
        client.warm_up()
    assert post.call_count == 1 and 'images' not in post.call_args.kwargs['json']
    get.return_value.json.return_value = {'models': [model]}
    assert client.generate('prompt', 'image') == 'ok'
    get.return_value.json.return_value = {'models': []}
    with pytest.raises(RuntimeError):
        client.generate('prompt', 'image')
    get.side_effect = TimeoutError()
    with pytest.raises(TimeoutError):
        client.generate('prompt', 'image')
    assert post.call_count == 2


@pytest.mark.parametrize('status, reload', [('ready', None), ('unknown', None),
                                           ('missing', False), ('partial', True)])
def test_manual_gpu_recovery(node, status, reload):
    node.busy = False
    node._warm_up = Mock()
    node.ollama.gpu_status.return_value = status
    node.state = 'ESCAPE'
    node._check_recovery()
    node.ollama.gpu_status.assert_not_called()
    node._recover_gpu()
    node._warm_up.assert_not_called()
    node.state = 'MANUAL'
    node._recover_gpu()
    if reload is None:
        node._warm_up.assert_not_called()
    else:
        node._warm_up.assert_called_once_with(reload_model=reload)


def test_early_recovers_after_failed_startup(node):
    node.ollama.warm_up.side_effect = TimeoutError()
    node._warm_up()
    node.early_think_s = 3
    node._early_ask = lambda early: early['done'].set()
    node._start_early(node.cycle)
    assert node.early['done'].wait(1)


def test_pad_feedback_does_not_interrupt(node):
    node.busy = True
    node.active_kind = 4
    node.pending = None
    node._on_taunt(voice.TauntEvent(kind=12))
    node._on_taunt(voice.TauntEvent(kind=18))
    assert node.pending[0] == 18
    node.player.interrupt.assert_not_called()
    node.ollama.generate.assert_not_called()
