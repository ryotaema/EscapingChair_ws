"""GUI から ROS を起動するときの音声設定と ONNX Runtime の探索順を確認する．"""
import os
from pathlib import Path
import runpy

import pytest

launch_env = runpy.run_path(str(Path(__file__).parents[1] / 'host' / 'auto_run.py'))['launch_env']


def test_gui_windows_audio(monkeypatch):
    monkeypatch.delenv('CHAIR_WINDOWS_AUDIO', raising=False)
    assert launch_env()['CHAIR_WINDOWS_AUDIO'] == '0'   # 既定は paplay
    assert 'CHAIR_WINDOWS_AUDIO' not in os.environ
    monkeypatch.setenv('CHAIR_WINDOWS_AUDIO', '1')
    assert launch_env()['CHAIR_WINDOWS_AUDIO'] == '1'


@pytest.mark.parametrize('enabled,driver,provider', [
    (True, True, True), (False, True, True), (True, False, True), (True, True, False),
])
def test_launch_env(monkeypatch, tmp_path, enabled, driver, provider):
    deps = Path(__file__).resolve().parents[3] / '.venv' / 'chair-perception'
    gpu = tmp_path / '.local/share/escaping-chair/gpu-1.23.2'
    if provider:
        (gpu / 'onnxruntime/capi').mkdir(parents=True)
        (gpu / 'onnxruntime/capi/libonnxruntime_providers_cuda.so').touch()
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('CHAIR_GPU', '1' if enabled else '0')
    monkeypatch.setenv('PYTHONPATH', f'{deps}:/ros:{gpu}/')
    exists, isdir = os.path.exists, os.path.isdir
    monkeypatch.setattr(os.path, 'exists', lambda p: driver if p == '/usr/lib/wsl/lib/libcuda.so.1' else exists(p))
    monkeypatch.setattr(os.path, 'isdir', lambda p: p == str(deps) or isdir(p))
    expected = [str(deps), '/ros']
    if enabled and driver and provider:
        expected.insert(0, str(gpu))
    assert launch_env()['PYTHONPATH'].split(os.pathsep) == expected
