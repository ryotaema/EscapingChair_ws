import os
import sys
from types import SimpleNamespace

import pytest

from chair_perception.core.estimator import _auto_device

CUDA = ["CUDAExecutionProvider", "CPUExecutionProvider"]
CPU = ["CPUExecutionProvider"]


@pytest.mark.parametrize("path, providers, expected", [
    ("/proc/driver/nvidia/version", CUDA, "cuda"),    # Ubuntu
    ("/usr/lib/wsl/lib/libcuda.so.1", CUDA, "cuda"),  # WSL
    ("/usr/lib/wsl/lib/libcuda.so.1", CPU, "cpu"),    # GPU はあるが onnxruntime が CPU 版
    ("/dev/dxg", CUDA, "cpu"),                        # WSL だが NVIDIA ではない
    (None, CUDA, "cpu"),                              # GPU なし
])
def test_auto_device(monkeypatch, path, providers, expected):
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace(get_available_providers=lambda: providers))
    monkeypatch.setattr(os.path, "exists", lambda p: p == path)
    assert _auto_device() == expected
