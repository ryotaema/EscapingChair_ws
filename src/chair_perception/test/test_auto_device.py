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


@pytest.mark.parametrize("providers, expected", [(CUDA, ("rtmo_s", "cuda")), (CPU, ("rtmo_t", "cpu"))])
def test_actual_rtmo_provider(monkeypatch, providers, expected):
    from chair_perception.core.estimator import PoseEstimator

    calls = []

    def fake_rtmo(path, **kwargs):
        calls.append(kwargs["device"])
        return SimpleNamespace(session=SimpleNamespace(get_providers=lambda: providers))

    monkeypatch.setitem(sys.modules, "rtmlib", SimpleNamespace(RTMO=fake_rtmo))
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace())
    if providers == CPU:
        with pytest.warns(RuntimeWarning, match="CUDA"):
            estimator = PoseEstimator("auto", "cuda")
    else:
        estimator = PoseEstimator("auto", "cuda")
    assert (estimator.model, estimator.device) == expected
    assert calls == (["cuda", "cpu"] if providers == CPU else ["cuda"])
