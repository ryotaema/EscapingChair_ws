"""画像 → 人ごとの関節（COCO 17 点）。rtmlib（Apache-2.0）の ONNX モデルを onnxruntime で動かす。

モデルの選定理由は docs/perception.md の冒頭．
  rtmo_t / rtmo_s / rtmo_m / rtmo_l    : 1 段式（人数が増えても処理時間がほぼ一定．rtmo_t は入力が 416x416 で CPU 向け）
  topdown_s（YOLOX-tiny + RTMPose-s）   : 2 段式（人を切り出してから関節を推定）
  topdown_m（YOLOX-m + RTMPose-m）
重みは初回に ~/.cache/rtmlib へダウンロードされる。オフラインの PC では model_path に .onnx を指定する。
"""
from __future__ import annotations

import numpy as np

_BASE = "https://download.openmmlab.com/mmpose/v1/projects/"
MODELS = {
    "rtmo_t": _BASE + "rtmo/onnx_sdk/rtmo-t_8xb32-600e_body7-416x416-f48f75cb_20231219.zip",
    "rtmo_s": _BASE + "rtmo/onnx_sdk/rtmo-s_8xb32-600e_body7-640x640-dac2bf74_20231211.zip",
    "rtmo_m": _BASE + "rtmo/onnx_sdk/rtmo-m_16xb16-600e_body7-640x640-39e78cc4_20231211.zip",
    "rtmo_l": _BASE + "rtmo/onnx_sdk/rtmo-l_16xb16-600e_body7-640x640-b37118ce_20231211.zip",
}
_INPUT_SIZE = {"rtmo_t": (416, 416)}  # 書いていないものは 640x640
_TOPDOWN = {
    "topdown_s": ((_BASE + "rtmposev1/onnx_sdk/yolox_tiny_8xb8-300e_humanart-6f3252f9.zip", (416, 416)),
                  _BASE + "rtmposev1/onnx_sdk/rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.zip"),
    "topdown_m": ((_BASE + "rtmposev1/onnx_sdk/yolox_m_8xb8-300e_humanart-c2c7a14a.zip", (640, 640)),
                  _BASE + "rtmposev1/onnx_sdk/rtmpose-m_simcc-body7_pt-body7_420e-256x192-e48f03d0_20230504.zip"),
}
AVAILABLE = sorted(MODELS) + sorted(_TOPDOWN)


# どれかがあれば NVIDIA の GPU が使える．WSL には Linux のドライバがなく，Windows のドライバが libcuda を置く
# （WSL の /dev/dxg は NVIDIA 以外の GPU でもできるので使わない）
_NVIDIA_PATHS = ("/proc/driver/nvidia/version", "/dev/nvidia0", "/usr/lib/wsl/lib/libcuda.so.1")


def _auto_device() -> str:
    """NVIDIA の GPU と，CUDA の使える onnxruntime の両方があれば cuda，なければ cpu"""
    import os
    import onnxruntime
    gpu = any(os.path.exists(p) for p in _NVIDIA_PATHS)
    return "cuda" if gpu and "CUDAExecutionProvider" in onnxruntime.get_available_providers() else "cpu"


class PoseEstimator:
    def __init__(self, model: str = "rtmo_s", device: str = "cuda", score_thr: float = 0.3,
                 model_path: str = ""):
        auto_model = model == "auto"
        if device == "auto":
            device = _auto_device()
        if model == "auto":  # CPU では rtmo_s だと約 9 fps しか出ない
            model = "rtmo_s" if device.startswith("cuda") else "rtmo_t"
        self.device = device
        if device.startswith("cuda"):
            import onnxruntime
            if hasattr(onnxruntime, "preload_dlls"):
                onnxruntime.preload_dlls()  # pip の CUDA / cuDNN（torch と一緒に入るもの）を読み込む
        self.model = model
        if model in MODELS:
            from rtmlib import RTMO
            self._rtmo = RTMO(model_path or MODELS[model], model_input_size=_INPUT_SIZE.get(model, (640, 640)),
                              backend="onnxruntime", device=device, score_thr=score_thr)
            # CUDA が初期化できないと ORT は CPU だけでセッションを作ることがある．
            if device.startswith("cuda") and "CUDAExecutionProvider" not in self._rtmo.session.get_providers():
                import warnings
                warnings.warn("CUDA が初期化できないため CPU で姿勢推定します", RuntimeWarning)
                self.device = "cpu"
                if auto_model and not model_path:
                    self.model = "rtmo_t"
                    self._rtmo = RTMO(MODELS[self.model], model_input_size=_INPUT_SIZE[self.model],
                                      backend="onnxruntime", device="cpu", score_thr=score_thr)
            self._det = None
        elif model in _TOPDOWN:
            from rtmlib import YOLOX, RTMPose
            (det_url, det_size), pose_url = _TOPDOWN[model]
            self._det = YOLOX(det_url, model_input_size=det_size, backend="onnxruntime", device=device,
                              score_thr=score_thr)
            self._pose = RTMPose(model_path or pose_url, model_input_size=(192, 256),
                                 backend="onnxruntime", device=device)
        else:
            raise ValueError(f"未知のモデル {model}（{', '.join(AVAILABLE)}）")

    def __call__(self, bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """戻り値: keypoints (N, 17, 2) [px]、scores (N, 17)"""
        if self._det is None:
            k, s = self._rtmo(bgr)
        else:
            boxes = self._det(bgr)
            if len(boxes) == 0:
                return np.zeros((0, 17, 2)), np.zeros((0, 17))
            k, s = self._pose(bgr, bboxes=boxes)
        k, s = np.asarray(k, float), np.asarray(s, float)
        if k.size == 0:
            return np.zeros((0, 17, 2)), np.zeros((0, 17))
        return k.reshape(-1, 17, 2), s.reshape(-1, 17)
