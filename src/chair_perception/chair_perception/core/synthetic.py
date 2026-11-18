"""人の 3D 関節を作ってカメラに投影し、姿勢推定の出力に似た関節データを作る（テスト・sim 用）。

体は直立したまま腰の高さだけが変わる簡易モデル。腰が下がると膝が前に出る（太ももの長さ一定）。
"""
from __future__ import annotations

import math

import numpy as np

from .camera import CameraModel

# (前方向, 左方向, 立ったときの高さ) [m]。高さは腰からの相対ではなく床から
_STAND = {
    0: (0.10, 0.00, 1.60),   # 鼻
    1: (0.08, 0.03, 1.64), 2: (0.08, -0.03, 1.64),   # 目
    3: (0.00, 0.07, 1.62), 4: (0.00, -0.07, 1.62),   # 耳
    5: (0.00, 0.18, 1.40), 6: (0.00, -0.18, 1.40),   # 肩
    7: (0.00, 0.22, 1.12), 8: (0.00, -0.22, 1.12),   # 肘
    9: (0.05, 0.22, 0.86), 10: (0.05, -0.22, 0.86),  # 手首
    11: (0.00, 0.12, 0.90), 12: (0.00, -0.12, 0.90),  # 腰（腰幅 0.24 m）
    13: (0.00, 0.11, 0.50), 14: (0.00, -0.11, 0.50),  # 膝
    15: (0.00, 0.10, 0.08), 16: (0.00, -0.10, 0.08),  # 足首
}
THIGH = 0.40
STANDING_HIP = 0.90
FACE = (0, 1, 2)


def joints_3d(x: float, y: float, yaw: float, hip_height: float = STANDING_HIP) -> np.ndarray:
    """床上の位置 (x, y)、体の正面の向き yaw、腰の高さ → (17, 3) base_link 座標"""
    drop = STANDING_HIP - hip_height
    knee_h = min(0.50, hip_height)
    knee_fwd = math.sqrt(max(0.0, THIGH ** 2 - (hip_height - knee_h) ** 2)) if drop > 0 else 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    out = np.zeros((17, 3))
    for j, (f, l, z) in _STAND.items():
        if j in (13, 14):
            f, z = f + knee_fwd, knee_h
        elif j in (15, 16):
            f, z = f + knee_fwd, min(z, knee_h)
        elif z > 0.5:  # 腰より上は腰と一緒に下がる
            z -= drop
        out[j] = (x + c * f - s * l, y + s * f + c * l, z)
    return out


def observe(cam: CameraModel, joints: np.ndarray, facing_camera: bool, score: float = 0.9):
    """投影して (17, 2) 画素と (17,) スコアを返す。画角外・背を向けたときの顔はスコア 0。"""
    kp = np.array([cam.project(p) for p in joints])
    inside = np.isfinite(kp).all(1) & (kp[:, 0] >= 0) & (kp[:, 0] < cam.width) \
        & (kp[:, 1] >= 0) & (kp[:, 1] < cam.height)
    sc = np.where(inside, score, 0.0)
    if not facing_camera:
        sc[list(FACE)] = 0.0
    kp = np.where(np.isfinite(kp), kp, 0.0)
    return kp, sc


def faces_camera(cam: CameraModel, x: float, y: float, yaw: float) -> bool:
    """体の正面（yaw）がカメラの側を向いているか"""
    return math.cos(yaw) * (cam.position[0] - x) + math.sin(yaw) * (cam.position[1] - y) > 0.0


def degrade(kp: np.ndarray, sc: np.ndarray, rng: np.random.Generator, pixel_noise_px: float = 0.0,
            keypoint_dropout: float = 0.0, score_noise: float = 0.0):
    """姿勢推定の誤差をまねる。画素に正規ノイズ、関節ごとに確率 keypoint_dropout でスコア 0、スコアのゆらぎ。"""
    kp = kp + rng.normal(0.0, pixel_noise_px, kp.shape) if pixel_noise_px > 0 else kp.copy()
    sc = sc.copy()
    seen = sc > 0
    if score_noise > 0:
        sc[seen] = np.clip(sc[seen] + rng.normal(0.0, score_noise, seen.sum()), 0.05, 1.0)
    sc[seen & (rng.random(sc.shape) < keypoint_dropout)] = 0.0
    return kp, sc


# ---------- 姿勢推定モデルの誤差のまね ----------
# tools/pose_bench/crop_test.py（COCO の人物を「腰の上に胴 × c だけ写る」ように切り抜いた評価）の結果。
# 値は (腰の検出率, 膝の検出率, 腰の誤差の中央値 [太ももの長さに対する比])。c = 0.2, 0.6 で測った。
# c ≥ 1（肩まで写る）は COCO 全体の値（腰の誤差は胴の 0.08 ≈ 太ももの 0.10、検出率は 0.95 と置いた）。
CROP_PROFILES = {
    "rtmo_s": {0.2: (0.45, 0.53, 0.22), 0.6: (0.70, 0.66, 0.14)},
    "rtmo_m": {0.2: (0.57, 0.62, 0.18), 0.6: (0.74, 0.71, 0.13)},
    "rtmo_l": {0.2: (0.63, 0.64, 0.15), 0.6: (0.78, 0.73, 0.12)},
    "topdown_m": {0.2: (0.68, 0.67, 0.10), 0.6: (0.77, 0.74, 0.11)},
}
FULL_BODY = (0.95, 0.95, 0.10)
HIPS, LOWER = (11, 12), (7, 8, 9, 10, 13, 14, 15, 16)  # 腰より下の高さにある関節（肘・手首・膝・足首）


def torso_context(kp_ideal: np.ndarray, height: int) -> float:
    """画像に写っている「腰より上の胴」の割合 c（0〜1）。肩まで写れば 1"""
    hip_v = kp_ideal[list(HIPS), 1].mean()
    sh_v = kp_ideal[[5, 6], 1].mean()
    if not (np.isfinite(hip_v) and np.isfinite(sh_v)) or hip_v <= sh_v:
        return 1.0
    if hip_v < 0 or hip_v > height:
        return 0.0
    return float(np.clip(hip_v / (hip_v - sh_v), 0.0, 1.0))


def _profile_at(name: str, c: float) -> tuple[float, float, float]:
    """c で線形補間。c < 0.2 は 0.2 の値のまま（測っていないので楽観的）"""
    pts = sorted(CROP_PROFILES[name].items()) + [(1.0, FULL_BODY)]
    c = max(c, pts[0][0])
    for (c0, v0), (c1, v1) in zip(pts, pts[1:]):
        if c <= c1:
            w = (c - c0) / (c1 - c0)
            return tuple(a + (b - a) * w for a, b in zip(v0, v1))
    return FULL_BODY


class DetectorModel:
    """姿勢推定の出力をまねる。写っている胴が少ないほど、関節を取りこぼし、位置もずれる。

    位置の誤差は時間方向に相関させる（実際の推定器のずれは毎フレーム独立ではないので、
    独立なノイズだと平滑化で消えすぎて楽観的になる）。
    """

    def __init__(self, profile: str, rng: np.random.Generator, base_noise_px: float = 2.0,
                 correlation: float = 0.7):
        if profile not in CROP_PROFILES:
            raise ValueError(f"未知のプロファイル {profile}（{', '.join(CROP_PROFILES)}）")
        self.profile, self.rng, self.base, self.rho = profile, rng, base_noise_px, correlation
        self._e = np.zeros((17, 2))

    def __call__(self, cam: CameraModel, joints: np.ndarray, facing_camera: bool):
        kp, sc = observe(cam, joints, facing_camera)
        ideal = np.array([cam.project(p, distort=False) for p in joints])
        c = torso_context(ideal, cam.height)
        hip_r, low_r, err = _profile_at(self.profile, c)
        thigh_px = np.nanmean(np.linalg.norm(ideal[[11, 12]] - ideal[[13, 14]], axis=1))
        sigma = max(self.base, err * thigh_px / 1.18) if np.isfinite(thigh_px) else self.base
        # 2 次元正規分布の誤差の大きさの中央値は 1.18σ
        self._e = self.rho * self._e + math.sqrt(1 - self.rho ** 2) * self.rng.normal(0.0, sigma, (17, 2))
        kp = kp + self._e
        recall = np.full(17, FULL_BODY[0])
        recall[list(HIPS)] = hip_r
        recall[list(LOWER)] = low_r
        seen = sc > 0
        sc = np.where(seen, self.rng.uniform(0.4, 0.95, 17), 0.0)
        sc[seen & (self.rng.random(17) >= recall)] = 0.0
        return kp, sc, c
