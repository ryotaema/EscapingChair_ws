"""距離と接近速度の推定（等速モデルのカルマンフィルタ）。

単眼の距離推定は、遠いほど誤差が大きい（物差しの画素数の誤差が距離の 2 乗で効く）。
そこで観測の誤差を σ = distance_noise_m + distance_noise_per_m2 · d² とし、
遠くでは強く、近くでは弱く平滑化する。観測が抜けたフレームは予測だけ進める。

推定方法の切り替え（足首 ↔ 腰幅など）で距離が飛ぶことがあるので、
予測から大きく外れた観測（outlier_sigma 倍より外）は捨てる。ただし outlier_reset 回続いたら
本当に動いたとみなして、その観測からやり直す。
"""
from __future__ import annotations

import math

import numpy as np

from .params import PerceptionParams


class RangeFilter:
    def __init__(self, p: PerceptionParams):
        self.p = p
        self.x: np.ndarray | None = None  # [距離, 距離の変化率]
        self.P = np.zeros((2, 2))
        self.t = 0.0
        self.t0 = 0.0
        self._outliers = 0

    def _sigma(self, d: float) -> float:
        return self.p.distance_noise_m + self.p.distance_noise_per_m2 * d * d

    def _reset(self, t: float, d: float) -> None:
        self.x = np.array([d, 0.0])
        # 速度の初期値は分からないので、人が歩く速さ程度の不確かさを持たせる
        self.P = np.diag([self._sigma(d) ** 2, 1.0])
        self.t = self.t0 = t
        self._outliers = 0

    def update(self, t: float, d: float) -> None:
        if not math.isfinite(d):
            return
        if self.x is None:
            self._reset(t, d)
            return
        dt = max(t - self.t, 0.0)
        F = np.array([[1.0, dt], [0.0, 1.0]])
        q = self.p.approach_accel_noise_mps2 ** 2
        Q = q * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        x = F @ self.x
        P = F @ self.P @ F.T + Q
        r = self._sigma(d) ** 2
        s = P[0, 0] + r
        innov = d - x[0]
        if innov * innov > self.p.outlier_sigma ** 2 * s:
            self._outliers += 1
            if self._outliers >= self.p.outlier_reset:
                self._reset(t, d)
            else:
                self.x, self.P, self.t = x, P, t  # 観測は捨てて予測だけ進める
            return
        self._outliers = 0
        k = P[:, 0] / s
        self.x = x + k * innov
        self.P = P - np.outer(k, P[0, :])
        self.t = t

    @property
    def distance(self) -> float:
        return float(self.x[0]) if self.x is not None else math.nan

    def velocity(self, min_span_s: float) -> float:
        """距離の変化率 [m/s]（負 = 近づいている）。追跡を始めて min_span_s 経つまでは NaN"""
        if self.x is None or self.t - self.t0 < min_span_s:
            return math.nan
        return float(self.x[1])
