"""フレーム間で人を対応づける簡易トラッカー（外接矩形の IoU で貪欲にマッチ）。

人ごとに距離・腰の高さの履歴を持ち、速度（最小二乗の傾き）と、立ったときの腰の高さを求める。
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .features import BodyMeasurement
from .kalman import RangeFilter
from .params import PerceptionParams

HISTORY_S = 10.0  # 立ったときの腰の高さを求めるのに使う履歴の長さ


@dataclass
class Track:
    track_id: int
    bbox: tuple
    last_seen: float
    m: BodyMeasurement = field(default_factory=BodyMeasurement)
    history: deque = field(default_factory=deque)  # (t, distance, hip_height)
    range: Optional[RangeFilter] = None             # 距離と接近速度のカルマンフィルタ
    facing: int = 0                                 # classify.FACING_*（最後のフレーム）
    last_front_t: float = -math.inf                 # 最後に正面を向いて見えた時刻
    last_back_t: float = -math.inf                  # 最後に後ろを向いて見えた時刻

    def note_facing(self, t: float, f: int, front: int, back: int = -1) -> None:
        self.facing = f
        if f == front:
            self.last_front_t = t
        elif f == back:
            self.last_back_t = t

    def add(self, t: float, m: BodyMeasurement) -> None:
        if self.range is not None:
            self.range.update(t, m.distance_m)
        self.m = m
        self.bbox = m.bbox
        self.last_seen = t
        self.history.append((t, m.distance_m, m.hip_height_m))
        while self.history and t - self.history[0][0] > HISTORY_S:
            self.history.popleft()

    def _recent(self, col: int, window: float) -> tuple[np.ndarray, np.ndarray]:
        t_now = self.last_seen
        ts, vs = [], []
        for row in reversed(self.history):
            if t_now - row[0] > window:
                break
            if math.isfinite(row[col]):
                ts.append(row[0])
                vs.append(row[col])
        return np.array(ts[::-1]), np.array(vs[::-1])

    def velocity(self, col: int, window: float) -> float:
        """col: 1 = 距離, 2 = 腰の高さ。区間内の点が少なければ NaN"""
        ts, vs = self._recent(col, window)
        if len(ts) < 3 or ts[-1] - ts[0] < 0.5 * window:
            return math.nan
        tc = ts - ts.mean()
        return float((tc * (vs - vs.mean())).sum() / (tc * tc).sum())

    def approach(self, p: PerceptionParams) -> float:
        """距離の変化率 [m/s]（負 = 近づいている）"""
        if p.approach_filter == "kalman" and self.range is not None:
            return self.range.velocity(0.5 * p.velocity_window_s)
        return self.velocity(1, p.velocity_window_s)

    def smoothed(self, col: int, n: int = 3) -> float:
        vals = [row[col] for row in list(self.history)[-n:] if math.isfinite(row[col])]
        return float(np.median(vals)) if vals else math.nan

    def standing_hip(self, p: PerceptionParams) -> float:
        hips = [row[2] for row in self.history if math.isfinite(row[2])]
        if len(hips) < 5:
            return p.standing_hip_default_m
        return float(np.clip(np.percentile(hips, 90), p.standing_hip_min_m, p.standing_hip_max_m))


def iou(a: tuple, b: tuple) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


class Tracker:
    def __init__(self, params: PerceptionParams):
        self.p = params
        self.tracks: list[Track] = []
        self._next_id = 0

    def update(self, t: float, measurements: list[BodyMeasurement]) -> list[Optional[Track]]:
        """measurements と同じ並びで、対応づけた Track を返す。"""
        self.tracks = [tr for tr in self.tracks if t - tr.last_seen <= self.p.track_max_age_s]
        pairs = sorted(((iou(tr.bbox, m.bbox), i, j) for i, tr in enumerate(self.tracks)
                        for j, m in enumerate(measurements)), reverse=True)
        used_t, out = set(), [None] * len(measurements)
        for score, i, j in pairs:
            if score < self.p.track_iou_thr:
                break
            if i in used_t or out[j] is not None:
                continue
            used_t.add(i)
            out[j] = self.tracks[i]
        for j, m in enumerate(measurements):
            if out[j] is None:
                out[j] = Track(self._next_id, m.bbox, t, range=RangeFilter(self.p))
                self._next_id += 1
                self.tracks.append(out[j])
            out[j].add(t, m)
        return out
