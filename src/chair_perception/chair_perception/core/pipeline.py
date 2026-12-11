"""関節の検出結果 1 フレームぶん → 人ごとの特徴量・判定と、PersonState の対象 1 人。

画像を使わないので、録画した関節データの再処理（perception_replay）にもそのまま使える。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .camera import CameraModel
from .classify import FACING_BACK, FACING_FRONT, Judgement, facing, judge
from .features import BodyMeasurement, measure
from .params import PerceptionParams
from .tracker import Tracker


@dataclass
class PersonResult:
    track_id: int
    keypoints: np.ndarray  # (17, 2)
    scores: np.ndarray     # (17,)
    m: BodyMeasurement
    j: Judgement


@dataclass
class FrameResult:
    people: list = field(default_factory=list)
    target_index: int = -1

    @property
    def target(self) -> Optional[PersonResult]:
        return self.people[self.target_index] if self.target_index >= 0 else None


class Pipeline:
    def __init__(self, camera: CameraModel, params: Optional[PerceptionParams] = None):
        self.camera = camera
        self.p = params or PerceptionParams()
        self.tracker = Tracker(self.p)
        self._target_id: Optional[int] = None

    def process(self, t: float, keypoints, scores) -> FrameResult:
        """keypoints: (N, 17, 2)、scores: (N, 17)。t は画像のタイムスタンプ [s]"""
        cands = []
        for k, s in zip(keypoints, scores):
            m = measure(k, s, self.camera, self.p)
            # 距離が出ない人（腰も足首も見えない等）は追跡・対象選びに使えないので外す
            if m.n_visible >= self.p.min_keypoints and math.isfinite(m.distance_m):
                cands.append((np.asarray(k, float), np.asarray(s, float), m))
        tracks = self.tracker.update(t, [c[2] for c in cands])
        out = FrameResult()
        for (k, s, m), tr in zip(cands, tracks):
            tr.note_facing(t, facing(k, s, self.p), FACING_FRONT, FACING_BACK)
            out.people.append(PersonResult(tr.track_id, k, s, m, judge(tr, self.p)))
        out.target_index = self._select_target(out.people)
        return out

    def _select_target(self, people: list) -> int:
        """いちばん近い人。今の対象より target_switch_margin_m 以上近い人がいるときだけ切り替える"""
        if not people:
            self._target_id = None
            return -1

        def dist(i):
            d = people[i].m.distance_m
            return d if math.isfinite(d) else math.inf

        nearest = min(range(len(people)), key=dist)
        current = next((i for i, pr in enumerate(people) if pr.track_id == self._target_id), None)
        if current is not None and dist(nearest) > dist(current) - self.p.target_switch_margin_m:
            return current
        self._target_id = people[nearest].track_id
        return nearest
