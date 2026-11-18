"""姿勢と意図の判定（ルールベース）。値は PersonState の定数と同じ。

  姿勢: 腰の高さ ÷ 立ったときの腰の高さ で分ける（体格の差を吸収するため）
  意図: SIT_SIGN = 近くで、腰が速く下がっていて、立ったときより下がっている
        APPROACH = 速く近づいている
フレームをまたいだ確定（N 回連続）は behavior 側のデバウンスで行う。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import PerceptionParams
from .tracker import Track

INTENT_NONE, INTENT_APPROACH, INTENT_SIT_SIGN = 0, 1, 2
POSTURE_UNKNOWN, POSTURE_STANDING, POSTURE_CROUCHING, POSTURE_SITTING, POSTURE_ON_FLOOR = range(5)


@dataclass
class Judgement:
    posture: int = POSTURE_UNKNOWN
    intent: int = INTENT_NONE
    hip_velocity_mps: float = math.nan
    approach_mps: float = math.nan
    standing_hip_m: float = math.nan


def judge(track: Track, p: PerceptionParams) -> Judgement:
    j = Judgement()
    j.hip_velocity_mps = track.velocity(2, p.velocity_window_s)
    j.approach_mps = track.approach(p)
    j.standing_hip_m = ref = track.standing_hip(p)
    hip = track.smoothed(2)
    dist = track.smoothed(1)

    if math.isfinite(hip):
        ratio = hip / ref
        still = math.isfinite(j.hip_velocity_mps) and abs(j.hip_velocity_mps) < p.still_speed_mps
        if ratio < p.floor_ratio:
            j.posture = POSTURE_ON_FLOOR
        elif ratio < p.sitting_ratio:
            j.posture = POSTURE_SITTING if still else POSTURE_CROUCHING
        elif ratio < p.crouch_ratio:
            j.posture = POSTURE_CROUCHING
        else:
            j.posture = POSTURE_STANDING

    descending = math.isfinite(j.hip_velocity_mps) and j.hip_velocity_mps < -p.sit_sign_hip_speed_mps
    dropped = math.isfinite(hip) and ref - hip > p.sit_sign_min_drop_m
    near = math.isfinite(dist) and dist <= p.sit_sign_max_distance_m
    if near and descending and dropped:
        j.intent = INTENT_SIT_SIGN
    elif math.isfinite(j.approach_mps) and j.approach_mps < -p.approach_speed_mps:
        j.intent = INTENT_APPROACH
    return j
