"""姿勢と意図の判定（ルールベース）。値は PersonState の定数と同じ。

  姿勢: 腰の高さ ÷ 立ったときの腰の高さ で分ける（体格の差を吸収するため）
  意図: SIT_SIGN = 近くで、腰が速く下がっていて、立ったときより下がっている
                   または（sit_sign_on_back のとき）近くで、正面を向いて見えたあと後ろを向いた
  向き: 左右の肩の並びと、顔が見えるか（facing）
        APPROACH = 速く近づいている
フレームをまたいだ確定（N 回連続）は behavior 側のデバウンスで行う。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import PerceptionParams
from .tracker import Track

INTENT_NONE, INTENT_APPROACH, INTENT_SIT_SIGN = 0, 1, 2
FACING_UNKNOWN, FACING_FRONT, FACING_BACK, FACING_SIDE = range(4)
FACING_NAMES = ["?", "FRONT", "BACK", "SIDE"]
POSTURE_UNKNOWN, POSTURE_STANDING, POSTURE_CROUCHING, POSTURE_SITTING, POSTURE_ON_FLOOR = range(5)


@dataclass
class Judgement:
    posture: int = POSTURE_UNKNOWN
    intent: int = INTENT_NONE
    hip_velocity_mps: float = math.nan
    approach_mps: float = math.nan
    standing_hip_m: float = math.nan
    facing: int = FACING_UNKNOWN


def facing(kpts, scores, p: PerceptionParams) -> int:
    """カメラに対する向き。正面を向いた人は本人の左肩が画面の右に映り（左肩の x ＞ 右肩の x）、後ろを向くと逆になる。
    肩が見えなければ腰で見る。facing_use_face なら、後ろ向きには顔（鼻・目）が見えないことも求める
    （正面には求めない。近いときや真上に近い画角では、正面を向いていても顔が画面から外れる）"""
    thr = p.keypoint_score_thr
    vis = [i for i in range(17) if scores[i] >= thr and math.isfinite(kpts[i][0])]
    if len(vis) < 2:
        return FACING_UNKNOWN
    xs = [kpts[i][0] for i in vis]
    width = max(max(xs) - min(xs), 1.0)
    for left, right in ((5, 6), (11, 12)):  # 肩、だめなら腰
        if scores[left] >= thr and scores[right] >= thr:
            r = (kpts[left][0] - kpts[right][0]) / width
            break
    else:
        return FACING_UNKNOWN
    face = max(scores[0], scores[1], scores[2]) >= p.facing_face_score
    if r >= p.facing_min_ratio:
        return FACING_FRONT
    if r <= -p.facing_min_ratio and (not face or not p.facing_use_face):
        return FACING_BACK
    return FACING_SIDE


def judge(track: Track, p: PerceptionParams) -> Judgement:
    j = Judgement()
    j.hip_velocity_mps = track.velocity(2, p.velocity_window_s)
    j.approach_mps = track.approach(p)
    j.standing_hip_m = ref = track.standing_hip(p)
    j.facing = track.facing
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
    backing_in = (p.sit_sign_back_approach_mps > 0 and math.isfinite(j.approach_mps)
                  and j.approach_mps < -p.sit_sign_back_approach_mps)  # 後ろ向きのまま近づいてくる
    back_now = track.facing == FACING_BACK
    back_recent = track.facing == FACING_SIDE and track.last_seen - track.last_back_t <= p.sit_sign_back_hold_s
    turned = p.sit_sign_on_back and (
        (back_now and track.last_seen - track.last_front_t <= p.sit_sign_back_after_front_s)
        or ((back_now or back_recent) and backing_in)
        or ((back_now or back_recent) and math.isfinite(dist) and dist <= p.sit_sign_back_near_m))
    sinking = descending and dropped and not (p.sit_sign_descend_skip_front and track.facing == FACING_FRONT)
    if near and (sinking or turned):
        j.intent = INTENT_SIT_SIGN
    elif math.isfinite(j.approach_mps) and j.approach_mps < -p.approach_speed_mps:
        j.intent = INTENT_APPROACH
    return j
