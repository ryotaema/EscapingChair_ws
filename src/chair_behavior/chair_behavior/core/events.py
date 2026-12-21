"""認識・安全系の入力から、デバウンス済みのイベント集合を作る。

イベントはレベルトリガ（条件が成り立つ間、毎 tick 出る）。

vanished_near: 座面のセンサがないので，近くで見えなくなった人は椅子に座っている（カメラの死角）かもしれないとみなす．
  近く（seat_vanish_distance_m 以内）で見失ったら立て，それより遠くで人が見えたら下ろす．
  これが出ている間は，前に出て元の位置に戻る（RETURN）ことをしない．
"""
from __future__ import annotations

import math
from typing import Optional

from .model import Intent, PersonObs, Posture, SafetyObs
from .params import BehaviorParams


class Debouncer:
    """on_count 回連続で真なら ON、off_count 回連続で偽なら OFF。"""

    def __init__(self, on_count: int, off_count: int = 1):
        self.on_count = on_count
        self.off_count = off_count
        self.state = False
        self._run = 0

    def update(self, value: bool) -> bool:
        if value == self.state:
            self._run = 0
        else:
            self._run += 1
            if self._run >= (self.on_count if value else self.off_count):
                self.state = value
                self._run = 0
        return self.state

    def reset(self) -> None:
        self.state = False
        self._run = 0


class EventDetector:
    def __init__(self, params: BehaviorParams):
        p = params
        self._p = p
        self._detected = Debouncer(p.detect_on_frames, p.detect_off_frames)
        self._near = Debouncer(p.near_on_frames, p.near_off_frames)
        self._sit_sign = Debouncer(p.sit_sign_on_frames, p.sit_sign_off_frames)
        self._seated = Debouncer(p.seated_on_frames)
        self._seat_confirmed = Debouncer(p.seated_on_frames)
        self._on_floor = Debouncer(p.on_floor_on_frames)
        self._all = (self._detected, self._near, self._sit_sign, self._seated, self._seat_confirmed, self._on_floor)
        self._last_stamp: Optional[float] = None
        self._last_distance = math.nan  # 最後に見えたときの距離
        self.vanished_near = False

    def update(self, person: Optional[PersonObs], safety: Optional[SafetyObs], now: float) -> set[str]:
        p = self._p
        events: set[str] = set()

        if safety is None:
            events.add("safety_unknown")  # 起動直後でまだ受信していない（途絶とは区別する）
        elif now - safety.stamp > p.safety_timeout_s:
            events.add("safety_lost")
        elif safety.estop_active:
            events.add("estop")

        if person is None or now - person.stamp > p.perception_timeout_s:
            for d in self._all:
                d.reset()
            self._last_stamp = None
        elif person.stamp != self._last_stamp:  # 新しいフレームのときだけデバウンスを進める
            self._last_stamp = person.stamp
            limit = p.wary_distance_m + (p.wary_hysteresis_m if self._near.state else 0.0)
            seen = person.detected
            was_detected = self._detected.state
            self._detected.update(seen)
            if seen and math.isfinite(person.distance_m):
                self._last_distance = person.distance_m
            vanish = p.seat_vanish_distance_m
            if vanish > 0.0:
                if self._detected.state and self._last_distance > vanish:
                    self.vanished_near = False
                elif was_detected and not self._detected.state and self._last_distance <= vanish:
                    self.vanished_near = True
            self._near.update(seen and person.distance_m < limit)  # NaN は常に False
            self._sit_sign.update(seen and person.intent == Intent.SIT_SIGN)
            # 距離が不確かな低姿勢も停止対象。着席の確定だけに距離を使う。
            low = seen and person.posture == Posture.SITTING
            self._seated.update(low)
            limit_m = p.seat_confirm_distance_m
            self._seat_confirmed.update(low and (limit_m <= 0 or 0 < person.distance_m <= limit_m))
            self._on_floor.update(seen and person.posture == Posture.ON_FLOOR)

        events.add("person_detected" if self._detected.state else "person_lost")
        events.add("near" if self._near.state else "far")
        if self._sit_sign.state:
            events.add("sit_sign")
        if self._seated.state:
            events.add("seated")
        if self._seat_confirmed.state:
            events.add("seat_confirmed")
        if self._on_floor.state:
            events.add("on_floor")
        if self.vanished_near:
            events.add("vanished_near")
        return events
