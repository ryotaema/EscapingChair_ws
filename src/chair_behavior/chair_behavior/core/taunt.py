"""煽りの発火判定。状態にはせず、遷移と現在状態を見て独立に出す。"""
from __future__ import annotations

from typing import Optional

from .fsm import TransitionRecord
from .model import TauntKind
from .params import BehaviorParams

# 遷移名 -> 煽りの種類
TRANSITION_TAUNTS = {
    "start_auto": TauntKind.READY,
    "feint": TauntKind.FEINT,
    "sit_failed": TauntKind.FAILED_SIT,
    "sit_success": TauntKind.ROBOT_LOST,
    "escaped": TauntKind.ESCAPED,
}
# 結果の煽りと，始めるときの一言．逃げ切った直後でも出す（taunt_min_gap_s で間引かない．1 回の逃走で 1 回ずつしか出ない）
OUTCOME_TAUNTS = {TauntKind.FAILED_SIT, TauntKind.ROBOT_LOST, TauntKind.READY}
PERIODIC_STATES = {"SEARCH", "WATCH"}


class TauntScheduler:
    def __init__(self, params: BehaviorParams):
        self._p = params
        self._last: float = float("-inf")
        self._periodic_anchor: Optional[float] = None

    def update(self, record: Optional[TransitionRecord], state: str, now: float) -> Optional[TauntKind]:
        if self._periodic_anchor is None:
            self._periodic_anchor = now
        kind = TRANSITION_TAUNTS.get(record.name) if record else None
        if now - self._last < self._p.taunt_min_gap_s and kind not in OUTCOME_TAUNTS:
            return None
        if kind is None and state in PERIODIC_STATES:
            if now - max(self._last, self._periodic_anchor) >= self._p.taunt_periodic_interval_s:
                kind = TauntKind.PERIODIC
        if kind is not None:
            self._last = now
        return kind
