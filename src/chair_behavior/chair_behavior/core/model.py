"""behavior が扱うデータ型と、外部（ROS / テスト）に実装してもらうインターフェース。"""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Protocol

# 値は chair_interfaces のメッセージ定数と一致させること


class Intent(IntEnum):
    NONE = 0
    APPROACH = 1
    SIT_SIGN = 2


class Posture(IntEnum):
    UNKNOWN = 0
    STANDING = 1
    CROUCHING = 2
    SITTING = 3
    ON_FLOOR = 4


class TauntKind(IntEnum):
    PERIODIC = 0
    FEINT = 1
    FAILED_SIT = 2
    ROBOT_LOST = 3
    ESCAPED = 4
    READY = 11       # 5〜10 は手で出すもの（TauntEvent.msg）


@dataclass(frozen=True)
class PersonObs:
    stamp: float  # 受信時刻 [s]
    detected: bool
    distance_m: float = math.nan
    intent: Intent = Intent.NONE
    posture: Posture = Posture.UNKNOWN
    confidence: float = 0.0


@dataclass(frozen=True)
class SafetyObs:
    stamp: float
    estop_active: bool
    drive_power_on: bool = True


class EjectHandle(Protocol):
    def done(self) -> bool: ...
    def succeeded(self) -> bool: ...


class Actuators(Protocol):
    """非同期・副作用のある出力。走行指令は毎 tick の戻り値で返すのでここには無い。"""

    def eject(self) -> EjectHandle: ...
    def taunt(self, kind: TauntKind, state: str) -> None: ...
