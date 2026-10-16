"""椅子ロボットの状態定義・遷移表と、それを回す ChairBehavior。

状態の階層:
    ROOT
    ├─ MANUAL      起動直後もここ（勝手に動かない）
    ├─ EMERGENCY   どこからでも遷移。復帰は手動リセットのみ（→ MANUAL）
    └─ AUTO
       ├─ SEARCH   人を探す
       ├─ WATCH    人を追跡・接近を監視
       ├─ WARY     警戒（逃げる準備。射出はしない）
       ├─ ESCAPE   逃走＋射出（中身は BT）
       ├─ OBSERVE  座れたかの確認
       └─ COOLDOWN 煽り後のクールダウン
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

from py_trees.common import Status

from .escape_tree import build_escape_tree
from .events import EventDetector
from .fsm import HierarchicalStateMachine, State, Transition, TransitionRecord
from .model import Actuators, PersonObs, SafetyObs
from .params import BehaviorParams
from .taunt import TauntScheduler


@dataclass
class ChairContext:
    params: BehaviorParams
    actuators: Actuators
    now: float = 0.0
    events: set[str] = field(default_factory=set)
    ejected: bool = False
    manual_cmd: tuple[float, float] = (0.0, 0.0)
    # 走行指令の出力。毎 tick 0 に戻してから状態が書き込む（書かなければ停止）
    cmd_linear: float = 0.0
    cmd_angular: float = 0.0


class ManualState(State[ChairContext]):
    def on_update(self, ctx):
        ctx.cmd_linear, ctx.cmd_angular = ctx.manual_cmd


class EscapeState(State[ChairContext]):
    def __init__(self, name, parent):
        super().__init__(name, parent)
        self.tree = None

    def on_enter(self, ctx):
        self.tree = build_escape_tree(ctx)

    def on_update(self, ctx):
        self.tree.tick_once()
        if self.tree.status == Status.SUCCESS:
            return "escape_done"
        if self.tree.status == Status.FAILURE:
            return "escape_failed"
        return None

    def on_exit(self, ctx):
        if self.tree.status == Status.RUNNING:
            self.tree.stop(Status.INVALID)


def build_states() -> list[State[ChairContext]]:
    S = State
    return [
        S("ROOT", initial="MANUAL"),
        ManualState("MANUAL", "ROOT"),
        S("EMERGENCY", "ROOT"),
        S("AUTO", "ROOT", initial="SEARCH"),
        S("SEARCH", "AUTO"),
        S("WATCH", "AUTO"),
        S("WARY", "AUTO"),
        EscapeState("ESCAPE", "AUTO"),
        S("OBSERVE", "AUTO"),
        S("COOLDOWN", "AUTO"),
    ]


def build_transitions(p: BehaviorParams) -> list[Transition]:
    T = Transition

    def can_escape(c: ChairContext) -> bool:
        return not (c.ejected and p.require_cushion_for_escape)

    def safe(c: ChairContext) -> bool:
        return not ({"estop", "safety_lost", "safety_unknown"} & c.events)

    return [
        # ---- 全状態共通（親に書くと子孫すべてに効く。上ほど優先） ----
        T("ROOT", "EMERGENCY", event="estop", name="estop"),
        T("ROOT", "EMERGENCY", event="safety_lost", name="safety_lost"),
        # ---- 運転モード ----
        T("EMERGENCY", "MANUAL", event="cmd_reset", guard=safe, name="reset"),
        T("MANUAL", "AUTO", event="cmd_auto", guard=safe, name="start_auto"),
        T("AUTO", "MANUAL", event="cmd_manual", name="stop_auto"),
        # ---- AUTO 内 ----
        T("SEARCH", "WATCH", event="person_detected", name="found"),
        T("WATCH", "SEARCH", event="person_lost", name="lost"),
        T("WATCH", "WARY", event="near", after=p.watch_min_s, name="approach"),
        T("WARY", "ESCAPE", event="sit_sign", guard=can_escape, name="sit_sign"),
        T("WARY", "WATCH", event="sit_sign", name="no_cushion"),  # 未装填なら逃げずに座らせる
        T("WARY", "WATCH", event="far", name="feint"),
        T("WARY", "WATCH", after=p.wary_timeout_s, name="feint"),
        T("ESCAPE", "OBSERVE", event="escape_done", name="escaped"),
        T("ESCAPE", "COOLDOWN", event="escape_failed", name="escape_failed"),
        T("OBSERVE", "COOLDOWN", event="on_floor", name="sit_failed"),
        T("OBSERVE", "COOLDOWN", event="seated", name="sit_success"),
        T("OBSERVE", "COOLDOWN", after=p.observe_timeout_s, name="observe_timeout"),
        T("COOLDOWN", "WATCH", after=p.cooldown_s,
          guard=lambda c: "person_detected" in c.events, name="cooldown_done"),
        T("COOLDOWN", "SEARCH", after=p.cooldown_s, name="cooldown_done"),
    ]


@dataclass(frozen=True)
class StepResult:
    linear: float
    angular: float
    state: str
    path: str
    transition: Optional[TransitionRecord]


class ChairBehavior:
    """入力を受け取り、step() ごとに状態を進めて走行指令を返す。ROS ノードはこれを包むだけ。"""

    COMMANDS = ("auto", "manual", "reset", "reload")

    def __init__(self, params: BehaviorParams, actuators: Actuators):
        self.params = params
        self.ctx = ChairContext(params, actuators)
        self.fsm = HierarchicalStateMachine(build_states(), build_transitions(params), root="ROOT")
        self._detector = EventDetector(params)
        self._taunts = TauntScheduler(params)
        self._person: Optional[PersonObs] = None
        self._safety: Optional[SafetyObs] = None
        self._manual: tuple[float, float, float] = (0.0, 0.0, float("-inf"))
        self._commands: set[str] = set()
        self._autostart_pending = params.autostart  # AUTO に入れるまで開始指令を出し続ける

    def on_person(self, obs: PersonObs) -> None:
        self._person = obs

    def on_safety(self, obs: SafetyObs) -> None:
        self._safety = obs

    def on_manual_cmd(self, linear: float, angular: float, stamp: float) -> None:
        self._manual = (linear, angular, stamp)

    def command(self, name: str) -> None:
        if name not in self.COMMANDS:
            raise ValueError(f"未知のコマンド: {name}")
        self._commands.add(f"cmd_{name}")

    def step(self, now: float) -> StepResult:
        ctx = self.ctx
        ctx.now = now
        ctx.cmd_linear = ctx.cmd_angular = 0.0
        lin, ang, stamp = self._manual
        fresh = now - stamp <= self.params.manual_cmd_timeout_s
        ctx.manual_cmd = (lin, ang) if fresh else (0.0, 0.0)

        events = self._detector.update(self._person, self._safety, now) | self._commands
        self._commands = set()
        if self._autostart_pending:
            events.add("cmd_auto")
        ctx.events = events

        if not self.fsm.started:
            self.fsm.start(ctx, now)
        # 再装填は AUTO 外（人が椅子を触れる状態）でのみ受け付ける
        if "cmd_reload" in events and not self.fsm.is_active("AUTO"):
            ctx.ejected = False

        record = self.fsm.step(ctx, events, now)
        if self.fsm.is_active("AUTO"):
            self._autostart_pending = False
        kind = self._taunts.update(record, self.fsm.leaf, now)
        if kind is not None:
            ctx.actuators.taunt(kind, self.fsm.leaf)
        return StepResult(ctx.cmd_linear, ctx.cmd_angular, self.fsm.leaf, self.fsm.path, record)
