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
       ├─ LOW_HOLD 低姿勢だが座面上か不明（動かない）
       ├─ OCCUPIED 座られている（動かない）
       ├─ COOLDOWN 煽り後のクールダウン
       └─ RETURN   逃げた分だけ前進して元の位置に戻る（人が近づけば WARY へ）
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
    cushions: int = -1  # 座布団の残りの枚数（-1 なら params.cushions_per_load．起動したときは入っている前提）
    manual_cmd: tuple[float, float] = (0.0, 0.0)
    # 走行指令の出力。毎 tick 0 に戻してから状態が書き込む（書かなければ停止）
    cmd_linear: float = 0.0
    cmd_angular: float = 0.0
    dt: float = 0.0
    # AUTO に入った位置からの前後のずれ [m]（走行指令の積算．前が正）
    offset_m: float = 0.0

    def __post_init__(self):
        if self.cushions < 0:
            start = self.params.cushions_at_start
            self.cushions = start if start >= 0 else self.params.cushions_per_load

    @property
    def ejected(self) -> bool:
        """座布団が残っていない（入れ直すまで逃げない）"""
        return self.cushions <= 0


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


class ReturnState(State[ChairContext]):
    """offset_m が 0 になるまで return_speed_mps で走る（逃げたのが後ろなら前進）。"""

    def on_update(self, ctx):
        remaining = -ctx.offset_m
        if abs(remaining) < 0.01:
            return "return_done"
        speed = ctx.params.return_speed_mps
        if ctx.dt > 0.0:
            speed = min(speed, abs(remaining) / ctx.dt)  # 行き過ぎない
        ctx.cmd_linear = speed if remaining > 0 else -speed
        return None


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
        S("LOW_HOLD", "AUTO"),
        S("OCCUPIED", "AUTO"),
        S("COOLDOWN", "AUTO"),
        ReturnState("RETURN", "AUTO"),
    ]


def build_transitions(p: BehaviorParams) -> list[Transition]:
    T = Transition

    def can_escape(c: ChairContext) -> bool:
        return not (c.ejected and p.require_cushion_for_escape)

    def safe(c: ChairContext) -> bool:
        return not ({"estop", "safety_lost", "safety_unknown"} & c.events)

    def can_return(c: ChairContext) -> bool:
        # 人が近い・座っている・床にいる・近くで見えなくなった（座っているかもしれない）ときは前に出ない
        return (p.return_home and abs(c.offset_m) > p.return_min_m
                and not ({"near", "seated", "on_floor", "vanished_near"} & c.events))

    def detected(c: ChairContext) -> bool:
        return "person_detected" in c.events

    def vacant(c: ChairContext) -> bool:
        return "seated" not in c.events

    def seat_transitions(source):
        return [T(source, "OCCUPIED", event="seat_confirmed", name="sit_success"),
                T(source, "LOW_HOLD", event="seated", name="low_posture")]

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
        T("SEARCH", "RETURN", after=p.return_wait_s, guard=can_return, name="return"),
        T("WATCH", "SEARCH", event="person_lost", name="lost"),
        *seat_transitions("WATCH"),
        # WARY を待たずに逃げる（追いかけてきた人は WATCH に入って watch_min_s たつ前に座ることがある）
        T("WATCH", "ESCAPE", event="sit_sign", guard=lambda c: can_escape(c) and "near" in c.events, name="sit_sign"),
        T("WATCH", "WARY", event="near", after=p.watch_min_s, name="approach"),
        T("WATCH", "RETURN", after=p.return_wait_s, guard=can_return, name="return"),
        *seat_transitions("WARY"),
        T("WARY", "ESCAPE", event="sit_sign", guard=can_escape, name="sit_sign"),
        T("WARY", "WATCH", event="sit_sign", name="no_cushion"),  # 未装填なら逃げずに座らせる
        T("WARY", "WATCH", event="far", name="feint"),
        T("WARY", "WATCH", after=p.wary_timeout_s, name="feint"),
        T("ESCAPE", "OBSERVE", event="escape_done", name="escaped"),
        T("ESCAPE", "COOLDOWN", event="escape_failed", name="escape_failed"),
        T("OBSERVE", "COOLDOWN", event="on_floor", name="sit_failed"),
        *seat_transitions("OBSERVE"),
        T("OBSERVE", "COOLDOWN", after=p.observe_timeout_s, name="observe_timeout"),
        T("LOW_HOLD", "OCCUPIED", event="seat_confirmed", name="sit_success"),
        T("LOW_HOLD", "COOLDOWN", after=p.occupied_clear_s, guard=vacant, name="low_cleared"),
        T("OCCUPIED", "COOLDOWN", after=p.occupied_clear_s, guard=vacant, name="vacated"),
        T("COOLDOWN", "RETURN", after=p.cooldown_s, guard=can_return, name="return"),
        T("COOLDOWN", "WATCH", after=p.cooldown_s, guard=detected, name="cooldown_done"),
        T("COOLDOWN", "SEARCH", after=p.cooldown_s, name="cooldown_done"),
        *seat_transitions("RETURN"),
        T("RETURN", "WARY", event="near", name="return_abort"),
        T("RETURN", "WATCH", event="return_done", guard=detected, name="returned"),
        T("RETURN", "SEARCH", event="return_done", name="returned"),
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

    COMMANDS = ("auto", "manual", "reset", "reload", "ejected")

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
        ctx.dt = now - ctx.now if ctx.now > 0.0 else 0.0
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
            ctx.cushions = self.params.cushions_per_load
        # 手動で射出した（コントローラなど）．座布団なしで逃げないように，1 枚減らす
        if "cmd_ejected" in events and not self.fsm.is_active("AUTO"):
            ctx.cushions = max(0, ctx.cushions - 1)

        record = self.fsm.step(ctx, events, now)
        if self.fsm.is_active("AUTO"):
            self._autostart_pending = False
            ctx.offset_m += ctx.cmd_linear * ctx.dt  # この指令は次の dt のあいだ効く（近似）
        elif ctx.cmd_linear != 0.0 or ctx.cmd_angular != 0.0:
            # 手動で動かしたら，そこを元の位置にする（再装填のために MANUAL を通るだけなら覚えておく）
            ctx.offset_m = 0.0
        kind = self._taunts.update(record, self.fsm.leaf, now)
        if kind is not None:
            ctx.actuators.taunt(kind, self.fsm.leaf)
        return StepResult(ctx.cmd_linear, ctx.cmd_angular, self.fsm.leaf, self.fsm.path, record)
