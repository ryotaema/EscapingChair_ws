"""ROS 非依存の階層型ステートマシン（HSM）。

- 状態は親子関係を持てる。親に書いた遷移は子孫すべてに効く（例: ROOT -> EMERGENCY）。
- 遷移は「イベント名」「状態の滞在時間（after）」「ガード関数」の組み合わせで発火する。
- 1 step で発火する遷移は最大 1 つ。外側（親）の遷移ほど優先し、同じ階層では表の順。
- 遷移した tick では遷移先の on_update は呼ばない（次の tick から）。
- 遷移先が現在アクティブな状態（自分または祖先）の場合は無視する。
  estop のように出続けるイベントでも再突入を繰り返さないため。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Generic, Iterable, Optional, TypeVar

C = TypeVar("C")


class State(Generic[C]):
    """状態の基底クラス。必要なフックだけオーバーライドする。"""

    def __init__(self, name: str, parent: Optional[str] = None, initial: Optional[str] = None):
        self.name = name
        self.parent = parent
        self.initial = initial  # 子を持つ場合、入ったときに降りる子状態

    def on_enter(self, ctx: C) -> None:
        pass

    def on_update(self, ctx: C) -> Optional[str]:
        """毎 step 呼ばれる。結果イベント（例: "escape_done"）を返すと遷移判定に使われる。"""
        return None

    def on_exit(self, ctx: C) -> None:
        pass


@dataclass(frozen=True)
class Transition:
    source: str
    target: str
    event: Optional[str] = None
    after: Optional[float] = None  # source に入ってからの経過秒数
    guard: Optional[Callable] = None
    name: str = ""

    def __post_init__(self):
        if self.event is None and self.after is None:
            raise ValueError(f"{self.source}->{self.target}: event か after のどちらかが必要")


@dataclass(frozen=True)
class TransitionRecord:
    stamp: float
    source: str  # 遷移前の末端状態
    target: str  # 遷移後の末端状態
    name: str


class HierarchicalStateMachine(Generic[C]):
    def __init__(self, states: Iterable[State[C]], transitions: Iterable[Transition], root: str):
        self._states: dict[str, State[C]] = {}
        for s in states:
            if s.name in self._states:
                raise ValueError(f"状態名が重複: {s.name}")
            self._states[s.name] = s
        if root not in self._states:
            raise ValueError(f"root が存在しない: {root}")
        for s in self._states.values():
            for ref in (s.parent, s.initial):
                if ref is not None and ref not in self._states:
                    raise ValueError(f"{s.name}: 未定義の状態 {ref}")
        self._root = root
        self._by_source: dict[str, list[Transition]] = {}
        for t in transitions:
            for ref in (t.source, t.target):
                if ref not in self._states:
                    raise ValueError(f"遷移 {t.name or t}: 未定義の状態 {ref}")
            self._by_source.setdefault(t.source, []).append(t)
        self._active: list[str] = []  # root -> leaf
        self._entered_at: dict[str, float] = {}
        self.last_transition: Optional[TransitionRecord] = None

    @property
    def started(self) -> bool:
        return bool(self._active)

    @property
    def leaf(self) -> str:
        return self._active[-1]

    @property
    def path(self) -> str:
        return "/".join(self._active)

    def is_active(self, name: str) -> bool:
        return name in self._active

    def time_in(self, name: str, now: float) -> float:
        return now - self._entered_at[name]

    def start(self, ctx: C, now: float) -> None:
        self._enter(ctx, self._descend([self._root]), now)

    def step(self, ctx: C, events: set[str], now: float) -> Optional[TransitionRecord]:
        """1. 外部イベント・時間で遷移できるなら、状態の更新をせずに遷移する
             （非常停止の tick に走行・射出の処理を走らせないため）
           2. 遷移しなければ状態を更新し、結果イベントを加えてもう一度判定する
        """
        record = self._try_transition(ctx, events, now)
        if record is not None:
            return record
        outcomes = set()
        for name in list(self._active):
            outcome = self._states[name].on_update(ctx)
            if outcome:
                outcomes.add(outcome)
        if not outcomes:
            return None
        return self._try_transition(ctx, events | outcomes, now)

    def _try_transition(self, ctx: C, events: set[str], now: float) -> Optional[TransitionRecord]:
        for name in self._active:  # 外側から順に評価 = 親の遷移が優先
            for t in self._by_source.get(name, ()):
                if t.target in self._active:
                    continue
                if t.event is not None and t.event not in events:
                    continue
                if t.after is not None and now - self._entered_at[name] < t.after:
                    continue
                if t.guard is not None and not t.guard(ctx):
                    continue
                return self._transit(ctx, t, now)
        return None

    def _chain(self, name: str) -> list[str]:
        chain = []
        cur: Optional[str] = name
        while cur is not None:
            chain.append(cur)
            cur = self._states[cur].parent
        return chain[::-1]

    def _descend(self, chain: list[str]) -> list[str]:
        chain = list(chain)
        while self._states[chain[-1]].initial is not None:
            chain.append(self._states[chain[-1]].initial)
        return chain

    def _enter(self, ctx: C, chain: list[str], now: float) -> None:
        for name in chain:
            self._active.append(name)
            self._entered_at[name] = now
            self._states[name].on_enter(ctx)

    def _transit(self, ctx: C, t: Transition, now: float) -> TransitionRecord:
        source_leaf = self.leaf
        target_chain = self._descend(self._chain(t.target))
        common = 0
        while (common < min(len(self._active), len(target_chain))
               and self._active[common] == target_chain[common]):
            common += 1
        for name in reversed(self._active[common:]):
            self._states[name].on_exit(ctx)
            del self._entered_at[name]
        del self._active[common:]
        self._enter(ctx, target_chain[common:], now)
        self.last_transition = TransitionRecord(now, source_leaf, self.leaf, t.name)
        return self.last_transition
