"""ESCAPE 状態の中身の BT。

BT は結果（SUCCESS / FAILURE / RUNNING）を返すだけで、状態遷移は上位 FSM が決める。
ノードは py_trees の Blackboard ではなく ChairContext を直接参照する。
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Optional

import py_trees
from py_trees.common import ParallelPolicy, Status

if TYPE_CHECKING:
    from .machine import ChairContext
    from .model import EjectHandle


class DriveAway(py_trees.behaviour.Behaviour):
    """一定速度で一定時間走る。暫定: オドメトリが入ったら距離ベースにする。"""

    def __init__(self, ctx: "ChairContext", name: str = "DriveAway"):
        super().__init__(name)
        self.ctx = ctx
        self._start = 0.0

    def initialise(self) -> None:
        self._start = self.ctx.now

    def update(self) -> Status:
        p = self.ctx.params
        if self.ctx.now - self._start >= p.escape_duration_s:
            return Status.SUCCESS
        self.ctx.cmd_linear = p.escape_linear_mps
        self.ctx.cmd_angular = p.escape_angular_rps
        return Status.RUNNING


class EjectCushion(py_trees.behaviour.Behaviour):
    """座布団を 1 回だけ射出する。射出済みフラグは指令した時点で立てる（結果によらず二重射出しない）。

    座布団は人がけがをしないためのものなので，既定では逃走と同時に出す．
    eject_confirm_s > 0 なら，逃走開始からその時間たっても座る兆候（または尻もち・着座）が続くときだけ射出する．
    """

    def __init__(self, ctx: "ChairContext", name: str = "EjectCushion"):
        super().__init__(name)
        self.ctx = ctx
        self._start = 0.0
        self._handle: Optional["EjectHandle"] = None

    def initialise(self) -> None:
        self._start = self.ctx.now
        self._handle = None

    def update(self) -> Status:
        p = self.ctx.params
        elapsed = self.ctx.now - self._start
        if self._handle is None:
            if self.ctx.ejected:
                self.feedback_message = "座布団が残っていないのでスキップ"
                return Status.SUCCESS
            if elapsed < max(p.eject_delay_s, p.eject_confirm_s):
                return Status.RUNNING
            # しゃがみかけて止める（フェイント）なら，この頃には腰が止まって座る兆候が消えている
            if p.eject_confirm_s > 0.0 and not ({"sit_sign", "on_floor", "seated"} & self.ctx.events):
                self.feedback_message = "座る兆候が続かないので射出しない"
                return Status.SUCCESS
            self.ctx.cushions = max(0, self.ctx.cushions - 1)
            self._handle = self.ctx.actuators.eject()
        if not self._handle.done():
            if elapsed > p.eject_delay_s + p.eject_timeout_s:
                return self._failed()
            return Status.RUNNING
        return Status.SUCCESS if self._handle.succeeded() else self._failed()

    def _failed(self) -> Status:
        # 投げられなかった（射出機構が前の手順の途中など）→ 減らした枚数を戻す．戻さないと，残っているのに逃げなくなる
        self.ctx.cushions += 1
        return Status.FAILURE


def build_escape_tree(ctx: "ChairContext") -> py_trees.behaviour.Behaviour:
    # 逃走パターンを増やすときは、この上に Selector を置いて条件で選ぶ
    return py_trees.composites.Parallel(
        name="RunAndEject",
        policy=ParallelPolicy.SuccessOnAll(synchronise=True),
        children=[DriveAway(ctx), EjectCushion(ctx)],
    )
