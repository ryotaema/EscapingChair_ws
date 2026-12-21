"""ChairBehavior を ROS 2 に接続するノード。ロジックは core/ に置き、ここは入出力の変換だけ。"""
from __future__ import annotations

import dataclasses
from functools import partial

import rclpy
from chair_interfaces.msg import PersonState, RobotState, SafetyStatus, TauntEvent
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_srvs.srv import Trigger

from .core.machine import ChairBehavior
from .core.model import Intent, PersonObs, Posture, SafetyObs, TauntKind
from .core.params import BehaviorParams


class _FutureHandle:
    def __init__(self, future):
        self._future = future

    def done(self) -> bool:
        return self._future is None or self._future.done()

    def succeeded(self) -> bool:
        if self._future is None or not self._future.done():
            return False
        result = self._future.result()
        return result is not None and result.success


class _RosActuators:
    def __init__(self, node: "BehaviorNode"):
        self._node = node

    def eject(self) -> _FutureHandle:
        client = self._node.eject_client
        if not client.service_is_ready():
            self._node.get_logger().error("ejector/eject が見つからないため射出できない")
            return _FutureHandle(None)
        self._node.get_logger().warn("座布団射出を指令")
        return _FutureHandle(client.call_async(Trigger.Request()))

    def taunt(self, kind: TauntKind, state: str) -> None:
        msg = TauntEvent()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.kind = int(kind)
        msg.state = state
        self._node.taunt_pub.publish(msg)
        self._node.get_logger().info(f"煽り: {kind.name}")


class BehaviorNode(Node):
    def __init__(self):
        super().__init__("behavior")
        # WSL の /mnt/c では rclpy の初回ログで呼び出し元の探索に数秒かかる．
        # 安全信号の購読・制御タイマー開始前に済ませ，AUTO 移行中の停止を防ぐ．
        self.get_logger().info("行動制御を初期化中")
        params = self._declare_params()
        # WSL の時刻補正で受信間隔が飛ばないよう、実機はタイマーと経過時間を単調時計にそろえる。
        # シミュレーションは /clock に追従し、メッセージのヘッダは常に ROS 時刻を使う。
        self._control_clock = (self.get_clock() if self.get_parameter("use_sim_time").value
                               else Clock(clock_type=ClockType.STEADY_TIME))
        self.behavior = ChairBehavior(params, _RosActuators(self))

        # 入力の時刻はヘッダではなく受信時刻を使う（PC 間・sim 間の時刻ずれの影響を受けない）
        self.create_subscription(PersonState, "perception/person_state", self._on_person, 10)
        self.create_subscription(SafetyStatus, "safety/status", self._on_safety, 10)
        self.create_subscription(Twist, "manual/cmd_vel", self._on_manual, 10)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.state_pub = self.create_publisher(RobotState, "behavior/state", 10)
        self.taunt_pub = self.create_publisher(TauntEvent, "voice/taunt", 10)
        self.eject_client = self.create_client(Trigger, "ejector/eject")
        for name in ChairBehavior.COMMANDS:
            self.create_service(Trigger, f"behavior/{name}", partial(self._on_command, name))
        self.create_timer(1.0 / params.tick_rate_hz, self._tick, clock=self._control_clock)

    def _declare_params(self) -> BehaviorParams:
        values = {}
        for f in dataclasses.fields(BehaviorParams):
            values[f.name] = self.declare_parameter(f.name, f.default).value
        return BehaviorParams(**values)

    def _now(self) -> float:
        return self._control_clock.now().nanoseconds * 1e-9

    def _on_person(self, msg: PersonState) -> None:
        self.behavior.on_person(PersonObs(
            stamp=self._now(), detected=msg.detected, distance_m=msg.distance_m,
            intent=Intent(msg.intent), posture=Posture(msg.posture), confidence=msg.confidence))

    def _on_safety(self, msg: SafetyStatus) -> None:
        self.behavior.on_safety(SafetyObs(self._now(), msg.estop_active, msg.drive_power_on))

    def _on_manual(self, msg: Twist) -> None:
        self.behavior.on_manual_cmd(msg.linear.x, msg.angular.z, self._now())

    def _on_command(self, name: str, request, response):
        self.behavior.command(name)
        response.success = True
        response.message = f"{name} を受け付けた（次の tick で反映）"
        return response

    def _tick(self) -> None:
        now = self._now()
        result = self.behavior.step(now)
        if result.transition:
            t = result.transition
            self.get_logger().info(f"[{t.name}] {t.source} -> {t.target}")

        cmd = Twist()
        cmd.linear.x = result.linear
        cmd.angular.z = result.angular
        self.cmd_pub.publish(cmd)  # 停止中も 0 を送り続ける（マイコン側ウォッチドッグ用）

        state = RobotState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.state = result.state
        state.path = result.path
        last = self.behavior.fsm.last_transition
        state.last_transition = last.name if last else ""
        state.time_in_state = self.behavior.fsm.time_in(result.state, now)
        state.ejected = self.behavior.ctx.ejected
        state.cushions = max(0, min(255, self.behavior.ctx.cushions))
        self.state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
