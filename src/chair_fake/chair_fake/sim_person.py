"""Gazebo 上の人（person モデル）を動かし、その真値から PersonState を出す疑似認識ノード。

椅子が逃げても追いかけて、次のような状況をランダムに作る。
  - sit          : 近づいて背を向け、腰を下ろす（椅子が逃げていれば尻もち）
  - feint_stop   : 近づいて立ち止まり、しばらくして去る
  - feint_crouch : しゃがみかけて立ち上がる（その後、本当に座ることもある）
  - pass_by      : 椅子の前を素通りする
尻もちの後は、確率 chase_prob で起き上がって追いかける。

PersonState は真値に画角・検出漏れ・距離ノイズを加えたもの（認識ノードができるまでの代用）。
フェーズが変わるたびに sim_person/event（JSON 文字列）を出す（sim_monitor が評価に使う）。
"""
import json
import math
import random
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

import rclpy
from chair_interfaces.msg import PersonState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64, String

# 椅子座標系での座面の範囲 [m]（chair.urdf.xacro と合わせる）
SEAT_X = (-0.09, 0.35)
SEAT_HALF_WIDTH = 0.22
STAND_X = 0.42        # 座る前に立つ位置（座面前端の少し前）
BACK_INTO_SEAT = 0.2  # 腰を下ろしながら後ろに下がる距離

HIP_STAND = 0.0
HIP_SEATED = -0.42
HIP_FLOOR = -0.85
HIP_FEINT = -0.2

ARENA_X = (-2.5, 4.5)
ARENA_Y = (-2.5, 2.5)


class Phase(Enum):
    WANDER = auto()     # 適当な地点へ歩く
    PAUSE = auto()      # 一息つく
    APPROACH = auto()   # 椅子の前へ向かう（椅子が動けば追う）
    TURN = auto()       # 椅子に背を向ける
    HOLD = auto()       # 立ち止まる
    CROUCH = auto()     # 腰を下ろす
    RISE = auto()       # 立ち上がる
    SEATED = auto()     # 座れた
    FALL = auto()       # 尻もち中
    ON_FLOOR = auto()   # 床に座り込んでいる
    PASS_BY = auto()    # 素通り


DESCRIPTION = {
    "sit": "座ろうとする", "feint_stop": "立ち止まるだけ（フェイント）",
    "feint_crouch": "しゃがみかけて止める（フェイント）", "pass_by": "素通りする",
}


@dataclass
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def _pose_from_odom(msg: Odometry) -> Pose2D:
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return Pose2D(p.x, p.y, yaw)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def to_chair_frame(chair: Pose2D, x: float, y: float) -> tuple[float, float]:
    dx, dy = x - chair.x, y - chair.y
    c, s = math.cos(chair.yaw), math.sin(chair.yaw)
    return c * dx + s * dy, -s * dx + c * dy


def from_chair_frame(chair: Pose2D, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(chair.yaw), math.sin(chair.yaw)
    return chair.x + c * x - s * y, chair.y + s * x + c * y


class SimPerson(Node):
    def __init__(self):
        super().__init__("sim_person")
        p = self.declare_parameter
        seed = p("seed", -1).value
        self.rng = random.Random(None if seed < 0 else seed)
        self.walk_speed = p("walk_speed", 0.9).value
        self.chase_speed = p("chase_speed", 1.3).value
        self.crouch_s = p("crouch_s", 1.0).value          # 立った状態から座るまで
        self.chase_prob = p("chase_prob", 0.7).value
        weights = p("action_weights", [4.0, 2.0, 2.0, 1.0]).value  # sit, feint_stop, feint_crouch, pass_by
        self.actions = list(zip(["sit", "feint_stop", "feint_crouch", "pass_by"], weights))
        # 疑似認識
        self.fov = math.radians(p("camera_hfov_deg", 68.0).value)  # 前カメラを 640x480 で使うとき
        self.max_range = p("max_range_m", 6.0).value
        self.dropout = p("dropout_prob", 0.03).value
        self.dist_noise = p("distance_noise", 0.05).value  # 相対誤差の標準偏差

        self.chair: Optional[Pose2D] = None
        self.me: Optional[Pose2D] = None
        self.hip = HIP_STAND
        self.phase = Phase.PAUSE
        self.phase_start = 0.0
        self.action = "sit"
        self.target: Optional[tuple[float, float]] = None
        self.waypoints: list[tuple[float, float]] = []
        self.hip_from = self.hip_to = HIP_STAND
        self.hip_duration = 1.0
        self.hip_t0 = 0.0
        self.seat_anchor: Optional[tuple[float, float]] = None
        self.chasing = False
        self._prev_dist: Optional[float] = None
        self._approach_rate = 0.0
        self._tick_count = 0

        self.create_subscription(Odometry, "ground_truth/odom", self._on_chair, 10)
        self.create_subscription(Odometry, "person/odom", self._on_me, 10)
        self.cmd_pub = self.create_publisher(Twist, "person/cmd_vel", 10)
        self.hip_pub = self.create_publisher(Float64, "person/hip", 10)
        self.state_pub = self.create_publisher(PersonState, "perception/person_state", 10)
        self.event_pub = self.create_publisher(String, "sim_person/event", 50)
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self._tick)

    # ---------- 入力 ----------
    def _on_chair(self, msg: Odometry) -> None:
        self.chair = _pose_from_odom(msg)

    def _on_me(self, msg: Odometry) -> None:
        self.me = _pose_from_odom(msg)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- 状態遷移 ----------
    def _set_phase(self, phase: Phase, msg: str = "") -> None:
        self.phase = phase
        self.phase_start = self._now()
        self.event_pub.publish(String(data=json.dumps(
            {"t": self.phase_start, "phase": phase.name, "action": self.action, "msg": msg}, ensure_ascii=False)))
        if msg:
            self.get_logger().info(f"人: {msg}")

    def _elapsed(self) -> float:
        return self._now() - self.phase_start

    def _move_hip(self, to: float, duration: float) -> None:
        """腰の高さを duration 秒かけて to へ（フェーズが変わっても補間は続く）。"""
        self.hip_from, self.hip_to, self.hip_duration = self.hip, to, max(duration, 1e-3)
        self.hip_t0 = self._now()

    def _pick_action(self) -> str:
        names, weights = zip(*self.actions)
        return self.rng.choices(names, weights)[0]

    def _start_episode(self, action: Optional[str] = None, chasing: bool = False) -> None:
        self.action = action or self._pick_action()
        self.chasing = chasing
        if self.action == "pass_by":
            side = self.rng.choice([-1.0, 1.0])
            self.waypoints = [from_chair_frame(self.chair, 0.8, -side * 1.5),
                              from_chair_frame(self.chair, 0.8, side * 1.5),
                              self._random_point()]
            self._set_phase(Phase.PASS_BY, DESCRIPTION[self.action])
        else:
            self._set_phase(Phase.APPROACH, ("追いかけて" if chasing else "") + DESCRIPTION[self.action])

    def _random_point(self) -> tuple[float, float]:
        for _ in range(50):
            pt = (self.rng.uniform(*ARENA_X), self.rng.uniform(*ARENA_Y))
            if self.chair is None or math.hypot(pt[0] - self.chair.x, pt[1] - self.chair.y) > 2.0:
                return pt
        return pt

    def _on_seat(self) -> bool:
        x, y = to_chair_frame(self.chair, self.me.x, self.me.y)
        return SEAT_X[0] < x < SEAT_X[1] and abs(y) < SEAT_HALF_WIDTH

    # ---------- 移動 ----------
    def _drive_to(self, tx: float, ty: float, speed: float, tol: float = 0.08) -> bool:
        """目標へ向かう速度を返す。到着したら True。"""
        dx, dy = tx - self.me.x, ty - self.me.y
        dist = math.hypot(dx, dy)
        if dist < tol:
            return True
        err = _wrap(math.atan2(dy, dx) - self.me.yaw)
        self._cmd(min(speed, 1.5 * dist) * max(0.0, math.cos(err)), max(-2.5, min(2.5, 3.0 * err)))
        return False

    def _face(self, yaw: float) -> bool:
        err = _wrap(yaw - self.me.yaw)
        if abs(err) < 0.08:
            return True
        self._cmd(0.0, max(-2.5, min(2.5, 3.0 * err)))
        return False

    def _cmd(self, linear: float, angular: float) -> None:
        self._lin, self._ang = linear, angular

    # ---------- メインループ ----------
    def _tick(self) -> None:
        if self.chair is None or self.me is None or self._now() == 0.0:
            return
        self._lin = self._ang = 0.0
        self._update_phase()

        t = min(1.0, (self._now() - self.hip_t0) / self.hip_duration)
        self.hip = self.hip_from + (self.hip_to - self.hip_from) * t

        cmd = Twist()
        cmd.linear.x = self._lin
        cmd.angular.z = self._ang
        self.cmd_pub.publish(cmd)
        self.hip_pub.publish(Float64(data=self.hip))

        self._tick_count += 1
        if self._tick_count % 2 == 0:  # 15 Hz（実カメラ相当）
            self._publish_perception()

    def _update_phase(self) -> None:
        ph, el = self.phase, self._elapsed()

        if ph == Phase.PAUSE:
            if el > 1.5:
                self._start_episode()

        elif ph == Phase.WANDER:
            if self._drive_to(*self.target, self.walk_speed, tol=0.2):
                self._move_hip(HIP_STAND, 0.1)
                self._set_phase(Phase.PAUSE)

        elif ph == Phase.PASS_BY:
            if self._drive_to(*self.waypoints[0], self.walk_speed, tol=0.25):
                self.waypoints.pop(0)
                if not self.waypoints:
                    self._set_phase(Phase.PAUSE)

        elif ph == Phase.APPROACH:
            x, y = to_chair_frame(self.chair, self.me.x, self.me.y)
            # 横や後ろから来たときは椅子をすり抜けないよう、いったん前方に回り込む
            speed = self.chase_speed if self.chasing else self.walk_speed
            if x > 0.3:
                if self._drive_to(*from_chair_frame(self.chair, STAND_X, 0.0), speed):
                    self._set_phase(Phase.TURN)
            else:
                self._drive_to(*from_chair_frame(self.chair, 1.2, math.copysign(0.6, y or 1.0)), speed,
                               tol=0.25)

        elif ph == Phase.TURN:
            if self._face(self.chair.yaw):  # 椅子と同じ向き = 座面に背を向ける
                if self.action == "feint_stop":
                    self.hold_s = self.rng.uniform(2.0, 7.0)
                    self._set_phase(Phase.HOLD, f"{self.hold_s:.1f} 秒立ち止まる")
                elif self.action == "feint_crouch":
                    self._move_hip(HIP_FEINT, 0.5)
                    self._set_phase(Phase.CROUCH, "しゃがみかける")
                else:
                    self._move_hip(HIP_SEATED, self.crouch_s)
                    self._set_phase(Phase.CROUCH, "腰を下ろす")

        elif ph == Phase.HOLD:
            if el > self.hold_s:
                self._leave("立ち去る")

        elif ph == Phase.CROUCH:
            if self.action == "feint_crouch":
                if el > 0.6:
                    self._move_hip(HIP_STAND, 0.5)
                    self._set_phase(Phase.RISE, "立ち上がる（フェイント）")
            else:
                self._cmd(-BACK_INTO_SEAT / self.crouch_s, 0.0)  # 後ろに下がりながら座る
                if el >= self.crouch_s:
                    if self._on_seat():
                        self.seat_anchor = (self.chair.x, self.chair.y)
                        self._set_phase(Phase.SEATED, "座れた！")
                    else:
                        self._move_hip(HIP_FLOOR, 0.3)
                        self._set_phase(Phase.FALL, "椅子がない → 尻もち")

        elif ph == Phase.SEATED:
            moved = math.hypot(self.chair.x - self.seat_anchor[0], self.chair.y - self.seat_anchor[1])
            if moved > 0.15:
                self._move_hip(HIP_FLOOR, 0.3)
                self._set_phase(Phase.FALL, "座っている途中で椅子が動いた → 尻もち")
            elif el > 3.0:
                self._move_hip(HIP_STAND, 1.0)
                self._set_phase(Phase.RISE, "満足して立ち上がる")
                self.action = "leave"

        elif ph == Phase.FALL:
            if el > 0.4:
                self._set_phase(Phase.ON_FLOOR)

        elif ph == Phase.ON_FLOOR:
            if el > 3.0:
                self._move_hip(HIP_STAND, 1.2)
                self._set_phase(Phase.RISE, "起き上がる")
                self.action = "chase" if self.rng.random() < self.chase_prob else "leave"

        elif ph == Phase.RISE:
            if self._now() - self.hip_t0 > self.hip_duration + 0.3:
                if self.action == "chase":
                    self._start_episode("sit", chasing=True)
                elif self.action == "feint_crouch":
                    if self.rng.random() < 0.5:
                        self.action = "sit"
                        self._move_hip(HIP_SEATED, self.crouch_s)
                        self._set_phase(Phase.CROUCH, "今度は本当に腰を下ろす")
                    else:
                        self._leave("立ち去る")
                else:
                    self._leave("立ち去る")

    def _leave(self, msg: str) -> None:
        self.target = self._random_point()
        self._set_phase(Phase.WANDER, msg)

    # ---------- 疑似認識 ----------
    def _publish_perception(self) -> None:
        x, y = to_chair_frame(self.chair, self.me.x, self.me.y)
        dist = math.hypot(x, y)
        in_view = x > 0.0 and abs(math.atan2(y, x)) <= self.fov / 2 and dist <= self.max_range
        detected = in_view and self.rng.random() >= self.dropout

        now = self._now()
        if self._prev_dist is not None:
            rate = (dist - self._prev_dist[0]) / max(now - self._prev_dist[1], 1e-3)
            self._approach_rate = 0.7 * self._approach_rate + 0.3 * rate
        self._prev_dist = (dist, now)

        msg = PersonState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.detected = detected
        msg.person_count = 1 if detected else 0
        msg.distance_m = dist * (1.0 + self.rng.gauss(0.0, self.dist_noise)) if detected else math.nan
        msg.confidence = 0.9 if detected else 0.0
        if detected:
            # 認識（classify.py）と同じく，腰が下がっている間だけ座る兆候とする（しゃがみかけて止まれば消える）
            descending = self.hip_to < self.hip - 1e-3
            if descending and self.hip < -0.05:
                msg.intent = PersonState.INTENT_SIT_SIGN
            elif self._approach_rate < -0.15:
                msg.intent = PersonState.INTENT_APPROACH
            else:
                msg.intent = PersonState.INTENT_NONE
            if self.phase in (Phase.FALL, Phase.ON_FLOOR):
                msg.posture = PersonState.POSTURE_ON_FLOOR
            elif self.phase == Phase.SEATED:
                msg.posture = PersonState.POSTURE_SITTING
            elif self.hip < -0.1:
                msg.posture = PersonState.POSTURE_CROUCHING
            else:
                msg.posture = PersonState.POSTURE_STANDING
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimPerson()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
