"""sim を見て，椅子の振る舞いと認識を評価する．duration_s（sim 時間）たったら結果を JSON に書いて終了する．

入力  sim_person/event（フェーズの切り替わり），behavior/state，perception/person_state，perception/detections，
      ground_truth/odom・person/odom（真値の距離）
出力  out（JSON）：試行ごとの記録と集計

試行の数え方（腰を下ろし始めた時点で，椅子が SEARCH・WATCH・WARY・RETURN にいて，射出前のものだけ数える）
  sit          : 本当に座ろうとした．逃げて尻もちさせたら成功（fell），座られたら失敗（seated）
  feint_crouch : しゃがみかけて立ち上がった．その間に ESCAPE したら空振り，射出したら座布団の無駄
  feint_stop   : 前で立ち止まっただけ．その間に ESCAPE したら空振り
"""
import json
import math
import os
from typing import Optional

import numpy as np
import rclpy
from chair_interfaces.msg import PersonDetections, PersonState, RobotState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

# 射出前で AUTO の待ちの状態．SEARCH（人を見失っている）も含める（近くで見失うのは認識の失敗）
READY_STATES = ("SEARCH", "WATCH", "WARY", "RETURN")
NEAR_M = 0.8  # 近距離の認識の指標を取る範囲（base_link から人まで）


class SimMonitor(Node):
    def __init__(self):
        super().__init__("sim_monitor")
        self.duration = self.declare_parameter("duration_s", 600.0).value
        self.out = self.declare_parameter("out", "sim_eval.json").value
        self.label = self.declare_parameter("label", "").value

        self.state, self.ejected = "", False
        self.trials: list[dict] = []
        self.open: Optional[dict] = None
        self.escapes = 0
        self.chair = self.person = None
        self.near = {"frames": 0, "detected": 0, "hip": 0, "distance_err": []}
        self.t_start: Optional[float] = None

        self.create_subscription(String, "sim_person/event", self._on_event, 50)
        self.create_subscription(RobotState, "behavior/state", self._on_state, 10)
        self.create_subscription(PersonState, "perception/person_state", self._on_person, 10)
        self.create_subscription(PersonDetections, "perception/detections", self._on_detections, 10)
        self.create_subscription(Odometry, "ground_truth/odom", lambda m: setattr(self, "chair", m.pose.pose), 10)
        self.create_subscription(Odometry, "person/odom", lambda m: setattr(self, "person", m.pose.pose), 10)
        self.create_timer(1.0, self._check_done)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- 試行 ----------
    def _on_event(self, msg: String) -> None:
        e = json.loads(msg.data)
        phase, action, t = e["phase"], e["action"], e["t"]
        o = self.open
        if o is not None:
            if o["kind"] == "sit" and phase in ("SEATED", "FALL"):
                self._close("seated" if phase == "SEATED" else "fell", t)
            elif o["kind"] == "feint_crouch" and phase == "RISE":
                o["rising"] = True
            elif o["kind"] == "feint_crouch" and o.get("rising"):
                self._close("feint", t)  # 立ち上がり終わった（続けて本当に座るなら下で新しい試行になる）
            elif o["kind"] == "feint_stop" and phase != "HOLD":
                self._close("feint", t)
        if phase == "CROUCH" and action in ("sit", "feint_crouch"):
            self._open(action, t)
        elif phase == "HOLD":
            self._open("feint_stop", t)

    def _open(self, kind: str, t: float) -> None:
        if self.open is not None:
            self._close("interrupted", t)
        self.open = {"kind": kind, "t0": t, "ready": self.state in READY_STATES and not self.ejected,
                     "state_at_start": self.state, "sit_sign_t": None, "escape_t": None, "eject_t": None}

    def _close(self, outcome: str, t: float) -> None:
        o, self.open = self.open, None
        o["outcome"], o["t1"] = outcome, t
        for k in ("sit_sign_t", "escape_t", "eject_t"):
            o[k.replace("_t", "_after_s")] = None if o[k] is None else o[k] - o["t0"]
        self.trials.append(o)

    def _on_state(self, msg: RobotState) -> None:
        if msg.state == "ESCAPE" and self.state != "ESCAPE":
            self.escapes += 1
            if self.open is not None and self.open["escape_t"] is None:
                self.open["escape_t"] = self._now()
        if msg.ejected and not self.ejected and self.open is not None and self.open["eject_t"] is None:
            self.open["eject_t"] = self._now()
        self.state, self.ejected = msg.state, msg.ejected

    def _on_person(self, msg: PersonState) -> None:
        if msg.intent == PersonState.INTENT_SIT_SIGN and self.open is not None and self.open["sit_sign_t"] is None:
            self.open["sit_sign_t"] = self._now()

    # ---------- 近距離の認識 ----------
    def _true_distance(self) -> float:
        if self.chair is None or self.person is None:
            return math.nan
        q = self.chair.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = self.person.position.x - self.chair.position.x, self.person.position.y - self.chair.position.y
        x = math.cos(yaw) * dx + math.sin(yaw) * dy
        y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return math.hypot(x, y) if x > 0.0 else math.nan  # 椅子の前にいるときだけ

    def _on_detections(self, msg: PersonDetections) -> None:
        d = self._true_distance()
        if not (d <= NEAR_M):
            return
        n = self.near
        n["frames"] += 1
        if msg.target_index >= 0:
            p = msg.people[msg.target_index]
            n["detected"] += 1
            n["hip"] += int(math.isfinite(p.hip_height_m))
            n["distance_err"].append(abs(p.distance_m - d))

    # ---------- 終了 ----------
    def _check_done(self) -> None:
        now = self._now()
        if now == 0.0:
            return
        self.t_start = self.t_start or now
        if now - self.t_start < self.duration:
            return
        self._write(now - self.t_start)
        self.get_logger().info(f"評価を書いた: {self.out}")
        raise SystemExit

    def _write(self, elapsed: float) -> None:
        n = self.near
        result = {
            "label": self.label, "sim_seconds": elapsed, "escapes": self.escapes, "trials": self.trials,
            "near": {"frames": n["frames"], "detected": n["detected"], "hip": n["hip"],
                     "distance_err_median": float(np.median(n["distance_err"])) if n["distance_err"] else None},
            "summary": summarize(self.trials),
        }
        os.makedirs(os.path.dirname(os.path.abspath(self.out)), exist_ok=True)
        with open(self.out, "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)


def summarize(trials: list[dict]) -> dict:
    ready = [t for t in trials if t["ready"] and t["outcome"] != "interrupted"]
    sits = [t for t in ready if t["kind"] == "sit"]
    feints = [t for t in ready if t["kind"] in ("feint_crouch", "feint_stop")]
    return {
        "sit_trials": len(sits),
        "sit_fell": sum(t["outcome"] == "fell" for t in sits),
        "sit_seated": sum(t["outcome"] == "seated" for t in sits),
        "sit_sign_after_s": [t["sit_sign_after_s"] for t in sits if t["sit_sign_after_s"] is not None],
        "escape_after_s": [t["escape_after_s"] for t in sits if t["escape_after_s"] is not None],
        "feint_trials": {k: sum(t["kind"] == k for t in feints) for k in ("feint_crouch", "feint_stop")},
        "feint_escapes": {k: sum(t["kind"] == k and t["escape_t"] is not None for t in feints)
                          for k in ("feint_crouch", "feint_stop")},
        "feint_ejects": {k: sum(t["kind"] == k and t.get("eject_t") is not None for t in feints)
                         for k in ("feint_crouch", "feint_stop")},
        "sit_ejects": sum(t.get("eject_t") is not None for t in sits),
    }


def main(args=None):
    rclpy.init(args=args)
    node = SimMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
