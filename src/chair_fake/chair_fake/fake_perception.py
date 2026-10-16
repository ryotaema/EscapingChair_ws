"""カメラなしで behavior を動かすための疑似認識ノード。

- キーボードモード（既定）: 数字キーで人の状態を切り替える。ros2 run で端末から起動すること。
- シナリオモード: scenario パラメータに YAML を渡すと、時刻順にプリセットを再生する。
"""
import select
import sys
import termios
import threading
import tty

import rclpy
import yaml
from chair_interfaces.msg import PersonState
from rclpy.node import Node

from .presets import PRESETS, make_msg


class FakePerception(Node):
    def __init__(self):
        super().__init__("fake_perception")
        rate = self.declare_parameter("rate_hz", 15.0).value
        scenario_path = self.declare_parameter("scenario", "").value
        self.current = "none"
        self.pub = self.create_publisher(PersonState, "perception/person_state", 10)
        self.create_timer(1.0 / rate, self._publish)

        self._scenario = []
        if scenario_path:
            with open(scenario_path) as f:
                self._scenario = sorted(yaml.safe_load(f)["steps"], key=lambda s: s["at"])
            self._t0 = None  # sim 時間では /clock 受信前は 0 なので、時刻が進んでから記録する
            self.create_timer(0.05, self._play)
            self.get_logger().info(f"シナリオ再生: {scenario_path}")

    def set_preset(self, name: str) -> None:
        if name != self.current:
            self.current = name
            self.get_logger().info(f"認識 = {name}（{PRESETS[name][1]}）")

    def _publish(self) -> None:
        msg = make_msg(self.current)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.pub.publish(msg)

    def _play(self) -> None:
        now = self.get_clock().now()
        if self._t0 is None:
            if now.nanoseconds == 0:
                return
            self._t0 = now
        elapsed = (now - self._t0).nanoseconds * 1e-9
        while self._scenario and self._scenario[0]["at"] <= elapsed:
            self.set_preset(self._scenario.pop(0)["preset"])


def _keyboard_loop(node: FakePerception) -> None:
    keymap = {v[0]: k for k, v in PRESETS.items()}
    print("\n".join(f"  [{v[0]}] {v[1]}" for v in PRESETS.values()) + "\n  [q] 終了")
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            if not select.select([sys.stdin], [], [], 0.1)[0]:
                continue
            key = sys.stdin.read(1)
            if key == "q":
                break
            if key in keymap:
                node.set_preset(keymap[key])
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        rclpy.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = FakePerception()
    if not node._scenario:
        if sys.stdin.isatty():
            threading.Thread(target=_keyboard_loop, args=(node,), daemon=True).start()
        else:
            node.get_logger().warn("端末が無いためキー入力不可（ros2 run で起動してください）")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
