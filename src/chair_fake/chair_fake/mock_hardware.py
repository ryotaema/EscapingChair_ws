"""マイコン・射出機構・スピーカーの代わり。実機ができたら chair_base 等に置き換える。

- safety/status を周期送信（mock/set_estop で非常停止を切り替え）
- ejector/eject サービスで射出をログ出力
- cmd_vel と voice/taunt をログ出力
- auto_reload_s > 0 なら、射出の auto_reload_s 秒後にオペレーターの再装填を真似る
  （/behavior/manual → /behavior/reload → /behavior/auto）。sim で何度も試すため
"""
import rclpy
from chair_interfaces.msg import SafetyStatus, TauntEvent
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

TAUNT_NAMES = {v: k[5:] for k, v in vars(TauntEvent).items() if k.startswith("KIND_")}


class MockHardware(Node):
    def __init__(self):
        super().__init__("mock_hardware")
        self.estop = False
        self.loaded = True
        self._last_cmd = (0.0, 0.0)
        self.safety_pub = self.create_publisher(SafetyStatus, "safety/status", 10)
        self.create_timer(0.05, self._publish_safety)
        self.create_service(SetBool, "mock/set_estop", self._on_set_estop)
        self.create_service(Trigger, "ejector/eject", self._on_eject)
        self.create_service(Trigger, "mock/reload", self._on_reload)
        self.create_subscription(Twist, "cmd_vel", self._on_cmd, 10)
        self.create_subscription(TauntEvent, "voice/taunt", self._on_taunt, 10)

        self.auto_reload_s = self.declare_parameter("auto_reload_s", 0.0).value
        self._behavior = {n: self.create_client(Trigger, f"behavior/{n}") for n in ("manual", "reload", "auto")}
        self._reload_steps: list[tuple[float, str]] = []
        self.create_timer(0.1, self._run_reload_steps)

    def _publish_safety(self):
        msg = SafetyStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.estop_active = self.estop
        msg.drive_power_on = not self.estop
        self.safety_pub.publish(msg)

    def _on_set_estop(self, req, res):
        self.estop = req.data
        self.get_logger().warn(f"非常停止 {'ON' if self.estop else 'OFF'}")
        res.success = True
        return res

    def _on_eject(self, req, res):
        res.success = self.loaded and not self.estop
        res.message = "射出" if res.success else "未装填または非常停止中"
        if res.success:
            self.loaded = False
            if self.auto_reload_s > 0:
                t = self._now() + self.auto_reload_s
                self._reload_steps = [(t, "manual"), (t + 0.3, "reload"), (t + 0.6, "auto")]
        self.get_logger().warn(f"[射出機構] {res.message}")
        return res

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _run_reload_steps(self):
        if self._reload_steps and self._now() >= self._reload_steps[0][0]:
            name = self._reload_steps.pop(0)[1]
            if name == "reload":
                self.loaded = True
                self.get_logger().info("[オペレーター] 座布団を再装填")
            self._behavior[name].call_async(Trigger.Request())

    def _on_reload(self, req, res):
        self.loaded = True
        res.success = True
        return res

    def _on_cmd(self, msg: Twist):
        cmd = (round(msg.linear.x, 2), round(msg.angular.z, 2))
        if cmd != self._last_cmd:
            self._last_cmd = cmd
            self.get_logger().info(f"[走行] v={cmd[0]:+.2f} m/s, w={cmd[1]:+.2f} rad/s")

    def _on_taunt(self, msg: TauntEvent):
        self.get_logger().info(f"[音声] 煽り {TAUNT_NAMES.get(msg.kind, msg.kind)}（{msg.state}）")


def main(args=None):
    rclpy.init(args=args)
    node = MockHardware()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
