"""コントローラで手動操作するノード．game_controller_node（joy パッケージ）の joy を読み，次に振り分ける（割り当ては joy_map.py と joy.yaml）．

  走行          manual/cmd_vel（Twist）→ behavior が MANUAL のときだけ cmd_vel に出す
  シリンダ      manual/cyl（Int8：+1 伸ばす，-1 縮める）→ hw_bridge
  射出など      ejector/fire・arm・reload，behavior/auto・manual・reset・reload を呼ぶ．
                射出できたら behavior/ejected も呼ぶ（射出済みにして，座布団を入れるまで逃げないようにする）
  しゃべる      voice/taunt（TauntEvent）→ voice_node．十字キー右で画像を見て煽る，左で決まったセリフ，R1＋十字キーで手で出すセリフ（いつでも）

L1 を押している間だけ走る（L2 / LT で最高速）．射出（サーボだけ）・十字キーのシリンダは behavior が MANUAL のときだけ（L1 は要らない）．
コントローラの入力が joy_timeout_s 来なくなったら（線が抜けた，電池切れ）止める．
AUTO（LB＋START）のとき，座布団が残っていて押し上げていなければ，先に押し上げてから AUTO にする（逃げる瞬間に投げるため）．
"""
import dataclasses
import json
import time

import rclpy
from chair_interfaces.msg import RobotState, TauntEvent
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Int8, String
from std_srvs.srv import Trigger

from .joy_map import ACTIONS, JoyConfig, JoyMapper, JoyOutput


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('joy_teleop')
        cfg = JoyConfig(**{f.name: type(f.default)(self.declare_parameter(f.name, f.default).value)
                           for f in dataclasses.fields(JoyConfig)})
        self.joy_timeout_s = self.declare_parameter('joy_timeout_s', 0.5).value
        self.mapper = JoyMapper(cfg)
        self.state = ''
        self.out = JoyOutput()
        self.joy_t = -1e9
        self.lost_warned = True
        self.drive_until = 0.0
        self.cyl_sent = False
        self.hw = {}              # hw/status（JSON）
        self.pending_auto = None  # 押し上げを頼んだ時刻（押し上げ終わったら AUTO にする）
        self.cmd_pub = self.create_publisher(Twist, 'manual/cmd_vel', 10)
        self.cyl_pub = self.create_publisher(Int8, 'manual/cyl', 10)
        self.taunt_pub = self.create_publisher(TauntEvent, 'voice/taunt', 10)
        self.create_subscription(Joy, 'joy', self._on_joy, 10)
        self.cushions = 0  # behavior の残りの枚数
        self.create_subscription(RobotState, 'behavior/state', self._on_state, 10)
        self.create_subscription(String, 'hw/status', self._on_hw, 10)
        srvs = [srv for srv, _, _ in ACTIONS.values()] + ['behavior/ejected']
        self.clients_ = {srv: self.create_client(Trigger, srv) for srv in srvs}
        self.create_timer(0.05, self._tick)
        self.get_logger().info('LB を押しながら左スティック（前後）と右スティック（旋回）で走る．LT で最高速．'
                               'MANUAL のとき：B 射出（サーボ），十字キー上下 シリンダ，LB＋Y 押し上げ，LB＋A 座布団を入れられるように，'
                               'X 座布団を入れた．BACK MANUAL，LB＋START AUTO，LB＋ロゴ 復帰．十字キー右 しゃべる（画像），左 しゃべる（決まったセリフ），R1＋十字キー 上 あいさつ・下 お別れ・右 お礼・左 自己紹介')

    def _on_joy(self, msg: Joy):
        self.joy_t = time.monotonic()
        if self.lost_warned:
            self.get_logger().info('コントローラの入力が来た')
            self.lost_warned = False
        self.out = self.mapper.update(list(msg.axes), list(msg.buttons), self.state)
        for srv in self.out.services:
            if srv == 'behavior/auto' and self._need_arm():
                self.get_logger().warn('押し上げていないので，押し上げてから AUTO にする')
                self.pending_auto = time.monotonic()
                self._call('ejector/arm')
                continue
            if srv != 'behavior/auto' and self.pending_auto is not None:
                self.get_logger().info('ほかのボタンを押したので，押し上げたあとの AUTO はやめる')
                self.pending_auto = None
            self._call(srv)
        for name, why in self.out.refused:
            self.get_logger().warn(f'{name}: {why}')
        for kind in self.out.taunts:
            m = TauntEvent(kind=kind, state=self.state)
            m.header.stamp = self.get_clock().now().to_msg()
            self.taunt_pub.publish(m)
            self.get_logger().info(f'しゃべる合図（kind {kind}）を出した')

    def _on_state(self, msg):
        self.state, self.cushions = msg.state, msg.cushions

    def _on_hw(self, msg):
        try:
            self.hw = json.loads(msg.data)
        except ValueError:
            self.hw = {}

    def _need_arm(self):
        h = self.hw
        # 残りは behavior の枚数で見る（最後の 1 枚を投げて下げたあと，hw_bridge は入れ直した前提の枚数になっている）
        return bool(h) and self.cushions > 0 and not h.get('armed') and not h.get('sequence')

    def _check_pending(self, now):
        if self.pending_auto is None or now - self.pending_auto < 1.0 or self.hw.get('sequence'):
            return  # 押し上げが始まって終わるのを待つ
        if self.hw.get('armed'):
            self._call('behavior/auto')
        else:
            self.get_logger().error('押し上げられなかったので AUTO にしない')
        self.pending_auto = None

    def _call(self, srv):
        cli = self.clients_[srv]
        if not cli.service_is_ready():
            self.get_logger().error(f'{srv} が見つからない')
            return
        self.get_logger().info(f'{srv} を呼ぶ')
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f, srv=srv: self._done(srv, f))

    def _done(self, srv, fut):
        res = fut.result()
        if res is None:
            self.get_logger().error(f'{srv}: 応答なし')
        elif res.success:  # rclpy は同じ行から重要度を変えて出すと例外になるので，行を分ける
            self.get_logger().info(f'{srv}: {res.message}')
            if srv in ('ejector/eject', 'ejector/fire'):
                self._call('behavior/ejected')  # behavior に射出済みと伝える（座布団なしで逃げないように）
        else:
            self.get_logger().warn(f'{srv}: {res.message}')

    def _tick(self):
        if time.monotonic() - self.joy_t > self.joy_timeout_s:
            if not self.lost_warned:
                self.get_logger().warn('コントローラの入力が来ない．止める')
                self.lost_warned = True
            self.out = JoyOutput()
            self.mapper.prev = []
        # L1 を押している間と，離してから 0.3 秒（0 を出して止める）だけ出す．ほかの手動の指令とぶつからないように
        now = time.monotonic()
        self._check_pending(now)
        if self.out.deadman:
            self.drive_until = now + 0.3
        if now < self.drive_until:
            tw = Twist()
            tw.linear.x, tw.angular.z = self.out.linear, self.out.angular
            self.cmd_pub.publish(tw)
        if self.out.cyl or self.cyl_sent:
            self.cyl_pub.publish(Int8(data=self.out.cyl))
            self.cyl_sent = bool(self.out.cyl)


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C・launch の終了（SIGTERM）
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
