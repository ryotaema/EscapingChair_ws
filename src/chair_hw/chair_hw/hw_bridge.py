"""ROS と Pico（chair_fw）をつなぐノード．mock_hardware と同じ名前のトピック・サービスを持つので，launch で差し替えるだけで実機になる．

  cmd_vel（Twist）        → 左右の速度指令 [mV] にして CMD_DRIVE（50 Hz）．cmd_timeout_s 来なければ 0
  safety/status           ← STATUS の ESTOP・DRIVE_POWER．STATUS が来ていないときは配信しない（behavior が EMERGENCY に入る）
  ejector/eject（Trigger） 射出の手順（eject_steps）を始める．始められたら，終わるのを待たずに成功を返す
  ejector/reload（Trigger）装填に戻す手順（reload_steps）．シリンダを端まで縮めてサーボを装填の位置へ，など
  hw/alarm_reset（Trigger）ドライバのアラーム解除（止まっているときだけ Pico が受け付ける）
  hw/status（String）      STATUS などを JSON で 5 Hz（ログ・表示用）

USB が抜けたら 1 秒ごとにつなぎ直す．値（車輪径・符号・サーボの位置・手順）は chair_bringup/config/hardware.yaml．
"""
import json
import os
import time

import rclpy
from chair_interfaces.msg import SafetyStatus
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import eject_seq
from .kinematics import DriveParams, max_speed_mps, twist_to_mv
from .mcu_link import Link, find_ports

DEFAULT_EJECT = ['servo fire', 'wait 0.3', 'cyl extend 800', 'wait_cyl 2.0']
DEFAULT_RELOAD = ['cyl retract 0', 'wait_cyl 3.0', 'servo hold']


class HwBridge(Node):
    def __init__(self):
        super().__init__('hw_bridge')
        d = self.declare_parameter
        self.port = d('port', '').value
        self.rate_hz = d('rate_hz', 50.0).value
        self.cmd_timeout_s = d('cmd_timeout_s', 0.3).value
        self.drive = DriveParams(**{f: type(v)(d(f, v).value) for f, v in vars(DriveParams()).items()})
        self.servo_hold_us = d('servo_hold_us', 0).value
        self.servo_fire_us = d('servo_fire_us', 0).value
        self.eject_lines = list(d('eject_steps', DEFAULT_EJECT).value)
        self.reload_lines = list(d('reload_steps', DEFAULT_RELOAD).value)
        self.home_on_start = d('home_on_start', False).value
        names = {'servo_hold_us': self.servo_hold_us, 'servo_fire_us': self.servo_fire_us}
        self.eject_steps = self._parse('eject_steps', self.eject_lines, names)
        self.reload_steps = self._parse('reload_steps', self.reload_lines, names)

        self.link = None
        self.next_connect = 0.0
        self.connected_once = False
        self.cmd = (0.0, 0.0)
        self.cmd_t = -1e9
        self.seq = None
        self.seq_name = ''
        self.last_flags = None
        self.clip_warned = 0.0
        self.mv = (0, 0)

        self.safety_pub = self.create_publisher(SafetyStatus, 'safety/status', 10)
        self.status_pub = self.create_publisher(String, 'hw/status', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_service(Trigger, 'ejector/eject', lambda q, r: self._start_seq('eject', self.eject_steps, r))
        self.create_service(Trigger, 'ejector/reload', lambda q, r: self._start_seq('reload', self.reload_steps, r))
        self.create_service(Trigger, 'hw/alarm_reset', self._on_alarm_reset)
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.create_timer(0.2, self._publish_status)
        self.get_logger().info(f'最高速度の見込み {max_speed_mps(self.drive):.2f} m/s（hardware.yaml の値から）')

    def _parse(self, name, lines, names):
        try:
            return eject_seq.parse(lines, names)
        except ValueError as e:
            self.get_logger().error(f'{name} が読めない: {e}．この手順は失敗を返す')
            return None

    # ---------------- 接続 ----------------
    def _connect(self):
        now = time.monotonic()
        if now < self.next_connect:
            return
        self.next_connect = now + 1.0
        port = self.port or (find_ports() or ['/dev/chair_mcu'])[0]
        if not os.path.exists(port):
            if not self.connected_once:
                self.get_logger().warn(f'{port} が無い．Pico をつなぐのを待つ', throttle_duration_sec=10.0)
            return
        try:
            self.link = Link(port)
        except OSError as e:
            self.get_logger().error(f'{port} を開けない: {e}', throttle_duration_sec=10.0)
            return
        self.link.start()
        info = self.link.get_info(0.5)
        self.get_logger().info(f'Pico とつながった: {port} {info or "（INFO の応答なし）"}')
        self.connected_once = True
        self.last_flags = None
        if self.servo_hold_us > 0:
            self.link.servo(self.servo_hold_us)  # 起動直後に装填の位置を出す（急に動かないように）
        if self.home_on_start and self.reload_steps is not None:
            self.seq, self.seq_name = eject_seq.Sequence(self.reload_steps, self.link), 'reload'

    def _alive(self):
        if self.link is not None and not self.link.alive:
            self.get_logger().error(f'Pico との通信が切れた: {self.link.error}')
            self.link.close()
            self.link = None
            self.seq = None
        return self.link is not None

    # ---------------- 入力 ----------------
    def _on_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_t = time.monotonic()

    def _status(self):
        return self.link.fresh_status() if self.link else None

    def _start_seq(self, name, steps, res):
        s = self._status()
        if steps is None:
            res.success, res.message = False, f'{name}_steps が読めない（hardware.yaml を直す）'
        elif s is None:
            res.success, res.message = False, 'Pico と通信していない'
        elif 'ESTOP' in s['state'] or 'DRIVE_POWER' not in s['state']:
            res.success, res.message = False, '非常停止中か駆動電源が入っていない'
        elif self.seq is not None:
            res.success, res.message = False, f'{self.seq_name} の手順を実行中'
        else:
            self.seq, self.seq_name = eject_seq.Sequence(steps, self.link), name
            self.seq.update(s)
            res.success, res.message = True, f'{name} を始めた'
        log = self.get_logger().warn if res.success else self.get_logger().error
        log(f'[{name}] {res.message}')
        return res

    def _on_alarm_reset(self, req, res):
        if not self._alive():
            res.success, res.message = False, 'Pico と通信していない'
        else:
            self.link.alarm_reset()
            res.success, res.message = True, '送った（4 台とも止まっているときだけ受け付ける．結果は hw/status の alarm）'
        return res

    # ---------------- 周期 ----------------
    def _tick(self):
        if not self._alive():
            self._connect()
            return
        now = time.monotonic()
        v, w = self.cmd if now - self.cmd_t <= self.cmd_timeout_s else (0.0, 0.0)
        l, r, clipped = twist_to_mv(v, w, self.drive)
        if clipped and now - self.clip_warned > 5.0:
            self.clip_warned = now
            self.get_logger().warn(f'指令 v={v:.2f} w={w:.2f} が上限 {self.drive.max_mv} mV を超えるので縮めた')
        self.mv = (l, r)
        self.link.drive(l, r, hold_s=0.2)  # このノードが固まったら 0.2 秒で 0 にする

        s = self.link.fresh_status()
        if self.seq is not None and self.seq.update(s):
            self.get_logger().info(f'[{self.seq_name}] 終わった: {" / ".join(self.seq.log)}')
            self.seq = None
        if s is None:
            return  # 配信しない → behavior は safety_lost で EMERGENCY
        if s['state'] and 'ESTOP' in s['state'] and self.seq is not None:
            self.get_logger().error(f'[{self.seq_name}] 非常停止で中断')
            self.seq = None
        msg = SafetyStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.estop_active = 'ESTOP' in s['state']
        msg.drive_power_on = 'DRIVE_POWER' in s['state']
        self.safety_pub.publish(msg)
        flags = (tuple(s['alarm']), msg.estop_active, msg.drive_power_on, 'CMD_TIMEOUT' in s['state'])
        if flags != self.last_flags:
            self.last_flags = flags
            self.get_logger().info(f"state={','.join(s['state']) or '-'} alarm={','.join(s['alarm']) or '-'}")

    def _publish_status(self):
        s = self._status()
        d = {'connected': self.link is not None, 'mv': self.mv, 'sequence': self.seq_name if self.seq else ''}
        if s:
            d.update(s)
        self.status_pub.publish(String(data=json.dumps(d)))

    def close(self):
        if self.link:
            try:
                self.link.close()
            except KeyboardInterrupt:  # Ctrl-C が 2 回来ても，止める指令はもう送ってある
                pass


def main(args=None):
    rclpy.init(args=args)
    node = HwBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()  # 出力を全部止めてから閉じる
        node.destroy_node()
        rclpy.try_shutdown()
