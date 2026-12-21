"""ROS と Pico（chair_fw）をつなぐノード．mock_hardware と同じ名前のトピック・サービスを持つので，launch で差し替えるだけで実機になる．

  cmd_vel（Twist）        → 左右の速度指令 [mV] にして CMD_DRIVE（50 Hz）．cmd_timeout_s 来なければ 0
  safety/status           ← STATUS の ESTOP・DRIVE_POWER．STATUS が来ていないときは配信しない（behavior が EMERGENCY に入る）
  ejector/eject（Trigger） 射出を始める．始められたら，終わるのを待たずに成功を返す．
                          押し上げ済みなら eject_steps だけ（すぐ投げる），そうでなければ押し上げてから投げる．
                          arm_after_eject なら，投げてリンクを戻したあと，座布団が残っていれば次の 1 枚を押し上げる
  ejector/fire（Trigger）  今の高さのまま投げる（コントローラの B．十字キーで手で高さを合わせたとき用）．
                          arm_after_eject なら，続けて次の 1 枚分だけ押し上げる
                          lower_when_empty なら，最後の 1 枚を投げたあと（eject・fire とも）押し上げずに reload_steps で 0 点まで下げる
                          （戻ってきたらすぐ座布団を入れられるように．入れたら「座布団を入れた」→ 押し上げ）
  ejector/arm（Trigger）   残りの枚数に合わせて，一番上の座布団を投げる高さまで押し上げる（cushion.py）．
                          位置が分からないときは先に 0 点まで縮める．座布団を入れたあとに呼べば，次の射出がすぐ投げるだけになる
  ejector/reload（Trigger）座布団を入れられるようにする手順（reload_steps）．リンクを戻してシリンダを 0 点まで縮める．
                          終わったら，残りの枚数を cushions_per_load にする（その枚数を入れる前提）
  manual/cyl（Int8）        手でシリンダを動かす（+1 伸ばす，-1 縮める，0 止める）．来ている間だけ動く（0.3 秒で止める）．
                          射出などの手順の実行中は効かない．動かしたらシリンダの位置は分からなくなる（次の押し上げは 0 点から）
  hw/alarm_reset（Trigger）ドライバのアラーム解除（止まっているときだけ Pico が受け付ける）
  hw/status（String）      STATUS などを JSON で 5 Hz（ログ・表示用）

USB が抜けたら 1 秒ごとにつなぎ直す．値（車輪径・符号・サーボの位置・手順）は chair_bringup/config/hardware.yaml．
"""
from collections import deque
import json
from pathlib import Path
import sys
import os
import time

import rclpy
from chair_interfaces.msg import RobotState, SafetyStatus
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Int8, String
from std_srvs.srv import Trigger

from . import eject_seq
from .cushion import DEFAULT_HEIGHTS_MS, CushionStack
from .kinematics import DriveParams, max_speed_mps, twist_to_mv
from .mcu_link import Link, find_ports

# シリンダで座布団を押し上げきってから，サーボでリンクを振って投げる（押し上げきらないと投げられない構造）
DEFAULT_EJECT = ['servo fire', 'wait 0.5', 'servo hold', 'wait 0.5']
DEFAULT_RELOAD = ['servo hold', 'wait 0.5', 'cyl retract 1500', 'wait_cyl 2.5']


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
        self.arm_after_eject = d('arm_after_eject', True).value
        self.home_on_start = d('home_on_start', False).value
        self.lower_when_empty = d('lower_when_empty', True).value
        # GUI で押し上げてから自動運転を起動したときの状態（robot.launch.py の cushion_state）．-1 = 分からない
        self.start_cushions = d('start_cushions', -1).value
        self.start_cyl_pos_ms = d('start_cyl_pos_ms', -1).value
        self.start_armed = d('start_armed', False).value
        names = {'servo_hold_us': self.servo_hold_us, 'servo_fire_us': self.servo_fire_us}
        self.names = names
        lines = {k: list(d(f'{k}_steps', v).value) for k, v in (('eject', DEFAULT_EJECT), ('reload', DEFAULT_RELOAD))}
        self.steps = {k: self._parse(f'{k}_steps', v, names) for k, v in lines.items()}  # 読めるか確かめる
        d('arm_steps', ['']).value  # GUI 用（hw_bridge は使わない．押し上げは cushion.py が組み立てる）
        self.stack = CushionStack(per_load=d('cushions_per_load', 2).value,
                                  heights_ms=list(d('cushion_heights_ms', DEFAULT_HEIGHTS_MS).value),
                                  home_lines=lines['reload'], eject_lines=lines['eject'])
        bad = self.stack.check()
        if bad:
            self.get_logger().error(f'座布団の設定がおかしい: {bad}')
        self.seq_after = (None, self.stack.count, False)  # 手順がうまく終わったときの (シリンダの位置, 残りの枚数, 押し上げ済み)

        self.drive_trace = deque(maxlen=100000)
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
        self.jog = (0, -1e9)   # manual/cyl の (向き, 受け取った時刻)
        self.jog_dir = 0       # 今 Pico に出している向き
        self.jog_sent = 0.0
        self.cyl_jog_duty = d('cyl_jog_duty', 100).value

        self.safety_pub = self.create_publisher(SafetyStatus, 'safety/status', 10)
        self.status_pub = self.create_publisher(String, 'hw/status', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        # 比較用の受信記録のみ．手動指令を直接モーターに送らない．
        self.create_subscription(Twist, 'manual/cmd_vel', self._trace_manual, 10)
        self.create_subscription(RobotState, 'behavior/state', self._trace_state, 10)
        self.create_subscription(Int8, 'manual/cyl', lambda m: setattr(self, 'jog', (m.data, time.monotonic())), 10)
        self.create_service(Trigger, 'ejector/eject', lambda q, r: self._start_seq(self._eject_parts(), r))
        self.create_service(Trigger, 'ejector/fire', lambda q, r: self._start_seq(self._fire_parts(), r))
        self.create_service(Trigger, 'ejector/arm', lambda q, r: self._start_seq(('arm',), r))
        self.create_service(Trigger, 'ejector/reload', lambda q, r: self._start_seq(('reload',), r))
        self.create_service(Trigger, 'hw/alarm_reset', self._on_alarm_reset)
        # 安全信号の送信周期をシステム時刻の補正から切り離す。
        self._control_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / self.rate_hz, self._tick, clock=self._control_clock)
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
        self.link.drive_trace = self.drive_trace
        self.link.on_status = self._trace_status
        self.link.start()
        info = self.link.get_info(0.5)
        self.get_logger().info(f'Pico とつながった: {port} {info or "（INFO の応答なし）"}')
        first = not self.connected_once
        self.connected_once = True
        self.last_flags = None
        self.stack.pos_ms, self.stack.ready = None, False  # つながる前のシリンダの位置は分からない
        kept, self.kept_stack = getattr(self, 'kept_stack', None), None
        if not first and kept:
            self.stack.pos_ms, self.stack.ready = kept
            self.get_logger().warn(f'つなぎ直した．切れたときシリンダは止まっていたので位置はそのまま（{self.stack.pos_ms} ms，'
                                   f'押し上げ {"済み" if self.stack.armed else "まだ"}）')
        if first and self.start_cyl_pos_ms >= 0:
            # GUI から引き継ぐ（GUI が切ってから ROS がつなぐまで，シリンダは動いていない）
            if self.start_cushions >= 0:
                self.stack.count = self.start_cushions
            self.stack.pos_ms, self.stack.ready = self.start_cyl_pos_ms, self.start_armed
            self.get_logger().info(f'GUI から引き継いだ: 座布団 残り {self.stack.count} 枚，シリンダ {self.stack.pos_ms} ms，'
                                   f'押し上げ {"済み" if self.stack.armed else "まだ"}')
        if self.servo_hold_us > 0:
            self.link.servo(self.servo_hold_us)  # 起動直後に装填の位置を出す（急に動かないように）
        if self.home_on_start and self.steps['reload'] is not None:
            self._begin(('reload',))

    def _alive(self):
        if self.link is not None and not self.link.alive:
            self.get_logger().error(f'Pico との通信が切れた: {self.link.error}')
            # 手順も手での操作もしていなければ，シリンダは止まっていたので位置はそのまま（つなぎ直したら戻す）
            idle = self.seq is None and not self.jog_dir
            self.kept_stack = (self.stack.pos_ms, self.stack.ready) if idle and self.stack.pos_ms is not None else None
            self.link.close()
            self.link = None
            self._end('通信が切れた')
        return self.link is not None

    # ---------------- 入力 ----------------
    def _on_cmd(self, msg: Twist):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_t = time.monotonic()
        self.drive_trace.append((self.cmd_t, 'cmd_vel', *self.cmd))

    def _trace_manual(self, msg):
        self.drive_trace.append((time.monotonic(), 'manual', msg.linear.x, msg.angular.z))

    def _trace_state(self, msg):
        self.drive_trace.append((time.monotonic(), 'state', msg.state, msg.cushions))

    def _trace_status(self, stamp, status):
        self.drive_trace.append((stamp, 'status', status))

    def _status(self):
        return self.link.fresh_status() if self.link else None

    def _after_eject(self):
        """投げたあと：最後の 1 枚なら 0 点まで下げる（座布団を入れられるように），残っていれば次の 1 枚を押し上げる"""
        if self.lower_when_empty and self.stack.count <= 1 and self.steps['reload'] is not None:
            return ('reload',)
        return ('arm',) if self.arm_after_eject else ()

    def _fire_parts(self):
        """コントローラの B：今の高さのまま投げ，残っていれば次の 1 枚を押し上げる"""
        return ('eject',) + self._after_eject()

    def _eject_parts(self):
        parts = ('eject',) if self.stack.armed else ('arm', 'eject')
        return parts + self._after_eject()

    def _begin(self, parts):
        lines, pos, n, ready = self.stack.plan(parts)
        self.seq_name = '+'.join(parts)
        self.seq = eject_seq.Sequence(eject_seq.parse(lines, self.names), self.link)
        self.seq_after = (pos, n, ready)
        # 枚数は始めた時点で減らす（behavior も射出を始めた時点で数える）．位置は終わるまで当てにしない
        self.stack.count, self.stack.pos_ms, self.stack.ready = n, None, False
        self.get_logger().info(f'[{self.seq_name}] {" / ".join(lines) or "（することなし）"}')

    def _end(self, failed=''):
        """手順が終わった・止めたとき．うまく終わったときだけシリンダの位置が分かる"""
        if self.seq is None:
            return
        if failed:
            self.get_logger().error(f'[{self.seq_name}] 失敗: {failed}（済み: {" / ".join(self.seq.log) or "-"}）')
        else:
            self.stack.pos_ms, self.stack.count, self.stack.ready = self.seq_after
            if self.seq_name.endswith('reload'):
                note = '0 点まで下げた．座布団を入れて「座布団を入れた」，そのあと押し上げる'
            else:
                note = f'座布団 残り {self.stack.count} 枚，押し上げ {"済み" if self.stack.armed else "まだ"}'
            self.get_logger().info(f'[{self.seq_name}] 終わった: {" / ".join(self.seq.log)}（{note}）')
        self.seq = None

    def _start_seq(self, parts, res):
        s = self._status()
        name = '+'.join(parts)
        bad = [p for p in parts if p in self.steps and self.steps[p] is None]
        if 'arm' in parts and self.steps['reload'] is None:
            bad.append('reload')  # 押し上げは 0 点に縮めるのに reload_steps を使う
        if bad:
            res.success, res.message = False, f'{bad[0]}_steps が読めない（hardware.yaml を直す）'
        elif s is None:
            res.success, res.message = False, 'Pico と通信していない'
        elif 'ESTOP' in s['state'] or 'DRIVE_POWER' not in s['state']:
            res.success, res.message = False, '非常停止中か駆動電源が入っていない'
        elif self.seq is not None:
            res.success, res.message = False, f'{self.seq_name} の手順を実行中'
        else:
            self._begin(parts)
            self.seq.update(s)
            res.success, res.message = True, f'{name} を始めた'
        # rclpy は同じ行から重要度を変えて出すと例外になるので，行を分ける
        if res.success:
            self.get_logger().warn(f'[{name}] {res.message}')
        else:
            self.get_logger().error(f'[{name}] {res.message}')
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
        self.drive_trace.append((now, 'target_mv', l, r, now - self.cmd_t > self.cmd_timeout_s))
        self._jog_cyl(now)

        s = self.link.fresh_status()
        if self.seq is not None and self.seq.update(s):
            self._end(self.seq.failed)
        if s is None:
            return  # 配信しない → behavior は safety_lost で EMERGENCY
        if 'ESTOP' in s['state'] and self.seq is not None:
            self._end('非常停止で中断')
        msg = SafetyStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.estop_active = 'ESTOP' in s['state']
        msg.drive_power_on = 'DRIVE_POWER' in s['state']
        self.safety_pub.publish(msg)
        flags = (tuple(s['alarm']), msg.estop_active, msg.drive_power_on, 'CMD_TIMEOUT' in s['state'])
        if flags != self.last_flags:
            self.last_flags = flags
            self.get_logger().info(f"state={','.join(s['state']) or '-'} alarm={','.join(s['alarm']) or '-'}")

    def _jog_cyl(self, now):
        """manual/cyl が来ている間，250 ms ずつの指令を 0.1 秒ごとに出し直す（来なくなれば Pico の側でも止まる）"""
        d, t = self.jog
        d = max(-1, min(1, d)) if now - t <= 0.3 and self.seq is None else 0
        if d:
            if d != self.jog_dir or now - self.jog_sent >= 0.1:
                self.link.cyl('extend' if d > 0 else 'retract', 250, self.cyl_jog_duty)
                self.jog_sent = now
                self.stack.pos_ms, self.stack.ready = None, False
        elif self.jog_dir and self.seq is None:
            self.link.cyl('stop', 0, 100)
        self.jog_dir = d

    def _publish_status(self):
        s = self._status()
        d = {'connected': self.link is not None, 'mv': self.mv, 'sequence': self.seq_name if self.seq else '',
             'armed': self.stack.armed, 'cushions': self.stack.count, 'cyl_pos_ms': self.stack.pos_ms}
        if s:
            d.update(s)
        self.status_pub.publish(String(data=json.dumps(d)))

    def _save_drive_trace(self):
        if not self.drive_trace:
            return
        # 停止処理が終わった後にだけ保存．各行は単調時計（秒），種類，値の順．
        folder = Path(os.getenv('ROS_LOG_DIR') or Path(os.getenv('ROS_HOME') or '~/.ros') / 'log').expanduser()
        path = folder / f'drive_{os.getpid()}_{time.time_ns()}.jsonl'
        try:
            folder.mkdir(parents=True, exist_ok=True)
            with path.open('x') as f:
                for row in self.drive_trace.copy():
                    f.write(json.dumps(row, separators=(',', ':')) + '\n')
            print(f'走行記録: {path}', flush=True)
        except (OSError, TypeError, ValueError) as exc:
            print(f'走行記録の保存失敗: {exc}', file=sys.stderr)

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
        node._save_drive_trace()
        node.destroy_node()
        rclpy.try_shutdown()
