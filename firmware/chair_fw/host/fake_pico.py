#!/usr/bin/env python3
"""偽の Pico（PC 上で動く）．実機なしで chair_gui.py や wiring_check.py の操作を試すためのもの．

疑似端末（pty）を作り，protocol.md のとおりに STATUS を 50 Hz で返す．中身はおおまかな真似で，
通信断（200 ms）・0 待ち・方向切り替え・非常停止・アラーム・電動シリンダの時間を再現する．
モーターは「回転数 = 指令 [mV] × 0.8」に 0.5 秒の遅れで近づくとする（実物の値ではない）．

  python3 host/fake_pico.py            # 表示されたポートを chair_gui.py の「ポート」に入れる
  e + Enter: 非常停止の押す / 戻す，l / r + Enter: 走行 L / R のアラームの入 / 切，q + Enter: 終わる
"""
import os
import pty
import select
import struct
import sys
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chair_mcu as cm  # noqa: E402

TIMEOUT_S = 0.2
RPM_PER_MV = 0.8
TAU_S = 0.5


class FakePico:
    def __init__(self):
        self.t0 = time.monotonic()
        self.timeout = True
        self.wait_zero = True
        self.last_cmd = 0.0
        self.ack = 0
        self.cmd = [0, 0]
        self.brake = False
        self.rpm = [0.0, 0.0]
        self.count = [0.0, 0.0]
        self.dir = [0, 0]           # 今出している向き（+1 / -1 / 0）
        self.dir_changing = [False, False]
        self.estop = False
        self.alarm = [False, False]
        self.resetting_until = 0.0
        self.servo = 0
        self.cyl_until = 0.0
        self.cyl_dir = 0
        self.rx_errors = 0

    def handle(self, t, seq, p, now):
        if t == cm.MSG_CMD_DRIVE and len(p) == 5:
            l, r, flags = struct.unpack('<hhB', p)
            if (l, r) != tuple(self.cmd):
                print(f'drive L {l:+d} R {r:+d} mV', flush=True)
            self.cmd = [max(-4700, min(4700, l)), max(-4700, min(4700, r))]
            self.brake = bool(flags & 1)
            self.ack = seq
            self.last_cmd = now
            self.timeout = False
            if self.wait_zero and l == 0 and r == 0 and not self.estop and now >= self.resetting_until:
                self.wait_zero = False
        elif t == cm.MSG_CMD_SERVO and len(p) == 2:
            us = struct.unpack('<H', p)[0]
            self.servo = 0 if us == 0 else max(500, min(2500, us))
            print(f'servo {self.servo} us', flush=True)
        elif t == cm.MSG_CMD_CYL and len(p) in (3, 4):
            action, ms = p[0], struct.unpack('<H', p[1:3])[0]
            duty = p[3] if len(p) == 4 and 0 < p[3] <= 100 else 100
            self.cyl_dir = {0: 0, 1: 1, 2: -1}.get(action, 0)
            self.cyl_until = now + (ms / 1000 if ms else 100 / (100 * duty / 100))  # 端まで約 1 秒（duty 100）
            print(f'cyl action={action} ms={ms} duty={duty}', flush=True)
        elif t == cm.MSG_CMD_ALARM_RESET and not p:
            if all(abs(x) < 1 for x in self.rpm):
                self.resetting_until = now + 0.05
                self.wait_zero = True
                self.alarm = [False, False]
        elif t == cm.MSG_CMD_SHOOT:
            pass
        elif t == cm.MSG_GET_INFO:
            return cm.build_frame(cm.MSG_INFO, 0, bytes([1]) + b'fake'.ljust(16, b'\0'))
        else:
            self.rx_errors = min(255, self.rx_errors + 1)
        return b''

    def step(self, now, dt):
        if not self.timeout and now - self.last_cmd > TIMEOUT_S:
            self.timeout = True
            self.wait_zero = True
        hold = self.timeout or self.wait_zero or self.estop or now < self.resetting_until
        for i in range(2):
            want = 0 if hold or self.alarm[i] else self.cmd[i]
            sign = (want > 0) - (want < 0)
            if sign and self.dir[i] and sign != self.dir[i]:
                self.dir_changing[i] = abs(self.rpm[i]) > 1  # 止まるまで向きを変えない
                if not self.dir_changing[i]:
                    self.dir[i] = sign
                want = 0
            else:
                self.dir_changing[i] = False
                if sign:
                    self.dir[i] = sign
            target = want * RPM_PER_MV
            if (self.brake and not want) or self.estop or self.alarm[i]:
                self.rpm[i] = 0.0  # 瞬時停止・電源断
            else:
                self.rpm[i] += (target - self.rpm[i]) * min(1.0, dt / TAU_S)
                if abs(self.rpm[i]) < 0.5 and not target:
                    self.rpm[i] = 0.0
            self.count[i] += self.rpm[i] / 60 * cm_pulses() * dt
        if self.timeout or self.estop or now >= self.cyl_until:
            self.cyl_dir = 0

    def status(self, now):
        state = (self.estop << 0) | ((not self.estop) << 1) | (self.timeout << 2) | (self.wait_zero << 3) \
            | (any(self.dir_changing) << 4) | ((now < self.resetting_until) << 6) | ((self.cyl_dir != 0) << 7)
        alarm = self.alarm[0] | (self.alarm[1] << 1)
        p = struct.pack(cm.STATUS_FMT, int((now - self.t0) * 1000) & 0xFFFFFFFF, self.ack, state, alarm, self.rx_errors,
                        int(self.count[0]), int(self.count[1]), 0, 0,
                        int(self.rpm[0]), int(self.rpm[1]), 0, 0,
                        300 if self.estop else 24400, 24500, 7800)
        return cm.build_frame(cm.MSG_STATUS, 0, p)


def cm_pulses():
    return 30  # SPEED_PULSES_PER_REV


def main():
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)  # 誰も読んでいないときに書き込みで止まらない
    print(f'偽の Pico: {os.ttyname(slave)}', flush=True)
    print('e: 非常停止 / l, r: アラーム / q: 終わる（それぞれ Enter）', flush=True)
    fake = FakePico()
    buf = bytearray()
    last = next_status = time.monotonic()
    watch = [master, sys.stdin]
    while True:
        r, _, _ = select.select(watch, [], [], 0.002)
        now = time.monotonic()
        if master in r:
            try:
                buf += os.read(master, 4096)
            except OSError:
                pass
            while (i := buf.find(0)) >= 0:
                chunk, buf = bytes(buf[:i]), buf[i + 1:]
                if not chunk:
                    continue
                try:
                    t, seq, p = cm.parse_frame(chunk)
                except ValueError:
                    fake.rx_errors = min(255, fake.rx_errors + 1)
                    continue
                out = fake.handle(t, seq, p, now)
                if out:
                    os.write(master, out)
        if sys.stdin in r:
            line = sys.stdin.readline()
            key = line.strip().lower()
            if not line:  # 標準入力が閉じている（裏で動かしたとき）
                watch = [master]
            elif key == 'q':
                break
            elif key == 'e':
                fake.estop = not fake.estop
                if fake.estop:
                    fake.wait_zero = True
                print('非常停止: ' + ('押した' if fake.estop else '戻した'), flush=True)
            elif key in ('l', 'r'):
                i = 0 if key == 'l' else 1
                fake.alarm[i] = not fake.alarm[i]
                print(f'アラーム {key.upper()}: {fake.alarm[i]}', flush=True)
        fake.step(now, now - last)
        last = now
        if now >= next_status:
            next_status = max(next_status + 0.02, now)
            try:
                os.write(master, fake.status(now))
            except OSError:
                pass


if __name__ == '__main__':
    main()
