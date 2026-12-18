"""Pico との通信を裏のスレッドで回す（wiring_check.py と chair_gui.py で共通）．

CMD_DRIVE を 50 Hz，CMD_SHOOT を 1 Hz で送り続け，最新の STATUS を持つ．
送るのを止めると 200 ms で Pico が止まる（protocol.md の通信断）．
drive() に hold_s を渡すと，その時間内に次の drive() が来なければ 0 を送る．
呼ぶ側（GUI や ROS のノード）が固まっても，このスレッドが古い指令を送り続けないようにするため．
"""
import collections
import glob
import os
import struct
import threading
import time

try:  # hw_bridge（chair_hw パッケージの中）から
    from . import chair_mcu as cm
except ImportError:  # host/ のツールから
    import chair_mcu as cm


def find_ports():
    """Pico らしいポートの候補（/dev/chair_mcu を先に）"""
    ports = [p for p in ['/dev/chair_mcu'] if os.path.exists(p)]
    return ports + sorted(glob.glob('/dev/ttyACM*'))


class Link(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.port = port
        self.mcu = cm.Mcu(port)
        self.lock = threading.Lock()
        self.l = self.r = 0
        self.brake = False
        self.drive_deadline = None
        self.shoot_mode = 0
        self.heartbeat = True
        self.status = None
        self.status_t = 0.0
        self.info = None
        self.logs = []
        self.running = True
        self.error = None            # 通信が切れたときの理由（USB を抜いたなど）
        self.drive_trace = None  # hw_bridge の記録用 deque．通信中はファイルに書かない
        self.on_status = None        # STATUS を受けるたびに呼ぶ（記録用．通信のスレッドから呼ばれる）
        self._stamps = collections.deque(maxlen=100)

    def run(self):
        next_drive = next_shoot = time.monotonic()
        try:
            while self.running:
                now = time.monotonic()
                with self.lock:
                    if self.heartbeat and now >= next_drive:
                        expired = self.drive_deadline is not None and now > self.drive_deadline
                        if expired:
                            self.l = self.r = 0  # 呼ぶ側から指令が来なくなった
                        self.mcu.drive(self.l, self.r, self.brake)
                        if self.drive_trace is not None:
                            self.drive_trace.append((time.monotonic(), 'tx_mv', self.l, self.r, expired))
                        next_drive = now + 0.02
                    if self.heartbeat and now >= next_shoot:
                        self.mcu.shoot(self.shoot_mode)
                        next_shoot = now + 1.0
                for f in self.mcu.poll(0.005):
                    t, _, p = f
                    if t == cm.MSG_STATUS and len(p) == struct.calcsize(cm.STATUS_FMT):
                        self.status = cm.decode_status(p)
                        self.status_t = time.monotonic()
                        self._stamps.append(self.status_t)
                        if self.on_status:
                            self.on_status(self.status_t, self.status)
                    elif t == cm.MSG_INFO:
                        self.info = cm.describe(f)
                    elif t == cm.MSG_LOG:
                        self.logs.append(cm.describe(f))
        except OSError as e:
            self.error = str(e)
            self.running = False

    @property
    def alive(self):
        return self.running and self.error is None

    def status_hz(self):
        """直近 1 秒に届いた STATUS の数"""
        now = time.monotonic()
        return sum(1 for t in self._stamps if now - t <= 1.0)

    # ---- 指令 ----
    def drive(self, l, r, brake=False, hold_s=None):
        with self.lock:
            self.l, self.r, self.brake = int(l), int(r), brake
            self.drive_deadline = None if hold_s is None else time.monotonic() + hold_s

    def shoot(self, mode):
        with self.lock:
            self.shoot_mode = mode
            self.mcu.shoot(mode)

    def servo(self, us):
        with self.lock:
            self.mcu.servo(int(us))

    def cyl(self, action, ms=0, duty=100):
        with self.lock:
            self.mcu.cyl(action, int(ms), int(duty))

    def alarm_reset(self):
        with self.lock:
            self.mcu.send(cm.MSG_CMD_ALARM_RESET)

    def set_heartbeat(self, on, l=0, r=0):
        """False にすると CMD_DRIVE を止める（通信断の試験用）．戻すときは指令を l, r（既定 0）にする"""
        with self.lock:
            self.heartbeat = on
            if on:
                self.l, self.r, self.brake = int(l), int(r), False

    def request_info(self):
        self.info = None
        with self.lock:
            self.mcu.send(cm.MSG_GET_INFO)

    def get_info(self, timeout=1.0):
        self.request_info()
        end = time.monotonic() + timeout
        while self.info is None and time.monotonic() < end:
            time.sleep(0.02)
        return self.info

    def fresh_status(self, max_age=0.3):
        if self.status is None or time.monotonic() - self.status_t > max_age:
            return None
        return self.status

    def safe_stop(self):
        """出力を全部止める（終わるとき・Ctrl-C のとき）"""
        try:
            with self.lock:  # 送信のスレッドを待たずに，その場で書く
                self.l = self.r = 0
                self.drive_deadline = None
                self.mcu.drive(0, 0)
                self.mcu.shoot(0)
                self.mcu.cyl('stop')
                self.mcu.servo(0)
        except OSError:
            pass

    def close(self):
        if self.error is None:
            self.safe_stop()
        self.running = False
        if self.is_alive():
            self.join(timeout=0.5)
        try:
            self.mcu.close()
        except OSError:
            pass
