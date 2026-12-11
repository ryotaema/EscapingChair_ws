#!/usr/bin/env python3
"""Pico（chair_fw）と話す PC 側のツール．仕様は firmware/chair_fw/protocol.md．

ベンチ試験用の CLI と，hw_bridge から使うフレームの符号化・復号を兼ねる．
pyserial は使わない（termios で直接開く）．

例:
  python3 chair_mcu.py info
  python3 chair_mcu.py monitor
  python3 chair_mcu.py drive 500 500 --secs 3       # 左右 500 mV を 3 秒
  python3 chair_mcu.py shoot 1 --secs 5
  python3 chair_mcu.py servo 1500
  python3 chair_mcu.py cyl extend --ms 300          # 電動シリンダを 300 ms 伸ばす（約 30 mm）
  python3 chair_mcu.py cyl extend --ms 600 --duty 50  # 半分くらいの速さで 600 ms
  python3 chair_mcu.py cyl retract                  # 端まで縮める（端で自動で止まる）
  python3 chair_mcu.py reset
"""
import argparse
import os
import select
import struct
import sys
import termios
import time
import tty

MSG_CMD_DRIVE = 0x01
MSG_CMD_SHOOT = 0x02
MSG_CMD_SERVO = 0x03
MSG_CMD_ALARM_RESET = 0x04
MSG_CMD_CYL = 0x05
MSG_GET_INFO = 0x10
MSG_STATUS = 0x81
MSG_LOG = 0x8F
MSG_INFO = 0x90

STATE_BITS = ['ESTOP', 'DRIVE_POWER', 'CMD_TIMEOUT', 'WAIT_ZERO', 'DIR_CHANGING', 'PZ',
              'ALARM_RESETTING', 'CYL_MOVING']
CYL_ACTIONS = {'stop': 0, 'extend': 1, 'retract': 2}
MOTORS = ['DRV_L', 'DRV_R', 'SHT_A', 'SHT_B']
STATUS_FMT = '<IBBBB4i4h3H'  # 38 バイト
# 基板の DRV_L（J5・J6・J10）が右の車輪，DRV_R（J7・J8・J12）が左の車輪を回している（12/10 に確認）．
# 配線のときは背もたれの側を前として左右を決めていたため．今は座面の前（カメラの向き）を前とし，左右は座る人から見る．
# True のあいだ，PC 側の「L / R」は実際の車輪の左右にする（指令の左右，STATUS の回転数・パルス・アラームを入れ替える）．
# GUI・hw_bridge・CSV の記録の L / R は実際の車輪．ファームと基板の DRV_L / DRV_R は基板の名前のまま．
# 配線を左右つなぎ直したら False にし，sign_l / sign_r も見直す
SWAP_LR = True


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_i, code = 0, 1
    for b in data:
        if b == 0:
            out[code_i] = code
            code_i, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_i] = code
                code_i, code = len(out), 1
                out.append(0)
    out[code_i] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > len(data):
            raise ValueError('bad COBS')
        out += data[i:i + code - 1]
        i += code - 1
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def build_frame(msg_type: int, seq: int, payload: bytes = b'') -> bytes:
    raw = bytes([msg_type, seq & 0xFF]) + payload
    raw += struct.pack('<H', crc16_ccitt(raw))
    return cobs_encode(raw) + b'\x00'


def parse_frame(encoded: bytes):
    """区切りを除いた 1 フレーム → (type, seq, payload)．壊れていれば ValueError．"""
    raw = cobs_decode(encoded)
    if len(raw) < 4:
        raise ValueError('short frame')
    if crc16_ccitt(raw[:-2]) != struct.unpack('<H', raw[-2:])[0]:
        raise ValueError('bad CRC')
    return raw[0], raw[1], raw[2:-2]


def _swap(a):
    return [a[1], a[0]] + list(a[2:]) if SWAP_LR else list(a)


def decode_status(p: bytes) -> dict:
    v = struct.unpack(STATUS_FMT, p)
    alarm = v[3]
    if SWAP_LR:
        alarm = (alarm & ~3) | (alarm & 1) << 1 | (alarm >> 1 & 1)
    return {
        't_ms': v[0], 'ack_seq': v[1],
        'state': [n for i, n in enumerate(STATE_BITS) if v[2] >> i & 1],
        'alarm': [n for i, n in enumerate(MOTORS) if alarm >> i & 1],
        'rx_errors': v[4],
        'count': _swap(v[5:9]), 'rpm': _swap(v[9:13]),
        'v_drv_sw_mv': v[13], 'v_drv_bat_mv': v[14], 'v_ctrl_mv': v[15],
    }


class Mcu:
    def __init__(self, port: str):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[4] = attrs[5] = termios.B115200  # USB CDC なので値は使われない（1200 にすると BOOTSEL に入るので避ける）
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.seq = 0
        self.buf = bytearray()
        self.bad_frames = 0

    def close(self):
        os.close(self.fd)

    def send(self, msg_type: int, payload: bytes = b''):
        data = build_frame(msg_type, self.seq, payload)
        # USB の送り口が一瞬いっぱいのとき（EAGAIN）は，書けるようになるまで少し待つ．
        # 待たずに例外にすると通信が切れた扱いになる（12/11 の通しで，つなぎ直してシリンダの位置が分からなくなった）
        end = time.monotonic() + 0.1
        while data:
            try:
                n = os.write(self.fd, data)
                data = data[n:]
            except BlockingIOError:
                left = end - time.monotonic()
                if left <= 0:
                    raise
                select.select([], [self.fd], [], left)
        self.seq = (self.seq + 1) & 0xFF

    def drive(self, l_mv: int, r_mv: int, brake: bool = False):
        """l_mv，r_mv は実際の左右の車輪（SWAP_LR を見る）"""
        if SWAP_LR:
            l_mv, r_mv = r_mv, l_mv
        self.send(MSG_CMD_DRIVE, struct.pack('<hhB', l_mv, r_mv, 1 if brake else 0))

    def shoot(self, mode: int):
        self.send(MSG_CMD_SHOOT, bytes([mode]))

    def servo(self, pulse_us: int):
        self.send(MSG_CMD_SERVO, struct.pack('<H', pulse_us))

    def cyl(self, action: str, ms: int = 0, duty: int = 100):
        """action: stop / extend / retract．ms: 動かす時間（0 = 次の指令まで）．duty: 速さ [%]"""
        self.send(MSG_CMD_CYL, struct.pack('<BHB', CYL_ACTIONS[action], ms, max(0, min(100, duty))))

    def poll(self, timeout: float = 0.0):
        """届いたフレームを [(type, seq, payload)] で返す．"""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            try:
                self.buf += os.read(self.fd, 4096)
            except BlockingIOError:
                pass
        frames = []
        while True:
            i = self.buf.find(0)
            if i < 0:
                break
            chunk, self.buf = bytes(self.buf[:i]), self.buf[i + 1:]
            if not chunk:
                continue
            try:
                frames.append(parse_frame(chunk))
            except ValueError:
                self.bad_frames += 1
        return frames


def describe(frame) -> str:
    t, _, p = frame
    if t == MSG_STATUS and len(p) == struct.calcsize(STATUS_FMT):
        s = decode_status(p)
        return (f"t={s['t_ms']/1000:8.2f}s state={','.join(s['state']) or '-'} "
                f"alarm={','.join(s['alarm']) or '-'} rpm={s['rpm']} count={s['count']} "
                f"V(sw/bat/ctrl)={s['v_drv_sw_mv']/1000:.1f}/{s['v_drv_bat_mv']/1000:.1f}/"
                f"{s['v_ctrl_mv']/1000:.2f} rxerr={s['rx_errors']}")
    if t == MSG_INFO:
        return f'INFO proto={p[0]} fw={p[1:].rstrip(bytes([0])).decode(errors="replace")}'
    if t == MSG_LOG:
        return f'LOG[{p[0]}] {p[1:].decode(errors="replace")}'
    return f'type=0x{t:02x} len={len(p)}'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/chair_mcu' if os.path.exists('/dev/chair_mcu') else '/dev/ttyACM0')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('info')
    m = sub.add_parser('monitor', help='STATUS を表示（0 の CMD_DRIVE を送り続ける）')
    m.add_argument('--hz', type=float, default=5.0, help='表示の頻度')
    d = sub.add_parser('drive')
    d.add_argument('l_mv', type=int)
    d.add_argument('r_mv', type=int)
    d.add_argument('--secs', type=float, default=2.0)
    d.add_argument('--brake', action='store_true', help='終わりを瞬時停止にする')
    s = sub.add_parser('shoot')
    s.add_argument('mode', type=int, choices=[0, 1, 2], help='0=減速停止 1=運転 2=瞬時停止')
    s.add_argument('--secs', type=float, default=3.0)
    v = sub.add_parser('servo')
    v.add_argument('pulse_us', type=int)
    c = sub.add_parser('cyl', help='電動シリンダ（約 100 mm/s．伸ばす量は時間で決める）')
    c.add_argument('action', choices=list(CYL_ACTIONS))
    c.add_argument('--ms', type=int, default=0, help='動かす時間 [ms]（0 = 端まで）')
    c.add_argument('--duty', type=int, default=100, help='速さ [%%]（PWM．遅くしすぎると止まる）')
    sub.add_parser('reset', help='アラーム解除（4 台とも止まっているときだけ）')
    a = ap.parse_args()

    mcu = Mcu(a.port)
    try:
        if a.cmd == 'info':
            mcu.send(MSG_GET_INFO)
            end = time.time() + 1.0
            while time.time() < end:
                for f in mcu.poll(0.1):
                    if f[0] in (MSG_INFO, MSG_LOG):
                        print(describe(f))
            return

        # CMD_DRIVE は 50 Hz で送り続ける（止めると 200 ms で Pico が止める）
        plan = []  # (終わる時刻, l, r)
        t0 = time.time()
        if a.cmd == 'drive':
            plan = [(t0 + 0.1, 0, 0), (t0 + 0.1 + a.secs, a.l_mv, a.r_mv), (t0 + 0.4 + a.secs, 0, 0)]
        elif a.cmd == 'shoot':
            plan = [(t0 + a.secs, 0, 0)]
            mcu.shoot(a.mode)
        elif a.cmd == 'servo':
            plan = [(t0 + 0.5, 0, 0)]
            mcu.servo(a.pulse_us)
        elif a.cmd == 'cyl':
            # 端まで（ms = 0）のときは 100 mm を動ききる時間（約 1 秒）に余裕を見て待つ
            full = 2.0 * 100 / max(a.duty, 10)  # 端まで（100 mm）を動ききる時間の見込み
            plan = [(t0 + 0.1, 0, 0), (t0 + 0.4 + (a.ms / 1000 if a.ms else full), 0, 0)]
            sent_cyl = False
        elif a.cmd == 'reset':
            plan = [(t0 + 0.3, 0, 0)]
            mcu.send(MSG_CMD_ALARM_RESET)
        elif a.cmd == 'monitor':
            plan = [(float('inf'), 0, 0)]

        next_send = next_print = t0
        last_shoot = t0
        while plan:
            now = time.time()
            if now >= plan[0][0]:
                plan.pop(0)
                continue
            _, l, r = plan[0]
            if now >= next_send:
                brake = a.cmd == 'drive' and a.brake and len(plan) == 1
                mcu.drive(l, r, brake)
                next_send += 0.02
                if a.cmd == 'shoot' and now - last_shoot >= 1.0:  # 1 Hz で送り直す
                    mcu.shoot(a.mode)
                    last_shoot = now
                if a.cmd == 'cyl' and not sent_cyl and len(plan) == 1:  # CMD_DRIVE が流れてから 1 回だけ送る（送り直すと時間を測り直してしまう）
                    mcu.cyl(a.action, a.ms, a.duty)
                    sent_cyl = True
            for f in mcu.poll(max(0.0, next_send - time.time())):
                if f[0] == MSG_STATUS:
                    if time.time() >= next_print:
                        print(describe(f))
                        next_print = time.time() + (1.0 / a.hz if a.cmd == 'monitor' else 0.2)
                else:
                    print(describe(f))
        if a.cmd == 'shoot':
            mcu.shoot(0)
        mcu.drive(0, 0)
    except KeyboardInterrupt:
        mcu.drive(0, 0)
        mcu.shoot(0)
        mcu.cyl('stop')
    finally:
        if mcu.bad_frames:
            print(f'壊れたフレーム: {mcu.bad_frames}', file=sys.stderr)
        mcu.close()


if __name__ == '__main__':
    main()
