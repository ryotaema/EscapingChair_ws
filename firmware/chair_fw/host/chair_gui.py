#!/usr/bin/env python3
"""Pico（chair_fw）の動作テスト用 GUI．仕様は protocol.md．

  python3 host/chair_gui.py                    # /dev/chair_mcu か /dev/ttyACM* を選んで「接続」
  python3 host/chair_gui.py --port /dev/pts/5  # 偽の Pico（host/fake_pico.py）で操作を試す

できること:
  - STATUS の表示（状態のビット，アラーム，電圧，回転数，パルス数，受信の頻度）と回転数のグラフ
  - 走行: 押している間だけ動くボタン（矢印キーでも可），左右のスライダーで決めた時間だけ出す
  - サーボのパルス幅，電動シリンダの伸び縮み（推定位置つき），アラーム解除
  - サーボの装填・射出の位置，射出の手順，前進の符号，指令と回転数の関係を決めて hardware.yaml（hw_bridge の設定）に保存
  - 自動テスト: 通信・非常停止・通信断・各モーター・サーボ・シリンダを順に試し，bench_results/ に記録する
  - 自動運転: robot.launch.py を起動して AUTO を始める・止める（裏方は auto_run.py）
  - カメラ: カメラと認識だけを起動し（走らない），距離・腰の高さと座る兆候の条件を見る（裏方は cam_check.py）
  - 音声: voice_node を起動し，ボタンやコントローラ（十字キー右 / 左，RB＋十字キーで手で出すセリフ）でしゃべらせる（裏方は voice_check.py）
  - STATUS を CSV に記録（加減速の時間を測って sim に入れる用）
全停止は Esc かスペース，または左下の赤いボタン．ウィンドウを閉じたときも出力を全部止める．
Pico は CMD_DRIVE が 200 ms 来ないと止まるので，この GUI が裏で 50 Hz の指令を送り続けている．
"""
import argparse
import base64
import collections
import csv
import datetime
import io
import json
import re
import os
import queue
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import messagebox, ttk

from PIL import Image, ImageTk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chair_mcu as cm  # noqa: E402
import eject_seq  # noqa: E402
import pad as padlib  # noqa: E402
import voice_lines  # noqa: E402
from cushion import CushionStack  # noqa: E402
from mcu_link import Link, find_ports  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RESULT_DIR = os.path.normpath(os.path.join(HERE, '..', 'bench_results'))
HW_YAML = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'src', 'chair_bringup', 'config', 'hardware.yaml'))
WS_SETUP = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'install', 'setup.bash'))
AUTO_MODES = {'カメラで人を認識': 'camera', '筋書き: 座ろうとして尻もち': 'sit_failed', '筋書き: フェイント': 'feint'}
TEST_MV_MIN = 500      # 自動テストの指令の下限 [mV]．ドライバは 100 r/min（約 160 mV）より遅くは回らないので，余裕を見る
BAG_DIR = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'bags'))  # カメラの確認の記録（perception_replay で判定し直せる）
POSTURES = ['不明', '立つ', 'しゃがむ', '座る', '床に座る']   # PersonState.POSTURE_*
INTENTS = ['-', '近づく', 'SIT_SIGN']                        # PersonState.INTENT_*
FACINGS = {'?': '不明', 'FRONT': '正面', 'BACK': '後ろ', 'SIDE': '横'}  # chair_perception の classify.FACING_NAMES
VOICE_KINDS = (('ボタン用（画像を見て煽る）', 9), ('ボタン用（決まったセリフ）', 10), ('逃げ切った（画像を見て煽る）', 4), ('尻もち（画像を見て煽る）', 2), ('座られた', 3), ('フェイント', 1), ('時々', 0),
               ('あいさつ', 5), ('お別れ', 6), ('お礼', 7), ('自己紹介', 8), ('準備できた', 11))
AUTO_KILL_S = 10.0     # 自動運転の裏方がこれより長く終わらなければ強制終了
HW_CUSHION = ['cushions_per_load']
HW_HEIGHTS = 'cushion_heights_ms'   # 残り 1 枚, 2 枚, … の高さ（枚数ごとの欄．HW_KEYS とは別に読み書きする）
CUSHION_MAX = 4
HW_KEYS = ['servo_hold_us', 'servo_fire_us', 'mv_per_motor_rpm', 'mv_offset', 'wheel_radius_m', 'tread_m',
           'pulley_ratio', 'gear_ratio', 'max_mv'] + HW_CUSHION
HW_FLOAT = {'mv_per_motor_rpm', 'mv_offset', 'wheel_radius_m', 'tread_m', 'pulley_ratio', 'gear_ratio'}
CONFIG_PATH = os.path.expanduser('~/.config/chair_gui.json')
TICK_MS = 50
CYL_MM_PER_S = 100.0   # 電動シリンダの速さ（duty 100%．protocol.md の約 100 mm/s）
CYL_STROKE_MM = 100.0  # 推定位置の上限の目安
CYL_HOME_MS = 8000     # 「端まで縮める（0 点）」で縮める時間．全ストローク（約 5.6 秒，12/10 に測った）より長く．端で止まってから時間が来ると 0 点にする
RAMP_REF_MV = 3300     # 加速・減速の時間の基準（この指令の差を何秒で変えるか）
CYL_MS_MAX = 10000     # シリンダのタブの「時間」の上限（ファームは 65535 ms まで受け付ける）

DEFAULTS = {
    'port': '',
    'limit_mv': 1000,      # 走行の指令の上限（安全のため．0〜4700）
    'jog_mv': 500,
    'acc_s': 0.0,          # 走行タブの加速の時間（0 → RAMP_REF_MV にかける秒．0 = ソフトでは変えない）
    'dec_s': 0.0,          # 減速の時間（RAMP_REF_MV → 0）
    'sign_l': 1,           # 前進のときの左右の符号（取り付けの向き．段 7 で決める）
    'sign_r': -1,
    'hold_s': 3.0,
    'test_mv': 500,        # 自動テストの走行の指令．TEST_MV_MIN より下げない
    'cyl_ms': 500,
    'cyl_duty': 100,
    'cam_rotate': -90,     # カメラの画像を時計回りに回す角度．ジグで縦長に付けているので -90（反時計回り）
    'auto_voice': False,   # 自動運転でしゃべる（voice:=true）
}

STATE_COLORS = {  # 立っているときの色
    'ESTOP': '#e53935', 'DRIVE_POWER': '#43a047', 'CMD_TIMEOUT': '#fb8c00', 'WAIT_ZERO': '#fdd835',
    'DIR_CHANGING': '#1e88e5', 'PZ': '#8e24aa', 'ALARM_RESETTING': '#fb8c00', 'CYL_MOVING': '#1e88e5',
}
STATE_HELP = {
    'ESTOP': '非常停止', 'DRIVE_POWER': '駆動電源あり', 'CMD_TIMEOUT': '通信断', 'WAIT_ZERO': '0 待ち',
    'DIR_CHANGING': '向き切り替え中', 'PZ': '人感センサ', 'ALARM_RESETTING': 'アラーム解除中', 'CYL_MOVING': 'シリンダ動作中',
}
OFF_COLOR = '#d0d0d0'


def load_config():
    cfg = dict(DEFAULTS)
    try:
        with open(CONFIG_PATH) as f:
            cfg.update({k: v for k, v in json.load(f).items() if k in DEFAULTS})
    except (OSError, ValueError):
        pass
    cfg['test_mv'] = max(TEST_MV_MIN, min(4700, int(cfg['test_mv'])))  # 前に保存した小さすぎる値を直す
    return cfg


def save_config(cfg):
    try:
        os.makedirs(os.path.dirname(CONFIG_PATH), exist_ok=True)
        with open(CONFIG_PATH, 'w') as f:
            json.dump(cfg, f, indent=1)
    except OSError:
        pass


_YAML_LINE = re.compile(r'^(\s+)(\w+):[ \t]*(.*?)([ \t]*#.*)?$')


def read_hw_yaml(path=None):
    """hardware.yaml の「名前: 値」を dict で返す（値は JSON として読む．読めなければ文字列）"""
    out = {}
    with open(path or HW_YAML) as f:
        for line in f:
            m = _YAML_LINE.match(line.rstrip('\n'))
            if m and m.group(3):
                try:
                    out[m.group(2)] = json.loads(m.group(3))
                except ValueError:
                    out[m.group(2)] = m.group(3)
    return out


def write_hw_yaml(values, path=None):
    """values の名前の行だけ値を書き換える（コメント・順番はそのまま）．無い名前は返す"""
    path = path or HW_YAML
    with open(path) as f:
        lines = f.read().split('\n')
    left = dict(values)
    for i, line in enumerate(lines):
        m = _YAML_LINE.match(line)
        if m and m.group(2) in left:
            v = json.dumps(left.pop(m.group(2)), ensure_ascii=False)
            comment = m.group(4) or ''
            head = f'{m.group(1)}{m.group(2)}: {v}'
            if comment:
                text = comment.lstrip(' \t')
                head += ' ' * max(1, len(line) - len(text) - len(head)) + text  # コメントの # の位置を揃える
            lines[i] = head
    with open(path, 'w') as f:
        f.write('\n'.join(lines))
    return list(left)


def clamp(v, lim):
    return max(-lim, min(lim, int(v)))


# ======================================================================
# 自動テスト．各テストはジェネレータで，次のものを yield する:
#   ('wait', 秒)                  … 待つ（その間も表示と送信は続く）
#   ('until', 条件, 最大秒)        … 条件(status) が真になるまで待つ．結果の status（来なければ None）が返る
#   ('ok', 文)                    … 文を出して「次へ」を待つ（人が準備する）
#   ('ask', 文, 期待)             … はい / いいえ / 飛ばす を待ち，True / False / None が返る
# 走行の指令は t.drive(l, r, brake) で出す（テスト中は手動の操作より優先）．
# ======================================================================
class TestCtx:
    def __init__(self, app):
        self.app = app
        self.link = app.link
        self.mv = app.cfg['test_mv']

    def drive(self, l, r, brake=False):
        self.app.test_cmd = (l, r, brake)

    def status(self):
        return self.link.fresh_status()

    def rec(self, item, expect, result, ok):
        self.app.record(item, expect, result, ok)

    def fwd(self, which, v):
        """which の車輪を「前進」の向きに v [mV]（負なら後退）．which: 0 = L，1 = R，2 = 両方"""
        sl, sr = self.app.cfg['sign_l'], self.app.cfg['sign_r']
        return (sl * v if which in (0, 2) else 0, sr * v if which in (1, 2) else 0)


def fmt_status(s):
    if s is None:
        return 'STATUS なし'
    return (f"state={','.join(s['state']) or '-'} alarm={','.join(s['alarm']) or '-'} rpm={s['rpm'][:2]} "
            f"V={s['v_drv_sw_mv'] / 1000:.1f}/{s['v_drv_bat_mv'] / 1000:.1f}/{s['v_ctrl_mv'] / 1000:.2f}")


def test_comm(t):
    """通信：INFO，STATUS の頻度，受信エラー"""
    t.link.request_info()
    yield ('wait', 0.5)
    info = t.link.info
    t.rec('INFO の応答', 'proto=1', info or '応答なし', bool(info and 'proto=1' in info))
    yield ('wait', 1.0)
    hz = t.link.status_hz()
    t.rec('STATUS の頻度', '45 Hz 以上（50 Hz）', f'{hz} Hz', hz >= 45)
    s0 = t.status()
    yield ('wait', 2.0)
    s1 = t.status()
    if s0 and s1:
        d = s1['rx_errors'] - s0['rx_errors']
        t.rec('Pico が捨てたフレーム（2 秒）', '増えない', f'{s0["rx_errors"]} → {s1["rx_errors"]}', d == 0)
        t.rec('アラーム', 'なし（ドライバの電源を入れているとき）', ','.join(s1['alarm']) or 'なし', not s1['alarm'])
        t.rec('電圧 sw / bat / ctrl', '記録', f"{s1['v_drv_sw_mv'] / 1000:.2f} / {s1['v_drv_bat_mv'] / 1000:.2f} / "
              f"{s1['v_ctrl_mv'] / 1000:.2f} V", None)
    else:
        t.rec('STATUS', '来る', '来ない', False)


def test_estop(t):
    """非常停止ボタン：押すと ESTOP，戻すと DRIVE_POWER"""
    t.drive(0, 0)
    yield ('ok', '非常停止ボタンを押してから「次へ」')
    s = yield ('until', lambda s: 'ESTOP' in s['state'], 3.0)
    t.rec('ボタンを押す', 'ESTOP が立つ', fmt_status(s), bool(s) and 'ESTOP' in s['state'])
    yield ('ok', 'ボタンを回して戻してから「次へ」')
    s = yield ('until', lambda s: 'DRIVE_POWER' in s['state'] and 'ESTOP' not in s['state'], 3.0)
    t.rec('ボタンを戻す', 'DRIVE_POWER が立ち，ESTOP が消える', fmt_status(s),
          bool(s) and 'DRIVE_POWER' in s['state'] and 'ESTOP' not in s['state'])


def _spin(t, which, l, r, secs, brake=False):
    """l, r を secs 秒出し，rpm の記録 [(経過秒, rpm)] を返す"""
    t.drive(l, r, brake)
    t0 = time.monotonic()
    log = []
    while time.monotonic() - t0 < secs:
        s = t.status()
        if s:
            log.append((time.monotonic() - t0, s['rpm'][which]))
        yield ('wait', 0.02)
    return log


def _reach(log, frac):
    """rpm が最後の値の frac に初めて届いた時刻"""
    if not log:
        return None
    final = sum(r for _, r in log[-10:]) / len(log[-10:])
    if abs(final) < 1:
        return None
    for ts, r in log:
        if r / final >= frac:
            return ts
    return None


def _stop_time(log):
    for ts, r in log:
        if r == 0:
            return ts
    return None


def test_motor(t, which):
    name = cm.MOTORS[which]
    yield ('ok', f'{name} を回します．車輪を床から浮かせ，周りに手を出さないで「次へ」（{t.mv} mV）')
    t.drive(0, 0)
    yield ('wait', 0.3)
    s = t.status()
    if s is None or name in s['alarm']:
        t.rec(f'{name} のアラーム', 'なし', fmt_status(s), False)
        return
    for sign, label in ((1, '前進'), (-1, '後退')):
        l, r = t.fwd(which, sign * t.mv)
        log = yield from _spin(t, which, l, r, 3.0)
        cmd = l if which == 0 else r
        final = sum(v for _, v in log[-10:]) / max(1, len(log[-10:]))
        ok = abs(final) > 0 and (final > 0) == (cmd > 0)
        t90 = _reach(log, 0.9)
        t.rec(f'{name} {label}（{cmd:+d} mV）', '回る．rpm の符号が指令と同じ',
              f'rpm {final:+.0f}，90% まで {t90:.2f} s' if t90 else f'rpm {final:+.0f}', ok)
        t.drive(0, 0)
        log = yield from _spin(t, which, 0, 0, 4.0)
        ts = _stop_time(log)
        t.rec(f'{name} {label} の減速停止', '止まる（加減速のつまみで決まる）', f'{ts:.2f} s で 0' if ts else '4 秒で止まらない', ts is not None)
        if sign == 1:
            a = yield ('ask', f'{name} は「前進」の向きに回りましたか（逆なら設定の符号を変える）', '前進の向き')
            t.rec(f'{name} の前進の向き', '前進の向き', {True: 'はい', False: 'いいえ（符号が逆）', None: '飛ばした'}[a], a)
    # 瞬時停止
    l, r = t.fwd(which, t.mv)
    yield from _spin(t, which, l, r, 2.0)
    log = yield from _spin(t, which, 0, 0, 2.0, brake=True)
    t.drive(0, 0)
    ts = _stop_time(log)
    t.rec(f'{name} の瞬時停止（BRAKE）', '減速停止より速く止まる', f'{ts:.2f} s で 0' if ts else '止まらない', ts is not None)
    # 向きの切り替え
    yield from _spin(t, which, l, r, 2.0)
    seen = False
    t.drive(-l, -r)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        s = t.status()
        seen |= bool(s) and 'DIR_CHANGING' in s['state']
        if s and seen and (s['rpm'][which] > 0) == ((-l - r) > 0) and s['rpm'][which] != 0:
            break
        yield ('wait', 0.02)
    s = t.status()
    t.rec(f'{name} の向きの切り替え（止まってから逆へ）', 'DIR_CHANGING が立ち，逆に回る', fmt_status(s), seen and bool(s) and s['rpm'][which] != 0)
    t.drive(0, 0)
    yield ('until', lambda s: s['rpm'][which] == 0, 4.0)
    s = t.status()
    t.rec(f'{name} の rpm の最大と V sw', '記録（V sw は 26.4 V 以下）', fmt_status(s), None)


def test_motor_l(t):
    """走行 L：前進・後退・減速停止・瞬時停止・向きの切り替え"""
    yield from test_motor(t, 0)


def test_motor_r(t):
    """走行 R：前進・後退・減速停止・瞬時停止・向きの切り替え"""
    yield from test_motor(t, 1)


def test_both(t):
    """2 台いっしょに：前進・後退・その場旋回（目で見る）"""
    yield ('ok', f'左右を {t.mv} mV で回します．車輪を浮かせて「次へ」')
    for label, (l, r) in (('前進', t.fwd(2, t.mv)), ('後退', t.fwd(2, -t.mv)),
                          ('左旋回', (-t.fwd(0, t.mv)[0], t.fwd(1, t.mv)[1])),
                          ('右旋回', (t.fwd(0, t.mv)[0], -t.fwd(1, t.mv)[1]))):
        yield from _spin(t, 0, l, r, 2.5)
        s = t.status()
        t.drive(0, 0)
        a = yield ('ask', f'{label}（L {l:+d}，R {r:+d} mV）の向きに両輪が回りましたか', label)
        t.rec(f'{label}の向き', label, fmt_status(s), a)
        yield ('until', lambda s: s['rpm'][0] == 0 and s['rpm'][1] == 0, 4.0)


def test_comm_loss(t):
    """通信断：回している最中に CMD_DRIVE を止めると止まり，0 を送るまで回り出さない"""
    yield ('ok', f'左右を {t.mv} mV で回してから指令を止めます．車輪を浮かせて「次へ」')
    l, r = t.fwd(2, t.mv)
    yield from _spin(t, 0, l, r, 2.0)
    t.link.set_heartbeat(False)
    s = yield ('until', lambda s: 'CMD_TIMEOUT' in s['state'], 1.0)
    t.rec('CMD_DRIVE を止める', '200 ms ほどで CMD_TIMEOUT', fmt_status(s), bool(s) and 'CMD_TIMEOUT' in s['state'])
    s = yield ('until', lambda s: s['rpm'][0] == 0 and s['rpm'][1] == 0, 4.0)
    t.drive(l, r)
    t.link.set_heartbeat(True, l, r)  # 0 を挟まずに指令を戻す
    t.rec('通信断のあと', '減速して止まる', fmt_status(s), bool(s) and s['rpm'][:2] == [0, 0])
    yield ('wait', 1.0)
    s = t.status()
    t.rec('通信が戻って指令が 0 でない', 'WAIT_ZERO で回り出さない', fmt_status(s),
          bool(s) and 'WAIT_ZERO' in s['state'] and s['rpm'][:2] == [0, 0])
    t.drive(0, 0)
    yield ('wait', 0.3)
    yield from _spin(t, 0, l, r, 1.5)
    s = t.status()
    t.rec('0 を送ってから指令', '回り出す', fmt_status(s), bool(s) and any(s['rpm'][:2]))
    t.drive(0, 0)
    yield ('until', lambda s: s['rpm'][0] == 0 and s['rpm'][1] == 0, 4.0)


def test_estop_running(t):
    """回している最中の非常停止：止まり，戻しても 0 を送るまで回らない"""
    yield ('ok', f'左右を {t.mv} mV で回します．回り出したら非常停止ボタンを押してください．車輪を浮かせて「次へ」')
    t.drive(*t.fwd(2, t.mv))
    s = yield ('until', lambda s: 'ESTOP' in s['state'], 15.0)
    t.rec('回している最中にボタン', 'ESTOP', fmt_status(s), bool(s) and 'ESTOP' in s['state'])
    s = yield ('until', lambda s: s['rpm'][0] == 0 and s['rpm'][1] == 0, 4.0)
    t.rec('ボタンのあと', '止まる', fmt_status(s), bool(s) and s['rpm'][:2] == [0, 0])
    yield ('ok', '指令は出したままです．ボタンを戻して「次へ」')
    yield ('wait', 1.0)
    s = t.status()
    t.rec('ボタンを戻す（指令はそのまま）', 'WAIT_ZERO で回り出さない', fmt_status(s),
          bool(s) and 'WAIT_ZERO' in s['state'] and s['rpm'][:2] == [0, 0])
    t.drive(0, 0)
    yield ('wait', 0.5)


def test_servo(t):
    """サーボ：1500 → 1000 → 2000 → 1500 → 力を抜く"""
    yield ('ok', 'サーボを動かします（270° 回る）．ホーンが機構に当たらないようにして「次へ」')
    for us in (1500, 1000, 2000, 1500):
        t.app.send_servo(us)
        yield ('wait', 1.2)
    a = yield ('ask', '1500 → 1000 → 2000 → 1500 と滑らかに動きましたか（うなり・振動なし）', '動いた')
    t.rec('サーボ 1000〜2000 µs', '滑らかに動く', {True: 'はい', False: 'いいえ', None: '飛ばした'}[a], a)
    t.app.send_servo(0)
    yield ('wait', 0.5)
    a = yield ('ask', 'パルスを止めました．手で回すと力が抜けていますか', '力が抜ける')
    t.rec('サーボ 0（パルスを止める）', '力が抜ける', {True: 'はい', False: 'いいえ', None: '飛ばした'}[a], a)


def test_cyl(t):
    """電動シリンダ：端まで縮める → 500 ms 伸ばす → 500 ms 縮める"""
    yield ('ok', 'シリンダを動かします．何にも当たらないようにして「次へ」')
    t.app.send_cyl('retract', 0)
    s = yield ('until', lambda s: 'CYL_MOVING' in s['state'], 1.0)
    t.rec('縮める（端まで）', 'CYL_MOVING が立つ', fmt_status(s), bool(s) and 'CYL_MOVING' in s['state'])
    yield ('until', lambda s: 'CYL_MOVING' not in s['state'], 3.0)
    a = yield ('ask', '端まで縮んで止まりましたか', '止まった')
    t.rec('端まで縮める', '縮んで端で止まる', {True: 'はい', False: 'いいえ', None: '飛ばした'}[a], a)
    if a:
        t.app.cyl_pos, t.app.cyl_zeroed = 0.0, True
    for action, label in (('extend', '伸ばす'), ('retract', '縮める')):
        t.app.send_cyl(action, 500)
        t0 = time.monotonic()
        yield ('until', lambda s: 'CYL_MOVING' in s['state'], 0.5)
        s = yield ('until', lambda s: 'CYL_MOVING' not in s['state'], 2.0)
        dt = time.monotonic() - t0
        a = yield ('ask', f'500 ms {label}ました．約 5 cm {label}て止まりましたか（向きが逆なら J14 の線を入れ替える）', '約 5 cm')
        t.rec(f'{label} 500 ms', '約 5 cm 動いて止まる', f'{dt:.2f} s で CYL_MOVING が消えた／' +
              {True: 'はい', False: 'いいえ', None: '飛ばした'}[a], a)


def test_calib(t):
    """指令と回転数：左右を前進の向きに 4 段で回し，mv = 傾き × rpm ＋ 切片 を求める（hw_bridge の校正）"""
    lim = int(t.app.cfg['limit_mv'])
    levels = [int(lim * k) for k in (0.25, 0.5, 0.75, 1.0)]
    yield ('ok', f'左右を {levels} mV の順に 3 秒ずつ回します（指令の上限まで）．車輪を浮かせて「次へ」')
    pts = []  # (mv, rpm)
    for mv in levels:
        l, r = t.fwd(2, mv)
        log_l, log_r = [], []
        t0 = time.monotonic()
        t.drive(l, r)
        while time.monotonic() - t0 < 3.0:
            s = t.status()
            if s and time.monotonic() - t0 > 2.2:  # 加速が終わってから
                log_l.append(abs(s['rpm'][0]))
                log_r.append(abs(s['rpm'][1]))
            yield ('wait', 0.02)
        for name, lg in (('DRV_L', log_l), ('DRV_R', log_r)):
            rpm = sum(lg) / len(lg) if lg else 0.0
            pts.append((mv, rpm))
            t.rec(f'{name} {mv} mV', '回る', f'{rpm:.0f} rpm', rpm > 0)
    t.drive(0, 0)
    yield ('until', lambda s: s['rpm'][0] == 0 and s['rpm'][1] == 0, 5.0)
    pts = [p for p in pts if p[1] > 0]
    if len(pts) < 3:
        t.rec('指令と回転数の傾き', '求まる', '回らない段が多い', False)
        return
    n = len(pts)
    mx = sum(p[1] for p in pts) / n
    my = sum(p[0] for p in pts) / n
    sxx = sum((p[1] - mx) ** 2 for p in pts)
    a = sum((p[1] - mx) * (p[0] - my) for p in pts) / sxx if sxx else 0.0
    b = my - a * mx
    worst = max(abs(p[0] - (a * p[1] + b)) for p in pts)
    t.rec('指令と回転数（mv = 傾き × rpm ＋ 切片）', '直線に乗る（外れ 50 mV 以下）',
          f'傾き {a:.3f} mV/rpm，切片 {b:.0f} mV，最大の外れ {worst:.0f} mV', worst <= 50)
    if a > 0:
        t.app.hw_vars['mv_per_motor_rpm'].set(f'{a:.3f}')
        t.app.hw_vars['mv_offset'].set(f'{max(0.0, b):.1f}')
        t.app.logline('「設定・射出」タブに傾きと切片を入れた．よければ「hardware.yaml に保存」')


TESTS = [
    ('通信', test_comm, False),
    ('非常停止ボタン', test_estop, False),
    ('走行 L', test_motor_l, True),
    ('走行 R', test_motor_r, True),
    ('2 台いっしょに', test_both, True),
    ('通信断で止まる', test_comm_loss, True),
    ('回している最中の非常停止', test_estop_running, True),
    ('サーボ', test_servo, False),
    ('電動シリンダ', test_cyl, False),
    ('指令と回転数（校正）', test_calib, True),
]


def port_users(port):
    """port を開いているほかのプロセスの名前（2 つが同時に Pico に指令を送らないように）"""
    real = os.path.realpath(port)
    out = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            if any(os.path.realpath(f'/proc/{pid}/fd/{fd}') == real for fd in os.listdir(f'/proc/{pid}/fd')):
                with open(f'/proc/{pid}/cmdline') as f:
                    cmd = f.read().replace(chr(0), ' ').strip()
                if 'fake_pico.py' not in cmd:  # 偽の Pico は自分でポートを開いている
                    out.append(f'{pid}: {cmd}')
        except OSError:
            pass
    return out


class AutoRun:
    """auto_run.py（robot.launch.py の見張り役）を動かす．GUI が落ちると標準入力が閉じて，向こうが止まる"""

    def __init__(self, args, script='auto_run.py'):
        self.proc = subprocess.Popen(
            ['bash', '-c', 'source "$1" && shift && exec python3 -u "$@"', 'bash', WS_SETUP,
             os.path.join(HERE, script)] + args,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
        os.set_blocking(self.proc.stdin.fileno(), False)
        self.q = queue.Queue()
        self.stop_t = None
        self.state = None
        self.state_t = 0.0
        self.hw = None
        self.hw_t = 0.0
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for raw in self.proc.stdout:
            line = raw.decode(errors='replace').rstrip()
            try:
                d = json.loads(line)
                if not isinstance(d, dict):
                    raise ValueError
            except ValueError:
                d = {'k': 'log', 'text': line}
            self.q.put(d)

    @property
    def alive(self):
        return self.proc.poll() is None

    def send(self, cmd):
        try:
            os.write(self.proc.stdin.fileno(), (cmd + '\n').encode())
        except (OSError, ValueError):
            pass

    def stop(self):
        if self.stop_t is None:
            self.stop_t = time.monotonic()
            self.send('stop')

    def kill(self):
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


# ======================================================================
class App:
    def __init__(self, root, port):
        self.root = root
        self.cfg = load_config()
        if port:
            self.cfg['port'] = port
        self.link = None
        self.jog = None            # (l, r)：押している間だけ
        self.ramp = [0.0, 0.0]     # 加速・減速をかけた今の指令 [mV]
        self.pad = padlib.Pad()    # コントローラ（pad.py）
        self.pad_block = False     # 全停止のあと，LB を一度離すまでコントローラで走らない
        self.pad_cyl = 0           # コントローラでシリンダを動かしている向き
        self.pad_cyl_sent = 0.0
        self.auto_drive_until = 0.0  # 自動運転の MANUAL で，LB を離してから 0 を送り続ける時刻
        self.jog_release_id = None
        self.hold_until = 0.0      # スライダーの出力を出す期限
        self.brake_until = 0.0    # 瞬時停止（BRAKE）を出す期限
        self.test_cmd = None       # テスト中の走行指令 (l, r, brake)
        self.test_gen = None
        self.test_wait = None      # ('time', 期限) / ('until', 条件, 期限) / ('answer',)
        self.test_send = None
        self.test_queue = []
        self.results = []
        self.result_path = None
        self.csv_file = None
        self.csv_writer = None
        self.cyl_pos = 0.0
        self.cyl_ms_total = 0.0    # 0 点から伸ばした時間の合計（速さ 100% に換算．画面の 50 ms ごとに数えるので ±50 ms くらいずれる）
        self.cyl_zeroed = False
        self.cyl_dir = 0
        self.cyl_duty = 100
        self.cyl_sent_t = 0.0
        self.cyl_homing = False
        self.servo_sent = None
        self.servo_last_send = 0.0
        self.hist = collections.deque(maxlen=int(10_000 / TICK_MS))  # 10 秒
        self.log_seen = 0
        self.seq = None            # 実行中の射出・装填の手順
        self.seq_name = ''
        self.stack = CushionStack()  # 座布団の残りの枚数・シリンダの位置（cushion.py．hw_bridge と同じ組み立て方）
        self.stack_after = None      # 座布団の手順がうまく終わったときの (位置, 枚数, 押し上げ済み)
        self.auto = None           # 自動運転中の AutoRun
        self.auto_pending = None   # 押し上げ終わったら送る指令（'auto'）
        self.auto_pending_t = 0.0
        self.cam = None            # カメラの確認中の AutoRun（cam_check.py）
        self.cam_cfg = None
        self.cam_det = None
        self.cam_det_t = 0.0
        self.voice = None          # 音声の確認中の AutoRun（voice_check.py）
        self.hw_vars = {}
        self.last_tick = time.monotonic()

        self._fonts()
        root.title('chair_fw 動作テスト')
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        self._build()
        for key in ('<Escape>', '<space>'):
            root.bind_all(key, lambda e: self.stop_all())
        for key, d in (('Up', 'fwd'), ('Down', 'back'), ('Left', 'left'), ('Right', 'right')):
            root.bind(f'<KeyPress-{key}>', lambda e, d=d: self.key_jog(d))
            root.bind(f'<KeyRelease-{key}>', lambda e: self.key_jog_release())
        root.bind('<FocusOut>', lambda e: self.jog_stop())
        self.refresh_ports()
        if self.cfg['port']:
            self.port_var.set(self.cfg['port'])
        root.after(TICK_MS, self.tick)

    # ---------------- 画面 ----------------
    def _fonts(self):
        fams = set(tkfont.families())
        fam = next((f for f in ('Noto Sans CJK JP', 'Noto Sans JP', 'IPAexGothic', 'TakaoPGothic') if f in fams), None)
        for name in ('TkDefaultFont', 'TkTextFont', 'TkMenuFont', 'TkHeadingFont'):
            f = tkfont.nametofont(name)
            if fam:
                f.configure(family=fam)
            f.configure(size=10)
        self.big = tkfont.Font(family=fam or 'TkDefaultFont', size=18, weight='bold')
        self.mono = tkfont.Font(family='monospace', size=10)

    def _build(self):
        r = self.root
        top = ttk.Frame(r, padding=4)
        top.pack(fill='x')
        ttk.Label(top, text='ポート').pack(side='left')
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=18)
        self.port_box.pack(side='left', padx=2)
        ttk.Button(top, text='再検索', command=self.refresh_ports, takefocus=0).pack(side='left')
        self.conn_btn = ttk.Button(top, text='接続', command=self.toggle_connect, takefocus=0)
        self.conn_btn.pack(side='left', padx=4)
        self.conn_label = tk.Label(top, text='未接続', bg=OFF_COLOR, padx=6)
        self.conn_label.pack(side='left', padx=4)
        self.info_label = ttk.Label(top, text='')
        self.info_label.pack(side='left', padx=8)
        self.csv_btn = ttk.Button(top, text='CSV 記録開始', command=self.toggle_csv, takefocus=0)
        self.csv_btn.pack(side='right')

        body = ttk.Frame(r, padding=4)
        body.pack(fill='both', expand=True)
        left = ttk.Frame(body)
        left.pack(side='left', fill='y')
        self._build_status(left)
        tk.Button(left, text='全停止（Esc / Space）', font=self.big, bg='#e53935', fg='white',
                  activebackground='#b71c1c', command=self.stop_all, takefocus=0, height=2).pack(fill='x', pady=8)

        right = ttk.Frame(body)
        right.pack(side='left', fill='both', expand=True, padx=(8, 0))
        nb = ttk.Notebook(right, takefocus=0)
        nb.pack(fill='both', expand=True)
        for title, fn in (('走行', self._build_drive), ('サーボ', self._build_servo), ('シリンダ', self._build_cyl),
                          ('自動テスト', self._build_tests), ('設定・射出', self._build_hw),
                          ('自動運転', self._build_auto), ('カメラ', self._build_cam), ('音声', self._build_voice),
                          ('ログ', self._build_log)):
            f = ttk.Frame(nb, padding=8)
            nb.add(f, text=title)
            fn(f)
        self.graph = tk.Canvas(right, height=170, bg='white', highlightthickness=0)
        self.graph.pack(fill='x', pady=(6, 0))

    def _build_status(self, f):
        box = ttk.LabelFrame(f, text='状態（STATUS）', padding=6)
        box.pack(fill='x')
        self.lamps = {}
        for i, name in enumerate(cm.STATE_BITS):
            lb = tk.Label(box, text=f'{name}\n{STATE_HELP[name]}', bg=OFF_COLOR, width=17, relief='groove')
            lb.grid(row=i // 2, column=i % 2, padx=1, pady=1, sticky='ew')
            self.lamps[name] = lb
        row = len(cm.STATE_BITS) // 2
        for j, name in enumerate(cm.MOTORS[:2]):
            lb = tk.Label(box, text=f'ALARM {name}', bg=OFF_COLOR, width=17, relief='groove')
            lb.grid(row=row, column=j, padx=1, pady=1, sticky='ew')
            self.lamps['ALM_' + name] = lb
        vals = ttk.LabelFrame(f, text='値', padding=6)
        vals.pack(fill='x', pady=(6, 0))
        self.vals = {}
        for i, (key, label) in enumerate((
                ('v_sw', 'V 駆動（リレー後）'), ('v_bat', 'V 駆動（リレー前）'), ('v_ctrl', 'V 制御 LiPo'),
                ('rpm', 'rpm  L / R'), ('count', 'パルス  L / R'), ('cmd', '送っている指令 mV'),
                ('hz', 'STATUS の頻度'), ('rxerr', 'Pico が捨てたフレーム'), ('t', 'Pico の時刻'))):
            ttk.Label(vals, text=label).grid(row=i, column=0, sticky='w')
            v = ttk.Label(vals, text='-', font=self.mono, width=16, anchor='e')
            v.grid(row=i, column=1, sticky='e')
            self.vals[key] = v
        ttk.Button(f, text='アラーム解除（止まっているときだけ）', command=self.alarm_reset, takefocus=0).pack(fill='x', pady=(6, 0))

    def _spin(self, parent, key, lo, hi, inc, width=7, cast=int):
        var = tk.StringVar(value=str(self.cfg[key]))

        def changed(*_):
            try:
                v = cast(var.get())
            except ValueError:
                return
            self.cfg[key] = max(lo, min(hi, v))
        var.trace_add('write', changed)
        return ttk.Spinbox(parent, from_=lo, to=hi, increment=inc, textvariable=var, width=width)

    def _build_drive(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        ttk.Label(top, text='指令の上限 [mV]').pack(side='left')
        self._spin(top, 'limit_mv', 0, 4700, 100).pack(side='left', padx=(2, 12))
        ttk.Label(top, text='前進の符号  L').pack(side='left')
        self.sign_l = tk.IntVar(value=self.cfg['sign_l'])
        self.sign_r = tk.IntVar(value=self.cfg['sign_r'])
        for var, key in ((self.sign_l, 'sign_l'),):
            for v in (1, -1):
                ttk.Radiobutton(top, text=f'{v:+d}', value=v, variable=var, takefocus=0,
                                command=lambda var=var, key=key: self.cfg.__setitem__(key, var.get())).pack(side='left')
        ttk.Label(top, text='  R').pack(side='left')
        for v in (1, -1):
            ttk.Radiobutton(top, text=f'{v:+d}', value=v, variable=self.sign_r, takefocus=0,
                            command=lambda: self.cfg.__setitem__('sign_r', self.sign_r.get())).pack(side='left')
        ttk.Label(f, text='＋ = CW（ドライバの向き）．前進で CW か CCW かは取り付けで決まるので，自動テストの「走行 L / R」で確かめて合わせる．',
                  foreground='#555').pack(anchor='w', pady=(2, 0))
        acc = ttk.Frame(f)
        acc.pack(fill='x', pady=(4, 0))
        ttk.Label(acc, text='加速 [s]').pack(side='left')
        self._spin(acc, 'acc_s', 0.0, 10.0, 0.1, cast=float).pack(side='left', padx=(2, 12))
        ttk.Label(acc, text='減速 [s]').pack(side='left')
        self._spin(acc, 'dec_s', 0.0, 10.0, 0.1, cast=float).pack(side='left', padx=2)
        ttk.Label(f, text=f'加速・減速: 指令を 0 ↔ {RAMP_REF_MV} mV 変えるのにかける秒（このタブで手で動かすときだけ．自動テスト・自動運転には効かない）．\n'
                  '0 = ソフトでは変えない．ドライバの加速・減速のつまみより速くはならないので，つまみは短くしておく．'
                  '全停止・瞬時停止はすぐ止まる．\n'
                  '左右とも 3300 mV を超えると高速（つまみの速さ）に切り替わるので，そこから先はドライバのつまみの加速になる．',
                  foreground='#555').pack(anchor='w', pady=(2, 8))

        pf = ttk.Frame(f)
        pf.pack(fill='x', pady=(0, 6))
        self.pad_label = ttk.Label(pf, text='', font=self.big)
        self.pad_label.pack(side='left')
        ttk.Label(pf, text='  LB＋左スティック上下 前後，右スティック左右 旋回（ふつうは「速さ」，LT を引くと「指令の上限」まで）．'
                  '十字キー上下 シリンダ，B 射出（今の高さのまま投げ，次の 1 枚分だけ押し上げる）．'
                  '十字キー右 / 左 しゃべる，RB＋十字キー 上 あいさつ・下 お別れ・右 お礼・左 自己紹介（「音声」タブで起動しているとき）',
                  foreground='#555', wraplength=560, justify='left').pack(side='left')

        jog = ttk.LabelFrame(f, text='押している間だけ動く（矢印キーでも可）', padding=8)
        jog.pack(fill='x')
        sp = ttk.Frame(jog)
        sp.grid(row=0, column=3, rowspan=3, padx=16)
        ttk.Label(sp, text='速さ [mV]').pack()
        self._spin(sp, 'jog_mv', 0, 4700, 100).pack()
        for (rr, cc, text, d) in ((0, 1, '▲ 前進', 'fwd'), (1, 0, '◀ 左旋回', 'left'), (1, 2, '右旋回 ▶', 'right'),
                                  (2, 1, '▼ 後退', 'back')):
            b = tk.Button(jog, text=text, width=10, height=2, takefocus=0)
            b.grid(row=rr, column=cc, padx=2, pady=2)
            b.bind('<ButtonPress-1>', lambda e, d=d: self.jog_start(d))
            b.bind('<ButtonRelease-1>', lambda e: self.jog_stop())
        b = tk.Button(jog, text='瞬時停止', width=10, height=2, takefocus=0, command=self.brake_stop)
        b.grid(row=1, column=1, padx=2, pady=2)

        sl = ttk.LabelFrame(f, text='左右を別々に（「出す」を押してから決めた秒数だけ）', padding=8)
        sl.pack(fill='x', pady=(8, 0))
        self.sl_l = tk.IntVar(value=0)
        self.sl_r = tk.IntVar(value=0)
        self.same = tk.BooleanVar(value=False)
        for i, (lab, var) in enumerate((('L [mV]', self.sl_l), ('R [mV]', self.sl_r))):
            ttk.Label(sl, text=lab).grid(row=i, column=0)
            sc = tk.Scale(sl, from_=-4700, to=4700, resolution=50, orient='horizontal', variable=var, length=420,
                          takefocus=0, command=lambda _v, i=i: self.slider_moved(i))
            sc.grid(row=i, column=1, sticky='ew')
        btns = ttk.Frame(sl)
        btns.grid(row=2, column=0, columnspan=2, sticky='w', pady=(4, 0))
        ttk.Checkbutton(btns, text='R を L と同じ値に', variable=self.same, takefocus=0).pack(side='left')
        ttk.Label(btns, text='  秒数').pack(side='left')
        self._spin(btns, 'hold_s', 0.5, 30, 0.5, cast=float).pack(side='left', padx=2)
        self.hold_btn = ttk.Button(btns, text='出す', command=self.hold_start, takefocus=0)
        self.hold_btn.pack(side='left', padx=6)
        ttk.Button(btns, text='0 に戻す', command=lambda: (self.sl_l.set(0), self.sl_r.set(0)), takefocus=0).pack(side='left')
        self.hold_label = ttk.Label(btns, text='')
        self.hold_label.pack(side='left', padx=8)
        ttk.Label(f, text='上限を超える値は上限で切る．左右とも 3300 mV を超えると，値によらずドライバのつまみの速さで走る（配線したとき）．', foreground='#555').pack(anchor='w', pady=(4, 0))

    def _build_servo(self, f):
        self.servo_var = tk.IntVar(value=1500)
        self.servo_live = tk.BooleanVar(value=False)
        tk.Scale(f, from_=500, to=2500, resolution=10, orient='horizontal', variable=self.servo_var, length=520,
                 label='パルス幅 [µs]（RDS51160SG：500〜2500 で約 270°）', takefocus=0,
                 command=lambda _v: self.servo_moved()).pack(fill='x')
        row = ttk.Frame(f)
        row.pack(fill='x', pady=6)
        ttk.Button(row, text='送る', command=lambda: self.send_servo(self.servo_var.get()), takefocus=0).pack(side='left')
        ttk.Checkbutton(row, text='動かしながら送る', variable=self.servo_live, takefocus=0).pack(side='left', padx=8)
        for us in (1000, 1500, 2000):
            ttk.Button(row, text=f'{us}', width=6, takefocus=0,
                       command=lambda us=us: (self.servo_var.set(us), self.send_servo(us))).pack(side='left', padx=2)
        ttk.Button(row, text='力を抜く（0）', command=lambda: self.send_servo(0), takefocus=0).pack(side='left', padx=8)
        self.servo_label = ttk.Label(f, text='送ったパルス幅: -')
        self.servo_label.pack(anchor='w')
        pos = ttk.LabelFrame(f, text='射出機構の位置を決める（「設定・射出」タブに入る．保存はそちらで）', padding=6)
        pos.pack(fill='x', pady=(8, 0))
        for i, (key, label) in enumerate((('servo_hold_us', '装填の位置'), ('servo_fire_us', '射出の位置'))):
            ttk.Label(pos, text=label).grid(row=i, column=0, sticky='w')
            ttk.Button(pos, text='今の値にする', takefocus=0,
                       command=lambda key=key: self.hw_vars[key].set(str(self.servo_var.get()))).grid(row=i, column=1, padx=4)
            ttk.Button(pos, text='そこへ動かす', takefocus=0,
                       command=lambda key=key: self._servo_to(key)).grid(row=i, column=2, padx=4)
            ttk.Label(pos, textvariable=self._hw_var(key)).grid(row=i, column=3, padx=8)
        ttk.Label(f, text='最初は機構からホーンを外すか，当たらない位置で試す．全停止でもパルスは止める（力が抜ける）．',
                  foreground='#555').pack(anchor='w', pady=(8, 0))

    def _hw_var(self, key):
        if key not in self.hw_vars:
            self.hw_vars[key] = tk.StringVar(value='')
        return self.hw_vars[key]

    def _servo_to(self, key):
        try:
            us = int(float(self.hw_vars[key].get()))
        except ValueError:
            us = 0
        if not 500 <= us <= 2500:
            messagebox.showwarning('位置が決まっていない', f'{key} が 500〜2500 µs ではありません')
            return
        self.servo_var.set(us)
        self.send_servo(us)

    def _build_hw(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        ttk.Label(top, text=f'hw_bridge の設定: {os.path.relpath(HW_YAML, os.getcwd())}', foreground='#555').pack(side='left')
        ttk.Button(top, text='hardware.yaml に保存', command=self.save_hw, takefocus=0).pack(side='right')
        ttk.Button(top, text='読み直す', command=self.load_hw, takefocus=0).pack(side='right', padx=4)
        grid = ttk.Frame(f)
        grid.pack(fill='x', pady=6)
        labels = {'servo_hold_us': 'サーボ 装填の位置 [µs]', 'servo_fire_us': 'サーボ 射出の位置 [µs]',
                  'mv_per_motor_rpm': '傾き [mV/rpm]', 'mv_offset': '切片 [mV]', 'wheel_radius_m': '車輪の半径 [m]',
                  'tread_m': 'トレッド [m]', 'pulley_ratio': 'プーリ比', 'gear_ratio': 'ギヤ比', 'max_mv': '指令の上限 [mV]',
                  'cushions_per_load': f'装填枚数（1〜{CUSHION_MAX}）'}
        for i, key in enumerate(HW_KEYS):
            ttk.Label(grid, text=labels[key]).grid(row=i // 3, column=(i % 3) * 2, sticky='w', padx=(0, 4))
            ttk.Entry(grid, textvariable=self._hw_var(key), width=9).grid(row=i // 3, column=(i % 3) * 2 + 1, padx=(0, 16), pady=1)
        ttk.Label(f, text='前進の符号は「走行」タブの値を保存する．傾き・切片は自動テストの「指令と回転数（校正）」で入る．',
                  foreground='#555').pack(anchor='w')
        cu = ttk.LabelFrame(f, text='座布団（重ねて入れ，投げるたびに 1 枚分ずつ押し上げる）', padding=6)
        cu.pack(fill='x', pady=(6, 0))
        self.cushion_label = tk.Label(cu, text='', font=self.big, anchor='w')
        self.cushion_label.pack(fill='x')
        hr = ttk.Frame(cu)
        hr.pack(fill='x', pady=(4, 0))
        ttk.Label(hr, text='投げる高さ（0 点から伸ばす時間 [ms]）').pack(side='left', padx=(0, 8))
        self.height_vars = []
        for n in range(1, CUSHION_MAX + 1):
            var = tk.StringVar(value='')
            self.height_vars.append(var)
            ttk.Label(hr, text=f'残り {n} 枚').pack(side='left')
            ttk.Entry(hr, textvariable=var, width=7).pack(side='left', padx=(2, 12))
        cb = ttk.Frame(cu)
        cb.pack(fill='x', pady=(4, 0))
        for text, parts in (('入れ直す（0 点まで縮め，残りを装填枚数にする）', 'reload'), ('押し上げる（残りの枚数の高さ）', 'arm'),
                            ('射出（投げて次の 1 枚を押し上げる）', 'eject')):
            ttk.Button(cb, text=text, takefocus=0, command=lambda p=parts: self.run_cushion(p)).pack(side='left', padx=(0, 6))
        ttk.Label(cu, text='残り n 枚のとき，0 点から「残り n 枚」の欄の時間だけ伸ばす（装填枚数分を書く．残りが多いほど小さく）．'
                  '位置が分からないとき（起動直後・手でシリンダを動かしたあと）は先に 0 点まで縮める．\n'
                  'ただし投げた直後は 1 枚分（残り n 枚と n + 1 枚の差）だけ伸ばす（十字キーで 1 枚目の高さを合わせて B で投げたときも，'
                  '2 枚目の高さになる）．装填枚数は入れる枚数と同じにする．自動運転にも保存した値が効く．',
                  foreground='#555', wraplength=760, justify='left').pack(anchor='w', pady=(4, 0))

        steps = ttk.Frame(f)
        steps.pack(fill='both', expand=True, pady=(6, 0))
        self.step_text = {}
        for col, (key, label) in enumerate((('arm_steps', '① 押し上げきる'), ('eject_steps', '② 投げてリンクを戻す'),
                                            ('reload_steps', '座布団を入れられるようにする'))):
            box = ttk.LabelFrame(steps, text=label, padding=4)
            box.grid(row=0, column=col, sticky='nsew', padx=(0, 6))
            tx = tk.Text(box, height=7, width=26, font=self.mono)
            tx.pack(fill='both', expand=True)
            self.step_text[key] = tx
            ttk.Button(box, text='この手順を実行', takefocus=0,
                       command=lambda key=key: self.run_seq(key)).pack(anchor='w', pady=(4, 0))
            steps.columnconfigure(col, weight=1)
        ttk.Button(f, text='①→② を続けて実行（押し上げていないときの射出）', takefocus=0,
                   command=lambda: self.run_seq('arm_steps', 'eject_steps')).pack(anchor='w', pady=(4, 0))
        ttk.Label(f, text='servo 1800 / servo fire / servo hold / servo off / cyl extend 600 [速さ%] / cyl retract 0 / '
                  'cyl stop / wait 0.3 / wait_cyl 2.0（シリンダが止まるまで．その秒数で止まらなければ失敗）',
                  foreground='#555').pack(anchor='w', pady=(4, 0))
        ttk.Label(f, text='① は GUI のこのボタン用（0 点から 1 枚分）．座布団の手順・自動運転は上の枚数の設定から組み立てる．',
                  foreground='#555').pack(anchor='w')
        self.seq_label = ttk.Label(f, text='')
        self.seq_label.pack(anchor='w')
        self.load_hw()

    def load_hw(self):
        try:
            v = read_hw_yaml()
        except OSError as e:
            self.seq_label.configure(text=f'hardware.yaml を読めない: {e}')
            return
        for key in HW_KEYS:
            if key in v:
                self._hw_var(key).set(str(v[key]))
        heights = v.get(HW_HEIGHTS, [])
        if isinstance(heights, list):
            for i, var in enumerate(self.height_vars):
                var.set(str(heights[i]) if i < len(heights) else '')
        for key, tx in self.step_text.items():
            tx.delete('1.0', 'end')
            tx.insert('1.0', '\n'.join(v.get(key, [])))
        for key, var in (('sign_l', getattr(self, 'sign_l', None)), ('sign_r', getattr(self, 'sign_r', None))):
            if key in v and v[key] in (1, -1):
                self.cfg[key] = v[key]
                if var is not None:
                    var.set(v[key])
        self.seq_label.configure(text='hardware.yaml を読んだ')

    def _hw_values(self):
        """画面の値 → dict（間違いは ValueError）"""
        out = {}
        for key in HW_KEYS:
            text = self.hw_vars[key].get().strip()
            try:
                out[key] = float(text) if key in HW_FLOAT else int(float(text))
            except ValueError:
                raise ValueError(f'{key} が数字ではない: {text!r}') from None
        if not 1 <= out['cushions_per_load'] <= CUSHION_MAX:
            raise ValueError(f'装填枚数は 1〜{CUSHION_MAX} 枚にする（今は {out["cushions_per_load"]}）')
        heights = []
        for n, var in enumerate(self.height_vars, 1):
            text = var.get().strip()
            if not text:
                break  # 空の欄から先は使わない
            try:
                heights.append(int(float(text)))
            except ValueError:
                raise ValueError(f'残り {n} 枚の高さが数字ではない: {text!r}') from None
        bad = CushionStack(per_load=out['cushions_per_load'], heights_ms=heights).check()
        if bad:
            raise ValueError(bad)
        out[HW_HEIGHTS] = heights
        out['sign_l'], out['sign_r'] = int(self.cfg['sign_l']), int(self.cfg['sign_r'])
        names = {k: out[k] for k in ('servo_hold_us', 'servo_fire_us')}
        for key, tx in self.step_text.items():
            lines = [ln.strip() for ln in tx.get('1.0', 'end').split('\n') if ln.strip()]
            try:
                eject_seq.parse(lines, names)
            except ValueError as e:
                if 'まだ決まっていない' not in str(e):
                    raise ValueError(f'{key}: {e}') from None
            out[key] = lines
        return out

    def save_hw(self):
        try:
            values = self._hw_values()
            missing = write_hw_yaml(values)
        except (ValueError, OSError) as e:
            messagebox.showerror('保存できない', str(e))
            return
        msg = 'hardware.yaml に保存した．自動運転（robot.launch.py）を起動し直すと効く'
        if missing:
            msg += f'（ファイルに無い項目: {", ".join(missing)}）'
        self.seq_label.configure(text=msg)
        self.logline(msg)

    def run_seq(self, *keys):
        if not (self.link and self.link.alive):
            messagebox.showwarning('未接続', '先に Pico に接続してください')
            return
        if self.test_gen or self.seq:
            return
        try:
            values = self._hw_values()
            names = {k: values[k] for k in ('servo_hold_us', 'servo_fire_us')}
            lines = [ln for k in keys for ln in values[k]]
            steps = eject_seq.parse(lines, names)
        except ValueError as e:
            messagebox.showerror('手順が読めない', str(e))
            return
        self.seq = eject_seq.Sequence(steps, self)
        self.seq_name = '+'.join(keys)
        self._cushion_unknown()  # 手で書いた手順のあとはシリンダの位置が分からない
        self.logline(f'{self.seq_name} を実行: {" / ".join(lines)}')

    def _cushion_unknown(self):
        self.stack.pos_ms, self.stack.ready = None, False
        self.stack_after = None

    def run_cushion(self, what):
        """座布団の手順（reload / arm / eject / fire）を，残りの枚数とシリンダの位置から組み立てて実行する"""
        if not (self.link and self.link.alive):
            messagebox.showwarning('未接続', '先に Pico に接続してください')
            return
        if self.test_gen or self.seq:
            return
        try:
            values = self._hw_values()
        except ValueError as e:
            messagebox.showerror('値が読めない', str(e))
            return
        st = self.stack
        st.per_load, st.heights_ms = values['cushions_per_load'], values[HW_HEIGHTS]
        st.home_lines, st.eject_lines = values['reload_steps'], values['eject_steps']
        st.count = min(st.count, st.per_load)
        saved = read_hw_yaml()
        # 投げたあと（hw_bridge と同じ）：最後の 1 枚なら 0 点まで下げる，残っていれば次の 1 枚を押し上げる
        if saved.get('lower_when_empty', True) and st.count <= 1:
            after = ('reload',)
        else:
            after = ('arm',) if saved.get('arm_after_eject', True) else ()
        if what == 'eject':      # 自動運転の射出と同じ（押し上げていなければ押し上げてから投げる）
            parts = (('eject',) if st.armed else ('arm', 'eject')) + after
        elif what == 'fire':     # コントローラの B：今の高さのまま投げる
            parts = ('eject',) + after
        else:
            parts = (what,)
        lines, pos, n, ready = st.plan(parts)
        try:
            steps = eject_seq.parse(lines, {k: values[k] for k in ('servo_hold_us', 'servo_fire_us')})
        except ValueError as e:
            messagebox.showerror('手順が読めない', str(e))
            return
        self.seq = eject_seq.Sequence(steps, self)
        self.seq_name = '座布団 ' + '+'.join(parts)
        st.count, st.pos_ms, st.ready = n, None, False
        self.stack_after = (pos, n, ready)
        self.logline(f'{self.seq_name}: {" / ".join(lines) or "（することなし）"}')

    def _draw_cushion(self):
        st = self.stack
        pos = '分からない（押し上げると先に 0 点まで縮める）' if st.pos_ms is None else f'{st.pos_ms} ms'
        text = (f'残り {st.count} 枚 / 装填 {st.per_load} 枚　押し上げ: {"済み" if st.armed else "まだ"}　'
                f'シリンダの位置: {pos}')
        if self.cushion_label.cget('text') != text:
            self.cushion_label.configure(text=text)

    # eject_seq.Sequence から呼ばれる
    def servo(self, us):
        self.send_servo(us)

    def cyl(self, action, ms=0, duty=100):
        self.send_cyl(action, ms, duty)

    def _build_cyl(self, f):
        row = ttk.Frame(f)
        row.pack(fill='x')
        ttk.Label(row, text='時間 [ms]').pack(side='left')
        self._spin(row, 'cyl_ms', 0, CYL_MS_MAX, 50).pack(side='left', padx=(2, 12))
        ttk.Label(row, text='速さ [%]').pack(side='left')
        self._spin(row, 'cyl_duty', 10, 100, 10).pack(side='left', padx=2)
        row2 = ttk.Frame(f)
        row2.pack(fill='x', pady=8)
        for text, act in (('伸ばす', 'extend'), ('縮める', 'retract')):
            ttk.Button(row2, text=text, width=10, takefocus=0,
                       command=lambda act=act: (self._cushion_unknown(), self.send_cyl(act, self.cfg['cyl_ms'], self.cfg['cyl_duty']))).pack(side='left', padx=2)
        ttk.Button(row2, text='端まで縮める（0 点）', takefocus=0, command=self.cyl_home).pack(side='left', padx=8)
        ttk.Button(row2, text='止める', width=8, takefocus=0, command=lambda: self.send_cyl('stop')).pack(side='left')
        self.cyl_label = tk.Label(f, text='', font=self.big)
        self.cyl_label.pack(anchor='w', pady=6)
        self.cyl_bar = tk.Canvas(f, height=26, width=520, bg='#eeeeee', highlightthickness=0)
        self.cyl_bar.pack(anchor='w')
        ttk.Label(f, text='約 100 mm/s（速さ 100% のとき）として，CYL_MOVING の間の時間から位置を推定している．'
                  '時間 0 は「次の指令まで（端で止まる）」．\n伸び縮みが逆なら J14 の 1 番と 2 番を入れ替える（ファームは変えない）．',
                  foreground='#555').pack(anchor='w', pady=(8, 0))

    def _build_tests(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        self.test_vars = []
        for i, (name, fn, moves) in enumerate(TESTS):
            v = tk.BooleanVar(value=True)
            ttk.Checkbutton(top, text=name + ('（車輪が回る）' if moves else ''), variable=v,
                            takefocus=0).grid(row=i // 3, column=i % 3, sticky='w', padx=4)
            self.test_vars.append(v)
        ctl = ttk.Frame(f)
        ctl.pack(fill='x', pady=6)
        ttk.Label(ctl, text='走行の試験の指令 [mV]').pack(side='left')
        self._spin(ctl, 'test_mv', TEST_MV_MIN, 4700, 100).pack(side='left', padx=(2, 10))
        self.test_btn = ttk.Button(ctl, text='選んだテストを実行', command=self.run_tests, takefocus=0)
        self.test_btn.pack(side='left')
        ttk.Button(ctl, text='中止', command=self.abort_tests, takefocus=0).pack(side='left', padx=4)
        self.result_label = ttk.Label(ctl, text='')
        self.result_label.pack(side='left', padx=8)

        ask = tk.Frame(f, bg='#fff8e1', padx=8, pady=6, relief='groove', bd=1)
        ask.pack(fill='x')
        self.ask_label = tk.Label(ask, text='テストを実行すると，ここに指示が出ます', bg='#fff8e1', justify='left',
                                  wraplength=640, anchor='w', font=(self.big.actual('family'), 12))
        self.ask_label.pack(fill='x')
        ab = tk.Frame(ask, bg='#fff8e1')
        ab.pack(anchor='w', pady=(4, 0))
        self.ask_btns = {}
        for text, val in (('次へ', 'next'), ('はい', True), ('いいえ', False), ('飛ばす', None)):
            b = ttk.Button(ab, text=text, command=lambda val=val: self.answer(val), takefocus=0, state='disabled')
            b.pack(side='left', padx=2)
            self.ask_btns[text] = b

        cols = ('item', 'expect', 'result', 'mark')
        self.tree = ttk.Treeview(f, columns=cols, show='headings', height=9)
        for c, t, w in zip(cols, ('項目', '期待', '結果', '判定'), (190, 190, 330, 50)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, stretch=c == 'result')
        self.tree.tag_configure('NG', background='#ffcdd2')
        self.tree.tag_configure('OK', background='#c8e6c9')
        self.tree.pack(fill='both', expand=True, pady=(6, 0))

    def _build_auto(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        ttk.Label(top, text='人の認識').pack(side='left')
        self.auto_mode = tk.StringVar(value=next(iter(AUTO_MODES)))
        ttk.Combobox(top, textvariable=self.auto_mode, values=list(AUTO_MODES), state='readonly', width=26,
                     takefocus=0).pack(side='left', padx=4)
        self.auto_view = tk.BooleanVar(value=False)
        ttk.Checkbutton(top, text='カメラの画像を表示', variable=self.auto_view, takefocus=0).pack(side='left', padx=4)
        self.auto_rec = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text='記録する（bags/auto_日時）', variable=self.auto_rec, takefocus=0).pack(side='left', padx=4)
        self.auto_voice = tk.BooleanVar(value=bool(self.cfg['auto_voice']))
        ttk.Checkbutton(top, text='しゃべる', variable=self.auto_voice, takefocus=0,
                        command=lambda: self.cfg.__setitem__('auto_voice', self.auto_voice.get())).pack(side='left', padx=4)
        self.auto_btn = ttk.Button(top, text='1. 起動', command=self.auto_toggle, takefocus=0)
        self.auto_btn.pack(side='left', padx=8)
        ttk.Label(f, text='起動すると Pico との接続を ROS に渡す（まだ走らないが，サーボは装填の位置に動く）．AUTO を押すと自動で動き出す．\n'
                  'スティック中立で LB＋START → MANUAL 表示後にもう一度 LB＋START で AUTO 開始．BACK で MANUAL に戻す．\n'
                  'MANUAL 表示のときは，LB＋スティックで走る・十字キー上下でシリンダ・B で射出（終了すると Pico につなぎ直し，そのまま手で動かせる）．\n'
                  '全停止（Esc / Space / 赤いボタン）で ROS ごと終わる．キーはこの画面が手前のときだけ効くので，非常停止ボタンを手元に置く．\n'
                  '「しゃべる」: 逃げ切った・尻もちなどで煽る（Ollama と VOICEVOX を先に起動）．「音声」タブのボタンとコントローラの十字キー右 / 左・RB＋十字キー（あいさつなど）でもしゃべる．',
                  foreground='#555').pack(anchor='w', pady=(4, 6))
        self.auto_label = tk.Label(f, text='停止中', font=self.big, bg=OFF_COLOR, pady=6)
        self.auto_label.pack(fill='x')
        self.auto_sub = ttk.Label(f, text='')
        self.auto_sub.pack(anchor='w', pady=(2, 6))
        row = ttk.Frame(f)
        row.pack(fill='x')
        load = ttk.LabelFrame(f, text='座布団の入れ直し（MANUAL のとき．①・③ はシリンダとリンクが動くので手を離して押す）', padding=4)
        load.pack(fill='x', pady=(6, 0))
        self.auto_btns = {}
        for text, cmd in (('2. AUTO 開始', 'auto'), ('MANUAL に戻す', 'manual'), ('非常停止から復帰', 'reset'),
                          ('① LB＋A 補充準備', 'ejector_reload'), ('② X 座布団を入れた', 'reload'),
                          ('③ LB＋Y 押し上げる', 'ejector_arm')):
            b = ttk.Button(load if text[0] in '①②③' else row, text=text, command=lambda cmd=cmd: self.auto_cmd(cmd), takefocus=0, state='disabled')
            b.pack(side='left', padx=2)
            self.auto_btns[cmd] = b
        self.auto_log = tk.Text(f, height=12, font=self.mono, state='disabled', wrap='none')
        self.auto_log.pack(fill='both', expand=True, pady=(6, 0))

    def _build_cam(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        self.cam_view = tk.BooleanVar(value=False)
        ttk.Checkbutton(top, text='別のウィンドウでも表示', variable=self.cam_view, takefocus=0).pack(side='left')
        ttk.Label(top, text='画像を回す [°]').pack(side='left', padx=(10, 2))
        rot = tk.StringVar(value=str(self.cfg['cam_rotate']))
        rot.trace_add('write', lambda *_: self.cfg.__setitem__('cam_rotate', int(rot.get())))
        ttk.Combobox(top, textvariable=rot, values=['-90', '90', '0', '180'], state='readonly', width=4,
                     takefocus=0).pack(side='left')
        ttk.Label(top, text='記録名（空なら記録しない）').pack(side='left', padx=(10, 2))
        self.cam_rec = tk.StringVar()
        ttk.Entry(top, textvariable=self.cam_rec, width=14).pack(side='left')
        self.cam_btn = ttk.Button(top, text='カメラを起動', command=self.cam_toggle, takefocus=0)
        self.cam_btn.pack(side='left', padx=8)
        ttk.Button(top, text='最長をやり直す', command=lambda: self.cam and self.cam.send('reset'), takefocus=0).pack(side='left')
        ttk.Label(f, text='カメラと認識だけを起動する（椅子は走らない．Pico につながっていなくてよい）．自動運転とは同時に使えない．\n'
                  '画像を回す: 時計回りの角度．ジグで縦長に付けているので -90．人の頭が下になるなら 90 にする（自動運転にも効く）．\n'
                  '① 取り付けの確かめ: メジャーで 1 m・2 m の所に立ち，「距離」と比べる．立って「腰の高さ」を実際の腰（床から骨盤）と比べる．\n'
                  '   ずれていれば perception.yaml の camera_z（高さ）・camera_pitch_deg（下向きの角度）を実測に直す．\n'
                  '② 座る兆候: 椅子の前で座る動作をして，3 つの条件がそろって緑になるか，SIT_SIGN が何フレーム続くかを見る．',
                  foreground='#555', justify='left').pack(anchor='w', pady=(4, 6))
        self.cam_label = tk.Label(f, text='停止中', font=self.big, bg=OFF_COLOR, pady=6)
        self.cam_label.pack(fill='x')
        body = ttk.Frame(f)
        body.pack(fill='both', expand=True, pady=(6, 0))
        self.cam_img = tk.Label(body, text='（映像）', bg='black', fg='white', width=40)
        self.cam_img.pack(side='right', fill='y', padx=(8, 0))
        self.cam_photo = None
        f = ttk.Frame(body)
        f.pack(side='left', fill='both', expand=True)
        grid = ttk.Frame(f)
        grid.pack(fill='x')
        self.cam_vals = {}
        for i, (key, label) in enumerate((
                ('dist', '距離（求め方）'), ('hip', '腰の高さ'), ('ref', '立ったときの腰（推定）'), ('drop', '腰が下がった量'),
                ('vel', '腰の上下の速さ（＋ = 上）'), ('approach', '近づく速さ（− = 近づく）'),
                ('posture', '姿勢 / 意図'), ('facing', '向き'), ('seen', '見えている点（腰 / 足首）'), ('n', '人数'), ('perf', '推論 / 遅れ'))):
            ttk.Label(grid, text=label).grid(row=i, column=0, sticky='w', padx=(0, 4))
            v = ttk.Label(grid, text='-', font=self.mono, width=18, anchor='w')
            v.grid(row=i, column=1, sticky='w')
            self.cam_vals[key] = v
        conds = ttk.LabelFrame(f, text='座る兆候の条件（近い ＋「腰が速く下がる・下がった」か「後ろを向いた」で SIT_SIGN）', padding=4)
        conds.pack(fill='x', pady=(6, 0))
        self.cam_lamps = {}
        for key in ('near', 'down', 'drop', 'turned', 'run'):
            lb = tk.Label(conds, text='-', bg=OFF_COLOR, width=34, relief='groove', pady=3)
            lb.pack(fill='x', pady=1)
            self.cam_lamps[key] = lb
        self.cam_log = tk.Text(f, height=5, width=40, font=self.mono, state='disabled', wrap='none')
        self.cam_log.pack(fill='both', expand=True, pady=(6, 0))

    def _build_voice(self, f):
        top = ttk.Frame(f)
        top.pack(fill='x')
        self.voice_cam = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text='カメラと認識も起動（画像を見て煽る）', variable=self.voice_cam, takefocus=0).pack(side='left')
        self.voice_btn = ttk.Button(top, text='起動', command=self.voice_toggle, takefocus=0)
        self.voice_btn.pack(side='left', padx=8)
        ttk.Button(top, text='サーバを確かめる', command=lambda: self.voice and self.voice.send('check'), takefocus=0).pack(side='left')
        ttk.Label(f, text='voice_node だけを起動してしゃべらせる（椅子は走らない．Pico につながっていなくてよい）．Ollama と VOICEVOX を先に起動しておく．\n'
                  '画像を見て煽るのは「逃げ切った」と「尻もち」．カメラを起動しないと画像がないので，決まったセリフになる．\n'
                  '自動運転中は，下のボタンとコントローラ（十字キー右 = 画像を見て煽る，左 = 決まったセリフ，RB＋十字キー = あいさつなど）が自動運転の voice_node に届く'
                  '（自動運転タブで「しゃべる」に印を付けて起動したとき）．\n'
                  'セリフ・型・声は src/chair_bringup/config/voice.yaml．決まったセリフは下の枠で足して保存できる（voice_node を起動し直すと効く）．',
                  foreground='#555', justify='left').pack(anchor='w', pady=(4, 6))
        self.voice_label = tk.Label(f, text='停止中', font=self.big, bg=OFF_COLOR, pady=6)
        self.voice_label.pack(fill='x')
        self.voice_srv = ttk.Label(f, text='Ollama: -　VOICEVOX: -')
        self.voice_srv.pack(anchor='w', pady=(2, 6))
        row = ttk.LabelFrame(f, text='しゃべらせる（しゃべっている途中は「座られた」以外は捨てられる）', padding=4)
        row.pack(fill='x')
        for text, kind in VOICE_KINDS:
            ttk.Button(row, text=text, command=lambda k=kind: self.voice_say(k), takefocus=0).pack(side='left', padx=2)
        self._build_lines(f)
        self.voice_said = tk.Label(f, text='', font=self.big, anchor='w', fg='#1565c0')
        self.voice_said.pack(fill='x', pady=(6, 0))
        self.voice_log = tk.Text(f, height=6, font=self.mono, state='disabled', wrap='none')
        self.voice_log.pack(fill='both', expand=True, pady=(6, 0))

    # ---------------- 決まったセリフの編集（voice_lines.py） ----------------
    def _build_lines(self, f):
        ed = ttk.LabelFrame(f, text='決まったセリフ（voice.yaml の lines．候補が複数なら毎回どれか 1 つを言う）', padding=4)
        ed.pack(fill='x', pady=(6, 0))
        top = ttk.Frame(ed)
        top.pack(fill='x')
        ttk.Label(top, text='種類').pack(side='left')
        self.lines_kind = tk.StringVar(value=voice_lines.KIND_LABELS[0][1])
        cb = ttk.Combobox(top, textvariable=self.lines_kind, values=[t for _, t in voice_lines.KIND_LABELS],
                          state='readonly', width=34, takefocus=0)
        cb.pack(side='left', padx=4)
        cb.bind('<<ComboboxSelected>>', lambda e: self._lines_show())
        ttk.Button(top, text='voice.yaml に保存', command=self.lines_save, takefocus=0).pack(side='right')
        ttk.Button(top, text='読み直す', command=self.lines_load, takefocus=0).pack(side='right', padx=4)
        body = ttk.Frame(ed)
        body.pack(fill='x', pady=(4, 0))
        self.lines_list = tk.Listbox(body, height=5, exportselection=False, activestyle='none')
        self.lines_list.pack(side='left', fill='both', expand=True)
        self.lines_list.bind('<<ListboxSelect>>', lambda e: self._lines_pick())
        self.lines_list.bind('<Double-Button-1>', lambda e: self.lines_preview())
        side = ttk.Frame(body)
        side.pack(side='left', fill='y', padx=(6, 0))
        for text, fn in (('↑', lambda: self.lines_move(-1)), ('↓', lambda: self.lines_move(1)), ('消す', self.lines_delete)):
            ttk.Button(side, text=text, command=fn, takefocus=0, width=6).pack(pady=1)
        row = ttk.Frame(ed)
        row.pack(fill='x', pady=(4, 0))
        self.lines_text = tk.StringVar()
        en = ttk.Entry(row, textvariable=self.lines_text)
        en.pack(side='left', fill='x', expand=True)
        en.bind('<Return>', lambda e: self.lines_add())
        # この欄ではスペースを空白として入れる（GUI 全体の「スペースで全停止」に渡さない．Esc の全停止はそのまま効く）
        en.bind('<space>', lambda e: (en.insert('insert', ' '), 'break')[1])
        ttk.Button(row, text='追加', command=self.lines_add, takefocus=0).pack(side='left', padx=(4, 0))
        ttk.Button(row, text='選んだ行と置き換える', command=self.lines_replace, takefocus=0).pack(side='left', padx=(4, 0))
        ttk.Button(row, text='試しに聞く', command=self.lines_preview, takefocus=0).pack(side='left', padx=(4, 0))
        self.lines_status = ttk.Label(ed, text='', foreground='#555')
        self.lines_status.pack(anchor='w', pady=(2, 0))
        ttk.Label(ed, text='一覧で選ぶと下の欄に入る（ダブルクリックで試しに聞く）．「試しに聞く」は VOICEVOX から直接鳴らす'
                  '（voice_node を起動していなくてよい．声は voice_node と同じ）．',
                  foreground='#555').pack(anchor='w')
        self.lines_data, self.lines_dirty = {}, False
        self.lines_q = queue.Queue()
        self.lines_load()
        self._lines_poll()

    def _lines_key(self):
        return next(k for k, t in voice_lines.KIND_LABELS if t == self.lines_kind.get())

    def _lines_set_status(self, text):
        self.lines_status.configure(text=('（保存していない変更があります）　' if self.lines_dirty else '') + text)

    def lines_load(self):
        try:
            self.lines_data = voice_lines.read_lines()
        except (OSError, ValueError) as e:
            messagebox.showerror('voice.yaml を読めない', str(e))
            return
        self.lines_dirty = False
        self._lines_show()
        self._lines_set_status(f'読んだ: {os.path.relpath(voice_lines.VOICE_YAML, os.getcwd())}')

    def _lines_show(self, select=None):
        items = self.lines_data.get(self._lines_key(), [])
        self.lines_list.delete(0, 'end')
        for s in items:
            self.lines_list.insert('end', s)
        if select is not None and 0 <= select < len(items):
            self.lines_list.selection_set(select)
            self.lines_list.see(select)

    def _lines_sel(self):
        sel = self.lines_list.curselection()
        return sel[0] if sel else None

    def _lines_pick(self):
        i = self._lines_sel()
        if i is not None:
            self.lines_text.set(self.lines_list.get(i))

    def _lines_entry(self):
        text = ' '.join(self.lines_text.get().split())
        if not text:
            self._lines_set_status('下の欄にセリフを書く')
        return text

    def _lines_changed(self, items, select):
        self.lines_data[self._lines_key()] = items
        self.lines_dirty = True
        self._lines_show(select)

    def lines_add(self):
        text = self._lines_entry()
        if not text:
            return
        items = list(self.lines_data.get(self._lines_key(), []))
        if text in items:
            self._lines_set_status('同じセリフがもうある')
            return
        items.append(text)
        self._lines_changed(items, len(items) - 1)
        self.lines_text.set('')
        self._lines_set_status(f'足した: {text}')

    def lines_replace(self):
        i, text = self._lines_sel(), self._lines_entry()
        if i is None or not text:
            if i is None:
                self._lines_set_status('置き換える行を一覧で選ぶ')
            return
        items = list(self.lines_data.get(self._lines_key(), []))
        items[i] = text
        self._lines_changed(items, i)
        self._lines_set_status(f'置き換えた: {text}')

    def lines_delete(self):
        i = self._lines_sel()
        if i is None:
            self._lines_set_status('消す行を一覧で選ぶ')
            return
        items = list(self.lines_data.get(self._lines_key(), []))
        gone = items.pop(i)
        self._lines_changed(items, min(i, len(items) - 1))
        self._lines_set_status(f'消した: {gone}' + ('（0 個にすると，この種類は黙る）' if not items else ''))

    def lines_move(self, d):
        i = self._lines_sel()
        items = list(self.lines_data.get(self._lines_key(), []))
        if i is None or not 0 <= i + d < len(items):
            return
        items[i], items[i + d] = items[i + d], items[i]
        self._lines_changed(items, i + d)

    def lines_save(self):
        try:
            voice_lines.write_lines(self.lines_data)
            self.lines_data = voice_lines.read_lines()  # 書いたものを読み直して確かめる
        except (OSError, ValueError) as e:
            messagebox.showerror('保存できない', str(e))
            return
        self.lines_dirty = False
        self._lines_show(self._lines_sel())
        msg = 'voice.yaml に保存した．しゃべっている voice_node には，起動し直すと効く'
        self._lines_set_status(msg)
        self.logline(msg)
        if self.auto:  # 自動運転中に作ると，認識が遅くなって逃げるのが遅れる
            return
        self._lines_set_status(msg + '．音声を作っています…')
        voice_lines.prepare([t for v in self.lines_data.values() for t in v],
                            lambda n, err: self.lines_q.put((None, (n, err))))

    def lines_preview(self):
        text = self._lines_entry() if self.lines_text.get().strip() else ''
        if not text:
            i = self._lines_sel()
            text = self.lines_list.get(i) if i is not None else ''
        if not text:
            self._lines_set_status('聞くセリフを書くか，一覧で選ぶ')
            return
        self._lines_set_status(f'音声を作っています: {text}')
        voice_lines.preview(text, lambda err, t=text: self.lines_q.put((t, err)))

    def _lines_poll(self):
        try:
            while True:
                text, err = self.lines_q.get_nowait()
                if text is None:  # 保存したときの音声作り
                    n, err = err
                    self._lines_set_status(f'保存した．音声は作れなかった（次に voice_node を起動したとき作る）: {err}' if err else
                                           f'保存した．音声も用意した（新しく作ったのは {n} 個）．voice_node を起動し直すと効く')
                    continue
                self._lines_set_status(f'VOICEVOX で鳴らせない: {err}' if err else f'鳴らした: {text}')
        except queue.Empty:
            pass
        self.root.after(200, self._lines_poll)

    def _build_log(self, f):
        self.log = tk.Text(f, height=20, font=self.mono, state='disabled')
        self.log.pack(fill='both', expand=True)

    # ---------------- 接続 ----------------
    def refresh_ports(self):
        self.port_box['values'] = find_ports()
        if not self.port_var.get() and self.port_box['values']:
            self.port_var.set(self.port_box['values'][0])

    def toggle_connect(self):
        if self.auto:
            messagebox.showwarning('自動運転中', '先に「自動運転」タブで終了してください')
            return
        if self.link:
            self.disconnect()
            return
        port = self.port_var.get().strip()
        try:
            self.link = Link(port)
        except OSError as e:
            hint = ''
            if e.errno == 13:
                hint = '\n\n権限がありません．99-chair-mcu.rules を入れるか，sudo usermod -aG dialout $USER のあとログインし直す．'
            messagebox.showerror('接続できません', f'{port}: {e}{hint}')
            self.link = None
            return
        self.link.on_status = self._csv_row
        self.link.start()
        self.link.request_info()
        self.cfg['port'] = port
        self.conn_btn.configure(text='切断')
        self.logline(f'接続: {port}')

    def disconnect(self):
        self.abort_tests()
        self.stop_csv()
        if self.link:
            self.link.close()
            self.logline('切断')
        self.link = None
        self.conn_btn.configure(text='接続')
        self.conn_label.configure(text='未接続', bg=OFF_COLOR)
        self.info_label.configure(text='')

    # ---------------- 指令 ----------------
    def stop_all(self):
        """走行 0（瞬時停止），シリンダ停止，サーボのパルスを止める，テストを中止"""
        self.abort_tests()
        self.seq = None
        self._cushion_unknown()
        self.jog = None
        self.hold_until = 0.0
        self.pad_block = True
        self.pad_cyl = 0
        self.sl_l.set(0)
        self.sl_r.set(0)
        self.brake_until = time.monotonic() + 1.0
        if self.link and self.link.alive:
            self.link.drive(0, 0, True)
            self.link.cyl('stop')
            self.link.servo(0)
            self.cyl_dir = 0
            self.servo_sent = 0
        if self.auto:
            self.auto.stop()
        self.logline('全停止')
        return 'break'

    def brake_stop(self):
        self.jog = None
        self.hold_until = 0.0
        self.brake_until = time.monotonic() + 1.0

    def _pad_ejector(self, ps, now):
        """コントローラの十字キーでシリンダ，B で射出．テスト・手順の実行中は効かない"""
        busy = self.test_gen is not None or self.seq is not None
        d = 0 if busy else ps.cyl
        if d:
            if d != self.pad_cyl or now - self.pad_cyl_sent >= 0.1:
                # 250 ms ずつの指令を出し直す（GUI が固まっても 250 ms で止まる）
                self.link.cyl('extend' if d > 0 else 'retract', 250, self.cfg['cyl_duty'])
                if d != self.pad_cyl:
                    self.logline(f'コントローラ: シリンダ {"伸ばす" if d > 0 else "縮める"}')
                    self._cushion_unknown()
                self.pad_cyl_sent = now
                self.cyl_dir, self.cyl_duty, self.cyl_sent_t, self.cyl_homing = d, self.cfg['cyl_duty'], now, False
        elif self.pad_cyl and not busy:
            self.link.cyl('stop')
            self.logline('コントローラ: シリンダ 止める')
        self.pad_cyl = d
        if ps.fire and not busy:
            self.logline('コントローラ: 射出')
            self.run_cushion('fire')

    def _ramp_step(self, l, r, dt):
        """走行タブの指令を，加速・減速の時間に合わせて少しずつ変える"""
        out = []
        for i, tgt in enumerate((l, r)):
            cur = self.ramp[i]
            if cur * tgt < 0:
                tgt = 0  # 向きを変えるときは，まず 0 まで減速
            up = abs(tgt) > abs(cur)
            sec = float(self.cfg['acc_s' if up else 'dec_s'])
            step = abs(tgt - cur) if sec <= 0 else RAMP_REF_MV / sec * dt
            cur += max(-step, min(step, tgt - cur))
            self.ramp[i] = cur
            out.append(int(round(cur)))
        return out

    def _dir(self, d, v):
        sl, sr = self.cfg['sign_l'], self.cfg['sign_r']
        return {'fwd': (sl * v, sr * v), 'back': (-sl * v, -sr * v),
                'left': (-sl * v, sr * v), 'right': (sl * v, -sr * v)}[d]

    def jog_start(self, d):
        self.hold_until = 0.0
        self.jog = self._dir(d, self.cfg['jog_mv'])

    def jog_stop(self):
        self.jog = None

    def key_jog(self, d):
        if isinstance(self.root.focus_get(), (ttk.Entry, ttk.Spinbox, tk.Entry)):
            return
        if self.jog_release_id:
            self.root.after_cancel(self.jog_release_id)  # キーの自動反復（離す → 押す）を無視
            self.jog_release_id = None
        self.jog_start(d)

    def key_jog_release(self):
        self.jog_release_id = self.root.after(80, self._key_released)

    def _key_released(self):
        self.jog_release_id = None
        self.jog_stop()

    def slider_moved(self, i):
        if self.same.get() and i == 0:
            self.sl_r.set(self.sl_l.get())

    def hold_start(self):
        self.jog = None
        self.hold_until = time.monotonic() + float(self.cfg['hold_s'])

    def alarm_reset(self):
        if self.auto:
            self.auto.send('alarm_reset')
            return
        if self.link and self.link.alive:
            self.link.alarm_reset()
            self.logline('アラーム解除を送った（4 台とも止まっているときだけ受け付ける）')

    def servo_moved(self):
        if self.servo_live.get() and time.monotonic() - self.servo_last_send > 0.05:
            self.send_servo(self.servo_var.get())

    def send_servo(self, us):
        if not (self.link and self.link.alive):
            return
        self.link.servo(us)
        self.servo_sent = us
        self.servo_last_send = time.monotonic()
        self.servo_label.configure(text=f'送ったパルス幅: {us} µs' + ('（パルスなし）' if us == 0 else ''))

    def send_cyl(self, action, ms=0, duty=100):
        if not (self.link and self.link.alive):
            return
        self.link.cyl(action, ms, duty)
        self.cyl_dir = {'stop': 0, 'extend': 1, 'retract': -1}[action]
        self.cyl_duty = duty
        self.cyl_sent_t = time.monotonic()
        self.cyl_homing = False
        self.logline(f'シリンダ {action} {ms} ms {duty}%')

    def cyl_home(self):
        self._cushion_unknown()  # 縮めきったら 0 点（位置 0）になる
        # 時間 0（次の指令まで）だと CYL_MOVING が消えず 0 点にならないので，全ストロークより長い時間で縮める
        self.send_cyl('retract', CYL_HOME_MS, 100)
        self.cyl_homing = True

    # ---------------- 自動テスト ----------------
    def run_tests(self):
        if not (self.link and self.link.alive):
            messagebox.showwarning('未接続', '先に Pico に接続してください')
            return
        if self.test_gen or self.seq:
            return
        self.test_queue = [(n, fn) for (n, fn, _), v in zip(TESTS, self.test_vars) if v.get()]
        if not self.test_queue:
            return
        self.results = []
        self.tree.delete(*self.tree.get_children())
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.result_path = os.path.join(RESULT_DIR, f'motion_test_{stamp}.md')
        self.result_started = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
        self.jog = None
        self.hold_until = 0.0
        self._next_test()

    def _next_test(self):
        if not self.test_queue:
            self._end_tests('全部終わりました')
            return
        name, fn = self.test_queue.pop(0)
        self.current_test = name
        self.logline(f'--- テスト: {name}')
        self.test_cmd = (0, 0, False)
        self.test_gen = fn(TestCtx(self))
        self.test_send = None
        self.test_wait = None

    def _end_tests(self, msg):
        self.test_gen = None
        self.test_cmd = None
        self.test_queue = []
        self.test_wait = None
        if self.link and self.link.alive:
            self.link.set_heartbeat(True)
        self._set_ask(msg, ())
        ng = sum(1 for r in self.results if r[4] == 'NG')
        if self.results:
            self.result_label.configure(text=f'NG {ng} 件．記録: {os.path.relpath(self.result_path, os.getcwd())}')

    def abort_tests(self):
        if self.test_gen:
            self.test_gen.close()
            self.logline('テストを中止')
            self._end_tests('中止しました')

    def answer(self, val):
        if not self.test_wait or self.test_wait[0] != 'answer':
            return
        if self.test_wait[1] == 'ok' and val != 'next':
            return
        self.test_send = None if val == 'next' else val
        self.test_wait = None
        self._set_ask('', ())

    def _set_ask(self, text, enabled):
        self.ask_label.configure(text=text)
        for k, b in self.ask_btns.items():
            b.configure(state='normal' if k in enabled else 'disabled')

    def _step_test(self):
        now = time.monotonic()
        w = self.test_wait
        if w:
            if w[0] == 'time':
                if now < w[1]:
                    return
                self.test_send = None
            elif w[0] == 'until':
                s = self.link.fresh_status()
                if s is not None and w[1](s):
                    self.test_send = s
                elif now >= w[2]:
                    self.test_send = s
                else:
                    return
            else:  # 答えを待っている
                return
        self.test_wait = None
        try:
            req = self.test_gen.send(self.test_send)
        except StopIteration:
            self.test_gen = None
            self._next_test()
            return
        except Exception as e:  # テストの書き間違いで GUI ごと落ちないように
            self.logline(f'テストで例外: {e!r}')
            self.record(self.current_test, '-', f'例外 {e!r}', False)
            self._end_tests('例外で止めました（ログを見る）')
            return
        self.test_send = None
        kind = req[0]
        if kind == 'wait':
            self.test_wait = ('time', now + req[1])
        elif kind == 'until':
            self.test_wait = ('until', req[1], now + req[2])
        elif kind == 'ok':
            self.test_wait = ('answer', 'ok')
            self._set_ask(f'［{self.current_test}］{req[1]}', ('次へ',))
        elif kind == 'ask':
            self.test_wait = ('answer', 'ask')
            self._set_ask(f'［{self.current_test}］{req[1]}\n（期待: {req[2]}）', ('はい', 'いいえ', '飛ばす'))

    def record(self, item, expect, result, ok):
        mark = {True: 'OK', False: 'NG', None: '—'}[ok]
        row = (self.current_test, item, expect, result, mark)
        self.results.append(row)
        self.tree.insert('', 'end', values=row[1:], tags=(mark,))
        self.tree.yview_moveto(1.0)
        self.logline(f'{mark}  {item}: {result}')
        self._save_results()

    def _save_results(self):
        try:
            os.makedirs(RESULT_DIR, exist_ok=True)
            with open(self.result_path, 'w') as f:
                f.write(f'# 動作テストの記録\n\n日時: {self.result_started}\n\n')
                if self.link and self.link.info:
                    f.write(f'ファーム: {self.link.info}\n\n')
                f.write(f"走行の指令: {self.cfg['test_mv']} mV，前進の符号 L {self.cfg['sign_l']:+d} / R {self.cfg['sign_r']:+d}\n\n")
                f.write('| テスト | 項目 | 期待 | 結果 | 判定 |\n|---|---|---|---|---|\n')
                for r in self.results:
                    f.write('| ' + ' | '.join(str(x).replace('|', '/') for x in r) + ' |\n')
        except OSError as e:
            self.logline(f'記録を保存できない: {e}')

    # ---------------- CSV ----------------
    def toggle_csv(self):
        if self.csv_file:
            self.stop_csv()
            return
        if not (self.link and self.link.alive):
            messagebox.showwarning('未接続', '先に Pico に接続してください')
            return
        os.makedirs(RESULT_DIR, exist_ok=True)
        path = os.path.join(RESULT_DIR, 'status_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
        self.csv_file = open(path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['pc_time_s', 't_ms', 'cmd_l_mv', 'cmd_r_mv', 'brake', 'state', 'alarm',
                                  'rpm_l', 'rpm_r', 'count_l', 'count_r', 'v_sw_mv', 'v_bat_mv', 'v_ctrl_mv', 'rx_errors'])
        self.csv_t0 = time.monotonic()
        self.csv_btn.configure(text='CSV 記録停止')
        self.logline(f'CSV 記録開始: {path}')

    def _csv_row(self, t, s):  # 通信のスレッドから呼ばれる
        w = self.csv_writer
        if w is None:
            return
        link = self.link
        w.writerow([f'{t - self.csv_t0:.3f}', s['t_ms'], link.l, link.r, int(link.brake), '|'.join(s['state']),
                    '|'.join(s['alarm']), s['rpm'][0], s['rpm'][1], s['count'][0], s['count'][1],
                    s['v_drv_sw_mv'], s['v_drv_bat_mv'], s['v_ctrl_mv'], s['rx_errors']])

    def stop_csv(self):
        if self.csv_file:
            f = self.csv_file
            self.csv_writer = None
            time.sleep(0.03)
            f.close()
            self.csv_file = None
            self.csv_btn.configure(text='CSV 記録開始')
            self.logline('CSV 記録停止')

    # ---------------- 自動運転 ----------------
    def auto_toggle(self):
        if self.auto:
            self.auto.stop()
            return
        if self.cam:
            messagebox.showwarning('カメラの確認中', '自動運転もカメラを使うので，先に「カメラ」タブで終了してください')
            return
        if self.voice:
            messagebox.showwarning('音声の確認中', '先に「音声」タブで終了してください（自動運転で「しゃべる」に印を付けると，そちらでしゃべる）')
            return
        port = self.port_var.get().strip()
        if not port or not os.path.exists(port):
            messagebox.showwarning('Pico が無い', f'ポート {port or "（未選択）"} がありません．USB を確かめて「再検索」を押してください')
            return
        if not os.path.exists(WS_SETUP):
            messagebox.showerror('起動できない', f'{WS_SETUP} がありません．先に colcon build --base-paths src --symlink-install')
            return
        if not self._auto_check_hw():
            return
        self.stop_all()
        self.disconnect()
        users = port_users(port)
        if users:
            messagebox.showerror('起動できない', 'ほかのプログラムが Pico を使っています:\n' + '\n'.join(users))
            return
        self.hist.clear()
        self.cfg['port'] = port
        st = self.stack
        rec_name = time.strftime('auto_%Y%m%d_%H%M%S')
        rec = ['--record', rec_name, '--bag-dir', BAG_DIR] if self.auto_rec.get() else []
        handover = [] if st.pos_ms is None else ['--cushion-state', f'{st.count},{st.pos_ms},{int(st.ready)}']  # 押し上げた状態を ROS に渡す
        self.auto = AutoRun(['--port', port, '--mode', AUTO_MODES[self.auto_mode.get()], '--rotate', str(self.cfg['cam_rotate'])]
                            + (['--view'] if self.auto_view.get() else []) + (['--voice'] if self.auto_voice.get() else [])
                            + handover + rec)
        self.auto_pending = None
        self.auto_btn.configure(text='終了')
        self.conn_label.configure(text='自動運転（ROS が接続）', bg='#1e88e5', fg='white')
        self.logline(f'自動運転を起動: {self.auto_mode.get()}' + (f'（記録 bags/{rec_name}）' if rec else ''))

    def _auto_check_hw(self):
        """画面の設定と hardware.yaml（ROS が読む）の違い，サーボの位置を確かめる．起動してよければ True"""
        try:
            values, saved = self._hw_values(), read_hw_yaml()
        except (ValueError, OSError) as e:
            messagebox.showerror('設定が読めない', str(e))
            return False
        diff = [k for k in values if values[k] != saved.get(k)]
        if diff:
            ans = messagebox.askyesnocancel('設定が保存されていない', '画面の値が hardware.yaml と違います:\n' + ', '.join(diff)
                                            + '\n\n保存してから起動しますか？（いいえ = 保存してある値で起動）')
            if ans is None:
                return False
            if ans:
                self.save_hw()
                saved = values
        if not (saved.get('servo_hold_us') and saved.get('servo_fire_us')):
            return messagebox.askokcancel('サーボの位置が未定', 'サーボの装填・射出の位置が決まっていないので，射出に失敗し，逃げるのも途中でやめます．\n'
                                          'このまま起動しますか？')
        return True

    def auto_cmd(self, cmd):
        if not self.auto:
            return
        s, b = self.auto.hw, self.auto.state
        # 残りは behavior の枚数で見る（最後の 1 枚を投げて下げたあと，hw_bridge は入れ直した前提の枚数になっている）
        left = b.get('cushions', 0) if b else 0
        if cmd == 'auto' and s and left > 0 and not s.get('armed') and not s.get('sequence'):
            # 押し上げていないと，逃げてから投げるまでに 0 点に縮めて押し上げる時間（10 秒以上）がかかる
            self.auto.send('ejector_arm')
            self.auto_pending = 'auto'
            self.logline('押し上げていないので，押し上げてから AUTO にする')
            return
        if self.auto_pending and cmd != 'auto':
            self.auto_pending = None  # ほかの操作をしたら，押し上げたあとの AUTO はやめる
            self.logline('押し上げたあとの AUTO はやめた')
        self.auto.send(cmd)
        self.logline(f'自動運転: {cmd}')

    def _auto_logline(self, text):
        t = self.auto_log
        t.configure(state='normal')
        t.insert('end', text + '\n')
        t.delete('1.0', f'end-{500}l')  # 最後の 500 行だけ残す
        t.see('end')
        t.configure(state='disabled')

    def _tick_auto(self, now, ps):
        a = self.auto
        a.send('ping')
        alive = a.alive
        while not a.q.empty():
            d = a.q.get()
            if d.get('k') == 'log':
                self._auto_logline(d['text'])
            elif d.get('k') == 'state':
                a.state, a.state_t = d, now
            elif d.get('k') == 'hw':
                a.hw, a.hw_t = d['s'], now
                if 'rpm' in a.hw:
                    self.hist.append((now, a.hw['rpm'][0], a.hw['rpm'][1], *a.hw['mv']))
        if a.stop_t and alive and now - a.stop_t > AUTO_KILL_S:
            a.kill()
        if not alive:
            self._auto_end()
            return
        s = a.hw if a.hw and now - a.hw_t < 1.0 and 'state' in a.hw else None
        self._show_status(s)
        st = a.state if a.state and now - a.state_t < 1.0 else None
        parts = st['path'].split('/') if st else []
        if a.stop_t:
            text, color = '終了しています…', '#fb8c00'
        elif st is None:
            text, color = '起動しています…' if a.state is None else '状態が届かない', '#fdd835'
        elif 'EMERGENCY' in parts:
            text, color = 'EMERGENCY（非常停止・通信断）', '#e53935'
        elif 'AUTO' in parts:
            text, color = f"AUTO : {st['state']}", '#43a047'
        else:
            text, color = st['state'], '#90caf9'
        self.auto_label.configure(text=text, bg=color)
        cushion = ''
        if st:
            cushion = 'なし（入れ直すまで逃げない）' if st['ejected'] else f"残り {st.get('cushions', '?')} 枚"
        self.auto_sub.configure(text=f"{st['t']:.1f} 秒　直近の遷移: {st['last'] or '-'}　座布団: {cushion}"
                                + (f"　押し上げ: {'済み' if s.get('armed') else 'まだ'}" if s else '')
                                + (f"　【射出機構が動作中: {s['sequence']}】" if s and s.get('sequence') else '')
                                + ('' if s else '　【Pico と通信していない】') if st else '')
        run = bool(st) and not a.stop_t
        ready = (run and 'MANUAL' in parts and s and 'DRIVE_POWER' in s['state']
                 and 'ESTOP' not in s['state'] and 'WAIT_ZERO' not in s['state'] and not s.get('alarm'))
        if ps.manual and not a.stop_t:
            self.auto_cmd('manual')
        elif ps.cushion and not a.stop_t:
            cmd = ps.cushion
            if 'EMERGENCY' in parts:
                reason, kind = '非常停止中。安全を確認して画面から復帰してください', 17
            elif 'AUTO' in parts:
                reason, kind = 'AUTO 中。BACK で MANUAL に戻してください', 15
            elif not ready or not s.get('connected'):
                reason, kind = 'MANUAL 表示と Pico の接続・電源・警報を確認してください', 16
            elif s.get('sequence') or self.auto_pending:
                reason, kind = '動作中です。終わってから押し直してください', 18
            elif cmd == 'blocked' or (cmd != 'reload' and not ps.deadman):
                reason, kind = 'スティック中立で LB＋A、X、LB＋Y を一つずつ操作してください', 19
            elif cmd == 'ejector_arm' and not st.get('cushions'):
                reason, kind = '座布団を入れたら X で登録してください', 20
            elif cmd == 'ejector_arm' and s.get('armed'):
                reason, kind = 'すでに押し上げ済みです', 21
            else:
                self.auto_cmd(cmd)
                reason = None
            if reason:
                self._auto_logline(f'{cmd}: {reason}')
                a.send(f'say {kind}')
        elif ps.auto:
            if ready and not s.get('sequence') and not self.auto_pending:
                self.auto_pending_t = now
                self.auto_cmd('auto')
            else:
                self.logline('LB＋START: AUTO 開始できません．MANUAL 表示・Pico の状態・押し上げを確認してください')
        if self.auto_pending and not ready:
            self.auto_pending = None
            self.logline('状態が変わったため押し上げ後の AUTO 開始を取り消しました')
        if self.auto_pending and s and not s.get('sequence') and now - getattr(self, 'auto_pending_t', 0) > 1.0:
            if s.get('armed'):
                self.auto.send(self.auto_pending)
                self.logline(f'押し上げた．自動運転: {self.auto_pending}')
            else:
                self.logline('押し上げられなかったので AUTO にしない（ログを見て，もう一度「2. AUTO 開始」）')
            self.auto_pending = None
        if self.auto_pending is None:
            self.auto_pending_t = now
        self._pad_manual(ps, now, run and 'MANUAL' in parts, s)
        for cmd, where in (('auto', 'MANUAL'), ('manual', 'AUTO'), ('reset', 'EMERGENCY'),
                           ('ejector_reload', 'MANUAL'), ('reload', 'MANUAL'), ('ejector_arm', 'MANUAL')):
            ok = run and where in parts and (s is not None or cmd in ('manual', 'reload'))
            if cmd.startswith('ejector_') and s and s.get('sequence'):
                ok = False  # 前の手順が終わるまで待つ
            if cmd == 'ejector_arm' and s and s.get('armed'):
                ok = False
            self.auto_btns[cmd].configure(state='normal' if ok else 'disabled')

    def _pad_manual(self, ps, now, manual, s):
        """自動運転の MANUAL のとき，コントローラの走行・シリンダ・射出を ROS に渡す（joy_teleop と同じ割り当て）．
        LB を押している間と離してから 0.3 秒だけ走行を送る（来なくなれば behavior が 0.5 秒で止める）"""
        a = self.auto
        drive = manual and ps.deadman and not self.pad_block
        if drive:
            self.auto_drive_until = now + 0.3
            a.send(f'drive {padlib.shape(ps.linear):.3f} {padlib.shape(ps.angular):.3f} {int(ps.turbo)}')
        elif now < self.auto_drive_until:
            a.send('drive 0 0 0')
        busy = bool(s and s.get('sequence'))
        d = ps.cyl if manual and not busy else 0
        if d:
            a.send(f'cyl {d}')  # 毎回送る（来なくなれば hw_bridge が 0.3 秒で止める）
            if d != self.pad_cyl:
                self.logline(f'コントローラ: シリンダ {"伸ばす" if d > 0 else "縮める"}')
        elif self.pad_cyl:
            a.send('cyl 0')
            self.logline('コントローラ: シリンダ 止める')
        self.pad_cyl = d
        if ps.fire:
            if manual and s and not busy:
                self.logline('コントローラ: 射出')
                a.send('fire')
            else:
                self.logline('コントローラ: 射出できません（MANUAL 表示で，射出機構が止まっているときだけ）')

    def _auto_end(self):
        s = self.auto.hw if self.auto else None
        if s and 'cushions' in s and not s.get('sequence'):
            # ROS の最後の状態を引き継ぐ（位置が分からなければ分からないまま）
            self.stack.count, self.stack.pos_ms = s['cushions'], s.get('cyl_pos_ms')
            self.stack.ready = bool(s.get('armed'))
        else:
            self._cushion_unknown()
        self._draw_cushion()
        self.auto = None
        self.auto_btn.configure(text='1. 起動')
        self.auto_label.configure(text='停止中', bg=OFF_COLOR)
        self.auto_sub.configure(text='')
        for b in self.auto_btns.values():
            b.configure(state='disabled')
        self._show_status(None)
        self.conn_label.configure(text='未接続', bg=OFF_COLOR, fg='black')
        self.pad_cyl = 0
        self.auto_drive_until = 0.0
        self.logline('自動運転を終了．Pico につなぎ直す')
        self.root.after(300, self._reconnect_after_auto, 10)

    def _reconnect_after_auto(self, tries):
        """自動運転のあと，ROS が Pico を離したらつなぎ直す（コントローラでそのまま手で動かせるように）"""
        if self.link or self.auto:
            return
        port = self.port_var.get().strip()
        if port and os.path.exists(port) and not port_users(port):
            self.toggle_connect()
            if self.link:
                return
        if tries > 1:
            self.root.after(500, self._reconnect_after_auto, tries - 1)
        else:
            self.logline('Pico につなぎ直せなかった．USB を確かめて「接続」を押す')

    # ---------------- カメラの確認 ----------------
    def cam_toggle(self):
        if self.cam:
            self.cam.stop()
            return
        if self.auto:
            messagebox.showwarning('自動運転中', '自動運転もカメラを使うので，先に「自動運転」タブで終了してください')
            return
        if self.voice and self.voice_cam.get():
            messagebox.showwarning('音声の確認中', '音声タブもカメラを使っているので，先に「音声」タブで終了してください')
            return
        if not os.path.exists(WS_SETUP):
            messagebox.showerror('起動できない', f'{WS_SETUP} がありません．先に colcon build --base-paths src --symlink-install')
            return
        name = re.sub(r'[^0-9A-Za-z_.-]', '_', self.cam_rec.get().strip())
        if name:
            name += datetime.datetime.now().strftime('_%Y%m%d_%H%M%S')
        args = ['--rotate', str(self.cfg['cam_rotate'])] + (['--view'] if self.cam_view.get() else []) + (['--record', name, '--bag-dir', BAG_DIR] if name else [])
        self.cam_cfg = self.cam_det = None
        self.cam = AutoRun(args, script='cam_check.py')
        self.cam_btn.configure(text='終了')
        self.logline('カメラの確認を起動' + (f'（記録 {os.path.join(BAG_DIR, name)}）' if name else ''))

    def _cam_logline(self, text):
        t = self.cam_log
        t.configure(state='normal')
        t.insert('end', text + '\n')
        t.delete('1.0', 'end-300l')
        t.see('end')
        t.configure(state='disabled')

    def _tick_cam(self, now):
        c = self.cam
        c.send('ping')
        jpg = None
        while not c.q.empty():
            d = c.q.get()
            k = d.get('k')
            if k == 'img':
                jpg = d['jpg']  # 溜まっていたら最後の 1 枚だけ出す
            elif k == 'log':
                self._cam_logline(d['text'])
            elif k == 'cfg':
                self.cam_cfg = d
                self._cam_logline(f"判定の値: 距離 {d['near']} m 以内，腰が {d['speed']} m/s より速く下がる，"
                                  f"{d['drop']} m 以上下がった，{d['need']} フレーム続けて（取り付け camera_z {d['camera_z']} m，"
                                  f"camera_pitch_deg {d['camera_pitch_deg']}°）")
            elif k == 'det':
                self.cam_det, self.cam_det_t = d, now
        if c.stop_t and c.alive and now - c.stop_t > AUTO_KILL_S:
            c.kill()
        if jpg:
            self.cam_photo = ImageTk.PhotoImage(Image.open(io.BytesIO(base64.b64decode(jpg))))
            self.cam_img.configure(image=self.cam_photo, text='', width=0)
        if not c.alive:
            self.cam = None
            self.cam_photo = None
            self.cam_img.configure(image='', text='（映像）', width=40)
            self.cam_btn.configure(text='カメラを起動')
            self.cam_label.configure(text='停止中', bg=OFF_COLOR)
            self.logline('カメラの確認を終了')
            return
        d = self.cam_det if self.cam_det and now - self.cam_det_t < 1.0 else None
        cfg = self.cam_cfg or {}
        x = d and d.get('target')
        f2 = lambda v, u='': '-' if v is None else f'{v:+.2f}{u}' if u == ' m/s' else f'{v:.2f}{u}'  # noqa: E731
        if c.stop_t:
            text, color = '終了しています…', '#fb8c00'
        elif d is None:
            text, color = '起動しています…（認識の結果がまだ来ない）', '#fdd835'
        elif not x:
            text, color = '人が見えていない', '#90caf9'
        elif x['intent'] == 2:
            text, color = f"#{x['id']}  SIT_SIGN（座る兆候）", '#e53935'
        else:
            text, color = f"#{x['id']}  {f2(x['dist'], ' m')}  {POSTURES[x['posture']]}", '#43a047'
        self.cam_label.configure(text=text, bg=color)
        v = self.cam_vals
        v['n'].configure(text=str(d['n']) if d else '-')
        v['perf'].configure(text=f"{d['inf_ms']:.0f} / {d['lat_ms']:.0f} ms" if d else '-')
        if x:
            v['dist'].configure(text=f"{f2(x['dist'], ' m')}（{x['src']}）")
            v['hip'].configure(text=f2(x['hip'], ' m'))
            v['ref'].configure(text=f2(x['ref'], ' m'))
            v['drop'].configure(text=f2(x['drop_m'], ' m'))
            v['vel'].configure(text=f2(x['vel'], ' m/s'))
            v['approach'].configure(text=f2(x['approach'], ' m/s'))
            v['posture'].configure(text=f"{POSTURES[x['posture']]} / {INTENTS[x['intent']]}")
            v['seen'].configure(text=f"{x['hips_seen']}/2 / {x['ankles_seen']}/2")
            sf = x.get('since_front')
            v['facing'].configure(text=f"{FACINGS.get(x.get('facing'), '?')}（正面から {sf:.1f} s）" if sf is not None
                                  else FACINGS.get(x.get('facing'), '?'))
        else:
            for key in v:
                if key not in ('n', 'perf'):
                    v[key].configure(text='-')
        on, off = '#43a047', OFF_COLOR
        lamps = self.cam_lamps
        lamps['near'].configure(text=f"近い（{cfg.get('near', '?')} m 以内）", bg=on if x and x['near'] else off)
        lamps['down'].configure(text=f"腰が速く下がる（{cfg.get('speed', '?')} m/s．正面向きは除く）", bg=on if x and x['down'] else off)
        lamps['drop'].configure(text=f"腰が下がった（{cfg.get('drop', '?')} m）", bg=on if x and x['drop'] else off)
        lamps['turned'].configure(text=f"後ろ向きで {cfg.get('back_near', '?')} m 以内か，{cfg.get('back_mps', '?')} m/s より速く下がる"
                                  + ('' if cfg.get('on_back') else '【今は使わない設定】'),
                                  bg=(on if cfg.get('on_back') else '#a5d6a7') if x and x.get('turned') else off)
        need = cfg.get('need', 0)
        run, best = (d['run'], d['best']) if d else (0, 0)
        lamps['run'].configure(text=f'SIT_SIGN 連続 {run}（最長 {best}）/ {need} で逃げる',
                               bg='#e53935' if run and run >= need else '#fdd835' if run else '#43a047' if best >= need > 0 else off)

    # ---------------- 音声 ----------------
    def voice_toggle(self):
        if self.voice:
            self.voice.stop()
            return
        if self.auto:
            messagebox.showwarning('自動運転中', '自動運転中は，自動運転タブで「しゃべる」に印を付けて起動すると，ここのボタンでしゃべる')
            return
        if self.cam and self.voice_cam.get():
            messagebox.showwarning('カメラの確認中', '先に「カメラ」タブで終了するか，「カメラと認識も起動」の印を外してください')
            return
        if not os.path.exists(WS_SETUP):
            messagebox.showerror('起動できない', f'{WS_SETUP} がありません．先に colcon build --base-paths src --symlink-install')
            return
        args = ['--rotate', str(self.cfg['cam_rotate'])] + (['--camera'] if self.voice_cam.get() else [])
        self.voice = AutoRun(args, script='voice_check.py')
        self.voice_btn.configure(text='終了')
        self.voice_srv.configure(text='Ollama: 確かめています…　VOICEVOX: 確かめています…')
        self.logline('音声の確認を起動' + ('（カメラと認識も）' if self.voice_cam.get() else ''))

    def voice_say(self, kind, who='ボタン'):
        name = next((t for t, k in VOICE_KINDS if k == kind), str(kind))
        if self.auto:
            self.auto.send(f'say {kind}')
        elif self.voice:
            self.voice.send(f'say {kind}')
        else:
            self.logline(f'{who}: しゃべるには「音声」タブで起動するか，自動運転を「しゃべる」付きで起動する')
            return
        self.logline(f'{who}: しゃべる（{name}）')

    def _pad_say(self, ps):
        if ps.say >= 0:
            self.voice_say(ps.say, 'コントローラ')

    def _voice_logline(self, text):
        t = self.voice_log
        t.configure(state='normal')
        t.insert('end', text + '\n')
        t.delete('1.0', 'end-500l')
        t.see('end')
        t.configure(state='disabled')

    def _tick_voice(self, now):
        v = self.voice
        v.send('ping')
        while not v.q.empty():
            d = v.q.get()
            k = d.get('k')
            if k == 'log':
                self._voice_logline(d['text'])
            elif k == 'said':
                self.voice_said.configure(text=f"椅子「{d['text']}」")
            elif k == 'server':
                ok = d['ollama'] and d['model'] and d['voicevox']
                self.voice_srv.configure(text=f"Ollama: {d['ollama'] or 'つながらない'}"
                                         + ('' if d['model'] or not d['ollama'] else '（モデルが無い）')
                                         + f"　VOICEVOX: {d['voicevox'] or 'つながらない'}",
                                         foreground='#2e7d32' if ok else '#c62828')
        if v.stop_t and v.alive and now - v.stop_t > AUTO_KILL_S:
            v.kill()
        if not v.alive:
            self.voice = None
            self.voice_btn.configure(text='起動')
            self.voice_label.configure(text='停止中', bg=OFF_COLOR)
            self.logline('音声の確認を終了')
            return
        self.voice_label.configure(text='終了しています…' if v.stop_t else 'しゃべれます（下のボタンかコントローラ）',
                                   bg='#fb8c00' if v.stop_t else '#43a047')

    # ---------------- 周期処理 ----------------
    def tick(self):
        try:
            self._tick()
        finally:
            self.root.after(TICK_MS, self.tick)

    def _tick(self):
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        link = self.link
        if link and not link.alive:
            err = link.error or '?'
            self.logline(f'通信が切れた: {err}')
            self.disconnect()
            self.conn_label.configure(text='切れた', bg='#e53935', fg='white')
            messagebox.showerror('通信が切れた', f'{err}\nUSB を確かめて，もう一度「接続」を押してください')
            return
        if self.cam:
            self._tick_cam(now)
        if self.voice:
            self._tick_voice(now)
        if self.auto or not link:
            self.ramp = [0.0, 0.0]  # GUI から走らせていない間は 0（あとで古い値から動き出さない）
        ps = self.pad.poll()
        if not ps.deadman:
            self.pad_block = False
        if self.auto:
            self._pad_say(ps)
            self._tick_auto(now, ps)
            self._draw_graph()
            return
        if ps.auto and not self.pad_block and not (self.test_gen or self.seq or self.jog):
            self.auto_toggle()
            return  # Pico を ROS に渡した後は古い link を使わない
        if not link:
            if self.voice:
                self._pad_say(ps)
            return

        # コントローラ
        self._pad_say(ps)
        lim = int(self.cfg['limit_mv'])
        pad_lr = (0, 0)
        if not self.pad_block:
            pad_lr = padlib.mix(ps, lim if ps.turbo else int(self.cfg['jog_mv']), self.cfg['sign_l'], self.cfg['sign_r'])
        text = self.pad.status() + ('（全停止のあと：LB を一度離す）' if self.pad_block and ps.deadman else '')
        if self.pad_label.cget('text') != text:
            self.pad_label.configure(text=text)

        # 走行の指令を決める（テスト ＞ 押している間 ＞ コントローラ ＞ スライダー ＞ 0）
        brake = False
        if self.test_gen:
            self._step_test()
            l, r, brake = self.test_cmd or (0, 0, False)
        elif self.jog:
            l, r = self.jog
        elif ps.deadman and not self.pad_block:
            l, r = pad_lr
        elif now < self.hold_until:
            l, r = self.sl_l.get(), self.sl_r.get()
        else:
            l = r = 0
        if self.test_gen is None and self.hold_until and now >= self.hold_until:
            self.hold_until = 0.0
        if l or r:
            self.brake_until = 0.0
        l, r = clamp(l, lim), clamp(r, lim)
        if self.test_gen or brake or now < self.brake_until:
            self.ramp = [float(l), float(r)]  # テスト・瞬時停止・全停止はそのまま
        else:
            l, r = self._ramp_step(l, r, min(dt, 0.2))
        if link.heartbeat:
            link.drive(l, r, brake or now < self.brake_until, hold_s=0.3)  # GUI が固まったら 0.3 秒で 0
        self.hold_label.configure(text=f'出している（残り {self.hold_until - now:.1f} s）' if self.hold_until else '')
        self._pad_ejector(ps, now)

        s = link.fresh_status()
        ok = s is not None
        self.conn_label.configure(text='受信中' if ok else 'STATUS なし', bg='#43a047' if ok else '#fb8c00', fg='white')
        if link.info:
            self.info_label.configure(text=link.info)
        v = self.vals
        self._show_status(s)
        if ok:
            self.hist.append((now, s['rpm'][0], s['rpm'][1], link.l, link.r))
        v['cmd'].configure(text=f'{link.l:+5d} / {link.r:+5d}' + (' B' if link.brake else ''))
        v['hz'].configure(text=f'{link.status_hz()} Hz')

        if self.seq is not None:
            done = self.seq.update(s)
            end = f'（失敗: {self.seq.failed}）' if self.seq.failed else '（終わり）' if done else ' …'
            self.seq_label.configure(text=f'{self.seq_name}: ' + ' / '.join(self.seq.log) + end)
            if done:
                self.logline(f'{self.seq_name} ' + (f'失敗: {self.seq.failed}' if self.seq.failed else '終わり'))
                if self.stack_after and not self.seq.failed:
                    self.stack.pos_ms, self.stack.count, self.stack.ready = self.stack_after
                self.stack_after = None
                self.seq = None

        # 電動シリンダの推定位置
        moving = ok and 'CYL_MOVING' in s['state']
        if moving and self.cyl_dir:
            self.cyl_pos += self.cyl_dir * CYL_MM_PER_S * self.cyl_duty / 100 * dt
            self.cyl_pos = max(0.0, min(CYL_STROKE_MM, self.cyl_pos))
            self.cyl_ms_total = max(0.0, self.cyl_ms_total + self.cyl_dir * self.cyl_duty / 100 * dt * 1000)
        elif ok and self.cyl_dir and now - self.cyl_sent_t > 0.3:  # 動き終わった
            if self.cyl_dir == -1 and self.cyl_homing:
                self.cyl_pos, self.cyl_zeroed = 0.0, True
                self.cyl_ms_total = 0.0
                self.stack.pos_ms, self.stack.ready = 0, False
            self.cyl_dir = 0
            self.cyl_homing = False
        self._draw_cyl()
        self._draw_cushion()

        while self.log_seen < len(link.logs):
            self.logline('Pico: ' + link.logs[self.log_seen])
            self.log_seen += 1
        self._draw_graph()

    def _show_status(self, s):
        ok = s is not None
        for name in cm.STATE_BITS:
            on = ok and name in s['state']
            self.lamps[name].configure(bg=STATE_COLORS[name] if on else OFF_COLOR)
        for name in cm.MOTORS[:2]:
            on = ok and name in s['alarm']
            self.lamps['ALM_' + name].configure(bg='#e53935' if on else OFF_COLOR)
        v = self.vals
        if ok:
            v['v_sw'].configure(text=f"{s['v_drv_sw_mv'] / 1000:6.2f} V")
            v['v_bat'].configure(text=f"{s['v_drv_bat_mv'] / 1000:6.2f} V")
            v['v_ctrl'].configure(text=f"{s['v_ctrl_mv'] / 1000:6.2f} V")
            v['rpm'].configure(text=f"{s['rpm'][0]:+5d} / {s['rpm'][1]:+5d}")
            v['count'].configure(text=f"{s['count'][0]} / {s['count'][1]}")
            v['rxerr'].configure(text=str(s['rx_errors']))
            v['t'].configure(text=f"{s['t_ms'] / 1000:.1f} s")

    def _draw_cyl(self):
        tag = '' if self.cyl_zeroed else '（0 点未合わせ）'
        self.cyl_label.configure(text=f'推定位置 約 {self.cyl_pos:4.0f} mm　0 点から伸ばした時間 {self.cyl_ms_total:5.0f} ms（速さ 100% に換算）{tag}')
        c = self.cyl_bar
        c.delete('all')
        w = int(c['width'])
        c.create_rectangle(0, 0, w * self.cyl_pos / CYL_STROKE_MM, 26, fill='#1e88e5', width=0)
        c.create_text(4, 13, text='0', anchor='w')
        c.create_text(w - 4, 13, text=f'{CYL_STROKE_MM:.0f} mm', anchor='e')

    def _draw_graph(self):
        c = self.graph
        c.delete('all')
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 50 or not self.hist:
            return
        now = time.monotonic()
        peak = max([100] + [abs(x) for row in self.hist for x in row[1:3]])
        scale = (h / 2 - 14) / peak
        mid = h / 2
        c.create_line(0, mid, w, mid, fill='#cccccc')
        c.create_text(4, 2, anchor='nw', text=f'rpm（直近 10 秒，縦 ±{peak:.0f}）  L = 青，R = 橙', fill='#555')

        def xy(i):
            pts = []
            for row in self.hist:
                x = w - (now - row[0]) / 10.0 * w
                pts += [x, mid - row[i] * scale]
            return pts
        for i, color in ((1, '#1e88e5'), (2, '#fb8c00')):
            pts = xy(i)
            if len(pts) >= 4:
                c.create_line(*pts, fill=color, width=2)

    def logline(self, text):
        stamp = datetime.datetime.now().strftime('%H:%M:%S')
        self.log.configure(state='normal')
        self.log.insert('end', f'{stamp}  {text}\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def on_close(self):
        save_config(self.cfg)
        self.disconnect()
        if self.auto:  # 標準入力が閉じると，auto_run.py が ROS ごと止めて終わる
            self.auto.stop()
        if self.cam:
            self.cam.stop()
        if self.voice:
            self.voice.stop()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', help='開くポート（省略時は /dev/chair_mcu か /dev/ttyACM*）')
    ap.add_argument('--connect', action='store_true', help='起動したらすぐ接続する')
    a = ap.parse_args()
    root = tk.Tk()
    app = App(root, a.port)
    if a.connect:
        root.after(200, app.toggle_connect)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        app.on_close()


if __name__ == '__main__':
    main()
