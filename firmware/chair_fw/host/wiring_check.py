#!/usr/bin/env python3
"""配線後の動作チェック（段 2〜8）を対話で進める PC 側のツール．

通電の前の確認（テスターだけで行うもの）と電源キット単体の確認は，このツールの前に済ませておく．
このツールは手順を 1 つずつ表示し，STATUS を見て自動で判定できるものは判定し，
テスターで測った値を入力すると比べて記録する．結果は bench_results/（git 管理外）に Markdown で残す．

例:
  python3 host/wiring_check.py              # 段 2 から
  python3 host/wiring_check.py --stage 4    # 段 4 から
  python3 host/wiring_check.py --only 7     # 段 7 だけ
  python3 host/wiring_check.py --port /dev/ttyACM0

各項目では Enter で進む，s で飛ばす，q で終わる（どこで終わっても出力は止めてから閉じる）．
動いている間は CMD_DRIVE を 50 Hz で送り続けるので，Pico は通信断にならない．
"""
import argparse
import datetime
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chair_mcu as cm  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RESULT_DIR = os.path.normpath(os.path.join(HERE, '..', 'bench_results'))


class Link(threading.Thread):
    """Pico との通信を裏で回す．CMD_DRIVE（50 Hz）と CMD_SHOOT（1 Hz）を送り続け，最新の STATUS を持つ．"""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.mcu = cm.Mcu(port)
        self.lock = threading.Lock()
        self.l = self.r = 0
        self.brake = False
        self.shoot_mode = 0
        self.heartbeat = True
        self.status = None
        self.status_t = 0.0
        self.info = None
        self.logs = []
        self.running = True

    def run(self):
        next_drive = next_shoot = time.monotonic()
        while self.running:
            now = time.monotonic()
            with self.lock:
                if self.heartbeat and now >= next_drive:
                    self.mcu.drive(self.l, self.r, self.brake)
                    next_drive = now + 0.02
                if self.heartbeat and now >= next_shoot:
                    self.mcu.shoot(self.shoot_mode)
                    next_shoot = now + 1.0
            for f in self.mcu.poll(0.005):
                t, _, p = f
                if t == cm.MSG_STATUS and len(p) == cm.struct.calcsize(cm.STATUS_FMT):
                    self.status = cm.decode_status(p)
                    self.status_t = time.monotonic()
                elif t == cm.MSG_INFO:
                    self.info = cm.describe(f)
                elif t == cm.MSG_LOG:
                    self.logs.append(cm.describe(f))

    # ---- 指令 ----
    def drive(self, l, r, brake=False):
        with self.lock:
            self.l, self.r, self.brake = l, r, brake

    def shoot(self, mode):
        with self.lock:
            self.shoot_mode = mode
            self.mcu.shoot(mode)

    def servo(self, us):
        with self.lock:
            self.mcu.servo(us)

    def cyl(self, action, ms=0, duty=100):
        with self.lock:
            self.mcu.cyl(action, ms, duty)

    def alarm_reset(self):
        with self.lock:
            self.mcu.send(cm.MSG_CMD_ALARM_RESET)

    def get_info(self, timeout=1.0):
        self.info = None
        with self.lock:
            self.mcu.send(cm.MSG_GET_INFO)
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
            self.drive(0, 0)
            self.shoot(0)
            self.cyl('stop')
            self.servo(0)
            time.sleep(0.1)
        except OSError:
            pass

    def close(self):
        self.safe_stop()
        self.running = False
        self.join(timeout=0.5)
        self.mcu.close()


def line(s):
    if s is None:
        return 'STATUS が来ていない'
    return (f"state={','.join(s['state']) or '-'}  alarm={','.join(s['alarm']) or '-'}  rpm={s['rpm']}  "
            f"V sw/bat/ctrl={s['v_drv_sw_mv']/1000:.2f}/{s['v_drv_bat_mv']/1000:.2f}/{s['v_ctrl_mv']/1000:.2f}")


class Quit(Exception):
    pass


class Session:
    def __init__(self, link, out_path):
        self.link = link
        self.out_path = out_path
        self.rows = []  # (段, 項目, 期待, 結果, 判定)
        self.notes = []

    # ---- 入出力 ----
    def ask(self, prompt):
        try:
            a = input(prompt).strip()
        except EOFError:
            raise Quit()
        if a.lower() == 'q':
            raise Quit()
        return a

    def record(self, stage, item, expect, result, ok):
        mark = {True: 'OK', False: 'NG', None: '—'}[ok]
        self.rows.append((stage, item, expect, result, mark))
        print(f'    → {mark}  {result}')
        self.save()

    def save(self):
        os.makedirs(os.path.dirname(self.out_path), exist_ok=True)
        with open(self.out_path, 'w') as f:
            f.write(f'# 配線後の動作チェックの記録\n\n日時: {self.started}\n\n')
            if self.link.info:
                f.write(f'ファーム: {self.link.info}\n\n')
            f.write('| 段 | 項目 | 期待 | 結果 | 判定 |\n|---|---|---|---|---|\n')
            for r in self.rows:
                f.write('| ' + ' | '.join(str(x).replace('|', '/') for x in r) + ' |\n')
            if self.notes:
                f.write('\n## メモ\n\n' + ''.join(f'- {n}\n' for n in self.notes))

    def header(self, stage, title, fuses, prep):
        print('\n' + '=' * 70)
        print(f'段 {stage}　{title}')
        print(f'ヒューズ: {fuses}')
        for p in prep:
            print(f'  ・{p}')
        print('=' * 70)
        self.ask('準備ができたら Enter（q で終わる）> ')

    def watch(self, secs, label=''):
        """secs 秒，STATUS を 0.5 秒ごとに表示する"""
        end = time.monotonic() + secs
        while time.monotonic() < end:
            print(f'    {label}{line(self.link.fresh_status())}', flush=True)
            time.sleep(0.5)

    def wait_status(self, cond, secs):
        """cond(status) が真になるまで最大 secs 秒待つ"""
        end = time.monotonic() + secs
        while time.monotonic() < end:
            s = self.link.fresh_status()
            if s is not None and cond(s):
                return s
            time.sleep(0.05)
        return self.link.fresh_status()

    def yesno(self, stage, item, expect):
        a = self.ask(f'  {item}\n    期待: {expect}\n    y = できた / n = できない / s = 飛ばす > ')
        if a.lower() == 's':
            self.record(stage, item, expect, '飛ばした', None)
        else:
            self.record(stage, item, expect, 'はい' if a.lower().startswith('y') else 'いいえ', a.lower().startswith('y'))

    def measure(self, stage, item, expect, lo, hi, unit='V'):
        while True:
            a = self.ask(f'  {item}\n    期待: {expect}\n    テスターの値 [{unit}]（s = 飛ばす）> ')
            if a.lower() == 's':
                self.record(stage, item, expect, '飛ばした', None)
                return None
            try:
                v = float(a)
            except ValueError:
                print('    数字で入れてください')
                continue
            self.record(stage, item, expect, f'{v:g} {unit}', lo <= v <= hi)
            return v

    def zero_then(self):
        """0 の指令を送って WAIT_ZERO を解く"""
        self.link.drive(0, 0)
        time.sleep(0.2)

    def compare_adc(self, stage, item, key, meter_v):
        s = self.link.fresh_status()
        if s is None or meter_v is None:
            self.record(stage, item, '差 5% 以内', 'STATUS かテスターの値が無い', None)
            return
        adc = s[key] / 1000
        if meter_v <= 0.5:
            self.record(stage, item, '差 5% 以内', f'ADC {adc:.2f} V / テスター {meter_v:g} V（電圧が低くて比べられない）', None)
            return
        k = meter_v / adc if adc > 0 else float('inf')
        ok = abs(k - 1) <= 0.05
        self.record(stage, item, '差 5% 以内', f'ADC {adc:.2f} V / テスター {meter_v:g} V（係数 {k:.3f}）', ok)
        if not ok and adc > 0:
            self.notes.append(f'{key}: テスター / ADC = {k:.3f}．board.h の ADC_VREF_MV を {round(3300 * k)} にするか，係数で直す')

    # ---- 各段 ----
    def stage2(self):
        self.header(2, '制御の電気だけ', '制御 LiPo の 5A だけ．駆動電池はつながない',
                    ['Pico だけ挿す（TBD62083・MCP4922 はまだ）', 'PC → USB アイソレータ → Pico'])
        info = self.link.get_info()
        self.record(2, 'INFO の応答', 'proto=1 と fw の版', info or '応答なし', bool(info and 'proto=1' in info))
        s = self.wait_status(lambda s: True, 1.0)
        self.record(2, 'STATUS が 50 Hz で来る', '来る', '来ている' if s else '来ない', s is not None)
        if s:
            print(f'    {line(s)}')
            self.record(2, '何もつないでいない状態のアラーム', '4 台ともアラーム（安全側）', ','.join(s['alarm']) or 'なし', len(s['alarm']) == 4)
        self.measure(2, 'Pico の 3V3（36 番）と GND', '3.25〜3.35 V', 3.25, 3.35)
        v = self.measure(2, 'J1-1（電池）と J1-3（GND）', '制御 LiPo の電圧（6.6〜8.4 V）', 6.6, 8.45)
        self.compare_adc(2, '制御 LiPo の電圧：ADC とテスター', 'v_ctrl_mv', v)
        self.measure(2, '5V の電流（テスターを J1-2 に直列）', '0.5 A よりずっと小さい', 0.0, 0.5, 'A')
        self.yesno(2, '10 分後の SI-8050S の U1', '触っていられる熱さ')

    def stage3(self):
        self.header(3, '入出力（ドライバの電源は入れない）', '制御 LiPo の 5A だけ',
                    ['制御 LiPo を外して TBD62083 ×2・MCP4922 を挿す（切り欠きの向き）',
                     'CN2 のケーブルはドライバから外す',
                     '4 台全部の ALARM を GND に落とす：J5・J7・J9・J11 の 1 番 ↔ 同じ XH の 3 番（デュポンのメス-メス線）'])
        s = self.wait_status(lambda s: not s['alarm'], 2.0)
        self.record(3, 'ALARM を GND に落としたあとのアラーム', 'なし', ','.join(s['alarm']) if s else 'STATUS なし', bool(s) and not s['alarm'])
        print('\n  走行の出力を 500 / −500 mV にします．出しているあいだに測ってください．')
        self.zero_then()
        self.link.drive(500, -500)
        time.sleep(0.5)
        self.measure(3, 'J5-5（DRV_L の VRM）と J5-3', '約 0.5 V', 0.4, 0.6)
        self.measure(3, 'J7-5（DRV_R の VRM）と J7-3', '約 0.5 V', 0.4, 0.6)
        self.yesno(3, 'J6-5（DRV_L の START/STOP）と GND を抵抗モードで', 'ほぼ 0 Ω')
        self.yesno(3, 'J6-3（CW/CCW）を DRV_L と J8-3（DRV_R）で比べる', '片方がほぼ 0 Ω，もう片方が開放（向きが逆）')
        self.link.drive(0, 0)
        time.sleep(0.5)
        self.yesno(3, '指令を 0 にしたあとの J6-5 と GND', '開放に戻る')
        print('\n  シューターを運転にします．')
        self.link.shoot(1)
        time.sleep(0.5)
        self.yesno(3, 'J10-5・J12-5（シューターの START/STOP）と GND', 'どちらもほぼ 0 Ω')
        self.link.shoot(0)
        self.link.alarm_reset()
        s = self.wait_status(lambda s: 'ALARM_RESETTING' in s['state'], 1.0)
        self.record(3, 'アラーム解除（reset）', 'ALARM_RESETTING が一度立つ', '立った' if s and 'ALARM_RESETTING' in s['state'] else '見えなかった', None)
        print('\n  サーボに 1500 µs を出します（JP3 は 1-2）．')
        self.link.servo(1500)
        time.sleep(0.3)
        self.measure(3, 'J4-3 と J4-1（直流電圧）', '約 0.25 V（1.5 ms ÷ 20 ms × 3.3 V）', 0.18, 0.32)
        self.link.servo(0)
        print('\n  USB を抜いてみてください（抜いたら，挿し直してからこのツールを --stage 4 で起動し直す）．')
        self.yesno(3, 'USB を抜いたときの Pico の LED', 'ゆっくり点滅（通信断）')
        self.notes.append('段 3 のあと，ALARM を GND に落とした線を外す')

    def stage4(self):
        self.header(4, '動力の幹線（モーターはまだ回さない）',
                    'MAXI 60A，インラインの 3A（コイル），ヒューズボックスの 5（5A）．15A ×4 と 6 は抜く',
                    ['サーボの電源の線は外しておく（ボックスの 5 は J2-2 の電圧を測るために挿す）',
                     '段 3 で ALARM を GND に落とした線を外す',
                     '非常停止ボタンを押した状態で XT90 をつなぐ'])
        s = self.wait_status(lambda s: 'ESTOP' in s['state'], 2.0)
        self.record(4, 'ボタンを押している', 'ESTOP が立つ．V bat ≒ 電池，V sw ≒ 0', line(s), bool(s) and 'ESTOP' in s['state'])
        vb = self.measure(4, 'XT90 の ＋ と −（電池の電圧）', '22〜25.2 V', 21.0, 25.3)
        self.compare_adc(4, 'リレーの前の電圧：ADC1 とテスター', 'v_drv_bat_mv', vb)
        self.ask('  ボタンを回して戻してください（カチッと鳴る）．戻したら Enter > ')
        s = self.wait_status(lambda s: 'DRIVE_POWER' in s['state'], 2.0)
        self.record(4, 'ボタンを戻した', 'DRIVE_POWER が立つ．ESTOP が消える', line(s), bool(s) and 'DRIVE_POWER' in s['state'] and 'ESTOP' not in s['state'])
        vs = self.measure(4, 'ヒューズボックスの ＋ と − のスタッド', '電池の電圧', 21.0, 25.3)
        self.compare_adc(4, 'リレーの後ろの電圧：ADC0 とテスター', 'v_drv_sw_mv', vs)
        ok_all = True
        for i in range(5):
            self.ask(f'  [{i + 1}/5] ボタンを押して Enter > ')
            s = self.wait_status(lambda s: 'ESTOP' in s['state'], 1.5)
            a = bool(s) and 'ESTOP' in s['state']
            self.ask(f'  [{i + 1}/5] ボタンを戻して Enter > ')
            s = self.wait_status(lambda s: 'DRIVE_POWER' in s['state'], 1.5)
            b = bool(s) and 'DRIVE_POWER' in s['state']
            print(f'    押す: {"ESTOP" if a else "立たない"}  戻す: {"DRIVE_POWER" if b else "立たない"}')
            ok_all &= a and b
        self.record(4, 'ボタンを 5 回くり返す', '毎回 ESTOP と DRIVE_POWER が切り替わる', '全部切り替わった' if ok_all else '切り替わらない回があった', ok_all)
        self.ask('  ボタンの線を 1 本外して Enter > ')
        s = self.wait_status(lambda s: 'ESTOP' in s['state'], 1.5)
        self.record(4, 'ボタンの線を外す', 'ESTOP が立つ（線が抜けても止まる）', line(s), bool(s) and 'ESTOP' in s['state'])
        self.ask('  線を戻してから，ボタンを押した状態にして Enter > ')

    def stage5(self):
        self.header(5, '12V と電動シリンダ', '段 4 のものに，ヒューズボックスの 6（3A）を足す',
                    ['シリンダは何にも当たらない状態にする', 'ボタンを押した状態で 3A を挿し，挿したらボタンを戻す'])
        self.measure(5, 'J13-1（下）と J13-2', '12 V 前後', 11.4, 12.6)
        self.zero_then()
        print('  端まで縮めます（約 2 秒）．')
        self.link.cyl('retract', 0)
        self.watch(2.5)
        self.yesno(5, 'cyl retract（端まで）', '縮んで端で止まる．ここを 0 とする')
        self.link.cyl('extend', 500)
        self.watch(1.2)
        self.yesno(5, 'cyl extend 500 ms', '約 5 cm 伸びて止まる')
        self.link.cyl('retract', 500)
        self.watch(1.2)
        self.yesno(5, 'cyl retract 500 ms', '同じだけ縮む')
        self.ask('  これから端まで伸ばします．動き出したらボタンを押してください．Enter で開始 > ')
        self.link.cyl('extend', 0)
        s = self.wait_status(lambda s: 'ESTOP' in s['state'], 5.0)
        self.link.cyl('stop')
        self.record(5, '動かしている最中にボタン', '止まる（ESTOP）', line(s), None)
        self.yesno(5, 'シリンダは止まったか', '止まった')
        self.notes.append('伸びと縮みが逆なら J14 の 1 番（黒）と 2 番（赤）を入れ替える（ファームは変えない）')
        self.ask('  ボタンを戻して，シリンダを縮めておく（このあと cyl retract を送ります）．Enter > ')
        self.zero_then()
        self.link.cyl('retract', 0)
        time.sleep(2.0)

    def stage6(self):
        self.header(6, 'サーボ', '段 5 のまま．サーボの電源の線をつなぐ',
                    ['ホーンを機構から外すか，機構に当たらない位置で試す（270° 回る）',
                     'ボタンを押した状態でサーボの電源をつなぐ'])
        self.link.servo(1500)
        self.ask('  1500 µs を出しました．ボタンを戻して Enter > ')
        time.sleep(0.5)
        self.yesno(6, 'servo 1500', '中央に動いて止まる．うなり・振動がない')
        for us in (1300, 1000, 1700, 2000, 1500):
            self.link.servo(us)
            print(f'    servo {us}')
            time.sleep(1.0)
        self.yesno(6, 'servo 1000 → 2000', '滑らかに動く')
        d = self.ask('  1000 → 2000 で回った向き（軸から見て cw / ccw，分からなければ Enter）> ')
        self.record(6, '1000 → 2000 の向き', '記録', d or '未記録', None)
        self.link.servo(0)
        time.sleep(0.3)
        self.yesno(6, 'servo 0（パルスを止める）', '力が抜ける')
        self.notes.append('3.3V の信号で動かないとき: JP3 を 2-3 に付け替え，board.h の SERVO_INVERT を 1 にしてビルドし直す')

    def stage7(self):
        self.header(7, 'ドライバとモーターを 1 台ずつ', '段 6 のものに，試す台の 15A を 1 本だけ足す',
                    ['車輪を床から浮かせる', 'CN2 のケーブルは試す台だけ挿す', 'ボタンを押した状態で 15A を挿し，挿したらボタンを戻す'])
        for i, name in enumerate(cm.MOTORS):
            a = self.ask(f'\n  --- {name} を試しますか？（Enter = はい，s = 飛ばす）> ')
            if a.lower() == 's':
                continue
            self.ask(f'  {name} の 15A と CN2 を挿し，ボタンを戻して Enter > ')
            s = self.wait_status(lambda s: name not in s['alarm'], 2.0)
            self.record(7, f'{name} のアラーム', 'なし', ','.join(s['alarm']) if s else 'STATUS なし', bool(s) and name not in s['alarm'])
            if s and name in s['alarm']:
                self.notes.append(f'{name}: アラーム．ドライバの LED の点滅回数を見る（2 過負荷，3 センサー，4 過電圧，5 不足電圧，6 過速度）')
                continue
            self.zero_then()
            rpms, vmax = [], 0
            for mv in (500, -500):
                if i < 2:
                    l, r = (mv, 0) if i == 0 else (0, mv)
                    self.link.drive(l, r)
                elif mv > 0:
                    self.link.shoot(1)
                else:
                    break  # シューターは向きを基板の JP1/JP2 で決めるので 1 方向だけ
                peak = 0
                end = time.monotonic() + 3.0
                while time.monotonic() < end:
                    s = self.link.fresh_status()
                    if s:
                        peak = max(peak, abs(s['rpm'][i]))
                        vmax = max(vmax, s['v_drv_sw_mv'])
                    time.sleep(0.05)
                rpms.append(peak)
                self.link.drive(0, 0)
                self.link.shoot(0)
                time.sleep(2.0)
            ok = all(r > 0 for r in rpms)
            self.record(7, f'{name} を 500 mV で回す', '回る（rpm > 0）', f'rpm {rpms}', ok)
            d = self.ask(f'  {name} の ＋ の向き（軸から見て cw / ccw）> ')
            self.record(7, f'{name} の ＋ の向き', '記録', d or '未記録', None)
            if i < 2:
                l, r = (500, 0) if i == 0 else (0, 500)
                self.link.drive(l, r)
                time.sleep(2.0)
                self.link.drive(0, 0, brake=True)
                t0 = time.monotonic()
                while time.monotonic() - t0 < 3.0:
                    s = self.link.fresh_status()
                    if s:
                        vmax = max(vmax, s['v_drv_sw_mv'])
                    time.sleep(0.05)
                self.link.drive(0, 0)
                self.yesno(7, f'{name} の瞬時停止', 'すぐ止まる')
            self.record(7, f'{name} を回したときの V sw の最大', '26.4 V 以下（27.6 V で過電圧アラーム）', f'{vmax / 1000:.2f} V', vmax <= 26400)
            self.yesno(7, f'{name} の 2200µF とドライバ', '熱くない，膨らんでいない')

    def stage8(self):
        self.header(8, '全部つないで止まり方を確かめる', '全部挿す', ['車輪は浮かせたまま', 'ボタンを手元に'])
        self.zero_then()
        self.ask('  左右を 500 mV で回します．回り出したらボタンを押してください．Enter で開始 > ')
        self.link.drive(500, 500)
        s = self.wait_status(lambda s: 'ESTOP' in s['state'], 10.0)
        self.record(8, '回している最中にボタン', 'ESTOP．惰性で止まる', line(s), bool(s) and 'ESTOP' in s['state'])
        self.ask('  指令は 500 のままです．ボタンを戻して Enter > ')
        time.sleep(1.0)
        s = self.link.fresh_status()
        self.record(8, 'ボタンを戻す（指令は 500 のまま）', 'WAIT_ZERO で回り出さない', line(s), bool(s) and 'WAIT_ZERO' in s['state'] and not any(s['rpm'][:2]))
        self.link.drive(0, 0)
        time.sleep(0.3)
        self.link.drive(500, 500)
        time.sleep(2.0)
        s = self.link.fresh_status()
        self.record(8, '0 を送ってから 500', '回り出す', line(s), bool(s) and any(s['rpm'][:2]))
        self.link.drive(0, 0)
        time.sleep(2.0)
        print('\n  次は通信断の試験です．このあと CMD_DRIVE を止めます（ケーブルを抜くのと同じ）．')
        self.zero_then()
        self.link.drive(500, 500)
        time.sleep(2.0)
        with self.link.lock:
            self.link.heartbeat = False
        time.sleep(1.0)
        with self.link.lock:
            self.link.heartbeat = True
            self.link.l = self.link.r = 0
        s = self.wait_status(lambda s: True, 1.0)
        self.record(8, 'CMD_DRIVE を止める（通信断）', 'CMD_TIMEOUT が立ち，減速して止まる', line(s), bool(s) and ('CMD_TIMEOUT' in s['state'] or 'WAIT_ZERO' in s['state']))
        self.yesno(8, '通信断で止まったか（目で）', '200 ms ほどで減速して止まった')
        self.yesno(8, '回している最中に制御 LiPo を抜く（手で）', '走行は瞬時，シューターは減速して止まる，シリンダは止まる')
        self.yesno(8, 'ROS の behavior を起動してボタンを押す（手で）', 'EMERGENCY に入る')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/chair_mcu' if os.path.exists('/dev/chair_mcu') else '/dev/ttyACM0')
    ap.add_argument('--stage', type=int, default=2, choices=range(2, 9), help='この段から始める')
    ap.add_argument('--only', type=int, choices=range(2, 9), help='この段だけ行う')
    ap.add_argument('--out', help='記録の Markdown（既定: bench_results/wiring_check_日時.md）')
    a = ap.parse_args()

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = a.out or os.path.join(RESULT_DIR, f'wiring_check_{stamp}.md')
    try:
        link = Link(a.port)
    except OSError as e:
        sys.exit(f'{a.port} を開けません: {e}\nPico が USB でつながっているか，--port を確かめてください')
    link.start()
    ses = Session(link, out)
    ses.started = datetime.datetime.now().strftime('%Y-%m-%d %H:%M')
    stages = [a.only] if a.only else list(range(a.stage, 9))
    try:
        for st in stages:
            getattr(ses, f'stage{st}')()
        print('\n全部の段が終わりました．ボタンを押し，XT90 と制御 LiPo を外してください．')
    except (Quit, KeyboardInterrupt):
        print('\n途中で終わりました．出力は止めました．')
    finally:
        link.close()
        ses.save()
        ng = [r for r in ses.rows if r[4] == 'NG']
        print(f'記録: {out}')
        if ng:
            print('NG の項目:')
            for r in ng:
                print(f'  段 {r[0]}  {r[1]}  ({r[3]})')
        if ses.notes:
            print('メモ:')
            for n in ses.notes:
                print(f'  {n}')


if __name__ == '__main__':
    main()
