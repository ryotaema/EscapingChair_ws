"""chair_gui.py 用：コントローラ（F310 / PS など）を pygame（SDL の GameController）で読む．ROS は使わない．

割り当ては ROS の joy_teleop（joy.yaml）と同じ：
  LB / L1 を押しながら 左スティック上下で前後，右スティック左右で旋回．LT / L2 を半分より深く引くと速く
  十字キー上 / 下      押している間シリンダを伸ばす / 縮める
  B / ○                射出（サーボで投げてリンクを戻す）
  十字キー右 / 左      しゃべる（voice.yaml の button：画像を見て煽る / button_fixed：決まったセリフ．音声タブか自動運転でしゃべる設定のとき）
  RB / R1 ＋十字キー   上 あいさつ / 下 お別れ / 右 お礼 / 左 自己紹介（同上．押している間シリンダは動かない）
  自動運転タブの MANUAL で LB＋A 補充準備，X 補充登録，LB＋Y 押し上げ
  自動運転の MANUAL でも，走行・十字キー上下のシリンダ・B の射出は同じ（GUI が auto_run.py を通して ROS に渡す）
  LB＋START  自動運転の起動，MANUAL で押し直すと AUTO 開始．BACK で MANUAL
pygame が無いとき・コントローラがつながっていないときは何もしない（GUI はそのまま使える）．
"""
import os
import time
from dataclasses import dataclass

os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
try:
    import pygame
    import pygame._sdl2.controller as sdl_ctl
except ImportError:  # pygame が無い
    pygame = None

DEADZONE = 0.1
# 十字キー（上，下，右，左）→ しゃべる kind（-1 = しゃべらない）．joy_map.py の TAUNTS・SHIFT_TAUNTS と同じ
SAY = (-1, -1, 9, 10)
SHIFT_SAY = (5, 6, 7, 8)   # RB を押しながら：あいさつ，お別れ，お礼，自己紹介
RESCAN_S = 1.0   # つながっていないとき，これごとに探し直す


@dataclass
class PadState:
    deadman: bool = False    # LB
    linear: float = 0.0      # -1〜1（前進が ＋）
    angular: float = 0.0     # -1〜1（左旋回が ＋）
    turbo: bool = False      # LT
    cyl: int = 0             # +1 伸ばす，-1 縮める
    fire: bool = False       # B を押した瞬間
    auto: bool = False
    manual: bool = False
    cushion: str = ""
    say: int = -1            # しゃべるボタンを押した瞬間の kind（9 = 画像を見て煽る，10 = 決まったセリフ，5〜8 = 手で出すセリフ，-1 = なし）


def shape(v, deadzone=DEADZONE):
    """デッドゾーンを除いて 0〜1 に伸ばし直し，2 乗にする（小さく倒したときはゆっくり）．joy_map.py と同じ"""
    a = abs(v)
    if a <= deadzone:
        return 0.0
    x = min(1.0, (a - deadzone) / (1.0 - deadzone))
    return x * x * (1 if v > 0 else -1)


def mix(s: PadState, speed_mv, sign_l, sign_r):
    """→ 左右の指令 [mV]．どちらかが speed_mv を超えるときは左右を同じ比で縮める（曲がり方を変えない）"""
    if not s.deadman:
        return 0, 0
    v, w = shape(s.linear), shape(s.angular)
    l, r = v - w, v + w
    peak = max(1.0, abs(l), abs(r))
    return int(round(sign_l * l / peak * speed_mv)), int(round(sign_r * r / peak * speed_mv))


class Pad:
    def __init__(self):
        self.ok = pygame is not None
        self.ctl = None
        self.name = ''
        self.next_scan = 0.0
        self.prev_fire = False
        self.prev_cushion = (True,) * 3
        self.prev_start = self.prev_back = True
        self.prev_dpad = (False, False, False, False)
        if self.ok:
            try:
                sdl_ctl.init()
            except Exception:  # SDL が初期化できない
                self.ok = False

    def status(self):
        if not self.ok:
            return 'コントローラ: 使えない（pip install pygame）'
        return f'コントローラ: {self.name}' if self.ctl else 'コントローラ: つながっていない'

    def _scan(self):
        now = time.monotonic()
        if now < self.next_scan:
            return
        self.next_scan = now + RESCAN_S
        sdl_ctl.quit()  # 抜き差しを拾うため，初期化し直して数え直す
        sdl_ctl.init()
        for i in range(sdl_ctl.get_count()):
            if sdl_ctl.is_controller(i):
                self.ctl = sdl_ctl.Controller(i)
                self.name = sdl_ctl.name_forindex(i) or f'#{i}'
                self.prev_cushion = (True,) * 3
                self.prev_fire = True  # つないだ瞬間に押されていても射出しない
                self.prev_start = self.prev_back = True
                self.prev_dpad = (True, True, True, True)
                return

    def poll(self) -> PadState:
        """今の状態．つながっていなければ全部 0"""
        if not self.ok:
            return PadState()
        if self.ctl is None:
            self._scan()
            if self.ctl is None:
                return PadState()
        try:
            sdl_ctl.update()
            c = self.ctl
            if not c.attached():
                raise pygame.error('外れた')
            ax = lambda a: c.get_axis(a) / 32767.0
            b = c.get_button
            fire = bool(b(pygame.CONTROLLER_BUTTON_B))
            start = bool(b(pygame.CONTROLLER_BUTTON_START))
            back = bool(b(pygame.CONTROLLER_BUTTON_BACK))
            s = PadState(deadman=bool(b(pygame.CONTROLLER_BUTTON_LEFTSHOULDER)),
                         linear=-ax(pygame.CONTROLLER_AXIS_LEFTY),     # SDL は下が ＋
                         angular=-ax(pygame.CONTROLLER_AXIS_RIGHTX),   # SDL は右が ＋
                         turbo=ax(pygame.CONTROLLER_AXIS_TRIGGERLEFT) > 0.5,
                         fire=fire and not self.prev_fire)
            dpad = tuple(bool(b(k)) for k in (pygame.CONTROLLER_BUTTON_DPAD_UP, pygame.CONTROLLER_BUTTON_DPAD_DOWN,
                                              pygame.CONTROLLER_BUTTON_DPAD_RIGHT, pygame.CONTROLLER_BUTTON_DPAD_LEFT))
            shift = bool(b(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER))
            up, down = dpad[0], dpad[1]
            if not shift:  # RB を押している間，十字キーはしゃべるだけ
                s.cyl = 1 if up and not down else -1 if down and not up else 0
            kinds = SHIFT_SAY if shift else SAY
            for pressed, was, kind in zip(dpad, self.prev_dpad, kinds):
                if pressed and not was and kind >= 0:
                    s.say = kind
                    break
            self.prev_dpad = dpad
            s.manual = back and not self.prev_back
            s.auto = (s.deadman and start and not self.prev_start and not back and not fire
                      and not any(dpad) and not shape(s.linear) and not shape(s.angular))
            buttons = tuple(bool(b(k)) for k in (pygame.CONTROLLER_BUTTON_A, pygame.CONTROLLER_BUTTON_X,
                                                  pygame.CONTROLLER_BUTTON_Y))
            if any(buttons):
                s.auto = False
                if any(down and not was for down, was in zip(buttons, self.prev_cushion)) and not back:
                    if (sum(buttons) != 1 or fire or start or shift or any(dpad)
                            or shape(s.linear) or shape(s.angular)):
                        s.cushion = 'blocked'
                    else:
                        s.cushion = ('ejector_reload', 'reload', 'ejector_arm')[buttons.index(True)]
            self.prev_cushion = buttons
            self.prev_start, self.prev_back = start, back
            self.prev_fire = fire
            return s
        except pygame.error:
            self.ctl, self.name = None, ''
            return PadState()
