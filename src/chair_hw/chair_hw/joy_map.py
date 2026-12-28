"""コントローラ（sensor_msgs/Joy）→ 手動の走行・シリンダ・サービスの呼び出し．"""
from dataclasses import dataclass


@dataclass
class JoyConfig:
    axis_linear: int = 1          # 左スティック 上下 → 前後
    axis_angular: int = 2         # 右スティック 左右 → 旋回
    sign_linear: float = 1.0      # 上に倒して前進にならなければ -1
    sign_angular: float = 1.0     # 左に倒して左旋回にならなければ -1
    max_linear_mps: float = 0.2   # ふつうの最高速度
    max_angular_rps: float = 1.0
    turbo_linear_mps: float = 0.5  # 速くするボタンかトリガを押している間
    turbo_angular_rps: float = 2.0
    deadzone: float = 0.1
    button_deadman: int = 9       # L1：押している間だけ走る・射出機構を動かせる
    button_turbo: int = 10        # R1（-1 で使わない）
    axis_turbo: int = -1          # トリガで速くする．
    button_eject: int = 1         # ○ 射出
    button_arm: int = 3           # △ 押し上げる
    button_reload: int = 0        # × 座布団を入れられるようにする（リンクを戻して縮める）
    button_loaded: int = 2        # □ 座布団を入れたことを behavior に伝える
    button_cyl_up: int = 11       # 十字キー 上：押している間シリンダを伸ばす
    button_cyl_down: int = 12     # 十字キー 下：縮める
    button_auto: int = 6          # OPTIONS（L1 と一緒に）：AUTO
    button_manual: int = 4        # SHARE：MANUAL（いつでも．止めたいとき）
    button_reset: int = 5         # PS（L1 と一緒に）：非常停止のあとの復帰
    button_taunt: int = 14        # 十字キー 右：しゃべる
    button_taunt_fixed: int = 13  # 十字キー 左：しゃべる
    button_voice_shift: int = -1  # 押しながら十字キーで手で出すセリフ


# ボタン → (呼ぶサービス, L1 が要るか, MANUAL のときだけか)
ACTIONS = {
    'eject': ('ejector/fire', False, True),   # サーボで投げてリンクを戻すだけ（押し上げはしない）
    'arm': ('ejector/arm', True, True),
    'reload': ('ejector/reload', True, True),
    'loaded': ('behavior/reload', False, True),
    'auto': ('behavior/auto', True, False),
    'manual': ('behavior/manual', False, False),
    'reset': ('behavior/reset', True, False),
}

# しゃべるボタン → voice/taunt の kind（TauntEvent．9 = KIND_BUTTON（画像を見て煽る），10 = KIND_BUTTON_FIXED（決まったセリフ））
TAUNTS = {'taunt': 9, 'taunt_fixed': 10}
# R1を押しながら十字キー → kind．
SHIFT_TAUNTS = {'cyl_up': 5, 'cyl_down': 6, 'taunt': 7, 'taunt_fixed': 8}


@dataclass
class JoyOutput:
    linear: float = 0.0
    angular: float = 0.0
    cyl: int = 0              # +1 伸ばす，-1 縮める，0 止める
    deadman: bool = False     # L1 を押している
    services: tuple = ()      # 今回押されたボタンで呼ぶサービス
    refused: tuple = ()       # 押されたが条件を満たさなかったもの (名前, 理由)
    taunts: tuple = ()        # 今回押されたしゃべるボタンの kind


def _get(seq, i, default=0):
    return seq[i] if 0 <= i < len(seq) else default


def _shape(v, deadzone):
    """デッドゾーンを除いて 0〜1 に伸ばし直す"""
    a = abs(v)
    if a <= deadzone:
        return 0.0
    x = min(1.0, (a - deadzone) / (1.0 - deadzone))
    return (x * x) * (1 if v > 0 else -1)


class JoyMapper:
    def __init__(self, cfg: JoyConfig):
        self.cfg = cfg
        self.prev = []

    def update(self, axes, buttons, state: str) -> JoyOutput:
        """axes・buttons: Joy の値．"""
        c = self.cfg
        out = JoyOutput()
        deadman = bool(_get(buttons, c.button_deadman))
        manual = state == 'MANUAL'
        out.deadman = deadman
        if deadman:
            turbo = bool(_get(buttons, c.button_turbo)) or abs(_get(axes, c.axis_turbo, 0.0)) > 0.5
            lin_max = c.turbo_linear_mps if turbo else c.max_linear_mps
            ang_max = c.turbo_angular_rps if turbo else c.max_angular_rps
            out.linear = c.sign_linear * lin_max * _shape(_get(axes, c.axis_linear, 0.0), c.deadzone)
            out.angular = c.sign_angular * ang_max * _shape(_get(axes, c.axis_angular, 0.0), c.deadzone)
        shift = bool(_get(buttons, c.button_voice_shift))
        if manual and not shift:
            up, down = _get(buttons, c.button_cyl_up), _get(buttons, c.button_cyl_down)
            out.cyl = 1 if up and not down else -1 if down and not up else 0
        services, refused = [], []
        for name, (srv, need_deadman, need_manual) in ACTIONS.items():
            i = getattr(c, f'button_{name}')
            if not (_get(buttons, i) and not _get(self.prev, i)):
                continue  # 押した瞬間だけ
            if need_deadman and not deadman:
                refused.append((name, 'L1 と一緒に押す'))
            elif need_manual and not manual:
                refused.append((name, f'MANUAL のときだけ（今は {state or "不明"}）'))
            else:
                services.append(srv)
        out.services, out.refused = tuple(services), tuple(refused)
        out.taunts = tuple(kind for name, kind in (SHIFT_TAUNTS if shift else TAUNTS).items()
                           if _get(buttons, getattr(c, f'button_{name}')) and not _get(self.prev, getattr(c, f'button_{name}')))
        self.prev = list(buttons)
        return out
