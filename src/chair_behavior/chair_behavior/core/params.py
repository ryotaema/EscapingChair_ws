"""behavior の閾値・時間パラメータ。ROS パラメータとして同名で上書きできる。

値はすべて暫定。実機・実カメラで調整する。
"""
from dataclasses import dataclass


@dataclass
class BehaviorParams:
    tick_rate_hz: float = 20.0
    autostart: bool = False  # true なら起動直後に AUTO へ（通常は MANUAL で待機）

    # --- 入力の鮮度 ---
    perception_timeout_s: float = 0.5  # これより古い認識結果は「人なし」扱い
    safety_timeout_s: float = 0.5      # 安全系の受信が途絶えたら EMERGENCY
    manual_cmd_timeout_s: float = 0.5

    # --- デバウンス（認識結果のフレーム数） ---
    detect_on_frames: int = 3
    detect_off_frames: int = 15
    near_on_frames: int = 3
    near_off_frames: int = 10
    sit_sign_on_frames: int = 5    # 誤射出防止のため厳しめ
    sit_sign_off_frames: int = 3
    seated_on_frames: int = 10
    seat_confirm_distance_m: float = 0.0  # 0 なら姿勢のみで着席を確定する
    on_floor_on_frames: int = 5

    # --- 距離（ヒステリシス） ---
    wary_distance_m: float = 1.2
    wary_hysteresis_m: float = 0.3  # 解除は wary_distance_m + これ

    # --- 状態の時間 ---
    watch_min_s: float = 1.0        # WATCH に入ってすぐ WARY に戻らない（フェイント直後の往復防止。暫定）
    wary_timeout_s: float = 5.0     # WARY のまま座らなければフェイント扱い
    observe_timeout_s: float = 4.0
    cooldown_s: float = 3.0

    # --- 逃走（ESCAPE の BT） ---
    escape_linear_mps: float = -0.5   # 負 = 後退（座面の前に人がいる想定）。要確認
    escape_angular_rps: float = 0.0
    escape_duration_s: float = 1.5    # 暫定: 時間ベース。オドメトリ導入後に距離ベースへ
    eject_delay_s: float = 0.0        # 逃走開始から射出までの遅れ
    # 座布団は，逃げたときに座ろうとしていた人がけがをしないためのもの．早く出すため，既定は逃走と同時（0）．
    # > 0 にすると，逃走開始からこの時間たっても座る兆候が続くときだけ射出する（フェイントで無駄にしない代わりに遅れる）
    eject_confirm_s: float = 0.0
    eject_timeout_s: float = 1.0
    require_cushion_for_escape: bool = True  # 座布団が残っていなければ逃げない（座布団なしで床に落とさない）
    cushions_at_start: int = -1  # 起動したときの残りの枚数（-1 なら cushions_per_load．GUI から引き継ぐとき robot.launch.py が渡す）
    cushions_per_load: int = 1  # 座布団を入れたとき（behavior/reload）の枚数．射出するたびに 1 枚減る．hardware.yaml と同じ値（robot.launch.py が渡す）

    # --- 元の位置に戻る（RETURN） ---
    # 走行指令を積算して，AUTO に入った位置からの前後のずれを覚える（車輪のすべりは無視）．
    # 前後に動くだけの逃げ方（escape_angular_rps = 0）を前提にしている
    return_home: bool = True
    return_speed_mps: float = 0.3     # 戻るときは前進．カメラが前を見ているので，人が近づけば止まる
    return_min_m: float = 0.1         # ずれがこれより小さければ戻らない
    return_wait_s: float = 1.0        # WATCH・SEARCH にこの時間いたら戻り始める
    occupied_clear_s: float = 1.0     # 座られたあと，座っていない状態がこの時間続いたら次へ
    # 座面のセンサがないので，この距離以内で見失った人は座っているかもしれないとみなし，戻らない（0 で無効）
    seat_vanish_distance_m: float = 0.7

    # --- 煽り ---
    taunt_min_gap_s: float = 3.0
    taunt_periodic_interval_s: float = 30.0
