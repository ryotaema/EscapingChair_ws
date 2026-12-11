"""認識のしきい値・体格の仮定。ROS パラメータとして同名で上書きできる。

値はすべて暫定。実カメラで録画したデータ（perception_replay）で調整する。
"""
from dataclasses import dataclass


@dataclass
class PerceptionParams:
    # --- 関節 ---
    keypoint_score_thr: float = 0.3   # これ未満の関節は「見えていない」扱い
    min_keypoints: int = 4            # 見えている関節がこれ未満の人は無視

    # --- 体格の仮定（距離の推定に使う） ---
    ankle_height_m: float = 0.08      # 足首の床からの高さ
    hip_width_m: float = 0.24         # 左右の腰の関節点の間隔（COCO の付け方での値。要実測）
    torso_length_m: float = 0.50      # 肩の中点から腰の中点まで
    edge_margin_px: float = 8.0       # 画像の端からこれ以内の関節は、見切れの可能性があるので距離計算に使わない
    min_ruler_px: float = 20.0        # 物差しに使う長さ（腰幅・胴）がこれ未満なら使わない
    ground_upright_min_hip_m: float = 0.6  # 足首から求めた腰がこれより低ければ、足首の推定は使わない

    # --- 追跡 ---
    track_iou_thr: float = 0.2
    track_max_age_s: float = 0.5      # これより長く見えない人は追跡を打ち切る
    velocity_window_s: float = 0.4    # 速度を求める区間（最小二乗の傾き）
    target_switch_margin_m: float = 0.3  # 今の対象より、これ以上近い人がいたら対象を切り替える

    # --- 接近速度（kalman.py。approach_filter が "window" なら velocity_window_s の最小二乗） ---
    approach_filter: str = "kalman"
    approach_accel_noise_mps2: float = 1.0  # 人の加速度の大きさの目安。大きいほど速く追従し、ノイズも残る
    distance_noise_m: float = 0.03          # 距離の観測誤差 σ = distance_noise_m + distance_noise_per_m2 · d²
    distance_noise_per_m2: float = 0.02
    outlier_sigma: float = 4.0              # 予測からこの σ 倍より外れた距離は捨てる
    outlier_reset: int = 3                  # 捨てるのがこの回数続いたら、その距離からやり直す

    # --- 姿勢（腰の高さ。立ったときの腰の高さに対する比） ---
    standing_hip_default_m: float = 0.90  # 立った姿をまだ見ていない人の、立ったときの腰の高さ
    standing_hip_min_m: float = 0.70
    standing_hip_max_m: float = 1.10
    crouch_ratio: float = 0.80        # これ未満でしゃがみ
    sitting_ratio: float = 0.62       # これ未満で座り（座面 0.44 m / 0.9 m ≈ 0.5）
    floor_ratio: float = 0.35         # これ未満で床に座り込み
    still_speed_mps: float = 0.15     # 腰の上下速度がこれ未満なら「止まっている」

    # --- 意図 ---
    approach_speed_mps: float = 0.15  # これより速く近づいていれば APPROACH
    sit_sign_max_distance_m: float = 1.0  # 座る兆候を見る距離
    sit_sign_hip_speed_mps: float = 0.25  # 腰がこれより速く下がっていれば座る兆候
    sit_sign_min_drop_m: float = 0.08     # かつ、立ったときよりこれ以上腰が下がっている
    # 近づいてきて後ろを向いたら座る兆候（座る瞬間は腰が画角から外れて「腰が下がる」が取れないことがある）
    sit_sign_on_back: bool = False        # まだ値を決めていないので既定は使わない
    sit_sign_back_after_front_s: float = 3.0  # 正面を向いて見えてから、この秒数以内に後ろを向いたときだけ
    # 後ろ向きのまま近づいてくる人（正面を見せない）も、近づく速さがこれより速ければ座る兆候にする。0 で無効。
    # 歩き去る人（離れていく）は含まない
    sit_sign_back_approach_mps: float = 0.0
    # 後ろを向いてからこの秒数の間は，向きが「横」と出ても後ろ向きとみなす（下がってくるときに肩が重なって横と出る．12/11 の 40° の記録）
    sit_sign_back_hold_s: float = 1.0
    # 腰が下がっても，椅子の方（正面）を向いているなら座る兆候にしない（椅子に座る人は背を向ける．12/11 の通しで，非常停止ボタンに手を伸ばしてしゃがんだ人から逃げた）
    sit_sign_descend_skip_front: bool = False
    # 後ろ向きでこの距離より近ければ，止まっていても座る兆候にする（座る人は 0.5〜0.6 m で振り向いて止まる．振り返って立つだけの人は 0.8 m より遠かった．12/11 の記録）．0 で無効
    sit_sign_back_near_m: float = 0.0

    # --- 向き（左右の肩の並びと、顔が見えるか。classify.facing） ---
    facing_face_score: float = 0.3        # 鼻・目の確からしさの最大がこれ以上なら「顔が見えている」
    facing_min_ratio: float = 0.2         # |左肩の x − 右肩の x| ÷ 見えている関節の幅 がこれ未満なら横向き
    facing_use_face: bool = True          # 後ろ向きには、顔が見えないことも求める（肩の左右を取り違えたときの誤りを防ぐ）
