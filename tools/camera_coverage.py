#!/usr/bin/env python3
"""カメラの取り付け位置から、距離ごとに「床から何 m の高さまで写るか」を表にする。

座ろうとする人の腰・肩・膝が画角に入るかを確認するためのもの。
  python3 tools/camera_coverage.py                       # URDF の仮置きの値
  python3 tools/camera_coverage.py --height 1.1 --pitch 30
距離はカメラからの水平距離。椅子の座面の前端は base_link から +0.35 m、カメラは -0.07 m。
"""
import argparse
import math

# 立った成人のおおよその関節の高さ [m]（身長 170 cm 程度）
JOINTS_STANDING = {"頭": 1.60, "肩": 1.40, "腰": 0.90, "膝": 0.50, "足首": 0.08}
JOINTS_CROUCH = {"肩": 1.05, "腰": 0.55, "膝": 0.50}  # 座る途中（座面高 0.44 m の少し上）


def visible_range(d, h, pitch, vfov):
    """水平距離 d の鉛直線上で写る高さの範囲 (下端, 上端)。"""
    top_ang = pitch - vfov / 2   # 下向きを正とした、画像上端の視線の俯角
    bot_ang = pitch + vfov / 2
    top = h - d * math.tan(top_ang) if top_ang > -math.pi / 2 else math.inf
    bot = h - d * math.tan(bot_ang) if bot_ang < math.pi / 2 else -math.inf
    return max(bot, 0.0), top


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--height", type=float, default=0.86, help="カメラの床からの高さ [m]")
    ap.add_argument("--pitch", type=float, default=20.0, help="下向きの角度 [deg]")
    ap.add_argument("--hfov", type=float, default=68.0, help="水平画角 [deg]（前カメラを 640x480 で使うとき 68°）")
    ap.add_argument("--aspect", type=float, default=4 / 3, help="画像の幅 / 高さ")
    a = ap.parse_args()

    pitch = math.radians(a.pitch)
    vfov = 2 * math.atan(math.tan(math.radians(a.hfov) / 2) / a.aspect)
    print(f"カメラ: 高さ {a.height} m, 俯角 {a.pitch}°, 水平画角 {a.hfov}°, 垂直画角 {math.degrees(vfov):.1f}°")
    print(f"{'距離':>6} {'写る高さ [m]':>14}  立っている人の写る関節 / 座る途中の人の写る関節")
    for d in (0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0, 3.0):
        lo, hi = visible_range(d, a.height, pitch, vfov)
        st = [k for k, z in JOINTS_STANDING.items() if lo <= z <= hi]
        cr = [k for k, z in JOINTS_CROUCH.items() if lo <= z <= hi]
        print(f"{d:5.1f}m  {lo:5.2f} 〜 {hi:5.2f}    {'・'.join(st) or '-':16s} / {'・'.join(cr) or '-'}")


if __name__ == "__main__":
    main()
