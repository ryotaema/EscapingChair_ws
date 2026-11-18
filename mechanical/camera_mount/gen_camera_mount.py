#!/usr/bin/env python3
"""前カメラ（Innomaker U20CAM-1080p-S1，32x32 mm の基板）のケースと三脚の台座の STL を作る．

  python3 mechanical/camera_mount/gen_camera_mount.py            # stl/ に全部書く
  python3 mechanical/camera_mount/gen_camera_mount.py --res 0.1  # 細かく（遅い）
  python3 mechanical/camera_mount/gen_camera_mount.py --check    # 断面図だけ（preview/）

部品（すべて PLA，サポートなし）
  front_shell : 表（レンズ側）．基板の前を覆う．レンズの台の胴が通る穴，下の面にケーブルの出口．角の M3 ねじの頭が沈む
  back_shell  : 裏．基板をはめるくぼみと，裏の部品の空間．上の面に裏のコネクタとケーブルの切り欠き．角の M3 ナット，台座の M3 ナット（裏の面から差す．下の面と左右の面にあり，
                縦長に使うときはケースごと 90° 回して横の面に台座を付ける）
  base        : 台座．1/4-20 のねじ込みインサート（PATIKIL，外径 10.5，頭 11.5，長さ 20）を下から入れる
                → 三脚にのせる．ケースとは M3 2 本で留めるので外せる．上の面にケーブルを後ろへ逃がす溝
  insert_test : インサートの下穴の試し（8.8 / 9.2 / 9.6 / 10.0 mm）．台座の前に刷って，硬さを決める

寸法は mm．座標は組んだ状態で X 右，Y 奥（レンズは -Y を向く），Z 上．基板の表の面が Y=0．
形は符号付き距離（内側が負）で表し，VTK の flying edges で面にする（ブール演算のライブラリが要らない）．

カメラの寸法の出どころ: 公式の取扱説明書（github.com/INNO-MAKER/U20CAM-1080P-S1，v1.1）に
「基板 32x32 mm，取り付け穴 4 つ・径 2.2 mm，レンズの台のねじの間隔 18 mm」．同じ説明書の写真で，
ケーブルのコネクタは基板の表（レンズ側）の下の端にある，と読んだが，実物では裏にあった（写真で確かめた）．
裏のコネクタの寸法は測った値．ほかは仮の値（★）．
印刷の前に実物を測って，下の Cam の値を直す（README.md の「測るところ」）．
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
from dataclasses import dataclass

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------- 寸法
@dataclass
class Cam:
    """カメラの実寸（★ は仮の値．測って直す）"""
    pcb: float = 32.0              # 基板の一辺（販売ページ）
    pcb_t: float = 1.6             # ★ 基板の厚さ
    corner_free: float = 3.0       # ★ 基板の四隅で，表裏とも部品がない正方形の一辺（取り付け穴のまわり）
    front_parts: float = 3.5       # ★ 表の部品（レンズの台を除く）のいちばん高いもの．ふつうはコネクタ＋差したプラグ
    holder_body: float = 14.5      # ★ レンズの台の四角い胴の一辺（表のこの穴を胴がふさぐ）
    holder_w: float = 23.0         # ★ レンズの台の耳の端から端（ねじの間隔 18 は説明書）
    holder_ear_h: float = 6.0      # ★ 耳の縦の幅
    holder_ear_t: float = 3.0      # ★ 耳の高さ（基板の面から）
    lens_od: float = 16.0          # ★ レンズのいちばん太いところの径（ピントを回すので通るようにする）
    lens_x: float = 0.0            # ★ レンズの中心の，基板の中心からのずれ（右が +）
    lens_z: float = 0.0            # ★ 同じく（上が +）
    back_parts: float = 3.0        # ★ 裏の部品のいちばん高いもの
    conn_x: float = 0.0            # 表の下の面の出口の位置（コネクタが裏にあったので今は使わない．開いていても困らない）
    conn_w: float = 8.0            # 同じく幅
    # 裏のコネクタ（4 ピン，横から差す．ノギスで測った値．基板をレンズの台の耳が横になる向きにして，コネクタを上の辺に置く）
    bconn_x: float = 6.8           # コネクタの中心の，基板の中心からのずれ（表から見て右が +．16 − 角から 5.2 − 長さ / 2）
    bconn_len: float = 8.0         # コネクタの白い部分の，辺に沿った長さ
    bconn_in: float = 5.0          # 基板の上の端から，コネクタの内側の端まで
    cable_w: float = 4.5           # ★ ケーブルの太さ＋すき間（台座の溝の幅と深さ）


@dataclass
class Fit:
    """印刷とねじの寸法（プリンタに合わせて直す）"""
    gap: float = 0.3               # 基板のまわりのすき間
    squeeze: float = 0.1           # 基板を表裏で挟むつぶし代
    wall: float = 2.0              # 表・裏の板の厚さ
    corner_r: float = 3.0          # 外の角の丸み（正面から見た四隅）
    front_round: float = 1.5       # 表の面のまわりの縁の丸み（刷るとき下になるので，床の近くは 45° の面取りにする）
    notch_round: float = 1.0       # 裏のケーブルの切り欠きの縁の丸み
    m3_hole: float = 3.4           # M3 の通し穴
    m3_head_d: float = 6.4         # M3 の頭の沈め穴（なべ・キャップどちらも入る）
    m3_head_t: float = 3.0         # キャップボルトの頭（3.0）が面一．なべ（2.4 前後）は少し沈む
    nut_af: float = 5.7            # M3 ナットの二面幅 5.5 ＋すき間
    nut_t: float = 2.4             # ナットの厚さ
    corner_screw: float = 10.0     # 角のねじの長さ（ケースの厚さ − 頭の沈め 以下．短いほどナットの穴が深くなる）
    base_screw: float = 10.0       # 台座のねじの長さ（8〜12）
    base_plate: float = 4.0        # 台座の上の板の厚さ（台座のねじが通る）
    base_screw_x: float = 12.0     # 台座のねじの位置（左右）
    insert_pilot: float = 9.2      # インサートの下穴（insert_test で決める）
    insert_head_d: float = 12.0    # インサートの頭（11.5）の沈め穴
    insert_head_t: float = 1.6     # ★ インサートの頭の厚さ
    insert_len: float = 20.0       # インサートの長さ（頭を含む）
    insert_wall: float = 4.0       # インサートのまわりの最低の肉厚


@dataclass
class Derived:
    a: float          # 基板のくぼみの半分
    H: float          # 外形の半分
    c: float          # 角のねじの位置
    y_front: float    # 表の面
    y_back: float     # 裏の面
    y_pocket: float   # 基板のくぼみの底（裏の空間の始まり）
    front_cav: float
    back_cav: float
    nut_depth: float  # 角のナットの穴の深さ（裏の面から）
    base_h: float
    base_y0: float
    base_y1: float
    insert_y: float
    base_screw_y: float
    base_nut_z: float


def corner_screw_min(depth, y_back, fit):
    return depth - fit.m3_head_t - (y_back - 1.0 - fit.nut_t - 0.3)


def derive(cam: Cam, fit: Fit) -> Derived:
    a = cam.pcb / 2 + fit.gap
    c = a + max(fit.m3_head_d / 2, fit.nut_af / math.sqrt(3)) + 0.9
    H = c + fit.nut_af / math.sqrt(3) + 1.6
    front_cav = max(cam.front_parts, cam.holder_ear_t) + 0.5
    back_cav = cam.back_parts + 0.5
    y_front = -(front_cav + fit.wall)
    y_pocket = cam.pcb_t - fit.squeeze
    y_back = y_pocket + back_cav + fit.wall
    depth = y_back - y_front
    tip = depth - fit.m3_head_t - fit.corner_screw         # ねじの先 → 裏の面までの距離
    if tip < 0:
        raise SystemExit(f"角のねじ {fit.corner_screw} mm は長すぎる（ケースの厚さ {depth:.1f}，"
                         f"{depth - fit.m3_head_t:.1f} mm 以下にする）")
    nut_depth = tip + fit.nut_t + 0.3
    if nut_depth > y_back - 1.0:
        raise SystemExit(f"角のねじ {fit.corner_screw} mm は短すぎる（{corner_screw_min(depth, y_back, fit):.1f} mm 以上）")
    base_h = fit.insert_len + 1.0 + cam.cable_w   # インサートの上にケーブルの溝
    insert_y = (y_front + y_back) / 2
    half = fit.insert_head_d / 2 + fit.insert_wall
    base_y0, base_y1 = min(y_front, insert_y - half), max(y_back, insert_y + half)
    base_screw_y = (y_pocket + y_back) / 2 + 0.5
    base_nut_z = -H + 1.5
    if cam.bconn_x + cam.bconn_len / 2 + 1.5 > cam.pcb / 2 - cam.corner_free or \
            cam.bconn_x - cam.bconn_len / 2 - 1.5 < -(cam.pcb / 2 - cam.corner_free):
        raise SystemExit("裏のコネクタの切り欠きが，角の柱にかかる")
    if fit.base_plate + 1.5 + fit.nut_t > fit.base_screw:
        raise SystemExit(f"台座のねじ {fit.base_screw} mm は短い（{fit.base_plate + 1.5 + fit.nut_t:.1f} 以上）")
    if -H + fit.base_screw - fit.base_plate > -a - 0.4:
        raise SystemExit(f"台座のねじ {fit.base_screw} mm は長すぎて，基板の空間に出る")
    return Derived(a, H, c, y_front, y_back, y_pocket, front_cav, back_cav, nut_depth, base_h,
                   base_y0, base_y1, insert_y, base_screw_y, base_nut_z)


# ---------------------------------------------------------------- 符号付き距離（内側が負）
class G:
    """標本点の格子．x, y, z は (n,1,1) などの形で，計算するとふくらむ"""

    def __init__(self, lo, hi, res):
        self.lo = np.array(lo, float) - 1.0
        self.hi = np.array(hi, float) + 1.0
        self.res = res
        self.n = np.ceil((self.hi - self.lo) / res).astype(int) + 1
        ax = [self.lo[i] + np.arange(self.n[i], dtype=np.float32) * res for i in range(3)]
        self.x = ax[0][:, None, None]
        self.y = ax[1][None, :, None]
        self.z = ax[2][None, None, :]


def box(g, lo, hi):
    lo, hi = np.asarray(lo, np.float32), np.asarray(hi, np.float32)
    c, h = (lo + hi) / 2, (hi - lo) / 2
    qx, qy, qz = np.abs(g.x - c[0]) - h[0], np.abs(g.y - c[1]) - h[1], np.abs(g.z - c[2]) - h[2]
    out = np.sqrt(np.maximum(qx, 0) ** 2 + np.maximum(qy, 0) ** 2 + np.maximum(qz, 0) ** 2)
    return out + np.minimum(np.maximum(np.maximum(qx, qy), qz), 0)


def _axes(g, axis):
    """(軸の座標, 断面の 2 つの座標)"""
    return {"x": (g.x, g.y, g.z), "y": (g.y, g.x, g.z), "z": (g.z, g.x, g.y)}[axis]


def _slab(t, t0, t1):
    return np.maximum(t0 - t, t - t1)


def _extrude(d2, t, t0, t1):
    """断面の距離 d2 を t0..t1 に押し出す"""
    w = _slab(t, t0, t1)
    return np.minimum(np.maximum(d2, w), 0) + np.sqrt(np.maximum(d2, 0) ** 2 + np.maximum(w, 0) ** 2)


def cyl(g, axis, center2, r, t0, t1):
    t, u, v = _axes(g, axis)
    d2 = np.sqrt((u - center2[0]) ** 2 + (v - center2[1]) ** 2) - r
    return _extrude(d2, t, t0, t1)


def cone(g, axis, center2, r0, t0, r1, t1):
    """t0 で半径 r0，t1 で r1 の円すい台（t0 < t1 でなくてもよい）"""
    t, u, v = _axes(g, axis)
    rad = np.sqrt((u - center2[0]) ** 2 + (v - center2[1]) ** 2)
    k = (r1 - r0) / (t1 - t0)
    rt = r0 + (t - t0) * k
    d2 = (rad - rt) / math.sqrt(1 + k * k)
    return np.maximum(d2, _slab(t, min(t0, t1), max(t0, t1)))


def hexp(g, axis, center2, af, t0, t1, rot_deg=0.0):
    """二面幅 af の六角柱．rot_deg=0 で，平らな面が断面の 1 つ目の座標の向きを向く"""
    t, u, v = _axes(g, axis)
    u, v = u - center2[0], v - center2[1]
    d2 = None
    for k in range(3):
        ang = math.radians(rot_deg + 60 * k)
        dd = np.abs(u * math.cos(ang) + v * math.sin(ang)) - af / 2
        d2 = dd if d2 is None else np.maximum(d2, dd)
    return _extrude(d2, t, t0, t1)


def rrect(g, axis, half_u, half_v, r, t0, t1, center2=(0.0, 0.0)):
    """角の丸い長方形を押し出す"""
    t, u, v = _axes(g, axis)
    qu = np.abs(u - center2[0]) - (half_u - r)
    qv = np.abs(v - center2[1]) - (half_v - r)
    d2 = np.sqrt(np.maximum(qu, 0) ** 2 + np.maximum(qv, 0) ** 2) + np.minimum(np.maximum(qu, qv), 0) - r
    return _extrude(d2, t, t0, t1)


def rrect2d(g, axis, half_u, half_v, r, center2=(0.0, 0.0)):
    """角の丸い長方形の，断面の中での距離（押し出さない）"""
    _, u, v = _axes(g, axis)
    qu = np.abs(u - center2[0]) - (half_u - r)
    qv = np.abs(v - center2[1]) - (half_v - r)
    return np.sqrt(np.maximum(qu, 0) ** 2 + np.maximum(qv, 0) ** 2) + np.minimum(np.maximum(qu, qv), 0) - r


def round_profile(s, w, r, printable=False):
    """2 つの面（外向きの距離 s と w，どちらも 0 が面）が交わる縁を半径 r で丸めた形．
    printable: w の面を下にして刷るとき，床の近くの丸み（ほぼ水平に張り出す）を 45° の面取りにする．
    丸みの 45° の点で接するので，段はできない"""
    rounded = np.sqrt(np.maximum(s + r, 0) ** 2 + np.maximum(w + r, 0) ** 2) + np.minimum(np.maximum(s + r, w + r), 0) - r
    if not printable:
        return rounded
    k = r * (1 - 1 / math.sqrt(2))                      # 45° の点は (-k, -k)
    cham = (s + w + 2 * k) / math.sqrt(2)
    return np.minimum(rounded, np.maximum(np.maximum(s, w), np.maximum(cham, -k - w)))


def edge_cutter(s, w, along, r, printable=False):
    """縁を丸めるために削る部分（縁の内側の r 角の範囲で，丸めた形の外）．s, w は残る側の 2 つの面から外へ向かう距離．
    along は縁に沿った範囲（_slab）"""
    return np.maximum(np.maximum(np.maximum(s, w), -round_profile(s, w, r, printable)), along)


def U(*ds):
    out = ds[0]
    for d in ds[1:]:
        out = np.minimum(out, d)
    return out


def S(a, *bs):
    out = a
    for b in bs:
        out = np.maximum(out, -b)
    return out


# ---------------------------------------------------------------- 部品
def corner_posts(g, cam, d, y0, y1):
    """基板の四隅を押さえる角柱（四隅は部品がない）"""
    s = cam.corner_free
    out = []
    for sx in (-1, 1):
        for sz in (-1, 1):
            xs = sorted([sx * d.a, sx * (cam.pcb / 2 - s)])
            zs = sorted([sz * d.a, sz * (cam.pcb / 2 - s)])
            out.append(box(g, (xs[0], y0, zs[0]), (xs[1], y1, zs[1])))
    return U(*out)


def corner_holes(g, d, fit, y0, y1):
    return U(*[cyl(g, "y", (sx * d.c, sz * d.c), fit.m3_hole / 2, y0 - 1, y1 + 1)
               for sx in (-1, 1) for sz in (-1, 1)])


def front_shell(cam: Cam, fit: Fit, d: Derived, res: float):
    g = G((-d.H, d.y_front, -d.H), (d.H, 0, d.H), res)
    # 表の面のまわりの縁を丸める（表の面は刷るとき下になる）．裏の部品と合わせる面（Y=0）は丸めない
    body = np.maximum(round_profile(rrect2d(g, "y", d.H, d.H, fit.corner_r), d.y_front - g.y, fit.front_round,
                                    printable=True), g.y)
    cav = S(box(g, (-d.a, -d.front_cav, -d.a), (d.a, 1, d.a)), corner_posts(g, cam, d, -d.front_cav - 1, 1))
    lx, lz = cam.lens_x, cam.lens_z
    # レンズの台の耳（基板の面の近くだけ）
    ex, ez = cam.holder_w / 2 + 0.4, cam.holder_ear_h / 2 + 0.4
    ears = box(g, (lx - ex, -(cam.holder_ear_t + 0.3), lz - ez), (lx + ex, 1, lz + ez))
    # 四角い胴が通る穴．胴そのものが穴をふさぐので，胴の高さによらず基板は見えない
    hb = cam.holder_body / 2 + 0.4
    body_hole = box(g, (lx - hb, d.y_front - 1, lz - hb), (lx + hb, 1, lz + hb))
    # レンズ（胴より太いことがある．ピントを回せるように通す）
    lens = cyl(g, "y", (lx, lz), cam.lens_od / 2 + 0.5, d.y_front - 1, 1)
    # ケーブルの出口: 下の面．基板の側（Y=0）まで開けておくので，プラグを差してから落とし込める
    exit_ = box(g, (cam.conn_x - cam.conn_w / 2, -d.front_cav, -d.H - 1), (cam.conn_x + cam.conn_w / 2, 1, -d.a + 0.01))
    heads = U(*[cyl(g, "y", (sx * d.c, sz * d.c), fit.m3_head_d / 2, d.y_front - 1, d.y_front + fit.m3_head_t)
                for sx in (-1, 1) for sz in (-1, 1)])
    return g, S(body, cav, ears, body_hole, lens, exit_, corner_holes(g, d, fit, d.y_front, 0), heads)


def back_shell(cam: Cam, fit: Fit, d: Derived, res: float):
    g = G((-d.H, 0, -d.H), (d.H, d.y_back, d.H), res)
    body = rrect(g, "y", d.H, d.H, fit.corner_r, 0, d.y_back)
    pocket = box(g, (-d.a, -1, -d.a), (d.a, d.y_pocket, d.a))
    cav = S(box(g, (-d.a, d.y_pocket - 0.01, -d.a), (d.a, d.y_back - fit.wall, d.a)),
            corner_posts(g, cam, d, d.y_pocket - 1, d.y_back))
    # 裏のコネクタの切り欠き：裏の板を抜き，上の面まで開ける．プラグを差してから基板を落とし込み，ケーブルは上か後ろへ出す
    m = 1.5
    x0, x1 = cam.bconn_x - cam.bconn_len / 2 - m, cam.bconn_x + cam.bconn_len / 2 + m
    z_in = cam.pcb / 2 - cam.bconn_in - m
    conn = U(box(g, (x0, d.y_pocket - 0.01, z_in), (x1, d.y_back + 1, d.H + 1)),   # 基板の上（裏の板）
             box(g, (x0, -1, d.a - 0.01), (x1, d.y_back + 1, d.H + 1)))           # 基板の端より外（プラグとケーブル）
    # 切り欠きの縁を丸める（ケーブルが当たるところ）．裏の面は刷るとき下になるので，床の近くは 45° にする
    r = fit.notch_round
    wb = g.y - d.y_back                                     # 裏の面から外へ
    conn = U(conn,
             edge_cutter(g.x - x0, wb, _slab(g.z, z_in, d.H + 1), r, True),          # 裏の面の左の縁
             edge_cutter(x1 - g.x, wb, _slab(g.z, z_in, d.H + 1), r, True),          # 裏の面の右の縁
             edge_cutter(g.z - z_in, wb, _slab(g.x, x0, x1), r, True),               # 裏の面の下の縁（ケーブルが後ろへ曲がる）
             edge_cutter(g.x - x0, g.z - d.H, _slab(g.y, -1, d.y_back + 1), r),      # 上の面の左の縁
             edge_cutter(x1 - g.x, g.z - d.H, _slab(g.y, -1, d.y_back + 1), r))      # 上の面の右の縁
    nuts = U(*[hexp(g, "y", (sx * d.c, sz * d.c), fit.nut_af, d.y_back - d.nut_depth, d.y_back + 1)
               for sx in (-1, 1) for sz in (-1, 1)])
    # 台座のねじとナット（裏の面から差し込む）．下の面（横長）と，左右の面（ケースごと 90° 回して縦長）に同じものを作る
    bs = []
    n0, n1 = d.base_nut_z, d.base_nut_z + fit.nut_t + 0.3       # 下の面から測ったナットの位置（負）
    for sx in (-1, 1):
        x = sx * fit.base_screw_x
        bs.append(cyl(g, "z", (x, d.base_screw_y), fit.m3_hole / 2, -d.H - 1, -d.a - 0.5))
        bs.append(hexp(g, "z", (x, d.base_screw_y), fit.nut_af, n0, n1, rot_deg=0.0))
        bs.append(box(g, (x - fit.nut_af / 2, d.base_screw_y, n0), (x + fit.nut_af / 2, d.y_back + 1, n1)))
        for side in (-1, 1):  # 左右の面．ねじは横から入る
            z = sx * fit.base_screw_x
            x0, x1 = sorted([side * -n1, side * -n0])
            bs.append(cyl(g, "x", (d.base_screw_y, z), fit.m3_hole / 2,
                          *sorted([side * (d.H + 1), side * (d.a + 0.5)])))
            bs.append(hexp(g, "x", (d.base_screw_y, z), fit.nut_af, x0, x1, rot_deg=90.0))
            bs.append(box(g, (x0, d.base_screw_y, z - fit.nut_af / 2), (x1, d.y_back + 1, z + fit.nut_af / 2)))
    return g, S(body, pocket, cav, conn, nuts, corner_holes(g, d, fit, 0, d.y_back), *bs)


def base(cam: Cam, fit: Fit, d: Derived, res: float):
    z1, z0 = -d.H, -d.H - d.base_h
    g = G((-d.H, d.base_y0, z0), (d.H, d.base_y1, z1), res)
    body = rrect(g, "z", d.H, (d.base_y1 - d.base_y0) / 2, fit.corner_r, z0, z1,
                 center2=(0.0, (d.base_y0 + d.base_y1) / 2))
    pilot = cyl(g, "z", (0.0, d.insert_y), fit.insert_pilot / 2, z0 - 1, z1 + 1)
    head = cyl(g, "z", (0.0, d.insert_y), fit.insert_head_d / 2, z0 - 1, z0 + fit.insert_head_t)
    lead = cone(g, "z", (0.0, d.insert_y), fit.insert_pilot / 2 + 0.6, z0 + fit.insert_head_t,
                fit.insert_pilot / 2, z0 + fit.insert_head_t + 0.6)
    holes = []
    for sx in (-1, 1):
        p = (sx * fit.base_screw_x, d.base_screw_y)
        holes.append(cyl(g, "z", p, fit.m3_hole / 2, z0 - 1, z1 + 1))
        holes.append(cyl(g, "z", p, fit.m3_head_d / 2, z0 - 1, z1 - fit.base_plate))
    # ケーブルの溝: 表の下の出口から後ろへ．上はケースの底でふさがる
    groove = box(g, (cam.conn_x - cam.cable_w / 2, -d.front_cav, z1 - cam.cable_w),
                 (cam.conn_x + cam.cable_w / 2, d.base_y1 + 1, z1 + 1))
    return g, S(body, pilot, head, lead, groove, *holes)


def insert_test(cam: Cam, fit: Fit, d: Derived, res: float):
    sizes = (8.8, 9.2, 9.6, 10.0)
    w, h = 18.0, 12.0
    g = G((0, 0, 0), (w * len(sizes), w, h), res)
    parts, holes = [], []
    for i, s in enumerate(sizes):
        parts.append(rrect(g, "z", w / 2 - 0.2, w / 2, 2.0, 0, h, center2=(w * i + w / 2, w / 2)))
        holes.append(cyl(g, "z", (w * i + w / 2, w / 2), s / 2, -1, h + 1))
        for k in range(i + 1):  # 上の面の点の数 = 小さい順の番号
            holes.append(cyl(g, "z", (w * i + 3.0 + 2.2 * k, 2.5), 0.6, h - 0.8, h + 1))
    return g, S(U(*parts), *holes)


PARTS = {"front_shell": front_shell, "back_shell": back_shell, "base": base, "insert_test": insert_test}
# 刷る向き（台にのせる面を下にする）: 点 (x,y,z) → 新しい座標
ORIENT = {
    "front_shell": lambda p: np.c_[p[:, 0], -p[:, 2], p[:, 1]],   # 表の面を下に
    "back_shell": lambda p: np.c_[p[:, 0], p[:, 2], -p[:, 1]],    # 裏の面を下に
    "base": lambda p: p,                                          # 三脚の面を下に
    "insert_test": lambda p: p,
}


# ---------------------------------------------------------------- 面にして書く
def to_polydata(g: G, sdf: np.ndarray, decimate: float):
    import vtk
    from vtk.util import numpy_support as ns
    img = vtk.vtkImageData()
    img.SetDimensions(*[int(v) for v in g.n])
    img.SetOrigin(*g.lo)
    img.SetSpacing(g.res, g.res, g.res)
    arr = ns.numpy_to_vtk(np.ascontiguousarray(sdf.astype(np.float32).ravel(order="F")), deep=True)
    img.GetPointData().SetScalars(arr)
    fe = vtk.vtkFlyingEdges3D()
    fe.SetInputData(img)
    fe.SetValue(0, 0.0)
    fe.ComputeNormalsOff()
    fe.Update()
    pd = fe.GetOutput()
    if decimate > 0:
        dec = vtk.vtkDecimatePro()   # 平らな面の三角形を減らす．穴があいたり形が変わったりしない設定
        dec.SetInputData(pd)
        dec.SetTargetReduction(decimate)
        dec.PreserveTopologyOn()
        dec.SetFeatureAngle(30)
        dec.SplittingOff()
        dec.BoundaryVertexDeletionOff()
        dec.Update()
        pd = dec.GetOutput()
    cl = vtk.vtkCleanPolyData()
    cl.SetInputData(pd)
    cl.ConvertLinesToPointsOff()
    cl.ConvertPolysToLinesOff()
    cl.ConvertStripsToPolysOff()
    cl.Update()
    tri = vtk.vtkTriangleFilter()   # 点をまとめたときにできる線・点を捨て，三角形だけにする
    tri.SetInputData(cl.GetOutput())
    tri.PassLinesOff()
    tri.PassVertsOff()
    tri.Update()
    nm = vtk.vtkPolyDataNormals()
    nm.SetInputData(tri.GetOutput())
    nm.ConsistencyOn()
    nm.AutoOrientNormalsOn()
    nm.SplittingOff()
    nm.Update()
    return nm.GetOutput()


def transform(pd, fn):
    import vtk
    from vtk.util import numpy_support as ns
    p = ns.vtk_to_numpy(pd.GetPoints().GetData()).astype(float)
    q = fn(p)
    q[:, 2] -= q[:, 2].min()
    q[:, 0] -= (q[:, 0].min() + q[:, 0].max()) / 2
    q[:, 1] -= (q[:, 1].min() + q[:, 1].max()) / 2
    out = vtk.vtkPolyData()
    out.DeepCopy(pd)
    pts = vtk.vtkPoints()
    pts.SetData(ns.numpy_to_vtk(np.ascontiguousarray(q), deep=True))
    out.SetPoints(pts)
    # 向きを変えると裏返ることはない（回転だけ）が，念のため法線を付け直す
    nm = vtk.vtkPolyDataNormals()
    nm.SetInputData(out)
    nm.ConsistencyOn()
    nm.AutoOrientNormalsOn()
    nm.SplittingOff()
    nm.Update()
    return nm.GetOutput()


def write_stl(pd, path):
    import vtk
    w = vtk.vtkSTLWriter()
    w.SetFileName(path)
    w.SetFileTypeToBinary()
    w.SetInputData(pd)
    w.Write()


def mesh_info(pd):
    import vtk
    fe = vtk.vtkFeatureEdges()
    fe.SetInputData(pd)
    fe.BoundaryEdgesOn()
    fe.NonManifoldEdgesOn()
    fe.FeatureEdgesOff()
    fe.ManifoldEdgesOff()
    fe.Update()
    mp = vtk.vtkMassProperties()
    mp.SetInputData(pd)
    mp.Update()
    b = pd.GetBounds()
    return {"triangles": pd.GetNumberOfPolys(), "open_edges": fe.GetOutput().GetNumberOfCells(),
            "volume_cm3": round(mp.GetVolume() / 1000, 2),
            "size_mm": [round(b[1] - b[0], 2), round(b[3] - b[2], 2), round(b[5] - b[4], 2)]}


# ---------------------------------------------------------------- 断面図（確かめ用）
def sections(cam, fit, d, out_dir, res=0.1):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for fam in ("Noto Sans CJK JP", "Noto Serif CJK JP", "IPAexGothic", "IPAGothic", "TakaoGothic"):
        if any(f.name == fam for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    os.makedirs(out_dir, exist_ok=True)
    shells = [front_shell(cam, fit, d, res), back_shell(cam, fit, d, res), base(cam, fit, d, res)]
    names = ["front_shell", "back_shell", "base"]
    colors = ["#4a90d9", "#e08a3c", "#5aa469"]

    # 縦の断面（X=一定）: Y-Z
    fig, axs = plt.subplots(1, 3, figsize=(15, 6))
    for ax, xc, title in zip(axs, (0.0, fit.base_screw_x, d.c), ("X=0（中心）", f"X={fit.base_screw_x}（台座のねじ）",
                                                                  f"X={d.c:.1f}（角のねじ）")):
        for (g, s), nm, col in zip(shells, names, colors):
            i = int(round((xc - g.lo[0]) / g.res))
            sl = s[i, :, :]
            ax.contourf(g.y.ravel(), g.z.ravel(), sl.T, levels=[-1e9, 0], colors=[col], alpha=0.8)
        # 基板
        ax.add_patch(plt.Rectangle((0, -cam.pcb / 2), cam.pcb_t, cam.pcb, color="#2e7d32", alpha=0.9))
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.set_xlabel("Y（奥）[mm]")
        ax.set_ylabel("Z（上）[mm]")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "section_side.png"), dpi=110)

    # 正面から見た断面（Y=一定）: X-Z
    fig, axs = plt.subplots(1, 4, figsize=(20, 5.5))
    cuts = [(front_shell, d.y_front + 0.5, 0, "表: 表の板"), (front_shell, -0.5, 0, "表: 基板の前（耳とコネクタ）"),
            (back_shell, d.y_pocket + 1.0, 1, "裏: 基板の後ろの空間"), (back_shell, d.y_back - 0.5, 1, "裏: 裏の面（ナット）")]
    for ax, (_, yc, k, title) in zip(axs, cuts):
        g, s = shells[k]
        j = int(round((yc - g.lo[1]) / g.res))
        ax.contourf(g.x.ravel(), g.z.ravel(), s[:, j, :].T, levels=[-1e9, 0], colors=[colors[k]], alpha=0.85)
        ax.add_patch(plt.Rectangle((-cam.pcb / 2, -cam.pcb / 2), cam.pcb, cam.pcb, fill=False, ec="#2e7d32", lw=1.5))
        ax.set_title(f"{title}（Y={yc:.1f}）")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "section_front.png"), dpi=110)

    # 台座を上から（Z=一定）
    g, s = shells[2]
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    for ax, zc, title in zip(axs, (-d.H - d.base_h + 0.5, -d.H - 1.0), ("台座: 三脚の面の近く", "台座: 上の面の近く（溝）")):
        k = int(round((zc - g.lo[2]) / g.res))
        ax.contourf(g.x.ravel(), g.y.ravel(), s[:, :, k].T, levels=[-1e9, 0], colors=[colors[2]], alpha=0.85)
        ax.set_title(f"{title}（Z={zc:.1f}）")
        ax.set_aspect("equal")
        ax.set_xlabel("X [mm]")
        ax.set_ylabel("Y [mm]")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "section_base.png"), dpi=110)
    plt.close("all")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--res", type=float, default=0.15, help="標本の間隔 [mm]（小さいほど正確で遅い）")
    ap.add_argument("--decimate", type=float, default=0.8, help="三角形を減らす割合（0 で減らさない）")
    ap.add_argument("--out", default=os.path.join(HERE, "stl"))
    ap.add_argument("--only", nargs="*", default=list(PARTS))
    ap.add_argument("--check", action="store_true", help="断面図だけ書く")
    ap.add_argument("--set", nargs="*", default=[], help="寸法を変える．例 --set holder_od=15.2 pcb_t=1.2")
    a = ap.parse_args()

    cam, fit = Cam(), Fit()
    for kv in a.set:
        k, v = kv.split("=")
        tgt = cam if hasattr(cam, k) else fit if hasattr(fit, k) else None
        if tgt is None:
            raise SystemExit(f"{k} という寸法はない")
        setattr(tgt, k, float(v))
    d = derive(cam, fit)
    print(f"外形 {2 * d.H:.1f} x {2 * d.H:.1f} mm，奥行き {d.y_back - d.y_front:.1f} mm（表 {-d.y_front:.1f}，裏 {d.y_back:.1f}），"
          f"台座 {2 * d.H:.1f} x {d.base_y1 - d.base_y0:.1f} x {d.base_h:.1f} mm")
    depth = d.y_back - d.y_front
    print(f"角のねじ M3x{fit.corner_screw:g} ×4（ナット ×4．{corner_screw_min(depth, d.y_back, fit):.1f}〜{depth - fit.m3_head_t:.1f} mm なら入る），"
          f"台座のねじ M3x{fit.base_screw:g} ×2（ナット ×2．{fit.base_plate + 1.5 + fit.nut_t:.1f}〜"
          f"{fit.base_plate + d.H - d.a - 0.4:.1f} mm）．長さは --set corner_screw=8 などで変える")

    if a.check:
        sections(cam, fit, d, os.path.join(HERE, "preview"))
        print("preview/ に断面図を書いた")
        return
    os.makedirs(a.out, exist_ok=True)
    info = {"cam": dataclasses.asdict(cam), "fit": dataclasses.asdict(fit),
            "derived": {k: round(v, 3) for k, v in dataclasses.asdict(d).items()}, "parts": {}}
    for name in a.only:
        g, s = PARTS[name](cam, fit, d, a.res)
        pd = to_polydata(g, s, a.decimate)
        pd = transform(pd, ORIENT[name])
        path = os.path.join(a.out, f"{name}.stl")
        write_stl(pd, path)
        info["parts"][name] = mesh_info(pd)
        print(f"{path}: {info['parts'][name]}")
    with open(os.path.join(a.out, "params.json"), "w") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
