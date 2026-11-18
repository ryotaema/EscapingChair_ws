"""1 人ぶんの関節（画像座標）から、base_link 座標系での位置と腰の高さを求める。

距離は次の方法のうち使えるものをすべて計算し、いちばん近いものを採る。
  ground    : 足首の視線と床（足首の高さ）の交点。腰が足首の真上にあると仮定する
  torso     : 肩と腰の視線から、胴（鉛直・長さは仮定値）が収まる距離を解く
  hip_width : 左右の腰の間隔（仮定値）を物差しにする（近距離で腰から下しか写らないとき）
物差しはどれも遠めに外れる（横を向くと腰幅が縮む、前かがみで胴が縮む）。
ground は人が直立していないと前後どちらにも外れる（座ると足が前に出る）ので、
足首から求めた腰が ground_upright_min_hip_m より低ければ物差しの推定を優先する。
腰の高さは、採った距離で腰の視線をたどった点の高さ。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .camera import CameraModel
from .params import PerceptionParams

L_SH, R_SH, L_HIP, R_HIP, L_KN, R_KN, L_AN, R_AN = 5, 6, 11, 12, 13, 14, 15, 16


@dataclass
class BodyMeasurement:
    distance_m: float = math.nan     # base_link 原点からの水平距離
    bearing_rad: float = math.nan
    hip_height_m: float = math.nan
    source: str = "none"
    confidence: float = 0.0
    n_visible: int = 0
    bbox: tuple = (0.0, 0.0, 0.0, 0.0)  # 見えている関節の外接矩形 (x0, y0, x1, y1)


def visible_mask(kpts: np.ndarray, scores: np.ndarray, p: PerceptionParams) -> np.ndarray:
    return (scores >= p.keypoint_score_thr) & np.isfinite(kpts).all(axis=1)


def measure(kpts: np.ndarray, scores: np.ndarray, cam: CameraModel, p: PerceptionParams) -> BodyMeasurement:
    kpts = np.asarray(kpts, float)
    scores = np.asarray(scores, float)
    vis = visible_mask(kpts, scores, p)
    m = BodyMeasurement(n_visible=int(vis.sum()))
    if m.n_visible == 0:
        return m
    pts = kpts[vis]
    m.bbox = (float(pts[:, 0].min()), float(pts[:, 1].min()), float(pts[:, 0].max()), float(pts[:, 1].max()))
    m.confidence = float(scores[vis].mean())

    inside = vis & _inside(kpts, cam, p.edge_margin_px)
    # 見切れの判定と外接矩形は実際の画像の座標で、距離などの幾何は歪みを補正した座標で行う
    kpts = cam.undistort(kpts)
    hips = [j for j in (L_HIP, R_HIP) if vis[j]]
    hip_px = kpts[hips].mean(axis=0) if hips else None

    # 候補ごとに「カメラからの水平距離」を求める
    cands: list[tuple[float, str]] = []

    # 1) 足首と床
    ankles = [j for j in (L_AN, R_AN) if inside[j]]
    feet: Optional[np.ndarray] = None
    if ankles:
        feet = cam.intersect_height(*kpts[ankles].mean(axis=0), p.ankle_height_m)
        if feet is not None:
            cands.append((math.hypot(*(feet[:2] - cam.position[:2])), "ground"))

    # 2) 胴の長さ: 胴が鉛直だと仮定し、肩と腰の視線の高さの差が胴の長さになる水平距離を解く
    if hip_px is not None and inside[L_SH] and inside[R_SH] and all(inside[hips]):
        sh_px = kpts[[L_SH, R_SH]].mean(axis=0)
        if np.linalg.norm(sh_px - hip_px) >= p.min_ruler_px:
            slope = _elevation_slope(cam, *sh_px) - _elevation_slope(cam, *hip_px)
            if slope > 1e-3:
                cands.append((p.torso_length_m / slope, "torso"))

    # 3) 腰幅: 左右の腰の線は画像面とほぼ平行（人が正面か背中を向いているとき）なので奥行きに比例
    if hip_px is not None and inside[L_HIP] and inside[R_HIP]:
        width_px = np.linalg.norm(kpts[L_HIP] - kpts[R_HIP])
        if width_px >= p.min_ruler_px:
            q = cam.point_at_depth(*hip_px, cam.fx * p.hip_width_m / width_px)
            cands.append((math.hypot(*(q[:2] - cam.position[:2])), "hip_width"))

    if not cands:
        return m
    # 足首から求めた腰が低い = 直立していない（足が前後に出ている）ので、物差しの推定があればそちらを使う
    rulers = [c for c in cands if c[1] != "ground"]
    if rulers and hip_px is not None and len(rulers) < len(cands):
        g = next(c for c in cands if c[1] == "ground")
        if cam.point_at_horizontal_distance(*hip_px, g[0])[2] < p.ground_upright_min_hip_m:
            cands = rulers
    # どの推定も外れるときは遠めに外れる（しゃがむと足が前に出る・横向きで腰幅が縮む・前かがみで胴が縮む）
    # ので、いちばん近いものを採る
    horiz, m.source = min(cands)
    if hip_px is not None:
        hip_3d = cam.point_at_horizontal_distance(*hip_px, horiz)
        body_xy = hip_3d[:2]
        m.hip_height_m = float(hip_3d[2])
    else:
        body_xy = feet[:2]
    m.distance_m = float(math.hypot(*body_xy))
    m.bearing_rad = float(math.atan2(body_xy[1], body_xy[0]))
    return m


def _elevation_slope(cam: CameraModel, u: float, v: float) -> float:
    """視線が水平に 1 m 進むあいだに上がる高さ"""
    d = cam.ray(u, v)
    return d[2] / math.hypot(d[0], d[1])


def _inside(kpts: np.ndarray, cam: CameraModel, margin: float) -> np.ndarray:
    u, v = kpts[:, 0], kpts[:, 1]
    with np.errstate(invalid="ignore"):
        return (u >= margin) & (u <= cam.width - margin) & (v >= margin) & (v <= cam.height - margin)
