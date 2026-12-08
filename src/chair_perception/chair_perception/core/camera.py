"""ピンホールカメラモデル。base_link 座標系（x 前、y 左、z 上、原点は駆動輪中点の床面）で扱う。

カメラは左右の傾き（roll）なし、下向きに pitch、左右の向き yaw の取り付けを想定する。

レンズ歪み：画像そのものは補正せず、関節の座標だけを補正する（undistort）．幾何の計算（ray など）は
補正後の座標（歪みのないピンホールの画素）で行う．歪みのモデルは CameraInfo と同じで，
plumb_bob / rational_polynomial（cv2 の標準モデル）と equidistant（魚眼，cv2.fisheye）に対応する．

カメラを光軸のまわりに 90° 回して付ける（縦長に使う）ときは，画像を回して送る（rotate_image）．
内部パラメータと歪み係数も回した画像に合わせて変える（rotate_intrinsics）ので，回す前の画像でとった
キャリブレーションがそのまま使え，回したあとは「縦長のセンサーで roll なし」のカメラとして扱える．
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np

FISHEYE = "equidistant"


@dataclass
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    position: np.ndarray  # base_link でのカメラ位置 [x, y, z]
    rotation: np.ndarray  # 光学座標系（x 右, y 下, z 前）→ base_link の回転行列
    distortion_model: str = ""  # "" / plumb_bob / rational_polynomial / equidistant
    d: np.ndarray = field(default_factory=lambda: np.zeros(0))  # CameraInfo.d と同じ並び

    def __post_init__(self):
        self.d = np.asarray(self.d, float).reshape(-1)
        if not np.any(self.d):  # 係数がすべて 0 なら歪みなし
            self.distortion_model, self.d = "", np.zeros(0)
        self._K = np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])
        self._r_max = math.inf
        if self.distorted:
            # 画像の隅より外の点は、歪みの多項式が折り返して画像内に戻ってくることがあるので投影しない
            corners = np.array([[0, 0], [self.width, 0], [0, self.height], [self.width, self.height]], float)
            n = (self.undistort(corners) - [self.cx, self.cy]) / [self.fx, self.fy]
            r = np.hypot(n[:, 0], n[:, 1])
            if np.isfinite(r).any():
                self._r_max = 1.1 * float(np.nanmax(r))

    @property
    def distorted(self) -> bool:
        return self.d.size > 0

    @staticmethod
    def from_fov(width: int, height: int, hfov_rad: float, position, pitch_rad: float,
                 yaw_rad: float = 0.0, distortion_model: str = "", d=()) -> "CameraModel":
        f = (width / 2) / math.tan(hfov_rad / 2)
        return CameraModel(f, f, width / 2, height / 2, width, height,
                           np.asarray(position, float), mount_rotation(pitch_rad, yaw_rad), distortion_model, d)

    @staticmethod
    def from_k(width: int, height: int, k, position, pitch_rad: float, yaw_rad: float = 0.0,
               distortion_model: str = "", d=()) -> "CameraModel":
        """k: CameraInfo.k（3x3 を行優先で並べた 9 要素）"""
        return CameraModel(k[0], k[4], k[2], k[5], width, height,
                           np.asarray(position, float), mount_rotation(pitch_rad, yaw_rad), distortion_model, d)

    def undistort(self, pts) -> np.ndarray:
        """画像上の画素 (N, 2) → 歪みのないピンホールの画素 (N, 2)。NaN はそのまま"""
        pts = np.asarray(pts, float).reshape(-1, 2)
        if not self.distorted:
            return pts.copy()
        out = np.full_like(pts, math.nan)
        ok = np.isfinite(pts).all(axis=1)
        if ok.any():
            src = pts[ok].reshape(-1, 1, 2)
            if self.distortion_model == FISHEYE:
                u = cv2.fisheye.undistortPoints(src, self._K, self.d[:4], P=self._K)
            else:
                crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-6)
                if hasattr(cv2, "undistortPointsIter"):  # OpenCV 4
                    u = cv2.undistortPointsIter(src, self._K, self.d, None, self._K, crit)
                else:  # OpenCV 5 で undistortPoints に統合された
                    u = cv2.undistortPoints(src, self._K, self.d, R=None, P=self._K, criteria=crit)
            out[ok] = u.reshape(-1, 2)
            # 歪みのモデルが有効な範囲を超えると反復が収束しない。戻して元の画素に合わなければ NaN
            back = self._distort_raw(out[ok])
            bad = np.where(np.hypot(*(back - pts[ok]).T) > 1.0)[0]
            out[np.flatnonzero(ok)[bad]] = math.nan
        return out

    def distort(self, pts) -> np.ndarray:
        """歪みのないピンホールの画素 (N, 2) → 実際の画像上の画素（疑似データ生成用）。画像の外すぎる点は NaN"""
        pts = np.asarray(pts, float).reshape(-1, 2)
        if not self.distorted:
            return pts.copy()
        n = (pts - [self.cx, self.cy]) / [self.fx, self.fy]
        out = np.full_like(pts, math.nan)
        ok = np.isfinite(n).all(axis=1) & (np.hypot(n[:, 0], n[:, 1]) < self._r_max)
        if ok.any():
            out[ok] = self._distort_raw(pts[ok])
        return out

    def _distort_raw(self, pts: np.ndarray) -> np.ndarray:
        n = (pts - [self.cx, self.cy]) / [self.fx, self.fy]
        obj = np.column_stack([n, np.ones(len(n))]).reshape(-1, 1, 3)
        zero = np.zeros(3)
        if self.distortion_model == FISHEYE:
            p, _ = cv2.fisheye.projectPoints(obj, zero, zero, self._K, self.d[:4])
        else:
            p, _ = cv2.projectPoints(obj, zero, zero, self._K, self.d)
        return p.reshape(-1, 2)

    def ray(self, u: float, v: float) -> np.ndarray:
        """画素 (u, v) を通る視線の向き（base_link、単位ベクトル）"""
        d = self.rotation @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        return d / np.linalg.norm(d)

    def intersect_height(self, u: float, v: float, z: float) -> Optional[np.ndarray]:
        """視線と高さ z の水平面との交点。視線が届かなければ None。"""
        d = self.ray(u, v)
        if abs(d[2]) < 1e-6:
            return None
        t = (z - self.position[2]) / d[2]
        if t <= 0:
            return None
        return self.position + t * d

    def point_at_depth(self, u: float, v: float, depth: float) -> np.ndarray:
        """光軸方向の奥行き depth [m] にある、画素 (u, v) の点"""
        p = np.array([(u - self.cx) / self.fx * depth, (v - self.cy) / self.fy * depth, depth])
        return self.position + self.rotation @ p

    def point_at_horizontal_distance(self, u: float, v: float, dist: float) -> Optional[np.ndarray]:
        """視線上で、カメラからの水平距離が dist になる点"""
        d = self.ray(u, v)
        h = math.hypot(d[0], d[1])
        if h < 1e-6:
            return None
        return self.position + (dist / h) * d

    def project(self, p, distort: bool = True) -> np.ndarray:
        """base_link の点を画素へ（テスト・疑似データ生成用）。カメラの後ろなら NaN。
        distort が True なら歪みを加えた実際の画像上の画素、False なら歪みのない画素。"""
        q = self.rotation.T @ (np.asarray(p, float) - self.position)
        if q[2] <= 1e-6:
            return np.array([math.nan, math.nan])
        uv = np.array([self.fx * q[0] / q[2] + self.cx, self.fy * q[1] / q[2] + self.cy])
        return self.distort(uv)[0] if distort and self.distorted else uv


def mount_rotation(pitch_rad: float, yaw_rad: float = 0.0) -> np.ndarray:
    """下向き pitch、左向き yaw で取り付けたカメラの、光学座標系 → base_link の回転"""
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    forward = np.array([cp, 0.0, -sp])
    right = np.array([0.0, -1.0, 0.0])
    down = np.array([-sp, 0.0, -cp])
    r = np.column_stack([right, down, forward])
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ r


# 画像を時計回りに回す角度 → cv2.rotate の指定
ROTATIONS = {0: None, 90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def normalize_rotation(deg) -> int:
    """時計回りの角度（-90 は 270）．0 / 90 / 180 / 270 以外はエラー"""
    r = int(round(float(deg))) % 360
    if r not in ROTATIONS:
        raise ValueError(f"画像を回す角度は 0 / 90 / 180 / 270（-90）のどれか: {deg}")
    return r


def rotate_image(img: np.ndarray, deg: int) -> np.ndarray:
    """画像を時計回りに deg 回す"""
    code = ROTATIONS[normalize_rotation(deg)]
    return img if code is None else cv2.rotate(img, code)


def rotate_pixels(pts, width: int, height: int, deg: int) -> np.ndarray:
    """回す前の画像の画素 (N, 2) → 時計回りに deg 回した画像での画素（width, height は回す前）"""
    pts = np.asarray(pts, float).reshape(-1, 2)
    u, v = pts[:, 0], pts[:, 1]
    r = normalize_rotation(deg)
    if r == 90:
        return np.column_stack([height - 1 - v, u])
    if r == 180:
        return np.column_stack([width - 1 - u, height - 1 - v])
    if r == 270:
        return np.column_stack([v, width - 1 - u])
    return pts.copy()


def rotate_intrinsics(width: int, height: int, k, distortion_model: str, d, deg: int):
    """画像を時計回りに deg 回したときの (width, height, k, d)．k は CameraInfo.k（9 要素），d は CameraInfo.d．

    焦点距離は縦横が入れ替わり，主点は rotate_pixels と同じく動く．歪みのうち半径方向の係数は回しても変わらず，
    接線方向の p1, p2（plumb_bob / rational_polynomial の 3, 4 番目）だけが入れ替わる．"""
    r = normalize_rotation(deg)
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    d = [float(x) for x in d]
    tangential = distortion_model != FISHEYE and len(d) >= 4
    if tangential and len(d) > 8:
        raise ValueError(f"歪み係数が {len(d)} 個（thin prism など）のときは回せない")
    p1, p2 = (d[2], d[3]) if tangential else (0.0, 0.0)
    if r == 90:
        width, height, fx, fy, cx, cy, p1, p2 = height, width, fy, fx, height - 1 - cy, cx, p2, -p1
    elif r == 180:
        cx, cy, p1, p2 = width - 1 - cx, height - 1 - cy, -p1, -p2
    elif r == 270:
        width, height, fx, fy, cx, cy, p1, p2 = height, width, fy, fx, cy, width - 1 - cx, -p2, p1
    if tangential:
        d[2], d[3] = p1, p2
    return width, height, [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0], d


@dataclass
class CameraMount:
    """カメラの取り付け（base_link 基準）。既定値は chair.urdf.xacro の仮置きと同じ。"""
    camera_x: float = -0.07
    camera_y: float = 0.0
    camera_z: float = 0.86
    camera_pitch_deg: float = 20.0   # 下向きが正
    camera_yaw_deg: float = 0.0      # 左向きが正
    camera_hfov_deg: float = 90.0    # CameraInfo が来ないときに使う水平画角
    # CameraInfo が来ないとき（か、来た CameraInfo の歪み係数がすべて 0 のとき）に使う歪み
    camera_distortion_model: str = "plumb_bob"
    camera_d: list = field(default_factory=lambda: [0.0] * 5)

    def model(self, width: int, height: int, k=None, distortion_model: str = "", d=None) -> CameraModel:
        """k, distortion_model, d は CameraInfo の値（なければ画角とこのクラスの値を使う）"""
        pos = [self.camera_x, self.camera_y, self.camera_z]
        pitch, yaw = math.radians(self.camera_pitch_deg), math.radians(self.camera_yaw_deg)
        if d is None or not np.any(d):
            distortion_model, d = self.camera_distortion_model, self.camera_d
        if k is not None and k[0] > 0:
            return CameraModel.from_k(width, height, k, pos, pitch, yaw, distortion_model, d)
        return CameraModel.from_fov(width, height, math.radians(self.camera_hfov_deg), pos, pitch, yaw,
                                    distortion_model, d)
