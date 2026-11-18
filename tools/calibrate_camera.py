#!/usr/bin/env python3
"""チェスボードでカメラの内部パラメータとレンズ歪みを求め，ROS の camera_calibration と同じ形式の YAML に書く．

  # Webカメラを見ながら撮る（スペースで 1 枚撮る，a で自動撮影の切り替え，c で計算，q で終了）
  python3 tools/calibrate_camera.py --source 0 --board 9x6 --square 0.024 --out my_camera.yaml
  # 撮りためた画像から
  python3 tools/calibrate_camera.py --images calib_imgs/ --board 9x6 --square 0.024 --out my_camera.yaml

--board はチェスボードの「内側の角」の数（横 x 縦）．マス 10x7 の板なら 9x6．
--square はマスの一辺 [m]（内部パラメータと歪みだけなら，値が違っても結果は変わらない）．
画角の端まで歪みを正しく求めるため，板を画面の四隅・端に寄せた画像や，傾けた画像を多めに撮る（20 枚以上）．
解像度は認識で使うもの（camera_node の width, height。既定 640x480）にそろえる．
出力した YAML は perception.launch.py calibration:=<YAML> で使う．
"""
from __future__ import annotations

import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np
import yaml

CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)


def find_corners(gray: np.ndarray, board: tuple[int, int]):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok, corners = cv2.findChessboardCorners(gray, board, flags)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), CRITERIA)


def calibrate(corners: list, size: tuple[int, int], board: tuple[int, int], square: float, fisheye: bool):
    obj = np.zeros((board[0] * board[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:board[0], 0:board[1]].T.reshape(-1, 2) * square
    if fisheye:
        flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
        k, d = np.zeros((3, 3)), np.zeros((4, 1))
        rms, k, d, _, _ = cv2.fisheye.calibrate([obj.reshape(-1, 1, 3)] * len(corners),
                                                [c.reshape(-1, 1, 2) for c in corners], size, k, d,
                                                flags=flags, criteria=CRITERIA)
        return rms, k, d.reshape(-1), "equidistant"
    rms, k, d, _, _ = cv2.calibrateCamera([obj] * len(corners), corners, size, None, None)
    return rms, k, d.reshape(-1), "plumb_bob"


def to_yaml(k: np.ndarray, d: np.ndarray, model: str, size: tuple[int, int], name: str) -> dict:
    p = np.hstack([k, np.zeros((3, 1))])
    return {
        "image_width": size[0], "image_height": size[1], "camera_name": name,
        "camera_matrix": {"rows": 3, "cols": 3, "data": [float(x) for x in k.reshape(-1)]},
        "distortion_model": model,
        "distortion_coefficients": {"rows": 1, "cols": len(d), "data": [float(x) for x in d]},
        "rectification_matrix": {"rows": 3, "cols": 3, "data": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]},
        "projection_matrix": {"rows": 3, "cols": 4, "data": [float(x) for x in p.reshape(-1)]},
    }


def coverage(corners: list, size: tuple[int, int], grid: int = 4) -> np.ndarray:
    """画面を grid x grid に分け，角が 1 つでも入った画像の枚数"""
    cov = np.zeros((grid, grid), int)
    for c in corners:
        pts = c.reshape(-1, 2)
        cells = {(min(int(y / size[1] * grid), grid - 1), min(int(x / size[0] * grid), grid - 1)) for x, y in pts}
        for cell in cells:
            cov[cell] += 1
    return cov


def report(rms, k, d, model, size, corners):
    w, h = size
    print(f"\n{len(corners)} 枚，再投影誤差 RMS {rms:.3f} px（0.5 px 以下が目安）")
    print(f"fx={k[0, 0]:.1f} fy={k[1, 1]:.1f} cx={k[0, 2]:.1f} cy={k[1, 2]:.1f}，{model} d={np.round(d, 4).tolist()}")
    print(f"歪みを除いた画角（中心を通る線）：水平 {2 * math.degrees(math.atan(w / 2 / k[0, 0])):.1f}°，"
          f"垂直 {2 * math.degrees(math.atan(h / 2 / k[1, 1])):.1f}°")
    cov = coverage(corners, size)
    print("画面の区画ごとの枚数（0 や少ない区画があれば，そこに板を寄せて撮り足す）：")
    for row in cov:
        print("   " + " ".join(f"{n:3d}" for n in row))


def undistort_preview(img, k, d, model):
    if model == "equidistant":
        m1, m2 = cv2.fisheye.initUndistortRectifyMap(k, d[:4], np.eye(3), k, img.shape[1::-1], cv2.CV_16SC2)
    else:
        m1, m2 = cv2.initUndistortRectifyMap(k, d, np.eye(3), k, img.shape[1::-1], cv2.CV_16SC2)
    return cv2.remap(img, m1, m2, cv2.INTER_LINEAR)


def from_images(a, board) -> tuple[list, tuple[int, int]]:
    files = sorted(f for f in glob.glob(os.path.join(a.images, "*"))
                   if f.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")))
    corners, size = [], None
    for f in files:
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        size = size or gray.shape[::-1]
        if gray.shape[::-1] != size:
            print(f"解像度が違うので飛ばす: {f}")
            continue
        c = find_corners(gray, board)
        print(f"{'OK ' if c is not None else 'なし'} {f}")
        if c is not None:
            corners.append(c)
    return corners, size


def from_camera(a, board) -> tuple[list, tuple[int, int], np.ndarray | None]:
    dev = int(a.source) if a.source.isdigit() else a.source
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2) if isinstance(dev, int) else cv2.VideoCapture(dev)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    if not cap.isOpened():
        sys.exit(f"開けない: {a.source}")
    corners, size, auto, last, img = [], None, False, None, None
    if a.save_images:
        os.makedirs(a.save_images, exist_ok=True)
    print("スペース: 撮る / a: 自動撮影の切り替え / c: 計算して終了 / q: 中止")
    while True:
        ok, img = cap.read()
        if not ok:
            continue
        size = img.shape[1::-1]
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        c = find_corners(gray, board)
        view = img.copy()
        if c is not None:
            cv2.drawChessboardCorners(view, board, c, True)
        for prev in corners:  # 撮った位置を薄く表示
            x0, y0 = prev.reshape(-1, 2).min(0).astype(int)
            x1, y1 = prev.reshape(-1, 2).max(0).astype(int)
            cv2.rectangle(view, (x0, y0), (x1, y1), (0, 160, 0), 1)
        cv2.putText(view, f"{len(corners)} shots  auto={'on' if auto else 'off'}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow("calibrate", view)
        key = cv2.waitKey(1) & 0xFF
        # 自動撮影：前に撮った位置から板の中心が画面の 1/10 以上動いたら撮る
        moved = c is not None and (last is None or np.linalg.norm(c.reshape(-1, 2).mean(0) - last) > size[0] / 10)
        if c is not None and (key == ord(" ") or (auto and moved)):
            corners.append(c)
            last = c.reshape(-1, 2).mean(0)
            if a.save_images:
                cv2.imwrite(os.path.join(a.save_images, f"{len(corners):03d}.png"), img)
        elif key == ord("a"):
            auto = not auto
        elif key == ord("c"):
            break
        elif key == ord("q"):
            sys.exit("中止")
    cv2.destroyAllWindows()
    return corners, size, img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--source", help="Webカメラ番号かデバイス")
    src.add_argument("--images", help="撮りためた画像のフォルダ")
    ap.add_argument("--board", default="9x6", help="内側の角の数（横x縦）")
    ap.add_argument("--square", type=float, default=0.025, help="マスの一辺 [m]")
    ap.add_argument("--fisheye", action="store_true", help="魚眼モデル（equidistant）で求める．水平 120° を超える広角向け")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--save-images", default="", help="--source のとき，撮った画像をこのフォルダに保存する")
    ap.add_argument("--name", default="front_camera")
    ap.add_argument("--out", default="camera_calib.yaml")
    a = ap.parse_args()
    board = tuple(int(x) for x in a.board.lower().split("x"))

    last_img = None
    if a.images:
        corners, size = from_images(a, board)
    else:
        corners, size, last_img = from_camera(a, board)
    if len(corners) < 8:
        sys.exit(f"チェスボードが写った画像が {len(corners)} 枚しかない（20 枚以上を推奨）")

    rms, k, d, model = calibrate(corners, size, board, a.square, a.fisheye)
    report(rms, k, d, model, size, corners)
    with open(a.out, "w") as f:
        yaml.safe_dump(to_yaml(k, d, model, size, a.name), f, sort_keys=False)
    print(f"保存: {a.out}")
    if last_img is not None:  # 直線がまっすぐになっているか目で確かめる
        cv2.imshow("undistorted (any key to close)", np.hstack([last_img, undistort_preview(last_img, k, d, model)]))
        cv2.waitKey(0)


if __name__ == "__main__":
    main()
