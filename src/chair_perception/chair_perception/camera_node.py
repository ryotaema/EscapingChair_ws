"""Webカメラ・動画ファイル・画像フォルダを sim のカメラと同じトピックで送る。

  source: front            → 前カメラ（Innomaker U20CAM）を名前で探す．番号が変わっても，内蔵カメラと間違えない
          0 / /dev/video0  → Webカメラ
          xxx.mp4          → 動画ファイル（元の fps で再生、loop で繰り返し）
          フォルダ          → 中の画像を名前順に fps で送る
出力  front_camera/image_raw (bgr8), front_camera/camera_info
      front_camera/image_raw/compressed (JPEG。記録用。publish_compressed が true のとき)
CameraInfo の内部パラメータは calibration_file（tools/calibrate_camera.py か ROS の camera_calibration が出す
YAML）から読む．なければ camera_hfov_deg（と fx）から作り，歪みなしとする．
キャリブレーションと違う解像度で使うときは fx などを拡大縮小する（歪み係数はそのまま使える）．
rotate:   画像を時計回りに回す角度（0 / 90 / 180 / 270．-90 は 270）．カメラを 90° 回して縦長に付けるとき用．
          CameraInfo（大きさ・内部パラメータ・歪み係数）も回した画像に合わせるので，キャリブレーションは回す前の
          画像でとったものをそのまま使う．向きは，回したあとの画像で人の頭が上に来るほうを選ぶ．
          width / height / camera_hfov_deg は回す前（カメラが出す画像）の値．
camera_controls: Webカメラの露光などを開いた直後に書く（"auto_exposure=1,exposure_time_absolute=100,gain=30"）．
          名前と範囲は `ros2 run chair_perception v4l2_controls /dev/video0` で見られる．空なら何も変えない．
"""
from __future__ import annotations

import array
import glob
import math
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header

from . import v4l2_controls
from .core.camera import normalize_rotation, rotate_image, rotate_intrinsics
from .ros_convert import bgr_to_image

FRONT_CAMERA_GLOB = "/dev/v4l/by-id/*Innomaker-U20CAM*-video-index0"
IMAGE_EXT = (".jpg", ".jpeg", ".png", ".bmp")
REOPEN_S = 1.0  # カメラが読めなくなってからこれだけたったら開き直す（USB が抜けて挿し直されたとき）．開き直しの間隔も同じ


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        p = self.declare_parameter
        self.source = resolve_source(str(p("source", "0").value))
        self.width = p("width", 640).value
        self.height = p("height", 480).value
        fps = p("fps", 30.0).value
        self.loop = p("loop", True).value
        self.frame_id = p("frame_id", "front_camera_optical_frame").value
        self.compressed = p("publish_compressed", True).value
        self.jpeg_quality = p("jpeg_quality", 85).value
        self.hfov = math.radians(p("camera_hfov_deg", 90.0).value)
        self.fx = p("fx", 0.0).value  # 0 なら画角から計算
        self.rotate = normalize_rotation(p("rotate", 0).value)
        self.controls = str(p("camera_controls", "").value)
        self.calib = load_calibration(p("calibration_file", "").value)
        if self.calib:
            self.get_logger().info(f"キャリブレーション {self.calib['path']}（{self.calib['size'][0]}x{self.calib['size'][1]}、"
                                   f"{self.calib['model']} {np.round(self.calib['d'], 4).tolist()}）")

        self.files: list[str] = []
        self.cap = None
        self.fps = fps
        self.live = False          # 本物のカメラ（抜けたら開き直す）
        self._fail_since = None    # 読めなくなった時刻
        self._last_try = 0.0       # 最後に開き直そうとした時刻
        if os.path.isdir(self.source):
            self.files = sorted(f for f in glob.glob(os.path.join(self.source, "*")) if f.lower().endswith(IMAGE_EXT))
            if not self.files:
                raise RuntimeError(f"画像がない: {self.source}")
            self._index = 0
        elif os.path.isfile(self.source):
            self.cap = cv2.VideoCapture(self.source)
            if not self.cap.isOpened():
                raise RuntimeError(f"開けない: {self.source}")
            fps = self.cap.get(cv2.CAP_PROP_FPS) or fps
        else:
            self.live = True
            if not self._open_device():
                raise RuntimeError(f"開けない: {self.source}")
        # 画像は大きく、best effort だと DDS の断片化で大半が落ちるので reliable（最新 2 枚だけ保持）
        image_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = self.create_publisher(Image, "front_camera/image_raw", image_qos)
        self.info_pub = self.create_publisher(CameraInfo, "front_camera/camera_info", qos_profile_sensor_data)
        self.jpeg_pub = self.create_publisher(CompressedImage, "front_camera/image_raw/compressed", image_qos)
        self.create_timer(1.0 / fps, self._tick)
        self._checked_size = None
        self.get_logger().info(f"カメラ入力 {self.source}（{fps:.1f} fps）"
                               + (f"，画像を時計回りに {self.rotate}° 回して送る" if self.rotate else ""))

    def _open_device(self) -> bool:
        """本物のカメラを開いて設定する．開けなければ False"""
        dev = int(self.source) if self.source.isdigit() else self.source
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return False
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        if hasattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC"):  # 抜けたときに read が長く待たないように
            cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, int(REOPEN_S * 1000))
        self.cap = cap
        self._apply_controls(self.controls)
        return True

    def _read_live(self) -> np.ndarray | None:
        """本物のカメラから 1 枚．読めない状態が REOPEN_S 続いたら閉じて，REOPEN_S ごとに開き直す"""
        now = time.monotonic()
        if self.cap is None:
            if now - self._last_try >= REOPEN_S:
                self._last_try = now
                if self._open_device():
                    self._fail_since = None
                    self.get_logger().info(f"カメラを開き直した: {self.source}")
            return None
        ok, img = self.cap.read()
        if ok:
            self._fail_since = None
            return img
        if self._fail_since is None:
            self._fail_since = now
        elif now - self._fail_since >= REOPEN_S:
            self.get_logger().warning(f"カメラから {now - self._fail_since:.1f} 秒読めない（USB が抜けた？）．開き直す: {self.source}")
            self.cap.release()
            self.cap = None
            self._last_try = now
        return None

    def _apply_controls(self, controls: str) -> None:
        """露光などを書く（docs/dds_image_transport.md の「カメラの設定」）．失敗してもカメラは止めない"""
        dev = v4l2_controls.device_path(self.source)
        if not controls or dev is None:
            return
        try:
            self.get_logger().info(f"カメラの設定 {dev}: {', '.join(v4l2_controls.apply(dev, controls))}")
        except Exception as e:
            self.get_logger().warning(f"カメラの設定を書けなかった（{dev}，{controls}）: {e}")

    def _read(self) -> np.ndarray | None:
        if self.files:
            if self._index >= len(self.files):
                if not self.loop:
                    return None
                self._index = 0
            img = cv2.imread(self.files[self._index])
            self._index += 1
            return img
        if self.live:
            return self._read_live()
        ok, img = self.cap.read()
        if not ok and self.loop and os.path.isfile(self.source):
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, img = self.cap.read()
        return img if ok else None

    def _tick(self) -> None:
        img = self._read()
        if img is None:
            return
        if self.files or os.path.isfile(self.source):
            img = _letterbox(img, self.width, self.height)
        raw_w, raw_h = img.shape[1], img.shape[0]
        img = rotate_image(img, self.rotate)
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.frame_id)
        self.image_pub.publish(bgr_to_image(img, header))
        self.info_pub.publish(self._info(header, raw_w, raw_h))
        if self.compressed and self.jpeg_pub.get_subscription_count() > 0:
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            if ok:
                self.jpeg_pub.publish(CompressedImage(header=header, format="jpeg", data=array.array("B", buf.tobytes())))

    def _info(self, header, w: int, h: int) -> CameraInfo:
        """w, h は回す前の画像の大きさ．回す前の内部パラメータを作ってから，rotate に合わせて回す"""
        if self.calib:
            self._check_calib_size(w, h)
            sx, sy = w / self.calib["size"][0], h / self.calib["size"][1]
            k = self.calib["k"]
            fx, fy, cx, cy = k[0] * sx, k[4] * sy, k[2] * sx, k[5] * sy
            model, d = self.calib["model"], self.calib["d"]
        else:
            fx = fy = self.fx or (w / 2) / math.tan(self.hfov / 2)
            cx, cy, model, d = w / 2, h / 2, "plumb_bob", [0.0] * 5
        k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        w, h, k, d = rotate_intrinsics(w, h, k, model, d, self.rotate)
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        msg = CameraInfo(header=header, width=w, height=h, distortion_model=model)
        msg.k = k
        msg.d = [float(x) for x in d]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg


    def _check_calib_size(self, w: int, h: int) -> None:
        """キャリブレーションと縦横比が違えば一度だけ警告する（4:3 でとった値を 16:9 に使うなど．拡大縮小では合わない）"""
        if self._checked_size == (w, h):
            return
        self._checked_size = (w, h)
        cw, ch = self.calib["size"]
        if abs(w / h - cw / ch) > 0.01:
            hint = "（回したあとの画像でとったのなら，回す前の画像でとり直す）" if abs(w / h - ch / cw) < 0.01 else ""
            self.get_logger().warning(f"キャリブレーション（{cw}x{ch}）と画像（{w}x{h}，回す前）の縦横比が違う．"
                                      f"この解像度でキャリブレーションし直す{hint}")


def resolve_source(source: str) -> str:
    """"front" → 前カメラのデバイス．見つからなければ RuntimeError（別のカメラで代用しない）"""
    if source != "front":
        return source
    found = sorted(glob.glob(FRONT_CAMERA_GLOB))
    if len(found) != 1:
        raise RuntimeError(f"前カメラが{'見つからない' if not found else '複数ある'}（{FRONT_CAMERA_GLOB}）: {found}")
    return found[0]


def load_calibration(path: str) -> dict | None:
    """camera_calibration 形式の YAML → {k, d, model, size, path}"""
    if not path or path == "none":
        return None
    doc = yaml.safe_load(open(os.path.expanduser(path)))
    return {"k": [float(x) for x in doc["camera_matrix"]["data"]],
            "d": [float(x) for x in doc["distortion_coefficients"]["data"]],
            "model": doc.get("distortion_model", "plumb_bob"),
            "size": (int(doc["image_width"]), int(doc["image_height"])), "path": path}


def _letterbox(img: np.ndarray, w: int, h: int) -> np.ndarray:
    """縦横比を保って w x h に収める（余白は黒）"""
    s = min(w / img.shape[1], h / img.shape[0])
    r = cv2.resize(img, (int(img.shape[1] * s), int(img.shape[0] * s)))
    out = np.zeros((h, w, 3), np.uint8)
    y0, x0 = (h - r.shape[0]) // 2, (w - r.shape[1]) // 2
    out[y0:y0 + r.shape[0], x0:x0 + r.shape[1]] = r
    return out


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
