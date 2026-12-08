"""カメラ画像 → 姿勢推定 → PersonState。ロジックは core/ に置き、ここは入出力の変換だけ。

入力  front_camera/image_raw, front_camera/camera_info（なければ camera_hfov_deg・camera_d から内部パラメータを作る）
      レンズ歪みは CameraInfo の d（すべて 0 ならパラメータ camera_d）で、関節の座標だけを補正する
出力  perception/person_state  : behavior が使う（sim_person・fake_perception と同じトピック）
      perception/detections    : 人ごとの関節と特徴量（記録・再処理用）
      perception/debug_image   : 骨格の重ね描き（publish_debug_image が true のとき）

推論は別スレッドで最新の画像だけを処理する（遅れて溜まった画像は捨てる）。
"""
from __future__ import annotations

import threading
import time

import numpy as np
import rclpy
from chair_interfaces.msg import PersonDetections, PersonState
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from .core.draw import draw
from .core.estimator import PoseEstimator
from .core.pipeline import Pipeline
from .ros_convert import bgr_to_image, declare_perception_params, image_to_bgr, to_detections, to_person_state


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        self.params, self.mount = declare_perception_params(self)
        model = self.declare_parameter("model", "rtmo_s").value
        device = self.declare_parameter("device", "cuda").value
        model_path = self.declare_parameter("model_path", "").value
        det_thr = self.declare_parameter("detection_score_thr", 0.3).value
        self.debug = self.declare_parameter("publish_debug_image", True).value
        # 画像の QoS。reliable の送信側（camera_node・Gazebo bridge）には reliable で受ける
        # （best effort だと大きな画像が DDS で落ちる）。best effort でしか送らないドライバなら best_effort に
        reliability = self.declare_parameter("image_reliability", "reliable").value

        self.get_logger().info(f"姿勢推定モデル {model}（{device}）を読み込み中")
        self.estimator = PoseEstimator(model, device, det_thr, model_path)
        self.get_logger().info(f"使うモデル: {self.estimator.model}（{self.estimator.device}）")
        self.pipeline: Pipeline | None = None
        self._k = None
        self._dist: tuple[str, list] = ("", [])

        self.state_pub = self.create_publisher(PersonState, "perception/person_state", 10)
        self.det_pub = self.create_publisher(PersonDetections, "perception/detections", 10)
        self.debug_pub = self.create_publisher(Image, "perception/debug_image", 2)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT if reliability == "best_effort"
                               else ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, "front_camera/image_raw", self._on_image, image_qos)
        self.create_subscription(CameraInfo, "front_camera/camera_info", self._on_info, qos_profile_sensor_data)

        self._latest: Image | None = None
        self._cv = threading.Condition()
        self._stats = {"n": 0, "dropped": 0, "infer": 0.0, "latency": 0.0, "gap_max": 0.0, "t0": time.monotonic()}
        self._last_stamp: float | None = None
        self._running = True
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def _on_info(self, msg: CameraInfo) -> None:
        if self._k is None and msg.k[0] > 0:
            self._k = list(msg.k)
            self._dist = (msg.distortion_model, list(msg.d))
            self.pipeline = None  # 次の画像で作り直す

    def _on_image(self, msg: Image) -> None:
        with self._cv:
            if self._latest is not None:
                self._stats["dropped"] += 1
            self._latest = msg
            self._cv.notify()

    def _loop(self) -> None:
        while self._running and rclpy.ok():
            with self._cv:
                self._cv.wait_for(lambda: self._latest is not None or not self._running, timeout=0.5)
                msg, self._latest = self._latest, None
            if msg is not None:
                try:
                    self._process(msg)
                except Exception as e:  # 1 フレームの失敗でノードを止めない
                    self.get_logger().error(f"認識に失敗: {e}", throttle_duration_sec=2.0)

    def _process(self, msg: Image) -> None:
        img = image_to_bgr(msg)
        h, w = img.shape[:2]
        if self.pipeline is None or (self.pipeline.camera.width, self.pipeline.camera.height) != (w, h):
            cam = self.mount.model(w, h, self._k, *self._dist)
            self.pipeline = Pipeline(cam, self.params)
            dist = f"歪み {cam.distortion_model} {np.round(cam.d, 4).tolist()}" if cam.distorted else "歪み補正なし"
            self.get_logger().info(f"カメラ {w}x{h} fx={cam.fx:.1f}（{'CameraInfo' if self._k else '画角から計算'}）{dist}")

        t0 = time.perf_counter()
        kpts, scores = self.estimator(img)
        infer_ms = (time.perf_counter() - t0) * 1000
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        result = self.pipeline.process(stamp, kpts, scores)

        latency_ms = (self.get_clock().now().nanoseconds * 1e-9 - stamp) * 1000
        self.state_pub.publish(to_person_state(result, msg.header))
        det = to_detections(result, msg.header, self.pipeline.camera)
        det.inference_ms = infer_ms
        det.latency_ms = latency_ms
        self.det_pub.publish(det)
        if self.debug and self.debug_pub.get_subscription_count() > 0:
            info = f"{infer_ms:.0f}ms latency {latency_ms:.0f}ms people {len(result.people)}"
            self.debug_pub.publish(bgr_to_image(draw(img, result, self.params.keypoint_score_thr, info), msg.header))
        # 処理した画像どうしのカメラの時刻の間隔．1 枚飛ぶと 2 倍（30 fps なら 67 ms）になる．
        # 受信キュー（深さ 1）の中で上書きされた画像は「捨てた画像」に数えられないので，これで気づく
        gap_ms = (stamp - self._last_stamp) * 1000 if self._last_stamp is not None else 0.0
        self._last_stamp = stamp
        self._log_stats(infer_ms, latency_ms, gap_ms)

    def _log_stats(self, infer_ms: float, latency_ms: float, gap_ms: float) -> None:
        s = self._stats
        s["n"] += 1
        s["gap_max"] = max(s["gap_max"], gap_ms)
        s["infer"] += infer_ms
        s["latency"] += latency_ms
        el = time.monotonic() - s["t0"]
        if el >= 5.0:
            self.get_logger().info(
                f"{s['n'] / el:.1f} fps, 推論 {s['infer'] / s['n']:.1f} ms, 遅れ {s['latency'] / s['n']:.0f} ms, "
                f"捨てた画像 {s['dropped']}, 画像の間隔の最大 {s['gap_max']:.0f} ms")
            self._stats = {"n": 0, "dropped": 0, "infer": 0.0, "latency": 0.0, "gap_max": 0.0, "t0": time.monotonic()}

    def destroy_node(self):
        self._running = False
        with self._cv:
            self._cv.notify()
        self._worker.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
