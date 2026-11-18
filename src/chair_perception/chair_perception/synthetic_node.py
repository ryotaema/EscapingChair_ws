"""sim の真値（椅子と人の位置・腰の高さ）から疑似関節を作り、認識ノードと同じ判定にかけて PersonState を出す。

Gazebo の四角い人モデルは姿勢推定にかからないので、姿勢推定の部分だけを「真値の 3D 関節をカメラに投影し、
誤差を足したもの」で置き換える。距離・腰の高さ・追跡・姿勢と意図の判定（core/）は実機と同じコードを通る。

入力  ground_truth/odom（椅子）, person/odom（人）, person/hip（sim_person が指令する腰の上下 [m]、立った状態が 0）
出力  perception/person_state, perception/detections（perception_node と同じ）
      perception/debug_image（publish_debug_image が true のとき。黒地に骨格を描く）

5 秒ごとに、真値と比べた距離・腰の高さの誤差をログに出す。

detector_profile で姿勢推定の誤差のまね方を選ぶ。
  ideal              : 一様な誤差（pixel_noise_px・keypoint_dropout）。判定ロジックの確認用
  rtmo_s / rtmo_m / rtmo_l / topdown_m : 近距離で胴が写らないほど関節を取りこぼす（crop_test の結果）。
                       カメラ位置の比較用（core/synthetic.py の DetectorModel）
"""
from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from chair_interfaces.msg import PersonDetections, PersonState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64

from .core.draw import draw
from .core.pipeline import Pipeline
from .core.synthetic import DetectorModel, degrade, faces_camera, joints_3d, observe
from .ros_convert import bgr_to_image, declare_perception_params, to_detections, to_person_state


def _pose(msg: Odometry) -> tuple[float, float, float]:
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SyntheticPerception(Node):
    def __init__(self):
        super().__init__("synthetic_perception")
        self.params, self.mount = declare_perception_params(self)
        p = self.declare_parameter
        width, height = p("image_width", 640).value, p("image_height", 480).value
        rate = p("rate_hz", 30.0).value
        self.standing_hip = p("standing_hip_m", 0.90).value  # person/hip = 0 のときの腰の高さ
        # 姿勢推定の誤差のまね（実録画で合わせる）
        self.pixel_noise = p("pixel_noise_px", 2.0).value
        self.kp_dropout = p("keypoint_dropout", 0.05).value
        self.score_noise = p("score_noise", 0.1).value
        self.miss_prob = p("miss_prob", 0.03).value          # フレームごとに人を丸ごと見落とす確率
        self.min_visible = p("min_visible_keypoints", 4).value
        self.debug = p("publish_debug_image", False).value
        seed = p("seed", -1).value
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        profile = p("detector_profile", "ideal").value
        self.detector = None if profile == "ideal" else DetectorModel(profile, self.rng, self.pixel_noise)

        self.camera = self.mount.model(width, height)
        self.pipeline = Pipeline(self.camera, self.params)
        self.chair = self.person = None
        self.hip_offset = 0.0
        self.create_subscription(Odometry, "ground_truth/odom", lambda m: setattr(self, "chair", _pose(m)), 10)
        self.create_subscription(Odometry, "person/odom", lambda m: setattr(self, "person", _pose(m)), 10)
        self.create_subscription(Float64, "person/hip", lambda m: setattr(self, "hip_offset", m.data), 10)
        self.state_pub = self.create_publisher(PersonState, "perception/person_state", 10)
        self.det_pub = self.create_publisher(PersonDetections, "perception/detections", 10)
        self.debug_pub = self.create_publisher(Image, "perception/debug_image", 2)
        self.create_timer(1.0 / rate, self._tick)
        self._err: list[tuple[float, float]] = []
        self._t_log = time.monotonic()
        self.get_logger().info(
            f"疑似関節（{profile}）: カメラ {width}x{height} fx={self.camera.fx:.1f} 位置 "
            f"({self.mount.camera_x}, {self.mount.camera_z}) 下向き {self.mount.camera_pitch_deg}° 水平画角 {self.mount.camera_hfov_deg}°")

    def _truth(self):
        """人の位置と向き・腰の高さを椅子（base_link）座標で返す"""
        cx, cy, cyaw = self.chair
        px, py, pyaw = self.person
        c, s = math.cos(cyaw), math.sin(cyaw)
        dx, dy = px - cx, py - cy
        return c * dx + s * dy, -s * dx + c * dy, pyaw - cyaw, self.standing_hip + self.hip_offset

    def _tick(self) -> None:
        now = self.get_clock().now()
        if self.chair is None or self.person is None or now.nanoseconds == 0:
            return
        x, y, yaw, hip = self._truth()
        kps, scs = np.zeros((0, 17, 2)), np.zeros((0, 17))
        if self.rng.random() >= self.miss_prob:
            joints, facing = joints_3d(x, y, yaw, hip), faces_camera(self.camera, x, y, yaw)
            if self.detector is not None:
                kp, sc, _ = self.detector(self.camera, joints, facing)
            else:
                kp, sc = observe(self.camera, joints, facing)
                kp, sc = degrade(kp, sc, self.rng, self.pixel_noise, self.kp_dropout, self.score_noise)
            if (sc > 0).sum() >= self.min_visible:
                kps, scs = kp[None], sc[None]

        stamp = now.nanoseconds * 1e-9
        result = self.pipeline.process(stamp, kps, scs)
        header = PersonState().header
        header.stamp = now.to_msg()
        header.frame_id = "base_link"
        self.state_pub.publish(to_person_state(result, header))
        self.det_pub.publish(to_detections(result, header, self.camera))
        if self.debug and self.debug_pub.get_subscription_count() > 0:
            canvas = np.zeros((self.camera.height, self.camera.width, 3), np.uint8)
            info = f"truth d={math.hypot(x, y):.2f} hip={hip:.2f}"
            self.debug_pub.publish(bgr_to_image(draw(canvas, result, self.params.keypoint_score_thr, info), header))
        self._log_error(result, x, y, hip)

    def _log_error(self, result, x: float, y: float, hip: float) -> None:
        t = result.target
        if t is not None:
            # 距離は base_link 原点から腰までの水平距離（features.py と同じ定義）
            self._err.append((t.m.distance_m - math.hypot(x, y), t.m.hip_height_m - hip))
        if time.monotonic() - self._t_log < 5.0:
            return
        if self._err:
            e = np.abs(np.array(self._err))  # 腰が見えないフレームは NaN なので nan 系で集計する
            self.get_logger().info(
                f"真値との差（中央値 / 95%）距離 {np.nanmedian(e[:, 0]):.2f} / {np.nanpercentile(e[:, 0], 95):.2f} m, "
                f"腰の高さ {np.nanmedian(e[:, 1]):.2f} / {np.nanpercentile(e[:, 1], 95):.2f} m（{len(e)} フレーム）")
        self._err = []
        self._t_log = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
