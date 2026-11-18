"""ROS メッセージ ⇄ core のデータの変換。"""
from __future__ import annotations

import array
import dataclasses
import math

import numpy as np
from chair_interfaces.msg import PersonDetection, PersonDetections, PersonState
from rclpy.node import Node
from sensor_msgs.msg import Image

from .core.camera import CameraModel, CameraMount
from .core.params import PerceptionParams
from .core.pipeline import FrameResult


def _declare(node: Node, cls):
    def default(f):
        return f.default_factory() if f.default is dataclasses.MISSING else f.default
    return cls(**{f.name: node.declare_parameter(f.name, default(f)).value for f in dataclasses.fields(cls)})


def declare_perception_params(node: Node) -> tuple[PerceptionParams, CameraMount]:
    return _declare(node, PerceptionParams), _declare(node, CameraMount)


def image_to_bgr(msg: Image) -> np.ndarray:
    ch = {"bgr8": 3, "rgb8": 3, "mono8": 1, "bgra8": 4, "rgba8": 4}.get(msg.encoding)
    if ch is None:
        raise ValueError(f"未対応のエンコーディング: {msg.encoding}")
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding == "rgb8":
        return a[:, :, ::-1].copy()
    if msg.encoding == "rgba8":
        return a[:, :, 2::-1].copy()
    if msg.encoding == "bgra8":
        return a[:, :, :3].copy()
    if msg.encoding == "mono8":
        return np.repeat(a, 3, axis=2)
    return a.copy()


def bgr_to_image(img: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = img.shape[:2]
    msg.encoding = "bgr8"
    msg.step = msg.width * 3
    # bytes をそのまま代入すると rclpy が 1 要素ずつ検査して 30 ms ほどかかる。array('B') なら検査を省ける
    msg.data = array.array("B", np.ascontiguousarray(img).tobytes())
    return msg


def to_person_state(result: FrameResult, header) -> PersonState:
    msg = PersonState()
    msg.header = header
    msg.header.frame_id = "base_link"
    msg.person_count = len(result.people)
    t = result.target
    msg.detected = t is not None
    msg.distance_m = t.m.distance_m if t is not None else math.nan
    if t is not None:
        msg.intent = t.j.intent
        msg.posture = t.j.posture
        msg.confidence = t.m.confidence
    return msg


def to_detections(result: FrameResult, header, cam: CameraModel) -> PersonDetections:
    msg = PersonDetections()
    msg.header = header
    msg.target_index = result.target_index
    msg.image_width, msg.image_height = cam.width, cam.height
    msg.camera_k = [float(cam.fx), float(cam.fy), float(cam.cx), float(cam.cy)]
    msg.distortion_model = cam.distortion_model
    msg.camera_d = [float(x) for x in cam.d]
    for pr in result.people:
        d = PersonDetection()
        d.track_id = pr.track_id
        d.keypoints = pr.keypoints.astype(np.float32).reshape(-1).tolist()
        d.scores = pr.scores.astype(np.float32).tolist()
        d.bbox_x_min, d.bbox_y_min, d.bbox_x_max, d.bbox_y_max = pr.m.bbox
        d.distance_m = pr.m.distance_m
        d.bearing_rad = pr.m.bearing_rad
        d.hip_height_m = pr.m.hip_height_m
        d.hip_velocity_mps = pr.j.hip_velocity_mps
        d.approach_mps = pr.j.approach_mps
        d.distance_source = pr.m.source
        d.posture = pr.j.posture
        d.intent = pr.j.intent
        msg.people.append(d)
    return msg
