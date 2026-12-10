"""記録した perception/detections を、パラメータを変えて判定し直す（姿勢推定はやり直さない）。

  ros2 run chair_perception perception_replay BAG [--params perception.yaml] [--out DIR]

出力
  DIR/<bag名>.csv : フレームごとの対象の距離・腰の高さ・速度・姿勢・意図（記録時と再処理後）
  DIR/<bag名>.png : 時系列のグラフ（matplotlib があれば）
  標準出力        : SIT_SIGN の最長連続フレーム数など（behavior の sit_sign_on_frames と比べる）
--params は perception ノードの YAML（ros__parameters）。省略時は既定値。
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import os

import numpy as np
import yaml

from .core.camera import CameraModel, CameraMount
from .core.classify import FACING_NAMES
from .core.params import PerceptionParams
from .core.pipeline import Pipeline

POSTURE = ["UNKNOWN", "STANDING", "CROUCHING", "SITTING", "ON_FLOOR"]
INTENT = ["NONE", "APPROACH", "SIT_SIGN"]
TOPIC = "/perception/detections"


def load_params(path: str) -> tuple[PerceptionParams, CameraMount]:
    values = {}
    if path:
        doc = yaml.safe_load(open(path)) or {}
        for node in doc.values():  # 最初のノードの ros__parameters
            values = (node or {}).get("ros__parameters", {})
            break

    def make(cls):
        names = {f.name for f in dataclasses.fields(cls)}
        return cls(**{k: v for k, v in values.items() if k in names})
    return make(PerceptionParams), make(CameraMount)


def read_bag(path: str):
    import rosbag2_py
    from chair_interfaces.msg import PersonDetections
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    storage = "mcap" if path.endswith(".mcap") or any(f.endswith(".mcap") for f in _ls(path)) else "sqlite3"
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
    while reader.has_next():
        _, data, _ = reader.read_next()
        yield deserialize_message(data, PersonDetections)


def _ls(path):
    return os.listdir(path) if os.path.isdir(path) else []


def longest_run(flags) -> int:
    best = run = 0
    for f in flags:
        run = run + 1 if f else 0
        best = max(best, run)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--params", default="")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    params, mount = load_params(a.params)

    pipe = None
    rows = []
    t0 = None
    for msg in read_bag(a.bag):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t0 = t if t0 is None else t0
        if pipe is None:
            k = [msg.camera_k[0], 0, msg.camera_k[2], 0, msg.camera_k[1], msg.camera_k[3], 0, 0, 1]
            cam: CameraModel = mount.model(msg.image_width, msg.image_height, k,
                                           msg.distortion_model, list(msg.camera_d))
            pipe = Pipeline(cam, params)
        kp = np.array([p.keypoints for p in msg.people], float).reshape(-1, 17, 2)
        sc = np.array([p.scores for p in msg.people], float).reshape(-1, 17)
        r = pipe.process(t, kp, sc)
        rec = msg.people[msg.target_index] if msg.target_index >= 0 else None
        tg = r.target
        rows.append({
            "t": round(t - t0, 3), "people": len(msg.people),
            "rec_distance": rec.distance_m if rec else math.nan,
            "rec_hip": rec.hip_height_m if rec else math.nan,
            "rec_posture": POSTURE[rec.posture] if rec else "",
            "rec_intent": INTENT[rec.intent] if rec else "",
            "distance": tg.m.distance_m if tg else math.nan,
            "source": tg.m.source if tg else "",
            "hip": tg.m.hip_height_m if tg else math.nan,
            "hip_velocity": tg.j.hip_velocity_mps if tg else math.nan,
            "approach": tg.j.approach_mps if tg else math.nan,
            "standing_hip": tg.j.standing_hip_m if tg else math.nan,
            "posture": POSTURE[tg.j.posture] if tg else "",
            "intent": INTENT[tg.j.intent] if tg else "",
            "facing": FACING_NAMES[tg.j.facing] if tg else "",
            "latency_ms": msg.latency_ms, "inference_ms": msg.inference_ms,
        })
    if not rows:
        print(f"{TOPIC} が見つからない: {a.bag}")
        return

    os.makedirs(a.out, exist_ok=True)
    name = os.path.basename(os.path.normpath(a.bag))
    csv_path = os.path.join(a.out, name + ".csv")
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    dur = rows[-1]["t"]
    lat = [r["latency_ms"] for r in rows]
    print(f"{len(rows)} フレーム / {dur:.1f} 秒（{len(rows) / max(dur, 1e-3):.1f} fps）"
          f"  遅れ 中央値 {np.median(lat):.0f} ms, p95 {np.percentile(lat, 95):.0f} ms")
    for key in ("rec_intent", "intent"):
        flags = [r[key] == "SIT_SIGN" for r in rows]
        print(f"  {'記録時' if key.startswith('rec') else '再処理'}: SIT_SIGN {sum(flags)} フレーム、"
              f"最長連続 {longest_run(flags)} フレーム")
    print(f"CSV: {csv_path}")
    _plot(rows, os.path.join(a.out, name + ".png"))


def _plot(rows, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    t = [r["t"] for r in rows]
    fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    ax[0].plot(t, [r["distance"] for r in rows], label="distance")
    ax[0].plot(t, [r["rec_distance"] for r in rows], "--", alpha=0.5, label="distance (recorded)")
    ax[0].set_ylabel("m")
    ax[1].plot(t, [r["hip"] for r in rows], label="hip height")
    ax[1].plot(t, [r["standing_hip"] for r in rows], ":", label="standing hip")
    ax[1].set_ylabel("m")
    ax[2].plot(t, [r["hip_velocity"] for r in rows], label="hip velocity")
    ax[2].plot(t, [r["approach"] for r in rows], label="approach")
    ax[2].axhline(0, color="gray", lw=0.5)
    ax[2].set_ylabel("m/s")
    ax[3].plot(t, [POSTURE.index(r["posture"]) if r["posture"] else np.nan for r in rows], ".", label="posture")
    ax[3].plot(t, [INTENT.index(r["intent"]) + 5 if r["intent"] else np.nan for r in rows], ".", label="intent")
    ax[3].set_yticks(range(8), POSTURE + INTENT)
    ax[3].set_xlabel("s")
    for a in ax:
        a.legend(loc="upper right", fontsize=8)
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    print(f"グラフ: {path}")


if __name__ == "__main__":
    main()
