"""姿勢推定モデルの比較: COCO val2017 の人物画像で精度と処理時間を測る。

usage: COCO_DIR=~/datasets/coco python bench.py METHOD [--n N] [--device cuda|cpu] [--out DIR]
出力: DIR/METHOD_DEVICE.json （COCO 形式の予測 + 1 枚ごとの処理時間）
"""
import argparse
import json
import os
import random
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
COCO = os.environ.get("COCO_DIR", os.path.expanduser("~/datasets/coco"))
ANN = os.path.join(COCO, "annotations", "person_keypoints_val2017.json")
IMG = os.path.join(COCO, "val2017")

RTM = "https://download.openmmlab.com/mmpose/v1/projects/"
URL = {
    "yolox_tiny": RTM + "rtmposev1/onnx_sdk/yolox_tiny_8xb8-300e_humanart-6f3252f9.zip",
    "yolox_m": RTM + "rtmposev1/onnx_sdk/yolox_m_8xb8-300e_humanart-c2c7a14a.zip",
    "rtmpose_t": RTM + "rtmposev1/onnx_sdk/rtmpose-t_simcc-body7_pt-body7_420e-256x192-026a1439_20230504.zip",
    "rtmpose_s": RTM + "rtmposev1/onnx_sdk/rtmpose-s_simcc-body7_pt-body7_420e-256x192-acd4a1ef_20230504.zip",
    "rtmpose_m": RTM + "rtmposev1/onnx_sdk/rtmpose-m_simcc-body7_pt-body7_420e-256x192-e48f03d0_20230504.zip",
    "rtmo_s": RTM + "rtmo/onnx_sdk/rtmo-s_8xb32-600e_body7-640x640-dac2bf74_20231211.zip",
    "rtmo_m": RTM + "rtmo/onnx_sdk/rtmo-m_16xb16-600e_body7-640x640-39e78cc4_20231211.zip",
    "rtmo_l": RTM + "rtmo/onnx_sdk/rtmo-l_16xb16-600e_body7-640x640-b37118ce_20231211.zip",
}
# MediaPipe 33 点 -> COCO 17 点
MP2COCO = [0, 2, 5, 7, 8, 11, 12, 13, 14, 15, 16, 23, 24, 25, 26, 27, 28]
SCORE_THR = 0.3  # 人の検出しきい値（全手法共通）


def build(method, device):
    """image(BGR) -> list of (kpts[17,2], kpt_scores[17], instance_score)"""
    if method.startswith("yolo") and not method.startswith("yolox"):  # ultralytics: yolo11n-pose など
        from ultralytics import YOLO
        model = YOLO(method + ".pt")  # 実行したディレクトリにダウンロードされる
        dev = 0 if device == "cuda" else "cpu"

        def run(img):
            r = model.predict(img, conf=SCORE_THR, device=dev, verbose=False)[0]
            if r.keypoints is None or len(r.boxes) == 0:
                return []
            k = r.keypoints.data.cpu().numpy()
            s = r.boxes.conf.cpu().numpy()
            return [(k[i, :, :2], k[i, :, 2], float(s[i])) for i in range(len(s))]
        return run

    if method.startswith("rtmo"):
        from rtmlib import RTMO
        model = RTMO(URL[method], model_input_size=(640, 640), backend="onnxruntime",
                     device=device, score_thr=SCORE_THR)

        def run(img):
            k, s = model(img)
            return [(k[i], s[i], float(np.mean(s[i]))) for i in range(len(k))]
        return run

    if method.startswith("yolox"):  # yolox_tiny+rtmpose_s など（トップダウン）
        from rtmlib import YOLOX, RTMPose
        det_name, pose_name = method.split("+")
        det = YOLOX(URL[det_name], model_input_size=(416, 416) if "tiny" in det_name else (640, 640),
                    backend="onnxruntime", device=device)
        pose = RTMPose(URL[pose_name], model_input_size=(192, 256), backend="onnxruntime", device=device)

        def run(img):
            boxes = det(img)
            if len(boxes) == 0:
                return []
            k, s = pose(img, bboxes=boxes)
            return [(k[i], s[i], float(np.mean(s[i]))) for i in range(len(k))]
        return run

    if method.startswith("mediapipe"):  # mediapipe_lite / _full / _heavy（CPU）
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision
        variant = method.split("_")[1]
        path = os.path.join(HERE, f"pose_landmarker_{variant}.task")
        opts = vision.PoseLandmarkerOptions(
            base_options=BaseOptions(model_asset_path=path),
            running_mode=vision.RunningMode.IMAGE, num_poses=5,
            min_pose_detection_confidence=SCORE_THR)
        model = vision.PoseLandmarker.create_from_options(opts)

        def run(img):
            h, w = img.shape[:2]
            mi = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            res = model.detect(mi)
            out = []
            for lms in res.pose_landmarks:
                p = np.array([[lms[j].x * w, lms[j].y * h] for j in MP2COCO])
                v = np.array([lms[j].visibility for j in MP2COCO])
                out.append((p, v, float(np.mean(v))))
            return out
        return run

    raise ValueError(method)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("method")
    ap.add_argument("--n", type=int, default=0, help="画像数（0 = 人物の写った全画像）")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    a = ap.parse_args()

    if a.device == "cuda":
        import onnxruntime
        onnxruntime.preload_dlls()

    gt = json.load(open(ANN))
    img_ids = sorted({x["image_id"] for x in gt["annotations"] if x["num_keypoints"] > 0})
    if a.n:
        random.Random(0).shuffle(img_ids)
        img_ids = sorted(img_ids[: a.n])
    files = {x["id"]: x["file_name"] for x in gt["images"]}

    run = build(a.method, a.device)
    warm = cv2.imread(os.path.join(IMG, files[img_ids[0]]))
    for _ in range(10):
        run(warm)

    preds, times = [], []
    for iid in img_ids:
        img = cv2.imread(os.path.join(IMG, files[iid]))
        t0 = time.perf_counter()
        people = run(img)
        times.append(time.perf_counter() - t0)
        for kp, ks, sc in people:
            kp = np.asarray(kp, float)
            flat = np.concatenate([kp, np.ones((17, 1))], 1).reshape(-1).tolist()
            preds.append({"image_id": iid, "category_id": 1, "keypoints": flat, "score": sc,
                          "kpt_scores": np.asarray(ks, float).tolist()})

    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, f"{a.method}_{a.device}.json")
    json.dump({"method": a.method, "device": a.device, "img_ids": img_ids,
               "times": times, "preds": preds}, open(out, "w"))
    t = np.array(times) * 1000
    print(f"{a.method} {a.device}: {len(img_ids)} imgs, median {np.median(t):.1f} ms, "
          f"p95 {np.percentile(t, 95):.1f} ms, preds {len(preds)}")


if __name__ == "__main__":
    main()
