"""近距離で「腰から下だけ」写ったときに、腰と膝を検出できるかを測る。

椅子の背もたれ（床から約 0.86 m）のカメラでは、座ろうとする人が 0.4〜0.5 m まで近づくと
腰〜脛しか写らない（tools/camera_coverage.py）。それを COCO の人物を切り抜いて再現する。

  切り抜き: 上端 = 腰より胴の長さ × top_margin だけ上、下端 = 膝から脛の半分下
            横幅 = 高さ × 4/3（腰の中点を中心）→ 640x480 に拡大
  対象    : 大きく写り、肩・腰・膝が正解にある人（num_keypoints >= 8）

usage: COCO_DIR=~/datasets/coco python crop_test.py METHOD [METHOD ...] [--top-margin 0.2] [--n 600]
"""
import argparse
import json
import os
import random

import cv2
import numpy as np

from bench import ANN, IMG, build

L_SH, R_SH, L_HIP, R_HIP, L_KN, R_KN, L_AN, R_AN = 5, 6, 11, 12, 13, 14, 15, 16
OUT_W, OUT_H = 640, 480


def make_crops(top_margin, n, seed=0):
    gt = json.load(open(ANN))
    files = {x["id"]: x["file_name"] for x in gt["images"]}
    cands = []
    for a in gt["annotations"]:
        k = np.array(a["keypoints"], float).reshape(17, 3)
        need = (L_SH, R_SH, L_HIP, R_HIP, L_KN, R_KN)
        if a["iscrowd"] or a["num_keypoints"] < 8 or a["area"] < 96 ** 2 or not all(k[need, 2] > 0):
            continue
        cands.append((a["image_id"], k))
    random.Random(seed).shuffle(cands)

    crops = []
    for iid, k in cands:
        img = cv2.imread(os.path.join(IMG, files[iid]))
        h, w = img.shape[:2]
        hip = k[[L_HIP, R_HIP], :2].mean(0)
        sh = k[[L_SH, R_SH], :2].mean(0)
        kn = k[[L_KN, R_KN], :2].mean(0)
        torso = np.linalg.norm(sh - hip)
        thigh = np.linalg.norm(kn - hip)
        top = hip[1] - top_margin * torso
        bottom = kn[1] + 0.5 * thigh  # 脛の半分
        if bottom - top < 80 or top < 0:
            continue
        ch = bottom - top
        cw = ch * OUT_W / OUT_H
        left = hip[0] - cw / 2
        # 画像外は黒で埋める（はみ出しを許す）
        M = np.array([[OUT_W / cw, 0, -left * OUT_W / cw], [0, OUT_H / ch, -top * OUT_H / ch]])
        crop = cv2.warpAffine(img, M, (OUT_W, OUT_H), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))
        kc = k.copy()
        kc[:, 0] = k[:, 0] * M[0, 0] + M[0, 2]
        kc[:, 1] = k[:, 1] * M[1, 1] + M[1, 2]
        crops.append((crop, kc, thigh * OUT_H / ch))
        if len(crops) >= n:
            break
    return crops


def evaluate(run, crops):
    """腰・膝それぞれ: スコア > 0.3 かつ誤差 < 太もも長 × 0.25 なら正解。"""
    hits = {"hip": [], "knee": []}
    errs = {"hip": [], "knee": []}
    found = 0
    for img, kc, thigh in crops:
        people = run(img)
        if not people:
            for j in hits:
                hits[j] += [0, 0]
            continue
        gt_hip = kc[[L_HIP, R_HIP], :2].mean(0)
        # 腰の中点が正解に最も近い人を対応づける
        best = min(people, key=lambda p: np.linalg.norm(np.asarray(p[0])[[L_HIP, R_HIP]].mean(0) - gt_hip))
        kp, ks = np.asarray(best[0]), np.asarray(best[1])
        found += 1
        for name, ids in (("hip", (L_HIP, R_HIP)), ("knee", (L_KN, R_KN))):
            for j in ids:
                e = np.linalg.norm(kp[j] - kc[j, :2]) / thigh
                ok = ks[j] > 0.3 and e < 0.25
                hits[name].append(int(ok))
                if ks[j] > 0.3:
                    errs[name].append(e)
    n = len(crops)
    return {"n": n, "person": found / n,
            "hip": float(np.mean(hits["hip"])), "knee": float(np.mean(hits["knee"])),
            "hip_err": float(np.median(errs["hip"])) if errs["hip"] else float("nan")}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("methods", nargs="+")
    ap.add_argument("--top-margin", type=float, default=0.2, help="腰より上に写す量（胴の長さに対する比）")
    ap.add_argument("--n", type=int, default=600)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--save", default="", help="切り抜きの例を保存するディレクトリ")
    a = ap.parse_args()
    if a.device == "cuda":
        import onnxruntime
        onnxruntime.preload_dlls()

    crops = make_crops(a.top_margin, a.n)
    if a.save:
        os.makedirs(a.save, exist_ok=True)
        for i, (img, _, _) in enumerate(crops[:8]):
            cv2.imwrite(os.path.join(a.save, f"crop_{i}.jpg"), img)
    print(f"切り抜き {len(crops)} 枚（腰の上に胴 x {a.top_margin}）")
    print(f"{'method':26s} {'人':>5s} {'腰':>5s} {'膝':>5s} {'腰誤差':>6s}")
    for m in a.methods:
        r = evaluate(build(m, a.device), crops)
        print(f"{m:26s} {r['person']:5.2f} {r['hip']:5.2f} {r['knee']:5.2f} {r['hip_err']:6.3f}")


if __name__ == "__main__":
    main()
