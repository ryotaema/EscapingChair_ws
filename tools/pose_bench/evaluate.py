"""bench.py の結果を集計する。

- COCO 標準の AP（全体 / M / L）
- 椅子の用途に近い部分集合ごとの指標（GT 1 人ごとに最も OKS の高い予測と対応づけ）
    large   : 大きく写った人（面積 > 96^2）
    trunc   : 下半身が切れた人（腰は写っていて足首は両方写っていない）= 近距離を想定
    sitlike : 太ももが水平に近い人（しゃがみ・着座）
    back    : 後ろ向き（鼻・両目が写っておらず両肩は写っている）= 座ろうと背を向けた人
    solo    : 画像に人が 1 人だけ（単一人物向けの MediaPipe を公平に比べるため）
  指標: recall@OKS0.5, 腰の位置誤差（胴の長さで正規化した中央値）, 腰の検出率（スコア>0.3）
usage: python evaluate.py results/*.json
"""
import contextlib
import io
import json
import os
import sys

import numpy as np
from pycocotools.coco import COCO
from pycocotools.cocoeval import COCOeval

COCO_DIR = os.environ.get("COCO_DIR", os.path.expanduser("~/datasets/coco"))
ANN = os.path.join(COCO_DIR, "annotations", "person_keypoints_val2017.json")
SIGMAS = np.array([.26, .25, .25, .35, .35, .79, .79, .72, .72, .62, .62, 1.07, 1.07, .87, .87, .89, .89]) / 10
L_SH, R_SH, L_HIP, R_HIP, L_KN, R_KN, L_AN, R_AN = 5, 6, 11, 12, 13, 14, 15, 16


def subsets(a, n_people):
    k = np.array(a["keypoints"], float).reshape(17, 3)
    v = k[:, 2] > 0
    s = set()
    if a["area"] > 96 ** 2 and a["num_keypoints"] >= 5 and not a["iscrowd"]:
        s.add("large")
        if n_people == 1:
            s.add("solo")
        if v[L_HIP] and v[R_HIP] and not v[L_AN] and not v[R_AN]:
            s.add("trunc")
        if not v[0] and not v[1] and not v[2] and v[L_SH] and v[R_SH]:
            s.add("back")
        legs = [(h, n) for h, n in ((L_HIP, L_KN), (R_HIP, R_KN)) if v[h] and v[n]]
        if legs:
            ang = [abs(k[n, 1] - k[h, 1]) / (np.hypot(*(k[n, :2] - k[h, :2])) + 1e-6) for h, n in legs]
            if np.mean(ang) < np.sin(np.radians(35)):
                s.add("sitlike")
    return s


def oks(gt_k, area, pk):
    g = gt_k[:, :2]
    vis = gt_k[:, 2] > 0
    d2 = ((pk - g) ** 2).sum(1)
    e = d2 / (2 * (area + np.spacing(1)) * (2 * SIGMAS) ** 2)
    return float(np.exp(-e)[vis].mean())


def evaluate(path, coco):
    r = json.load(open(path))
    ids = r["img_ids"]
    t = np.array(r["times"]) * 1000
    preds = r["preds"]
    out = {"method": r["method"], "device": r["device"], "n_img": len(ids),
           "ms_median": float(np.median(t)), "ms_p95": float(np.percentile(t, 95))}

    if preds:
        with contextlib.redirect_stdout(io.StringIO()):
            dt = coco.loadRes([{k: p[k] for k in ("image_id", "category_id", "keypoints", "score")} for p in preds])
            ev = COCOeval(coco, dt, "keypoints")
            ev.params.imgIds = ids
            ev.evaluate(); ev.accumulate(); ev.summarize()
        out.update(AP=ev.stats[0], AP50=ev.stats[1], AP_M=ev.stats[3], AP_L=ev.stats[4])

    by_img = {}
    for p in preds:
        by_img.setdefault(p["image_id"], []).append(p)
    stats = {}
    for iid in ids:
        anns = coco.loadAnns(coco.getAnnIds(imgIds=iid, catIds=1))
        for a in anns:
            ss = subsets(a, len(anns))
            if not ss:
                continue
            gk = np.array(a["keypoints"], float).reshape(17, 3)
            best, bp = 0.0, None
            for p in by_img.get(iid, []):
                pk = np.array(p["keypoints"]).reshape(17, 3)[:, :2]
                o = oks(gk, a["area"], pk)
                if o > best:
                    best, bp = o, p
            hip_err, hip_det = [], []
            torso = np.mean([np.hypot(*(gk[sh, :2] - gk[hp, :2])) for sh, hp in ((L_SH, L_HIP), (R_SH, R_HIP))
                             if gk[sh, 2] > 0 and gk[hp, 2] > 0] or [np.sqrt(a["area"]) / 2])
            for hp in (L_HIP, R_HIP):
                if gk[hp, 2] == 0:
                    continue
                if bp is None or best < 0.5:
                    hip_det.append(0)
                    continue
                pk = np.array(bp["keypoints"]).reshape(17, 3)[hp, :2]
                hip_err.append(np.hypot(*(pk - gk[hp, :2])) / torso)
                hip_det.append(int(bp["kpt_scores"][hp] > 0.3))
            for s in ss:
                d = stats.setdefault(s, {"n": 0, "hit": 0, "hip_err": [], "hip_det": []})
                d["n"] += 1
                d["hit"] += int(best >= 0.5)
                d["hip_err"] += hip_err
                d["hip_det"] += hip_det
    for s, d in stats.items():
        out[s] = {"n": d["n"], "recall": d["hit"] / d["n"],
                  "hip_err": float(np.median(d["hip_err"])) if d["hip_err"] else float("nan"),
                  "hip_det": float(np.mean(d["hip_det"])) if d["hip_det"] else float("nan")}
    return out


def main():
    with contextlib.redirect_stdout(io.StringIO()):
        coco = COCO(ANN)
    rows = [evaluate(p, coco) for p in sys.argv[1:]]
    json.dump(rows, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "summary.json"), "w"), indent=1)
    subs = ["large", "solo", "trunc", "sitlike", "back"]
    print(f"{'method':28s}{'dev':5s}{'ms':>7s}{'p95':>7s}{'AP':>6s}{'AP_L':>6s}  " +
          "  ".join(f"{s}(rec/hipErr/hipDet)" for s in subs))
    for r in rows:
        line = f"{r['method']:28s}{r['device']:5s}{r['ms_median']:7.1f}{r['ms_p95']:7.1f}"
        line += f"{r.get('AP', 0):6.3f}{r.get('AP_L', 0):6.3f}  "
        line += "  ".join(f"{r[s]['recall']:.2f}/{r[s]['hip_err']:.2f}/{r[s]['hip_det']:.2f}(n{r[s]['n']})"
                          if s in r else "-" for s in subs)
        print(line)


if __name__ == "__main__":
    main()
