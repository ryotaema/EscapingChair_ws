"""確認用の重ね描き（骨格・対象・距離・腰の高さ・判定）。"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .classify import FACING_NAMES, INTENT_APPROACH, INTENT_SIT_SIGN
from .pipeline import FrameResult

SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 1), (0, 2), (1, 3), (2, 4)]
POSTURE = ["?", "STAND", "CROUCH", "SIT", "FLOOR"]
INTENT = ["", "APPROACH", "SIT_SIGN"]


def draw(img: np.ndarray, result: FrameResult, thr: float, info: str = "") -> np.ndarray:
    out = img.copy()
    for i, pr in enumerate(result.people):
        target = i == result.target_index
        color = (0, 0, 255) if target and pr.j.intent == INTENT_SIT_SIGN else \
            (0, 200, 255) if target and pr.j.intent == INTENT_APPROACH else \
            (0, 255, 0) if target else (180, 180, 180)
        k, s = pr.keypoints, pr.scores
        for a, b in SKELETON:
            if s[a] >= thr and s[b] >= thr:
                cv2.line(out, tuple(int(x) for x in k[a]), tuple(int(x) for x in k[b]), color, 2)
        for j in range(17):
            if s[j] >= thr:
                cv2.circle(out, (int(k[j][0]), int(k[j][1])), 3, (255, 255, 255) if j in (11, 12) else color, -1)
        x0, y0 = int(pr.m.bbox[0]), int(pr.m.bbox[1])
        label = f"#{pr.track_id} {_fmt(pr.m.distance_m)}m hip{_fmt(pr.m.hip_height_m)} " \
                f"{POSTURE[pr.j.posture]} {FACING_NAMES[pr.j.facing]} {INTENT[pr.j.intent]}"
        cv2.putText(out, label, (x0, max(y0 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    if info:
        cv2.putText(out, info, (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
    return out


def _fmt(v: float) -> str:
    return f"{v:.2f}" if math.isfinite(v) else "--"
