"""肩と腰の内側だけから服の代表色を求める。判別しづらいときは空文字。"""
import cv2
import numpy as np

COLORS = ('黒い服', '白い服', 'グレーの服', '赤い服', '黄色い服', '緑の服', '青い服', '紫の服')


def shirt_color(image, detections):
    if not 0 <= detections.target_index < len(detections.people):
        return ''
    person = detections.people[detections.target_index]
    ids = [5, 6, 12, 11]
    if not all(person.scores[i] >= .4 for i in ids):
        return ''
    corners = np.asarray(person.keypoints, dtype=np.float32).reshape(-1, 2)[ids]
    h, w = image.shape[:2]
    size = (detections.image_width, detections.image_height)
    if not all(size) or not np.isfinite(corners).all():
        return ''
    corners *= np.array([w, h]) / size
    if not cv2.isContourConvex(corners) or cv2.contourArea(corners) < 900:
        return ''
    # 顔・背景・ズボンを避け、胴体中央の小さな格子だけをサンプリングする。
    u = np.linspace(.18, .82, 20)[:, None]
    v = np.linspace(.22, .68, 16)[:, None, None]
    top = corners[0] * (1 - u) + corners[1] * u
    bottom = corners[3] * (1 - u) + corners[2] * u
    x, y = np.rint(top * (1 - v) + bottom * v).astype(int).T
    if x.min() < 0 or x.max() >= w or y.min() < 0 or y.max() >= h:
        return ''
    hue, sat, val = cv2.split(cv2.cvtColor(image[y, x], cv2.COLOR_BGR2HSV))
    masks = [
        # 影になった白い服と明るいグレーの境界は断定しない。
        val < 65, (val >= 185) & (sat < 45), (val >= 85) & (val < 145) & (sat < 38),
        (hue <= 6) | (hue >= 174), (hue >= 21) & (hue <= 35),
        (hue >= 40) & (hue <= 84), (hue >= 95) & (hue <= 126), (hue >= 130) & (hue <= 153),
    ]
    for i, mask in enumerate(masks):
        if i >= 3:
            mask &= (val >= 65) & (sat >= 75)
        if mask.mean() >= .65:
            return COLORS[i]
    return ''
