"""接近中の画像と同じ撮影時刻の骨格を組にして，上半身の見やすい1枚を残す．"""
from collections import OrderedDict


def stamp(msg):
    t = msg.header.stamp
    return t.sec, t.nanosec


class Capture:
    def __init__(self):
        self.images = OrderedDict()
        self.detections = OrderedDict()
        self.best = None
        self.score = -1
        self.count = 0
        self.target = None

    def add(self, msg, image, now, max_age):
        if self.count >= 5:
            return
        key = stamp(msg)
        buf = self.images if image else self.detections
        buf[key] = (msg, now)
        if len(buf) > 12:
            buf.popitem(last=False)
        if key not in self.images or key not in self.detections:
            return
        frame, received = self.images.pop(key)
        det, detected = self.detections.pop(key)
        if abs(received - detected) > max_age or not 0 <= det.target_index < len(det.people):
            return
        person = det.people[det.target_index]
        if self.target is not None and self.target != person.track_id:
            return
        self.target = person.track_id
        w, h = det.image_width, det.image_height
        if not w or not h:
            return
        span = (person.bbox_x_max - person.bbox_x_min) / w
        clipped = (person.bbox_x_min < .02*w or person.bbox_x_max > .98*w
                   or person.bbox_y_min < .02*h)
        # 肩・肘・腰の信頼度を優先．画面端で切れる人と小さすぎる人を避ける．
        confidence = sum(person.scores[i] for i in (5, 6, 7, 8, 11, 12)) / 6
        score = confidence + .3 * min(span, .6) - .25 * clipped
        self.count += 1
        if score > self.score:
            self.best = ((bytes(frame.data), received), (det, detected))
            self.score = score
