"""fake_perception が送る「人の状態」のプリセット。キー割り当てとシナリオの両方で使う。"""
import math

from chair_interfaces.msg import PersonState as P

# name: (キー, 説明, detected, distance_m, intent, posture)
PRESETS = {
    "none":     ("0", "人なし",              False, math.nan, P.INTENT_NONE,     P.POSTURE_UNKNOWN),
    "far":      ("1", "遠くに人（3m）",      True,  3.0,      P.INTENT_APPROACH, P.POSTURE_STANDING),
    "near":     ("2", "近くに人（0.8m）",    True,  0.8,      P.INTENT_APPROACH, P.POSTURE_STANDING),
    "sit_sign": ("3", "座る兆候",            True,  0.6,      P.INTENT_SIT_SIGN, P.POSTURE_CROUCHING),
    "seated":   ("4", "着座（座られた）",    True,  0.3,      P.INTENT_NONE,     P.POSTURE_SITTING),
    "on_floor": ("5", "尻もち",              True,  0.6,      P.INTENT_NONE,     P.POSTURE_ON_FLOOR),
}


def make_msg(name: str) -> P:
    _, _, detected, distance, intent, posture = PRESETS[name]
    msg = P()
    msg.detected = detected
    msg.person_count = 1 if detected else 0
    msg.distance_m = distance
    msg.intent = intent
    msg.posture = posture
    msg.confidence = 1.0 if detected else 0.0
    return msg
