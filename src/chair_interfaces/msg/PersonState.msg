# 認識結果（暫定）。認識ノード／fake_perception が周期送信する。
# 「座る兆候」などの判定ロジックは認識側、デバウンス（N回連続）は behavior 側で行う。

uint8 INTENT_NONE=0
uint8 INTENT_APPROACH=1
uint8 INTENT_SIT_SIGN=2

uint8 POSTURE_UNKNOWN=0
uint8 POSTURE_STANDING=1
uint8 POSTURE_CROUCHING=2
uint8 POSTURE_SITTING=3
uint8 POSTURE_ON_FLOOR=4

std_msgs/Header header
bool detected
uint8 person_count
float32 distance_m   # 椅子からの推定距離。不明なら NaN
uint8 intent
uint8 posture
float32 confidence
