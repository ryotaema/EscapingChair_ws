# 認識ノードが検出した 1 人分の姿勢と特徴量．判定ロジックの調整・記録用．
# keypoints は COCO 17 点（鼻, 左右目, 左右耳, 左右肩, 左右肘, 左右手首, 左右腰, 左右膝, 左右足首）の
# 画像座標 [x0, y0, x1, y1, ...]（ピクセル）．scores は各点の信頼度 0〜1．

int32 track_id
float32[34] keypoints
float32[17] scores
float32 bbox_x_min
float32 bbox_y_min
float32 bbox_x_max
float32 bbox_y_max

# 以下は base_link 座標系での推定値．求まらなければ NaN
float32 distance_m      # 床面上の水平距離
float32 bearing_rad     # 方位（+ = 左）
float32 hip_height_m    # 腰（左右腰の中点）の床からの高さ
float32 hip_velocity_mps  # 腰の高さの変化速度（+ = 上昇）
float32 approach_mps    # 距離の変化速度（- = 近づいている）
string distance_source  # 距離の求め方: ground / hip_width / torso / none

uint8 posture           # PersonState.POSTURE_*
uint8 intent            # PersonState.INTENT_*
