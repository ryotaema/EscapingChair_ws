# 1 フレームぶんの検出結果。header.stamp は元画像のタイムスタンプ。
std_msgs/Header header
PersonDetection[] people
int32 target_index      # PersonState の対象に選んだ人（いなければ -1）
float32 inference_ms    # 姿勢推定にかかった時間
float32 latency_ms      # 画像のタイムスタンプから送信までの遅れ
# 再処理（perception_replay）用のカメラ内部パラメータ
uint32 image_width
uint32 image_height
float32[4] camera_k     # fx, fy, cx, cy
string distortion_model # CameraInfo と同じ（歪みなしなら空）
float32[] camera_d      # 歪み係数（CameraInfo.d と同じ並び）
