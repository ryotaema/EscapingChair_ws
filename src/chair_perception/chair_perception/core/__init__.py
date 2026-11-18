"""ROS 非依存の認識ロジック。pytest だけで検証できるように rclpy を import しないこと。

  estimator.py : 画像 → 関節（RTMO / RTMPose。rtmlib は使うときだけ import する）
  camera.py    : カメラモデル（画素 ⇄ base_link 座標系の視線）
  features.py  : 関節 → 距離・方位・腰の高さ
  tracker.py   : フレーム間で人を対応づけ、速度を求める
  classify.py  : 姿勢（立つ・しゃがむ・座る・床）と意図（接近・座る兆候）の判定
  pipeline.py  : 上記をまとめて 1 フレームぶん処理する
"""
