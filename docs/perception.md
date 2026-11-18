# 認識ノード（chair_perception）

カメラ画像から人の関節を推定し、behavior が使う `PersonState`（人の有無・距離・姿勢・意図）を作る。
姿勢推定のモデルは RTMO-s（MMPose，Apache-2.0）．同じくらいの速さの YOLO11/YOLO26-pose（AGPL-3.0）より精度が高く，1 段式なので写る人数が増えても処理時間がほぼ変わらないため．比べ方は `tools/pose_bench/`．

## 処理の流れ

```
front_camera/image_raw ─▶ 姿勢推定（RTMO-s）─▶ 1 人ずつ距離・腰の高さ ─▶ 追跡・速度 ─▶ 姿勢・意図 ─▶ 対象 1 人
                         core/estimator.py    core/features.py         core/tracker.py  core/classify.py  core/pipeline.py
                                                                                                          │
              perception/person_state（behavior へ）◀── perception/detections（記録・再処理用）◀────────┘
```

- **推論は別スレッドで、最新の画像だけを処理する。** 処理が遅れても古い画像が溜まらない。
- **`core/` は ROS に依存しない。** `core/synthetic.py` で作った疑似関節を使い、pytest だけで試せる。
- **`perception/detections` には、人ごとの関節・特徴量・カメラの内部パラメータを入れている。**
  `perception_replay` を使えば、姿勢推定をやり直さずにパラメータを変えて判定し直せる。

## 距離と腰の高さの求め方

カメラは 1 台（単眼）なので、距離は何かを仮定しないと決まらない。そこで次の 3 つの方法のうち、使えるものをすべて計算する。

| 方法 | 仮定 | 外れ方 |
|---|---|---|
| ground：足首の視線と床の交点 | 腰が足首の真上にある | 座ると足が前に出るので、前後どちらにも外れる |
| torso：肩と腰の視線の仰角の差 | 胴が鉛直で、長さが 0.50 m | 前かがみになると胴が縮むので遠めに外れる |
| hip_width：左右の腰の間隔 | 腰幅が 0.24 m、体が正面か背中を向いている | 横を向くと腰幅が縮むので遠めに外れる |

- 物差しを使う方法（torso と hip_width）は遠めに外れるので、**いちばん近い推定を採る。**
- ただし、足首と床から求めた腰が 0.6 m より低いときは人が直立していないとみなし、物差しの推定を優先する。
- 腰の高さは、採った距離で腰の視線をたどった点の高さとする。

## 姿勢と意図の判定（暫定のルール）

- 姿勢は、腰の高さを「その人が立ったときの腰の高さ」で割った比で分ける。立ったときの腰の高さは、直近 10 秒の 90 パーセンタイルを使う。
  - 0.80 未満：しゃがみ
  - 0.62 未満：座り（腰が止まっていれば SITTING、動いていれば CROUCHING）
  - 0.35 未満：床
- SIT_SIGN（座る兆候）は、次の 3 つがすべてそろったとき。
  - 1.0 m 以内にいる
  - 腰が 0.25 m/s より速く下がっている
  - 立ったときより 0.08 m 以上下がっている
- APPROACH は、0.15 m/s より速く近づいているとき。
- 何フレーム続いたら確定とするかは behavior 側（`sit_sign_on_frames`）で決める。
- 対象は最も近い人。いまの対象より 0.3 m 以上近い人が現れたときだけ切り替える。

しきい値はどれも仮の値。実際に人が座る様子を録画し、`perception_replay` で調整する。

## 接近速度（カルマンフィルタ）

`core/kalman.py`．人ごとに，距離とその変化率を等速モデルのカルマンフィルタで推定する．

- 単眼の距離は遠いほど誤差が大きい（物差しの画素数の誤差が距離の 2 乗で効く）．観測の誤差を σ = 0.03 + 0.02 · d² [m] とし，遠くほど強く平滑化する．
- 推定方法の切り替え（足首 ↔ 腰幅）で距離が飛ぶことがあるので，予測から 4σ より外れた距離は捨てる．3 回続いたら本当に動いたとみなして，やり直す．
- `approach_filter: window` で以前の方法（0.4 s の最小二乗）に戻せる．`perception_replay` で比べられる．

## レンズ歪みの補正

- **画像そのものは補正せず，関節の座標だけを補正する**（`CameraModel.undistort`）．1 フレーム 17 点 × 人数なので，処理時間はほぼ増えない．
  - 見切れの判定と外接矩形（追跡用）は元の画像の座標で行う．距離などの幾何は補正後の座標で行う．
  - 重ね描きと `perception/detections` の関節は元の画像の座標のまま．
- 歪みのモデルは CameraInfo と同じ．`plumb_bob`（と `rational_polynomial`）と `equidistant`（魚眼）に対応している．
- **画像の受け渡し**：640x480 の画像は Fast DDS の共有メモリ（既定 512 KB）に入らず，fps が落ちる．launch が 16 MB にする設定を渡す．理由と，新しい PC での確かめ方は `dds_image_transport.md`．
- **歪み係数の入れ方**：`tools/calibrate_camera.py` → YAML → `perception.launch.py calibration:=<YAML>`．前カメラ（Innomaker U20CAM-1080P-S1，640x480）の結果は `src/chair_bringup/config/innomaker_u20cam_640x480.yaml`．camera_node が CameraInfo に載せ，認識ノードが使う．CameraInfo が来ない入力では `perception.yaml` の `camera_d` を使う．
- `perception/detections` には `distortion_model` と `camera_d` が入る．`perception_replay` も補正して判定し直す．

## カメラを縦長に付ける

- 縦の画角を広げるため，カメラを光軸のまわりに 90° 回して付けることがある．camera_node が画像を回して送る（`perception.launch.py rotate:=90`．時計回り．`-90`，`180` も使える）．
  - 向きは，回したあとの画像で人の頭が上に来るほうを選ぶ．台座をケースの左右どちらの面に付けたかで変わる．
- CameraInfo（大きさ・内部パラメータ・歪み係数）も回した画像に合わせて変える（`core/camera.py` の `rotate_intrinsics`）．
  - 焦点距離の縦横が入れ替わり，主点が動き，歪みの接線方向の係数 p1，p2 が入れ替わる．半径方向の係数は変わらない．
  - なので，**キャリブレーションは回す前の画像でとる**．カメラが出す画像のままなので，`tools/calibrate_camera.py --source 0` でよい．
- 回したあとは「縦長のセンサーで，左右の傾き（roll）なし」のカメラとして，ほかと同じに扱う．
- `width`，`height`，`hfov` は回す前の値（カメラが出す画像）．1920x1080 で使うときは `width:=1920 height:=1080` と，その解像度でとったキャリブレーションを渡す．
  縦横比の違う解像度（4:3 と 16:9）では，キャリブレーションを拡大縮小しても合わない．camera_node は警告を出す．

## sim での通し試験（疑似関節）

`ros2 launch chair_bringup sim.launch.py perception:=synthetic`（`view:=true` で骨格を表示）．

- `synthetic_perception`（`synthetic_node.py`）が，sim の真値（`/ground_truth/odom`，`/person/odom`，`/person/hip`）から 3D 関節を作り，カメラに投影する．
- 姿勢推定の代わりに誤差を足す：画素ノイズ 2 px，関節ごとの抜け 5%，スコアのゆらぎ，人の見落とし 3%（パラメータで変えられる）．
- そのあとは実機と同じ `Pipeline`（距離・腰の高さ・追跡・姿勢と意図）を通り，`perception/person_state` と `perception/detections` を出す．
- sim_person の真値の `PersonState` は `/sim/person_state_truth` に移す．5 秒ごとに真値との誤差をログに出す．

## 録画の進め方

カメラを、実機と同じ高さと角度で三脚などに固定する。そのうえで `perception.launch.py record:=<名前>` で、次の場面を何回かずつ撮る。

- 遠くから近づいて立ち止まる。正面から来る場合と、斜めから来る場合
- 背を向けて、本当に座る（椅子を置いて座る。椅子なしで中腰まで）
- しゃがみかけて止める。0.5 秒、1 秒、ゆっくり
- 前を素通りする。2〜3 人が同時に写る
- 床に座り込む・尻もち（マットの上で）

撮ったものは `perception_replay` で、腰の高さ・下がる速さ・SIT_SIGN の連続フレーム数を見ながら、しきい値を決める。
