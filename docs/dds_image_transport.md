# 画像を ROS 2 で渡すときの設定（Fast DDS の共有メモリ）

ROS 2 Humble の通信層 Fast DDS は，同じ PC の中では共有メモリでデータを渡す．その大きさは既定で **512 KB** しかない．
640x480 の画像は 1 枚 **約 0.9 MB** で入りきらないため，届くのが遅れたり，2 枚まとめて届いたりする．
認識ノードは受信キューの深さが 1 なので，まとめて届いた先の 1 枚は上書きされて消え，fps が落ちる．
この消え方はノードからは見えないので，ログの「捨てた画像」には数えられない．ログの「画像の間隔の最大」（30 fps なら 33〜37 ms がふつう，1 枚飛ぶと 67 ms 前後）で気づける．

そこで，共有メモリを 16 MB にする設定ファイルを同梱し，launch が渡すようにした．ここでは設定のしくみと，ロボットに載せる PC での確かめ方をまとめる．

## 1. 設定ファイルと launch
### 1.1 Fast DDS の設定ファイル
`src/chair_bringup/config/fastdds_shm.xml`：共有メモリを 16 MB にする．別の PC とつながるように UDP も残してある．
Fast DDS は，環境変数 `FASTRTPS_DEFAULT_PROFILES_FILE` に書かれた XML を読む．

### 1.2 launch が渡す
`perception.launch.py` と `sim.launch.py` の引数 `dds_profile` で選ぶ．

| `dds_profile:=` | 意味 |
|---|---|
| `bundled`（既定） | 同梱の `fastdds_shm.xml` を渡す．ただし自分で `FASTRTPS_DEFAULT_PROFILES_FILE` を設定していれば，そちらを使う |
| `none` | 渡さない（Fast DDS の既定）．比べるとき用 |
| XML のパス | その XML を渡す |

環境変数は，**その launch で起動したプロセスにだけ**渡る．`ros2 run` で手で起動するノードには渡らない（2.4）．

## 2. ロボットに載せる PC での手順
### 2.1 ビルドして確かめる道具を走らせる
```bash
cd ~/EscapingChair_ws            # その PC のワークスペース
git pull
colcon build --symlink-install
source install/setup.bash
python3 tools/dds_image_check.py --seconds 120
```
- 同梱の設定で，受信 fps が 30.0，取りこぼし 0，まとまり 0%，遅れの p99 が 33 ms より十分小さければよい．
- 既定の設定のほうは，時間によっては悪くならないことがある．同梱の設定が良ければ，既定のほうは気にしなくてよい．
- 「/dev/shm の空き」が 16 MB × プロセス数（3〜5 個）より少ないと，共有メモリが作れない．Docker の中で動かすときは
  `/dev/shm` が 64 MB しかないことが多いので，`--shm-size=512m` などで広げる．

### 2.2 カメラを確かめて，露光などを決める
```bash
ls /dev/video*                                          # カメラの番号（1 台で 2 つ出ることがある．使うのは小さいほう）
ros2 run chair_perception v4l2_controls /dev/video0     # 設定の項目と今の値
```
項目の名前と範囲はカメラによって違う．3 章を見て決める．

### 2.3 認識を起動して，ログを見る
```bash
ros2 launch chair_bringup perception.launch.py view:=true \
    camera_controls:="auto_exposure=1,exposure_time_absolute=100,gain=30"
```
ログで確かめること：
- `カメラの設定 /dev/video0: auto_exposure=1, exposure_time_absolute=100, gain=30`（書いた値が読み返されている）
- `29.5 fps, …, 遅れ 9 ms, 捨てた画像 0, 画像の間隔の最大 38 ms`（fps が 30 近く，間隔の最大が 50 ms より小さい）

設定ファイルが渡っているかは，次で見られる：
```bash
tr '\0' '\n' < /proc/$(pgrep -f lib/chair_perception/camera_node)/environ | grep FASTRTPS
ls -la /dev/shm | grep fastrtps         # 16802336 バイトのファイルが，起動したプロセスの数だけある
```

### 2.4 launch を使わずにノードを起動するとき
`ros2 run chair_perception camera_node` などを手で起動するときは，環境変数が渡らない．その端末で先に設定する：
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix chair_bringup)/share/chair_bringup/config/fastdds_shm.xml
```
いつも使うなら `~/.bashrc` に書いてもよい（ほかの ROS 2 のノードにも効くが，害はない）．

### 2.5 ほかの DDS を使うとき
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` などにすると，この XML は読まれない（害もない）．
Cyclone DDS には別の設定がある（大きなデータでは UDP の受信バッファの設定が要ることが多い）．使うときに調べ直す．

### 2.6 解像度を変えるとき
共有メモリ（16 MB）は，画像 1 枚より大きければよい．

| 解像度（bgr8） | 1 枚の大きさ | 16 MB に入るか |
|---|---|---|
| 640x480 | 0.9 MB | 入る |
| 1280x720 | 2.8 MB | 入る |
| 1920x1080 | 6.2 MB | 入る |

`python3 tools/dds_image_check.py --size 1280x720` で確かめられる．もっと大きいもの（深度画像を何枚もまとめて送る，点群など）を足すときは，XML の `segment_size` を見直す．

## 3. カメラの設定（露光など）
Webカメラの設定は V4L2 という Linux のしくみで読み書きする．`v4l2-ctl`（`sudo apt install v4l-utils`）が定番だが，
入っていない PC でも使えるように `ros2 run chair_perception v4l2_controls` を作った（`chair_perception/v4l2_controls.py`）．

前カメラ（U20CAM-1080p）の主な項目：

| 項目 | 意味 | 既定 | 今使っている値 |
|---|---|---|---|
| `auto_exposure` | 1 = 手動，3 = 自動 | 3 | **1** |
| `exposure_time_absolute` | 露光時間（100 µs 単位．100 = 10 ms）．手動のときだけ効く | 157 | **100** |
| `gain` | 明るさの増幅（上げるとざらつく） | 0 | **30** |
| `exposure_dynamic_framerate` | 1 = 暗いと fps を落として露光を長くする | 0 | 0 |
| `power_line_frequency` | 蛍光灯のちらつき対策（東日本 50 Hz，西日本 60 Hz） | 1（50 Hz） | 1 |

- 露光を短くすると，座ろうとして動いたときのぶれが減る．30 fps なら露光は 33 ms より短くないと fps が落ちる．
- 暗い場所では，露光を長くするよりゲインを上げる．ただしざらつく．
- 値はカメラを抜き差しすると既定に戻る．launch の `camera_controls:=` で起動のたびに書く．
- `auto_exposure=1` を先に書かないと，`exposure_time_absolute` は書けない（書く順に書く）．
- 会場の明るさで決め直す．骨格の表示を見て，動いてもぶれず，暗すぎない値にする．

## 4. チェックリスト
- [ ] 新しい PC，新しいカメラ，解像度を変えたとき → `tools/dds_image_check.py` を走らせる．
- [ ] 認識のログで，fps が 30 近いか，「画像の間隔の最大」が 50 ms を超えていないかを見る．
- [ ] 大きなトピック（画像，深度，点群）を出すノードを足したら，それを起動する launch に `_dds_profile` が入っているか確かめる．
- [ ] launch を使わずに起動するときは，`FASTRTPS_DEFAULT_PROFILES_FILE` を設定する（2.4）．
- [ ] 遅れや fps がおかしいときは，カメラの送った時刻，受け取った時刻，処理のどの段で減っているかから調べる．

## 5. 用語
- **DDS**：ROS 2 がノードどうしの通信に使うしくみ．製品がいくつかあり，Humble の既定は Fast DDS．
- **RMW**：ROS 2 と DDS の間の層．`RMW_IMPLEMENTATION` でどの DDS を使うかを決める．
- **共有メモリ（SHM）**：同じ PC の中のプロセスどうしが，同じメモリを読み書きしてデータを渡すしくみ．コピーが少なく速い．Linux では `/dev/shm`．
- **segment_size**：Fast DDS が送る側のプロセスごとに作る共有メモリの大きさ．既定 512 KB．
- **QoS**：通信の決まり．reliable（届くまで送り直す）/ best effort（送り直さない），depth（受信キューに何個までためるか）など．
- **受信キューの深さ（depth）が 1**：最新の 1 個だけを持つ．新しいのが来ると，まだ読んでいない古いのは上書きされる．

## 6. 参考
- ROS 2 Humble「DDS tuning information」：https://docs.ros.org/en/humble/How-To-Guides/DDS-tuning.html
- Fast DDS「Shared Memory Transport」：https://fast-dds.docs.eprosima.com/en/latest/fastdds/transport/shared_memory/shared_memory.html
- Fast DDS「XML profiles：Transports」：https://fast-dds.docs.eprosima.com/en/latest/fastdds/xml_configuration/transports.html
- Humble の Fast DDS は 2.6 系（`ros-humble-fastrtps`）．上の説明書は新しい版なので，細かい項目は違うことがある．
