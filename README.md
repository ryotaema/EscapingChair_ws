# EscapingChair_ws

座ろうとすると逃げる椅子ロボットの ROS 2 ワークスペース．

前のカメラで近づく人の骨格を推定し，後ろを向いて座ろうとしたら後ろへ逃げる．
逃げると同時に座布団を投げ（座り損ねた人がけがをしないように），逃げ切ったら服の色などを見て煽る．

![システム構成](docs/images/system.svg)

## 安全について

人が座ろうとした椅子を引くロボットなので，使い方を誤ると人が転んでけがをする．

- 座布団を入れずに逃げない作りにしてある（座布団がなければ逃げない）．この決まりを外さない．
- 人に試すときは周りを空け，非常停止のボタンを手元に置く．床は柔らかいマットにする．
- 子ども，高齢者，体の具合が悪い人には使わない．
- 試す人には，椅子が逃げることを先に伝える．

このリポジトリは MIT ライセンスで，動作や安全を保証しない．

## 機体

| 項目 | 内容 |
|---|---|
| 走行 | 対向二輪．ブラシレスモーター BLH230K-100（ギヤ 1/100）×2 |
| 座布団 | 電動シリンダで押し上げ，RC サーボ（RDS51160SG）のスライダークランクで投げる．4 枚まで重ねて入れる |
| 制御 | ノート PC（ROS 2）＋ 自作の制御基板（Raspberry Pi Pico．[firmware/chair_fw](firmware/chair_fw)） |
| カメラ | Innomaker U20CAM-1080P-S1（高さ 1.66 m，40° 下向き，縦長） |
| 音声 | Ollama（Qwen2.5-VL 3B）で画像から特徴を読み，VOICEVOX で話す |
| 電源 | 駆動 24 V，制御 7.4 V．非常停止でリレーが駆動系を切る |
| 操作 | Logitech F310（手動操作・座布団の入れ直し・AUTO の開始） |

電装（電源，制御基板，ピン）は [docs/hardware.md](docs/hardware.md)，制御ソフトの構成は [docs/architecture.md](docs/architecture.md)．基板の回路図そのものは含まない．

## 構成

| 場所 | 内容 |
|---|---|
| `src/` | ROS 2 のパッケージ（下の表） |
| `firmware/chair_fw` | Pico のファーム，動作テストの GUI（`host/chair_gui.py`），配線後の確認 |
| `tools/` | 起動スクリプト（WSL），カメラのキャリブレーション，sim の評価，音声の評価 |
| `mechanical/` | カメラのケース（スクリプトで生成），椅子の CAD |
| `docs/` | 電装，制御ソフトの構成，実機の調整，WSL での準備 |
| `voice/` | 音声の最初の試作（Windows 用．今は `chair_voice` を使う） |

## パッケージ

| パッケージ | 内容 |
|---|---|
| `chair_interfaces` | msg 定義（PersonState / PersonDetections / SafetyStatus / RobotState / TauntEvent） |
| `chair_behavior` | 上位 FSM ＋ ESCAPE の BT（py_trees）．ロジックは `core/` に ROS 非依存で実装 |
| `chair_perception` | 認識: カメラ画像 → 関節（RTMO）→ 距離・腰の高さ → 姿勢・座る兆候 → PersonState |
| `chair_fake` | 疑似認識（キーボード／シナリオ）とモックハードウェア |
| `chair_hw` | 実機の Pico とつなぐ `hw_bridge`（cmd_vel → 左右の指令，非常停止の状態，射出の手順），コントローラで操作する `joy_teleop`．値は `chair_bringup/config/hardware.yaml`，`joy.yaml` |
| `chair_voice` | 椅子がしゃべる `voice_node`（煽りの合図 → 画像から Ollama でセリフを作り，VOICEVOX で鳴らす）．値は `chair_bringup/config/voice.yaml`，使い方は [src/chair_voice/README.md](src/chair_voice/README.md) |
| `chair_description` | 簡易 URDF（STP から寸法を拾った暫定値，前方カメラ付き） |
| `chair_gazebo` | Gazebo Fortress の会場ワールド（人アクター付き），ros_gz_bridge 設定 |
| `chair_bringup` | launch と設定 |

## セットアップ（Ubuntu 22.04 / ROS 2 Humble）

```bash
sudo apt install ros-humble-py-trees python3-pytest
git clone https://github.com/ryotaema/EscapingChair_ws.git
cd EscapingChair_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --base-paths src   # src/ の下だけをビルドする（firmware/ は Pico 用）
source install/setup.bash
```

Windows の PC では WSL 2 で動かす．準備は [docs/wsl_setup.md](docs/wsl_setup.md)．

### 認識ノードの準備（pip）

rtmlib・onnxruntime-gpu は rosdep にないので pip で入れる．torch などの既存の版を変えないよう `--no-deps` を付ける．

```bash
pip install --user --no-deps rtmlib==0.0.16 onnxruntime-gpu==1.23.2 coloredlogs humanfriendly flatbuffers
python3 -c "import onnxruntime as o; o.preload_dlls(); print(o.get_available_providers())"  # CUDAExecutionProvider が出れば OK
```

- CUDA / cuDNN は pip の torch（cu12x）と一緒に入るものを使う（`preload_dlls()` が読み込む）．torch がない PC では
  `pip install --user nvidia-cudnn-cu12 nvidia-cublas-cu12 nvidia-cuda-runtime-cu12` などが要る．
- 既定（`model: auto`，`device: auto`）では，GPU があれば RTMO-s，なければ CPU で RTMO-t を使う．GPU のない PC では `onnxruntime-gpu` の代わりに `onnxruntime` でよい．
- モデルの重みは初回に `~/.cache/rtmlib` へダウンロードされる．

## 動かす（ハード・カメラなし）

```bash
# シナリオ再生（自動で AUTO 開始）: sit_failed / feint
ros2 launch chair_bringup fake.launch.py scenario:=sit_failed

# キーボードで認識を操作する場合
ros2 launch chair_bringup fake.launch.py          # 端末1
ros2 run chair_fake fake_perception               # 端末2: 0〜5 キーで人の状態を切替
ros2 service call /behavior/auto std_srvs/srv/Trigger   # 端末3: AUTO 開始
```

## 実機で動かす

### Windows から WSL 2 で起動する

Windows 側で `Start-Chair.cmd` をダブルクリックすると音声なしで起動する．音声を使う場合は PowerShell から `.\Start-Chair.cmd -Voice` で起動する．既定は Ubuntu-22.04，usbipd-win 5.3，ビルド済みのワークスペースを想定．初回は未共有の機器ごとに Windows の管理者確認が出る．共有設定は終了後も残る．転送中は Windows のカメラアプリなどからは利用できない．

Pico（2e8a:000a）と前カメラ（0c45:6366）を USB ID で探す．Logitech F310 は背面を X にして起動前に接続すると自動で有効になる．接続済みなら再接続を省き，同じ ID が複数ある場合は中止する．WSL でデバイスへのアクセスを確認後，MANUAL で起動する．初回のモデル取得にはネット接続が必要．終了は Ctrl+C．抜き差し後は再実行する．

Windows PowerShell からは以下のオプションも使える．
音は WSL の `paplay`（WSLg）で鳴らし，Windows の既定の出力デバイスから出る．Windows 側の `powershell.exe` で鳴らすときは，GUI や `Start-Chair.cmd` を `CHAIR_WINDOWS_AUDIO=1` を付けて起動する（しゃべるたびに Windows のプログラムを起動するので重い）．

```powershell
.\Start-Chair.cmd -Check         # Windows の認識状況と WSL の依存関係だけを確認
.\Start-Chair.cmd -ConnectOnly   # USB を共有・接続し，デバイスの権限まで確認
.\Start-Chair.cmd -Joy           # F310（046d:c21d）必須．未接続なら中止
.\Start-Chair.cmd -TestJoy       # 実機制御なしで F310 の入力だけを表示．終了は Ctrl+C
.\Start-Chair.cmd -NoJoy         # F310 を使わずに起動
.\Start-Chair.cmd -Voice         # しゃべる（voice:=true）．起動前に Ollama・モデル・VOICEVOX・再生コマンドを確かめる
.\Start-Chair.cmd -TestVoice     # 実機を動かさず「音声の確認です」と再生する（既定は Windows 出力）
usbipd list
usbipd detach --busid 3-4       # Windows に戻す例．現時点の BUSID に置き換える
```

ROS は `ROS_LOCALHOST_ONLY=1` で起動し，LAN に出さない（椅子のノート PC などの ROS と混ざらないように）．

`-Voice` は Windows 側の Ollama と VOICEVOX に `localhost` でつなぐ（WSL のミラーモードが要る．準備は [docs/wsl_setup.md](docs/wsl_setup.md) の 2・3）．VOICEVOX のアプリは開いたままにする．

前カメラは `/dev/v4l/by-id/*Innomaker-U20CAM*-video-index0`，Pico は `/dev/chair_mcu` が必要．カメラの権限が足りない場合は WSL で `sudo usermod -aG video "$USER"` を実行してログインし直す．

F310 は systemd と uinput を有効にした WSL で，Ubuntu の `xboxdrv` と `acl` を使う．起動ファイルは WSL の root 権限で一時サービス `chair-f310.service` を開始し，仮想パッドだけに利用者の読み取り権限を付ける．ROS 2 は一般ユーザーで起動する．SDL が認識するパッドが複数ある場合は中止する．ドライバーは ROS 2 終了後も再利用できる．停止するには WSL で `sudo systemctl stop chair-f310` を実行する．

### ROS 2 から直接起動する

Pico のファームの書き込みと配線・動作の確認は [firmware/chair_fw/bringup.md](firmware/chair_fw/bringup.md)．

```bash
ros2 launch chair_bringup robot.launch.py                       # 前カメラ（名前で探す）・歪み補正ありで認識．起動直後は MANUAL（動かない）
ros2 service call /behavior/auto std_srvs/srv/Trigger          # AUTO 開始
ros2 launch chair_bringup robot.launch.py perception:=fake scenario:=sit_failed autostart:=true  # 筋書きで一連の動作（車輪を浮かせて）
ros2 service call /ejector/reload std_srvs/srv/Trigger         # 座布団を入れられるようにする（リンクを戻してシリンダを縮める）
ros2 service call /ejector/arm std_srvs/srv/Trigger            # 入れたら押し上げておく（次の射出がすぐ投げるだけになる）
ros2 launch chair_bringup robot.launch.py joy:=true            # PS のコントローラで手動操作（割り当ては bringup.md）
ros2 launch chair_bringup robot.launch.py voice:=true          # しゃべる（Ollama と VOICEVOX を先に起動．src/chair_voice/README.md）
```

## シミュレーション（Gazebo Fortress）

```bash
ros2 launch chair_bringup sim.launch.py                        # 人（sim_person）が自動で色々な状況を作る
ros2 launch chair_bringup sim.launch.py seed:=7                # 乱数固定（同じ展開を再現）
ros2 launch chair_bringup sim.launch.py perception:=synthetic  # 認識を疑似関節＋chair_perception の判定に替える（view:=true で骨格表示）
ros2 launch chair_bringup sim.launch.py perception:=camera     # 人のメッシュを sim のカメラで撮り，本物の姿勢推定にかける（GPU を使う）
ros2 launch chair_bringup sim.launch.py behavior:="return_home:false"  # behavior のパラメータを上書き（"名前:値;名前:値"）
ros2 launch chair_bringup sim.launch.py person:=keyboard       # 認識はキーボード（別端末で fake_perception）
ros2 launch chair_bringup sim.launch.py scenario:=sit_failed   # 認識はシナリオ再生
ros2 launch chair_bringup sim.launch.py gui:=false             # ヘッドレス
ros2 launch chair_gazebo gazebo.launch.py world:=arena_actor.sdf  # 歩行アニメーション付きの人（見た目確認用）
```

- `sim_person`: 人モデルを動かし（座る／立ち止まる／しゃがみかけ／素通り，尻もち後は追いかける），
  真値から `PersonState` を出す（画角外・検出漏れ・距離ノイズあり）．行動の重みなどはノードのパラメータ．
- `perception:=synthetic`: sim_person の真値（人の位置・向き・腰の高さ）から 3D 関節を作ってカメラに投影し，
  誤差（画素ノイズ・関節の抜け・見落とし）を足して，実機と同じ判定（`chair_perception/core`）にかける．
  behavior が受け取るのはこの結果で，真値は `/sim/person_state_truth` に移る．5 秒ごとに真値との誤差をログに出す．
- `perception:=camera`: ワールドを `arena_human.sdf` にする．見えない人モデルの位置と腰の高さに，人のメッシュ（Gazebo Fuel の actor）を
  プラグイン `chair_person_actor`（`chair_gazebo/src/person_actor.cpp`）が合わせて動かす（歩く・立つ・腰を下ろす．床に座り込むのは座った姿勢のまま下げる）．
  その画像を `perception_node` にかける．カメラの位置と画角は URDF のもの．
- 条件（カメラ位置・姿勢推定モデル）を変えて sim を何回も回し，座らせなかった率・フェイントでの射出などを比べる：
  `python3 tools/sim_eval.py`（`--seeds`，`--duration`，`--parallel`，`--config`．結果は `sim_eval_out/summary.md`）．
  カメラの描画を切って実時間より速く回し，並列の回は `ROS_DOMAIN_ID` と `IGN_PARTITION` を分ける．
- sim では射出の 8 秒後にオペレーターの再装填を自動で真似る（`auto_reload_s:=0` で無効）．
- 人モデルは衝突なし（椅子をすり抜ける）．真値は `/ground_truth/odom`（椅子），`/person/odom`（人）．
- `arena_actor.sdf` は初回起動時に人アクターのメッシュを Fuel からダウンロードする．
- 出力トピック: `/odom`, `/tf`, `/joint_states`, `/front_camera/image_raw`, `/front_camera/camera_info`, `/clock`
- 手動で動かす: MANUAL 状態で `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=manual/cmd_vel`
- 機体寸法を CAD から拾い直す: `tools/stp_parts.py`

その他の操作:

```bash
ros2 topic echo /behavior/state                                    # 現在の状態
ros2 service call /mock/set_estop std_srvs/srv/SetBool "{data: true}"  # 非常停止（false で解除）
ros2 service call /behavior/reset std_srvs/srv/Trigger              # EMERGENCY → MANUAL
ros2 service call /behavior/manual std_srvs/srv/Trigger             # AUTO → MANUAL
ros2 service call /behavior/reload std_srvs/srv/Trigger             # 射出済みフラグを解除（AUTO 外のみ）
ros2 service call /mock/reload std_srvs/srv/Trigger                 # モック射出機構に再装填
```

## 認識（カメラ → 姿勢推定 → PersonState）

```bash
ros2 launch chair_bringup perception.launch.py view:=true            # Webカメラ /dev/video0 と重ね描き表示
ros2 launch chair_bringup perception.launch.py source:=clip.mp4      # 動画ファイル / 画像フォルダ
ros2 launch chair_bringup perception.launch.py source:=sim           # sim のカメラ（Gazebo は別に起動）
ros2 launch chair_bringup perception.launch.py record:=sit_try1      # bags/sit_try1 に記録
ros2 launch chair_bringup perception.launch.py calibration:=src/chair_bringup/config/innomaker_u20cam_640x480.yaml  # レンズ歪みを補正する（前カメラ Innomaker U20CAM-1080p-S1，640x480）
ros2 launch chair_bringup perception.launch.py width:=1920 height:=1080 rotate:=90  # カメラを 90° 回して縦長に付けたとき（画像を時計回りに回す）

# カメラのキャリブレーション（チェスボードを写して，内部パラメータと歪み係数を YAML に書く）
python3 tools/calibrate_camera.py --source 0 --board 9x6 --square 0.024 --out my_camera.yaml

# 記録した関節データで，パラメータを変えて判定をやり直す（CSV とグラフを出す）
ros2 run chair_perception perception_replay bags/sit_try1 --params src/chair_perception/config/perception.yaml --out out/
```

- 出力: `/perception/person_state`（behavior が使う．sim_person と同じ），`/perception/detections`（人ごとの関節・
  距離・腰の高さ・速度），`/perception/debug_image`（重ね描き）
- カメラの取り付け位置・体格の仮定・しきい値は `src/chair_perception/config/perception.yaml`．
  カメラの位置を変えたら，写る範囲を `python3 tools/camera_coverage.py --height 0.86 --pitch 20 --hfov 68` で確認する．
- 歩行アクターで通し確認: `ros2 launch chair_gazebo gazebo.launch.py world:=arena_actor.sdf gui:=false` と
  `ros2 launch chair_bringup perception.launch.py source:=sim view:=true`

## テスト

```bash
colcon test --packages-select chair_behavior chair_perception chair_hw chair_voice --event-handlers console_direct+
# もしくは: cd src/chair_behavior && python3 -m pytest test
cd firmware/chair_fw && python3 -m pytest test && make -C test   # GUI（pygame が要る）とファームの判断部分
```

状態遷移や安全ルール（二重射出しない，非常停止後に勝手に復帰しない等）を変えたら
`src/chair_behavior/test/test_scenarios.py` を更新すること．

## 使っている外部のもの

- [rtmlib](https://github.com/Tau-J/rtmlib) と RTMO の重み（Apache-2.0）．重みは初回に自動で落ちてくる．
- [py_trees](https://github.com/splintered-reality/py_trees)（BSD）．
- Qwen2.5-VL 3B（Ollama の `qwen2.5vl:3b`）．Qwen Research License（研究・非商用）．このリポジトリには含まない．
- [VOICEVOX](https://voicevox.hiroshiba.jp/)．声はずんだもん（speaker 3）．音声を公開するときは「VOICEVOX:ずんだもん」と書く．
- Gazebo Fuel の人のモデル（Mingfei/actor）．sim で使うときに URL から読み込む．

## ライセンス

[MIT](LICENSE)．上の外部のものは，それぞれのライセンスに従う．
