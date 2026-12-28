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
| `src/chair_behavior` | 振る舞い（上位 FSM ＋ 逃走の BT．py_trees） |
| `src/chair_perception` | 認識（カメラ → 姿勢推定 RTMO → 距離・姿勢・座る兆候） |
| `src/chair_hw` | 実機の Pico とつなぐ `hw_bridge`，コントローラの `joy_teleop` |
| `src/chair_voice` | しゃべる `voice_node`（[README](src/chair_voice/README.md)） |
| `src/chair_bringup` | launch と設定（`config/*.yaml`） |
| `src/chair_fake`，`chair_gazebo`，`chair_description` | 疑似の認識・ハード，Gazebo のワールド，URDF |
| `src/chair_interfaces` | メッセージ |
| `firmware/chair_fw` | Pico のファーム，動作テストの GUI（[bringup.md](firmware/chair_fw/bringup.md)） |
| `tools/` | WSL の起動スクリプト，キャリブレーション，sim と音声の評価 |
| `mechanical/` | カメラのケース，椅子の CAD |
| `voice/` | 音声の最初の試作（今は `chair_voice` を使う） |

## セットアップ（Ubuntu 22.04 / ROS 2 Humble）

```bash
sudo apt install ros-humble-py-trees python3-pytest
git clone https://github.com/ryotaema/EscapingChair_ws.git
cd EscapingChair_ws
rosdep install --from-paths src --ignore-src -y
pip install --user --no-deps rtmlib==0.0.16 onnxruntime-gpu==1.23.2 coloredlogs humanfriendly flatbuffers  # GPU がなければ onnxruntime
colcon build --symlink-install --base-paths src   # firmware/ は Pico 用なので外す
source install/setup.bash
```

Windows では WSL 2 で動かす（[docs/wsl_setup.md](docs/wsl_setup.md)）．音声を使うなら Ollama と VOICEVOX も要る（[chair_voice](src/chair_voice/README.md)）．

## 動かす

```bash
ros2 launch chair_bringup fake.launch.py scenario:=sit_failed   # ハードなし：筋書きで一連の動き
ros2 launch chair_bringup sim.launch.py                         # Gazebo のシミュレーション
ros2 launch chair_bringup robot.launch.py joy:=true voice:=true # 実機（起動直後は MANUAL）
python3 firmware/chair_fw/host/chair_gui.py                     # 実機：動作テストと自動運転の GUI
```

詳しくは [docs/usage.md](docs/usage.md)，実機の組み立てと確認は [bringup.md](firmware/chair_fw/bringup.md)，調整は [docs/tuning.md](docs/tuning.md)．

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
