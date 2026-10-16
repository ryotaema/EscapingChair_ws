# EscapingChair_ws

座ろうとすると逃げる椅子ロボットの ROS 2 ワークスペース。

- 開発: この PC（Ubuntu 22.04 / ROS 2 Humble）
- 実機搭載: メンバーのノート PC（G TUNE W4、RTX 5060 Laptop）に `git pull` → ビルドして運用
- 設計メモ: [docs/architecture.md](docs/architecture.md)、未決事項: [docs/open_questions.md](docs/open_questions.md)
- 元資料: `material/`（git 管理外。チーム内で別途共有）

## パッケージ

| パッケージ | 内容 |
|---|---|
| `chair_interfaces` | msg 定義（PersonState / SafetyStatus / RobotState / TauntEvent） |
| `chair_behavior` | 上位 FSM ＋ ESCAPE の BT（py_trees）。ロジックは `core/` に ROS 非依存で実装 |
| `chair_fake` | 疑似認識（キーボード／シナリオ）とモックハードウェア |
| `chair_description` | 簡易 URDF（STP から寸法を拾った暫定値、前方カメラ付き） |
| `chair_gazebo` | Gazebo Fortress の会場ワールド（人アクター付き）、ros_gz_bridge 設定 |
| `chair_bringup` | launch と設定 |

## セットアップ（開発機・搭載 PC 共通）

```bash
sudo apt install ros-humble-py-trees python3-pytest   # 初回のみ（rosdep でも入る）
cd ~/playGround/EscapingChair_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## 動かす（ハード・カメラなし）

```bash
# シナリオ再生（自動で AUTO 開始）: sit_failed / feint
ros2 launch chair_bringup fake.launch.py scenario:=sit_failed

# キーボードで認識を操作する場合
ros2 launch chair_bringup fake.launch.py          # 端末1
ros2 run chair_fake fake_perception               # 端末2: 0〜5 キーで人の状態を切替
ros2 service call /behavior/auto std_srvs/srv/Trigger   # 端末3: AUTO 開始
```

## シミュレーション（Gazebo Fortress）

```bash
ros2 launch chair_bringup sim.launch.py                        # 人（sim_person）が自動で色々な状況を作る
ros2 launch chair_bringup sim.launch.py seed:=7                # 乱数固定（同じ展開を再現）
ros2 launch chair_bringup sim.launch.py person:=keyboard       # 認識はキーボード（別端末で fake_perception）
ros2 launch chair_bringup sim.launch.py scenario:=sit_failed   # 認識はシナリオ再生
ros2 launch chair_bringup sim.launch.py gui:=false             # ヘッドレス
ros2 launch chair_gazebo gazebo.launch.py world:=arena_actor.sdf  # 歩行アニメーション付きの人（見た目確認用）
```

- `sim_person`: 人モデルを動かし（座る／立ち止まる／しゃがみかけ／素通り、尻もち後は追いかける）、
  真値から `PersonState` を出す（画角外・検出漏れ・距離ノイズあり）。行動の重みなどはノードのパラメータ。
- sim では射出の 8 秒後にオペレーターの再装填を自動で真似る（`auto_reload_s:=0` で無効）。
- 人モデルは衝突なし（椅子をすり抜ける）。真値は `/ground_truth/odom`（椅子）、`/person/odom`（人）。
- `arena_actor.sdf` は初回起動時に人アクターのメッシュを Fuel からダウンロードする。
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

## テスト

```bash
colcon test --packages-select chair_behavior --event-handlers console_direct+
# もしくは: cd src/chair_behavior && python3 -m pytest test
```

状態遷移や安全ルール（二重射出しない、非常停止後に勝手に復帰しない等）を変えたら
`src/chair_behavior/test/test_scenarios.py` を更新すること。
# EscapingChair_ws
