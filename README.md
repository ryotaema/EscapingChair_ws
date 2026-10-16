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
