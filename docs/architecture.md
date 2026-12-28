# 制御ソフトの構成

## データの流れ

```
認識ノード / fake_perception ──PersonState──┐
hw_bridge / mock_hardware ──SafetyStatus──┤
                                           ▼
                    behavior_node（20 Hz）
                    ┌───────────────────────────────────────────┐
                    │ EventDetector  デバウンス・ヒステリシス → イベント集合 │
                    │ HSM（遷移表）  遷移を決めるのはここだけ               │
                    │   └ ESCAPE の中身 = BT（逃走 ∥ 射出）→ 結果を返すだけ │
                    │ TauntScheduler 遷移・状態を見て煽りを出す            │
                    └───────────────────────────────────────────┘
                      │cmd_vel(毎tick)  │ejector/eject   │voice/taunt   │behavior/state
                      ▼                 ▼                ▼              ▼
                   走行（マイコン）   射出機構         voice_node        ログ・UI
```

## 状態

```
ROOT
├─ MANUAL      起動直後はここ（勝手に動かない）
├─ EMERGENCY   どこからでも遷移．復帰は手動リセット（→ MANUAL）のみ
└─ AUTO
   ├─ SEARCH → WATCH → WARY → ESCAPE → OBSERVE → COOLDOWN → RETURN → WATCH / SEARCH
   │                     │                    ├(座面の前で座った)→ OCCUPIED → COOLDOWN
   │                     │                    └(遠くで低い姿勢)→ LOW_HOLD → COOLDOWN
   │                     └(離れる/タイムアウト = フェイント)→ WATCH
```

- ESCAPE：逃走と座布団の射出を同時に行う．座布団は，逃げたときに座ろうとしていた人がけがをしないためのもの．
  射出済み（未装填）なら逃げない（座布団なしで床に落とさない）．
- OCCUPIED：WATCH・WARY・OBSERVE・RETURN で，座面の前（`seat_confirm_distance_m`，0.7 m 以内）で座った姿勢が続いたら止まり，立つまで動かない．
- LOW_HOLD：座った姿勢だが座面から遠い・距離が分からない（膝立ちなど）．止まるが「座られた」とは言わない．
- RETURN：逃げた分（走行指令の積算）だけ前進して元の位置に戻る．人が近い・座っている・床にいるときは戻らない．
  座面のセンサがないので，近く（`seat_vanish_distance_m`，0.7 m）で見えなくなった人も座っているかもしれないとみなして戻らない
  （椅子に座った人はカメラの死角に入る）．離れたところで人が見えたら戻ってよい．
  戻る途中で人が近づけば WARY へ．逃げ続けて壁際に追い込まれないため（`return_home: false` で戻らない）．

遷移表は `src/chair_behavior/chair_behavior/core/machine.py` の `build_transitions()`．
閾値は `core/params.py`（ROS パラメータ・`chair_bringup/config/behavior.yaml` で上書き可）．

## 設計ルール

- 状態遷移を決めるのは FSM だけ．BT は SUCCESS / FAILURE / RUNNING を返すだけ．
- 外部イベント（非常停止など）による遷移は，状態の更新（BT の tick）より先に判定する．
- 走行指令は毎 tick 0 から始まり，状態が書かなければ停止．停止中も 0 を送り続ける（マイコン WDT 用）．
- 射出は ESCAPE の BT からのみ．射出済みフラグは指令した時点で立て，再装填（AUTO 外）で解除．
- `core/` は rclpy を import しない（pytest だけで検証できるように）．

## 拡張のしかた

- 状態を増やす: `build_states()` に追加し，`build_transitions()` に行を足す．
- 逃走パターンを増やす: `escape_tree.py` で Selector を置き，条件で選ぶ．
- 新しい入力（座面センサ等）: msg を追加 → `EventDetector` でイベント化 → 遷移表で使う．
- 実機化: `chair_fake` の `mock_hardware` と同じトピック・サービス名の `chair_hw/hw_bridge` に置き換える（`robot.launch.py`）．
