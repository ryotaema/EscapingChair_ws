# PC（hw_bridge）⇔ Pico 通信仕様

ピンは [src/board.h](src/board.h)，時間のしきい値は [src/control.h](src/control.h)．

## 方針
- **Pico は「ハードの制約を守る I/O 装置」**．運動学（`cmd_vel` → 各輪）や速度の校正テーブルは PC 側（`hw_bridge`）に置き，あとから変えやすくする．
- Pico が自分で守ること: 入力の切り替え間隔 10 ms，方向は止まってから切り替える，速度指令のクランプ，アラーム中は運転しない，通信断で止める．
- 将来 CAN にしても，フレームの中身（種類とペイロード）はそのまま使えるように，1 フレーム 64 バイト以下に収める．

## 物理層・フレーム
- USB CDC（Pico からは `/dev/chair_mcu` に見えるよう udev で名前を固定）．ボーレートの設定は無視される．
- フレーム: `COBS( type:u8 | seq:u8 | payload | crc16:u16 ) + 0x00`
  - COBS で 0x00 を区切りにする（途中から受信しても次の 0x00 で同期できる）．
  - CRC-16/CCITT-FALSE（多項式 0x1021，初期値 0xFFFF），`type` から `payload` の末尾まで．
  - `seq` は送信側が 1 ずつ増やす（0〜255 で一周）．抜けの検出用．
  - 数値はすべてリトルエンディアン．
- CRC が合わない・長さが合わないフレームは捨てて数える（STATUS の `rx_errors`）．

## PC → Pico

| type | 名前 | 周期 | ペイロード |
|---|---|---|---|
| 0x01 | `CMD_DRIVE` | 50 Hz（必ず送り続ける） | `l_mv:i16, r_mv:i16, flags:u8` |
| 0x02 | `CMD_SHOOT` | 変化時＋1 Hz | `mode:u8` |
| 0x03 | `CMD_SERVO` | 変化時 | `pulse_us:u16`（0 = パルスを出さない） |
| 0x05 | `CMD_CYL` | 動かすとき | `action:u8, ms:u16, duty:u8`（action: 0 = 止める，1 = 伸ばす，2 = 縮める．ms: 動かす時間，0 = 次の指令まで．duty: 速さ [%]，0 か省略で 100） |
| 0x04 | `CMD_ALARM_RESET` | 要求時 | なし |
| 0x10 | `GET_INFO` | 起動時 | なし |

**`CMD_DRIVE`**（走行．ハートビートを兼ねる）
- `l_mv`，`r_mv`: 速度指令電圧 [mV]．符号が回転方向（+ = CW，− = CCW）．0 で START/STOP を OFF（減速停止）．
  - 左右の取り付けの向き（前進で CW か CCW か）は PC 側で吸収する．
  - Pico は絶対値を 0〜4700 にクランプする．DAC の出力は 3300 まで．
  - **左右とも絶対値が 3300 を超える**ときは INT.VR/EXT を ON にし，ドライバの内部速度設定器（つまみ）の速さで走る（GP8＝シューターの START を使う）．
- `flags` bit0 `BRAKE`: 1 なら RUN/BRAKE を OFF（瞬時停止）．通常は 0．

**`CMD_SHOOT`**（シューター 2 台．`board.h` の `USE_SHOOTER` が 0 のときは受け取っても無視する）
- `mode`: 0 = 減速停止，1 = 運転，2 = 瞬時停止（シューターの RUN/BRAKE は基板で常に ON なので，減速停止と同じ）．
- 速度はドライバのつまみで固定（ソフトからは変えない）．START/STOP は 2 台共通．RUN/BRAKE は基板で常に ON．
- 通信断のとき，Pico はシューターも減速停止にする．

**`CMD_SERVO`**
- サーボは RDS51160SG（270°）．`pulse_us` は 500〜2500 µs に切って出す（0 はパルスを止める）．実機では 1350（投げ終わり）〜 2130（装填）µs を使う．
- 基板の JP3 で 5V（反転）にしたときは，Pico が PWM の極性を反転して出す（ファームウェアの設定 `SERVO_INVERT`）．

**`CMD_CYL`**（電動シリンダ）
- 伸ばす量は時間で決める（約 100 mm/s）．USB の遅れに左右されないよう，時間は Pico が 1 ms 単位で測る．
- 同じ向きの指令が来たら時間を測り直す（送り直さないこと）．向きを変えるときは 100 ms 止めてから動かす．止めたあと 300 ms はブレーキ．
- 通信断（`CMD_DRIVE` が 200 ms 来ない）・非常停止で止める．通信が戻っても，次の指令までは止まったまま．
- 位置は PC 側（hw_bridge）で積算する．一番下まで縮めて（端で止まる）0 に合わせ直す．
- 速さは PWM（20 kHz）で変える．伸ばすときは IN1 = H のまま IN2 を駆動（L）とブレーキ（H）で交互に切り替える（縮めるはその逆）．遅くしすぎると力が足りず止まるので，下限は実物で決める．位置の換算（ms → mm）はデューティごとに測る．
- `duty` を省いた 3 バイトのフレームも受け付ける（100%）．

**`CMD_ALARM_RESET`**
- Pico は 4 台とも止まっている（SPEED のパルスが 200 ms 来ない）ときだけ受け付け，
  START/STOP を OFF → 10 ms → ALARM-RESET を ON → 10 ms → OFF の順に行う．結果は STATUS の `alarm` で見る．
- 解除の間（`ALARM_RESETTING`）と解除の後は WAIT_ZERO になる．
- 自動では行わない（PC からの要求でのみ．取説の警告どおり，原因を除かずにリセットを繰り返さない）．

## Pico → PC

| type | 名前 | 周期 | ペイロード |
|---|---|---|---|
| 0x81 | `STATUS` | 50 Hz | 下表 |
| 0x90 | `INFO` | `GET_INFO` への応答 | `proto_ver:u8, fw_ver:char[16]` |
| 0x8F | `LOG` | 随時 | `level:u8, text:char[≤48]` |

**`STATUS`**（38 バイト）

| フィールド | 型 | 内容 |
|---|---|---|
| `t_ms` | u32 | Pico の起動からの時間 |
| `ack_seq` | u8 | 最後に受け付けた `CMD_DRIVE` の `seq` |
| `state` | u8 | bit0 `ESTOP`，bit1 `DRIVE_POWER`，bit2 `CMD_TIMEOUT`，bit3 `WAIT_ZERO`，bit4 `DIR_CHANGING`，bit5 `PZ`，bit6 `ALARM_RESETTING`，bit7 `CYL_MOVING`（電動シリンダを動かしている） |
| `alarm` | u8 | bit0〜3: DRIVE_L，DRIVE_R，SHOOT_A，SHOOT_B（1 = アラーム）．`USE_SHOOTER` が 0 のときは SHOOT_A・SHOOT_B を読まず常に 0 |
| `rx_errors` | u8 | 捨てたフレームの数（飽和カウンタ） |
| `count` | i32 ×4 | SPEED パルスの累積（符号は指令した方向）．オドメトリ用 |
| `rpm` | i16 ×4 | モーター軸の回転数（前回の STATUS からのパルス数とその間隔から．100 ms パルスが無ければ 0）．符号は指令した方向 |
| `v_drv_sw_mv` | u16 | 駆動電池（リレーの後ろ） |
| `v_drv_bat_mv` | u16 | 駆動電池（リレーの前） |
| `v_ctrl_mv` | u16 | 制御 LiPo |

- 換算: ギヤ出力軸の回転数 = `rpm / 100`（BLH230K-100）．車輪はその 2 倍（プーリ 44:22 の増速）．
- `ESTOP` = 遮断の前が 15V 以上かつ後ろが 5V 未満．`DRIVE_POWER` = 後ろが 18V 以上．しきい値は仮．

## タイムアウトと状態

```
          CMD_DRIVE が 200 ms 来ない
  RUNNING ───────────────────────→ TIMEOUT（全モーター START/STOP OFF = 減速停止）
     ▲                                  │ CMD_DRIVE を受信
     │ l_mv = r_mv = 0 の CMD_DRIVE     ▼
     └────────────────────────── WAIT_ZERO（0 以外の指令は無視）
```

- 通信が戻っても，0 の指令が一度来るまでは動かない（復帰した瞬間に古い指令で急に動かないように）．
  behavior は通信断で EMERGENCY に入り，復帰は手動リセット（`cmd_vel` = 0）なので，普段の運用ではすぐ RUNNING に戻る．
- Pico の WDT は 100 ms．メインループが止まったらリセット → GPIO がプルダウン → 全入力 OFF．

## 方向の切り替え（Pico の中）
符号が変わる指令が来たら:
1. START/STOP を OFF（減速停止），`DIR_CHANGING` を立てる．
2. SPEED のパルスが 100 ms 来なくなるまで待つ．待つ間も新しい指令は受け付け，符号が元に戻れば 4 へ．
3. CW/CCW を切り替え，10 ms 待つ．
4. 速度指令を出し，START/STOP を ON，`DIR_CHANGING` を下ろす．

- 加減速時間はドライバのつまみで決まる（0.5〜10 秒，加速・減速で同じ）．つまみが 1 秒なら，反転には 1 秒以上かかる．
  sim（現状は加速 3.0 m/s²，すぐ反転できる）とずれるので，ベンチ試験で測って sim に入れる．

## hw_bridge（PC 側の ROS ノード）

| ROS 側 | 向き | 内容 |
|---|---|---|
| `cmd_vel`（Twist） | 購読 | 差動 2 輪の運動学 → 各輪の回転数 → 校正テーブルで mV → `CMD_DRIVE`（50 Hz で送り続ける．`cmd_vel` が 0.3 s 来なければ 0） |
| `safety/status`（SafetyStatus） | 配信 | `STATUS` の `ESTOP`，`DRIVE_POWER` から．`STATUS` が 200 ms 来なければ**配信しない**（behavior が `safety_timeout_s`（1.0 s）で EMERGENCY に入る） |
| `ejector/eject`，`fire`，`arm`，`reload`（Trigger） | サービス | 射出・投げるだけ・押し上げ・入れ直しの手順を実行（手順は `hardware.yaml`） |
| `odom`（Odometry） | 配信 | `count` から（方向は指令から推定．外力で回されたときはずれる） |
| `hw/status`（String．JSON） | 配信 | 電圧，アラーム，回転数，`rx_errors` など．ログ・UI 用 |
| `hw/alarm_reset`（Trigger） | サービス | `CMD_ALARM_RESET` を送る |

- パラメータ: 車輪径，トレッド，ギヤ比 100（BLH230K-100），プーリ比，左右の取り付けの向き，校正テーブル（mV → rpm）．YAML に置く．
- `mock_hardware` と同じ名前のトピック・サービスにするので，launch で差し替えるだけで実機に切り替わる．
