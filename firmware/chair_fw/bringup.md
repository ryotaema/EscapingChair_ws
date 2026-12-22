# 実機への組み込みの手順（Pico と PC）

組み上がった実機に Pico のファームを書き，ROS（behavior）から一連の動作（逃げる・射出・戻る）ができるところまでの手順．
配線の確かめ方の詳細（テスターで測る点など）は手順書「配線後の動作チェック」（段 0〜8）にある．ここでは順番と PC 側の作業をまとめる．

## 全体の流れ

| 順 | すること | 使うもの |
|---|---|---|
| 1 | 通電の前の確認，電源キットだけの確認（段 0・1） | テスター |
| 2 | 使う PC の準備 | この README の「道具」，`99-chair-mcu.rules` |
| 3 | Pico にファームを書く | `build/chair_fw.uf2` |
| 4 | 配線後の動作チェック（段 2〜8） | `host/wiring_check.py` |
| 5 | 動作テスト（機能の確認と測定） | `host/chair_gui.py` |
| 6 | サーボ・シリンダの位置と射出の手順を決める | `host/chair_gui.py` → `hardware.yaml` |
| 7 | ROS から一連の動作を試す（車輪を浮かせて → 床で） | `robot.launch.py` |
| 8 | 決まった値をソフトに入れる | `src/board.h`，`src/control.h`，sim |

前の順が全部通るまで次へ進まない．

## 守ること
- **Pico は PC から指令が来ている間しか動かない．** `CMD_DRIVE` が 200 ms 来なければ走行もシリンダも止まり，通信が戻っても 0 の指令が来るまで動かない．PC 側のツールを閉じる・USB を抜く・PC が固まる，のどれでも止まる．
- 車輪が回る試験は，車輪を床から浮かせて行う．非常停止ボタンは手元に置く．
- PC と Pico の間には USB アイソレータを入れる（駆動電池の GND と PC の GND を直接つながない）．
- 15A のヒューズは，非常停止ボタンを押した状態で挿す．挿したらボタンを戻す．
- 片付けは「ボタンを押す → XT90 を外す → 制御 LiPo を外す → USB を抜く」の順．

## 2. 使う PC の準備
ファームのビルドと PC 側のツールは，ROS や姿勢推定の環境に依存しない．認識の試験に使っている PC でも，そのまま使える．

```bash
git pull
sudo apt install python3-tk                       # GUI を使うときだけ．ほかは Python 3 の標準ライブラリだけで動く
sudo cp firmware/chair_fw/99-chair-mcu.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```
- udev のルールを入れると，Pico が `/dev/chair_mcu` に見え，sudo なしで開ける．入れない場合は `/dev/ttyACM0` を使い，`sudo usermod -aG dialout $USER` のあとログインし直す．
- ファームの uf2 は git に入っていない（`build/` は管理外）．ビルドした PC から uf2 をコピーして持っていくか，使う PC で README の「ビルド」をする．

## 3. Pico にファームを書く
1. BOOTSEL を押しながら Pico を USB でつなぐ → `RPI-RP2` のドライブが出る．
2. `chair_fw.uf2` をそのドライブにコピーする．コピーが終わると Pico が再起動し，ドライブが消える．
3. 確かめる．
   ```bash
   cd firmware/chair_fw
   python3 host/chair_mcu.py info        # INFO proto=1 fw=0.3.1
   ```
- ファームを書き直すときは，ファームが動いていれば `picotool load -f build/chair_fw.uf2` でもよい．
- Pico の LED：点灯 = 通常，ゆっくり点滅 = 通信断か 0 待ち，速い点滅 = アラーム．

## 4. 配線後の動作チェック（段 2〜8）
```bash
python3 host/wiring_check.py              # 段 2 から 8 まで順に
python3 host/wiring_check.py --stage 4    # 段 4 から
```
画面の指示に従い，テスターの値を入れる，y / n で答える．記録は `bench_results/`（git 管理外）に残る．
段 2 は Pico だけ挿した状態で始める（TBD62083・MCP4922 はまだ挿さない）．

## 5. 動作テスト（GUI）
```bash
python3 host/chair_gui.py
```
「接続」を押すと，GUI が裏で指令を送り続ける．全停止は Esc かスペース，または赤いボタン．

| タブ | 中身 |
|---|---|
| 走行 | 押している間だけ動くボタン（矢印キーでも可）．左右のスライダーで決めた秒数だけ出す．指令の上限（既定 1000 mV）より大きい値は出さない |
| サーボ | パルス幅（500〜2500 µs）を送る．「力を抜く」でパルスを止める |
| シリンダ | 時間と速さを決めて伸ばす・縮める．「端まで縮める」で 0 点を合わせ，推定位置を表示する |
| 自動テスト | 下の表の項目を順に試し，`bench_results/motion_test_*.md` に記録する．目で見る項目は「はい / いいえ」で答える |
| 設定・射出 | hw_bridge の設定（`src/chair_bringup/config/hardware.yaml`）を読んで書く．射出・装填に戻す手順を試す |
| 自動運転 | `robot.launch.py` を起動し（Pico との接続は ROS に渡す），AUTO 開始・MANUAL に戻すなどを操作する．全停止で ROS ごと終わる．先に 7 の準備（ビルド）がいる．「しゃべる」に印を付けると voice_node も起動する（Ollama と VOICEVOX を先に起動） |
| 音声 | voice_node だけを起動し（走らない），ボタンでしゃべらせる．「カメラと認識も起動」で画像を見て煽る．Ollama・VOICEVOX につながるかも表示する．自動運転中は，ここのボタンが自動運転の voice_node に届く |
| ログ | 送った操作，Pico からの LOG |

自動テストの項目：

| テスト | 確かめること |
|---|---|
| 通信 | INFO の応答，STATUS が 50 Hz で来る，Pico が捨てたフレームが増えない |
| 非常停止ボタン | 押すと ESTOP，戻すと DRIVE_POWER |
| 走行 L / R | 前進・後退で回る，90% の回転数までの時間，減速停止と瞬時停止の時間，止まってから向きを変える |
| 2 台いっしょに | 前進・後退・左右のその場旋回の向き（目で見る） |
| 通信断で止まる | 指令を止めると止まり，0 を送るまで回り出さない |
| 回している最中の非常停止 | 止まり，戻しても 0 を送るまで回り出さない |
| サーボ | 1000〜2000 µs で滑らかに動く，パルスを止めると力が抜ける |
| 電動シリンダ | 端まで縮めて止まる，500 ms で約 5 cm 伸び縮みする |
| 指令と回転数（校正） | 左右を 4 段の指令で回し，mv = 傾き × rpm ＋ 切片 を求めて「設定・射出」タブに入れる |

- 前進の向き：「走行 L / R」で，前進の向きに回らなかったら，走行タブの「前進の符号」を変えてやり直す．符号は「hardware.yaml に保存」で残す（GUI を開くと `hardware.yaml` の値に戻る）．
- 「CSV 記録開始」を押すと，STATUS を全部 `bench_results/status_*.csv` に記録する（送った指令も入る）．加減速の時間や，指令 [mV] と回転数の関係を測るのに使う．
- 実機がなくても操作は試せる：`python3 host/fake_pico.py` で偽の Pico を立て，表示されたポート（`/dev/pts/N`）に接続する．

## 6. サーボ・シリンダの位置と射出の手順を決める
射出は，シリンダで座布団を押し上げきってから，サーボでリンクを振って投げる（押し上げきらないと投げられない構造）．
サーボは絶対位置で動く（パルス幅 500〜2500 µs で約 270°）ので，「0 点」は装填の位置と射出の位置のパルス幅を決めること．
シリンダは位置を測るものがないので，端まで縮めたところを 0 とし，伸ばす量は時間で決める．

1. **シリンダの 0 点**：シリンダのタブで「端まで縮める（0 点）」．縮んで端で止まれば，推定位置が 0 になる．
2. **押し上げきる時間**：座布団を載せて「伸ばす」で端まで伸ばし，止まるまでの時間を測る（約 100 mm/s，全ストローク約 1 秒．座布団の重さで遅くなる）．
   押し上げの手順の `cyl extend` はそれより長い時間にする．端に着くとシリンダが自分で止まり，Pico は指令の時間が過ぎると止まったとみなす．
3. **サーボの位置**：ホーンを機構から外して 1500 µs を出し，ホーンを付ける．サーボのタブでスライダーを少しずつ動かし（「動かしながら送る」），
   リンクを戻した位置で「装填の位置：今の値にする」，振り切った位置で「射出の位置：今の値にする」．「そこへ動かす」で行き来して確かめる．
4. **射出の手順**：「設定・射出」タブに 1 行 1 動作で書き，「この手順を実行」で試す．時間はハード班と決める．書き方はタブの下にある．

   | 手順 | 仮の中身 | いつ実行するか |
   |---|---|---|
   | ① 押し上げきる（`arm_steps`） | `cyl extend 1500` → `wait_cyl 2.5` | 押し上げていないときの射出の前．`arm_after_eject` なら投げたあとにも |
   | ② 投げてリンクを戻す（`eject_steps`） | `servo fire` → `wait 0.5` → `servo hold` → `wait 0.5` | 射出 |
   | 座布団を入れられるようにする（`reload_steps`） | `servo hold` → `wait 0.5` → `cyl retract 1500` → `wait_cyl 2.5` | 手で呼んだとき |

   ① の `wait_cyl` の秒数までにシリンダが止まらなければ（押し上げきれていなければ），② に進まず失敗で止まる．
   「①→② を続けて実行」で，押し上げていないときの射出を試せる．
5. **前進の符号・校正**：自動テストの「走行 L / R」「指令と回転数（校正）」．符号は走行タブ，傾き・切片は「設定・射出」タブに入る．
6. 「hardware.yaml に保存」．コメントは残り，値だけ書き換わる．hw_bridge に反映するには
   `colcon build --base-paths src --packages-select chair_bringup`（`--symlink-install` でビルドしていれば不要）．

値がどこに残り，どう反映するかは [docs/tuning.md](../../docs/tuning.md)．

車輪の半径・トレッド・プーリ比は実物を測って「設定・射出」タブに入れる（今は sim と同じ仮の値）．

## 7. ROS から一連の動作を試す
`chair_hw` の `hw_bridge` が，behavior の `cmd_vel` を左右の指令にして Pico に送り，Pico の非常停止の状態を `safety/status` にして返す．
射出（`ejector/eject`）は「設定・射出」タブで決めた手順を実行する．hw_bridge は押し上げきったか（① が最後まで通り，そのあとシリンダを動かしていないか）を覚えていて，
- 押し上げきっていれば ② だけ（すぐ投げる）．
- そうでなければ ① → ②．起動直後と，座布団を入れられるようにした（`ejector/reload`）あとはこちら．押し上げの時間だけ投げるのが遅れる．
- `arm_after_eject: true` なら，投げてリンクを戻したあとに ① まで続け，次の射出に備える．

```bash
colcon build --base-paths src && source install/setup.bash
# 決めた筋書きで（人はいなくてよい）：接近 → 座る兆候 → 後退＋射出 → 尻もち → 元の位置に戻る．まず車輪を浮かせて
ros2 launch chair_bringup robot.launch.py perception:=fake scenario:=sit_failed autostart:=true
# カメラで（起動直後は MANUAL で動かない）
ros2 launch chair_bringup robot.launch.py
ros2 service call /behavior/auto std_srvs/srv/Trigger      # AUTO 開始
ros2 service call /behavior/manual std_srvs/srv/Trigger    # 止める（MANUAL）
ros2 service call /ejector/reload std_srvs/srv/Trigger     # 座布団を入れられるようにする（MANUAL で）
ros2 service call /ejector/arm std_srvs/srv/Trigger        # 入れたら押し上げておく（次の射出がすぐ投げるだけになる）
ros2 service call /behavior/reload std_srvs/srv/Trigger    # 座布団を入れたことを behavior に伝える（MANUAL のときだけ）
ros2 topic echo /hw/status                                 # Pico の状態（JSON．armed = 押し上げ済み）
```
- 非常停止を押すと behavior は EMERGENCY に入り，ボタンを戻しても `/behavior/reset` までは動かない．USB が抜けたときも EMERGENCY に入る（hw_bridge は 1 秒ごとにつなぎ直す）．
- サーボの位置が決まっていない（0）と，射出は失敗し，逃げるのも途中でやめる（behavior の決まり：座布団なしでは逃げない）．
- 押し上げが失敗したとき（① で止まらない）は投げないが，`ejector/eject` は始めた時点で成功を返しているので，behavior は射出済みとして扱う．hw_bridge のログに失敗が出る．
- hw_bridge は起動したときに，サーボに装填の位置を出す（`servo_hold_us` が 0 のときは出さない）．

### コントローラで動かす
PS のコントローラ（DUALSHOCK 4，DualSense，PS 用のプロコンなど）か Logitech F310，Xbox 360 のコントローラ（互換品を含む）を USB か Bluetooth でつなぐ．Xbox 360 のものは F310 と同じボタン名・番号．
F310 は背面のスイッチを **X**（XInput）にする（D だとボタンの番号が変わる）．F310 のボタンは次のように読み替える（番号は同じ．12/11 に確かめた）．

| PS | L1 | R1 | ○ | △ | × | □ | SHARE | OPTIONS | PS |
|---|---|---|---|---|---|---|---|---|---|
| F310 | LB | RB | B | Y | A | X | BACK | START | ロゴのボタン |


```bash
ros2 run joy joy_enumerate_devices                       # コントローラが見えているか（ID と名前）
ros2 launch chair_bringup robot.launch.py joy:=true      # 認識も動かす．手動だけなら perception:=none
ros2 topic echo /joy                                     # 押したボタン・倒したスティックの番号を確かめる
```

| 操作（PS / F310） | 動き | 条件 |
|---|---|---|
| L1 / LB を押しながら 左スティック上下 / 右スティック左右 | 前後 / 旋回（L2 / LT も引くと最高速） | MANUAL（AUTO 中は behavior が無視する） |
| ○ / B | 射出（サーボで投げてリンクを戻すだけ．`ejector/fire`）．behavior は射出済みになる | MANUAL |
| 十字キー上 / 下 | 押している間，シリンダを伸ばす / 縮める | MANUAL |
| L1＋△ / LB＋Y | 押し上げる（`ejector/arm`） | MANUAL |
| L1＋× / LB＋A | 座布団を入れられるようにする（`ejector/reload`） | MANUAL |
| □ / X | 座布団を入れたことを behavior に伝える（`behavior/reload`） | MANUAL |
| L1＋OPTIONS / LB＋START | AUTO を始める | |
| SHARE / BACK | MANUAL に戻す（いつでも） | |
| L1＋PS / LB＋ロゴ | 非常停止のあとの復帰（`behavior/reset`） | |
| 十字キー右 | しゃべる（画像を見て煽る．`voice.yaml` の `button`） | いつでも．`voice:=true` のとき |
| 十字キー左 | しゃべる（決まったセリフ．`voice.yaml` の `button_fixed`） | いつでも．`voice:=true` のとき |
| R1 / RB を押しながら十字キー | 上 あいさつ / 下 お別れ / 右 お礼 / 左 自己紹介（`voice.yaml` の `lines.greet` / `bye` / `thanks` / `intro`）．押している間シリンダは動かない | いつでも．`voice:=true` のとき |

- ○ / B と十字キー上下は L1 / LB なしで効く（MANUAL のときだけ）．十字キー右 / 左・R1 / RB（しゃべる）は AUTO 中でも効く．GUI（chair_gui.py）でも同じボタンでしゃべる．射出の前に，十字キー上で座布団を投げる高さまで押し上げておく．
- L1 を離すと止まる．コントローラの入力が 0.5 秒来なくなっても止まる（線が抜けた，電池切れ）．ボタンを放したままにしても，非常停止ボタンの代わりにはならない．
- 座布団の入れ直し：MANUAL で L1＋×（リンクを戻して縮める）→ 座布団を入れる → □ → L1＋△（押し上げ）→ L1＋OPTIONS（AUTO）．F310 では LB＋A → X → LB＋Y → LB＋START．
  GUI（chair_gui.py）の自動運転中も，MANUAL のときは走行・十字キー上下・B・A / X / Y が同じボタンで効く（終了すると Pico につなぎ直すので，そのまま GUI で動かせる）．できないとき（AUTO 中，動作中，押し上げ済みなど）は理由をログに出してしゃべる．非常停止からの復帰は GUI の画面から．
- 速さ（ふつう 0.2 m/s，L2 / LT で最高速）とボタンの番号は `src/chair_bringup/config/joy.yaml`．上に倒して前進しない，左に倒して左に回らないときは `sign_linear` / `sign_angular` を -1.0 にする．
- ボタンの番号は `game_controller_node`（SDL の GameController）の標準の並び．SDL が知らない互換品は，つないでも使えない（`joy_enumerate_devices` で GameController として出るか確かめる）か，並びが違うことがある．`ros2 topic echo /joy` で確かめて `joy.yaml` を直す．

## 8. 決まった値をソフトに入れる

| 決まること | 入れる先 |
|---|---|
| ADC の係数（テスターとの差） | `src/board.h` の `ADC_VREF_MV` |
| 非常停止・電源ありの電圧のしきい値 | `src/control.h` の `CTL_ESTOP_*`，`CTL_POWER_ON_MV` |
| 通信断・止まったとみなす時間 | `src/control.h` の `CTL_CMD_TIMEOUT_MS`，`CTL_DIR_STOP_MS` |
| サーボの信号（3.3V で動かないとき） | 基板の JP3 を 2-3 にし，`src/board.h` の `SERVO_INVERT` を 1 |
| 前進のときの左右の符号，指令 [mV] と回転数の関係，加減速の時間 | hw_bridge のパラメータ（YAML），sim の逃げ方 |
| シリンダの ms → mm（速さごと） | hw_bridge のパラメータ |

ファームを変えたらビルドし直して書き，自動テストの「通信」からやり直す．
