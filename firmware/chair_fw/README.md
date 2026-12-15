# chair_fw（Raspberry Pi Pico のファーム）

基板 chair_ctrl v0 の Pico に書くファーム（v0.3.1）と，PC 側の試験ツール．通信の仕様は [protocol.md](protocol.md)，ピンは [src/board.h](src/board.h)．
実機に組み込む順番（書き込み → 配線の確認 → 動作テスト）は [bringup.md](bringup.md)．

## 構成
| ファイル | 中身 |
|---|---|
| `src/proto.[ch]` | COBS ＋ CRC-16 のフレーム．ハードに依存しない |
| `src/control.[ch]` | 指令 → ドライバ入力の判断（タイムアウト，0 待ち，方向切り替え，アラーム解除，非常停止）．ハードに依存しない |
| `src/hw_pico.c`，`hw.h`，`board.h` | GPIO，DAC（MCP4922），SPEED の計数（GPIO 割り込み），ADC，サーボ PWM |
| `src/main.c` | 1 kHz で読む → 判断 → 出す，50 Hz で STATUS，USB の送受信，ウォッチドッグ 100 ms |
| `test/` | PC 上のテスト（`make -C test`） |
| `host/chair_mcu.py` | PC 側の試験ツール（フレームの符号化は hw_bridge でも使う．`src/chair_hw/chair_hw/` からシンボリックリンクで参照） |
| `host/wiring_check.py` | 配線後の動作チェック（段 2〜8）を対話で進め，結果を `bench_results/`（git 管理外）に残す |
| `host/chair_gui.py` | 動作テストの GUI（手動の操作，自動テスト，STATUS の表示と CSV 記録） |
| `host/auto_run.py` | GUI の「自動運転」タブの裏方．`robot.launch.py` を起動して見張る（GUI が落ちる・固まると止める） |
| `host/voice_check.py` | GUI の「音声」タブの裏方．voice_node（と，選べばカメラと認識）を起動し，ボタンでしゃべらせる |
| `host/eject_seq.py` | 射出の手順（押し上げ・投げる・座布団を入れられるようにする．1 行 1 動作）の読み取りと実行．GUI と hw_bridge で共通 |
| `host/mcu_link.py` | 指令を 50 Hz で送り続けて STATUS を受ける通信のスレッド（wiring_check・chair_gui・hw_bridge で共通） |
| `host/fake_pico.py` | 偽の Pico（pty）．実機なしで GUI と試験ツールを試す |
| `99-chair-mcu.rules` | udev（`/dev/chair_mcu`） |

## 道具（~/pico に置く例．sudo 不要）
- pico-sdk 2.1.1（TinyUSB 込み）: `~/pico/pico-sdk`
- Arm GNU Toolchain 13.3.rel1: `~/pico/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi`
- picotool はビルドのときに自動で取ってくる（`build/_deps`）

## ビルド
```bash
export PICO_SDK_PATH=~/pico/pico-sdk
export PICO_TOOLCHAIN_PATH=~/pico/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j8          # → build/chair_fw.uf2
make -C test                     # PC 上のテスト
```

## 書き込み
BOOTSEL を押しながら USB をつなぐ → `RPI-RP2` ドライブに `build/chair_fw.uf2` をコピー．
2 回目からは，ファームが動いていれば `picotool load -f build/chair_fw.uf2` でもよい（ボーレート 1200 で開いても BOOTSEL に入る）．

## 試す（ドライバをつなぐ前に）
```bash
sudo cp 99-chair-mcu.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
python3 host/chair_mcu.py info       # INFO proto=1 fw=0.3.1
python3 host/chair_mcu.py monitor    # STATUS を表示
python3 host/chair_mcu.py drive 500 -500 --secs 2
```
- 何もつないでいない Pico では，ALARM・SPEED が内蔵プルアップで High になるので **走行の 2 台が「アラーム」と出る**（安全側）．シューターは `USE_SHOOTER` が 0 なので読まない．GPIO の動きを見るときは ALARM のピン（GP11，12）を GND に落とす．
- LED: 点灯 = 通常，ゆっくり点滅 = 通信断か 0 待ち，速い点滅 = アラーム．

## 決めていない値（`src/control.h`）
通信断 200 ms，方向切り替えの「止まった」100 ms，電圧のしきい値（非常停止・電源あり）．ベンチ試験で決める．

## 配線後の動作チェック
```bash
python3 host/wiring_check.py              # 段 2 から 8 まで順に
python3 host/wiring_check.py --stage 4    # 段 4 から
python3 host/wiring_check.py --only 7     # 段 7 だけ
```
各項目で Enter で進む，テスターの値を入れる，y / n，s で飛ばす，q で終わる．終わるときは出力を全部止めてから閉じる．

## 動作テスト（GUI）
```bash
python3 host/chair_gui.py              # 接続して操作する．全停止は Esc かスペース
python3 host/fake_pico.py               # 実機なしで試すとき．表示された /dev/pts/N に接続する
```
使い方は [bringup.md](bringup.md) の 5．調整した値の反映は [docs/tuning.md](../../docs/tuning.md)．
