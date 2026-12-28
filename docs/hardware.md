# 電装

![回路構成](images/circuit.svg)

## 電源

- 駆動：LiPo 6S（24 V）→ リレー → ヒューズボックス → モータードライバ ×2，RC サーボ，DC-DC（12 V）→ 電動シリンダ．
- 非常停止：ボタン（B 接点）でリレーのコイルを切り，駆動系の電源を切る．ソフトはリレーの前後の電圧で状態を知る．
- 制御：LiPo 2S（7.4 V）→ DC-DC（5 V）→ Pico．PC とは USB でつなぐ．

## 制御基板

Raspberry Pi Pico を載せた自作の基板．主な部品は次のとおり．

| 部品 | 役目 |
|---|---|
| TBD62083 ×2 | GPIO → モータードライバの入力（START，RUN，CW，ALARM-RESET）．GND に落とす |
| MCP4922 | 走行の速度指令（0〜3.3 V．SPI） |
| TB6643KQ | 電動シリンダ（12 V）を回す |
| 分圧抵抗 | 駆動電池（リレーの前と後ろ）と制御電池の電圧を ADC で読む |

Pico が止まると GPIO はプルダウンされ，ドライバの入力はすべて OFF（止まる）になる．
ファームは USB の指令が 200 ms 来なければ走行を止める．

## Pico のピン

| GPIO | 信号 | 向き |
|---|---|---|
| GP0，GP9 | 電動シリンダ（TB6643KQ の IN1，IN2） | 出力 |
| GP1，GP14，GP15 | MCP4922（CS，SCK，SDI） | 出力 |
| GP2〜GP4 | 左ドライバ START，RUN，CW | 出力 |
| GP5〜GP7 | 右ドライバ START，RUN，CW | 出力 |
| GP8 | 走行 2 台の INT.VR/EXT（3300 mV を超える指令でドライバのつまみの速さに切り替える） | 出力 |
| GP10 | ALARM-RESET（全台） | 出力 |
| GP11，GP12 | 左・右ドライバ ALARM | 入力 |
| GP16，GP17 | 左・右ドライバ SPEED（30 パルス / モーター 1 回転） | 入力 |
| GP22 | RC サーボの PWM | 出力 |
| GP26，GP27 | 駆動電池（リレーの後ろ・前）．分圧 100 kΩ / 10 kΩ | アナログ |
| GP28 | 制御電池．分圧 22 kΩ / 10 kΩ | アナログ |
| GP25 | 基板の LED | 出力 |

GP13，GP18〜GP21 は使っていない（もとはシューター用）．ピンの定義は [firmware/chair_fw/src/board.h](../firmware/chair_fw/src/board.h)，通信の仕様は [protocol.md](../firmware/chair_fw/protocol.md)．

## モータードライバ（BLHD30K）の信号

| CN2 | 信号 | つなぎ先 |
|---|---|---|
| 11 | START/STOP | TBD62083 |
| 10 | RUN/BRAKE | TBD62083 |
| 9 | CW/CCW | TBD62083 |
| 8 | INT.VR/EXT | TBD62083（GP8） |
| 7 | ALARM-RESET | TBD62083 |
| 5 | VRM（速度指令） | MCP4922（直列 100 Ω，100 kΩ で GND へ） |
| 4，3 | VRL，GND | 基板の GND |
| 2，1 | SPEED，ALARM | 4.7 kΩ で 3.3 V へプルアップし，1 kΩ を通して GPIO へ |
