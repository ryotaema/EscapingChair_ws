// ピンの割り当て（基板 chair_ctrl v0 の回路図と同じにする）
#pragma once

#define PIN_CYL_IN1 0  // 電動シリンダ（TB6643KQ）IN1．IN1/IN2 = H/L: 伸びる，L/H: 縮む，H/H: ブレーキ，L/L: 停止
#define PIN_DAC_CS 1

#define PIN_DRV_L_START 2
#define PIN_DRV_L_RUN 3
#define PIN_DRV_L_CW 4
#define PIN_DRV_R_START 5
#define PIN_DRV_R_RUN 6
#define PIN_DRV_R_CW 7
#define PIN_SHT_START 8
#define CYL_PWM_HZ 20000  // 電動シリンダの PWM（耳に聞こえない周波数．TB6643KQ は 100 kHz まで）
#define PIN_CYL_IN2 9  // 電動シリンダ（TB6643KQ）IN2．シューターの RUN/BRAKE は基板で常に ON
#define PIN_ALM_RESET 10

#define PIN_ALM_DRV_L 11
#define PIN_ALM_DRV_R 12
#define PIN_ALM_SHT_A 13
#define PIN_ALM_SHT_B 20

#define PIN_DAC_SCK 14  // SPI1
#define PIN_DAC_SDI 15  // SPI1 TX
#define DAC_SPI spi1
#define DAC_VREF_MV 3300  // DAC の基準電圧
#define DAC_GAIN 1        // 1 か 2．2 倍にしても速くならなかった（DAC の電源が 3.3 V と見られる）
#define DAC_SPI_HZ (10 * 1000 * 1000)  // MCP4922 は 20 MHz まで

#define PIN_SPD_DRV_L 16
#define PIN_SPD_DRV_R 17
#define PIN_SPD_SHT_A 18
#define PIN_SPD_SHT_B 19

#define PIN_PZ_IN 21
#define PIN_SERVO 22
// 基板の JP3 を 2-3（5V，U2-7 で反転）にしたときは 1．PWM の極性を反転して出す
#define SERVO_INVERT 0
// シューター（BLH 2 台）をつなぐときは 1．0 ならシューターの ALARM を読まず（常に正常），CMD_SHOOT を無視する．
// 0 のとき，シューターの START（GP8）は走行 2 台の INT.VR/EXT に使う（1 にするなら，その配線を必ず外す）
#define USE_SHOOTER 0
#define PIN_LED 25

#define ADC_CH_VDRV_SW 0   // GP26
#define ADC_CH_VDRV_BAT 1  // GP27
#define ADC_CH_VCTRL 2     // GP28

// 分圧（上 / 下）．電圧 = ADC の電圧 × (上 ＋ 下) / 下
#define DIV_DRV_NUM (100 + 10)
#define DIV_DRV_DEN 10
#define DIV_CTRL_NUM (22 + 10)
#define DIV_CTRL_DEN 10
#define ADC_VREF_MV 3300  // Pico の 3V3 をそのまま基準にしている．実測で合わせる

#define SPEED_PULSES_PER_REV 30  // モーター 1 回転あたり
#define SPEED_DEBOUNCE_US 150    // 4000 r/min でも周期 500 µs．これより短いエッジはひげとして捨てる
