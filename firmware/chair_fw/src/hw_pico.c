#include <string.h>

#include "board.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hw.h"
#include "pico/stdlib.h"

static const uint OUT_PINS[] = {
    PIN_DRV_L_START, PIN_DRV_L_RUN, PIN_DRV_L_CW, PIN_DRV_R_START, PIN_DRV_R_RUN,
    PIN_DRV_R_CW,    PIN_SHT_START, PIN_ALM_RESET,
};
static const uint ALM_PINS[M_COUNT] = {PIN_ALM_DRV_L, PIN_ALM_DRV_R, PIN_ALM_SHT_A, PIN_ALM_SHT_B};
static const uint SPD_PINS[M_COUNT] = {PIN_SPD_DRV_L, PIN_SPD_DRV_R, PIN_SPD_SHT_A, PIN_SPD_SHT_B};

// ---------- SPEED（GPIO の割り込みで数える）----------
// 4 台 × 最大 2 kHz なので割り込みで十分（io_table.md では PIO の案だったが，時刻も取りたいので割り込みにした）．
typedef struct {
    volatile int32_t count;    // 符号付き累積
    volatile uint32_t edges;   // 符号なし累積（回転数の計算用）
    volatile uint64_t last_us; // 最後のエッジの時刻（0 = まだ無い）
    volatile int8_t dir;       // +1 = CW，-1 = CCW（指令している向き）
} speed_ch_t;
static speed_ch_t g_spd[M_COUNT];

static void speed_irq(uint gpio, uint32_t events) {
    (void)events;
    int i = (int)gpio - PIN_SPD_DRV_L;
    if (i < 0 || i >= M_COUNT) return;
    uint64_t t = time_us_64();
    speed_ch_t *c = &g_spd[i];
    if (c->last_us != 0 && t - c->last_us < SPEED_DEBOUNCE_US) return;
    c->last_us = t;
    c->count += c->dir;
    c->edges++;
}

// ---------- DAC（MCP4922）----------
static uint16_t g_dac_mv[2] = {0xFFFF, 0xFFFF};  // 最初の hw_apply で必ず書く

static void dac_write(int ch, uint16_t mv) {
    const uint32_t full = (uint32_t)DAC_VREF_MV * DAC_GAIN;
    uint32_t code = ((uint32_t)mv * 4095u + full / 2) / full;
    if (code > 4095u) code = 4095u;
    // A/B | BUF=0 | GA（1 = 1 倍，0 = 2 倍）| SHDN=1（動作）| D11..D0
    uint16_t word = (uint16_t)((ch ? 0x8000u : 0) | (DAC_GAIN == 1 ? 0x2000u : 0) | 0x1000u | (code & 0x0FFFu));
    gpio_put(PIN_DAC_CS, 0);
    spi_write16_blocking(DAC_SPI, &word, 1);
    gpio_put(PIN_DAC_CS, 1);  // LDAC は GND なので CS を上げたときに出力が変わる
}

// ---------- サーボ（50 Hz，1 µs 刻み）----------
static uint g_servo_slice, g_servo_chan;

// ---------- 電動シリンダ（TB6643KQ．GP0 と GP9 は別々の PWM スライス）----------
static uint16_t g_cyl_top;  // PWM の 1 周期のカウント − 1

static void cyl_pin_init(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_wrap(&cfg, g_cyl_top);
    pwm_init(slice, &cfg, false);
    pwm_set_gpio_level(pin, 0);  // Low（停止）から始める
    pwm_set_enabled(slice, true);
}

// level: 0〜100 [%] の High の割合
static void cyl_pin_set(uint pin, uint8_t high_pct) {
    uint32_t lv = high_pct >= 100 ? (uint32_t)g_cyl_top + 1 : (uint32_t)(g_cyl_top + 1) * high_pct / 100;
    pwm_set_gpio_level(pin, (uint16_t)lv);
}

// ---------- ADC ----------
static uint32_t g_adc_filt[3];  // 生の値 × 16（簡単な IIR）
static bool g_adc_primed;

void hw_init(void) {
    // ドライバ入力を最初に OFF にする（リセット直後はプルダウンなので OFF のまま）
    for (size_t i = 0; i < sizeof(OUT_PINS) / sizeof(OUT_PINS[0]); i++) {
        gpio_init(OUT_PINS[i]);
        gpio_put(OUT_PINS[i], 0);
        gpio_set_dir(OUT_PINS[i], GPIO_OUT);
    }
    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);

    // DAC
    gpio_init(PIN_DAC_CS);
    gpio_put(PIN_DAC_CS, 1);
    gpio_set_dir(PIN_DAC_CS, GPIO_OUT);
    spi_init(DAC_SPI, DAC_SPI_HZ);
    spi_set_format(DAC_SPI, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(PIN_DAC_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_DAC_SDI, GPIO_FUNC_SPI);
    dac_write(0, 0);
    dac_write(1, 0);
    g_dac_mv[0] = g_dac_mv[1] = 0;

    // 入力．外付けの 4.7 kΩ でプルアップしているが，内蔵も入れておく
    // （基板をつないでいないときに「アラーム」と読めるように＝安全側）．
    for (int i = 0; i < M_COUNT; i++) {
        gpio_init(ALM_PINS[i]);
        gpio_set_dir(ALM_PINS[i], GPIO_IN);
        gpio_pull_up(ALM_PINS[i]);
        gpio_init(SPD_PINS[i]);
        gpio_set_dir(SPD_PINS[i], GPIO_IN);
        gpio_pull_up(SPD_PINS[i]);
        g_spd[i].dir = (i >= M_SHT_A) ? 1 : -1;  // 走行は CW/CCW OFF（CCW）から始まる
    }
    gpio_init(PIN_PZ_IN);
    gpio_set_dir(PIN_PZ_IN, GPIO_IN);
    gpio_pull_up(PIN_PZ_IN);

    // SPEED はオープンコレクタで ON = Low．立ち下がりで数える．
    gpio_set_irq_enabled_with_callback(SPD_PINS[0], GPIO_IRQ_EDGE_FALL, true, speed_irq);
    for (int i = 1; i < M_COUNT; i++) gpio_set_irq_enabled(SPD_PINS[i], GPIO_IRQ_EDGE_FALL, true);

    // サーボ: クロックを 1 MHz に分周，20000 カウントで 50 Hz
    gpio_set_function(PIN_SERVO, GPIO_FUNC_PWM);
    g_servo_slice = pwm_gpio_to_slice_num(PIN_SERVO);
    g_servo_chan = pwm_gpio_to_channel(PIN_SERVO);
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&cfg, 20000 - 1);
    pwm_init(g_servo_slice, &cfg, false);
#if SERVO_INVERT
    // U2-7（オープンドレイン）で反転するので，ここでも反転して二重に戻す
    pwm_set_output_polarity(g_servo_slice, g_servo_chan == PWM_CHAN_A, g_servo_chan == PWM_CHAN_B);
#endif
    pwm_set_chan_level(g_servo_slice, g_servo_chan, 0);
    pwm_set_enabled(g_servo_slice, true);

    // 電動シリンダ（20 kHz）
    g_cyl_top = (uint16_t)(clock_get_hz(clk_sys) / CYL_PWM_HZ - 1);
    cyl_pin_init(PIN_CYL_IN1);
    cyl_pin_init(PIN_CYL_IN2);

    // ADC
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_gpio_init(28);
}

void hw_apply(const ctl_out_t *o) {
    for (int ch = 0; ch < 2; ch++) {
        if (o->dac_mv[ch] != g_dac_mv[ch]) {
            dac_write(ch, o->dac_mv[ch]);
            g_dac_mv[ch] = o->dac_mv[ch];
        }
    }
    // SPEED の符号は今の CW/CCW に合わせる
    g_spd[M_DRV_L].dir = o->cw[0] ? 1 : -1;
    g_spd[M_DRV_R].dir = o->cw[1] ? 1 : -1;

    gpio_put(PIN_DRV_L_CW, o->cw[0]);
    gpio_put(PIN_DRV_R_CW, o->cw[1]);
    gpio_put(PIN_DRV_L_RUN, o->run[0]);
    gpio_put(PIN_DRV_R_RUN, o->run[1]);
    gpio_put(PIN_DRV_L_START, o->start[0]);
    gpio_put(PIN_DRV_R_START, o->start[1]);
#if USE_SHOOTER
    gpio_put(PIN_SHT_START, o->sht_start);
#else
    gpio_put(PIN_SHT_START, o->int_vr);  // 空いているシューターの START を，走行 2 台の INT.VR/EXT に使う
#endif
    gpio_put(PIN_ALM_RESET, o->alarm_reset);
    // 伸ばす: IN1 = H，IN2 = L（駆動）と H（ブレーキ）を交互．縮めるはその逆．両方 true はブレーキ
    if (o->cyl_in1 && !o->cyl_in2) {
        cyl_pin_set(PIN_CYL_IN1, 100);
        cyl_pin_set(PIN_CYL_IN2, (uint8_t)(100 - o->cyl_duty));
    } else if (!o->cyl_in1 && o->cyl_in2) {
        cyl_pin_set(PIN_CYL_IN2, 100);
        cyl_pin_set(PIN_CYL_IN1, (uint8_t)(100 - o->cyl_duty));
    } else {
        cyl_pin_set(PIN_CYL_IN1, o->cyl_in1 ? 100 : 0);
        cyl_pin_set(PIN_CYL_IN2, o->cyl_in2 ? 100 : 0);
    }
    pwm_set_chan_level(g_servo_slice, g_servo_chan, o->servo_us);
}

static uint16_t adc_to_mv(uint32_t filt16, uint32_t num, uint32_t den) {
    uint32_t mv = (filt16 * ADC_VREF_MV / 16u / 4095u) * num / den;
    return mv > 0xFFFF ? 0xFFFF : (uint16_t)mv;
}

void hw_read(ctl_in_t *in) {
    for (int i = 0; i < M_COUNT; i++) in->alarm[i] = gpio_get(ALM_PINS[i]);  // 正常 = Low
#if !USE_SHOOTER
    in->alarm[M_SHT_A] = in->alarm[M_SHT_B] = false;  // つないでいないので開放（プルアップで High）になる．読まない
#endif
    in->pz = !gpio_get(PIN_PZ_IN);  // 検出 = Low（PZ-M11 の動作モードによる）

    uint64_t now = time_us_64();
    for (int i = 0; i < M_COUNT; i++) {
        uint64_t last;  // 64 bit の読みが割り込みで割れないように止めて読む
        uint32_t irq = save_and_disable_interrupts();
        last = g_spd[i].last_us;
        restore_interrupts(irq);
        uint64_t idle = (last == 0) ? UINT32_MAX : (now - last) / 1000u;
        in->idle_ms[i] = idle > UINT32_MAX ? UINT32_MAX : (uint32_t)idle;
    }

    for (uint ch = 0; ch < 3; ch++) {
        adc_select_input(ch);
        uint32_t raw = adc_read();
        if (!g_adc_primed) {
            g_adc_filt[ch] = raw * 16u;
        } else {
            g_adc_filt[ch] = g_adc_filt[ch] - g_adc_filt[ch] / 8u + raw * 2u;  // 時定数 約 8 ms（1 kHz で呼ぶとき）
        }
    }
    g_adc_primed = true;
    in->v_sw_mv = adc_to_mv(g_adc_filt[ADC_CH_VDRV_SW], DIV_DRV_NUM, DIV_DRV_DEN);
    in->v_bat_mv = adc_to_mv(g_adc_filt[ADC_CH_VDRV_BAT], DIV_DRV_NUM, DIV_DRV_DEN);
}

uint16_t hw_vctrl_mv(void) { return adc_to_mv(g_adc_filt[ADC_CH_VCTRL], DIV_CTRL_NUM, DIV_CTRL_DEN); }

void hw_speed(int32_t count[4], int16_t rpm[4]) {
    // 前回呼んだときからのエッジ数とその間の時間で回転数を出す（パルスの周期から．低速でも分解能が落ちにくい）
    static uint32_t prev_edges[M_COUNT];
    static uint64_t prev_last_us[M_COUNT];
    static int32_t prev_rpm[M_COUNT];
    uint64_t now = time_us_64();
    for (int i = 0; i < M_COUNT; i++) {
        uint32_t irq = save_and_disable_interrupts();
        int32_t c = g_spd[i].count;
        uint32_t e = g_spd[i].edges;
        uint64_t last = g_spd[i].last_us;
        int8_t dir = g_spd[i].dir;
        restore_interrupts(irq);

        int32_t r = prev_rpm[i];
        if (last == 0 || now - last > 100000u) {
            r = 0;  // 100 ms パルスが無い = 止まっている
        } else if (e != prev_edges[i] && prev_last_us[i] != 0 && last > prev_last_us[i]) {
            // rpm = エッジ数 / 30 / 時間[min] = エッジ数 × 2,000,000 / 時間[µs]
            r = (int32_t)((uint64_t)(e - prev_edges[i]) * 60000000u / SPEED_PULSES_PER_REV / (last - prev_last_us[i]));
        } else {
            // 新しいエッジが無い: 最後のエッジからの時間より速いことはない
            int32_t bound = (int32_t)(60000000u / SPEED_PULSES_PER_REV / (now - last + 1));
            if (r > bound) r = bound;
        }
        if (r < 0) r = -r;
        prev_rpm[i] = r;
        prev_edges[i] = e;
        if (e != 0) prev_last_us[i] = last;
        count[i] = c;
        rpm[i] = (int16_t)(dir * (r > 32767 ? 32767 : r));
    }
}

void hw_led(bool on) { gpio_put(PIN_LED, on); }
