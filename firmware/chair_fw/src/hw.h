// Pico のハード（GPIO，DAC，SPEED の計数，ADC，サーボ）
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "control.h"

// 最初に呼ぶ．ドライバ入力はすべて OFF，DAC は 0 V．
void hw_init(void);

// ctl の出力をピンに出す．DAC は値が変わったときだけ書く．
void hw_apply(const ctl_out_t *out);

// アラーム，SPEED，電圧，PZ を読む（now_ms を入れてから呼ぶ）．
void hw_read(ctl_in_t *in);

// STATUS 用．count は指令した方向の符号付き累積，rpm はモーター軸．
void hw_speed(int32_t count[4], int16_t rpm[4]);
uint16_t hw_vctrl_mv(void);

void hw_led(bool on);
