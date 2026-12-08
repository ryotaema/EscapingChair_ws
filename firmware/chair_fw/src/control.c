#include "control.h"

#include <string.h>

static inline uint32_t since(uint32_t now, uint32_t t) { return now - t; }  // 一周しても正しい

void ctl_init(ctl_t *c, uint32_t now_ms) {
    memset(c, 0, sizeof(*c));
    c->timeout = true;    // 最初の CMD_DRIVE までは通信断と同じ扱い
    c->wait_zero = true;  // 起動直後も 0 の指令が来るまで動かない
    for (int i = 0; i < 2; i++) {
        c->m[i].cw = false;  // GPIO の初期値（Low = CW/CCW 入力 OFF = CCW）に合わせる
        c->m[i].t_start_off = now_ms - CTL_SWITCH_GAP_MS;
        c->m[i].t_cw = now_ms - CTL_SWITCH_GAP_MS;
    }
    c->t_int_vr = now_ms - CTL_SWITCH_GAP_MS;
    c->t_sht_off = now_ms - CTL_SWITCH_GAP_MS;
    c->cyl_t_stop = now_ms - CTL_CYL_BRAKE_MS;  // 起動直後はブレーキにしない
    for (int i = 0; i < M_COUNT; i++) c->last_idle_ms[i] = 0;
}

static int16_t clamp_mv(int16_t v) {
    if (v > CTL_MV_MAX) return CTL_MV_MAX;
    if (v < -CTL_MV_MAX) return -CTL_MV_MAX;
    return v;
}

void ctl_on_drive(ctl_t *c, uint32_t now_ms, uint8_t seq, int16_t l_mv, int16_t r_mv, uint8_t flags) {
    c->have_cmd = true;
    c->t_last_cmd = now_ms;
    c->ack_seq = seq;
    c->timeout = false;
    c->cmd_mv[0] = clamp_mv(l_mv);
    c->cmd_mv[1] = clamp_mv(r_mv);
    c->brake = (flags & DRIVE_FLAG_BRAKE) != 0;
    if (c->wait_zero && l_mv == 0 && r_mv == 0 && !c->estop && c->rst_phase == 0) c->wait_zero = false;
}

void ctl_on_shoot(ctl_t *c, uint8_t mode) {
    if (mode <= SHOOT_BRAKE) c->shoot_mode = mode;
}

void ctl_on_servo(ctl_t *c, uint16_t pulse_us) {
    if (pulse_us == 0) {
        c->servo_us = 0;
    } else if (pulse_us < CTL_SERVO_MIN_US) {
        c->servo_us = CTL_SERVO_MIN_US;
    } else if (pulse_us > CTL_SERVO_MAX_US) {
        c->servo_us = CTL_SERVO_MAX_US;
    } else {
        c->servo_us = pulse_us;
    }
}

void ctl_on_cyl(ctl_t *c, uint8_t action, uint16_t ms, uint8_t duty) {
    if (action > CYL_RETRACT) return;
    c->cyl_want = action;
    c->cyl_ms = ms;
    c->cyl_duty = (duty == 0 || duty > 100) ? 100 : duty;
    c->cyl_restart = true;
}

// 電動シリンダ: 向きを変えるときは一度止める．時間が来たら止める．止めた直後はブレーキ
static void step_cyl(ctl_t *c, uint32_t now, bool hold, ctl_out_t *out) {
    if (hold) c->cyl_want = CYL_STOP;
    if (c->cyl_dir != CYL_STOP) {
        bool done = c->cyl_ms != 0 && !c->cyl_restart && (int32_t)(now - c->cyl_t_end) >= 0;
        if (c->cyl_want != c->cyl_dir || done) {
            c->cyl_dir = CYL_STOP;
            c->cyl_t_stop = now;
            if (done) c->cyl_want = CYL_STOP;
        } else if (c->cyl_restart) {
            c->cyl_t_end = now + c->cyl_ms;  // 同じ向きの指令が来たら時間を測り直す
            c->cyl_restart = false;
        }
    }
    if (c->cyl_dir == CYL_STOP && c->cyl_want != CYL_STOP && since(now, c->cyl_t_stop) >= CTL_CYL_GAP_MS) {
        c->cyl_dir = c->cyl_want;
        c->cyl_t_end = now + c->cyl_ms;
        c->cyl_restart = false;
    }
    if (c->cyl_dir == CYL_EXTEND) {
        out->cyl_in1 = true;
        out->cyl_duty = c->cyl_duty;
    } else if (c->cyl_dir == CYL_RETRACT) {
        out->cyl_in2 = true;
        out->cyl_duty = c->cyl_duty;
    } else if (since(now, c->cyl_t_stop) < CTL_CYL_BRAKE_MS) {
        out->cyl_in1 = out->cyl_in2 = true;  // ブレーキ（ショート）
    }
}

bool ctl_on_alarm_reset(ctl_t *c, uint32_t now_ms) {
    if (c->rst_phase != 0) return false;
    for (int i = 0; i < M_COUNT; i++) {
        if (c->last_idle_ms[i] < CTL_RESET_STOP_MS) return false;
    }
    c->rst_phase = 1;
    c->t_rst = now_ms;
    c->wait_zero = true;
    return true;
}

// START の ON/OFF（OFF → ON は前回の OFF から間隔を空ける）
static bool set_start(bool *start, uint32_t *t_off, bool want, uint32_t now) {
    if (*start && !want) {
        *start = false;
        *t_off = now;
    } else if (!*start && want && since(now, *t_off) >= CTL_SWITCH_GAP_MS) {
        *start = true;
    }
    return *start;
}

static void step_drive(ctl_t *c, int i, const ctl_in_t *in, bool hold, ctl_out_t *out) {
    ctl_motor_t *m = &c->m[i];
    const uint32_t now = in->now_ms;
    const int alarm_i = (i == 0) ? M_DRV_L : M_DRV_R;
    const bool brake = c->brake && !c->timeout;
    int16_t want = (hold || brake || in->alarm[alarm_i]) ? 0 : c->cmd_mv[i];

    if (want == 0) {
        set_start(&m->start, &m->t_start_off, false, now);
        m->dir_changing = false;
    } else {
        bool want_cw = want > 0;
        if (want_cw != m->cw) {
            // 1. 減速停止 → 2. 止まるのを待つ → 3. 向きを変える
            set_start(&m->start, &m->t_start_off, false, now);
            m->dir_changing = true;
            if (in->idle_ms[alarm_i] >= CTL_DIR_STOP_MS && since(now, m->t_start_off) >= CTL_SWITCH_GAP_MS) {
                m->cw = want_cw;
                m->t_cw = now;
            }
        }
        if (want_cw == m->cw && since(now, m->t_cw) >= CTL_SWITCH_GAP_MS) {
            // 4. 運転（INT.VR/EXT が ON のまま，または切り替えた直後には始めない）
            const bool was = m->start;
            const bool ok = was || (!c->int_vr && since(now, c->t_int_vr) >= CTL_SWITCH_GAP_MS);
            if (ok && set_start(&m->start, &m->t_start_off, true, now)) m->dir_changing = false;
            if (m->start && !was) m->t_start_on = now;
        }
    }
    out->start[i] = m->start;
    out->run[i] = !brake;
    out->cw[i] = m->cw;
    out->dac_mv[i] = (want != 0 && (want > 0) == m->cw) ? (uint16_t)(want > 0 ? want : -want) : 0;
}

void ctl_step(ctl_t *c, const ctl_in_t *in, ctl_out_t *out) {
    const uint32_t now = in->now_ms;
    memset(out, 0, sizeof(*out));
    memcpy(c->last_idle_ms, in->idle_ms, sizeof(c->last_idle_ms));

    // 通信断
    if (!c->have_cmd || since(now, c->t_last_cmd) > CTL_CMD_TIMEOUT_MS) {
        if (!c->timeout) {
            c->timeout = true;
            c->brake = false;  // 通信断は減速停止
        }
        c->wait_zero = true;
        c->shoot_mode = SHOOT_STOP;
    }

    // 電源
    c->estop = in->v_bat_mv >= CTL_ESTOP_BAT_MIN_MV && in->v_sw_mv < CTL_ESTOP_SW_MAX_MV;
    c->drive_power = in->v_sw_mv >= CTL_POWER_ON_MV;
    if (c->estop) {
        c->wait_zero = true;
        c->shoot_mode = SHOOT_STOP;
    }
    c->pz = in->pz;
    c->alarm_bits = 0;
    for (int i = 0; i < M_COUNT; i++) {
        if (in->alarm[i]) c->alarm_bits |= (uint8_t)(1u << i);
    }

    // アラーム解除の手順: START OFF → 10 ms → RESET ON → 20 ms → OFF → 10 ms
    bool resetting = c->rst_phase != 0;
    if (c->rst_phase == 1 && since(now, c->t_rst) >= CTL_SWITCH_GAP_MS) {
        c->rst_phase = 2;
        c->t_rst = now;
    } else if (c->rst_phase == 2 && since(now, c->t_rst) >= CTL_RESET_PULSE_MS) {
        c->rst_phase = 3;
        c->t_rst = now;
    } else if (c->rst_phase == 3 && since(now, c->t_rst) >= CTL_SWITCH_GAP_MS) {
        c->rst_phase = 0;
    }
    out->alarm_reset = c->rst_phase == 2;
    if (resetting) c->shoot_mode = SHOOT_STOP;

    const bool hold = c->timeout || c->wait_zero || c->estop || resetting;
    step_drive(c, 0, in, hold, out);
    step_drive(c, 1, in, hold, out);
    // 左右とも DAC で出せる上限を超える指令で，左右とも運転しているときだけつまみの速さにする（片方だけ速くしない）
    // START などと同時に切り替えず 10 ms 以上空ける（BLH の取扱説明書）．止めるときは START / RUN を先に切る（停止を遅らせない）
    const bool both = out->start[0] && out->start[1];
    const bool fast = both && out->dac_mv[0] > CTL_INT_VR_MV && out->dac_mv[1] > CTL_INT_VR_MV;
    bool gap = since(now, c->t_int_vr) >= CTL_SWITCH_GAP_MS;
    for (int i = 0; i < 2; i++) {
        const ctl_motor_t *m = &c->m[i];
        gap = gap && since(now, m->start ? m->t_start_on : m->t_start_off) >= CTL_SWITCH_GAP_MS;
    }
    if (fast != c->int_vr && gap) {
        c->int_vr = fast;
        c->t_int_vr = now;
    }
    out->int_vr = c->int_vr;

    // シューター（2 台共通．どちらかがアラームなら両方止める）
    uint8_t mode = c->shoot_mode;
    if ((hold || in->alarm[M_SHT_A] || in->alarm[M_SHT_B]) && mode == SHOOT_RUN) mode = SHOOT_STOP;
    out->sht_start = set_start(&c->sht_start, &c->t_sht_off, mode == SHOOT_RUN, now);

    out->servo_us = c->servo_us;
    step_cyl(c, now, c->timeout || c->estop, out);
}

uint8_t ctl_state_bits(const ctl_t *c) {
    uint8_t s = 0;
    if (c->estop) s |= ST_ESTOP;
    if (c->drive_power) s |= ST_DRIVE_POWER;
    if (c->timeout) s |= ST_CMD_TIMEOUT;
    if (c->wait_zero) s |= ST_WAIT_ZERO;
    if (c->m[0].dir_changing || c->m[1].dir_changing) s |= ST_DIR_CHANGING;
    if (c->pz) s |= ST_PZ;
    if (c->rst_phase != 0) s |= ST_ALARM_RESETTING;
    if (c->cyl_dir != CYL_STOP) s |= ST_CYL_MOVING;
    return s;
}
