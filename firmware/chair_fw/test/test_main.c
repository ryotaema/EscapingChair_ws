// PC 上で proto.c と control.c を試す．`make -C test` で実行．
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/control.h"
#include "../src/proto.h"

static int fails = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #cond); \
            fails++;                                                   \
        }                                                              \
    } while (0)

// ---------- proto ----------
static void test_crc(void) {
    CHECK(crc16_ccitt((const uint8_t *)"123456789", 9) == 0x29B1);  // CRC-16/CCITT-FALSE の検査値
}

static void test_cobs_roundtrip(void) {
    uint8_t in[300], enc[320], dec[300];
    for (int trial = 0; trial < 2000; trial++) {
        size_t len = (size_t)(rand() % 300);
        for (size_t i = 0; i < len; i++) in[i] = (rand() % 4 == 0) ? 0 : (uint8_t)rand();
        size_t n = cobs_encode(in, len, enc);
        for (size_t i = 0; i < n; i++) CHECK(enc[i] != 0);
        size_t m = cobs_decode(enc, n, dec, sizeof(dec));
        if (len > 0) CHECK(m == len);
        CHECK(memcmp(in, dec, len) == 0);
    }
}

static void test_frame(void) {
    uint8_t payload[5] = {0x10, 0x00, 0xF0, 0xFF, 0x01};  // l=16, r=-16, BRAKE
    uint8_t frame[PROTO_MAX_ENCODED];
    size_t n = proto_build(MSG_CMD_DRIVE, 7, payload, 5, frame);
    CHECK(n > 0 && frame[n - 1] == 0);

    proto_rx_t rx;
    proto_rx_init(&rx);
    proto_msg_t msg;
    // 途中から受信してもゴミのあとの 0x00 で同期する
    uint8_t junk[] = {0x55, 0x12, 0x00};
    int errs = 0, oks = 0;
    for (size_t i = 0; i < sizeof(junk); i++) {
        proto_result_t r = proto_rx_feed(&rx, junk[i], &msg);
        errs += r == PROTO_ERR;
    }
    for (size_t i = 0; i < n; i++) {
        proto_result_t r = proto_rx_feed(&rx, frame[i], &msg);
        oks += r == PROTO_OK;
        errs += r == PROTO_ERR;
    }
    CHECK(errs == 1 && oks == 1);
    CHECK(msg.type == MSG_CMD_DRIVE && msg.seq == 7 && msg.len == 5);
    CHECK(memcmp(msg.payload, payload, 5) == 0);

    // 1 ビット壊すと CRC で落ちる
    frame[3] ^= 0x04;
    oks = errs = 0;
    for (size_t i = 0; i < n; i++) {
        proto_result_t r = proto_rx_feed(&rx, frame[i], &msg);
        oks += r == PROTO_OK;
        errs += r == PROTO_ERR;
    }
    CHECK(oks == 0 && errs == 1);

    // 長すぎるフレームは捨てる
    for (int i = 0; i < 200; i++) proto_rx_feed(&rx, 0x11, &msg);
    CHECK(proto_rx_feed(&rx, 0, &msg) == PROTO_ERR);
}

// ---------- control ----------
// 簡単なモーターのモデル: START が ON なら回る．OFF にしてから DECEL_MS で止まる．
#define DECEL_MS 50
typedef struct {
    ctl_t c;
    ctl_in_t in;
    ctl_out_t out;
    int spin_left[2];  // あと何 ms 回るか
} sim_t;

static void sim_init(sim_t *s) {
    memset(s, 0, sizeof(*s));
    s->in.now_ms = 1000;
    for (int i = 0; i < M_COUNT; i++) s->in.idle_ms[i] = 10000;
    s->in.v_bat_mv = 24000;
    s->in.v_sw_mv = 24000;
    ctl_init(&s->c, s->in.now_ms);
}

static void sim_run(sim_t *s, int ms) {
    for (int k = 0; k < ms; k++) {
        s->in.now_ms++;
        for (int i = 0; i < 2; i++) {
            if (s->out.start[i] && s->out.run[i]) {
                s->spin_left[i] = DECEL_MS;
            } else if (!s->out.run[i]) {
                s->spin_left[i] = 0;
            } else if (s->spin_left[i] > 0) {
                s->spin_left[i]--;
            }
            if (s->spin_left[i] > 0) {
                s->in.idle_ms[i] = 0;
            } else if (s->in.idle_ms[i] < 100000) {
                s->in.idle_ms[i]++;
            }
        }
        ctl_step(&s->c, &s->in, &s->out);
    }
}

static void drive(sim_t *s, int16_t l, int16_t r, uint8_t flags) {
    static uint8_t seq;
    ctl_on_drive(&s->c, s->in.now_ms, seq++, l, r, flags);
}

static void test_wait_zero(void) {
    sim_t s;
    sim_init(&s);
    sim_run(&s, 5);
    CHECK(ctl_state_bits(&s.c) & ST_CMD_TIMEOUT);
    // 起動直後は 0 以外の指令は無視
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 20);
    CHECK(!s.out.start[0] && !s.out.start[1]);
    CHECK(ctl_state_bits(&s.c) & ST_WAIT_ZERO);
    // 0 を受けたら動ける
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    CHECK(!(ctl_state_bits(&s.c) & (ST_WAIT_ZERO | ST_CMD_TIMEOUT)));
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 30);
    CHECK(s.out.start[0] && s.out.start[1]);
    CHECK(s.out.cw[0] && s.out.dac_mv[0] == 1000);
    CHECK(s.out.run[0]);
}

static void test_timeout(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    for (int k = 0; k < 10; k++) {
        drive(&s, 2000, -2000, 0);
        sim_run(&s, 20);
    }
    CHECK(s.out.start[0] && s.out.start[1]);
    CHECK(s.out.cw[0] && !s.out.cw[1]);
    // 指令が止まる → 200 ms を過ぎたら減速停止（RUN は ON のまま）
    sim_run(&s, 175);  // 最後の指令から 195 ms
    CHECK(s.out.start[0]);
    sim_run(&s, 10);
    CHECK(!s.out.start[0] && !s.out.start[1]);
    CHECK(s.out.run[0] && s.out.run[1]);
    CHECK(ctl_state_bits(&s.c) & ST_CMD_TIMEOUT);
    // 古い指令が戻ってきても動かない
    drive(&s, 2000, -2000, 0);
    sim_run(&s, 30);
    CHECK(!s.out.start[0]);
    drive(&s, 0, 0, 0);
    drive(&s, 2000, -2000, 0);
    sim_run(&s, 30);
    CHECK(s.out.start[0]);
}

static void test_reverse(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    drive(&s, 1500, 0, 0);
    sim_run(&s, 20);
    CHECK(s.out.start[0] && s.out.cw[0]);
    // 逆向きの指令 → まず START OFF．回っている間は CW のまま
    // → 止まって（SPEED が 100 ms 来ない）から向きを変え，10 ms 後に START ON
    uint32_t t0 = s.in.now_ms;
    int t_cw = -1, t_start = -1;
    bool changing_seen = false;
    for (int k = 0; k < 400; k++) {
        if (k % 20 == 0) drive(&s, -1500, 0, 0);
        sim_run(&s, 1);
        if (k == 0) CHECK(!s.out.start[0] && s.out.cw[0] && s.out.dac_mv[0] == 0);
        changing_seen |= (ctl_state_bits(&s.c) & ST_DIR_CHANGING) != 0;
        if (t_cw < 0 && !s.out.cw[0]) t_cw = (int)(s.in.now_ms - t0);
        if (t_start < 0 && s.out.start[0]) t_start = (int)(s.in.now_ms - t0);
    }
    CHECK(changing_seen);
    CHECK(t_cw >= DECEL_MS + CTL_DIR_STOP_MS && t_cw <= DECEL_MS + CTL_DIR_STOP_MS + 2);
    CHECK(t_start >= t_cw + CTL_SWITCH_GAP_MS && t_start <= t_cw + CTL_SWITCH_GAP_MS + 1);
    CHECK(s.out.dac_mv[0] == 1500);
    CHECK(!(ctl_state_bits(&s.c) & ST_DIR_CHANGING));
    // 待っている間に元の向きに戻れば，止まるのを待たずに再開
    drive(&s, 1500, 0, 0);
    sim_run(&s, 1);
    CHECK(!s.out.start[0]);
    drive(&s, -1500, 0, 0);
    sim_run(&s, 15);
    CHECK(s.out.start[0] && !s.out.cw[0]);
}

// 1 ms ずつ進め，INT.VR/EXT と START の切り替えが 10 ms 以上空いているか見る
static void run_gap(sim_t *s, int ms) {
    for (int k = 0; k < ms; k++) {
        static uint32_t t_start, t_int;
        ctl_out_t p = s->out;
        sim_run(s, 1);
        bool ds = p.start[0] != s->out.start[0] || p.start[1] != s->out.start[1];
        bool di = p.int_vr != s->out.int_vr;
        if (ds) CHECK(!di && s->in.now_ms - t_int >= CTL_SWITCH_GAP_MS);
        if (di) CHECK(!ds && s->in.now_ms - t_start >= CTL_SWITCH_GAP_MS);
        if (ds) t_start = s->in.now_ms;
        if (di) t_int = s->in.now_ms;
    }
}

static void go_fast(sim_t *s) {
    drive(s, 0, 0, 0);
    run_gap(s, 30);
    for (int k = 0; k < 4; k++) {
        drive(s, 4000, -4000, 0);
        run_gap(s, 100);
    }
    CHECK(s->out.start[0] && s->out.start[1] && s->out.int_vr);
}

static void test_int_vr(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    run_gap(&s, 1);
    drive(&s, 3300, 3300, 0);
    run_gap(&s, 100);
    CHECK(s.out.start[0] && s.out.start[1] && !s.out.int_vr);
    drive(&s, 4000, 3300, 0);  // 片方だけでは切り替えない
    run_gap(&s, 100);
    CHECK(!s.out.int_vr);

    go_fast(&s);  // 指令を 0 にする
    drive(&s, 0, 0, 0);
    run_gap(&s, 1);
    CHECK(!s.out.start[0] && !s.out.start[1]);
    run_gap(&s, 15);
    CHECK(!s.out.int_vr);

    go_fast(&s);  // すぐ出し直しても START と重ならない
    drive(&s, 0, 0, 0);
    run_gap(&s, 1);
    drive(&s, 1000, -1000, 0);
    run_gap(&s, 60);
    CHECK(s.out.start[0] && s.out.start[1] && !s.out.int_vr);

    go_fast(&s);  // 速さだけ下げる
    drive(&s, 3000, -3000, 0);
    run_gap(&s, 15);
    CHECK(s.out.start[0] && !s.out.int_vr);

    go_fast(&s);  // 片方だけ止まってから，その片方を出し直す
    s.in.alarm[M_DRV_L] = true;
    run_gap(&s, 1);
    CHECK(!s.out.start[0]);
    s.in.alarm[M_DRV_L] = false;
    run_gap(&s, 60);

    go_fast(&s);  // 瞬時停止
    drive(&s, 4000, -4000, DRIVE_FLAG_BRAKE);
    run_gap(&s, 1);
    CHECK(!s.out.run[0] && !s.out.run[1] && !s.out.start[0]);
    run_gap(&s, 15);
    CHECK(!s.out.int_vr);

    go_fast(&s);  // 非常停止
    s.in.v_sw_mv = 0;
    run_gap(&s, 1);
    CHECK(!s.out.start[0] && !s.out.start[1]);
    run_gap(&s, 15);
    CHECK(!s.out.int_vr);
    s.in.v_sw_mv = 24000;
    run_gap(&s, 1);

    go_fast(&s);  // 通信断
    run_gap(&s, 250);
    CHECK(!s.out.start[0] && !s.out.start[1] && !s.out.int_vr);
}

static void test_brake_and_clamp(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    drive(&s, 9000, -9000, 0);
    sim_run(&s, 20);
    CHECK(s.out.dac_mv[0] == CTL_MV_MAX && s.out.dac_mv[1] == CTL_MV_MAX);
    drive(&s, 9000, -9000, DRIVE_FLAG_BRAKE);
    sim_run(&s, 1);
    CHECK(!s.out.run[0] && !s.out.run[1] && !s.out.start[0]);
}

static void test_alarm_and_reset(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 20);
    CHECK(s.out.start[0] && s.out.start[1]);
    s.in.alarm[M_DRV_L] = true;
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 1);
    CHECK(!s.out.start[0] && s.out.start[1]);
    // 回っている間は受け付けない
    CHECK(!ctl_on_alarm_reset(&s.c, s.in.now_ms));
    for (int k = 0; k < 15; k++) {  // 止まるまで（減速 ＋ 200 ms）
        drive(&s, 0, 0, 0);
        sim_run(&s, 20);
    }
    CHECK(ctl_on_alarm_reset(&s.c, s.in.now_ms));
    int on_ms = 0;
    for (int k = 0; k < 60; k++) {
        drive(&s, 1000, 1000, 0);  // 解除中の指令は効かない
        sim_run(&s, 1);
        on_ms += s.out.alarm_reset;
        CHECK(!s.out.start[0] && !s.out.start[1]);
    }
    CHECK(on_ms == CTL_RESET_PULSE_MS);
    s.in.alarm[M_DRV_L] = false;
    // 解除後は 0 の指令が要る
    CHECK(ctl_state_bits(&s.c) & ST_WAIT_ZERO);
    drive(&s, 0, 0, 0);
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 20);
    CHECK(s.out.start[0] && s.out.start[1]);
}

static void test_estop(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    ctl_on_shoot(&s.c, SHOOT_RUN);
    sim_run(&s, 1);
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 20);
    CHECK(s.out.start[0] && s.out.sht_start);
    CHECK(ctl_state_bits(&s.c) & ST_DRIVE_POWER);
    s.in.v_sw_mv = 0;  // 遮断スイッチ
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 1);
    CHECK(!s.out.start[0] && !s.out.sht_start);
    CHECK(ctl_state_bits(&s.c) & ST_ESTOP);
    // 電源が戻っても 0 の指令が来るまで動かない．シューターも指令し直しが要る
    s.in.v_sw_mv = 24000;
    drive(&s, 1000, 1000, 0);
    sim_run(&s, 20);
    CHECK(!s.out.start[0] && !s.out.sht_start);
    drive(&s, 0, 0, 0);
    ctl_on_shoot(&s.c, SHOOT_RUN);
    sim_run(&s, 20);
    CHECK(s.out.sht_start);
    // 電圧が読めていない（分圧をつないでいない）ときは非常停止にしない
    s.in.v_sw_mv = 0;
    s.in.v_bat_mv = 0;
    sim_run(&s, 1);
    CHECK(!(ctl_state_bits(&s.c) & ST_ESTOP));
}

static void test_shooter(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    ctl_on_shoot(&s.c, SHOOT_RUN);
    sim_run(&s, 15);
    CHECK(s.out.sht_start);
    ctl_on_shoot(&s.c, SHOOT_BRAKE);  // RUN/BRAKE が無いので減速停止と同じ
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    CHECK(!s.out.sht_start);
    // 止めてすぐ運転にしても 10 ms 空ける
    ctl_on_shoot(&s.c, SHOOT_RUN);
    sim_run(&s, 5);
    CHECK(!s.out.sht_start);
    sim_run(&s, 10);
    CHECK(s.out.sht_start);
    // 片方のアラームで両方止める
    s.in.alarm[M_SHT_B] = true;
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    CHECK(!s.out.sht_start);
}

static void test_servo(void) {
    sim_t s;
    sim_init(&s);
    ctl_on_servo(&s.c, 100);
    sim_run(&s, 1);
    CHECK(s.out.servo_us == CTL_SERVO_MIN_US);
    ctl_on_servo(&s.c, 1500);
    sim_run(&s, 300);  // 通信断でも位置は保つ
    CHECK(s.out.servo_us == 1500);
    ctl_on_servo(&s.c, 0);
    sim_run(&s, 1);
    CHECK(s.out.servo_us == 0);
}

#define CYL_FWD(s) ((s).out.cyl_in1 && !(s).out.cyl_in2)
#define CYL_BACK(s) (!(s).out.cyl_in1 && (s).out.cyl_in2)
#define CYL_BRAKE(s) ((s).out.cyl_in1 && (s).out.cyl_in2)
#define CYL_OFF(s) (!(s).out.cyl_in1 && !(s).out.cyl_in2)
static void test_cyl(void) {
    sim_t s;
    sim_init(&s);
    sim_run(&s, 1);
    CHECK(CYL_OFF(s));  // 起動直後はブレーキにもしない
    drive(&s, 0, 0, 0);
    // 250 ms だけ伸ばす → ブレーキ → 停止
    ctl_on_cyl(&s.c, CYL_EXTEND, 250, 100);
    sim_run(&s, 1);
    CHECK(CYL_FWD(s) && (ctl_state_bits(&s.c) & ST_CYL_MOVING));
    for (int k = 0; k < 4; k++) { drive(&s, 0, 0, 0); sim_run(&s, 60); }   // 240 ms
    CHECK(CYL_FWD(s));
    drive(&s, 0, 0, 0);
    sim_run(&s, 15);
    CHECK(CYL_BRAKE(s) && !(ctl_state_bits(&s.c) & ST_CYL_MOVING));
    for (int k = 0; k < 6; k++) { drive(&s, 0, 0, 0); sim_run(&s, 60); }
    CHECK(CYL_OFF(s));
    // 時間 0 = 次の指令まで．向きを変えるときは 100 ms 止める
    ctl_on_cyl(&s.c, CYL_RETRACT, 0, 100);
    sim_run(&s, 1);
    CHECK(CYL_BACK(s));
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 100);
    sim_run(&s, 1);
    CHECK(CYL_BRAKE(s));
    sim_run(&s, 50);
    CHECK(CYL_BRAKE(s));
    drive(&s, 0, 0, 0);
    sim_run(&s, 60);
    CHECK(CYL_FWD(s));
    // 同じ向きの指令で時間を測り直す
    ctl_on_cyl(&s.c, CYL_EXTEND, 100, 100);
    for (int k = 0; k < 3; k++) { drive(&s, 0, 0, 0); sim_run(&s, 30); }
    ctl_on_cyl(&s.c, CYL_EXTEND, 100, 100);
    for (int k = 0; k < 3; k++) { drive(&s, 0, 0, 0); sim_run(&s, 30); }
    CHECK(CYL_FWD(s));
    drive(&s, 0, 0, 0);
    sim_run(&s, 20);
    CHECK(CYL_BRAKE(s));
    // 止める指令
    ctl_on_cyl(&s.c, CYL_RETRACT, 0, 100);
    drive(&s, 0, 0, 0);
    sim_run(&s, 120);
    CHECK(CYL_BACK(s));
    ctl_on_cyl(&s.c, CYL_STOP, 0, 100);
    sim_run(&s, 1);
    CHECK(CYL_BRAKE(s));
    // 通信断で止まり，通信が戻っても次の指令までは止まったまま
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 100);
    drive(&s, 0, 0, 0);
    sim_run(&s, 120);
    CHECK(CYL_FWD(s));
    sim_run(&s, 300);
    CHECK(!CYL_FWD(s) && !CYL_BACK(s));
    drive(&s, 0, 0, 0);
    sim_run(&s, 200);
    CHECK(CYL_OFF(s));
    // 非常停止でも止まる
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 100);
    drive(&s, 0, 0, 0);
    sim_run(&s, 120);
    CHECK(CYL_FWD(s));
    s.in.v_sw_mv = 0;
    drive(&s, 0, 0, 0);
    sim_run(&s, 1);
    CHECK(CYL_BRAKE(s));
}

static void test_cyl_duty(void) {
    sim_t s;
    sim_init(&s);
    drive(&s, 0, 0, 0);
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 40);
    sim_run(&s, 1);
    CHECK(s.out.cyl_in1 && !s.out.cyl_in2 && s.out.cyl_duty == 40);
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 0);    // 0 は 100 と同じ
    sim_run(&s, 1);
    CHECK(s.out.cyl_duty == 100);
    ctl_on_cyl(&s.c, CYL_EXTEND, 0, 250);  // 100 を超えたら 100
    sim_run(&s, 1);
    CHECK(s.out.cyl_duty == 100);
    ctl_on_cyl(&s.c, CYL_STOP, 0, 50);
    sim_run(&s, 1);
    CHECK(s.out.cyl_in1 && s.out.cyl_in2);  // ブレーキ
}

static void test_wraparound(void) {
    // ms の時計が一周しても動く（49.7 日）
    sim_t s;
    memset(&s, 0, sizeof(s));
    s.in.now_ms = 0xFFFFFF00u;
    for (int i = 0; i < M_COUNT; i++) s.in.idle_ms[i] = 10000;
    s.in.v_bat_mv = s.in.v_sw_mv = 24000;
    ctl_init(&s.c, s.in.now_ms);
    for (int k = 0; k < 30; k++) {
        drive(&s, k == 0 ? 0 : 800, k == 0 ? 0 : 800, 0);
        sim_run(&s, 20);
    }
    CHECK(s.out.start[0] && !(ctl_state_bits(&s.c) & ST_CMD_TIMEOUT));
}

int main(void) {
    test_crc();
    test_cobs_roundtrip();
    test_frame();
    test_wait_zero();
    test_timeout();
    test_reverse();
    test_int_vr();
    test_brake_and_clamp();
    test_alarm_and_reset();
    test_estop();
    test_shooter();
    test_servo();
    test_cyl();
    test_cyl_duty();
    test_wraparound();
    if (fails) {
        printf("FAILED: %d\n", fails);
        return 1;
    }
    printf("all tests passed\n");
    return 0;
}
