// EscapingChair 下位マイコン（Raspberry Pi Pico）
// 仕様: protocol.md，ピン: board.h
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "control.h"
#include "hardware/watchdog.h"
#include "hw.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "proto.h"
#include "tusb.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

#define WDT_MS 100         // メインループが止まったらリセット → GPIO はプルダウン → 全入力 OFF
#define STATUS_PERIOD_MS 20  // 50 Hz

static ctl_t g_ctl;
static ctl_in_t g_in;
static ctl_out_t g_out;
static proto_rx_t g_rx;
static uint8_t g_tx_seq;
static uint8_t g_rx_errors;
static uint32_t g_tx_drops;

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }

// 送れないとき（PC が読んでいない）は捨てる．待つとウォッチドッグに引っかかる．
static void send(uint8_t type, const uint8_t *payload, size_t len) {
    uint8_t frame[PROTO_MAX_ENCODED];
    size_t n = proto_build(type, g_tx_seq, payload, len, frame);
    if (n == 0) return;
    if (!tud_cdc_connected() || tud_cdc_write_available() < n) {
        g_tx_drops++;
        return;
    }
    g_tx_seq++;
    stdio_usb.out_chars((const char *)frame, (int)n);
}

static void send_log(uint8_t level, const char *text) {
    uint8_t p[1 + 48];
    size_t n = strlen(text);
    if (n > 48) n = 48;
    p[0] = level;
    memcpy(p + 1, text, n);
    send(MSG_LOG, p, 1 + n);
}

static void send_info(void) {
    uint8_t p[1 + 16];
    memset(p, 0, sizeof(p));
    p[0] = PROTO_VERSION;
    strncpy((char *)p + 1, FW_VERSION, 16);
    send(MSG_INFO, p, sizeof(p));
}

static void send_status(uint32_t t) {
    uint8_t p[STATUS_PAYLOAD_LEN];
    int32_t count[4];
    int16_t rpm[4];
    hw_speed(count, rpm);
    put_u32(p + 0, t);
    p[4] = g_ctl.ack_seq;
    p[5] = ctl_state_bits(&g_ctl);
    p[6] = g_ctl.alarm_bits;
    p[7] = g_rx_errors;
    for (int i = 0; i < 4; i++) put_u32(p + 8 + 4 * i, (uint32_t)count[i]);
    for (int i = 0; i < 4; i++) put_u16(p + 24 + 2 * i, (uint16_t)rpm[i]);
    put_u16(p + 32, g_in.v_sw_mv);
    put_u16(p + 34, g_in.v_bat_mv);
    put_u16(p + 36, hw_vctrl_mv());
    send(MSG_STATUS, p, sizeof(p));
}

static void rx_error(void) {
    if (g_rx_errors < 255) g_rx_errors++;
}

static void handle(const proto_msg_t *m, uint32_t t) {
    switch (m->type) {
        case MSG_CMD_DRIVE:
            if (m->len != 5) break;
            ctl_on_drive(&g_ctl, t, m->seq, (int16_t)get_u16(m->payload), (int16_t)get_u16(m->payload + 2),
                         m->payload[4]);
            return;
        case MSG_CMD_SHOOT:
            if (m->len != 1) break;
#if USE_SHOOTER
            ctl_on_shoot(&g_ctl, m->payload[0]);
#endif
            return;
        case MSG_CMD_SERVO:
            if (m->len != 2) break;
            ctl_on_servo(&g_ctl, get_u16(m->payload));
            return;
        case MSG_CMD_CYL:
            if (m->len != 3 && m->len != 4) break;  // 3 バイト（速さなし）も受け付ける
            ctl_on_cyl(&g_ctl, m->payload[0], get_u16(m->payload + 1), m->len == 4 ? m->payload[3] : 100);
            return;
        case MSG_CMD_ALARM_RESET:
            if (m->len != 0) break;
            if (!ctl_on_alarm_reset(&g_ctl, t)) send_log(2, "alarm reset rejected: motor moving or busy");
            return;
        case MSG_GET_INFO:
            if (m->len != 0) break;
            send_info();
            return;
        default:
            break;
    }
    rx_error();  // 知らない type・長さ違い
}

static void poll_rx(uint32_t t) {
    uint8_t buf[64];
    for (int k = 0; k < 4; k++) {  // 1 周で読みすぎない
        int n = stdio_usb.in_chars((char *)buf, sizeof(buf));
        if (n <= 0) return;
        for (int i = 0; i < n; i++) {
            proto_msg_t msg;
            proto_result_t r = proto_rx_feed(&g_rx, buf[i], &msg);
            if (r == PROTO_OK) {
                handle(&msg, t);
            } else if (r == PROTO_ERR) {
                rx_error();
            }
        }
    }
}

int main(void) {
    hw_init();  // まずドライバ入力を OFF に
    bool wdt_reboot = watchdog_caused_reboot();
    stdio_usb_init();
    proto_rx_init(&g_rx);
    uint32_t t = now_ms();
    ctl_init(&g_ctl, t);
    memset(&g_in, 0, sizeof(g_in));

    watchdog_enable(WDT_MS, true);  // デバッガで止めている間は止まる

    uint32_t last_tick = t, last_status = t;
    bool was_connected = false;
    while (true) {
        watchdog_update();
        t = now_ms();
        poll_rx(t);

        if (t != last_tick) {  // 1 kHz
            last_tick = t;
            g_in.now_ms = t;
            hw_read(&g_in);
            ctl_step(&g_ctl, &g_in, &g_out);
            hw_apply(&g_out);
        }

        bool connected = tud_cdc_connected();
        if (connected && !was_connected) {
            send_info();
            if (wdt_reboot) send_log(3, "rebooted by watchdog");
        }
        was_connected = connected;

        if (t - last_status >= STATUS_PERIOD_MS) {
            last_status += STATUS_PERIOD_MS;
            if (t - last_status >= STATUS_PERIOD_MS) last_status = t;  // 遅れたら追いつこうとしない
            send_status(t);
        }

        // LED: 通常は点灯，通信断・0 待ちは 0.5 秒ごとに点滅，アラームは速く点滅
        uint8_t st = ctl_state_bits(&g_ctl);
        bool led;
        if (g_ctl.alarm_bits) {
            led = (t / 100) & 1;
        } else if (st & (ST_CMD_TIMEOUT | ST_WAIT_ZERO)) {
            led = (t / 500) & 1;
        } else {
            led = true;
        }
        hw_led(led);
    }
}
