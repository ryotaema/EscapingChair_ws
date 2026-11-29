// PC ⇔ Pico のフレーム（COBS ＋ CRC-16/CCITT-FALSE）．仕様は protocol.md．
// ハードに依存しない（PC 上のテストでもそのまま使う）．
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_VERSION 1
#define PROTO_MAX_RAW 64                                  // type ＋ seq ＋ payload ＋ crc の上限
#define PROTO_MAX_ENCODED (PROTO_MAX_RAW + PROTO_MAX_RAW / 254 + 2)  // COBS ＋ 区切りの 0x00

// PC → Pico
#define MSG_CMD_DRIVE 0x01
#define MSG_CMD_SHOOT 0x02
#define MSG_CMD_SERVO 0x03
#define MSG_CMD_ALARM_RESET 0x04
#define MSG_CMD_CYL 0x05
#define MSG_GET_INFO 0x10
// Pico → PC
#define MSG_STATUS 0x81
#define MSG_LOG 0x8F
#define MSG_INFO 0x90

#define STATUS_PAYLOAD_LEN 38

uint16_t crc16_ccitt(const uint8_t *data, size_t len);

// COBS．戻り値は書いたバイト数（区切りの 0x00 は含まない）．
size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out);
// 区切りを除いた 1 フレーム分を復号する．形が壊れていれば 0 を返す．
size_t cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_cap);

// フレームを作る．out は PROTO_MAX_ENCODED 以上．戻り値は区切りを含む長さ（失敗は 0）．
size_t proto_build(uint8_t type, uint8_t seq, const uint8_t *payload, size_t plen, uint8_t *out);

typedef struct {
    uint8_t type;
    uint8_t seq;
    uint8_t payload[PROTO_MAX_RAW];
    size_t len;
} proto_msg_t;

// 受信側．1 バイトずつ入れ，フレームが 1 つ揃ったら PROTO_OK を返す．
typedef enum { PROTO_NONE = 0, PROTO_OK, PROTO_ERR } proto_result_t;

typedef struct {
    uint8_t buf[PROTO_MAX_ENCODED];
    size_t n;
    bool overflow;
} proto_rx_t;

void proto_rx_init(proto_rx_t *rx);
proto_result_t proto_rx_feed(proto_rx_t *rx, uint8_t byte, proto_msg_t *msg);

// リトルエンディアンの読み書き
static inline void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void put_u32(uint8_t *p, uint32_t v) {
    put_u16(p, (uint16_t)v);
    put_u16(p + 2, (uint16_t)(v >> 16));
}
static inline uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
