#include "proto.h"

#include <string.h>

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out) {
    size_t code_i = 0, o = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (in[i] == 0) {
            out[code_i] = code;
            code_i = o++;
            code = 1;
        } else {
            out[o++] = in[i];
            if (++code == 0xFF) {
                out[code_i] = code;
                code_i = o++;
                code = 1;
            }
        }
    }
    out[code_i] = code;
    return o;
}

size_t cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_cap) {
    size_t i = 0, o = 0;
    while (i < len) {
        uint8_t code = in[i++];
        if (code == 0) return 0;
        for (uint8_t k = 1; k < code; k++) {
            if (i >= len || in[i] == 0 || o >= out_cap) return 0;
            out[o++] = in[i++];
        }
        if (code != 0xFF && i < len) {
            if (o >= out_cap) return 0;
            out[o++] = 0;
        }
    }
    return o;
}

size_t proto_build(uint8_t type, uint8_t seq, const uint8_t *payload, size_t plen, uint8_t *out) {
    uint8_t raw[PROTO_MAX_RAW];
    if (plen + 4 > PROTO_MAX_RAW) return 0;
    raw[0] = type;
    raw[1] = seq;
    if (plen) memcpy(raw + 2, payload, plen);
    put_u16(raw + 2 + plen, crc16_ccitt(raw, plen + 2));
    size_t n = cobs_encode(raw, plen + 4, out);
    out[n++] = 0;
    return n;
}

void proto_rx_init(proto_rx_t *rx) {
    rx->n = 0;
    rx->overflow = false;
}

proto_result_t proto_rx_feed(proto_rx_t *rx, uint8_t byte, proto_msg_t *msg) {
    if (byte != 0) {
        if (rx->n < sizeof(rx->buf)) {
            rx->buf[rx->n++] = byte;
        } else {
            rx->overflow = true;
        }
        return PROTO_NONE;
    }
    // 区切り
    size_t n = rx->n;
    bool overflow = rx->overflow;
    proto_rx_init(rx);
    if (n == 0) return PROTO_NONE;  // 連続した 0x00 は無視
    if (overflow) return PROTO_ERR;
    uint8_t raw[PROTO_MAX_RAW];
    size_t len = cobs_decode(rx->buf, n, raw, sizeof(raw));
    if (len < 4) return PROTO_ERR;
    if (crc16_ccitt(raw, len - 2) != get_u16(raw + len - 2)) return PROTO_ERR;
    msg->type = raw[0];
    msg->seq = raw[1];
    msg->len = len - 4;
    memcpy(msg->payload, raw + 2, msg->len);
    return PROTO_OK;
}
