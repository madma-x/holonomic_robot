#include "protocol.h"

#include <string.h>

size_t proto_cobs_encode(const uint8_t *in, size_t n, uint8_t *out)
{
    size_t code_idx = 0, o = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0) {
            out[code_idx] = code;
            code_idx = o++;
            code = 1;
        } else {
            out[o++] = in[i];
            if (++code == 0xFF) {
                out[code_idx] = code;
                code_idx = o++;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    return o;
}

int proto_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap)
{
    size_t i = 0, o = 0;
    while (i < n) {
        uint8_t code = in[i];
        if (code == 0 || i + code > n)
            return -1;
        if (o + code - 1 + 1 > cap)
            return -1;
        memcpy(out + o, in + i + 1, code - 1);
        o += code - 1;
        i += code;
        if (code < 0xFF && i < n)
            out[o++] = 0;
    }
    return (int)o;
}

uint16_t proto_crc16(const uint8_t *data, size_t n, uint16_t crc)
{
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

uint32_t proto_crc32(const uint8_t *data, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

size_t proto_encode(uint8_t type, uint8_t seq, const uint8_t *payload, size_t len,
                    uint8_t *out)
{
    uint8_t pkt[PROTO_MAX_PAYLOAD + 4];
    if (len > PROTO_MAX_PAYLOAD)
        return 0;
    pkt[0] = type;
    pkt[1] = seq;
    if (len)
        memcpy(pkt + 2, payload, len);
    uint16_t crc = proto_crc16(pkt, len + 2, 0xFFFF);
    pkt[len + 2] = (uint8_t)crc;
    pkt[len + 3] = (uint8_t)(crc >> 8);
    size_t n = proto_cobs_encode(pkt, len + 4, out);
    out[n] = 0;
    return n + 1;
}

void proto_rx_init(proto_rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
}

bool proto_rx_byte(proto_rx_t *rx, uint8_t byte, proto_packet_t *out)
{
    if (byte != 0) {
        if (rx->n < PROTO_MAX_FRAME)
            rx->raw[rx->n++] = byte;
        else
            rx->overflow = true;
        return false;
    }
    size_t n = rx->n;
    bool overflow = rx->overflow;
    rx->n = 0;
    rx->overflow = false;
    if (n == 0 && !overflow)
        return false; /* empty frame: delimiter after resync */
    int len = overflow ? -1 : proto_cobs_decode(rx->raw, n, rx->dec, sizeof rx->dec);
    if (len >= 4) {
        uint16_t crc = (uint16_t)(rx->dec[len - 2] | (rx->dec[len - 1] << 8));
        if (proto_crc16(rx->dec, (size_t)len - 2, 0xFFFF) == crc) {
            out->type = rx->dec[0];
            out->seq = rx->dec[1];
            out->payload = rx->dec + 2;
            out->len = (size_t)len - 4;
            rx->frames++;
            return true;
        }
    }
    rx->bad_frames++;
    return false;
}
