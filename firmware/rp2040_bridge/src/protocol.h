/* Wire protocol (see src/rp2040_bridge/PROTOCOL.md): COBS framing + CRC16.
 * Pure C, no pico headers: also built natively for the tests. */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_MAX_FRAME 1024    /* longest accepted frame (without delimiter) */
#define PROTO_MAX_PAYLOAD 512   /* longest payload proto_encode() accepts */
/* Buffer size that always fits proto_encode() output for `len` payload bytes. */
#define PROTO_ENCODE_BUF(len) ((len) + 4 + ((len) + 4) / 254 + 2)

/* Host -> RP2040 */
#define MSG_CONFIG      0x01
#define MSG_PUMP        0x02
#define MSG_PWM         0x03
#define MSG_HEARTBEAT   0x04
#define MSG_MATCH_START 0x05
#define MSG_MATCH_RESET 0x06
/* RP2040 -> host */
#define MSG_STATUS 0x81
#define MSG_EVENT  0x82
#define MSG_POSE   0x83
#define MSG_ACK    0x84
#define MSG_LOG    0x85

size_t proto_cobs_encode(const uint8_t *in, size_t n, uint8_t *out);
/* Returns the decoded length, or -1 on error. */
int proto_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);
/* CRC16-CCITT, poly 0x1021, no reflection, no final xor; start with crc = 0xFFFF. */
uint16_t proto_crc16(const uint8_t *data, size_t n, uint16_t crc);
/* Standard CRC-32 (zlib). */
uint32_t proto_crc32(const uint8_t *data, size_t n);

/* Builds COBS(type | seq | payload | crc16) + 0x00 into `out` (size >=
 * PROTO_ENCODE_BUF(len)); returns the frame length, 0 if the payload is too long. */
size_t proto_encode(uint8_t type, uint8_t seq, const uint8_t *payload, size_t len,
                    uint8_t *out);

typedef struct {
    uint8_t type, seq;
    const uint8_t *payload; /* points into the decoder, valid until the next byte */
    size_t len;
} proto_packet_t;

typedef struct {
    uint8_t raw[PROTO_MAX_FRAME];
    uint8_t dec[PROTO_MAX_FRAME];
    size_t n;
    bool overflow;
    uint32_t frames, bad_frames;
} proto_rx_t;

void proto_rx_init(proto_rx_t *rx);
/* Feed one byte; true when `out` holds a complete frame that passed COBS and CRC. */
bool proto_rx_byte(proto_rx_t *rx, uint8_t byte, proto_packet_t *out);

#endif
