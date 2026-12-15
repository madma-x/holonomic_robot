/* Native test: protocol.c + bridge_logic.c against a fake HAL. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bridge_logic.h"
#include "protocol.h"
#include "vectors.h"

static int failures, checks;
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

/* ------------------------------------------------------------------ fake HAL -- */

static struct {
    bool pump[2][8];
    uint16_t pwm[16];
    bool power;
    bool cord_level;
    uint64_t now;
    uint16_t i2c_errors;
} hw;
static uint8_t out_buf[1 << 20];
static size_t out_len;

static void f_pump(uint8_t port, uint8_t pin, bool on) { hw.pump[port][pin] = on; }
static void f_pwm(uint8_t ch, uint16_t us) { hw.pwm[ch] = us; }
static bool f_power(void) { return hw.power; }
static void f_cord_init(uint8_t gpio) { (void)gpio; }
static bool f_cord(uint8_t gpio) { (void)gpio; return hw.cord_level; }
static uint64_t f_now(void) { return hw.now; }
static uint16_t f_i2c(void) { return hw.i2c_errors; }
static void f_send(const uint8_t *d, size_t n)
{
    CHECK(out_len + n <= sizeof out_buf);
    memcpy(out_buf + out_len, d, n);
    out_len += n;
}
static const bridge_hal_t HAL = { f_pump, f_pwm, f_power, f_cord_init, f_cord, f_now, f_send, f_i2c };

/* ------------------------------------------------------------------- helpers -- */

static bridge_t b;
static uint8_t host_seq;

static void host_send(uint8_t type, const uint8_t *payload, size_t len)
{
    uint8_t frame[PROTO_ENCODE_BUF(PROTO_MAX_PAYLOAD)];
    size_t n = proto_encode(type, ++host_seq, payload, len, frame);
    bridge_rx(&b, frame, n);
}

static void advance(uint64_t us)
{
    uint64_t end = hw.now + us;
    while (hw.now < end) {
        hw.now += 10000;
        bridge_poll(&b);
    }
}

/* Count/inspect packets the firmware sent (parsed from out_buf). */
typedef struct { uint8_t type; uint8_t payload[128]; size_t len; } sent_t;
static size_t parse_out(sent_t *list, size_t max)
{
    proto_rx_t rx;
    proto_packet_t pkt;
    size_t n = 0;
    proto_rx_init(&rx);
    for (size_t i = 0; i < out_len; i++)
        if (proto_rx_byte(&rx, out_buf[i], &pkt) && n < max) {
            list[n].type = pkt.type;
            list[n].len = pkt.len < 128 ? pkt.len : 128;
            memcpy(list[n].payload, pkt.payload, list[n].len);
            n++;
        }
    CHECK(rx.bad_frames == 0);
    return n;
}

static size_t count_type(uint8_t type, uint8_t event_kind)
{
    static sent_t l[20000];
    size_t n = parse_out(l, 20000), c = 0;
    for (size_t i = 0; i < n; i++)
        if (l[i].type == type && (type != MSG_EVENT || l[i].payload[8] == event_kind))
            c++;
    return c;
}

/* Last packet of `type` (events: of kind), or NULL. */
static const sent_t *last_of(sent_t *l, size_t n, uint8_t type)
{
    for (size_t i = n; i-- > 0;)
        if (l[i].type == type)
            return &l[i];
    return NULL;
}

static bool last_ack_ok(void)
{
    static sent_t l[20000];
    const sent_t *a = last_of(l, parse_out(l, 20000), MSG_ACK);
    return a && a->payload[1];
}

static bool last_log_is(const char *text)
{
    static sent_t l[20000];
    const sent_t *a = last_of(l, parse_out(l, 20000), MSG_LOG);
    return a && a->len == strlen(text) && memcmp(a->payload, text, a->len) == 0;
}

static uint16_t status_u16(size_t off)
{
    static sent_t l[20000];
    const sent_t *s = last_of(l, parse_out(l, 20000), MSG_STATUS);
    return s ? (uint16_t)(s->payload[off] | (s->payload[off + 1] << 8)) : 0xFFFF;
}
#define ST_FLAGS_OFF 8
static uint8_t status_flags(void)
{
    static sent_t l[20000];
    const sent_t *s = last_of(l, parse_out(l, 20000), MSG_STATUS);
    return s ? s->payload[ST_FLAGS_OFF] : 0xFF;
}
static uint32_t status_hash(void)
{
    static sent_t l[20000];
    const sent_t *s = last_of(l, parse_out(l, 20000), MSG_STATUS);
    return s ? (uint32_t)(s->payload[15] | s->payload[16] << 8 | s->payload[17] << 16
                          | (uint32_t)s->payload[18] << 24) : 0;
}

static void setup(void)
{
    memset(&hw, 0, sizeof hw);
    hw.power = true;
    hw.now = 1000000;
    out_len = 0;
    host_seq = 0;
    bridge_init(&b, &HAL);
}

static void heartbeat(void) { host_send(MSG_HEARTBEAT, NULL, 0); }
static void send_config(void) { host_send(MSG_CONFIG, v_config_payload, sizeof v_config_payload); }
static void pump(uint8_t id, bool on) { uint8_t p[2] = { id, on }; host_send(MSG_PUMP, p, 2); }
static void pwm(uint8_t ch, uint16_t us) { uint8_t p[3] = { ch, (uint8_t)us, (uint8_t)(us >> 8) }; host_send(MSG_PWM, p, 3); }
static void match_start(uint32_t elapsed_ms)
{
    uint8_t p[4] = { (uint8_t)elapsed_ms, (uint8_t)(elapsed_ms >> 8),
                     (uint8_t)(elapsed_ms >> 16), (uint8_t)(elapsed_ms >> 24) };
    host_send(MSG_MATCH_START, p, 4);
}

/* --------------------------------------------------------------------- tests -- */

static void test_codec_vectors(void)
{
    for (size_t i = 0; i < sizeof VECTORS / sizeof VECTORS[0]; i++) {
        uint8_t frame[PROTO_ENCODE_BUF(PROTO_MAX_PAYLOAD)];
        size_t n = proto_encode(VECTORS[i].type, VECTORS[i].seq, VECTORS[i].payload,
                                VECTORS[i].plen, frame);
        CHECK(n == VECTORS[i].flen && memcmp(frame, VECTORS[i].frame, n) == 0);

        proto_rx_t rx;
        proto_packet_t pkt;
        bool got = false;
        proto_rx_init(&rx);
        for (size_t k = 0; k < VECTORS[i].flen; k++)
            got = proto_rx_byte(&rx, VECTORS[i].frame[k], &pkt);
        CHECK(got && pkt.type == VECTORS[i].type && pkt.seq == VECTORS[i].seq
              && pkt.len == VECTORS[i].plen
              && (pkt.len == 0 || memcmp(pkt.payload, VECTORS[i].payload, pkt.len) == 0));
        if (!got)
            printf("  vector %s failed\n", VECTORS[i].name);
    }
}

static void test_crc_cobs(void)
{
    CHECK(proto_crc16((const uint8_t *)"123456789", 9, 0xFFFF) == 0x29B1);
    CHECK(proto_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    uint8_t data[700], enc[800], dec[800];
    for (size_t n = 0; n <= 700; n += 37) {
        for (size_t i = 0; i < n; i++)
            data[i] = (uint8_t)((i * 7) % 5 == 0 ? 0 : i);
        size_t e = proto_cobs_encode(data, n, enc);
        CHECK(memchr(enc, 0, e) == NULL);
        int d = proto_cobs_decode(enc, e, dec, sizeof dec);
        CHECK(d == (int)n && memcmp(dec, data, n) == 0);
    }
    /* a corrupted frame is dropped and decoding resumes at the next delimiter */
    proto_rx_t rx;
    proto_packet_t pkt;
    proto_rx_init(&rx);
    uint8_t bad[sizeof v_pump_on_frame];
    memcpy(bad, v_pump_on_frame, sizeof bad);
    bad[2] ^= 0x10;
    bool got = false;
    for (size_t i = 0; i < sizeof bad; i++)
        got |= proto_rx_byte(&rx, bad[i], &pkt);
    CHECK(!got && rx.bad_frames == 1);
    for (size_t i = 0; i < sizeof v_pump_on_frame; i++)
        got = proto_rx_byte(&rx, v_pump_on_frame[i], &pkt);
    CHECK(got);
}

static void test_config_and_hash(void)
{
    setup();
    advance(30000);
    CHECK(status_hash() == 0);
    send_config();
    CHECK(last_ack_ok());
    advance(30000);
    CHECK(status_hash() == CONFIG_HASH);
}

static void test_pump_refusals_and_power(void)
{
    setup();
    send_config();
    pump(7, true);
    CHECK(!last_ack_ok() && last_log_is("pump 7: unknown id"));
    pump(1, true);
    pwm(0, 1500);
    CHECK(last_ack_ok() && hw.pump[0][0] && hw.pwm[0] == 1500);
    pwm(0, 100);
    CHECK(!last_ack_ok() && last_log_is("pwm 0: pulse 100 out of range"));
    advance(30000);
    CHECK(status_u16(9) == 0x2 && status_u16(11) == 0x1);

    hw.power = false;               /* safety button */
    advance(30000);
    CHECK(!hw.pump[0][0] && hw.pwm[0] == 0);
    CHECK(status_u16(9) == 0 && status_u16(11) == 0 && !(status_flags() & 1));
    CHECK(count_type(MSG_EVENT, 3) == 1);
    pump(1, true);
    CHECK(!last_ack_ok() && last_log_is("pump 1: no power"));
    pump(1, false);
    CHECK(last_ack_ok());           /* off is always accepted */
    hw.power = true;
    advance(30000);
    CHECK(count_type(MSG_EVENT, 4) == 1 && !hw.pump[0][0] && status_u16(9) == 0);
}

static void test_link_loss_holds_outputs(void)
{
    setup();
    send_config();
    pump(2, true);
    for (int i = 0; i < 20; i++) { heartbeat(); advance(100000); }
    CHECK(count_type(MSG_LOG, 0) == 0);
    advance(700000);                /* no heartbeat for > 0.5 s */
    CHECK(count_type(MSG_LOG, 0) == 1 && last_log_is("host heartbeat lost, holding outputs"));
    CHECK(hw.pump[0][1] && status_u16(9) == 0x4);
    advance(700000);
    CHECK(count_type(MSG_LOG, 0) == 1); /* logged once */
    heartbeat();
    CHECK(last_log_is("host heartbeat back"));
}

static void test_match_timer_from_host(void)
{
    setup();
    send_config();
    pump(1, true);
    match_start(97000);             /* 3 s left of 100 s */
    advance(30000);
    CHECK(status_flags() & 4);
    advance(2800000);
    CHECK(hw.pump[0][0]);
    advance(400000);
    CHECK(!hw.pump[0][0] && !(status_flags() & 4));
    CHECK(count_type(MSG_EVENT, 6) == 1);
    pump(1, true);                  /* no lock after the cut */
    CHECK(last_ack_ok() && hw.pump[0][0]);
    advance(2000000);
    CHECK(hw.pump[0][0] && count_type(MSG_EVENT, 6) == 1);
}

static void test_match_reset_and_replace(void)
{
    setup();
    send_config();
    pump(1, true);
    match_start(0);
    advance(30000);
    host_send(MSG_MATCH_RESET, NULL, 0);
    advance(30000);
    CHECK(!(status_flags() & 4));
    advance(101000000);
    CHECK(hw.pump[0][0] && count_type(MSG_EVENT, 6) == 0);
    match_start(0);                 /* restart, then replace by a later deadline */
    advance(50000000);
    match_start(10000);             /* 90 s left from now */
    advance(80000000);
    CHECK(hw.pump[0][0]);
    advance(11000000);
    CHECK(!hw.pump[0][0]);
}

static void test_cord_fallback_timer(void)
{
    setup();
    send_config();                  /* cord pulled level = 1, pin reads 0 = inserted */
    advance(30000);
    CHECK(status_flags() & 2);
    pump(1, true);
    hw.cord_level = true;           /* pulled */
    advance(30000);                 /* below the 50 ms debounce */
    CHECK(status_flags() & 2);
    advance(60000);
    CHECK(!(status_flags() & 2) && (status_flags() & 4) && count_type(MSG_EVENT, 1) == 1);
    match_start(50000);             /* host replaces the cord timer: 50 s left */
    advance(52000000);
    CHECK(!hw.pump[0][0]);
    hw.cord_level = false;
    advance(100000);
    CHECK(count_type(MSG_EVENT, 2) == 1 && (status_flags() & 2));
}

int main(void)
{
    test_codec_vectors();
    test_crc_cobs();
    test_config_and_hash();
    test_pump_refusals_and_power();
    test_link_loss_holds_outputs();
    test_match_timer_from_host();
    test_match_reset_and_replace();
    test_cord_fallback_timer();
    printf("%d checks, %d failures\n", checks, failures);
    return failures != 0;
}
