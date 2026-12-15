#include "bridge_logic.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define STATUS_PERIOD_US 20000u
#define HEARTBEAT_TIMEOUT_US 500000u
#define DEFAULT_MATCH_TOTAL_MS 100000u

#define FLAG_POWER_ON 0x01
#define FLAG_CORD_INSERTED 0x02
#define FLAG_MATCH_TIMER 0x04

enum { EV_CORD_PULLED = 1, EV_CORD_INSERTED, EV_POWER_CUT, EV_POWER_RESTORED,
       EV_I2C_FAULT, EV_MATCH_PUMPS_OFF };

/* ------------------------------------------------------------ little endian -- */

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p) { return rd16(p) | ((uint32_t)rd16(p + 2) << 16); }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, (uint16_t)v); wr16(p + 2, (uint16_t)(v >> 16)); }
static void wr64(uint8_t *p, uint64_t v) { wr32(p, (uint32_t)v); wr32(p + 4, (uint32_t)(v >> 32)); }

/* ---------------------------------------------------------------- sending -- */

static void tx(bridge_t *b, uint8_t type, const uint8_t *payload, size_t len)
{
    uint8_t frame[PROTO_ENCODE_BUF(96)];
    size_t n = proto_encode(type, b->tx_seq++, payload, len, frame);
    if (n)
        b->hal->send(frame, n);
}

static void tx_log(bridge_t *b, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void tx_log(bridge_t *b, const char *fmt, ...)
{
    char text[64];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    if (n > 0)
        tx(b, MSG_LOG, (const uint8_t *)text, (size_t)(n < (int)sizeof text ? n : (int)sizeof text - 1));
}

static void tx_event(bridge_t *b, uint8_t kind, uint16_t value)
{
    uint8_t p[11];
    wr64(p, b->hal->now_us());
    p[8] = kind;
    wr16(p + 9, value);
    tx(b, MSG_EVENT, p, sizeof p);
}

static void tx_ack(bridge_t *b, uint8_t seq, bool ok)
{
    uint8_t p[2] = { seq, ok };
    tx(b, MSG_ACK, p, sizeof p);
}

/* Refusal: ACK ok=0, then a LOG with the reason. */
static void refuse(bridge_t *b, uint8_t seq, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void refuse(bridge_t *b, uint8_t seq, const char *fmt, ...)
{
    char text[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    tx_ack(b, seq, false);
    tx_log(b, "%s", text);
}

static void tx_status(bridge_t *b)
{
    uint8_t p[19];
    wr64(p, b->hal->now_us());
    p[8] = (uint8_t)((b->power_on ? FLAG_POWER_ON : 0) | (b->cord_inserted ? FLAG_CORD_INSERTED : 0)
                     | (b->match_running ? FLAG_MATCH_TIMER : 0));
    wr16(p + 9, b->pump_mask);
    wr16(p + 11, b->pwm_on_mask);
    wr16(p + 13, b->hal->i2c_errors());
    wr32(p + 15, b->configured ? b->config_hash : 0);
    tx(b, MSG_STATUS, p, sizeof p);
}

/* ---------------------------------------------------------------- outputs -- */

static void pumps_off(bridge_t *b)
{
    for (uint8_t i = 0; i < BRIDGE_MAX_IDS; i++)
        if (b->pump_mask & (1u << i))
            b->hal->set_pump_pin(b->cfg.pump_port[i], b->cfg.pump_pin[i], false);
    b->pump_mask = 0;
}

static void pwm_off(bridge_t *b)
{
    for (uint8_t i = 0; i < BRIDGE_MAX_IDS; i++)
        if (b->pwm_on_mask & (1u << i))
            b->hal->set_pwm_us(i, 0);
    b->pwm_on_mask = 0;
}

/* ---------------------------------------------------------------- commands -- */

/* CONFIG payload: n x (id,port,pin) | m x (ch,min u16,max u16) | cord_pin, level,
 * debounce u16, match_total u32. Returns an error text or NULL. */
static const char *parse_config(const uint8_t *p, size_t len, bridge_config_t *c)
{
    memset(c, 0, sizeof *c);
    if (len < 1)
        return "config: too short";
    size_t n = p[0], pos = 1;
    if (pos + 3 * n + 1 > len)
        return "config: too short";
    for (size_t i = 0; i < n; i++, pos += 3) {
        if (p[pos] >= BRIDGE_MAX_IDS || p[pos + 1] > 1 || p[pos + 2] > 7)
            return "config: bad pump entry";
        c->pump_present |= (uint16_t)(1u << p[pos]);
        c->pump_port[p[pos]] = p[pos + 1];
        c->pump_pin[p[pos]] = p[pos + 2];
    }
    size_t m = p[pos++];
    if (pos + 5 * m + 8 != len)
        return "config: length mismatch";
    for (size_t i = 0; i < m; i++, pos += 5) {
        if (p[pos] >= BRIDGE_MAX_IDS)
            return "config: bad pwm channel";
        c->pwm_present |= (uint16_t)(1u << p[pos]);
        c->pwm_min[p[pos]] = rd16(p + pos + 1);
        c->pwm_max[p[pos]] = rd16(p + pos + 3);
    }
    c->cord_pin = p[pos];
    c->cord_pulled_level = p[pos + 1];
    c->cord_debounce_ms = rd16(p + pos + 2);
    c->match_total_ms = rd32(p + pos + 4);
    return NULL;
}

static void on_config(bridge_t *b, uint8_t seq, const uint8_t *p, size_t len)
{
    bridge_config_t c;
    const char *err = parse_config(p, len, &c);
    if (err) {
        refuse(b, seq, "%s", err);
        return;
    }
    pumps_off(b);
    pwm_off(b);
    b->cfg = c;
    b->configured = true;
    b->config_hash = proto_crc32(p, len);
    b->hal->cord_init(c.cord_pin);
    b->cord_candidate = b->hal->read_cord(c.cord_pin);
    b->cord_inserted = b->cord_candidate != (c.cord_pulled_level != 0);
    tx_ack(b, seq, true);
}

static void on_pump(bridge_t *b, uint8_t seq, const uint8_t *p)
{
    uint8_t id = p[0];
    bool on = p[1] != 0;
    if (id >= BRIDGE_MAX_IDS || !(b->cfg.pump_present & (1u << id))) {
        refuse(b, seq, "pump %d: unknown id", id);
        return;
    }
    if (on && !b->power_on) {
        refuse(b, seq, "pump %d: no power", id);
        return;
    }
    b->hal->set_pump_pin(b->cfg.pump_port[id], b->cfg.pump_pin[id], on);
    b->pump_mask = (uint16_t)(on ? b->pump_mask | (1u << id) : b->pump_mask & ~(1u << id));
    tx_ack(b, seq, true);
}

static void on_pwm(bridge_t *b, uint8_t seq, const uint8_t *p)
{
    uint8_t ch = p[0];
    uint16_t us = rd16(p + 1);
    if (ch >= BRIDGE_MAX_IDS || !(b->cfg.pwm_present & (1u << ch))) {
        refuse(b, seq, "pwm %d: unknown channel", ch);
        return;
    }
    if (us != 0) {
        if (!b->power_on) {
            refuse(b, seq, "pwm %d: no power", ch);
            return;
        }
        if (us < b->cfg.pwm_min[ch] || us > b->cfg.pwm_max[ch]) {
            refuse(b, seq, "pwm %d: pulse %d out of range", ch, us);
            return;
        }
    }
    b->hal->set_pwm_us(ch, us);
    b->pwm_on_mask = (uint16_t)(us ? b->pwm_on_mask | (1u << ch) : b->pwm_on_mask & ~(1u << ch));
    tx_ack(b, seq, true);
}

static void match_start(bridge_t *b, uint32_t remaining_ms)
{
    b->match_running = true;
    b->match_deadline_us = b->hal->now_us() + (uint64_t)remaining_ms * 1000u;
}

static uint32_t match_total_ms(const bridge_t *b)
{
    return b->configured ? b->cfg.match_total_ms : DEFAULT_MATCH_TOTAL_MS;
}

static void on_packet(bridge_t *b, const proto_packet_t *pkt)
{
    const uint8_t *p = pkt->payload;
    switch (pkt->type) {
    case MSG_CONFIG:
        on_config(b, pkt->seq, p, pkt->len);
        break;
    case MSG_PUMP:
        if (pkt->len == 2)
            on_pump(b, pkt->seq, p);
        break;
    case MSG_PWM:
        if (pkt->len == 3)
            on_pwm(b, pkt->seq, p);
        break;
    case MSG_HEARTBEAT:
        if (b->link_lost)
            tx_log(b, "host heartbeat back");
        b->link_lost = false;
        b->last_heartbeat_us = b->hal->now_us();
        break;
    case MSG_MATCH_START:
        if (pkt->len == 4) {
            uint32_t total = match_total_ms(b), elapsed = rd32(p);
            match_start(b, elapsed < total ? total - elapsed : 0);
        }
        break;
    case MSG_MATCH_RESET:
        b->match_running = false;
        break;
    case MSG_STATUS: case MSG_EVENT: case MSG_POSE: case MSG_ACK: case MSG_LOG:
        refuse(b, pkt->seq, "unexpected packet type 0x%x", pkt->type);
        break;
    default:
        break; /* unknown type: dropped */
    }
}

/* ------------------------------------------------------------------- public -- */

void bridge_init(bridge_t *b, const bridge_hal_t *hal)
{
    memset(b, 0, sizeof *b);
    b->hal = hal;
    proto_rx_init(&b->rx);
    b->cord_inserted = true;
    b->power_on = hal->read_power();
    b->last_heartbeat_us = hal->now_us();
    b->next_status_us = b->last_heartbeat_us;
    b->last_i2c_errors = hal->i2c_errors();
}

void bridge_rx(bridge_t *b, const uint8_t *data, size_t n)
{
    proto_packet_t pkt;
    for (size_t i = 0; i < n; i++)
        if (proto_rx_byte(&b->rx, data[i], &pkt))
            on_packet(b, &pkt);
}

static void poll_power(bridge_t *b)
{
    bool on = b->hal->read_power();
    if (on == b->power_on)
        return;
    b->power_on = on;
    if (!on) { /* hardware already cut the power: just reach a clean state */
        pumps_off(b);
        pwm_off(b);
    }
    tx_event(b, on ? EV_POWER_RESTORED : EV_POWER_CUT, 0);
}

static void poll_cord(bridge_t *b, uint64_t now)
{
    if (!b->configured)
        return;
    bool raw = b->hal->read_cord(b->cfg.cord_pin);
    bool pulled_level = b->cfg.cord_pulled_level != 0;
    bool stable_raw = b->cord_inserted ? !pulled_level : pulled_level;
    if (raw == stable_raw) {
        b->cord_candidate = raw;
        return;
    }
    if (raw != b->cord_candidate) {
        b->cord_candidate = raw;
        b->cord_candidate_us = now;
    } else if (now - b->cord_candidate_us >= (uint64_t)b->cfg.cord_debounce_ms * 1000u) {
        b->cord_inserted = !b->cord_inserted;
        if (b->cord_inserted) {
            b->match_running = false;
            tx_event(b, EV_CORD_INSERTED, 0);
        } else {
            if (!b->match_running) /* fallback timer: the host's MATCH_START wins */
                match_start(b, match_total_ms(b));
            tx_event(b, EV_CORD_PULLED, 0);
        }
    }
}

void bridge_poll(bridge_t *b)
{
    uint64_t now = b->hal->now_us();
    poll_power(b);
    poll_cord(b, now);

    if (b->match_running && now >= b->match_deadline_us) {
        b->match_running = false;
        tx_event(b, EV_MATCH_PUMPS_OFF, b->pump_mask);
        pumps_off(b); /* once; later PUMP ON commands are accepted normally */
    }
    if (!b->link_lost && now - b->last_heartbeat_us > HEARTBEAT_TIMEOUT_US) {
        b->link_lost = true; /* outputs are simply held */
        tx_log(b, "host heartbeat lost, holding outputs");
    }
    uint16_t errs = b->hal->i2c_errors();
    if (errs != b->last_i2c_errors) {
        b->last_i2c_errors = errs;
        tx_event(b, EV_I2C_FAULT, errs);
    }
    if (now >= b->next_status_us) {
        b->next_status_us = now + STATUS_PERIOD_US;
        tx_status(b);
    }
}
