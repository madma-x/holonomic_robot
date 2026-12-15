/* Firmware state machine (pure C behind a small HAL, see PROTOCOL.md). */
#ifndef BRIDGE_LOGIC_H
#define BRIDGE_LOGIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

#define BRIDGE_MAX_IDS 16 /* pump ids and PWM channels are 0..15 (16-bit masks) */

/* Hardware access. Every function must be non-blocking. */
typedef struct {
    void (*set_pump_pin)(uint8_t port, uint8_t pin, bool on); /* MCP23017 GPIOA/B pin */
    void (*set_pwm_us)(uint8_t channel, uint16_t pulse_us);   /* PCA9685; 0 = full off */
    bool (*read_power)(void);                                 /* actuator power is on */
    void (*cord_init)(uint8_t gpio);                          /* input with pull-up */
    bool (*read_cord)(uint8_t gpio);                          /* raw pin level */
    uint64_t (*now_us)(void);
    void (*send)(const uint8_t *data, size_t n);              /* raw bytes to the host */
    uint16_t (*i2c_errors)(void);                             /* running error counter */
} bridge_hal_t;

typedef struct {
    uint8_t pump_port[BRIDGE_MAX_IDS], pump_pin[BRIDGE_MAX_IDS];
    uint16_t pump_present, pwm_present;
    uint16_t pwm_min[BRIDGE_MAX_IDS], pwm_max[BRIDGE_MAX_IDS];
    uint8_t cord_pin, cord_pulled_level;
    uint16_t cord_debounce_ms;
    uint32_t match_total_ms;
} bridge_config_t;

typedef struct {
    const bridge_hal_t *hal;
    proto_rx_t rx;
    uint8_t tx_seq;

    bridge_config_t cfg;
    bool configured;
    uint32_t config_hash;

    uint16_t pump_mask, pwm_on_mask;

    bool power_on;
    bool link_lost;
    uint64_t last_heartbeat_us, next_status_us;
    uint16_t last_i2c_errors;

    bool cord_inserted;          /* debounced state */
    bool cord_candidate;         /* raw level being debounced */
    uint64_t cord_candidate_us;

    bool match_running;
    uint64_t match_deadline_us;
} bridge_t;

void bridge_init(bridge_t *b, const bridge_hal_t *hal);
/* Feed bytes received from the host. */
void bridge_rx(bridge_t *b, const uint8_t *data, size_t n);
/* Periodic work: call as often as possible (power, cord, timers, STATUS). */
void bridge_poll(bridge_t *b);

#endif
