/* Real HAL on pico-sdk: I2C drivers, GPIO, USB CDC through stdio_usb. */
#include "hal_pico.h"

#include "board_config.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdio.h"
#include "pico/stdlib.h"

#define MCP_IODIR 0x00 /* + port */
#define MCP_OLAT  0x14 /* + port */
#define PCA_MODE1 0x00
#define PCA_LED0  0x06 /* ON_L; 4 registers per channel */
#define PCA_PRESCALE 0xFE
#define PCA_FULL_OFF 0x10

static uint8_t mcp_olat[2];
static uint16_t i2c_errors;

static bool i2c_write(uint8_t addr, const uint8_t *data, size_t n)
{
    int r = i2c_write_timeout_us(BOARD_I2C_INSTANCE, addr, data, n, false, BOARD_I2C_TIMEOUT_US);
    if (r != (int)n) {
        i2c_errors++;
        return false;
    }
    return true;
}

static void i2c_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    const uint8_t buf[2] = { reg, value };
    i2c_write(addr, buf, 2);
}

/* ------------------------------------------------------------------ outputs -- */

static void set_pump_pin(uint8_t port, uint8_t pin, bool on)
{
    if (on)
        mcp_olat[port] |= (uint8_t)(1u << pin);
    else
        mcp_olat[port] &= (uint8_t)~(1u << pin);
    i2c_reg(BOARD_MCP23017_ADDR, MCP_OLAT + port, mcp_olat[port]);
}

static void set_pwm_us(uint8_t channel, uint16_t pulse_us)
{
    uint8_t buf[5] = { (uint8_t)(PCA_LED0 + 4 * channel), 0, 0, 0, 0 };
    if (pulse_us == 0) {
        buf[4] = PCA_FULL_OFF;
    } else {
        uint32_t ticks = (uint32_t)pulse_us * 4096u / 20000u; /* 50 Hz frame */
        if (ticks > 4095)
            ticks = 4095;
        buf[3] = (uint8_t)ticks;
        buf[4] = (uint8_t)(ticks >> 8);
    }
    i2c_write(BOARD_PCA9685_ADDR, buf, sizeof buf); /* ON=0, OFF=ticks */
}

/* ------------------------------------------------------------------- inputs -- */

static bool read_power(void)
{
    return gpio_get(BOARD_POWER_SENSE_PIN) == BOARD_POWER_SENSE_ACTIVE_LEVEL;
}

static void cord_init(uint8_t gpio)
{
    gpio_init(gpio);
    gpio_set_dir(gpio, GPIO_IN);
    gpio_pull_up(gpio);
}

static bool read_cord(uint8_t gpio)
{
    return gpio_get(gpio);
}

/* ---------------------------------------------------------------------- misc -- */

static uint64_t now_us(void)
{
    return time_us_64();
}

static void send(const uint8_t *data, size_t n)
{
    stdio_put_string((const char *)data, (int)n, false, false); /* raw, no CRLF */
}

static uint16_t get_i2c_errors(void)
{
    return i2c_errors;
}

static const bridge_hal_t hal = {
    .set_pump_pin = set_pump_pin,
    .set_pwm_us = set_pwm_us,
    .read_power = read_power,
    .cord_init = cord_init,
    .read_cord = read_cord,
    .now_us = now_us,
    .send = send,
    .i2c_errors = get_i2c_errors,
};

const bridge_hal_t *hal_pico_init(void)
{
    i2c_init(BOARD_I2C_INSTANCE, BOARD_I2C_BAUD_HZ);
    gpio_set_function(BOARD_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(BOARD_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(BOARD_I2C_SDA_PIN);
    gpio_pull_up(BOARD_I2C_SCL_PIN);

    gpio_init(BOARD_POWER_SENSE_PIN);
    gpio_set_dir(BOARD_POWER_SENSE_PIN, GPIO_IN);
    gpio_pull_down(BOARD_POWER_SENSE_PIN);

    /* MCP23017: everything output, all low (the latch survives an RP2040 reset). */
    for (uint8_t port = 0; port < 2; port++) {
        i2c_reg(BOARD_MCP23017_ADDR, MCP_OLAT + port, 0);
        i2c_reg(BOARD_MCP23017_ADDR, MCP_IODIR + port, 0x00);
    }
    /* PCA9685: sleep, 50 Hz prescale (25 MHz / (4096 * 50) - 1 = 121), wake with
     * register auto-increment, then every channel full off. */
    i2c_reg(BOARD_PCA9685_ADDR, PCA_MODE1, 0x10);
    i2c_reg(BOARD_PCA9685_ADDR, PCA_PRESCALE, 121);
    i2c_reg(BOARD_PCA9685_ADDR, PCA_MODE1, 0x20);
    sleep_us(500);
    i2c_reg(BOARD_PCA9685_ADDR, PCA_MODE1, 0xA0);
    for (uint8_t ch = 0; ch < BRIDGE_MAX_IDS; ch++)
        set_pwm_us(ch, 0);
    i2c_errors = 0; /* boards without the chips yet start at 0 errors in STATUS */
    return &hal;
}
