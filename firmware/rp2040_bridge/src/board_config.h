/* Board pin assignments.
 * !!! ALL PINS BELOW ARE PLACEHOLDERS: set them to match the real wiring. !!! */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* I2C bus shared by the MCP23017 (pumps) and the PCA9685 (PWM servos). */
#define BOARD_I2C_INSTANCE   i2c0      /* PLACEHOLDER */
#define BOARD_I2C_SDA_PIN    4         /* PLACEHOLDER */
#define BOARD_I2C_SCL_PIN    5         /* PLACEHOLDER */
#define BOARD_I2C_BAUD_HZ    400000
#define BOARD_I2C_TIMEOUT_US 5000      /* per transfer, so the main loop never stalls */

#define BOARD_MCP23017_ADDR  0x20      /* pump pins are active high on the outputs */
#define BOARD_PCA9685_ADDR   0x40      /* 50 Hz servo frame */

/* "Actuator power is on". The safety button cuts power in hardware; the firmware
 * only senses it (input with pull-down). */
#define BOARD_POWER_SENSE_PIN          26  /* PLACEHOLDER */
#define BOARD_POWER_SENSE_ACTIVE_LEVEL 1   /* level read while power is on */

/* Start cord: the pin number comes from CONFIG (cord_pin, default 28 on the host
 * side); this is only the fallback documented for the board. */
#define BOARD_CORD_PIN_DEFAULT 28

/* Lighthouse V2 photodiode inputs (core 1, not used yet). */
#define BOARD_LIGHTHOUSE_PINS { 6, 7, 8, 9 } /* PLACEHOLDER */

#endif
