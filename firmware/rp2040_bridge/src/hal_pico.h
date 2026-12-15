#ifndef HAL_PICO_H
#define HAL_PICO_H

#include "bridge_logic.h"

/* Initializes I2C, the MCP23017 (all pumps off) and the PCA9685 (all channels off). */
const bridge_hal_t *hal_pico_init(void);

#endif
