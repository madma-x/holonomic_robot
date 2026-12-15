/* Core 0: USB CDC + bridge state machine. Core 1: Lighthouse (later). */
#include "bridge_logic.h"
#include "hal_pico.h"
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"

#define WATCHDOG_MS 500

/* TODO: PIO capture of the photodiode sweeps + pose solver, feeding POSE packets
 * to core 0 through a multicore FIFO/queue. */
static void lighthouse_core1_main(void)
{
    for (;;)
        tight_loop_contents();
}

int main(void)
{
    stdio_init_all();
    stdio_set_translate_crlf(&stdio_usb, false); /* binary protocol: no CR/LF rewriting */

    static bridge_t bridge;
    bridge_init(&bridge, hal_pico_init());
    multicore_launch_core1(lighthouse_core1_main);
    watchdog_enable(WATCHDOG_MS, true);

    for (;;) {
        int c;
        while ((c = getchar_timeout_us(0)) >= 0) {
            uint8_t byte = (uint8_t)c;
            bridge_rx(&bridge, &byte, 1);
        }
        bridge_poll(&bridge);
        watchdog_update();
    }
}
