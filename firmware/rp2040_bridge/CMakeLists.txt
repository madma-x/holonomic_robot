cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico CACHE STRING "Board type")
include(pico_sdk_import.cmake)

project(rp2040_bridge C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(rp2040_bridge
    src/main.c
    src/hal_pico.c
    src/bridge_logic.c
    src/protocol.c
)
target_include_directories(rp2040_bridge PRIVATE src)
target_link_libraries(rp2040_bridge
    pico_stdlib pico_multicore hardware_i2c hardware_gpio hardware_watchdog)

# USB CDC only. The USB stdout must never block the main loop (watchdog 500 ms),
# and the binary protocol must not see CRLF translation.
pico_enable_stdio_usb(rp2040_bridge 1)
pico_enable_stdio_uart(rp2040_bridge 0)
target_compile_definitions(rp2040_bridge PRIVATE
    PICO_STDIO_DEFAULT_CRLF=0
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000
    PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1)
target_compile_options(rp2040_bridge PRIVATE -Wall -Wextra)

pico_add_extra_outputs(rp2040_bridge)
