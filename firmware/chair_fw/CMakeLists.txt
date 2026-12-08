# EscapingChair 下位マイコン（Raspberry Pi Pico，RP2040）
# ビルド: README.md を参照
cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico)
include(pico_sdk_import.cmake)

project(chair_fw C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(chair_fw
    src/main.c
    src/hw_pico.c
    src/proto.c
    src/control.c
)
target_compile_options(chair_fw PRIVATE -Wall -Wextra)
target_compile_definitions(chair_fw PRIVATE
    FW_VERSION="0.3.1"
    # USB はバイナリのフレームを流すので改行の変換をしない
    PICO_STDIO_DEFAULT_CRLF=0
    PICO_STDIO_USB_DEFAULT_CRLF=0
    # 送信で待つのは最大 2 ms（ふつうは送る前に空きを確かめるので待たない）
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
    # udev で /dev/chair_mcu にするための名前
    USBD_PRODUCT="EscapingChair MCU"
)
target_link_libraries(chair_fw
    pico_stdlib
    hardware_spi
    hardware_adc
    hardware_pwm
    hardware_watchdog
)
pico_enable_stdio_usb(chair_fw 1)
pico_enable_stdio_uart(chair_fw 0)
pico_add_extra_outputs(chair_fw)
