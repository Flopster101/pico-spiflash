cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico CACHE STRING "Board type")

if(NOT DEFINED PICO_SDK_PATH)
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/../pico-sdk)
        set(PICO_SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../pico-sdk)
    elseif(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/pico-sdk)
        set(PICO_SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/pico-sdk)
    endif()
endif()

include(pico_sdk_import.cmake)

project(pico_spiflash C CXX ASM)

pico_sdk_init()

add_executable(pico_spiflash
    src/main.c
    src/spi_flash.c
    src/usb_descriptors.c
)

target_include_directories(pico_spiflash PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
)

pico_set_program_name(pico_spiflash "pico_spiflash")
pico_set_program_version(pico_spiflash "0.1")

pico_enable_stdio_uart(pico_spiflash 0)
pico_enable_stdio_usb(pico_spiflash 0)

target_link_libraries(pico_spiflash PRIVATE
    pico_stdlib
    hardware_spi
    hardware_gpio
    hardware_dma
    pico_unique_id
    tinyusb_device
    tinyusb_board
)

pico_add_extra_outputs(pico_spiflash)
