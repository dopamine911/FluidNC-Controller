# Pendant key and dial reader. Needs the Raspberry Pi Pico SDK:
#   cmake -S pendant/pico -B pendant/pico/build -DPICO_SDK_PATH=<path to pico-sdk>
#   cmake --build pendant/pico/build
# Then hold BOOTSEL, plug the Pico in and copy pendant_pico.uf2 onto it.
cmake_minimum_required(VERSION 3.13)

set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}" CACHE PATH "Raspberry Pi Pico SDK")
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(pendant_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(pendant_pico main.cpp)
target_include_directories(pendant_pico PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../../include)
target_compile_options(pendant_pico PRIVATE -Wall -Wextra)
target_link_libraries(pendant_pico pico_stdlib pico_i2c_slave hardware_i2c hardware_watchdog)
pico_add_extra_outputs(pendant_pico)
