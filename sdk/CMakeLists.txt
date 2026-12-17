# PICO-8 (femto8) as an emulator-SDK core: one file, pico8.core, which runs
# on any firmware with the SDK (esp-cpp/emu-sdk, 1.4: the cart and audio
# tasks are the SDK's, presses are latched, a cart that ends goes back to the
# game list). The port's own glue (../port, written for the firmwares'
# BoxEmu) builds on emu-sdk's compat layer (COMPAT), with its SDK paths
# (EMU_SDK_CORE_BUILD).
#
#   cmake -S sdk -B build-sdk -G Ninja -DEMU_SDK_DIR=<emu-sdk> \
#         -DCMAKE_TOOLCHAIN_FILE=<emu-sdk>/cmake/toolchain-<chip>.cmake
#   cmake --build build-sdk        # -> build-sdk/pico8.core
cmake_minimum_required(VERSION 3.20)
project(pico8-core C CXX ASM)

if(NOT EMU_SDK_DIR)
  message(FATAL_ERROR "-DEMU_SDK_DIR=<the emu-sdk checkout>")
endif()
include("${EMU_SDK_DIR}/cmake/emu_core.cmake")

set(P "${CMAKE_CURRENT_LIST_DIR}/..")
set(F8 "${P}/src")
file(GLOB femto8_sources "${F8}/*.c" "${F8}/lua/*.c" "${F8}/lodepng/*.c" "${F8}/lexaloffle/*.c")
execute_process(COMMAND git describe --always --dirty --tags WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
                OUTPUT_VARIABLE version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
set(defs FEMTO8_ESPBOX=1 "CARTDATA_PATH=\"/sdcard/pico8/cdata\"" "DEFAULT_CARTS_PATH=\"/sdcard/pico8\""
         "PICO8_CORE_VERSION=\"${version}\"")
# (the ESP32-S3 boards have less memory: free the cart loader's buffers once
# the cart is in, as esp-box-emu's build does)
if(EMU_SDK_TARGET STREQUAL "esp32s3")
  list(APPEND defs FEMTO8_FREE_LOAD_BUFFERS=1)
endif()

emu_sdk_add_core(pico8
  VERSION "${version}"
  COMPAT
  SOURCES ${femto8_sources} "${P}/port/pico8.cpp" "${P}/port/platform/p8_lua_alloc.c"
          "${P}/port/platform/p8_state.c" "${CMAKE_CURRENT_LIST_DIR}/pico8_core.cpp"
  INCLUDE_DIRS "${P}/port/include" "${P}/port" "${P}/port/platform" "${F8}" "${F8}/data" "${F8}/lua"
               "${F8}/lodepng" "${F8}/lexaloffle"
  DEFINITIONS ${defs}
  OPTIONS -O2 -w)
