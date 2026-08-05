cmake_minimum_required(VERSION 3.16)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)  # Optional, but ensures objcopy matches

# turn off compiler checking (compiler is working):
set(CMAKE_C_COMPILER_WORKS TRUE)
# set C standard:
set(CMAKE_C_STANDARD 17)
# set directory for binary files (variable):
set(BUILD_DIR ${CMAKE_SOURCE_DIR}/bin)
# set path for build files:
set(EXECUTABLE_OUTPUT_PATH ${BUILD_DIR})
# create targets variables:
set(TARGET "main")
set(TARGET_ELF "${TARGET}.elf")
set(TARGET_HEX "${TARGET}.hex")
set(TARGET_BIN "${TARGET}.bin")

project(BDSHOT_RPM_EXAMPLE C ASM)

# create main SRC variable:
set(MAIN_SRC_DIR "${CMAKE_SOURCE_DIR}/src")

set(LINKER_DIR "${CMAKE_SOURCE_DIR}/link")

set(LD_include "-lc -lm -lnosys -L${LINKER_DIR}")

set(linker_script "${LINKER_DIR}/STM32H562RGTX_FLASH.ld")

set(MCU_flags "-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb")

# C defines (defines parse with cmd line not defined in files):
set(C_DEFS "-DSTM32H562xx")

set(C_flags "${MCU_flags} ${C_DEFS} -Wall -fdata-sections -ffunction-sections -fanalyzer")
set(AS_flags "${MCU_flags} -Wall -fdata-sections -ffunction-sections")
set(LD_flags "${MCU_flags} -specs=nano.specs -specs=nosys.specs  -T${linker_script} ${LD_include} -Wl,--print-memory-usage -u _printf_float ")

# The USB CDC host link is NOT ported yet - the STM32H562's USB core needs a
# fresh STM32H5xx_HAL_Driver-based PCD/LL_USB port, tracked as a follow-up.
# src/fourway.c, src/usb_it.c, USB_DEVICE/ and Middlewares/ are left in the tree
# (untouched, still F4-flavored) for that future work but are intentionally
# excluded here.
#
# src/bootloader.c IS now ported to the H5 and built: it provides the
# reset-time jump into the ROM DFU bootloader. Its trigger (the bootKey magic)
# currently comes from the host over SWD via flash_dfu.sh, since without a USB
# CDC or USART3 RX link the firmware has no way to be asked over a cable.
add_executable(${TARGET_ELF}
src/bootloader.c
src/usb_cdc.c
src/fourway.c
src/bdshot.c
src/filters.c
src/telemetry.c
src/kiss_telemetry.c
src/global_variables.c
src/main.c
src/timer.c
src/setup.c
src/serial.c
drivers/startup_stm32h562xx.s
drivers/system_stm32h5xx.c
)

target_include_directories(${TARGET_ELF} PUBLIC
src
drivers
drivers/Include
drivers/CMSIS/DSP/Include
drivers/STM32H5xx/Include
)

set(CMAKE_C_FLAGS "${C_flags}")
set(CMAKE_ASM_FLAGS "${AS_flags}")
set(CMAKE_EXE_LINKER_FLAGS "${LD_flags}")

target_link_libraries(${TARGET_ELF} PUBLIC c m)

# set shourtcut for command:
set(OBJCOPY arm-none-eabi-objcopy)
# make new targets .hex and .bin from .elf file:
add_custom_target(${TARGET_BIN} ALL COMMAND ${OBJCOPY} -O binary -S ${BUILD_DIR}/${TARGET_ELF} ${BUILD_DIR}/${TARGET_BIN})
add_custom_target(${TARGET_HEX} ALL COMMAND ${OBJCOPY} -O ihex -S ${BUILD_DIR}/${TARGET_ELF} ${BUILD_DIR}/${TARGET_HEX})

# define dependeces so that .hex dile is created after .elf and .bin as the last one:
add_dependencies( ${TARGET_HEX} ${TARGET_ELF})
add_dependencies(${TARGET_BIN} ${TARGET_ELF} ${TARGET_HEX})

