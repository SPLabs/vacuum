#!/usr/bin/env bash
# Build with arm-none-eabi-gcc. Set CMSIS_DIR to the CMSIS folder of
# STM32CubeF0 (the one containing Include/ and Device/ST/STM32F0xx/Include/).
# Optional: ARM_GCC_BIN = folder of arm-none-eabi-gcc if it is not on PATH.
set -euo pipefail
cd "$(dirname "$0")"

: "${CMSIS_DIR:?set CMSIS_DIR to STM32CubeF0/Drivers/CMSIS}"
P="${ARM_GCC_BIN:+$ARM_GCC_BIN/}arm-none-eabi-"

CFLAGS="-mcpu=cortex-m0 -mthumb -Os -g3 -std=c11 -Wall -Wextra \
 -ffunction-sections -fdata-sections -DSTM32F030x6 \
 -I$CMSIS_DIR/Include -I$CMSIS_DIR/Device/ST/STM32F0xx/Include"

mkdir -p build
"${P}gcc" $CFLAGS \
  main.c system_stm32f0xx.c startup_stm32f030x6.s \
  -T stm32f030f4.ld -Wl,--gc-sections -Wl,-Map=build/brush.map \
  --specs=nano.specs --specs=nosys.specs \
  -o build/brush.elf
"${P}objcopy" -O ihex   build/brush.elf build/brush.hex
"${P}objcopy" -O binary build/brush.elf build/brush.bin
"${P}size" build/brush.elf
