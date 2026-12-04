#!/bin/sh
# 烧录固件到控制板 (OpenOCD + DAPLink)
# 用法: ./flash.sh [elf文件]
set -e
ELF=${1:-build/rrc_firmware.elf}

if [ ! -f "$ELF" ]; then
    echo "找不到 $ELF, 先编译: cmake -B build && cmake --build build -j"
    exit 1
fi

echo ">>> 烧录 $ELF"
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
        -c "adapter speed 2000" \
        -c "program $ELF verify reset exit"
echo ">>> 完成"