#!/bin/sh
# SPDX-License-Identifier: MIT
set -eu
prefix=${CROSS_COMPILE:-riscv32-esp-elf-}
out=${1:?provide a fresh output directory}
mkdir -m700 "$out"
"${prefix}gcc" -dumpfullversion
"${prefix}gcc" -march=rv32imac -mabi=ilp32 -std=c99 -Os -Wall -Wextra -Werror \
    -ffreestanding -fno-builtin -nostdlib -msmall-data-limit=0 -mno-relax \
    -Wl,--build-id=none -T pico.ld generator.c -o "$out/ref.elf"
"${prefix}size" "$out/ref.elf"
"${prefix}objcopy" -O binary "$out/ref.elf" "$out/ref.bin"
python3 -B pack_uf2.py "$out/ref.bin" "$out/rp2350_blinded_ref.uf2"
