#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0
set -euo pipefail
cd "$(dirname "$0")/.."
export LC_ALL=C SOURCE_DATE_EPOCH=0 TZ=UTC
unset MAKEFLAGS # cmake starts its own make with its own number of jobs
mode=${1:---dry-run}
if [[ $mode == --host-check ]]; then
  cmake -S . -B build/host
  exec cmake --build build/host --parallel "$(nproc)"
fi
case $mode in --dry-run|--cross|--release) ;; *) exit 2;; esac
chips=(esp32 esp32s3 esp32c6 esp32c5 esp32c3 esp32h2 esp32p4)
if [[ $# -gt 1 ]]; then chips=("${@:2}"); fi
if [[ $mode == --release ]]; then
  board=$(realpath "${BOARD:?set BOARD to your board port directory}")
  stage=$(mktemp -d .release.XXXXXXXX)
  trap 'rm -rf -- "$stage"' EXIT
fi
for chip in "${chips[@]}"; do
  flags=()
  case $chip in
    esp32|esp32s3) cc="xtensa-${chip}-elf-gcc"; flags=(-mlongcalls);;
    esp32c[356]|esp32h2|esp32p4) cc=riscv32-esp-elf-gcc; flags=(-march=rv32imc_zicsr_zifencei -mabi=ilp32);;
    *) exit 2;;
  esac
  echo "$chip $cc ${flags[*]} -> $chip.bin"
  [[ $mode != --dry-run ]] || continue
  dir=build/${mode#--}/$chip
  cmake -S . -B "$dir" -DCHIP="$chip" -DBOARD="${board:-}" -DCMAKE_SYSTEM_NAME=Generic \
    -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY -DCMAKE_C_COMPILER="$cc" -DCMAKE_ASM_COMPILER="$cc" \
    -DCMAKE_C_FLAGS="${flags[*]} -ffile-prefix-map=$PWD=." -DCMAKE_ASM_FLAGS="${flags[*]}"
  cmake --build "$dir" --parallel "$(nproc)"
  if [[ $mode == --release ]]; then
    python3 -m esptool --chip "$chip" elf2image -o "$stage/$chip.bin" "$dir/firmware.elf"
  fi
done
if [[ $mode == --release ]]; then
  (cd "$stage" && sha256sum *.bin > SHA256SUMS)
  mv -T "$stage" "${OUTPUT:-release}"
  trap - EXIT
fi
