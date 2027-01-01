#!/bin/bash
# SPDX-License-Identifier: MIT OR Apache-2.0
# Keven Crick. Build every image twice, independently and on all CPU cores, and compare the two results.
# Prints one "cmp=0 <file>" line per identical file. A build's own output goes to <image>.log beside the image.
set -eu
cd "$(dirname "$0")/.."
pairs=(
  "c3 starter"
  "c3 instrument"
  "s3 starter"
  "s3 instrument"
  "esp32 starter"
  "esp32 instrument"
  "s3 sci_instrument"
  "c3 sci_instrument"
  "s3 edma40_zero_discard"
  "s3 gfx_bench"
  "s3 gfx_amoled18"
  "c3 audio_i2c"
  "esp32 dac_audio"
  "s3 dsp_rmt"
  "c3 dsp_rmt"
  "s3 sec_bus"
  "c3 sec_bus"
  "s3 toolkit_stress"
  "c3 toolkit_stress"
  "s3 mcp_rpc"
  "c3 mcp_rpc"
  "esp32 mcp_rpc"
  "s3 capture_stream"
  "s3 live_scope"
  "s3 otg_stream"
  "s3 accel_suite"
  "c3 accel_suite"
  "esp32 accel_suite"
  "esp32 split_bank"
  "esp32 split_bank_bench"
  "s3 sx1262_rx"
  "s3 heltec_park"
  "s3 pie_dsp_bench"
  "s3 sdr_dsp_bench"
  "c3 sdr_dsp_bench"
  "c5 sdr_dsp_bench"
  "s3 rf_sense"
  "c3 rf_sense"
  "esp32 rf_sense"
  "c5 rf_sense"
  "c5 bringup"
  "c5 rf_rx"
  "c5 c5_iq_probe"
  "c5 live_sdr"
  "s3 rx_timing"
  "c3 rx_timing"
  "c5 rx_timing"
  "c6 starter"
  "c6 mcp_rpc"
  "c6 sdr_dsp_bench"
  "c6 rf_sense"
  "c6 rx_timing"
  "p4 starter"
  "p4 mcp_rpc"
)
targets() { # only from RAM: otg_stream, which takes the USB port away from esptool for a while, and the three that receive with the radio of the C5
  case $1 in *otg_stream | "c5 rf_rx" | *c5_iq_probe | *live_sdr) echo ram ;; *) echo ram flash ;; esac
}
outs=(build/first build/second)
mkdir -p "${outs[@]}"
failed=$(mktemp)
trap 'rm -f "$failed"' EXIT
export failed

build() {
  image="$4/ebm_$1_$2_$3"
  make CHIP="$1" APP="$2" TARGET="$3" OUT="$4" >"$image.log" 2>&1 || echo "$image" >>"$failed"
}
export -f build
for pair in "${pairs[@]}"; do
  for target in $(targets "$pair"); do
    for out in "${outs[@]}"; do
      echo "$pair $target $out"
    done
  done
done | xargs -P "$(nproc)" -L 1 bash -c 'build "$@"' _

# Stop here if a build failed: an older image could still be in its place.
if [[ -s $failed ]]; then
  while read -r image; do
    cat "$image.log"
    echo "FAILED to build $image"
  done <"$failed" >&2
  exit 1
fi

status=0
for pair in "${pairs[@]}"; do
  for target in $(targets "$pair"); do
    p="ebm_${pair/ /_}_$target"
    for x in elf bin json; do
      if cmp "${outs[0]}/$p.$x" "${outs[1]}/$p.$x"; then
        echo "cmp=0 $p.$x"
      else
        echo "DIFFERENT $p.$x" >&2
        status=1
      fi
    done
  done
done
exit $status
