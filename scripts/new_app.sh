#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0
# Start your own program in a new folder, anywhere. It gets main.c, a Makefile that builds it with the core in this
# project, and a README with the commands for your chip. Nothing else is copied.
set -euo pipefail

usage() {
  cat >&2 <<'EOF'
usage: bash scripts/new_app.sh FOLDER --chip CHIP --template TEMPLATE

  TEMPLATE        CHIP                     what it does
  starter         s3, c3, esp32, c5, c6    says hello and reads the temperature sensor every second
  game_2d         s3                       a maze with scrolling map, transparent hero and coins, for keys or a touch screen
  gfx_display     s3                       moving pictures on a QSPI or SPI display, as fast as it takes them
  synth_audio     s3, c3, esp32            four voices played from the keyboard, to an I2S amplifier or the classic ESP32's DAC
  dualcore_sram0  esp32                    draws on both cores, each with a code bank of its own
  pie_stream      s3                       vector instructions, then samples to the PC without loss
EOF
  exit 2
}

folder='' chip='' template=''
while (($#)); do
  case $1 in
    --chip) chip=${2-}; shift 2 || usage ;;
    --template) template=${2-}; shift 2 || usage ;;
    *) [[ -z $folder && $1 != -* ]] || usage; folder=${1%/}; shift ;;
  esac
done
[[ -n $folder && $template:$chip =~ ^(starter:(s3|c3|esp32|c5|c6)|synth_audio:(s3|c3|esp32)|dualcore_sram0:esp32|(game_2d|gfx_display|pie_stream):s3)$ ]] || usage

root=$(cd "$(dirname "$0")/.." && pwd)
[[ $folder == /* ]] || folder=$PWD/$folder
for path in "$root" "$folder"; do
  [[ $path =~ ^[[:alnum:]/._+@-]+$ ]] || { echo "make cannot work with spaces or special characters in a path: $path" >&2; exit 1; }
done
mkdir -p "$(dirname "$folder")"
mkdir "$folder" # stops here if it exists
cp "$root/templates/$template/main.c" "$folder"
sed -e "s|^EBM_ROOT ?=.*|EBM_ROOT ?= $root|" -e "s|^CHIP =.*|CHIP = $chip|" "$root/templates/$template/Makefile" >"$folder/Makefile"

# The rest is the README.
name=${folder##*/} tool=esp32${chip#esp32} image=build/ebm_${chip}_$template offset=0x0 stub='--no-stub ' trouble=''
level="[evidence level L2]($root/docs/BENCH_RESULTS.md#evidence-by-chip-and-mode)"
proof="So far it has only been built ($level), so your board is its first real test. The core it uses has run on such chips."
ran="As it is, it has run on such a board from RAM, with nothing connected to its pins ([evidence level L3]($root/docs/BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3))."
watch="Watch it: \`pyserial-miniterm \"\$PORT\" 115200\`. Ctrl+] ends that."
case $chip in
  esp32) offset=0x1000 ;;
  c5) image=build/ebm_c5_bringup offset=0x2000 stub=''
      trouble=". If it does not start, [reset the whole chip]($root/bench/README.md#when-an-esp32-c5-stops-starting-from-flash)" ;;
  c6) proof="So far it has only been built ($level), and so has the core it uses: neither has run on such a chip yet." ;;
esac
case $template in
  game_2d) proof="$ran Nobody has seen it on a display yet." watch="Play it: \`pyserial-miniterm \"\$PORT\" 115200\`. The keys w, a, s and d steer, and Ctrl+] ends that." ;;
  gfx_display) proof="$ran Nobody has seen it on a display yet." ;;
  synth_audio) proof="$ran Nobody has listened to it yet." watch="Connect an amplifier as main.c says, and play: \`pyserial-miniterm \"\$PORT\" 115200\`. The keys a to k are notes, and Ctrl+] ends that." ;;
  dualcore_sram0) watch="Watch it, in a window of at least 80 x 24 characters: \`pyserial-miniterm -f direct \"\$PORT\" 115200\`. Ctrl+] ends that." ;;
  pie_stream) watch="Record 262,144 samples and check them, once per start: \`make record PORT=\"\$PORT\"\`." ;;
esac
cat >"$folder/README.md" <<EOF
# $name

A program for the $tool without an SDK, made from the \`$template\` template. **$proof** Read [safety]($root/DISCLAIMER.md) first. [Getting started]($root/docs/GETTING_STARTED.md) installs the tools, and [ebm.h]($root/baremetal/core/ebm.h) lists what you can call.

1. Build both images: \`make && make TARGET=flash\`.
2. Connect this board and no other: \`PORT=\$(echo /dev/serial/by-id/*); MAC=\$(esptool --port "\$PORT" read-mac | awk '/^(BASE )?MAC:/ {mac = \$NF} END {print mac}')\`.
3. Run it from RAM, which leaves the flash alone: \`esptool --chip $tool --port "\$PORT" --no-stub --after no-reset load-ram ${image}_ram.bin\`.
4. $watch
5. Back up the flash before you first write to it: \`bash $root/scripts/bench_backup_flash.sh backup "\$PORT" $tool "\$MAC" ../$name-backup\`. The same with \`restore\` puts it back.
6. Let it start after every reset: \`esptool --chip $tool --port "\$PORT" ${stub}write-flash $offset ${image}_flash.bin\`$trouble.
EOF
echo "Made $folder. Build it with: make -C $folder"
echo "Its README.md says how to load it."
