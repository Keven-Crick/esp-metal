#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0
# Start your own program in a new folder, anywhere. It gets main.c, a Makefile that builds it with the core in this
# project, and a README with the commands for your chip. Nothing else is copied.
set -euo pipefail

usage() {
  cat >&2 <<'EOF'
usage: bash scripts/new_app.sh FOLDER --chip CHIP --template TEMPLATE [--drivers NAME,NAME]

  TEMPLATE        CHIP                     what it does
  starter         s3, c3, esp32, c5, c6    says hello and reads the temperature sensor every second
  game_2d         s3                       a maze with scrolling map, transparent hero and coins, for keys or a touch screen
  gfx_display     s3                       moving pictures on a QSPI or SPI display, as fast as it takes them
  synth_audio     s3, c3, esp32            four voices played from the keyboard, to an I2S amplifier or the classic ESP32's DAC
  dualcore_sram0  esp32                    draws on both cores, each with a code bank of its own
  pie_stream      s3                       vector instructions, then samples to the PC without loss

  --drivers adc,pwm also puts the files of these drivers into the Makefile and their headers into main.c.
  It makes nothing if your chip does not have one of them, or if two of them cannot go together. The drivers that
  the template has already count as well.
EOF
  exit 2
}

folder='' chip='' template='' drivers=''
while (($#)); do
  case $1 in
    --chip) chip=${2-}; shift 2 || usage ;;
    --template) template=${2-}; shift 2 || usage ;;
    --drivers) drivers=${2-}; [[ -n $drivers ]] || usage; shift 2 ;;
    *) [[ -z $folder && $1 != -* ]] || usage; folder=${1%/}; shift ;;
  esac
done
[[ -n $folder && $template:$chip =~ ^(starter:(s3|c3|esp32|c5|c6)|synth_audio:(s3|c3|esp32)|dualcore_sram0:esp32|(game_2d|gfx_display|pie_stream):s3)$ ]] || usage

root=$(cd "$(dirname "$0")/.." && pwd)
[[ $folder == /* ]] || folder=$PWD/$folder
for path in "$root" "$folder"; do
  [[ $path =~ ^[[:alnum:]/._+@-]+$ ]] || { echo "make cannot work with spaces or special characters in a path: $path" >&2; exit 1; }
done
from=$root/templates/$template

# The catalog of the MCP server knows what each driver needs, and which of them cannot go together.
sources='' flags='' headers=''
if [[ -n $drivers ]]; then
  parts=$(python3 -B "$root/host/mcp_catalog.py" compose --chip "$chip" --template "$template" --drivers "$drivers" --json) || :
  parts=$(python3 - "$parts" "$from/main.c" <<'EOF'
import json, sys
try:
    parts = json.loads(sys.argv[1])
except ValueError:
    sys.exit('No answer from host/mcp_catalog.py compose, which has to say what these drivers need')
clashes = [f"{c['resource']} is needed by {', '.join(c['drivers'])}." for c in parts['conflicts']]
for line in parts['errors'] + clashes + parts['warnings']:
    print(line, file=sys.stderr)
if not parts['ok']:
    sys.exit(1)
main = open(sys.argv[2]).read()
print(parts['extra_src'], parts['extra_inc'], ' '.join(h for h in parts['includes'] if f'#include "{h}"' not in main), sep='\n')
EOF
  ) || { echo "Nothing was made." >&2; exit 1; }
  { read -r sources; read -r flags; read -r headers; } <<<"$parts" || :
fi

mkdir -p "$(dirname "$folder")"
mkdir "$folder" # stops here if it exists

# Where the new Makefile looks for this folder, without an absolute path: on the way from there to here, and on the one from your
# home folder. That one also works after a move.
places=$(python3 -c 'import os, sys; print(os.path.relpath(*map(os.path.realpath, sys.argv[1:])))' "$root" "$folder")
here=$places
if [[ -n ${HOME-} && $root == "$HOME"/* ]]; then
  here=\~/${root#"$HOME"/}
  [[ $folder == "$HOME"/* ]] || places='' # the way from there would only spell out where your home folder is
  places+=" \$(HOME)/${root#"$HOME"/}"
fi
[[ " $places " == *' ../esp-metal '* ]] || places+=' ../esp-metal'
git=(git --git-dir="$root/.git")
rev=$("${git[@]}" describe --tags --exact-match --match 'v[0-9]*' 2>/dev/null || "${git[@]}" rev-parse --short HEAD 2>/dev/null ||
      echo unknown) # an unpacked archive. The version in pyproject.toml is no revision

# The files of the template come first, in the same order as without drivers.
edit="s|^CHIP = .*|CHIP = $chip|"
[[ -z $sources$flags ]] || edit+="; s|^EXTRA_INC = .*|&\\
EXTRA_SRC += $sources\\
EXTRA_INC += $flags|; s|^# EXTRA_SRC = .*|EXTRA_SRC = $sources|; s|^# EXTRA_INC = .*|EXTRA_INC = $flags|"
{
  sed '/^EBM_ROOT/,$d' "$from/Makefile"
  cat <<EOF
# Where esp-metal is: the first of these folders that has it, or else ~/esp-metal. For any other place, set EBM_ROOT in the environment.
EBM_ROOT ?= \$(firstword \$(foreach f,${places# },\$(if \$(wildcard \$f/baremetal),\$f)) \$(HOME)/esp-metal)
# This project was made with this revision of esp-metal. If yours has other code, make says so and builds all the same.
# A copy without Git, such as a ZIP from GitHub, has an unknown revision, and make cannot compare it.
ESP_METAL_REV ?= $rev
OTHER_REV := \$(shell exec 2>/dev/null; cd \$(EBM_ROOT) && { git --git-dir=.git diff --quiet \$(ESP_METAL_REV) -- baremetal usb || git --git-dir=.git describe --always --dirty --exclude='*' || echo unknown; })
\$(if \$(and \$(filter-out unknown,\$(OTHER_REV)),\$(filter-out unknown,\$(ESP_METAL_REV))),\$(warning This project was made with esp-metal \$(ESP_METAL_REV), and \$(EBM_ROOT) has the code of \$(OTHER_REV). Go back with: git -C \$(EBM_ROOT) checkout \$(ESP_METAL_REV). Or write the new revision into ESP_METAL_REV))
EOF
  sed -e '1,/^ESP_METAL_REV/d' -e "$edit" "$from/Makefile"
} >"$folder/Makefile"
if [[ -n $headers ]]; then
  last=$(grep -n '^#include' "$from/main.c" | tail -n 1 | cut -d : -f 1)
  { sed "${last}q" "$from/main.c"; printf '#include "%s"\n' $headers; sed "1,${last}d" "$from/main.c"; } >"$folder/main.c"
else
  cp "$from/main.c" "$folder"
fi

# The rest is the README.
name=${folder##*/} tool=esp32${chip#esp32} image=build/ebm_${chip}_$template offset=0x0 stub='--no-stub ' trouble=''
web=https://github.com/Keven-Crick/esp-metal/blob/main
level="[evidence level L2]($web/docs/BENCH_RESULTS.md#evidence-by-chip-and-mode)"
proof="So far it has only been built ($level), so your board is its first real test. The core it uses has run on such chips."
ran="As it is, it has run on such a board from RAM, with nothing connected to its pins ([evidence level L3]($web/docs/BENCH_RESULTS.md#the-templates-for-games-graphics-and-sound-l3))."
watch="Watch it: \`pyserial-miniterm \"\$PORT\" 115200\`. Ctrl+] ends that."
case $chip in
  esp32) offset=0x1000 ;;
  c5) image=build/ebm_c5_bringup offset=0x2000 stub=''
      trouble=". If it does not start, [reset the whole chip]($web/bench/README.md#when-an-esp32-c5-stops-starting-from-flash)" ;;
  c6) proof="So far it has only been built ($level), so your board is its first real test. The core it uses has run on one such board, only from RAM." ;;
esac
case $template in
  game_2d) proof="$ran Nobody has seen it on a display yet." watch="Play it: \`pyserial-miniterm \"\$PORT\" 115200\`. The keys w, a, s and d steer, and Ctrl+] ends that." ;;
  gfx_display) proof="$ran Nobody has seen it on a display yet." ;;
  synth_audio) proof="$ran Nobody has listened to it yet." watch="Connect an amplifier as main.c says, and play: \`pyserial-miniterm \"\$PORT\" 115200\`. The keys a to k are notes, and Ctrl+] ends that." ;;
  dualcore_sram0) watch="Watch it, in a window of at least 80 x 24 characters: \`pyserial-miniterm -f direct \"\$PORT\" 115200\`. Ctrl+] ends that." ;;
  pie_stream) watch="Record 262,144 samples and check them, once per start: \`make record PORT=\"\$PORT\"\`." ;;
esac
[[ -z $drivers ]] || proof="Nobody has run it with \`$drivers\` yet, so your board is its first real test. [What is ready to call]($web/docs/DEVELOPER_CAPABILITIES.md) says what each driver has been tested for."
cat >"$folder/README.md" <<EOF
# $name

A program for the $tool without an SDK, made from the \`$template\` template. **$proof** Read [safety]($web/DISCLAIMER.md) first. [Getting started]($web/docs/GETTING_STARTED.md) installs the tools, and [ebm.h]($web/baremetal/core/ebm.h) lists what you can call. All of that is also in \`$here\`.

1. Build both images: \`make && make TARGET=flash\`. If a tool is missing, \`python3 $here/scripts/doctor.py\` says how to get it. For programs, \`make info\` prints where the image is, its size and its SHA-256 as JSON.
2. Connect this board and no other: \`PORT=\$(echo /dev/serial/by-id/*); MAC=\$(esptool --port "\$PORT" read-mac | awk '/^(BASE )?MAC:/ {mac = \$NF} END {print mac}')\`.
3. Run it from RAM, which leaves the flash alone: \`esptool --chip $tool --port "\$PORT" --no-stub --after no-reset load-ram ${image}_ram.bin\`. It keeps running, and the port is free again.
4. $watch Your own script can read the port too: \`serial.Serial(PORT, 115200)\` does not reset the board, as long as it leaves DTR and RTS alone. With a CP2102 USB chip, it should [wait 0.3 s first]($web/bench/README.md#load-an-image-for-a-program-of-your-own).
5. Back up the flash before you first write to it: \`bash $here/scripts/bench_backup_flash.sh backup "\$PORT" $tool "\$MAC" ../$name-backup\`. The same with \`restore\` puts it back.
6. Let it start after every reset: \`esptool --chip $tool --port "\$PORT" ${stub}write-flash $offset ${image}_flash.bin\`$trouble.
EOF
echo "Made $folder. Build it with: make -C $folder"
echo "Its README.md says how to load it."
