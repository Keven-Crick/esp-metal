#!/bin/bash
# SPDX-License-Identifier: MIT OR Apache-2.0
set -eu
cd "$(dirname "$0")/.."
for chip in c3 s3 esp32; do
 for app in instrument starter; do
  for target in ram flash; do
   for out in build/first build/second; do
    make CHIP=$chip APP=$app TARGET=$target OUT=$out
   done
   p=ebm_${chip}_${app}_${target}
   for x in elf bin json; do cmp build/first/$p.$x build/second/$p.$x; echo cmp=0 $p.$x; done
  done
 done
done
