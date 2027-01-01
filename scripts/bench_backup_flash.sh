#!/usr/bin/env bash
# SPDX-License-Identifier: MIT OR Apache-2.0
set -euo pipefail
umask 077
export LC_ALL=C
if [[ ${1:-} == --dry-run ]]; then
  echo 'read-mac; read-flash 0 ALL twice; compare size and SHA-256; restore separately: verify identity and hashes, write-flash 0, verify-flash 0'
  exit 0
fi
[[ $# == 5 ]] || { echo 'usage: backup|restore PORT CHIP MAC DIRECTORY' >&2; exit 2; }
action=$1 port=$2 chip=$3 mac=${4,,} dir=$5
[[ $action == backup || $action == restore ]] || exit 2
[[ "$port" != *..* && $port =~ ^/dev/serial/by-(id|path)/[^/]+$ ]] || exit 2
: "${XDG_RUNTIME_DIR:?}"
[[ -c $port && $chip =~ ^esp32(s3|c[356]|h2|p4)?$ && $mac =~ ^([0-9a-f]{2}:){5}[0-9a-f]{2}$ ]] || exit 2
exec 9>"${XDG_RUNTIME_DIR:?}/ebm-$mac.lock"
flock -n 9
# esptool leaves the port at "min 0". Chrome on Linux takes that for a lost device.
trap 'stty -F "$port" min 1 2>/dev/null || :' EXIT
esp=(python3 -m esptool --port "$port" --chip "$chip" --after no-reset)
identity() {
  local info
  info=$("${esp[@]}" read-mac)
  grep -Eiq "^[[:space:]]*(BASE )?MAC:[[:space:]]+$mac([[:space:]]|$)" <<<"$info" || { echo 'MAC mismatch' >&2; exit 1; }
}
identity
if [[ $action == backup ]]; then
  mkdir -- "$dir"
  cd -- "$dir"
  for file in first.bin second.bin; do
    "${esp[@]}" read-flash 0 ALL "$file"
  done
  size=$(stat -c%s first.bin)
  ((size >= 1048576 && (size & (size-1)) == 0))
  cmp first.bin second.bin
  printf '%s %s %s\n' "$chip" "$mac" "$size" > board
  sha256sum first.bin second.bin board > SHA256SUMS
  sha256sum --strict -c SHA256SUMS
else
  cd -- "$dir"
  cmp SHA256SUMS <(sha256sum first.bin second.bin board)
  cmp first.bin second.bin
  cmp board <(printf '%s %s %s\n' "$chip" "$mac" "$(stat -c%s first.bin)")
  identity
  "${esp[@]}" write-flash 0 first.bin
  "${esp[@]}" verify-flash 0 first.bin
fi
