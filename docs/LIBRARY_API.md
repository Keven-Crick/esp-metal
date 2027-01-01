# Embed the SDK or inspect a recording

Run from the source root with Python 3.9 or newer. No command below opens a board.

```bash
python3 host/bench.py selftest
```

```bash
python3 host/bench.py targets
```

```bash
python3 host/bench.py whoami --demo
```

```bash
python3 host/bench.py whoami --json board.json
```

```bash
python3 host/bench.py verify capture.ebm
```

Use a finite binary recording without console text. The verifier checks CRC-32C,
sequence and a final close with matching counts and no drops. Do not commit
intermediate callback results until verification returns successfully.

## C99

Put this checkout at `vendor/ebm` beside the parent CMakeLists.txt. After defining
your `instrument` executable, link only what you use:

```cmake
add_subdirectory(vendor/ebm EXCLUDE_FROM_ALL)
target_link_libraries(instrument PRIVATE ebm_whoami ebm_capture ebm_usb)
```

For discovery alone, copy `include/` and `src/ebm_whoami.c`. Save as `describe.c`:

```c
#include <stdio.h>
#include "ebm_whoami.h"
int main(void) {
    const ebm_whoami_t board = {1, EBM_C6, "0.1", 4194304, 0,
        {0, EBM_RX}, 1, 0, "Serial-JTAG", "example", "1.0"};
    char line[512];
    if (ebm_whoami_json(&board, line, sizeof line) != EBM_OK) return 1;
    return puts(line) < 0;
}
```

```bash
cc -std=c99 -Iinclude describe.c src/ebm_whoami.c -o describe
```

```bash
./describe > board.json
```

Replace example data with board facts. Serialize JSON, never the binary struct.
The writer uses no heap and rejects short buffers. Keep the checkout intact for all five PlatformIO projects. Source filters select local code and shared files:

* `bench_esp32s3`, `leapfrog_esp32s3` and `bench_esp32c3` use the C99 codec, USB JTAG transport and `examples/sine.h`.
* `bench_esp32_lx6` uses the C99 codec, LX6 SAR timing code and `examples/sine.h`.
* `leapfrog_esp32_lx6` shares only the LX6 SAR timing code.

## WHOAMI v1 and Python

Keep `host/` and `targets/` together. Each response is one JSON object (up to
2048 bytes), with exactly the fields shown by `whoami --demo`. Use version 1,
a manifest chip name and its `usb` transport class as `usb_mode`; an S3 that uses
its USB Serial/JTAG port says `Serial-JTAG`. `rev` is a 1 to 15 character label; `firmware_id` and `sdk_version` are public build labels
of 1 to 31 characters. Use ASCII letters, digits, dot, underscore, plus or hyphen.
Never put personal data, device identifiers or secrets in these fields.
`flash_bytes` (positive), `psram_bytes` and `max_dma_mhz` are unsigned 32-bit integers.

Capabilities are disjoint arrays of unique names. Only `dma_loopback` may be
`silicon_verified`: ESP32 rev `3.1` up to 20 MHz or S3 rev `0.2` up to 40 MHz
(8-bit mode). These are single-block test points, not sustained ratings. Use zero
for unknown or unverified clocks. `experimental` accepts `dma_loopback`, `rx`
and `tx`. The boolean `rx_only_bridge_compatible` requires `rx` without `tx` when
true. No radio operation is certified. See [bench limits](BENCH_RESULTS.md).

```python
from host import ebm_stream, whoami

with open('capture.ebm', 'rb') as f:
    frames, components, wire_bytes = ebm_stream.verify(f)

def discover(responses, wiring, budget_ma):
    slots = []
    for port, response in responses:
        slots.append(dict(wiring[port], port=port, descriptor=whoami.loads(response)))
    return whoami.registry(slots, budget_ma)

wiring = {'left': dict(board='a', pins=['rail.signal1'], ma=200, rx_only=True),
          'right': dict(board='b', pins=['rail.signal2'], ma=180, rx_only=True)}
```

Pass `(port, response_bytes)` pairs from your transport. Use canonical local
board and port aliases, exclusive wiring names and peak milliamps for one supply.
Rebuild after changes. Duplicate names, excess current and incompatible RX slots
raise `ValueError`. Matching firmware IDs are fine. Descriptors are declarations,
not authentication. The SDK does not enumerate ports or change the existing
bench firmware's identity command.
