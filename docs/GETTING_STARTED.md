# Your own program on an ESP32

From a clean Ubuntu 24.04 computer (x86-64) to your own program on a classic ESP32 board (ESP-WROOM-32). Read [safety](../DISCLAIMER.md) first. Other boards, the browser and help are at the end.

**1. Get the tools.** Download this project with `git clone https://github.com/Keven-Crick/esp-metal ~/esp-metal`, or unpack its archive there. Then paste this. The check must say `OK`.

```bash
sudo apt update && sudo apt install -y curl make python3-venv xz-utils
sudo usermod -aG dialout "$USER"
mkdir -p ~/esp && cd ~/esp
curl -fLO https://github.com/espressif/crosstool-NG/releases/download/esp-14.4.0_20261030/xtensa-esp-elf-14.4.0_20261030-x86_64-linux-gnu.tar.xz
grep 'tar.xz$' ~/esp-metal/docs/PROVENANCE.md | sha256sum -c --ignore-missing
tar xf xtensa-esp-elf-14.4.0_20261030-x86_64-linux-gnu.tar.xz
python3 -m venv venv && venv/bin/pip install 'esptool>=5,<6'
```

Log out and in again (or restart) so that you may use the serial port. Start every new terminal with:

```bash
export PATH="$HOME/esp/xtensa-esp-elf/bin:$HOME/esp/venv/bin:$PATH"
cd ~/esp-metal
```

**2. Write `baremetal/main.c`.** Use an editor or paste this, then make it yours:

```bash
cat > baremetal/main.c <<'EOF'
#include "ebm.h"
int main(void) {
    send_log();  /* prints the start-up text; nothing appears before this call */
    for (u32 n = 1;; n++) {
        text("Hello from my own program "); number(n); newline();
        delay_us(1000000);
    }
}
EOF
```

**3. Build it.** The last line shows the image, its size and its SHA-256.

```bash
make -s -C baremetal CHIP=esp32 TARGET=flash APP=hello MAIN=main.c
```

**4. Back up the board.** Plug in only this one. Its flash is read twice, which takes about 13 minutes for 4 MB and ends with three lines saying `OK`.

```bash
PORT=$(echo /dev/serial/by-id/*)
MAC=$(esptool --port "$PORT" read-mac | awk '/^(BASE )?MAC:/ {mac = $NF} END {print mac}')
bash scripts/bench_backup_flash.sh backup "$PORT" esp32 "$MAC" ~/esp/backup
```

**5. Load it and watch it run.** A new `Hello from my own program` line appears every second. Ctrl+] ends it.

```bash
esptool --chip esp32 --port "$PORT" --no-stub write-flash 0x1000 baremetal/build/ebm_esp32_hello_flash.bin
pyserial-miniterm "$PORT" 115200
```

**6. Put the original firmware back** when you are done, then press the board's reset button. In a new terminal, first repeat the `PORT` and `MAC` lines of step 4.

```bash
bash scripts/bench_backup_flash.sh restore "$PORT" esp32 "$MAC" ~/esp/backup
```

**Other boards and computers.** ESP32-S3: build with `CHIP=s3`, write `esp32s3` for `esp32` in steps 4 to 6, and load `ebm_s3_hello_flash.bin` at `0x0`. ESP32-C3: the same with `c3` and `esp32c3`, and write `riscv32-esp-elf` for `xtensa-esp-elf` in step 1. On Arm Linux, write `aarch64` for `x86_64`. Do not use boards with secure boot or flash encryption, or the Heltec V4.3, whose own firmware [transmits by itself](RF_EVIDENCE.md#transmit-protection).

**From the browser instead of step 5.** Back up first. Open `web/index.html` in desktop Chrome or Edge; it works from disk and offline. Under **Advanced**, choose your `.bin`, press **Flash Permanently** and pick the port. For an image built with `TARGET=ram`, **Run in RAM** leaves the flash alone. The log shows the board's MAC and what your program prints. If the page says that the connection ended, run `stty -F "$PORT" min 1`, or unplug the board and plug it in again. Then repeat: on Linux, esptool can leave the port in a state that Chrome does not accept. A classic ESP32, a XIAO ESP32-S3, an ESP32-C3 and a XIAO ESP32-C5 have been loaded this way, from Chrome on Linux.

**If it does not work.** No port: many USB cables only charge, and on Ubuntu 22.04 `sudo apt remove brltty` frees boards with a CH340 chip. Several boards with the same port name: use their names in `/dev/serial/by-path/` for `PORT`. Backup too slow: put `ESPTOOL_BAUD=460800` in front of the command. That is up to four times faster, but on some boards with a CP2102 USB chip such a read stops partway, depending on what the flash contains. The first lines repeat thousands of times right after step 5: that is the same USB chip, not your program, and it ends after a second or two. No connection: hold the board's BOOT button while esptool says `Connecting`. Output ends at `TEMP_STOP`: the chip is too hot, or its temperature sensor gives no usable value.

**Your own folder.** To keep a program outside this project, let a script make a folder for it: `bash scripts/new_app.sh ~/my-program --chip esp32 --template starter`. It gets `main.c`, a Makefile and a README with the commands for your chip. Without anything behind it, the script lists the other templates: a small game, moving pictures on a display, a synthesizer, work for both cores, and samples to the PC.

**Next:** [what you can build on, and what is missing](DEVELOPER_CAPABILITIES.md), [functions you can call](../baremetal/core/ebm.h), [example programs](../baremetal/README.md), [everything else](../SKILL.md).
