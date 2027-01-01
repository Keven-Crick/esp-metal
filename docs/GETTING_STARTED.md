# Your own program on an ESP32

From a clean Ubuntu 24.04 computer (x86-64) to your own program on a classic ESP32 board (ESP-WROOM-32). Read [safety](../DISCLAIMER.md) first. Other boards, the browser and help are at the end.

**1. Get this project and the tools.** Paste this. `doctor.py` gets Espressif's compiler and only unpacks it if its SHA-256 is right.

```bash
sudo apt update && sudo apt install -y git make python3-venv
sudo usermod -aG dialout "$USER"
git clone https://github.com/Keven-Crick/esp-metal ~/esp-metal
python3 ~/esp-metal/scripts/doctor.py --install-toolchain --chip esp32
python3 -m venv ~/.esp-metal/venv && ~/.esp-metal/venv/bin/pip install 'esptool>=5,<6'
```

Log out and in again (or restart) so that you may use the serial port. Start every new terminal with:

```bash
export PATH="$HOME/.esp-metal/venv/bin:$PATH"
cd ~/esp-metal
```

`python3 scripts/doctor.py --chip esp32` then says whether everything is there. `make` finds the compiler by itself, also the one of PlatformIO.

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
bash scripts/bench_backup_flash.sh backup "$PORT" esp32 "$MAC" ~/esp32-backup
```

**5. Load it and watch it run.** A new `Hello from my own program` line appears every second. Ctrl+] ends it.

```bash
esptool --chip esp32 --port "$PORT" --no-stub write-flash 0x1000 baremetal/build/ebm_esp32_hello_flash.bin
pyserial-miniterm "$PORT" 115200
```

**6. Put the original firmware back** when you are done, then press the board's reset button. In a new terminal, first repeat the `PORT` and `MAC` lines of step 4.

```bash
bash scripts/bench_backup_flash.sh restore "$PORT" esp32 "$MAC" ~/esp32-backup
```

## Other boards, and your own folder

* **ESP32-S3:** build with `CHIP=s3`, write `esp32s3` for `esp32` in steps 4 to 6, and load `ebm_s3_hello_flash.bin` at `0x0`.
* **ESP32-C3:** the same with `c3` and `esp32c3`, and in step 1 `--chip c3`.
* **Arm Linux:** the same commands.
* **Not for** boards with secure boot or flash encryption, or the Heltec V4.3, whose own firmware [transmits by itself](RF_EVIDENCE.md#transmit-protection).
* **Your own folder:** `bash scripts/new_app.sh ~/my-program --chip esp32 --template starter` makes one, with `main.c`, a Makefile and the commands for your chip. Without arguments it lists all templates.

## From the browser instead of step 5

Back up first. Open `web/index.html` in desktop Chrome, also offline. Under **Advanced**, choose your `.bin`, press **Flash Permanently** and pick the port. **Run in RAM** is for an image built with `TARGET=ram` and leaves the flash alone. The log shows what your program prints. [Boards that were loaded this way](BENCH_RESULTS.md#loading-a-board-from-chrome)

If the page says that the connection ended, run `stty -F "$PORT" min 1`, or unplug the board and plug it in again. On Linux, esptool can leave the port in a state that Chrome does not accept.

## If it does not work

* **No port:** many USB cables only charge. On Ubuntu 22.04, `sudo apt remove brltty` frees boards with a CH340 chip.
* **Several boards with the same port name:** use their names in `/dev/serial/by-path/` for `PORT`.
* **Backup too slow:** put `ESPTOOL_BAUD=460800` in front of the command. That is up to four times faster, but on some boards with a CP2102 USB chip it stops partway, depending on what the flash contains.
* **The first lines repeat thousands of times** right after step 5: that is the same USB chip, and it ends after a second or two. A program of your own should [wait 0.3 s first](../bench/README.md#load-an-image-for-a-program-of-your-own).
* **No connection:** hold the board's BOOT button while esptool says `Connecting`.
* **Output ends at `TEMP_STOP`:** the chip is too hot, or its temperature sensor gives no usable value.

**Next:** [what you can build on, and what is missing](DEVELOPER_CAPABILITIES.md), [functions you can call](../baremetal/core/ebm.h), [example programs](../baremetal/README.md)
