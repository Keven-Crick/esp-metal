# SPDX-License-Identifier: MIT OR Apache-2.0
"""One ESP32 board on the bench: find it by identity, lock it, and run esptool on it alone.

A tty number is not an identity: it changes when a board is replugged or power-cycled, and a protected
board can come back on a number that used to be ours. So a board file names the port by USB serial or
USB path, and the chip MAC is checked again in the output of every esptool command.
"""
import contextlib
import fcntl
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
KEEP = ["--flash_mode", "keep", "--flash_freq", "keep", "--flash_size", "keep"]
SECTOR = 0x1000
MAC_RE = re.compile(r"^(?:BASE )?MAC:\s*([0-9a-fA-F:]{17})\s*$", re.M)


class Refused(RuntimeError):
    """The board is not in the state the bench requires, so nothing was done to it."""


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        while block := f.read(1 << 20):
            digest.update(block)
    return digest.hexdigest()


class Board:
    def __init__(self, spec_path, logdir):
        spec = json.loads(Path(spec_path).read_text())
        self.name, self.chip, self.mac = spec["name"], spec["chip"], spec["mac"].lower()
        self.port, self.usb = spec["port"], spec["usb"]
        self.flash_bytes, self.baud = spec["flash_bytes"], str(spec["baud"])
        self.locks = spec["locks"]
        self.backup, self.backup_sha256 = spec.get("backup"), spec.get("backup_sha256")
        self.python = spec["python"]
        # Only for a board whose stock firmware transmits by itself: what its flash starts with between tests.
        self.silent, self.silent_sha256 = spec.get("silent_image"), spec.get("silent_image_sha256")
        self.logdir = Path(logdir)
        self.logdir.mkdir(parents=True, exist_ok=True)
        self._fds = []

    @property
    def tty(self):
        return os.path.realpath(self.port)

    def check_usb(self):
        """The node behind our port name must be the USB device in the board file."""
        if not Path(self.port).is_char_device():
            raise Refused(f"{self.name}: no serial device at {self.port}")
        out = subprocess.run(["udevadm", "info", "-q", "property", "-n", self.port], capture_output=True, text=True).stdout
        props = dict(line.split("=", 1) for line in out.splitlines() if "=" in line)
        want = {"ID_VENDOR_ID": self.usb["vid"], "ID_MODEL_ID": self.usb["pid"],
                "ID_SERIAL_SHORT": self.usb["serial"]}
        for key, value in want.items():
            if props.get(key, "").lower() != value.lower():
                raise Refused(f"{self.name}: {key} is {props.get(key)!r}, expected {value!r}")

    def node(self):
        """The number of the device file behind our port name. Linux makes a new file each time a board comes to USB."""
        try:
            return os.stat(self.port).st_ino
        except FileNotFoundError:
            return None

    def check_idle(self):
        users = subprocess.run(["fuser", self.tty], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True).stdout.split()
        if set(users) - {str(os.getpid())}:  # a recorder may hold the port open itself while it loads an image
            raise Refused(f"{self.name}: another process has {self.tty} open")

    def wait_idle(self, timeout_s=30, old_node=None):
        """After a re-plug the system may probe the new port for a few seconds; wait for it to let go.

        old_node: what node() said before a reset that takes the board off USB, so that the old port cannot pass for the new one.
        """
        end = time.monotonic() + timeout_s
        while True:
            try:
                self.check_usb()
                if old_node and self.node() in (old_node, None):
                    raise Refused(f"{self.name}: has not come back to USB after its reset")
                return self.check_idle()
            except Refused:
                if time.monotonic() > end:
                    raise
                time.sleep(0.2)

    @contextlib.contextmanager
    def locked(self):
        """Hold the board's own lock, the one every team uses for it. Never waits for another owner."""
        self.check_usb()
        tty = self.tty
        try:
            for path in self.locks:
                fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o664)
                self._fds.append(fd)
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    raise Refused(f"{self.name}: {path} is held by someone else") from None
            self.check_usb()
            if self.tty != tty:
                raise Refused(f"{self.name}: port moved from {tty} to {self.tty} while locking")
            self.check_idle()
            yield self
        finally:
            while self._fds:
                os.close(self._fds.pop())

    def esptool(self, tag, *command, before="default_reset", after="no_reset", stub=True, timeout=900):
        """Run one esptool command on this board; return its output once the chip MAC matches."""
        self.check_usb()
        self.check_idle()
        argv = [self.python, "-B", str(HERE / "one_port_esptool.py"), "--port", self.port,
                "--vid", self.usb["vid"], "--pid", self.usb["pid"], "--",
                "--chip", self.chip, "--baud", self.baud, "--before", before, "--after", after]
        argv += [] if stub else ["--no-stub"]
        argv += [str(part) for part in command]
        log = self.logdir / f"{self.name}.{tag}.log"
        try:
            with open(log, "w") as f:
                code = subprocess.run(argv, stdout=f, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            raise RuntimeError(f"{self.name}: esptool {tag} did not finish in {timeout} s; see {log}") from None
        text = log.read_text(errors="replace")
        if code:
            raise RuntimeError(f"{self.name}: esptool {tag} failed ({code}); see {log}\n{text[-800:]}")
        found = MAC_RE.search(text)
        if not found or found.group(1).lower() != self.mac:
            raise Refused(f"{self.name}: chip MAC {found and found.group(1)} is not {self.mac}; see {log}")
        return text

    def power_up_voltage(self):
        """Put the core voltage of an ESP32-S3 or C3 back to what it is after power-up. The chip stays in its loader.

        A USB reset keeps the voltage that the last firmware set. After stock firmware, which raises it, an image that
        forgets to do so would still run here, and stop only at somebody's real power-up.
        """
        if self.chip not in ("esp32s3", "esp32c3"):
            return None
        import esptool
        self.check_usb()
        self.check_idle()
        esp = esptool.detect_chip(self.port, connect_attempts=7)
        try:
            mac = ":".join(f"{x:02x}" for x in esp.read_mac())
            if mac != self.mac:
                raise Refused(f"{self.name}: chip MAC {mac} is not {self.mac}")
            bus = 0x6000E000  # the chip's internal analog bus: block | register << 8 | data << 16, bit 24: write
            esp.write_reg(bus + 0x44, (esp.read_reg(bus + 0x44) | 0x7FFF00) & ~(1 << 14))
            esp.write_reg(bus + 0x48, esp.read_reg(bus + 0x48) | 1 << 10)
            for register in (4, 6):  # regulators of the RTC part and of the core, both at code 24
                esp.write_reg(bus, 0x6D | register << 8 | 0x98 << 16 | 1 << 24)
            esp.write_reg(bus, 0x6D | 6 << 8)
            code = esp.read_reg(bus) >> 16 & 0xFF
        finally:
            esp._port.close()
        if code != 0x98:
            raise RuntimeError(f"{self.name}: the core voltage was not set, register reads {code:#04x}")
        return "as after power-up"

    def read_flash(self, tag, dest):
        """Read the whole flash to dest. esptool checks the chip's own MD5 of the data. Returns the SHA-256."""
        dest = Path(dest)
        dest.unlink(missing_ok=True)
        self.esptool(tag, "read_flash", "0x0", hex(self.flash_bytes), dest)
        if dest.stat().st_size != self.flash_bytes:
            raise RuntimeError(f"{self.name}: read {dest.stat().st_size} bytes, expected {self.flash_bytes}")
        return sha256(dest)

    def resting_flash(self):
        """What the flash holds between tests: stock, or stock with the silent image over its start.

        The silent image takes the bootloader's place, so stock firmware that transmits cannot start, not even
        after a power loss. The rest of stock stays as it is.
        """
        def checked(path, expected):
            data = Path(path).read_bytes()
            if hashlib.sha256(data).hexdigest() != expected:
                raise Refused(f"{self.name}: {path} does not match its recorded hash")
            return data
        if not self.backup:
            raise Refused(f"{self.name}: its board file names no backup, so nothing may be written to it")
        stock = checked(self.backup, self.backup_sha256)
        if not self.silent:
            return stock
        image = checked(self.silent, self.silent_sha256)
        image += b"\xff" * (-len(image) % SECTOR)  # flash is erased in whole sectors
        return image + stock[len(image):]

    def check(self):
        """Stop unless the whole flash is as it should be between tests, by the chip's own checksum. Takes seconds."""
        whole = self.logdir / f"{self.name}.whole.bin"
        try:
            whole.write_bytes(self.resting_flash())
            self.esptool("check", "verify_flash", *KEEP, "0x0", whole)
        finally:
            whole.unlink(missing_ok=True)

    def restart(self):
        """Reset the board into its own flash. esptool stops before the reset if the silent image is not there.

        On the ESP32-C5 a USB reset can leave the internal bus stuck, and then nothing starts from flash any more. There
        the watchdog resets the whole chip, bus included. That takes the board off USB for a moment. This returns when it is back,
        or whoever uses it next would find no port.
        """
        check = ["verify_flash", *KEEP, "0x0", self.silent] if self.silent else ["read_mac"]
        whole, node = self.chip == "esp32c5", self.node()
        self.esptool("restart", *check, stub=not whole, after="watchdog_reset" if whole else "hard_reset", timeout=60)
        if whole:
            self.wait_idle(old_node=node)

    def restore(self, head_bytes=0x10000):
        """Put the resting flash back, check the whole of it by the chip's own checksum, then restart the board.

        Test images only ever overwrite the first head_bytes, so those are written first, and everything only if
        the check still fails. Before a board is given back, custody.py also reads it out and compares every byte.
        """
        rest, part = self.resting_flash(), self.logdir / f"{self.name}.part.bin"
        try:
            for tag, length in (("restore", head_bytes), ("restore_all", len(rest))):
                part.write_bytes(rest[:length])
                self.esptool(tag, "write_flash", *KEEP, "0x0", part)
                try:
                    self.check()
                    break
                except RuntimeError:
                    if length == len(rest):
                        raise
        finally:
            part.unlink(missing_ok=True)
        self.restart()
        return {"restored": True, "flash": "silent image over stock" if self.silent else "stock",
                "flash_sha256": hashlib.sha256(rest).hexdigest(), "proof": "checksum of the whole flash, computed by the chip"}


def utc():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def say(*parts):
    sys.stdout.write(" ".join(map(str, (utc(), *parts))) + "\n")  # one write, so that lines from threads stay whole
    sys.stdout.flush()
