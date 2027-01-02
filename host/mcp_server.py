#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Pure-stdlib Gated USB MCP Server (JSON-RPC 2.0 over stdio) for esp-metal.

Exposes a lean static 3-tool tools/list (find, run, board_status) to preserve prompt-prefix
caching while gating the full ESP32 bench RPC, EBM1 capture-handle store, and reproducible
firmware lifecycle behind strict validation, OS-level flock+TIOCEXCL serial locking, and
stdout-pure stdio framing. Zero external pip dependencies on POSIX.
"""

from __future__ import annotations

import argparse
import atexit
import base64
import errno
import hashlib
import json
import os
import random
import re
import select
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Callable

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None

try:
    import termios
except ImportError:  # pragma: no cover - non-POSIX fallback
    termios = None

_HOST_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _HOST_DIR.parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))

import ebm_stream  # noqa: E402
from mcp_captures import (  # noqa: E402
    CaptureStore,
    DEFAULT_OUTPUT_LIMIT_BYTES,
    verify_ebm1_stream,
)
from mcp_catalog import (  # noqa: E402
    CHIP_NORMALIZE,
    FLASH_OFFSETS,
    RAM_ONLY,
    ROM_CHIP_IDS,
    SERVER_INSTRUCTIONS,
    TOP_LEVEL_TOOLS,
    load_firmware_catalog_data,
    my_app,
    new_app_command,
    query_firmware_catalog,
    resolve_tool,
    search_catalog,
    suggest_tools,
    validate_arguments,
)

PROTOCOL_VERSION = "2024-11-05"
SERVER_INFO = {"name": "esp-metal-mcp", "version": "0.3.1"}

_STABLE_PORT_RE = re.compile(r"^/dev/serial/by-(id|path)/[^/]+$")
_MACOS_PORT_RE = re.compile(r"^/dev/cu\.[^/]+$")
# The names of USB serial ports on macOS, as in scripts/doctor.py. Bluetooth and the debug console are /dev/cu.* as well.
_MACOS_USB_PORTS = ("cu.usb*", "cu.wchusb*", "cu.SLAB*")
_PTY_PORT_RE = re.compile(r"^/dev/pts/[0-9]+$")
_BARE_TTY_RE = re.compile(r"^/dev/tty(ACM|USB)[0-9]+$")
_SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")
_MAC_RE = re.compile(r"^(?:BASE )?MAC:\s*([0-9a-fA-F:]{17})\s*$", re.M)
_EXACT_MAC_RE = re.compile(r"^([0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}$")
_APP_NAME_RE = re.compile(r"^[a-z0-9_]+$")
_SAFE_OUT_DIR_RE = re.compile(r"^[A-Za-z0-9._/@+-]+$")

_KNOWN_USB_HINTS = {
    ("303a", "1001"): "Espressif USB-Serial/JTAG",
    ("303a", "0002"): "Espressif USB-OTG",
    ("10c4", "ea60"): "Silicon Labs CP210x UART Bridge",
    ("1a86", "7523"): "WCH CH340 UART Bridge",
    ("1a86", "55d4"): "WCH CH9102 UART Bridge",
    ("0403", "6001"): "FTDI FT232 UART Bridge",
}

_PROC_LOCKS = Path("/proc/locks")  # only on Linux. Without it, nothing says who has a port

_ACTIVE_TRANSPORTS: set[PosixSerialTransport] = set()
_CLEANUP_REGISTERED = False


def crc32c(data: bytes) -> int:
    return ebm_stream.crc32c(data)


def verify_ebm1_bytes(raw: bytes) -> tuple[int, list[int]]:
    """Verify a finite EBM1 v1 stream + CLOSE frame; fail closed on corruption."""
    frames, samples, _wire = verify_ebm1_stream(raw)
    return frames, samples


class DeviceBusyError(OSError):
    """Raised fail-closed when another program holds flock or TIOCEXCL on a serial port, or has it open without a lock."""

    def __init__(
        self,
        port: str,
        realpath: str,
        holder: dict[str, Any] | None = None,
        reason: str = "Another program is using it.",
    ):
        super().__init__(errno.EBUSY, reason)
        self.port = port
        self.realpath = realpath
        self.holder = holder
        self.reason = reason

    def __str__(self) -> str:
        who = f" PID {self.holder['pid']}, {self.holder['comm']}" if self.holder else ""
        return f"{self.port} is busy. {self.reason}{who}"


class SerialTimeoutError(TimeoutError):
    """Raised on serial sync/RPC timeout with partial progress details."""

    def __init__(self, message: str, timeout_s: float, partial_progress: dict[str, Any] | None = None):
        super().__init__(message)
        self.timeout_s = timeout_s
        self.partial_progress = partial_progress or {}


def _read_small_text(path: Path) -> str | None:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return None


def _proc_comm(pid: int) -> str | None:
    return _read_small_text(Path(f"/proc/{pid}/comm"))


def _inspect_proc_locks(realpath: str) -> list[dict[str, Any]]:
    """Read-only check of Linux /proc/locks for flock/POSIX locks matching realpath's dev:inode."""
    if not _PROC_LOCKS.is_file():
        return []
    try:
        st = os.stat(realpath)
    except OSError:
        return []
    want = (os.major(st.st_dev), os.minor(st.st_dev), st.st_ino)
    holders: list[dict[str, Any]] = []
    try:
        text = _PROC_LOCKS.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 6 or parts[1] == "->":
            continue
        dev_ino = parts[5].split(":")
        if len(dev_ino) != 3:
            continue
        try:
            key = (int(dev_ino[0], 16), int(dev_ino[1], 16), int(dev_ino[2], 10))
            pid = int(parts[4])
        except ValueError:
            continue
        if key == want:
            holders.append({"pid": pid, "comm": _proc_comm(pid), "lock_type": parts[1]})
    return holders


def _inspect_proc_openers(realpath: str, skip_pid: int | None = None) -> list[dict[str, Any]]:
    """Best-effort read-only scan of /proc/<pid>/fd symlinks without opening the target tty."""
    proc = Path("/proc")
    if not proc.is_dir():
        return []
    openers: list[dict[str, Any]] = []
    seen_pids: set[int] = set()
    try:
        entries = os.listdir("/proc")
    except OSError:
        return []
    for name in entries:
        if not name.isdigit():
            continue
        pid = int(name)
        if skip_pid is not None and pid == skip_pid:
            continue
        fd_dir = f"/proc/{pid}/fd"
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd_name in fds:
            try:
                target = os.readlink(f"{fd_dir}/{fd_name}")
            except OSError:
                continue
            if target == realpath:
                if pid not in seen_pids:
                    seen_pids.add(pid)
                    openers.append({"pid": pid, "comm": _proc_comm(pid)})
                break
    return openers


def _read_sysfs_usb(realpath: str) -> dict[str, Any]:
    """Read USB VID/PID/serial/product purely from /sys/class/tty without opening the serial device."""
    tty_name = os.path.basename(realpath)
    dev_dir = Path("/sys/class/tty") / tty_name / "device"
    if not dev_dir.exists():
        return {}
    cur = dev_dir.resolve()
    for _ in range(6):
        vid = _read_small_text(cur / "idVendor")
        pid = _read_small_text(cur / "idProduct")
        if vid and pid:
            vid_l, pid_l = vid.lower(), pid.lower()
            info: dict[str, Any] = {
                "vid": vid_l,
                "pid": pid_l,
                "serial": _read_small_text(cur / "serial"),
                "manufacturer": _read_small_text(cur / "manufacturer"),
                "product": _read_small_text(cur / "product"),
            }
            hint = _KNOWN_USB_HINTS.get((vid_l, pid_l))
            if hint:
                info["usb_hint"] = hint
            return {k: v for k, v in info.items() if v is not None}
        if cur.parent == cur:
            break
        cur = cur.parent
    return {}


def _lock_port(port: str) -> int | None:
    """Open a serial port and lock it, first with flock, then with TIOCEXCL, so that nobody else can open it.

    Raises DeviceBusyError if another program has it locked, or already had it open without a lock, as far as /proc shows that.
    Leaves the terminal settings alone, so a port that turns out to be busy is not disturbed. Returns None on Windows, where
    an open port is exclusive anyway.
    """
    if fcntl is None or termios is None:  # pragma: no cover - non-POSIX fallback
        return None
    fd = -1
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
        except OSError as exc:
            if exc.errno not in (errno.ENOTTY, errno.EINVAL, errno.EOPNOTSUPP):
                raise
    except OSError as exc:
        if fd >= 0:
            os.close(fd)
        if exc.errno not in (errno.EBUSY, errno.EAGAIN, errno.EWOULDBLOCK):
            raise
        realpath = os.path.realpath(port)
        holders = _inspect_proc_locks(realpath) or _inspect_proc_openers(realpath, skip_pid=os.getpid())
        how = "TIOCEXCL/EBUSY" if exc.errno == errno.EBUSY else "flock contention"
        raise DeviceBusyError(
            port, realpath, holders[0] if holders else None, f"Another program is using it ({how})."
        ) from None
    # Nobody can open the port any more, but somebody may have had it open before, without a lock.
    realpath = os.path.realpath(port)
    others = [h for h in _inspect_proc_locks(realpath) if h["pid"] != os.getpid()]
    others = others or _inspect_proc_openers(realpath, skip_pid=os.getpid())
    if others:
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)  # it would stay for as long as the other program has the port open
        except OSError:
            pass
        os.close(fd)
        raise DeviceBusyError(port, realpath, others[0], "Another program is using it (device open).")
    return fd


def _unlock_port(fd: int) -> None:
    """Set VMIN=1 (like 'stty min 1', so that Chrome's Web Serial keeps seeing the port), then unlock and close it.

    Only for a port from _lock_port(), which no other program has open: tcflush() throws away what anybody has sent.
    """
    try:
        termios.tcflush(fd, termios.TCOFLUSH)  # what the board has not read. Otherwise close() waits up to 30 s for it
        attrs = termios.tcgetattr(fd)
        attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except (OSError, termios.error):
        pass  # the board is gone
    try:
        fcntl.ioctl(fd, termios.TIOCNXCL)
        fcntl.flock(fd, fcntl.LOCK_UN)
    except OSError:
        pass
    try:
        os.close(fd)
    except OSError:
        pass


class _PortLock:
    """A port that stays locked for a whole firmware call, across all its esptool runs, until the end of `with`.

    A board that leaves USB takes the lock with it. When it is back, fd() opens and locks the port again, or raises
    DeviceBusyError if another program was faster.
    """

    def __init__(self, port: str):
        self.port = port
        self._fd: int | None = None
        self._lock()

    def _lock(self) -> None:
        fd = _lock_port(self.port)
        if fd is None:  # pragma: no cover - non-POSIX fallback
            return
        try:
            # Until esptool sets up the port, an echo would send the board's own output back to it.
            attrs = termios.tcgetattr(fd)
            attrs[3] &= ~termios.ECHO
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except termios.error as exc:
            _unlock_port(fd)
            raise OSError(*exc.args) from None
        self._fd = fd

    def fd(self) -> int | None:
        """The locked descriptor, or None on Windows."""
        if self._fd is not None:
            try:
                termios.tcgetattr(self._fd)
            except termios.error:
                os.close(self._fd)
                self._fd = None
                self._lock()
        return self._fd

    def __enter__(self) -> _PortLock:
        return self

    def __exit__(self, *_exc: Any) -> None:
        try:
            fd = self.fd()  # esptool leaves VMIN=0 on a port that it opened again, too
        except OSError:
            return  # the board is gone, or somebody else has the port now
        if fd is not None:
            self._fd = None
            _unlock_port(fd)


def _cleanup_all_transports() -> None:
    for tx in list(_ACTIVE_TRANSPORTS):
        try:
            tx.close()
        except Exception:
            pass


def _register_cleanup_once() -> None:
    global _CLEANUP_REGISTERED
    if _CLEANUP_REGISTERED:
        return
    _CLEANUP_REGISTERED = True
    atexit.register(_cleanup_all_transports)


def _install_signal_handlers() -> None:
    def _on_signal(signum: int, _frame: Any) -> None:
        _cleanup_all_transports()
        raise SystemExit(128 + signum)

    for sig_name in ("SIGTERM", "SIGINT"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            try:
                signal.signal(sig, _on_signal)
            except (ValueError, OSError):
                pass


def _validate_port_path(port: str, *, allow_pty: bool = False) -> str | None:
    """Return error reason if port path is unsafe or non-stable; None if acceptable."""
    if not isinstance(port, str) or not port or "\x00" in port or ".." in Path(port).parts:
        return "port path must be a clean absolute path without '..'"
    if _STABLE_PORT_RE.fullmatch(port) or _MACOS_PORT_RE.fullmatch(port):
        return None
    if allow_pty and _PTY_PORT_RE.fullmatch(port):
        return None
    if _BARE_TTY_RE.fullmatch(port):
        return (
            f"bare tty path {port!r} is refused because tty numbers change on replug/reset; "
            "bind strictly by /dev/serial/by-id/... or /dev/serial/by-path/... (call board_status())."
        )
    return (
        f"port {port!r} is none of /dev/serial/by-id/..., /dev/serial/by-path/... and, on macOS, /dev/cu.*; "
        "call board_status() to see the ports that are there."
    )


class PosixSerialTransport:
    """Zero-dependency POSIX termios transport with flock + TIOCEXCL exclusivity and VMIN=1 restore."""

    def __init__(self, port: str, baud: int = 115200, timeout_s: float = 3.0):
        self.port = port
        self.realpath = os.path.realpath(port)
        self.baud = baud
        self.timeout_s = timeout_s
        self._buf = bytearray()
        self.boot_lines: list[str] = []
        self._synced = False
        self.chip: str | None = None
        self.cpu_mhz: int | None = None
        self.fd = -1
        self._ser = None

        _register_cleanup_once()

        if termios is None:  # pragma: no cover - non-POSIX fallback
            import serial
            self._ser = serial.Serial(port, baudrate=baud, timeout=0.05)
        else:
            self.fd = _lock_port(port)
            try:
                attrs = termios.tcgetattr(self.fd)
                spd = getattr(termios, f"B{baud}", termios.B115200)
                attrs[0], attrs[1], attrs[3] = 0, 0, 0
                attrs[2] = (termios.CS8 | termios.CREAD | termios.CLOCAL) & ~termios.HUPCL
                attrs[4], attrs[5] = spd, spd
                attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
                termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            except Exception:
                self.close()
                raise

        _ACTIVE_TRANSPORTS.add(self)
        self._drain_initial(0.15)

    def _read_some(self, wait_s: float) -> bytes:
        if self._ser is not None:  # pragma: no cover
            return self._ser.read(4096)
        r, _, _ = select.select([self.fd], [], [], max(0.005, wait_s))
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def _write_all(self, data: bytes) -> None:
        if self._ser is not None:  # pragma: no cover
            self._ser.write(data)
            self._ser.flush()
            return
        sent = 0
        while sent < len(data):
            _, w, _ = select.select([], [self.fd], [], self.timeout_s)
            if not w:
                raise SerialTimeoutError(
                    "serial write timeout",
                    self.timeout_s,
                    {"stage": "write", "bytes_sent": sent, "bytes_total": len(data)},
                )
            sent += os.write(self.fd, data[sent:])

    def _drain_initial(self, wait_s: float) -> None:
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            chunk = self._read_some(end - time.monotonic())
            if not chunk:
                break
            self._buf.extend(chunk)
        while b"\n" in self._buf:
            ln, _, rest = self._buf.partition(b"\n")
            self._buf = bytearray(rest)
            s = ln.decode("utf-8", errors="replace").strip()
            if s:
                self.boot_lines.append(s)

    def sync(self) -> None:
        """Ping until one answer arrives whole, once per open port, ignoring CP2102 stale echoes."""
        deadline = time.monotonic() + self.timeout_s
        attempts = 0
        while not self._synced:
            left = deadline - time.monotonic()
            if left <= 0:
                raise SerialTimeoutError(
                    f"no answer from {self.port} within {self.timeout_s:g} s. Is mcp_rpc running on the board?",
                    self.timeout_s,
                    {
                        "stage": "sync_ping",
                        "attempts": attempts,
                        "boot_lines": self.boot_lines[-10:],
                        "buffered_bytes": len(self._buf),
                    },
                )
            attempts += 1
            ping = {"id": random.randrange(1 << 30, 1 << 31), "op": "ping"}
            try:
                reply = self._request(ping, min(0.5, left), skip_damaged=True)
                self._synced = True
                if isinstance(reply.get("chip"), str):
                    self.chip = reply["chip"]
                if isinstance(reply.get("mhz"), int):
                    self.cpu_mhz = reply["mhz"]
            except TimeoutError:
                pass

    def rpc(self, payload: dict[str, Any]) -> dict[str, Any]:
        return self._request(payload, self.timeout_s)

    def _request(self, payload: dict[str, Any], timeout_s: float, skip_damaged: bool = False) -> dict[str, Any]:
        self._write_all((json.dumps(payload, separators=(",", ":")) + "\n").encode("ascii"))
        want_id = payload.get("id")
        deadline = time.monotonic() + timeout_s
        lines_seen = 0
        while time.monotonic() < deadline:
            while b"\n" in self._buf:
                ln, _, rest = self._buf.partition(b"\n")
                self._buf = bytearray(rest)
                text = ln.decode("utf-8", errors="replace").strip()
                lines_seen += 1
                if not text.startswith("{"):
                    if text:
                        self.boot_lines.append(text)
                    continue
                try:
                    obj = json.loads(text)
                except json.JSONDecodeError:
                    if skip_damaged:
                        continue
                    raise
                if want_id is None or obj.get("id") == want_id:
                    return obj
            chunk = self._read_some(min(0.05, max(0.005, deadline - time.monotonic())))
            if chunk:
                self._buf.extend(chunk)
        raise SerialTimeoutError(
            f"serial reply timeout for id={want_id}",
            timeout_s,
            {
                "stage": "rpc_reply",
                "want_id": want_id,
                "lines_seen": lines_seen,
                "buffered_bytes": len(self._buf),
                "boot_lines": self.boot_lines[-5:],
            },
        )

    def close(self) -> None:
        _ACTIVE_TRANSPORTS.discard(self)
        if self._ser is not None:  # pragma: no cover
            try:
                self._ser.close()
            finally:
                self._ser = None
            return
        if self.fd >= 0:
            fd, self.fd = self.fd, -1
            _unlock_port(fd)


def _compute_actual_scope_rate(chip: str, requested_rate_hz: int, cpu_mhz: int | None = None) -> float:
    """Compute exact hardware-programmed sample rate from firmware divider math."""
    norm = CHIP_NORMALIZE.get((chip or "").lower(), "")
    if norm == "esp32":
        mhz = cpu_mhz if (isinstance(cpu_mhz, int) and cpu_mhz > 0) else 160
        step_cyc = max(1, (mhz * 1_000_000) // requested_rate_hz)
        return round((mhz * 1_000_000.0) / step_cyc, 2)
    timer_target = max(30, min(250, 2_500_000 // requested_rate_hz))
    return round(2_500_000.0 / timer_target, 2)


_ESP_FLASH_XIP_RANGES: dict[str, tuple[tuple[int, int], ...]] = {
    "esp32": ((0x3F400000, 0x3F800000), (0x400D0000, 0x40400000)),
    "c3": ((0x3C000000, 0x3E000000), (0x42000000, 0x44000000)),
    "s3": ((0x3C000000, 0x3E000000), (0x42000000, 0x44000000)),
    "c5": ((0x42000000, 0x44000000),),
    "c6": ((0x42000000, 0x44000000),),
    "p4": ((0x40000000, 0x44000000),),
}


def _validate_esp_rom_v2_image(
    data: bytes,
    chip: str,
    *,
    expect_mode: str,
    allow_sram_only_flash: bool = False,
) -> str | None:
    """Validate 24-byte ESP ROM v2 header, chip_id, segment table, checksum/SHA-256, and RAM vs flash mode."""
    if len(data) < 24:
        return f"image too short for 24-byte ESP ROM v2 header ({len(data)} bytes)"

    (
        magic,
        seg_count,
        _spi_mode,
        _spi_size_freq,
        entry,
        _wp_pin,
        chip_id,
        _min_rev_legacy,
        _min_rev_full,
        _max_rev_full,
        hash_appended,
    ) = struct.unpack_from("<4BIB3xHBHH4xB", data, 0)

    if magic != 0xE9:
        return f"invalid ESP ROM v2 image magic {magic:#04x} (expected 0xe9)"

    expected_cid = ROM_CHIP_IDS.get(chip.lower())
    if expected_cid is not None and chip_id != expected_cid:
        return f"ESP ROM v2 chip_id mismatch: image has chip_id={chip_id}, expected {expected_cid} for {chip}"

    if seg_count == 0 or seg_count > 16:
        return f"invalid ESP ROM v2 segment count {seg_count} (expected 1..16)"

    if hash_appended not in (0, 1):
        return f"invalid ESP ROM v2 hash_appended flag {hash_appended} (expected 0 or 1)"

    if entry == 0 or (entry & 1) != 0:
        return f"invalid ESP ROM v2 entry point {entry:#x}"

    norm = CHIP_NORMALIZE.get(chip.lower(), chip.lower())
    xip_ranges = _ESP_FLASH_XIP_RANGES.get(norm, ())

    pos = 24
    xor = 0xEF
    has_flash_segment = False
    for idx in range(seg_count):
        if pos + 8 > len(data):
            return f"truncated ESP ROM v2 segment {idx} header"
        load_addr, seg_len = struct.unpack_from("<II", data, pos)
        pos += 8
        if seg_len == 0 or seg_len % 4 != 0 or pos + seg_len > len(data):
            return f"invalid ESP ROM v2 segment {idx} (load_addr={load_addr:#x}, len={seg_len})"
        if any(lo <= load_addr < hi for lo, hi in xip_ranges):
            has_flash_segment = True
        for b in data[pos : pos + seg_len]:
            xor ^= b
        pos += seg_len

    pad_len = (-1 - pos) % 16
    checksum_pos = pos + pad_len
    digest_len = 32 if hash_appended == 1 else 0
    digest_end = checksum_pos + 1 + digest_len
    if digest_end > len(data):
        return "truncated ESP ROM v2 checksum/SHA-256 footer"

    got_xor = data[checksum_pos]
    if got_xor != xor:
        return f"ESP ROM v2 XOR checksum mismatch: got {got_xor:#04x}, expected {xor:#04x}"

    if hash_appended == 1:
        got_digest = data[checksum_pos + 1 : digest_end]
        exp_digest = hashlib.sha256(data[: checksum_pos + 1]).digest()
        if got_digest != exp_digest:
            return "ESP ROM v2 appended SHA-256 digest mismatch"

    has_xip_tail = len(data) > digest_end
    if expect_mode == "flash":
        if not has_flash_segment and not has_xip_tail and not allow_sram_only_flash:
            return (
                "refused to flash RAM-only image (all segments target internal SRAM with no flash XIP payload "
                "after the ROM v2 digest)"
            )
    elif expect_mode == "ram":
        if has_flash_segment or has_xip_tail:
            return "refused to RAM-load flash XIP image via firmware_load_ram (use a TARGET=ram image)"
    return None


OTG_FLASH_REFUSED = "otg_stream only runs from RAM: " + RAM_ONLY["s3", "otg_stream"]


def _is_otg_stream(path: Path, data: bytes = b"") -> bool:
    return "otg_stream" in path.name.lower() or b"otg_failed" in data  # the second is a message of this program only


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1 << 20):
            h.update(chunk)
    return h.hexdigest()


class EspMcpServer:
    """Gated pure-stdlib MCP server with static 3-tool tools/list and lazy serial opening."""

    def __init__(
        self,
        transport: Any = None,
        *,
        default_port: str | None = None,
        baud: int = 115200,
        timeout_s: float = 3.0,
        capture_store: CaptureStore | None = None,
        repo_root: Path | None = None,
        dev_root: Path | None = None,
        output_limit_bytes: int = DEFAULT_OUTPUT_LIMIT_BYTES,
        transport_factory: Callable[[str, int, float], Any] | None = None,
        subprocess_runner: Callable[..., subprocess.CompletedProcess] | None = None,
    ):
        self._injected_transport = transport
        self.default_port = default_port
        self.baud = baud
        self.timeout_s = timeout_s
        self.capture_store = capture_store if capture_store is not None else CaptureStore()
        self.repo_root = Path(repo_root) if repo_root is not None else _REPO_ROOT
        self.dev_root = Path(dev_root) if dev_root is not None else Path("/dev")
        self.output_limit_bytes = int(output_limit_bytes)
        self._transport_factory = transport_factory or (
            lambda port, b, t: PosixSerialTransport(port, baud=b, timeout_s=t)
        )
        self._subprocess_runner = subprocess_runner or subprocess.run
        self._transports: dict[str, Any] = {}
        self._seq = 0

    @property
    def transport(self) -> Any:
        """Backward-compatible access to injected or active default transport."""
        if self._injected_transport is not None:
            return self._injected_transport
        if self.default_port:
            return self._transports.get(os.path.realpath(self.default_port))
        return None

    def close(self) -> None:
        for key in list(self._transports.keys()):
            tx = self._transports.pop(key, None)
            if tx is not None and hasattr(tx, "close"):
                try:
                    tx.close()
                except Exception:
                    pass
        if self._injected_transport is not None and hasattr(self._injected_transport, "close"):
            try:
                self._injected_transport.close()
            except Exception:
                pass

    def _release_port_if_held(self, port: str) -> None:
        rp = os.path.realpath(port)
        tx = self._transports.pop(rp, None)
        if tx is not None and hasattr(tx, "close"):
            tx.close()

    def _get_transport(self, port: str | None) -> tuple[Any | None, dict[str, Any] | None]:
        if port is None:
            if self._injected_transport is not None:
                return self._injected_transport, None
            if not self.default_port:
                return None, {
                    "ok": False,
                    "code": "invalid_arguments",
                    "field": "port",
                    "message": "no serial port specified and server was started without --port",
                    "hint": "Call board_status() and pass the port that it gives for your board.",
                }
            port = self.default_port

        bad = _validate_port_path(port, allow_pty=True)
        if bad:
            return None, {
                "ok": False,
                "code": "safety_gate",
                "precondition": bad,
                "port": port,
                "hint": "Call board_status() and pass the port that it gives for your board.",
            }

        rp = os.path.realpath(port)
        existing = self._transports.get(rp)
        if existing is not None:
            return existing, None

        try:
            tx = self._transport_factory(port, self.baud, self.timeout_s)
        except OSError as exc:
            return None, self._open_error(port, exc)
        self._transports[rp] = tx
        return tx, None

    @staticmethod
    def _busy_error(
        port: str,
        realpath: str,
        holder: dict[str, Any] | None,
        reason: str = "Another program is using it.",
    ) -> dict[str, Any]:
        return {
            "ok": False,
            "code": "device_busy",
            "port": port,
            "realpath": realpath,
            "holder": holder,
            "message": f"{port} is busy: {reason}",
            "hint": "Another program is using it. Wait for it to release the port or pick another device via board_status().",
        }

    def _open_error(self, port: str, exc: OSError) -> dict[str, Any]:
        if isinstance(exc, DeviceBusyError):
            return self._busy_error(exc.port, exc.realpath, exc.holder, exc.reason)
        return {
            "ok": False,
            "code": "hardware_error",
            "port": port,
            "message": f"failed to open {port}: {exc.strerror or exc}",
            "hint": "Check board_status() to confirm the board is connected and permissions allow serial access.",
        }

    def _tool_result(self, req_id: Any, payload: dict[str, Any], *, bound: bool = True) -> dict[str, Any]:
        out = self.capture_store.bound_output(payload, self.output_limit_bytes) if bound else payload
        text = json.dumps(out, separators=(",", ":"), ensure_ascii=True)
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "content": [{"type": "text", "text": text}],
                "structuredContent": out,
                "isError": not bool(out.get("ok")),
            },
        }

    # ---------------- Top-Level Tool: board_status ----------------

    def _inspect_one_port(self, path_str: str, by_id: list[str], by_path: list[str]) -> dict[str, Any]:
        p = Path(path_str)
        exists = p.exists()
        is_char = p.is_char_device() if exists else False
        rp = os.path.realpath(path_str) if exists else path_str
        usb = _read_sysfs_usb(rp) if exists else {}

        held_self = rp in self._transports
        lock_holders = _inspect_proc_locks(rp) if exists else []
        other_openers = _inspect_proc_openers(rp, skip_pid=os.getpid()) if (exists and not lock_holders) else []

        if held_self:
            lock_state, holder = "held_by_self", {"pid": os.getpid(), "comm": _proc_comm(os.getpid())}
        elif lock_holders:
            lock_state, holder = "locked", lock_holders[0]
        elif other_openers:
            lock_state, holder = "open_by_other", other_openers[0]
        elif exists:
            lock_state, holder = ("free" if _PROC_LOCKS.is_file() else "unknown"), None
        else:
            lock_state, holder = "missing", None

        entry: dict[str, Any] = {
            "port": by_id[0] if by_id else (by_path[0] if by_path else path_str),
            "realpath": rp,
            "exists": exists,
            "is_char_device": is_char,
            "by_id": sorted(by_id),
            "by_path": sorted(by_path),
            "lock_state": lock_state,
            "holder": holder,
        }
        entry.update(usb)
        return entry

    def _handle_board_status(self, arguments: dict[str, Any]) -> dict[str, Any]:
        err = validate_arguments(
            TOP_LEVEL_TOOLS[2]["inputSchema"],
            arguments,
            tool_name="board_status",
            wrap_run=False,
        )
        if err:
            return err

        by_id_dir = self.dev_root / "serial" / "by-id"
        by_path_dir = self.dev_root / "serial" / "by-path"
        grouped: dict[str, dict[str, list[str]]] = {
            str(port): {"by_id": [], "by_path": []} for pattern in _MACOS_USB_PORTS for port in self.dev_root.glob(pattern)
        }

        for kind, folder in (("by_id", by_id_dir), ("by_path", by_path_dir)):
            if folder.is_dir():
                try:
                    names = sorted(os.listdir(folder))
                except OSError:
                    names = []
                for name in names:
                    full = str(folder / name)
                    rp = os.path.realpath(full)
                    slot = grouped.setdefault(rp, {"by_id": [], "by_path": []})
                    slot[kind].append(full)

        if _PROC_LOCKS.is_file():
            note = "Read-only sysfs + /proc/locks inventory; zero serial ports opened or reset."
        elif sys.platform == "win32":
            note = (
                "This server sees no serial ports on Windows, even if a board is connected. Run it in WSL2 and attach the board with "
                "usbipd-win: https://learn.microsoft.com/windows/wsl/connect-usb"
            )
        else:
            note = (
                "Read-only list of the USB serial ports in /dev/cu.*; zero serial ports opened or reset. macOS has no sysfs and no "
                "/proc/locks, so there are no USB IDs here and lock_state is unknown. If another program has locked a port, the tool "
                "that opens it returns device_busy."
            )

        req_port = arguments.get("port")
        if req_port is not None:
            rp = os.path.realpath(req_port) if os.path.exists(req_port) else req_port
            slot = grouped.get(rp, {"by_id": [], "by_path": []})
            info = self._inspect_one_port(req_port, slot["by_id"], slot["by_path"])
            info["requested_port"] = req_port
            if _BARE_TTY_RE.fullmatch(req_port):
                info["warning"] = "Bare tty path is unstable across resets; prefer a by_id or by_path link."
            return {
                "ok": True,
                "read_only": True,
                "default_port": self.default_port,
                "port_info": info,
                "note": note,
            }

        ports = [
            self._inspect_one_port(rp, slot["by_id"], slot["by_path"])
            for rp, slot in sorted(grouped.items())
        ]
        return {
            "ok": True,
            "read_only": True,
            "default_port": self.default_port,
            "open_by_server": sorted(self._transports.keys()),
            "count": len(ports),
            "ports": ports,
            "note": note,
        }

    # ---------------- Top-Level Tool: find ----------------

    def _handle_find(self, arguments: dict[str, Any]) -> dict[str, Any]:
        err = validate_arguments(
            TOP_LEVEL_TOOLS[0]["inputSchema"],
            arguments,
            tool_name="find",
            wrap_run=False,
        )
        if err:
            return err
        return search_catalog(
            arguments["query"],
            category=arguments.get("category", "all"),
            detail=arguments.get("detail"),
        )

    # ---------------- Gated Tool Dispatch ----------------

    def _dispatch_gated(self, name: str, arguments: Any, *, direct_compat: bool = False) -> dict[str, Any]:
        spec = resolve_tool(name)
        if spec is None:
            return {
                "ok": False,
                "code": "unknown_tool",
                "tool": name,
                "message": f"unknown tool: {name!r}",
                "did_you_mean": suggest_tools(str(name)),
                "hint": "Call find(query=...) to discover available tools and schemas.",
            }

        forbid = ("id", "op") if spec.category == "rpc" else ()
        schema = spec.input_schema
        if spec.name == "firmware_build" and not (isinstance(arguments, dict) and "project_dir" in arguments):
            schema = {**schema, "required": ["chip", "app", "target"]}  # only a project of your own names its chip itself
        err = validate_arguments(
            schema,
            arguments,
            tool_name=spec.name,
            forbid_keys=forbid,
            wrap_run=not direct_compat,
        )
        if err:
            return err

        if spec.category == "rpc":
            return self._exec_rpc(spec.name, spec.rpc_op or "", arguments, direct_compat=direct_compat)
        if spec.category == "capture":
            return self._exec_capture(spec.name, arguments)
        if spec.category == "firmware":
            return self._exec_firmware(spec.name, arguments)
        return {
            "ok": False,
            "code": "hardware_error",
            "tool": spec.name,
            "message": f"unhandled tool category: {spec.category}",
        }

    # ---------------- Live Bench Hardware RPC Execution ----------------

    def _exec_rpc(
        self,
        tool_name: str,
        rpc_op: str,
        arguments: dict[str, Any],
        *,
        direct_compat: bool = False,
    ) -> dict[str, Any]:
        if tool_name == "esp_i2c_scan" and arguments["sda"] == arguments["scl"]:
            return {
                "ok": False,
                "code": "invalid_arguments",
                "tool": tool_name,
                "field": "scl",
                "message": "sda and scl must be distinct GPIO pins",
                "accepted_fields": ["hz", "port", "scl", "sda"],
                "valid_shape": {"name": "esp_i2c_scan", "arguments": {"sda": 5, "scl": 6, "hz": 400000}},
                "hint": "Choose two distinct safe GPIO pins for sda and scl.",
            }

        port = arguments.get("port")
        # If caller bound an expected MAC on esp_identify and USB sysfs exposes a MAC serial, verify before opening.
        want_mac = arguments.get("mac")
        if tool_name == "esp_identify" and want_mac:
            check_port = port or self.default_port
            if check_port and os.path.exists(check_port):
                usb = _read_sysfs_usb(os.path.realpath(check_port))
                usb_serial = usb.get("serial")
                if usb_serial and _EXACT_MAC_RE.fullmatch(usb_serial) and usb_serial.lower() != want_mac.lower():
                    return {
                        "ok": False,
                        "code": "safety_gate",
                        "tool": tool_name,
                        "precondition": f"USB serial MAC {usb_serial.lower()} does not match expected {want_mac.lower()}",
                        "port": check_port,
                        "hint": "Call board_status() to select the port whose USB serial matches the target board.",
                    }

        tx, open_err = self._get_transport(port)
        if open_err:
            open_err.setdefault("tool", tool_name)
            return open_err

        try:
            tx.sync()
        except SerialTimeoutError as exc:
            return {
                "ok": False,
                "code": "timeout",
                "tool": tool_name,
                "timeout_s": exc.timeout_s,
                "partial_progress": exc.partial_progress,
                "message": str(exc),
                "hint": "Confirm mcp_rpc is running on the selected board (use firmware_load_ram to load it into RAM).",
            }
        except TimeoutError as exc:
            return {
                "ok": False,
                "code": "timeout",
                "tool": tool_name,
                "timeout_s": self.timeout_s,
                "partial_progress": {"stage": "sync"},
                "message": str(exc),
                "hint": "Confirm mcp_rpc is running on the selected board.",
            }
        except OSError as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "message": f"serial sync I/O error: {exc}",
                "hint": "Check USB connection and board_status().",
            }

        known_chip = arguments.get("chip") or getattr(tx, "chip", None) or "unknown"
        wire_args = {k: v for k, v in arguments.items() if k not in ("port", "mac", "chip")}
        self._seq += 1
        t0 = time.perf_counter()
        try:
            # Caller arguments precede id/op so protocol framing keys can never be overridden.
            reply = tx.rpc({**wire_args, "id": self._seq, "op": rpc_op})
        except SerialTimeoutError as exc:
            return {
                "ok": False,
                "code": "timeout",
                "tool": tool_name,
                "timeout_s": exc.timeout_s,
                "partial_progress": exc.partial_progress,
                "message": str(exc),
                "hint": "Board did not answer in time; check thermal interlock or reset the board.",
            }
        except TimeoutError as exc:
            return {
                "ok": False,
                "code": "timeout",
                "tool": tool_name,
                "timeout_s": self.timeout_s,
                "partial_progress": {"stage": "rpc_reply", "op": rpc_op},
                "message": str(exc),
                "hint": "Board did not answer in time; check USB connection and reset if needed.",
            }
        except (OSError, ValueError) as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "message": f"hardware RPC error: {exc}",
                "hint": "Verify cable integrity and re-run esp_identify.",
            }

        if not isinstance(reply, dict):
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "message": "malformed non-object JSON reply from board",
                "hint": "Re-sync or reload mcp_rpc.",
            }

        reply = dict(reply)
        reply["rtt_ms"] = round((time.perf_counter() - t0) * 1000.0, 3)

        # Cache detected chip identity from WHO1 for downstream scope rate checks.
        if tool_name == "esp_identify" and reply.get("ok"):
            who1 = reply.get("who1")
            if isinstance(who1, dict) and isinstance(who1.get("chip"), str):
                try:
                    tx.chip = who1["chip"]
                except AttributeError:
                    pass

        if tool_name == "esp_scope" and reply.get("ok") and "ebm1_b64" in reply:
            req_rate = int(arguments.get("rate_hz", reply.get("rate_hz", 50000)))
            eff_chip = str(known_chip)
            if reply.get("dma") is False and eff_chip == "unknown":
                eff_chip = "esp32"
            if (
                isinstance(reply.get("timer_hz"), (int, float))
                and isinstance(reply.get("timer_div"), (int, float))
                and reply["timer_div"] > 0
            ):
                actual_rate = round(reply["timer_hz"] / reply["timer_div"], 3)
            else:
                actual_rate = _compute_actual_scope_rate(eff_chip, req_rate, getattr(tx, "cpu_mhz", None))
            try:
                raw = base64.b64decode(reply["ebm1_b64"], validate=True)
                receipt = self.capture_store.save_capture(
                    raw,
                    chip=eff_chip,
                    ch=int(reply.get("ch", arguments.get("ch", 0))),
                    rate_hz=float(reply.get("rate_hz", req_rate)),
                    requested_rate_hz=float(req_rate),
                    actual_rate_hz=actual_rate,
                    stim=int(reply.get("stim", arguments.get("stim", 0))),
                    port=port or self.default_port,
                    return_samples=direct_compat,
                )
            except (ValueError, OSError) as exc:
                return {
                    "ok": False,
                    "code": "hardware_error",
                    "tool": "esp_scope",
                    "ebm1_verified": False,
                    "message": str(exc),
                    "hint": "EBM1 CRC-32C / framing verification failed closed; discard stream and retry capture.",
                }

            reply.pop("ebm1_b64", None)
            reply.pop("samples", None)
            reply["requested_rate_hz"] = req_rate
            reply["actual_rate_hz"] = actual_rate
            reply["ebm1_verified"] = True
            reply["ebm1_frames"] = receipt["frames"]
            reply["capture_id"] = receipt["capture_id"]
            reply["ebm1_sha256"] = receipt["sha256"]
            reply["summary"] = receipt["summary"]
            if direct_compat and "decoded_samples" in receipt:
                # Preserve bench/rpc_check.py measure() on legacy direct tools/call('esp_scope');
                # gated run('esp_scope', ...) never dumps raw samples inline.
                reply["samples"] = receipt["decoded_samples"]

        if not reply.get("ok") and "code" not in reply:
            reply["code"] = "hardware_error"
        return reply

    # ---------------- Capture Store Tool Execution ----------------

    def _exec_capture(self, tool_name: str, arguments: dict[str, Any]) -> dict[str, Any]:
        try:
            if tool_name == "capture_list":
                return self.capture_store.list_captures(limit=arguments.get("limit", 20))
            if tool_name == "capture_summary":
                return self.capture_store.get_summary(
                    arguments["capture_id"],
                    threshold=arguments.get("threshold"),
                )
            if tool_name == "capture_slice":
                return self.capture_store.get_slice(
                    arguments["capture_id"],
                    start_sample=arguments["start_sample"],
                    count=arguments["count"],
                    max_points=arguments.get("max_points", 200),
                )
            if tool_name == "capture_verify":
                if not arguments.get("capture_id") and not arguments.get("file_path"):
                    return {
                        "ok": False,
                        "code": "invalid_arguments",
                        "tool": "capture_verify",
                        "field": "capture_id",
                        "message": "provide either 'capture_id' or 'file_path'",
                        "accepted_fields": ["capture_id", "file_path"],
                        "valid_shape": {"name": "capture_verify", "arguments": {"capture_id": "<capture_id>"}},
                        "hint": "Call capture_list() for stored capture_ids or pass file_path to an .ebm1 file.",
                    }
                return self.capture_store.verify_capture(
                    capture_id=arguments.get("capture_id"),
                    file_path=arguments.get("file_path"),
                )
            if tool_name == "capture_export_vcd":
                return self.capture_store.export_vcd(
                    arguments["capture_id"],
                    out_path=arguments.get("out_path"),
                    threshold=arguments.get("threshold"),
                    include_bits=arguments.get("include_bits", True),
                )
        except FileNotFoundError as exc:
            return {
                "ok": False,
                "code": "invalid_arguments",
                "tool": tool_name,
                "field": "capture_id" if "capture_id" in arguments else "file_path",
                "message": str(exc),
                "accepted_fields": sorted(resolve_tool(tool_name).input_schema["properties"].keys()),
                "valid_shape": {"name": "capture_list", "arguments": {}},
                "hint": "Call capture_list() to inspect available capture handles.",
            }
        except ValueError as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "message": str(exc),
                "hint": "Capture integrity check failed closed.",
            }
        return {"ok": False, "code": "hardware_error", "tool": tool_name, "message": "unknown capture op"}

    # ---------------- Firmware Catalog, Build & Safe Lifecycle ----------------

    def _run_esptool(
        self,
        *,
        tool_name: str,
        lock: _PortLock,
        chip: str,
        baud: int,
        esptool_args: list[str],
        mac: str | None = None,
        timeout_s: float = 180.0,
    ) -> tuple[dict[str, Any] | None, str | None]:
        """Run esptool on the locked port, which it gets as a descriptor, and capture its output."""
        port = lock.port
        try:
            fd = lock.fd()
        except OSError as exc:
            return {**self._open_error(port, exc), "tool": tool_name}, None

        rp = os.path.realpath(port)
        usb = _read_sysfs_usb(rp)
        argv = [sys.executable, "-B", str(self.repo_root / "bench" / "one_port_esptool.py"), "--port", port]
        if usb:
            argv += ["--vid", usb["vid"], "--pid", usb["pid"]]
        if fd is not None:
            argv += ["--fd", str(fd)]
        argv += ["--", "--chip", chip, "--baud", str(baud), *esptool_args]

        try:
            proc = self._subprocess_runner(
                argv,
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
                pass_fds=() if fd is None else (fd,),
            )
        except subprocess.TimeoutExpired:
            return {
                "ok": False,
                "code": "timeout",
                "tool": tool_name,
                "timeout_s": timeout_s,
                "partial_progress": {"stage": "esptool", "port": port, "chip": chip},
                "message": f"esptool timed out after {timeout_s:g} s on {port}",
                "hint": "Confirm the board is in download mode or not hung, then retry.",
            }, None
        except OSError as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "message": f"failed to launch esptool: {exc}",
                "hint": "Ensure Python and esptool are installed on PATH.",
            }, None

        combined = (proc.stdout or "") + "\n" + (proc.stderr or "")
        if proc.returncode != 0:
            # Only after the board left USB and came back. esptool's own "busy or doesn't exist" covers every failed open.
            if "resource busy" in combined.lower() or "resource temporarily unavailable" in combined.lower():
                return self._busy_error(port, rp, None, "Another program is using it (esptool open failed)."), None
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": tool_name,
                "exit_code": proc.returncode,
                "message": f"esptool failed with exit code {proc.returncode}",
                "detail": combined.strip()[-1000:],
                "hint": f"{sys.executable} has no esptool. Use a Python that has it. This says how to get it: python3 {self.repo_root / 'scripts' / 'doctor.py'}"
                if re.search("No module named '(esptool|serial)", combined)
                else "Check chip type, cable/reset path, and esptool installation.",
            }, None

        found_mac_m = _MAC_RE.search(combined)
        found_mac = found_mac_m.group(1).lower() if found_mac_m else None
        if mac is not None:
            if found_mac != mac.lower():
                pre = f"chip MAC mismatch: found {found_mac!r}, expected {mac.lower()!r}"
                return {
                    "ok": False,
                    "code": "safety_gate",
                    "tool": tool_name,
                    "precondition": pre,
                    "message": f"safety_gate refused {tool_name}: {pre}",
                    "hint": "Verify the target board identity before proceeding.",
                }, None
        return None, found_mac

    def _lock_for_firmware(
        self, tool_name: str, port: str, mac: str | None
    ) -> tuple[_PortLock | None, dict[str, Any] | None]:
        """Lock the port for a whole firmware call. If its USB serial is another board's MAC, it is not even opened."""
        usb_serial = _read_sysfs_usb(os.path.realpath(port)).get("serial")
        if mac is not None and usb_serial and _EXACT_MAC_RE.fullmatch(usb_serial) and usb_serial.lower() != mac.lower():
            pre = f"USB serial MAC {usb_serial.lower()} does not match expected {mac.lower()}"
            return None, {
                "ok": False,
                "code": "safety_gate",
                "tool": tool_name,
                "port": port,
                "precondition": pre,
                "message": f"safety_gate refused {tool_name}: {pre}",
                "hint": "Call board_status() to select the port whose USB serial matches the target board.",
            }
        self._release_port_if_held(port)
        try:
            return _PortLock(port), None
        except OSError as exc:
            return None, {**self._open_error(port, exc), "tool": tool_name}

    def _preverify_target_mac(
        self, *, tool_name: str, lock: _PortLock, chip: str, baud: int, mac: str | None
    ) -> dict[str, Any] | None:
        """Read the chip's MAC before anything touches its flash or RAM."""
        if mac is None:
            return None
        err, _ = self._run_esptool(
            tool_name=tool_name,
            lock=lock,
            chip=chip,
            baud=baud,
            esptool_args=["--after", "no-reset", "read-mac"],
            mac=mac,
            timeout_s=30.0,
        )
        return err

    def _make(self, argv: list[str], building: dict[str, Any]) -> dict[str, Any] | None:
        """Run make. Returns what went wrong, with the lines of the compiler if it complained."""
        failed: dict[str, Any] = {"ok": False, "code": "hardware_error", "tool": "firmware_build"}
        try:
            proc = self._subprocess_runner(argv, capture_output=True, text=True, timeout=120.0, check=False)
        except subprocess.TimeoutExpired:
            return {
                **failed,
                "code": "timeout",
                "timeout_s": 120.0,
                "partial_progress": building,
                "message": "firmware build timed out after 120 s",
                "hint": "Check host CPU load and retry.",
            }
        except OSError as exc:
            return {**failed, "message": f"failed to invoke make: {exc}", "hint": "Ensure GNU Make is on PATH."}
        if proc.returncode == 0:
            return None
        output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
        errors = [line for line in output.splitlines() if re.search(r": (fatal )?error: |undefined reference to|multiple definition of", line)]
        if errors:
            hint = "Correct these lines and build again."
        elif missing := re.search(r"^No \S+gcc on the PATH.*", output, re.M):
            hint = missing[0]  # with the command that gets it
        else:
            hint = "detail has the last lines that make printed."
        return {
            **failed,
            "exit_code": proc.returncode,
            "message": f"make failed with exit code {proc.returncode}",
            "detail": "\n".join(errors)[:1000] if errors else output[-1000:],
            "hint": hint,
        }

    def _build_project(self, arguments: dict[str, Any]) -> dict[str, Any]:
        """Build a project of somebody's own, as scripts/new_app.sh makes them. Its Makefile names the chip and the drivers."""
        given, target = arguments["project_dir"], arguments["target"]

        def refuse(field: str, message: str, hint: str) -> dict[str, Any]:
            return {
                "ok": False,
                "code": "invalid_arguments",
                "tool": "firmware_build",
                "field": field,
                "message": message,
                "accepted_fields": ["project_dir", "target"],
                "valid_shape": {"name": "firmware_build", "arguments": {"project_dir": my_app(), "target": target}},
                "hint": hint,
            }

        others = sorted(arguments.keys() - {"project_dir", "target"})
        if others:
            return refuse(others[0], f"{others[0]} does not go together with project_dir", "Its Makefile names the chip and the folders. Give only project_dir and target.")
        safe = _SAFE_OUT_DIR_RE.fullmatch(given.removeprefix("~"))
        folder = Path(os.path.realpath(os.path.expanduser(given))) if safe else Path()
        if not safe or not _SAFE_OUT_DIR_RE.fullmatch(str(folder)):
            return refuse("project_dir", f"unsafe project_dir path: {given!r}", "make cannot work with spaces or special characters in a path.")
        if not re.search(r"^EBM_ROOT\b", _read_small_text(folder / "Makefile") or "", re.M):
            return refuse(
                "project_dir",
                f"no project of this kit in {folder}: a Makefile that sets EBM_ROOT is missing",
                f"Give the full path: a relative one starts where this server was started. Make a project with: {new_app_command('s3')}",
            )

        def images() -> dict[Path, int]:
            return {path: path.stat().st_mtime_ns for path in (folder / "build").glob(f"ebm_*_{target}.json")}

        before = images()
        failed = self._make(["make", "-C", str(folder), f"TARGET={target}"], {"project_dir": str(folder), "target": target})
        if failed:
            return failed
        after = images()
        built = [path for path, written in after.items() if before.get(path) != written] or list(after)
        try:
            (path,) = built
            manifest, binary = json.loads(path.read_text(encoding="utf-8")), path.with_suffix(".bin")
            result = {
                "ok": True,
                "binary_path": str(binary),
                "bytes": binary.stat().st_size,
                "sha256": _sha256_file(binary),
                "chip": manifest["chip"],
                "target": manifest["mode"],
                "rom_calls": manifest["rom_calls"],
            }
            if (result["sha256"], result["target"]) != (manifest["sha256"], target):
                raise ValueError(f"{binary.name} is not the image that {path.name} describes")
        except (OSError, ValueError, KeyError) as exc:
            return {
                "ok": False,
                "code": "hardware_error",
                "tool": "firmware_build",
                "message": f"make succeeded, but {folder / 'build'} has {len(built)} images for TARGET={target}, or a broken one: {exc}",
                "hint": "The Makefile has to write one build/ebm_<chip>_<app>_<target>.bin with its .json, as those of scripts/new_app.sh do.",
            }
        if target == "ram":
            load = {"port": "<from board_status>", "bin_path": str(binary), "chip": "esp32" + result["chip"].removeprefix("esp32")}
            result["next"] = {"name": "firmware_load_ram", "arguments": load}
        return result

    def _exec_firmware(self, tool_name: str, arguments: dict[str, Any]) -> dict[str, Any]:
        if tool_name == "firmware_catalog":
            return query_firmware_catalog(
                self.repo_root,
                chip=arguments.get("chip"),
                app=arguments.get("app"),
                target=arguments.get("target"),
            )

        if tool_name == "firmware_build" and "project_dir" in arguments:
            return self._build_project(arguments)

        if tool_name == "firmware_build":
            chip = arguments["chip"]
            app = arguments["app"]
            target = arguments["target"]
            reproducible = arguments.get("reproducible", False)

            if not _APP_NAME_RE.fullmatch(app):
                return {
                    "ok": False,
                    "code": "invalid_arguments",
                    "tool": "firmware_build",
                    "field": "app",
                    "message": f"invalid app identifier: {app!r}",
                    "accepted_fields": ["app", "chip", "out_dir", "project_dir", "reproducible", "target"],
                    "valid_shape": {"name": "firmware_build", "arguments": {"chip": chip, "app": "mcp_rpc", "target": target}},
                    "hint": "Call firmware_catalog() to see valid app names for this chip.",
                }

            images, pairs = load_firmware_catalog_data(self.repo_root)
            if pairs and (chip, app) not in pairs:
                valid_apps = sorted(a for c, a in pairs if c == chip)
                return {
                    "ok": False,
                    "code": "invalid_arguments",
                    "tool": "firmware_build",
                    "field": "app",
                    "message": f"unsupported (chip={chip!r}, app={app!r}) combination",
                    "accepted_fields": ["app", "chip", "out_dir", "project_dir", "reproducible", "target"],
                    "valid_shape": {
                        "name": "firmware_build",
                        "arguments": {"chip": chip, "app": valid_apps[0] if valid_apps else "starter", "target": target},
                    },
                    "hint": f"Supported apps for chip={chip}: {', '.join(valid_apps)}.",
                }

            if target == "flash" and (chip, app) in RAM_ONLY:
                return {
                    "ok": False,
                    "code": "invalid_arguments",
                    "tool": "firmware_build",
                    "field": "target",
                    "message": f"{app} only runs from RAM: {RAM_ONLY[chip, app]}",
                    "accepted_fields": ["app", "chip", "out_dir", "project_dir", "reproducible", "target"],
                    "valid_shape": {"name": "firmware_build", "arguments": {"chip": chip, "app": app, "target": "ram"}},
                    "hint": "Build it with target='ram' and start it with firmware_load_ram.",
                }

            baremetal_dir = self.repo_root / "baremetal"
            if not (baremetal_dir / "Makefile").is_file():
                return {
                    "ok": False,
                    "code": "hardware_error",
                    "tool": "firmware_build",
                    "message": f"baremetal/Makefile not found under {self.repo_root}",
                    "hint": "Run the server from a complete repository checkout.",
                }

            def _run_make(out_path: str) -> tuple[dict[str, Any] | None, Path]:
                argv = ["make", "-C", str(baremetal_dir), f"CHIP={chip}", f"APP={app}", f"TARGET={target}", f"OUT={out_path}"]
                failed = self._make(argv, {"chip": chip, "app": app, "target": target})
                out_resolved = Path(out_path) if os.path.isabs(out_path) else (baremetal_dir / out_path)
                return failed, out_resolved / f"ebm_{chip}_{app}_{target}"

            out_dir = arguments.get("out_dir") or "build"
            if not _SAFE_OUT_DIR_RE.fullmatch(out_dir) or ".." in Path(out_dir).parts:
                return {
                    "ok": False,
                    "code": "invalid_arguments",
                    "tool": "firmware_build",
                    "field": "out_dir",
                    "message": f"unsafe out_dir path: {out_dir!r}",
                    "accepted_fields": ["app", "chip", "out_dir", "project_dir", "reproducible", "target"],
                    "valid_shape": {"name": "firmware_build", "arguments": {"chip": chip, "app": app, "target": target}},
                    "hint": "Use a clean path without spaces, shell metacharacters, or '..' segments.",
                }
            err_b1, prefix1 = _run_make(out_dir)
            if err_b1:
                return err_b1
            bin1 = prefix1.with_suffix(".bin")
            if not bin1.is_file():
                return {
                    "ok": False,
                    "code": "hardware_error",
                    "tool": "firmware_build",
                    "message": f"build succeeded but expected output missing: {bin1}",
                    "hint": "Inspect baremetal build directory.",
                }

            sha1 = _sha256_file(bin1)
            cmp_zero: bool | None = None
            if reproducible:
                with tempfile.TemporaryDirectory(prefix="ebm_repro_") as tmpdir:
                    err_b2, prefix2 = _run_make(tmpdir)
                    if err_b2:
                        return err_b2
                    cmp_zero = True
                    for ext in (".elf", ".bin", ".json"):
                        p1, p2 = prefix1.with_suffix(ext), prefix2.with_suffix(ext)
                        if not p1.is_file() or not p2.is_file() or p1.read_bytes() != p2.read_bytes():
                            cmp_zero = False
                            break

            prov_match = next(
                (i for i in images if i["chip"] == chip and i["app"] == app and i["target"] == target),
                None,
            )
            return {
                "ok": True if (cmp_zero is None or cmp_zero) else False,
                "chip": chip,
                "app": app,
                "target": target,
                "bin_path": str(bin1),
                "elf_path": str(prefix1.with_suffix(".elf")),
                "bytes": bin1.stat().st_size,
                "sha256": sha1,
                "provenance_sha256": prov_match["sha256"] if prov_match else None,
                "matches_provenance": (sha1 == prov_match["sha256"]) if prov_match else None,
                "provenance_level": prov_match["level"] if prov_match else None,
                "reproducible_2x_cmp_zero": cmp_zero,
            }

        if tool_name == "firmware_load_ram":
            port = arguments["port"]
            bin_path = Path(arguments["bin_path"]).expanduser()
            chip = arguments["chip"]
            baud = arguments.get("baud", 460800)

            bad_port = _validate_port_path(port, allow_pty=False)
            if bad_port:
                return {
                    "ok": False,
                    "code": "safety_gate",
                    "tool": tool_name,
                    "precondition": bad_port,
                    "hint": "Call board_status() and pass the port that it gives for your board.",
                }
            if not bin_path.is_file():
                return {
                    "ok": False,
                    "code": "invalid_arguments",
                    "tool": tool_name,
                    "field": "bin_path",
                    "message": f"RAM binary not found: {bin_path}",
                    "accepted_fields": ["baud", "bin_path", "chip", "mac", "port"],
                    "valid_shape": {"name": tool_name, "arguments": {"port": port, "bin_path": "<ram.bin>", "chip": chip}},
                    "hint": "Build a TARGET=ram image first with firmware_build.",
                }
            if "_flash.bin" in bin_path.name.lower():
                return {
                    "ok": False,
                    "code": "safety_gate",
                    "tool": tool_name,
                    "precondition": "firmware_load_ram refuses *_flash.bin images; use a TARGET=ram image",
                    "message": "safety_gate refused firmware_load_ram: refuses *_flash.bin images",
                    "hint": "Build with target='ram' via firmware_build.",
                }

            try:
                ram_data = bin_path.read_bytes()
            except OSError as exc:
                return {
                    "ok": False,
                    "code": "hardware_error",
                    "tool": tool_name,
                    "message": f"failed to read RAM image {bin_path}: {exc}",
                    "hint": "Check file permissions and retry.",
                }
            bad_hdr = _validate_esp_rom_v2_image(ram_data, chip, expect_mode="ram")
            if bad_hdr:
                return {
                    "ok": False,
                    "code": "safety_gate",
                    "tool": tool_name,
                    "precondition": bad_hdr,
                    "message": f"safety_gate refused firmware_load_ram: {bad_hdr}",
                    "hint": f"Build a valid TARGET=ram ESP ROM v2 image for {chip} via firmware_build.",
                }

            want_mac = arguments.get("mac")
            lock, refused = self._lock_for_firmware(tool_name, port, want_mac)
            if refused:
                return refused
            with lock:
                err_mac = self._preverify_target_mac(tool_name=tool_name, lock=lock, chip=chip, baud=baud, mac=want_mac)
                if err_mac:
                    return err_mac
                err_esp, found_mac = self._run_esptool(
                    tool_name=tool_name,
                    lock=lock,
                    chip=chip,
                    baud=baud,
                    esptool_args=["--no-stub", "--after", "no-reset", "load-ram", str(bin_path)],
                    mac=want_mac,
                    timeout_s=120.0,
                )
                if err_esp:
                    return err_esp
            loaded = {
                "ok": True,
                "port": port,
                "chip": chip,
                "mac": found_mac,
                "bin_path": str(bin_path),
                "bin_sha256": hashlib.sha256(ram_data).hexdigest(),
                "flash_writes": 0,
                "termios_vmin_restored": 1,
            }
            if _is_otg_stream(bin_path, ram_data):
                loaded["port_goes_away"] = (
                    "This is not an error: the serial port disappears about 2 s after the start and is back about 15 s later at "
                    "the latest, with the chip in its ROM loader. Until then, no tool can use this port. "
                    "Record with host/otg_capture.py meanwhile."
                )
            else:
                loaded["port_is_free"] = (
                    "The program is running, and your own script can open the port now, such as serial.Serial(port, 115200). "
                    "That does not reset the board as long as the script leaves DTR and RTS alone. A reset ends the program. "
                    "With a CP2102 USB chip, wait 0.3 s after opening and call reset_input_buffer(), or a line can come thousands of times first."
                )
            return loaded

        if tool_name == "firmware_backup_flash":
            port = arguments["port"]
            chip = arguments["chip"]
            out_path = Path(arguments["out_path"]).expanduser()
            baud = arguments.get("baud", 460800)

            bad_port = _validate_port_path(port, allow_pty=False)
            if bad_port:
                return {
                    "ok": False,
                    "code": "safety_gate",
                    "tool": tool_name,
                    "precondition": bad_port,
                    "hint": "Call board_status() and pass the port that it gives for your board.",
                }

            want_mac = arguments.get("mac")
            lock, refused = self._lock_for_firmware(tool_name, port, want_mac)
            if refused:
                return refused
            with lock, tempfile.TemporaryDirectory(prefix="ebm_bak_") as tmpdir:
                err_mac = self._preverify_target_mac(tool_name=tool_name, lock=lock, chip=chip, baud=baud, mac=want_mac)
                if err_mac:
                    return err_mac
                out_path.parent.mkdir(parents=True, exist_ok=True)
                f1 = Path(tmpdir) / "first.bin"
                f2 = Path(tmpdir) / "second.bin"
                macs: list[str | None] = []
                for dest in (f1, f2):
                    err_esp, found_mac = self._run_esptool(
                        tool_name=tool_name,
                        lock=lock,
                        chip=chip,
                        baud=baud,
                        esptool_args=["--after", "no-reset", "read-flash", "0", "ALL", str(dest)],
                        mac=want_mac,
                        timeout_s=600.0,
                    )
                    if err_esp:
                        return err_esp
                    macs.append(found_mac)

                if not f1.is_file() or not f2.is_file():
                    return {
                        "ok": False,
                        "code": "hardware_error",
                        "tool": tool_name,
                        "message": "esptool read-flash did not produce both backup files",
                        "hint": "Verify esptool output and retry backup.",
                    }
                size = f1.stat().st_size
                if size < 1048576 or (size & (size - 1)) != 0:
                    return {
                        "ok": False,
                        "code": "hardware_error",
                        "tool": tool_name,
                        "message": f"unexpected flash backup size {size} bytes (expected power of two >= 1 MiB)",
                        "hint": "Check serial connection and retry firmware_backup_flash.",
                    }
                if f1.read_bytes() != f2.read_bytes():
                    return {
                        "ok": False,
                        "code": "hardware_error",
                        "tool": tool_name,
                        "message": "2x flash readback mismatch (first.bin != second.bin)",
                        "hint": "Do NOT write flash; check USB cable/power and repeat backup until 2x cmp=0.",
                    }
                digest = _sha256_file(f1)
                shutil.copyfile(f1, out_path)
                try:
                    os.chmod(out_path, 0o600)
                except OSError:
                    pass
                sha_file = out_path.with_suffix(out_path.suffix + ".sha256")
                sha_file.write_text(f"{digest}  {out_path.name}\n", encoding="utf-8")
                try:
                    os.chmod(sha_file, 0o600)
                except OSError:
                    pass
                return {
                    "ok": True,
                    "port": port,
                    "chip": chip,
                    "mac": macs[0],
                    "out_path": str(out_path),
                    "sha256_file": str(sha_file),
                    "bytes": size,
                    "sha256": digest,
                    "verified_2x_cmp_zero": True,
                    "termios_vmin_restored": 1,
                }

        if tool_name == "firmware_flash":
            return self._exec_firmware_flash(arguments)

        return {"ok": False, "code": "hardware_error", "tool": tool_name, "message": "unknown firmware op"}

    def _exec_firmware_flash(self, arguments: dict[str, Any]) -> dict[str, Any]:
        port = arguments["port"]
        bin_path = Path(arguments["bin_path"]).expanduser()
        chip = arguments["chip"]
        backup_sha = arguments["backup_sha256"]
        confirm = arguments["confirm_flash"]
        baud = arguments.get("baud", 460800)
        allow_heltec_stock = bool(arguments.get("allow_heltec_stock_restore", False))

        def gate(precondition: str, hint: str) -> dict[str, Any]:
            return {
                "ok": False,
                "code": "safety_gate",
                "tool": "firmware_flash",
                "precondition": precondition,
                "message": f"safety_gate refused firmware_flash: {precondition}",
                "hint": hint,
            }

        # 1. Explicit confirmation gate.
        if confirm is not True:
            return gate(
                "confirm_flash must be strictly true",
                "Confirm the target board and backup, then pass confirm_flash=true.",
            )

        # 2. Valid 64-hex backup digest gate.
        if not isinstance(backup_sha, str) or not _SHA256_RE.fullmatch(backup_sha):
            return gate(
                "backup_sha256 must be a valid 64-character hex SHA-256 digest",
                "Run firmware_backup_flash first (2x cmp=0) and pass its returned sha256.",
            )

        # 3. Stable port identity gate.
        bad_port = _validate_port_path(port, allow_pty=False)
        if bad_port:
            return gate(bad_port, "Call board_status() and pass the port that it gives for your board.")

        # 4. Binary existence & RAM-image refusal gate.
        if not bin_path.is_file():
            return gate(
                f"flash binary does not exist: {bin_path}",
                "Build a TARGET=flash image via firmware_build before flashing.",
            )

        if _is_otg_stream(bin_path):
            return gate(OTG_FLASH_REFUSED, "Start the RAM image with firmware_load_ram instead.")

        name_l = bin_path.name.lower()
        path_l = str(bin_path).lower()
        if "_ram.bin" in name_l or "zerosdk_ram" in name_l:
            return gate(
                f"refused to flash RAM image {bin_path.name!r}",
                "RAM images cannot boot from flash; build TARGET=flash or use firmware_load_ram instead.",
            )
        manifest_path = bin_path.with_suffix(".json")
        if manifest_path.is_file():
            try:
                mdata = json.loads(manifest_path.read_text(encoding="utf-8"))
                if str(mdata.get("target", "")).lower() == "ram" or str(mdata.get("mode", "")).lower() == "ram":
                    return gate(
                        f"manifest {manifest_path.name} marks this image as RAM-only",
                        "Build TARGET=flash before calling firmware_flash.",
                    )
            except (OSError, ValueError):
                pass

        # 5. Heltec V4.3 stock 868 MHz auto-TX pitfall gate.
        bin_size = bin_path.stat().st_size
        is_safe_heltec_image = ("heltec_park" in name_l) or ("sx1262_rx" in name_l)
        looks_like_heltec_stock = (
            ("heltec" in path_l and not is_safe_heltec_image)
            or ("heltec" in port.lower() and bin_size >= 4 * 1024 * 1024 and not is_safe_heltec_image)
        )
        if looks_like_heltec_stock and not allow_heltec_stock:
            return gate(
                "Heltec WiFi LoRa 32 V4.3 stock firmware auto-transmits LoRa near 868 MHz on boot",
                "Flash APP=heltec_park (ebm_s3_heltec_park_flash.bin) to keep the board silent, "
                "or set allow_heltec_stock_restore=true only if authorized to transmit in that band.",
            )

        # 6. Chip boot-offset validation gate.
        canonical_off = FLASH_OFFSETS[chip]
        offset = arguments.get("offset") or canonical_off
        is_full_flash_backup = offset.lower() == "0x0" and bin_size >= 1048576
        if offset.lower() != canonical_off.lower():
            if not is_full_flash_backup:
                return gate(
                    f"flash offset {offset} does not match canonical {chip} boot offset {canonical_off}",
                    f"Use offset={canonical_off} for {chip} images (or omit offset to use the default).",
                )

        # 7. ESP ROM v2 header, chip_id, and renamed RAM-image gate (app images; full-flash >=1 MiB restores at 0x0 exempt).
        bin_sha: str | None = None
        if not is_full_flash_backup:
            try:
                img_data = bin_path.read_bytes()
            except OSError as exc:
                return {
                    "ok": False,
                    "code": "hardware_error",
                    "tool": "firmware_flash",
                    "message": f"failed to read flash binary {bin_path}: {exc}",
                    "hint": "Check file permissions and retry.",
                }
            if _is_otg_stream(bin_path, img_data):
                return gate(OTG_FLASH_REFUSED, "Start the RAM image with firmware_load_ram instead.")
            bin_sha = hashlib.sha256(img_data).hexdigest()
            prov_images, _ = load_firmware_catalog_data(self.repo_root)
            flash_hashes = {i["sha256"] for i in prov_images if i["target"] == "flash"}
            ram_only_hashes = {i["sha256"] for i in prov_images if i["target"] == "ram"} - flash_hashes
            if bin_sha in ram_only_hashes:
                return gate(
                    f"refused to flash RAM-only image {bin_path.name!r} (matches a RAM-only hash in docs/PROVENANCE.md)",
                    "Build TARGET=flash via firmware_build or use firmware_load_ram instead.",
                )
            allow_sram_only_flash = ("heltec_park" in name_l) or (bin_sha in flash_hashes)
            bad_hdr = _validate_esp_rom_v2_image(
                img_data,
                chip,
                expect_mode="flash",
                allow_sram_only_flash=allow_sram_only_flash,
            )
            if bad_hdr:
                return gate(
                    bad_hdr,
                    f"Verify the binary is a valid TARGET=flash ESP ROM v2 image built for {chip}.",
                )

        # 8. Target MAC pre-verification gate BEFORE invoking write-flash.
        want_mac = arguments.get("mac")
        lock, refused = self._lock_for_firmware("firmware_flash", port, want_mac)
        if refused:
            return refused
        with lock:
            err_mac = self._preverify_target_mac(tool_name="firmware_flash", lock=lock, chip=chip, baud=baud, mac=want_mac)
            if err_mac:
                return err_mac
            keep = ["--flash-mode", "keep", "--flash-freq", "keep", "--flash-size", "keep"]
            stub_flags = [] if chip == "esp32c5" else ["--no-stub"]
            err_w, found_mac = self._run_esptool(
                tool_name="firmware_flash",
                lock=lock,
                chip=chip,
                baud=baud,
                esptool_args=[*stub_flags, "--after", "no-reset", "write-flash", *keep, offset, str(bin_path)],
                mac=want_mac,
                timeout_s=300.0,
            )
            if err_w:
                return err_w

            err_v, _ = self._run_esptool(
                tool_name="firmware_flash",
                lock=lock,
                chip=chip,
                baud=baud,
                esptool_args=[*stub_flags, "--after", "no-reset", "verify-flash", *keep, offset, str(bin_path)],
                mac=want_mac,
                timeout_s=180.0,
            )
            if err_v:
                return err_v

        return {
            "ok": True,
            "port": port,
            "chip": chip,
            "mac": found_mac,
            "offset": offset,
            "bin_path": str(bin_path),
            "bin_sha256": bin_sha if bin_sha is not None else _sha256_file(bin_path),
            "backup_sha256": backup_sha.lower(),
            "verified_flash": True,
            "termios_vmin_restored": 1,
        }

    # ---------------- JSON-RPC 2.0 Dispatcher ----------------

    def handle(self, msg: Any) -> dict[str, Any] | None:
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0" or "method" not in msg:
            return {
                "jsonrpc": "2.0",
                "id": msg.get("id") if isinstance(msg, dict) else None,
                "error": {"code": -32600, "message": "Invalid Request"},
            }
        method, req_id = msg["method"], msg.get("id")
        if req_id is None:
            return None

        if method == "initialize":
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "protocolVersion": PROTOCOL_VERSION,
                    "capabilities": {"tools": {}},
                    "serverInfo": SERVER_INFO,
                    "instructions": SERVER_INSTRUCTIONS,
                },
            }
        if method == "ping":
            return {"jsonrpc": "2.0", "id": req_id, "result": {}}
        if method == "tools/list":
            return {"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOP_LEVEL_TOOLS}}
        if method == "tools/call":
            params = msg.get("params")
            if not isinstance(params, dict):
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": {"code": -32602, "message": "Invalid params: expected JSON object"},
                }
            name = params.get("name")
            raw_args = params.get("arguments")
            args = {} if raw_args is None else raw_args

            if name == "find":
                return self._tool_result(req_id, self._handle_find(args))
            if name == "board_status":
                return self._tool_result(req_id, self._handle_board_status(args))
            if name == "run":
                err = validate_arguments(
                    TOP_LEVEL_TOOLS[1]["inputSchema"],
                    args,
                    tool_name="run",
                    wrap_run=False,
                )
                if err:
                    return self._tool_result(req_id, err)
                target_name = args["name"]
                target_args = args.get("arguments")
                if target_args is None:
                    target_args = {}
                return self._tool_result(req_id, self._dispatch_gated(target_name, target_args))

            # Direct dispatch for registered gated tool names (preserves bench/rpc_check.py compatibility
            # while keeping tools/list strictly limited to find, run, board_status).
            return self._tool_result(req_id, self._dispatch_gated(name, args, direct_compat=True))

        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "error": {"code": -32601, "message": f"Method not found: {method}"},
        }


def serve_stdio(
    server: EspMcpServer,
    *,
    stdin: Any = None,
    stdout: Any = None,
    isolate_fd1: bool = True,
) -> None:
    """Serve newline-delimited JSON-RPC 2.0 over stdio with guaranteed stdout purity."""
    rpc_out = stdout
    owned_rpc_out = False
    saved_stdout = sys.stdout
    saved_fd1 = -1

    if rpc_out is None:
        if isolate_fd1:
            try:
                raw_fd = os.dup(1)
                saved_fd1 = os.dup(1)
                os.dup2(2, 1)
                sys.stdout = sys.stderr
                rpc_out = os.fdopen(raw_fd, "w", encoding="utf-8", buffering=1)
                owned_rpc_out = True
            except OSError:
                rpc_out = sys.stdout
                sys.stdout = sys.stderr
        else:
            rpc_out = sys.stdout
            sys.stdout = sys.stderr

    rpc_in = stdin if stdin is not None else sys.stdin
    try:
        for line in rpc_in:
            text = line.strip()
            if not text:
                continue
            msg = None
            try:
                msg = json.loads(text)
            except Exception as exc:
                resp = {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": -32700, "message": f"Parse error: {exc}"},
                }
            else:
                try:
                    resp = server.handle(msg)
                except Exception as exc:
                    err_payload = {
                        "ok": False,
                        "code": "hardware_error",
                        "message": f"internal server error: {exc}",
                        "hint": "Inspect server stderr for diagnostics and retry.",
                    }
                    req_id = msg.get("id") if isinstance(msg, dict) else None
                    if req_id is None:
                        resp = None
                    else:
                        resp = {
                            "jsonrpc": "2.0",
                            "id": req_id,
                            "result": {
                                "content": [{"type": "text", "text": json.dumps(err_payload, separators=(",", ":"))}],
                                "structuredContent": err_payload,
                                "isError": True,
                            },
                        }
            if resp is not None:
                # Single-line JSON with ensure_ascii=True guarantees zero embedded newlines.
                rpc_out.write(json.dumps(resp, separators=(",", ":"), ensure_ascii=True) + "\n")
                rpc_out.flush()
    finally:
        server.close()
        if owned_rpc_out:
            try:
                rpc_out.close()
            except OSError:
                pass
        if saved_fd1 >= 0:
            try:
                os.dup2(saved_fd1, 1)
            except OSError:
                pass
            try:
                os.close(saved_fd1)
            except OSError:
                pass
        sys.stdout = saved_stdout


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Pure-stdlib Gated USB MCP Server for esp-metal"
    )
    ap.add_argument(
        "--port",
        default=None,
        help="Optional default serial device path (prefer /dev/serial/by-id/... or /dev/serial/by-path/..., on macOS /dev/cu.*)",
    )
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=3.0)
    ap.add_argument(
        "--capture-dir",
        default=None,
        help="Capture artifact store directory (default ~/.cache/esp-metal/captures)",
    )
    args = ap.parse_args()
    _register_cleanup_once()
    _install_signal_handlers()
    store = CaptureStore(root=args.capture_dir) if args.capture_dir else CaptureStore()
    server = EspMcpServer(
        default_port=args.port,
        baud=args.baud,
        timeout_s=args.timeout,
        capture_store=store,
    )
    serve_stdio(server)


if __name__ == "__main__":
    main()
