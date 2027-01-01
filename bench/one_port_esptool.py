#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Run esptool so that it can only ever see one serial port.

Usage: one_port_esptool.py --port DEV [--vid HEX --pid HEX] [--fd N] -- <esptool arguments>

esptool looks up the USB product id by listing every serial port on the machine. This replaces that
list with the single port given here, so a run can never probe or open another device. Without --vid
and --pid, the ids come from the system's own entry for this port.

--fd N is the port, already open and locked by the program that started this one. esptool then gets
copies of N instead of opening the port itself. A copy shares the lock, and closing it does not
release it. If the board has left USB and come back, N is dead: the port is opened and locked again.
"""
import os
import sys

from serial.tools import list_ports, list_ports_linux
from serial.tools.list_ports_common import ListPortInfo

split = sys.argv.index("--") if "--" in sys.argv else 0
options, rest = dict(zip(sys.argv[1:split:2], sys.argv[2:split:2])), sys.argv[split + 1:]
if split % 2 == 0 or not rest or "--port" not in options or options.keys() - {"--port", "--vid", "--pid", "--fd"} \
        or ("--vid" in options) != ("--pid" in options):
    raise SystemExit(__doc__)
port = options["--port"]
if "--port" in rest or "-p" in rest:
    raise SystemExit("refused: the port is set once, before --")

every_port, system_open = list_ports.comports, os.open


def only_this_port(*_args, **_kwargs):
    info = ListPortInfo(os.path.realpath(port))
    if "--vid" in options:
        info.vid, info.pid = int(options["--vid"], 16), int(options["--pid"], 16)
        return [info]
    return [p for p in every_port() if os.path.realpath(p.device) == info.device] or [info]


def open_locked(path, flags, *args, **kwargs):
    """os.open(), except that this port is a copy of the locked descriptor."""
    if path != port:
        return system_open(path, flags, *args, **kwargs)
    try:
        termios.tcgetattr(locked)
    except termios.error:
        fd = system_open(path, flags)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            os.dup2(fd, locked)
        finally:
            os.close(fd)
    return os.dup(locked)


list_ports.comports = list_ports_linux.comports = only_this_port
try:
    import esp_pylib.serial_ports as v5_ports  # esptool 5.x keeps its own reference
    v5_ports._comports = only_this_port
except ImportError:
    pass

if "--fd" in options:
    import fcntl
    import termios
    locked = int(options["--fd"])
    os.open = open_locked

import esptool  # noqa: E402  (must come after the port list is replaced)

if hasattr(esptool, "list_ports"):
    esptool.list_ports.comports = only_this_port

print(f"one-port {port} -> {os.path.realpath(port)} esptool {esptool.__version__}", flush=True)
sys.argv = ["esptool", "--port", port, *rest]
esptool._main()
