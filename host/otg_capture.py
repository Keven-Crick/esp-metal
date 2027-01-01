# SPDX-License-Identifier: MIT OR Apache-2.0
"""Record a capture from baremetal APP=otg_stream over USB bulk and verify it. Linux, standard library only.

Load the image as described in baremetal/apps/otg_stream_main.c, close the serial port, then run this. It waits for the
board, records, sends the board back to its ROM loader, waits for the serial port to return and checks every frame with
ebm_stream.py. It also waits for the serial port when the capture has failed. The exit code is 0 only if the capture is
complete and the serial port is back.

The rate is measured from the end of the first transfer to the end of the last. A full-speed bus carries at most
1,216 kB/s. "Asked in vain" counts how often the board had data but not yet in its USB controller: if that is high, the
board is late, otherwise the PC or a hub sets the rate.
"""
import argparse
import ctypes
import errno
import io
import os
import select
import struct
import sys
import time
from pathlib import Path

import ebm_stream

DEVICES = Path("/sys/bus/usb/devices")
OTG = ("1209", "0001", "ESP32-S3 OTG bulk")
SERIAL_JTAG = ("303a", "1001", None)
URBS, URB_BYTES = 32, 16384  # half a megabyte always waiting, 0.4 s at full speed
IN, OUT = 0x81, 0x01


class Urb(ctypes.Structure):
    _fields_ = [("type", ctypes.c_ubyte), ("endpoint", ctypes.c_ubyte), ("status", ctypes.c_int),
                ("flags", ctypes.c_uint), ("buffer", ctypes.c_void_p), ("buffer_length", ctypes.c_int),
                ("actual_length", ctypes.c_int), ("start_frame", ctypes.c_int), ("packets", ctypes.c_int),
                ("error_count", ctypes.c_int), ("signr", ctypes.c_uint), ("usercontext", ctypes.c_void_p)]


class Bulk(ctypes.Structure):
    _fields_ = [("endpoint", ctypes.c_uint), ("length", ctypes.c_uint), ("timeout", ctypes.c_uint),
                ("data", ctypes.c_void_p)]


class Control(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint8), ("request", ctypes.c_uint8), ("value", ctypes.c_uint16),
                ("index", ctypes.c_uint16), ("length", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
                ("data", ctypes.c_void_p)]


def code(direction, number, kind):
    """An ioctl number of linux/usbdevice_fs.h. direction: 0 no data, 1 to the kernel, 2 from it, 3 both."""
    return direction << 30 | (ctypes.sizeof(kind) if kind else 0) << 16 | ord("U") << 8 | number


CONTROL, BULK, SUBMIT = code(3, 0, Control), code(3, 2, Bulk), code(2, 10, Urb)
REAP, CLAIM, CLEAR_HALT = code(1, 13, ctypes.c_void_p), code(2, 15, ctypes.c_uint), code(2, 21, ctypes.c_uint)
RESET = code(0, 20, None)
# The kernel keeps the address of every submitted URB. fcntl.ioctl would hand it a temporary copy.
LIBC = ctypes.CDLL(None, use_errno=True)
LIBC.ioctl.argtypes = [ctypes.c_int, ctypes.c_ulong, ctypes.c_void_p]


def find(kind, serial):
    """The attached devices of a kind: (sysfs directory, serial number), limited to one serial number if given."""
    vid, pid, product = kind
    found = []
    for d in DEVICES.glob("*-*"):
        def read(name):
            try:
                return (d / name).read_text().strip()
            except OSError:
                return None  # an interface, or a device that is just leaving
        if (read("idVendor"), read("idProduct")) == (vid, pid) and product in (None, read("product")):
            if serial in (None, read("serial")):
                found.append((d, read("serial")))
    return found


def wait_for(kind, serial, seconds):
    end = time.monotonic() + seconds
    while not (found := find(kind, serial)):
        if time.monotonic() > end:
            return []
        time.sleep(0.05)
    return found


def node(directory):
    return "/dev/bus/usb/%03d/%03d" % tuple(int((directory / n).read_text()) for n in ("busnum", "devnum"))


def serial_port(directory, serial):
    """Wait until USB Serial/JTAG has returned. If the program hangs, that takes the watchdog about 20 seconds."""
    start, how = time.monotonic(), ""
    found = wait_for(SERIAL_JTAG, serial, 35)  # the clock of the watchdog is not accurate
    if not found and find(OTG, serial):
        # A watchdog reset puts one device in the place of the other without a pause on the bus. A PC that has missed
        # it looks again when the port is reset. Doing that before the watchdog has acted would lose the board.
        how = ", after a port reset"
        fd = os.open(node(directory), os.O_RDWR | os.O_CLOEXEC)
        LIBC.ioctl(fd, RESET, None)  # reports an error, because this device is gone
        os.close(fd)
        found = wait_for(SERIAL_JTAG, serial, 10)
    seconds = time.monotonic() - start
    print(f"USB Serial/JTAG is back after {seconds:.1f} s{how}" if found else
          f"USB Serial/JTAG has not returned in {seconds:.0f} s: replug the board", flush=True)
    return bool(found)


class Link:
    """The bulk interface of one board, through usbfs."""

    def __init__(self, directory):
        path = node(directory)
        end = time.monotonic() + 1  # udev sets the permissions a moment after the device has appeared
        while not os.access(path, os.R_OK | os.W_OK) and time.monotonic() < end:
            time.sleep(0.02)
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_CLOEXEC)
        except PermissionError:
            raise SystemExit(f"no permission for {path}. Run this as root, or add a udev rule:\n"
                             f'SUBSYSTEM=="usb", ATTR{{idVendor}}=="{OTG[0]}", ATTR{{idProduct}}=="{OTG[1]}", '
                             'GROUP="dialout", MODE="0660"') from None
        self.call(CLAIM, ctypes.c_uint(0))
        self.call(CLEAR_HALT, ctypes.c_uint(IN))  # also makes the board drop what an earlier program left unread
        self.buffers = [ctypes.create_string_buffer(URB_BYTES) for _ in range(URBS)]
        self.urbs = [Urb(type=3, endpoint=IN, buffer=ctypes.addressof(b), buffer_length=URB_BYTES)
                     for b in self.buffers]
        self.index = {ctypes.addressof(u): i for i, u in enumerate(self.urbs)}
        self.ready = select.poll()
        self.ready.register(self.fd, select.POLLOUT)

    def call(self, request, argument):
        result = LIBC.ioctl(self.fd, request, ctypes.addressof(argument))
        if result < 0:
            number = ctypes.get_errno()
            raise OSError(number, os.strerror(number))
        return result

    def command(self, letter):
        data = ctypes.create_string_buffer(letter, 1)
        self.call(BULK, Bulk(OUT, 1, 1000, ctypes.addressof(data)))

    def statistics(self):
        data = ctypes.create_string_buffer(12)
        self.call(CONTROL, Control(0xC0, 1, 0, 0, 12, 1000, ctypes.addressof(data)))
        return struct.unpack("<3I", data.raw)

    def read(self, silence):
        """The next finished transfer. Transfers finish in the order in which they were submitted."""
        end = time.monotonic() + silence
        while True:
            done = ctypes.c_void_p()
            try:
                self.call(REAP, done)
                break
            except OSError as e:
                if e.errno != errno.EAGAIN:
                    raise
            if time.monotonic() > end:
                raise TimeoutError(f"no data for {silence} s")
            self.ready.poll(100)
        i = self.index[done.value]
        urb = self.urbs[i]
        if urb.status:
            raise OSError(-urb.status, os.strerror(-urb.status))
        data = ctypes.string_at(self.buffers[i], urb.actual_length)
        self.call(SUBMIT, urb)
        return data

    def record(self, letter, seconds):
        """Start a capture, stop it after some seconds and return it with the transfer times."""
        for urb in self.urbs:
            self.call(SUBMIT, urb)
        self.command(letter)
        data, times, at, closed, stop = bytearray(), [], 0, False, None
        while not closed:
            data += self.read(3)
            times.append((time.monotonic(), len(data)))
            if stop is None:
                stop = times[0][0] + seconds
            if stop and times[-1][0] >= stop:
                self.command(b"S")
                stop = 0
            while len(data) >= at + 28:
                size = int.from_bytes(data[at + 20:at + 24], "little")
                if data[at:at + 4] != b"EBM1":
                    raise ValueError(f"no frame at byte {at}")
                if len(data) < at + 28 + size:
                    break
                closed = data[at + 5] & 1
                at += 28 + size
        return bytes(data), times


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--serial", type=str.upper, help="MAC address of the board, as in 02:00:00:AB:CD:EF")
    parser.add_argument("--codec", choices=("raw", "rice"), default="raw")
    parser.add_argument("--seconds", type=float, default=5, help="length of the capture, at most about 13")
    parser.add_argument("--wait", type=float, default=20, help="seconds to wait for the board to appear")
    parser.add_argument("-o", "--output", type=Path, help="keep the capture, for bench.py verify")
    parser.add_argument("--hang", action="store_true", help="make the program hang afterwards: only the watchdog can "
                        "bring the serial port back then, after about 20 seconds")
    args = parser.parse_args()

    boards = wait_for(OTG, args.serial, args.wait)
    if len(boards) != 1:
        parser.error("choose one with --serial: " + ", ".join(str(s) for _, s in boards) if boards else
                     f"no {OTG[2]} appeared in {args.wait:g} s")
    directory, serial = boards[0]
    link = Link(directory)
    try:
        data, times = link.record({"raw": b"R", "rice": b"C"}[args.codec], args.seconds)
        sent, ms, starved = link.statistics()
    finally:
        try:
            link.command(b"H" if args.hang else b"Q")
        except OSError:
            pass  # it is gone already, or it hangs
        os.close(link.fd)
        returned = serial_port(directory, serial)
    if args.output:
        args.output.write_bytes(data)
    print(f"{len(data)} bytes recorded, checking them", flush=True)

    frames, samples, wire = ebm_stream.verify(io.BytesIO(data))
    if len(times) < 2:
        raise ValueError("too short to measure a rate")
    span, moved = times[-1][0] - times[0][0], len(data) - times[0][1]
    print(f"{serial} {args.codec}: {frames} frames, {samples} samples, {wire} bytes, all verified")
    print(f"PC:    {moved / span / 1000:.1f} kB/s, {samples * moved / len(data) / span:.0f} samples/s "
          f"over {span:.2f} s")
    print(f"board: {sent / max(ms, 1):.1f} kB/s over {ms} ms, asked in vain {starved} times")
    if sent != wire:
        raise ValueError(f"the board sent {sent} bytes")
    if not returned:
        raise ValueError("the serial port is not back")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(f"error: {error}")
