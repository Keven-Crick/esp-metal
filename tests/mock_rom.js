/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Strict stand-in for the ESP32 mask ROM loader, for tests only.
 * It shares no code with web/: it has its own SLIP codec, checksum and state machine.
 * After a good MEM_END it can hand over to a recorded board, which answers requests with the
 * replies that real silicon gave. This is a model of the documented protocol, not a real ROM.
 * Where the two are known to differ, it follows the ROM code of the four chips. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.MockRom = api;
})(globalThis, function () {
  'use strict';
  const MAGIC = { esp32: 0x00f01d83, esp32c3: 0x1b31506f, esp32s3: 0x9, esp32c5: 0x5fd1406f };
  const CHIP_ID = { esp32c3: 5, esp32s3: 9, esp32c5: 23 }; /* the classic ESP32 has no GET_SECURITY_INFO */
  const MAC_FUSE = { esp32: 0x3ff5a004, esp32c3: 0x60008844, esp32s3: 0x60007044, esp32c5: 0x600b4844 }; /* the mock's MAC is 02:00:00:12:34:56 */
  /* Watchdog registers that only change while their lock register holds a key: [register, lock, key]. */
  const LOCKED = {
    esp32: [],
    esp32c3: [[0x60008090, 0x600080a8, 0x50d83aa1], [0x600080ac, 0x600080b0, 0x8f1d312a]],
    esp32s3: [[0x60008098, 0x600080b0, 0x50d83aa1], [0x600080b4, 0x600080b8, 0x8f1d312a]],
    esp32c5: [[0x600b1c00, 0x600b1c18, 0x50d83aa1], [0x600b1c1c, 0x600b1c20, 0x50d83aa1]],
  };
  const SECTOR = 4096;

  function wrap(payload) {
    let s = [0xc0];
    payload.forEach((b) => { s = s.concat(b === 0xc0 ? [0xdb, 0xdc] : b === 0xdb ? [0xdb, 0xdd] : [b]); });
    return s.concat(0xc0);
  }

  class MockRom {
    /* own: what the board's own firmware prints. It is in flash from the start.
     * faults: refuse {op: code}, silent [op], badLength, badEscape, noSync. */
    constructor({ chip, magic = MAGIC[chip], chipId = CHIP_ID[chip], run = null, own = '', faults = {} }) {
      Object.assign(this, { chip, magic, chipId, run, own, faults });
      this.flash = new Uint8Array(1 << 20).fill(0x5a); /* old content; must be erased before a write */
      this.wire = []; this.log = []; this.writtenFlash = false;
      this.reset();
      if (own) this.mode = 'own';
    }
    reset() {
      this.mode = 'rom'; this.synced = false; this.attached = false; this.mem = null; this.fl = null;
      this.step = -1; this.halted = false; this.ignored = 0;
      this.memory = new Map(); this.regs = new Map(); this.entered = null; this.line = ''; this.cur = null; this.esc = false; this.last = 0;
    }
    /* Bytes from the host. Returns bytes for the host. */
    receive(bytes) {
      if (this.mode === 'app') return this.app(bytes);
      if (this.mode === 'own') return new Uint8Array(0);
      let out = [];
      for (const b of bytes) {
        this.wire.push(b);
        if (b === 0xc0) {
          if (this.cur && this.cur.length) { out = out.concat(this.packet(this.cur)); this.cur = null; } else this.cur = [];
        } else if (this.cur) {
          if (this.esc) {
            this.esc = false;
            if (b !== 0xdc && b !== 0xdd) throw new Error('mock ROM got a bad SLIP escape');
            this.cur.push(b === 0xdc ? 0xc0 : 0xdb);
          } else if (b === 0xdb) this.esc = true;
          else this.cur.push(b);
        }
      }
      return Uint8Array.from(out);
    }
    reply(op, value, code = 0, data = []) {
      if ((this.faults.silent || []).includes(op)) return [];
      const p = [1, op, data.length + 4, 0, value & 255, (value >>> 8) & 255, (value >>> 16) & 255, value >>> 24, ...data, code ? 1 : 0, code, 0, 0];
      if (this.faults.badLength) p[2] = 9;
      if (this.faults.badEscape) return [0xc0, 0xdb, 0x00, 0xc0];
      return wrap(p);
    }
    packet(p) {
      const u32 = (at) => (p[at] | (p[at + 1] << 8) | (p[at + 2] << 16) | (p[at + 3] << 24)) >>> 0;
      const op = p[1], size = p[2] | (p[3] << 8), checksum = u32(4), d = p.slice(8), before = this.last;
      this.log.push(op);
      this.last = op;
      if (p[0] !== 0 || size !== d.length) return this.reply(op, 0, 5);
      if (this.faults.refuse && this.faults.refuse[op]) return this.reply(op, 0, this.faults.refuse[op]);
      if (op === 0x08) {
        const good = d.length === 36 && [7, 7, 18, 32].every((v, i) => d[i] === v) && d.slice(4).every((v) => v === 0x55);
        if (this.faults.noSync || !good) return [];
        this.synced = true;
        return Array(8).fill(this.reply(op, 0x20120707)).flat(); /* the ROM answers one SYNC eight times */
      }
      if (!this.synced) return [];
      const arg = (i) => u32(8 + 4 * i);
      const isBlock = (s) => {
        const body = d.slice(16);
        let x = 0xef;
        body.forEach((b) => { x ^= b; });
        if (!s || arg(0) !== body.length || arg(1) !== s.next || s.next >= s.blocks || arg(2) || arg(3)) return 5;
        return x === checksum ? 0 : 7;
      };
      switch (op) {
        case 0x0a:
          if (d.length !== 4) return this.reply(op, 0, 5);
          if (arg(0) === 0x40001000) return this.reply(op, this.magic);
          if (arg(0) === MAC_FUSE[this.chip]) return this.reply(op, 0x00123456);
          if (arg(0) === MAC_FUSE[this.chip] + 4) return this.reply(op, 0xfffe0200); /* other fuses share the upper half */
          return this.reply(op, this.regs.get(arg(0)) || 0);
        case 0x09:
          if (d.length !== 16) return this.reply(op, 0, 5);
          if (LOCKED[this.chip].every(([reg, lock, key]) => reg !== arg(0) || this.regs.get(lock) === key)) this.regs.set(arg(0), arg(1));
          return this.reply(op, 0);
        case 0x05: {
          const [size2, blocks, block, addr] = [arg(0), arg(1), arg(2), arg(3)];
          if (d.length !== 16 || !block || block > 0x1800 || blocks !== Math.ceil(size2 / block)) return this.reply(op, 0, 5);
          if (this.mem && this.mem.got !== this.mem.size) return this.reply(op, 0, 6);
          this.mem = { size: size2, blocks, block, addr, next: 0, got: 0 };
          return this.reply(op, 0);
        }
        case 0x07: {
          const s = this.mem, code = isBlock(s);
          if (code) return this.reply(op, 0, code);
          const body = d.slice(16);
          if (body.length > s.block || s.got + body.length > s.size) return this.reply(op, 0, 5);
          body.forEach((b, i) => this.memory.set(s.addr + s.got + i, b));
          s.got += body.length; s.next++;
          return this.reply(op, 0);
        }
        case 0x06: {
          if (d.length !== 8 || !this.mem || this.mem.got !== this.mem.size) return this.reply(op, 0, 6);
          const answer = this.reply(op, 0);
          if (arg(0) === 0) {
            if (!this.memory.has(arg(1))) return this.reply(op, 0, 6);
            this.entered = arg(1);
            if (this.run) { this.mode = 'app'; return answer.concat(Array.from(this.run.boot_text, (c) => c.charCodeAt(0))); }
          }
          return answer;
        }
        case 0x0d:
          if (d.length !== 8 || arg(0) || arg(1)) return this.reply(op, 0, 5);
          this.attached = true;
          return this.reply(op, 0);
        case 0x02: {
          const extended = this.chip !== 'esp32';
          const [size2, blocks, block, addr] = [arg(0), arg(1), arg(2), arg(3)];
          if (d.length !== (extended ? 20 : 16) || (extended && arg(4)) || block !== 0x400 || addr % SECTOR ||
              blocks !== Math.ceil(size2 / block) || addr + size2 > this.flash.length) return this.reply(op, 0, 5);
          if (!this.attached) return this.reply(op, 0, 6);
          this.flash.fill(0xff, addr, addr + Math.ceil(size2 / SECTOR) * SECTOR);
          this.writtenFlash = true;
          this.fl = { blocks, block, addr, next: 0 };
          return this.reply(op, 0);
        }
        case 0x03: {
          const s = this.fl, code = isBlock(s);
          if (code) return this.reply(op, 0, code);
          const body = d.slice(16);
          if (body.length !== s.block) return this.reply(op, 0, 5);
          body.forEach((b, i) => { this.flash[s.addr + s.next * s.block + i] &= b; }); /* NOR: only 1 to 0 */
          s.next++;
          return this.reply(op, 0);
        }
        case 0x04: /* the real ROMs refuse FLASH_END after a write like this one */
          return this.reply(op, 0, 6);
        case 0x14: /* flags, flash encryption count, seven key purposes, chip id, ROM revision */
          if (this.chipId) return this.reply(op, 0, 0, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x13, this.chipId, 0, 0, 0, 2, 0, 0, 0]);
      }
      this.last = before; /* the ROMs answer an unknown command with the number of the one before it */
      return this.reply(before, 0, 5);
    }
    /* A program that waits for G: see waitingProgram. */
    program(bytes) {
      let out = [];
      for (const b of bytes) {
        const waiting = this.run.steps[this.step];
        if (this.step < 0 ? b !== 0x47 : !waiting || !waiting.confirm) { this.ignored++; continue; }
        if (this.step >= 0 && b !== 6) { this.halted = true; return []; }
        do out = out.concat(this.run.steps[++this.step].bytes); while (!this.run.steps[this.step].confirm && this.step + 1 < this.run.steps.length);
      }
      return Uint8Array.from(out);
    }
    /* Recorded board: a reply exists only for requests that were really made. With run.scope, see scopeSignal, every capture has one. */
    app(bytes) {
      if (this.run.steps) return this.program(bytes);
      let out = '';
      for (const b of bytes) {
        if (b !== 10) { this.line += String.fromCharCode(b); continue; }
        const { id, op, ...args } = JSON.parse(this.line);
        this.line = '';
        const same = (a) => Object.keys(a).length === Object.keys(args).length && Object.keys(a).every((k) => a[k] === args[k]);
        const hit = op === 'scope' && this.run.scope ? { reply: this.run.scope(args) } : this.run.exchanges.find((x) => x.op === op && same(x.args));
        out += JSON.stringify(hit ? { ...hit.reply, id } : { id, ok: false, err: 'not_recorded' }) + '\n';
      }
      return Uint8Array.from(out, (c) => c.charCodeAt(0));
    }
  }

  const ascii = (text) => Array.from(text, (c) => c.charCodeAt(0));
  const le32 = (v) => [v & 255, (v >>> 8) & 255, (v >>> 16) & 255, v >>> 24];
  function packet(flags, codec, seq, count, payload) {
    const head = [...ascii('EBM1'), 1, flags, codec, 0, ...le32(seq), ...le32(0), ...le32(count), ...le32(payload.length)];
    let c = ~0;
    for (const b of head.concat(payload)) { c ^= b; for (let k = 0; k < 8; k++) c = c & 1 ? (c >>> 1) ^ 0x82f63b78 : c >>> 1; }
    return [...head, ...le32(~c), ...payload];
  }

  /* A program that says "Send G to start", ignores everything but G, and then sends text and two EBM1 packets.
   * Like the real ones it waits for the byte 6 after certain steps, and halts if it gets another one.
   * kind: 'instrument', 'capture_stream', which never reads again, or 'damaged' with one wrong bit. */
  function waitingProgram(kind = 'instrument') {
    const capture = kind === 'capture_stream', confirm = !capture;
    const data = (n) => ascii('\nEBM1 G\n\r{').concat(Array.from({ length: 2036 }, (_, i) => (i * 7 + n) & 255));
    const packets = [0, 1].map((n) => packet(capture ? 4 : 0, capture ? 1 : 0, n, 1024, data(n)));
    if (kind === 'damaged') packets[1][300] ^= 4;
    return { boot_text: 'Send G to start\n', steps: [
      { bytes: ascii('mode_flash=00000000\n' + (capture ? '' : 'REG sys=00000001\n')), confirm },
      { bytes: ascii(capture ? '\nEBM1 path=00000004 codec=00000001\n' : 'EBM1_STREAM 2 test\n').concat(packets[0]), confirm },
      { bytes: packets[1], confirm },
      { bytes: packet(1, 0, 2, 0, [...le32(2048), 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]), confirm },
      { bytes: ascii('\nDONE=0000005a\n'), confirm: false },
    ] };
  }

  /* Finished EBM1 data of up to 512 samples per packet, as mcp_rpc sends it. */
  function ebm1(samples) {
    let out = [], blocks = 0;
    for (let at = 0; at < samples.length; at += 512) {
      const part = samples.slice(at, at + 512);
      out = out.concat(packet(0, 0, blocks++, part.length, part.flatMap((v) => [v & 255, v >> 8])));
    }
    return out.concat(packet(1, 0, blocks, 0, [...le32(samples.length), ...le32(0), ...le32(blocks), ...le32(0), ...le32(0), ...le32(0), 1]));
  }

  /* The scope of mcp_rpc. With stim it sends the test signal of the firmware: 25 samples high, 25 low and so on, and one pulse of
   * 75 samples from sample 2000 on. Without, it sends a made-up signal in place of the pin: the same, but between 500 and 3000
   * with some noise, and the 75 samples only with long. It is no measurement and only for tests.
   * fault: 'measurement' or 'transfer'. sent: the last EBM1 data. */
  function scopeSignal() {
    const signal = (args) => {
      const { n, rate_hz } = args, div = Math.floor(2500000 / rate_hz);
      if (rate_hz < 10000 || rate_hz > 83333) return { ok: false, err: 'bad_range' };
      if (signal.fault === 'measurement') return { ok: false, err: 'scope_fail', n, valid: n - 96, bad_ch: 96, bad_desc: 1, dma_err: 16 };
      const high = (i) => i % 50 < 25 || ((args.stim || signal.long) && i >= 2025 && i < 2050);
      const samples = Array.from({ length: n }, (_, i) => (args.stim ? (high(i) ? 4095 : 0) : (high(i) ? 3000 : 500) + (i * 7919) % 13));
      const bytes = signal.sent = ebm1(samples), sum = samples.reduce((a, b) => a + b);
      const wire = bytes.slice();
      if (signal.fault === 'transfer') wire[2 * 1052 + 300] ^= 4; /* in the third packet */
      return {
        ok: true, dma: true, valid: n, bad_ch: 0, bad_desc: 0, dma_err: 0, cyc: Math.round(n * div * 96), timer_hz: 2500000, timer_div: div,
        ch: args.ch, pin: args.ch + 1, rate_hz, n, stim: args.stim, min: Math.min(...samples), max: Math.max(...samples), mean_x16: Math.floor((sum * 16 + n / 2) / n), var_x16: 0,
        ebm1_bytes: bytes.length, ebm1_b64: btoa(String.fromCharCode(...wire)),
      };
    };
    return signal;
  }

  /* Web Serial shaped wrapper. Opening the port raises DTR and RTS, as Linux does. RTS without DTR and then neither is a reset.
   * If DTR was up alone before that, the ROM loader starts; otherwise the chip boots from flash: what was written there
   * (flashRun), or its own firmware.
   * Behind a USB-UART bridge (usbJtag false) each reset also puts a break on the line. With slowReset
   * the chip only sees BOOT if DTR is still up 300 ms after the reset. With bootHeld it always starts its loader. */
  class MockSerialPort {
    constructor(rom, { usbJtag = true, flashRun = null, slowReset = false, bootHeld = false } = {}) {
      Object.assign(this, { rom, usbJtag, flashRun, slowReset, bootHeld, signals: [], lines: [false, false], loader: false, inReset: false, opened: 0, resets: 0, stream: null, lost: false });
    }
    /* As in Chrome: null when the port is closed or gone. After a break the next access gives a new stream. */
    get readable() {
      if (!this.opened || this.lost) return null;
      this.stream = this.stream || new ReadableStream({ start: (c) => { this.out = c; }, cancel: () => { this.stream = null; } });
      return this.stream;
    }
    breakStream(name, text) {
      if (this.stream) this.out.error(new DOMException(text, name));
      this.stream = null;
    }
    unplug() { this.lost = true; this.breakStream('NetworkError', 'The device has been lost.'); }
    emit(bytes) { /* in small packets, as USB does */
      void this.readable;
      for (let i = 0; i < bytes.length; i += 61) this.out.enqueue(Uint8Array.from(bytes.slice(i, i + 61)));
    }
    getInfo() { return this.usbJtag ? { usbVendorId: 0x303a, usbProductId: 0x1001 } : { usbVendorId: 0x10c4, usbProductId: 0xea60 }; }
    async open(options) {
      if (options.baudRate !== 115200) throw new Error('unexpected baud rate');
      this.opened++;
      this.lines = [true, true];
      this.writable = new WritableStream({ write: (chunk) => { this.emit(this.rom.receive(chunk)); } });
    }
    /* Chrome on Linux and macOS changes DTR first and RTS after it, so the chip also sees what is in between. */
    async setSignals({ dataTerminalReady: dtr, requestToSend: rts }) {
      this.signals.push([dtr, rts]);
      this.change(dtr, this.lines[1]);
      this.change(dtr, rts);
    }
    change(dtr, rts) {
      this.lines = [dtr, rts];
      if (this.slowReset && !dtr && Date.now() - this.released > 300) this.rom.faults.noSync = false;
      if (!rts && (dtr || !this.inReset)) this.loader = dtr;
      if (rts && !dtr) this.inReset = true;
      if (rts || !this.inReset) return;
      this.inReset = false;
      this.resets++;
      this.rom.reset();
      if (this.slowReset) { this.released = Date.now(); this.rom.faults.noSync = true; }
      if (!this.usbJtag) this.breakStream('BreakError', 'Break received');
      if (this.bootHeld) this.emit(ascii('rst:0x15 (USB_UART_CHIP_RESET),boot:0x23 (DOWNLOAD(USB/UART0))\r\nwaiting for download\r\n'));
      else if (!this.loader && this.flashRun && this.rom.writtenFlash) {
        this.rom.mode = 'app';
        this.rom.run = this.flashRun;
        this.emit(ascii(this.flashRun.boot_text));
      } else if (!this.loader && this.rom.own) {
        this.rom.mode = 'own';
        this.emit(ascii('rst:0x15 (USB_UART_CHIP_RESET),boot:0x2b (SPI_FAST_FLASH_BOOT)\r\n' + this.rom.own));
      }
      this.loader = false;
    }
    async close() { this.opened--; }
  }

  return { MockRom, MockSerialPort, MAGIC, waitingProgram, scopeSignal, ebm1 };
});
