/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Client for the ESP32 / ESP32-C3 / ESP32-C5 / ESP32-S3 mask ROM serial loader.
 * Plain script: a browser gets globalThis.EspRomSlip, Node gets module.exports.
 * Protocol reference: Espressif "Serial Protocol" chapter of the esptool documentation. */
(function (root, factory) {
  'use strict';
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.EspRomSlip = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const OP = Object.freeze({
    FLASH_BEGIN: 0x02, FLASH_DATA: 0x03,
    MEM_BEGIN: 0x05, MEM_END: 0x06, MEM_DATA: 0x07,
    SYNC: 0x08, WRITE_REG: 0x09, READ_REG: 0x0a, SPI_ATTACH: 0x0d, GET_SECURITY_INFO: 0x14,
  });
  const BLOCK = 0x400;
  const MAGIC_REG = 0x40001000;
  const MAX_FRAME = 8 + 0xffff; /* header plus the largest 16-bit length */

  /* ram: address windows a loader segment may use. mapped: flash windows seen through the cache.
   * mac: eFuse words with the board's MAC address. wdt: RTC and super watchdog, each with its write lock.
   * swdKey opens the second lock, swdFeed is the bit that lets the super watchdog feed itself.
   * busReset: PCR_RESET_EVENT_BYPASS, see connect(). */
  const CHIPS = Object.freeze({
    esp32: {
      key: 'esp32', name: 'ESP32', imageId: 0, magics: [0x00f01d83], mac: 0x3ff5a004, flashOffset: 0x1000, flashBeginWords: 4,
      ram: [[0x3ffae000, 0x40000000], [0x40080000, 0x400c0000]],
      mapped: [[0x3f400000, 0x3f800000], [0x400d0000, 0x40400000]],
      wdt: null,
    },
    esp32c3: {
      key: 'esp32c3', name: 'ESP32-C3', imageId: 5, magics: [0x6921506f, 0x1b31506f, 0x4881606f, 0x4361606f], mac: 0x60008844, flashOffset: 0, flashBeginWords: 5,
      ram: [[0x3fc80000, 0x3fce0000], [0x4037c000, 0x403e0000]],
      mapped: [[0x3c000000, 0x3c800000], [0x42000000, 0x42800000]],
      wdt: { cfg: 0x60008090, cfgLock: 0x600080a8, swd: 0x600080ac, swdLock: 0x600080b0, swdKey: 0x8f1d312a, swdFeed: 0x80000000 },
    },
    esp32c5: { /* found by its chip id; values as in esptool 4.12 and ESP-IDF's register headers */
      key: 'esp32c5', name: 'ESP32-C5', imageId: 23, magics: [], mac: 0x600b4844, flashOffset: 0x2000, flashBeginWords: 5,
      ram: [[0x40800000, 0x40860000]],
      mapped: [[0x42000000, 0x44000000]],
      wdt: { cfg: 0x600b1c00, cfgLock: 0x600b1c18, swd: 0x600b1c1c, swdLock: 0x600b1c20, swdKey: 0x50d83aa1, swdFeed: 0x00040000 },
      busReset: 0x60096174,
    },
    esp32s3: {
      key: 'esp32s3', name: 'ESP32-S3', imageId: 9, magics: [0x00000009], mac: 0x60007044, flashOffset: 0, flashBeginWords: 5,
      ram: [[0x3fc88000, 0x3fd00000], [0x40370000, 0x403e0000]],
      mapped: [[0x3c000000, 0x3e000000], [0x42000000, 0x44000000]],
      wdt: { cfg: 0x60008098, cfgLock: 0x600080b0, swd: 0x600080b4, swdLock: 0x600080b8, swdKey: 0x8f1d312a, swdFeed: 0x80000000 },
    },
  });

  const ROM_ERRORS = {
    5: 'message invalid', 6: 'failed to act on message', 7: 'checksum mismatch in message',
    8: 'flash write error', 9: 'flash read error', 10: 'flash read length error', 11: 'deflate error',
  };

  class SlipError extends Error {}
  class ImageError extends Error {}
  class RomTimeout extends Error {}
  class RomError extends Error {}
  class UnknownChip extends RomError {}

  const hex = (v, w = 8) => '0x' + (v >>> 0).toString(16).padStart(w, '0');
  const opName = (op) => Object.keys(OP).find((k) => OP[k] === op) || hex(op, 2);

  function concat(parts) {
    const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
    let at = 0;
    for (const p of parts) { out.set(p, at); at += p.length; }
    return out;
  }

  function words(...values) {
    const out = new Uint8Array(values.length * 4);
    const dv = new DataView(out.buffer);
    values.forEach((v, i) => dv.setUint32(i * 4, v >>> 0, true));
    return out;
  }

  /* ---------- SLIP ---------- */

  function slipEncode(payload) {
    const out = [0xc0];
    for (const b of payload) {
      if (b === 0xc0) out.push(0xdb, 0xdc);
      else if (b === 0xdb) out.push(0xdb, 0xdd);
      else out.push(b);
    }
    out.push(0xc0);
    return Uint8Array.from(out);
  }

  /* Incremental decoder. feed() stops right after one complete frame so that bytes which
   * follow it (for example the text of a program that has just started) are not swallowed. */
  class SlipReader {
    constructor() { this.outside = []; this.reset(); }
    reset() { this.inFrame = false; this.escaped = false; this.buf = []; }
    feed(bytes, start = 0) {
      for (let i = start; i < bytes.length; i++) {
        const b = bytes[i];
        if (!this.inFrame) {
          if (b === 0xc0) this.inFrame = true;
          else this.outside.push(b);
        } else if (this.escaped) {
          if (b !== 0xdc && b !== 0xdd) {
            this.reset();
            throw new SlipError('invalid SLIP escape 0xdb ' + hex(b, 2));
          }
          this.buf.push(b === 0xdc ? 0xc0 : 0xdb);
          this.escaped = false;
        } else if (b === 0xdb) {
          this.escaped = true;
        } else if (b === 0xc0) {
          if (!this.buf.length) continue; /* back-to-back delimiters */
          const frame = Uint8Array.from(this.buf);
          this.reset();
          return { frame, next: i + 1 };
        } else {
          this.buf.push(b);
        }
        if (this.buf.length > MAX_FRAME) {
          this.reset();
          throw new SlipError('SLIP frame too long');
        }
      }
      return { frame: null, next: bytes.length };
    }
    end() {
      if (this.inFrame) {
        this.reset();
        throw new SlipError('truncated SLIP frame');
      }
    }
  }

  /* Decode exactly one frame that fills the whole input. */
  function slipDecode(bytes) {
    if (!bytes.length || bytes[0] !== 0xc0) throw new SlipError('SLIP frame must start with 0xc0');
    const reader = new SlipReader();
    const { frame, next } = reader.feed(bytes);
    if (!frame) { reader.end(); throw new SlipError('truncated SLIP frame'); }
    if (next !== bytes.length) throw new SlipError('bytes after SLIP frame');
    return frame;
  }

  /* ---------- Commands and responses ---------- */

  function xorChecksum(data, seed = 0xef) {
    let c = seed;
    for (const b of data) c ^= b;
    return c & 0xff;
  }

  function buildCommand(op, data = new Uint8Array(0), checksum = 0) {
    if (data.length > 0xffff) throw new RangeError('command data too long');
    const head = new Uint8Array(8);
    const dv = new DataView(head.buffer);
    dv.setUint8(1, op);
    dv.setUint16(2, data.length, true);
    dv.setUint32(4, checksum >>> 0, true);
    return concat([head, data]);
  }

  /* extra: length of the data that some commands return ahead of the two status bytes. */
  function parseResponse(frame, extra = 0) {
    if (frame.length < 10 + extra) throw new RomError('ROM response too short: ' + frame.length + ' bytes');
    const dv = new DataView(frame.buffer, frame.byteOffset, frame.length);
    if (dv.getUint8(0) !== 1) throw new RomError('not a ROM response (direction ' + dv.getUint8(0) + ')');
    const size = dv.getUint16(2, true);
    if (size !== frame.length - 8) throw new RomError('ROM response length field ' + size + ', got ' + (frame.length - 8));
    return { op: dv.getUint8(1), value: dv.getUint32(4, true), data: frame.subarray(8, 8 + extra), failed: frame[8 + extra] !== 0, code: frame[9 + extra] };
  }

  /* ---------- SHA-256 (WebCrypto is missing on plain http pages) ---------- */

  const K = (() => {
    const k = [];
    for (let n = 2; k.length < 64; n++) {
      let prime = true;
      for (let d = 2; d * d <= n; d++) if (n % d === 0) { prime = false; break; }
      if (prime) { const r = Math.cbrt(n); k.push(((r - Math.floor(r)) * 0x100000000) >>> 0); }
    }
    return Uint32Array.from(k);
  })();

  function sha256(data) {
    const h = Uint32Array.of(0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19);
    const total = (((data.length + 8) >> 6) + 1) << 6;
    const msg = new Uint8Array(total);
    msg.set(data);
    msg[data.length] = 0x80;
    const dv = new DataView(msg.buffer);
    dv.setUint32(total - 8, Math.floor(data.length / 0x20000000));
    dv.setUint32(total - 4, (data.length << 3) >>> 0);
    const w = new Uint32Array(64);
    const rot = (x, n) => (x >>> n) | (x << (32 - n));
    for (let p = 0; p < total; p += 64) {
      for (let i = 0; i < 16; i++) w[i] = dv.getUint32(p + i * 4);
      for (let i = 16; i < 64; i++) {
        const a = w[i - 15], b = w[i - 2];
        w[i] = w[i - 16] + w[i - 7] + (rot(a, 7) ^ rot(a, 18) ^ (a >>> 3)) + (rot(b, 17) ^ rot(b, 19) ^ (b >>> 10));
      }
      let [a, b, c, d, e, f, g, x] = h;
      for (let i = 0; i < 64; i++) {
        const t1 = (x + (rot(e, 6) ^ rot(e, 11) ^ rot(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i]) | 0;
        const t2 = ((rot(a, 2) ^ rot(a, 13) ^ rot(a, 22)) + ((a & b) ^ (a & c) ^ (b & c))) | 0;
        x = g; g = f; f = e; e = (d + t1) | 0; d = c; c = b; b = a; a = (t1 + t2) | 0;
      }
      h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += x;
    }
    const out = new Uint8Array(32);
    const odv = new DataView(out.buffer);
    h.forEach((v, i) => odv.setUint32(i * 4, v));
    return out;
  }

  const toHex = (bytes) => Array.from(bytes, (b) => b.toString(16).padStart(2, '0')).join('');

  /* ---------- 0xE9 image ---------- */

  const within = (ranges, lo, hi) => ranges.some(([a, b]) => lo >= a && hi <= b);

  /* Every check is mandatory. An image without the appended SHA-256 is refused too.
   * kind is 'ram' when the file ends with the digest and all segments are in SRAM. It is 'flash'
   * when a segment is flash mapped or when execute-in-place data follows the digest. That
   * trailing data is NOT covered by the digest, so callers should also compare fileSha256. */
  function parseImage(bytes, expectChip) {
    const fail = (m) => { throw new ImageError(m); };
    if (bytes.length < 24) fail('file too short for an ESP image header');
    if (bytes[0] !== 0xe9) fail('bad image magic ' + hex(bytes[0], 2) + ', expected 0xe9');
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
    const count = bytes[1];
    if (count < 1 || count > 16) fail('bad segment count ' + count);
    const entry = dv.getUint32(4, true);
    const imageId = dv.getUint16(12, true);
    const chip = Object.values(CHIPS).find((c) => c.imageId === imageId);
    if (!chip) fail('unsupported chip id ' + imageId);
    if (expectChip && expectChip !== chip.key) {
      fail('image is for ' + chip.name + ' but the board is ' + (CHIPS[expectChip] ? CHIPS[expectChip].name : expectChip));
    }
    if (bytes[23] !== 1) fail('image has no appended SHA-256 (hash_appended = ' + bytes[23] + ')');

    const segments = [];
    let at = 24, xor = 0xef, mapped = false;
    for (let i = 0; i < count; i++) {
      if (at + 8 > bytes.length) fail('truncated header of segment ' + i);
      const addr = dv.getUint32(at, true), size = dv.getUint32(at + 4, true);
      at += 8;
      if (!size || size % 4) fail('bad size of segment ' + i + ': ' + size);
      if (at + size > bytes.length) fail('truncated data of segment ' + i);
      const isMapped = within(chip.mapped, addr, addr + size);
      if (!isMapped && !within(chip.ram, addr, addr + size)) fail('segment ' + i + ' at ' + hex(addr) + ' is outside ' + chip.name + ' memory');
      if (segments.some((s) => addr < s.addr + s.data.length && s.addr < addr + size)) fail('segment ' + i + ' overlaps another');
      mapped = mapped || isMapped;
      const data = bytes.subarray(at, at + size);
      xor = xorChecksum(data, xor);
      segments.push({ addr, data });
      at += size;
    }
    if (!segments.some((s) => entry >= s.addr && entry < s.addr + s.data.length)) fail('entry point ' + hex(entry) + ' is outside every segment');
    const checksumAt = at | 15;
    const end = checksumAt + 1 + 32;
    if (end > bytes.length) fail('truncated checksum or SHA-256');
    if (bytes[checksumAt] !== xor) fail('XOR checksum mismatch: stored ' + hex(bytes[checksumAt], 2) + ', computed ' + hex(xor, 2));
    const digest = toHex(sha256(bytes.subarray(0, checksumAt + 1)));
    if (toHex(bytes.subarray(checksumAt + 1, end)) !== digest) fail('appended SHA-256 mismatch');
    const trailing = bytes.length - end;
    return {
      bytes, chip, entry, segments, checksum: xor, digest, trailing,
      kind: mapped || trailing ? 'flash' : 'ram', fileSha256: toHex(sha256(bytes)),
    };
  }

  /* ---------- Loader ---------- */

  /* io: write(bytes), read(timeoutMs) -> bytes or null on timeout, unread(bytes), usbJtag flag. */
  class RomLoader {
    constructor(io, log = () => {}) {
      this.io = io; this.log = log; this.reader = new SlipReader(); this.rest = new Uint8Array(0); this.chip = null;
    }

    async frame(deadline) {
      for (;;) {
        if (this.rest.length) {
          const chunk = this.rest;
          this.rest = new Uint8Array(0); /* a bad escape discards the rest of the chunk */
          const { frame, next } = this.reader.feed(chunk);
          this.rest = chunk.subarray(next);
          if (frame) { this.reader.outside = []; return frame; }
        }
        const left = deadline - Date.now();
        const chunk = left > 0 ? await this.io.read(left) : null;
        if (!chunk) throw new RomTimeout('no answer from the ROM loader');
        this.rest = chunk;
      }
    }

    async command(op, data, checksum = 0, timeoutMs = 3000, extra = 0) {
      await this.io.write(slipEncode(buildCommand(op, data, checksum)));
      const deadline = Date.now() + timeoutMs;
      for (;;) {
        const r = parseResponse(await this.frame(deadline), extra);
        if (r.op !== op) continue; /* extra SYNC replies */
        if (r.failed) throw new RomError(opName(op) + ' refused by ROM: ' + (ROM_ERRORS[r.code] || 'code ' + hex(r.code, 2)));
        return extra ? r.data : r.value;
      }
    }

    async sync(attempts = 10) {
      const data = concat([Uint8Array.of(7, 7, 0x12, 0x20), new Uint8Array(32).fill(0x55)]);
      for (let i = 0; i < attempts; i++) {
        try {
          await this.command(OP.SYNC, data, 0, 150);
        } catch (e) {
          if (e instanceof RomTimeout || e instanceof SlipError || e instanceof RomError) continue;
          throw e;
        }
        try { for (;;) await this.frame(Date.now() + 60); } catch (e) { if (!(e instanceof RomTimeout)) throw e; }
        return;
      }
      throw new RomTimeout('the board did not enter its ROM loader; hold BOOT, tap RESET, release BOOT and try again');
    }

    readReg(addr) { return this.command(OP.READ_REG, words(addr)); }
    writeReg(addr, value) { return this.command(OP.WRITE_REG, words(addr, value, 0xffffffff, 0)); }

    /* The magic word differs between ROM revisions of a chip. ROMs since the ESP32-C3 also report a chip id,
     * which does not. The classic ESP32 lacks that command, so it is only sent after an unknown magic word. */
    async detectChip() {
      const magic = await this.readReg(MAGIC_REG), chips = Object.values(CHIPS);
      let chip = chips.find((c) => c.magics.includes(magic));
      if (!chip) {
        const id = await this.readChipId();
        chip = chips.find((c) => c.imageId === id);
      }
      if (!chip) throw new UnknownChip('unknown chip magic ' + hex(magic));
      this.chip = chip;
      return chip;
    }

    /* Null if the ROM does not report one: it answers with a short refusal or not at all. */
    async readChipId() {
      try {
        const info = await this.command(OP.GET_SECURITY_INFO, undefined, 0, 500, 20);
        return new DataView(info.buffer, info.byteOffset).getUint32(12, true);
      } catch (e) {
        if (e instanceof RomError || e instanceof RomTimeout) return null;
        throw e;
      }
    }

    async readMac() {
      const low = await this.readReg(this.chip.mac), high = await this.readReg(this.chip.mac + 4);
      return [high >>> 8, high, low >>> 24, low >>> 16, low >>> 8, low].map((b) => (b & 255).toString(16).padStart(2, '0')).join(':');
    }

    /* Over USB Serial/JTAG the RTC watchdogs keep running in the ROM and would reset a slow load. */
    async stopWatchdogs() {
      const w = this.chip.wdt;
      if (!w || !this.io.usbJtag) return false;
      await this.writeReg(w.cfgLock, 0x50d83aa1);
      await this.writeReg(w.cfg, 0);
      await this.writeReg(w.cfgLock, 0);
      await this.writeReg(w.swdLock, w.swdKey);
      await this.writeReg(w.swd, ((await this.readReg(w.swd)) | w.swdFeed) >>> 0);
      await this.writeReg(w.swdLock, 0);
      return true;
    }

    async connect() {
      await this.sync();
      await this.detectChip();
      await this.stopWatchdogs();
      this.log(this.chip.name + ', MAC ' + await this.readMac());
      /* The reset into the loader leaves the C5's internal bus alone. If it came during a flash read, the bus is stuck, and no
       * program in flash would start afterwards. With 0 here, the next reset frees it. The setting is gone after a power-up. */
      if (this.chip.busReset && this.io.usbJtag) await this.writeReg(this.chip.busReset, 0);
      return this.chip;
    }

    checkTarget(image, kind) {
      if (!this.chip) throw new RomError('connect to the board first');
      if (image.chip.key !== this.chip.key) throw new ImageError('image is for ' + image.chip.name + ' but the board is ' + this.chip.name);
      if (image.kind !== kind) {
        throw new ImageError(kind === 'ram'
          ? 'this is a flash image; its execute-in-place part cannot run from RAM'
          : 'this is a RAM image; it must not be written to flash');
      }
    }

    async sendBlocks(op, data, pad, progress) {
      const count = Math.ceil(data.length / BLOCK);
      for (let seq = 0; seq < count; seq++) {
        let part = data.subarray(seq * BLOCK, (seq + 1) * BLOCK);
        if (pad && part.length < BLOCK) part = concat([part, new Uint8Array(BLOCK - part.length).fill(0xff)]);
        await this.command(op, concat([words(part.length, seq, 0, 0), part]), xorChecksum(part));
        progress(Math.min(BLOCK, data.length - seq * BLOCK));
      }
    }

    async loadRam(image, onProgress = () => {}) {
      this.checkTarget(image, 'ram');
      const total = image.segments.reduce((n, s) => n + s.data.length, 0);
      let done = 0;
      for (const s of image.segments) {
        await this.command(OP.MEM_BEGIN, words(s.data.length, Math.ceil(s.data.length / BLOCK), BLOCK, s.addr));
        await this.sendBlocks(OP.MEM_DATA, s.data, false, (n) => onProgress((done += n) / total));
      }
      const acknowledged = await this.memEnd(image.entry);
      return { bytes: done, acknowledged };
    }

    /* The program may start before the ROM's reply has left the UART. Only silence is accepted here:
     * a reply that reports an error still fails. */
    async memEnd(entrypoint) {
      try { await this.command(OP.MEM_END, words(entrypoint ? 0 : 1, entrypoint), 0, 500); return true; } catch (e) {
        if (e instanceof RomTimeout) return false;
        throw e;
      }
    }

    /* confirmedSha256 must be the hash of this exact file, taken from an explicit user action.
     * The ROM stays in its loader afterwards, so reset the board to start the program. There is no
     * FLASH_END: the ROMs refuse it here, and esptool does not send it to them either. */
    async flash(image, confirmedSha256, onProgress = () => {}) {
      this.checkTarget(image, 'flash');
      if (confirmedSha256 !== image.fileSha256) throw new RomError('flash write was not confirmed for this file');
      const { bytes, chip } = image;
      await this.command(OP.SPI_ATTACH, words(0, 0));
      const begin = [bytes.length, Math.ceil(bytes.length / BLOCK), BLOCK, chip.flashOffset];
      if (chip.flashBeginWords === 5) begin.push(0); /* not encrypted */
      await this.command(OP.FLASH_BEGIN, words(...begin), 0, Math.max(10000, bytes.length * 0.04)); /* erases first */
      let done = 0;
      await this.sendBlocks(OP.FLASH_DATA, bytes, true, (n) => onProgress((done += n) / bytes.length));
      return { bytes: done, offset: chip.flashOffset };
    }

    /* Give bytes that arrived after the last reply back to the port. */
    release() {
      const left = concat([Uint8Array.from(this.reader.outside), this.rest]);
      this.reader = new SlipReader();
      this.rest = new Uint8Array(0);
      if (left.length) this.io.unread(left);
    }
  }

  /* ---------- Web Serial port ---------- */

  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

  class WebSerialPort {
    constructor(port) {
      this.port = port; this.queue = []; this.waiter = null; this.closing = false; this.closed = false; this.error = null;
      const info = port.getInfo ? port.getInfo() : {};
      this.usbJtag = info.usbVendorId === 0x303a && info.usbProductId === 0x1001;
    }
    async open() {
      await this.port.open({ baudRate: 115200, bufferSize: 16384 });
      this.writer = this.port.writable.getWriter();
      this.pump = this.run();
    }
    /* Resetting a board behind a USB-UART bridge can put a break on the line. That ends the current
     * stream, not the port: port.readable then holds a new stream. It is null once the port is gone. */
    async run() {
      while (!this.closing && this.port.readable) {
        this.reader = this.port.readable.getReader();
        try {
          for (;;) {
            const { value, done } = await this.reader.read();
            if (done) break;
            if (value && value.length) { this.queue.push(value); this.wake(); }
          }
        } catch (e) { this.error = e; } finally { this.reader.releaseLock(); }
      }
      this.closed = true;
      this.wake();
    }
    wake() { const w = this.waiter; this.waiter = null; if (w) w(); }
    async read(timeoutMs) {
      if (!this.queue.length && !this.closed) {
        await new Promise((resolve) => {
          const t = setTimeout(resolve, timeoutMs);
          this.waiter = () => { clearTimeout(t); resolve(); };
        });
        this.waiter = null;
      }
      if (this.queue.length) return this.queue.shift();
      if (this.closed) throw new Error('the serial port closed' + (this.error ? ': ' + this.error.message : ''));
      return null;
    }
    unread(bytes) { this.queue.unshift(bytes); }
    flushInput() { this.queue = []; }
    write(bytes) {
      if (this.closed) return Promise.reject(new Error('the serial port is closed'));
      return this.writer.write(bytes);
    }
    lines(dtr, rts) { return this.port.setSignals({ dataTerminalReady: dtr, requestToSend: rts }); }
    /* hold: how long BOOT stays low after the reset is released, on boards with a USB-UART bridge. */
    async enterLoader(hold = 50) {
      if (this.usbJtag) {
        /* Opening the port has raised both lines. Do not lower both at once: Chrome on Linux and macOS lowers DTR first, and RTS
         * alone is a reset. The chip would start its own firmware and be stopped again in the middle of its boot loader. */
        await this.lines(true, false); await sleep(100);
        await this.lines(true, true); /* pass through (1,1), never (0,0) */
        await this.lines(false, true); await sleep(100);
        await this.lines(false, false);
      } else {
        await this.lines(false, true); await sleep(100);
        await this.lines(true, false); await sleep(hold);
        await this.lines(false, false);
      }
      await sleep(50);
      this.flushInput();
    }
    async hardReset() {
      await this.lines(false, true); await sleep(200);
      await this.lines(false, false); await sleep(200);
    }
    /* Reset the board into the program in its flash. False if its ROM says that it waits in its loader instead, as it can after
     * a start with BOOT held. A program that takes over the USB pins makes the port disappear. That is fine here. */
    async restart() {
      let text = '';
      try {
        this.flushInput();
        await this.hardReset();
        for (const end = Date.now() + 300; Date.now() < end;) text += String.fromCharCode(...((await this.read(end - Date.now())) || []));
      } catch (e) {
        await Promise.race([this.pump, sleep(500)]); /* the reading ends if the port is gone */
        if (!this.closed) throw e;
      }
      return !text.includes('waiting for download');
    }
    async close() {
      this.closing = true;
      try { await this.reader.cancel(); } catch (e) { /* already gone */ }
      await this.pump;
      this.writer.releaseLock();
      try { await this.port.close(); } catch (e) { /* unplugged */ }
    }
  }

  /* Reset the board into its ROM loader and identify it. The reset line of some boards rises so slowly
   * that BOOT is already released when the chip looks at it, so the second try holds BOOT longer.
   * Both times are the ones esptool uses. */
  async function openLoader(port, log) {
    for (const hold of [50, 550]) {
      await port.enterLoader(hold);
      const loader = new RomLoader(port, log);
      try { await loader.connect(); return loader; } catch (e) {
        if (hold === 550 || !(e instanceof RomTimeout)) throw e;
      }
    }
  }

  return {
    OP, BLOCK, CHIPS, MAGIC_REG, SlipError, ImageError, RomTimeout, RomError, UnknownChip, SlipReader, RomLoader, WebSerialPort, openLoader,
    slipEncode, slipDecode, xorChecksum, buildCommand, parseResponse, sha256, toHex, hex, words, concat, parseImage,
  };
});
