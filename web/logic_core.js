/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. Logic captures without a board, a server or a library: read an EBM1 burst of eight one-bit
 * channels, measure every pulse and find the odd ones, decode SPI, I2C and UART, write a VCD file.
 *
 * Plain script: a browser gets globalThis.LogicCore, Node gets module.exports, and an ES module can import it
 * for the global. web/logic.html carries an exact copy, so that the page works as a single file.
 *
 * A capture is a Uint8Array with one byte per sample: bit 0 is CH0, bit 7 is CH7. Every position and every
 * width is a whole number of samples. Input that cannot be right throws a LogicError. */
(function (root, factory) {
  'use strict';
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.LogicCore = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  class LogicError extends Error {}
  const fail = (message) => { throw new LogicError(message); };
  const CHANNELS = 8;

  /* ---------- EBM1 ---------- */

  /* CRC-32C (Castagnoli, reflected 0x82F63B78) */
  const CRC_TABLE = Uint32Array.from({ length: 256 }, (_, i) => {
    let c = i;
    for (let k = 0; k < 8; k++) c = (c >>> 1) ^ (c & 1 ? 0x82f63b78 : 0);
    return c >>> 0;
  });

  function crc32c(...parts) {
    let c = 0xffffffff;
    for (const p of parts) for (let i = 0; i < p.length; i++) c = CRC_TABLE[(p[i] ^ c) & 255] ^ (c >>> 8);
    return (c ^ 0xffffffff) >>> 0;
  }

  const MAGIC = 0x45424d31, HEADER = 28, CLOSE = 25;

  /* Read one finished burst: raw data frames numbered from 0, then one close frame with the totals. The payload
   * bytes are the samples. A stream that is damaged, incomplete or continues after its end gives no samples.
   * Returns { samples, frames: [{ start, length, crc }], bytes }. */
  function decodeEbm1(bytes) {
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const u64 = (at) => dv.getBigUint64(at, true);
    const frames = [], parts = [];
    let at = 0, total = 0;
    while (at < bytes.length) {
      const name = 'frame ' + frames.length;
      if (at + HEADER > bytes.length) fail(name + ' is cut off inside its header');
      if (dv.getUint32(at) !== MAGIC) fail(at ? name + ' does not start with EBM1' : 'this is not an EBM1 stream');
      const [version, flags, codec, reserved] = bytes.subarray(at + 4, at + 8);
      const seq = u64(at + 8), count = dv.getUint32(at + 16, true), size = dv.getUint32(at + 20, true), crc = dv.getUint32(at + 24, true);
      const body = at + HEADER, end = body + size;
      if (end > bytes.length) fail(name + ' is cut off: ' + size + ' bytes announced, ' + (bytes.length - body) + ' present');
      const payload = bytes.subarray(body, end);
      if (crc32c(bytes.subarray(at, at + 24), payload) !== crc) fail(name + ' is damaged: its CRC-32C does not match');
      if (version !== 1 || reserved !== 0) fail(name + ' has an unknown EBM1 version');
      at = end;
      if (flags === 1) {
        if (count !== 0 || codec !== 0 || size !== CLOSE) fail('the close frame has a wrong shape');
        const produced = u64(body), emitted = u64(body + 8), dropped = u64(body + 16);
        if (dropped !== 0n) fail('the chip dropped ' + dropped + ' frames, so the capture has gaps');
        if (bytes[body + 24] !== 1) fail('the chip did not finish this stream');
        if (seq !== emitted || emitted !== BigInt(frames.length) || produced * 2n !== BigInt(total)) fail('the totals in the close frame do not match the data');
        if (at !== bytes.length) fail((bytes.length - at) + ' bytes follow the close frame');
        if (!total) fail('the stream has no data');
        const samples = new Uint8Array(total);
        parts.forEach((p, i) => samples.set(p, frames[i].start));
        return { samples, frames, bytes: bytes.length };
      }
      if (flags !== 0 || codec !== 0) fail(name + ' does not hold raw samples');
      if (seq !== BigInt(frames.length)) fail(name + ' is missing: number ' + seq + ' comes in its place');
      if (count < 1 || count > 65536 || size !== count * 2) fail(name + ' has a wrong length');
      frames.push({ start: total, length: size, crc });
      parts.push(payload);
      total += size;
    }
    return fail(bytes.length ? 'the close frame is missing, so the end may be missing too' : 'the file is empty');
  }

  /* The same framing as the firmware: two samples per 16-bit component, 2048 samples per frame. */
  function encodeEbm1(samples, perFrame = 2048) {
    if (!samples.length || samples.length % 2 || perFrame % 2) fail('EBM1 carries an even number of samples');
    const count = Math.ceil(samples.length / perFrame);
    const out = new Uint8Array(samples.length + (count + 1) * HEADER + CLOSE), dv = new DataView(out.buffer);
    let at = 0;
    const put = (seq, flags, components, payload) => {
      dv.setUint32(at, MAGIC);
      out[at + 4] = 1; out[at + 5] = flags;
      dv.setBigUint64(at + 8, BigInt(seq), true);
      dv.setUint32(at + 16, components, true);
      dv.setUint32(at + 20, payload.length, true);
      dv.setUint32(at + 24, crc32c(out.subarray(at, at + 24), payload), true);
      out.set(payload, at + HEADER);
      at += HEADER + payload.length;
    };
    for (let seq = 0; seq < count; seq++) {
      const payload = samples.subarray(seq * perFrame, (seq + 1) * perFrame);
      put(seq, 0, payload.length / 2, payload);
    }
    const close = new Uint8Array(CLOSE), totals = new DataView(close.buffer);
    totals.setBigUint64(0, BigInt(samples.length / 2), true);
    totals.setBigUint64(8, BigInt(count), true);
    close[24] = 1;
    put(count, 1, 0, close);
    return out;
  }

  /* ---------- Pulses ---------- */

  /* For each channel, the position of every sample that differs from the one before. */
  function findEdges(samples) {
    const scan = (found) => {
      for (let i = 1; i < samples.length; i++) {
        for (let x = samples[i] ^ samples[i - 1]; x; x &= x - 1) found(31 - Math.clz32(x & -x), i);
      }
    };
    const count = new Uint32Array(CHANNELS);
    scan((ch) => { count[ch]++; });
    const edges = Array.from(count, (n) => new Uint32Array(n));
    count.fill(0);
    scan((ch, i) => { edges[ch][count[ch]++] = i; });
    return edges;
  }

  const sum = (values) => { let s = 0; for (const v of values) s += v; return s; };

  /* counts: Map from width to number of pulses. */
  function spread(counts) {
    const widths = [...counts.keys()].sort((a, b) => a - b), n = sum(counts.values());
    const ranked = (rank) => widths.find((w) => (rank -= counts.get(w)) < 0);
    return n ? { min: widths[0], median: (ranked((n - 1) >> 1) + ranked(n >> 1)) / 2, max: widths.at(-1) } : { min: null, median: null, max: null };
  }

  /* Which widths are normal for the pulses of one level. A clock that is not in step with the sample clock
   * alternates between two neighbouring widths, so one sample more or less means nothing. */
  function normalWidths(counts) {
    const n = sum(counts.values());
    if (n < 8) return null;
    let usual = 0;
    for (const [w, c] of counts) if (!usual || c > counts.get(usual) || (c === counts.get(usual) && w < usual)) usual = w;
    const near = counts.get(usual) + (counts.get(usual - 1) || 0) + (counts.get(usual + 1) || 0);
    return near >= 0.9 * n ? { usual, shortest: usual - 1, longest: usual + 1 } : { usual, shortest: usual / 3, longest: Infinity };
  }

  /* Measure every complete pulse. The first and the last level of a channel are cut off by the ends of the
   * capture, so they are not pulses.
   *
   * A glitch is a pulse with an abnormal width. expected[channel] is the only right width, if it is known.
   * Otherwise the usual width of each level is the most frequent one, and there have to be 8 pulses to tell:
   *   - A steady channel (90 % of the pulses within one sample of the usual width): every shorter pulse is a
   *     glitch. So is a longer one, unless the channel also rests, as the clock of a bus does.
   *   - Any other channel carries data: a pulse shorter than a third of the usual width is a glitch.
   *
   * frames (from decodeEbm1) does not change any width: pulses are measured straight across frame boundaries.
   * It only fills in boundary, the first sample of a frame that starts inside or at an end of the glitch.
   *
   * Returns per channel { first, edges, pulses, min, median, max, glitches: [{ channel, start, width, level,
   * usual, boundary }] }. first is the level of sample 0. min, median and max are null without a complete pulse. */
  function measure(samples, { frames = [], expected = [] } = {}) {
    return findEdges(samples).map((edges, channel) => {
      const first = samples[0] >> channel & 1, pulses = Math.max(0, edges.length - 1);
      const level = (k) => first ^ (k + 1 & 1), width = (k) => edges[k + 1] - edges[k];
      const both = new Map(), each = [new Map(), new Map()];
      for (let k = 0; k < pulses; k++) for (const c of [both, each[level(k)]]) c.set(width(k), (c.get(width(k)) || 0) + 1);
      const all = spread(both), only = expected[channel];
      const normal = only ? Array(2).fill({ usual: only, shortest: only, longest: only }) : each.map(normalWidths);
      const rests = !only && Math.max(all.max, edges[0], samples.length - edges.at(-1)) > 8 * Math.max(...normal.map((n) => (n ? n.usual : 0)));
      const glitches = [];
      for (let k = 0, f = 1; k < pulses; k++) {
        const n = normal[level(k)], w = width(k), start = edges[k];
        if (!n || (w >= n.shortest && (w <= n.longest || rests))) continue;
        while (f < frames.length && frames[f].start < start) f++;
        const boundary = f < frames.length && frames[f].start <= start + w ? frames[f].start : null;
        glitches.push({ channel, start, width: w, level: level(k), usual: n.usual, boundary });
      }
      return { first, edges, pulses, ...all, glitches };
    });
  }

  /* The test signal that the firmware edma40_zero_discard puts on its own inputs: a timer on each of CH0 to CH3
   * and fixed levels on the others, with CH7 low and CH6 high as guard bits. The numbers are those of
   * baremetal/sci/zero_discard_audit.h: half periods in samples, at 40 MHz. */
  const EDMA40 = { widths: [20, 10, 40, 80], guardMask: 0xc0, guard: 0x40 };

  /* The check that the firmware makes on such a burst. Returns null if this is some other signal, otherwise
   * { guardBad: number of samples with wrong guard bits, channels: as measure() with the known widths, wrong:
   * number of pulses on CH0 to CH3 with another width, seam: see below }.
   *
   * seam is the first sample that went into the second memory. The result has the width of the pulse across it
   * for each timer. If an edge falls exactly on it, two pulses touch it: then a wrong one counts, the last if both
   * are wrong. */
  function checkEdma40(samples, { frames = [], seam = 0 } = {}) {
    const channels = measure(samples, { frames, expected: EDMA40.widths }), timers = channels.slice(0, 4);
    if (timers.some((c, ch) => c.median !== EDMA40.widths[ch])) return null;
    let guardBad = 0;
    for (let i = 0; i < samples.length; i++) if ((samples[i] & EDMA40.guardMask) !== EDMA40.guard) guardBad++;
    const across = ({ edges }, ch) => {
      const k = edges.findIndex((e) => e >= seam), widths = [edges[k] - edges[k - 1]];
      if (edges[k] === seam) widths.push(edges[k + 1] - edges[k]);
      return widths.findLast((w) => w !== EDMA40.widths[ch]) || widths[0];
    };
    return { guardBad, channels, wrong: sum(timers.map((c) => c.glitches.length)), seam: seam ? timers.map(across) : null };
  }

  /* ---------- Protocols ---------- */

  /* Every decoder returns a list of messages { start, end, bytes, extraBits, complete, ... }. at in a byte lists
   * the samples where its bits were read. extraBits counts bits at the end that do not make a byte. complete is
   * false if the capture begins or ends inside the message. */

  function checkChannels(bus, lines) {
    const used = Object.entries(lines).filter(([, ch]) => ch !== null);
    for (const [line, ch] of used) if (!Number.isInteger(ch) || ch < 0 || ch >= CHANNELS) fail(bus + ' needs a channel for ' + line);
    if (new Set(used.map(([, ch]) => ch)).size < used.length) fail(bus + ' needs a different channel for each line');
  }

  /* A message is the time while CS is low. Without CS (null) the whole capture is one message. mode is
   * 2 * CPOL + CPHA. CPOL is the level of the clock at rest. With CPHA 0 a bit is read when the clock leaves that
   * level, with CPHA 1 when it returns. A byte lasts from the first to the last clock edge of its eight bits:
   * { start, end, mosi, miso, at }. */
  function decodeSpi(samples, { clk, mosi = null, miso = null, cs = null, mode = 0, lsbFirst = false }) {
    checkChannels('SPI', { CLK: clk, MOSI: mosi, MISO: miso, CS: cs });
    if (![0, 1, 2, 3].includes(mode)) fail('SPI has the modes 0 to 3');
    const rest = mode >> 1, readOnReturn = (mode & 1) === 1, messages = [];
    const selected = (v) => cs === null || !(v >> cs & 1);
    let message = null, byte = null;
    const open = (at, complete) => { message = { start: at, end: at, bytes: [], extraBits: 0, complete }; byte = null; };
    const endByte = (at) => { byte.end = at; message.bytes.push(byte); byte = null; };
    const close = (at, complete) => {
      if (byte && byte.at.length === 8) endByte(at);
      if (byte) message.extraBits = byte.at.length;
      message.end = at;
      message.complete = message.complete && complete;
      messages.push(message);
      message = null;
    };
    const shift = (value, bit, n) => (lsbFirst ? value | bit << n : value << 1 | bit);
    if (selected(samples[0])) open(0, cs === null);
    for (let i = 1; i < samples.length; i++) {
      const was = samples[i - 1], now = samples[i];
      if (was === now) continue;
      if (selected(was) !== selected(now)) { if (selected(now)) open(i, true); else close(i, true); }
      if (!message || !((was ^ now) >> clk & 1)) continue;
      const returns = (now >> clk & 1) === rest;
      if (!byte && (readOnReturn || !returns)) byte = { start: i, end: i, mosi: mosi === null ? null : 0, miso: miso === null ? null : 0, at: [] };
      if (returns === readOnReturn) {
        if (mosi !== null) byte.mosi = shift(byte.mosi, now >> mosi & 1, byte.at.length);
        if (miso !== null) byte.miso = shift(byte.miso, now >> miso & 1, byte.at.length);
        byte.at.push(i);
      }
      if (returns && byte && byte.at.length === 8) endByte(i);
    }
    if (message) close(samples.length, cs === null);
    return messages.filter((m) => cs !== null || m.bytes.length || m.extraBits);
  }

  /* A message begins with START and ends with STOP, a repeated START or the capture: ended is 'STOP', 'REP-START'
   * or null. Its first byte holds the address and the direction, also given as address and read (null if that
   * byte is not complete). { start, end } of a message are the edges of SDA that make those conditions. A bit is
   * read when SCL rises and counts once SCL falls again, because SDA may still turn it into a START or STOP.
   * Bytes: { start, end, value, ack, ackStart, ackEnd, at }. */
  function decodeI2c(samples, { sda, scl }) {
    checkChannels('I2C', { SDA: sda, SCL: scl });
    const messages = [];
    let message = null, byte = null, bit = null;
    const close = (at, ended) => {
      const [first] = message.bytes;
      Object.assign(message, { end: at, ended, complete: ended !== null, extraBits: byte ? byte.at.length : 0 });
      if (first) { message.address = first.value >> 1; message.read = (first.value & 1) === 1; }
      messages.push(message);
      message = byte = bit = null;
    };
    for (let i = 1; i < samples.length; i++) {
      const now = samples[i], changed = now ^ samples[i - 1], high = now >> scl & 1, data = now >> sda & 1;
      if (changed >> scl & 1) {
        if (!message) continue;
        if (high) { bit = { data, at: i }; continue; }
        if (!bit) continue;
        byte = byte || { start: bit.at, end: i, value: 0, ack: false, ackStart: 0, ackEnd: 0, at: [] };
        if (byte.at.length < 8) {
          byte.value = byte.value << 1 | bit.data;
          byte.at.push(bit.at);
          byte.end = i;
        } else {
          Object.assign(byte, { ack: !bit.data, ackStart: bit.at, ackEnd: i });
          message.bytes.push(byte);
          byte = null;
        }
        bit = null;
      } else if (high && changed >> sda & 1) {
        const repeated = message !== null;
        if (message) close(i, data ? 'STOP' : 'REP-START');
        if (!data) message = { start: i, end: i, repeated, address: null, read: null, bytes: [], extraBits: 0, ended: null, complete: false };
      }
    }
    if (message) close(samples.length, null);
    return messages;
  }

  /* 8 data bits, no parity, 1 stop bit, idle high. Every bit is read in its middle. A pause of more than nine bits
   * ends a message. Bytes: { start, end, value, error, sure, at }, where at has all ten bits.
   * error: 'framing' if the stop bit is low, 'break' if the line is low all the time.
   * sure: false as long as a character may already have been under way when the capture began, or after an error,
   * because then a data bit can pass for a start bit. No character has more than nine high bits in a row, so once
   * the line has been high for longer, the next fall is a start bit. */
  function decodeUart(samples, { rx, baud, rate }) {
    checkChannels('UART', { RX: rx });
    const bit = rate / baud, n = samples.length, level = (i) => samples[i] >> rx & 1, messages = [];
    if (!(baud > 0 && bit >= 3)) fail('UART needs a baud rate of at most a third of the sample rate');
    let message = null, sure = false, highSince = 0;
    for (let i = 1; i < n; i++) {
      if (level(i) === level(i - 1)) continue;
      if (level(i)) { highSince = i; continue; }
      /* The line fell between two samples, so take the middle. */
      const at = Array.from({ length: 10 }, (_, k) => Math.round(i - 0.5 + (k + 0.5) * bit));
      if (at[0] < n && level(at[0])) { i = at[0]; continue; } /* shorter than half a bit: not a start bit */
      if (i - highSince > 9 * bit) sure = true;
      if (!message || i - message.end > 9 * bit) messages.push(message = { start: i, end: i, bytes: [], extraBits: 0, complete: true });
      if (at[9] >= n) {
        Object.assign(message, { end: n, extraBits: at.filter((a) => a < n).length, complete: false });
        break;
      }
      let value = 0;
      for (let k = 0; k < 8; k++) value |= level(at[k + 1]) << k;
      const error = level(at[9]) ? null : value ? 'framing' : 'break';
      message.end = Math.min(n, Math.round(i + 10 * bit));
      message.bytes.push({ start: i, end: message.end, value, error, sure, at });
      if (error) sure = false;
      i = highSince = at[9];
      while (level(highSince - 1)) highSince--;
    }
    return messages;
  }

  /* ---------- VCD ---------- */

  /* IEEE 1364 allows steps of 1, 10 or 100 units only, and GTKWave's converter reads "25 ns" as 1 s. So take the
   * largest legal step that divides the sample period: 40 MHz becomes 25 steps of 1 ns. A period that no step
   * divides, as at 24 MHz, gets at least 100 steps, and toVcd() rounds each time by itself, so errors do not add up. */
  function vcdStep(rate) {
    if (!Number.isInteger(rate) || rate < 1 || rate > 1e12) fail('the sample rate has to be a whole number of Hz, up to 1 THz');
    const second = 1e15, power = (p) => Number('1e' + p); /* in fs */
    let p = 15;
    while (p >= 0 && second % (rate * power(p))) p--;
    if (p < 0) for (p = 15; p > 0 && rate * power(p) * 100 > second;) p--;
    return { scale: power(p % 3) + ' ' + ['fs', 'ps', 'ns', 'us', 'ms', 's'][Math.floor(p / 3)], perSample: second / (rate * power(p)) };
  }

  /* Only changes are written. The last time stamp is the end of the capture, so that no reader cuts off the
   * final level. date and comment are optional text. */
  function toVcd(samples, { rate, date = '', comment = '' }) {
    const { scale, perSample } = vcdStep(rate), id = (ch) => String.fromCharCode(33 + ch), channels = [...Array(CHANNELS).keys()];
    const text = (s) => s.replace(/[^ -#%-~]+/g, '-'); /* ASCII, and no $ that could end the section */
    const out = ['$version logic_core.js $end'], stamp = (i) => out.push('#' + Math.round(i * perSample));
    const value = (i, ch) => out.push((samples[i] >> ch & 1) + id(ch));
    if (date) out.unshift('$date ' + text(date) + ' $end');
    if (comment) out.push('$comment ' + text(comment) + ' $end');
    out.push('$timescale ' + scale + ' $end', '$scope module logic $end');
    for (const ch of channels) out.push('$var wire 1 ' + id(ch) + ' CH' + ch + ' $end');
    out.push('$upscope $end', '$enddefinitions $end');
    stamp(0);
    out.push('$dumpvars');
    for (const ch of channels) value(0, ch);
    out.push('$end');
    for (let i = 1; i < samples.length; i++) {
      const changed = samples[i] ^ samples[i - 1];
      if (!changed) continue;
      stamp(i);
      for (const ch of channels) if (changed >> ch & 1) value(i, ch);
    }
    stamp(samples.length);
    return out.join('\n') + '\n';
  }

  return { LogicError, EDMA40, crc32c, decodeEbm1, encodeEbm1, measure, checkEdma40, decodeSpi, decodeI2c, decodeUart, toVcd };
});
