/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. A software radio without a driver, a server or a library: read I and Q from EBM1 streams, turn them
 * into spectra, receive through harmonics of a mixer and tell real signals from images and spurs with two tunings,
 * measure bursts, and read the sweeps of sx1262_rx.
 *
 * Plain script: a browser gets globalThis.SdrCore, Node gets module.exports, and an ES module can import it for the
 * global. web/sdr.html carries an exact copy, so that the page works as a single file.
 *
 * Samples are I, Q, I, Q ... in a Float32Array with full scale 1. A spectrum is the power per bin in the order of an
 * FFT: from 0 up, then the negative frequencies. A tone at full scale has power 1. Frequencies are in Hz, times in
 * seconds. Input that cannot be right throws an SdrError. */
(function (root, factory) {
  'use strict';
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.SdrCore = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  class SdrError extends Error {}
  const fail = (message) => { throw new SdrError(message); };
  const TURN = 2 * Math.PI;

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

  const START = [0x45, 0x42, 0x4d, 0x31, 1]; /* "EBM1" and the version */
  const HEADER = 28, CLOSE = 25;
  const LAST = 1, CLIPPED = 2, PAIRS = 4; /* flags: the end of a stream, a sample was too large, 16-bit or 4-bit I/Q */
  const RAW = 0, RICE = 1, PACK4 = 2; /* codecs */

  /* Where the next frame starts, or may start: at the very end, some of the five bytes are enough. */
  function findStart(bytes, at) {
    for (; (at = bytes.indexOf(START[0], at)) >= 0; at++) {
      let k = 1;
      while (k < START.length && at + k < bytes.length && bytes[at + k] === START[k]) k++;
      if (k === START.length || at + k === bytes.length) return at;
    }
    return bytes.length;
  }

  /* A damaged length would make the scanner wait for bytes that never come, so it has to fit the count. */
  function plausible(flags, codec, reserved, count, size) {
    if (reserved || flags > 7) return false;
    if (flags & LAST) return flags === LAST && codec === RAW && count === 0 && size === CLOSE;
    if (count < 1 || count > 65536 || size > 1 << 18) return false;
    return codec === RAW ? size === 2 * count : codec === PACK4 ? count === 2 * size : codec === RICE;
  }

  /* Finds the frames in a stream that can also contain text, start anywhere and be damaged. */
  class Scanner {
    constructor() { this.rest = new Uint8Array(0); this.damaged = 0; }

    /* Returns { seq, flags, codec, count, payload } for each frame and { text } for the bytes in between. */
    feed(bytes) {
      let buffer = bytes;
      if (this.rest.length) {
        buffer = new Uint8Array(this.rest.length + bytes.length);
        buffer.set(this.rest);
        buffer.set(bytes, this.rest.length);
      }
      const view = new DataView(buffer.buffer, buffer.byteOffset, buffer.byteLength), found = [];
      let done = 0, at = 0;
      for (;;) {
        at = findStart(buffer, at);
        if (at > done) found.push({ text: buffer.subarray(done, at) });
        done = at;
        if (at + HEADER > buffer.length) break;
        const [flags, codec, reserved] = buffer.subarray(at + 5, at + 8);
        const count = view.getUint32(at + 16, true), size = view.getUint32(at + 20, true), end = at + HEADER + size;
        const sane = plausible(flags, codec, reserved, count, size);
        if (sane && end > buffer.length) break;
        const payload = buffer.subarray(at + HEADER, end);
        if (!sane || crc32c(buffer.subarray(at, at + 24), payload) !== view.getUint32(at + 24, true)) {
          this.damaged++;
          at += 4;
          continue;
        }
        found.push({ seq: Number(view.getBigUint64(at + 8, true)), flags, codec, count, payload });
        done = at = end;
      }
      this.rest = buffer.slice(done);
      return found;
    }
  }

  function encodeFrame({ seq, flags = 0, codec = RAW, count, payload }) {
    const out = new Uint8Array(HEADER + payload.length), view = new DataView(out.buffer);
    out.set(START);
    out[5] = flags;
    out[6] = codec;
    view.setBigUint64(8, BigInt(seq), true);
    view.setUint32(16, count, true);
    view.setUint32(20, payload.length, true);
    view.setUint32(24, crc32c(out.subarray(0, 24), payload), true);
    out.set(payload, HEADER);
    return out;
  }

  /* The end of a stream of so many frames, with the sum of their counts, and how many more got lost. */
  function encodeClose(frames, count, missing = 0) {
    const payload = new Uint8Array(CLOSE), view = new DataView(payload.buffer);
    [count, frames, missing].forEach((v, k) => view.setBigUint64(8 * k, BigInt(v), true));
    payload[24] = missing ? 0 : 1;
    return encodeFrame({ seq: frames + missing, flags: LAST, count: 0, payload });
  }

  /* ---------- I and Q ---------- */

  /* How many samples a frame holds. Without the flag for pairs, they are pairs of unsigned bytes: ebm_sdr_u8() in
   * baremetal/dsp/sdr_decim.c writes them, and each pair counts as one 16-bit value. */
  const samplesIn = ({ flags, count }) => (flags & PAIRS ? count / 2 : count);

  /* Why a frame cannot be read as I and Q, or null if it can. */
  function flawOf({ flags, codec, count }) {
    if (codec === RICE) return 'compressed samples (codec 1) cannot be shown here';
    return (flags & PAIRS ? count % 2 : codec === PACK4) ? 'a frame does not hold whole pairs of I and Q' : null;
  }

  function decodeIq({ flags, codec, count, payload }) {
    const pairs = (flags & PAIRS) !== 0, flaw = flawOf({ flags, codec, count });
    if (flaw) fail(flaw);
    const out = new Float32Array(pairs ? count : 2 * count);
    if (codec === PACK4) {
      payload.forEach((b, k) => { out[2 * k] = ((b & 15 ^ 8) - 8) / 8; out[2 * k + 1] = ((b >> 4 ^ 8) - 8) / 8; });
    } else if (pairs) {
      for (let k = 0; k < count; k++) out[k] = (payload[2 * k] | payload[2 * k + 1] << 8) << 16 >> 16;
      for (let k = 0; k < count; k++) out[k] /= 32768;
    } else {
      for (let k = 0; k < out.length; k++) out[k] = (payload[k] - 127.5) / 128;
    }
    return out;
  }

  /* A file of plain unsigned bytes I, Q, I, Q ..., as rtl_sdr writes it, cut into frames. */
  function framesOfBytes(bytes) {
    const frames = [], most = 1 << 15;
    for (let at = 0; at + 1 < bytes.length; at += 2 * most) {
      const count = Math.min(most, bytes.length - at >> 1);
      frames.push({ seq: frames.length, flags: 0, codec: RAW, count, payload: bytes.subarray(at, at + 2 * count), missing: 0 });
    }
    return frames;
  }

  /* Samples to read from any place on. They stay as they came, because as numbers a long stream would not fit into
   * memory. Each frame knows how many are missing before it. Those are silence, so that the time stays right. It keeps
   * so many bytes at most, and the oldest go first: start is the first sample that is still there. */
  class Recording {
    constructor(frames = [], most = Infinity) {
      Object.assign(this, { parts: [], start: 0, length: 0, bytes: 0, most, open: null });
      for (const frame of frames) this.add(frame);
    }

    add(frame) {
      const n = samplesIn(frame), start = this.length + (frame.missing || 0) * n, { parts, most } = this;
      this.length = start + n;
      this.bytes += frame.payload.length;
      parts.push({ frame, start, end: this.length });
      if (this.bytes <= most) return;
      let old = 0;
      while (this.bytes > 0.9 * most && old < parts.length - 1) this.bytes -= parts[old++].frame.payload.length; /* many at once, as each time the whole list moves */
      parts.splice(0, old);
      this.start = parts[0].start;
    }

    /* The first part that ends behind this sample. */
    #find(at) {
      const { parts } = this;
      let low = 0, high = parts.length;
      while (low < high) { const mid = low + high >> 1; if (parts[mid].end <= at) low = mid + 1; else high = mid; }
      return low;
    }

    read(from, n) {
      const out = new Float32Array(2 * n), { parts } = this;
      for (let k = this.#find(from); k < parts.length && parts[k].start < from + n; k++) {
        const { frame, start, end } = parts[k];
        if (!this.open || this.open.frame !== frame) this.open = { frame, iq: decodeIq(frame) };
        const first = Math.max(from, start), last = Math.min(from + n, end);
        out.set(this.open.iq.subarray(2 * (first - start), 2 * (last - start)), 2 * (first - from));
      }
      return out;
    }

    /* What follows, up to n samples: { length, there }. They are all there, or all missing. */
    stretch(from, n) {
      const { parts } = this;
      let k = this.#find(from);
      if (k === parts.length) return { length: n, there: false };
      if (parts[k].start > from) return { length: Math.min(n, parts[k].start - from), there: false };
      while (parts[k].end < from + n && k + 1 < parts.length && parts[k + 1].start === parts[k].end) k++;
      return { length: Math.min(n, parts[k].end - from), there: true };
    }

    /* As the parts of a file. What is missing leaves its numbers out, so every reader notices. */
    encode() {
      const out = [];
      let seq = 0, count = 0, missing = 0;
      this.parts.forEach(({ frame }, k) => {
        const gap = k && frame.missing || 0;
        missing += gap;
        seq += gap;
        count += frame.count;
        out.push(encodeFrame({ ...frame, seq: seq++ }));
      });
      return [...out, encodeClose(out.length, count, missing)];
    }
  }

  /* 16 bits each for I and Q, which is what the computed signals below are kept in. */
  function frameOf(iq, seq) {
    const payload = new Uint8Array(2 * iq.length), view = new DataView(payload.buffer);
    for (let k = 0; k < iq.length; k++) view.setInt16(2 * k, Math.max(-32768, Math.min(32767, Math.round(iq[k] * 32768))), true);
    return { seq, flags: PAIRS, codec: RAW, count: iq.length, payload, missing: 0 };
  }

  /* ---------- Sweeps of the SX1262 ---------- */

  /* pack_rec() in baremetal/apps/sx1262_rx_main.c: 8 bytes per frequency. In steps of 0.1 MHz, the error bits of the
   * chip, its status, and two readings: the mean and the strongest one, both in steps of -0.5 dBm. */
  const RECORD = 8, PLL_ERROR = 0x40, RECEIVING = 5;

  /* These frames look like samples, but as records samples would make no sense. */
  function isSweep({ flags, codec, payload }) {
    if (flags || codec || payload.length % RECORD) return false;
    for (let at = 0; at < payload.length; at += RECORD) {
      const [low, high, error, more, status, , mean, most] = payload.subarray(at, at + RECORD), mode = status >> 4 & 7;
      const tenths = low | high << 8;
      if (tenths < 100 || tenths > 60000 || more > 1 || (more && error & 0x80) || mode < 2 || mode > 6 || most > mean) return false;
    }
    return true;
  }

  /* hz, mean and most in dBm. Without a locked PLL the readings mean nothing. */
  function sweepPoints(payload) {
    const points = [];
    for (let at = 0; at < payload.length; at += RECORD) {
      const [low, high, error, , status, , mean, most] = payload.subarray(at, at + RECORD);
      points.push({ hz: (low | high << 8) * 1e5, mean: -mean / 2, most: -most / 2, locked: !(error & PLL_ERROR) && (status >> 4 & 7) === RECEIVING });
    }
    return points;
  }

  /* A run has two groups of points. One goes through the whole range, and a few extra frequencies in it come late. The
   * other has windows, and a new one begins where the frequency jumps. Returns the windows, or the whole range as one. */
  function windowsOf(points) {
    const all = points.map((p) => p.hz), wide = Math.max(...all) - Math.min(...all) > 1e9;
    if (wide) return [[...points].sort((a, b) => a.hz - b.hz)];
    const out = [];
    points.forEach((p, k) => {
      const step = k ? p.hz - points[k - 1].hz : Infinity;
      if (step > 0 && step < 5e6) out.at(-1).push(p); else out.push([p]);
    });
    return out;
  }

  /* ---------- What a board sends ---------- */

  /* What a program says about its samples, in the text before them. */
  function told(line) {
    const number = (pattern) => { const m = pattern.exec(line); return m && Number(m[1]); };
    const rate = number(/^STREAM in=\d+ out=(\d+) /), cycles = number(/^IQ4 .*\bgrid_cyc=(\d+)\b/); /* of 240 MHz */
    const mhz = number(/^TUNED f_mhz=(\d+) /), khz = number(/^TUNED .*\boff_khz=(-?\d+)\b/);
    return { ...(rate && { rate }), ...(cycles && { rate: 240e6 / cycles }), ...(mhz && { hz: mhz * 1e6 + (khz || 0) * 1e3 }) };
  }

  /* sdr_dsp_bench can still hold this many frames for whoever read before. What follows them is a gap that nobody lost. */
  const OLD = 7;

  /* Takes the bytes of a board or of a file, in pieces of any size. frames, samples, missing, damaged and clipped count
   * the I/Q frames so far. */
  class Receiver {
    constructor() {
      Object.assign(this, { scanner: new Scanner(), line: '', next: null, old: 0, sweep: null, before: 0, whole: false });
      Object.assign(this, { frames: 0, samples: 0, missing: 0, clipped: 0 });
    }

    /* A board drops bytes while nobody reads, so the first frame can have a hole. That is no damage. */
    get damaged() { return this.whole ? this.scanner.damaged - this.before : 0; }

    /* Returns, in order: { iq: frame } with missing in it, { end } with what a stream says about itself, { points } of a
     * sweep, and { text } for each line. */
    feed(bytes) {
      const out = [];
      for (const item of this.scanner.feed(bytes)) {
        if (item.text) { this.#read(item.text, out); continue; }
        if (!this.whole) Object.assign(this, { whole: true, before: this.scanner.damaged });
        if (item.flags & LAST) this.#close(item, out); else if (isSweep(item)) this.#point(item); else this.#sample(item, out);
      }
      return out;
    }

    #sample(frame, out) {
      const { seq } = frame, first = this.next === null, gap = first ? 0 : Math.max(0, seq - this.next);
      if (first) this.old = seq ? OLD : 0;
      const missing = this.old ? 0 : gap;
      if (!first && this.old) this.old--;
      this.next = seq + 1;
      this.frames++;
      this.samples += samplesIn(frame);
      this.missing += missing;
      if (frame.flags & CLIPPED) this.clipped++;
      out.push({ iq: { ...frame, missing } });
    }

    #point({ seq, payload }) {
      if (seq === 0) this.sweep = { points: [], next: 0 };
      if (this.sweep && this.sweep.next === seq) { this.sweep.points.push(...sweepPoints(payload)); this.sweep.next++; } else this.sweep = null;
    }

    #close({ seq, payload }, out) {
      const view = new DataView(payload.buffer, payload.byteOffset, CLOSE), [, frames, missing] = [0, 8, 16].map((at) => Number(view.getBigUint64(at, true)));
      if (this.next === null) {
        if (this.sweep && this.sweep.next === seq && payload[24] === 1) out.push({ points: this.sweep.points });
        this.sweep = null;
        return;
      }
      this.missing += Math.max(0, seq - this.next); /* those that would have come last */
      out.push({ end: { frames, missing, ok: payload[24] === 1 } });
      this.next = null;
    }

    #read(bytes, out) {
      for (let at = 0; at < bytes.length; at += 4096) this.line += String.fromCharCode(...bytes.subarray(at, at + 4096));
      const lines = this.line.split('\n');
      this.line = lines.pop().slice(-2000);
      for (const line of lines.map((l) => l.replace(/[\r\0]/g, ''))) if (/^[\t -~]{1,2000}$/.test(line)) out.push({ text: line, ...told(line) });
    }
  }

  /* A file: a stream of a board, with or without its text, or plain unsigned bytes. If it has several streams, as a run
   * of sdr_dsp_bench does, the longest one counts. Returns { frames, sweeps, streams, missing, damaged, ended, rate, hz },
   * where sweeps holds lists of points. ended is false if a stream breaks off. */
  function readFile(bytes) {
    const receiver = new Receiver(), streams = [], sweeps = [];
    let open = null, known = {};
    for (const { iq, end, points, rate, hz } of receiver.feed(bytes)) {
      if (points) sweeps.push(points);
      known = { ...known, ...(rate && { rate }), ...(hz && { hz }) };
      if (iq && (!open || iq.seq < open.next)) streams.push(open = { frames: [], missing: 0, samples: 0, ended: false, ...known });
      if (iq) { open.frames.push(iq); open.missing += iq.missing; open.samples += samplesIn(iq); open.next = iq.seq + 1; }
      if (end && open) { Object.assign(open, { ended: true, missing: Math.max(open.missing, end.missing) }); open = null; }
    }
    const { damaged } = receiver.scanner;
    if (sweeps.length && !streams.length) return { frames: [], sweeps, streams: 0, missing: 0, damaged, ended: true };
    if (streams.length) {
      const best = streams.reduce((a, b) => (b.samples > a.samples ? b : a));
      if (best.samples < 256) fail('it holds only ' + best.samples + ' samples');
      for (const frame of best.frames) if (flawOf(frame)) fail(flawOf(frame));
      return { ...best, sweeps, streams: streams.length, damaged };
    }
    if (damaged) fail('every EBM1 frame in it is damaged');
    if (findStart(bytes, 0) < bytes.length - START.length) fail('its only EBM1 frame is cut off');
    if (bytes.length < 1024) fail('it is too short to hold samples');
    return { frames: framesOfBytes(bytes), sweeps, streams: 1, missing: 0, damaged, ended: true };
  }

  /* The commands of rtl_tcp, which sdr_dsp_bench and live_sdr understand too. Only live_sdr knows high: how many times 2^32 Hz come on top of the next
   * frequency. Of a larger value, the lowest 32 bits are sent. */
  const COMMAND = { frequency: 1, rate: 2, gain: 4, high: 64 };
  function command(name, value) {
    const out = new Uint8Array(5);
    out[0] = COMMAND[name];
    new DataView(out.buffer).setUint32(1, value);
    return out;
  }

  /* ---------- Spectrum ---------- */

  const PLANS = new Map();
  function planOf(n) {
    if (!(n > 1) || n & (n - 1)) fail('an FFT needs a power of two');
    const order = new Uint32Array(n), cos = new Float64Array(n / 2), sin = new Float64Array(n / 2);
    for (let k = 1; k < n; k++) order[k] = order[k >> 1] >> 1 | (k & 1 ? n >> 1 : 0);
    for (let k = 0; k < n / 2; k++) { cos[k] = Math.cos(TURN * k / n); sin[k] = -Math.sin(TURN * k / n); }
    PLANS.set(n, { order, cos, sin });
    return PLANS.get(n);
  }

  /* In place, radix 2: X[k] is the sum of x[t] e^(-2 pi i k t / n). */
  function fft(re, im) {
    const n = re.length, { order, cos, sin } = PLANS.get(n) || planOf(n);
    for (let i = 0; i < n; i++) {
      const j = order[i];
      if (j > i) { let t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (let half = 1; half < n; half *= 2) {
      const step = n / 2 / half;
      for (let from = 0; from < n; from += 2 * half) {
        for (let k = 0, t = 0, a = from, b = from + half; k < half; k++, t += step, a++, b++) {
          const x = re[b] * cos[t] - im[b] * sin[t], y = re[b] * sin[t] + im[b] * cos[t];
          re[b] = re[a] - x;
          im[b] = im[a] - y;
          re[a] += x;
          im[a] += y;
        }
      }
    }
  }

  /* Sums of cosines: Hann, and Blackman-Harris with four terms, whose side lobes are 92 dB down (Harris, 1978). */
  const WINDOWS = { hann: [0.5, 0.5], 'blackman-harris': [0.35875, 0.48829, 0.14128, 0.01168] };

  /* values: scaled so that a tone keeps its power. noise: over how many bins noise is added up. */
  function windowOf(name, n) {
    const terms = WINDOWS[name] || fail('no such window: ' + name);
    const values = Float64Array.from({ length: n }, (_, k) => terms.reduce((s, a, m) => s + (m & 1 ? -a : a) * Math.cos(TURN * m * k / n), 0) / n / terms[0]);
    return { values, noise: n * values.reduce((s, v) => s + v * v, 0) };
  }

  /* Makes the lines of a waterfall. A line covers so many samples and is the mean of the FFTs in it, which overlap by
   * half. If it is shorter than an FFT, they reach back into the lines before. apart: every line stands alone. */
  class Analyzer {
    constructor({ size, window = 'hann', line = size, apart = false }) {
      if (!(line >= 1) || (apart && line < size)) fail('a line is too short');
      Object.assign(this, { size, line, apart, ...windowOf(window, size), have: 0, fill: 0 });
      this.buffer = new Float32Array(2 * (size + line)); /* the end of the lines before, then this one */
      for (const name of ['re', 'im', 'mean', 'peak']) this[name] = new Float64Array(size);
    }

    /* Calls each(power) for every finished line. The array is used again for the next one. peak has the most that any
     * single FFT has shown since it was last filled with 0. */
    push(iq, each) {
      const { size, line, buffer } = this;
      for (let at = 0; at < iq.length;) {
        const part = iq.subarray(at, at + 2 * (line - this.fill));
        buffer.set(part, 2 * (size + this.fill));
        this.fill += part.length / 2;
        at += part.length;
        if (this.fill < line) return;
        if (this.#measure()) each(this.mean);
        buffer.copyWithin(0, 2 * line);
        this.have = this.apart ? 0 : Math.min(size, this.have + line);
        this.fill = 0;
      }
    }

    #measure() {
      const { size, line, buffer, values, re, im, mean, peak } = this, hop = Math.max(size / 2, line / 256);
      let count = 0;
      mean.fill(0);
      for (let end = size + line; end > size && end - size >= size - this.have; end -= hop) {
        const start = Math.floor(end) - size;
        for (let k = 0, j = 2 * start; k < size; k++, j += 2) { re[k] = buffer[j] * values[k]; im[k] = buffer[j + 1] * values[k]; }
        fft(re, im);
        for (let k = 0; k < size; k++) { const p = re[k] * re[k] + im[k] * im[k]; mean[k] += p; if (p > peak[k]) peak[k] = p; }
        count++;
      }
      for (let k = 0; k < size; k++) mean[k] /= count;
      return count > 0;
    }
  }

  /* The mean of the first n spectra. After that, a new one counts for one part in n. */
  class Average {
    constructor(size, n) { this.power = new Float64Array(size); this.n = n; this.count = 0; }
    add(power) {
      this.count = Math.min(this.n, this.count + 1);
      for (let k = 0; k < power.length; k++) this.power[k] += (power[k] - this.power[k]) / this.count;
    }
  }

  const median = (values) => { const s = Float64Array.from(values).sort(), n = s.length; return (s[n - 1 >> 1] + s[n >> 1]) / 2; };
  const decibels = (power) => 10 * Math.log10(power + 1e-20);

  /* ---------- Harmonics of the mixer ---------- */

  /* The same arithmetic as baremetal/dsp/harmonic_sdr.c, whose header explains it. In short: a signal comes in through
   * k/6 of the PLL frequency. When the PLL moves up by d, it moves down by k/6 d, so the right k lines two tunings up.
   * A negative k arrives mirrored, and k = 0 is a spur of the chip, which does not move. */
  const HARMONICS = [1, 2, 3, 5, 6, 11, 18];

  /* Limits and step of the PLL, the usable distance from 0 in the baseband, and for each k how much weaker it is and
   * whether it arrives mirrored. The losses of the fractions and their direction are placeholders until measured. */
  const tuner = (from, to) => ({ pllMin: from * 1e6, pllMax: to * 1e6, pllStep: 1e6, ifMin: 1e5, ifMax: 6.4e6, lossDb: [40, 40, 40, 40, 0, 40, 10], mirrored: 1 << 6 });
  const TUNERS = [tuner(2402, 2484), tuner(2402, 2484), tuner(2402, 2484), tuner(5180, 5885)]; /* C6, S3, C5, C5 at 5 GHz */

  /* The two tunings that receive rf, with span / 2 on either side of it, and separate it best from everything else.
   * Returns { k, pll, at, apart } or null if rf is out of reach. at: where rf then is in the baseband. apart: everything
   * else moves at least this much differently. */
  function harmonicPlan(t, rf, span) {
    const half = Math.floor(span / 2), near = t.ifMin + half, far = t.ifMax - half;
    const first = Math.ceil(t.pllMin / t.pllStep) * t.pllStep, last = Math.floor(t.pllMax / t.pllStep) * t.pllStep;
    const tuning = (k, at, round) => Math.max(0, round(6 * (rf - at) / (k * t.pllStep))) * t.pllStep, sixTimesAt = (k, pll) => 6 * rf - k * pll;
    let best = null, loss = 256;
    if (near > far) return null;
    HARMONICS.forEach((k, h) => {
      let low = Math.max(first, tuning(k, far, Math.ceil)), high = Math.min(last, tuning(k, -far, Math.floor));
      /* If a limit of the PLL puts rf too close to 0, both tunings have to be on the other side of 0. */
      if (sixTimesAt(k, low) < 6 * near) low = Math.max(low, tuning(k, -near, Math.ceil));
      if (sixTimesAt(k, high) > -6 * near) high = Math.min(high, tuning(k, near, Math.floor));
      if (low >= high) return;
      const gap = Math.min(k, ...HARMONICS.filter((other) => other !== k).map((other) => Math.abs(other - k)));
      const apart = Math.floor((high - low) * gap / 6);
      if (t.lossDb[h] > loss || (t.lossDb[h] === loss && apart <= best.apart)) return;
      const sign = t.mirrored >> h & 1 ? -1 : 1, pll = [low, high];
      loss = t.lossDb[h];
      best = { k: sign * k, pll, at: pll.map((p) => sign * Math.sign(sixTimesAt(k, p)) * Math.floor((Math.abs(sixTimesAt(k, p)) + 3) / 6)), apart };
    });
    return best;
  }

  /* By how many bins a signal that comes in through k/6 moves from the first spectrum to the second. */
  function harmonicShift({ pll }, k, n, rate) {
    const bins = Math.floor(((pll[1] - pll[0]) * Math.abs(k) * n + 3 * rate) / (6 * rate));
    return k < 0 ? bins : -bins;
  }

  const signed = (bin, n) => (bin < n / 2 ? bin : bin - n);

  /* The most power within one bin of this one, which counts from 0 in both directions. 0 outside the spectrum. */
  function around(power, at) {
    const n = power.length, half = n / 2;
    let most = 0;
    if (at < -half || at >= half) return 0;
    for (let b = at > -half ? at - 1 : at; b <= at + 1 && b < half; b++) most = Math.max(most, power[b < 0 ? b + n : b]);
    return most;
  }

  /* Only what came in through the wanted k stays: the lower one of both powers at the same radio frequency. Frequencies
   * that the second tuning does not cover get 0. */
  function harmonicKeep(first, second, shift) {
    return first.map((power, b) => Math.min(power, around(second, signed(b, first.length) + shift)));
  }

  /* Through which k did the line at this bin of the first spectrum get in? null if none is within 6 dB. */
  function harmonicOf(plan, first, second, rate, bin) {
    const n = first.length, a = first[bin];
    let low = 1, high = 4, best = null; /* the ratio to beat */
    for (const k of [0, ...HARMONICS.flatMap((v) => [v, -v])]) {
      const b = around(second, signed(bin, n) + harmonicShift(plan, k, n, rate));
      if (Math.min(a, b) * high > low * Math.max(a, b)) { low = Math.min(a, b); high = Math.max(a, b); best = k; }
    }
    return best;
  }

  /* The radio frequency that k/6 of the PLL frequency brings to this place in the baseband. */
  const radio = (at, k, pll) => Math.abs(k) * pll / 6 + (k < 0 ? -at : at);

  /* The strongest bin of each stretch above the limit. Up to `gap` bins below it do not end a stretch. */
  function stretches(power, limit, gap = 3) {
    const n = power.length, found = [];
    let last = -Infinity;
    for (let k = 0; k < n; k++) {
      const b = k + n / 2 & n - 1;
      if (power[b] <= limit) continue;
      if (k - last > gap) found.push(b); else if (power[b] > power[found.at(-1)]) found[found.length - 1] = b;
      last = k;
    }
    return found;
  }

  /* How far from the middle of a band levels can be compared, as a share of the sample rate. There the last filter of
   * sdr_decim.c takes 0.9 dB, but 6 dB at the very edge. */
  const USABLE = 0.45;

  /* The lines at least 15 dB above the noise of the first spectrum and how they got in, strongest first: { bin, power,
   * k }, with k as from harmonicOf(). Both spectra have to be means. A real signal can be hidden behind an image in one
   * of them, so the real ones are looked for in what both have in common. What is not in the usable part of both bands
   * is left out, as nobody can tell there. */
  function findLines(first, second, plan, rate) {
    const n = first.length, limit = 30 * median(first), shift = harmonicShift(plan, plan.k, n, rate), kept = harmonicKeep(first, second, shift);
    const usable = first.map((_, b) => Math.max(Math.abs(signed(b, n)), Math.abs(signed(b, n) + shift)) <= USABLE * n);
    const real = kept.map((power, b) => (usable[b] ? power : 0)), other = first.map((power, b) => (usable[b] && 4 * kept[b] < power ? power : 0));
    return [
      ...stretches(real, limit).map((bin) => ({ bin, power: kept[bin], k: plan.k })),
      ...stretches(other, limit).map((bin) => ({ bin, power: first[bin], k: harmonicOf(plan, first, second, rate, bin) })),
    ].sort((a, b) => b.power - a.power);
  }

  /* What two tunings of one receiver see, line by line. */
  class Pair {
    constructor({ size, window, line, rate, plan, average = 40 }) {
      Object.assign(this, { rate, plan, shift: harmonicShift(plan, plan.k, size, rate), recent: new Float64Array(size) });
      this.analyzers = [0, 1].map(() => new Analyzer({ size, window, line, apart: true }));
      this.means = [0, 1].map(() => new Average(size, average));
    }

    /* Takes one line of samples from each tuning. Returns the power in both and what only the wanted harmonic can have
     * brought in. A short transmission need not be there in both lines, so the second one also counts what it has seen
     * a moment ago. */
    add(first, second) {
      const power = [first, second].map((iq, k) => {
        let line = null;
        this.analyzers[k].push(iq, (mean) => { line = mean.slice(); });
        this.means[k].add(line);
        return line;
      });
      power[1].forEach((v, b) => { this.recent[b] = Math.max(v, 0.9 * this.recent[b]); });
      return { first: power[0], second: power[1], kept: this.keep(power[0], this.recent) };
    }

    /* What two spectra have in common, and the second one moved to where the wanted harmonic is in the first. */
    keep(first, second) { return harmonicKeep(first, second, this.shift); }
    aligned(second) { const n = second.length; return second.map((_, b) => { const at = signed(b, n) + this.shift; return at < -n / 2 || at >= n / 2 ? 0 : second[at + n & n - 1]; }); }

    /* The lines in the means of what came so far. */
    get lines() { return findLines(...this.means.map((m) => m.power), this.plan, this.rate); }
  }

  /* ---------- One channel ---------- */

  const quantile = (sorted, q) => sorted[Math.round(q * (sorted.length - 1))];
  const mean = (values) => values.reduce((s, v) => s + v, 0) / values.length;

  /* The strongest lines in a real signal between two frequencies: { hz, share of all power }, strongest first. */
  function tones(values, rate, from, to, most) {
    const n = 2 ** Math.max(10, Math.ceil(Math.log2(2 * values.length))), re = new Float64Array(n), im = new Float64Array(n), middle = mean(values);
    values.forEach((v, k) => { re[k] = (v - middle) * (0.5 - 0.5 * Math.cos(TURN * (k + 0.5) / values.length)); });
    fft(re, im);
    const power = Float64Array.from({ length: n / 2 }, (_, k) => re[k] ** 2 + im[k] ** 2 + 1e-300), bin = rate / n, found = [];
    for (let k = Math.max(1, Math.ceil(from / bin)); k < Math.min(n / 2 - 1, to / bin); k++) if (power[k] >= power[k - 1] && power[k] > power[k + 1]) found.push(k);
    const all = power.reduce((s, p) => s + p, 0), wide = Math.ceil(2 * n / values.length);
    return found.sort((a, b) => power[b] - power[a]).slice(0, most).map((k) => {
      const [a, b, c] = [k - 1, k, k + 1].map((j) => Math.log(power[j])); /* a parabola through the three highest bins finds the top between them */
      return { hz: (k + 0.5 * (a - c) / (a - 2 * b + c)) * bin, share: power.subarray(Math.max(0, k - wide), k + wide + 1).reduce((s, p) => s + p, 0) / all };
    });
  }

  /* Do these readings lie at so many levels, an even distance apart? Returns the levels from low to high, the share of
   * readings close to one, and how far they spread. null if a level hardly occurs. */
  function levelsOf(values, count) {
    const sorted = Float64Array.from(values).sort(), middle = (count - 1) / 2;
    let low = quantile(sorted, 0.03), step = (quantile(sorted, 0.97) - low) / (count - 1), found = null;
    for (let round = 0; round < 4; round++) {
      const sums = Array(count).fill(0), hits = Array(count).fill(0);
      let near = 0, square = 0;
      for (const v of values) {
        const k = Math.min(count - 1, Math.max(0, Math.round((v - low) / step))), off = Math.abs(v - low - k * step) / step;
        sums[k] += v;
        hits[k]++;
        square += Math.min(0.25, off * off);
        if (off < 0.2) near++;
      }
      if (hits.some((n) => n < 0.3 * values.length / count)) return null;
      const levels = sums.map((s, k) => s / hits[k]);
      step = levels.reduce((s, v, k) => s + (k - middle) * v, 0) / levels.reduce((s, _, k) => s + (k - middle) ** 2, 0);
      low = mean(levels) - middle * step;
      found = { levels, near: near / values.length, spread: square / values.length };
    }
    return found;
  }

  /* FSK, read as a receiver does: once per symbol, where the levels are clearest. The changes between the symbols have a
   * line at the symbol rate. Returns { levels, symbols } or null. Signals that stay at no level in the middle of a symbol,
   * such as unfiltered root-raised-cosine ones, are not recognized. */
  function fskOf(f, rate) {
    const moves = f.subarray(1).map((v, k) => (v - f[k]) ** 2);
    for (const { hz } of tones(moves, rate, 300, rate / 3, 4)) {
      const step = rate / hz;
      let best = null;
      if (f.length / step < 24) continue;
      for (let start = 0; start < step; start += step / 16) {
        const values = [];
        for (let t = start; t < f.length - 1; t += step) { const k = Math.floor(t); values.push(f[k] + (f[k + 1] - f[k]) * (t - k)); }
        for (const found of [levelsOf(values, 2), levelsOf(values, 4)]) if (found && (!best || found.spread < best.spread)) best = found;
      }
      if (best && best.near > 0.85) return { levels: best.levels, symbols: hz };
    }
    return null;
  }

  /* What a piece of a channel does in frequency: { kind, centre, deviation, levels, symbols, tone, trace }. kind is
   * 'FSK' with levels and symbols per second, 'FM', with the tone if there is a single one, or 'carrier'. null if it is
   * too short. */
  function modulation(z, rate) {
    const n = z.length / 2 - 1, smooth = Math.max(1, Math.round(rate * 8e-5));
    if (n < 64) return null;
    const f = new Float64Array(n), trace = new Float32Array(n - smooth + 1), none = { levels: null, symbols: null, tone: null };
    for (let k = 0, j = 0; k < n; k++, j += 2) f[k] = Math.atan2(z[j + 3] * z[j] - z[j + 2] * z[j + 1], z[j + 2] * z[j] + z[j + 3] * z[j + 1]) * rate / TURN;
    for (let k = 0, sum = 0; k < n; k++) { sum += f[k] - (k >= smooth ? f[k - smooth] : 0); if (k >= smooth - 1) trace[k - smooth + 1] = sum / smooth; }
    const sorted = Float64Array.from(trace).sort(), low = quantile(sorted, 0.01), high = quantile(sorted, 0.99);
    const fm = { ...none, kind: 'FM', centre: (low + high) / 2, deviation: (high - low) / 2, trace };
    if (fm.deviation < 100) return { ...fm, kind: 'carrier' };
    const [tone] = tones(trace, rate, 60, 8000, 1);
    if (tone && tone.share > 0.6) { const x = Math.PI * tone.hz * smooth / rate; return { ...fm, tone: tone.hz, deviation: fm.deviation * x / Math.sin(x) }; } /* what the smoothing took */
    const fsk = fskOf(trace, rate), ends = fsk && [fsk.levels[0], fsk.levels.at(-1)];
    return fsk ? { ...none, kind: 'FSK', centre: (ends[0] + ends[1]) / 2, deviation: (ends[1] - ends[0]) / 2, ...fsk, trace } : fm;
  }

  /* Takes one channel out of a stream and measures what is sent in it. offset: from the middle of the band. */
  class Channel {
    constructor({ rate, offset, width = 12500 }) {
      const by = Math.max(1, Math.floor(rate / (4 * width))), half = Math.ceil(8 * rate / width), cut = 0.55 * width / rate;
      /* Blackman-Harris: what is a channel further, however strong, stays below the noise. */
      const taps = Float64Array.from({ length: 2 * half + 1 }, (_, k) => {
        const x = k - half, window = WINDOWS['blackman-harris'].reduce((s, a, m) => s + a * Math.cos(Math.PI * m * x / half), 0);
        return (x ? Math.sin(TURN * cut * x) / (Math.PI * x) : 2 * cut) * window;
      });
      const sum = taps.reduce((s, v) => s + v, 0);
      /* The first output waits until the filter is full. Silence in place of what came before would sound like a click. */
      Object.assign(this, { rate, offset, width, by, half, out: rate / by, least: Math.ceil(3 * rate / by / width), taps: taps.map((v) => v / sum), tail: new Float32Array(4 * half), skip: 2 * half, turn: 0 });
      Object.assign(this, { z: [], first: 0, on: false, since: -1, start: 0, quiet: 0, level: 0, bursts: [], before: null, steady: null, measured: 0 });
    }

    /* noise: the power of the noise in this channel. A burst has to be 10 dB stronger, as a mean over the shortest time that counts (least outputs). Noise
     * alone also gets there, but only for a moment. */
    push(iq, noise) {
      const { taps, by, rate, z } = this, n = iq.length / 2, before = taps.length - 1, x = new Float32Array(2 * (before + n));
      const step = -TURN * this.offset / rate, c = Math.cos(step), s = Math.sin(step);
      let re = Math.cos(this.turn), im = Math.sin(this.turn), at = this.skip;
      x.set(this.tail);
      for (let k = 0, j = 2 * before; k < iq.length; k += 2, j += 2) {
        x[j] = iq[k] * re - iq[k + 1] * im;
        x[j + 1] = iq[k] * im + iq[k + 1] * re;
        const t = re * c - im * s;
        im = re * s + im * c;
        re = t;
      }
      this.turn = (this.turn + step * n) % TURN;
      this.tail = x.slice(2 * n);
      for (; at < n; at += by) {
        let a = 0, b = 0;
        for (let k = 0, j = 2 * at; k < taps.length; k++, j += 2) { a += taps[k] * x[j]; b += taps[k] * x[j + 1]; }
        z.push(a, b);
        this.#follow(noise);
      }
      this.skip = at - n;
    }

    /* How long so many outputs last, and when one happened, counted from the first sample. */
    #length(k) { return k * this.by / this.rate; }
    #time(k) { return this.#length(k) + this.half / this.rate; }

    /* What was on from the first output on has begun earlier, and nobody knows when. */
    get #late() { return this.start === 0; }

    /* Samples are missing from here on. What is on may go on in them, so nobody knows how long it lasts. */
    end() {
      if (this.on) this.#finish(this.first + this.z.length / 2, true);
      this.on = false;
    }

    #follow(noise) {
      const { z, least } = this, k = this.first + z.length / 2 - 1, patience = 0.002 * this.out, power = (j) => z[j] * z[j] + z[j + 1] * z[j + 1];
      let mean = 0;
      for (let j = Math.max(0, z.length - 2 * least); j < z.length; j += 2) mean += power(j) / least;
      this.level += (power(z.length - 2) - this.level) / (0.01 * this.out);
      if (!this.on) {
        if (mean < 5 * noise) this.since = k; /* the last time that it was quiet */
        if (mean > 10 * noise) {
          let j = 2 * Math.max(0, this.since + 2 - least - this.first);
          while (power(j) < 5 * noise) j += 2;
          Object.assign(this, { on: true, start: this.first + j / 2, quiet: 0, measured: k });
        } else if (z.length > 0.1 * 2 * this.out) this.#forget(k - 32);
        return;
      }
      this.quiet = mean < 5 * noise ? this.quiet + 1 : 0;
      if (this.quiet > patience) { this.#finish(k - this.quiet + 1); Object.assign(this, { on: false, since: k, steady: null }); return; }
      if (k - this.start > 0.5 * this.out && k - this.measured > 0.1 * this.out) { /* on for so long that nobody waits for its end */
        this.measured = k;
        this.#forget(k - Math.round(0.1 * this.out));
        this.steady = { start: this.#time(this.start), length: this.#length(k - this.start), late: this.#late, cut: this.#late, ...modulation(this.z, this.out) };
      }
    }

    #forget(k) { if (k > this.first) { this.z.splice(0, 2 * (k - this.first)); this.first = k; } }

    /* A burst lasts from half of its amplitude to half of it. What is shorter than the filter can tell is a click of some
     * other channel. If the carrier goes on and off inside, the pulses are measured, otherwise the modulation. open: it
     * is still on at the end. */
    #finish(end, open = false) {
      const { z, first, out, least } = this, last = first + z.length / 2 - 1, begin = Math.max(first, this.start);
      const size = (k) => { const j = 2 * (k - first); return Math.hypot(z[j], z[j + 1]); };
      const full = quantile(Float64Array.from({ length: end - begin }, (_, k) => size(begin + k)).sort(), 0.9), half = full / 2, on = [];
      let from = begin > this.start || this.#late ? begin : null;
      for (let k = Math.max(first + 1, begin - (least >> 1)); k <= Math.min(last, end); k++) {
        const a = size(k - 1), b = size(k), at = k - 1 + (half - a) / (b - a);
        if (a < half && b >= half) from = at;
        if (a >= half && b < half && from !== null) { on.push([from, at]); from = null; }
      }
      if (open && from !== null) on.push([from, last]);
      const long = on.length ? on.at(-1)[1] - (begin > this.start ? this.start : on[0][0]) : 0;
      if (long * this.width < 3 * out) return;
      const start = this.#time(on.at(-1)[1] - long), every = this.before === null ? null : start - this.before, edge = Math.round(3e-4 * out), lengths = on.map(([a, b]) => this.#length(b - a));
      const inside = on.length > 2 ? null : z.slice(2 * Math.max(0, Math.ceil(on[0][0]) + edge - first), 2 * Math.max(0, Math.floor(on.at(-1)[1]) - edge - first));
      this.bursts.push({
        start, length: this.#length(long), late: this.#late, cut: this.#late || open, every, power: full * full,
        ...(inside ? modulation(inside, out) || { kind: 'short' } : {
          kind: 'on and off', pulses: on.length, shortest: Math.min(...lengths), longest: Math.max(...lengths),
          trace: Float32Array.from({ length: Math.ceil(on.at(-1)[1] - on[0][0]) + 1 }, (_, k) => size(Math.min(last, Math.floor(on[0][0]) + k)) / full),
        }),
      });
      this.before = this.#late ? null : start;
      if (this.bursts.length > 50) this.bursts.shift();
    }
  }

  /* Bursts that repeat become one entry: { kind, start, count, length, every, last }. They have to be of one kind, nearly
   * equal in length and distance, and less than two seconds apart. What was cut off at a gap has no distance: such pieces
   * only have to be equally long. */
  function addBurst(groups, burst) {
    const { kind, start, length, every, cut } = burst, group = groups.at(-1), near = (a, b) => Math.abs(a - b) < 5e-4 + 0.01 * b;
    const alike = group !== undefined && kind === group.kind && near(length, group.length) && cut === group.last.cut;
    if (alike && (cut || (every !== null && every < 2 && (group.count === 1 || near(every, group.every))))) {
      Object.assign(group, { count: group.count + 1, every, last: burst });
    } else groups.push({ kind, start, count: 1, length, every: null, last: burst });
  }

  /* ---------- Computed signals ---------- */

  /* Numbers from 0 to 1 that depend on nothing but the seeds (xorshift32). */
  function randomFrom(...seeds) {
    let x = 1;
    for (const s of seeds) { x = Math.imul(x ^ s, 0x9e3779b1); x ^= x >>> 15; x = Math.imul(x, 0x85ebca6b); x ^= x >>> 13; }
    return () => { x = x || 1; x ^= x << 13; x ^= x >>> 17; x ^= x << 5; return (x >>> 0) / 4294967296; };
  }
  const amplitude = (db) => 10 ** (db / 20);

  /* Noise from a table, which is much faster than drawing every value. */
  const NOISE = (() => {
    const random = randomFrom(20261231), out = new Float32Array(1 << 16);
    for (let k = 0; k < out.length; k += 2) { const r = Math.sqrt(-Math.log(1 - random())), a = TURN * random(); out[k] = r * Math.cos(a); out[k + 1] = r * Math.sin(a); }
    return out;
  })();
  function addNoise(iq, db, random) {
    const a = amplitude(db);
    for (let k = 0; k < iq.length; k += 512) {
      const from = Math.floor(random() * (NOISE.length - 512) / 2) * 2;
      for (let j = 0; j < 512 && k + j < iq.length; j++) iq[k + j] += a * NOISE[from + j];
    }
  }

  /* A receiver whose mixer works through all of its harmonics at once, and an air full of invented signals. It takes
   * separate looks of 16 MS/s. What moves with the PLL does so by the rule above, spurs stay, and I and Q are not quite
   * even, so everything has a faint mirror image. The same PLL frequency and time always give the same samples. */
  class HarmonicScene {
    static RATE = 16e6;
    static LOOK = 4096;

    /* [frequency in MHz, dB at the antenna, width in kHz or 0 for a carrier, share of the time]. The first rows are real
     * signals in seven bands. The others lie where the PLL itself is for these bands, and get in as images. */
    static AIR = [
      [430.9, -26, 25, 1], [432.3, -20, 0, 1], [433.92, -10, 60, 0.6], [435, -14, 160, 0.8], [436.6, -24, 12, 1],
      [864.4, -8, 100, 0.8], [867.2, -16, 0, 1], [868.3, -6, 125, 0.6], [870.1, -12, 250, 0.8], [871.2, -10, 200, 1],
      [1087.2, -20, 0, 1], [1090, -4, 1000, 0.6], [1840.2, -8, 200, 1], [1842.5, -4, 200, 1], [1844.6, -10, 200, 0.8],
      [2422.4, -44, 0, 1], [2426, -34, 1000, 0.6], [2430.7, -38, 250, 0.8], [4457.6, -14, 0, 1], [4460, 0, 500, 0.7], [7316.1, -36, 0, 1], [7320, -26, 300, 0.8],
      [2153.87, -4, 30, 1], [2174.8, -42, 0, 1], [2179.1, -32, 1000, 0.7], [2182.1, -42, 200, 1], [2187.6, -54, 0, 1], [7286.63, -28, 100, 1], [7737.77, -30, 330, 0.9], [7877.87, -32, 300, 1],
      [2582.43, -30, 1000, 0.7], [2585.23, -40, 0, 1], [2588.03, -42, 200, 1], [2618.83, -42, 200, 1], [2620.98, -44, 0, 1], [2624.63, -30, 1000, 0.7],
      [2594.93, -32, 1000, 0.7], [2597.98, -42, 0, 1], [2610.55, -40, 200, 1], [2613.3, -44, 0, 1], [2437.3, -32, 1000, 0.7], [2442.2, -44, 0, 1],
    ];
    /* Lines of the chip itself: [place in the baseband in MHz, dB] */
    static SPURS = [[0, -46], [2.75, -54], [5, -60], [-4.1, -52], [-1.9, -58]];

    constructor(tuner) { this.tuner = tuner; }

    /* Everything on the air near a frequency. Far from the list, each piece of 4 MHz may hold one more signal. */
    static near(hz, reach) {
      const { AIR } = HarmonicScene, found = AIR.filter(([mhz, , khz]) => Math.abs(mhz * 1e6 - hz) < reach + khz * 500);
      for (let cell = Math.floor((hz - reach) / 4e6); cell <= (hz + reach) / 4e6; cell++) {
        const random = randomFrom(cell), here = random() < 0.4, mhz = (cell + random()) * 4;
        if (here && AIR.every(([other]) => Math.abs(other - mhz) > 9)) found.push([mhz, -72 + 38 * random(), [0, 12, 50, 200, 1000][Math.floor(5 * random())], 0.5 + 0.5 * random()]);
      }
      return found;
    }

    look(pll, time) {
      const { RATE: rate, LOOK: n, SPURS } = HarmonicScene, { tuner: t } = this, random = randomFrom(pll / 1e3, Math.round(time * 1e4));
      const re = new Float64Array(n), im = new Float64Array(n), out = new Float32Array(2 * n), carriers = SPURS.map(([mhz, db]) => [mhz * 1e6, db]);
      HARMONICS.forEach((k, h) => {
        const centre = k * pll / 6, sign = t.mirrored >> h & 1 ? -1 : 1;
        for (const [mhz, db, khz, share] of HarmonicScene.near(centre, rate / 2)) {
          const at = sign * (mhz * 1e6 - centre), level = db - t.lossDb[h], half = khz * 500 * n / rate, middle = at * n / rate;
          if (Math.abs(at) > rate / 2 - 2e5 || level < -90 || (share < 1 && randomFrom(mhz * 1000, Math.floor(time / 0.12))() > share)) continue;
          if (!khz) { carriers.push([at, level]); continue; }
          /* Noise with a flat top and round edges, made bin by bin. */
          let from = Math.floor(random() * NOISE.length / 4) * 2;
          for (let b = Math.ceil(middle - 1.2 * half), a = amplitude(level) / Math.sqrt(2 * half); b <= middle + 1.2 * half; b++, from += 2) {
            const edge = Math.min(1, (1.2 * half - Math.abs(b - middle)) / (0.4 * half + 1e-9)), bin = b + n & n - 1;
            re[bin] += a * edge * NOISE[from & NOISE.length - 1];
            im[bin] += a * edge * NOISE[from + 1 & NOISE.length - 1];
          }
        }
      });
      fft(im, re); /* with both swapped, it goes from frequencies back to samples */
      for (const [at, db] of carriers) {
        const c = Math.cos(TURN * at / rate), s = Math.sin(TURN * at / rate), phase = TURN * random();
        for (let k = 0, x = amplitude(db) * Math.cos(phase), y = amplitude(db) * Math.sin(phase); k < n; k++) { re[k] += x; im[k] += y; const z = x * c - y * s; y = x * s + y * c; x = z; }
      }
      for (let k = 0; k < n; k++) { out[2 * k] = 1.03 * re[k]; out[2 * k + 1] = 0.97 * im[k]; }
      addNoise(out, -62, random);
      return out;
    }
  }

  /* Four transmitters around 433.92 MHz, all invented: 4FSK in time slots as in digital trunking, a second one without
   * pauses, narrow FM with five tones, and a remote control that switches its carrier. */
  class BurstScene {
    static CENTRE = 433.92e6;
    static FSK = { hz: 433.95125e6, symbols: 4800, step: 648, slot: 0.0275, every: 0.06, on: 1.2, off: 0.42 };
    static STREAM = { hz: 433.9075e6, symbols: 4800, step: 648, on: 0.7, off: 1.15 };
    static FM = { hz: 433.86375e6, deviation: 2500, tones: [1060, 1270, 1530, 1160, 1400], each: 0.1, off: 0.55 };
    static REMOTE = { hz: 434.00125e6, unit: 0.00035, bits: 24, every: 0.045, repeats: 5, off: 0.9 };

    constructor(rate = 250000) { Object.assign(this, { rate, at: 0, from: null, to: BurstScene.send(0), phase: [0, 0, 0, 0], audio: 0, random: randomFrom(3) }); }

    /* One of four levels for each symbol, always the same for the same one. */
    static symbol(k) { return Math.floor(4 * randomFrom(k)()) * 2 - 3; }

    /* From one level to the next in the first third of a symbol. */
    static level(t, symbols) {
      const k = Math.floor(t * symbols), part = Math.min(1, 3 * (t * symbols - k)), s = part * part * (3 - 2 * part);
      return BurstScene.symbol(k - 1) * (1 - s) + BurstScene.symbol(k) * s;
    }
    /* From 0 to 1 and back, with this length at half height. Hard edges would be heard in the whole band. */
    static ramp(t, length, edge = 4e-4) { const x = Math.min(t, length + edge - t) / edge; return x <= 0 ? 0 : x >= 1 ? 1 : 0.5 - 0.5 * Math.cos(Math.PI * x); }

    /* Amplitude and frequency of each transmitter at a time. */
    static send(t) {
      const { FSK, STREAM, FM, REMOTE, ramp, level } = BurstScene;
      const a = (t + 1.25) % (FSK.on + FSK.off), slot = a % FSK.every, b = (t + 0.9) % (STREAM.on + STREAM.off), c = (t + 0.35) % (5 * FM.each + FM.off), d = (t + 0.2) % (REMOTE.repeats * REMOTE.every + REMOTE.off);
      const code = d % REMOTE.every, bit = Math.floor(code / (4 * REMOTE.unit)), high = (0x5a3c96 >> bit % 24 & 1 ? 3 : 1) * REMOTE.unit;
      return [
        [a < FSK.on ? 0.1 * ramp(slot, FSK.slot) : 0, FSK.hz, FSK.step * level(t, FSK.symbols)],
        [0.02 * ramp(b, STREAM.on), STREAM.hz, STREAM.step * level(t + 0.31, STREAM.symbols)],
        [0.045 * ramp(c, 5 * FM.each), FM.hz, FM.tones[Math.floor(c / FM.each) % 5]],
        [d < REMOTE.repeats * REMOTE.every && bit < REMOTE.bits ? 0.07 * ramp(code % (4 * REMOTE.unit), high, 1.6e-4) : 0, REMOTE.hz, 0],
      ];
    }

    /* The next n samples with the receiver tuned to this frequency. What the transmitters do changes slowly, so it is only worked out for every fourth
     * sample, and lies on a straight line in between. */
    read(n, centre) {
      const { rate, phase } = this, out = new Float32Array(2 * n);
      for (let k = 0; k < n; k++, this.at++) {
        const part = this.at % 4 / 4;
        if (!part) { this.from = this.to; this.to = BurstScene.send((this.at + 4) / rate); }
        for (let s = 0; s < 4; s++) {
          const a = this.from[s], b = this.to[s], size = a[0] + (b[0] - a[0]) * part;
          let more = a[2] + (b[2] - a[2]) * part;
          if (s === 2) more = BurstScene.FM.deviation * Math.sin(this.audio += TURN * more / rate);
          const at = a[1] - centre + more;
          phase[s] += TURN * at / rate;
          if (!size || Math.abs(at) > 0.45 * rate) continue;
          out[2 * k] += size * Math.cos(phase[s]);
          out[2 * k + 1] += size * Math.sin(phase[s]);
        }
      }
      this.phase = phase.map((p) => p % TURN);
      this.audio %= TURN;
      addNoise(out, -58, this.random);
      return out;
    }
  }

  return {
    SdrError, crc32c, Scanner, encodeFrame, encodeClose, samplesIn, flawOf, decodeIq, Recording, frameOf, readFile, Receiver, windowsOf, command,
    fft, WINDOWS, windowOf, Analyzer, Average, median, decibels,
    HARMONICS, TUNERS, tuner, harmonicPlan, harmonicShift, harmonicKeep, harmonicOf, radio, USABLE, findLines, Pair,
    modulation, Channel, addBurst, HarmonicScene, BurstScene,
  };
});
