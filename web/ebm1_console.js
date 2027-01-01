/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Keven Crick. EBM1 decoder, pulse widths, capture files, displays, JSON line client and the page itself.
 * Plain script: a browser gets globalThis.Ebm1Console, Node gets module.exports. */
(function (root, factory) {
  'use strict';
  const node = typeof module === 'object' && module.exports;
  const api = factory(node ? require('./esp_rom_slip.js') : root.EspRomSlip);
  if (node) module.exports = api;
  else {
    root.Ebm1Console = api;
    if (root.document && root.document.getElementById('scope')) api.app = api.startApp(root, root.EBM_DEMO_DATA, root.EBM_SCOPE_IMAGE);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function (Rom) {
  'use strict';

  class Ebm1Error extends Error {}
  class RpcError extends Error {}

  /* ---------- CRC-32C (Castagnoli, reflected 0x82F63B78) ---------- */

  const CRC_TABLE = Uint32Array.from({ length: 256 }, (_, i) => {
    let c = i;
    for (let k = 0; k < 8; k++) c = (c >>> 1) ^ (c & 1 ? 0x82f63b78 : 0);
    return c >>> 0;
  });

  function crc32c(...parts) {
    let c = 0xffffffff;
    for (const p of parts) for (const b of p) c = CRC_TABLE[(b ^ c) & 255] ^ (c >>> 8);
    return (c ^ 0xffffffff) >>> 0;
  }

  /* ---------- EBM1 ---------- */

  /* Decode one finite capture: raw int16 data blocks, then exactly one close record.
   * Anything else throws, with a reason that the page can show. No samples are returned from a stream that is not fully valid. */
  function decodeEbm1(bytes) {
    const fail = (m) => { throw new Ebm1Error(m); };
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
    const u64 = (at) => dv.getBigUint64(at, true);
    const frames = [], samples = [];
    let at = 0;
    while (at < bytes.length) {
      const cut = 'the data is cut off ' + (frames.length ? 'after block ' + frames.length : 'in the first block');
      if (at + 28 > bytes.length) fail(cut);
      const version = bytes[at + 4], flags = bytes[at + 5], codec = bytes[at + 6], reserved = bytes[at + 7];
      const what = flags === 1 ? 'the close record' : 'block ' + (frames.length + 1);
      if (dv.getUint32(at, false) !== 0x45424d31) fail(at ? what + ' does not start with EBM1' : 'this is not EBM1 data');
      const seq = u64(at + 8), count = dv.getUint32(at + 16, true), size = dv.getUint32(at + 20, true), crc = dv.getUint32(at + 24, true);
      if (version !== 1 || reserved !== 0) fail(what + ' has an unknown EBM1 version');
      if (at + 28 + size > bytes.length) fail(cut);
      const payload = bytes.subarray(at + 28, at + 28 + size);
      if (crc32c(bytes.subarray(at, at + 24), payload) !== crc) fail(what + ' has a wrong checksum');
      const p = at + 28;
      at = p + size;
      if (flags === 1) {
        if (count !== 0 || codec !== 0 || size !== 25) fail('the close record has a wrong form');
        const produced = u64(p), emitted = u64(p + 8), dropped = u64(p + 16);
        if (bytes[p + 24] !== 1) fail('the close record says that the capture was not finished');
        if (dropped !== 0n) fail('the close record says that blocks were dropped: ' + dropped);
        if (emitted !== BigInt(frames.length) || seq !== emitted || produced !== BigInt(samples.length)) fail('the counts in the close record do not match the data');
        if (at !== bytes.length) fail('there is more data after the close record');
        if (!frames.length) fail('there are no samples before the close record');
        return { frames, samples: Int16Array.from(samples), closeCrc: crc, bytes: bytes.length };
      }
      if (flags !== 0 || codec !== 0) fail(what + ' is compressed or of an unknown kind');
      if (seq !== BigInt(frames.length)) fail('wrong sequence: ' + what + (seq > frames.length ? ' is missing' : ' comes twice'));
      if (count < 1 || count > 65536 || size !== count * 2) fail(what + ' has a wrong sample count');
      for (let i = 0; i < count; i++) samples.push(dv.getInt16(p + i * 2, true));
      frames.push({ seq: Number(seq), count, crc });
    }
    return fail('the close record is missing' + (frames.length ? ' after block ' + frames.length : ''));
  }

  function decodeBase64(text) {
    if (typeof text !== 'string' || !text || text.length % 4 || !/^[A-Za-z0-9+/]+={0,2}$/.test(text)) throw new Ebm1Error('the text is no valid base64');
    return Uint8Array.from(atob(text), (c) => c.charCodeAt(0));
  }

  function stats(samples) {
    let min = Infinity, max = -Infinity, sum = 0;
    for (const v of samples) { if (v < min) min = v; if (v > max) max = v; sum += v; }
    return { min, max, mean: sum / samples.length, meanX16: Math.floor((sum * 16 + (samples.length >> 1)) / samples.length) };
  }

  /* A scope reply carries numbers computed on the chip. They must agree with the decoded samples. */
  function decodeScope(reply) {
    const raw = decodeBase64(reply.ebm1_b64), stream = decodeEbm1(raw);
    const s = stats(stream.samples);
    if (stream.bytes !== reply.ebm1_bytes || stream.samples.length !== reply.n) throw new Ebm1Error('the length does not match what the chip counted');
    if (s.min !== reply.min || s.max !== reply.max || s.meanX16 !== reply.mean_x16) throw new Ebm1Error('the samples do not match what the chip computed from them');
    return { ...stream, raw, stats: s };
  }

  /* ---------- Details of a capture ---------- */

  const FORMAT = 'esp32-scope-capture', RAW_CODES = 'raw ADC codes from 0 to 4095, not volts';
  const fileHash = (bytes) => Rom.toHex(Rom.sha256(bytes));
  const whole = (v) => Number.isInteger(v) && v >= 0 && v < 2 ** 32;
  const orNull = (test) => (v) => v === null || test(v);
  const isHash = (v) => typeof v === 'string' && /^[0-9a-f]{64}$/.test(v);
  const DETAILS = {
    format: (v) => v === FORMAT, version: (v) => v === 1, ebm1_sha256: isHash,
    chip: (v) => Object.hasOwn(Rom.CHIPS, v), firmware: (v) => typeof v === 'string' && /^[A-Za-z0-9._+-]{1,31}$/.test(v), firmware_sha256: orNull(isHash),
    channel: whole, pin: whole, asked_rate_hz: (v) => whole(v) && v > 0, timer_hz: orNull((v) => whole(v) && v > 0), timer_div: orNull((v) => whole(v) && v > 0),
    samples: whole, test_signal: (v) => typeof v === 'boolean',
    valid: whole, bad_ch: whole, bad_desc: whole, dma_err: orNull(whole), cyc: whole, values: (v) => v === RAW_CODES,
  };

  /* Everything the page knows about a capture besides its samples. This is what Save capture writes next to the .ebm1 file, and
   * all labels come from it, so a capture looks the same when it is opened again. Nothing in it tells whose board or computer it was.
   * Recordings from older firmware have no timer_hz, timer_div and dma_err. */
  function describe(reply, who1, firmwareSha256, raw) {
    return {
      format: FORMAT, version: 1, ebm1_sha256: fileHash(raw),
      chip: who1.chip, firmware: who1.firmware_id, firmware_sha256: firmwareSha256,
      channel: reply.ch, pin: reply.pin, asked_rate_hz: reply.rate_hz, timer_hz: reply.timer_hz ?? null, timer_div: reply.timer_div ?? null,
      samples: reply.n, test_signal: reply.stim === 1,
      valid: reply.valid, bad_ch: reply.bad_ch, bad_desc: reply.bad_desc, dma_err: reply.dma_err ?? null, cyc: reply.cyc, values: RAW_CODES,
    };
  }

  /* Refuse details that are damaged or belong to other samples. */
  function checkDetails(d, stream, raw) {
    const bad = Object.keys(DETAILS).find((k) => !DETAILS[k](d?.[k])) || ((d.timer_hz === null) !== (d.timer_div === null) && 'timer_div');
    if (bad) throw new Ebm1Error('the details have no valid "' + bad + '"');
    if (d.ebm1_sha256 !== fileHash(raw) || d.samples !== stream.samples.length) throw new Ebm1Error('the details belong to another capture');
    return d;
  }

  function parseDetails(text, stream, raw) {
    let d;
    try { d = JSON.parse(text); } catch (e) { throw new Ebm1Error('the details are not valid JSON'); }
    return checkDetails(d, stream, raw);
  }

  /* The rate that the sample timer really had. Only without a timer does the rate count that was asked for. */
  const sampleRate = (d) => (d.timer_hz ? d.timer_hz / d.timer_div : d.asked_rate_hz);

  /* ---------- Pulse widths ---------- */

  /* The low and the high level of a signal, or null if it does not have two clear ones: at least 100 codes apart, three of four
   * samples close to one of them, and at each level more than half of its samples. Noise, a sine or a pin that slowly discharges
   * has none. */
  function signalLevels(samples) {
    const codes = new Uint32Array(4096), n = samples.length;
    let total = 0, below = 0, sum = 0, best = 0, split = 0;
    for (const v of samples) { codes[v]++; total += v; }
    for (let v = 0; v < 4096; v++) { /* Otsu: split the codes where the two groups differ most. This also finds one short pulse. */
      below += codes[v]; sum += v * codes[v];
      if (!below || below === n) continue;
      const gap = sum / below - (total - sum) / (n - below), between = below * (n - below) * gap * gap;
      if (between > best) { best = between; split = v; }
    }
    if (!best) return null;
    const groups = [samples.filter((v) => v <= split), samples.filter((v) => v > split)], [low, high] = groups.map((g) => g.sort()[g.length >> 1]);
    const close = groups.map((g, i) => g.filter((v) => Math.abs(v - [low, high][i]) <= 0.15 * (high - low)).length);
    return high - low >= 100 && close[0] + close[1] >= 0.75 * n && groups.every((g, i) => close[i] > g.length / 2) ? { low, high } : null;
  }

  const differs = (width, usual) => Math.abs(width - usual) >= 2 && Math.abs(width - usual) > usual / 4;

  /* How long the signal stays high and low, in samples. The pulses that the start and the end of the capture cut off are left out.
   * usual: the width that more than half of the high or low pulses have, or null. odd: the pulses that are clearly longer or shorter,
   * by more than a quarter and by at least 2 samples. Returns null for a signal without two clear levels. */
  function pulseWidths(samples) {
    const level = signalLevels(samples);
    if (!level) return null;
    const swing = level.high - level.low, up = level.low + 0.6 * swing, down = level.low + 0.4 * swing;
    const pulses = [];
    let high = samples[0] > level.low + swing / 2, start = null;
    samples.forEach((v, i) => {
      if (high ? v >= down : v <= up) return;
      if (start !== null) pulses.push({ high, start, width: i - start });
      start = i; high = !high;
    });
    const group = (which) => {
      const widths = pulses.filter((p) => p.high === which).map((p) => p.width).sort((a, b) => a - b), middle = widths[(widths.length - 1) >> 1];
      const usual = widths.filter((w) => !differs(w, middle)).length * 2 > widths.length ? middle : null;
      return { count: widths.length, shortest: widths[0], longest: widths.at(-1), usual };
    };
    const result = { high: group(true), low: group(false) };
    const odd = pulses.map((p) => ({ ...p, usual: (p.high ? result.high : result.low).usual })).filter((p) => p.usual !== null && differs(p.width, p.usual));
    return { ...result, odd };
  }

  /* ---------- WHO1 ---------- */

  const WHO1_FIELDS = ['schema_version', 'chip', 'rev', 'flash_bytes', 'psram_bytes', 'capabilities', 'rx_only_bridge_compatible',
    'max_dma_mhz', 'usb_mode', 'firmware_id', 'sdk_version'];

  function checkWho1(d) {
    const need = (ok, what) => { if (!ok) throw new RpcError('bad WHO1 descriptor: ' + what); };
    need(d && typeof d === 'object' && Object.keys(d).length === WHO1_FIELDS.length && WHO1_FIELDS.every((k) => k in d), 'fields');
    for (const k of ['schema_version', 'flash_bytes', 'psram_bytes', 'max_dma_mhz']) need(Number.isInteger(d[k]) && d[k] >= 0 && d[k] < 2 ** 32, k);
    need(d.schema_version === 1 && d.flash_bytes > 0, 'version or flash size');
    need(Object.hasOwn(PINS, d.chip), 'chip');
    for (const k of ['rev', 'usb_mode', 'firmware_id', 'sdk_version']) need(typeof d[k] === 'string' && /^[A-Za-z0-9._+-]{1,31}$/.test(d[k]), k);
    need(typeof d.rx_only_bridge_compatible === 'boolean', 'rx_only_bridge_compatible');
    const caps = d.capabilities;
    need(caps && Object.keys(caps).sort().join() === 'experimental,silicon_verified' && Object.values(caps).every((a) => Array.isArray(a) && a.every((x) => typeof x === 'string')), 'capabilities');
    return d;
  }

  /* The firmware prints compact JSON, so text that does not round-trip has duplicate keys or damage. */
  function parseWho1Line(line) {
    const text = line.trim();
    if (!text.startsWith('WHO1 ')) throw new RpcError('not a WHO1 line');
    let d;
    try { d = JSON.parse(text.slice(5)); } catch (e) { throw new RpcError('bad WHO1 descriptor: not JSON'); }
    if (JSON.stringify(d) !== text.slice(5)) throw new RpcError('bad WHO1 descriptor: duplicate keys or spacing');
    return checkWho1(d);
  }

  /* ---------- Spectrum and ADC bits ---------- */

  const FULL_SCALE = 2048; /* amplitude of a full 12-bit sine */
  const DB_FLOOR = -100;

  /* In-place radix-2 FFT. */
  function fft(re, im) {
    const n = re.length;
    if (n < 2 || n & (n - 1) || im.length !== n) throw new RangeError('FFT length must be a power of two');
    for (let i = 1, j = 0; i < n; i++) {
      let bit = n >> 1;
      for (; j & bit; bit >>= 1) j ^= bit;
      j ^= bit;
      if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; }
    }
    for (let len = 2; len <= n; len <<= 1) {
      for (let k = 0; k < len / 2; k++) {
        const a = -2 * Math.PI * k / len, c = Math.cos(a), s = Math.sin(a);
        for (let i = k; i < n; i += len) {
          const j = i + len / 2, tr = re[j] * c - im[j] * s, ti = re[j] * s + im[j] * c;
          re[j] = re[i] - tr; im[j] = im[i] - ti; re[i] += tr; im[i] += ti;
        }
      }
    }
  }

  /* Mean removed, Hann window, single sided, 0 dB = full-scale 12-bit sine. n: the first power of two of the samples. */
  function spectrum(all, rateHz) {
    const n = 2 ** Math.floor(Math.log2(all.length)), samples = all.subarray(0, n), mean = stats(samples).mean;
    const re = new Float64Array(n), im = new Float64Array(n);
    let gain = 0;
    for (let i = 0; i < n; i++) {
      const w = 0.5 - 0.5 * Math.cos(2 * Math.PI * i / n);
      gain += w;
      re[i] = (samples[i] - mean) * w;
    }
    fft(re, im);
    const db = Float64Array.from({ length: n / 2 }, (_, k) => {
      const amplitude = (k ? 2 : 1) * Math.hypot(re[k], im[k]) / gain;
      return Math.max(DB_FLOOR, 20 * Math.log10(amplitude / FULL_SCALE + 1e-12));
    });
    let peak = 1;
    for (let k = 2; k < db.length; k++) if (db[k] > db[peak]) peak = k;
    return { n, db, binHz: rateHz / n, peakHz: peak * rateHz / n, peakDb: db[peak] };
  }

  /* The upper bits of one ADC, D11 to D4, as eight traces. They are not eight inputs. */
  function adcBits(samples) {
    return Array.from({ length: 8 }, (_, row) => {
      const bit = 11 - row;
      return { name: 'D' + bit, levels: Uint8Array.from(samples, (v) => (v >> bit) & 1) };
    });
  }

  /* ---------- Packets in the text ---------- */

  const MARK = [0x45, 0x42, 0x4d, 0x31, 1]; /* EBM1 and its version. No text contains the byte 1. */

  /* The first place from at on where a packet starts, or could start once more bytes arrive. */
  function findMark(b, at) {
    for (let i = at; (i = b.indexOf(MARK[0], i)) >= 0; i++) if (MARK.every((v, k) => i + k >= b.length || b[i + k] === v)) return i;
    return b.length;
  }

  /* Takes the EBM1 packets out of what a program prints. */
  class PacketSplitter {
    constructor() { this.rest = new Uint8Array(0); }
    get inPacket() { return this.rest.length >= MARK.length; }
    /* Returns text (bytes) and packets ({ ok, end, seq }) in order. cut: no more bytes will come for an open packet. */
    feed(chunk, cut = false) {
      const b = Rom.concat([this.rest, chunk]), parts = [];
      let at = 0;
      for (;;) {
        const start = findMark(b, at), left = b.length - start;
        if (start > at) parts.push(b.subarray(at, start));
        at = start;
        if (left < MARK.length || (left < 28 && !cut)) break;
        const head = new DataView(b.buffer, b.byteOffset + at), size = left < 28 ? Infinity : 28 + head.getUint32(20, true);
        const damaged = size > 28 + 262144;
        if (left < size && !cut && !damaged) break;
        const ok = left >= size && crc32c(b.subarray(at, at + 24), b.subarray(at + 28, at + size)) === head.getUint32(24, true);
        parts.push({ ok, end: ok && (b[at + 5] & 1) === 1, seq: ok ? head.getUint32(8, true) : 0 });
        /* Bytes may be missing from a damaged packet. Then the next one starts inside it. */
        at = ok ? at + size : Math.min(at + size, findMark(b, at + 1));
      }
      this.rest = b.slice(at);
      return parts;
    }
  }

  /* ---------- Line client ---------- */

  const PROMPT = 'Send G to start';

  /* onText gets lists of the lines that are not replies. */
  class LineRpc {
    constructor(io, onText = () => {}) {
      this.io = io; this.onText = onText; this.decoder = new TextDecoder(); this.rest = ''; this.lines = [];
      this.id = 0; this.tail = Promise.resolve();
      this.splitter = new PacketSplitter(); this.heard = 0; this.capture = null; this.confirms = false;
    }
    /* Start a program that waits for the letter G. It then waits for the byte 6 after each packet. */
    start() {
      this.confirms = true;
      return this.io.write(Uint8Array.of(0x47));
    }
    /* Not awaited: a failed write also ends the reading, and that is reported. */
    confirm() { if (this.confirms) this.io.write(Uint8Array.of(6)).catch(() => {}); }
    packet({ ok, end, seq }) {
      const c = this.capture = this.capture || { packets: 0, wrong: 0 };
      if (!ok) c.wrong++;
      if (end) this.endCapture(seq); else c.packets++;
      this.confirm();
    }
    /* One line for all packets of a capture. sent: how many the program counted, if its end record arrived. */
    endCapture(sent) {
      const { packets, wrong } = this.capture;
      this.capture = null;
      this.lines.push('EBM1: ' + packets + (packets === 1 ? ' packet' : ' packets') + (sent === undefined ? ', no end record' : ' and the end record') +
        (sent > packets ? ', ' + (sent - packets) + ' missing' : '') + (wrong ? ', ' + wrong + ' with a wrong checksum' : ', all checksums right'));
    }
    text(bytes) {
      const parts = (this.rest + this.decoder.decode(bytes, { stream: true })).split('\n');
      this.rest = parts.at(-1).length > 65536 ? '' : parts.pop(); /* endless text without a line break */
      for (const line of parts.map((l) => l.trim()).filter(Boolean)) {
        if (this.capture) this.endCapture();
        this.lines.push(line);
        if (line.startsWith('EBM1 path=')) this.confirms = false; /* capture_stream does not read, and would block the port */
        if (/^(REG|CAP|BENCH) /.test(line)) this.confirm(); /* instrument on the ESP32-S3 waits after these lines too */
      }
    }
    /* Wait up to ms for more text. Returns false if none came. */
    async fill(ms) {
      const chunk = ms > 0 ? await this.io.read(ms) : null, now = Date.now();
      if (chunk) this.heard = now;
      else if (!this.splitter.inPacket || now - this.heard < 1000) return false;
      for (const part of this.splitter.feed(chunk || new Uint8Array(0), !chunk)) {
        if (part instanceof Uint8Array) this.text(part); else this.packet(part);
      }
      return true;
    }
    async line(deadline) {
      while (!this.lines.length) {
        if (!(await this.fill(deadline - Date.now()))) throw new RpcError('the board did not answer in time');
      }
      return this.lines.shift();
    }
    /* One request at a time, in order. */
    call(op, args = {}, timeoutMs = 3000) {
      const run = this.tail.then(() => this.exchange(op, args, timeoutMs));
      this.tail = run.catch(() => {});
      return run;
    }
    async exchange(op, args, timeoutMs) {
      const id = ++this.id;
      const started = performance.now();
      await this.io.write(Uint8Array.from(JSON.stringify({ id, op, ...args }) + '\n', (c) => c.charCodeAt(0)));
      const deadline = Date.now() + timeoutMs;
      for (;;) {
        const text = await this.line(deadline);
        if (!text.startsWith('{')) { this.onText([text]); continue; }
        let reply;
        try { reply = JSON.parse(text); } catch (e) { throw new RpcError('damaged reply from the board'); }
        if (reply.id !== id) continue; /* late answer to a request that timed out */
        if (typeof reply.ok !== 'boolean') throw new RpcError('reply has no ok field');
        return { reply, rtt_ms: performance.now() - started };
      }
    }
    /* Pass on whatever the board prints, until stopped() is true (returns null) or the bench firmware
     * announces itself with a WHO1 line and RPC_READY (returns its WHO1 descriptor). */
    async listen(stopped) {
      let who1 = '';
      while (!stopped()) {
        if (!this.lines.length && !(await this.fill(200))) continue;
        const ready = this.lines.indexOf('RPC_READY');
        const batch = this.lines.splice(0, ready < 0 ? this.lines.length : ready + 1);
        this.onText(batch);
        who1 = batch.findLast((l) => l.startsWith('WHO1 ')) || who1;
        if (ready >= 0) return parseWho1Line(who1);
      }
      return null;
    }
  }

  /* ---------- Numbers in text ---------- */

  const FORMATS = Array.from({ length: 7 }, (_, n) => [0, n].map((least) => new Intl.NumberFormat('en-US', { minimumFractionDigits: least, maximumFractionDigits: n })));
  const num = (v, digits = 0) => FORMATS[digits][0].format(v);
  const fixed = (v, digits) => FORMATS[digits][1].format(v);
  const plural = (n, word) => num(n) + ' ' + word + (n === 1 ? '' : 's');
  const sentence = (t) => t[0].toUpperCase() + t.slice(1) + (/[.!?]$/.test(t) ? '' : '.');
  /* With enough digits to tell two samples apart. */
  const ms = (samples, rate) => fixed(samples / rate * 1000, Math.min(6, Math.max(2, Math.ceil(Math.log10(rate / 1000))))) + ' ms';

  /* What the board says about the measurement itself. The transfer is another matter: see decodeEbm1. */
  function measured(n, r) {
    const faults = [
      r.bad_ch && plural(r.bad_ch, 'sample') + ' missing or from another channel',
      r.bad_desc && plural(r.bad_desc, 'memory block') + ' not filled',
      r.dma_err && 'DMA error ' + Rom.hex(r.dma_err, 2),
    ].filter(Boolean);
    if (r.dma_err === 0) faults.push('no DMA error');
    return [num(r.valid) + ' of ' + num(n) + ' samples', ...faults].join(', ');
  }

  /* ---------- Canvas displays ---------- */

  const INK = {
    grid: '#1c1c1c', axis: '#303030', text: '#969696', scope: '#ffe600', fft: '#ff4fd8', area: 'rgba(255, 79, 216, .16)', mark: '#ff4b3e', band: 'rgba(255, 75, 62, .3)',
    bits: ['#ff5c4d', '#ff9a1f', '#ffe600', '#b4f03c', '#3ddc6b', '#2ee6c0', '#f4f4f4', '#ff4fd8'], /* D11 to D4 */
  };
  const TOP = 8; /* half a line, for the highest label */

  function surface(canvas, left, bottom) {
    const ratio = globalThis.devicePixelRatio || 1;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
    const g = canvas.getContext('2d');
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, w, h);
    g.font = '11px ui-monospace, "DejaVu Sans Mono", Menlo, Consolas, monospace';
    g.lineWidth = 1;
    return { g, x: left, y: TOP, w: w - left - 14, h: h - bottom - TOP };
  }

  /* xs, ys: lists of [place from 0 to 1, label]. */
  function grid(s, xs, ys) {
    const { g } = s;
    g.strokeStyle = INK.grid; g.fillStyle = INK.text;
    g.textBaseline = 'middle'; g.textAlign = 'right';
    for (const [f, label] of ys) {
      const y = Math.round(s.y + s.h * f) + 0.5;
      g.beginPath(); g.moveTo(s.x, y); g.lineTo(s.x + s.w, y); g.stroke();
      g.fillText(label, s.x - 7, y);
    }
    g.textBaseline = 'top'; g.textAlign = 'center';
    let free = s.x + s.w + 12;
    for (const [f, label] of [...xs].reverse()) { /* the last one has the unit, so it goes first */
      const x = Math.round(s.x + s.w * f) + 0.5, half = g.measureText(label).width / 2, at = Math.min(x, s.x + s.w + 12 - half);
      g.beginPath(); g.moveTo(x, s.y); g.lineTo(x, s.y + s.h); g.stroke();
      if (at + half <= free) { g.fillText(label, at, s.y + s.h + 7); free = at - half - 8; }
    }
    g.strokeStyle = INK.axis;
    g.strokeRect(s.x + 0.5, s.y + 0.5, s.w, s.h);
  }

  /* Round steps between lo and hi, about one every 70 pixels. The last label has the unit. */
  function ticks(s, lo, hi, unit) {
    const least = (hi - lo) / Math.max(2, Math.floor(s.w / 70)), power = 10 ** Math.floor(Math.log10(least)), step = power * [1, 2, 5, 10].find((k) => k * power >= least * 0.95);
    const digits = Math.min(6, Math.max(0, -Math.floor(Math.log10(step) + 0.001))), out = [];
    for (let k = Math.ceil(lo / step - 0.001) + 0; k * step <= hi + step / 1000; k++) out.push([(k * step - lo) / (hi - lo), fixed(k * step, digits)]);
    if (out.length) out.at(-1)[1] += unit;
    return out;
  }

  /* Without a known rate the axis counts samples. */
  function timeAxis(s, { rate, from, to }) {
    const unit = rate ? 1000 / rate : 1;
    return ticks(s, from * unit, to * unit, rate ? ' ms' : ' samples');
  }

  function line(s, color, width, points) {
    const { g } = s;
    g.strokeStyle = color; g.lineWidth = width; g.lineJoin = 'round';
    g.beginPath();
    points.forEach(([x, y], i) => (i ? g.lineTo(x, y) : g.moveTo(x, y)));
    g.stroke();
  }

  /* Everything until restore() stays between the left and the right edge of the plot. */
  function clip({ g, x, w, y, h }) { g.save(); g.beginPath(); g.rect(x, 0, w, y + h + 2); g.clip(); }

  /* view: samples, rate (or null), the part from..to that is visible, and pulses. */
  function drawScope(canvas, view) {
    const s = surface(canvas, 48, 26), { g } = s, { samples, from, to } = view;
    const x = (i) => s.x + s.w * (i - from) / (to - from), y = (v) => s.y + s.h * (1 - v / 4096);
    grid(s, timeAxis(s, view), [4096, 3072, 2048, 1024, 0].map((v) => [1 - v / 4096, String(v)]));
    g.save(); g.translate(7, s.y + s.h / 2); g.rotate(-Math.PI / 2);
    g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('raw ADC code, not volts', 0, 0);
    g.restore();
    clip(s);
    const marks = (view.pulses ? view.pulses.odd : []).map((p) => { const a = x(p.start - 0.5); return [a, Math.max(3, x(p.start + p.width - 0.5) - a)]; });
    for (const [a, w] of marks) {
      g.fillStyle = INK.band; g.fillRect(a, s.y, w, s.h);
      g.fillStyle = INK.mark; g.fillRect(a, s.y, w, 3);
    }
    /* Where many samples share a pixel, the line runs through the lowest and the highest of each group. */
    const group = Math.max(1, Math.floor((to - from) / s.w / 2)), end = Math.min(samples.length, Math.ceil(to) + 1), points = [];
    for (let i = Math.max(0, Math.floor(from) - 1); i < end; i += group) {
      let lo = i, hi = i;
      for (let k = i + 1; k < Math.min(end, i + group); k++) { if (samples[k] < samples[lo]) lo = k; if (samples[k] > samples[hi]) hi = k; }
      for (const k of lo < hi ? [lo, hi] : hi < lo ? [hi, lo] : [i]) points.push([x(k), y(samples[k])]);
    }
    line(s, INK.scope, 1.5, points);
    if (s.w / (to - from) >= 8) {
      g.fillStyle = INK.scope;
      for (const [px, py] of points) g.fillRect(px - 2, py - 2, 4, 4);
    }
    /* The numbers of the list, where there is room for them. */
    g.textAlign = 'center'; g.textBaseline = 'middle';
    let last = -Infinity;
    marks.forEach(([a, w], i) => {
      const at = Math.min(Math.max(a + w / 2, s.x + 10), s.x + s.w - 10);
      if (at - last < 24 || a + w < s.x || a > s.x + s.w) return;
      last = at;
      g.fillStyle = INK.mark; g.fillRect(at - 9, s.y + s.h / 2 - 8, 18, 16);
      g.fillStyle = '#000'; g.fillText(i + 1, at, s.y + s.h / 2 + 1);
    });
    g.restore();
  }

  function drawSpectrum(canvas, { rate, spec }) {
    const s = surface(canvas, 48, 26), half = spec.binHz * spec.n / 2, place = (db) => (10 - db) / (10 - DB_FLOOR); /* a square wave can be a little above 0 dB */
    grid(s, rate ? ticks(s, 0, half / 1000, ' kHz') : ticks(s, 0, half, ' cycles per sample'), [0, -20, -40, -60, -80, -100].map((db) => [place(db), db ? String(db) : '0 dBFS']));
    const { g } = s, points = Array.from(spec.db, (db, k) => [s.x + s.w * k / spec.db.length, s.y + s.h * place(db)]);
    g.fillStyle = INK.area;
    g.beginPath(); g.moveTo(s.x, s.y + s.h); points.forEach(([x, y]) => g.lineTo(x, y)); g.lineTo(points.at(-1)[0], s.y + s.h); g.fill();
    line(s, INK.fft, 1.25, points);
  }

  function drawBits(canvas, view) {
    const s = surface(canvas, 40, 26), { g } = s, first = Math.floor(view.from), row = s.h / 8;
    const x = (i) => s.x + s.w * (i - view.from) / (view.to - view.from);
    grid(s, timeAxis(s, view), []);
    adcBits(view.samples.subarray(first, Math.ceil(view.to))).forEach(({ name, levels }, r) => {
      const y = (v) => s.y + row * (r + (v ? 0.24 : 0.8)), points = [[x(first), y(levels[0])]];
      levels.forEach((v, i) => { if (i && v !== levels[i - 1]) points.push([x(first + i), y(levels[i - 1])], [x(first + i), y(v)]); });
      points.push([x(first + levels.length), y(levels.at(-1))]);
      clip(s); line(s, INK.bits[r], 1.25, points); g.restore();
      g.fillStyle = INK.bits[r]; g.textAlign = 'right'; g.textBaseline = 'middle';
      g.fillText(name, s.x - 7, s.y + row * (r + 0.52));
    });
  }

  /* ---------- Page ---------- */

  /* The chips that have a scope program. adc: the GPIO of each ADC channel, or null if the program refuses it: such a pin decides how
   * the chip starts, or boards do not have it. first: a channel whose pin has internal pulls, or the test signal stays flat;
   * GPIO34 to GPIO39 have none. The other pins are what the board controls start with. */
  const PINS = {
    esp32s3: { adc: [1, 2, null, 4, 5, 6, 7, 8, 9, 10], first: 0, gpio: 5, pwm: 6, sda: 5, scl: 6 },
    esp32c3: { adc: [0, 1, null, 3, 4], first: 4, gpio: 10, pwm: 10, sda: 6, scl: 7 },
    esp32: { adc: [36, null, null, 39, 32, 33, 34, 35], first: 4, gpio: 4, pwm: 13, sda: 21, scl: 22 },
  };
  const XIAO = { 1: 'D0', 2: 'D1', 4: 'D3', 5: 'D4', 6: 'D5', 7: 'D8', 8: 'D9', 9: 'D10' }; /* pin names of the XIAO ESP32-S3 */
  const RATES = [10000, 83333]; /* samples per second. The ADC cannot do more, and the scope programs refuse it. */
  const USB_JTAG = { usbVendorId: 0x303a, usbProductId: 0x1001 }; /* the USB port inside the chip */
  const REASONS = {
    protected_pin: 'refused by the chip: protected pin', bad_range: 'refused by the chip: value out of range',
    adc_timeout: 'the ADC timed out', i2c_init_fail: 'the I2C bus did not start',
  };
  const LOST = 'The connection to the board ended. Unplug the board, plug it in again and press Try in RAM.';
  const IN_RAM = 'Live. The scope program runs in RAM. Flash was not written.';
  const RETURNED = 'The board was reset and runs its own firmware again.';
  const STUCK = 'The board was reset, but it waits in its loader. This can happen after a start with BOOT held. Unplug it and plug it in again, then it runs its own firmware.';
  const mib = (b) => (b ? b / 1048576 + ' MiB' : 'none used');

  function startApp(win, demo, builtin) {
    const doc = win.document;
    const $ = (id) => doc.getElementById(id);
    /* io: the open port. board: the client of a scope program that answers. live: what the status line then says. loaded: SHA-256
     * of the program that this page started. image: the file chosen under Advanced. view: the capture on the screen. */
    const state = { io: null, board: null, live: '', who1: null, loaded: null, image: null, view: null, busy: false, repeating: false, waiting: null, stopListening: async () => {}, readOut: () => {} };
    const field = (id) => {
      const v = $(id).value.trim();
      if (!/^\d+$/.test(v)) throw new RpcError($(id).closest('label').firstElementChild.textContent + ' needs a whole number');
      return Number(v);
    };

    /* text: one line or a list of lines. */
    function log(text, kind = '') {
      $('log').append(...[].concat(text).slice(-300).map((t) => {
        const row = doc.createElement('div');
        row.textContent = t;
        if (kind) row.className = kind;
        return row;
      }));
      while ($('log').childElementCount > 300) $('log').firstElementChild.remove();
      $('log').scrollTop = $('log').scrollHeight;
    }
    function status(text, kind = '') { $('status').textContent = text; $('status').className = kind; }

    function sync() {
      const free = !state.busy, serial = !!win.navigator.serial, live = !!state.board;
      for (const b of doc.querySelectorAll('[data-op]')) b.disabled = !free || !live;
      for (const id of ['try', 'connect']) $(id).disabled = !free || !serial;
      $('give-back').disabled = !serial || (!free && !state.repeating);
      for (const id of ['open', 'replay', 'use-rate', 'file']) $(id).disabled = !free;
      $('connect').textContent = state.io ? 'Disconnect' : 'Connect board';
      $('single').disabled = !free || !live;
      $('repeat').disabled = !live || (!free && !state.repeating);
      $('repeat').textContent = state.repeating ? 'Stop' : 'Repeat';
      $('try').classList.toggle('primary', !live);
      $('single').classList.toggle('primary', live);
      $('run-ram').disabled = !free || !serial || state.image?.kind !== 'ram';
      $('flash').disabled = !free || !serial || state.image?.kind !== 'flash';
      $('save').disabled = !free || !state.view?.details || !!state.view.file;
      $('start').hidden = !state.waiting;
      $('start').disabled = !free;
      if (free) $('progress').hidden = true;
    }

    /* Only one user action runs at a time. Every failure ends up in the log and the status line. */
    async function action(what, work) {
      if (state.busy) return;
      state.busy = true; sync();
      try { await work(); } catch (e) {
        const why = e.message || String(e);
        status(sentence(why), 'bad');
        log(what + ': ' + why, 'bad');
      }
      if (state.io?.closed) { await disconnect(); status(LOST, 'bad'); log(LOST, 'bad'); }
      state.busy = false; sync();
    }

    /* ----- what the page shows ----- */

    function showBoard(d) {
      state.who1 = d;
      const rows = [['Chip', Rom.CHIPS[d.chip].name], ['Revision', d.rev], ['Flash', mib(d.flash_bytes)], ['PSRAM', mib(d.psram_bytes)],
        ['USB', d.usb_mode], ['Firmware', d.firmware_id], ['SDK', d.sdk_version]];
      $('who1').replaceChildren(...rows.flatMap(([k, v]) => {
        const dt = doc.createElement('dt'), dd = doc.createElement('dd');
        dt.textContent = k; dd.textContent = v;
        return [dt, dd];
      }));
      choosePins(d.chip);
    }

    /* Fill in the pins of a chip. What somebody has chosen stays while the chip is the same. */
    function choosePins(chip) {
      if ($('scope-ch').dataset.chip === chip) return;
      $('scope-ch').dataset.chip = chip;
      const p = PINS[chip];
      $('scope-ch').replaceChildren(...p.adc.flatMap((gpio, ch) => (gpio === null ? [] : [new win.Option((chip === 'esp32s3' && XIAO[gpio] ? XIAO[gpio] + ' (GPIO' + gpio + ')' : 'GPIO' + gpio), ch)])));
      $('scope-ch').value = $('adc-ch').value = p.first;
      $('gpio-pin').value = p.gpio; $('pwm-pin').value = p.pwm; $('i2c-sda').value = p.sda; $('i2c-scl').value = p.scl;
    }

    function facts(measurement, transfer) {
      for (const [id, [text, kind = '']] of [['measured', measurement], ['transferred', transfer]]) { $(id).textContent = text; $(id).className = kind; }
      $('facts').hidden = !measurement[0];
    }

    /* Take everything off the plots and say why. */
    function clearPlots(text, measurement = [''], transfer = ['']) {
      state.view = null;
      state.readOut();
      showLabels();
      for (const id of ['scope', 'fft', 'bits']) surface($(id), 0, 0);
      $('whole').hidden = $('zoom-hint').hidden = true;
      $('scope-empty').textContent = text;
      facts(measurement, transfer);
    }

    /* stream: from decodeEbm1. details: see describe(), or null. from: { live: true }, { file: name } or { recording: number }. */
    function show(stream, raw, details, from) {
      const samples = stream.samples, old = state.repeating && state.view, same = old && old.samples.length === samples.length;
      state.view = {
        raw, samples, details, blocks: stream.frames.length, stats: stats(samples), pulses: pulseWidths(samples), rate: details && sampleRate(details),
        from: same ? old.from : 0, to: same ? old.to : samples.length, ...from,
      };
      $('scope-empty').textContent = '';
      facts(!details ? ['Unknown, because the file came without its details', 'warn'] : [measured(details.samples, details), details.valid === details.samples && !details.bad_ch && !details.bad_desc && !details.dma_err ? '' : 'warn'],
        [plural(state.view.blocks, 'block') + ', all checksums right']);
      showRate();
    }

    /* Everything that depends on the sample rate. */
    function showRate() {
      state.view.spec = spectrum(state.view.samples, state.view.rate || 1);
      showLabels();
      draw();
    }

    function showLabels() {
      const v = state.view, d = v?.details, s = v?.stats;
      for (const b of doc.querySelectorAll('.badge')) { b.hidden = !v; b.textContent = v?.live ? 'Live' : 'Recorded'; b.classList.toggle('live', !!v?.live); }
      $('meter').hidden = !v;
      $('replay').value = v?.recording ?? '';
      $('scope-info').textContent = !v ? '' : [
        d && Rom.CHIPS[d.chip].name + ' GPIO' + d.pin, plural(v.samples.length, 'sample'),
        v.rate ? num(v.rate, 1) + ' per second' + (!d ? ' (entered by you)' : v.rate === d.asked_rate_hz ? '' : ' (asked for ' + num(d.asked_rate_hz) + ')') : 'sample rate unknown',
      ].filter(Boolean).join(', ');
      for (const [id, value] of [['m-min', s?.min], ['m-max', s?.max], ['m-pp', s && s.max - s.min], ['m-mean', s && s.mean]]) $(id).textContent = s ? num(value, 1) : '';
      $('fft-info').textContent = !v ? '' : v.spec.peakDb <= DB_FLOOR ? 'nothing above ' + DB_FLOOR + ' dB' : 'peak ~' + (v.rate ? num(v.spec.peakHz, 1) + ' Hz' : num(v.spec.peakHz, 4) + ' per sample') + ', ' + num(v.spec.peakDb, 1) + ' dB' +
        (v.spec.n < v.samples.length ? ', first ' + num(v.spec.n) + ' samples' : '');
      $('rate-form').hidden = !v || !!d;
      $('test-badge').hidden = !d?.test_signal;
      showPulses(v);
      sync();
    }

    function showPulses(v) {
      const p = v?.pulses, odd = p ? p.odd : [], width = (n) => plural(n, 'sample') + (v.rate ? ', ' + ms(n, v.rate) : '');
      for (const which of ['high', 'low']) {
        const g = p?.[which];
        $('pulses-' + which).textContent = !p ? '' : !g.count ? 'no whole pulse' : g.usual === null ? num(g.shortest) + ' to ' + num(g.longest) + ' samples' : width(g.usual);
        $('count-' + which).textContent = p ? num(g.count) : '';
      }
      $('pulse-usual').hidden = !p;
      $('pulse-note').className = odd.length ? 'mark' : '';
      $('pulse-note').textContent = !v ? '' : !p ? 'This signal has no clear high and low level, so there are no pulse widths.' + (v.live && !v.details.test_signal ? ' If nothing is connected, switch "Test signal" on.' : '') :
        odd.length === 1 ? '1 pulse is clearly ' + (odd[0].width > odd[0].usual ? 'longer' : 'shorter') + '. Press it to zoom in.' : odd.length ? num(odd.length) + ' pulses are clearly longer or shorter. Press one to zoom in.' :
          !p.high.count && !p.low.count ? 'There is no whole pulse in this capture.' :
            [p.high, p.low].some((g) => g.count && g.usual === null) ? 'The widths differ too much to call one of them usual.' : 'No pulse is clearly longer or shorter.';
      $('pulse-list').replaceChildren(...odd.map((o, i) => {
        const item = doc.createElement('li'), button = doc.createElement('button'), number = doc.createElement('b'), text = doc.createElement('span');
        number.textContent = i + 1;
        text.textContent = (o.high ? 'High for ' : 'Low for ') + width(o.width) + '\nat ' + (v.rate ? ms(o.start, v.rate) + ' (sample ' + num(o.start) + ')' : 'sample ' + num(o.start)) + ', ' + (o.width > o.usual ? 'longer' : 'shorter');
        button.append(number, text);
        button.addEventListener('click', () => zoom(o.start - 2 * o.width, o.start + 3 * o.width));
        item.append(button);
        return item;
      }));
    }

    function draw() {
      const v = state.view;
      if (!v) return;
      $('zoom-hint').hidden = !($('whole').hidden = v.from === 0 && v.to === v.samples.length);
      drawScope($('scope'), v);
      drawSpectrum($('fft'), v);
      drawBits($('bits'), v);
      state.readOut();
    }

    /* Show the samples from..to, at least 32 of them. */
    function zoom(from, to) {
      const v = state.view, n = v.samples.length, wide = Math.min(n, Math.max(32, Math.round(to - from)));
      v.from = Math.max(0, Math.min(n - wide, Math.round((from + to - wide) / 2)));
      v.to = v.from + wide;
      draw();
    }

    /* Drag across the plot to zoom in. Without a button pressed, the cursor shows the time and the value of the sample below it. */
    function usePointer(canvas, band, cursor) {
      const left = 48, sample = (px) => { const v = state.view; return v.from + (v.to - v.from) * Math.min(1, Math.max(0, (px - left) / (canvas.clientWidth - left - 14))); };
      let start = null, over = null;
      state.readOut = () => {
        const v = state.view;
        cursor.hidden = !v || over === null || start !== null || over < left || over > canvas.clientWidth - 14;
        if (cursor.hidden) return;
        const i = Math.min(v.samples.length - 1, Math.round(sample(over)));
        cursor.style.left = over + 'px';
        cursor.classList.toggle('turned', over > canvas.clientWidth / 2);
        cursor.firstElementChild.textContent = (v.rate ? fixed(i * 1000 / v.rate, 2) + ' ms' : 'sample ' + num(i)) + ', ' + num(v.samples[i]);
      };
      const place = (e) => { const [a, b] = [start, e.offsetX].sort((p, q) => p - q); band.style.left = a + 'px'; band.style.width = b - a + 'px'; band.hidden = b - a < 6; };
      canvas.addEventListener('pointerdown', (e) => { if (state.view && e.button === 0) { start = e.offsetX; canvas.setPointerCapture(e.pointerId); } });
      canvas.addEventListener('pointermove', (e) => { over = e.offsetX; state.readOut(); if (start !== null) place(e); });
      canvas.addEventListener('pointerleave', () => { over = null; state.readOut(); });
      canvas.addEventListener('pointerup', (e) => {
        if (start === null) return;
        place(e);
        if (!band.hidden && state.view) { const [a, b] = [start, e.offsetX].map(sample).sort((p, q) => p - q); zoom(a, b); }
        start = null; band.hidden = true; state.readOut();
      });
      canvas.addEventListener('pointercancel', () => { start = over = null; band.hidden = true; state.readOut(); });
      canvas.addEventListener('dblclick', () => { if (state.view) zoom(0, Infinity); });
    }

    function showRecording(i) {
      const { who1, reply } = demo.recordings[i], d = decodeScope(reply);
      show(d, d.raw, describe(reply, who1, null, d.raw), { recording: i });
    }

    /* ----- port ----- */

    /* The browser asks for the port in a window of its own. filters: the USB devices that it lists. */
    async function openPort(filters) {
      status('Choose the port of your board in the window that the browser opened.');
      const port = await win.navigator.serial.requestPort({ filters }).catch((e) => {
        throw e.name === 'NotFoundError' ? new Error('No port was chosen. Plug the board in with a USB cable that carries data, and try again. If the list stays empty: hold BOOT, tap RESET, release BOOT.') : e;
      });
      const io = new Rom.WebSerialPort(port);
      await io.open().catch((e) => { throw new Error('The port did not open. Close other programs that use it, for example a serial monitor. On Linux, your user also has to be in the group dialout. (' + e.message + ')'); });
      state.io = io;
      io.pump.then(() => { if (state.io === io) action('Port', async () => {}); }); /* the board was unplugged; action() tells it */
      log('Port open');
    }

    function openRpc() {
      const rpc = new LineRpc(state.io, (lines) => {
        log(lines, 'dim');
        if (lines.includes(PROMPT)) { state.waiting = rpc; sync(); }
      });
      return rpc;
    }

    /* Forget the program that ran before. */
    function clearBoard() {
      Object.assign(state, { board: null, who1: null, loaded: null, waiting: null });
      $('who1').replaceChildren();
    }

    /* Close the port. A capture that stays on the screen is no longer live. */
    async function disconnect() {
      await state.stopListening();
      const io = state.io;
      state.io = null;
      clearBoard();
      if (state.view) { state.view.live = false; showLabels(); } else clearPlots('No capture');
      if (io) await io.close();
    }

    async function goLive(rpc, text) {
      showBoard(checkWho1((await rpc.call('whoami')).reply.who1));
      state.board = rpc; state.live = text;
      clearPlots('Press Single to take a snapshot');
      status(text, 'good');
    }

    async function openLoader() {
      await state.stopListening();
      clearBoard();
      clearPlots('Loading');
      status('Starting the loader of the chip');
      return Rom.openLoader(state.io, (t) => log(t));
    }

    const progress = (f) => { $('progress').hidden = false; $('progress').value = f; };

    async function loadRam(loader, image) {
      status('Loading ' + num(image.bytes.length) + ' bytes into RAM');
      const done = await loader.loadRam(image, progress);
      loader.release();
      log(done.bytes + ' bytes in RAM, started at ' + Rom.hex(image.entry));
      state.loaded = image.fileSha256;
    }

    /* ----- Try in RAM, and back ----- */

    /* chip: null if this page does not know it. */
    function otherChip(chip) {
      const build = chip && Object.hasOwn(PINS, chip.key);
      if (build) log('To build it for the ' + chip.name + ': make -C baremetal CHIP=' + (chip.key.slice(5) || chip.key) + ' APP=mcp_rpc TARGET=ram');
      return 'This board has ' + (chip ? 'an ' + chip.name : 'a chip that this page does not know') + '. The scope program is for the ESP32-S3, so nothing was loaded. Use a XIAO ESP32-S3' +
        (build ? ', or build the program for the ' + chip.name + ' and load it under Advanced.' : '.');
    }

    /* Either the scope program answers at the end, or the board runs its own firmware again. */
    async function tryInRam() {
      const image = Rom.parseImage(decodeBase64(builtin.base64));
      if (image.fileSha256 !== builtin.sha256 || image.kind !== 'ram') throw new Error('The built-in program is damaged, so nothing was sent. Get a new copy of this page.');
      if (!state.io) await openPort([USB_JTAG]);
      try {
        const loader = await openLoader();
        if (loader.chip.key !== image.chip.key) throw new Error(otherChip(loader.chip));
        await loadRam(loader, image);
        status('Waiting for the scope program');
        const rpc = openRpc(), end = Date.now() + 10000;
        if (!(await rpc.listen(() => Date.now() > end))) throw new Error('The program was loaded, but it does not answer.' + (state.io.usbJtag ? '' : ' It talks over the USB port inside the chip. If the board has two USB sockets, use the other one.'));
        await goLive(rpc, IN_RAM);
      } catch (e) {
        if (state.io.closed) throw e;
        const text = sentence(e instanceof Rom.UnknownChip ? otherChip(null) : e.message);
        const back = await handBack().then((own) => (own ? RETURNED : STUCK), (e2) => 'The board could not be reset: ' + e2.message);
        throw new Error(e instanceof Rom.RomTimeout ? text : text + ' ' + back); /* a silent board may not have noticed the reset either */
      }
      $('scope-n').value = '4096';
      $('scope-stim').checked = true; /* so there is something to see even if nothing is connected */
      await snapshot();
    }

    /* Reset the board into its own firmware and close the port. False if the board stays in its loader: see restart(). */
    async function handBack() {
      await state.stopListening();
      try { return await state.io.restart(); } finally { await disconnect(); }
    }

    async function giveBack() {
      if (!state.io) await openPort([]);
      status('Resetting the board');
      if (await handBack()) status(RETURNED + ' The port is closed.', 'good'); else status(STUCK, 'warn');
    }

    /* ----- captures from the board ----- */

    /* One capture. The measurement and the transfer can fail separately, and the page says which one it was. */
    async function snapshot() {
      const args = { ch: field('scope-ch'), rate_hz: field('scope-rate'), n: field('scope-n'), stim: $('scope-stim').checked ? 1 : 0 };
      if (args.rate_hz < RATES[0] || args.rate_hz > RATES[1]) throw new Error('The rate has to be from ' + RATES.map((r) => num(r)).join(' to ') + ' samples per second.');
      let answer;
      try { answer = await state.board.call('scope', args, 3000 + 1000 * args.n / args.rate_hz); } catch (e) {
        if (!(e instanceof RpcError)) throw e;
        clearPlots('No signal to show', ['Unknown, because no whole answer arrived', 'warn'], [sentence(e.message), 'bad']);
        throw new Error(e.message + '. Try again. If that does not help, press Try in RAM.');
      }
      const { reply, rtt_ms } = answer;
      if (reply.err === 'scope_fail') {
        const text = whole(reply.valid) ? measured(reply.n, reply) : 'this firmware does not say why';
        clearPlots('The measurement failed. No signal to show.', ['Failed: ' + text, 'bad'], ['Nothing, because the board sends no samples after a failed measurement']);
        throw new Error('The measurement failed: ' + text + '. Try again.');
      }
      if (!reply.ok) {
        const reason = REASONS[reply.err] || 'refused by the chip: ' + reply.err;
        clearPlots('No signal to show', ['Nothing, ' + reason, 'bad'], ['Nothing']);
        throw new Error(reason);
      }
      let d, details;
      try { d = decodeScope(reply); details = checkDetails(describe(reply, state.who1, state.loaded, d.raw), d, d.raw); } catch (e) {
        if (!(e instanceof Ebm1Error)) throw e;
        clearPlots('The samples arrived damaged. No signal to show.', [measured(reply.n, reply)], ['Damaged: ' + e.message, 'bad']);
        throw new Error('The samples arrived damaged: ' + e.message + '. Try again.');
      }
      show(d, d.raw, details, { live: true });
      return rtt_ms;
    }

    /* Snapshot after snapshot. Between two of them the board does not measure. */
    function repeat() {
      if (state.repeating) { state.repeating = false; return; }
      state.loop = action('Repeat', async () => {
        state.repeating = true; sync();
        status('Repeating. Between two snapshots the board does not measure.', 'good');
        try {
          do {
            await snapshot();
            await new Promise((r) => win.requestAnimationFrame(r));
            if ($('stop-odd').checked && state.view.pulses?.odd.length) { status('Stopped, because this snapshot has an unusual pulse.', 'good'); return; }
          } while (state.repeating);
          status('Stopped. This is the last snapshot.', 'good');
        } finally { state.repeating = false; }
      });
    }

    /* ----- board controls ----- */

    const REPORT = {
      whoami: (r) => { showBoard(checkWho1(r.who1)); return 'WHO1 ' + r.who1.chip + ' rev ' + r.who1.rev; },
      temp: (r) => 'sensor code ' + r.tsens_raw + ' (allowed ' + r.safe_min + ' to ' + r.safe_max + ')',
      gpio: (r) => 'GPIO' + r.pin + ' ' + r.mode + ', reads ' + r.readback,
      pwm: (r) => (r.freq_hz ? 'GPIO' + r.pin + ' PWM ' + r.actual_hz + ' Hz, ' + r.duty_pct + ' %, ' + r.edges_2ms + ' edges in 2 ms' : 'GPIO' + r.pin + ' PWM stopped'),
      adc: (r) => 'ADC' + r.ch + ' mean ' + (r.mean_x16 / 16).toFixed(1) + ', range ' + r.min + ' to ' + r.max,
      i2c_scan: (r) => 'I2C ' + r.probed + ' addresses, ' + (r.found_cnt ? 'found ' + r.found.map((a) => Rom.hex(a, 2)).join(', ') : 'no device answered'),
    };
    const ARGS = {
      whoami: () => ({}),
      temp: () => ({}),
      gpio: ({ mode, val }) => ({ pin: field('gpio-pin'), mode, ...(mode === 'out' ? { val: Number(val) } : {}) }),
      pwm: ({ stop }) => ({ pin: field('pwm-pin'), freq_hz: stop ? 0 : field('pwm-hz'), duty_pct: stop ? 0 : field('pwm-duty') }),
      adc: () => ({ ch: field('adc-ch'), n: 64, pull: $('adc-pull').value }),
      i2c_scan: () => ({ sda: field('i2c-sda'), scl: field('i2c-scl'), hz: 400000 }),
    };

    async function control(data) {
      const { reply, rtt_ms } = await state.board.call(data.op, ARGS[data.op](data));
      const time = ', ' + rtt_ms.toFixed(2) + ' ms';
      if (reply.ok) log(REPORT[data.op](reply) + time);
      else log(data.op + ' ' + (reply.pin === undefined ? '' : 'GPIO' + reply.pin + ' ') + (REASONS[reply.err] || 'refused by the chip: ' + reply.err) + time, 'warn');
    }

    /* ----- capture files ----- */

    function save() {
      const { raw, details } = state.view, name = 'scope-gpio' + details.pin + '-' + details.ebm1_sha256.slice(0, 8);
      for (const [file, type, data] of [[name + '.ebm1', 'application/octet-stream', raw], [name + '.json', 'application/json', JSON.stringify(details, null, 2) + '\n']]) {
        const link = doc.createElement('a');
        link.href = win.URL.createObjectURL(new win.Blob([data], { type }));
        link.download = file;
        link.click();
        win.setTimeout(() => win.URL.revokeObjectURL(link.href), 60000);
      }
      status('The browser saves ' + name + '.ebm1 and ' + name + '.json. Keep the two files together.', 'good');
    }

    async function open(files) {
      const notes = files.filter((f) => /\.json$/i.test(f.name)), data = files.filter((f) => !notes.includes(f)), name = (data[0] || notes[0]).name;
      try {
        if (data.length !== 1 || notes.length > 1) throw new Ebm1Error('choose one .ebm1 file, and with it the .json file of the same name');
        if (data[0].size > 262144) throw new Ebm1Error('it is too large for a capture of the scope');
        const raw = new Uint8Array(await data[0].arrayBuffer()), stream = decodeEbm1(raw), { min, max } = stats(stream.samples);
        if (stream.samples.length < 64 || min < 0 || max > 4095) throw new Ebm1Error('it is not a capture of the scope: it has ' + plural(stream.samples.length, 'sample') + ' from ' + num(min) + ' to ' + num(max));
        show(stream, raw, notes.length ? parseDetails(await notes[0].text(), stream, raw) : null, { file: name });
      } catch (e) {
        const why = 'The file ' + name + ' was refused. ' + sentence(e.message);
        clearPlots(why);
        throw new Error(why);
      }
      if (notes.length) status('Opened ' + name + ' with its details.', 'good');
      else status('Opened ' + name + ' without its details. The sample rate is unknown: open the .json file together with it, or enter the rate.', 'warn');
    }

    function enterRate() {
      const text = $('file-rate').value.trim();
      if (!/^\d+(\.\d+)?$/.test(text) || !(Number(text) > 0)) throw new Error('Enter the sample rate as a plain number, for example 50000.');
      state.view.rate = Number(text);
      showRate();
      status('The time and the frequencies now use the rate that you entered.', 'good');
    }

    /* ----- Advanced: a board that already runs a program, and images from a file ----- */

    /* Show what the board prints until something else needs the port. The page goes live if a scope program announces itself. */
    function listen(rpc, text) {
      let stop = false;
      const ended = (async () => {
        try {
          if (await rpc.listen(() => stop)) await goLive(rpc, text);
        } catch (e) {
          state.waiting = null;
          status(sentence(e.message), 'bad');
          log(e.message, 'bad');
        }
        sync();
      })();
      state.stopListening = () => { stop = true; return ended; };
    }

    async function connect() {
      if (state.io) {
        await disconnect();
        status('The port is closed. The program on the board keeps running.');
        return;
      }
      await openPort([]);
      clearPlots('No capture');
      const rpc = openRpc(), live = 'Live. The scope program was already running.';
      try { await rpc.call('ping', {}, 700); } catch (e) {
        if (!(e instanceof RpcError)) throw e; /* on Linux, esptool leaves a port that Chrome takes for a lost device */
        status('Port open. No scope program answers. The log shows what the board prints.');
        listen(rpc, live);
        return;
      }
      await goLive(rpc, live);
    }

    async function startProgram() {
      const rpc = state.waiting;
      state.waiting = null;
      await rpc.start();
      status('Program started. The log shows what it prints.', 'good');
    }

    async function runInRam() {
      const image = state.image;
      if (!state.io) await openPort([]);
      await loadRam(await openLoader(), image);
      started('Started from RAM. Flash was not written.', IN_RAM);
    }

    async function flashNow() {
      const image = state.image, confirmed = state.confirmed;
      state.confirmed = null;
      if (!state.io) await openPort([]);
      const loader = await openLoader();
      status('Writing flash. Do not unplug the board.', 'warn');
      const done = await loader.flash(image, confirmed, progress);
      loader.release();
      log(done.bytes + ' bytes written to flash at ' + Rom.hex(done.offset, 4));
      state.loaded = image.fileSha256;
      await state.io.hardReset();
      started('Flash written and board restarted.', 'Live. The scope program runs from flash.');
    }

    function started(message, live) {
      clearPlots('No capture');
      status(message + ' The log shows what the program prints.', 'good');
      listen(openRpc(), live);
    }

    function closeConfirm() { $('confirm').hidden = true; $('confirm-word').value = ''; $('confirm-yes').disabled = true; }

    function chooseImage(name, bytes) {
      closeConfirm();
      state.image = null;
      const info = $('image-info');
      info.className = '';
      try {
        const im = Rom.parseImage(bytes);
        state.image = im;
        const known = demo.builds[im.fileSha256];
        info.textContent = im.chip.name + ' ' + (im.kind === 'ram' ? 'RAM' : 'flash') + ' image, ' + bytes.length + ' bytes, entry ' + Rom.hex(im.entry) +
          '\nHeader, checksum and SHA-256 are valid' +
          (known ? '\nScope program: ' + known : '\nNot the scope program. If you built it, compare this SHA-256 with the one make printed:') +
          '\n' + im.fileSha256.slice(0, 32) + '\n' + im.fileSha256.slice(32);
      } catch (e) {
        info.textContent = name + ' was refused: ' + e.message;
        info.className = 'bad';
      }
      sync();
    }

    async function readImage(file) {
      if (!file) return;
      if (file.size > 16 * 1048576) { log('File is too large', 'bad'); return; }
      chooseImage(file.name, new Uint8Array(await file.arrayBuffer()));
    }

    /* ----- wiring ----- */

    const press = (id, what, work) => $(id).addEventListener('click', () => action(what, work));
    press('try', 'Try in RAM', tryInRam);
    $('give-back').addEventListener('click', async () => {
      state.repeating = false;
      await state.loop;
      action('Give the board back', giveBack);
    });
    const single = async () => {
      const time = await snapshot();
      status(state.live, 'good');
      log('Snapshot of ' + plural(state.view.samples.length, 'sample') + ' in ' + time.toFixed(0) + ' ms');
    };
    press('single', 'Single', single);
    $('scope-stim').addEventListener('change', () => { if (state.board) action('Single', single); }); /* while it repeats, the next snapshot has it */
    $('repeat').addEventListener('click', repeat);
    for (const b of doc.querySelectorAll('[data-op]')) b.addEventListener('click', () => action(b.textContent, () => control(b.dataset)));

    press('save', 'Save capture', async () => save());
    $('open').addEventListener('click', () => $('open-files').click());
    $('open-files').addEventListener('change', () => {
      const files = [...$('open-files').files];
      $('open-files').value = ''; /* so that the same file can be opened again */
      if (files.length) action('Open capture', () => open(files));
    });
    $('rate-form').addEventListener('submit', (e) => { e.preventDefault(); action('Sample rate', async () => enterRate()); });
    $('replay').append(...demo.recordings.map(({ who1, reply }, i) => new win.Option(Rom.CHIPS[who1.chip].name + (reply.stim ? ', test signal' : ', open pin'), i)));
    $('replay').addEventListener('change', () => action('Recording', async () => {
      showRecording(Number($('replay').value));
      status('A recording from a real ' + Rom.CHIPS[state.view.details.chip].name + '.');
    }));
    $('whole').addEventListener('click', () => zoom(0, Infinity));
    usePointer($('scope'), $('band'), $('cursor'));

    press('connect', 'Connect board', connect);
    press('start', 'Start', startProgram);
    $('file').addEventListener('change', () => readImage($('file').files[0]));
    press('run-ram', 'Run in RAM', runInRam);
    $('flash').addEventListener('click', () => {
      closeConfirm();
      $('confirm-text').textContent = 'This erases ' + Math.ceil(state.image.bytes.length / 4096) * 4 + ' KiB at ' + Rom.hex(state.image.chip.flashOffset, 4) +
        ' and replaces the firmware on the board. Make a full backup first. Type FLASH to continue.';
      $('confirm').hidden = false;
      $('confirm-word').focus();
    });
    $('confirm-word').addEventListener('input', () => { $('confirm-yes').disabled = $('confirm-word').value !== 'FLASH'; });
    $('confirm-no').addEventListener('click', closeConfirm);
    $('confirm').addEventListener('submit', (e) => {
      e.preventDefault();
      if ($('confirm-word').value !== 'FLASH' || !state.image) return;
      state.confirmed = state.image.fileSha256;
      closeConfirm();
      action('Flash', flashNow);
    });

    new win.ResizeObserver(draw).observe($('scope'));
    new win.ResizeObserver(() => { $('log').scrollTop = $('log').scrollHeight; }).observe($('log'));
    $('no-serial').hidden = !!win.navigator.serial;
    $('rate-range').textContent = RATES.map((r) => num(r)).join(' to ') + ' samples per second.';
    choosePins('esp32s3');
    action('Recording', async () => {
      showRecording(0);
      status('No board connected. The plots show a recording from a real ' + Rom.CHIPS[state.view.details.chip].name + '.');
    });
    return { state };
  }

  return {
    Ebm1Error, RpcError, LineRpc, FULL_SCALE, DB_FLOOR,
    crc32c, decodeEbm1, decodeBase64, decodeScope, stats, describe, parseDetails, sampleRate, pulseWidths, checkWho1, parseWho1Line, fft, spectrum, adcBits, startApp,
  };
});
