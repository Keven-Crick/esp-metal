// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Test web/logic_core.js in Node, and web/logic.html in headless Chrome, opened from disk.
//
//   node tests/test_logic_web.mjs            needs Node 22 and Chrome. Set CHROME if it is not /usr/bin/google-chrome
//   node tests/test_logic_web.mjs --embed    copies web/logic_core.js into web/logic.html, after a change to it
//
// No board, compiler or network. The expected values do not come from the code under test: the recorded burst has
// checksums that the chip computed, the firmware printed numbers about that same burst, the bus signals are drawn
// here from the definitions of the protocols with positions counted by hand, and VCD files go through a strict
// reader of their own. Screenshots go to build/web/.
import { spawn } from 'node:child_process';
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { OUT, ROOT } from './images.mjs';

const CORE = join(ROOT, 'web/logic_core.js'), PAGE = join(ROOT, 'web/logic.html');
const source = readFileSync(CORE, 'utf8'), html = readFileSync(PAGE, 'utf8'), EMBEDDED = /(<script id="core">\n)([^]*?)(<\/script>)/;
if (process.argv[2] === '--embed') {
  writeFileSync(PAGE, html.replace(EMBEDDED, (_, start, old, end) => start + source + end));
  process.exit();
}
const Core = createRequire(import.meta.url)(CORE);
const burst = new Uint8Array(Buffer.from(/<script id="burst" type="text\/plain">([^]*?)<\/script>/.exec(html)[1], 'base64'));

let checks = 0, failures = 0;
function ok(value, what) { checks++; if (value !== true) { failures++; console.log('  FAIL ' + what); } }
function same(got, want, what) { const [a, b] = [got, want].map((v) => JSON.stringify(v)); ok(a === b, what + ': got ' + a + ', want ' + b); }
function rejects(work, pattern, what) {
  let error = null;
  try { work(); } catch (e) { error = e; }
  ok(error instanceof Core.LogicError && pattern.test(error.message), what + ': expected ' + pattern + ', got ' + error);
}
async function section(name, work) {
  const start = checks, before = failures;
  try { await work(); } catch (e) { failures++; console.log('  FAIL ' + name + ' stopped: ' + e.stack); }
  console.log((failures === before ? 'ok   ' : 'FAIL ') + name + ' (' + (checks - start) + ' checks)');
}

/* Deterministic pseudo random numbers. */
let seed = 20261231;
const random = (n) => { seed ^= seed << 13; seed ^= seed >>> 17; seed ^= seed << 5; return (seed >>> 0) % n; };
const randomBytes = (n) => Uint8Array.from({ length: n }, () => random(256));
const equal = (a, b) => Buffer.compare(Buffer.from(a), Buffer.from(b)) === 0;

/* A capture drawn in steps: hold(n, level of CH0, level of CH1, ...). */
function pen() {
  const out = [];
  return { out, hold(n, ...levels) { const v = levels.reduce((s, level, ch) => s | level << ch, 0); for (; n > 0; n--) out.push(v); } };
}

/* ------------------------------------------------------------------ */

await section('EBM1: the burst recorded from an ESP32-S3', () => {
  same(Core.crc32c(Buffer.from('123456789')), 0xe3069283, 'published check value of CRC-32C');
  same(createHash('sha256').update(burst).digest('hex'), 'dcd9802e06cb36bff4d95a8982e397ae6a3cf3929a2c53d02412aa93b734734f', 'the page has the recorded bytes');
  const { samples, frames, bytes } = Core.decodeEbm1(burst);
  same([samples.length, frames.length, bytes], [32768, 16, 33269], 'size');
  ok(frames.every((f, i) => f.start === i * 2048 && f.length === 2048), 'position of the frames');
  ok(equal(Core.encodeEbm1(samples), burst), 'the encoder makes the same bytes as the firmware');
});

await section('EBM1: damaged and incomplete streams give nothing', () => {
  const samples = randomBytes(150), good = Core.encodeEbm1(samples, 64);
  ok(equal(Core.decodeEbm1(good).samples, samples), 'control: the undamaged stream is read');
  for (let bit = 0; bit < good.length * 8; bit++) { const b = good.slice(); b[bit >> 3] ^= 1 << (bit & 7); rejects(() => Core.decodeEbm1(b), /./, 'bit ' + bit + ' flipped'); }
  for (let n = 0; n < good.length; n++) rejects(() => Core.decodeEbm1(good.subarray(0, n)), /empty|cut off|close frame is missing/, 'cut to ' + n + ' bytes');

  /* These have right checksums, so only the counting can find them. */
  const [a, b, c, close] = [good.slice(0, 92), good.slice(92, 184), good.slice(184, 234), good.slice(234)];
  const change = (frame, at, value) => { const f = frame.slice(); f[at] = value; new DataView(f.buffer).setUint32(24, Core.crc32c(f.subarray(0, 24), f.subarray(28)), true); return f; };
  const cases = [
    ['frame lost', /frame 1 is missing: number 2/, [a, c, close]],
    ['frame repeated', /frame 1 is missing: number 0/, [a, a, b, c, close]],
    ['frame renumbered', /frame 1 is missing: number 7/, [a, change(b, 8, 7), c, close]],
    ['frames dropped by the chip', /dropped 3 frames/, [a, b, c, change(close, 28 + 16, 3)]],
    ['wrong number of frames', /totals/, [a, b, c, change(close, 28 + 8, 4)]],
    ['wrong number of samples', /totals/, [a, b, c, change(close, 28, 74)]],
    ['wrong number of the close frame', /totals/, [a, b, c, change(close, 8, 4)]],
    ['not finished by the chip', /did not finish/, [a, b, c, change(close, 28 + 24, 0)]],
    ['no close frame', /close frame is missing/, [a, b, c]],
    ['close frame only', /no data/, [change(change(change(close, 8, 0), 28, 0), 28 + 8, 0)]],
    ['bytes after the end', /53 bytes follow/, [a, b, c, close, close]],
    ['another version', /version/, [change(a, 4, 2), b, c, close]],
    ['reserved byte', /version/, [change(a, 7, 1), b, c, close]],
    ['compressed samples', /raw samples/, [change(a, 6, 1), b, c, close]],
    ['two-lane samples', /raw samples/, [change(a, 5, 4), b, c, close]],
    ['count that does not fit the length', /wrong length/, [change(a, 16, 31), b, c, close]],
  ];
  for (const [what, pattern, parts] of cases) rejects(() => Core.decodeEbm1(Buffer.concat(parts)), pattern, what);
});

await section('pulses: what the firmware printed about this burst', () => {
  const { samples, frames } = Core.decodeEbm1(burst), check = Core.checkEdma40(samples, { frames, seam: 16384 });
  /* CELL tag=C5_HYB16K_B32_1M tr=0 ... grd=0 ... err=0 ... sw0=20 sw1=10 sw2=40 sw3=80 */
  same([check.guardBad, check.wrong, check.seam], [0, 0, [20, 10, 40, 80]], 'guard bits, wrong pulses, pulses across the seam');
  same(check.channels.map((c) => [c.first, c.edges.length, c.min, c.median, c.max]),
    [[1, 1639, 20, 20, 20], [1, 3277, 10, 10, 10], [0, 820, 40, 40, 40], [0, 410, 80, 80, 80], ...[0, 0, 1, 0].map((first) => [first, 0, null, null, null])], 'four timers and four fixed levels');
  /* SEAM_NEG tag=C5_HYB16K_B32_1M sbad=4 sw0=19 sw1=9 sw2=39 sw3=79: the same burst without the last sample before the seam. */
  const short = Uint8Array.from([...samples.subarray(0, 16383), ...samples.subarray(16384)]);
  const lost = Core.checkEdma40(short, { frames: [{ start: 0 }, { start: 16383 }], seam: 16383 });
  same([lost.wrong, lost.seam, lost.channels.flatMap((c) => c.glitches.map((g) => g.boundary))], [4, [19, 9, 39, 79], Array(4).fill(16383)], 'one sample lost at the seam');
  const guard = samples.slice();
  guard[0] = 0x80;
  same(Core.checkEdma40(guard, { frames }).guardBad, 1, 'wrong guard bits in the first sample');
  same(Core.checkEdma40(randomBytes(4096)), null, 'another signal is not judged');
});

await section('glitches', () => {
  const clock = (n, half) => Uint8Array.from({ length: n }, (_, i) => Math.floor(i / half) & 1);
  const found = (samples, options) => Core.measure(samples, options)[0].glitches.map((g) => [g.start, g.width, g.level, g.usual, g.boundary]);

  /* A spike of two samples, the last one of an EBM1 frame and the first one of the next. */
  const spiked = clock(640, 10);
  spiked[127] = spiked[128] = 1;
  const { samples, frames } = Core.decodeEbm1(Core.encodeEbm1(spiked, 64));
  same(found(samples, { frames }), [[120, 7, 0, 10, null], [127, 2, 1, 10, 128], [129, 1, 0, 10, null]], 'spike across a frame boundary');
  ok(frames.every((f) => { const [c] = Core.measure(samples.subarray(f.start, f.start + f.length)); return Array.from(c.edges).every((e, k) => c.edges[k + 1] - e !== 2); }), 'control: no single frame shows it');
  same(found(clock(640, 10), { frames }), [], 'clean clock');

  /* A lost sample is within the tolerance, unless the right width is known. */
  const short = Uint8Array.from([...clock(640, 10)].toSpliced(128, 1));
  same([found(short, { frames }), found(short, { frames, expected: [10] })], [[], [[120, 9, 0, 10, 128]]], 'one sample lost at a frame boundary');
  same(found(clock(20000, 13.02)), [], 'clock that is not in step with the samples');

  const stretched = Uint8Array.from([...clock(3000, 10)].toSpliced(1005, 0, ...Array(6).fill(0)));
  same(found(stretched), [[1000, 16, 0, 10, null]], 'stretched pulse of a clock');
  same(found(Uint8Array.from([...clock(2000, 10), ...Array(500).fill(1), ...stretched])), [], 'the same on a clock that also rests');

  const text = uartSignal([...'Hello, logic analyzer'].map((c) => c.charCodeAt(0)), 347.2);
  same(found(text), [], 'serial text');
  text.fill(1 - text[9200], 9200, 9204);
  same(found(text).map((g) => g.slice(0, 2)), [[9200, 4]], 'spike in serial text');
  same(found(clock(75, 10).fill(1, 33, 34)), [], 'too few pulses to tell');
});

/* CPOL is the level of the clock at rest. CPHA 0: data comes half a period before the clock leaves that level.
 * CPHA 1: data comes with that edge. CH0 CLK, CH1 MOSI, CH2 MISO, CH3 CS. */
function spiSignal(messages, { mode, half, lsbFirst }) {
  const { out, hold } = pen(), rest = mode >> 1, halves = mode & 1 ? [1 - rest, rest] : [rest, 1 - rest];
  hold(9, rest, 0, 0, 1);
  for (const bytes of messages) {
    hold(half, rest, 1, 0, 0);
    for (const [mosi, miso] of bytes) {
      for (let k = 0; k < 8; k++) for (const clk of halves) hold(half, clk, mosi >> (lsbFirst ? k : 7 - k) & 1, miso >> (lsbFirst ? k : 7 - k) & 1, 0);
    }
    hold(half, rest, 0, 1, 0);
    hold(9 + half, rest, 0, 0, 1);
  }
  return Uint8Array.from(out);
}

await section('SPI', () => {
  const pins = { clk: 0, mosi: 1, miso: 2, cs: 3 };
  const lines = (...texts) => Uint8Array.from({ length: texts[0].length }, (_, i) => texts.reduce((v, t, ch) => v | t[i] << ch, 0));
  const drawn = lines(
    '00001010101010101010000',
    '00011001100001100110000',
    '00000001111111100000000',
    '11000000000000000000011');
  same(Core.decodeSpi(drawn, pins), [{ start: 2, end: 21, bytes: [{ start: 4, end: 19, mosi: 0xa5, miso: 0x3c, at: [4, 6, 8, 10, 12, 14, 16, 18] }], extraBits: 0, complete: true }], 'mode 0, drawn by hand');

  const values = (messages) => messages.map((m) => m.bytes.map((b) => [b.mosi, b.miso]));
  for (let round = 0; round < 64; round++) {
    const mode = round & 3, lsbFirst = (round & 4) > 0, half = 1 + random(9), name = 'mode ' + mode + (lsbFirst ? ', LSB first' : ', MSB first') + ', ' + 2 * half + ' samples per bit';
    const sent = Array.from({ length: 1 + random(4) }, () => Array.from({ length: 1 + random(5) }, () => [random(256), random(256)])), signal = spiSignal(sent, { mode, half, lsbFirst });
    const got = Core.decodeSpi(signal, { ...pins, mode, lsbFirst });
    same(values(got), sent, name);
    let at = 9;
    same(got.map((m) => [m.start, m.end, m.bytes[0].start]), sent.map((bytes) => { const start = at; at += half * (2 + 16 * bytes.length) + 9 + half; return [start, at - 9 - half, start + half * (mode & 1 ? 1 : 2)]; }), name + ', positions');
    if (!round) for (const other of [1, 2]) ok(JSON.stringify(values(Core.decodeSpi(signal, { ...pins, mode: other }))) !== JSON.stringify(sent), 'control: mode ' + other + ' reads a mode 0 signal differently');
  }

  const signal = spiSignal([[[0x12, 0x34], [0x56, 0x78]]], { mode: 0, half: 4, lsbFirst: false }), parts = (messages) => messages.map((m) => [values([m])[0], m.extraBits, m.complete]);
  same(parts(Core.decodeSpi(signal.subarray(0, 9 + 4 + 8 * 11), pins)), [[[[0x12, 0x34]], 3, false]], 'capture that ends after 11 bits');
  same(parts(Core.decodeSpi(signal.subarray(12), pins)), [[[[0x12, 0x34], [0x56, 0x78]], 0, false]], 'capture that begins after CS fell');
  same(parts(Core.decodeSpi(signal, { clk: 0, mosi: 1 })), [[[[0x12, null], [0x56, null]], 0, true]], 'one data line, without CS');
  same(Core.decodeSpi(new Uint8Array(100).fill(8), pins), [], 'silent bus');
  rejects(() => Core.decodeSpi(signal, { clk: 0, mosi: 0 }), /different channel/, 'one channel twice');
  rejects(() => Core.decodeSpi(signal, { clk: 8 }), /channel for CLK/, 'no such channel');
  rejects(() => Core.decodeSpi(signal, { clk: 0, mode: 4 }), /modes 0 to 3/, 'no such mode');
});

/* q is a quarter of a bit. SDA moves in the middle of the low half of SCL, and only START and STOP move it while
 * SCL is high. A step is one of those names, a string of single bits, or [byte, acknowledged]. CH0 SDA, CH1 SCL. */
function i2cSignal(steps, q) {
  const { out, hold } = pen();
  let sda = 1;
  const bit = (v) => { hold(q, sda, 0); sda = v; hold(q, sda, 0); hold(2 * q, sda, 1); };
  const condition = (v, n) => { sda = v; hold(n, sda, 1); };
  hold(40 * q, 1, 1);
  for (const step of steps) {
    if (step === 'STOP') { bit(0); condition(1, 40 * q); } else if (step === 'REP-START') { bit(1); condition(0, 2 * q); } else if (step === 'START') condition(0, 2 * q);
    else for (const b of typeof step === 'string' ? step : step[0].toString(2).padStart(8, '0') + (step[1] ? '0' : '1')) bit(Number(b));
  }
  return Uint8Array.from(out);
}

await section('I2C', () => {
  const pins = { sda: 0, scl: 1 }, bytes = (m) => m.bytes.map((b) => [b.value, b.ack]);
  const drawn = i2cSignal(['START', [0xa0, true], [0x07, true], 'REP-START', [0xa1, true], [0xe1, false], 'STOP'], 1);
  same(Core.decodeI2c(drawn, pins).map((m) => [m.start, m.end, m.repeated, m.address, m.read, m.ended, m.complete, m.extraBits, m.bytes.map((b) => [b.value, b.ack, b.start, b.end, b.ackStart, b.ackEnd])]), [
    [40, 118, false, 0x50, false, 'REP-START', true, 0, [[0xa0, true, 44, 74, 76, 78], [0x07, true, 80, 110, 112, 114]]],
    [118, 196, true, 0x50, true, 'STOP', true, 0, [[0xa1, true, 122, 152, 154, 156], [0xe1, false, 158, 188, 190, 192]]],
  ], 'START, address, ACK, data, REP-START, NACK and STOP, positions counted by hand');
  same(Core.decodeI2c(drawn, pins)[1].bytes[1].at, [158, 162, 166, 170, 174, 178, 182, 186], 'where the bits are read');

  for (let round = 0; round < 40; round++) {
    const messages = Array.from({ length: 1 + random(5) }, () => ({ repeated: false, bytes: Array.from({ length: 1 + random(5) }, () => [random(256), random(3) > 0]) }));
    messages.forEach((m, i) => { m.repeated = i > 0 && random(2) > 0; });
    const steps = messages.flatMap((m, i) => [m.repeated ? 'REP-START' : 'START', ...m.bytes, ...(messages[i + 1]?.repeated ? [] : ['STOP'])]), q = 2 + random(20), signal = i2cSignal(steps, q);
    const want = messages.map((m, i) => [m.repeated, m.bytes[0][0] >> 1, (m.bytes[0][0] & 1) === 1, messages[i + 1]?.repeated ? 'REP-START' : 'STOP', m.bytes]);
    const read = () => Core.decodeI2c(signal, pins).map((m) => [m.repeated, m.address, m.read, m.ended, bytes(m)]);
    same(read(), want, 'round ' + round + ', ' + 4 * q + ' samples per bit');
    for (let i = 1; i < signal.length - 1; i++) if (!(signal[i - 1] & 2 || signal[i] & 2 || signal[i + 1] & 2) && !random(9)) signal[i] ^= 1;
    same(read(), want, 'round ' + round + ' with spikes on SDA while SCL is low');
  }

  const [aborted] = Core.decodeI2c(i2cSignal(['START', '101', 'STOP'], 3), pins);
  same([aborted.address, bytes(aborted), aborted.extraBits, aborted.ended], [null, [], 3, 'STOP'], 'STOP after three bits');
  const cut = Core.decodeI2c(drawn.subarray(0, 130), pins).at(-1);
  same([cut.start, cut.end, bytes(cut), cut.extraBits, cut.ended, cut.complete], [118, 130, [], 2, null, false], 'capture that ends inside a byte');
  same(Core.decodeI2c(new Uint8Array(100).fill(3), pins), [], 'silent bus');
  rejects(() => Core.decodeI2c(drawn, { sda: 1, scl: 1 }), /different channel/, 'one channel twice');
});

/* One level per bit time, after ten idle ones. An item is a byte, or a string of single bits. */
function uartSignal(items, samplesPerBit) {
  const bits = [...'1111111111', ...items.flatMap((v) => (typeof v === 'string' ? [...v] : [0, ...Array.from({ length: 8 }, (_, k) => v >> k & 1), 1])), ...'11'];
  return Uint8Array.from({ length: Math.floor(bits.length * samplesPerBit) }, (_, i) => Number(bits[Math.floor(i / samplesPerBit)]));
}

await section('UART', () => {
  const rate = 40e6, baud = 115200, bit = rate / baud, IDLE = '1111111111', codes = (text) => [...text].map((c) => c.charCodeAt(0));
  const read = (samples, options = {}) => Core.decodeUart(samples, { rx: 0, baud, rate, ...options }), brief = (messages) => messages.map((m) => m.bytes.map((b) => [b.value, b.error, b.sure]));
  const good = (values) => values.map((v) => [v, null, true]);

  const [text, ...more] = read(uartSignal(codes('ESP32'), bit));
  same([brief([text]), more, text.start, text.end, text.bytes.map((b) => b.start)], [[good([0x45, 0x53, 0x50, 0x33, 0x32])], [], 3473, 20834, [3473, 6945, 10417, 13889, 17362]], 'ESP32 at 115,200 baud');
  ok(text.bytes.every((b, n) => b.at.length === 10 && b.at.every((s, k) => Math.abs(s - (10 + 10 * n + k + 0.5) * bit) <= 1)), 'every bit is read in its middle');

  for (const speed of [9600, 921600, 3e6, 10e6]) { const sent = [...randomBytes(40)]; same(brief(read(uartSignal(sent, rate / speed), { baud: speed })), [good(sent)], speed + ' baud'); }
  for (const error of [-0.03, 0.03]) { const sent = [...randomBytes(40)]; same(brief(read(uartSignal(sent, bit * (1 + error)))), [good(sent)], 'sender off by ' + error * 100 + ' %'); }

  const framing = '0' + '10000010' + '0';
  same(brief(read(uartSignal([0x55, framing, IDLE, 0x42], bit))), [[[0x55, null, true], [0x41, 'framing', true]], [[0x42, null, true]]], 'low stop bit, then a good character');
  same(brief(read(uartSignal([framing, '1', 0x42], bit))), [[[0x41, 'framing', true], [0x42, null, false]]], 'after an error the next start bit is not certain');
  same(brief(read(uartSignal(['0'.repeat(15), IDLE, 0x42], bit))), [[[0, 'break', true]], [[0x42, null, true]]], 'break');
  same(read(uartSignal([0x41, 0x42, IDLE, 0x43], bit)).map((m) => m.bytes.length), [2, 1], 'a pause ends a message');

  const spiked = uartSignal(codes('ESP32'), bit);
  for (const at of [500, 3300, 4400, 9100]) for (let i = at; i < at + 4; i++) spiked[i] ^= 1;
  same(brief(read(spiked)), [good([0x45, 0x53, 0x50, 0x33, 0x32])], 'spikes away from the middle of a bit');

  /* From the middle of the first byte on, data bits pass for start bits until the line has been idle. */
  same(brief(read(uartSignal([0xa5, 0x5a, IDLE, 0x43], bit).subarray(Math.round(13.5 * bit)))), [[[0x9a, 'framing', false], [0xfd, null, false], [0x43, null, true]]], 'capture that begins inside a character');
  const cut = read(uartSignal([0x41, 0x42], bit).subarray(0, Math.round(25 * bit)))[0];
  same([brief([cut]), cut.extraBits, cut.complete], [[good([0x41])], 5, false], 'capture that ends inside a character');
  rejects(() => read(spiked, { baud: 20e6 }), /at most a third/, 'too fast for the sample rate');
  rejects(() => read(spiked, { baud: 0 }), /baud rate/, 'no baud rate');
});

/* A strict reader for the part of IEEE 1364 that a logic capture needs. It throws at anything else, at a time that
 * does not increase and at a value change that changes nothing. */
function readVcd(text) {
  const words = text.split(/\s+/).filter(Boolean), need = (value, what) => { if (!value) throw new Error('not VCD: ' + what); };
  const body = () => { const out = []; for (let w; (w = words.shift()) !== '$end'; out.push(w)) need(w !== undefined, 'a section without $end'); return out; };
  const names = new Map(), level = new Map(), changes = [];
  let scale = null, scopes = 0, time = null, w;
  while ((w = words.shift()) !== '$enddefinitions') {
    need(['$date', '$version', '$comment', '$timescale', '$scope', '$upscope', '$var'].includes(w), w);
    const b = body();
    if (w === '$timescale') { const m = /^(1|10|100)(s|ms|us|ns|ps|fs)$/.exec(b.join('')); need(m && !scale, 'timescale ' + b.join(' ')); scale = m.slice(1); }
    if (w === '$scope') { need(b.length === 2 && b[0] === 'module', 'scope'); scopes++; }
    if (w === '$upscope') need(!b.length && scopes-- > 0, 'upscope');
    if (w === '$var') { need(b.length === 4 && b[0] === 'wire' && b[1] === '1' && /^[!-~]+$/.test(b[2]) && /^[A-Za-z_]\w*$/.test(b[3]) && scopes === 1 && !names.has(b[2]), 'var ' + b.join(' ')); names.set(b[2], b[3]); }
  }
  need(!body().length && scopes === 0 && scale, 'header');
  need(words.shift() === '#0' && words.shift() === '$dumpvars', 'no initial values');
  const set = (v) => { need(/^[01]/.test(v) && names.has(v.slice(1)) && level.get(v.slice(1)) !== v[0], 'value change ' + v); level.set(v.slice(1), v[0]); };
  body().forEach(set);
  need(level.size === names.size, 'an initial value is missing');
  const first = names.size && [...names.keys()].map((id) => level.get(id)).join('');
  time = 0;
  for (const v of words) {
    if (v[0] !== '#') { set(v); changes.push([time, names.get(v.slice(1)), Number(v[0])]); continue; }
    need(/^#\d+$/.test(v) && Number(v.slice(1)) > time, 'time ' + v);
    time = Number(v.slice(1));
  }
  const seconds = scale[0] * { s: 1, ms: 1e-3, us: 1e-6, ns: 1e-9, ps: 1e-12, fs: 1e-15 }[scale[1]];
  return { scale: scale.join(' '), seconds, names: [...names.values()], first, changes, end: time };
}
/* The capture again, from what the reader found. */
function samplesOf({ names, first, seconds, changes, end }, rate) {
  const position = (t) => Math.round(t * seconds * rate), samples = new Uint8Array(position(end));
  let v = parseInt([...first].reverse().join(''), 2), at = 0;
  for (const [t, name, value] of changes) { samples.fill(v, at, at = position(t)); const bit = 1 << names.indexOf(name); v = value ? v | bit : v & ~bit; }
  return samples.fill(v, at);
}

await section('VCD', () => {
  const recorded = Core.decodeEbm1(burst).samples, transitions = (samples) => Core.measure(samples).reduce((n, c) => n + c.edges.length, 0);
  for (const [name, samples] of [['burst', recorded], ['noise', randomBytes(5000)], ['nothing changes', new Uint8Array(64).fill(0x5a)]]) {
    for (const [rate, scale, perSample] of [[40e6, '1 ns', 25], [10e6, '100 ns', 1], [80e6, '100 ps', 125], [1, '1 s', 1], [24e6, '100 ps', 1e4 / 24]]) {
      const vcd = readVcd(Core.toVcd(samples, { rate })), what = name + ' at ' + rate + ' Hz';
      same([vcd.scale, vcd.end, vcd.names], [scale, Math.round(samples.length * perSample), ['CH0', 'CH1', 'CH2', 'CH3', 'CH4', 'CH5', 'CH6', 'CH7']], what + ', header and end');
      same(vcd.changes.length, transitions(samples), what + ', number of transitions');
      ok(equal(samplesOf(vcd, rate), samples), what + ', every sample comes back');
    }
  }
  same(Core.toVcd(Uint8Array.of(1, 1, 3, 2), { rate: 40e6, date: 'today', comment: 'a $end b \u2014 c' }), ['$date today $end', '$version logic_core.js $end', '$comment a -end b - c $end', '$timescale 1 ns $end', '$scope module logic $end',
    '$var wire 1 ! CH0 $end', '$var wire 1 " CH1 $end', '$var wire 1 # CH2 $end', '$var wire 1 $ CH3 $end', '$var wire 1 % CH4 $end', '$var wire 1 & CH5 $end', "$var wire 1 ' CH6 $end", '$var wire 1 ( CH7 $end',
    '$upscope $end', '$enddefinitions $end', '#0', '$dumpvars', '1!', '0"', '0#', '0$', '0%', '0&', "0'", '0(', '$end', '#50', '1"', '#75', '0!', '#100', ''].join('\n'), 'a whole file');
  for (const rate of [0, -1, 1.5, NaN]) rejects(() => Core.toVcd(recorded, { rate }), /sample rate/, 'rate ' + rate);
});

/* ---------- Chrome, driven over the DevTools protocol without npm packages ---------- */

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(work, what, seconds = 10) {
  for (const end = Date.now() + seconds * 1000; Date.now() < end; await sleep(20)) { const value = await work(); if (value) return value; }
  throw new Error('never happened: ' + what);
}

/* Runs work(page) on a page opened from disk, in a profile of its own. Chrome leads a process group, so that its
 * helpers end with it and nothing writes to the profile while it is removed. */
async function withPage(url, work) {
  const profile = mkdtempSync(join(tmpdir(), 'logic_chrome_'));
  const chrome = spawn(process.env.CHROME || '/usr/bin/google-chrome', ['--headless=new', '--disable-gpu', '--no-first-run', '--hide-scrollbars', '--remote-debugging-port=0', '--user-data-dir=' + profile, 'about:blank'],
    { detached: true, stdio: ['ignore', 'ignore', 'pipe'] });
  const signal = (s) => { try { process.kill(-chrome.pid, s); return true; } catch { return false; } };
  const stop = async () => { signal('SIGKILL'); await until(() => !signal(0), 'end of Chrome'); rmSync(profile, { recursive: true, force: true }); };
  for (const s of ['SIGINT', 'SIGTERM']) process.once(s, () => stop().finally(() => process.exit(1)));
  try {
    let log = '';
    chrome.on('error', (e) => { log += e; });
    chrome.stderr.on('data', (d) => { log += d; });
    const [, address] = await until(() => /DevTools listening on (ws:\S+)/.exec(log), 'start of Chrome', 20).catch((e) => { throw new Error(e.message + '\n' + log); });
    const socket = new WebSocket(address), waiting = new Map(), problems = [], requests = [];
    await new Promise((done, fail) => { socket.onopen = done; socket.onerror = fail; });
    let id = 0;
    const send = (method, params = {}, sessionId) => new Promise((done, fail) => { waiting.set(++id, { done, fail }); socket.send(JSON.stringify({ id, method, params, sessionId })); });
    socket.onmessage = ({ data }) => {
      const { id: reply, error, result, method, params } = JSON.parse(data);
      if (reply) { const { done, fail } = waiting.get(reply); waiting.delete(reply); if (error) fail(new Error(error.message)); else done(result); }
      if (method === 'Runtime.exceptionThrown') problems.push(params.exceptionDetails.exception?.description || params.exceptionDetails.text);
      if (method === 'Runtime.consoleAPICalled') problems.push('console.' + params.type + ' ' + params.args.map((a) => a.value ?? a.description).join(' '));
      if (method === 'Log.entryAdded') problems.push(params.entry.level + ' ' + params.entry.text);
      if (method === 'Network.requestWillBeSent') requests.push(params.request.url);
    };
    console.log('     ' + (await send('Browser.getVersion')).product);
    await send('Browser.setDownloadBehavior', { behavior: 'allow', downloadPath: join(profile, 'downloads') });
    const { targetId } = await send('Target.createTarget', { url: 'about:blank' }), { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true });
    const call = (method, params) => send(method, params, sessionId);
    for (const domain of ['Page', 'Runtime', 'Log', 'Network', 'DOM']) await call(domain + '.enable');
    await call('Emulation.setDeviceMetricsOverride', { width: 1440, height: 900, deviceScaleFactor: 1, mobile: false });
    await call('Page.navigate', { url });
    const evaluate = async (expression) => {
      const { result, exceptionDetails: e } = await call('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true });
      if (e) throw new Error(e.exception?.description || e.text);
      return result.value;
    };
    await until(() => evaluate('document.readyState === "complete" && !!globalThis.logicApp'), 'the page is ready');
    const mouse = (type, x, y, more = {}) => call('Input.dispatchMouseEvent', { type, x, y, button: type === 'mouseMoved' && !more.buttons ? 'none' : 'left', clickCount: 1, ...more });
    await work({
      profile, evaluate, mouse, problems, requests,
      text: (selector) => evaluate(`document.querySelector('${selector}').innerText`),
      press: (selector, n = 0) => evaluate(`document.querySelectorAll('${selector}')[${n}].click()`),
      /* As if it had been picked in the file dialog. */
      async choose(name, bytes) {
        writeFileSync(join(profile, name), bytes);
        const { result } = await call('Runtime.evaluate', { expression: `document.getElementById('file')` });
        await evaluate(`document.getElementById('problem').textContent = '', logicApp.state.title = ''`);
        await call('DOM.setFileInputFiles', { files: [join(profile, name)], objectId: result.objectId });
        await until(() => evaluate(`document.getElementById('problem').textContent || logicApp.state.title`), name + ' is opened or refused');
      },
      async shot(name) { mkdirSync(OUT, { recursive: true }); writeFileSync(join(OUT, name), Buffer.from((await call('Page.captureScreenshot', { format: 'png' })).data, 'base64')); },
    });
  } finally { await stop(); }
  ok(!existsSync(profile) && !signal(0), 'Chrome has ended and its profile is gone');
}

/* Reads the traces back from the pixels: in the column at the middle of each sample, is the colour of the channel
 * in the upper or in the lower half of its row? Leaves out samples next to an edge, and columns that a cursor, the
 * seam or the dot of a bit covers. */
const READ_TRACES = `new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(() => {
  const { state, view, xOf } = logicApp, canvas = document.getElementById('diagram'), { width, height } = canvas, copy = new OffscreenCanvas(width, height).getContext('2d', { willReadFrequently: true });
  copy.drawImage(canvas, 0, 0);
  const { data } = copy.getImageData(0, 0, width, height);
  const colors = [...document.querySelectorAll('#channels tbody tr')].map((tr) => getComputedStyle(tr.querySelector('span')).color.match(/\\d+/g).map(Number));
  const covered = new Set([...state.cursors, state.seam, ...state.reads.flatMap((r) => r.bytes.flatMap((b) => b.at))].flatMap((s) => [-3, -2, -1, 0, 1, 2, 3].map((d) => Math.round(xOf(s)) + d)));
  let right = 0, wrong = 0;
  for (const row of state.rows.filter((r) => r.trace)) for (let s = Math.ceil(view.from) + 2; s < view.from + view.span - 2; s++) {
    const bit = (i) => state.samples[i] >> row.channel & 1, x = Math.round(xOf(s + 0.5));
    if (bit(s - 2) !== bit(s) || bit(s - 1) !== bit(s) || bit(s + 1) !== bit(s) || covered.has(x)) continue;
    const half = [0, 0];
    for (let y = Math.ceil(row.y); y < row.y + row.h; y++) { const p = (y * width + x) * 4; if (colors[row.channel].every((v, k) => Math.abs(data[p + k] - v) < 20)) half[y < row.y + row.h / 2 ? 1 : 0]++; }
    if (half[bit(s)] > 0 && half[1 - bit(s)] === 0) right++; else wrong++;
  }
  done([right, wrong]);
})))`;

await section('the page', async () => {
  ok(EMBEDDED.exec(html)[2] === source, 'logic.html has the current logic_core.js. If not: node tests/test_logic_web.mjs --embed');
  const url = pathToFileURL(PAGE).href;
  await withPage(url, async ({ profile, evaluate, mouse, problems, requests, text, press, choose, shot }) => {
    const rows = async (table) => (await evaluate(`[...document.querySelectorAll('#${table} tbody tr')].map((tr) => [...tr.cells].map((td) => td.innerText.trim().replace(/\\s+/g, ' ')).join(' | '))`));
    const frame = () => evaluate('new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(() => r(true))))');
    const traces = async (least, what) => { const [right, wrong] = await evaluate(READ_TRACES); ok(right >= least && wrong === 0, what + ': ' + right + ' samples drawn right, ' + wrong + ' wrong'); };

    same(await rows('messages'), [
      '10 µs | SPI | MOSI 9F 00 00 00 MISO FF EF 40 17', '17.5 µs | I2C | START 76 write ACK D0 ACK', '57.5 µs | SPI | MOSI 05 00 MISO FF 00', '66.25 µs | I2C | REP-START 76 read ACK 60 NACK STOP',
      '107.5 µs | SPI | MOSI 03 01 00 00 00 00 00 00 MISO FF FF FF FF E9 03 02 3F', '142.5 µs | I2C | START 3C write NACK STOP'], 'SPI and I2C are decoded at once');
    same([await text('#origin'), await rows('glitches')], ['SYNTHETIC SIGNALS, NOT A RECORDING', ['None']], 'SPI + I2C');
    await evaluate('logicApp.look(380, 640)');
    await traces(3000, 'SPI + I2C');
    await shot('logic-spi-i2c.png');

    await press('#examples button', 2);
    same([await rows('messages'), await rows('glitches')], [['150 µs | UART | "ESP32" 45 53 50 33 32'],
      ['242.5 µs | CH1 | 8 µs | 5 µs', '343.575 µs | CH0 | 100 ns | 8.675 µs', '409.575 µs | CH2 | 50 ns frame edge | 2 µs']], 'UART + glitches');
    await shot('logic-uart-glitches.png');
    const readout = async () => { await frame(); return [await evaluate('logicApp.state.cursors'), await text('#dt'), await text('#f')]; };
    await press('#next');
    same(await readout(), [[13743, 13747], '100 ns', '10 MHz'], 'jump from the long pulse to the spike in the text');
    await press('#next');
    same(await readout(), [[16383, 16385], '50 ns', '20 MHz'], 'jump to the spike at the frame edge');
    await evaluate(`(() => { const e = document.getElementById('kind'); e.value = '1 1'; e.dispatchEvent(new Event('change')); })()`);
    await press('#previous');
    same(await readout(), [[16220, 16420], '5 µs', '200 kHz'], 'jump back to a rising edge of CH1');

    await press('#examples button', 0);
    same(await text('#origin'), 'RECORDED / SYNTHETIC INTERNAL-LOOPBACK MODEL, NOT EXTERNAL PINS', 'the burst says what it is');
    same(await evaluate(`[...document.querySelectorAll('#check span')].map((e) => e.className + ': ' + e.textContent)`),
      ['good: guard bits 32,768 / 32,768', 'good: exact pulses 6,142 / 6,142', 'good: SRAM → PSRAM 20 10 40 80'], 'the burst is checked in the page');
    await traces(3000, 'burst');
    await shot('logic-burst.png');

    /* Two clicks 3 pixels beside two edges of CH1, 10 samples apart. */
    const { edges, y, left, top } = await evaluate(`(() => { const { state, view } = logicApp, r = state.rows.find((r) => r.trace && r.channel === 1), b = document.getElementById('diagram').getBoundingClientRect(); return { edges: [...state.channels[1].edges].filter((e) => e > view.from + 60).slice(0, 2), y: r.y + r.h / 2 + b.top, left: b.left, top: b.top }; })()`);
    const xOf = async (sample) => left + await evaluate(`logicApp.xOf(${sample})`);
    for (const [n, dx] of [[0, 3], [1, -3]]) for (const type of ['mousePressed', 'mouseReleased']) await mouse(type, await xOf(edges[n]) + dx, y, { modifiers: n ? 8 : 0 });
    same(await readout(), [edges, '250 ns', '4 MHz'], 'cursors go to the nearest edge');
    const x = await xOf(edges[1]), aim = await xOf(edges[1] + 20);
    await mouse('mousePressed', x, y);
    await mouse('mouseMoved', aim + 2, y, { buttons: 1 });
    await mouse('mouseReleased', aim + 2, y);
    same(await readout(), [[edges[0], edges[1] + 20], '750 ns', '1.3333 MHz'], 'a cursor can be dragged');

    const position = (px) => evaluate(`(() => { const { view, xOf } = logicApp; return [view.from + (${px} - ${left} - xOf(view.from)) / (xOf(view.from + 1) - xOf(view.from)), view.span]; })()`);
    const before = await position(900);
    await mouse('mouseWheel', 900, y, { deltaX: 0, deltaY: -400 });
    await frame();
    const after = await position(900);
    ok(Math.abs(after[0] - before[0]) < 0.01 && after[1] < before[1] / 2, 'the wheel zooms around the pointer: ' + before + ' to ' + after);
    await mouse('mousePressed', 900, y);
    await mouse('mouseMoved', 1000, y, { buttons: 1 });
    await mouse('mouseReleased', 1000, y);
    const moved = await position(1000);
    ok(Math.abs(moved[0] - after[0]) < 0.01 && moved[1] === after[1], 'dragging moves the capture with the pointer: ' + after + ' to ' + moved);
    await press('#fit');
    same(await evaluate('[logicApp.view.from, logicApp.view.span]'), [0, 32768], 'show all');

    /* Files: a good one, one the chip dropped a frame from, and the good one with a wrong bit. */
    const file = Core.encodeEbm1(spiSignal([[[0xc3, 0x5a]], [[0x11, 0x22]]], { mode: 3, half: 6, lsbFirst: true }).subarray(0, 254)), dropped = file.slice(), damaged = file.slice();
    dropped[dropped.length - 9] = 1;
    new DataView(dropped.buffer).setUint32(dropped.length - 29, Core.crc32c(dropped.subarray(-53, -29), dropped.subarray(-25)), true);
    damaged[100] ^= 1;
    await choose('mine.ebm1', file);
    same([await text('#origin'), await rows('messages'), await evaluate('logicApp.state.samples.length')], ['mine.ebm1', ['No decoder is on'], 254], 'a file opens without guessing its signals');
    await evaluate(`(() => { const set = (key, value) => { const e = document.querySelector('#spi [data-key=' + key + ']'); if (key === 'on') e.checked = value; else e.value = value; }; set('on', true); set('mode', 3); set('lsbFirst', 1); document.getElementById('spi').dispatchEvent(new Event('change', { bubbles: true })); })()`);
    same(await rows('messages'), ['225 ns | SPI | MOSI C3 MISO 5A', '3.3 µs | SPI | MOSI 11 MISO 22'], 'mode 3, LSB first, chosen in the page');
    await evaluate(`(() => { const e = document.querySelector('#spi [data-key=cs]'); e.value = 0; e.dispatchEvent(new Event('change', { bubbles: true })); })()`);
    same([await text('#spi p'), await rows('messages')], ['SPI needs a different channel for each line.', ['Nothing on these channels']], 'one channel for two lines');
    await evaluate(`(() => { const e = document.getElementById('rate'); e.value = '10000000'; e.dispatchEvent(new Event('change')); })()`);
    ok((await text('#facts')).includes('254 × 100 ns = 25.4 µs'), 'another sample rate: ' + await text('#facts'));
    for (const [name, bytes, reason] of [['dropped.ebm1', dropped, 'the chip dropped 1 frames, so the capture has gaps'], ['damaged.ebm1', damaged, 'frame 0 is damaged: its CRC-32C does not match']]) {
      await choose(name, bytes);
      same([await text('#problem'), await evaluate('logicApp.state.samples.length')], [name + ' was not opened: ' + reason + '.', 254], name + ' is refused and the capture stays');
    }

    await press('#examples button', 0);
    await press('#export');
    const saved = await until(() => existsSync(join(profile, 'downloads')) && readdirSync(join(profile, 'downloads')).find((n) => n.endsWith('.vcd')), 'export'), vcd = readFileSync(join(profile, 'downloads', saved), 'utf8');
    ok(saved === '40-mhz-burst.vcd' && equal(samplesOf(readVcd(vcd), 40e6), Core.decodeEbm1(burst).samples), 'the exported file has every sample: ' + saved);
    ok(vcd.includes('RECORDED / SYNTHETIC INTERNAL-LOOPBACK MODEL, NOT EXTERNAL PINS'), 'the exported file says what it is');

    same(problems, [], 'console and page errors');
    same(requests.filter((r) => r !== url && !r.startsWith('blob:') && !r.startsWith('data:')), [], 'requests to anything but the page itself');
  });
});

console.log(failures ? 'FAILED: ' + failures + ' of ' + checks + ' checks' : 'PASSED: ' + checks + ' checks');
process.exit(failures ? 1 : 0);
