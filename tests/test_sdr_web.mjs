// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Test web/sdr_core.js in Node, and web/sdr.html in headless Chrome, opened from disk.
//
//   node tests/test_sdr_web.mjs            needs Node 22 and Chrome. Set CHROME if it is not /usr/bin/google-chrome
//   node tests/test_sdr_web.mjs --embed    copies web/sdr_core.js into web/sdr.html, after a change to it
//
// No board and no network. The expected values do not come from the code under test: the recorded frames have checksums that
// a chip computed, the program on that chip printed numbers about the same readings, the planner has to agree with
// baremetal/dsp/harmonic_sdr.c (built here if there is a C compiler, and by the checksum that the firmware compares its own
// results with), spectra are compared with the definition of the Fourier transform, and signals are made here from their
// definition. The boards are simulated after the sources of their programs. Screenshots go to build/web/.
import { execFileSync, spawn, spawnSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { tmpdir } from 'node:os';
import { basename, join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { inflateSync } from 'node:zlib';
import { OUT, ROOT } from './images.mjs';

const CORE = join(ROOT, 'web/sdr_core.js'), PAGE = join(ROOT, 'web/sdr.html');
const source = readFileSync(CORE, 'utf8'), html = readFileSync(PAGE, 'utf8'), EMBEDDED = /(<script id="core">\n)([^]*?)(<\/script>)/;
if (process.argv[2] === '--embed') {
  writeFileSync(PAGE, html.replace(EMBEDDED, (_, start, old, end) => start + source + end));
  process.exit();
}
const Core = createRequire(import.meta.url)(CORE), TURN = 2 * Math.PI;

let checks = 0, failures = 0;
function ok(value, what) { checks++; if (value !== true) { failures++; console.log('  FAIL ' + what); } }
function same(got, want, what) { const [a, b] = [got, want].map((v) => JSON.stringify(v)); ok(a === b, what + ': got ' + a + ', want ' + b); }
function near(got, want, by, what) { ok(Math.abs(got - want) <= by, `${what}: got ${got}, want ${want} within ${by}`); }
function rejects(work, pattern, what) {
  let error = null;
  try { work(); } catch (e) { error = e; }
  ok(error instanceof Core.SdrError && pattern.test(error.message), what + ': expected ' + pattern + ', got ' + error);
}
async function section(name, work) {
  const start = checks, before = failures;
  try { await work(); } catch (e) { failures++; console.log('  FAIL ' + name + ' stopped: ' + e.stack.replaceAll(ROOT, '.')); }
  console.log((failures === before ? 'ok   ' : 'FAIL ') + name + ' (' + (checks - start) + ' checks)');
}

/* Deterministic pseudo random numbers. */
let seed = 20261231;
const word = () => { seed ^= seed << 13; seed ^= seed >>> 17; seed ^= seed << 5; return seed >>> 0; };
const random = (n) => word() % n, uniform = (from = 0, to = 1) => from + (to - from) * word() / 2 ** 32;
const gauss = () => Math.sqrt(-2 * Math.log(1 - uniform())) * Math.cos(TURN * uniform());
const randomBytes = (n) => Uint8Array.from({ length: n }, () => random(256));
const equal = (a, b) => Buffer.compare(Buffer.from(a), Buffer.from(b)) === 0;
const concat = (parts) => new Uint8Array(Buffer.concat(parts));
const db = (power) => 10 * Math.log10(power + 1e-30);

/* ---------- EBM1, written again for this test after host/ebm_stream.py. The simulated boards in the page use it, too ---------- */

function frame(seq, flags, codec, count, payload) {
  const out = new Uint8Array(28 + payload.length), view = new DataView(out.buffer);
  out.set([69, 66, 77, 49, 1, flags, codec, 0]);
  view.setUint32(8, seq, true);
  view.setUint32(16, count, true);
  view.setUint32(20, payload.length, true);
  out.set(payload, 28);
  let c = 0xffffffff;
  for (let i = 0; i < out.length; i++) {
    if (i >= 24 && i < 28) continue;
    c ^= out[i];
    for (let k = 0; k < 8; k++) c = c >>> 1 ^ (c & 1 ? 0x82f63b78 : 0);
  }
  view.setUint32(24, ~c >>> 0, true);
  return out;
}
function closing(seq, count, lost = 0) {
  const payload = new Uint8Array(25), view = new DataView(payload.buffer);
  view.setUint32(0, count, true);
  view.setUint32(8, seq - lost, true);
  view.setUint32(16, lost, true);
  payload[24] = lost ? 0 : 1;
  return frame(seq, 1, 0, 0, payload);
}

/* The three ways to send I and Q. */
const FORMATS = {
  '16 bits': (iq) => [4, 0, iq.length, new Uint8Array(Int16Array.from(iq, (v) => Math.max(-32768, Math.min(32767, Math.round(v * 32768)))).buffer)],
  '4 bits': (iq) => [4, 2, iq.length, Uint8Array.from({ length: iq.length / 2 }, (_, k) => [0, 1].reduce((b, j) => b | (Math.max(-8, Math.min(7, Math.round(iq[2 * k + j] * 8))) & 15) << 4 * j, 0))],
  'unsigned bytes': (iq) => [0, 0, iq.length / 2, Uint8Array.from(iq, (v) => Math.max(0, Math.min(255, Math.round(v * 128 + 127.5))))],
};
const stream = (iq, format, samples = 1000) => {
  const parts = [];
  for (let at = 0; at < iq.length; at += 2 * samples) parts.push(frame(parts.length, ...FORMATS[format](iq.subarray(at, at + 2 * samples))));
  return concat([...parts, closing(parts.length, format === 'unsigned bytes' ? iq.length / 2 : iq.length)]);
};

/* A stream of sx1262_rx from [MHz, mean, strongest, error bits], both readings in steps of -0.5 dBm. */
function sweepOf(points) {
  const parts = [], records = concat(points.map(([mhz, mean, most, error = 0]) => Uint8Array.of(10 * mhz & 255, 10 * mhz >> 8, error, 0, 0xd2, 0, mean, most)));
  for (let at = 0; at < records.length; at += 1024) { const payload = records.slice(at, at + 1024); parts.push(frame(parts.length, 0, 0, payload.length / 2, payload)); }
  return concat([...parts, closing(parts.length, records.length / 2)]);
}

const BOOT = 'mode_flash=00000000\r\nSend G to start\r\n';
const framesOf = (items) => items.filter((i) => i.payload), textOf = (items) => items.filter((i) => i.text).map((i) => Buffer.from(i.text).toString('latin1')).join('');

await section('EBM1: frames among text, in pieces of any size', () => {
  same(Core.crc32c(Buffer.from('123456789')), 0xe3069283, 'published check value of CRC-32C');
  const sent = [], parts = [];
  for (let seq = 0; seq < 40; seq++) {
    const [flags, codec, count, payload] = Object.values(FORMATS)[seq % 3](Float32Array.from({ length: 2 * (1 + random(400)) }, () => uniform(-1, 1))), f = frame(seq, flags, codec, count, payload);
    ok(equal(Core.encodeFrame({ seq, flags, codec, count, payload }), f), 'the encoder makes the same bytes, frame ' + seq);
    sent.push([seq, flags, codec, count, Buffer.from(payload).toString('hex')]);
    parts.push(Buffer.from([BOOT, 'EBM', 'EBM1\n', ''][seq % 4]), f);
  }
  const all = concat(parts);
  for (const size of [1, 3, 64, 1000, all.length]) {
    const scanner = new Core.Scanner(), items = [];
    for (let at = 0; at < all.length; at += size) items.push(...scanner.feed(all.slice(at, at + size)));
    same(framesOf(items).map((f) => [f.seq, f.flags, f.codec, f.count, Buffer.from(f.payload).toString('hex')]), sent, `pieces of ${size} bytes`);
    same([textOf(items), scanner.damaged], [[BOOT, 'EBM', 'EBM1\n', ''].join('').repeat(10), 0], `the text in between, pieces of ${size} bytes`);
  }
  ok(equal(Core.encodeClose(7, 700, 0), closing(7, 700)) && equal(Core.encodeClose(5, 500, 2), closing(7, 500, 2)), 'the frame at the end');
});

await section('EBM1: damaged and cut off frames give nothing', () => {
  const iq = Float32Array.from({ length: 48 }, () => uniform(-1, 1)), good = [0, 1, 2].map((k) => frame(k, ...FORMATS[['16 bits', '4 bits', 'unsigned bytes'][k]](iq.subarray(16 * k, 16 * k + 16)))), all = concat(good);
  const read = (bytes) => { const receiver = new Core.Receiver(), out = receiver.feed(bytes).filter((i) => i.iq).map((i) => Buffer.from(i.iq.payload).toString('hex')); return { out, receiver }; };
  const right = read(all).out;
  same(right.length, 3, 'control: all three are read');
  let invented = 0, unseen = 0, others = 0;
  for (let bit = 0; bit < 8 * all.length; bit++) {
    const hit = all.slice(), which = [0, 1, 2].find((k) => bit >> 3 < good.slice(0, k + 1).reduce((s, g) => s + g.length, 0));
    hit[bit >> 3] ^= 1 << (bit & 7);
    const { out, receiver } = read(concat([hit, new Uint8Array(300)]));
    if (out.some((p) => !right.includes(p))) invented++;
    if (out.includes(right[which])) unseen++;
    if (!right.every((p, k) => k === which || out.includes(p))) others++;
    if (which === 1 && receiver.missing !== 1) unseen++;
  }
  same([invented, unseen, others], [0, 0, 0], `${8 * all.length} single wrong bits: samples made up, damage not noticed, other frames lost with it`);
  for (let n = 0; n < all.length; n++) if (!right.slice(0, read(all.subarray(0, n)).out.length).every((p, k) => p === read(all.subarray(0, n)).out[k])) invented++;
  same([invented, read(all.subarray(0, all.length - 1)).out.length], [0, 2], 'cut off at every length: only whole frames');

  for (const [what, bytes, pattern] of [
    ['a damaged frame alone', (() => { const b = good[0].slice(); b[40] ^= 1; return b; })(), /damaged/], ['a frame that is cut off', good[0].subarray(0, 40), /cut off/], ['nothing', new Uint8Array(0), /too short/],
    ['a frame with few samples', concat([good[0], closing(1, 16)]), /only 8 samples/], ['compressed samples', concat([frame(0, 4, 1, 2048, randomBytes(700)), closing(1, 2048)]), /compressed/],
    ['a compressed frame among others', concat([frame(0, 4, 0, 2048, randomBytes(4096)), frame(1, 4, 1, 2048, randomBytes(700)), closing(2, 4096)]), /compressed/],
  ]) rejects(() => Core.readFile(bytes), pattern, what);
});

await section('I and Q in three formats', () => {
  const decode = (flags, codec, count, bytes) => [...Core.decodeIq({ flags, codec, count, payload: Uint8Array.from(bytes) })];
  same(decode(4, 0, 4, [0xff, 0x7f, 0, 0x80, 1, 0, 0xff, 0xff]).map((v) => v * 32768), [32767, -32768, 1, -1], '16 bits, the low byte first');
  same(decode(4, 2, 4, [0x7f, 0x80]).map((v) => v * 8), [-1, 7, 0, -8], '4 bits: I low, Q high, both signed, as in sdr_decim.h');
  same(decode(0, 0, 2, [0, 255, 127, 128]).map((v) => v * 128), [-127.5, 127.5, -0.5, 0.5], 'unsigned bytes: zero is between 127 and 128');
  same([4, 0].map((flags) => Core.samplesIn({ flags, count: 994 })), [497, 994], 'a pair of bytes counts as one value');
  for (const [flags, codec, count] of [[4, 1, 4], [4, 0, 3], [0, 2, 8]]) rejects(() => decode(flags, codec, count, Array(8).fill(0)), /compressed|whole pairs/, `flags ${flags}, codec ${codec}, ${count} values`);

  const iq = Float32Array.from({ length: 6000 }, () => uniform(-0.8, 0.8));
  for (const [format, step] of [['16 bits', 1 / 65536], ['4 bits', 1 / 16], ['unsigned bytes', 1 / 256]]) {
    const file = Core.readFile(stream(iq, format, 700)), back = new Core.Recording(file.frames).read(0, 3000);
    same([file.samples, file.missing, file.damaged, file.ended], [3000, 0, 0, true], format + ' as a file');
    ok(back.every((v, k) => Math.abs(v - iq[k]) <= step * 1.0001), format + ': every sample comes back');
  }
  const plain = Core.readFile(FORMATS['unsigned bytes'](iq)[3]);
  ok(new Core.Recording(plain.frames).read(0, 3000).every((v, k) => Math.abs(v - iq[k]) <= 1.0001 / 256), 'a file of plain unsigned bytes');
});

await section('recordings and gaps', () => {
  const iq = Float32Array.from({ length: 20000 }, (_, k) => (1 + k % 1999) / 2000), frames = Core.readFile(stream(iq, '16 bits', 500)).frames.filter((f) => ![7, 8, 12].includes(f.seq));
  const file = Core.readFile(concat([...frames.map(Core.encodeFrame), closing(20, 20000, 3)])), recording = new Core.Recording(file.frames), all = recording.read(0, 10000);
  same([file.missing, recording.length], [3, 10000], 'three frames are missing, and the time stays right');
  ok(all.every((v, k) => { const n = k >> 1, lost = (n >= 3500 && n < 4500) || (n >= 6000 && n < 6500); return Math.abs(v - (lost ? 0 : iq[k])) < 1e-4; }), 'they are silence, all others are where they belong');
  for (let round = 0; round < 50; round++) { const from = random(9900), n = 1 + random(3000), part = recording.read(from, n); ok(part.every((v, k) => v === (all[2 * from + k] ?? 0)), `read ${n} samples from ${from}`); }
  same([[0, 9999], [3500, 9999], [4000, 100], [4500, 9999], [6000, 9999], [6499, 9999], [6500, 9999]].map(([from, n]) => { const { length, there } = recording.stretch(from, n); return [length, there]; }),
    [[3500, true], [1000, false], [100, false], [1500, true], [500, false], [1, false], [3500, true]], 'how far it goes on without a gap, and how long a gap is');
  ok(equal(concat(recording.encode()), concat([...frames.map(Core.encodeFrame), Core.encodeClose(17, 17000, 3)])), 'saved again, the numbers of the missing frames are left out');
  const short = new Core.Recording(file.frames, 12000);
  ok(short.bytes <= 12000 && short.length === 10000 && short.start > 0 && short.read(short.start, 100).every((v, k) => v === all[2 * short.start + k]) && short.read(0, 100).every((v) => v === 0), 'with a limit, the oldest go first and the numbers stay');

  /* A board: seven old frames, then what it lost before anybody listened. */
  const receiver = new Core.Receiver(), one = (seq) => frame(seq, 0, 0, 4, new Uint8Array(8).fill(seq)), feed = (...seqs) => receiver.feed(concat(seqs.map(one)));
  receiver.feed(concat([one(59).subarray(10)]));
  feed(60, 61, 62, 63, 64, 65, 66, 90, 91);
  same([receiver.frames, receiver.missing, receiver.damaged], [9, 0, 0], 'the gap from before we listened is not ours');
  feed(94);
  same(receiver.missing, 2, 'the next one is');
  feed(0, 1);
  same([receiver.frames, receiver.missing], [12, 2], 'a board that starts again lost nothing');
  const told = '\nSTREAM in=16000000 out=400000 real_time=1\r\nTUNED f_mhz=2603 off_khz=-250 b=0 lock=1 \nIQ4 m=7 grid_cyc=750 dc_i_q4=0\n';
  same(receiver.feed(Buffer.from(told)).map(({ rate, hz }) => rate ?? hz), [400000, 2602.75e6, 320000], 'what a program says about its samples');
});

await section('Fourier transform', () => {
  for (const n of [2, 8, 64, 256]) {
    const re = Float64Array.from({ length: n }, () => uniform(-1, 1)), im = Float64Array.from({ length: n }, () => uniform(-1, 1)), a = re.slice(), b = im.slice();
    Core.fft(a, b);
    let worst = 0;
    for (let k = 0; k < n; k++) {
      let x = 0, y = 0;
      for (let t = 0; t < n; t++) { const c = Math.cos(TURN * k * t / n), s = Math.sin(TURN * k * t / n); x += re[t] * c + im[t] * s; y += im[t] * c - re[t] * s; }
      worst = Math.max(worst, Math.hypot(a[k] - x, b[k] - y));
    }
    ok(worst < 1e-11 * n, `${n} bins against the definition: off by ${worst}`);
  }
  for (const n of [256, 512, 1024, 2048]) {
    const re = Float64Array.from({ length: n }, gauss), im = Float64Array.from({ length: n }, gauss), energy = re.reduce((s, v, k) => s + v * v + im[k] * im[k], 0), a = re.slice(), b = im.slice();
    Core.fft(a, b);
    near(a.reduce((s, v, k) => s + v * v + b[k] * b[k], 0) / n / energy, 1, 1e-12, `${n} bins: Parseval's theorem`);
    for (const bin of [0, 1, n / 2 - 1, n / 2, n - 3]) {
      for (let t = 0; t < n; t++) { a[t] = Math.cos(TURN * bin * t / n); b[t] = Math.sin(TURN * bin * t / n); }
      Core.fft(a, b);
      ok(Math.abs(a[bin] - n) < 1e-9 && a.every((v, k) => k === bin || Math.hypot(v, b[k]) < 1e-9), `${n} bins: a tone in bin ${bin} is in that bin only`);
    }
  }
  rejects(() => Core.fft(new Float64Array(1000), new Float64Array(1000)), /power of two/, '1000 bins');

  /* Side lobes from a transform 32 times as long as the window. Published: -31.5 dB for Hann, -92 dB for Blackman-Harris. */
  for (const [name, lobe, main, noise] of [['hann', -31.5, 2, 1.5], ['blackman-harris', -92, 4, 2.0044]]) {
    const { values, noise: width } = Core.windowOf(name, 256), re = new Float64Array(8192), im = new Float64Array(8192);
    re.set(values);
    Core.fft(re, im);
    const power = re.slice(0, 4096).map((v, k) => db(v * v + im[k] * im[k]));
    near(power[0], 0, 1e-9, name + ': a tone keeps its power');
    near(Math.max(...power.slice(main * 32 + 2)), lobe, 0.6, name + ': highest side lobe');
    near(width, noise, 0.001, name + ': noise bandwidth in bins');
  }
});

await section('lines of the waterfall', () => {
  const rate = 48000, tone = (hz, size, n) => Float32Array.from({ length: 2 * n }, (_, k) => size * (k & 1 ? Math.sin : Math.cos)(TURN * hz * (k >> 1) / rate));
  for (const window of ['hann', 'blackman-harris']) for (const [size, line] of [[256, 4000], [1024, 480], [2048, 2048]]) {
    const analyzer = new Core.Analyzer({ size, window, line }), bin = size - 20, iq = tone((bin - size) * rate / size, 0.5, 20000), lines = [];
    analyzer.push(iq, (power) => lines.push(power.slice()));
    ok(lines.length >= Math.floor(20000 / line) - Math.ceil(size / line) && lines.length <= Math.floor(20000 / line), `${size} bins, ${line} samples per line: ${lines.length} lines`);
    ok(lines.every((p) => Math.abs(db(p[bin]) - db(0.25)) < 1e-3 && p.indexOf(Math.max(...p)) === bin), `${window}, ${size} bins: a tone at -6 dB below the middle is there with -6 dB`);
    const again = new Core.Analyzer({ size, window, line }), pieces = [];
    for (let at = 0; at < iq.length;) { const n = 2 * (1 + random(3000)); again.push(iq.subarray(at, at + n), (power) => pieces.push(power.slice())); at += n; }
    same(pieces.map((p) => [...p]), lines.map((p) => [...p]), 'how the samples are cut into pieces does not matter');
  }
  const noise = Float32Array.from({ length: 400000 }, () => 0.1 * gauss()), analyzer = new Core.Analyzer({ size: 512, window: 'blackman-harris', line: 4096 }), mean = new Core.Average(512, 1e9);
  analyzer.push(noise, (power) => mean.add(power));
  near(db(mean.power.reduce((s, v) => s + v, 0) / analyzer.noise), db(0.02), 0.1, 'noise has its power, counted over the bandwidth of the window');
  ok(analyzer.peak.every((v, k) => v >= mean.power[k]), 'the peaks are above the mean');
});

/* ---------- Harmonics ---------- */

const C_DRIVER = `#include <stdio.h>
#include "harmonic_sdr.h"
static u32 x = 1u;
static u32 noise(void) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }
int main(void)
{
    static const i32 k_all[15] = { 0, 1, -1, 2, -2, 3, -3, 5, -5, 6, -6, 11, -11, 18, -18 };
    static u32 first[256], second[256], out[256];
    unsigned long long a, b, rf;
    unsigned v[12], span;
    while (scanf("%llu %llu %u %u %u %u %u %u %u %u %u %u %u %llu %u", &a, &b, v, v + 1, v + 2, v + 3, v + 4, v + 5, v + 6, v + 7, v + 8, v + 9, v + 10, &rf, &span) == 15) {
        ebm_tuner_t t = { a, b, v[0], v[1], v[2], { 0u }, (u8)v[10] };
        ebm_harmonic_plan_t p = { 0, { 0u, 0u }, { 0, 0 }, 0u };
        for (u32 h = 0u; h < 7u; ++h) t.loss_db[h] = (u8)v[3u + h];
        if (!ebm_harmonic_plan(&t, rf, span, &p)) { puts("none"); continue; }
        printf("%d %llu %llu %d %d %u", p.k, (unsigned long long)p.pll[0], (unsigned long long)p.pll[1], p.at[0], p.at[1], p.apart);
        for (u32 h = 0u; h < 15u; ++h) printf(" %d", ebm_harmonic_shift(&p, k_all[h], 256u, 16000000u));
        for (u32 n = 0u; n < 256u; ++n) { first[n] = noise() >> (noise() & 31u); second[n] = noise() >> (noise() & 31u); }
        ebm_harmonic_keep(first, second, out, 256u, ebm_harmonic_shift(&p, p.k, 256u, 16000000u));
        for (u32 n = 0u; n < 256u; n += 5u) printf(" %u %d", out[n], ebm_harmonic_of(&p, first, second, 256u, 16000000u, n));
        puts("");
    }
    return 0;
}
`;

await section('planner: the same as harmonic_sdr.c', () => {
  /* What plan_all() in sdr_dsp_bench_main.c computes, with the checksum that it expects. The noise goes on where decimate_all() stopped. */
  let x = 1;
  const noise = () => { x ^= x << 13; x ^= x >>> 17; x ^= x << 5; return x >>> 0; }, parts = [], BINS = 1024, RATE = 16e6;
  for (let n = 0; n < 12800; n++) noise();
  let plan = null;
  for (const [tuner, khz, span] of [[0, 403500, 200000], [1, 812500, 25000], [1, 1090000, 2000000], [0, 1227600, 1000000], [0, 2025000, 12500], [2, 4460000, 500000], [2, 7300000, 100000], [3, 868300, 125000], [0, 2442000, 1000000]]) {
    const found = Core.harmonicPlan(Core.TUNERS[tuner], khz * 1000, span);
    plan = found || plan;
    parts.push(new Uint8Array(Uint32Array.from([found ? 1 : 0, plan.k, ...plan.pll.flatMap((v) => [v % 2 ** 32, v / 2 ** 32]), ...plan.at, plan.apart].map((v) => Math.floor(v))).buffer));
    if (khz === 7300000) same([plan.k, plan.at[0] < 0], [-18, true], '7300 MHz comes in mirrored, through 3 times the PLL frequency');
    if (khz === 1090000) same(found, null, '1090 MHz is out of reach');
  }
  const first = Uint32Array.from({ length: BINS }), second = first.slice(), moved = (bin, k) => bin + Core.harmonicShift(plan, k, BINS, RATE) & BINS - 1;
  for (let b = 0; b < BINS; b++) { first[b] = noise() >>> 20; second[b] = noise() >>> 20; }
  first[330] = second[moved(330, plan.k)] = 1000000;
  first[300] = second[moved(300, 5)] = 10000000;
  parts.push(new Uint8Array(Core.harmonicKeep(first, second, Core.harmonicShift(plan, plan.k, BINS, RATE)).buffer));
  same([330, 300].map((bin) => Core.harmonicOf(plan, first, second, RATE, bin)), [plan.k, 5], 'how two lines got in');
  same(Core.crc32c(...parts).toString(16), '9d9c50e1', 'nine plans and a cleaned spectrum have the checksum that every chip prints ok=1 for');

  /* Worked out by hand: k/6 of the step of the PLL, in bins of 15625 Hz, to the nearest one. */
  for (const [step, k, bins] of [[45e6, 1, -480], [22e6, 2, -469], [8e6, 5, -427], [8e6, -5, 427], [2e6, -18, 384], [8e6, 0, 0]]) {
    same(Math.abs(Core.harmonicShift({ pll: [2.4e9, 2.4e9 + step] }, k, BINS, RATE) - bins), 0, `${k}/6 of ${step / 1e6} MHz are ${bins} bins`);
  }

  const cc = ['cc', 'gcc', 'clang'].find((c) => spawnSync(c, ['--version']).status === 0);
  if (!cc) { console.log('     no C compiler, so no comparison with random tuners'); return; }
  mkdirSync(OUT, { recursive: true });
  const own = mkdtempSync(join(OUT, 'planner-')), program = join(own, 'driver'), dir = join(ROOT, 'baremetal'); /* another run may be at it at the same time */
  execFileSync(cc, ['-x', 'c', '-std=c11', '-O1', '-Wall', '-DEBM_HOST', '-I' + join(dir, 'drivers'), '-I' + join(dir, 'dsp'), '-o', program, '-', join(dir, 'dsp/harmonic_sdr.c')], { input: C_DRIVER });
  const cases = Array.from({ length: 5000 }, () => {
    const from = random(4000) * 1e6 + random(1e6) + 1e8, step = [1, 1000, 122070, 1e6, 2e6, 25e6][random(6)], ifMin = random(2) * random(500000), ifMax = ifMin + random(20e6), losses = Array.from({ length: 7 }, () => 10 * random(5)), to = from + random(1e9);
    return { from, to, step, ifMin, ifMax, losses, mirrored: random(128), rf: Math.floor(Core.HARMONICS[random(7)] * uniform(from, to) / 6 + uniform(-1e7, 1e7)), span: random(3) ? random(1e6) : random(2e7) };
  }).filter((c) => c.rf > 0);
  const answers = execFileSync(program, { input: cases.map((c) => [c.from, c.to, c.step, c.ifMin, c.ifMax, ...c.losses, c.mirrored, c.rf, c.span].join(' ')).join('\n') + '\n', encoding: 'utf8', maxBuffer: 1 << 26 }).trimEnd().split('\n');
  rmSync(own, { recursive: true });
  x = 1;
  let wrong = 0, planned = 0;
  cases.forEach((c, n) => {
    const p = Core.harmonicPlan({ pllMin: c.from, pllMax: c.to, pllStep: c.step, ifMin: c.ifMin, ifMax: c.ifMax, lossDb: c.losses, mirrored: c.mirrored }, c.rf, c.span);
    let answer = 'none';
    if (p) {
      planned++;
      const a = new Uint32Array(256), b = new Uint32Array(256), draw = () => { const v = noise(); return v >>> (noise() & 31); };
      for (let k = 0; k < 256; k++) { a[k] = draw(); b[k] = draw(); }
      const kept = Core.harmonicKeep(a, b, Core.harmonicShift(p, p.k, 256, RATE)), lines = [];
      for (let k = 0; k < 256; k += 5) lines.push(kept[k], Core.harmonicOf(p, a, b, RATE, k) ?? 99);
      answer = [p.k, ...p.pll, ...p.at, p.apart, ...[0, ...Core.HARMONICS.flatMap((k) => [k, -k])].map((k) => Core.harmonicShift(p, k, 256, RATE)), ...lines].map((v) => String(v === 0 ? 0 : v)).join(' ');
    }
    if (answer !== answers[n]) { wrong++; if (wrong < 3) console.log('  case ' + JSON.stringify(c) + '\n    C  ' + answers[n].slice(0, 200) + '\n    JS ' + answer.slice(0, 200)); }
  });
  ok(wrong === 0 && answers.length === cases.length && planned > 1000, `${cases.length} random tuners, ${planned} with a plan, compared with the C code: ${wrong} different`);
});

await section('two tunings: what does not move like the wanted harmonic goes away', () => {
  const RATE = 16e6, SIZE = 1024, tuner = Core.tuner(2139, 2952);
  for (const mhz of [433.92, 868.3, 1090, 1842.5, 2426, 4460, 7320]) {
    const plan = [4e6, 3e6, 2e6].map((span) => Core.harmonicPlan(tuner, mhz * 1e6, span)).find(Boolean), other = Math.abs(plan.k) === 6 ? 5 : 6, pair = new Core.Pair({ size: SIZE, window: 'blackman-harris', line: 2 * SIZE, rate: RATE, plan });
    /* An image 25 dB stronger than the signal, a spur that both tunings can judge, and the mirror image that uneven I and Q make of the image. */
    const image = other * plan.pll[0] / 6 - 2.6e6, spurAt = plan.at[0] - Math.sign(plan.at[0]) * 0.9e6;
    const places = plan.pll.map((pll) => ({ real: Math.sign(plan.k) * (mhz * 1e6 - Math.abs(plan.k) * pll / 6), image: image - other * pll / 6, spur: spurAt }));
    places.forEach(({ real }, n) => near(real, plan.at[n], 0.5, `${mhz} MHz: the plan says where it is at tuning ${n + 1}`));
    for (let look = 0; look < 30; look++) {
      pair.add(...places.map((p) => {
        const iq = new Float32Array(4 * SIZE), tones = [[p.real, 0.003], [p.image, 0.05], [-p.image, 0.003], [p.spur, 0.02]].filter(([hz]) => Math.abs(hz) < RATE / 2).map(([hz, a]) => [TURN * hz / RATE, a, uniform(0, TURN)]);
        for (let k = 0; k < 2 * SIZE; k++) { iq[2 * k] = 2e-4 * gauss(); iq[2 * k + 1] = 2e-4 * gauss(); for (const [step, a, phase] of tones) { iq[2 * k] += a * Math.cos(step * k + phase); iq[2 * k + 1] += a * Math.sin(step * k + phase); } }
        return iq;
      }));
    }
    const [first, second] = pair.means.map((m) => m.power), kept = pair.keep(first, second), bin = (hz) => Math.round(hz / RATE * SIZE) + SIZE & SIZE - 1, level = (power, hz) => db(Math.max(...[-1, 0, 1].map((d) => power[bin(hz) + d & SIZE - 1])));
    const [{ real, image: at, spur }] = places, less = [at, -at, spur].map((hz) => level(first, hz) - level(kept, hz));
    near(level(kept, real), level(first, real), 0.9, `${mhz} MHz through ${plan.k}/6 stays`);
    ok(less[0] > 30 && less[1] > 20 && less[2] > 30, `${mhz} MHz: image, its mirror image and spur are ${less.map((v) => v.toFixed(0)).join(', ')} dB weaker`);
    const found = (hz) => pair.lines.find((l) => Math.abs((l.bin < SIZE / 2 ? l.bin : l.bin - SIZE) * RATE / SIZE - hz) < 2 * RATE / SIZE)?.k, there = Math.abs(places[1].image) < RATE / 2;
    same([found(real), found(spur)], [plan.k, 0], `${mhz} MHz: the signal is real and the spur is one`);
    const judged = found(at);
    ok(judged === undefined || judged === (there ? other : null), `${mhz} MHz: the image is of ${other}/6, got ${judged}`);
    const wrong = Core.harmonicKeep(first, second, Core.harmonicShift(plan, -plan.k, SIZE, RATE));
    ok(level(first, real) - level(wrong, real) > 20, `${mhz} MHz, control: taken for the mirrored harmonic, the real signal goes away`);
  }

  /* A real signal that the filter of the second tuning takes away, because it is at the edge of its band. */
  const plan = Core.harmonicPlan(tuner, 433.92e6, 4e6), bins = (at) => at / RATE * SIZE & SIZE - 1, spectrum = () => new Float64Array(SIZE).fill(1e-9), move = Core.harmonicShift(plan, plan.k, SIZE, RATE);
  for (const [share, judged] of [[-0.44, true], [-0.47, false]]) {
    const [first, second] = [spectrum(), spectrum()], at = Math.round(share * SIZE) - move;
    first[at & SIZE - 1] = 1e-4;
    second[Math.round(share * SIZE) & SIZE - 1] = judged ? 0.8e-4 : 0.2e-4;
    first[bins(-3e6)] = second[bins(-3e6)] = 1e-3;
    same(Core.findLines(first, second, plan, RATE).filter((l) => l.bin === (at & SIZE - 1)).map((l) => l.k), judged ? [plan.k] : [], `a signal ${share} of the rate from the middle at the second tuning is ${judged ? 'real' : 'not judged'}`);
  }
});

/* ---------- Bursts ---------- */

/* Samples of a transmitter that send(t) describes as [amplitude, frequency], with noise. */
function transmitter(rate, seconds, send, noiseDb = -60) {
  const n = Math.round(rate * seconds), iq = new Float32Array(2 * n), a = 10 ** (noiseDb / 20) / Math.SQRT2;
  let phase = 0;
  for (let k = 0; k < n; k++) { const [size, hz] = send(k / rate); phase += TURN * hz / rate; iq[2 * k] = size * Math.cos(phase) + a * gauss(); iq[2 * k + 1] = size * Math.sin(phase) + a * gauss(); }
  return iq;
}
function measure(iq, rate, offset, width = 12500, noiseDb = -60) {
  const channel = new Core.Channel({ rate, offset, width }), noise = 10 ** (noiseDb / 10) * width / rate, groups = [];
  for (let at = 0; at < iq.length;) { const n = 2 * (1 + random(9000)); channel.push(iq.subarray(at, at + n), noise); at += n; for (const burst of channel.bursts.splice(0)) Core.addBurst(groups, burst); }
  return { channel, groups };
}

await section('bursts: length, distance and modulation', () => {
  /* On and off again in 0.4 ms, with this length at half height. The edges are round: straight ones would really be heard 25 kHz away. */
  const edge = (t, length, ramp = 4e-4) => 0.5 - 0.5 * Math.cos(Math.PI * Math.max(0, Math.min(1, 0.5 + t / ramp, 0.5 + (length - t) / ramp)));
  const rate = 250000, symbols = Array.from({ length: 5000 }, () => random(4));
  const level = (t, symbolsPerSecond, levels) => { const x = t * symbolsPerSecond, k = Math.floor(x), part = Math.min(1, 4 * (x - k)); return levels[symbols[k] % levels.length] * part + levels[symbols[Math.max(0, k - 1)] % levels.length] * (1 - part); };

  /* 4FSK in time slots, as in digital trunking: 27.5 ms every 60 ms. */
  const slots = measure(transmitter(rate, 0.8, (t) => { const s = (t + 0.05) % 0.06 - 0.02; return [0.1 * edge(s, 0.0275), 31250 + level(t, 4800, [-1944, -648, 648, 1944])]; }), rate, 31250), [group] = slots.groups;
  same([slots.groups.length, group.count, group.kind, group.last.levels?.length], [1, 13, 'FSK', 4], '4FSK in slots');
  near(group.length, 0.0275, 5e-5, 'length of a slot in seconds');
  near(group.every, 0.06, 3e-5, 'distance of the slots');
  near(group.start, 0.03, 5e-5, 'start of the first one that is whole');
  near(db(group.last.power), -20, 0.3, 'level');
  near(group.last.deviation, 1944, 45, 'deviation');
  near(group.last.symbols, 4800, 3, 'symbols per second');
  near(group.last.centre, 0, 30, 'off the middle of the channel');

  const two = measure(transmitter(rate, 0.5, (t) => [0.05 * edge(t - 0.1, 0.25), -40000 + level(t, 2400, [-2000, 2000])]), rate, -40000).groups[0];
  same([two.count, two.kind, two.last.levels.length], [1, 'FSK', 2], '2FSK');
  near(two.last.deviation, 2000, 40, '2FSK: deviation');
  near(two.last.symbols, 2400, 3, '2FSK: symbols per second');

  const voice = measure(transmitter(rate, 0.5, (t) => [0.05 * edge(t - 0.1, 0.3), 5000 + 2500 * Math.cos(TURN * 1250 * t)]), rate, 5000).groups[0].last;
  same([voice.kind, voice.levels], ['FM', null], 'FM with a tone is not taken for FSK');
  near(voice.deviation, 2500, 60, 'FM: deviation');
  near(voice.tone, 1250, 2, 'FM: tone');

  /* Twelve bits, every 50 ms: a long pulse for a one, a short one for a zero. */
  const code = 0b101100111000, key = (t) => {
    const s = (t - 0.05) % 0.05, bit = Math.floor(s / 0.0014), sending = t > 0.05 && t < 0.25 && bit < 12;
    return [sending ? 0.07 * edge(s - bit * 0.0014, code >> bit & 1 ? 0.00105 : 0.00035, 1.6e-4) : 0, 60000];
  };
  const keyed = measure(transmitter(rate, 0.3, key), rate, 60000).groups[0];
  same([keyed.kind, keyed.count, keyed.last.pulses], ['on and off', 4, 12], 'a carrier that is switched');
  near(keyed.last.shortest, 0.00035, 3e-5, 'its short pulses');
  near(keyed.last.longest, 0.00105, 3e-5, 'its long pulses');
  near(keyed.every, 0.05, 3e-5, 'distance of its telegrams');

  const steady = measure(transmitter(rate, 1.2, () => [0.05, 100]), rate, 0).channel;
  same([steady.steady?.kind, steady.steady?.late], ['carrier', true], 'a carrier that stays on, since nobody knows when');
  near(steady.steady.centre, 100, 3, 'its frequency');
  const late = measure(transmitter(rate, 0.3, (t) => [0.05 * edge((t + 0.02) % 0.1, 0.05), 0]), rate, 0).groups;
  same(late.map((g) => [g.count, g.last.cut]), [[1, true], [2, false]], 'a burst that was on before the recording began does not count as one of the others');
  ok(late[0].length > 0.029 && late[0].length < 0.03 && late[0].start < 0.001 && Math.abs(late[1].length - 0.05) < 5e-5 && Math.abs(late[1].every - 0.1) < 5e-5, 'its length is what was seen of it, and no distance is told from it');
  /* Samples are missing after 0.2 s. */
  const open = measure(transmitter(rate, 0.2, (t) => [0.05 * edge(t - 0.12, 0.5), 0]), rate, 0).channel;
  open.end();
  const [part] = open.bursts;
  same([open.bursts.length, part.late, part.cut], [1, false, true], 'a burst that runs into a gap');
  ok(Math.abs(part.start - 0.12) < 5e-5 && part.length < 0.0801 && part.length > 0.079, 'its start is right, and its length is what was seen: ' + part.length);
  const pieces = [];
  for (let k = 0; k < 5; k++) { const { channel } = measure(transmitter(rate, 0.2, () => [0.05, 0]), rate, 0); channel.end(); channel.bursts.forEach((b) => Core.addBurst(pieces, b)); }
  same([pieces.length, pieces[0].count, pieces[0].every, pieces[0].last.late, pieces[0].last.cut], [1, 5, null, true, true], 'a carrier through five streams with gaps between them: one entry, without a distance');
  same(measure(transmitter(rate, 0.5, () => [0.5, 70000]), rate, 0).groups.length, 0, 'control: a strong carrier elsewhere that was on before the recording began');
  /* Here eight outputs in a row say almost the same, so a single peak of the noise looks like more. */
  same(measure(transmitter(79000, 40, () => [0, 0]), 79000, 20000, 10000).groups.length, 0, 'control: 40 s of noise');
  const weak = 10 ** ((11 - 60) / 20) * Math.sqrt(12500 / rate), faint = measure(transmitter(rate, 2, (t) => [weak * edge(t % 0.05 - 0.02, 0.005, 1e-4), 20000]), rate, 20000).groups;
  const right = faint.filter((g) => Math.abs(g.length - 0.005) < 5e-4).reduce((sum, g) => sum + g.count, 0);
  ok(right >= 39, `bursts 11 dB over the noise: ${right} of 40 are found with the right length`);
  same(measure(transmitter(rate, 1, (t) => [0.5 * edge(t % 0.1 - 0.02, 0.05), 25000]), rate, 0).groups.length, 0, 'control: strong bursts in the next channel but one');
});

await section('the computed signals are what the page says they are', () => {
  const tuner = Core.tuner(2139, 2952), { RATE, LOOK, AIR } = Core.HarmonicScene, scene = new Core.HarmonicScene(tuner);
  for (const mhz of [433.92, 868.3, 1090, 1842.5, 2426, 4460, 7320]) {
    const plan = [5e6, 4e6, 3e6].map((span) => Core.harmonicPlan(tuner, mhz * 1e6, span)).find(Boolean), pair = new Core.Pair({ size: 2048, window: 'blackman-harris', line: LOOK, rate: RATE, plan });
    for (let k = 0; k < 50; k++) pair.add(...plan.pll.map((pll) => scene.look(pll, k / 25)));
    const lines = pair.lines.map((l) => ({ ...l, mhz: Core.radio((l.bin < 1024 ? l.bin : l.bin - 2048) * RATE / 2048, plan.k, plan.pll[0]) / 1e6 }));
    const real = lines.filter((l) => l.k === plan.k), listed = (f) => AIR.some(([at, , khz]) => Math.abs(at - f) < khz / 1600 + 0.02);
    ok(real.length > 1 && real.every((l) => listed(l.mhz)) && real.some((l) => Math.abs(l.mhz - mhz) < 0.4), `${mhz} MHz: what is called real is on the air there: ${real.map((l) => l.mhz.toFixed(2)).join(', ')}`);
    const [first, second] = pair.means.map((m) => m.power), kept = pair.keep(first, second), weaker = lines.filter((l) => l.k !== plan.k && db(l.power) > -65).map((l) => db(first[l.bin]) - db(kept[l.bin]));
    ok(weaker.length > 1 && Math.min(...weaker) > 20, `${mhz} MHz: ${weaker.length} strong images and spurs become at least ${Math.min(...weaker).toFixed(0)} dB weaker`);
  }
  const { FSK, STREAM, FM, REMOTE, CENTRE } = Core.BurstScene, air = new Core.BurstScene(), iq = air.read(1000000, CENTRE), at = (hz) => measure(iq, air.rate, hz - CENTRE, 12500, -58);
  const [slots] = at(FSK.hz).groups, [voice] = at(FM.hz).groups.slice(-1), [data] = at(STREAM.hz).groups.slice(-1), [remote] = at(REMOTE.hz).groups.slice(-1);
  same([slots.count, slots.kind, slots.last.levels.length, voice.kind, data.kind, remote.kind, remote.last.pulses], [20, 'FSK', 4, 'FM', 'FSK', 'on and off', REMOTE.bits], 'the four transmitters around 433.92 MHz');
  near(slots.length, FSK.slot, 5e-5, 'length of a slot');
  near(slots.every, FSK.every, 3e-5, 'distance of the slots');
  near(slots.last.deviation, 3 * FSK.step, 45, 'deviation');
  near(voice.last.deviation, FM.deviation, 60, 'FM deviation');
});

/* ---------- Recorded sweeps ---------- */

const recorded = /<script type="text\/plain" id="runs">\n([^<]*)<\/script>/.exec(html)[1].trim().split(/\n(?=\d{4}-)/).map((text) => { const [head, ...data] = text.split('\n'); return { head, bytes: new Uint8Array(Buffer.from(data.join(''), 'base64')) }; });

await section('twelve runs of sx1262_rx, recorded from a Heltec V4.3', () => {
  same([recorded.length, createHash('sha256').update(concat(recorded.map((r) => r.bytes))).digest('hex')], [12, '00056c0f295c197a8ab673ec100e4156fb4f16b628b706f94fa9e34cbcff43c6'], 'the page has the recorded bytes');
  for (const { head, bytes } of recorded) {
    const { sweeps, frames, damaged } = Core.readFile(bytes), windows = Core.windowsOf(sweeps[1]);
    same([sweeps.map((s) => s.length), frames.length, damaged], [[301, 505], 0, 0], head + ': all checksums of the chip are right');
    same(windows.map((w) => [w[0].hz / 1e6, w.at(-1).hz / 1e6, w.length]), [[400, 406, 61], [433, 438, 51], [863, 928, 131], [863, 928, 131], [902, 928, 131]], head + ': the five windows');
    ok(sweeps[0].filter((p) => p.hz >= 37e6 && p.hz <= 1430e6).every((p) => p.locked) && sweeps[0].filter((p) => p.hz < 36e6).every((p) => !p.locked), head + ': locked from 37 to 1430 MHz, as docs/RF_EVIDENCE.md says, and never below 36');
    const more = Core.median(windows[2].map((p, k) => p.mean - windows[3][k].mean));
    ok(more >= 32.5 && more <= 33.5, `${head}: the front end adds ${more} dB, 32.5 to 33.5 in that document`);
  }
  /* The program printed this about the run of 15:01:23, in steps of -0.5 dBm and kHz: w400_min_raw, w400_avg_raw, w400_peak_khz and so on. */
  const { sweeps: [all, some] } = Core.readFile(recorded[9].bytes), printed = [[173, 194, 402300], [177, 201, 435900], [105, 132, 912000], [169, 198, 872000], [118, 142, 912000]];
  Core.windowsOf(some).forEach((points, w) => {
    const best = points.reduce((a, b) => (b.most > a.most ? b : a)), mean = points.reduce((s, p) => s + p.mean, 0) / points.length;
    same([-2 * best.most, Math.round(-2 * mean), best.hz / 1e3], printed[w], 'window ' + w + ': strongest reading, mean and where it was');
  });
  const at = (mhz) => -2 * all.find((p) => p.hz === mhz * 1e6).mean, locked = (test) => all.filter((p) => test(p.hz) && p.locked).map((p) => p.hz / 1e3);
  same([137, 145, 149, 150, 960, 1030, 1090, 1280, 1430].map(at), [162, 165, 157, 170, 125, 142, 161, 182, 200], 'pll_137_rssi to pll_1430_rssi');
  same([Math.min(...locked((hz) => hz <= 40e6)), Math.max(...locked((hz) => hz >= 1440e6))], [36400, 1447000], 'pll_lo_min_lock_khz and pll_hi_max_lock_khz');
});

/* ---------- The page by itself ---------- */

await section('the file', () => {
  ok(EMBEDDED.exec(html)[2] === source, 'sdr.html has the current sdr_core.js. If not: node tests/test_sdr_web.mjs --embed');
  ok(html.includes(`content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:"`), 'the browser is told to load nothing');
  same([...html.matchAll(/(?:src|href)\s*=\s*["']([^"']*)/g)].map((m) => m[1]), ['data:,'], 'no link but the empty icon');
  ok(!/https?:|@import|url\(|\bfetch\b|XMLHttpRequest|WebSocket|EventSource|sendBeacon|\bimport\(|\beval\b|innerHTML|document\.write/.test(html), 'nothing in it loads or sends anything, or turns data into HTML');
});

/* ---------- Simulated boards ---------- */

/* A serial port with a board at its other end. It runs in the page, ahead of the page's own scripts. The programs do what their sources say:
 * baremetal/apps/sdr_dsp_bench_main.c (bench), sx1262_rx_main.c (sweep), and c5_iq_probe, a receiver for the ESP32-C5 (c5). */
function fakeBoard(program, runs) {
  const board = { opened: 0, sent: [], signals: [], commands: [], frames: [], lose: 0, runs: 0, timer: 0 }, tuned = { hz: 0, rate: 0, gain: 0 };
  let high = 0, quiet = 0, on = 100e6;
  let feed = null, seq = 0, phase = 0, audio = 0, begun = 0, made = 0, waiting = [], text = '', lo = 0, running = false, streaming = false;
  const put = (bytes) => { if (feed) for (let at = 0; at < bytes.length; at += 4096) feed.enqueue(bytes.slice(at, at + 4096)); }, say = (s) => put(new TextEncoder().encode(s));

  /* A station at 100 MHz (live_sdr: at 2437.03 or 5280.02 MHz) with a tone of 1250 Hz and a deviation of 2500 Hz, 994 samples per frame, as fast as the time goes by. */
  function station() {
    for (const due = Math.floor((performance.now() - begun) / 1000 * tuned.rate / 994); made < due; made++) {
      const payload = new Uint8Array(1988), size = Math.min(127, program === 'live' ? 60 : 112 * 2 ** (tuned.gain / 60));
      for (let k = 0; k < 994; k++) {
        audio += 2 * Math.PI * 1250 / tuned.rate;
        phase += 2 * Math.PI * (on - tuned.hz + 2500 * Math.sin(audio)) / tuned.rate;
        payload[2 * k] = Math.round(127.5 + size * Math.cos(phase) + Math.random() - 0.5);
        payload[2 * k + 1] = Math.round(127.5 + size * Math.sin(phase) + Math.random() - 0.5);
      }
      if (board.lose > 0) { board.lose--; seq++; continue; }
      if (board.squeeze) { board.squeeze = false; put(frame(seq++, 0, 1, 994, payload.slice(0, 700))); continue; }
      board.frames.push(payload);
      put(frame(seq++, 0, 0, 994, payload));
    }
  }
  /* live_sdr takes commands until none has come for 3 ms. Then it drops what it still had, says what it does and streams. */
  function receiver(byte) {
    if (!waiting.length && byte === 71) { if (!running) say('WHO1 {"schema":"ebm.whoami.v1","chip":"esp32c5","firmware_id":"ebm-live-sdr-ram"}\nrf_init=00000001\n'); running = true; return; }
    waiting.push(byte);
    if (waiting.length < 5) return;
    const [id, a, b, c, d] = waiting.splice(0), v = (a << 24 | b << 16 | c << 8 | d) >>> 0;
    board.commands.push([id, v]);
    if (id === 64) high = v;
    if (id === 1) { tuned.hz = high * 2 ** 32 + v; high = 0; }
    if (id === 2) tuned.rate = v;
    if (id === 4) tuned.gain = v;
    clearTimeout(quiet);
    quiet = setTimeout(() => {
      const mhz = tuned.hz / 1e6, low = mhz < 3500;
      board.stop();
      if (low ? mhz < 2096 || mhz > 2826 : mhz < 4730 || mhz > 6364) { say(mhz > 6500 ? 'REFUSED frequency\n' : `REFUSED lo_mhz=${mhz.toFixed(6)} is out of reach\n`); return; }
      on = low ? 2437.03e6 : 5280.02e6;
      [board.frames, seq, begun, made] = [[], 0, performance.now(), 0];
      say(`TUNED rf_mhz=${mhz.toFixed(6)} way=1/1 lo_mhz=${mhz.toFixed(6)} path=${low ? '2g' : '5g'} mirrored=${Number(low)} rate=${tuned.rate} bits=8 gain=${Math.floor(tuned.gain * 7 / 496)} lock=1 tries=0 offset=1/-2 tx=0\n`);
      board.timer = setInterval(station, 15);
    }, 3);
  }
  function bench(byte) {
    if (!waiting.length && byte === 71) { say('mode_flash=00000000\r\n'); return; }
    waiting.push(byte);
    if (waiting.length < 5) return;
    const [id, a, b, c, d] = waiting.splice(0), v = (a << 24 | b << 16 | c << 8 | d) >>> 0;
    board.commands.push([id, v]);
    if (id === 4) { tuned.gain = v; return; }
    const obey = () => {
      tuned[id === 1 ? 'hz' : 'rate'] = v;
      board.frames = [];
      [begun, made] = [performance.now(), 0];
      if (!board.timer && !board.mute) board.timer = setInterval(station, 15);
    };
    if (board.frames.length) setTimeout(obey, 100); else obey(); /* so long there are still samples on their way that were made before */
  }

  function sweep(where) {
    const [whole, windows] = runs[board.runs++ % runs.length].map((b) => Uint8Array.from(atob(b), (c) => c.charCodeAt(0)));
    say(`WHO1 {"schema_version":1,"chip":"esp32s3","firmware_id":"ebm-s3-sx1262-rx-${where}","sdk_version":"none"}\nirq_ok=00000001\nEBM1_PLL_BEGIN=000004b4\n`);
    put(whole);
    say('\nlo_track_ok=00000001\nEBM1_WIN_BEGIN=000007e4\n');
    put(windows);
    say('\nsx1262_all_ok=00000001\nDONE=00000047\n');
  }

  /* T<mhz4><sign><khz5><band><mode>, S<m2><us3><frames7><0|1> and X<m2><cycles4><frames7>. There is a carrier at 2412.03 MHz, and two that come in
   * through 1/6, at 433.93 and 868.35 MHz. What the path for 2.4 GHz receives is mirrored, not so at 5 GHz. The chip has a spur at 7 kHz. */
  function probe(byte) {
    waiting.push(byte);
    while (!streaming && waiting.length) obey(waiting.shift()); /* it reads nothing while it sends a stream */
  }
  function obey(byte) {
    text += String.fromCharCode(byte);
    if (!running) {
      if (text === 'G') { running = true; say('WHO1 {"schema":"ebm.whoami.v1","chip":"esp32c5","firmware_id":"ebm-c5-iq-probe-ram"}\nsof16=00000000\nrf_init=00000001\n'); }
      text = '';
      return;
    }
    if (text === 'G') return;
    if (/^G[^01]/.test(text)) { text = ''; say('GAIN_BAD\n'); return; }
    if (!/^[TSX]/.test(text)) { text = ''; return; }
    const tune = /^T(\d{4})([+-]\d{5})([01])[01a]$/.exec(text), ask = /^(?:S(\d\d)(\d{3})(\d{7})[01]|X(\d\d)(\d{4})(\d{7}))$/.exec(text);
    if (tune || ask) { board.commands.push(text); text = ''; }
    if (tune) { lo = tune[1] * 1e6 + tune[2] * 1e3; say(`TUNED f_mhz=${Number(tune[1])} off_khz=${Number(tune[2])} b=${tune[3]} vco_x10=0 sdm=00000000 lock=1 tm7=0 tx=0\n`); }
    if (!ask) return;
    const packed = ask[4] !== undefined, rate = packed ? 240e6 / ask[5] : 1e6 / ask[2], frames = Number(packed ? ask[6] : ask[3]), pairs = packed ? 1024 : 256, mirror = lo < 3.5e9 ? -1 : 1, out = [];
    const tones = [[mirror * (2412.03e6 - lo), 2], [mirror * (433.93e6 - lo / 6), 1.6], [mirror * (868.35e6 - lo / 6), 1.6], [7e3, 2.4]].filter(([hz]) => Math.abs(hz) < rate / 2);
    for (let f = 0; f < frames; f++) {
      const payload = new Uint8Array(1024), view = new DataView(payload.buffer), four = (v) => Math.max(-8, Math.min(7, Math.round(v))) & 15;
      for (let k = 0; k < pairs; k++) {
        let i = 0.8 * (Math.random() - 0.5), q = 0.8 * (Math.random() - 0.5);
        for (const [hz, a] of tones) { const turn = 2 * Math.PI * hz * (f * pairs + k) / rate; i += a * Math.cos(turn); q += a * Math.sin(turn); }
        if (packed) payload[k] = four(i) | four(q) << 4; else { view.setInt16(4 * k, 3000 * i, true); view.setInt16(4 * k + 2, 3000 * q, true); }
      }
      out.push(frame(f, 4, packed ? 2 : 0, 2 * pairs, payload));
    }
    say(`EBM1_BEGIN ${frames} ${2 * pairs} ${frames * 1052 + 53}\n`);
    streaming = true;
    const start = performance.now(), send = () => { /* it takes as long as the samples do */
      while (out.length && performance.now() - start > (frames - out.length) * pairs / rate * 1000) { put(out.shift()); board.frames.push(0); }
      if (out.length) { setTimeout(send, 15); return; }
      if (!board.cut) { put(closing(frames, 2 * frames * pairs)); say(`STREAM t0=00000000 frames=${frames} emitted=${frames} dropped=0\n`); }
      board.cut = streaming = false; /* cut: the end of this one got lost */
      while (!streaming && waiting.length) obey(waiting.shift());
    };
    send();
  }

  Object.assign(board, {
    say,
    async open() {
      board.opened++;
      board.readable = new ReadableStream({ start: (c) => { feed = c; } });
      board.writable = new WritableStream({ write: (bytes) => { for (const b of bytes) { board.sent.push(b); if (program === 'bench') bench(b); if (program === 'live') receiver(b); if (program === 'c5') probe(b); } } });
      if (program.startsWith('sweep')) setTimeout(sweep, 50, program.slice(6));
    },
    stop() { clearInterval(board.timer); board.timer = 0; },
    async close() { board.opened--; if (!board.stays) board.stop(); feed = board.readable = board.writable = null; },
    async setSignals({ dataTerminalReady: dtr, requestToSend: rts }) { if (board.signals.at(-1) === '01' && !rts) setTimeout(sweep, 50, 'flash'); board.signals.push(`${Number(dtr)}${Number(rts)}`); },
    unplug() { const old = feed; board.stop(); feed = board.readable = null; old.error(new DOMException('The device has been lost.', 'NetworkError')); },
  });
  Object.defineProperty(Navigator.prototype, 'serial', { configurable: true, get: () => ({ requestPort: async () => board }) });
  globalThis.fakeBoard = board;
}
const withBoard = (program, runs = []) => `(() => { ${frame}\n${closing}\n(${fakeBoard})(${JSON.stringify(program)}, ${JSON.stringify(runs)}); })()`;

/* ---------- Chrome, over a pipe: no port, no network ---------- */

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const CHROME = process.env.CHROME || '/usr/bin/google-chrome';

/* It leads a process group, so that its helpers end with it, and it has to leave nothing behind. */
async function withChrome(work) {
  const profile = mkdtempSync(join(tmpdir(), 'sdr_chrome_')), downloads = join(profile, 'downloads');
  const chrome = spawn(CHROME, ['--headless=new', '--disable-gpu', '--no-first-run', '--hide-scrollbars', '--remote-debugging-pipe', '--user-data-dir=' + profile, 'about:blank'], { detached: true, stdio: ['ignore', 'ignore', 'ignore', 'pipe', 'pipe'] });
  const gone = new Promise((done) => { chrome.on('exit', done); chrome.on('error', done); }), waiting = new Map(), listeners = [];
  const alive = () => { try { process.kill(-chrome.pid, 0); return true; } catch { return false; } };
  let id = 0, rest = '';
  chrome.stdio[3].on('error', () => {});
  chrome.stdio[4].setEncoding('utf8').on('data', (d) => {
    const parts = (rest + d).split('\0');
    rest = parts.pop();
    for (const m of parts.map((p) => JSON.parse(p))) {
      if (!m.id) { listeners.forEach((l) => l(m)); continue; }
      const { done, fail } = waiting.get(m.id);
      waiting.delete(m.id);
      if (m.error) fail(new Error(m.error.message)); else done(m.result);
    }
  });
  const send = (method, params = {}, sessionId) => Promise.race([
    new Promise((done, fail) => { waiting.set(++id, { done, fail }); chrome.stdio[3].write(JSON.stringify({ id, method, params, sessionId }) + '\0'); }),
    gone.then(() => { throw new Error('Chrome ended'); }), new Promise((_, fail) => setTimeout(() => fail(new Error('no answer to ' + method)), 60000).unref()),
  ]);
  try {
    console.log('     ' + (await send('Browser.getVersion')).product);
    await send('Browser.setDownloadBehavior', { behavior: 'allow', downloadPath: downloads });
    const opened = [];
    await work({
      async open(options) { const page = await openPage(send, listeners, options); opened.push(page); return page; },
      /* A page that a failure has left open would go on and slow down the next ones. */
      async closeAll() { for (const page of opened.splice(0)) await page.close(); },
      file(name, bytes) { writeFileSync(join(profile, name), bytes); return join(profile, name); },
      /* What the page saves next. */
      async saved(end) {
        for (const stop = Date.now() + 10000; Date.now() < stop; await sleep(30)) {
          const name = existsSync(downloads) && readdirSync(downloads).find((n) => n.endsWith(end));
          if (!name) continue;
          const bytes = new Uint8Array(readFileSync(join(downloads, name)));
          rmSync(join(downloads, name));
          return { name, bytes };
        }
        throw new Error('nothing was saved');
      },
    });
  } finally {
    await send('Browser.close').catch(() => {});
    await Promise.race([gone, sleep(15000)]);
    for (const end = Date.now() + 5000; alive() && Date.now() < end;) await sleep(50);
    const left = alive();
    if (left) { process.kill(-chrome.pid, 'SIGKILL'); await sleep(300); }
    rmSync(profile, { recursive: true, force: true });
    ok(!left && !existsSync(profile), 'Chrome has ended by itself and its profile is gone');
  }
}

async function openPage(send, listeners, { name, width = 1440, height = 900, scale = 1, before = '' }) {
  const { targetId } = await send('Target.createTarget', { url: 'about:blank' }), { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true });
  const call = (method, params) => send(method, params, sessionId), problems = [], requests = [];
  listeners.push(({ sessionId: s, method, params }) => {
    if (s !== sessionId) return;
    if (method === 'Runtime.exceptionThrown') problems.push(params.exceptionDetails.exception?.description || params.exceptionDetails.text);
    if (method === 'Runtime.consoleAPICalled') problems.push('console.' + params.type + ' ' + params.args.map((a) => a.value ?? a.description).join(' '));
    if (method === 'Log.entryAdded') problems.push(params.entry.level + ' ' + params.entry.text);
    if (method === 'Network.requestWillBeSent') requests.push(params.request.url);
  });
  for (const domain of ['Page', 'Runtime', 'Log', 'Network', 'DOM']) await call(domain + '.enable');
  await call('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: scale, mobile: width < 600 });
  if (before) await call('Page.addScriptToEvaluateOnNewDocument', { source: before });
  const evaluate = async (expression) => {
    const { result, exceptionDetails: e } = await call('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true, userGesture: true });
    if (e) throw new Error(name + ': ' + (e.exception?.description || e.text));
    return result.value;
  };
  const until = async (expression, what, seconds = 20) => {
    for (const end = Date.now() + seconds * 1000; Date.now() < end; await sleep(30)) if (await evaluate(expression)) return;
    throw new Error(`${name}: never happened: ${what || expression}. ` + problems.join(' | '));
  };
  const page = {
    name, evaluate, until, problems,
    text: (id) => evaluate(`document.getElementById('${id}').innerText`),
    /* The page renews its table five times a second at most. This does not wait for the next time. */
    async table() { await evaluate('void Object.assign(sdrApp, { fresh: true, dirty: true })'); await page.settled(); return evaluate(`[...document.querySelectorAll('#found tbody tr')].map((tr) => [...tr.cells].map((td) => td.innerText.trim()))`); },
    marks: () => evaluate(`[...document.getElementById('marks').rows].map((tr) => [...tr.cells].slice(1).map((td) => td.innerText))`),
    press: (selector) => evaluate(`document.querySelector('${selector}').click()`),
    /* What a field shows, or whether a switch is on. */
    field: (id) => evaluate(`(() => { const e = document.getElementById('${id}'); return e.type === 'checkbox' ? e.checked : e.value; })()`),
    set: (id, value, event = 'change') => evaluate(`(() => {
      const e = document.getElementById('${id}');
      e[e.type === 'checkbox' ? 'checked' : 'value'] = ${JSON.stringify(value)};
      e.dispatchEvent(new Event('${event}'));
    })()`),
    /* Everything analysed that has been played, and on screen, with the tables. */
    settled: () => until('!sdrApp.source.busy && !sdrApp.busy && !sdrApp.fresh && sdrApp.fall.total > 0', 'the lines are there'),
    async resize(w, h) { await call('Emulation.setDeviceMetricsOverride', { width: w, height: h, deviceScaleFactor: scale, mobile: false }); await page.settled(); await page.frame(); },
    frame: () => evaluate('new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(() => r(true))))'),
    async tab(which) { await page.press(`[data-tab=${which}]`); await until(`sdrApp.tab === '${which}'`); await page.settled(); },
    /* Where the plot is in the window, and what is where in it. */
    place: () => evaluate(`(() => {
      const { left, top } = document.getElementById('screen').getBoundingClientRect(), { x, width, split, y, h } = sdrApp.screen;
      return { left, top, x, width, split, y, h };
    })()`),
    xOf: async (hz) => (await page.place()).left + await evaluate(`sdrApp.xOf(${hz})`),
    mouse: (type, x, y, more = {}) => call('Input.dispatchMouseEvent', { type, x, y, button: type === 'mouseMoved' && !more.buttons ? 'none' : 'left', clickCount: 1, ...more }),
    async click(hz, more = {}) { const x = await page.xOf(hz), y = (await page.place()).top + 60; for (const type of ['mousePressed', 'mouseReleased']) await page.mouse(type, x, y, more); await page.settled(); },
    /* Choose files as if in the dialog of the browser, and wait until they are shown or refused. */
    async choose(...files) {
      const { result: { objectId } } = await call('Runtime.evaluate', { expression: `document.getElementById('file')` });
      await evaluate(`(() => { document.getElementById('status').textContent = ''; globalThis.before = sdrApp.file; })()`);
      await call('DOM.setFileInputFiles', { files, objectId });
      await until(`(sdrApp.file !== before || document.getElementById('status').textContent) && !sdrApp.busy`, files.join(' and ') + ' opened or refused');
      await page.settled();
    },
    async shot(file) { const { data } = await call('Page.captureScreenshot', { format: 'png' }), png = Buffer.from(data, 'base64'); mkdirSync(OUT, { recursive: true }); writeFileSync(join(OUT, file), png); return readPng(png); },
    async finish() {
      same(problems, [], name + ': errors and messages in the console');
      same(requests.filter((u) => !u.startsWith('blob:')), [pathToFileURL(PAGE).href], name + ': requests');
      await page.close();
    },
    close: () => send('Target.closeTarget', { targetId }).catch(() => {}),
  };
  await call('Page.navigate', { url: pathToFileURL(PAGE).href });
  await until('document.readyState === "complete" && !!globalThis.sdrApp', 'the page is ready');
  await page.settled();
  return page;
}

/* The pixels of a PNG with 8 bits per channel. */
function readPng(png) {
  const [width, height] = [png.readUInt32BE(16), png.readUInt32BE(20)], bytes = { 2: 3, 6: 4 }[png[25]], data = [];
  for (let at = 8; at < png.length; at += 12 + png.readUInt32BE(at)) if (png.toString('latin1', at + 4, at + 8) === 'IDAT') data.push(png.subarray(at + 8, at + 8 + png.readUInt32BE(at)));
  const raw = inflateSync(Buffer.concat(data)), row = width * bytes, out = new Uint8Array(row * height);
  for (let y = 0; y < height; y++) {
    const filter = raw[y * (row + 1)];
    for (let x = 0; x < row; x++) {
      const a = x >= bytes ? out[y * row + x - bytes] : 0, b = y ? out[(y - 1) * row + x] : 0, c = x >= bytes && y ? out[(y - 1) * row + x - bytes] : 0, p = a + b - c, [pa, pb, pc] = [a, b, c].map((v) => Math.abs(p - v));
      out[y * row + x] = raw[y * (row + 1) + 1 + x] + [0, a, b, a + b >> 1, pa <= pb && pa <= pc ? a : pb <= pc ? b : c][filter];
    }
  }
  return { width, height, at: (x, y) => [...out.subarray(Math.round(y) * row + Math.round(x) * bytes, Math.round(y) * row + Math.round(x) * bytes + 3)] };
}

/* What must be so on every screen: black between the panels, no panel or field with a colour cast, nothing cut off, nothing on top of something else. */
const LAYOUT = `(() => {
  const bad = [], seen = (e) => e.offsetParent && e.clientWidth, name = (e) => (e.id || e.textContent.trim()).slice(0, 30);
  if (document.documentElement.scrollWidth > innerWidth) bad.push('the page is ' + document.documentElement.scrollWidth + ' px wide');
  for (const e of document.querySelectorAll('h2, p, span, b, small, td, th, output, button, label')) if (seen(e) && !e.closest('#tabs, #plan') && e.scrollWidth > e.clientWidth + 1) bad.push('cut off: ' + name(e));
  const pen = document.createElement('canvas').getContext('2d');
  for (const e of document.querySelectorAll('select')) if (seen(e)) { pen.font = getComputedStyle(e).font; if (pen.measureText(e.selectedOptions[0].text).width > e.clientWidth - 24) bad.push('cut off: ' + e.selectedOptions[0].text); }
  const boxes = [...document.querySelectorAll('header > *, section, .side label, .side button, #harmonics button')].filter((e) => e.offsetParent).map((e) => [e, e.getBoundingClientRect()]);
  boxes.forEach(([a, r], i) => boxes.slice(i + 1).forEach(([b, q]) => { if (!a.contains(b) && r.left < q.right - 1 && q.left < r.right - 1 && r.top < q.bottom - 1 && q.top < r.bottom - 1) bad.push('overlap: ' + name(a) + ' and ' + name(b)); }));
  for (const e of document.querySelectorAll('body, section, header, main, div, select, input, button:not(.primary), label, th')) {
    const [r, g, b, a = 1] = getComputedStyle(e).backgroundColor.match(/[\\d.]+/g).map(Number);
    if (a && !(r === g && g === b)) bad.push('background of ' + name(e) + ': ' + [r, g, b]);
  }
  for (const e of document.querySelectorAll('.track i')) { const mark = e.getBoundingClientRect(), b = e.closest('button').getBoundingClientRect(); if (mark.left < b.left || mark.right > b.right) bad.push('a mark is outside of its button'); }
  if (getComputedStyle(document.body).backgroundColor !== 'rgb(0, 0, 0)') bad.push('the page is not black');
  return bad;
})()`;
/* The same for a view that is there already, on both screens. */
/* What does not fit, in the font of this computer and in DejaVu Sans. That one is much wider, and some computers have nothing else. */
async function misfits(page) {
  const bad = [];
  for (const font of ['', '"DejaVu Sans"']) {
    await page.evaluate(`document.documentElement.style.setProperty('--sans', '${font}')`);
    if (!await page.evaluate(FITS)) bad.push('a scroll bar is needed, or a second row in the header');
    bad.push(...await page.evaluate(LAYOUT));
  }
  await page.evaluate(`document.documentElement.style.removeProperty('--sans')`);
  return bad;
}
async function onBothScreens(page, what) {
  for (const [width, height] of [[1280, 720], [1440, 900]]) {
    await page.resize(width, height);
    same(await misfits(page), [], `${what}: everything fits ${width} x ${height}`);
  }
}
const FITS = `(() => {
  const side = document.querySelector('.side'), head = document.querySelector('header').offsetHeight, most = document.getElementById('status').textContent ? 64 : 40;
  return document.documentElement.scrollHeight <= innerHeight && side.scrollHeight <= side.clientHeight && head < most;
})()`;

/* Numbers as the page writes them. */
const value = (text) => Number(text.replace('−', '-'));

/* ---------- What the page does. Every entry is a section of its own ---------- */

const PAGES = {
  async 'page: three screens'({ open }) {
    for (const [width, height, scale] of [[1440, 900, 1], [1280, 720, 1], [1440, 900, 2]]) {
      const page = await open({ name: `${width} x ${height}` + (scale > 1 ? ' at double density' : ''), width, height, scale });
      if (scale === 1 && width === 1440) same([await page.text('badge'), await page.evaluate(`document.getElementById('planner').offsetParent === null`), await page.evaluate(`innerHeight - document.querySelector('.below').getBoundingClientRect().bottom < 12`)], ['RECORDED: HELTEC V4.3, 31 DEC 2026', true, true], 'the page opens with a real recording, without harmonics, and fills the window');
      for (const tab of ['pair', 'bursts', 'sweep']) {
        await page.tab(tab);
        if (tab === 'sweep') { await page.evaluate('sdrApp.source.at = 12'); await page.until('!sdrApp.playing'); }
        await page.table();
        same(await misfits(page), [], `${page.name}, ${tab}: everything fits`);
        const png = await page.shot(`sdr-${tab}-${width}x${height}${scale > 1 ? '@2x' : ''}.png`), { left, top, x, width: wide, y, h } = await page.place();
        const gaps = [[2, 2], [width - 3, height - 3], [4, height / 2], [width - 4, height / 2], [left - 12, height / 2], [width / 2, 4], [left + 2, top + h / 2]].map(([a, b]) => png.at(a * scale, b * scale));
        ok(gaps.every((c) => c.join() === '0,0,0'), `${page.name}, ${tab}: #000000 around the panels and in the plot, got ${gaps.join(' ')}`);
        const colours = new Set(), counts = { black: 0, bright: 0 };
        for (let a = left + x + 2; a < left + x + wide - 2; a += 2) for (let b = top + y + 2; b < top + h - 2; b += 5) {
          const c = png.at(a * scale, b * scale);
          colours.add(c.join());
          if (Math.max(...c) < 12) counts.black++;
          if (Math.max(...c) > 200) counts.bright++;
        }
        ok(colours.size > 60 && counts.bright > 50 && (tab === 'sweep' || counts.black > 5000), `${page.name}, ${tab}: the waterfall has ${colours.size} colours, ${counts.bright} bright and ${counts.black} black points`);
      }
      await page.finish();
    }

  },

  async 'page: two tunings'({ open, saved }) {
    const page = await open({ name: 'two tunings' });
    await page.tab('pair');
    same(await page.text('badge'), 'SYNTHETIC: NOT LIVE RADIO', 'two tunings: the badge');
    same([await page.text('plan-rf'), await page.text('plan-how')], ['433.920 MHz', '1/6 of LO 2581 and 2626'], 'two tunings: the plan');
    const bands = ['1/6 363-492', '2/6 713-972', '3/6 1071-1461', '5/6 1800-2460', '1× 2139-2952', '11/6 3922-5412', '3× mirrored 6417-8856'];
    same(await page.evaluate(`[...document.querySelectorAll('#harmonics button')].map((b) => b.innerText.split(/\\s+/).join(' '))`), bands, 'two tunings: the bands');
    await page.press('#play');
    await page.settled();
    const lines = await page.table(), real = lines.filter((r) => r[3].startsWith('real')), others = lines.filter((r) => !r[3].startsWith('real'));
    const sent = [430.9, 432.3, 433.92, 435, 436.6], all = lines.map((r) => r.join(' ')).join(' | ');
    ok(real.length === 5 && real.every((r) => sent.some((f) => Math.abs(value(r[0]) - f) < 0.1)), 'two tunings: the five real signals are found: ' + all);
    ok(others.length > 4 && ['spur', 'image'].every((what) => others.some((r) => r[3].startsWith(what))), 'two tunings: the rest is not called real: ' + all);
    /* The strongest image is at 434.393 MHz. In the waterfall it is grey, and coloured if only the first tuning is shown. The real one at 432.3 MHz has a colour in both. */
    /* The brightest pixel of a line in the waterfall. */
    const pixel = async (hz) => {
      await page.frame();
      const png = await page.shot('sdr-two-tunings.png'), { top, y } = await page.place(), x = await page.xOf(hz), bright = (c) => Math.max(...c);
      return [-2, -1, 0, 1, 2].map((d) => png.at(x + d, top + y + 60)).reduce((a, b) => (bright(b) > bright(a) ? b : a));
    };
    const colourful = (c) => Math.max(...c) - Math.min(...c) > 60, image = 434.393e6, signal = 432.3e6;
    const kept = [await pixel(image), await pixel(signal)];
    await page.press('[data-show=first]');
    const first = [await pixel(image), await pixel(signal)];
    await page.press('[data-show=second]');
    const second = [await pixel(image), await pixel(signal)];
    ok(!colourful(kept[0]) && Math.max(...kept[0]) < 90 && colourful(kept[1]) && first.every(colourful) && !colourful(second[0]) && colourful(second[1]), `two tunings: colours of the image and of a real signal, in both ${kept}, LO 1 ${first}, LO 2 ${second}`);
    const [ghost, clean] = await page.evaluate(`(() => { sdrApp.show = 'kept'; const t = sdrApp.source.traces(), k = Math.round((${image} - sdrApp.source.from) / sdrApp.source.step); return [t[0].levels[k], t.at(-1).levels[k]]; })()`);
    ok(ghost - clean > 20, `two tunings: the curve in front has the image ${(ghost - clean).toFixed(0)} dB weaker`);
    await page.press('[data-show=kept]');
    await page.press('#play');

    for (const [n, mhz, how] of [[1, '868.300', '2/6 of LO 2594 and 2616'], [6, '7320.000', '3× of LO 2439 and 2441'], [3, '1842.500', '5/6 of LO 2207 and 2215']]) {
      await page.evaluate(`document.querySelectorAll('#harmonics button')[${n}].click()`);
      await page.settled();
      same([await page.text('plan-rf'), await page.text('plan-how')], [mhz + ' MHz', how], 'planner: button ' + (n + 1));
      const rows = await page.table();
      ok(rows.some((r) => r[3].startsWith('real') && Math.abs(value(r[0]) - Number(mhz)) < 0.3), `planner: ${mhz} MHz is found: ` + rows.slice(0, 3).join(' | '));
    }
    await page.set('wanted', '3500');
    same([await page.text('status'), await page.field('wanted')], ['3500 MHz is out of reach with this PLL.', '1842.5'], 'planner: 3500 MHz is refused, and nothing changes');
    await page.set('tuner', 2);
    await page.settled();
    ok((await page.text('plan-how')).startsWith('5/6 of LO 24'), 'planner: with the PLL of the data sheet it goes to the middle of what that reaches: ' + await page.text('plan-rf') + ', ' + await page.text('plan-how'));
    /* Nothing from outside came in through a fraction on the ESP32-C5 that was measured. So its range must not offer that. */
    await page.set('tuner', 4);
    await page.evaluate(`document.querySelectorAll('#harmonics button')[0].click()`);
    await page.settled();
    same(await page.evaluate(`[...document.querySelectorAll('#harmonics button')].map((b) => b.innerText.split(/\\s+/).join(' '))`), ['1/6 no reception', '2/6 no reception', '3/6 no reception', '5/6 no reception', '1× 2096-2826', '11/6 no reception', '3× no reception'], 'planner: the range of an ESP32-C5 offers only what it received');
    const silent = await page.table();
    ok((await page.text('plan-how')).endsWith(': no reception so far') && !silent.some((r) => r[3].startsWith('real')), 'planner: and with it nothing computed comes in through 1/6: ' + silent.map((r) => r.join(' ')).join(' | '));
    await page.evaluate(`document.querySelectorAll('#harmonics button')[4].click()`);
    await page.settled();
    ok((await page.table()).some((r) => r[3].startsWith('real')), 'planner: but directly it does');
    await page.press('#save');
    const csv = await saved('spectrum.csv'), csvRows = Buffer.from(csv.bytes).toString().trim().split('\n');
    ok(csv.name.startsWith('synthetic-') && csvRows.length === 2049 && csvRows[0] === 'MHz,LO 1 dBFS,LO 2 dBFS,in both dBFS', 'two tunings: saved as a table that says it is synthetic: ' + csv.name);
    await page.finish();
  },

  async 'page: bursts, cursors, zoom and colours'({ open, file, saved }) {
    const page = await open({ name: 'bursts' });
    await page.tab('bursts');
    same(await page.text('badge'), 'SYNTHETIC: NOT LIVE RADIO', 'bursts: the badge');
    await page.until(`sdrApp.source.groups.length > 1 && sdrApp.source.seconds > 5`, 'a few groups of slots');
    const slots = (await page.table())[1];
    ok(slots[1] === '20' && Math.abs(parseFloat(slots[2]) - 27.5) < 0.06 && Math.abs(parseFloat(slots[3]) - 60) < 0.04 && /^4FSK, ±1\.9\d kHz, 4,(799|80\d) symbols\/s$/.test(slots[5]), 'bursts: timing and deviation of the slots: ' + slots.join(' | '));
    const [begun, later] = await page.evaluate(`(async () => {
      const { source } = sdrApp, { tick } = source, wait = (ms) => new Promise((r) => setTimeout(r, ms)), at = [];
      source.tick = (seconds) => tick.call(source, seconds, 0); /* as if this computer got nothing done */
      for (const ms of [100, 300]) { await wait(ms); at.push(source.at); }
      delete source.tick;
      return at;
    })()`);
    same(later, begun, 'bursts: what is played waits for a slow computer, or that would never catch up');
    same((await page.marks()).map((r) => r.slice(0, 2)), [['433.95125', '+31.25'], ['433.90750', '−12.50'], ['−0.04375', '−43.75']], 'bursts: cursors and their distance');
    await page.press('#play');
    const { left, top, x: from, width: wide, y: down, h } = await page.place(), hzAt = (px) => 433.92e6 - 125e3 + (px - left - from) / wide * (250e3 - 250e3 / 1024);
    await page.click(433.86375e6);
    await page.click(434.00125e6, { modifiers: 8 });
    const [one, two, both] = await page.marks(), px = 250 / wide;
    ok(Math.abs(value(one[0]) - 433.86375) < px / 1e3 && Math.abs(value(two[0]) - 434.00125) < px / 1e3 && Math.abs(value(both[1]) - 137.5) < 2 * px, 'bursts: a click sets cursor 1, with Shift cursor 2: ' + [one, two, both].join(' | '));
    await page.until(`sdrApp.source.groups.length > 0`);
    ok(/^FM, ±2\.\d+ kHz, tone 1\.40 kHz$/.test((await page.table())[0][5]), 'bursts: cursor 1 now measures the FM channel: ' + (await page.table())[0]);
    const px700 = left + from + 0.7 * wide;
    await page.mouse('mouseMoved', px700, top + 80);
    await page.frame();
    const zoomed = () => page.evaluate('[sdrApp.viewed().from, sdrApp.viewed().to]'), before = await zoomed();
    for (let k = 0; k < 3; k++) await page.mouse('mouseWheel', px700, top + 80, { deltaX: 0, deltaY: -200 });
    await page.frame();
    const after = await zoomed(), under = ([a, b]) => a + (px700 - left - from) / wide * (b - a);
    ok((after[1] - after[0]) / (before[1] - before[0]) < 0.2 && Math.abs(under(after) - hzAt(px700)) < 300, `bursts: the wheel zooms around the pointer: ${before} to ${after}`);
    await page.mouse('mousePressed', px700, top + 80);
    await page.mouse('mouseMoved', px700 - 100, top + 80, { buttons: 1 });
    await page.mouse('mouseReleased', px700 - 100, top + 80);
    const moved = await zoomed();
    near(moved[0] - after[0], 100 / wide * (after[1] - after[0]), 60, 'bursts: dragging moves what is on screen');
    await page.press('#to-peak');
    await page.frame();
    ok(Math.abs(value((await page.marks())[0][0]) - 433.95125) < 0.003, 'bursts: cursor 1 goes to the strongest line on screen: ' + (await page.marks())[0]);
    await page.press('#whole');
    await page.mouse('mouseMoved', left + from + wide / 2, top + down + (h - down) / 2);
    await page.frame();
    const inferno = await page.shot('sdr-bursts-pointer.png');
    for (const [name, wanted] of [['viridis', (c) => c[1] > c[0] + 40], ['vivid', (c) => c[0] > 150 && c[2] < 120]]) {
      await page.set('palette', name);
      await page.frame();
      const png = await page.shot(`sdr-bursts-${name}.png`), found = new Set();
      let hits = 0;
      for (let y = top + down + 3; y < top + h - 3; y += 3) for (let x = left + from + 3; x < left + from + wide - 3; x += 3) { const c = png.at(x, y); if (Math.max(...c) > 90) { found.add(c.join()); if (wanted(c)) hits++; } }
      ok(hits > 200 && found.size > 20, `bursts: ${name} colours the same waterfall, ${hits} points`);
    }
    await page.set('top', -60, 'input');
    await page.set('floor', -65, 'input');
    await page.frame();
    same([await page.text('top-out'), await page.text('floor-out')], ['−55 dBFS', '−65 dBFS'], 'bursts: floor and ceiling stay 10 dB apart');
    await page.press('#auto');
    await page.frame();
    const levels = await page.evaluate('[sdrApp.floor, sdrApp.top]');
    ok(levels[0] > -88 && levels[0] < -70 && levels[1] > -30 && levels[1] < -10, 'bursts: automatic levels: ' + levels);
    for (const [id, values] of [['size', [256, 512, 2048, 1024]], ['window', ['hann', 'blackman-harris']], ['average', [1, 64, 16]], ['speed', [10, 500, 100]]]) for (const v of values) { await page.set(id, v); await page.settled(); }
    ok(await page.evaluate('sdrApp.fall.total > 200 && sdrApp.source.size === 1024 && sdrApp.source.mean.count === 16'), 'bursts: every choice of FFT, window, average and speed fills the screen again');
    await page.set('centre', '433.95');
    await page.settled();
    const shifted = await page.evaluate(`(() => { const { levels } = sdrApp.source.traces()[0], k = levels.indexOf(Math.max(...levels)); return sdrApp.source.from + k * sdrApp.source.step; })()`);
    near(shifted, 433.95125e6, 3000, 'bursts: tuned elsewhere, the signals stay at their frequencies');
    await page.press('#save');
    const { name: burstName, bytes: burstBytes } = await saved('.ebm1'), again = Core.readFile(burstBytes);
    ok(burstName.startsWith('synthetic-') && again.samples > 500000 && again.missing === 0 && again.ended, 'bursts: saved as EBM1 under a name that says what it is: ' + burstName);
    ok(inferno.width === 1440, 'bursts: pointer drawn');
    await page.choose(file(burstName, burstBytes));
    same([await page.text('status'), await page.text('badge'), await page.field('centre'), await page.field('rate'), await page.field('swap')], ['', 'FILE', '433.95', '250000', false],
      'bursts: opened again, its name tells the frequency and the rate');
    await page.click(433.95125e6);
    const same20 = (await page.table()).find((r) => r[1] === '20') || [];
    ok(Math.abs(parseFloat(same20[2]) - 27.5) < 0.06 && Math.abs(parseFloat(same20[3]) - 60) < 0.04 && /^4FSK/.test(same20[5]), 'bursts: and the slots are where they were: ' + same20.join(' | '));
    await page.set('tuner', 3);
    await page.tab('pair');
    same([await page.text('plan-rf'), (await page.text('plan-how')).slice(0, 9)], ['922.100 MHz', '1/6 of LO'], 'planner: a PLL that does not get to 433.92 MHz, chosen elsewhere, leads to the middle of what it reaches');
    await page.finish();
  },

  async 'page: recorded sweeps'({ open, saved }) {
    const page = await open({ name: 'sweeps' });
    await page.tab('sweep');
    await page.until('!sdrApp.playing', 'all runs are shown');
    await page.settled();
    same([await page.text('badge'), await page.text('facts')], ['RECORDED: HELTEC V4.3, 31 DEC 2026', 'run 12 of 12, 15:02 UTC, from flash'], 'sweeps: the badge');
    const parts = [['301', '272', '34 to 1448 MHz'], ['61', '61', '400 to 406 MHz'], ['51', '51', '433 to 438 MHz'],
      ['131', '131', '863 to 928 MHz, amplifier on'], ['131', '131', '863 to 928 MHz, amplifier off'], ['131', '131', '902 to 928 MHz']];
    same((await page.table()).map((r) => [r[0], r[1], r[4]]), parts, 'sweeps: the parts of the last run');
    await page.press('#found tbody tr:nth-child(4)');
    await page.settled();
    const range = await page.evaluate('[sdrApp.viewed().from, sdrApp.viewed().to, sdrApp.fall.total]');
    ok(range[0] > 862e6 && range[1] < 929e6 && range[2] === 12, 'sweeps: a click on a part shows it for all runs: ' + range);
    await page.press('#to-peak');
    await page.frame();
    const last = Core.windowsOf(Core.readFile(recorded[11].bytes).sweeps[1])[2], best = last.reduce((a, b) => (b.mean > a.mean ? b : a));
    same((await page.marks())[0].filter(Boolean).map(value).map((v, k) => (k ? v : Math.round(v))), [Math.round(best.hz / 1e6), best.mean], 'sweeps: the highest mean is where the recording has it');
    await page.press('#save');
    const table = Buffer.from((await saved('sweeps.csv')).bytes).toString().trim().split('\n');
    same(table.length, 1 + 12 * (301 + 505), 'sweeps: saved as a table with every point');
    await page.finish();
  },

  async 'page: files'({ open, file, saved }) {
    const page = await open({ name: 'files' });
    const rate = 125000, tone = transmitter(rate, 1, () => [0.4, 12500 + 0.001], -50), made = file('tone.ebm1', stream(tone, '16 bits')), wave = stream(tone, '4 bits');
    for (const [path, frames] of [[made, '125 frames, 0 lost'], [file('tone.u8', FORMATS['unsigned bytes'](tone)[3]), '4 frames, 0 lost'], [file('packed.ebm', wave), '125 frames, 0 lost']]) {
      await page.choose(path);
      ok((await page.text('status')).startsWith('Set the samples per second'), basename(path) + ': the page asks for the rate');
      await page.set('rate', rate);
      await page.set('centre', '100');
      await page.settled();
      await page.press('#to-peak');
      await page.frame();
      const [[f, off, level]] = await page.marks();
      ok(Math.abs(value(f) - 100.0125) < 0.0002 && Math.abs(value(off) - 12.5) < 0.2 && Math.abs(value(level) + 8) < 1 && (await page.text('facts')).endsWith(frames), `${basename(path)}: ${f} MHz, ${off} kHz, ${level} dBFS, ${await page.text('facts')}`);
      same([await page.text('badge'), await page.evaluate(`document.querySelector('[data-tab=file]').innerText`)], ['FILE', basename(path)], 'files: badge and tab');
    }
    await page.set('swap', true);
    await page.settled();
    await page.press('#to-peak');
    await page.frame();
    ok(Math.abs(value((await page.marks())[0][1]) + 12.5) < 0.2, 'files: with I and Q swapped it is on the other side');
    const broken = stream(tone, '16 bits').slice(), lost = concat(Array.from({ length: 125 }, (_, k) => frame(k, ...FORMATS['16 bits'](tone.subarray(2000 * k, 2000 * k + 2000)))).filter((_, k) => k !== 50 && k !== 51));
    for (let at = 40; at < broken.length; at += 200) broken[at] ^= 1;
    for (const [name, bytes, reason] of [
      ['broken.ebm1', broken, 'every EBM1 frame in it is damaged'], ['empty.u8', new Uint8Array(10), 'it is too short to hold samples'],
      ['cut.ebm1', broken.subarray(0, 900), 'its only EBM1 frame is cut off'],
    ]) {
      await page.choose(file(name, bytes));
      same([await page.text('status'), await page.evaluate('sdrApp.source.recording.length')], [`${name} was not opened: ${reason}.`, 125000], 'files: a refused file, and the one before stays');
    }
    await page.choose(file('lost.ebm1', lost));
    ok((await page.text('facts')).endsWith('123 frames, 2 lost') && (await page.text('status')).startsWith('lost.ebm1 breaks off, its end is missing.'), 'files: lost frames and a missing end are reported: ' + await page.text('facts'));

    /* What c5_iq_probe says ahead of its samples. What its path for 2.4 GHz receives is mirrored. */
    const told = concat([Buffer.from('TUNED f_mhz=2412 off_khz=20 b=0 lock=1 tx=0\nIQ4 m=7 grid_cyc=960 dc_i_q4=0\nEBM1_BEGIN 244 2048 0\n'), stream(transmitter(250000, 1, () => [0.4, -30000], -50), '4 bits', 1024)]);
    let probed = { name: 'probe.raw', bytes: told };
    for (const what of ['with the text of the program', 'saved from the page']) {
      await page.choose(file(probed.name, probed.bytes));
      await page.press('#to-peak');
      await page.frame();
      const off = Math.round(value((await page.marks())[0][1]));
      same([await page.text('status'), await page.field('centre'), await page.field('rate'), await page.field('swap'), off], ['', '2412.02', '250000', true, 30], 'files: a recording of an ESP32-C5 ' + what);
      await page.press('#save');
      probed = await saved('.ebm1');
      same(probed.name, 'probe-2412.02MHz-250000-mirrored' + (what.startsWith('saved') ? '-2412.02MHz-250000-mirrored' : '') + '.ebm1', 'files: its name says so');
    }

    /* A receiver that has I and Q the other way round. The name of a saved recording keeps what has been set here. */
    let mirror = { name: 'mirror.ebm1', bytes: stream(transmitter(250000, 1, () => [0.4, -30000], -50), '4 bits', 1024) };
    for (const what of ['set by hand', 'saved from the page']) {
      await page.choose(file(mirror.name, mirror.bytes));
      if (what === 'set by hand') { await page.set('centre', '868.32'); await page.set('swap', true); await page.settled(); }
      await page.press('#to-peak');
      await page.frame();
      const off = Math.round(value((await page.marks())[0][1])), asked = what === 'set by hand' ? 'Set the samples per second: the file does not say.' : '';
      same([await page.text('status'), await page.field('centre'), await page.field('rate'), await page.field('swap'), off], [asked, '868.32', '250000', true, 30], 'files: a mirrored recording, ' + what);
      await page.press('#save');
      mirror = await saved('.ebm1');
      same(mirror.name, 'mirror-868.32MHz-250000-mirrored' + (what.startsWith('saved') ? '-868.32MHz-250000-mirrored' : '') + '.ebm1', 'files: its name says so');
    }

    /* Noise for 1 s, 2 s without a sample, and again noise, so shortly that silence would still count in a mean of the last lines. */
    const hiss = transmitter(rate, 1.064, () => [0, 0], -50), pieces = Array.from({ length: 133 }, (_, k) => frame(k < 125 ? k : k + 250, ...FORMATS['16 bits'](hiss.subarray(2000 * k, 2000 * k + 2000))));
    await page.choose(file('gap.ebm1', concat([...pieces, closing(383, 383000, 250)])));
    await page.set('rate', rate);
    await page.set('centre', '100');
    await page.settled();
    await page.click(100.02e6);
    const plot = await page.place(), blank = (await page.shot('sdr-gap.png')).at(plot.left + plot.x + plot.width / 3, plot.top + plot.y + 100 * await page.evaluate('sdrApp.screen.row'));
    same([await page.evaluate('sdrApp.fall.lines.filter((l) => l.blank).length'), blank], [100, [0x34, 0x10, 0x10]], 'files: lost samples leave a mark in the waterfall, 100 lines for 2 s');
    same(await page.table(), [['No burst here yet']], 'files: and the noise after them is no burst');
    const bright = await page.evaluate(`(() => { const all = sdrApp.fall.lines.filter((l) => !l.blank).flatMap((l) => [...l.levels]); return all.filter((v) => v > sdrApp.floor).length / all.length; })()`);
    ok(bright < 0.1, `files: automatic levels keep noise black, all but ${(100 * bright).toFixed(1)} %`);
    await page.choose(file('silence.ebm1', stream(new Float32Array(40000), '16 bits')));
    ok(await page.evaluate('Number.isFinite(sdrApp.floor) && Number.isFinite(sdrApp.top)'), 'files: silence has no level, and the scale stays');

    /* Somebody has given sx1262_rx other windows, and its PLL locks at every 60th point only. */
    const steps = (first, last, step) => Array.from({ length: Math.round((last - first) / step) + 1 }, (_, k) => [first + k * step, 200 - k % 7, 190 - k % 5]);
    const lonely = steps(100, 1300, 1).map((p, k) => [...p, k % 60 === 10 ? 0 : 0x40]);
    await page.choose(file('changed.raw', concat([sweepOf(lonely), Buffer.from('\nEBM1_WIN_BEGIN=00000080\n'), sweepOf([...steps(315, 316, 0.1), ...steps(430, 440, 0.5)])])));
    await page.until('!sdrApp.playing');
    const names = ['100 to 1300 MHz', '315 to 316 MHz', '430 to 440 MHz'];
    same((await page.table()).map((r) => [r[0], r[4]]), [['1201', names[0]], ['11', names[1]], ['21', names[2]]], 'files: sweeps with other windows have the right names');
    const sweep = await page.shot('sdr-single-points.png'), area = await page.place(), yellow = ([r, g, b]) => r > 150 && g > 130 && b < 90;
    const drawn = await Promise.all([110, 650, 1250].map(async (mhz) => {
      const x = await page.xOf(mhz * 1e6);
      return [-1, 0, 1].some((d) => Array.from({ length: area.split - 24 }, (_, k) => sweep.at(x + d, area.top + 22 + k)).some(yellow));
    }));
    same(drawn, [true, true, true], 'files: a point is drawn even if the PLL locked at none of its neighbours');
    same(await page.evaluate(`[...document.getElementById('range').options].map((o) => o.text)`), names, 'files: and so has the choice between them');
    await page.set('range', 2);
    await page.settled();
    ok(await page.evaluate('sdrApp.viewed().from > 429e6 && sdrApp.viewed().to < 441e6'), 'files: and each of them can be shown');

    await page.set('tuner', 3); /* a PLL that does not get to 433.92 MHz must not matter for two recordings */
    /* Two recordings at two tunings: a carrier at 868.3 MHz that comes in through 2/6, and a spur. The console of the program named the tunings in one case. */
    const lo = [2604.72e6, 2605.08e6], look = (pll) => {
      const iq = new Float32Array(100000);
      for (let k = 0; k < 50000; k++) for (const [hz, a] of [[868.3e6 - pll / 3, 0.1], [9000, 0.3]]) {
        iq[2 * k] += a * Math.cos(TURN * hz * k / 250000) + 1e-3 * gauss();
        iq[2 * k + 1] += a * Math.sin(TURN * hz * k / 250000) + 1e-3 * gauss();
      }
      return stream(iq, '16 bits');
    };
    await page.choose(...lo.map((pll, k) => file(`lo${k + 1}.ebm1`, look(pll))));
    same(await page.text('status'), 'Set LO 1, LO 2 and the samples per second: the files do not say.', 'files: what two recordings do not say about themselves');
    same([await page.table(), await page.evaluate('sdrApp.source.traces().map((t) => t.name)')],
      [[['These tunings have no band in common. Check LO 1, LO 2 and the samples per second.']], ['Peak', 'LO 1']], 'files: without the tunings nothing is ruled out');
    await page.set('rate', 250000);
    for (const k of [0, 1]) await page.set('lo-' + (k + 1), lo[k] / 1e6);
    await page.evaluate(`document.querySelectorAll('#harmonics button')[1].click()`);
    await page.settled();
    const pair = await page.table();
    same(pair.map((r) => [r[0], r[3]]), [['868.300', 'moves like 2/6: real, or a spur of the PLL'], ['868.249', 'spur of the chip: it does not move']], 'files: two recordings tell the signal from the spur');
    same(await misfits(page), [], 'files: everything fits, also if the tunings are not in the range of the PLL that is set');
    await page.shot('sdr-two-files.png');
    await page.set('swap', true);
    await page.frame();
    same(await page.evaluate(`document.querySelector('#harmonics [aria-pressed=true]').innerText.split(/\\s+/).slice(0, 2)`), ['2/6', 'mirrored'], 'files: read the other way round, they are mirrored, and the planner says so');
    await page.choose(...lo.map((pll) => file(`take-${pll / 1e6}MHz-250000.ebm1`, look(pll))));
    same([await page.text('status'), ...await page.evaluate('[sdrApp.source.plan.k, sdrApp.source.rate, ...sdrApp.source.plan.pll]')], ['', 6, 250000, ...lo], 'files: the names of two recordings can tell their tunings');
    await page.finish();
  },

  async 'page: a simulated board with sdr_dsp_bench'({ open, saved }) {
    const page = await open({ name: 'sdr_dsp_bench', before: withBoard('bench') });
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'live' && !sdrApp.busy`);
    await page.frame();
    same([await page.text('badge'), await page.evaluate('fakeBoard.sent.length'), await page.text('run')], ['PORT OPEN: NO DATA YET', 0, 'Start'], 'board: nothing is sent before Start, and an open port is not called live');
    await page.press('#run');
    await page.until('sdrApp.board.receiver.frames > 400', 'frames arrive');
    same(await page.evaluate('fakeBoard.sent'), [0x47, 4, 0, 0, 0, 0, 2, 0, 3, 0xd0, 0x90, 1, 5, 0xf5, 0xe1, 0], 'board: G, then the commands of rtl_tcp');
    same([await page.text('badge'), await page.evaluate(`document.getElementById('run').hidden`)], ['LIVE: COMPUTED ON THE CHIP, NO RADIO', true], 'board: the badge does not claim a radio');
    await onBothScreens(page, 'board');
    const fm = (await page.table())[0];
    ok(fm[1] === 'on' && /^FM, ±2\.(4[6-9]|5[0-4]) kHz, tone 1\.25 kHz$/.test(fm[5]), 'board: the station has the deviation and the tone of the firmware: ' + fm.join(' | '));
    /* Stop the board, wait for what is on its way, and compare every byte with what it sent. */
    const lossless = `(async () => {
      fakeBoard.stop();
      await new Promise((r) => setTimeout(r, 200));
      const { missing, damaged } = sdrApp.board.receiver, kept = sdrApp.board.source.recording.parts.map((p) => p.frame.payload), sent = fakeBoard.frames.slice(-kept.length);
      return [missing, damaged, kept.length > 300 && kept.every((p, k) => p.length === sent[k].length && p.every((v, j) => v === sent[k][j]))];
    })()`;
    same(await page.evaluate(lossless), [0, 0, true], 'board: no frame lost, none damaged, and every byte as it was sent');
    await page.shot('sdr-board-simulated.png');
    await page.until(`document.getElementById('badge').innerText.startsWith('NO DATA FOR')`, 'the badge notices that nothing comes any more', 8);
    await page.set('board-rate', 400000);
    await page.until('sdrApp.board.source.recording.length > 600000', '400,000 samples per second', 10);
    const lag = await page.evaluate('(sdrApp.board.source.recording.length - sdrApp.board.source.done) / 400000');
    ok(lag < 0.25 && await page.evaluate('sdrApp.board.receiver.missing') === 0, `board: at 400,000 samples per second the display is ${lag.toFixed(3)} s behind, and nothing is lost`);
    const plot = await page.place(), twice = [plot.left + plot.x + 0.25 * plot.width, plot.top + 70];
    for (const count of [1, 2]) for (const type of ['mousePressed', 'mouseReleased']) await page.mouse(type, ...twice, { clickCount: count });
    await page.until('sdrApp.board.source.recording.length > 300000', 'the board is tuned', 10);
    const [, [, tunedTo]] = await page.evaluate('fakeBoard.commands.slice(-2)');
    near(tunedTo, 99.9e6, 2000, 'board: a double click tunes there');
    const before = await page.evaluate(`(() => { const { levels } = sdrApp.source.traces()[0], k = Math.round((${tunedTo} - sdrApp.source.from) / sdrApp.source.step); return Math.max(...levels.slice(k - 5, k + 6)); })()`);
    ok(before < -30, `board: nothing from before is left, or the station would also be in the middle: ${before.toFixed(0)} dBFS`);
    const centreOfPower = await page.evaluate(`(() => {
      const { levels } = sdrApp.source.traces().at(-1), { from, step } = sdrApp.source;
      let all = 0, sum = 0;
      levels.forEach((v, k) => { const p = 10 ** (v / 10); all += p; sum += p * (from + k * step); });
      return sum / all;
    })()`);
    near(centreOfPower, 100e6, 1500, 'board: the station stays at 100 MHz');
    await page.set('centre', '5000');
    same([await page.text('status'), 1e6 * await page.field('centre')], ['This program can be tuned up to 4294 MHz.', tunedTo], 'board: what does not fit into a command is refused');
    await page.evaluate('fakeBoard.lose = 3');
    await page.until('sdrApp.board.receiver.missing === 3', 'three lost frames are counted');
    await page.until(`document.getElementById('facts').innerText.endsWith('3 lost')`);
    await page.evaluate(`fakeBoard.say('WHO1 {"schema_version":1,"chip":"esp32s3","firmware_id":"ebm-s3-live-scope","sdk_version":"none"}\\n')`);
    await page.until(`document.getElementById('status').innerText.startsWith('This board runs ebm-s3-live-scope.')`, 'some other program is named');
    await page.evaluate('fakeBoard.squeeze = true');
    await page.until(`document.getElementById('status').innerText.includes('compressed samples')`, 'a frame that is no I and Q is named');
    const going = await page.evaluate('sdrApp.source.done');
    await page.until(`sdrApp.source.done > ${going} + 50000`, 'and the page goes on');
    await page.evaluate('fakeBoard.unplug()');
    await page.until(`document.getElementById('status').innerText === 'The board is gone.'`, 'a pulled cable is noticed');
    await page.settled();
    const facts = await page.text('facts');
    ok(/, [\d,]+ frames, 3 lost$/.test(facts), 'board: the session keeps its counts: ' + facts);
    same([await page.text('badge'), await page.evaluate('sdrApp.tab'), await page.evaluate('fakeBoard.opened')], ['RECORDED: COMPUTED ON THE CHIP', 'file', 0], 'board: what it sent is now a recording');
    await page.press('#save');
    const { bytes: session } = await saved('.ebm1'), back = Core.readFile(session);
    ok(back.missing === 3 && back.samples === await page.evaluate('sdrApp.source.recording.parts.length') * 994, `board: the session is saved, with its gap: ${back.samples} samples, ${back.missing} frames missing`);
    await page.evaluate('fakeBoard.mute = true');
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'live' && !sdrApp.busy`);
    await page.evaluate('fakeBoard.unplug()');
    const lostAtOnce = process.platform === 'linux' ? 'The port closed at once. After esptool on Linux, run stty -F PORT min 1 and connect again.' : 'The board is gone.';
    await page.until(`document.getElementById('status').innerText === ${JSON.stringify(lostAtOnce)}`, 'a port that is lost at once gets the advice for Linux');
    await page.tab('file');
    same(await page.text('facts'), facts, 'board: a port that is lost at once gets the advice for Linux, and the session before keeps its counts');
    await page.finish();
  },

  async 'page: a simulated ESP32-C5 with live_sdr'({ open }) {
    const page = await open({ name: 'live_sdr', before: withBoard('live') }), sent = () => page.evaluate('fakeBoard.commands.splice(0)'), hears = (mhz) => `(() => { const s = sdrApp.board.source, t = s.traces()[0]; return s.recording.length > 30000 && !!t && Math.abs(s.from + s.step * t.levels.indexOf(Math.max(...t.levels)) - ${mhz}e6) < 4000; })()`;
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'live' && !sdrApp.busy`);
    await page.press('#run');
    await page.until(hears(2437.03), 'the page finds out that this is a receiver, tunes it, and the station is where it belongs');
    same([(await sent()).slice(3), await page.text('badge'), await page.field('centre'), await page.field('gain')], [[[4, 496], [2, 250000], [64, 0], [1, 2437e6]], 'LIVE: ESP32-C5 RECEIVER', '2437', '496'], 'live_sdr: it is recognized, and begins at 2437 MHz with full gain');
    await onBothScreens(page, 'live_sdr');
    await page.set('centre', '5280');
    await page.until(hears(5280.02), 'the station at 5 GHz');
    same([await sent(), await page.text('status')], [[[4, 496], [2, 250000], [64, 1], [1, 5280e6 - 2 ** 32]], ''], 'live_sdr: the upper part of 5280 MHz goes ahead');
    await page.shot('sdr-live-sdr-simulated.png');
    await page.set('gain', 71);
    await page.set('board-rate', 480000);
    await page.until(hears(5280.02), 'the same at 480,000 samples per second');
    same([await sent(), await page.evaluate('sdrApp.board.receiver.missing')], [[[4, 71], [4, 71], [2, 480000], [64, 1], [1, 5280e6 - 2 ** 32]], 0], 'live_sdr: gain and rate');
    for (const mhz of [3000, 7000]) {
      await page.set('centre', String(mhz));
      await page.until(`document.getElementById('status').innerText === 'live_sdr receives from 2096 to 2826 MHz and from 4730 to 6364 MHz.'`, `why there is nothing at ${mhz} MHz`);
    }
    await page.set('centre', '2437');
    await page.until(hears(2437.03), 'the station again after that');
    same(await page.text('status'), '', 'live_sdr: and the message is gone');
    /* The page is loaded again while the board still streams, tuned to something else. */
    await page.set('centre', '5280');
    await page.until(hears(5280.02), 'the station at 5 GHz again');
    await page.evaluate('fakeBoard.stays = true');
    await page.press('#connect');
    await page.until('sdrApp.board.port === null && !sdrApp.busy', 'disconnected');
    await page.press('#connect');
    await page.until(hears(2437.03), 'a stream that is already there gets the settings of the page');
    same([await page.text('badge'), await page.field('centre')], ['LIVE: ESP32-C5 RECEIVER', '2437'], 'live_sdr: what was there before is not called computed, and not shown at a wrong frequency');
    await page.evaluate(`fakeBoard.stop(); fakeBoard.say('ENDED too hot frames=9 lost=0 waiting=1 late=0 spare=9 clipped=0 temp_c_x100=6510 tx=0\\n')`);
    await page.until(`document.getElementById('status').innerText === 'The board has switched its radio off for good, because it is too hot. Load live_sdr again.'`, 'the page says why it has ended');
    await page.finish();
  },

  async 'page: a simulated Heltec with sx1262_rx'({ open }) {
    const runs = recorded.slice(0, 2).map(({ bytes }) => { const second = Buffer.from(bytes).indexOf('EBM1', 2520); return [bytes.subarray(0, second), bytes.subarray(second)].map((b) => Buffer.from(b).toString('base64')); });
    for (const where of ['flash', 'ram']) {
      const page = await open({ name: 'sx1262_rx from ' + where, before: withBoard('sweep-' + where, runs) });
      await page.press('#connect');
      await page.until('sdrApp.board.runs.length === 1 && sdrApp.board.runs[0].parts.length === 6', 'a run arrives');
      await page.settled();
      same([await page.text('badge'), (await page.table()).map((r) => Number(r[0])), await page.evaluate('fakeBoard.sent.length')], ['LIVE: SX1262 RECEIVER', [301, 61, 51, 131, 131, 131], 0], where + ': the page recognizes the program and shows its run');
      if (where === 'ram') {
        await page.until(`document.getElementById('badge').innerText.startsWith('NO DATA FOR')`, 'the run is over', 8);
        const buttons = await page.evaluate(`[document.getElementById('run').hidden, document.getElementById('again').disabled]`);
        same([buttons, await page.evaluate('fakeBoard.signals')], [[true, true], []], 'ram: no button for a restart, which would start the firmware that transmits');
        ok((await page.text('status')).includes('Load it again for another run'), 'ram: the page says why: ' + await page.text('status'));
        await onBothScreens(page, 'ram');
        await page.shot('sdr-sx1262-ram-simulated.png');
        await page.finish();
        continue;
      }
      await page.until(`!document.getElementById('run').hidden`, 'the run is over', 8);
      same([await page.text('run'), await page.evaluate(`document.getElementById('again').disabled`), await page.evaluate('fakeBoard.signals')], ['Restart board', false, []], where + ': the board is only restarted on request');
      await page.set('again', true);
      await page.press('#run');
      await page.until('sdrApp.board.runs.length >= 3 && sdrApp.source.done >= 3', 'more runs', 15);
      same((await page.evaluate('fakeBoard.signals')).slice(0, 4), ['01', '00', '01', '00'], 'flash: a restart is RTS and nothing else');
      await page.set('again', false);
      await onBothScreens(page, 'flash');
      await page.table();
      await page.shot('sdr-sx1262-simulated.png');
      await page.finish();
    }
  },

  async 'page: a simulated ESP32-C5 with c5_iq_probe'({ open }) {
    const page = await open({ name: 'c5_iq_probe', before: withBoard('c5') });
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'live' && !sdrApp.busy`);
    await page.press('#run');
    await page.until('sdrApp.board.receiver.frames > 500', 'frames arrive');
    await page.settled();
    await page.set('centre', '2412.02');
    await page.until('sdrApp.board.source.recording.length > 300000', 'the receiver is tuned', 10);
    same(await page.text('badge'), 'LIVE: ESP32-C5 RECEIVER', 'c5: it says who it is');
    same(await page.evaluate('[...fakeBoard.commands.slice(0, 2), fakeBoard.commands.at(-2)]'), ['T2412+000000a', 'X0709600000244', 'T2412+000200a'], 'c5: it is asked for one second after the other');
    await page.press('#to-peak');
    await page.frame();
    const [strongest, carrierAt] = await page.evaluate(`(() => {
      const { levels } = sdrApp.source.traces().at(-1), { from, step } = sdrApp.source;
      return [Math.max(...levels), levels[Math.round((2412.03e6 - from) / step)]];
    })()`);
    ok(carrierAt > -20 && carrierAt > strongest - 6, `c5: the carrier at 2412.03 MHz is there, not its mirror image: ${carrierAt} of ${strongest}`);
    await page.until(`sdrApp.source.groups.some((g) => g.count > 1)`, 'a carrier through several streams', 10);
    await page.settled();
    const carrier = (await page.table()).find((r) => Number(r[1]) > 1), gaps = await page.evaluate('sdrApp.source.recording.parts.map((p) => p.frame.missing).filter(Boolean)');
    ok(carrier[2].startsWith('≥ 9') && carrier[3] === '' && gaps.length > 0 && gaps.every((n) => n < 60), `c5: the pause between two streams is a gap, and a carrier is not said to end there: ${carrier.join(' | ')}, gaps of ${gaps} frames`);
    await page.evaluate(`sdrApp.board.hz = 433.95e6`);
    await page.set('twice', true);
    await page.until(`sdrApp.source.kind === 'pair' && sdrApp.source.lines.length && sdrApp.source.at > 40`, 'both tunings in turn', 20);
    await page.settled();
    const c5 = await page.table(), tunings = [...new Set((await page.evaluate('fakeBoard.commands.slice(-8)')).filter((c) => c.startsWith('T')))];
    same(await page.evaluate(`document.querySelector('#harmonics [aria-pressed=true]').innerText.split(/\\s+/).slice(0, 2)`), ['1/6', 'mirrored'], 'c5: the planner says that this path is mirrored');
    ok(c5[0][0] === '433.930' && c5[0][3] === 'moves like 1/6: real, or a spur of the PLL' && c5.slice(1).every((r) => !r[3].startsWith('real')) && tunings.length === 2, 'c5: two tunings in turn find what comes in through 1/6: ' + c5.map((r) => r.join(' ')).join(' | '));
    same([await page.text('status'), await page.evaluate(`document.getElementById('legend').firstChild.textContent`)],
      ['So far, nothing has come in through a fraction on an ESP32-C5. What moves like 1/6 can also be a spur of its PLL.', 'In both'],
      'c5: the page does not promise what no C5 has done yet');
    same(await page.evaluate('[sdrApp.board.receiver.missing, sdrApp.board.receiver.damaged]'), [0, 0], 'c5: frames of 4 bits, none lost, none damaged');
    await onBothScreens(page, 'c5');
    await page.shot('sdr-c5-simulated.png');
    await page.set('wanted', '3500');
    same([await page.text('status'), ...await page.evaluate('[sdrApp.source.kind, sdrApp.board.twice]'), await page.field('twice'), await page.field('wanted')],
      ['3500 MHz is out of reach with this PLL.', 'pair', true, true, '433.95'], 'c5: what is out of reach is refused, and nothing changes');
    await page.set('tuner', 1);
    await page.set('wanted', '868.36');
    await page.until(`sdrApp.source.lines.length && sdrApp.source.at > 40`, 'both tunings at 5 GHz', 20);
    await page.settled();
    const above = await page.table();
    same(await page.evaluate(`document.querySelector('#harmonics [aria-pressed=true] small').textContent`), '', 'c5: and that the other one is not');
    ok(await page.evaluate('sdrApp.source.plan.k') === 1 && above[0][0] === '868.350' && above[0][3] === 'moves like 1/6: real, or a spur of the PLL', 'c5: through its path for 5 GHz nothing is mirrored: ' + above.map((r) => r.join(' ')).join(' | '));
    await page.set('board-rate', 125000);
    await page.until(`sdrApp.source.rate === 125000 && sdrApp.source.lines.length && sdrApp.source.at > 20`, '16 bits', 20);
    ok(await page.evaluate(`fakeBoard.commands.at(-1).startsWith('S08008') && sdrApp.board.receiver.missing === 0`), 'c5: and with 16 bits at 125,000 per second');
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'file' && !sdrApp.busy`);
    await page.settled();
    same(await page.text('badge'), 'RECORDED FROM THE BOARD', 'c5: afterwards it is a recording');
    await page.press('#connect');
    await page.until(`sdrApp.tab === 'live' && !sdrApp.busy`);
    await page.press('#run');
    await page.until('sdrApp.board.receiver.frames > 100', 'a probe that runs already is found again');
    same([await page.text('badge'), await page.evaluate('sdrApp.board.program')], ['LIVE: ESP32-C5 RECEIVER', 'c5'], 'c5: a probe that runs already is found by its answer to the G');
    await page.evaluate('fakeBoard.cut = true');
    await page.until(`document.getElementById('badge').innerText.startsWith('NO DATA FOR')`, 'nothing comes after a stream without an end', 10);
    const [sent, got] = await page.evaluate('[fakeBoard.sent.length, sdrApp.board.receiver.frames]');
    await page.press('#run');
    await page.until(`sdrApp.board.receiver.frames > ${got + 100}`, 'frames come again');
    same(await page.evaluate(`fakeBoard.sent.slice(${sent}, ${sent + 3})`), [0x47, 10, 0x54], 'c5: then Start leads to the next stream');
    const silence = await page.evaluate('Math.max(...sdrApp.board.source.recording.parts.map((p) => p.frame.missing)) * 1024 / 250000');
    ok(silence > 2 && silence < 6, `c5: and the time in between is silence, ${silence.toFixed(1)} s`);
    /* At 5 GHz it uses its other path, and two tunings have to stay there. Another harmonic of the first path would also get there, but only on paper. */
    await page.set('centre', '5220');
    await page.set('twice', true);
    await page.frame();
    same([await page.text('plan-rf'), ...await page.evaluate('[sdrApp.tuner, sdrApp.source.plan.k]'), await page.text('status')], ['5220.000 MHz', 1, 6, ''], 'c5: two tunings at 5 GHz go through the path for 5 GHz');
    /* One tuning can be where the planner cannot get with two. The tab with two tunings has to open all the same. */
    await page.evaluate('sdrApp.board.hz = 3500e6');
    await page.set('twice', false);
    await page.set('tuner', 0);
    await page.tab('pair');
    same([await page.text('plan-rf'), await page.evaluate('sdrApp.tuner')], ['5220.000 MHz', 0], 'c5: the planner keeps a frequency that its PLL reaches');
    await page.finish();
  },

  async 'page: a phone'({ open }) {
    const page = await open({ name: 'phone', width: 390, height: 844, scale: 2, before: 'delete Navigator.prototype.serial' });
    same(await page.evaluate(LAYOUT), [], 'phone: layout');
    ok(await page.evaluate(`document.getElementById('connect').disabled && document.getElementById('connect').title.includes('no Web Serial')`), 'phone: without Web Serial the page says so');
    await page.shot('sdr-phone.png');
    await page.finish();
  },
};

if (existsSync(CHROME)) await withChrome(async (tools) => { for (const [name, work] of Object.entries(PAGES)) { await section(name, () => work(tools)); await tools.closeAll(); } });
else ok(false, `${CHROME} is missing. Set CHROME to check the page itself`);

console.log(failures ? 'FAILED: ' + failures + ' of ' + checks + ' checks' : 'PASSED: ' + checks + ' checks');
process.exit(failures ? 1 : 0);
