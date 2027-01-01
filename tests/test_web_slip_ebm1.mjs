// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Offline test of web/ against freshly built firmware and the recorded silicon captures.
//
//   node tests/test_web_slip_ebm1.mjs
//
// Needs the compilers, see tests/images.mjs. The board side is tests/mock_rom.js, which shares no
// code with web/. Expected values come from Node's crypto, the build manifests, the Python decoder in
// host/ and wire hashes recorded from Espressif's esptool. The captures from real boards are the ones in
// web/demo_data.js and in tests/recorded_boards.json.
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { createRequire } from 'node:module';
import { join } from 'node:path';
import { ROOT, buildImages } from './images.mjs';

const WEB = join(ROOT, 'web');
const require = createRequire(import.meta.url);
const Rom = require(join(WEB, 'esp_rom_slip.js'));
const Ebm = require(join(WEB, 'ebm1_console.js'));
const demo = require(join(WEB, 'demo_data.js'));
const builtin = require(join(WEB, 'scope_image.js'));
const { MockRom, MockSerialPort, waitingProgram, scopeSignal, ebm1 } = require('./mock_rom.js');

const sha = (b) => createHash('sha256').update(b).digest('hex');
const same = (a, b) => a.length === b.length && Buffer.compare(Buffer.from(a), Buffer.from(b)) === 0;
const ascii = (s) => Uint8Array.from(s, (c) => c.charCodeAt(0));

let checks = 0, failures = 0, sectionStart = 0;
function ok(value, what) {
  checks++;
  if (value !== true) { failures++; console.log('  FAIL ' + what); }
}
function eq(got, want, what) { ok(Object.is(got, want), what + ': got ' + got + ', want ' + want); }
function rejects(work, type, pattern, what) {
  let error = null;
  try { work(); } catch (e) { error = e; }
  ok(error instanceof type && pattern.test(error.message), what + ': expected ' + type.name + ' ' + pattern + ', got ' + error);
}
async function rejectsAsync(work, type, pattern, what) {
  let error = null;
  try { await work(); } catch (e) { error = e; }
  ok(error instanceof type && pattern.test(error.message), what + ': expected ' + type.name + ' ' + pattern + ', got ' + error);
}
async function section(name, work) {
  sectionStart = checks;
  const before = failures;
  try { await work(); } catch (e) { failures++; console.log('  FAIL ' + name + ' stopped: ' + e.stack); }
  console.log((failures === before ? 'ok   ' : 'FAIL ') + name + ' (' + (checks - sectionStart) + ' checks)');
}

/* Deterministic pseudo random bytes. */
function noise(n, seed) {
  let x = seed >>> 0 || 1;
  return Uint8Array.from({ length: n }, () => { x ^= x << 13; x >>>= 0; x ^= x >>> 17; x ^= x << 5; x >>>= 0; return x & 255; });
}

/* For listen(): stop when done() is true, or after 5 s, so that a fault fails here instead of hanging. */
const soon = (done = () => false) => { const end = Date.now() + 5000; return () => done() || Date.now() > end; };

/* Direct transport to the mock ROM. tamper may change bytes on their way to the board. */
function wireTo(rom, { usbJtag = true, tamper = (b) => b } = {}) {
  const queue = [];
  return {
    usbJtag,
    async write(b) { const a = rom.receive(tamper(b)); if (a.length) queue.push(a); },
    async read(ms) { if (queue.length) return queue.shift(); await new Promise((r) => setTimeout(r, Math.min(ms, 5))); return queue.shift() || null; },
    unread(b) { queue.unshift(b); },
  };
}

/* images: the bench firmware, and bring-up on the ESP32-C5, which has none. own: the starter, standing in for
 * somebody's own program. */
const built = await buildImages();
const images = built.filter((i) => i.app !== 'starter'), own = built.filter((i) => i.app === 'starter');
const image = (chip, mode, from = images) => from.find((i) => i.chip === chip && i.mode === mode);
const vectors = JSON.parse(readFileSync(join(ROOT, 'tests/esptool_vectors.json'), 'utf8'));
const c5 = JSON.parse(readFileSync(join(ROOT, 'tests/esptool_vectors_c5.json'), 'utf8'));
Object.assign(vectors.images, c5.images);

/* Sessions with older firmware: captures of 256 samples, without timer_hz. */
const sessions = JSON.parse(readFileSync(join(ROOT, 'tests/recorded_boards.json'), 'utf8')).runs;
const captures = [
  ...demo.recordings.map(({ who1, reply }) => ({ name: 'page: ' + who1.chip, reply })),
  ...sessions.flatMap((run) => run.exchanges.filter((x) => x.op === 'scope').map(({ reply }) => ({ name: run.tag, reply }))),
].map(({ name, reply }) => ({ name: name + (reply.stim ? ' test signal' : ' open pin'), reply, bytes: new Uint8Array(Buffer.from(reply.ebm1_b64, 'base64')) }));
/* The same captures, decoded by host/mcp_server.py. */
const hostSamples = JSON.parse(execFileSync('python3', ['-B', '-c', `
import base64, json, sys
sys.path.insert(0, ${JSON.stringify(join(ROOT, 'host'))})
from mcp_server import verify_ebm1_bytes
print(json.dumps([verify_ebm1_bytes(base64.b64decode(b))[1] for b in json.load(sys.stdin)]))`],
{ input: JSON.stringify(captures.map((c) => c.reply.ebm1_b64)) }));

/* ------------------------------------------------------------------ */

await section('SLIP encode and decode', () => {
  const all = Uint8Array.from({ length: 256 }, (_, i) => i);
  const cases = [all, Uint8Array.of(0xc0), Uint8Array.of(0xdb), Uint8Array.of(0xdb, 0xdc), Uint8Array.of(0xc0, 0xdb, 0xdd, 0xc0)];
  for (let i = 1; i <= 60; i++) cases.push(noise(i * 17, i));
  for (const i of images) cases.push(i.bytes);
  for (const c of cases) {
    const wire = Rom.slipEncode(c);
    ok(wire[0] === 0xc0 && wire.at(-1) === 0xc0 && !wire.subarray(1, -1).includes(0xc0), 'delimiters only at the ends');
    ok(same(Rom.slipDecode(wire), c), 'round trip of ' + c.length + ' bytes');
  }
  ok(same(Rom.slipEncode(Uint8Array.of(1, 0xc0, 2, 0xdb, 3)), Uint8Array.of(0xc0, 1, 0xdb, 0xdc, 2, 0xdb, 0xdd, 3, 0xc0)), 'documented escapes');
  for (let b = 0; b < 256; b++) {
    if (b !== 0xdc && b !== 0xdd) rejects(() => Rom.slipDecode(Uint8Array.of(0xc0, 1, 0xdb, b, 0xc0)), Rom.SlipError, /invalid SLIP escape/, 'escape 0xdb ' + b);
  }
  const good = Rom.slipEncode(Uint8Array.of(1, 2, 0xc0));
  for (let n = 0; n < good.length; n++) rejects(() => Rom.slipDecode(good.subarray(0, n)), Rom.SlipError, /truncated|must start/, 'truncation to ' + n);
  rejects(() => Rom.slipDecode(Uint8Array.of(...good, 7)), Rom.SlipError, /bytes after/, 'trailing byte');
  rejects(() => Rom.slipDecode(good.subarray(1)), Rom.SlipError, /must start/, 'missing first delimiter');

  const longest = noise(8 + 0xffff, 9);
  ok(same(Rom.slipDecode(Rom.slipEncode(longest)), longest), 'longest possible packet');
  rejects(() => Rom.slipDecode(Rom.slipEncode(noise(9 + 0xffff, 9))), Rom.SlipError, /too long/, 'one byte more than the longest packet');

  const reader = new Rom.SlipReader(), stream = Uint8Array.of(...ascii('boot\n'), ...good, ...ascii('tail'));
  let frame = null, at = 0;
  while (!frame) ({ frame } = reader.feed(stream.subarray(at, ++at)));
  ok(same(frame, Uint8Array.of(1, 2, 0xc0)), 'byte by byte decoding');
  eq(String.fromCharCode(...reader.outside), 'boot\n', 'text before a frame is kept');
  eq(String.fromCharCode(...stream.subarray(at)), 'tail', 'text after a frame is not consumed');
});

await section('command framing and checksums', () => {
  const syncData = Uint8Array.of(7, 7, 0x12, 0x20, ...Array(32).fill(0x55));
  eq(Rom.toHex(Rom.slipEncode(Rom.buildCommand(0x08, syncData))), 'c0000824000000000007071220' + '55'.repeat(32) + 'c0', 'documented SYNC packet');
  eq(Rom.xorChecksum(new Uint8Array(0)), 0xef, 'checksum seed');
  eq(Rom.xorChecksum(Uint8Array.of(0x01, 0x10)), 0xef ^ 0x11, 'checksum value');
  const reply = Uint8Array.of(1, 0x0a, 4, 0, 0x83, 0x1d, 0xf0, 0, 0, 0, 0, 0);
  const r = Rom.parseResponse(reply);
  ok(r.op === 0x0a && r.value === 0x00f01d83 && r.failed === false, 'good response');
  const change = (i, v) => { const c = reply.slice(); c[i] = v; return c; };
  rejects(() => Rom.parseResponse(change(0, 0)), Rom.RomError, /direction/, 'request echoed as response');
  rejects(() => Rom.parseResponse(change(2, 5)), Rom.RomError, /length field/, 'wrong length field');
  rejects(() => Rom.parseResponse(reply.subarray(0, 9)), Rom.RomError, /too short/, 'short response');
  ok(Rom.parseResponse(change(8, 1)).failed === true, 'status byte is reported');
  for (let n = 0; n <= 200; n++) { const d = noise(n, n + 5); eq(Rom.toHex(Rom.sha256(d)), sha(d), 'SHA-256 of ' + n + ' bytes'); }
  ok(Rom.toHex(Rom.sha256(image('esp32s3', 'flash').bytes)) === sha(image('esp32s3', 'flash').bytes), 'SHA-256 of an image equals node:crypto');
});

await section('image parser on real builds', () => {
  for (const { name, app, chip, mode, bytes, manifest } of built) {
    const im = Rom.parseImage(bytes, chip);
    eq(im.chip.key, chip, name + ' chip');
    eq(im.kind, mode, name + ' kind');
    eq(im.entry, Number(manifest.entry), name + ' entry');
    eq(im.fileSha256, manifest.sha256, name + ' file SHA-256');
    eq(im.segments.length, 2, name + ' loader segments');
    im.segments.forEach((s, i) => {
      eq(s.addr, Number(manifest.segments[i].addr), name + ' segment address ' + i);
      eq(sha(s.data), manifest.segments[i].sha256, name + ' segment data ' + i);
    });
    eq(demo.builds[im.fileSha256], app === 'mcp_rpc' ? name + '.bin' : undefined, name + ' in the list of bench firmware');
    eq(im.trailing > 0, mode === 'flash', name + ' execute-in-place data');
  }
});

await section('the program behind Try in RAM', () => {
  const bytes = Ebm.decodeBase64(builtin.base64), im = Rom.parseImage(bytes, 'esp32s3');
  ok(same(bytes, image('esp32s3', 'ram').bytes) && builtin.name === 'ebm_s3_mcp_rpc_ram.bin', 'web/scope_image.js is the image of this build; if not, run tools/update_web.py');
  ok(im.kind === 'ram' && im.fileSha256 === builtin.sha256 && sha(bytes) === builtin.sha256, 'it is a RAM image and has the SHA-256 that stands next to it');
});

await section('image parser fails closed', () => {
  /* Recompute checksum and digest after an edit, so that only the check under test can object. */
  function reseal(source, edit, { checksum = true } = {}) {
    const b = source.slice(), dv = new DataView(b.buffer);
    let at = 24;
    for (let i = 0; i < source[1]; i++) at += 8 + new DataView(source.buffer, source.byteOffset).getUint32(at + 4, true);
    const mark = at | 15;
    edit(b, dv);
    if (checksum) {
      let x = 0xef, p = 24;
      for (let i = 0; i < source[1]; i++) { const n = new DataView(source.buffer, source.byteOffset).getUint32(p + 4, true); for (let k = 0; k < n; k++) x ^= b[p + 8 + k]; p += 8 + n; }
      b[mark] = x;
    }
    b.set(createHash('sha256').update(b.subarray(0, mark + 1)).digest(), mark + 1);
    return { b, mark };
  }
  const bad = (b, pattern, what) => rejects(() => Rom.parseImage(b), Rom.ImageError, pattern, what);
  for (const { name, bytes, chip, mode } of images) {
    ok(same(reseal(bytes, () => {}).b, bytes), name + ' reseal without an edit is the original');
    bad(reseal(bytes, (b) => { b[0] = 0xe8; }).b, /magic/, name + ' magic');
    bad(reseal(bytes, (b) => { b[1] = 0; }).b, /segment count/, name + ' no segments');
    bad(reseal(bytes, (b) => { b[1] = 17; }).b, /segment count/, name + ' too many segments');
    bad(reseal(bytes, (b) => { b[12] = 13; }).b, /unsupported chip id 13/, name + ' unknown chip id');
    bad(reseal(bytes, (b) => { b[23] = 0; }).b, /no appended SHA-256/, name + ' digest flag cleared');
    bad(reseal(bytes, (b, dv) => dv.setUint32(4, 0x20000000, true)).b, /entry point 0x20000000 is outside/, name + ' entry outside');
    const second = 32 + new DataView(bytes.buffer, bytes.byteOffset).getUint32(28, true); /* the entry point is in the first segment */
    bad(reseal(bytes, (b, dv) => dv.setUint32(second, 0x60000000, true)).b, /segment 1 at 0x60000000 is outside/, name + ' segment in peripheral space');
    bad(reseal(bytes, (b, dv) => dv.setUint32(second, dv.getUint32(24, true), true)).b, /segment 1 overlaps/, name + ' overlapping segments');
    bad(reseal(bytes, (b, dv) => dv.setUint32(28, dv.getUint32(28, true) + 1, true), { checksum: false }).b, /bad size/, name + ' odd segment size');
    bad(reseal(bytes, (b, dv) => dv.setUint32(28, 0x7ffffffc, true), { checksum: false }).b, /truncated data/, name + ' huge segment size');
    const { b, mark } = reseal(bytes, (x) => { x[40] ^= 1; }, { checksum: false });
    bad(b, /XOR checksum/, name + ' data changed, digest recomputed, checksum stale');
    const c = bytes.slice(); c[mark] ^= 1;
    bad(c, /XOR checksum/, name + ' checksum byte');
    const d = bytes.slice(); d[mark + 1] ^= 1;
    bad(d, /SHA-256 mismatch/, name + ' digest byte');
    const e = bytes.slice(); e[8] ^= 1;
    bad(e, /SHA-256 mismatch/, name + ' header byte outside the checksum');
    for (const other of ['esp32', 'esp32c3', 'esp32c5', 'esp32s3']) {
      if (other !== chip) rejects(() => Rom.parseImage(bytes, other), Rom.ImageError, /but the board is/, name + ' offered to ' + other);
    }
    let missed = 0;
    for (let i = 0; i < mark + 33; i++) { const f = bytes.slice(); f[i] ^= 1 << (i % 8); try { Rom.parseImage(f); missed++; } catch (err) { if (!(err instanceof Rom.ImageError)) throw err; } }
    eq(missed, 0, name + ' one flipped bit in each of ' + (mark + 33) + ' covered bytes');
    missed = 0;
    for (let n = 0; n < mark + 33; n += 7) { try { Rom.parseImage(bytes.subarray(0, n)); missed++; } catch (err) { if (!(err instanceof Rom.ImageError)) throw err; } }
    eq(missed, 0, name + ' truncations');
    if (mode === 'flash') { /* documented gap: data after the digest is only caught by the whole-file hash */
      const f = bytes.slice(); f[f.length - 1] ^= 1;
      eq(demo.builds[Rom.parseImage(f).fileSha256], undefined, name + ' damaged execute-in-place data is no known build');
    }
  }
  /* The ESP32-C5 windows are the ones esptool has. A segment may reach the end of one, but not cross it. */
  const { bytes } = image('esp32c5', 'ram'), second = 32 + new DataView(bytes.buffer, bytes.byteOffset).getUint32(28, true);
  const size = new DataView(bytes.buffer, bytes.byteOffset).getUint32(second + 4, true), at = (addr) => reseal(bytes, (b, dv) => dv.setUint32(second, addr, true)).b;
  for (const [kind, window] of [['ram', c5.ram], ['flash', c5.mapped]]) {
    const [lo, hi] = window.map(Number);
    eq(Rom.parseImage(at(hi - size)).kind, kind, 'ESP32-C5 segment that ends at ' + window[1]);
    bad(at(hi - size + 4), /outside ESP32-C5 memory/, 'ESP32-C5 segment across ' + window[1]);
    bad(at(lo - 4), /outside ESP32-C5 memory/, 'ESP32-C5 segment that starts before ' + window[0]);
  }
});

await section('Run in RAM: real images through the mock ROM', async () => {
  for (const { name, chip, bytes, manifest } of images.filter((i) => i.mode === 'ram')) {
    const rom = new MockRom({ chip }), loader = new Rom.RomLoader(wireTo(rom));
    eq((await loader.connect()).key, chip, name + ' chip detection');
    const wdt = { esp32c3: [0x60008090, 0x600080ac, 0x80000000], esp32s3: [0x60008098, 0x600080b4, 0x80000000], esp32c5: [0x600b1c00, 0x600b1c1c, 0x40000] }[chip];
    if (wdt) ok(rom.regs.get(wdt[0]) === 0 && rom.regs.get(wdt[1]) === wdt[2], name + ' watchdogs stopped');
    else eq(rom.regs.size, 0, name + ' no register writes');
    eq(rom.log.includes(0x14), chip === 'esp32c5', name + ' is only asked for its chip id if the magic word is unknown');
    if (chip === 'esp32c5') { /* the page adds one write, so that a program in flash can start after the reset */
      const busReset = Rom.toHex(Rom.slipEncode(Rom.buildCommand(9, Rom.words(0x60096174, 0, 0xffffffff, 0))));
      ok(Rom.toHex(rom.wire).endsWith(c5.connect + busReset), name + ' chip id, watchdogs and MAC: bytes identical to esptool, then the bus reset');
    }
    rom.wire = []; rom.log = [];
    let last = 0;
    const done = await loader.loadRam(Rom.parseImage(bytes), (f) => { ok(f > last && f <= 1, 'progress rises'); last = f; });
    eq(last, 1, name + ' progress ends at 1');
    ok(done.acknowledged === true && done.bytes === manifest.iram + manifest.dram, name + ' byte count');
    const v = vectors.images[name + '.bin'];
    eq(v.image_sha256, manifest.sha256, name + ' vector belongs to this image');
    eq(rom.log.length, v.packets, name + ' packets as esptool');
    eq(rom.wire.length, v.wire_bytes, name + ' wire length as esptool');
    eq(sha(Uint8Array.from(rom.wire)), v.wire_sha256, name + ' wire bytes identical to esptool');
    for (const s of manifest.segments) {
      const base = Number(s.addr);
      eq(sha(Uint8Array.from({ length: s.file }, (_, i) => rom.memory.get(base + i))), s.sha256, name + ' memory at ' + s.addr);
    }
    eq(rom.memory.size, manifest.iram + manifest.dram, name + ' nothing else written');
    eq(rom.entered, Number(manifest.entry), name + ' started at its entry point');
    ok(!rom.log.some((op) => [2, 3, 4, 0x0d].includes(op)) && rom.flash.every((b) => b === 0x5a), name + ' no flash command, flash unchanged');
  }
  for (const magic of [0x6921506f, 0x1b31506f, 0x4881606f, 0x4361606f]) { /* the four that esptool 4.7 lists, for different chip revisions */
    let said = '';
    const rom = new MockRom({ chip: 'esp32c3', magic }), loader = new Rom.RomLoader(wireTo(rom), (t) => { said = t; });
    eq((await loader.connect()).key, 'esp32c3', 'ESP32-C3 with magic ' + Rom.hex(magic));
    eq(said, 'ESP32-C3, MAC 02:00:00:12:34:56', 'chip and MAC in the log');
    eq(rom.log.includes(0x14), false, 'ESP32-C3 with magic ' + Rom.hex(magic) + ' is known without asking for its chip id');
  }
  for (const magic of [0x1101406f, 0x5fd1406f, 0x12345678]) { /* ROM revision 0, 1.0 and one that does not exist yet */
    let said = '';
    await new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32c5', magic })), (t) => { said = t; }).connect();
    eq(said, 'ESP32-C5, MAC 02:00:00:12:34:56', 'ESP32-C5 with magic ' + Rom.hex(magic) + ' is found by its chip id');
  }
  const uart = new MockRom({ chip: 'esp32c3' });
  await new Rom.RomLoader(wireTo(uart, { usbJtag: false })).connect();
  eq(uart.regs.size, 0, 'watchdog registers are left alone behind a UART bridge');
  const idle = new MockRom({ chip: 'esp32s3' }), l = new Rom.RomLoader(wireTo(idle));
  await l.connect();
  await l.command(5, Rom.words(4, 1, 0x400, 0x40380000));
  await l.command(7, Rom.concat([Rom.words(4, 0, 0, 0), Uint8Array.of(1, 2, 3, 4)]), Rom.xorChecksum(Uint8Array.of(1, 2, 3, 4)));
  await l.memEnd(0);
  eq(idle.entered, null, 'MEM_END without an entry point does not start code');
});

await section('Flash Permanently: real images through the mock ROM', async () => {
  for (const { name, chip, bytes } of images.filter((i) => i.mode === 'flash')) {
    const rom = new MockRom({ chip }), loader = new Rom.RomLoader(wireTo(rom));
    await loader.connect();
    rom.wire = []; rom.log = [];
    const im = Rom.parseImage(bytes), offset = { esp32: 0x1000, esp32c5: 0x2000 }[chip] || 0;
    for (const wrong of [undefined, true, '', 'FLASH', im.digest, im.fileSha256.toUpperCase()]) {
      await rejectsAsync(() => loader.flash(im, wrong), Rom.RomError, /not confirmed/, name + ' confirmation ' + wrong);
    }
    eq(rom.log.length, 0, name + ' nothing sent without confirmation');
    const done = await loader.flash(im, im.fileSha256);
    ok(done.offset === offset && done.bytes === bytes.length, name + ' result');
    const v = vectors.images[name + '.bin'];
    eq(rom.log.length, v.packets, name + ' packets as esptool');
    eq(sha(Uint8Array.from(rom.wire)), v.wire_sha256, name + ' wire bytes identical to esptool');
    ok(same(rom.flash.subarray(offset, offset + bytes.length), bytes), name + ' flash contents at ' + offset);
    const end = offset + Math.ceil(bytes.length / 4096) * 4096;
    ok(rom.flash.subarray(offset + bytes.length, end).every((b) => b === 0xff), name + ' rest of last sector is erased');
    ok(rom.flash.subarray(end).every((b) => b === 0x5a) && rom.flash.subarray(0, offset).every((b) => b === 0x5a), name + ' other sectors unchanged');
    eq(rom.memory.size, 0, name + ' no RAM load');
  }
});

await section('loader fails closed', async () => {
  const start = async (chip, options = {}, wire = {}) => {
    const rom = new MockRom({ chip, ...options }), loader = new Rom.RomLoader(wireTo(rom, wire));
    await loader.connect();
    rom.log = [];
    return { rom, loader };
  };
  const parsed = (chip, mode) => Rom.parseImage(image(chip, mode).bytes);
  for (const chip of ['esp32s3', 'esp32c3', 'esp32c5', 'esp32']) {
    const { rom, loader } = await start(chip), other = chip === 'esp32s3' ? 'esp32c3' : 'esp32s3';
    await rejectsAsync(() => loader.loadRam(parsed(chip, 'flash')), Rom.ImageError, /flash image/, chip + ' flash image to load-ram');
    const ram = parsed(chip, 'ram');
    await rejectsAsync(() => loader.flash(ram, ram.fileSha256), Rom.ImageError, /RAM image/, chip + ' RAM image to flash');
    await rejectsAsync(() => loader.loadRam(parsed(other, 'ram')), Rom.ImageError, /but the board is/, chip + ' given a ' + other + ' image');
    eq(rom.log.length, 0, chip + ' refused images send nothing');
  }
  const names = { 5: 'MEM_BEGIN', 7: 'MEM_DATA', 6: 'MEM_END', 0x0d: 'SPI_ATTACH', 2: 'FLASH_BEGIN', 3: 'FLASH_DATA' };
  for (const [op, label] of Object.entries(names)) {
    const { rom, loader } = await start('esp32s3', { faults: { refuse: { [op]: 6 } } });
    const im = parsed('esp32s3', [5, 6, 7].includes(Number(op)) ? 'ram' : 'flash');
    await rejectsAsync(() => (im.kind === 'ram' ? loader.loadRam(im) : loader.flash(im, im.fileSha256)), Rom.RomError, new RegExp(label + ' refused'), label + ' refused by the ROM');
    eq(rom.log.at(-1), Number(op), label + ' is the last command sent');
  }
  for (const mode of ['ram', 'flash']) {
    let armed = false, count = 0;
    const { rom, loader } = await start('esp32c3', {}, { tamper: (b) => { if (!armed || b[2] !== (mode === 'ram' ? 7 : 3) || ++count !== 3) return b; const c = b.slice(); c[200] ^= c[200] === 0xc1 || c[200] === 0xda ? 2 : 1; return c; } });
    armed = true;
    const im = parsed('esp32c3', mode);
    await rejectsAsync(() => (mode === 'ram' ? loader.loadRam(im) : loader.flash(im, im.fileSha256)), Rom.RomError, /checksum mismatch/, mode + ' block damaged on the wire');
    eq(rom.entered, null, mode + ' damaged block never starts code');
  }
  const quiet = await start('esp32s3', { faults: { silent: [6] } });
  eq((await quiet.loader.loadRam(parsed('esp32s3', 'ram'))).acknowledged, false, 'silence after the start command is reported');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32', magic: 0xfff0c101 }))).connect(), Rom.RomError, /unknown chip magic 0xfff0c101/, 'unknown chip without a chip id');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32c5', magic: 0x2ce0806f, chipId: 13 }))).connect(), Rom.RomError, /unknown chip magic 0x2ce0806f/, 'ESP32-C6');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32', faults: { noSync: true } }))).sync(2), Rom.RomTimeout, /did not enter/, 'silent ROM');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32', faults: { badEscape: true } }))).sync(2), Rom.RomTimeout, /did not enter/, 'ROM that sends bad SLIP');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32', faults: { badLength: true } }))).sync(2), Rom.RomTimeout, /did not enter/, 'ROM that sends bad lengths');
  await rejectsAsync(() => new Rom.RomLoader(wireTo(new MockRom({ chip: 'esp32' }))).loadRam(parsed('esp32', 'ram')), Rom.RomError, /connect/, 'load before connect');
});

await section('Web Serial port, loader, start-up text and live requests in one session', async () => {
  for (const run of sessions) {
    const { tag } = run, ram = tag.endsWith('ram');
    const rom = new MockRom({ chip: run.chip, run: ram ? run : null }), fake = new MockSerialPort(rom, { flashRun: run });
    const port = new Rom.WebSerialPort(fake);
    await port.open();
    await port.enterLoader();
    ok(fake.resets === 1 && fake.signals.some(([d, r]) => d && r), tag + ' USB reset sequence');
    const loader = new Rom.RomLoader(port), im = Rom.parseImage(image(run.chip, ram ? 'ram' : 'flash').bytes);
    await loader.connect();
    if (ram) await loader.loadRam(im); else await loader.flash(im, im.fileSha256);
    loader.release();
    if (!ram) await port.hardReset();
    const text = [], rpc = new Ebm.LineRpc(port, (t) => text.push(...t));
    const who1 = await rpc.listen(soon());
    eq(who1.chip, run.chip, tag + ' WHO1 from start-up text');
    eq(text.join('\n'), run.boot_text.trim().replace(/\r/g, ''), tag + ' no start-up text lost');
    for (const x of run.exchanges) {
      const { reply } = await rpc.call(x.op, x.args);
      ok(JSON.stringify({ ...reply, id: 0 }) === JSON.stringify({ ...x.reply, id: 0 }), tag + ' ' + x.op + ' reply');
    }
    const both = await Promise.all([rpc.call('temp'), rpc.call('whoami')]);
    ok('safe_min' in both[0].reply && 'who1' in both[1].reply, tag + ' overlapping calls are kept apart');
    await port.close();
    eq(fake.opened, 0, tag + ' port closed');
    await rejectsAsync(() => port.write(Uint8Array.of(1)), Error, /closed/, tag + ' write after close');
  }
  for (const slowReset of [false, true]) {
    const bridge = new MockSerialPort(new MockRom({ chip: 'esp32' }), { usbJtag: false, slowReset }), port = new Rom.WebSerialPort(bridge);
    await port.open();
    const loader = await Rom.openLoader(port, () => {});
    eq(loader.chip.key, 'esp32', 'classic ESP32 behind a bridge, with a break at each reset' + (slowReset ? ' and a slow reset line' : ''));
    ok(bridge.resets === (slowReset ? 2 : 1) && !bridge.signals.some(([d, r]) => d && r), 'UART bridge reset sequence');
    if (slowReset) { bridge.unplug(); await rejectsAsync(() => port.read(1000), Error, /closed: The device has been lost/, 'unplugged board'); }
    await port.close();
  }
  for (const bootHeld of [false, true]) {
    const rom = new MockRom({ chip: 'esp32s3', own: 'own firmware\n' }), port = new Rom.WebSerialPort(new MockSerialPort(rom, { bootHeld }));
    await port.open();
    await Rom.openLoader(port, () => {});
    eq(await port.restart(), !bootHeld, 'reset into the own firmware' + (bootHeld ? ' of a board that stays in its loader' : ''));
    eq(rom.mode, bootHeld ? 'rom' : 'own', 'what runs then');
    await port.close();
  }
  const talk = (lines) => { const q = lines.map((l) => ascii(l + '\n')); return { write: async () => {}, read: async () => q.shift() || null }; };
  await rejectsAsync(() => new Ebm.LineRpc(talk([])).call('ping', {}, 50), Ebm.RpcError, /in time/, 'no reply');
  await rejectsAsync(() => new Ebm.LineRpc(talk(['{"id":1,"ok":tr'])).call('ping'), Ebm.RpcError, /damaged/, 'damaged reply');
  await rejectsAsync(() => new Ebm.LineRpc(talk(['{"id":1}'])).call('ping'), Ebm.RpcError, /no ok field/, 'reply without ok');
  await rejectsAsync(() => new Ebm.LineRpc(talk(['{"id":7,"ok":true}'])).call('ping', {}, 50), Ebm.RpcError, /in time/, 'reply to another request');
  await rejectsAsync(() => new Ebm.LineRpc(talk(['RPC_READY'])).listen(soon()), Ebm.RpcError, /WHO1/, 'start without WHO1');
});

await section('somebody\'s own program from RAM and from flash', async () => {
  const said = ['mode_flash=00000000', 'Gr\u00fc\u00dfe 1', 'Gr\u00fc\u00dfe 2'], run = { boot_text: Buffer.from(said.join('\n') + '\n').toString('latin1'), exchanges: [] };
  for (const { name, chip, mode, bytes } of [...own, ...images.filter((i) => i.chip === 'esp32c5')]) {
    const ram = mode === 'ram', im = Rom.parseImage(bytes);
    const port = new Rom.WebSerialPort(new MockSerialPort(new MockRom({ chip, run: ram ? run : null }), { flashRun: run }));
    await port.open();
    const loader = await Rom.openLoader(port, () => {});
    if (ram) await loader.loadRam(im); else await loader.flash(im, im.fileSha256);
    loader.release();
    if (!ram) await port.hardReset();
    const text = [], rpc = new Ebm.LineRpc(port, (t) => text.push(...t));
    eq(await rpc.listen(soon(() => text.length >= said.length)), null, name + ' is not taken for the bench firmware');
    eq(text.join('\n'), said.join('\n'), name + ' output is passed on');
    await port.close();
  }
  const endless = [new Uint8Array(70000).fill(46), ascii('\nnext\n')], text = [];
  await new Ebm.LineRpc({ read: async () => endless.shift() }, (t) => text.push(...t)).listen(soon(() => text.length >= 2));
  ok(text[0].length === 70000 && text[1] === 'next', 'text without line breaks is passed on too');
});

await section('programs that wait for G', async () => {
  const { bytes } = image('esp32c5', 'ram');
  for (const [kind, before, result] of [
    ['instrument', ['REG sys=00000001', 'EBM1_STREAM 2 test'], 'all checksums right'],
    ['capture_stream', ['EBM1 path=00000004 codec=00000001'], 'all checksums right'],
    ['damaged', ['REG sys=00000001', 'EBM1_STREAM 2 test'], '1 with a wrong checksum'],
  ]) {
    const rom = new MockRom({ chip: 'esp32c5', run: waitingProgram(kind) }), port = new Rom.WebSerialPort(new MockSerialPort(rom));
    await port.open();
    const loader = await Rom.openLoader(port, () => {});
    await loader.loadRam(Rom.parseImage(bytes));
    loader.release();
    const text = [], rpc = new Ebm.LineRpc(port, (t) => { text.push(...t); if (t.includes('Send G to start')) rpc.start(); });
    await rpc.listen(soon(() => text.at(-1)?.startsWith('DONE=')));
    eq(text.join('\n'), ['Send G to start', 'mode_flash=00000000', ...before, 'EBM1: 2 packets and the end record, ' + result, 'DONE=0000005a'].join('\n'), kind + ' log');
    ok(!rom.halted && rom.ignored === 0, kind + ' gets a confirmation exactly where it waits for one');
    await port.close();
  }
});

/* Bitwise CRC-32C, independent of the table in web/. */
function crcBits(b) { let c = ~0; for (const x of b) { c ^= x; for (let k = 0; k < 8; k++) c = c & 1 ? (c >>> 1) ^ 0x82f63b78 : c >>> 1; } return ~c >>> 0; }

await section('EBM1: every silicon capture', () => {
  eq(Ebm.crc32c(ascii('123456789')), 0xe3069283, 'CRC-32C check value');
  eq(captures.length, 12, 'captures found');
  let flips = 0, cuts = 0;
  for (const [i, { name, reply, bytes }] of captures.entries()) {
    const d = Ebm.decodeEbm1(bytes), { n } = reply, step = n > 512 ? 37 : 1; /* long captures: every 37th bit, so each place in a byte gets its turn */
    let at = 0;
    for (const [k, f] of d.frames.entries()) {
      const end = at + 28 + 2 * f.count;
      eq(f.crc, crcBits([...bytes.subarray(at, at + 24), ...bytes.subarray(at + 28, end)]), name + ' CRC-32C of block ' + (k + 1));
      at = end;
    }
    ok(d.samples.length === n && hostSamples[i].length === n && hostSamples[i].every((v, k) => v === d.samples[k]), name + ' samples equal the Python decode');
    ok(same(Ebm.decodeBase64(reply.ebm1_b64), bytes), name + ' base64');
    const s = Ebm.decodeScope(reply).stats;
    ok(s.min === reply.min && s.max === reply.max && s.meanX16 === reply.mean_x16, name + ' statistics equal the chip');
    let accepted = 0;
    for (let i = 0; i < bytes.length * 8; i += step) {
      const f = bytes.slice(); f[i >> 3] ^= 1 << (i & 7); flips++;
      try { Ebm.decodeEbm1(f); accepted++; } catch (e) { if (!(e instanceof Ebm.Ebm1Error)) throw e; }
    }
    eq(accepted, 0, name + ' accepted one-bit changes');
    accepted = 0;
    for (let k = 0; k < bytes.length; k += step) { cuts++; try { Ebm.decodeEbm1(bytes.subarray(0, k)); accepted++; } catch (e) { if (!(e instanceof Ebm.Ebm1Error)) throw e; } }
    eq(accepted, 0, name + ' accepted truncations');
    rejects(() => Ebm.decodeEbm1(Uint8Array.of(...bytes, 0)), Ebm.Ebm1Error, /more data after the close record/, name + ' trailing byte');
    const data = bytes.slice(28, 40); data[0] ^= 1;
    const f = bytes.slice(); f.set(data, 28);
    rejects(() => Ebm.decodeEbm1(f), Ebm.Ebm1Error, /block 1 has a wrong checksum/, name + ' sample change is a CRC error');
  }
  console.log(`     ${flips} one-bit changes and ${cuts} truncations tried, 0 accepted`);

  /* Valid CRC, wrong meaning: rebuild the CRC after each edit. */
  const base = captures.find((c) => c.reply.n === 256).bytes, close = 28 + 512;
  const recrc = (edit) => {
    const b = base.slice(), dv = new DataView(b.buffer);
    edit(b, dv);
    dv.setUint32(24, crcBits([...b.subarray(0, 24), ...b.subarray(28, close)]), true);
    dv.setUint32(close + 24, crcBits([...b.subarray(close, close + 24), ...b.subarray(close + 28)]), true);
    return b;
  };
  ok(same(recrc(() => {}), base), 'rebuilding the CRC without an edit gives the original');
  for (const [what, pattern, edit] of [
    ['version 2', /unknown EBM1 version/, (b) => { b[4] = 2; }],
    ['reserved byte', /unknown EBM1 version/, (b) => { b[7] = 1; }],
    ['codec 1', /compressed or of an unknown kind/, (b) => { b[6] = 1; }],
    ['clipped flag', /compressed or of an unknown kind/, (b) => { b[5] = 2; }],
    ['sequence 1 first', /wrong sequence: block 1 is missing/, (b) => { b[8] = 1; }],
    ['sample count', /wrong sample count/, (b) => { b[16] = 1; }],
    ['close produced', /counts in the close record do not match/, (b) => { b[close + 28] = 1; }],
    ['close emitted', /counts in the close record do not match/, (b) => { b[close + 36] = 2; }],
    ['close dropped', /blocks were dropped: 1/, (b) => { b[close + 44] = 1; }],
    ['close not finished', /not finished/, (b) => { b[close + 52] = 0; }],
    ['close with samples', /close record has a wrong form/, (b) => { b[close + 16] = 1; }],
  ]) rejects(() => Ebm.decodeEbm1(recrc(edit)), Ebm.Ebm1Error, pattern, 'valid CRC but ' + what);
  rejects(() => Ebm.decodeEbm1(base.subarray(0, close)), Ebm.Ebm1Error, /close record is missing after block 1/, 'data without a close record');
  rejects(() => Ebm.decodeEbm1(new Uint8Array(0)), Ebm.Ebm1Error, /close record is missing/, 'empty input');
  const scope = captures[0].reply;
  for (const key of ['min', 'max', 'mean_x16', 'n', 'ebm1_bytes']) rejects(() => Ebm.decodeScope({ ...scope, [key]: scope[key] + 1 }), Ebm.Ebm1Error, /do(es)? not match/, 'scope reply with wrong ' + key);
  for (const text of ['', 'abc', 'ab=c', '$$$$', null]) rejects(() => Ebm.decodeBase64(text), Ebm.Ebm1Error, /base64/, 'base64 ' + text);
});

/* Five made-up captures: a steady signal, one that stays high for 75 samples across the border between two blocks, and three
 * files with a fault. Their hashes are fixed, so that other tools can be tested with the same files. They are no measurements. */
await section('pulse widths', () => {
  const wave = (long) => Array.from({ length: 4096 }, (_, i) => (i % 50 < 25 || (long && i >= 2025 && i < 2050) ? 3000 : 500));
  const normal = ebm1(wave(false)), stretched = ebm1(wave(true)), end = 8 * 1052, dropped = stretched.slice();
  dropped[end + 44] = 1;
  dropped.splice(end + 24, 4, ...Rom.words(crcBits([...dropped.slice(end, end + 24), ...dropped.slice(end + 28)])));
  for (const [name, bytes, hash, result] of [
    ['normal', normal, 'aa028d01c07395a286734c100dd9867cc97325e5cacae39676d4dcd57d46c731', []],
    ['stretched', stretched, '25a84b8c9fe3915e3e77b41f6a9f6c77b157973174f7aeca1289a7c29733a6e0', [[2000, 75]]],
    ['missing-frame', [...stretched.slice(0, 3 * 1052), ...stretched.slice(4 * 1052)], 'e8cbc418057532ced95bb49ba652d910b77003c0917db53b0277c7def62e5ed8', /wrong sequence: block 4 is missing/],
    ['missing-close', stretched.slice(0, end), 'e2f86fff2dd49c853b7c2721c6f748fdfdde903abe33023b50f12ab900921d93', /close record is missing after block 8/],
    ['reported-drop', dropped, '5420020296586e718d5d6da09ab58d37c2a3cf0306c4b1fc828e192cea26cc38', /blocks were dropped: 1/],
  ]) {
    eq(sha(Uint8Array.from(bytes)), hash, name + ' is the agreed file');
    const pulses = () => Ebm.pulseWidths(Ebm.decodeEbm1(Uint8Array.from(bytes)).samples);
    if (result instanceof RegExp) { rejects(pulses, Ebm.Ebm1Error, result, name); continue; }
    const p = pulses();
    eq(JSON.stringify(p.odd.map((o) => [o.start, o.width])), JSON.stringify(result), name + ' unusual pulses');
    ok(p.high.usual === 25 && p.low.usual === 25 && p.high.count === (name === 'normal' ? 81 : 80) && p.low.count === p.high.count, name + ' usual widths, without the pulses that the ends cut off');
  }
  /* The chip's test signal: 25 samples high, 25 low, and one pulse of 75 from sample 2,000 on. Older firmware flips it every 64 samples.
   * An open pin only makes noise, or drifts. */
  for (const { name, reply, bytes } of captures) {
    const p = Ebm.pulseWidths(Ebm.decodeEbm1(bytes).samples), usual = reply.timer_hz ? 25 : 64;
    if (reply.stim) ok(p.high.usual === usual && p.low.usual === usual && JSON.stringify(p.odd.map((o) => [o.start, o.width])) === (reply.timer_hz ? '[[2000,75]]' : '[]'), name + ' has pulses of ' + usual + ' samples: ' + JSON.stringify(p));
    else eq(p, null, name + ' has no clear levels, so no pulse list');
  }
  const signal = (f) => Int16Array.from({ length: 4096 }, (_, i) => f(i));
  eq(Ebm.pulseWidths(signal((i) => Math.round(2048 + 1500 * Math.sin(i / 8)))), null, 'a sine has no clear levels');
  eq(Ebm.pulseWidths(signal(() => 4095)), null, 'a pin at 3.3 V has no pulses');
  eq(Ebm.pulseWidths(signal((i) => Math.round(458 * Math.exp(-i / 60)))), null, 'an open pin that loses its charge has no clear levels');
  const one = Ebm.pulseWidths(signal((i) => (i >= 1000 && i < 1003 ? 3000 : 20) + i % 7));
  ok(one.high.usual === 3 && one.high.count === 1 && one.low.count === 0, 'one short pulse in a quiet signal is found');
  const edges = Ebm.pulseWidths(signal((i) => ({ 1000: 1500, 1001: 3000, 1002: 3000, 1003: 3000, 1004: 1400 })[i] ?? 20));
  ok(edges.high.count === 1, 'also if two of its samples fall into the edges');
  const slow = Ebm.pulseWidths(signal((i) => { const k = i % 100, up = Math.min(1, k / 8), down = Math.min(1, Math.max(0, (k - 50) / 8)); return Math.round(500 + 2500 * (up - down)) + (i * 7919) % 41; }));
  ok(Math.abs(slow.high.usual - 50) <= 1 && !slow.odd.length, 'slow edges and noise do not split a pulse');
  const mixed = Ebm.pulseWidths(signal((i) => (i % 200 < 20 || (i % 200 >= 100 && i % 200 < 150) ? 3000 : 500)));
  ok(mixed.high.usual === null && !mixed.odd.length && mixed.high.shortest === 20 && mixed.high.longest === 50, 'two widths that are equally common: none of them is called usual');
});

await section('details of a capture', () => {
  const signal = scopeSignal(), { who1 } = demo.recordings[0];
  const take = (rate_hz) => { const reply = signal({ ch: 2, rate_hz, n: 4096, stim: 0 }), d = Ebm.decodeScope(reply); return { d, details: Ebm.describe(reply, who1, builtin.sha256, d.raw) }; };
  eq(Ebm.sampleRate(take(48000).details), 2500000 / 52, 'asked for 48,000: the real rate');
  eq(Ebm.sampleRate(take(83333).details), 2500000 / 30, 'asked for 83,333: the real rate');
  const { d, details } = take(50000), text = JSON.stringify(details);
  eq(text, `{"format":"esp32-scope-capture","version":1,"ebm1_sha256":"${sha(d.raw)}","chip":"esp32s3","firmware":"ebm-mcp-rpc-ram","firmware_sha256":"${builtin.sha256}",` +
    '"channel":2,"pin":3,"asked_rate_hz":50000,"timer_hz":2500000,"timer_div":50,"samples":4096,"test_signal":false,"valid":4096,"bad_ch":0,"bad_desc":0,"dma_err":0,"cyc":19660800,' +
    '"values":"raw ADC codes from 0 to 4095, not volts"}', 'what is saved, and nothing else');
  ok(d.raw.length === 8469 && same(d.raw, Uint8Array.from(signal.sent)), 'the saved samples are the bytes from the board');
  eq(JSON.stringify(Ebm.parseDetails(text, d, d.raw)), text, 'the details open again');
  const old = sessions[0].exchanges.find((x) => x.op === 'scope').reply, first = Ebm.decodeScope(old), saved = Ebm.describe(old, who1, null, first.raw);
  ok(Ebm.sampleRate(saved) === 50000 && Ebm.parseDetails(JSON.stringify(saved), first, first.raw).timer_hz === null, 'older recordings count with the rate that was asked for');
  rejects(() => Ebm.parseDetails(text, first, first.raw), Ebm.Ebm1Error, /belong to another capture/, 'details of another capture');
  rejects(() => Ebm.parseDetails(text.slice(1), d, d.raw), Ebm.Ebm1Error, /not valid JSON/, 'cut details');
  for (const [key, value] of [['timer_div', 0], ['timer_div', null], ['timer_hz', '2500000'], ['asked_rate_hz', -1], ['chip', 'toString'], ['firmware', '<b>'], ['firmware_sha256', 'x'], ['pin', 1.5], ['test_signal', 1], ['values', 'volts'], ['version', 2]]) {
    rejects(() => Ebm.parseDetails(JSON.stringify({ ...details, [key]: value }), d, d.raw), Ebm.Ebm1Error, new RegExp('no valid "' + key + '"'), key + ' = ' + value);
  }
  rejects(() => Ebm.parseDetails('null', d, d.raw), Ebm.Ebm1Error, /no valid "format"/, 'no details at all');
});

await section('WHO1 inspector', () => {
  for (const { who1 } of demo.recordings) ok(Ebm.checkWho1(who1) === who1, 'recording of an ' + who1.chip + ' on the page');
  for (const run of sessions) {
    const line = run.boot_text.split('\n').find((l) => l.startsWith('WHO1 ')), d = Ebm.parseWho1Line(line);
    eq(d.chip, run.chip, run.tag + ' chip');
    eq(d.flash_bytes, run.chip === 'esp32s3' ? 8388608 : 4194304, run.tag + ' flash size');
    eq(d.firmware_id, 'ebm-mcp-rpc-' + (run.tag.endsWith('ram') ? 'ram' : 'flash'), run.tag + ' firmware id');
    const bad = (text, what) => rejects(() => Ebm.parseWho1Line(text), Ebm.RpcError, /WHO1/, run.tag + ' ' + what);
    bad(line.slice(5), 'without prefix');
    bad(line.slice(0, -1), 'cut short');
    bad(line.replace('{"schema_version":1,', '{'), 'missing field');
    bad(line.replace('{', '{"chip":"esp32",'), 'duplicate key');
    bad(line.replace('"schema_version":1', '"schema_version":2'), 'other schema');
    bad(line.replace(/"chip":"[^"]+"/, '"chip":"esp32c5"'), 'chip without bench firmware');
    bad(line.replace(/"chip":"[^"]+"/, '"chip":"esp32c6"'), 'unsupported chip');
    bad(line.replace(/"flash_bytes":\d+/, '"flash_bytes":-1'), 'negative size');
    bad(line.replace(/"flash_bytes":\d+/, '"flash_bytes":0'), 'no flash');
    bad(line.replace('"rx_only_bridge_compatible":false', '"rx_only_bridge_compatible":0'), 'wrong type');
    bad(line.replace('"experimental":[]', '"experimental":[1]'), 'bad capability');
  }
});

await section('spectrum and ADC bits', () => {
  for (const { name, reply, bytes } of captures) {
    const { samples } = Ebm.decodeEbm1(bytes), n = samples.length, sp = Ebm.spectrum(samples, 50000);
    const mean = samples.reduce((a, b) => a + b, 0) / n;
    let worst = 0, gain = 0;
    const w = Array.from({ length: n }, (_, i) => Math.sin(Math.PI * i / n) ** 2);
    w.forEach((v) => { gain += v; });
    for (let k = 0; k < n / 2; k++) { /* direct DFT */
      let re = 0, im = 0;
      for (let i = 0; i < n; i++) { const a = 2 * Math.PI * ((k * i) % n) / n, v = (samples[i] - mean) * w[i]; re += v * Math.cos(a); im -= v * Math.sin(a); }
      const db = Math.max(-100, 20 * Math.log10((k ? 2 : 1) * Math.hypot(re, im) / gain / 2048 + 1e-12));
      worst = Math.max(worst, Math.abs(db - sp.db[k]));
    }
    ok(worst < 1e-6, name + ' FFT equals a direct DFT (worst ' + worst.toExponential(1) + ' dB)');
    if (reply.stim) { const { high, low } = Ebm.pulseWidths(samples); ok(Math.abs(sp.peakHz - 50000 / (high.usual + low.usual)) <= sp.binHz / 2, name + ' frequency fits the pulse widths'); }
    const t = Ebm.adcBits(samples);
    ok(t.length === 8 && t[0].name === 'D11' && t[7].name === 'D4' && samples.every((v, i) => t.reduce((a, c) => a * 2 + c.levels[i], 0) === v >> 4), name + ' ADC bits rebuild the code');
  }
  for (const [k, amplitude] of [[20, 1000], [57, 2000], [100, 16]]) {
    const tone = Float64Array.from({ length: 512 }, (_, i) => 2048 + amplitude * Math.sin(2 * Math.PI * k * i / 512)), sp = Ebm.spectrum(tone, 51200);
    ok(sp.peakHz === k * 100 && Math.abs(sp.peakDb - 20 * Math.log10(amplitude / 2048)) < 1e-6, 'tone of ' + amplitude + ' codes in bin ' + k);
  }
  rejects(() => Ebm.fft(new Float64Array(100), new Float64Array(100)), RangeError, /power of two/, 'FFT of 100 points');
  eq(Ebm.spectrum(new Float64Array(700), 50000).n, 512, 'of 700 samples the spectrum takes the first 512');
});

console.log(`${failures ? 'FAILED' : 'PASSED'}: ${checks} checks, ${failures} failures, node ${process.version}`);
process.exit(failures ? 1 : 0);
