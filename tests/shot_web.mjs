// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Use web/ in Chrome with recorded data and with a simulated board.
//
//   node tests/shot_web.mjs
//
// Needs the compilers, see tests/images.mjs, and Chrome, see tests/chrome.mjs.
// 1. http://127.0.0.1: recorded silicon data, 1440 x 900, and once 1280 x 720
// 2. the same page through file://
// 3. a 390 px wide phone, without Web Serial
// 4. the scope with a simulated ESP32-S3 in place of navigator.serial (tests/mock_rom.js): the round of
//    tests/scope_round.mjs, a long pulse, the real sample rate, failures, files, and other chips.
//    The signal is made up.
// 5. Advanced and the board controls with simulated boards: a RAM image, flash with confirmation, somebody's
//    own program from RAM and from flash, and an ESP32-C5.
// 4 and 5 exercise the page. They are no hardware test: that is tests/board_web.mjs.
// Any console error, exception or failed request makes the run fail.
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import { basename, join } from 'node:path';
import { pathToFileURL } from 'node:url';
import { check, withChrome } from './chrome.mjs';
import { OUT, ROOT, buildImages } from './images.mjs';
import { TEST_SIGNAL, badges, facts, idle, scopeRound } from './scope_round.mjs';

/* Text that is cut off, elements that overlap a sibling, content past the viewport. */
const LAYOUT = `(() => {
  const bad = [], name = (e) => e.tagName.toLowerCase() + (e.id ? '#' + e.id : '') + ' "' + e.textContent.trim().slice(0, 24) + '"';
  const seen = (e) => e.offsetParent && e.checkVisibility({ contentVisibilityAuto: true, visibilityProperty: true });
  const scrolls = (e) => getComputedStyle(e).overflowY === 'auto';
  if (document.documentElement.scrollWidth > innerWidth) bad.push('page is ' + document.documentElement.scrollWidth + ' px wide');
  for (const e of document.querySelectorAll('h1,h2,h3,p,span,b,dt,dd,th,td,button,summary,section,.side,.screen')) {
    if (!seen(e)) continue;
    if (e.scrollWidth > e.clientWidth + 1 && e.clientWidth) bad.push('clipped sideways: ' + name(e));
    if (e.matches('section,.side,.screen') && !scrolls(e) && e.scrollHeight > e.clientHeight + 1) bad.push('clipped below: ' + name(e));
  }
  const pen = document.createElement('canvas').getContext('2d');
  for (const e of document.querySelectorAll('input:not([type]),select')) {
    if (!seen(e)) continue;
    const s = getComputedStyle(e), room = e.offsetWidth - 2 - parseFloat(s.paddingLeft) - parseFloat(s.paddingRight) - (e.matches('select') ? 18 : 0);
    pen.font = s.font;
    const need = pen.measureText(e.matches('select') ? e.selectedOptions[0].text : e.value).width;
    if (need > room) bad.push('value cut off: ' + e.id + ' needs ' + need.toFixed(0) + ' px, has ' + room.toFixed(0));
  }
  for (const e of document.querySelectorAll('.head')) if (seen(e) && innerWidth > 1279 && e.offsetHeight > 26) bad.push('the line above a plot has wrapped: ' + name(e));
  for (const parent of document.querySelectorAll('header,main,.side,.screen,section,.row,.head,.below,dl,details > div')) {
    const kids = [...parent.children].filter(seen).map((e) => [e, e.getBoundingClientRect()]);
    kids.forEach(([a, r], i) => kids.slice(i + 1).forEach(([b, q]) => { if (r.left < q.right - 1 && q.left < r.right - 1 && r.top < q.bottom - 1 && q.top < r.bottom - 1) bad.push('overlap: ' + name(a) + ' and ' + name(b)); }));
  }
  return bad;
})()`;
const layout = async (page, name) => { const bad = await page.evaluate(LAYOUT); check(bad.length === 0, name + ': no overlap or clipping' + (bad.length ? ': ' + bad.join(' | ') : '')); };
const inked = (page) => page.evaluate(`['scope','fft','bits'].map((id) => { const c = document.getElementById(id), d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data; const want = { scope: [255,230,0], fft: [255,79,216], bits: [255,92,77] }[id]; let n = 0; for (let i = 0; i < d.length; i += 4) if (d[i + 3] > 200 && want.every((v, k) => Math.abs(d[i + k] - v) < 24)) n++; return n; })`);
const live = idle + ' && !!Ebm1Console.app.state.board';
const disabled = (...ids) => ids.map((i) => `document.getElementById('${i}').disabled`).join(' && ');
const unfold = (page, open = true) => page.evaluate(`document.getElementById('advanced').open = document.getElementById('controls').open = ${open}`);
const image = (name) => join(OUT, name + '.bin');
const MAC = '02:00:00:12:34:56';

await buildImages();
await withChrome(null, async ({ origin, open }) => {
  /* 1 */
  let page = await open('http', origin + '/index.html');
  check(await page.evaluate('document.documentElement.scrollHeight <= innerHeight'), 'http: fits 1440 x 900 without scrolling');
  const shown = await page.evaluate("[document.getElementById('m-min'), document.getElementById('m-max')].map((e) => e.textContent.replace(',', '')).join() === (({ who1, reply }) => who1.chip === 'esp32s3' && reply.min + ',' + reply.max)(EBM_DEMO_DATA.recordings[0])");
  check(shown && await badges(page) === 'Recorded,Recorded,Recorded', 'http: starts with a recording from an ESP32-S3, and every plot says Recorded');
  const ink = await inked(page);
  check(ink.every((n) => n > 300), 'http: traces drawn, coloured pixels ' + ink.join(', '));
  await layout(page, 'http');
  await page.shot('start.png');
  const [left, middle, wide] = await page.evaluate("(() => { const r = document.getElementById('scope').getBoundingClientRect(); return [r.left + 48, r.top + r.height / 2, r.width - 62]; })()");
  const mouse = (type, sample) => page.mouse(type, left + wide * sample / 4096, middle);
  await mouse('mouseMoved', 2040);
  check(/^40\.\d\d ms, 4,095$/.test(await page.text('#cursor')), 'http: the cursor shows the time and the value below it, ' + await page.text('#cursor'));
  await mouse('mousePressed', 1900); await mouse('mouseMoved', 2200);
  check(await page.evaluate("!document.getElementById('band').hidden && document.getElementById('cursor').hidden"), 'http: while the mouse is pressed, it marks a part of the plot');
  await mouse('mouseReleased', 2200);
  const part = await page.evaluate('[Ebm1Console.app.state.view.from, Ebm1Console.app.state.view.to]');
  check(Math.abs(part[0] - 1900) < 9 && Math.abs(part[1] - 2200) < 9 && await page.evaluate("document.getElementById('band').hidden && !document.getElementById('cursor').hidden"), 'http: and zooms in on it, on the samples ' + part.join(' to '));
  await layout(page, 'http, zoomed in');
  await page.shot('cursor.png');
  await page.press('#whole');
  const count = await page.evaluate('EBM_DEMO_DATA.recordings.length');
  for (let i = 0; i < count; i++) {
    await page.evaluate(`(() => { const s = document.getElementById('replay'); s.value = '${i}'; s.dispatchEvent(new Event('change')); })()`);
    await page.until(idle, 'recording ' + i);
  }
  check(!(await page.evaluate("!!document.querySelector('#log .bad')")) && await page.evaluate('Ebm1Console.app.state.view.recording') === count - 1, 'http: all ' + count + ' recordings open');
  check(await page.evaluate(disabled('single', 'repeat') + " && [...document.querySelectorAll('[data-op]')].every((b) => b.disabled)"), 'http: nothing pretends to measure without a board');
  await unfold(page);
  await layout(page, 'http, unfolded');
  await page.finish();

  page = await open('laptop', origin + '/index.html', { width: 1280, height: 720 });
  check(await page.evaluate("document.documentElement.scrollHeight <= innerHeight && document.getElementById('scope').clientHeight > 290"), 'laptop: fits 1280 x 720, with a plot ' + await page.evaluate("document.getElementById('scope').clientHeight") + ' pixels high');
  await layout(page, 'laptop');
  await unfold(page);
  await layout(page, 'laptop, unfolded');
  await page.shot('laptop.png');
  await page.finish();

  /* 2 */
  page = await open('file', pathToFileURL(join(ROOT, 'web/index.html')).href);
  check((await inked(page)).every((n) => n > 300), 'file: traces drawn');
  check(await page.evaluate("isSecureContext && 'serial' in navigator"), 'file: Web Serial is available');
  await page.finish();

  /* 3 */
  page = await open('phone', origin + '/index.html', { width: 390, height: 844, before: 'delete Navigator.prototype.serial' });
  check((await page.text('#no-serial')).includes('Use Chrome or Edge') && await page.evaluate(disabled('try', 'give-back', 'connect')) && !(await page.evaluate(disabled('open'))), 'phone: without Web Serial it says what to use, and captures still open');
  await layout(page, 'phone');
  await page.shot('phone.png');
  await unfold(page);
  await layout(page, 'phone, unfolded');
  await page.finish();

  /* 4. Before each connection the test sets what is plugged in: chip, own (the firmware in its flash) and so on. */
  const before = readFileSync(join(ROOT, 'tests/mock_rom.js'), 'utf8') + `;
    const boards = ${readFileSync(join(ROOT, 'tests/recorded_boards.json'), 'utf8')}.runs;
    Object.assign(globalThis, { chip: 'esp32s3', recorded: 's3_ram', signal: MockRom.scopeSignal(), options: {}, stale: false, own: 'Hello from the firmware of this board\\\\n' });
    Object.defineProperty(Navigator.prototype, 'serial', { configurable: true, get: () => ({ requestPort: async () => {
      const run = (tag) => boards.find((r) => r.tag === tag);
      globalThis.rom = new MockRom.MockRom({ chip, own, run: { ...run(recorded), scope: signal } });
      globalThis.fakePort = new MockRom.MockSerialPort(rom, { flashRun: run('c3_flash_boot1'), ...options });
      if (stale) { const open = fakePort.open; fakePort.open = async (o) => { await open.call(fakePort, o); setTimeout(() => fakePort.unplug()); }; }
      return fakePort;
    } }) });
    globalThis.say = (text) => fakePort.emit(Array.from(text, (c) => c.charCodeAt(0)));`;
  page = await open('scope', origin + '/index.html', { before });
  const need = async (value, what) => { check(value, what); };
  const press = async (id, seconds) => { await page.press('#' + id); await page.until(idle, id, seconds); };
  const says = async (part) => (await page.text('#status')).includes(part);

  const files = await scopeRound(page, need, MAC);
  check(await page.evaluate("rom.mode === 'own' && fakePort.opened === 0 && !rom.writtenFlash && rom.flash.every((b) => b === 0x5a)"), 'scope: the simulated board runs its own firmware, and its flash was never written');
  check(await badges(page) === 'Recorded,Recorded,Recorded', 'scope: without the board nothing is live');

  await press('try');
  await layout(page, 'scope with the test signal');
  await page.shot('test-signal-mock.png');
  await page.evaluate('signal.long = true'); await press('scope-stim');
  const mark = await page.evaluate("(() => { const c = document.getElementById('scope'), d = c.getContext('2d').getImageData(0, 10, c.width, 1).data, x = []; for (let i = 0; i < c.width; i++) if (d[i * 4] === 255 && d[i * 4 + 1] === 75) x.push(i); return [x[0], x.length, c.width]; })()");
  check(await page.text('#pulse-list') === TEST_SIGNAL && await page.text('#m-max') === '3,012', 'scope: a long pulse on the pin is in the list');
  check(Math.abs(mark[0] - (48 + (mark[2] - 62) * 1999.5 / 4096)) < 2 && Math.abs(mark[1] - (mark[2] - 62) * 75 / 4096) < 2, 'scope: and is marked at the right place of the plot, ' + mark[1] + ' pixels wide from pixel ' + mark[0]);
  await layout(page, 'scope with a marked pulse');
  await page.shot('long-pulse-mock.png');
  await page.press('#pulse-list button');
  check(await page.evaluate("(() => { const v = Ebm1Console.app.state.view; return v.from === 1850 && v.to === 2225; })()"), 'scope: a click on it zooms in');
  await page.shot('long-pulse-zoom-mock.png');

  await page.evaluate("signal.long = false"); await press('single');
  check(await page.text('#pulse-note') === 'No pulse is clearly longer or shorter.', 'scope: a steady signal has no unusual pulse');
  await page.press('#repeat'); await page.until('Ebm1Console.app.state.repeating', 'repeat');
  check(await page.evaluate(disabled('single', 'save', 'try') + ` && document.getElementById('repeat').textContent === 'Stop' && !(${disabled('repeat')}) && !(${disabled('give-back')})`), 'scope: while it repeats, it can be stopped and the board given back');
  await page.evaluate("document.getElementById('stop-odd').checked = signal.long = true"); await page.until(idle, 'stop at an unusual pulse');
  check(await says('unusual pulse') && (await page.text('#pulse-list')).includes('75 samples'), 'scope: Repeat stops at an unusual pulse');

  /* The long pulse starts at sample 2,000, and the signal has a period of 50 samples. */
  for (const [asked, info, at, hz] of [[48000, '48,076.9 per second (asked for 48,000)', '41.60 ms', '962.5'], [83333, '83,333.3 per second (asked for 83,333)', '24.00 ms', '1,668.3']]) {
    await page.type('#scope-rate', asked); await press('single');
    const pulse = await page.text('#pulse-list'), peak = await page.text('#fft-info');
    check((await page.text('#scope-info')).endsWith(info) && pulse.includes('at ' + at) && peak.startsWith('peak ~' + hz) && await page.evaluate('Ebm1Console.app.state.view.rate') === 2500000 / Math.floor(2500000 / asked), 'scope: asked for ' + asked + ', shows ' + info + ', the pulse at ' + at + ' and the peak at ' + peak.split(' ')[1].slice(1) + ' Hz');
  }
  await page.type('#scope-rate', 83334); await press('single');
  check(await says('from 10,000 to 83,333') && (await page.text('#rate-range')).includes('10,000 to 83,333') && await badges(page) === 'Live,Live,Live', 'scope: a rate that the ADC cannot do is not even sent');
  await page.type('#scope-rate', 50000);

  await page.evaluate("signal.fault = 'measurement'"); await press('single');
  const failed = await facts(page);
  check(failed === 'Failed: 4,000 of 4,096 samples, 96 samples missing or from another channel, 1 memory block not filled, DMA error 0x10 | Nothing, because the board sends no samples after a failed measurement' && await says('The measurement failed') && await badges(page) === 'none,none,none', 'scope: a failed measurement says why, and takes the old plot away');
  await layout(page, 'scope after a failed measurement');
  await page.shot('failed-measurement-mock.png');
  await page.evaluate("signal.fault = 'transfer'"); await press('single');
  const damaged = await facts(page);
  check(damaged === '4,096 of 4,096 samples, no DMA error | Damaged: block 3 has a wrong checksum' && await says('The samples arrived damaged') && await badges(page) === 'none,none,none', 'scope: a damaged transfer is told apart from it');
  await page.shot('damaged-transfer-mock.png');
  await page.evaluate('signal.fault = null'); await press('single');
  check(await says('Live.') && await badges(page) === 'Live,Live,Live', 'scope: the next snapshot is fine again');
  await page.evaluate('fakePort.unplug()'); await page.until('!Ebm1Console.app.state.io', 'unplugged');
  check(await says('The connection to the board ended.') && await badges(page) === 'Recorded,Recorded,Recorded' && await page.evaluate(disabled('single')), 'scope: an unplugged board is noticed, and its last snapshot is no longer live');

  for (const [name, plugged, text] of [
    ['ESP32-C3', { chip: 'esp32c3' }, 'This board has an ESP32-C3. The scope program is for the ESP32-S3, so nothing was loaded. Use a XIAO ESP32-S3, or build the program for the ESP32-C3 and load it under Advanced.'],
    ['unknown chip', { chip: 'esp32c6' }, 'This board has a chip that this page does not know. The scope program is for the ESP32-S3, so nothing was loaded. Use a XIAO ESP32-S3.'],
  ]) {
    await page.evaluate(`void Object.assign(globalThis, ${JSON.stringify(plugged)})`); await press('try');
    check(await page.text('#status') === text + ' The board was reset and runs its own firmware again.' && await page.evaluate("rom.mode === 'own' && fakePort.opened === 0 && !rom.log.some((op) => [2, 3, 5, 6, 7].includes(op))"), 'scope: ' + name + ' refused before anything is loaded, and given back');
    await layout(page, 'scope, ' + name);
  }
  await page.shot('other-chip-mock.png');
  await page.evaluate("chip = 'esp32s3'; options = { bootHeld: true }; document.getElementById('stop-odd').checked = false"); await press('try');
  await page.press('#repeat'); await page.until('Ebm1Console.app.state.repeating', 'repeat'); await page.press('#give-back'); await page.until('!Ebm1Console.app.state.io && ' + idle, 'given back');
  check(await says('Unplug it and plug it in again'), 'scope: giving back ends Repeat, and a board that stays in its loader is not called given back');
  await page.finish();

  /* Files, on a page that has never seen the board. */
  page = await open('files', origin + '/index.html');
  const [data] = files;
  await page.openCapture(...files);
  check(await page.text('#scope-info') === 'ESP32-S3 GPIO1, 4,096 samples, 50,000 per second' && await page.evaluate("!document.getElementById('test-badge').hidden") && await page.evaluate('Ebm1Console.app.state.view.file') === basename(data) && await badges(page) === 'Recorded,Recorded,Recorded', 'files: a saved capture opens without a board');
  await layout(page, 'files');
  await page.shot('opened-file-mock.png');
  await page.openCapture(data);
  check(await page.text('#scope-info') === '4,096 samples, sample rate unknown' && !/ ms|Hz/.test(await page.text('#pulse-usual') + await page.text('#fft-info')) && (await facts(page)).startsWith('Unknown'), 'files: without its details it counts samples and invents no rate');
  await layout(page, 'files without details');
  await page.shot('no-details-mock.png');
  await page.type('#file-rate', 100000); await page.press('#use-rate'); await page.until(idle, 'rate entered');
  check(await page.text('#scope-info') === '4,096 samples, 100,000 per second (entered by you)' && await page.text('#pulses-high') === '25 samples, 0.25 ms', 'files: until somebody enters one');
  const cut = join(OUT, 'cut.ebm1');
  writeFileSync(cut, Buffer.concat([readFileSync(data).subarray(0, 3 * 1052), readFileSync(data).subarray(4 * 1052)]));
  await page.openCapture(cut);
  check(await page.text('#scope-empty') === 'The file cut.ebm1 was refused. Wrong sequence: block 4 is missing.' && await badges(page) === 'none,none,none' && (await inked(page)).every((n) => n === 0) && await page.text('#scope-info') === '', 'files: a damaged file is refused with the reason, and the old plot is gone');
  await page.shot('refused-file-mock.png');
  await page.finish();

  /* 5 */
  page = await open('advanced', origin + '/index.html', { before });
  await page.evaluate("void Object.assign(globalThis, { chip: 'esp32c3', recorded: 'c3_ram', signal: undefined, own: '' })");
  await unfold(page);
  await page.evaluate('stale = true'); await press('connect');
  check(await says('Unplug the board, plug it in again') && await page.text('#connect') === 'Connect board', 'advanced: a port left behind by esptool says what to do, and Connect works again');
  await page.evaluate('stale = false'); await press('connect');
  check(await says('Port open.') && await badges(page) === 'none,none,none', 'advanced: port opens, recorded data is cleared');
  check(await page.evaluate("[...document.querySelectorAll('[data-op]')].every((b) => b.disabled)"), 'advanced: controls stay disabled without firmware');
  await page.choose(image('ebm_s3_mcp_rpc_ram')); await press('run-ram');
  check((await page.text('#log')).includes('image is for ESP32-S3 but the board is ESP32-C3') && await page.evaluate('rom.memory.size === 0'), 'advanced: S3 image refused on a C3');
  const spoiled = readFileSync(image('ebm_c3_mcp_rpc_ram')); spoiled[999] ^= 1;
  writeFileSync(image('damaged'), spoiled);
  await page.choose(image('damaged'));
  check((await page.text('#image-info')).includes('refused') && await page.evaluate(disabled('run-ram', 'flash')), 'advanced: damaged image refused, both buttons disabled');
  await page.choose(image('ebm_c3_mcp_rpc_ram'));
  check(await page.evaluate('!' + disabled('run-ram') + ' && ' + disabled('flash')), 'advanced: RAM image enables only the RAM button');
  await page.press('#run-ram'); await page.until(live, 'ram');
  check(await says('Flash was not written.') && await page.evaluate('!rom.writtenFlash && rom.entered === 0x40380080') && (await page.text('#who1')).includes('ebm-mcp-rpc-ram'), 'advanced: C3 image runs from RAM, flash untouched');
  await page.evaluate("document.getElementById('scope-stim').checked = true; document.getElementById('scope-n').value = 256"); await press('single');
  check(await page.text('#m-min') === '1,679' && await page.text('#scope-info') === 'ESP32-C3 GPIO4, 256 samples, 50,000 per second' && await page.text('#measured') === '256 of 256 samples', 'advanced: an answer of older firmware is shown with the rate that was asked for');
  for (const s of ['[data-op=gpio][data-val="1"]', '[data-op=pwm]', '[data-op=i2c_scan]']) { await page.press(s); await page.until(idle, s); }
  await page.type('#gpio-pin', 19);
  await page.press('[data-op=gpio][data-val="1"]'); await page.until(idle, 'protected pin');
  const answers = await page.text('#log');
  for (const part of ['GPIO10 out, reads 1', '10000 Hz, 50 %, 20 edges', 'no device answered', 'GPIO19 refused by the chip: protected pin']) check(answers.includes(part), 'advanced: log shows "' + part + '"');
  await page.choose(image('ebm_c3_mcp_rpc_flash'));
  await page.press('#flash');
  await page.type('#confirm-word', 'flash');
  check(await page.evaluate("!document.getElementById('confirm').hidden && document.getElementById('confirm-yes').disabled && !rom.writtenFlash"), 'advanced: flash waits for the exact word');
  await layout(page, 'advanced with confirmation open');
  await page.shot('confirm-flash-mock.png');
  await page.type('#confirm-word', 'FLASH'); await page.press('#confirm-yes');
  await page.until(live, 'flash');
  check(await says('The scope program runs from flash.') && (await page.text('#who1')).includes('ebm-mcp-rpc-flash'), 'advanced: flash image written, reset and running');
  const written = readFileSync(image('ebm_c3_mcp_rpc_flash'));
  check(await page.evaluate(`EspRomSlip.toHex(EspRomSlip.sha256(rom.flash.slice(0, ${written.length})))`) === createHash('sha256').update(written).digest('hex'), 'advanced: mock flash holds the exact image');

  /* Somebody's own program. It never announces itself, so only its output shows. */
  const prints = async (line, what) => { await page.evaluate(`say(${JSON.stringify(line + '\n')})`); await page.until(`document.getElementById('log').textContent.includes(${JSON.stringify(line)})`, what); };
  const off = "[...document.querySelectorAll('[data-op]')].every((b) => b.disabled) && document.getElementById('who1').textContent + document.getElementById('m-min').textContent === ''";
  await page.evaluate("rom.run = { boot_text: 'mode_flash=00000000\\n', exchanges: [] }; fakePort.flashRun = { boot_text: 'mode_flash=00000001\\n', exchanges: [] };");
  await page.choose(image('ebm_c3_starter_ram'));
  check((await page.text('#image-info')).includes('Not the scope program'), 'own program: the page does not know it');
  await press('run-ram');
  check(await says('Started from RAM. Flash was not written.') && await page.evaluate(off), 'own program: started from RAM, controls stay off, old data is gone');
  await prints('Hello from RAM 1', 'own program prints'); await prints('Hello from RAM 2', 'own program keeps printing');
  await page.evaluate("say('flood\\n'.repeat(20000))"); await prints('after the flood', 'own program prints fast');
  check(await page.evaluate("document.getElementById('log').childElementCount <= 300"), 'own program: fast output does not pile up');
  await page.choose(image('ebm_c3_starter_flash'));
  await page.press('#flash'); await page.type('#confirm-word', 'FLASH'); await press('confirm-yes');
  check(await says('Flash written and board restarted.') && await page.evaluate(off), 'own program: written to flash and restarted, controls stay off');
  await prints('Hello from flash 1', 'own program prints from flash');
  await layout(page, 'own program');
  await page.shot('own-program-mock.png');
  await press('connect');
  check(await says('The program on the board keeps running.') && await page.evaluate('fakePort.opened === 0'), 'own program: disconnect closes the port and nothing else');

  /* A simulated ESP32-C5 with a program that waits for G, like bring-up. The port is opened by the button that loads it. */
  await page.evaluate("chip = 'esp32c5'"); await press('connect');
  await page.evaluate('rom.run = fakePort.flashRun = MockRom.waitingProgram()');
  check(await page.evaluate("document.getElementById('start').hidden"), 'Start: no button before a program asks for G');
  await page.press('#flash'); await page.type('#confirm-word', 'FLASH'); await press('confirm-yes');
  check((await page.text('#log')).includes('image is for ESP32-C3 but the board is ESP32-C5') && await page.evaluate('!rom.writtenFlash'), 'C5: C3 image refused');
  await page.choose(image('ebm_c5_bringup_ram'));
  check((await page.text('#image-info')).startsWith('ESP32-C5 RAM image'), 'C5: the page knows the image');
  await press('run-ram');
  check(await says('Started from RAM. Flash was not written.') && (await page.text('#log')).includes('ESP32-C5, MAC ' + MAC) && await page.evaluate('!rom.writtenFlash && rom.entered === 0x40800000'), 'C5: started from RAM, flash untouched');
  await page.until("!document.getElementById('start').hidden && !document.getElementById('start').disabled", 'Start button');
  await layout(page, 'Start button');
  await page.shot('start-button-mock.png');
  await page.press('#start'); await page.until("document.getElementById('log').lastElementChild.textContent.startsWith('DONE=')", 'DONE');
  const startLog = await page.text('#log');
  check(startLog.includes('EBM1: 2 packets and the end record, all checksums right') && !/[^\x20-\x7e\n]/.test(startLog) && await page.evaluate("!rom.halted && document.getElementById('start').hidden"), 'Start: the program runs to its end, its packets are one line, and the button is gone');
  await page.choose(image('ebm_c5_bringup_flash'));
  await page.press('#flash');
  check((await page.text('#confirm-text')).startsWith('This erases 32 KiB at 0x2000 '), 'C5: the confirmation names the ESP32-C5 flash offset');
  await layout(page, 'C5 with confirmation open');
  await page.type('#confirm-word', 'FLASH'); await press('confirm-yes');
  const c5Flash = readFileSync(image('ebm_c5_bringup_flash'));
  check(await says('Flash written and board restarted.') &&
    await page.evaluate(`EspRomSlip.toHex(EspRomSlip.sha256(rom.flash.slice(0x2000, 0x2000 + ${c5Flash.length})))`) === createHash('sha256').update(c5Flash).digest('hex'), 'C5: mock flash holds the exact image at 0x2000');
  await page.finish();
});
