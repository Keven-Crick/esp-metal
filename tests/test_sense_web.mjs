// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Checks web/sense.html: that it loads nothing, that its recordings are what baremetal/dsp/rf_sense.c makes, that no damaged line
// gets onto the screen, and the page itself in headless Chrome, with the recordings and with a simulated board. No hardware is involved.
//
//   node tests/test_sense_web.mjs            needs Node 22, make, gcc and Chrome. Set CHROME if it is not /usr/bin/google-chrome
//   node tests/test_sense_web.mjs --update   puts new recordings into the page, after a change to rf_sense.c
//
// Screenshots go to build/web/.
import { execFileSync, spawn } from 'node:child_process';
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import vm from 'node:vm';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const OUT = join(ROOT, 'build/web'), PAGE = join(ROOT, 'web/sense.html');
const CHROME = process.env.CHROME || '/usr/bin/google-chrome';

let failures = 0;
const check = (value, what) => { if (value !== true) failures++; console.log((value === true ? 'ok   ' : 'FAIL ') + what); };
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/* ---------- Recordings ---------- */

mkdirSync(OUT, { recursive: true });
execFileSync('make', ['-s', '-C', join(ROOT, 'baremetal'), 'check-rf_sense', 'OUT=../build/web'], { stdio: ['ignore', 'ignore', 'inherit'] });
const engine = (name) => execFileSync(join(OUT, 'host_rf_sense_asan'), ['--session', name], { encoding: 'utf8' });
const block = (name) => new RegExp(`(<script type="text/plain" id="recording-${name}">\n)([^<]*)(</script>)`);

let html = readFileSync(PAGE, 'utf8');
if (process.argv.includes('--update')) {
  for (const name of ['room', 'noise']) html = html.replace(block(name), (_, open, old, close) => open + engine(name) + close);
  writeFileSync(PAGE, html);
}
const recorded = Object.fromEntries(['room', 'noise'].map((name) => [name, block(name).exec(html)?.[2] ?? '']));
for (const name of ['room', 'noise']) check(recorded[name].length > 1000 && recorded[name] === engine(name), `recording ${name}: the same bytes as rf_sense.c makes now`);

/* ---------- The file by itself ---------- */

const scripts = [...html.matchAll(/<script>\n([\s\S]*?)<\/script>/g)].map((m) => m[1]);
const links = [...html.matchAll(/(?:src|href)\s*=\s*["']([^"']*)/g)].map((m) => m[1]);
check(scripts.length === 1 && links.join() === 'data:,', 'one script, and no link but the empty icon');
check(!/https?:|\/\/[a-z]|@import|url\(|\bfetch\b|XMLHttpRequest|WebSocket|EventSource|sendBeacon|\bimport\b|\beval\b|innerHTML|document\.write/.test(html.replace(/recording-[\s\S]*/, '')), 'nothing in it loads or sends anything, or turns data into HTML');
check(html.includes(`content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data:"`), 'and the browser is told not to let it');
check(!/skeleton|pose|person count|heart/i.test(html), 'no word of a skeleton, a pose or a heart');

const box = vm.createContext({ module: { exports: {} } });
vm.runInContext(scripts[0], box);
const { SenseError, parseSense, LineReader, History, longestRun, stretches, reportAt, missing, OWN, limitOf, verdict, quietLimit, reason } = box.module.exports;
const refused = (line) => { try { parseSense(line); return false; } catch (e) { return e instanceof SenseError; } };
const lines = Object.fromEntries(Object.entries(recorded).map(([k, v]) => [k, v.trimEnd().split('\n')]));
const room = lines.room.map(parseSense), noise = lines.noise.map(parseSense);

/* ---------- What the recordings show ---------- */

const phase = (from, to) => room.filter((r) => r.t_ms > from * 1000 && r.t_ms <= to * 1000);
const every = (list, test) => list.length > 0 && list.every(test);
const quiet = (r) => r.state === 'QUIET' && r.breath_valid === 0;
check(every(phase(0, 8), quiet), 'room: quiet for 8 s');
check(every(phase(10, 18), (r) => r.state === 'MOVING' && r.motion > r.limit && !r.breath_valid), 'room: then a walk is MOVING, without a rate');
check(every(phase(22, 57), quiet), 'room: no rate before 38 s of calm have passed');
check(every(phase(63, 74), (r) => r.state === 'PRESENT_STILL' && Math.abs(r.breath_bpm_x10 - 150) <= 10), 'room: breathing at 15 per minute is found within 1 per minute');
check(phase(74, 80).some((r) => r.state === 'IMPACT_SPIKE') && room.at(-1).impacts === 1 && every(phase(75, 92), (r) => !r.breath_valid), 'room: one burst, and the rate is gone at once');
check(every(phase(82, 92), quiet), 'room: quiet again');
check(every(noise, (r) => quiet(r) && !r.impacts) && noise.at(-1).calm_pct === 100, 'noise: 50 s of calm noise give no state but QUIET, and no rate');
check(reason(noise.at(-1), OWN).includes('No line stands out') && reason(room[30], OWN).includes('38 s without motion'), 'the page says why there is no rate');

/* ---------- Thresholds ---------- */

const both = [...room, ...noise], tuned = (tune) => ({ ...OWN, ...tune });
const walk = phase(10, 18), breath = phase(63, 74);
check(every(both, (r) => { const v = verdict(r, OWN); return v.state === r.state && v.bpm === r.breath_bpm_x10 / 10; }), "with the board's own thresholds the page says what the board says");
let invented = 0, hidden = 0;
for (const base of [0, 1, 3000, 1e9]) for (const motion of [-12, 0, 12]) for (const line of [12, 18, 24, 30]) for (const r of both) {
  const { state, bpm } = verdict(r, { base, motion, line });
  if (bpm && (r.breath_valid !== 1 || bpm !== r.breath_bpm_x10 / 10 || (line > 12 && r.snr_db_x10 < line * 10))) invented++;
  if ((state === 'PRESENT_STILL') !== bpm > 0) invented++;
  if (!bpm && r.breath_valid) hidden++;
}
check(invented === 0 && hidden > 0, 'no setting shows a rate that the board did not find, but a stronger demand hides one');
const quiet5s = room.slice(6, 16), taken = tuned({ base: quietLimit(quiet5s) }), blind = tuned({ base: quietLimit(walk.slice(-10)) });
check(taken.base > quiet5s.at(-1).limit / 2 && taken.base < quiet5s.at(-1).limit * 2, `Calibrate in a quiet room comes close to the board: ${taken.base} and ${quiet5s.at(-1).limit}`);
check(every(walk, (r) => verdict(r, taken).state === 'MOVING') && every(breath, (r) => verdict(r, taken).bpm > 0), 'and then the walk and the breathing are found as before');
check(every(walk, (r) => verdict(r, blind).state === 'QUIET'), 'Calibrate during a walk takes the walk for quiet');
check(limitOf(room[0], tuned({ motion: 10 })) === room[0].limit * 10 && phase(4, 8).some((r) => verdict(r, tuned({ motion: -12 })).state === 'MOVING'), 'the motion threshold moves in decibels, down to where noise counts as motion');
check(reason(breath[0], tuned({ line: 30 })) === 'The line is below your 30 dB', 'and the page says when it was the own threshold');

/* ---------- Damage ---------- */

const still = lines.room.find((l) => l.includes('"breath_valid":1')), calm = lines.room[0];
const swap = (line, from, to) => { const out = line.replace(from, to); if (out === line) throw new Error('nothing to swap: ' + from); return out; };
check(Array.from({ length: still.length }, (_, i) => still.slice(0, i)).every(refused), 'a line that breaks off is refused at every length');
const wrong = {
  'a rate without a valid line': swap(still, '"breath_valid":1', '"breath_valid":0'),
  'a rate in a line that says there is none': swap(calm, '"breath_bpm_x10":0', '"breath_bpm_x10":150'),
  'a rate below 12 dB': swap(still, /"snr_db_x10":\d+/, '"snr_db_x10":90'),
  'a rate without calm': swap(still, /"calm_pct":\d+/, '"calm_pct":40'),
  'a rate of 40 per minute': swap(still, /"breath_bpm_x10":\d+/, '"breath_bpm_x10":400'),
  'presence without a valid line': swap(calm, '"QUIET"', '"PRESENT_STILL"'),
  'an unknown state': swap(calm, '"QUIET"', '"ASLEEP"'),
  'an unknown field': swap(calm, '"v":1,', '"v":1,"pose":1,'),
  'a field twice': swap(calm, '"v":1,', '"v":1,"v":1,'),
  'another version': swap(calm, '"v":1,', '"v":2,'),
  'a fraction': swap(calm, /"var":\d+/, '"var":1.5'),
  'a short list': swap(calm, /"trace":\[-?\d+,/, '"trace":['),
  'too many subcarriers': swap(calm, '"n":52', '"n":65'),
  'markup as source': swap(calm, '"computed"', '"<b>x</b>"'),
  'spaces': swap(calm, '"v":1,', '"v": 1,'),
};
for (const [what, line] of Object.entries(wrong)) check(refused(line), 'refused: ' + what);

let x = 1, accepted = 0, bad = 0;
const random = (n) => { x ^= x << 13; x >>>= 0; x ^= x >>> 17; x ^= x << 5; x >>>= 0; return x % n; };
for (let i = 0; i < 20000; i++) {
  const line = lines.room[random(lines.room.length)], at = random(line.length);
  try {
    const r = parseSense(line.slice(0, at) + String.fromCharCode(32 + random(95)) + line.slice(at + 1));
    accepted++;
    if ((r.breath_valid === 1) !== (r.breath_bpm_x10 >= 85) || (r.breath_valid === 0 && r.breath_bpm_x10 !== 0)) bad++;
  } catch (e) { if (!(e instanceof SenseError)) bad++; }
}
check(bad === 0 && accepted < 14000, `20000 lines with one wrong byte: ${accepted} still make sense, none shows a rate that is not valid`);

const boot = 'mode_flash=00000001\r\nWHO1 {"schema_version":1}\r\n', all = boot + recorded.room.replaceAll('\n', '\r\n');
for (const size of [1, 7, 64, 5000]) {
  const reader = new LineReader(), items = [];
  for (let i = 0; i < all.length; i += size) items.push(...reader.feed(all.slice(i, i + size)));
  check(items.length === room.length + 2 && JSON.stringify(items.slice(2).map((i) => i.report)) === JSON.stringify(room) && !reader.damaged, `in pieces of ${size} bytes: every report, the boot text apart, no damage`);
}
const reader = new LineReader();
reader.feed(calm.slice(0, 60) + calm.slice(70) + '\n');
check(reader.damaged === 1 && reader.feed(calm + '\n').length === 1 && reader.damaged === 0, 'a hole from before anybody listened is no damage once whole reports arrive');
check(reader.feed(calm.slice(0, 200) + still + '\n').length === 1 && reader.damaged === 1, 'a lost line end costs one report, not two');
reader.feed('SENSE1 ' + 'x'.repeat(5000));
check(reader.damaged === 2 && reader.rest === '', 'a line without an end does not pile up');
const history = new History();
for (const i of [0, 1, 2, 5, 6]) history.add(room[i]);
check(history.lost === 2 && history.total === 5, 'missing reports are counted');
history.add(room[0]);
check(history.lost === 0 && history.total === 1, 'a restarted board starts a new history');
/* The same reports, but a minute passes between the tenth and the next: 120 reports got lost, or the sensor was silent. */
const later = (lost) => room.slice(0, 20).map((r, i) => i < 10 ? r : { ...r, seq: r.seq + lost, t_ms: r.t_ms + 60000 });
check([120, 0].every((lost) => stretches(later(lost)).map((part) => part.length).join() === '10,10' && missing(later(lost)) === lost) && stretches(room).length === 1 && missing(room) === 0, 'a minute without reports is a break, and only lost reports count as lost');
const covers = (t) => reportAt(later(120), t)?.t_ms;
check(covers(4501) === 5000 && covers(5000) === 5000 && covers(5001) === undefined && covers(65000) === undefined && covers(65001) === 65500, 'every moment has the report that covers it, or none');
check(longestRun([room[99], ...room.slice(0, 5), ...room.slice(3, 60), ...noise.slice(0, 20)]).length === 57 && longestRun([]).length === 0, 'of a log with restarts the longest run counts');

/* ---------- Chrome ---------- */

/* One browser over a pipe: no port, no network. It has to end by itself and leave nothing behind. */
async function withChrome(work) {
  const profile = mkdtempSync(join(tmpdir(), 'sense_chrome_'));
  const child = spawn(CHROME, ['--headless=new', '--disable-gpu', '--no-first-run', '--hide-scrollbars', '--remote-debugging-pipe', '--user-data-dir=' + profile, 'about:blank'],
    { detached: true, stdio: ['ignore', 'ignore', 'ignore', 'pipe', 'pipe'] });
  const gone = new Promise((done) => { child.on('exit', done); child.on('error', done); });
  const waiting = new Map(), listeners = [];
  let id = 0, rest = '';
  child.stdio[4].setEncoding('utf8').on('data', (d) => {
    const parts = (rest + d).split('\0');
    rest = parts.pop();
    for (const m of parts.map((p) => JSON.parse(p))) {
      if (!m.id) { listeners.forEach((l) => l(m)); continue; }
      const { done, fail } = waiting.get(m.id);
      waiting.delete(m.id);
      if (m.error) fail(new Error(m.error.message)); else done(m.result);
    }
  });
  child.stdio[3].on('error', () => {});
  const send = (method, params = {}, sessionId) => Promise.race([
    new Promise((done, fail) => { waiting.set(++id, { done, fail }); child.stdio[3].write(JSON.stringify({ id, method, params, sessionId }) + '\0'); }),
    gone.then(() => { throw new Error('Chrome ended'); }), new Promise((_, fail) => setTimeout(() => fail(new Error('no answer to ' + method)), 60000).unref())]);
  await send('Browser.setDownloadBehavior', { behavior: 'allow', downloadPath: join(profile, 'saved') });
  try { await work(send, listeners, join(profile, 'saved')); } catch (e) { check(false, e.stack.replaceAll(ROOT, '.')); }
  await send('Browser.close').catch(() => {});
  const code = await Promise.race([gone, sleep(15000).then(() => 'still running')]);
  let left = true;
  for (const end = Date.now() + 10000; left && Date.now() < end; await sleep(50)) try { process.kill(-child.pid, 0); } catch { left = false; }
  if (left) try { process.kill(-child.pid, 'SIGKILL'); await sleep(200); } catch { /* gone after all */ }
  rmSync(profile, { recursive: true, force: true });
  check(code === 0 && !left && !existsSync(profile), 'Chrome ended by itself with code 0, no process and no file is left');
}

async function openPage(send, listeners, name, { width = 1440, height = 900, before = '' } = {}) {
  const { targetId } = await send('Target.createTarget', { url: 'about:blank' });
  const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true });
  const call = (m, p) => send(m, p, sessionId), problems = [], requests = [];
  listeners.push(({ sessionId: s, method, params }) => {
    if (s !== sessionId) return;
    if (method === 'Runtime.exceptionThrown') problems.push(params.exceptionDetails.exception?.description || params.exceptionDetails.text);
    if (method === 'Runtime.consoleAPICalled') problems.push('console.' + params.type + ' ' + params.args.map((a) => a.value ?? a.description).join(' '));
    if (method === 'Log.entryAdded') problems.push(params.entry.level + ': ' + params.entry.text);
    if (method === 'Network.requestWillBeSent') requests.push(params.request.url);
  });
  for (const domain of ['Page', 'Runtime', 'Log', 'Network']) await call(domain + '.enable');
  await call('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile: width < 600 });
  if (before) await call('Page.addScriptToEvaluateOnNewDocument', { source: before });
  const run = async (expression) => {
    const r = await call('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true, userGesture: true });
    if (r.exceptionDetails) throw new Error(name + ': ' + (r.exceptionDetails.exception?.description || r.exceptionDetails.text));
    return r.result.value;
  };
  const until = async (expression, what) => {
    for (const end = Date.now() + 20000; Date.now() < end; await sleep(50)) if (await run(expression)) return;
    throw new Error(name + ': never became true: ' + what);
  };
  const text = (id) => run(`document.getElementById('${id}').innerText`);
  const press = (id) => run(`document.getElementById('${id}').click()`);
  const set = (id, value, event) => run(`(() => { const e = document.getElementById('${id}'); e.value = '${value}'; e.dispatchEvent(new Event('${event}')); })()`);
  const drawn = () => until('!RfSense.dirty && !RfSense.busy', 'drawn');
  const open = async (path) => { const { result } = await call('Runtime.evaluate', { expression: "document.getElementById('file')" }); await call('DOM.setFileInputFiles', { files: [path], objectId: result.objectId }); };
  const shot = async (file) => writeFileSync(join(OUT, file), Buffer.from((await call('Page.captureScreenshot', { format: 'png' })).data, 'base64'));
  /* Show the report at t seconds and wait until it is drawn. */
  const show = async (t) => { await run(`RfSense.seek(RfSense.recording.findIndex((r) => r.t_ms >= ${t} * 1000))`); await until('!RfSense.dirty', 'drawn'); };
  const layout = async () => {
    const bad = await run(`(() => {
      const bad = [], seen = (e) => e.offsetParent && e.clientWidth;
      if (document.documentElement.scrollWidth > innerWidth) bad.push('page is ' + document.documentElement.scrollWidth + ' px wide');
      for (const e of document.querySelectorAll('h2,p,span,b,dt,dd,output,button,label')) if (seen(e) && e.scrollWidth > e.clientWidth + 1) bad.push('clipped: ' + e.textContent.trim().slice(0, 30));
      for (const c of document.querySelectorAll('.plot canvas')) if (c.clientHeight < 80 || c.clientHeight > 420) bad.push(c.id + ' is ' + c.clientHeight + ' px high');
      const pen = document.createElement('canvas').getContext('2d');
      for (const e of document.querySelectorAll('select')) if (seen(e)) { pen.font = getComputedStyle(e).font; if (pen.measureText(e.selectedOptions[0].text).width > e.clientWidth - 30) bad.push('cut off: ' + e.selectedOptions[0].text); }
      const boxes = [...document.querySelectorAll('header > *, section')].filter((e) => e.offsetParent).map((e) => [e, e.getBoundingClientRect()]);
      boxes.forEach(([a, r], i) => boxes.slice(i + 1).forEach(([b, q]) => { if (r.left < q.right - 1 && q.left < r.right - 1 && r.top < q.bottom - 1 && q.top < r.bottom - 1) bad.push('overlap: ' + a.textContent.trim().slice(0, 20) + ' and ' + b.textContent.trim().slice(0, 20)); }));
      return bad;
    })()`);
    check(bad.length === 0, `${name}: nothing is cut off or overlaps` + (bad.length ? ': ' + bad.join(' | ') : ''));
  };
  const finish = async () => {
    check(problems.length === 0, `${name}: no error and no message in the console` + (problems.length ? ': ' + problems.join(' | ') : ''));
    check(requests.filter((u) => !u.startsWith('blob:')).join() === pathToFileURL(PAGE).href, `${name}: the page itself is the only request`);
    await send('Target.closeTarget', { targetId });
  };
  await call('Page.navigate', { url: pathToFileURL(PAGE).href });
  await until('!!globalThis.RfSense && RfSense.recording.length > 0 && !RfSense.dirty', 'first report drawn');
  return { run, until, text, press, set, drawn, open, shot, show, layout, finish };
}

/* A serial port that the test talks through: board(text) is what a board sends, sent holds what the page wrote. */
const FAKE_PORT = `(() => {
  let feed;
  const port = { opened: 0, sent: '', async open() { this.opened++;
      this.readable = new ReadableStream({ start: (c) => { feed = c; } });
      this.writable = new WritableStream({ write: (b) => { port.sent += String.fromCharCode(...b); } }); },
    async close() { this.opened--; this.readable = this.writable = null; } };
  Object.defineProperty(Navigator.prototype, 'serial', { configurable: true, get: () => ({ requestPort: async () => port }) });
  globalThis.fakePort = port;
  globalThis.board = (text) => feed.enqueue(new TextEncoder().encode(text));
  globalThis.unplug = () => { port.readable = null; feed.error(new Error('The device has been lost.')); };
})()`;

if (!existsSync(CHROME)) check(false, `${CHROME} is missing. Set CHROME to check the page itself`);
else await withChrome(async (send, listeners, saved) => {
  let page = await openPage(send, listeners, 'desktop');
  check((await page.text('badge')) === 'RECORDED: COMPUTED, NOT MEASURED', 'desktop: the badge says RECORDED, and that nothing was measured');
  check(await page.run('document.documentElement.scrollHeight <= innerHeight'), 'desktop: fits 1440 x 900 without scrolling');
  const start = await page.run('RfSense.cursor');
  await page.until(`RfSense.cursor > ${start} + 3`, 'replay runs');
  for (const [t, state, bpm] of [[6, 'Quiet', '--'], [15, 'Moving', '--'], [40, 'Quiet', '--'], [76.5, 'Burst', '--'], [92, 'Quiet', '--'], [70, 'Present, still', '15.0']]) {
    await page.show(t);
    check((await page.text('state')) === state && (await page.text('bpm')) === bpm, `desktop: at ${t} s ${state}, rate ${bpm}`);
    if (t !== 6 && t !== 40) await page.shot(`sense-${t}s.png`);
  }
  await page.layout();
  const colours = await page.run(`['trace', 'sub', 'band', 's-motion'].map((id) => { const c = document.getElementById(id), d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data, seen = new Set(); for (let i = 0; i < d.length; i += 4) if (d[i + 3] > 200) seen.add(d[i] << 16 | d[i + 1] << 8 | d[i + 2]); return seen.size; })`);
  check(colours[0] > 20 && colours[1] > 12 && colours[2] > 30 && colours[3] > 3, 'desktop: trace, heat maps and meters are drawn, colours ' + colours.join(', '));

  await page.press('to-data'); await page.drawn();
  const json = () => page.run("JSON.stringify(JSON.parse(document.getElementById('json').textContent))");
  check((await json()) === JSON.stringify(room.find((r) => r.t_ms >= 70000)), 'tools: JSON shows the report as it came');
  const point = async (seconds) => { await page.run(`(() => { const c = document.getElementById('trace'), b = c.getBoundingClientRect(); c.dispatchEvent(new PointerEvent('pointermove', { clientX: b.right - (b.width - 48) * ${seconds} / 120, clientY: b.top + 40 })); })()`); await page.drawn(); };
  const leave = async () => { await page.run("document.getElementById('trace').dispatchEvent(new PointerEvent('pointerleave'))"); await page.drawn(); };
  await point(55.25);
  check((await page.text('state')) === 'Moving' && (await page.text('clock')) === '15.0 s' && await page.run('RfSense.mark.ago') === 55000 && JSON.parse(await json()).t_ms === 15000, 'tools: the pointer shows the state and the JSON of 55 s before');
  await page.shot('sense-pointer.png');
  await leave();
  await page.set('line-db', 30, 'input'); await page.drawn();
  check((await page.text('bpm')) === '--' && (await page.text('why')) === 'The line is below your 30 dB', 'tools: a higher breathing threshold hides the rate and says so');
  await page.press('defaults'); await page.drawn();
  check((await page.text('bpm')) === '15.0', "tools: Defaults brings the board's own thresholds back");
  await page.show(15); await page.press('calibrate'); await page.drawn();
  check((await page.text('state')) === 'Quiet' && (await page.text('tuned')).startsWith('Your thresholds'), 'tools: Calibrate takes the last 5 s for quiet, and the page says that the threshold is not the one of the board');
  await page.press('defaults');

  await page.press('save');
  let log;
  for (const end = Date.now() + 10000; !log && Date.now() < end; await sleep(50)) log = existsSync(saved) ? readdirSync(saved).find((f) => f.endsWith('.log')) : undefined;
  check(!!log && readFileSync(join(saved, log), 'utf8') === recorded.room, 'tools: Save log writes the same lines again');
  writeFileSync(join(saved, 'own.log'), boot + swap(calm, '"computed"', '"selfcheck"') + '\n' + recorded.room.replaceAll('"computed"', '"csi-esp32c3"'));
  await page.open(join(saved, 'own.log'));
  await page.until(`RfSense.extra && RfSense.recording.length === ${room.length} && !RfSense.dirty`, 'log opened');
  check((await page.text('badge')) === 'RECORDED: csi-esp32c3', 'tools: Open log replays a saved log, and the badge names its source');

  writeFileSync(join(saved, 'gap.log'), later(120).map((r) => 'SENSE1 ' + JSON.stringify(r) + '\n').join(''));
  await page.open(join(saved, 'gap.log'));
  await page.until('RfSense.recording.length === 20 && !RfSense.dirty', 'log with a gap opened');
  await page.run('RfSense.seek(10)'); await page.drawn();
  check((await page.text('counts')) === '11, 120 lost' && (await page.text('clock')) === '65.5 s', 'gap: the lost reports are counted: ' + await page.text('counts'));
  /* Coloured pixels between two moments, in seconds before the last report. The grid is grey. */
  const ink = (id, from, to) => page.run(`(() => { const c = document.getElementById('${id}'), left = '${id}'.startsWith('s-') ? 0 : 48, x = (s) => Math.round(c.width - s / 120 * (c.width - left));
    const copy = new OffscreenCanvas(c.width, c.height).getContext('2d', { willReadFrequently: true }); copy.drawImage(c, 0, 0);
    const d = copy.getImageData(x(${from}), 0, x(${to}) - x(${from}), c.height).data; let n = 0;
    for (let i = 0; i < d.length; i += 4) if (d[i + 3] && Math.max(d[i], d[i + 1], d[i + 2]) - Math.min(d[i], d[i + 1], d[i + 2]) > 30) n++; return n; })()`);
  const inside = [], before = [];
  for (const id of ['trace', 'sub', 'band', 's-var', 's-motion', 's-breath', 's-power']) { inside.push(await ink(id, 60, 1)); if (id !== 'band') before.push(await ink(id, 65, 61)); } /* the first bands are all zero, so black */
  check(inside.every((n) => n === 0) && before.every((n) => n > 0), 'gap: every plot is empty for that minute and has the reports before it where they belong, coloured pixels ' + inside.join(' ') + ' and ' + before.join(' '));
  await point(60.6);
  check((await page.text('clock')) === '5.0 s' && await page.run('RfSense.mark.ago') === 60500, 'gap: the pointer says that the report before it was 60.5 s earlier');
  await point(30);
  check((await page.text('state')) === 'No data' && (await page.text('bpm')) === '--' && /^35\.[45] s$/.test(await page.text('clock')) && (await page.text('badge')).startsWith('RECORDED'), 'gap: inside it there is no state and no rate, only the time');
  await page.shot('sense-gap.png');
  await leave();
  await page.set('speed', 16, 'change'); await page.run('RfSense.seek(9)'); await page.press('play');
  await page.until("RfSense.cursor === 9 && RfSense.passed > 20000 && document.getElementById('state').innerText === 'No data'", 'the replay lets the time pass');
  await page.until("RfSense.cursor > 10 && document.getElementById('state').innerText === 'Quiet'", 'and goes on after it');
  check(true, 'gap: the replay lets the minute pass without data, then goes on');

  writeFileSync(join(saved, 'empty.log'), boot);
  await page.open(join(saved, 'empty.log'));
  await page.until("document.getElementById('status').innerText.includes('empty.log has no SENSE1 line')", 'empty log refused');

  await page.set('which', 'noise', 'change');
  await page.show(50);
  check((await page.text('state')) === 'Quiet' && (await page.text('bpm')) === '--' && (await page.text('why')).includes('No line stands out'), 'desktop: the control ends quiet, without a rate, and says why');
  await page.shot('sense-noise.png');
  await page.finish();

  for (const [name, width, height] of [['laptop', 1280, 720], ['phone', 390, 844]]) {
    page = await openPage(send, listeners, name, { width, height });
    if (name === 'laptop') check(await page.run("document.documentElement.scrollHeight <= innerHeight && document.querySelector('.side').scrollHeight <= document.querySelector('.side').clientHeight && document.querySelector('header').offsetHeight < 40"), 'laptop: 1280 x 720 shows everything without scrolling');
    await page.show(70);
    await page.layout();
    await page.shot(`sense-${name}.png`);
    await page.finish();
  }

  page = await openPage(send, listeners, 'simulated board', { before: FAKE_PORT });
  await page.press('to-live');
  await page.until('RfSense.port && !RfSense.busy && !RfSense.dirty', 'connected');
  check((await page.text('badge')) === 'PORT OPEN' && (await page.text('state')) === 'No data' && (await page.text('bpm')) === '--', 'board: Live asks for a port, and an open port shows no old data');
  await page.run(`board(${JSON.stringify(boot + swap(still, '"computed"', '"selfcheck"') + '\nDONE=00000064\n')})`);
  await page.until("document.getElementById('badge').innerText === 'SELF-CHECK: COMPUTED, NOT MEASURED'", 'self-check');
  await page.press('to-data'); await page.press('show-log');
  check((await page.text('log')).includes('DONE=00000064') && (await page.text('run')) === 'Start', 'board: a self-check is not called live, and its text is shown');
  await page.press('run');
  await page.until("fakePort.sent === 'G' && !RfSense.busy", 'G sent');
  const adc = lines.room.map((l) => l.replace('"computed","kind":"csi","n":52', '"adc","kind":"scalar","n":1').replace(/"sub":\[(\d+)[^\]]*\]/, '"sub":[$1]'));
  await page.run(`board(${JSON.stringify([...adc.slice(0, 40), adc[40].slice(0, 90), ...adc.slice(43, 142)].join('\n') + '\n')})`);
  await page.until("document.getElementById('badge').innerText === 'LIVE: adc' && !RfSense.dirty", 'live');
  check((await page.text('state')) === 'Present, still' && (await page.text('bpm')) === '15.0' && (await page.text('input')) === 'one value, adc', 'board: LIVE, with state, rate and input');
  check((await page.text('counts')) === '139, 3 lost, 1 damaged', 'board: lost and damaged reports are counted: ' + await page.text('counts'));
  await page.layout();
  await page.shot('sense-live-simulated.png');
  await page.press('to-recorded'); await page.drawn();
  check((await page.text('badge')).startsWith('RECORDED') && await page.run('fakePort.opened === 1'), 'board: Recorded shows the recording and leaves the port open');
  await page.press('to-live'); await page.drawn();
  await page.run('RfSense.heard = performance.now()'); /* the reports above came at once, not two per second */
  await page.press('run');
  await page.until("fakePort.sent === 'GS' && !RfSense.busy", 'stop sent');
  await page.press('connect');
  await page.until('!RfSense.port && !RfSense.busy && !RfSense.dirty', 'disconnected');
  check((await page.text('badge')) === 'RECORDED: adc' && (await page.text('counts')).startsWith('139') && await page.run('fakePort.opened === 0'), 'board: after Disconnect the port is closed and the session is a recording');
  await page.press('connect');
  await page.until('RfSense.port && !RfSense.busy', 'connected again');
  await page.run('unplug()');
  await page.until(`!RfSense.port && document.getElementById('status').innerText.startsWith('${process.platform === 'linux' ? 'The port closed at once' : 'The board is gone'}')`, 'lost at once');
  await page.drawn(); await page.layout(); await page.shot('sense-lost-at-once.png');
  check(true, 'board: if the port is lost right after Connect, the page says what helps on Linux');
  await page.press('connect');
  await page.until('RfSense.port && !RfSense.busy', 'connected once more');
  await page.run('RfSense.opened -= 3000; unplug()');
  await page.until("!RfSense.port && document.getElementById('status').innerText.startsWith('The board is gone')", 'unplugged');
  await page.drawn();
  check((await page.text('badge')).startsWith('RECORDED'), 'board: a pulled cable is noticed');
  await page.finish();
});

console.log(failures ? 'FAILED: ' + failures : 'PASSED');
process.exit(failures ? 1 : 0);
