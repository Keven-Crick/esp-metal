// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Serve web/ and drive it in headless Chrome over the DevTools protocol, without npm
// packages. Used by tests/shot_web.mjs and tests/board_web.mjs. Needs Node 22, Python 3 and Chrome.
// Set CHROME if it is not /usr/bin/google-chrome. Screenshots go to build/web/, and what the page saves
// to build/web/saved/.
import { spawn } from 'node:child_process';
import { mkdirSync, mkdtempSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { OUT, ROOT } from './images.mjs';

const SAVED = join(OUT, 'saved');

let failures = 0;
export const check = (value, what) => { if (value !== true) failures++; console.log((value === true ? 'ok   ' : 'FAIL ') + what); };

/* Run work(browser), clean up, print the verdict and exit. */
export async function withChrome(usb, work) {
  let browser;
  try { browser = await start(usb); await work(browser); } catch (e) { check(false, e.stack.replaceAll(ROOT, '.')); }
  await browser?.stop();
  console.log(failures ? 'FAILED: ' + failures : 'PASSED');
  process.exit(failures ? 1 : 0);
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

function firstMatch(child, stream, pattern) {
  return new Promise((done, fail) => {
    let text = '';
    child[stream].on('data', (d) => { text += d; const m = pattern.exec(text); if (m) done(m[1]); });
    child.on('error', fail);
    child.on('exit', (c) => fail(new Error('process ended with ' + c + ': ' + text.slice(-400))));
    setTimeout(() => fail(new Error('timeout waiting for ' + pattern)), 20000).unref();
  });
}

/* usb: a serial device that the page may open without asking, or null. Chrome normally stores this
 * permission when somebody picks the port. Here it goes into a new, temporary profile. */
async function start(usb) {
  const profile = mkdtempSync(join(tmpdir(), 'ebm_chrome_')), children = [];
  const run = (command, args) => { const child = spawn(command, args, { detached: true }); children.push(child); return child; };
  /* Chrome's workers can outlive it and still write to the profile. Each child leads a process group of
   * its own, so end the whole group and wait until it is empty. */
  const stop = async () => {
    for (const { pid } of children) {
      try { process.kill(-pid, 'SIGKILL'); for (const end = Date.now() + 5000; Date.now() < end; await sleep(10)) process.kill(-pid, 0); } catch { /* empty */ }
    }
    rmSync(profile, { recursive: true, force: true });
  };
  for (const signal of ['SIGINT', 'SIGTERM']) process.once(signal, () => stop().then(() => process.exit(1)));
  try {
    const server = run('python3', ['-u', '-m', 'http.server', '0', '--bind', '127.0.0.1', '--directory', join(ROOT, 'web')]);
    server.stderr.on('data', () => {});
    const origin = 'http://127.0.0.1:' + await firstMatch(server, 'stdout', /port (\d+)/);
    if (usb) {
      const allowed = { [origin + ',*']: { setting: { 'chosen-objects': [usb] } } };
      mkdirSync(join(profile, 'Default'));
      writeFileSync(join(profile, 'Default/Preferences'), JSON.stringify({ profile: { content_settings: { exceptions: { serial_chooser_data: allowed } } } }));
    }
    const chrome = run(process.env.CHROME || '/usr/bin/google-chrome', ['--headless=new', '--disable-gpu', '--enable-unsafe-swiftshader', '--no-first-run',
      '--remote-debugging-port=0', '--user-data-dir=' + profile, '--window-size=1440,900', 'about:blank']);
    const socket = new WebSocket(await firstMatch(chrome, 'stderr', /DevTools listening on (ws:\S+)/));
    await new Promise((r, f) => { socket.onopen = r; socket.onerror = f; });
    let id = 0;
    const waiting = new Map(), listeners = [];
    socket.onmessage = (m) => {
      const d = JSON.parse(m.data);
      if (d.id) { const { done, fail } = waiting.get(d.id); waiting.delete(d.id); if (d.error) fail(new Error(d.error.message)); else done(d.result); } else listeners.forEach((l) => l(d));
    };
    const send = (method, params = {}, sessionId) => new Promise((done, fail) => { waiting.set(++id, { done, fail }); socket.send(JSON.stringify({ id, method, params, sessionId })); });
    console.log((await send('Browser.getVersion')).product);
    rmSync(SAVED, { recursive: true, force: true });
    mkdirSync(SAVED, { recursive: true });
    await send('Browser.setDownloadBehavior', { behavior: 'allow', downloadPath: SAVED });
    return { origin, stop, open: (name, url, options) => open({ send, listeners }, name, url, options) };
  } catch (e) { await stop(); throw e; }
}

/* Open the page and wait until it shows its first recording. before: script to run ahead of the page's own. */
async function open({ send, listeners }, name, url, { width = 1440, height = 900, before = '' } = {}) {
  const { targetId } = await send('Target.createTarget', { url: 'about:blank' });
  const { sessionId } = await send('Target.attachToTarget', { targetId, flatten: true });
  const call = (m, p) => send(m, p, sessionId), problems = [], requests = [];
  listeners.push((d) => {
    if (d.sessionId !== sessionId) return;
    if (d.method === 'Runtime.exceptionThrown') problems.push('exception: ' + (d.params.exceptionDetails.exception?.description || d.params.exceptionDetails.text));
    if (d.method === 'Runtime.consoleAPICalled') problems.push('console.' + d.params.type + ': ' + d.params.args.map((a) => a.value || a.description).join(' '));
    if (d.method === 'Log.entryAdded') problems.push(d.params.entry.level + ': ' + d.params.entry.text + ' ' + (d.params.entry.url || ''));
    if (d.method === 'Network.requestWillBeSent') requests.push(d.params.request.url);
  });
  for (const domain of ['Page', 'Runtime', 'Log', 'Network']) await call(domain + '.enable');
  await call('Emulation.setDeviceMetricsOverride', { width, height, deviceScaleFactor: 1, mobile: width < 600 });
  if (before) await call('Page.addScriptToEvaluateOnNewDocument', { source: before });

  const evaluate = async (expression) => {
    const r = await call('Runtime.evaluate', { expression, awaitPromise: true, returnByValue: true, userGesture: true });
    if (r.exceptionDetails) throw new Error(name + ': ' + (r.exceptionDetails.exception?.description || r.exceptionDetails.text));
    return r.result.value;
  };
  const text = (sel) => evaluate(`document.querySelector('${sel}').innerText`);
  const press = (sel) => evaluate(`document.querySelector('${sel}').click()`);
  const type = (sel, value) => evaluate(`(() => { const e = document.querySelector('${sel}'); e.value = '${value}'; e.dispatchEvent(new Event('input')); })()`);
  const until = async (expression, what, seconds = 10) => {
    for (const end = Date.now() + seconds * 1000; Date.now() < end; await sleep(50)) if (await evaluate(expression)) return;
    throw new Error(name + ': never became true: ' + what + '; log:\n' + await text('#log'));
  };
  /* Choose files as if they had been picked in the file dialog. */
  const pick = async (sel, files) => {
    const { result } = await call('Runtime.evaluate', { expression: `document.querySelector('${sel}')` });
    await call('DOM.setFileInputFiles', { files, objectId: result.objectId });
  };
  const choose = async (path) => {
    await evaluate("document.getElementById('image-info').textContent = ''");
    await pick('#file', [path]);
    await until("document.getElementById('image-info').textContent !== ''", 'image checked');
  };
  const openCapture = async (...files) => {
    await evaluate("document.getElementById('status').textContent = ''");
    await pick('#open-files', files);
    await until("document.getElementById('status').textContent !== '' && !Ebm1Console.app.state.busy", 'capture opened');
  };
  /* Wait until the page has saved so many files. Returns their paths. */
  const saved = async (count) => {
    for (const end = Date.now() + 10000; Date.now() < end; await sleep(50)) {
      const files = readdirSync(SAVED).filter((f) => !f.endsWith('.crdownload')).sort();
      if (files.length === count) return files.map((f) => join(SAVED, f));
    }
    throw new Error(name + ': did not save ' + count + ' files, but ' + readdirSync(SAVED));
  };
  /* type: mouseMoved, mousePressed or mouseReleased. */
  let held = 0;
  const mouse = (type, x, y) => {
    held = type === 'mousePressed' ? 1 : type === 'mouseReleased' ? 0 : held;
    return call('Input.dispatchMouseEvent', { type, x, y, button: type === 'mouseMoved' && !held ? 'none' : 'left', buttons: held, clickCount: type === 'mouseMoved' ? 0 : 1 });
  };
  const shot = async (file) => {
    const { data } = await call('Page.captureScreenshot', { format: 'png' });
    mkdirSync(OUT, { recursive: true });
    writeFileSync(join(OUT, file), Buffer.from(data, 'base64'));
  };
  const finish = async () => {
    check(problems.length === 0, name + ': ' + problems.length + ' console or page errors' + (problems.length ? ': ' + problems.join(' | ') : ''));
    const outside = requests.filter((u) => !u.startsWith(url.slice(0, url.lastIndexOf('/') + 1)) && !u.startsWith('data:'));
    check(outside.length === 0, name + ': ' + requests.length + ' requests, ' + outside.length + ' to other origins' + outside.join(' '));
    await send('Target.closeTarget', { targetId });
  };

  await call('Page.navigate', { url });
  await until("!!(globalThis.Ebm1Console && Ebm1Console.app && Ebm1Console.app.state.view && !Ebm1Console.app.state.busy)", 'first capture shown');
  return { evaluate, text, press, type, until, choose, openCapture, saved, mouse, shot, finish };
}
