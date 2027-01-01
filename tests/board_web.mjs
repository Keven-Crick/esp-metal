// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Use web/ in Chrome with a REAL board.
//
//   node tests/board_web.mjs PORT MAC                              the scope, on an ESP32-S3
//   node tests/board_web.mjs PORT MAC RAM_IMAGE [FLASH_IMAGE]      your own images, on any chip
//
// PORT is the board's name in /dev/serial/by-id or by-path, MAC what esptool read-mac prints.
// Needs Linux and Chrome, see tests/chrome.mjs.
//
// Without an image it does the whole round of tests/scope_round.mjs: Try in RAM, a snapshot of the test signal,
// save it, a snapshot of the pin, open the saved one again, and give the board back. The page has to find the one
// long pulse of the test signal. Leave the pin D0 (GPIO1) open. Nothing is written to flash.
// Screenshots go to build/web/, the saved capture to build/web/saved/.
//
// With images: the flash image replaces the board's firmware, so back it up first with
// scripts/bench_backup_flash.sh, which also puts it back afterwards. The RAM image goes first. It leaves the flash
// alone and makes the page read the MAC, so nothing is ever written to another board. Then each image must start
// and keep printing. With the scope program (APP=mcp_rpc) the page's instruments must work too. Programs that wait
// for G are started with the page's button, must print their DONE line, and all their packets must have the right
// checksum.
//
// A good run ends with PASSED and exit code 0. A failed one stops at once and prints the page's log.
//
// Everything happens through the page's own buttons, Chrome's Web Serial and the ROM of the chip. The
// one thing left out is the window in which a person picks the port, because that needs a click.
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { basename, resolve } from 'node:path';
import { check, withChrome } from './chrome.mjs';
import { TEST_SIGNAL, idle, range, scopeRound } from './scope_round.mjs';

const [port, mac, ...files] = process.argv.slice(2);
if (!/^([0-9a-f]{2}:){5}[0-9a-f]{2}$/i.test(mac) || files.length > 2) {
  console.error('usage: node tests/board_web.mjs PORT MAC [RAM_IMAGE [FLASH_IMAGE]]');
  process.exit(2);
}
const usb = Object.fromEntries(execFileSync('udevadm', ['info', '-q', 'property', '-n', port], { encoding: 'utf8' }).split('\n').map((l) => l.split(/=(.*)/s)));
if (!usb.ID_SERIAL_SHORT) {
  console.error('Chrome only remembers USB devices with a serial number. Use web/index.html by hand for this one.');
  process.exit(2);
}

const choose = `navigator.serial.requestPort = async () => {
  const ports = await navigator.serial.getPorts();
  if (ports.length !== 1) throw new Error(ports.length + ' devices match, expected 1');
  return ports[0];
};`;

const allowed = { name: usb.ID_MODEL, vendor_id: parseInt(usb.ID_VENDOR_ID, 16), product_id: parseInt(usb.ID_MODEL_ID, 16), serial_number: usb.ID_SERIAL_SHORT };
await withChrome(allowed, async ({ origin, open }) => {
  const page = await open('board', origin + '/index.html', { before: choose });
  const need = async (value, what) => { check(value, what); if (value !== true) throw new Error('stopped; the page says: ' + await page.text('#status') + '\nlog:\n' + await page.text('#log')); };
  const log = async () => console.log((await page.text('#log')).replace(/^/gm, '     | '));

  if (!files.length) {
    console.log('     ' + await page.evaluate("EBM_SCOPE_IMAGE.sha256 + '  ' + EBM_SCOPE_IMAGE.name"));
    const started = Date.now(), saved = await scopeRound(page, need, mac, (name) => page.shot(`board-${name}.png`));
    console.log(`     the round took ${((Date.now() - started) / 1000).toFixed(1)} s, saved ${saved.map((f) => basename(f)).join(' and ')}`);
    await log();
    await page.finish();
    return;
  }

  await page.evaluate("document.getElementById('advanced').open = document.getElementById('controls').open = true");
  await page.press('#connect'); await page.until(idle, 'connect');
  const opened = await page.text('#status');
  await need(/^(Port open|Live)\./.test(opened), 'connect: ' + opened);
  for (const [i, file] of files.entries()) {
    const ram = i === 0, name = basename(file);
    console.log('     ' + createHash('sha256').update(readFileSync(file)).digest('hex') + '  ' + name);
    await page.choose(resolve(file));
    const info = await page.text('#image-info');
    await need(info.includes(ram ? ' RAM image' : ' flash image'), name + ': ' + info.split('\n')[0]);
    await page.evaluate("document.getElementById('log').replaceChildren()");
    const started = Date.now();
    if (ram) await page.press('#run-ram'); else { await page.press('#flash'); await page.type('#confirm-word', 'FLASH'); await page.press('#confirm-yes'); }
    await page.until(idle, name + ' loaded', 60);
    const status = await page.text('#status');
    await need((ram ? /^(Started from RAM|Live\. The scope program runs in RAM)\. Flash was not written\./ : /^(Flash written and board restarted|Live\. The scope program runs from flash)\./).test(status), `${name}: ${status} (${Date.now() - started} ms)`);
    await need((await page.text('#log')).includes('MAC ' + mac.toLowerCase()), name + ': loaded into the board with MAC ' + mac);
    const logged = (text) => `document.getElementById('log').textContent.includes('${text}')`;
    const waits = /_(instrument|capture_stream|edma40_zero_discard|bringup)_/.test(name) && info.startsWith('ESP32-');
    if (waits) {
      await page.until("!document.getElementById('start').hidden && !document.getElementById('start').disabled", 'Start button');
      await page.press('#start');
    }
    await page.until(logged('mode_flash=0000000' + (ram ? 0 : 1)), 'start-up text');
    if (info.includes('Scope program')) {
      await page.until(idle + ' && !!Ebm1Console.app.state.board', 'scope program ready');
      for (const op of ['temp', 'adc']) { await page.press(`[data-op=${op}]`); await page.until(idle, op); }
      await need(/sensor code \d+/.test(await page.text('#log')) && /ADC\d mean/.test(await page.text('#log')), name + ': sensor and ADC answer');
      await page.press('#single'); await page.until(idle, 'snapshot of the test signal', 20);
      await need(await page.text('#measured') === '4,096 of 4,096 samples, no DMA error' && await page.text('#transferred') === '8 blocks, all checksums right', name + ': a whole snapshot: ' + await page.text('#scope-info'));
      const [low, high] = await range(page);
      await need(low < 100 && high > 3500 && await page.text('#pulse-list') === TEST_SIGNAL, name + ': the page finds the one long pulse of the test signal, which goes from ' + low + ' to ' + high);
    } else if (waits) {
      await page.until(logged('DONE='), 'DONE line', 300);
      const packets = (await page.text('#log')).split('\n').filter((l) => l.startsWith('EBM1: '));
      await need(packets.length > 0 && !packets.some((l) => /wrong|no end/.test(l)), name + ': ran to its DONE line, ' + packets.length + ' captures in the log, all checksums right');
    } else {
      const lines = await page.evaluate("document.getElementById('log').childElementCount");
      await page.until(`document.getElementById('log').childElementCount >= ${lines + 3}`, 'more output', 15);
      check(true, name + ': keeps printing');
    }
    await page.shot(`board-${name}.png`);
    await log();
  }
  await page.press('#give-back'); await page.until(idle, 'give the board back', 20);
  await need((await page.text('#status')).includes('The port is closed.'), 'reset into its flash, and the port is closed');
  await page.finish();
});
