// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. The whole round with the scope: Try in RAM, a snapshot of the test signal, zoom in, save it, a snapshot of
// the pin, open the saved one again, and give the board back. tests/shot_web.mjs runs it with a simulated board, tests/board_web.mjs with a real one.
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { ROOT } from './images.mjs';

export const idle = '!Ebm1Console.app.state.busy';

/* What the three plots show, and what the page says about it. */
const picture = (page) => page.evaluate("['scope', 'fft', 'bits'].map((id) => document.getElementById(id).toDataURL()).join()");
export const facts = async (page) => [await page.text('#measured'), await page.text('#transferred')].join(' | ');
export const badges = (page) => page.evaluate("[...document.querySelectorAll('.badge')].map((b) => (b.offsetParent ? b.textContent : 'none')).join()");

/* The lowest and the highest reading. The chip pulls an open pin all the way down and up, so the test signal goes from nearly 0
 * to nearly 4,095. If it does not, the ADC does not measure what is on the pin. */
export const range = async (page) => Promise.all(['#m-min', '#m-max'].map(async (id) => Number((await page.text(id)).replace(',', ''))));

/* The test signal of the firmware has one pulse that is three times as long as the others. The CPU's clock times it, so on a
 * real board this also shows that the sample rate is right. */
export const TEST_SIGNAL = '1\nHigh for 75 samples, 1.50 ms\nat 40.00 ms (sample 2,000), longer';

/* need(value, what): stop if value is not true. mac: of the board. shot(name): take a screenshot. Returns the paths of
 * the two saved files. */
export async function scopeRound(page, need, mac, shot = async () => {}) {
  const whole = '4,096 of 4,096 samples, no DMA error | 8 blocks, all checksums right';
  await page.press('#try'); await page.until(idle, 'Try in RAM', 60);
  await need(await page.text('#status') === 'Live. The scope program runs in RAM. Flash was not written.', 'round: the scope program runs in RAM');
  await need((await page.text('#log')).includes('MAC ' + mac.toLowerCase()), 'round: it is the board with the MAC ' + mac);
  await need(await facts(page) === whole && await badges(page) === 'Live,Live,Live', 'round: the first snapshot is there, live and whole: ' + await page.text('#scope-info'));
  const [low, high] = await range(page), pulses = await page.text('#pulse-list');
  await need(await page.text('#test-badge') === 'Test signal' && await page.evaluate("!document.getElementById('test-badge').hidden") && low < 100 && high > 3500, 'round: it says that this is the test signal, which goes from ' + low + ' to ' + high);
  await need(pulses === TEST_SIGNAL && await page.text('#pulses-high') === '25 samples, 0.50 ms' && await page.text('#pulses-low') === '25 samples, 0.50 ms', 'round: the page finds its one long pulse: ' + JSON.stringify(pulses));
  await shot('test-signal');
  await page.press('#pulse-list button');
  await need(await page.evaluate('(({ from, to }) => from < 2000 && to > 2075 && to - from < 500)(Ebm1Console.app.state.view)'), 'round: a click on that pulse zooms in');
  await shot('zoom');
  await page.press('#whole');

  const before = await picture(page);
  await page.press('#save');
  const files = await page.saved(2), [data, notes] = files.map((f) => readFileSync(f)), details = JSON.parse(notes);
  const checked = execFileSync('python3', ['-B', join(ROOT, 'host/bench.py'), 'verify', files[0]], { encoding: 'utf8' }).trim();
  await need(checked === '8 frames, 4096 components, 8469 bytes', 'round: host/bench.py accepts the saved samples: ' + checked);
  await need(details.ebm1_sha256 === createHash('sha256').update(data).digest('hex') && details.firmware_sha256 === await page.evaluate('EBM_SCOPE_IMAGE.sha256') && details.samples === 4096 && details.test_signal === true, 'round: the saved details name the samples and the program');
  await need(!new RegExp(mac + '|' + mac.replaceAll(':', ''), 'i').test(notes.toString()), 'round: the MAC is not in them');

  await page.press('#scope-stim'); await page.until(idle, 'snapshot of the pin', 20);
  await need(await facts(page) === whole && await badges(page) === 'Live,Live,Live' && await page.evaluate("document.getElementById('test-badge').hidden"), 'round: without the test signal it shows the pin, ' + await page.text('#m-min') + ' to ' + await page.text('#m-max'));
  await shot('pin');

  await page.openCapture(...files);
  await need(await badges(page) === 'Recorded,Recorded,Recorded' && await facts(page) === whole && await page.text('#pulse-list') === pulses, 'round: the saved capture opens again, now as Recorded');
  await need(await picture(page) === before, 'round: with the same picture');
  await shot('opened-again');

  await page.press('#give-back'); await page.until(idle, 'giving the board back', 20);
  await need(await page.text('#status') === 'The board was reset and runs its own firmware again. The port is closed.' && await page.evaluate('Ebm1Console.app.state.io === null'), 'round: the board has its own firmware back, and the port is closed');
  await shot('given-back');
  return files;
}
