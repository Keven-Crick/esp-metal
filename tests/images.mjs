// SPDX-License-Identifier: MIT OR Apache-2.0
// Keven Crick. Build the firmware images that the web tests and tools/gen_*.py read, into build/web/.
//
//   node tests/images.mjs
//
// Needs make, Python 3 and both Espressif compilers on PATH, see docs/GETTING_STARTED.md.
import { execFile } from 'node:child_process';
import { readFileSync } from 'node:fs';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { promisify } from 'node:util';

export const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..');
export const OUT = join(ROOT, 'build/web');

/* The bench firmware for each chip, or bring-up where there is none, and the starter as an example of
 * somebody's own program. */
const CHIPS = { s3: 'esp32s3', c3: 'esp32c3', c5: 'esp32c5', esp32: 'esp32' };
const BUILDS = [['s3', 'mcp_rpc'], ['c3', 'mcp_rpc'], ['esp32', 'mcp_rpc'], ['c5', 'bringup'], ['c3', 'starter']];

async function build([chip, app], mode) {
  const name = `ebm_${chip}_${app}_${mode}`;
  const args = ['-s', '-C', join(ROOT, 'baremetal'), 'CHIP=' + chip, 'APP=' + app, 'TARGET=' + mode, 'OUT=../build/web'];
  await promisify(execFile)('make', args).catch((e) => { throw new Error(`cannot build ${name}. Are both compilers on PATH?\n${e.stderr}`); });
  return {
    name, app, mode, chip: CHIPS[chip], bytes: new Uint8Array(readFileSync(join(OUT, name + '.bin'))),
    manifest: JSON.parse(readFileSync(join(OUT, name + '.json'), 'utf8')),
  };
}

export const buildImages = () => Promise.all(BUILDS.flatMap((b) => [build(b, 'ram'), build(b, 'flash')]));

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  for (const { name, manifest } of await buildImages()) console.log(manifest.sha256 + '  build/web/' + name + '.bin');
}
