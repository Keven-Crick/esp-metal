# SPDX-License-Identifier: MIT OR Apache-2.0
"""scripts/new_app.sh from the command line to finished images, for every template on every chip it supports.

Each project is made twice, in two temporary folders outside this one, and built for RAM and for flash. Both copies
have to give the same files. Needs both Espressif compilers on PATH, see docs/GETTING_STARTED.md."""
import json
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROJECTS = [('starter', chip) for chip in ('s3', 'c3', 'esp32', 'c5', 'c6')]
PROJECTS += [('synth_audio', chip) for chip in ('s3', 'c3', 'esp32')]
PROJECTS += [('game_2d', 's3'), ('gfx_display', 's3'), ('dualcore_sram0', 'esp32'), ('pie_stream', 's3')]
MAX_LINES = {'starter': 49, 'dualcore_sram0': 79, 'pie_stream': 79, 'game_2d': 99, 'gfx_display': 99, 'synth_audio': 99}


def run(*command):
    return subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def new_app(folder, template, chip):
    return run('bash', ROOT / 'scripts/new_app.sh', folder, '--chip', chip, '--template', template)


def make_and_build(folder, template, chip):
    made = new_app(folder, template, chip)
    assert made.returncode == 0, made.stdout
    assert sorted(p.name for p in folder.iterdir()) == ['Makefile', 'README.md', 'main.c']
    for target in ('ram', 'flash'):
        built = run('make', '-C', folder, 'TARGET=' + target)
        assert built.returncode == 0, built.stdout


def check(first, second, template, chip):
    lines = {p.name: len(p.read_text().splitlines()) for p in first.iterdir() if p.is_file()}
    assert lines['main.c'] <= MAX_LINES[template] and lines['README.md'] == 10, lines

    # The README has to name the images that were built, the right chip, the right place in flash and files that exist.
    readme, tool = (first / 'README.md').read_text(), 'esp32' + chip.replace('esp32', '')
    assert set(re.findall(r'--chip (\w+)', readme)) == {tool} and f'"$PORT" {tool} "$MAC"' in readme, readme
    named = re.findall(r'(?:\]\(|bash )(/[^#) ]+)', readme)
    assert len(named) >= 5 and all(Path(f).is_file() for f in named), named
    offset, flash = re.search(r'write-flash (0x\w+) (\S+)\.bin`', readme).groups()
    ram = re.search(r'load-ram (\S+)\.bin`', readme)[1]

    for target, image in (('ram', ram), ('flash', flash)):
        a, b = first / image, second / image
        for kind in ('.elf', '.bin', '.json'):
            assert a.with_suffix(kind).read_bytes() == b.with_suffix(kind).read_bytes(), f'{image}{kind} differs'
        m = json.loads(a.with_suffix('.json').read_text())
        assert (m['chip'], m['mode'], m['rom_calls']) == (chip, target, 0), m  # counted by tools/rom_calls.py
        assert target == 'ram' or m['write_offset'] == int(offset, 16), (m, offset)
        assert a.with_suffix('.undefined').read_text() == ''  # nm -u
        linked = a.with_suffix('.link').read_text().split()  # all files the linker opened: no libgcc, no library at all
        assert linked and all(Path(f).parent == a.parent and f.endswith('.o') for f in linked), linked
        print(f'cmp=0 {template:14} {chip:5} {target:5} {m["bytes"]:6} {m["sha256"]}')


def check_refusals(folder):
    """It never touches a folder that exists, and makes nothing that could not be built."""
    before = {p: p.read_bytes() for p in folder.iterdir() if p.is_file()}
    assert new_app(folder, 'starter', 'c3').returncode
    assert before == {p: p.read_bytes() for p in folder.iterdir() if p.is_file()}
    for name, template, chip in (('a', 'dualcore_sram0', 's3'), ('b', 'pie_stream', 'c3'), ('c', 'starter', 'h2'),
                                 ('d', '../docs', 's3'), ('e f', 'starter', 's3'), ('g', 'game_2d', 'c3'),
                                 ('h', 'gfx_display', 'esp32'), ('i', 'synth_audio', 'c5')):
        assert new_app(folder.parent / name, template, chip).returncode
        assert not (folder.parent / name).exists(), name


with tempfile.TemporaryDirectory(prefix='new_app_') as tmp, ThreadPoolExecutor(os.cpu_count()) as pool:
    pairs = [[Path(tmp) / copy / '_'.join(project) for copy in ('first', 'second')] for project in PROJECTS]
    jobs = [pool.submit(make_and_build, folder, *p) for pair, p in zip(pairs, PROJECTS) for folder in pair]
    for job in jobs:
        job.result()
    for pair, project in zip(pairs, PROJECTS):
        check(*pair, *project)
    check_refusals(pairs[0][0])
assert not Path(tmp).exists()
print(f'NEW_APP_PASS projects={len(PROJECTS)} images={2 * len(PROJECTS)} cmp=0 undefined=0 libraries=0 rom_calls=0')
