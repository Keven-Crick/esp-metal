# SPDX-License-Identifier: MIT OR Apache-2.0
"""scripts/new_app.sh from the command line to finished images, for every template on every chip it supports.

Each project is made twice, in two temporary folders outside this one, and built for RAM and for flash. Both copies
have to give the same files. Then one project moves, one comes from a copy without Git, two get drivers, and
scripts/doctor.py and the package with the MCP server have their turn. Needs both Espressif compilers on PATH, see
docs/GETTING_STARTED.md, and the Internet: pip gets setuptools to make the package."""
import contextlib
import hashlib
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
PROJECTS = [('starter', chip) for chip in ('s3', 'c3', 'esp32', 'c5', 'c6')]
PROJECTS += [('synth_audio', chip) for chip in ('s3', 'c3', 'esp32')]
PROJECTS += [('game_2d', 's3'), ('gfx_display', 's3'), ('dualcore_sram0', 'esp32'), ('pie_stream', 's3')]
MAX_LINES = {'starter': 49, 'dualcore_sram0': 79, 'pie_stream': 79, 'game_2d': 99, 'gfx_display': 99, 'synth_audio': 99}


def run(*command, **options):
    return subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, **options)


def new_app(folder, template, chip, *more, **options):
    return run('bash', ROOT / 'scripts/new_app.sh', folder, '--chip', chip, '--template', template, *more, **options)


def make_info(folder, *more):
    """One line of JSON and nothing else. What the build says goes to stderr."""
    done = subprocess.run(['make', '-s', '-C', folder, 'info', *more], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    assert done.stdout.count('\n') == 1, (done.stdout, done.stderr)
    told = json.loads(done.stdout)
    assert told['ok'] == (done.returncode == 0), (told, done.stderr)
    return told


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
    links = re.findall(r'\]\(https://github.com/Keven-Crick/esp-metal/blob/main/([^#) ]+)', readme)
    scripts = re.findall(r'(?:bash|python3) ([^ `]+/scripts/[^ `]+)', readme)
    named = [ROOT / f for f in links] + [first / Path(f).expanduser() for f in scripts]
    assert len(links) >= 4 and len(scripts) == 2 and all(f.is_file() for f in named), named
    offset, flash = re.search(r'write-flash (0x\w+) (\S+)\.bin`', readme).groups()
    ram = re.search(r'load-ram (\S+)\.bin`', readme)[1]
    makefile = (first / 'Makefile').read_text()
    assert not re.search(r'(?<![\w.)~])' + re.escape(str(ROOT)), readme + makefile)  # where this folder is on this computer
    revision = re.search(r'^ESP_METAL_REV \?= (\S+)$', makefile, re.M)[1]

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
        binary, told = a.with_suffix('.bin').resolve(), make_info(first, 'TARGET=' + target)
        assert told.pop('esp_metal_rev').replace('-dirty', '') == revision, told
        assert told == {'ok': True, 'project_dir': str(first.resolve()), 'chip': chip, 'target': target, 'binary_path': str(binary),
                        'app': re.fullmatch(rf'ebm_{chip}_(\w+)_{target}', binary.stem)[1], 'bytes': binary.stat().st_size,
                        'sha256': hashlib.sha256(binary.read_bytes()).hexdigest(), 'rom_calls': 0}, told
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


def check_moved(project, tmp):
    """A copy in another place gives the same image if EBM_ROOT says where esp-metal is, or if it is where it usually is."""
    moved, home = tmp / 'some' / 'where' / 'else', tmp / 'home'
    shutil.copytree(project, moved, ignore=shutil.ignore_patterns('build'))
    home.mkdir()
    nowhere = {**os.environ, 'HOME': str(home)}
    lost = run('make', '-C', moved, env=nowhere)
    assert lost.returncode and 'set EBM_ROOT' in lost.stdout, lost.stdout
    image = 'build/ebm_s3_starter_ram.bin'
    for place in (None, home / 'esp-metal', moved.parent / 'esp-metal'):
        if place:
            place.symlink_to(ROOT)
        built = run('make', '-C', moved, env=nowhere if place else {**nowhere, 'EBM_ROOT': str(ROOT)})
        assert built.returncode == 0 and (moved / image).read_bytes() == (project / image).read_bytes(), built.stdout
        shutil.rmtree(moved / 'build')
        if place:
            place.unlink()


def check_without_git(tmp):
    """Nobody can know the revision of a copy without Git, such as a ZIP from GitHub. It is 'unknown' then: not the version of the package, not
    the revision of a repository around it and not the one from before. And nobody is told to check out something that does not exist."""
    mine, source = tmp / 'mine', tmp / 'mine' / 'esp-metal'
    shutil.copytree(ROOT, source, ignore=shutil.ignore_patterns('.git', 'build', '__pycache__'))

    def commit(folder):
        for command in (['init', '-q'], ['add', '-A'], ['commit', '-q', '-m', 'x'], ['rev-parse', '--short', 'HEAD']):
            done = run('git', '-C', folder, '-c', 'user.name=x', '-c', 'user.email=x@example.com', '-c', 'commit.gpgsign=false', *command)
            assert done.returncode == 0, done.stdout
        return done.stdout.strip()

    def project(name):
        made = run('bash', source / 'scripts/new_app.sh', mine / name, '--chip', 's3', '--template', 'starter')
        assert made.returncode == 0, made.stdout
        return mine / name

    def revision(folder):
        built = run('make', '-C', folder)
        assert built.returncode == 0 and 'checkout' not in built.stdout, built.stdout
        return make_info(folder)['esp_metal_rev']

    commit(mine)  # somebody's own repository, with esp-metal unpacked in it
    early = project('early')
    assert revision(early) == revision(source / 'templates/starter') == 'unknown'
    head = commit(source)  # now there is a clone in the same place
    late = project('late')
    assert revision(early) == revision(late) == head
    shutil.rmtree(source / '.git')  # and now a ZIP again, which can have any code
    assert revision(late) == 'unknown'


def check_drivers(tmp):
    """A new project can call the drivers that it was made with, also if its template has some of its own. Nothing is made if that cannot work."""
    for template, chip, drivers, why in (('starter', 's3', 'adc,warp-drive', 'warp-drive'), ('starter', 'c5', 'adc', 'c5'),
                                         ('starter', 's3', 'display-co5300,sx1262-rx', 'GPSPI2'), ('gfx_display', 's3', 'sx1262-rx', 'GPSPI2')):
        refused = new_app(tmp / 'refused', template, chip, '--drivers', drivers)
        assert refused.returncode and why in refused.stdout and not (tmp / 'refused').exists(), refused.stdout
    for template in ('starter', 'gfx_display'):
        made = new_app(tmp / template, template, 's3', '--drivers', 'adc,pwm')
        assert made.returncode == 0 and ('GPIO' in made.stdout) == (template == 'gfx_display'), made.stdout  # a warning: the display has pins
        main = tmp / template / 'main.c'
        main.write_text(main.read_text().replace('int main(void)\n{\n', 'int main(void)\n{\n    ebm_adc_open(1, 3);\n    ebm_pwm_start(0, 5, 50);\n'))
        assert make_info(tmp / template)['ok']
    main.write_text('#error\n')
    assert not make_info(tmp / template)['ok']  # it does not tell about the image from before
    for chip, drivers, more in (('s3', 'spi,uart,irq,probe', 'ebm_spi_init(4, 5, 6, 7, 1000000, 0);'), ('c3', 'spi,uart,irq,probe', 'ebm_spi_init(4, 5, 6, 7, 1000000, 0);'),
                                ('esp32', 'uart,irq,probe', '')):
        made = new_app(tmp / chip, 'starter', chip, '--drivers', drivers)
        assert made.returncode == 0, made.stdout
        main = tmp / chip / 'main.c'
        main.write_text(main.read_text().replace('int main(void)\n{\n', 'static void tick(void *ctx) { (void)ctx; EBM_PROBE_COUNT(0, 1); }\n\nint main(void)\n{\n'
                        f'    ebm_timer_irq_start(1000, tick, NULL);\n    ebm_uart_init(21, -1, 9600);\n    {more}\n    EBM_PROBE_EMIT();\n'))
        info = make_info(tmp / chip)
        assert info['ok'] and b'PROBE' in Path(info['binary_path']).read_bytes(), info  # so -DEBM_PROBE has reached the compiler
    for chip in ('s3', 'c6', 'c5'):  # the same calls, with other files on each chip
        made = new_app(tmp / f'radio_{chip}', 'starter', chip, '--drivers', 'radio')
        assert made.returncode == 0 and 'RAM image' in made.stdout, made.stdout
        main = tmp / f'radio_{chip}' / 'main.c'
        main.write_text(main.read_text().replace('int main(void)\n{\n', 'static ebm_radio_t radio;\n\nint main(void)\n{\n    ebm_radio_open(&radio);\n'
                        '    ebm_radio_tune(&radio, 2437000000ull, 0);\n    ebm_radio_stream_start(&radio, 250000, 8);\n'))
        info = make_info(tmp / f'radio_{chip}')
        assert info['ok'] and info['rom_calls'] == 0, info


def check_doctor(tmp):
    """It sees what is there and what is not. It installs only an archive with the right SHA-256, and leaves nothing of any other."""
    script = ROOT / 'scripts/doctor.py'
    for path, chips in ((os.environ['PATH'], ['s3', 'esp32', 'c3', 'c5', 'c6', 'p4']), ('/nowhere', [])):
        done = subprocess.run([sys.executable, '-B', script, '--json'], stdout=subprocess.PIPE, text=True, env={**os.environ, 'PATH': path, 'HOME': str(tmp)})
        report = json.loads(done.stdout)
        assert done.returncode == 0 and report['build'] == chips, report
        assert any('--install-toolchain' in what for what in report['todo']) == (not chips), report

    spec = importlib.util.spec_from_file_location('doctor', script)
    doctor = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(doctor)
    for more in ([], ['--install-toolchain']):  # on Windows, it gives no commands for Linux, and downloads nothing
        with mock.patch('platform.system', return_value='Windows'), mock.patch('sys.argv', ['doctor.py', '--json', *more]), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            assert doctor.main() == 1
        told = json.loads(out.getvalue())
        assert told.keys() == {'ok', 'error'} and not told['ok'] and 'WSL2' in told['error'], told
    compiler = tmp / 'xtensa-esp-elf' / 'bin' / 'xtensa-esp-elf-gcc'
    compiler.parent.mkdir(parents=True)
    compiler.write_text(f'#!/bin/sh\necho "xtensa-esp-elf-gcc (crosstool-NG esp-{doctor.VERSION}) 14.4.0"\n')
    compiler.chmod(0o755)
    archive = tmp / f'xtensa-esp-elf-{doctor.VERSION}-here.tar.xz'
    with tarfile.open(archive, 'w:xz') as tar:
        tar.add(tmp / 'xtensa-esp-elf', 'xtensa-esp-elf')
    right = hashlib.sha256(archive.read_bytes()).hexdigest()
    doctor.TOOLCHAINS, doctor.RELEASE = tmp / 'toolchains', tmp.as_uri() + '/'
    sys.argv = ['doctor.py', '--install-toolchain', '--json', '--chip', 's3']
    for checksums, works in (({}, False), ({'xtensa-esp-elf': '0' * 64}, False), ({'xtensa-esp-elf': right}, True)):
        doctor.ARCHIVES = {doctor.computer(): ('here', checksums)}
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
            code = doctor.main()
        told = json.loads(out.getvalue())
        there = [p.name for p in tmp.glob('toolchains/*')]
        assert (code == 0) == told['ok'] == works and there == ([f'xtensa-esp-elf-{doctor.VERSION}'] if works else []), (told, there)
    path = re.fullmatch(r'export PATH="(.+):\$PATH"', told['export'])[1]
    assert run(shutil.which('xtensa-esp-elf-gcc', path=path), '--version').returncode == 0


def check_compiler(project, tmp):
    """Without a compiler on the PATH, the build finds the one from doctor.py or from PlatformIO, and doctor.py says the same. Without any, make says
    how to get one. If both are there, it takes the one from doctor.py: here, PlatformIO's is only a file that fails."""
    compilers = Path(shutil.which('xtensa-esp32s3-elf-gcc')).resolve().parents[1]
    path = os.pathsep.join(p for p in os.environ['PATH'].split(os.pathsep) if not list(Path(p or '.').glob('*-elf-gcc')))
    image, mine, theirs = 'build/ebm_s3_starter_ram.bin', '.esp-metal/toolchains/xtensa-esp-elf-1', '.platformio/packages/toolchain-xtensa-esp32s3'
    (tmp / 'named/bin').mkdir(parents=True)  # a folder for one chip, with no other names in it
    for tool in compilers.glob('bin/xtensa-esp32s3-elf-*'):
        (tmp / 'named/bin' / tool.name).write_text(f'#!/bin/sh\nexec "{tool}" "$@"\n')
        (tmp / 'named/bin' / tool.name).chmod(0o755)
    for home, places in (('none', {}), ('theirs', {theirs: tmp / 'named'}), ('both', {mine: compilers, theirs: tmp / 'broken'})):
        copy = tmp / home / 'project'
        shutil.copytree(project, copy, ignore=shutil.ignore_patterns('build'))
        for place, folder in places.items():
            (tmp / home / place).parent.mkdir(parents=True)
            (tmp / home / place).symlink_to(folder)
        if not (tmp / 'broken').exists():
            (tmp / 'broken' / 'bin').mkdir(parents=True)
            (tmp / 'broken/bin/xtensa-esp32s3-elf-gcc').symlink_to(shutil.which('false'))
        env = {**os.environ, 'PATH': path, 'HOME': str(tmp / home), 'EBM_ROOT': str(ROOT)}
        built = run('make', '-C', copy, env=env)
        report = json.loads(run(sys.executable, '-B', ROOT / 'scripts/doctor.py', '--json', '--chip', 's3', env=env).stdout)
        if places:
            assert built.returncode == 0 and (copy / image).read_bytes() == (project / image).read_bytes(), built.stdout
            assert report['build'] == ['s3'] and not any('--install-toolchain' in what for what in report['todo']), report
            report = json.loads(run(sys.executable, '-B', ROOT / 'scripts/doctor.py', '--json', env=env).stdout)  # asked for all chips, it still says what is there
            assert report['build'] == (['s3'] if home == 'theirs' else ['s3', 'esp32']), report
        else:
            assert built.returncode and 'scripts/doctor.py --install-toolchain --chip s3' in built.stdout and report['build'] == [], (built.stdout, report)


def check_package(tmp):
    """The MCP server that pip installs from this folder has the same files, gives the same answers and can build."""
    source = tmp / 'esp-metal'
    shutil.copytree(ROOT, source, ignore=shutil.ignore_patterns('.git', 'build', '__pycache__', '*.egg-info'))
    for command in ([sys.executable, '-m', 'venv', tmp / 'venv'], [tmp / 'venv/bin/pip', 'install', '--disable-pip-version-check', source]):
        done = run(*command)
        assert done.returncode == 0, done.stdout
    package = next(tmp.glob('venv/lib/python*/site-packages/esp_metal'))
    for part in ('baremetal', 'usb', 'boards', 'host'):
        files = [{p.relative_to(top) for p in top.rglob('*.*') if p.suffix != '.pyc'} for top in (source / part, package / part)]
        assert files[0] == files[1], files[0] ^ files[1]

    def tool(name, arguments):
        return 'tools/call', {'name': name, 'arguments': arguments}
    questions = [('initialize', {}), ('tools/list', {}), tool('find', {'query': 'chip:c5 quirks'}), tool('run', {'name': 'firmware_catalog'})]
    build = tool('run', {'name': 'firmware_build', 'arguments': {'chip': 's3', 'app': 'capture_stream', 'target': 'ram', 'out_dir': str(tmp / 'image')}})
    answers = []
    for command, ask in (([sys.executable, '-B', ROOT / 'host/mcp_server.py'], questions), ([tmp / 'venv/bin/esp-metal-mcp'], [*questions, build])):
        lines = [json.dumps({'jsonrpc': '2.0', 'id': n, 'method': method, 'params': params}) + '\n' for n, (method, params) in enumerate(ask)]
        done = subprocess.run(command, input=''.join(lines), stdout=subprocess.PIPE, text=True)
        answers.append([json.loads(line)['result'] for line in done.stdout.splitlines()])
    assert len(answers[0]) == len(questions) and answers[0] == answers[1][:-1], answers
    assert [t['name'] for t in answers[1][1]['tools']] == ['find', 'run', 'board_status']
    assert answers[1][-1]['structuredContent']['ok'], answers[1][-1]


with tempfile.TemporaryDirectory(prefix='new_app_') as tmp, ThreadPoolExecutor(os.cpu_count()) as pool:
    pairs = [[Path(tmp) / copy / '_'.join(project) for copy in ('first', 'second')] for project in PROJECTS]
    jobs = [pool.submit(make_and_build, folder, *p) for pair, p in zip(pairs, PROJECTS) for folder in pair]
    for job in jobs:
        job.result()
    for pair, project in zip(pairs, PROJECTS):
        check(*pair, *project)
    check_refusals(pairs[0][0])
    for part, *arguments in ((check_moved, pairs[0][0]), (check_without_git,), (check_drivers,), (check_doctor,), (check_compiler, pairs[0][0]), (check_package,)):
        folder = Path(tmp, part.__name__)
        folder.mkdir()
        part(*arguments, folder)
        print(part.__name__, 'ok')
assert not Path(tmp).exists()
print(f'NEW_APP_PASS projects={len(PROJECTS)} images={2 * len(PROJECTS)} cmp=0 undefined=0 libraries=0 rom_calls=0')
