#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Is everything here to build esp-metal programs and to load them onto a board? Says what is missing and how to get it.

It only looks: it opens no serial port and changes nothing. With --install-toolchain it downloads Espressif's compiler,
compares its SHA-256 with the one in this file and only then unpacks it, into ~/.esp-metal/toolchains/ and nowhere else.
For Linux on x86-64 and Arm, and for Macs with Apple silicon or Intel. Needs nothing but Python."""
import argparse
import hashlib
import http.client
import json
import os
import platform
import re
import shutil
import ssl
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from glob import glob
from importlib import metadata
from pathlib import Path

VERSION = '14.4.0_20261030'
RELEASE = f'https://github.com/espressif/crosstool-NG/releases/download/esp-{VERSION}/'
# The archive for each computer, with the SHA-256 from Espressif's own list, crosstool-NG-esp-14.4.0_20261030-checksum.sha256 in
# that release. What has no SHA-256 here is not installed. The ones for Linux are in docs/PROVENANCE.md, too.
ARCHIVES = {
    ('Linux', 'x86_64'): ('x86_64-linux-gnu', {
        'xtensa-esp-elf': 'affc6bad2249c80bf08d524af49d81bcc0fb49f0f47fccd6c7283af6d99a7e0a',
        'riscv32-esp-elf': '08ca85d4128795628317e264cb7771cb4191e04b2e374c84b196953e0b31986f'}),
    ('Linux', 'arm64'): ('aarch64-linux-gnu', {
        'xtensa-esp-elf': '9156e96aa34a6541c7806314fdc27e93e1d84712875638a6f1c1071586cc549b',
        'riscv32-esp-elf': 'ecaa3a715190d0f45cd53771cc6e8ae9929976bc7a1ac307c8d5e11cac1ad014'}),
    ('Darwin', 'arm64'): ('aarch64-apple-darwin', {
        'xtensa-esp-elf': '10b846c45e9657fb070df3b11f4d993cfad1200eff47a7ff9e57880b5e5941bd',
        'riscv32-esp-elf': 'ee82062bc37e3df2244762ebaaef36d0dd5c3e867b121620c9bf155c073d9e42'}),
    ('Darwin', 'x86_64'): ('x86_64-apple-darwin', {
        'xtensa-esp-elf': 'a1d19761e7ec844f9c5f9d981bb1639a9560ff7b913affe7f650dd5a7e025c65',
        'riscv32-esp-elf': '22bc1abc6596be3ac3cedb470ebf9fc455fc96a84b93743c811cfb1f36d68cc5'}),
}
# On any other system, nothing that this script says would help.
ELSEWHERE = ('esp-metal is built on Linux or macOS, and this is {}. On Windows, use WSL2, and give it the board with usbipd-win:\n'
             '  https://learn.microsoft.com/windows/wsl/connect-usb\n'
             'Without WSL2, Chrome can connect a board to the browser tools:\n'
             '  https://keven-crick.github.io/esp-metal/\n'
             'Nobody has tried either of them on Windows yet.')
# What the build calls for each chip
COMPILERS = {
    'xtensa-esp-elf': {'s3': 'xtensa-esp32s3-elf-gcc', 'esp32': 'xtensa-esp32-elf-gcc'},
    'riscv32-esp-elf': dict.fromkeys(('c3', 'c5', 'c6', 'p4'), 'riscv32-esp-elf-gcc'),
}
CHIPS = [chip for chips in COMPILERS.values() for chip in chips]
TOOLCHAINS = Path.home() / '.esp-metal' / 'toolchains'
PLATFORMIO = Path.home() / '.platformio' / 'packages'
ESPTOOL = ('python3 -m venv ~/.esp-metal/venv && ~/.esp-metal/venv/bin/pip install "esptool>=5,<6" && '
           'export PATH="$HOME/.esp-metal/venv/bin:$PATH"')


class Refused(Exception):
    """Why a compiler was not installed"""


def computer():
    system, machine = platform.system(), platform.machine()
    # An Intel Python on a Mac with Apple silicon says x86_64. The kernel knows better.
    if machine == 'aarch64' or (system == 'Darwin' and 'ARM64' in platform.version()):
        machine = 'arm64'
    return system, machine


def output(*command):
    try:
        return subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              universal_newlines=True, timeout=60, check=True).stdout
    except (OSError, subprocess.SubprocessError):
        return None


def program(name, version, argument='--version'):
    """The first program of this name on the PATH, and its version in its own words: None if it does not start."""
    path = shutil.which(str(name))
    # Without Apple's command line tools, /usr/bin/make only opens a window that offers them.
    window = path == '/usr/bin/make' and platform.system() == 'Darwin' and not output('xcode-select', '-p')
    found = path and not window and re.search(version, output(path, argument) or '')
    return {'ok': bool(found), 'version': found[1] if found else None, 'path': path}


def compiler(name):
    """The one that the build takes. baremetal/Makefile looks in the same places, in the same order."""
    mine, theirs = sorted(TOOLCHAINS.glob(f'*/bin/{name}')), sorted(PLATFORMIO.glob(f'toolchain-*/bin/{name}'))
    found = program(shutil.which(name) or [*mine[-1:], *theirs, name][0], r'(esp-\d[\w.]*|\d+\.\d+\.\d+)')
    return {**found, 'ok': found['version'] == 'esp-' + VERSION}


def package(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def folder(toolchain):
    return TOOLCHAINS / f'{toolchain}-{VERSION}'


def installed(toolchain):
    return compiler(str(folder(toolchain) / 'bin' / f'{toolchain}-gcc'))['ok']


def export(toolchains):
    return 'export PATH="' + ''.join(f'{folder(toolchain)}/bin:' for toolchain in toolchains) + '$PATH"'


def ports():
    """Only the names, and whether you may use them. Opening a port can reset its board or disturb another program."""
    found = sorted(glob('/dev/serial/by-id/*') + glob('/dev/cu.usb*') + glob('/dev/cu.wchusb*') + glob('/dev/cu.SLAB*'))
    # Two boards without a serial number of their own have the same name in by-id, and only one of them is there.
    known = {os.path.realpath(port) for port in found}
    found += sorted(port for port in glob('/dev/serial/by-path/*') if os.path.realpath(port) not in known)
    return [{'port': port, 'device': os.path.realpath(port), 'usable': os.access(port, os.R_OK | os.W_OK)} for port in found]


def group(device):
    """Whose members may use this port. None if only root may, or if the group has no name here, as in a container."""
    try:
        name = Path(device).group()
    except KeyError:
        return None
    return None if name == 'root' else name


def look(chips):
    """All that building and loading needs, as one dictionary. 'todo' says how to get what is missing, in this order."""
    system, machine = computer()
    todo = []
    python = {'ok': sys.version_info >= (3, 10), 'version': platform.python_version(), 'path': sys.executable}
    if not python['ok']:
        todo.append('Install Python 3.10 or newer, and run this again with it')
    make = program('make', r'GNU Make (\S+)')
    if not make['ok']:
        todo.append('xcode-select --install' if system == 'Darwin' else 'sudo apt install make  # or what your Linux has instead of apt')

    compilers, build, absent = {}, [], []
    for toolchain, commands in COMPILERS.items():
        # make calls the compiler by the name for its chip and takes the first one on the PATH, which can be an older one from somewhere else. So each name counts on its own.
        for command in dict.fromkeys(commands[chip] for chip in chips if chip in commands):
            compilers[command] = {**compiler(command), 'chips': [chip for chip in chips if commands.get(chip) == command]}
            if not compilers[command]['ok']:
                absent += [toolchain] if toolchain not in absent else []
            elif python['ok'] and make['ok']:
                build += compilers[command]['chips']
    get = [toolchain for toolchain in absent if not installed(toolchain)]
    if get and (system, machine) not in ARCHIVES:
        todo.append(f'Get the compiler esp-{VERSION}: https://github.com/espressif/crosstool-NG/releases/tag/esp-{VERSION}')
    elif get:
        todo.append(f'python3 {sys.argv[0]} --install-toolchain' + (f' --chip {chips[0]}' if len(chips) == 1 else ''))
    elif absent:
        todo.append(export(absent))

    # The commands in the docs call esptool. The MCP server and the backup script call it through Python.
    esptool = {**program('esptool', r'(\d+\.\d+\S*)', 'version'), 'python_package': package('esptool')}
    esptool['ok'] = all(str(version).startswith('5.') for version in (esptool['version'], esptool['python_package']))
    pyserial = {'ok': bool(package('pyserial')), 'version': package('pyserial')}
    load = esptool['ok'] and pyserial['ok']
    if not load:
        todo.append(ESPTOOL)
    boards = ports()
    for name in sorted({group(board['device']) for board in boards if not board['usable']} - {None}):
        todo.append(f'sudo usermod -aG {name} "$USER"  # then log out and in again')

    return {'ok': build == chips and load, 'build': build, 'load': load, 'system': {'os': system, 'arch': machine},
            'python': python, 'make': make, 'compilers': compilers, 'esptool': esptool, 'pyserial': pyserial,
            'toolchains': sorted(map(str, TOOLCHAINS.glob('*-elf-*'))), 'ports': boards, 'todo': todo}


def show(report):
    def line(name, entry, wanted=''):
        state = 'ok' if entry['ok'] else 'other version' if entry['version'] else 'does not start' if entry.get('path') else 'missing'
        print(f'{state:16}{name} {entry["version"] or ""}'.rstrip() + ('' if entry['ok'] else wanted))
    print(f'{"":16}{report["system"]["os"]} {report["system"]["arch"]}')
    line('Python', report['python'])
    line('GNU Make', report['make'])
    for name, entry in report['compilers'].items():
        line(name, entry, f'. For {", ".join(entry["chips"])} it has to be esp-{VERSION}')
    line('esptool', report['esptool'], '. It has to be version 5, as a command and as a package of python3')
    line('pyserial', report['pyserial'])
    for board in report['ports'] or [{'port': 'No board on USB', 'usable': None}]:
        print(f'{"" if board["usable"] is None else "port" if board["usable"] else "port, no access":16}{board["port"]}')
    print(f'\nReady to build for: {", ".join(report["build"]) or "no chip yet"}\nReady to load onto a board: {"yes" if report["load"] else "not yet"}')
    if report['todo']:
        print('To do:', *report['todo'], sep='\n  ')


def plan(toolchains):
    """What --install-toolchain gets, and from where. Refuses if the download could not be checked."""
    system, machine = computer()
    name, checksums = ARCHIVES.get((system, machine), ('', {}))
    for toolchain in toolchains:
        if toolchain not in checksums:
            raise Refused(f'{sys.argv[0]} has no SHA-256 for {toolchain} on {system} {machine}, and installs nothing that it cannot check.')
    return [{'toolchain': toolchain, 'url': f'{RELEASE}{toolchain}-{VERSION}-{name}.tar.xz', 'sha256': checksums[toolchain],
             'folder': str(folder(toolchain)), 'installed': installed(toolchain)} for toolchain in toolchains]


def certificates():
    """A Python from python.org finds no certificates on a Mac until someone runs its second installer. The system has some."""
    context = ssl.create_default_context()
    if platform.system() == 'Darwin' and not ssl.get_default_verify_paths().cafile:
        context.load_verify_locations('/etc/ssl/cert.pem')
    return context


def install(step):
    if os.path.lexists(step['folder']):
        raise Refused(f'{step["folder"]} is there, but its compiler does not start. Delete that folder and try again.')
    TOOLCHAINS.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.new-', dir=TOOLCHAINS) as work:
        archive, digest, size = Path(work, 'archive'), hashlib.sha256(), 0
        with urllib.request.urlopen(step['url'], timeout=60, context=certificates()) as answer, open(archive, 'wb') as file:
            total = int(answer.headers.get('Content-Length') or 0)
            print(f'Getting {step["url"]} ({total // 1000000} MB)', file=sys.stderr)
            for block in iter(lambda: answer.read(1 << 20), b''):
                file.write(block)
                digest.update(block)
                size += len(block)
        if size < total:
            raise Refused(f'The download ended after {size} of {total} bytes. Try again.')
        if digest.hexdigest() != step['sha256']:
            raise Refused(f'{step["url"]} has the SHA-256 {digest.hexdigest()} and not {step["sha256"]}. It was deleted and not unpacked.')
        print('Its SHA-256 is right. Unpacking', file=sys.stderr)
        with tarfile.open(archive) as tar:
            tar.extractall(work, **({'filter': 'data'} if hasattr(tarfile, 'data_filter') else {}))
        new = Path(work, step['toolchain'])
        if not compiler(str(new / 'bin' / f'{step["toolchain"]}-gcc'))['ok']:
            raise Refused(f'This computer cannot run the compiler for {" ".join(computer())}. It was deleted again.')
        new.rename(step['folder'])
    step['installed'] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--chip', choices=CHIPS, help='only what this chip needs')
    parser.add_argument('--json', action='store_true', help='one line of JSON instead of text')
    parser.add_argument('--install-toolchain', action='store_true', help='get the compiler, and print the line that puts it on the PATH')
    parser.add_argument('--print-plan', action='store_true', help='only say what --install-toolchain would do. No download, no change')
    options = parser.parse_args()
    chips = [options.chip] if options.chip else CHIPS
    if computer()[0] not in ('Linux', 'Darwin'):
        error = ELSEWHERE.format(computer()[0])
        print(json.dumps({'ok': False, 'error': error})) if options.json else print(error, file=sys.stderr)
        return 1
    if not (options.install_toolchain or options.print_plan):
        report = look(chips)
        print(json.dumps(report)) if options.json else show(report)
        return 0  # it could look. Whether everything is there is in 'ok'

    try:
        steps = plan([toolchain for toolchain, commands in COMPILERS.items() if set(chips) & set(commands)])
        for step in steps:
            if not (step['installed'] or options.print_plan):
                install(step)
    except (Refused, OSError, http.client.HTTPException, tarfile.TarError) as error:
        print(json.dumps({'ok': False, 'error': str(error)})) if options.json else print(error, file=sys.stderr)
        return 1
    line = export(step['toolchain'] for step in steps)
    if options.json:
        print(json.dumps({'ok': True, 'toolchains': steps, 'export': line}))
        return 0
    if options.print_plan:
        for step in steps:
            print(*(f'{key:10} {value}' for key, value in step.items()), '', sep='\n')
    print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
