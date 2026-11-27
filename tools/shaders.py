#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""shaders.py: regenerates the sandbox's shader header with sokol-shdc. Python 3, standard library only; Linux,
Windows and macOS.

  python tools/shaders.py            fetch sokol-shdc if missing, then regenerate every app/sandbox/shaders/*.glsl
  python tools/shaders.py --check    regenerate into a temporary file and fail (exit 1) if the header is stale
  python tools/shaders.py --fetch    only fetch sokol-shdc into tools/bin/ (gitignored)

One header carries every backend the sandbox builds for: hlsl5 (D3D11, Windows) and glsl430 (GL 4.3 core, Linux:
storage buffers in the vertex stage). sokol-shdc is pinned to one commit of floooh/sokol-tools-bin (the one Box3D's
samples pin, whose output fits our sokol_gfx.h's views API), each platform's binary checked by its SHA-256.
"""

import argparse
import hashlib
import os
import platform
import stat
import subprocess
import sys
import tempfile
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(REPO, 'tools', 'bin')
SHADERS = os.path.join(REPO, 'app', 'sandbox', 'shaders')
SLANG = 'glsl430:hlsl5'
COMMIT = '1a9a4e54090fec42c5d13169b638f09f25474953'
URL = 'https://raw.githubusercontent.com/floooh/sokol-tools-bin/{commit}/bin/{file}'
BINARIES = {  # platform folder: (file, sha256)
    'win32': ('sokol-shdc.exe', '85af3537cc432a44bac568ad64838821cef09c64cd58098a58e99612ccdc0ab8'),
    'linux': ('sokol-shdc', 'cdf68fe56c8982eefb53a613d2bcf20abb6e038db32cbb0c069b49609c717c90'),
    'linux_arm64': ('sokol-shdc', '33032b3863e5fc6cf8cb521661f803b1759acde5438c7b9ef5c66efed8293087'),
    'osx': ('sokol-shdc', 'b669677f144d246707d6f70dc99387edea2573d7e392bb52f68a5f5a6caa8d03'),
    'osx_arm64': ('sokol-shdc', '6aa53965c88c1a0a2e26be274c98e48dcfc982d3398afa445da1529577bb1516'),
}


def host_folder():
    machine = platform.machine().lower()
    arm = machine in ('arm64', 'aarch64')
    if sys.platform == 'win32':
        return 'win32'  # x64; Windows on ARM64 runs it emulated
    if sys.platform == 'darwin':
        return 'osx_arm64' if arm else 'osx'
    if sys.platform.startswith('linux'):
        return 'linux_arm64' if arm else 'linux'
    sys.exit(f'shaders.py: no sokol-shdc for {sys.platform} {machine}')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def fetch():
    """The pinned sokol-shdc for this machine, downloaded into tools/bin/ unless it is already there"""
    folder = host_folder()
    name, digest = BINARIES[folder]
    path = os.path.join(BIN, name)
    if os.path.exists(path) and sha256(path) == digest:
        return path
    os.makedirs(BIN, exist_ok=True)
    url = URL.format(commit=COMMIT, file=folder + '/' + name)
    print(f'fetching {url}')
    if not url.startswith('https://'):
        sys.exit(f'shaders.py: not an https URL: {url}')
    with urllib.request.urlopen(url, timeout=120) as r:  # nosec: a constant https URL
        data = r.read()
    if hashlib.sha256(data).hexdigest() != digest:
        sys.exit(f'shaders.py: {url} does not match its pinned SHA-256')
    with open(path, 'wb') as f:
        f.write(data)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return path


def compile_one(shdc, source, output):
    # Relative paths: the header's comment records the command line, which then reads the same on every machine
    cmd = [shdc, '--input', os.path.relpath(source, REPO), '--output', os.path.relpath(output, REPO),
           '--slang', SLANG, '--format', 'sokol']
    result = subprocess.run(cmd, cwd=REPO)
    if result.returncode != 0:
        sys.exit(f'shaders.py: sokol-shdc failed on {source}')


def normalized(path):
    with open(path, 'rb') as f:
        data = f.read().replace(b'\r\n', b'\n')
    # The recorded command line names the output path, which differs for --check's temporary file
    return b'\n'.join(line for line in data.split(b'\n') if b'sokol-shdc --input' not in line)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true', help='fail if a generated header is stale')
    parser.add_argument('--fetch', action='store_true', help='only fetch sokol-shdc')
    args = parser.parse_args()

    shdc = fetch()
    if args.fetch:
        print(shdc)
        return 0
    stale = []
    for name in sorted(os.listdir(SHADERS)):
        if not name.endswith('.glsl'):
            continue
        source = os.path.join(SHADERS, name)
        output = os.path.join(SHADERS, 'generated', name + '.h')
        if args.check:
            with tempfile.TemporaryDirectory(dir=os.path.join(REPO, 'build') if os.path.isdir(
                    os.path.join(REPO, 'build')) else None) as tmp:
                fresh = os.path.join(tmp, name + '.h')
                compile_one(shdc, source, fresh)
                if not os.path.exists(output) or normalized(fresh) != normalized(output):
                    stale.append(os.path.relpath(output, REPO))
        else:
            compile_one(shdc, source, output)
            print(f'generated {os.path.relpath(output, REPO)}')
    if stale:
        print(f"stale (run python tools/shaders.py): {', '.join(stale)}")
        return 1
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except OSError as e:  # a file, the network (URLError is one): say what, not a trace
        sys.exit(f'shaders.py: {e}')
