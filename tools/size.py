#!/usr/bin/env python3
"""The core's size in tokens, measured one way every time: LF-normalised bytes / 4 over src/ and include/lpf/ (the
milestone 9 review logs it before and after). With --all, every first-party area too (docs/goals.md: density is the
measure of agent-friendliness); vendored and generated code, the GPU lab and data (hashes, timings, images) are left
out. With --commit, at that commit instead of the working tree.

  python3 tools/size.py [--all] [--commit f38a72d]
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

LEFT_OUT = ('extern/', 'lab/', 'app/sandbox/shaders/generated/')
# (area, path prefixes, suffixes): a file is in the first area that takes it ('' takes any path).
AREAS = (
    ('core', ('src/', 'include/lpf/'), ('.c', '.h')),
    ('scenes', ('scenes/',), ('.c', '.h')),
    ('app', ('app/',), ('.c', '.h', '.cpp', '.glsl')),
    ('tests', ('test/',), ('.c', '.h', '.py')),
    ('checks, bench', ('check/', 'bench/'), ('.c', '.h')),
    ('tools, build', ('',), ('.py', '.sh', '.ps1', '.yml', '.cmake', 'CMakeLists.txt', 'CMakePresets.json')),
    ('research', ('docs/research/',), ('.md',)),
    ('docs', ('',), ('.md',)),
)
DOCS = ('research', 'docs')


def area_of(path):
    if path.startswith(LEFT_OUT):
        return None
    for name, prefixes, suffixes in AREAS:
        if path.startswith(prefixes) and path.endswith(suffixes):
            return name
    return None


def show(name, files, lines, size):
    print(f'{name}: {files} files, {lines} lines, {size:,} bytes, about {size / 4000:.1f}k tokens')


def main():
    p = argparse.ArgumentParser(description="The core's size in tokens (bytes / 4 over src/ and include/lpf/).")
    p.add_argument('--all', action='store_true', help='every first-party area, not only the core')
    p.add_argument('--commit', default='')
    a = p.parse_args()
    if a.commit:
        files = lpftools.git('ls-tree', '-r', '--name-only', a.commit).splitlines()
    else:
        files = lpftools.git('ls-files').splitlines()
    sizes = {}  # area: [files, lines, bytes]
    for f in files:
        area = area_of(f)
        if area is None or (area != 'core' and not a.all):
            continue
        if a.commit:
            data = subprocess.run(['git', 'show', f'{a.commit}:{f}'], cwd=lpftools.ROOT, capture_output=True,
                                  check=True).stdout
        else:
            try:
                with open(os.path.join(lpftools.ROOT, f), 'rb') as fh:
                    data = fh.read()
            except OSError as e:  # deleted but not yet staged
                print(f'skipping {f}: {e}')
                continue
        text = data.replace(b'\r\n', b'\n')
        s = sizes.setdefault(area, [0, 0, 0])
        s[0] += 1
        s[1] += text.count(b'\n') + 1
        s[2] += len(text)
    for name, _, _ in AREAS:
        if name in sizes:
            show(name, *sizes[name])
    if a.all:
        for name, keep in (('code', lambda n: n not in DOCS), ('docs and research', lambda n: n in DOCS),
                           ('all', lambda n: True)):
            show(name, *[sum(s[i] for n, s in sizes.items() if keep(n)) for i in range(3)])
    return 0


if __name__ == '__main__':
    sys.exit(main())
