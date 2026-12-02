#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""kernels.py: the integer core's kernels (src/icore/; docs/research/m12-integer-core.md §1, §8), on the Spark
(aarch64 Linux). Python 3, standard library only; the CI legs build the C twin and never run this.

  python3 tools/kernels.py              the scan (what no compiler sees: float tokens, the C types the subset leaves
                                        out, statics, goto, system headers), then every LPK_KERNEL through slangc to
                                        build/kernels/<entry>.spv, spirv-val (Vulkan 1.2), and the audit: capabilities
                                        Shader and Int64 only, no float instruction
  python3 tools/kernels.py --prove [P]  CBMC's proofs (test/icore/prove.c): every Prove* function, or those named;
                                        those marked "// slow" (an hour each) only by name or with --slow, which
                                        also runs test/icore/unit3bound.c (exhaustive, ~15 s); --sat kissat solves
                                        with Kissat (fetched and built; without it, MiniSat, said so)
  python3 tools/kernels.py --check      CI, any machine, no slangc: src/icore/'s sources against kernels.lock, which
                                        the default run rewrites when every kernel passes (commit it with the change)

slangc (Slang's release), CBMC with MiniSat (Ubuntu's arm64 packages, unpacked) and Kissat (its source, built) are
fetched into tools/bin/ (gitignored) on first use, each checked by its SHA-256; spirv-val and spirv-dis are the
system's (spirv-tools).
"""

import concurrent.futures
import hashlib
import os
import re
import subprocess
import sys
import tarfile
import urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(REPO, 'tools', 'bin')
ICORE = os.path.join(REPO, 'src', 'icore')
LOCK = os.path.join(ICORE, 'kernels.lock')
SLANGC = os.path.join(BIN, 'slang-2026.23', 'bin', 'slangc')
CBMC = os.path.join(BIN, 'cbmc-6.4.1')
KISSAT = os.path.join(BIN, 'kissat')
PORTS = 'http://ports.ubuntu.com/pool/universe/'
FETCH = {  # destination: [(url, sha256)]
    os.path.dirname(os.path.dirname(SLANGC)): [(
        'https://github.com/shader-slang/slang/releases/download/v2026.23/slang-2026.23-linux-aarch64.tar.gz',
        'a1c0e8acaf3fe41eb3d4decec4148b7ed9192ee321e75b4bf505ac3af0233aea')],
    CBMC: [(PORTS + 'c/cbmc/cbmc_6.4.1-2_arm64.deb',
            '2c32195c8110ff506e3042a99c89eb3c370244985f6566a5d9e9960be16d9a8a'),
           (PORTS + 'm/minisat2/minisat_2.2.1-8build2_arm64.deb',
            'c0b0d5c13d5b58d5f759608d7306a3a3fbf2291a4857a1e8172341c0422ed306')],
    KISSAT: [('https://github.com/arminbiere/kissat/archive/refs/tags/rel-4.0.4.tar.gz',
              'bfe93eaa6323b48011e4b1fcf74b3f2e20f9de544767e728009e5b2018296193')],
}
FORBIDDEN = [  # in src/icore/ outside lpk.h and lpk_check.hpp, comments stripped
    (r'\b(float|double|half)\b', 'a float type'),
    (r'(?<![\w.])\d+\.\d*([eE][-+]?\d+)?[fF]?\b|\b\d+[eE][-+]?\d+\b', 'a float literal'),
    (r'\b(int|unsigned|long|short|char|signed)\b', 'a C type the subset leaves out'),
    (r'\b(static|goto|inout|out)\b', 'static, goto, inout or out'),
    (r'\b(__builtin\w*|_mm\w*|Wave\w+|firstbit\w*|countbits|asfloat|asuint|asint)\b', 'an intrinsic'),
    (r'#\s*include\s*<', 'a system header'),
]
FLOAT_OPS = r'\b(OpTypeFloat|OpF(?!unction)\w+|OpConvert\w*F\w*|OpExtInst\w*)\b'


def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def fetch(dest):
    os.makedirs(dest, exist_ok=True)
    for url, want in FETCH[dest]:
        path = os.path.join(BIN, os.path.basename(url))
        print(f'fetching {url}')
        with urllib.request.urlopen(url) as r, open(path, 'wb') as f:  # noqa: S310 (a pinned https/ports URL)
            f.write(r.read())
        with open(path, 'rb') as f:
            got = hashlib.sha256(f.read()).hexdigest()
        if got != want:
            sys.exit(f'kernels.py: {url}: sha256 {got}, pinned {want}')
        if path.endswith('.deb'):
            subprocess.run(['dpkg-deb', '-x', path, dest], check=True)
        else:
            with tarfile.open(path) as t:
                t.extractall(dest, filter='data')
        os.remove(path)


def run(args, **kw):
    r = subprocess.run(args, capture_output=True, text=True, **kw)
    if r.returncode:
        sys.exit(f'kernels.py: {" ".join(args)}\n{r.stdout}{r.stderr}')
    return r.stdout


def scan_and_build():
    problems, entries = [], []
    for name in sorted(os.listdir(ICORE)):
        if name in ('lpk.h', 'lpk_check.hpp') or not name.endswith(('.c', '.h')):
            continue
        text = read(os.path.join(ICORE, name))
        entries += [(name, e) for e in re.findall(r'^LPK_KERNEL\(\s*(\w+)', text, re.M)]
        text = re.sub(r'/\*.*?\*/', lambda m: '\n' * m.group(0).count('\n'), text, flags=re.S)
        for n, line in enumerate(re.sub(r'//[^\n]*', '', text).split('\n'), 1):
            problems += [f'src/icore/{name}:{n}: {what}: {line.strip()}' for p, what in FORBIDDEN if re.search(p, line)]
    print('\n'.join(problems + [f'scan: {len(problems)} problems']))
    if not os.path.exists(SLANGC):
        fetch(os.path.dirname(os.path.dirname(SLANGC)))
    out = os.path.join(REPO, 'build', 'kernels')
    os.makedirs(out, exist_ok=True)
    ok = not problems
    for name, entry in entries:
        spv = os.path.join(out, entry + '.spv')
        run([SLANGC, '-lang', 'slang', '-target', 'spirv', '-profile', 'spirv_1_5', '-entry', entry, '-stage',
             'compute', '-warnings-as-errors', 'all', os.path.join(ICORE, name), '-o', spv])
        run(['spirv-val', '--target-env', 'vulkan1.2', spv])
        asm = run(['spirv-dis', spv])
        caps = set(re.findall(r'OpCapability (\w+)', asm))
        floats = sorted(set(re.findall(FLOAT_OPS, asm)))
        good = caps <= {'Shader', 'Int64'} and not floats
        ok = ok and good
        print(f'{entry}: {os.path.getsize(spv)} bytes, capabilities {" ".join(sorted(caps))}, '
              f'float instructions {" ".join(floats) or "none"}: {"ok" if good else "FAIL"}')
    if ok:
        with open(LOCK, 'w', encoding='utf-8', newline='\n') as f:
            f.write(lock_text())
    return ok


def lock_text():
    """sha256 of every source in src/icore/ (line ends as LF, so a Windows checkout agrees), one line a file"""
    lines = []
    for name in sorted(os.listdir(ICORE)):
        if name.endswith(('.c', '.h', '.hpp')):
            with open(os.path.join(ICORE, name), 'rb') as f:
                digest = hashlib.sha256(f.read().replace(b'\r\n', b'\n')).hexdigest()
            lines.append(f'{digest}  {name}\n')
    return ''.join(lines)


def check():
    old = set(read(LOCK).splitlines(True)) if os.path.exists(LOCK) else set()
    stale = sorted(line.split()[1] for line in set(lock_text().splitlines(True)) ^ old)
    for name in sorted(set(stale)):
        print(f'src/icore/{name}: changed since kernels.lock (python3 tools/kernels.py on the Spark rewrites it)')
    return not stale


def kissat():
    """Kissat's binary, fetched and built on first use; None (said so) when that fails: the default solver proves"""
    path = os.path.join(KISSAT, 'kissat-rel-4.0.4', 'build', 'kissat')
    try:
        if not os.path.exists(path):
            fetch(KISSAT)
            subprocess.run(['sh', '-c', './configure && make -j8'], cwd=os.path.dirname(os.path.dirname(path)),
                           check=True, capture_output=True)
        return path
    except (OSError, subprocess.CalledProcessError, SystemExit) as e:
        print(f'kernels.py: no Kissat ({e}); proving with MiniSat')
        return None


def prove(names, sat=None, slow=False):
    if not os.path.exists(CBMC):
        fetch(CBMC)
    source = os.path.join(REPO, 'test', 'icore', 'prove.c')
    found = re.findall(r'^void (Prove\w+)\( void \)( // slow)?', read(source), re.M)
    proofs = [p for p, s in found if p in names or (not names and (slow or not s))]
    env = dict(os.environ, LD_LIBRARY_PATH=os.path.join(CBMC, 'usr', 'lib'))
    args = [os.path.join(CBMC, 'usr', 'bin', 'cbmc'), source, '-I', os.path.join(REPO, 'src'), '-I', ICORE,
            '--signed-overflow-check', '--undefined-shift-check', '--bounds-check', '--unwinding-assertions']
    solver = kissat() if sat == 'kissat' else None
    args += ['--external-sat-solver', solver] if solver else []

    def one(p):
        r = subprocess.run(args + ['--function', p], capture_output=True, text=True, env=env)
        return p, 'VERIFICATION SUCCESSFUL' in r.stdout, [s.strip() for s in r.stdout.split('\n') if 'FAILURE' in s]

    ok = True
    if slow:  # lpkUnit3's norm, every rounded dot (§8)
        exe = os.path.join(REPO, 'build', 'kernels', 'unit3bound')
        os.makedirs(os.path.dirname(exe), exist_ok=True)
        run(['cc', '-O2', '-std=c17', '-ffp-contract=off', '-I', os.path.join(REPO, 'src'), '-I', ICORE, '-o', exe,
             os.path.join(REPO, 'test', 'icore', 'unit3bound.c')])
        out = subprocess.run([exe], capture_output=True, text=True)
        ok = out.returncode == 0
        print(out.stdout.strip())
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        for p, proved, failures in pool.map(one, proofs):
            ok = ok and proved
            print(f'{p:22s} {"proved" if proved else "FAILED"}' + ''.join('\n    ' + f for f in failures[:8]))
    return ok


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--prove':
        rest = sys.argv[2:]
        sat = rest[rest.index('--sat') + 1] if '--sat' in rest[:-1] else None
        names = [a for a in rest if a.startswith('Prove')]
        sys.exit(0 if prove(names, sat, '--slow' in rest) else 1)
    if len(sys.argv) > 1 and sys.argv[1] == '--check':
        sys.exit(0 if check() else 1)
    sys.exit(0 if scan_and_build() else 1)
