#!/usr/bin/env python3
"""Replays the same scripted session headless (lpf_bench) at 1, 4 and 8 workers and compares per-tick state hashes
(the world's and the stress solver's).

  python3 tools/check-determinism.py [--scene walls] [--script scripts/walls_demo.txt] [--ticks 240] [--period 0]

--period N also bombards the scene every N ticks (lpSceneBombard). The bench replays a script exactly as the sandbox
does (same world settings, same order of events), so its hashes match the sandbox's --hash-log. Exit 1 when lpf_bench
fails, 2 when the worker counts diverge. Logs in build/determinism/ (--out DIR elsewhere).
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402


def read_lines(path):
    try:
        with open(path) as f:
            return f.read().splitlines()
    except OSError as e:
        print(f'cannot read {path}: {e}')
        sys.exit(1)


def main():
    p = argparse.ArgumentParser(description='Per-tick hashes of one session at 1, 4 and 8 workers must match.')
    p.add_argument('--scene', default='walls')
    p.add_argument('--script', default='scripts/walls_demo.txt', help="replay script ('' for none)")
    p.add_argument('--ticks', type=int, default=240)
    p.add_argument('--period', type=int, default=0)
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--out', metavar='DIR', default=os.path.join(lpftools.ROOT, 'build', 'determinism'),
                   help='where the hash logs go (default build/determinism; two runs at once need two)')
    a = p.parse_args()

    exe = lpftools.need_binary(a.preset, 'lpf_bench')
    out = os.path.abspath(a.out)
    os.chdir(lpftools.ROOT)
    prefix = f'{out}/hash_{a.scene}'
    args = [exe, '--scene', a.scene, '--ticks', str(a.ticks), '--period', str(a.period), '--workers', '1,4,8',
            '--hash-log', prefix]
    if a.script:
        args += ['--script', a.script]
    try:
        os.makedirs(out, exist_ok=True)
        with open(f'{out}/bench_{a.scene}.txt', 'w') as log:
            code = subprocess.run(args, stdout=log).returncode
    except OSError as e:
        print(f'cannot write to {out}: {e}')
        return 1
    if code == 1:
        print('lpf_bench failed')
        return 1

    logs = [f'{prefix}.w{w}.txt' for w in (1, 4, 8)]
    reference = read_lines(logs[0])
    ok = True
    for path in logs[1:]:
        other = read_lines(path)
        if len(other) != len(reference):
            print(f'length differs: {path}')
            ok = False
            continue
        for t, (x, y) in enumerate(zip(reference, other, strict=True)):
            if x != y:
                print(f'DIVERGED at line {t} between {logs[0]} and {path}: {x} vs {y}')
                ok = False
                break
    if ok:
        print(f'deterministic: {len(reference) - 1} ticks identical across 1, 4, 8 workers (final {reference[-1]})')
        return 0
    return 2


if __name__ == '__main__':
    sys.exit(main())
