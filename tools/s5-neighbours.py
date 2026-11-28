#!/usr/bin/env python3
"""S5's neighbours: the felled tower (TestTowerFelled, docs/catalogue.md's S5) run on its script with each shot moved a
few centimetres (tools/perturb-script.py, seeds 0-107 by default), the catalogue's perturbation rule, as every commit
that changes the tower's hash must run it.

  python3 tools/s5-neighbours.py                  # seeds 0-107 on gcc-release, 16 at once; about 15 s on the Spark
  python3 tools/s5-neighbours.py --seeds 40-59 --preset clang-release

Each seed's script goes to build/s5/<run>/<seed>.txt and `lpf_test stress TestTowerFelled` runs on it
(LPF_TOWER_SCRIPT), its output in <seed>.log. The table: the runs that failed the test and why, and each measure's
worst seeds: the highest stone at 15 s (the limit 8 m), bodies still over 0.5 m/s at 20 s (4), the fastest body above
the ground (40 m/s), the largest gain in a step after the shots (25 m/s).
The stop condition (11a's): more than --max-failures runs failing the test (default 2: the catalogue's 862 of 864
allow two in 108) exits 1, and the cause must be found before the commit; a stone top over --flag-top (7.5 m) or more
than --flag-moving bodies still moving (2) is flagged for the record and does not fail. A run that crashes or prints
no measures is a failure. Holds the machine's timing lock shared (lpftools.timing_lock), as tools/check.py does.
"""
import argparse
import concurrent.futures
import datetime
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

SCRIPT = os.path.join(lpftools.ROOT, 'scripts', 'tower_topple.txt')
AT15 = re.compile(r"after 15 s: the stone's top at (\S+) m, (\d+) bodies over 0\.5 m/s; after 20 s: (\d+)")
FAST = re.compile(r'the fastest body above the ground (\S+) m/s .*the largest gain in a step after the shots (\S+) m/s')
FAILED = re.compile(r'FAILED[^\n]*')


def run_seed(exe, out, seed):
    """{'seed', 'ok', 'why', 'top', 'moving', 'fastest', 'kick'} of one neighbour."""
    log = os.path.join(out, f'{seed}.log')
    env = dict(os.environ, LPF_TOWER_SCRIPT=os.path.join(out, f'{seed}.txt'))
    try:
        with open(log, 'w') as f:
            code = subprocess.run([exe, 'stress', 'TestTowerFelled'], stdout=f, stderr=subprocess.STDOUT, env=env,
                                  cwd=lpftools.ROOT).returncode
        with open(log) as f:
            text = f.read()
    except OSError as e:
        return {'seed': seed, 'ok': False, 'why': f'cannot run: {e}'}
    a, b = AT15.search(text), FAST.search(text)
    if not a or not b:
        return {'seed': seed, 'ok': False, 'why': f'no measures (exit {code})'}
    try:
        row = {'seed': seed, 'ok': code == 0, 'top': float(a.group(1)), 'moving': int(a.group(3)),
               'fastest': float(b.group(1)), 'kick': float(b.group(2))}
    except ValueError:
        return {'seed': seed, 'ok': False, 'why': f'unreadable measures (exit {code})'}
    if code != 0:
        m = FAILED.search(text)
        row['why'] = m.group(0)[:120] if m else f'exit {code}'
    return row


def main():
    p = argparse.ArgumentParser(description="S5's neighbours (see the file header).")
    p.add_argument('--seeds', default='0-107', help='first-last (default 0-107; seed 0 is the script as written)')
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--pool', type=int, default=16, help='runs at once (default 16)')
    p.add_argument('--max-failures', type=int, default=2, help='more failing runs than this exit 1 (default 2)')
    p.add_argument('--flag-top', type=float, default=7.5, help='flag a stone top over this many metres (default 7.5)')
    p.add_argument('--flag-moving', type=int, default=2, help='flag more bodies than this moving at 20 s (default 2)')
    a = p.parse_args()
    first, _, last = a.seeds.partition('-')
    try:
        seeds = list(range(int(first), int(last or first) + 1))
    except ValueError:
        sys.exit(f'--seeds: not a seed or a range: {a.seeds}')
    if not seeds or a.pool < 1:
        sys.exit('no seeds, or --pool under 1')
    exe = lpftools.need_binary(a.preset, 'lpf_test')
    perturb = lpftools.tool('perturb-script')
    out = os.path.join(lpftools.main_root(), 'build', 's5', datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
    try:
        os.makedirs(out, exist_ok=True)
        with open(SCRIPT) as f:
            lines = f.read().splitlines()
        for seed in seeds:
            with open(os.path.join(out, f'{seed}.txt'), 'w') as f:
                f.write(perturb.perturb(lines, seed, 0.04))
    except OSError as e:
        sys.exit(f'cannot write the scripts to {out}: {e}')
    sha = lpftools.git('rev-parse', '--short', 'HEAD').strip()
    print(f'S5 neighbours, seeds {seeds[0]}-{seeds[-1]}, {a.preset} at {sha}: scripts and logs in '
          f'{os.path.relpath(out, lpftools.main_root())}', flush=True)
    with lpftools.timing_lock(False), concurrent.futures.ThreadPoolExecutor(a.pool) as pool:
        rows = list(pool.map(lambda s: run_seed(exe, out, s), seeds))

    bad = [r for r in rows if not r['ok']]
    measured = [r for r in rows if 'top' in r]
    print(f'the tower comes down within the limits in {len(rows) - len(bad)} of {len(rows)}')
    for r in bad:
        print(f"  seed {r['seed']}: FAILED: {r['why']}")
    if measured:
        for key, unit, label in (('top', 'm', 'highest stone at 15 s'), ('moving', '', 'bodies moving at 20 s'),
                                 ('fastest', 'm/s', 'fastest above the ground'), ('kick', 'm/s', 'largest gain in a step')):
            worst = sorted(measured, key=lambda r: -r[key])[:3]
            print(f'  {label}: ' + ', '.join(f"{r[key]:g}{unit and ' ' + unit} (seed {r['seed']})" for r in worst))
    flags = [r for r in measured if r['top'] > a.flag_top or r['moving'] > a.flag_moving]
    for r in flags:
        print(f"  FLAG seed {r['seed']}: stone top {r['top']:.2f} m, {r['moving']} moving at 20 s (record it)")
    if len(bad) > a.max_failures:
        print(f'STOP: {len(bad)} runs fail, more than {a.max_failures}: find the cause before the commit')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
