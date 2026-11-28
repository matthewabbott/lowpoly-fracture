#!/usr/bin/env python3
"""A replay script with each shot's origin moved a little: the neighbours of a run, for the catalogue's rule that an
outcome must hold under small perturbation (docs/catalogue.md).

  python3 tools/perturb-script.py scripts/tower_topple.txt 46 > build/tower_46.txt
  python3 tools/perturb-script.py scripts/tower_topple.txt 0-107 --out build/tower     (build/tower/46.txt, ...)

Every line "tick tool x y z dx dy dz" has its origin moved by up to --reach metres (default 0.04) along each axis, by
a generator seeded from the seed alone, so a seed names one variant for good; seed 0 is the script as written. Other
lines pass through. Run a variant headless with lpf_bench --script, or in a test's own probe.
"""
import argparse
import os
import re
import sys

SHOT = re.compile(r'^(\d+(?::\d+)?) (\S+) (-?[\d.]+) (-?[\d.]+) (-?[\d.]+)(\s+)(-?[\d.]+) (-?[\d.]+) (-?[\d.]+)\s*$')


def draws(seed):
    x = 1000 + seed
    while True:
        x = (x * 1103515245 + 12345) & 0x7fffffff
        yield (x / 0x7fffffff) * 2 - 1


def perturb(lines, seed, reach):
    g = draws(seed)
    out = []
    for line in lines:
        m = SHOT.match(line)
        if m and seed > 0:
            o = [float(m.group(k)) + reach * next(g) for k in (3, 4, 5)]
            line = (f'{m.group(1)} {m.group(2)} {o[0]:.3f} {o[1]:.3f} {o[2]:.3f}   '
                    f'{m.group(7)} {m.group(8)} {m.group(9)}')
        out.append(line)
    return '\n'.join(out) + '\n'


def main():
    p = argparse.ArgumentParser(description='A replay script with each shot moved a little, by seed.')
    p.add_argument('script')
    p.add_argument('seeds', help='one seed, or a range first-last')
    p.add_argument('--reach', type=float, default=0.04, help='metres along each axis (default 0.04)')
    p.add_argument('--out', help='a directory for <seed>.txt (needed for a range)')
    args = p.parse_args()
    try:
        with open(args.script) as f:
            lines = f.read().splitlines()
    except OSError as e:
        print(f'cannot read {args.script}: {e}')
        return 1
    first, _, last = args.seeds.partition('-')
    try:
        seeds = range(int(first), int(last or first) + 1)
    except ValueError:
        print(f'not a seed or a range of seeds: {args.seeds}')
        return 2
    if args.out is None and len(seeds) > 1:
        print('a range of seeds needs --out')
        return 2
    for seed in seeds:
        text = perturb(lines, seed, args.reach)
        if args.out is None:
            sys.stdout.write(text)
        else:
            path = os.path.join(args.out, f'{seed}.txt')
            try:
                os.makedirs(args.out, exist_ok=True)
                with open(path, 'w') as f:
                    f.write(text)
            except OSError as e:
                print(f'cannot write {path}: {e}')
                return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
