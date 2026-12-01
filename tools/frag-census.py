#!/usr/bin/env python3
"""Reads lpf_bench --frag-census files: per material, the fracture cells' sizes (edge = cube root of volume, chord =
longest vertex pair), the share under 5/10/20/30 cm, cells per job, fates, the number distribution's power-law exponent
(differential, in volume: n(V) ~ V^-tau, fitted on the loose cells between the tails) and the size against distance
from the impact.

  python3 tools/frag-census.py build/frag/base/*.txt [--json out.json]
"""
import json
import math
import sys

MATERIALS = ['wood', 'stone', 'brick', 'plaster', 'concrete', 'glass', 'metal', 'ground', 'foliage', 'sheet metal',
             'rubber', 'armor']
CLASSES = ['keep', 'puff', 'ball', 'light', 'full']


def read(paths):
    rows = []
    for path in paths:
        with open(path) as f:
            next(f)
            for line in f:
                p = line.split()
                if p[6] == '-1':
                    continue
                rows.append({'file': path, 'job': (path, int(p[0])), 'material': int(p[2]), 'pattern': int(p[3]),
                             'snap': int(p[4]), 'cuts': int(p[5]), 'cls': int(p[6]), 'volume': float(p[7]),
                             'chord': float(p[8]), 'width': float(p[9]), 'dist': float(p[10]),
                             'radius': float(p[11]), 'fragment': float(p[12])})
    return rows


def tau(volumes):
    """The differential exponent tau of n(V) ~ V^-tau by maximum likelihood (Clauset) above the 20th percentile and
    below the 95th (truncated: the rest of the tail is the plates)."""
    v = sorted(x for x in volumes if x > 0)
    if len(v) < 30:
        return None
    lo, hi = v[len(v) // 5], v[int(len(v) * 0.95)]
    xs = [x for x in v if lo <= x <= hi]
    s = sum(math.log(x / lo) for x in xs)
    return 1.0 + len(xs) / s if s > 0 else None


def pct(sorted_values, q):
    return sorted_values[min(len(sorted_values) - 1, int(q * len(sorted_values)))] if sorted_values else 0.0


def summarize(rows):
    out = {}
    for m in sorted({r['material'] for r in rows}):
        rs = [r for r in rows if r['material'] == m and r['cuts'] == 0 and r['snap'] == 0]
        if not rs:
            continue
        jobs = {r['job'] for r in rs}
        loose = [r for r in rs if r['cls'] > 0]
        edges = sorted(r['volume'] ** (1 / 3) for r in loose)
        chords = sorted(r['chord'] for r in loose)
        fates = [sum(1 for r in rs if r['cls'] == c) for c in range(5)]
        under = {cm: sum(1 for e in edges if e < cm / 100) / max(1, len(edges)) for cm in (5, 10, 20, 30)}
        under_chord = {cm: sum(1 for e in chords if e < cm / 100) / max(1, len(chords)) for cm in (5, 10, 20, 30)}
        # size against distance from the impact, in break radii
        bands = []
        for lo, hi in ((0, 0.25), (0.25, 0.5), (0.5, 0.75), (0.75, 1.0), (1.0, 1.5), (1.5, 99)):
            e = sorted(r['volume'] ** (1 / 3) for r in loose if lo <= r['dist'] / max(r['radius'], 1e-6) < hi)
            bands.append((lo, hi, len(e), pct(e, 0.5)))
        aspect = sorted(r['chord'] / max(r['width'], 1e-6) for r in loose)
        hist = {}
        for e in edges:
            b = math.floor(math.log2(e * 100)) if e > 0 else -99  # 1-2 cm, 2-4, 4-8, ...
            hist[b] = hist.get(b, 0) + 1
        out[MATERIALS[m]] = {
            'jobs': len(jobs), 'cells': len(rs), 'cellsPerJob': len(rs) / len(jobs), 'loose': len(loose),
            'loosePerJob': len(loose) / len(jobs), 'fates': dict(zip(CLASSES, fates, strict=True)),
            'under': under, 'underChord': under_chord, 'edgeP': [pct(edges, q) for q in (0.05, 0.25, 0.5, 0.75, 0.95)],
            'tau': tau([r['volume'] for r in loose]), 'bands': bands, 'aspectP50': pct(aspect, 0.5),
            'aspectP90': pct(aspect, 0.9),
            'hist': {f'{2 ** b}-{2 ** (b + 1)} cm' if b > -99 else '0': n for b, n in sorted(hist.items())},
            'fragment': rs[0]['fragment']}
    return out


def main():
    args = list(sys.argv[1:])
    jpath = None
    if '--json' in args:
        i = args.index('--json')
        jpath = args[i + 1]
        del args[i:i + 2]
    s = summarize(read(args))
    for m, d in s.items():
        print(f"{m}: jobs {d['jobs']}, cells/job {d['cellsPerJob']:.1f}, loose/job {d['loosePerJob']:.1f}, "
              f"fates {d['fates']}, fragment {d['fragment']:.3f} m")
        print('   loose edge p5/25/50/75/95 cm: ' + ' '.join(f'{100 * e:.1f}' for e in d['edgeP']) +
              f"   tau {d['tau']:.2f}" if d['tau'] else '   tau -')
        print('   under 5/10/20/30 cm (edge): ' + ' '.join(f'{100 * v:.0f}%' for v in d['under'].values()) +
              '   (chord): ' + ' '.join(f'{100 * v:.0f}%' for v in d['underChord'].values()) +
              f"   aspect p50 {d['aspectP50']:.1f} p90 {d['aspectP90']:.1f}")
        print('   edge by distance/R: ' + ' '.join(f'[{lo}-{hi}) n{n} {100 * med:.1f}cm' for lo, hi, n, med in d['bands']))
        print('   hist: ' + ', '.join(f'{k}: {v}' for k, v in d['hist'].items()))
    if jpath:
        with open(jpath, 'w') as f:
            json.dump(s, f, indent=1)


if __name__ == '__main__':
    main()
