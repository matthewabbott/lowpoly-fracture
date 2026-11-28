#!/usr/bin/env python3
"""Milestone 11a's fracture check: lpf_bench --check-fractures on four rungs at 1 and 8 workers (src/fcheck.h).

  python3 tools/check-fractures.py               # keep, barrage, siege, town: two tables; JSON in build/fractures/
  python3 tools/check-fractures.py --record      # also each rung's recording, build/fractures/<rung>.lpfr
  python3 tools/check-fractures.py --strict      # fail on any exactness violation (from C5)

Rungs as in tools/bench.py: keep (the keep, a blast every 12 ticks), barrage (town every 3), siege (keep every 4), town
(every 12). Fails on a crash, on worker counts whose hashes differ (exit 2) or whose fracture counts differ (exit 6),
on a cell that needs a physics hull and gets none or an invalid one from its own faces (C6, src/whull.h), and, with
--strict, on an exactness violation (exit 5) or a hull that had to be reduced.
Every failure is reported and the tool exits 1. A recording replays alone:
lpf_bench --replay-fractures build/fractures/barrage.lpfr [--job k] --repeat 3
"""
import argparse
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

RUNGS = {'keep': ('keep', 12), 'barrage': ('town', 3), 'siege': ('keep', 4), 'town': ('town', 12)}
TIMES = ('jobCpuMs', 'validateMs')  # differ between worker counts; everything else in 'fractures' must not


def g(x, digits):
    """PowerShell's {0:G2}-like: digits significant figures."""
    return f'{x:.{digits}g}'


def run_rung(exe, rung, workers, ticks, record, strict, out):
    """The rung's runs, or None after reporting a failure."""
    scene, period = RUNGS.get(rung, (rung, 12))
    path = os.path.join(out, f'{rung}.json')
    args = [exe, '--scene', scene, '--period', str(period), '--ticks', str(ticks), '--workers', workers,
            '--check-fractures', '--json', path]
    if record:
        args += ['--record-fractures', os.path.join(out, f'{rung}.lpfr')]
    try:
        if os.path.exists(path):
            os.remove(path)
        with open(os.path.join(out, f'{rung}.txt'), 'w') as log:
            code = subprocess.run(args, stdout=log).returncode
    except OSError as e:
        print(f'cannot write to {out}: {e}')
        return None
    failed = False
    if code == 2:
        print(f"NONDETERMINISTIC: {rung}'s hashes differ across worker counts")
        failed = True
    elif code == 6:
        print(f"NONDETERMINISTIC: {rung}'s fracture counts differ across worker counts")
        failed = True
    elif code == 5:
        if strict:
            print(f'VIOLATIONS: {rung}')
            failed = True
    elif code != 0:
        print(f'lpf_bench failed on {rung} (exit {code}; see {out}/{rung}.txt)')
        return None
    try:
        with open(path) as f:
            runs = json.load(f)['runs']
    except (OSError, ValueError, KeyError):
        print(f'no JSON from {rung}')
        return None
    counts = {json.dumps({k: v for k, v in r['fractures'].items() if k not in TIMES}, sort_keys=True) for r in runs}
    if len(counts) != 1:
        print(f'COUNTS DIFFER between worker counts on {rung}')
        failed = True
    for r in runs:
        h = r['fractures'].get('hulls', {})
        if h.get('none', 0) > 0 or h.get('invalid', 0) > 0:
            print(f"HULLS: {rung} at {r['workers']} workers: {h.get('none', 0)} cells without a hull, "
                  f"{h.get('invalid', 0)} invalid")
            failed = True
        if strict and h.get('reduced', 0) > 0:
            print(f"REDUCED HULLS: {rung} at {r['workers']} workers: {h['reduced']} "
                  f"({h.get('reducedLoss', 0.0):.3g} m^3 left out)")
            failed = True
    return runs, failed


def main():
    p = argparse.ArgumentParser(description='lpf_bench --check-fractures on four rungs at 1 and 8 workers.')
    p.add_argument('--rungs', default='keep,barrage,siege,town')
    p.add_argument('--workers', default='1,8')
    p.add_argument('--ticks', type=int, default=600)
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--record', action='store_true', help='also write build/fractures/<rung>.lpfr')
    p.add_argument('--strict', action='store_true', help='fail on exactness violations (report only by default)')
    a = p.parse_args()

    exe = lpftools.need_binary(a.preset, 'lpf_bench')
    out = os.path.join(lpftools.ROOT, 'build', 'fractures')
    try:
        os.makedirs(out, exist_ok=True)
    except OSError as e:
        sys.exit(f'cannot make {out}: {e}')
    failed = False
    results = {}
    for rung in [r for r in a.rungs.split(',') if r]:
        got = run_rung(exe, rung, a.workers, a.ticks, a.record, a.strict, out)
        if got is None:
            failed = True
            continue
        results[rung], bad = got
        failed = failed or bad

    print()
    print('what the jobs did (clips: exact+float; shifts: float clips that pushed their plane; fails: clips or planes '
          'not made;')
    print(' float: jobs on a piece with no exact form; merges: tried/accepted; bonds: by tag/by contact; hullX: cells '
          'whose hull failed')
    print(' and their volume in m^3, lost by no rule (must be 0), then cells under 0.1 mm, dust by rule; qhulls: the '
          "merge's)")
    row = '{:<8} {:>2} | {:>6} {:>7} | {:>14} {:<17} {:>5} {:>5} | {:<13} {:>6} | {:<13} {:<7} {:<11} | {}'
    print(row.format('rung', 'w', 'jobs', 'cells', 'clips', 'shifts (%, mm)', 'fails', 'float', 'merges', 'qhulls',
                     'bonds', 'hullX', 'chips', 'hash'))
    for rung, runs in results.items():
        for run in runs:
            f = run['fractures']
            clips = sum(f['clips'])
            shifts = sum(f['planeShifts'])
            share = 100.0 * shifts / clips if clips else 0.0
            thin = f.get('hullFailsThin', 0)
            print(row.format(rung, run['workers'], f['jobs'], f['outputCells'], f"{f.get('exactClips', 0)}+{clips}",
                             f"{shifts} ({share:.2f}, {1000.0 * f['maxShift']:.3f})", f['failureCount'],
                             f.get('floatJobs', 0), f"{f['mergeTried']}/{f['mergeAccepted']}", f['mergeHulls'],
                             f"{f['bondsByTag']}/{f['bondsByContact']}",
                             f"{f['hullFailsLarge'] + f['hullFailsOther']} ({f.get('hullFailVolume', 0.0):.3g}) {thin}",
                             f"{f['ghostsChipped']}->{f['chipsMade']}", run['hash']))
    print()
    print('what the checks found (violations; siblings: exact/covered/near/unmatched; census of the cells out)')
    row = '{:<8} {:>2} | {:>6} | {:<16} {:<18} {:<23} {:<14} {:<14} {:<9} | {:<8} {:<9} {}'
    print(row.format('rung', 'w', 'viol', 'tiling (n, max)', 'overlap (n, m^3)', 'siblings', 'not convex', 'contain',
                     'chips', 'max |x|', 'min edge', 'close'))
    for rung, runs in results.items():
        for run in runs:
            f = run['fractures']
            c = f['census']
            print(row.format(rung, run['workers'], f['violations'],
                             f"{f['tilingViolations']} {g(f['tilingMaxError'], 2)}",
                             f"{f['overlapViolations']} {g(f['overlapMax'], 2)}",
                             f"{f['siblingExact']}/{f['siblingCovered']}/{f['siblingNear']}/{f['siblingUnmatched']}",
                             f"{f['convexViolations']} {g(f['maxConvexExcess'], 2)}",
                             f"{f['containViolations']} {g(f['maxContainExcess'], 2)}",
                             f"{f['chipViolations']}/{f['chipSets']}", f"{c['maxCoordinate']:.2f}",
                             g(c['minEdge'], 3), c['closePairs']))
    print()
    print("the jobs' physics hulls (C6; cells that need one: from their faces/of them welded/reduced/by quickhull (float "
          'cells)/none/invalid;')
    print(' red. m^3: what the reduced hulls leave out (expected 0, --strict fails on one); mm: a face\'s vertex off '
          'its plane, a hull')
    print(' vertex outside a plane, a cell vertex outside the hull; the hull\'s volume against the cell\'s)')
    row = '{:<8} {:>2} | {:>6} | {:<26} {:>9} {:>9} | {:>9} {:>9} {:>9} | {}'
    print(row.format('rung', 'w', 'cells', 'faces/weld/red/quick/none/inv', 'red. m^3', 'max edges', 'off plane',
                     'outside', 'cut', 'volume off'))
    for rung, runs in results.items():
        for run in runs:
            h = run['fractures'].get('hulls')
            if h is None:
                continue
            print(row.format(rung, run['workers'], h['cells'],
                             f"{h['faces']}/{h['welded']}/{h['reduced']}/{h.get('quick', 0)}/{h['none']}/{h['invalid']}",
                             g(h.get('reducedLoss', 0.0), 3), h['maxEdges'],
                             f"{1000.0 * h['maxOffPlane']:.4f}", f"{1000.0 * h['maxOutside']:.4f}",
                             f"{1000.0 * h['maxCut']:.4f}", g(h['maxVolumeOff'], 2)))
    print()
    rel = os.path.relpath(out, lpftools.ROOT)
    print(f"JSON and the bench's own summaries: {rel}/<rung>.json, {rel}/<rung>.txt"
          + (f'; recordings: {rel}/<rung>.lpfr' if a.record else ''))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
