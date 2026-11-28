#!/usr/bin/env python3
"""Milestone 11a's fracture check: lpf_bench --check-fractures on four rungs at 1 and 8 workers (check/fcheck.h).

  python3 tools/check-fractures.py               # keep, barrage, siege, town: two tables; JSON in build/fractures/
  python3 tools/check-fractures.py --record      # also each rung's recording, build/fractures/<rung>.lpfr
  python3 tools/check-fractures.py --rungs siege --growth 3 --out DIR   # some rungs and growth cases, output in DIR
  python3 tools/check-fractures.py --strict      # fail on any exactness violation (from C5)
  python3 tools/check-fractures.py --all --strict   # milestone 11a's exit check: the twelve rungs of the ladder, S5's
                                                 # script, and blocks broken generation after generation (--growth)

Rungs from tools/bench.py (the one list): keep (the keep, a blast every 12 ticks), barrage (town every 3), siege (keep
every 4), town (every 12). Fails on a crash, on worker counts whose hashes differ (exit 2) or whose fracture counts
differ (exit 6), on a cell that needs a physics hull and gets none or an invalid one from its own faces (C6,
src/whull.h), and, with --strict, on an exactness violation (exit 5) or a hull that had to be reduced.
--all adds the other rungs of the ladder, the tower felled by its script (s5: scripts/tower_topple.txt, nothing else
fired) and lpf_bench --growth --check-fractures on stone, plaster, brick, wood, concrete and glass at both hits (200
lineages of 10 generations each: every job validated, every hull from its cell's faces, the same jobs at each worker
count; glass since the review of 11a: the radial pattern once lost slivers there).
Every failure is reported and the tool exits 1. A recording replays alone:
lpf_bench --replay-fractures build/fractures/barrage.lpfr [--job k] --repeat 3
"""
import argparse
import json
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

bench = lpftools.tool('bench')  # the ladder's rungs have one source: tools/bench.py

# rung: (scene, a blast every so many ticks, a script or None): the ladder's, and S5's script
RUNGS: dict[str, tuple[str, int, str | None]] = {rung: (scene, period, None) for rung, scene, period in bench.rungs()}
RUNGS['s5'] = ('tower', 0, 'scripts/tower_topple.txt')
ALL = ','.join(RUNGS)
# --growth: material:x,y,z, hit radius,energy (bench/growth.h)
GROWTH = [('stone:6,3,3', '0.6,14000'), ('stone:6,3,3', '1.3,70000'), ('plaster:3,2.8,0.3', '0.6,14000'),
          ('plaster:3,2.8,0.3', '1.3,70000'), ('brick:3,2.8,0.3', '0.6,14000'), ('brick:3,2.8,0.3', '1.3,70000'),
          ('wood:7,0.2,0.8', '0.6,14000'), ('wood:7,0.2,0.8', '1.3,70000'), ('concrete:7,0.2,6', '0.6,14000'),
          ('concrete:7,0.2,6', '1.3,70000'), ('glass:3,2.8,0.3', '0.6,14000'), ('glass:3,2.8,0.3', '1.3,70000')]
TIMES = ('jobCpuMs', 'validateMs')  # differ between worker counts; everything else in 'fractures' must not


def g(x, digits):
    """PowerShell's {0:G2}-like: digits significant figures."""
    return f'{x:.{digits}g}'


def run_rung(exe, rung, workers, ticks, record, strict, out):
    """The rung's runs, or None after reporting a failure."""
    scene, period, script = RUNGS.get(rung, (rung, 12, None))
    path = os.path.join(out, f'{rung}.json')
    args = [exe, '--scene', scene, '--period', str(period), '--ticks', str(ticks), '--workers', workers,
            '--check-fractures', '--json', path]
    if script:
        args += ['--script', os.path.join(lpftools.ROOT, script)]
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


def run_growth(exe, workers, out, cases):
    """lpf_bench --growth --check-fractures on each case (indices into GROWTH); True if one failed. A line a case."""
    failed = False
    print()
    print('blocks broken generation after generation (lpf_bench --growth --check-fractures; 200 lineages, 10 '
          'generations)')
    for k in cases:
        spec, hit = GROWTH[k]
        path = os.path.join(out, f'growth{k}.txt')
        args = [exe, '--growth', spec, '--hit', hit, '--workers', workers, '--check-fractures']
        try:
            with open(path, 'w') as log:
                code = subprocess.run(args, stdout=log).returncode
            with open(path) as f:
                lines = f.read().splitlines()
        except OSError as e:
            print(f'cannot write to {out}: {e}')
            return True
        checked = [line.strip() for line in lines if line.strip().startswith('checked:')]
        digests = {line.split()[-1] for line in lines if 'digest of every job' in line}
        verdict = {0: 'ok', 5: 'VIOLATIONS', 6: 'NONDETERMINISTIC'}.get(code, f'FAILED (exit {code})')
        if code == 0 and (len(digests) != 1 or len(set(checked)) != 1):
            verdict = 'NONDETERMINISTIC'
        failed = failed or verdict != 'ok'
        # The exact forms past the merge's bound (counted, no fault) and the largest hull, which is what is bounded
        forms = re.search(r'(\d+) of more than (\d+) edges in their exact form.*the largest physics hull (\d+) edges',
                          '\n'.join(lines))
        edges = (f'{forms.group(1)} exact forms of more than {forms.group(2)} edges, the largest hull '
                 f'{forms.group(3)} edges') if forms else 'no edge counts'
        print(f"  {spec} hit {hit}: {verdict}; {checked[0] if checked else 'nothing checked'}; {edges}; "
              f"digest {' '.join(sorted(digests))}")
    return failed


def main():
    p = argparse.ArgumentParser(description='lpf_bench --check-fractures on four rungs at 1 and 8 workers.')
    p.add_argument('--rungs', default='keep,barrage,siege,town')
    p.add_argument('--all', action='store_true', help="every rung of the ladder, S5's script and --growth")
    p.add_argument('--workers', default='1,8')
    p.add_argument('--ticks', type=int, default=600)
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--record', action='store_true', help='also write <out>/<rung>.lpfr')
    p.add_argument('--growth', metavar='CASES', default='',
                   help="the --growth cases to run: 'all' or indices into GROWTH (0-11; --all runs all)")
    p.add_argument('--out', metavar='DIR', default=os.path.join(lpftools.ROOT, 'build', 'fractures'),
                   help="where the JSON, the bench's summaries and the recordings go (default build/fractures; "
                        'two runs at once need two)')
    p.add_argument('--strict', action='store_true', help='fail on exactness violations (report only by default)')
    a = p.parse_args()

    exe = lpftools.need_binary(a.preset, 'lpf_bench')
    out = os.path.abspath(a.out)
    try:
        growth = list(range(len(GROWTH))) if a.all or a.growth == 'all' else [int(k) for k in a.growth.split(',') if k]
    except ValueError:
        growth = [-1]
    if any(not 0 <= k < len(GROWTH) for k in growth):
        sys.exit(f"--growth: 'all' or cases 0 to {len(GROWTH) - 1}")
    try:
        os.makedirs(out, exist_ok=True)
    except OSError as e:
        sys.exit(f'cannot make {out}: {e}')
    failed = False
    results = {}
    for rung in [r for r in (ALL if a.all else a.rungs).split(',') if r]:
        got = run_rung(exe, rung, a.workers, a.ticks, a.record, a.strict, out)
        if got is None:
            failed = True
            continue
        results[rung], bad = got
        failed = failed or bad

    print()
    print('what the jobs did (clips: every one exact; fails: clips or planes not made; merges: tried/accepted; hulls: '
          "the merge's exact")
    print(' hulls; bonds: by tag/by contact; hullX: cells whose hull failed and their volume in m^3, lost by no rule '
          '(must be 0),')
    print(' then cells under 0.1 mm, dust by rule)')
    row = '{:<8} {:>2} | {:>6} {:>7} | {:>8} {:>5} | {:<13} {:>6} | {:<13} {:<7} {:<11} | {}'
    print(row.format('rung', 'w', 'jobs', 'cells', 'clips', 'fails', 'merges', 'hulls', 'bonds', 'hullX', 'chips',
                     'hash'))
    for rung, runs in results.items():
        for run in runs:
            f = run['fractures']
            thin = f.get('hullFailsThin', 0)
            print(row.format(rung, run['workers'], f['jobs'], f['outputCells'], f['exactClips'], f['failureCount'],
                             f"{f['mergeTried']}/{f['mergeAccepted']}", f['mergeHulls'],
                             f"{f['bondsByTag']}/{f['bondsByContact']}",
                             f"{f['hullFailsOther']} ({f.get('hullFailVolume', 0.0):.3g}) {thin}",
                             f"{f['ghostsChipped']}->{f['chipsMade']}", run['hash']))
    print()
    print('what the checks found (violations; siblings: exact/covered/near/unmatched; census of the cells out)')
    row = '{:<8} {:>2} | {:>6} | {:<16} {:<18} {:<23} {:<14} {:<14} {:<9} | {:<8} {:<9} {}'
    print(row.format('rung', 'w', 'viol', 'tiling (n, max)', 'overlap (n, m^3)', 'siblings', 'invalid', 'contain',
                     'chips', 'max |x|', 'min edge', 'close'))
    for rung, runs in results.items():
        for run in runs:
            f = run['fractures']
            c = f['census']
            print(row.format(rung, run['workers'], f['violations'],
                             f"{f['tilingViolations']} {g(f['tilingMaxError'], 2)}",
                             f"{f['overlapViolations']} {g(f['overlapMax'], 2)}",
                             f"{f['siblingExact']}/{f['siblingCovered']}/{f['siblingNear']}/{f['siblingUnmatched']}",
                             f"{f['invalidCells']} {g(f['maxConvexExcess'], 2)}",
                             f"{f['containViolations']} {g(f['maxContainExcess'], 2)}",
                             f"{f['chipViolations']}/{f['chipSets']}", f"{c['maxCoordinate']:.2f}",
                             g(c['minEdge'], 3), c['closePairs']))
    print()
    print("the jobs' physics hulls (C6; cells that need one: from their faces/of them welded/reduced/none/invalid;")
    print(' red. m^3: what the reduced hulls leave out (expected 0, --strict fails on one); mm: a face\'s vertex off '
          'its plane, a hull')
    print(' vertex outside a plane, a cell vertex outside the hull; the hull\'s volume against the cell\'s)')
    row = '{:<8} {:>2} | {:>6} | {:<26} {:>9} {:>9} | {:>9} {:>9} {:>9} | {}'
    print(row.format('rung', 'w', 'cells', 'faces/weld/red/none/inv', 'red. m^3', 'max edges', 'off plane',
                     'outside', 'cut', 'volume off'))
    for rung, runs in results.items():
        for run in runs:
            h = run['fractures'].get('hulls')
            if h is None:
                continue
            print(row.format(rung, run['workers'], h['cells'],
                             f"{h['faces']}/{h['welded']}/{h['reduced']}/{h['none']}/{h['invalid']}",
                             g(h.get('reducedLoss', 0.0), 3), h['maxEdges'],
                             f"{1000.0 * h['maxOffPlane']:.4f}", f"{1000.0 * h['maxOutside']:.4f}",
                             f"{1000.0 * h['maxCut']:.4f}", g(h['maxVolumeOff'], 2)))
    if growth:
        failed = run_growth(exe, a.workers, out, growth) or failed
    print()
    rel = os.path.relpath(out, lpftools.ROOT) if out.startswith(lpftools.ROOT + os.sep) else out
    print(f"JSON and the bench's own summaries: {rel}/<rung>.json, {rel}/<rung>.txt"
          + (f'; recordings: {rel}/<rung>.lpfr' if a.record else ''))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
