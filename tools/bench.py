#!/usr/bin/env python3
"""Benchmark ladder: runs lpf_bench on a fixed set of scenes and compares with the committed baseline.

  python3 tools/bench.py                    # compare with the baseline; exit 3 if a simulation hash changed
  python3 tools/bench.py --accept-hashes    # compare timings only (after an intended behaviour change)
  python3 tools/bench.py --update           # record this machine's timings (and new or accepted hashes)
  python3 tools/bench.py --repeat 3         # best of 3 runs per scene (timings are noisy, about +-10% run to run)
  python3 tools/bench.py --strict-solver    # also exit 3 if a stress solver hash changed (for refactors of the solver)
  python3 tools/bench.py --results DIR --machine potato-pc --commit REV   # lpf_bench --json files run elsewhere
  python3 tools/bench.py --results DIR --hashes-only --strict-solver      # their hashes only (tools/check.py)
  python3 tools/bench.py --print-commands   # the lpf_bench command line of each rung (to run them elsewhere)

Running the ladder is a timing run: it holds the machine's timing lock exclusive (lpftools.timing_lock: tools/check.py
and other timing runs wait for it, and it for them) and is pinned to the big cores (lpftools.big_cores; on the Spark the
ten Cortex-X925), recorded with the timings as their 'host' setup. --results runs nothing and takes no lock.

The baseline is two things. Hashes are the same on every machine (determinism), so bench/hashes.json holds one set: a
scene's state and stress solver hashes and its other counts (pieces, contacts, impacts, ...). Timings belong to a
machine: bench/timings/<machine>.json, the machine named by --machine (default: this host's name). Exit codes: 1 a run
failed, 2 a scene's hashes differ across worker counts, 3 a hash differs from the baseline (without --accept-hashes);
--update writes nothing when it exits 3.

A rung is a scene under the standard bombardment, or 'barrage': town with a blast every 3 ticks, many structures
breaking and re-solving at once (the stress solve's parallel case). 'keep' is one 2000-piece structure under fire (the
stress solve at scale), and 'siege' the keep with a blast every 4 ticks. 'track' is three cars driving laps of a ring
road (scripted drivers, lpSceneDrive) while a blast every 30 ticks hunts them. 'mech' is the hexapod on patrol round its
yard while a shot every 30 ticks goes at its legs in turn.
After a behaviour change, a rung's timings can move because a different amount comes down (destruction is chaotic):
compare its pieces and contacts, or try other --period values with lpf_bench, before calling it a regression.

As a module (tools/remote.py runs the ladder on other machines): commands() gives each rung's lpf_bench arguments,
load_results() reads a directory of their --json files, compare() prints the table and returns the exit code, and
update() records a machine's timings.
"""
import argparse
import datetime
import glob
import json
import os
import platform
import re
import socket
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

SCENES = ['walls', 'town', 'pile', 'lumber', 'tower', 'ruins', 'yard', 'keep', 'barrage', 'siege', 'track', 'mech']
RUNGS = {'barrage': ('town', 3), 'siege': ('keep', 4), 'track': ('track', 30), 'mech': ('mech', 30)}
HASHES = os.path.join(lpftools.ROOT, 'bench', 'hashes.json')
TIMINGS = os.path.join(lpftools.ROOT, 'bench', 'timings')


def is_timing(key):
    """A run's fields that measure time (they belong to a machine); every other field is simulation outcome."""
    return 'Ms' in key or key.startswith('over')


def rungs(scenes=SCENES, period=12):
    """[(rung, scene, period)]: the ladder (tools/check-fractures.py and tools/check.py read it from here)."""
    return [(rung, *RUNGS.get(rung, (rung, period))) for rung in scenes]


def commands(scenes=SCENES, workers='1,8', ticks=600, period=12):
    """[(rung, [lpf_bench arguments])], without --json: the caller adds --json <dir>/<rung>.json."""
    out = []
    for rung, scene, every in rungs(scenes, period):
        out.append((rung, ['--scene', scene, '--workers', workers, '--ticks', str(ticks), '--period', str(every)]))
    return out


def best_of(runs_list, rung):
    """Each run of the first repeat, its timings the best (smallest) over all repeats. Exits 2 when the repeats'
    outcomes (hashes, counts) differ: a run that does not repeat itself is nondeterministic."""
    def outcomes(runs):
        return [{k: v for k, v in r.items() if not is_timing(k)} for r in runs]
    if any(outcomes(runs) != outcomes(runs_list[0]) for runs in runs_list[1:]):
        print(f'NONDETERMINISTIC: {rung} differs between repeats')
        sys.exit(2)
    best = [dict(r) for r in runs_list[0]]
    for runs in runs_list[1:]:
        for b, r in zip(best, runs, strict=True):
            for key, value in r.items():
                if is_timing(key) and isinstance(value, (int, float)) and value < b.get(key, value + 1):
                    b[key] = value
    return best


def load_results(directory, scenes=SCENES):
    """{rung: best runs} from <dir>/<rung>.json and <dir>/<rung>.<k>.json (repeats). Exits 2 when a file says its
    worker counts disagreed, 1 when a rung has no file."""
    current = {}
    for rung in scenes:
        files = sorted(glob.glob(os.path.join(directory, f'{rung}.json')) +
                       glob.glob(os.path.join(directory, f'{rung}.*.json')))
        files = [f for f in files if re.fullmatch(re.escape(rung) + r'(\.\d+)?\.json', os.path.basename(f))]
        if not files:
            print(f'no results for {rung} in {directory}')
            sys.exit(1)
        docs = [d for d in (read_json(f) for f in files) if d is not None]
        if any(d.get('deterministic') is False for d in docs):
            print(f'NONDETERMINISTIC: {rung} differs across worker counts')
            sys.exit(2)
        current[rung] = best_of([d['runs'] for d in docs], rung)
    return current


def run_ladder(exe, scenes, workers, ticks, period, repeat, out):
    try:
        os.makedirs(out, exist_ok=True)
    except OSError as e:
        sys.exit(f'cannot make {out}: {e}')
    current = {}
    for rung, args in commands(scenes, workers, ticks, period):
        repeats = []
        for _ in range(repeat):
            path = os.path.join(out, f'{rung}.json')
            code = subprocess.run([exe, *args, '--json', path], stdout=subprocess.DEVNULL).returncode
            if code == 2:
                print(f'NONDETERMINISTIC: {rung} differs across worker counts')
                sys.exit(2)
            if code != 0:
                print(f'lpf_bench failed on {rung} (exit {code})')
                sys.exit(1)
            doc = read_json(path)
            if doc is None:
                print(f'lpf_bench wrote no JSON for {rung}')
                sys.exit(1)
            repeats.append(doc['runs'])
        current[rung] = best_of(repeats, rung)
    return current


def read_json(path):
    """The document at path, or None when there is no file; exits 1 on an unreadable one."""
    if not os.path.isfile(path):
        return None
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        print(f'cannot read {path}: {e}')
        sys.exit(1)


def write_json(path, doc):
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', newline='\n') as f:
            json.dump(doc, f, indent=2)
            f.write('\n')
    except OSError as e:
        print(f'cannot write {path}: {e}')
        sys.exit(1)


def timings_path(machine):
    return os.path.join(TIMINGS, f'{machine}.json')


def delta(now, was):
    if now is None:
        return '-'
    if not was:
        return f'{now:7.2f}'
    pct = 100.0 * (now - was) / was
    return f'{now:7.2f} ({pct:+.0f}%)'


def compare(current, machine, ticks, period, strict_solver=False, accept_hashes=False, host=None, hashes_only=False):
    """Prints the table against bench/hashes.json and bench/timings/<machine>.json; returns 0, or 3 when a hash
    changed (and not accept_hashes). host: what the run's machine was set up as (tools/remote.py: the OS build and
    whether test-box mode was on), said when it differs from what the recorded timings were taken with. hashes_only:
    no times at all (runs that shared the machine, tools/check.py's)."""
    hashes = read_json(HASHES) or {'scenes': {}}
    timings = {'scenes': {}} if hashes_only else read_json(timings_path(machine))
    if host and timings:
        for k, v in host.items():
            was = timings.get('host', {}).get(k, 'not recorded')
            if was != v:
                print(f"note: {machine}'s timings were taken with {k} = {was}, this run has {v}: the times are not "
                      'comparable')
    same_setup = hashes.get('ticks', ticks) == ticks and hashes.get('period', period) == period
    if not same_setup:
        print(f"baseline hashes are for {hashes['ticks']} ticks, period {hashes['period']}: not compared")
    if timings is None:
        print(f'no timings for machine {machine!r} yet (--update records them)')
        timings = {'scenes': {}}
    elif not hashes_only and (timings.get('ticks') != ticks or timings.get('period') != period):
        print(f"{machine}'s timings are for {timings.get('ticks')} ticks, period {timings.get('period')}: not compared")
        timings = {'scenes': {}}
    if hashes_only:
        print(f"vs hashes {hashes.get('commit', '-')} ({hashes.get('date', '-')}); no times (--hashes-only)")
        print(f"{'scene':<7} {'w':>3} | {'pieces':<8} {'contacts':<15} | hash")
    else:
        print(f"vs hashes {hashes.get('commit', '-')} ({hashes.get('date', '-')}), {machine}'s timings "
              f"{timings.get('commit', '-')} ({timings.get('date', '-')}); ms per step, change in brackets")
        print(f"{'scene':<7} {'w':>3} | {'avg':<17} {'p95':<17} {'max':<17} | {'pieces':<8} {'contacts':<15} | hash")
    changed = False
    for rung, runs in current.items():
        base = hashes['scenes'].get(rung) if same_setup else None
        times = {t['workers']: t for t in timings['scenes'].get(rung, [])}
        for run in runs:
            old = times.get(run['workers'], {})
            if base is None:
                mark = 'new' if same_setup else '-'
            elif base['hash'] == run['hash']:
                mark = 'same'
            else:
                mark = f"CHANGED (was {base['hash']})"
                changed = True
            if base and base.get('solverHash') and base['solverHash'] != run.get('solverHash'):
                mark += f"; solver CHANGED (was {base['solverHash']})"
                changed = changed or strict_solver
            contacts = run.get('awakeContactsAvg')
            contacts = delta(contacts, (base or {}).get('awakeContactsAvg')) if contacts is not None else '-'
            cols = '' if hashes_only else (f"{delta(run['stepAvgMs'], old.get('stepAvgMs')):<17} "
                                            f"{delta(run['stepP95Ms'], old.get('stepP95Ms')):<17} "
                                            f"{delta(run['stepMaxMs'], old.get('stepMaxMs')):<17} | ")
            print(f"{rung:<7} {run['workers']:>3} | {cols}{run['maxPieces']:<8} {contacts:<15} | {run['hash']} {mark}")
    if changed and not accept_hashes:
        print('simulation hashes changed: behaviour differs from the baseline (use --accept-hashes if intended, '
              'then --update)')
        return 3
    return 0


def cpu_name():
    if lpftools.WINDOWS:
        return os.environ.get('PROCESSOR_IDENTIFIER', platform.processor())
    try:
        out = subprocess.run(['lscpu'], capture_output=True, text=True).stdout
        names = re.findall(r'^\s*Model name:\s*(.+)$', out, re.M)
        if names:
            return ' + '.join(dict.fromkeys(n.strip() for n in names))
    except OSError:
        pass
    return platform.processor() or platform.machine()


# What a build is made from, for update's '+' (bench/'s JSON files are its output, docs/ and tools/ do not build).
BUILD_INPUTS = ('src', 'include', 'extern', 'scenes', 'app', 'test', 'bench/*.c', 'bench/*.h', 'cmake',
                'CMakeLists.txt', 'CMakePresets.json')


def update(current, machine, ticks, period, repeat, cpu=None, commit='HEAD', host=None):
    """Records the runs' timings as <machine>'s (merged by rung and worker count) and their outcomes as the hashes of
    their rungs, both stamped with commit (any revision; default HEAD): the commit the measured binaries were built
    from, which for results from another machine need not be the local HEAD. host (a dict: the OS build, test-box
    mode on or off) is recorded beside them; when it differs from what is recorded, the old timings are dropped
    rather than merged, as times taken under another setup are not comparable. Binaries built here from a work tree
    whose code differs from HEAD are stamped '<HEAD>+': the usual case is a commit that carries its own new hashes,
    and the plain HEAD would name the commit before it."""
    dirty = commit == 'HEAD' and lpftools.git('status', '--porcelain', '--', *BUILD_INPUTS).strip()
    commit = lpftools.git('rev-parse', '--short', commit).strip() + ('+' if dirty else '')
    today = datetime.date.today().isoformat()
    hashes = read_json(HASHES) or {'commit': commit, 'date': today, 'ticks': ticks, 'period': period, 'scenes': {}}
    if (hashes['ticks'], hashes['period']) != (ticks, period):
        sys.exit(f"the baseline is for {hashes['ticks']} ticks, period {hashes['period']}: not updated")
    outcomes = {}
    for rung, runs in current.items():
        outcomes[rung] = {k: v for k, v in runs[0].items() if not is_timing(k) and k != 'workers'}
    if any(hashes['scenes'].get(r) != o for r, o in outcomes.items()):
        hashes['scenes'].update(outcomes)
        hashes['commit'], hashes['date'] = commit, today
        write_json(HASHES, hashes)
        print(f'hashes written: {os.path.relpath(HASHES, lpftools.ROOT)} (commit {commit})')

    path = timings_path(machine)
    doc = read_json(path) or {'machine': machine, 'cpu': cpu or cpu_name(), 'cores': None}
    if doc.get('ticks', ticks) != ticks or doc.get('period', period) != period:
        doc['scenes'] = {}
    if host is not None:
        if doc.get('host') != host and doc.get('scenes'):
            print(f"{machine}'s setup changed ({doc.get('host', 'not recorded')} -> {host}): its earlier timings "
                  'are dropped')
            doc['scenes'] = {}
        doc['host'] = host
    if cpu:
        doc['cpu'] = cpu
    if machine == socket.gethostname():
        doc['cores'] = os.cpu_count()
    doc.update({'commit': commit, 'date': today, 'ticks': ticks, 'period': period, 'repeat': repeat})
    scenes = doc.setdefault('scenes', {})
    for rung, runs in current.items():
        kept = {t['workers']: t for t in scenes.get(rung, [])}
        for run in runs:
            kept[run['workers']] = {k: v for k, v in run.items() if is_timing(k) or k == 'workers'}
        scenes[rung] = [kept[w] for w in sorted(kept)]
    write_json(path, doc)
    print(f'timings written: {os.path.relpath(path, lpftools.ROOT)} (commit {commit})')


def main():
    p = argparse.ArgumentParser(description='Benchmark ladder against the committed baseline (see the file header).')
    p.add_argument('--scenes', default=','.join(SCENES), help='comma-separated rungs')
    p.add_argument('--workers', default='1,8')
    p.add_argument('--ticks', type=int, default=600)
    p.add_argument('--period', type=int, default=12)
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--repeat', type=int, default=1)
    p.add_argument('--machine', default=socket.gethostname(), help='whose timings (default: this host)')
    p.add_argument('--cpu', help="the machine's processor, recorded with --update (default: this host's)")
    p.add_argument('--results', metavar='DIR', help='compare lpf_bench --json files in DIR instead of running')
    p.add_argument('--commit', default='HEAD', help='what the measured binaries were built from (for --update)')
    p.add_argument('--print-commands', action='store_true')
    p.add_argument('--update', action='store_true')
    p.add_argument('--accept-hashes', action='store_true')
    p.add_argument('--strict-solver', action='store_true')
    p.add_argument('--hashes-only', action='store_true', help='with --results: no times (runs that shared the machine)')
    a = p.parse_args()
    if a.hashes_only and (a.update or not a.results):
        sys.exit('--hashes-only is for --results without --update')
    scenes = [s for s in a.scenes.split(',') if s]
    if a.print_commands:
        for rung, args in commands(scenes, a.workers, a.ticks, a.period):
            print(' '.join(['lpf_bench', *args, '--json', f'{rung}.json']))
        return 0
    host = None
    if a.results:
        current = load_results(a.results, scenes)
    else:
        exe = lpftools.need_binary(a.preset, 'lpf_bench')
        # A timing run: the machine's timing lock exclusive (a check waits, and this waits for one), the ladder pinned
        # to the big cores; recorded with the timings, so a pinned run is never compared with an unpinned one unsaid
        with lpftools.timed() as cores:
            current = run_ladder(exe, scenes, a.workers, a.ticks, a.period, a.repeat,
                                 os.path.join(lpftools.ROOT, 'build', 'bench'))
        host = {'pinned': lpftools.cores_text(cores)}
    code = compare(current, a.machine, a.ticks, a.period, a.strict_solver, a.accept_hashes, host=host,
                   hashes_only=a.hashes_only)
    if a.update:
        if code:
            print('nothing written')
            return code
        update(current, a.machine, a.ticks, a.period, a.repeat, a.cpu, a.commit, host=host)
    return code


if __name__ == '__main__':
    sys.exit(main())
