#!/usr/bin/env python3
"""The check: one command for the inner loop and for the gate before a commit (Linux; stdlib only).

  python3 tools/check.py                       # fast, about 12 s: gcc-release's tests and its twelve rungs
  python3 tools/check.py --full                # the gate before a commit, about 45 s
  python3 tools/check.py --full --commit REV   # REV in the kept worktree build/check/wt: the main tree stays editable
  python3 tools/check.py --full --potato       # and tools/remote.py test potato-pc at the same commit, alongside
  python3 tools/check.py --stats               # each stage's median seconds over the recent runs

fast: gcc-release built; every test ctest knows (each lpf_test suite and the catalogue check, test/CMakeLists.txt) run
as jobs of the pool; the twelve rungs of the ladder (tools/bench.py) at workers 1 and 8 with --check-fractures
--strict (tools/check-fractures.py: every fracture job validated, the two worker counts the same), and their 24 state
and stress solver hashes against bench/hashes.json from those same runs (bench.py --results --hashes-only
--strict-solver: the fracture hook cannot change the simulation, so no second run); CI's ladder.sh has the same rungs.
--full adds clang-release, gcc-portable, gcc-asan and gcc-assert (lpf asserts on in the optimized build), every test
on each; milestone 11a's exit check on gcc and on clang (the rungs above, S5's script, the twelve --growth cases),
clang's 24 hashes; the fracture jobs gcc recorded on the rungs replayed on clang and on the portable int128
(lpf_bench --replay-fractures: the same cells, bit for bit); check-determinism.py's three scripted scenes at 1, 4 and
8 workers (clang); the assert build's --growth on stone.
A --growth case runs its two worker counts as two processes, and this compares their digests of every job and their
'checked:' lines (a mismatch fails, naming the case, as lpf_bench's own exit 6 would). lpf_bench's own in-process
comparison of worker counts stays covered: here by the assert build's --growth (--workers 1,8 in one process), and
the rungs' by every rung here and by CI's "Fractures exactly" step (four rungs, --workers 1,8, no --growth).

How it runs: the builds at once, then one pool of correctness jobs (--pool, default 16: there the full tier is bound
by the Spark's 20 cores), the longest first by the recorded history; each job writes its own log, and its own output
directory where it has one, under build/check/<run>/<preset>/ (nothing shared: two compilers' runs never clash).
No early stop: every job runs, its exit code is its verdict with what its output must show (a missing result is a
failure), and a job whose input failed is reported as not run. One line a stage (ok or FAILED, its jobs' longest and
their sum in seconds, with the failed jobs and their logs), exit 1 on any failure, and a last line to paste. The check
holds the machine's timing lock shared (lpftools.timing_lock): timing runs (tools/bench.py's ladder, tools/timed.py)
wait for it, and it for them. Not here: timings (bench.py, alone), the
potato ladder, the sandbox (CI builds it).

Records: one JSON line a job in build/metrics/check.jsonl (commit, dirty, tier, stage, seconds, exit, load, pool),
also appended to $LPF_METRICS_DIR/check.jsonl when that is set. --fail-stage TEXT makes every job whose name holds
TEXT fail (the check's own test: it must say FAILED, run the rest, and exit 1).
"""
import argparse
import datetime
import json
import os
import re
import resource
import shutil
import statistics
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

ROOT = lpftools.ROOT
MAIN = lpftools.main_root()  # logs, metrics and the worktree are the main tree's, also when run inside the worktree
CHECK_DIR = os.path.join(MAIN, 'build', 'check')
WORKTREE = os.path.join(CHECK_DIR, 'wt')
METRICS = os.path.join(MAIN, 'build', 'metrics', 'check.jsonl')
KEEP_RUNS = 10  # build/check/<run> directories kept
FAST_PRESETS = ['gcc-release']
FULL_PRESETS = ['gcc-release', 'clang-release', 'gcc-portable', 'gcc-asan', 'gcc-assert']
SCRIPTED = ['walls', 'keep', 'lumber']  # check-determinism.py's scenes, each with scripts/<scene>_demo.txt
DEFAULT_SECONDS = {'growth': 13.0, 'rung': 4.0, 'test': 3.0, 'determinism': 2.0, 'replay': 0.5}

bench = lpftools.tool('bench')
cfr = lpftools.tool('check-fractures')


class Job:
    """A command (or a function run here) with its inputs, its log and what its output must show."""

    def __init__(self, name, group, cmd=None, fn=None, deps=(), weight=1, verdict=None, on_done=None, cwd=ROOT,
                 log=None):
        self.name, self.group, self.cmd, self.fn = name, group, cmd, fn
        self.deps, self.weight, self.verdict, self.on_done, self.cwd, self.log = list(deps), weight, verdict, on_done, \
            cwd, log
        self.proc = None
        self.start = self.end = None
        self.code = None  # exit code; None when not run
        self.problem = None  # None when it passed
        self.est = 0.0


class Check:
    def __init__(self, a, run_dir, commit, dirty):
        self.a, self.run_dir, self.commit, self.dirty = a, run_dir, commit, dirty
        self.tier = 'full' if a.full else 'fast'
        self.jobs = {}  # name -> Job, in the order added
        self.groups = {}  # group -> [names]
        self.printed = set()
        self.t0 = time.time()
        self.history = recent_seconds()
        self.hash_counts = {}

    # --- building the jobs ---------------------------------------------------------------------------------------

    def add(self, job):
        if job.name in self.jobs:
            raise RuntimeError(f'two jobs named {job.name}')
        if job.log is None:
            job.log = self.path(job.group.split()[-1] if ' ' in job.group else '', slug(job.name) + '.log')
        if self.a.fail_stage and self.a.fail_stage in job.name:
            job.cmd = [sys.executable, '-c', 'import sys; print("failed on purpose (--fail-stage)"); sys.exit(1)']
            job.fn = job.verdict = job.on_done = None
        kind = job.name.split()[0]
        job.est = self.history.get(job.name, DEFAULT_SECONDS.get(kind, 1.0))
        self.jobs[job.name] = job
        self.groups.setdefault(job.group, []).append(job.name)
        return job

    def path(self, preset, *parts):
        d = os.path.join(self.run_dir, preset) if preset else self.run_dir
        make_dir(d)
        return os.path.join(d, *parts)

    def plan(self):
        presets = FULL_PRESETS if self.a.full else FAST_PRESETS
        for p in presets:
            self.add(Job(f'build {p}', 'build', [sys.executable, 'tools/build.py', '--preset', p], weight=0,
                         on_done=self.add_tests(p), log=self.path(p, 'build.log')))
        self.add(Job('rung-list', 'rung list', fn=rung_list_same))
        compilers = ['gcc-release', 'clang-release'] if self.a.full else ['gcc-release']
        rungs = list(cfr.RUNGS) if self.a.full else list(bench.SCENES)
        for p in compilers:
            group = f'fractures {p}'
            out = self.path(p, 'fractures')
            record = self.a.full and p == 'gcc-release'
            for rung in rungs:
                cmd = [sys.executable, 'tools/check-fractures.py', '--preset', p, '--out', out, '--rungs', rung,
                       '--strict'] + (['--record'] if record else [])
                self.add(Job(f'rung {p} {rung}', group, cmd, deps=[f'build {p}'], log=self.path(p, f'rung-{rung}.log')))
            ladder = [f'rung {p} {r}' for r in bench.SCENES]
            self.add(Job(f'hashes {p}', f'hashes {p}',
                         [sys.executable, 'tools/bench.py', '--results', out, '--hashes-only', '--strict-solver'],
                         deps=ladder, verdict=self.hashes_verdict(p), log=self.path(p, 'hashes.log')))
            if not self.a.full:
                continue
            for k in range(len(cfr.GROWTH)):
                names = []
                for w in (1, 8):
                    name = f'growth {p} {k} w{w}'
                    cmd = [sys.executable, 'tools/check-fractures.py', '--preset', p, '--out',
                           os.path.join(out, f'w{w}'), '--rungs', '', '--growth', str(k), '--workers', str(w),
                           '--strict']
                    self.add(Job(name, group, cmd, deps=[f'build {p}'], log=self.path(p, f'growth-{k}-w{w}.log')))
                    names.append(name)
                self.add(Job(f'growth-same {p} {k}', group, fn=growth_same(out, k), deps=names))
        if not self.a.full:
            return
        rec = self.path('gcc-release', 'fractures')
        for p in ('clang-release', 'gcc-portable'):
            for rung in cfr.RUNGS:
                self.add(Job(f'replay {p} {rung}', f'replay {p}',
                             [lpftools.binary(p, 'lpf_bench'), '--replay-fractures', os.path.join(rec, f'{rung}.lpfr')],
                             deps=[f'build {p}', f'rung gcc-release {rung}'], verdict=replay_verdict,
                             log=self.path(p, f'replay-{rung}.log')))
        for scene in SCRIPTED:
            self.add(Job(f'determinism clang-release {scene}', 'determinism clang-release',
                         [sys.executable, 'tools/check-determinism.py', '--preset', 'clang-release', '--scene', scene,
                          '--script', f'scripts/{scene}_demo.txt', '--out',
                          self.path('clang-release', f'determinism-{scene}')],
                         deps=['build clang-release'], log=self.path('clang-release', f'determinism-{scene}.log')))
        self.add(Job('growth-assert gcc-assert stone', 'growth gcc-assert',
                     [lpftools.binary('gcc-assert', 'lpf_bench'), '--growth', 'stone:6,3,3', '--lineages', '40',
                      '--workers', '1,8', '--check-fractures'],
                     deps=['build gcc-assert'], log=self.path('gcc-assert', 'growth-stone.log')))
        if self.a.potato:
            self.add(Job('potato potato-pc', 'potato-pc',
                         [sys.executable, 'tools/remote.py', 'test', 'potato-pc', '-c', 'HEAD', '--no-sandbox'],
                         weight=0, log=self.path('', 'potato.log')))

    def add_tests(self, preset):
        """After a build: every test ctest knows for it, each a job of the pool (their logs and outputs are their
        own; ctest itself would write one Testing/ directory for all)."""
        def add(_job):
            try:
                out = subprocess.run(['ctest', '--preset', preset, '--show-only=json-v1'], cwd=ROOT,
                                     capture_output=True, text=True, check=True).stdout
                tests = json.loads(out)['tests']
            except (OSError, subprocess.CalledProcessError, ValueError, KeyError) as e:
                message = f'ctest --show-only cannot list the tests: {e}'
                self.add(Job(f'test {preset} (list)', f'test {preset}', fn=lambda: message))
                return
            if not tests:
                self.add(Job(f'test {preset} (list)', f'test {preset}', fn=lambda: 'ctest lists no tests'))
            for t in tests:
                props = {p['name']: p['value'] for p in t.get('properties', [])}
                cwd = props.get('WORKING_DIRECTORY', os.path.join(ROOT, 'build', preset))
                self.add(Job(f'test {preset} {t["name"]}', f'test {preset}', t['command'], cwd=cwd,
                             log=self.path(preset, f'test-{t["name"]}.log')))
        return add

    def hashes_verdict(self, preset):
        want = 2 * len(bench.SCENES)

        def verdict(job):
            text = read_text(job.log)
            if text is None:
                return 'no log'
            same = sum(1 for line in text.splitlines() if re.search(r' same$', line))
            self.hash_counts[preset] = same
            return None if same == want else f'{same} of {want} hashes same'
        return verdict

    # --- running them --------------------------------------------------------------------------------------------

    def run(self):
        pool = self.a.pool
        running = []
        try:
            while True:
                pending = [j for j in self.jobs.values() if j.start is None]
                if not pending and not running:
                    break
                used = sum(j.weight for j in running)
                for job in sorted(pending, key=lambda j: -j.est):
                    deps = [self.jobs.get(d) for d in job.deps]
                    if any(d is None or d.end is None for d in deps):
                        if any(d is None for d in deps):
                            self.finish(job, None, f'not run: {job.deps} not all planned')
                        continue
                    failed = [d.name for d in deps if d is not None and d.problem]
                    if failed:
                        job.start = time.time()
                        self.finish(job, None, f'not run: {", ".join(failed)} failed')
                        continue
                    if job.fn is not None:
                        job.start = time.time()
                        try:
                            problem = job.fn()
                        except (OSError, ValueError) as e:
                            problem = f'{type(e).__name__}: {e}'
                        self.finish(job, 0 if problem is None else 1, problem)
                        continue
                    if job.weight and used + job.weight > pool:
                        continue
                    self.start(job)
                    running.append(job)
                    used += job.weight
                time.sleep(0.05)
                for job in [j for j in running if j.proc.poll() is not None]:
                    running.remove(job)
                    job.log_file.close()
                    code = job.proc.returncode
                    problem = None if code == 0 else f'exit {code}'
                    if problem is None and job.verdict is not None:
                        try:
                            problem = job.verdict(job)
                        except (OSError, ValueError, KeyError) as e:
                            problem = f'no result: {type(e).__name__}: {e}'
                    self.finish(job, code, problem)
        finally:
            for job in running:
                job.proc.kill()

    def start(self, job):
        job.start = time.time()
        make_dir(os.path.dirname(job.log))
        try:
            job.log_file = open(job.log, 'w')  # noqa: SIM115 (closed when the job ends)
        except OSError as e:
            sys.exit(f'cannot write {job.log}: {e}')
        try:
            job.proc = subprocess.Popen(job.cmd, cwd=job.cwd, stdout=job.log_file, stderr=subprocess.STDOUT,
                                        stdin=subprocess.DEVNULL)
        except OSError as e:
            job.log_file.write(f'cannot start: {e}\n')
            job.proc = subprocess.Popen([sys.executable, '-c', 'import sys; sys.exit(127)'])

    def finish(self, job, code, problem):
        job.end = time.time()
        if job.start is None:
            job.start = job.end
        job.code, job.problem = code, problem
        if problem is None and job.on_done is not None:
            job.on_done(job)
        self.record(job)
        self.print_groups()

    def print_groups(self):
        for group, names in self.groups.items():
            jobs = [self.jobs[n] for n in names]
            if group in self.printed or any(j.end is None for j in jobs):
                continue
            if group.startswith('test ') and self.jobs.get(f'build {group[5:]}', Job('', '')).end is None:
                continue
            self.printed.add(group)
            secs = [j.end - j.start for j in jobs]
            took = f'{max(secs):6.1f} s'
            if len(jobs) > 1:
                took += f' (of {len(jobs)} jobs, {sum(secs):.0f} s summed)'
            bad = [j for j in jobs if j.problem]
            if not bad:
                print(f'  ok      {group:<26} {took}', flush=True)
                continue
            print(f'  FAILED  {group:<26} {took}: {len(bad)} failed', flush=True)
            for j in bad:
                where = f'; log {os.path.relpath(j.log, MAIN)}' if j.cmd is not None and j.code is not None else ''
                print(f'            {j.name}: {j.problem}{where}', flush=True)

    def record(self, job):
        rec = {'time': datetime.datetime.now().isoformat(timespec='seconds'), 'run': os.path.basename(self.run_dir),
               'commit': self.commit, 'dirty': self.dirty, 'tier': self.tier, 'stage': job.name, 'group': job.group,
               'start': round(job.start - self.t0, 2), 'seconds': round(job.end - job.start, 2), 'exit': job.code,
               'ok': job.problem is None, 'load': round(os.getloadavg()[0], 2), 'pool': self.a.pool}
        write_record(rec)


# --- verdicts and checks run here -----------------------------------------------------------------------------------

def read_text(path):
    """The file's text, or None when it cannot be read (a missing result)."""
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return None


def make_dir(path):
    try:
        os.makedirs(path, exist_ok=True)
    except OSError as e:
        sys.exit(f'cannot make {path}: {e}')


def replay_verdict(job):
    text = read_text(job.log)
    if text is None:
        return 'no log'
    m = re.search(r'^(\d+) jobs replayed: (\d+) same, (\d+) differ', text, re.M)
    if not m:
        return 'no replay summary in the log'
    if m.group(3) != '0' or m.group(1) != m.group(2):
        return f'{m.group(0)}'
    return None


def growth_same(out, k):
    """The two worker counts' runs of --growth case k made the same jobs: the same digest of every job and the same
    'checked:' line (lpf_bench --growth compares them itself when one process runs both)."""
    def check():
        seen = []
        for w in (1, 8):
            text = read_text(os.path.join(out, f'w{w}', f'growth{k}.txt'))
            if text is None:
                return f'case {k}: no output at w{w}'
            lines = text.splitlines()
            digests = [line.split()[-1] for line in lines if 'digest of every job' in line]
            checked = [line.strip() for line in lines if line.strip().startswith('checked:')]
            if len(digests) != 1 or len(checked) != 1:
                return f'case {k} ({cfr.GROWTH[k][0]} hit {cfr.GROWTH[k][1]}): no digest or checked line at w{w}'
            seen.append((digests[0], checked[0]))
        if seen[0] != seen[1]:
            return (f'NONDETERMINISTIC: case {k} ({cfr.GROWTH[k][0]} hit {cfr.GROWTH[k][1]}): workers 1 and 8 differ: '
                    f'digest {seen[0][0]} vs {seen[1][0]}' + ('' if seen[0][1] == seen[1][1] else ', checked differs'))
        return None
    return check


def rung_list_same():
    """CI's .github/determinism/ladder.sh keeps its own list of the rungs (the emulated legs run it without a
    checkout): it must be bench.py's."""
    text = read_text(os.path.join(ROOT, '.github', 'determinism', 'ladder.sh')) or ''
    m = re.search(r'for spec in (.*?); do', text, re.S)
    if not m:
        return 'no rung list in ladder.sh'
    ladder = [tuple(s.split(':')) for s in m.group(1).replace('\\\n', ' ').split()]
    ours = [(r, s, str(p)) for r, s, p in bench.rungs()]
    return None if ladder == ours else f'ladder.sh has {ladder}, tools/bench.py {ours}'


# --- records --------------------------------------------------------------------------------------------------------

def write_record(rec):
    line = json.dumps(rec) + '\n'
    paths = [METRICS]
    if os.environ.get('LPF_METRICS_DIR'):
        paths.append(os.path.join(os.environ['LPF_METRICS_DIR'], 'check.jsonl'))
    for path in paths:
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'a') as f:
                f.write(line)
        except OSError as e:
            print(f'cannot write {path}: {e}', file=sys.stderr)


def read_records():
    try:
        with open(METRICS) as f:
            return [json.loads(line) for line in f if line.strip()]
    except (OSError, ValueError):
        return []


def recent_seconds(runs=10):
    """{job: median seconds over its last runs that passed}, to start the longest first."""
    times = {}
    for rec in read_records():
        if rec.get('ok'):
            times.setdefault(rec['stage'], []).append(rec['seconds'])
    return {k: statistics.median(v[-runs:]) for k, v in times.items()}


def stats(runs):
    """Over the last runs of each tier, medians: the wall time and CPU, and each stage's jobs summed and its longest
    job (the stages run interleaved in one pool, so a stage has no wall time of its own); then the longest jobs."""
    recs = read_records()
    if not recs:
        print(f'no records yet ({os.path.relpath(METRICS, MAIN)})')
        return 0
    for tier in ('fast', 'full'):
        by_run = {}
        for rec in recs:
            if rec['tier'] == tier:
                by_run.setdefault(rec['run'], []).append(rec)
        last = sorted(by_run)[-runs:]
        if not last:
            continue
        sums, longest, jobs, walls, cpus = {}, {}, {}, [], []
        for run in last:
            groups = {}
            for rec in by_run[run]:
                if rec['group'] == 'total':
                    walls.append(rec['seconds'])
                    if rec.get('cpu') is not None:
                        cpus.append(rec['cpu'])
                    continue
                groups.setdefault(rec['group'], []).append(rec['seconds'])
                jobs.setdefault(rec['stage'], []).append(rec['seconds'])
            for g, secs in groups.items():
                sums.setdefault(g, []).append(sum(secs))
                longest.setdefault(g, []).append(max(secs))
        med = statistics.median
        wall = f', wall {med(walls):.1f} s' if walls else ''
        cpu = f', CPU {med(cpus):.0f} s' if cpus else ''
        print(f'{tier}: the last {len(last)} runs ({last[0]} to {last[-1]}){wall}{cpu}; medians in seconds')
        print(f"  {'stage':<28} {'jobs sum':>9} {'longest':>8}")
        for g in sorted(sums, key=lambda g: -med(sums[g])):
            print(f'  {g:<28} {med(sums[g]):9.1f} {med(longest[g]):8.1f}')
        top = sorted(jobs.items(), key=lambda kv: -med(kv[1]))[:8]
        print('  the longest jobs: ' + ', '.join(f'{k} {med(v):.1f}' for k, v in top))
    return 0


# --- the run --------------------------------------------------------------------------------------------------------

def slug(name):
    return re.sub(r'[^A-Za-z0-9.+-]+', '-', name).strip('-')


def prune_runs():
    try:
        runs = sorted(d for d in os.listdir(CHECK_DIR) if d != 'wt' and os.path.isdir(os.path.join(CHECK_DIR, d)))
    except OSError:
        return
    for d in runs[:-KEEP_RUNS]:
        try:
            shutil.rmtree(os.path.join(CHECK_DIR, d))
        except OSError as e:
            print(f'cannot remove an old run {d}: {e}', file=sys.stderr)


def in_worktree(a):
    """--commit REV: the check of REV's own tools/check.py, in the kept worktree build/check/wt."""
    try:
        sha = lpftools.git('rev-parse', '--verify', a.commit + '^{commit}').strip()
        if not os.path.isdir(WORKTREE):
            lpftools.git('worktree', 'add', '-q', '--detach', WORKTREE, sha)
        else:
            subprocess.run(['git', 'checkout', '-q', '--detach', '--force', sha], cwd=WORKTREE, check=True)
            subprocess.run(['git', 'clean', '-fdq'], cwd=WORKTREE, check=True)
    except (OSError, subprocess.CalledProcessError) as e:
        sys.exit(f'cannot put {a.commit} in {os.path.relpath(WORKTREE, MAIN)}: {e}')
    tool = os.path.join(WORKTREE, 'tools', 'check.py')
    if not os.path.isfile(tool):
        sys.exit(f'{a.commit} has no tools/check.py')
    args, skip = [], False
    for x in sys.argv[1:]:  # everything but --commit REV (or --commit=REV)
        if skip or x.startswith('--commit='):
            skip = False
            continue
        if x == '--commit':
            skip = True
            continue
        args.append(x)
    print(f'check: {a.commit} ({sha[:7]}) in {os.path.relpath(WORKTREE, MAIN)}', flush=True)
    return subprocess.run([sys.executable, tool, *args], cwd=WORKTREE).returncode


def main():
    p = argparse.ArgumentParser(description='The check (see the file header).')
    p.add_argument('--full', action='store_true', help='the gate before a commit')
    p.add_argument('--commit', metavar='REV', help='check REV in the kept worktree build/check/wt')
    p.add_argument('--potato', action='store_true', help='also tools/remote.py test potato-pc at the commit')
    p.add_argument('--pool', type=int, default=16, help='correctness jobs at once (default 16)')
    p.add_argument('--stats', action='store_true', help="each stage's median over the recent runs")
    p.add_argument('--runs', type=int, default=10, help='for --stats: how many recent runs')
    p.add_argument('--fail-stage', metavar='TEXT', help='make every job whose name holds TEXT fail (a test of this)')
    a = p.parse_args()
    if a.stats:
        return stats(a.runs)
    if lpftools.WINDOWS:
        sys.exit('tools/check.py runs on Linux (Windows is tested with tools/remote.py)')
    if a.commit:
        return in_worktree(a)
    if a.pool < 1:
        sys.exit('--pool must be at least 1')

    sha = lpftools.git('rev-parse', '--short', 'HEAD').strip()
    dirty = bool(lpftools.git('status', '--porcelain', '--untracked-files=no').strip())
    commit = sha + ('+' if dirty else '')
    prune_runs()
    run_dir = os.path.join(CHECK_DIR, datetime.datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + sha)
    make_dir(run_dir)
    tier = 'full' if a.full else 'fast'
    print(f'check {commit} {tier}, pool {a.pool}: logs in {os.path.relpath(run_dir, MAIN)}', flush=True)
    if a.potato and dirty:
        print(f'  note: potato-pc tests the commit {sha}, not the work tree\'s changes', flush=True)
    with lpftools.timing_lock(False):
        check = Check(a, run_dir, commit, dirty)
        check.plan()
        check.run()
    jobs = list(check.jobs.values())
    bad = [j for j in jobs if j.problem]
    wall = time.time() - check.t0
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)  # every process the check started, theirs included
    cpu = usage.ru_utime + usage.ru_stime
    write_record({'time': datetime.datetime.now().isoformat(timespec='seconds'), 'run': os.path.basename(run_dir),
                  'commit': commit, 'dirty': dirty, 'tier': tier, 'stage': 'total', 'group': 'total', 'start': 0.0,
                  'seconds': round(wall, 2), 'cpu': round(cpu, 1), 'exit': 1 if bad else 0, 'ok': not bad,
                  'load': round(os.getloadavg()[0], 2), 'pool': a.pool})
    hashes = ', '.join(f'{n} {p.split("-")[0]}' for p, n in check.hash_counts.items())
    want = 2 * len(bench.SCENES)
    same = (f'{want} hashes same' if check.hash_counts and all(n == want for n in check.hash_counts.values())
            and len(check.hash_counts) == (2 if a.full else 1) else f'hashes NOT all same ({hashes or "none read"})')
    if bad:
        print(f'check {commit} {tier}: FAILED, {len(bad)} of {len(jobs)} jobs; {same}; {wall:.0f} s ({cpu:.0f} s CPU)')
        return 1
    print(f'check {commit} {tier}: ok, {len(jobs)} jobs; {same}; {wall:.0f} s ({cpu:.0f} s CPU)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
