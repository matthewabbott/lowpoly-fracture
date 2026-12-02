#!/usr/bin/env python3
"""The check: one command for the inner loop and for the gate before a commit (Linux; stdlib only).

  python3 tools/check.py                       # fast, about 14 s (the siege rung): gcc-release's tests, 14 rungs
  python3 tools/check.py --full                # the gate before a commit, about 45 s
  python3 tools/check.py --full --commit REV   # REV in the kept worktree build/check/wt: the main tree stays editable
  python3 tools/check.py --full --potato       # and tools/remote.py test potato-pc at the same commit, alongside
  python3 tools/check.py --stats               # each stage's median seconds over the recent runs
  python3 tools/check.py --fractures [--record] [--strict]   # the fracture check alone on keep, barrage, siege and
                                               # town (built binaries; --rungs, --growth CASES, --out DIR, --preset)
  python3 tools/check.py --fractures --all --strict          # 11a's exit check: every rung, S5's script, --growth

fast: gcc-release built; every test ctest knows run as jobs of the pool (an lpf_test suite's tests one job each); the
ladder's fourteen rungs (tools/bench.py) at workers 1 and 8 with --check-fractures --strict (the fracture check), and
their 28 state and solver hashes against bench/hashes.json from those same runs (the fracture hook cannot change the
simulation).
--full adds clang-release, gcc-portable, gcc-asan and gcc-assert, every test on each; the fracture check on gcc and
clang (the rungs, S5's script and the twelve --growth cases, each worker count a process of its own, their digests
compared here); clang's 28 hashes; gcc's recorded fracture jobs replayed on clang and on the portable int128 (the same
cells, bit for bit); check-determinism.py's three scripted scenes (clang); the assert build's --growth on stone at
--workers 1,8 in one process (lpf_bench's own comparison of worker counts).

The builds run at once, then one pool of jobs (--pool), the longest first by the recorded history; each writes its
own log and output under build/check/<run>/<preset>/. No early stop: a job's exit code and what its output must show
are its verdict, and a job whose input failed is reported as not run. One line a stage, exit 1 on any failure. The
check holds the machine's timing lock shared (lpftools.timing_lock). Records: a JSON line a job in
build/metrics/check.jsonl (and $LPF_METRICS_DIR/check.jsonl when set). --fail-stage TEXT fails every job whose name
holds TEXT (the check's own test).
"""
import argparse
import contextlib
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
from io import StringIO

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

# The fracture check's rungs: rung: (scene, a blast every so many ticks, a script or None): the ladder's, and S5's
RUNGS: dict[str, tuple[str, int, str | None]] = {rung: (scene, period, script) for rung, scene, period, script in
                                                 bench.rungs()}
RUNGS['s5'] = ('tower', 0, 'scripts/tower_topple.txt')
# lpf_bench --growth cases: material:x,y,z, hit radius,energy (bench/growth.h); glass since the radial pattern once
# lost slivers there
GROWTH = [(block, hit) for block in ('stone:6,3,3', 'plaster:3,2.8,0.3', 'brick:3,2.8,0.3', 'wood:7,0.2,0.8',
                                     'concrete:7,0.2,6', 'glass:3,2.8,0.3') for hit in ('0.6,14000', '1.3,70000')]
TIMES = ('jobCpuMs', 'validateMs')  # the fracture counts that differ between worker counts


class Job:
    """A command (or a function run here) with its inputs, its log and what its output must show."""

    def __init__(self, name, group, cmd=None, fn=None, deps=(), weight=1, verdict=None, on_done=None, cwd=ROOT,
                 log=None, codes=(0,)):
        self.name, self.group, self.cmd, self.fn, self.codes = name, group, cmd, fn, codes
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
        self.tier = 'fractures' if a.fractures else 'full' if a.full else 'fast'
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
        if self.a.fractures:
            a = self.a
            for rung in a.rungs:
                with contextlib.suppress(OSError):
                    os.remove(os.path.join(a.out, f'{rung}.json'))
            self.add_fractures(a.preset, a.out, a.rungs, a.growth, a.workers, a.strict, a.record, [])
            return
        presets = FULL_PRESETS if self.a.full else FAST_PRESETS
        for p in presets:
            self.add(Job(f'build {p}', 'build', [sys.executable, 'tools/build.py', '--preset', p], weight=0,
                         on_done=self.add_tests(p), log=self.path(p, 'build.log')))
        self.add(Job('rung-list', 'rung list', fn=rung_list_same))
        compilers = ['gcc-release', 'clang-release'] if self.a.full else ['gcc-release']
        rungs = list(RUNGS) if self.a.full else list(bench.SCENES)
        for p in compilers:
            out = self.path(p, 'fractures')
            growth = range(len(GROWTH)) if self.a.full else []
            self.add_fractures(p, out, rungs, growth, '1,8', True, self.a.full and p == 'gcc-release', [f'build {p}'])
            self.add(Job(f'hashes {p}', f'hashes {p}', fn=self.hashes(p, out),
                         deps=[f'rung {p} {r}' for r in bench.SCENES]))
        if not self.a.full:
            return
        rec = self.path('gcc-release', 'fractures')
        for p in ('clang-release', 'gcc-portable'):
            for rung in RUNGS:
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
            lists = {}
            for t in tests:
                props = {p['name']: p['value'] for p in t.get('properties', [])}
                cwd = props.get('WORKING_DIRECTORY', os.path.join(ROOT, 'build', preset))
                cmd = t['command']
                if os.path.basename(cmd[0]).startswith('lpf_test') and cmd[0] not in lists:
                    lists[cmd[0]] = test_list(cmd[0])
                # a suite's tests each a job of its own, so its longest no longer sets the check's time
                for name in lists.get(cmd[0], {}).get(cmd[1], []) if len(cmd) == 2 else []:
                    self.add(Job(f'test {preset} {t["name"]} {name}', f'test {preset}', cmd + [name], cwd=cwd,
                                 log=self.path(preset, f'test-{t["name"]}-{name}.log')))
                if len(cmd) != 2 or cmd[1] not in lists.get(cmd[0], {}):
                    self.add(Job(f'test {preset} {t["name"]}', f'test {preset}', cmd, cwd=cwd,
                                 log=self.path(preset, f'test-{t["name"]}.log')))
        return add

    def add_fractures(self, preset, out, rungs, growth, workers, strict, record, deps):
        """The fracture check: each rung's lpf_bench --check-fractures (every job validated; exit 2 or 6 when worker
        counts differ, 5 on an exactness violation, which only strict fails), and each --growth case at each worker
        count in a process of its own, their jobs compared."""
        exe = lpftools.binary(preset, 'lpf_bench')
        group = f'fractures {preset}'
        for rung in rungs:
            scene, period, script = RUNGS.get(rung, (rung, 12, None))
            cmd = [exe, '--scene', scene, '--period', str(period), '--ticks', str(self.a.ticks), '--workers', workers,
                   '--check-fractures', '--json', os.path.join(out, f'{rung}.json')]
            cmd += ['--script', os.path.join(ROOT, script)] if script else []
            cmd += ['--record-fractures', os.path.join(out, f'{rung}.lpfr')] if record else []
            self.add(Job(f'rung {preset} {rung}', group, cmd, deps=deps, verdict=rung_verdict(out, rung, strict),
                         log=os.path.join(out, f'{rung}.txt'), codes=(0,) if strict else (0, 5)))
        for k in growth:
            names = []
            for w in workers.split(','):
                names.append(f'growth {preset} {k} w{w}')
                cmd = [exe, '--growth', GROWTH[k][0], '--hit', GROWTH[k][1], '--workers', w, '--check-fractures']
                self.add(Job(names[-1], group, cmd, deps=deps, verdict=growth_verdict(k),
                             log=os.path.join(out, f'w{w}', f'growth{k}.txt')))
            self.add(Job(f'growth-same {preset} {k}', group, fn=growth_same(out, k, workers), deps=names))

    def hashes(self, preset, out):
        """The rungs' 24 state and solver hashes against bench/hashes.json (tools/bench.py's comparison), from the
        fracture check's own runs: its hook cannot change the simulation."""
        def check():
            text = StringIO()
            try:
                with contextlib.redirect_stdout(text):
                    bench.compare(bench.load_results(out), 'none', 600, 12, strict_solver=True, hashes_only=True)
            except SystemExit:
                pass
            with open(self.path(preset, 'hashes.log'), 'w') as f:
                f.write(text.getvalue())
            same = sum(1 for line in text.getvalue().splitlines() if line.endswith(' same'))
            self.hash_counts[preset] = same
            want = 2 * len(bench.SCENES)
            return None if same == want else f'{same} of {want} hashes same; log {preset}/hashes.log'
        return check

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
                    problem = None if code in job.codes else f'exit {code}'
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


def test_list(exe):
    """lpf_test --list: suite -> its tests in order; empty when it cannot list (each suite then runs whole)."""
    suites = {}
    with contextlib.suppress(OSError, subprocess.CalledProcessError):
        out = subprocess.run([exe, '--list'], capture_output=True, text=True, check=True).stdout
        for line in out.splitlines():
            suites.setdefault(line.split()[0], []).append(line.split()[1])
    return suites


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


def rung_verdict(out, rung, strict):
    """After lpf_bench's own verdict: the counts the same at every worker count, every cell that needs a physics hull
    given a valid one, and with strict no hull reduced."""
    def verdict(job):
        with open(os.path.join(out, f'{rung}.json')) as f:
            runs = json.load(f)['runs']
        counts = {json.dumps({k: v for k, v in r['fractures'].items() if k not in TIMES}, sort_keys=True) for r in runs}
        if len(counts) != 1:
            return 'COUNTS DIFFER between worker counts'
        for r in runs:
            h = r['fractures'].get('hulls', {})
            if h.get('none', 0) > 0 or h.get('invalid', 0) > 0:
                return (f"HULLS at {r['workers']} workers: {h.get('none', 0)} cells without one, "
                        f"{h.get('invalid', 0)} invalid")
            if strict and h.get('reduced', 0) > 0:
                return f"REDUCED HULLS at {r['workers']} workers: {h['reduced']} ({h.get('reducedLoss', 0.0):.3g} m^3)"
        return None
    return verdict


def growth_lines(text):
    """A --growth run's digest of every job and its 'checked:' line, or None."""
    lines = (text or '').splitlines()
    digests = [line.split()[-1] for line in lines if 'digest of every job' in line]
    checked = [line.strip() for line in lines if line.strip().startswith('checked:')]
    return (digests[0], checked[0]) if len(digests) == 1 and len(checked) == 1 else None


def growth_verdict(k):
    return lambda job: None if growth_lines(read_text(job.log)) else f'case {k}: no digest or checked line'


def growth_same(out, k, workers):
    """Every worker count's run of --growth case k made the same jobs: the same digest of every job and the same
    'checked:' line (lpf_bench --growth compares them itself when one process runs them all)."""
    def check():
        seen = [growth_lines(read_text(os.path.join(out, f'w{w}', f'growth{k}.txt'))) for w in workers.split(',')]
        if len(set(seen)) != 1:
            return f'NONDETERMINISTIC: case {k} ({GROWTH[k][0]} hit {GROWTH[k][1]}): worker counts differ: {seen}'
        return None
    return check


def rung_list_same():
    """CI's .github/determinism/ladder.sh keeps its own list of the rungs (the emulated legs run it without a
    checkout, the scripts it names copied beside it): it must be bench.py's."""
    text = read_text(os.path.join(ROOT, '.github', 'determinism', 'ladder.sh')) or ''
    m = re.search(r'for spec in (.*?); do', text, re.S)
    if not m:
        return 'no rung list in ladder.sh'
    ladder = [tuple(s.split(':')) for s in m.group(1).replace('\\\n', ' ').split()]
    ours = [(r, s, str(p), *([k] if k else [])) for r, s, p, k in bench.rungs()]
    return None if ladder == ours else f'ladder.sh has {ladder}, tools/bench.py {ours}'


def fracture_tables(out, rungs, growth, workers):
    """--fractures: what the jobs did, what the checks found and the jobs' physics hulls, a row a rung and worker
    count, from the runs' JSON; then a line a --growth case."""
    results = []
    for rung in rungs:
        with contextlib.suppress(OSError, ValueError, KeyError), open(os.path.join(out, f'{rung}.json')) as f:
            results.append((rung, json.load(f)['runs']))
    jobs_table(results)
    checks_table(results)
    hulls_table(results)
    for k in growth:
        text = read_text(os.path.join(out, f'w{workers.split(",")[0]}', f'growth{k}.txt')) or ''
        found = growth_lines(text)
        forms = re.search(r'(\d+) of more than (\d+) edges in their exact form.*the largest physics hull (\d+) edges',
                          text)
        edges = (f'{forms.group(1)} exact forms of more than {forms.group(2)} edges, the largest hull '
                 f'{forms.group(3)} edges') if forms else 'no edge counts'
        print(f"  growth {GROWTH[k][0]} hit {GROWTH[k][1]}: {found[1] if found else 'nothing checked'}; {edges}; "
              f"digest {found[0] if found else '-'}")
    print(f"\nJSON and lpf_bench's own output: {out}/<rung>.json, <rung>.txt, w<workers>/growth<case>.txt")


def jobs_table(results):
    print()
    print('what the jobs did (clips: every one exact; fails: clips or planes not made; merges: tried/accepted; hulls: '
          "the merge's exact")
    print(' hulls; bonds: by tag/by contact; hullX: cells whose hull failed and their volume in m^3, lost by no rule '
          '(must be 0),')
    print(' then cells under 0.1 mm, dust by rule)')
    row = '{:<8} {:>2} | {:>6} {:>7} | {:>8} {:>5} | {:<13} {:>6} | {:<13} {:<7} {:<11} | {}'
    print(row.format('rung', 'w', 'jobs', 'cells', 'clips', 'fails', 'merges', 'hulls', 'bonds', 'hullX', 'chips',
                     'hash'))
    for rung, runs in results:
        for run in runs:
            f = run['fractures']
            thin = f.get('hullFailsThin', 0)
            print(row.format(rung, run['workers'], f['jobs'], f['outputCells'], f['exactClips'], f['failureCount'],
                             f"{f['mergeTried']}/{f['mergeAccepted']}", f['mergeHulls'],
                             f"{f['bondsByTag']}/{f['bondsByContact']}",
                             f"{f['hullFailsOther']} ({f.get('hullFailVolume', 0.0):.3g}) {thin}",
                             f"{f['ghostsChipped']}->{f['chipsMade']}", run['hash']))


def checks_table(results):
    print()
    print('what the checks found (violations; siblings: exact/covered/near/unmatched; census of the cells out)')
    row = '{:<8} {:>2} | {:>6} | {:<16} {:<18} {:<23} {:<14} {:<14} {:<9} | {:<8} {:<9} {}'
    print(row.format('rung', 'w', 'viol', 'tiling (n, max)', 'overlap (n, m^3)', 'siblings', 'invalid', 'contain',
                     'chips', 'max |x|', 'min edge', 'close'))
    for rung, runs in results:
        for run in runs:
            f = run['fractures']
            c = f['census']
            print(row.format(rung, run['workers'], f['violations'],
                             f"{f['tilingViolations']} {f['tilingMaxError']:.2g}",
                             f"{f['overlapViolations']} {f['overlapMax']:.2g}",
                             f"{f['siblingExact']}/{f['siblingCovered']}/{f['siblingNear']}/{f['siblingUnmatched']}",
                             f"{f['invalidCells']} {f['maxConvexExcess']:.2g}",
                             f"{f['containViolations']} {f['maxContainExcess']:.2g}",
                             f"{f['chipViolations']}/{f['chipSets']}", f"{c['maxCoordinate']:.2f}",
                             f"{c['minEdge']:.3g}", c['closePairs']))


def hulls_table(results):
    print()
    print("the jobs' physics hulls (cells that need one: from their faces/of them welded/reduced/none/invalid;")
    print(' red. m^3: what the reduced hulls leave out (expected 0, --strict fails on one); mm: a face\'s vertex off '
          'its plane, a hull')
    print(' vertex outside a plane, a cell vertex outside the hull; the hull\'s volume against the cell\'s)')
    row = '{:<8} {:>2} | {:>6} | {:<26} {:>9} {:>9} | {:>9} {:>9} {:>9} | {}'
    print(row.format('rung', 'w', 'cells', 'faces/weld/red/none/inv', 'red. m^3', 'max edges', 'off plane',
                     'outside', 'cut', 'volume off'))
    for rung, runs in results:
        for run in runs:
            h = run['fractures'].get('hulls')
            if h is None:
                continue
            print(row.format(rung, run['workers'], h['cells'],
                             f"{h['faces']}/{h['welded']}/{h['reduced']}/{h['none']}/{h['invalid']}",
                             f"{h.get('reducedLoss', 0.0):.3g}", h['maxEdges'],
                             f"{1000.0 * h['maxOffPlane']:.4f}", f"{1000.0 * h['maxOutside']:.4f}",
                             f"{1000.0 * h['maxCut']:.4f}", f"{h['maxVolumeOff']:.2g}"))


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


def arguments():
    p = argparse.ArgumentParser(description='The check (see the file header).')
    p.add_argument('--full', action='store_true', help='the gate before a commit')
    p.add_argument('--commit', metavar='REV', help='check REV in the kept worktree build/check/wt')
    p.add_argument('--potato', action='store_true', help='also tools/remote.py test potato-pc at the commit')
    p.add_argument('--pool', type=int, default=16, help='correctness jobs at once (default 16)')
    p.add_argument('--stats', action='store_true', help="each stage's median over the recent runs")
    p.add_argument('--runs', type=int, default=10, help='for --stats: how many recent runs')
    p.add_argument('--fail-stage', metavar='TEXT', help='make every job whose name holds TEXT fail (a test of this)')
    f = p.add_argument_group('the fracture check alone (--fractures)')
    f.add_argument('--fractures', action='store_true', help='lpf_bench --check-fractures on rungs, no builds')
    f.add_argument('--rungs', default='keep,barrage,siege,town')
    f.add_argument('--all', action='store_true', help="every rung of the ladder, S5's script and every --growth case")
    f.add_argument('--growth', metavar='CASES', default='', help="'all', or indices into GROWTH (0-11)")
    f.add_argument('--record', action='store_true', help='also write <out>/<rung>.lpfr')
    f.add_argument('--strict', action='store_true', help='fail on an exactness violation or a reduced hull')
    f.add_argument('--out', metavar='DIR', default=os.path.join(ROOT, 'build', 'fractures'))
    f.add_argument('--workers', default='1,8')
    f.add_argument('--ticks', type=int, default=600)
    f.add_argument('--preset', default=lpftools.default_preset())
    return p.parse_args()


def fracture_arguments(a):
    """--fractures: its rungs and growth cases as lists, the output an absolute path."""
    lpftools.need_binary(a.preset, 'lpf_bench')
    a.out = os.path.abspath(a.out)
    a.rungs = list(RUNGS) if a.all else [r for r in a.rungs.split(',') if r]
    try:
        all_cases = a.all or a.growth == 'all'
        a.growth = range(len(GROWTH)) if all_cases else [int(k) for k in a.growth.split(',') if k]
    except ValueError:
        a.growth = [-1]
    if any(not 0 <= k < len(GROWTH) for k in a.growth):
        sys.exit(f"--growth: 'all' or cases 0 to {len(GROWTH) - 1}")


def main():
    a = arguments()
    if a.stats:
        return stats(a.runs)
    if lpftools.WINDOWS:
        sys.exit('tools/check.py runs on Linux (Windows is tested with tools/remote.py)')
    if a.commit:
        return in_worktree(a)
    if a.pool < 1:
        sys.exit('--pool must be at least 1')
    if a.fractures:
        fracture_arguments(a)

    sha = lpftools.git('rev-parse', '--short', 'HEAD').strip()
    dirty = bool(lpftools.git('status', '--porcelain', '--untracked-files=no').strip())
    commit = sha + ('+' if dirty else '')
    prune_runs()
    run_dir = os.path.join(CHECK_DIR, datetime.datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + sha)
    make_dir(run_dir)
    tier = 'fractures' if a.fractures else 'full' if a.full else 'fast'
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
    if a.fractures:
        fracture_tables(a.out, a.rungs, a.growth, a.workers)
        print(f'check {commit} {tier}: {"FAILED" if bad else "ok"}, {len(jobs)} jobs; {wall:.0f} s')
        return 1 if bad else 0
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
