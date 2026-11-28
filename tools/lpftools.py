"""Shared helpers for the tools in tools/ (stdlib only, Python 3.10 or later; Linux, macOS and Windows).

The repo root, the default preset (gcc-release on Linux, msvc-release on Windows), a preset's binaries (.exe on
Windows), on Windows the MSVC developer environment (vswhere + vcvars64.bat) for the presets that need cl or clang-cl,
and the timing lock: engine timings never come from a loaded machine (timing_lock, timed).
"""
import contextlib
import glob
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WINDOWS = sys.platform == 'win32'
EXE = '.exe' if WINDOWS else ''


def default_preset():
    return 'msvc-release' if WINDOWS else 'gcc-release'


def binary(preset, name):
    """build/<preset>/bin/<name>[.exe], absolute."""
    return os.path.join(ROOT, 'build', preset, 'bin', name + EXE)


def need_binary(preset, name):
    path = binary(preset, name)
    if not os.path.isfile(path):
        sys.exit(f'{os.path.relpath(path, ROOT)} not found: build it first (python3 tools/build.py --preset {preset})')
    return path


def need_ffmpeg():
    if not shutil.which('ffmpeg'):
        sys.exit('ffmpeg is not on PATH')


def _prepend_path(dirs):
    parts = os.environ.get('PATH', '').split(os.pathsep)
    for d in dirs:
        if os.path.isdir(d) and d not in parts:
            parts.insert(0, d)
    os.environ['PATH'] = os.pathsep.join(parts)


def msvc_env():
    """Windows: put a VS 2022 x64 developer environment (vcvars64.bat, found by vswhere) plus CMake, Ninja and LLVM
    into os.environ, so cmake, ninja, cl and clang-cl run from this process. Does nothing elsewhere, or when cl.exe is
    already on PATH."""
    if not WINDOWS:
        return
    programs = os.environ.get('PROGRAMFILES', r'C:\Program Files')  # Windows' variables ignore case
    extra = [os.path.join(programs, 'CMake', 'bin'),
             os.path.join(programs, 'LLVM', 'bin'),
             os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Microsoft', 'WinGet', 'Packages',
                          'Ninja-build.Ninja_Microsoft.Winget.Source_8wekyb3d8bbwe')]
    _prepend_path(extra)
    if shutil.which('cl.exe'):
        return
    vswhere = os.path.join(os.environ.get('PROGRAMFILES(X86)', r'C:\Program Files (x86)'),
                           'Microsoft Visual Studio', 'Installer', 'vswhere.exe')
    if not os.path.isfile(vswhere):
        sys.exit('vswhere.exe not found: install Visual Studio 2022 with the C++ tools')
    vs = subprocess.run([vswhere, '-latest', '-products', '*', '-requires',
                         'Microsoft.VisualStudio.Component.VC.Tools.x86.x64', '-property', 'installationPath'],
                        capture_output=True, text=True).stdout.strip()
    if not vs:
        sys.exit('Visual Studio with the C++ tools not found')
    vcvars = os.path.join(vs, 'VC', 'Auxiliary', 'Build', 'vcvars64.bat')
    # One command line for cmd (Windows passes a string to CreateProcess as it is); vcvars is vswhere's own path
    dump = subprocess.run(f'cmd /d /s /c "call "{vcvars}" >nul 2>&1 && set"', capture_output=True, text=True).stdout
    for line in dump.splitlines():
        key, sep, value = line.partition('=')
        if sep and key:
            os.environ[key] = value
    _prepend_path(extra)  # vcvars rewrites PATH: our tools go back in front


def tool(name):
    """tools/<name>.py as a module (by path: the repository's bench/ directory would otherwise shadow bench.py as a
    namespace package, and some tools' names have hyphens)."""
    import importlib.util
    path = os.path.join(ROOT, 'tools', name + '.py')
    spec = importlib.util.spec_from_file_location('lpf_tool_' + name.replace('-', '_'), path)
    if spec is None or spec.loader is None:
        sys.exit(f'{path} not found')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def git(*args):
    return subprocess.run(['git', *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout


# --- the timing lock -------------------------------------------------------------------------------------------------
# Timing runs (the bench ladder, --replay-fractures --repeat, perf A/Bs, a remote host's ladder) hold a lock exclusive;
# correctness runs (tools/check.py's pool, a remote host's tests) hold it shared. So a timing never shares the machine
# with a check, and a check waits for a timing to end. The lock is the machine's, not the work tree's: worktrees of the
# repository (tools/check.py --commit) use the main tree's build/locks/ ($LPF_LOCK_DIR overrides it).

def main_root():
    """The main work tree of the repository this file is in (ROOT itself unless ROOT is a linked worktree)."""
    dot_git = os.path.join(ROOT, '.git')
    if os.path.isfile(dot_git):  # a linked worktree: 'gitdir: <main>/.git/worktrees/<name>'
        try:
            with open(dot_git) as f:
                line = f.read().strip()
        except OSError:
            return ROOT
        if line.startswith('gitdir:'):
            gitdir = os.path.normpath(os.path.join(ROOT, line[len('gitdir:'):].strip()))
            if os.path.basename(os.path.dirname(gitdir)) == 'worktrees':
                return os.path.dirname(os.path.dirname(os.path.dirname(gitdir)))
    return ROOT


def lock_dir():
    return os.environ.get('LPF_LOCK_DIR') or os.path.join(main_root(), 'build', 'locks')


@contextlib.contextmanager
def timing_lock(exclusive=True, name='timing', quiet=False):
    """Holds build/locks/<name>.lock (flock): exclusive for a timing run, shared for a correctness run. Waits, saying so
    on stderr, while the other kind holds it. name: 'timing' for this machine, 'host-<name>' for a remote host's runs
    (tools/remote.py). On Windows there is no lock (it is a test target; its runs come from the Spark's remote.py)."""
    if WINDOWS:
        yield
        return
    import fcntl
    directory = lock_dir()
    path = os.path.join(directory, f'{name}.lock')
    mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
    try:
        os.makedirs(directory, exist_ok=True)
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    except OSError as e:
        sys.exit(f'cannot open the lock {path}: {e}')
    with os.fdopen(fd, 'r+') as f:
        try:
            fcntl.flock(f, mode | fcntl.LOCK_NB)
        except BlockingIOError:
            if not quiet:
                kind = 'a check' if exclusive else 'a timing run'
                print(f'waiting for {os.path.relpath(path, main_root())}: {kind} holds it', file=sys.stderr,
                      flush=True)
            fcntl.flock(f, mode)
        try:
            yield
        finally:
            fcntl.flock(f, fcntl.LOCK_UN)


def big_cores():
    """This machine's fastest cores by cpuinfo_max_freq (within 10% of the fastest), or None when the machine's cores
    are all alike or it cannot tell (not Linux). On the Spark: the ten Cortex-X925, not the ten A725."""
    freq = {}
    for path in glob.glob('/sys/devices/system/cpu/cpu[0-9]*/cpufreq/cpuinfo_max_freq'):
        m = re.search(r'/cpu(\d+)/', path)
        try:
            with open(path) as f:
                if m:
                    freq[int(m.group(1))] = int(f.read())
        except (OSError, ValueError):
            continue
    if not freq or len(set(freq.values())) == 1:
        return None
    top = max(freq.values())
    return sorted(c for c, v in freq.items() if v >= 0.9 * top)


@contextlib.contextmanager
def timed(name='timing'):
    """A timing run: the lock exclusive, and this process (with the children it starts) pinned to the big cores."""
    with timing_lock(True, name):
        cores = big_cores()
        before = None
        if cores is not None and hasattr(os, 'sched_setaffinity'):
            before = os.sched_getaffinity(0)
            os.sched_setaffinity(0, cores)
        try:
            yield cores
        finally:
            if before is not None:
                os.sched_setaffinity(0, before)


def cores_text(cores):
    """'5-9,15-19' for a sorted list of cores."""
    if not cores:
        return 'unpinned'
    runs, start = [], cores[0]
    for a, b in zip(cores, cores[1:] + [None], strict=True):
        if b != a + 1:
            runs.append(f'{start}-{a}' if a != start else f'{a}')
            start = b
    return ','.join(runs)
