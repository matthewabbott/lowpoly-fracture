#!/usr/bin/env python3
"""Windows x64 builds made here, run on Windows machines over ssh (stdlib only).

Cross-builds lpf_bench.exe, lpf_test.exe and the D3D11 sandbox.exe with clang-cl and lld-link against the MSVC CRT and
Windows SDK that xwin splats (cmake/windows-clangcl-xwin.cmake), from a clean snapshot of a commit (never the working
tree), deploys them to C:\\lpf\\<commit>\\ on a host, runs them there and brings the results back to
build/remote/<host>/<commit>/.

  python3 tools/remote.py setup                      # once: xwin, the CRT and SDK splat, lld-link if missing
  python3 tools/remote.py build [-c REV]             # build/wincross/<commit>/out/ (what a deploy copies)
  python3 tools/remote.py deploy potato-pc [-c REV]  # builds if needed; C:\\lpf\\<commit>\\ on the host
  python3 tools/remote.py test potato-pc [-c REV] [-- suite [test]]   # lpf_test (all suites, then the catalogue)
  python3 tools/remote.py bench potato-pc [-c REV] [--workers 1,2,4] [--repeat 3] [--scenes walls,keep]
  python3 tools/remote.py run potato-pc [-c REV] -- '.\\bin\\lpf_bench.exe --scene keep --workers 4'
  python3 tools/remote.py fetch potato-pc [-c REV] out\\x                # C:\\lpf\\<commit>\\out\\x -> build/remote/...
  python3 tools/remote.py shot potato-pc [-c REV] [--scene town] [--frames 120] [-- sandbox args]
  python3 tools/remote.py info potato-pc             # hardware, driver, Vulkan, power plan, what is running
  python3 tools/remote.py quiet potato-pc [--status | --undo] [--only services,apps,display,wu]   # test-box mode
  python3 tools/remote.py hosts                      # the names below; any user@host works too

Test-box mode (quiet; tools/remote-quiet.ps1, copied to C:\\lpf\\quiet\\ on the host) makes the machine as headless as
a desktop can be for unattended runs and none of it outlives a restart: services stopped without touching their start
types, tray apps ended, the display asleep (class A, runtime only); and two Windows Update settings that keep it from
restarting itself while a user is logged on, their originals saved first and put back by a one-shot task at the next
startup or by --undo (class B). bench and shot say when it is off; bench records it with the OS build.

A host is a name from HOSTS or any ssh destination (user@host). The remote shell is Windows PowerShell 5.1: `run`
takes a PowerShell command, run in the commit's directory. REV defaults to HEAD; every result names its commit.

On one host, a ladder (bench) waits for the test, run and shot started from here and they for it (a lock per host,
build/locks/host-<name>.lock).

Exit codes: 0 ok; the remote program's own code for run/test (lpf_test: 1 on a failure); bench: 2 when worker counts
disagree, 3 when a hash differs from bench/hashes.json (tools/bench.py, which compares here); 10 build failed;
11 ssh, copy or remote setup failed; 12 the toolchain is missing (run setup).
"""
import argparse
import base64
import datetime
import glob
import importlib.util
import io
import json
import os
import shlex
import shutil
import subprocess
import sys
import tarfile
import threading
from typing import Any, NoReturn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLCHAIN = os.path.join(ROOT, 'cmake', 'windows-clangcl-xwin.cmake')
XWIN_DIR = os.environ.get('LPF_XWIN_DIR', os.path.expanduser('~/.cache/xwin/splat'))
WINCROSS = os.path.join(ROOT, 'build', 'wincross')
LOCAL_LLD = os.path.join(WINCROSS, 'llvm', 'usr', 'lib', 'llvm-18', 'bin')  # setup's unprivileged lld (dpkg -x)

# name -> ssh destination and the directory of ours on it. Another machine is one more line.
HOSTS = {
    'potato-pc': {'ssh': 'Matthew@potato-pc', 'root': 'C:\\lpf', 'note': 'low-end benchmark: i5-4670, GTX 780 Ti'},
    # 'laptop': {'ssh': '<user>@desktop-j0pimak', 'root': 'C:\\lpf', 'note': 'i7-10870H, RTX 3060'},  # once ssh is on
}



def die(code, msg) -> NoReturn:
    print(f'remote.py: {msg}', file=sys.stderr, flush=True)
    sys.exit(code)


def say(msg):
    print(msg, flush=True)


# --- commits and the toolchain ---------------------------------------------------------------------------------------

def resolve(rev):
    r = subprocess.run(['git', 'rev-parse', '--verify', f'{rev}^{{commit}}'], cwd=ROOT, capture_output=True, text=True)
    if r.returncode != 0:
        die(2, f'not a commit: {rev}')
    return r.stdout.strip()


def tag(sha):
    return sha[:12]


def llvm_dirs():
    dirs = [d for d in [os.environ.get('LPF_LLVM_BIN', '')] if d]
    dirs += sorted(glob.glob('/usr/lib/llvm-*/bin'), reverse=True)
    dirs.append(LOCAL_LLD)
    return dirs


def find_tool(name):
    path = shutil.which(name)
    if path:
        return path
    for d in llvm_dirs():
        if os.path.exists(os.path.join(d, name)):
            return os.path.join(d, name)
    return None


def need_tool(name):
    path = find_tool(name)
    if path is None:
        die(12, f'{name} not found (python3 tools/remote.py setup)')
    return path


def find_ninja():
    return shutil.which('ninja') or shutil.which('ninja', path=os.path.expanduser('~/.local/bin'))


def toolchain_problems():
    problems = []
    if not os.path.isdir(os.path.join(XWIN_DIR, 'sdk', 'include', 'um')):
        problems.append(f'no xwin splat at {XWIN_DIR}')
    for t in ['lld-link', 'llvm-lib', 'llvm-rc', 'llvm-mt']:
        if not find_tool(t):
            problems.append(f'{t} not found')
    if not (find_tool('clang-cl') or find_tool('clang')):
        problems.append('clang not found')
    if not find_ninja():
        problems.append('ninja not found')
    return problems


def cmd_setup(args):
    """xwin (cargo install), the x86_64 CRT and SDK splatted into ~/.cache/xwin, and lld-link from the Ubuntu package
    unpacked under build/wincross/ when the system has none (no sudo needed)."""
    xwin = shutil.which('xwin') or os.path.expanduser('~/.cargo/bin/xwin')
    if not os.path.exists(xwin):
        cargo = shutil.which('cargo') or os.path.expanduser('~/.cargo/bin/cargo')
        say('installing xwin with cargo')
        if subprocess.run([cargo, 'install', 'xwin', '--locked']).returncode != 0:
            die(12, 'cargo install xwin failed')
    if not os.path.isdir(os.path.join(XWIN_DIR, 'sdk')):
        say(f"splatting the MSVC CRT and Windows SDK (x86_64) into {XWIN_DIR}: accepts Microsoft's license")
        cache = os.path.join(os.path.dirname(XWIN_DIR), 'cache')
        r = subprocess.run([xwin, '--accept-license', '--arch', 'x86_64', '--cache-dir', cache, 'splat', '--output',
                            XWIN_DIR])
        if r.returncode != 0:
            die(12, 'xwin splat failed')
    if not find_tool('lld-link'):
        debs = os.path.join(WINCROSS, 'debs')
        os.makedirs(debs, exist_ok=True)
        say('lld-link missing: unpacking the lld-18 package into build/wincross/llvm (apt-get download, dpkg -x)')
        if subprocess.run(['apt-get', 'download', 'lld-18', 'liblld-18'], cwd=debs).returncode != 0:
            die(12, 'apt-get download lld-18 failed: install lld-18, or put lld-link on PATH or in LPF_LLVM_BIN')
        for deb in glob.glob(os.path.join(debs, '*.deb')):
            subprocess.run(['dpkg', '-x', deb, os.path.join(WINCROSS, 'llvm')], check=True)
    problems = toolchain_problems()
    if problems:
        die(12, 'toolchain incomplete: ' + '; '.join(problems))
    say(f'toolchain ready: xwin {XWIN_DIR}, lld-link {find_tool("lld-link")}, ninja {find_ninja()}')


def versions():
    crt = sorted(glob.glob(os.path.join(os.path.dirname(XWIN_DIR), 'cache', 'dl', 'Microsoft.VC.*.CRT.Headers*')))
    sdk = sorted(glob.glob(os.path.join(XWIN_DIR, 'sdk', 'include', '10.*')))
    clang = subprocess.run([find_tool('clang-cl') or need_tool('clang'), '--version'], capture_output=True,
                           text=True).stdout.splitlines()
    return {
        'compiler': clang[0] if clang else '?',
        'crt': os.path.basename(crt[-1]).split('.CRT')[0].replace('Microsoft.VC.', 'MSVC ') if crt else '?',
        'sdk': os.path.basename(sdk[-1]) if sdk else '?',
    }


# --- build -----------------------------------------------------------------------------------------------------------

def build(sha, sandbox=True, werror=True, fresh=False):
    """build/wincross/<commit>/: src/ (git archive of the commit), build/ (cmake + ninja), out/ (what deploys)."""
    problems = toolchain_problems()
    if problems:
        die(12, 'toolchain incomplete (python3 tools/remote.py setup): ' + '; '.join(problems))
    base = os.path.join(WINCROSS, tag(sha))
    src, bld, out = (os.path.join(base, d) for d in ('src', 'build', 'out'))
    if fresh and os.path.isdir(base):
        shutil.rmtree(base)
    if not os.path.exists(os.path.join(src, '.lpf-snapshot')):
        if os.path.isdir(src):
            shutil.rmtree(src)
        os.makedirs(src)
        # git archive piped into tar, no shell between them
        arch = subprocess.Popen(['git', 'archive', '--format=tar', sha], cwd=ROOT, stdout=subprocess.PIPE)
        untar = subprocess.run(['tar', '-x', '-C', src], stdin=arch.stdout, capture_output=True, text=True)
        if arch.stdout is not None:
            arch.stdout.close()
        if arch.wait() != 0 or untar.returncode != 0:
            die(10, f'git archive {sha} | tar -x failed: {untar.stderr.strip()}')
        with open(os.path.join(src, '.lpf-snapshot'), 'w') as f:
            f.write(sha + '\n')
    lld = need_tool('lld-link')
    log = os.path.join(base, 'build.log')
    configure = ['cmake', '-S', src, '-B', bld, '-G', 'Ninja', f'-DCMAKE_MAKE_PROGRAM={find_ninja()}',
                 f'-DCMAKE_TOOLCHAIN_FILE={TOOLCHAIN}', f'-DLPF_XWIN_DIR={XWIN_DIR}',
                 f'-DLPF_LLVM_BIN={os.path.dirname(lld)}', '-DCMAKE_BUILD_TYPE=Release', '-DLPF_TEST_ROOT=.',
                 f'-DLPF_SANDBOX={"ON" if sandbox else "OFF"}',
                 f'-DLPF_WARNINGS_AS_ERRORS={"ON" if werror else "OFF"}']
    with open(log, 'w') as f:
        for step in [configure, ['cmake', '--build', bld, '--parallel', str(os.cpu_count() or 4)]]:
            f.write('$ ' + shlex.join(step) + '\n')
            f.flush()
            r = subprocess.run(step, stdout=f, stderr=subprocess.STDOUT)
            if r.returncode != 0:
                f.close()
                with open(log) as g:
                    tail = g.read().splitlines()[-40:]
                print('\n'.join(tail), file=sys.stderr)
                die(10, f'build of {tag(sha)} failed (full log: {os.path.relpath(log, ROOT)})')
    # out/: the binaries and what they read at run time
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(os.path.join(out, 'bin'))
    exes = ['lpf_bench', 'lpf_test'] + (['sandbox'] if sandbox else [])
    for exe in exes:
        path = os.path.join(bld, 'bin', exe + '.exe')
        if not os.path.exists(path):
            die(10, f'{exe}.exe was not built')
        shutil.copy2(path, os.path.join(out, 'bin'))
    shutil.copytree(os.path.join(src, 'scripts'), os.path.join(out, 'scripts'))
    # the catalogue for lpf_test --check-catalogue; the ladder's results are compared here, by tools/bench.py
    os.makedirs(os.path.join(out, 'docs'))
    shutil.copy2(os.path.join(src, 'docs', 'catalogue.md'), os.path.join(out, 'docs', 'catalogue.md'))
    info = {'commit': sha, 'subject': subprocess.run(['git', 'log', '-1', '--format=%s', sha], cwd=ROOT,
                                                     capture_output=True, text=True).stdout.strip(),
            'built': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
            'target': 'x86_64-pc-windows-msvc, static CRT, Release (/O2 /Ob2), /clang:-ffp-contract=off',
            **versions(), 'binaries': [e + '.exe' for e in exes]}
    with open(os.path.join(out, 'BUILD.json'), 'w') as f:
        json.dump(info, f, indent=1)
    return out


def cmd_build(args):
    sha = resolve(args.commit)
    out = build(sha, sandbox=not args.no_sandbox, werror=not args.no_werror, fresh=args.fresh)
    say(f'built {tag(sha)}: {os.path.relpath(out, ROOT)}')


# --- ssh -------------------------------------------------------------------------------------------------------------

def host_of(name):
    if name in HOSTS:
        return name, HOSTS[name]
    if '@' in name:
        short = name.split('@', 1)[1]
        return short, {'ssh': name, 'root': 'C:\\lpf'}
    die(2, f'unknown host {name}: one of {", ".join(HOSTS)}, or user@host')


SSH = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10', '-o', 'ServerAliveInterval=30']


def ps(host, script, capture=False, check=True, timeout=None, kill_on_timeout=False):
    """Run a PowerShell script on the host (Windows PowerShell 5.1 via ssh), encoded so no quoting survives the trip.
    Errors come back as plain text on stderr and the script's exit code as ours. kill_on_timeout: when the timeout
    passes, our programs still running on the host are ended before we give up (kill_ours)."""
    body = ("$ProgressPreference = 'SilentlyContinue'\n"
            f"try {{\n{script}\n}} catch {{ [Console]::Error.WriteLine(($_ | Out-String)); exit 1 }}\n"
            "exit $LASTEXITCODE")
    enc = base64.b64encode(body.encode('utf-16-le')).decode()
    cmd = SSH + [host['ssh'], f'powershell -NoProfile -NonInteractive -EncodedCommand {enc}; exit $LASTEXITCODE']
    try:
        r = subprocess.run(cmd, capture_output=capture, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        if kill_on_timeout:
            kill_ours(host)
        die(11, f'{host["ssh"]}: timed out after {timeout} s')
    if r.returncode == 255:
        die(11, f'ssh to {host["ssh"]} failed' + (f': {r.stderr.strip()}' if capture else ''))
    if check and r.returncode != 0:
        if capture:
            sys.stderr.write(r.stderr)
        die(11, f'remote command failed on {host["ssh"]} (exit {r.returncode})')
    return r


def kill_ours(host):
    """Ends lpf_bench, lpf_test and sandbox processes started from our directory on the host (a run that timed out:
    closing ssh does not always end what it started) and the shot's task, if one is left."""
    ours = psq(host['root'] + '\\*')
    r = ps(host, "$ours = @(Get-Process lpf_bench, lpf_test, sandbox -ErrorAction SilentlyContinue | "
                 f"Where-Object {{ $_.Path -like {ours} }})\n"
                 "$ours | ForEach-Object { \"$($_.Name) $($_.Id)\" }\n"
                 "$ours | Stop-Process -Force -ErrorAction SilentlyContinue\n"
                 "schtasks /Query /TN lpf-shot 2>$null | Out-Null\n"
                 "if ($LASTEXITCODE -eq 0) { schtasks /End /TN lpf-shot | Out-Null; schtasks /Delete /F /TN lpf-shot | Out-Null; 'task lpf-shot' }\n"
                 "exit 0", capture=True, check=False, timeout=60)
    if r.stdout.strip():
        say(f'ended on {host["ssh"]}: ' + ', '.join(r.stdout.split('\n')).strip(', '))


def psq(s):
    """A PowerShell single-quoted literal."""
    return "'" + s.replace("'", "''") + "'"


def remote_dir(host, sha):
    return host['root'] + '\\' + tag(sha)


def scp(src, dst):
    r = subprocess.run(['scp', '-q', '-r', '-o', 'BatchMode=yes', src, dst], capture_output=True, text=True)
    if r.returncode != 0:
        die(11, f'scp {src} {dst} failed: {r.stderr.strip()}')


def to_scp(host, path):
    return host['ssh'] + ':' + path.replace('\\', '/')


def deploy(name, sha, args):
    short, host = host_of(name)
    out = os.path.join(WINCROSS, tag(sha), 'out')
    if not os.path.exists(os.path.join(out, 'BUILD.json')) or getattr(args, 'rebuild', False):
        build(sha, sandbox=not getattr(args, 'no_sandbox', False))
    with open(os.path.join(out, 'BUILD.json')) as f:
        built = json.load(f)
    rdir = remote_dir(host, sha)
    # A commit's directory holds only that commit: refuse one that names another
    r = ps(host, f"$p = Join-Path {psq(rdir)} 'BUILD.json'\n"
                 f"if (Test-Path $p) {{ Get-Content -Raw $p }}", capture=True)
    if r.stdout.strip():
        try:
            there = json.loads(r.stdout)
        except json.JSONDecodeError:
            die(11, f'{rdir}\\BUILD.json on {short} is unreadable: clear that directory by hand')
        if there.get('commit') != sha:
            die(11, f'{rdir} on {short} holds commit {there.get("commit")}, not {sha}: not overwriting it')
        if there == built:
            return short, host, rdir
    tarpath = os.path.join(WINCROSS, tag(sha), 'deploy.tar')
    with tarfile.open(tarpath, 'w') as t:
        for entry in sorted(os.listdir(out)):
            t.add(os.path.join(out, entry), arcname=entry)
    ps(host, f"New-Item -ItemType Directory -Force {psq(rdir)} | Out-Null")
    scp(tarpath, to_scp(host, rdir + '\\deploy.tar'))
    ps(host, f"Set-Location {psq(rdir)}\n"
             "tar -xf deploy.tar\nif ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }\nRemove-Item deploy.tar")
    say(f'deployed {tag(sha)} to {short}:{rdir}')
    return short, host, rdir


def cmd_deploy(args):
    deploy(args.host, resolve(args.commit), args)


def local_results(short, sha):
    path = os.path.join(ROOT, 'build', 'remote', short, tag(sha))
    os.makedirs(path, exist_ok=True)
    return path


def fetch(short, host, sha, rel):
    """C:\\lpf\\<commit>\\<rel> (a file or directory) into build/remote/<host>/<commit>/<rel>."""
    rel = rel.replace('/', '\\').strip('\\')
    dst = os.path.join(local_results(short, sha), *rel.split('\\'))
    if os.path.isdir(dst):
        shutil.rmtree(dst)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    scp(to_scp(host, remote_dir(host, sha) + '\\' + rel), dst)
    return dst


def cmd_fetch(args):
    sha = resolve(args.commit)
    short, host = host_of(args.host)
    for rel in args.paths:
        say(os.path.relpath(fetch(short, host, sha, rel), ROOT))


def run_logged(host, rdir, command, logpath, timeout=None):
    """Run a PowerShell command in the commit's directory; its output streams here and into logpath. After timeout
    seconds the run is cut off, our programs on the host are ended (kill_ours) and the exit code is 124."""
    body = ("$ProgressPreference = 'SilentlyContinue'\n"
            f"Set-Location {psq(rdir)}\n"
            # objects formatted as text before the exit, which would otherwise drop them
            f"& {{\n{command}\n}} | Out-String -Stream -Width 240\nexit $LASTEXITCODE")
    enc = base64.b64encode(body.encode('utf-16-le')).decode()
    cmd = SSH + [host['ssh'], f'powershell -NoProfile -NonInteractive -EncodedCommand {enc}; exit $LASTEXITCODE']
    with open(logpath, 'w') as log:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        assert p.stdout is not None
        cut = threading.Event()

        def cut_off():
            cut.set()
            p.kill()
        timer = threading.Timer(timeout, cut_off) if timeout else None
        if timer:
            timer.start()
        try:
            for raw in p.stdout:
                line = raw.decode('utf-8', 'replace').replace('\r', '')
                sys.stdout.write(line)
                log.write(line)
            code = p.wait()
        finally:
            if timer:
                timer.cancel()
        if cut.is_set():
            msg = f'timed out after {timeout} s: cut off'
            log.write(msg + '\n')
            say(msg)
            kill_ours(host)
            return 124
    if code == 255:
        die(11, f'ssh to {host["ssh"]} failed')
    return code


def cmd_run(args):
    sha = resolve(args.commit)
    short, host, rdir = deploy(args.host, sha, args)
    command = ' '.join(args.command)
    log = os.path.join(local_results(short, sha), 'run.log')
    code = run_logged(host, rdir, command, log, timeout=args.timeout)
    say(f'[{short} {tag(sha)}] exit {code}; log {os.path.relpath(log, ROOT)}')
    sys.exit(code)


# --- test and bench --------------------------------------------------------------------------------------------------

def cmd_test(args):
    sha = resolve(args.commit)
    short, host, rdir = deploy(args.host, sha, args)
    res = local_results(short, sha)
    extra = ' '.join(args.args)
    log = os.path.join(res, 'test.log')
    code = run_logged(host, rdir, f'.\\bin\\lpf_test.exe {extra}', log, timeout=args.timeout)
    if not args.args:
        code2 = run_logged(host, rdir, '.\\bin\\lpf_test.exe --check-catalogue docs/catalogue.md',
                           os.path.join(res, 'catalogue.log'), timeout=args.timeout)
        code = code or code2
    say(f'[{short} {tag(sha)}] lpf_test {extra or "(all suites, then the catalogue)"}: '
        f'{"passed" if code == 0 else f"FAILED, exit {code}"}; log {os.path.relpath(log, ROOT)}')
    sys.exit(code)


HOST_PS = r"""
$cpu = Get-CimInstance Win32_Processor
$top = Get-Process | Sort-Object CPU -Descending | Select-Object -First 8 Name, Id, @{n='cpuS';e={[math]::Round($_.CPU,1)}}, @{n='wsMB';e={[math]::Round($_.WorkingSet64/1MB)}}
$plan = (powercfg /getactivescheme) -join ' '
$s1 = Get-CimInstance Win32_PerfFormattedData_PerfOS_Processor -Filter "Name='_Total'"
$v = Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows NT\CurrentVersion'
$boot = (Get-CimInstance Win32_OperatingSystem).LastBootUpTime.ToUniversalTime().ToString('s')
$q = 'C:\lpf\quiet\runtime.json'
$quiet = 'off'
if (Test-Path $q) {
  $rt = Get-Content -Raw $q | ConvertFrom-Json
  if ($rt.boot -eq $boot) { $quiet = if ($rt.items -eq 'all') { 'on' } else { "partial ($($rt.items))" } }
}
# Windows' own background work that can share the machine with a run: servicing, scans, telemetry, indexing
$bg = @(Get-Process TiWorker, TrustedInstaller, MpCmdRun, CompatTelRunner, MoUsoCoreWorker, SearchProtocolHost, defrag, WerFault, MusNotification -ErrorAction SilentlyContinue | ForEach-Object { $_.Name } | Sort-Object -Unique)
[ordered]@{ loadPercent = $s1.PercentProcessorTime; powerPlan = $plan.Trim(); topByCpuTime = $top
  os = "$($v.ProductName) $($v.DisplayVersion) (build $($v.CurrentBuild).$($v.UBR))"; quiet = $quiet
  rebootPending = (Test-Path 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\WindowsUpdate\Auto Update\RebootRequired')
  background = $bg } | ConvertTo-Json -Depth 3 -Compress
"""


def not_busy(host):
    """Refuses while one of ours runs on the host: a ladder's timings and a screenshot must not share the machine."""
    r = ps(host, "(Get-Process lpf_bench, lpf_test, sandbox -ErrorAction SilentlyContinue | "
                 "ForEach-Object { $_.Name }) -join ' '", capture=True)
    if r.stdout.strip():
        die(11, f'{host["ssh"]} is running {r.stdout.strip()} already: wait for it (ladder timings and screenshots '
                'never share the machine)')


def host_state(host):
    """CPU load now (percent), the processes by CPU time, the OS build, whether test-box mode is on (remote.py quiet),
    a Windows Update restart pending, and Windows' own background work running now."""
    out = ps(host, HOST_PS, capture=True).stdout
    try:
        state = json.loads(out)
    except json.JSONDecodeError:
        die(11, f'unreadable host state from {host["ssh"]}: {out.strip()[:400]}')
    say(f'host: {state["os"]}; load {state.get("loadPercent") or 0}%; power plan: {state["powerPlan"]}'
        + (f'; running: {" ".join(state["background"])}' if state.get('background') else '')
        + ('; a Windows Update restart is pending' if state.get('rebootPending') else ''))
    if state.get('quiet') != 'on':
        say(f'quiet mode is {state.get("quiet", "off").upper()} on {host["ssh"]} (python3 tools/remote.py quiet HOST): '
            'timings taken in and out of it are not comparable')
    return state


REASSERT_PS = r"""
$q = 'C:\lpf\quiet\runtime.json'
if (-not (Test-Path $q) -or -not (Test-Path 'C:\lpf\quiet\quiet.ps1')) { exit 0 }
$boot = (Get-CimInstance Win32_OperatingSystem).LastBootUpTime.ToUniversalTime().ToString('s')
$rt = Get-Content -Raw $q | ConvertFrom-Json
if ($rt.boot -ne $boot -or $rt.items -ne 'all') { exit 0 }
$back = @($rt.services | Where-Object { $_ -and (Get-Service $_ -ErrorAction SilentlyContinue).Status -eq 'Running' })
if ($back.Count -eq 0) { exit 0 }
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass -Force
& 'C:\lpf\quiet\quiet.ps1' -Mode apply -Items services | Out-Null
"quiet mode: stopped again what had come back: $($back -join ', ')"
"""


def quiet_reassert(host):
    """In quiet mode, a service it stopped that Windows started again (on a trigger, or another program asking for it)
    is stopped again before a run."""
    r = ps(host, REASSERT_PS, capture=True, check=False, timeout=120)
    if r.stdout.strip():
        say(r.stdout.strip())


def quiet_check(host, limit):
    """host_state, refused when the CPU is busier than limit (percent) or one of ours runs there."""
    not_busy(host)
    quiet_reassert(host)
    state = host_state(host)
    load = state.get('loadPercent') or 0
    if load > limit:
        top = ', '.join(f'{p["Name"]} {p["cpuS"]}s' for p in state['topByCpuTime'][:5])
        die(11, f'the host is busy ({load}% CPU > {limit}%; by CPU time: {top}): --max-load to override')
    return state


def bench_module():
    """tools/bench.py (the ladder, bench/hashes.json, bench/timings/<machine>.json) as a module."""
    # By path: the repository's bench/ directory would otherwise shadow it as a namespace package
    path = os.path.join(ROOT, 'tools', 'bench.py')
    sys.path.insert(0, os.path.dirname(path))  # for its own import of lpftools
    spec = importlib.util.spec_from_file_location('lpf_bench_tool', path)
    if spec is None or spec.loader is None or not os.path.exists(path):
        die(12, 'tools/bench.py is needed for the ladder')
    module: Any = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def cmd_bench(args):
    """The ladder of tools/bench.py on the host: every rung run --repeat times one after another, the --json files
    fetched, then bench.py's own comparison (hashes against bench/hashes.json, timings against
    bench/timings/<host>.json), and with --update this host's timings recorded."""
    bench = bench_module()
    sha = resolve(args.commit)
    short, host, rdir = deploy(args.host, sha, args)
    res = local_results(short, sha)
    scenes = args.scenes.split(',') if args.scenes else bench.SCENES
    state = quiet_check(host, args.max_load)
    label = args.label
    ps(host, f"Set-Location {psq(rdir)}\nRemove-Item -Recurse -Force -ErrorAction SilentlyContinue out\\{label}\n"
             f"New-Item -ItemType Directory -Force out\\{label} | Out-Null")
    for rung, bargs in bench.commands(scenes, args.workers, args.ticks, args.period):
        for k in range(args.repeat):
            say(f'[{short}] {rung} run {k + 1}/{args.repeat}')
            out = f'out\\{label}\\{rung}.{k}'
            cmd = f'.\\bin\\lpf_bench.exe {" ".join(bargs)} --json {out}.json > {out}.txt'
            code = ps(host, f'Set-Location {psq(rdir)}\n{cmd}\nexit $LASTEXITCODE', check=False,
                      timeout=args.timeout, kill_on_timeout=True).returncode
            if code == 2:
                fetch(short, host, sha, f'out\\{label}')
                die(2, f'NONDETERMINISTIC: {rung} differs across worker counts ({args.workers}) on {short}')
            if code != 0:
                fetch(short, host, sha, f'out\\{label}')
                die(1, f'lpf_bench failed on {rung} (exit {code}) on {short}; output in {out}.txt')
    raw = fetch(short, host, sha, f'out\\{label}')
    shutil.copy2(os.path.join(WINCROSS, tag(sha), 'out', 'BUILD.json'), os.path.join(res, 'BUILD.json'))
    with open(os.path.join(res, f'{label}-host.json'), 'w') as f:
        json.dump(state, f, indent=1)
    current = bench.load_results(raw, scenes)
    setup = {'os': state.get('os'), 'quiet': state.get('quiet', 'off')}
    buf = io.StringIO()
    stdout, sys.stdout = sys.stdout, buf
    try:
        code = bench.compare(current, short, args.ticks, args.period, args.strict_solver, args.accept_hashes,
                             host=setup)
        if args.update and code == 0:
            bench.update(current, short, args.ticks, args.period, args.repeat, cpu=state.get('cpu'), commit=sha,
                         host=setup)
    finally:
        sys.stdout = stdout
    table = (f'{short}, commit {tag(sha)} (cross clang-cl), best of {args.repeat}; {setup["os"]}, quiet mode '
             f'{setup["quiet"]}\n' + buf.getvalue())
    with open(os.path.join(res, f'{label}.txt'), 'w') as f:
        f.write(table)
    say(table.rstrip())
    say(f'results: {os.path.relpath(res, ROOT)}/{label}.txt, raw --json runs in {os.path.relpath(raw, ROOT)}')
    sys.exit(code)


# --- the sandbox, and what the machine is ----------------------------------------------------------------------------

TASK_PS = r"""
$user = (Get-CimInstance Win32_ComputerSystem).UserName
if (-not $user) { [Console]::Error.WriteLine('nobody is logged on to the desktop: a task in the interactive session needs a logged-on user (auto-logon)'); exit 20 }
$name = 'lpf-shot'
$bat = Join-Path (Get-Location) 'out\shot\run.cmd'
Set-Content -Encoding ASCII $bat ("@cd /d `"" + (Get-Location) + "`"`r`n" + __CMD__ + " > out\shot\sandbox.txt 2>&1`r`necho %ERRORLEVEL% > out\shot\exit.txt")
schtasks /Create /F /TN $name /TR $bat /SC ONCE /ST 23:59 /RL LIMITED /IT /RU $user | Out-Null
if ($LASTEXITCODE -ne 0) { exit 21 }
schtasks /Run /TN $name | Out-Null
$t = 0
while (-not (Test-Path out\shot\exit.txt) -and $t -lt __TIMEOUT__) { Start-Sleep 1; $t++ }
if (-not (Test-Path out\shot\exit.txt)) {
  # cut off: the task ended and the sandbox it started with it, so nothing is left running in the user's session
  schtasks /End /TN $name | Out-Null
  $here = (Get-Location).Path + '\*'
  Get-Process sandbox -ErrorAction SilentlyContinue | Where-Object { $_.Path -like $here } | Stop-Process -Force -ErrorAction SilentlyContinue
  schtasks /Delete /F /TN $name | Out-Null
  [Console]::Error.WriteLine("the sandbox did not finish in __TIMEOUT__ s: ended"); exit 22
}
schtasks /Delete /F /TN $name | Out-Null
Get-Content out\shot\sandbox.txt
exit [int](Get-Content out\shot\exit.txt)
"""


def cmd_shot(args):
    """sandbox.exe --frames N --screenshot out\\shot\\shot.png --hide-ui on the host, always through a one-shot
    scheduled task in the logged-on user's session (/IT): the real desktop and GPU. Started straight from the ssh
    session (no desktop) it dies with an access violation. Needs someone logged on (auto-logon on an unattended box)."""
    sha = resolve(args.commit)
    short, host, rdir = deploy(args.host, sha, args)
    not_busy(host)
    quiet_reassert(host)
    host_state(host)
    extra = ' '.join(args.args)
    sandbox = (f'bin\\sandbox.exe --scene {args.scene} --frames {args.frames} --screenshot out\\shot\\shot.png '
               f'--hide-ui {extra}')
    ps(host, f"Set-Location {psq(rdir)}\nRemove-Item -Recurse -Force -ErrorAction SilentlyContinue out\\shot\n"
             "New-Item -ItemType Directory -Force out\\shot | Out-Null")
    log = os.path.join(local_results(short, sha), 'shot.log')
    script = TASK_PS.replace('__CMD__', psq(sandbox)).replace('__TIMEOUT__', str(args.timeout))
    code = run_logged(host, rdir, script, log, timeout=args.timeout + 120)
    try:
        png = fetch(short, host, sha, 'out\\shot')
    except SystemExit:
        png = None
    shot = os.path.join(png, 'shot.png') if png else None
    if code == 0 and shot and os.path.exists(shot):
        say(f'[{short} {tag(sha)}] screenshot: {os.path.relpath(shot, ROOT)}')
        sys.exit(0)
    die(code or 1, f'no screenshot (exit {code}); log {os.path.relpath(log, ROOT)}')


INFO_PS = r"""
Add-Type -Namespace Lpf -Name K32 -MemberDefinition '[DllImport("kernel32.dll")] public static extern bool IsProcessorFeaturePresent(uint f);'
$os = Get-CimInstance Win32_OperatingSystem
$cpu = Get-CimInstance Win32_Processor
$cs = Get-CimInstance Win32_ComputerSystem
$gpus = @(Get-CimInstance Win32_VideoController | ForEach-Object { [ordered]@{ name = $_.Name; driver = $_.DriverVersion; date = "$($_.DriverDate)"; ramMB = [math]::Round($_.AdapterRAM / 1MB) } })
$icd = @()
foreach ($k in 'HKLM:\SOFTWARE\Khronos\Vulkan\Drivers', 'HKLM:\SOFTWARE\WOW6432Node\Khronos\Vulkan\Drivers') {
  if (Test-Path $k) { $icd += (Get-Item $k).Property }
}
Get-ChildItem 'HKLM:\SYSTEM\CurrentControlSet\Control\Class\{4d36e968-e325-11ce-bfc1-08002be10318}' -ErrorAction SilentlyContinue | ForEach-Object {
  $p = Get-ItemProperty $_.PSPath -ErrorAction SilentlyContinue
  if ($p.VulkanDriverName) { $icd += $p.VulkanDriverName }
}
$dx = Join-Path $env:TEMP 'lpf-dxdiag.txt'
Remove-Item -ErrorAction SilentlyContinue $dx
Start-Process -Wait -FilePath dxdiag.exe -ArgumentList '/whql:off', '/t', $dx
$levels = @()
if (Test-Path $dx) { $levels = @(Select-String -Path $dx -Pattern 'Card name|Feature Levels|Driver Model|DirectX Version' | ForEach-Object { $_.Line.Trim() }) }
$f = [ordered]@{}
foreach ($p in @(@('sse3', 13), @('avx', 39), @('avx2', 40), @('avx512f', 41))) { $f[$p[0]] = [Lpf.K32]::IsProcessorFeaturePresent($p[1]) }
[ordered]@{
  os = "$($os.Caption) $($os.Version)"; cpu = $cpu.Name.Trim(); cores = $cpu.NumberOfCores; threads = $cpu.NumberOfLogicalProcessors
  maxMHz = $cpu.MaxClockSpeed; cpuFeatures = $f; ramGB = [math]::Round($cs.TotalPhysicalMemory / 1GB, 1); gpus = $gpus
  vulkanLoader = (Test-Path "$env:SystemRoot\System32\vulkan-1.dll"); vulkanICDs = $icd; dxdiag = $levels
  powerPlan = ((powercfg /getactivescheme) -join ' ').Trim(); loggedOnUser = $cs.UserName
} | ConvertTo-Json -Depth 4
"""


def cmd_info(args):
    short, host = host_of(args.host)
    r = ps(host, INFO_PS, capture=True, timeout=180)
    info = json.loads(r.stdout)
    path = os.path.join(ROOT, 'build', 'remote', short, 'info.json')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(info, f, indent=1)
    say(json.dumps(info, indent=1))
    say(f'saved {os.path.relpath(path, ROOT)}')


QUIET_SCRIPT = os.path.join(ROOT, 'tools', 'remote-quiet.ps1')


def cmd_quiet(args):
    """Test-box mode on the host (tools/remote-quiet.ps1 says item by item what it does): apply (idempotent),
    --status, --undo. Nothing it does outlives a restart."""
    short, host = host_of(args.host)
    qdir = host['root'] + '\\quiet'
    ps(host, f"New-Item -ItemType Directory -Force {psq(qdir)} | Out-Null")
    scp(QUIET_SCRIPT, to_scp(host, qdir + '\\quiet.ps1'))
    mode = 'undo' if args.undo else 'status' if args.status else 'apply'
    if mode == 'apply' and set((args.only or 'services,display,wu').split(',')) - {'wu'}:
        not_busy(host)  # stopping services or putting the display to sleep never happens under a run; wu alone may
    items = f' -Items {psq(args.only)}' if args.only else ''
    script = psq(qdir + '\\quiet.ps1')
    # The host's execution policy refuses script files: this one process runs with Bypass (nothing persisted)
    r = ps(host, "Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass -Force\n"
                 f"& {script} -Mode {mode}{items}{' -Json' if args.json else ''}", capture=True, timeout=180)
    say(r.stdout.rstrip())
    if mode == 'apply':
        say(f'{short} is in test-box mode until it restarts or: python3 tools/remote.py quiet {args.host} --undo')


def cmd_hosts(args):
    for name, h in HOSTS.items():
        say(f'{name:12} {h["ssh"]:28} {h["root"]:10} {h.get("note", "")}')


def main():
    doc = __doc__ or ''
    ap = argparse.ArgumentParser(description=doc.split('\n\n')[0], epilog=doc.split('\n\n', 1)[-1],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)

    def with_commit(p, host=True):
        if host:
            p.add_argument('host', help='a name from HOSTS (remote.py hosts) or user@host')
        p.add_argument('-c', '--commit', default='HEAD', help='the commit to build (default HEAD)')
        p.add_argument('--rebuild', action='store_true', help='build again even if build/wincross/<commit>/out exists')
        p.add_argument('--no-sandbox', action='store_true', help='skip sandbox.exe')
        return p

    sub.add_parser('setup', help='xwin, the CRT/SDK splat, lld-link').set_defaults(fn=cmd_setup)
    p = with_commit(sub.add_parser('build', help='cross-build a commit'), host=False)
    p.add_argument('--no-werror', action='store_true')
    p.add_argument('--fresh', action='store_true', help='remove build/wincross/<commit> first')
    p.set_defaults(fn=cmd_build)
    with_commit(sub.add_parser('deploy', help='copy a build to the host')).set_defaults(fn=cmd_deploy)
    p = with_commit(sub.add_parser('run', help='a PowerShell command (after --) in the commit\'s directory on the host'))
    p.add_argument('--timeout', type=int, help='seconds before the run is cut off and its programs ended')
    p.set_defaults(fn=cmd_run)
    p = with_commit(sub.add_parser('fetch', help='copy paths of the commit\'s directory back'))
    p.add_argument('paths', nargs='+')
    p.set_defaults(fn=cmd_fetch)
    p = with_commit(sub.add_parser('test', help='lpf_test on the host; its arguments after --, none: every suite'))
    p.add_argument('--timeout', type=int, default=1200, help='seconds per lpf_test run before it is ended')
    p.set_defaults(fn=cmd_test)
    p = with_commit(sub.add_parser('bench', help='the bench ladder on the host, hashes against the baseline'))
    p.add_argument('--scenes', help='comma-separated rungs (default: tools/bench.py\'s twelve)')
    p.add_argument('--workers', default='1,2,4')
    p.add_argument('--repeat', type=int, default=3)
    p.add_argument('--ticks', type=int, default=600)
    p.add_argument('--period', type=int, default=12)
    p.add_argument('--label', default='bench', help='results under out\\<label> and build/remote/.../<label>.txt')
    p.add_argument('--max-load', type=float, default=25, help='refuse when the host is busier (percent CPU)')
    p.add_argument('--update', action='store_true', help='record the timings as bench/timings/<host>.json')
    p.add_argument('--accept-hashes', action='store_true')
    p.add_argument('--strict-solver', action='store_true', help='also exit 3 when a stress solver hash changed')
    p.add_argument('--timeout', type=int, default=900, help='seconds per lpf_bench run before it is ended')
    p.set_defaults(fn=cmd_bench)
    p = with_commit(sub.add_parser('shot', help='a sandbox screenshot taken on the host'))
    p.add_argument('--scene', default='town')
    p.add_argument('--frames', type=int, default=120)
    p.add_argument('--timeout', type=int, default=120)
    p.set_defaults(fn=cmd_shot)
    p = sub.add_parser('quiet', help='test-box mode on the host until it restarts (apply; --status; --undo)')
    p.add_argument('host')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--status', action='store_true', help='what is on, item by item')
    g.add_argument('--undo', action='store_true', help='put everything back now')
    p.add_argument('--only', help='apply or undo only these items: services,apps,display (class A), wu (class B)')
    p.add_argument('--json', action='store_true', help='the status as JSON')
    p.set_defaults(fn=cmd_quiet)
    p = sub.add_parser('info', help='hardware facts of the host')
    p.add_argument('host')
    p.set_defaults(fn=cmd_info)
    sub.add_parser('hosts', help='known hosts').set_defaults(fn=cmd_hosts)
    # Everything after -- goes to the far side untouched: run's command, lpf_test's or the sandbox's arguments
    argv = sys.argv[1:]
    rest = argv[argv.index('--') + 1:] if '--' in argv else []
    args = ap.parse_args(argv[:argv.index('--')] if '--' in argv else argv)
    args.command = args.args = rest
    if args.cmd == 'run' and not rest:
        die(2, 'run wants a command after --')
    # A host's runs from here wait for each other by kind (lpftools.timing_lock, per host): its ladder holds the lock
    # exclusive, a test, run or screenshot shared, so a potato test never lands inside a potato ladder
    kind = {'bench': True, 'test': False, 'run': False, 'shot': False}.get(args.cmd)
    try:
        if kind is None:
            args.fn(args)
        else:
            with lpftools.timing_lock(kind, 'host-' + host_of(args.host)[0]):
                args.fn(args)
    except (OSError, subprocess.SubprocessError, json.JSONDecodeError, tarfile.TarError) as e:
        die(11, f'{type(e).__name__}: {e}')


if __name__ == '__main__':
    main()
