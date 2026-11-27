"""Shared helpers for the tools in tools/ (stdlib only; Linux, macOS and Windows).

The repo root, the default preset (gcc-release on Linux, msvc-release on Windows), a preset's binaries (.exe on Windows)
and, on Windows, the MSVC developer environment (vswhere + vcvars64.bat) for the presets that need cl or clang-cl.
"""
import os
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


def git(*args):
    return subprocess.run(['git', *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout
