#!/usr/bin/env python3
"""One-stop build for agents and humans: configure (when needed), build, and optionally test, a CMake preset.

  python3 tools/build.py                          # gcc-release on Linux, msvc-release on Windows
  python3 tools/build.py --preset gcc-asan --test # ASan + UBSan build, then every test
  python3 tools/build.py --fresh                  # delete build/<preset> first
  python3 tools/build.py --shaders                # regenerate the sandbox's shader headers first (tools/shaders.py)

On Windows the MSVC environment comes from vswhere + vcvars64.bat (no developer prompt needed).
"""
import argparse
import os
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402


def cached_generator(build_dir):
    """The generator a build directory was configured with, or None."""
    try:
        with open(os.path.join(build_dir, 'CMakeCache.txt')) as f:
            for line in f:
                if line.startswith('CMAKE_GENERATOR:INTERNAL='):
                    return line.split('=', 1)[1].strip()
    except OSError:
        return None
    return None


def main():
    p = argparse.ArgumentParser(description='Configure, build and optionally test a CMake preset.')
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--test', action='store_true', help='run ctest on the preset after building')
    p.add_argument('--fresh', action='store_true', help='delete build/<preset> before configuring')
    p.add_argument('--shaders', action='store_true', help='run tools/shaders.py first')
    a = p.parse_args()

    if a.shaders:
        code = subprocess.run([sys.executable, os.path.join(lpftools.ROOT, 'tools', 'shaders.py')],
                              cwd=lpftools.ROOT).returncode
        if code:
            return code

    lpftools.msvc_env()
    if not shutil.which('ninja'):
        sys.exit('ninja is not on PATH (Linux: sudo apt install ninja-build, or uv tool install ninja)')
    os.chdir(lpftools.ROOT)
    build_dir = os.path.join('build', a.preset)
    if a.fresh and os.path.isdir(build_dir):
        try:
            shutil.rmtree(build_dir)
        except OSError as e:
            sys.exit(f'cannot delete {build_dir}: {e}')
    generator = cached_generator(build_dir)
    if generator is None or generator != 'Ninja':
        configure = ['cmake', '--preset', a.preset]
        if generator is not None:
            configure.append('--fresh')  # configured by hand with another generator: start its cache again
        code = subprocess.run(configure).returncode
        if code:
            return code
    code = subprocess.run(['cmake', '--build', '--preset', a.preset]).returncode
    if code or not a.test:
        return code
    return subprocess.run(['ctest', '--preset', a.preset, '-j', str(min(os.cpu_count() or 1, 11))]).returncode


if __name__ == '__main__':
    sys.exit(main())
