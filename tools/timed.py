#!/usr/bin/env python3
"""Runs one command as a timing run: the machine's timing lock held exclusive (lpftools.timing_lock: no check or other
timing runs meanwhile; they wait for each other) and the command pinned to the big cores (lpftools.big_cores).

  python3 tools/timed.py -- build/gcc-release/bin/lpf_bench --replay-fractures build/fractures/barrage.lpfr --repeat 3
  python3 tools/timed.py -- build/gcc-release/bin/lpf_bench --scene town --period 3 --workers 1,2,8   # a perf A/B

tools/bench.py takes the lock itself. Exits with the command's own code.
"""
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402


def main():
    args = sys.argv[1:]
    if args and args[0] == '--':
        args = args[1:]
    if not args or args[0] in ('-h', '--help'):
        print(__doc__)
        return 0 if args else 1
    with lpftools.timed() as cores:
        print(f'timed: lock held, pinned to cores {lpftools.cores_text(cores)}', file=sys.stderr, flush=True)
        try:
            return subprocess.run(args).returncode
        except OSError as e:
            print(f'cannot run {args[0]}: {e}', file=sys.stderr)
            return 1


if __name__ == '__main__':
    sys.exit(main())
