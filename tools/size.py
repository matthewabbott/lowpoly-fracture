#!/usr/bin/env python3
"""The core's size in tokens, measured one way every time: LF-normalised bytes / 4 over src/ and include/lpf/ (the
milestone 9 review logs it before and after). With --commit, at that commit instead of the working tree.

  python3 tools/size.py [--commit f38a72d]
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402


def main():
    p = argparse.ArgumentParser(description="The core's size in tokens (bytes / 4 over src/ and include/lpf/).")
    p.add_argument('--commit', default='')
    a = p.parse_args()
    if a.commit:
        files = lpftools.git('ls-tree', '-r', '--name-only', a.commit, '--', 'src', 'include/lpf').split()
    else:
        files = lpftools.git('ls-files', '--', 'src', 'include/lpf').split()
    files = [f for f in files if f.endswith(('.c', '.h'))]
    total_bytes = 0
    total_lines = 0
    for f in files:
        if a.commit:
            data = subprocess.run(['git', 'show', f'{a.commit}:{f}'], cwd=lpftools.ROOT, capture_output=True,
                                  check=True).stdout
        else:
            try:
                with open(os.path.join(lpftools.ROOT, f), 'rb') as fh:
                    data = fh.read()
            except OSError as e:  # deleted but not yet staged
                print(f'skipping {f}: {e}')
                continue
        text = data.replace(b'\r\n', b'\n')
        total_bytes += len(text)
        total_lines += text.count(b'\n') + 1
    print(f'core: {len(files)} files, {total_lines} lines, {total_bytes:,} bytes, about {total_bytes / 4000:.1f}k tokens')
    return 0


if __name__ == '__main__':
    sys.exit(main())
