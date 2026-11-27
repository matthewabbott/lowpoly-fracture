#!/usr/bin/env python3
"""Grabs frames from a reference clip at given times (docs/references.md) and tiles them into a sheet beside the
catalogue entry's sandbox sheet, so the two can be compared frame by frame. Everything it writes stays in refs/
(third-party footage: personal reference, never committed). Needs ffmpeg on PATH.

  python3 tools/ref-frames.py --clip refs/felling.mp4 --at 1.0,1.6,2.2,3.0 --entry S5
"""
import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402


def ffmpeg(*args):
    return subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *args]).returncode == 0


def main():
    p = argparse.ArgumentParser(description="A reference clip's frames tiled beside the catalogue entry's sheet.")
    p.add_argument('--clip', required=True)
    p.add_argument('--at', required=True, help='comma-separated times in seconds')
    p.add_argument('--entry', required=True, help='catalogue entry id, e.g. S5')
    p.add_argument('--width', type=int, default=960)
    p.add_argument('--out', default='refs', help='where the frames and sheets go (default refs/<entry>)')
    a = p.parse_args()

    lpftools.need_ffmpeg()
    clip = os.path.abspath(a.clip)
    os.chdir(lpftools.ROOT)
    out = os.path.join(a.out, a.entry)
    try:
        os.makedirs(out, exist_ok=True)
    except OSError as e:
        sys.exit(f'cannot make {out}: {e}')
    name = os.path.splitext(os.path.basename(clip))[0]
    w, h = a.width // 2, a.width * 9 // 16 // 2

    frames = []
    for t in a.at.split(','):
        f = os.path.join(out, f'{name}_{t}.png')
        scale = f'scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2'
        if not ffmpeg('-ss', t, '-i', clip, '-frames:v', '1', '-vf', scale, f):
            sys.exit(f'ffmpeg failed on {clip} at {t}s')
        frames.append(f)
    inputs = []
    for f in frames:
        inputs += ['-i', f]
    n = len(frames)
    pad = ''
    if n % 2 == 1:
        pad = f'color=black:s={w}x{h}[x{n}];'
        n += 1
    layout = '|'.join(f"{'0' if k % 2 == 0 else 'w0'}_{'0' if k < 2 else '+'.join(['h0'] * (k // 2))}"
                      for k in range(n))
    labels = ''.join(f'[{k}]' if k < len(frames) else f'[x{k}]' for k in range(n))
    sheet = os.path.join(out, f'{name}_sheet.png')
    if not ffmpeg(*inputs, '-filter_complex', f'{pad}{labels}xstack=inputs={n}:layout={layout}', '-frames:v', '1',
                  sheet):
        sys.exit('ffmpeg failed on the sheet')
    print(f'reference sheet: {sheet}')

    # Beside the sandbox's sheet for the entry, when there is one
    ours = os.path.join('docs', 'catalogue', f'{a.entry}.png')
    if os.path.exists(ours):
        compare = os.path.join(out, f'{name}_compare.png')
        if not ffmpeg('-i', sheet, '-i', ours, '-filter_complex',
                      f'[1]scale={a.width}:-2[o];[0]scale={a.width}:-2[r];[r][o]vstack=inputs=2', '-frames:v', '1',
                      compare):
            sys.exit('ffmpeg failed on the comparison')
        print(f'reference above, sandbox below: {compare}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
