#!/usr/bin/env python3
"""Renders the outcome catalogue's contact sheets (docs/catalogue/shots.txt): each line runs a scene and a replay script
in the sandbox, saves frames at the listed ticks, and tiles them two to a row into docs/catalogue/<id>.png (small,
compressed: committed, so any agent or reviewer can look without building). Needs ffmpeg on PATH and the sandbox build;
on Linux without a display the sandbox runs under xvfb-run.

  python3 tools/catalogue-shots.py [--only F9] [--preset gcc-release] [--width 960]
  python3 tools/catalogue-shots.py --sheets-only   # tile the frames already in build/shots/catalogue (no sandbox)
"""
import argparse
import os
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpftools  # noqa: E402

WORK = os.path.join('build', 'shots', 'catalogue')


def xstack_layout(n):
    """Two to a row: x is 0 or w0, y the sum of the rows above (h0 each)."""
    cells = []
    for k in range(n):
        x = '0' if k % 2 == 0 else 'w0'
        y = '0' if k < 2 else '+'.join(['h0'] * (k // 2))
        cells.append(f'{x}_{y}')
    return '|'.join(cells)


def tile(shots, out, width, height):
    """Two to a row, each at half width; an odd last frame is padded with black; one palette, no dither."""
    inputs = []
    for s in shots:
        inputs += ['-i', s]
    n = len(shots)
    cells = ''.join(f'[{k}]scale={width // 2}:-2[s{k}];' for k in range(n))
    if n % 2 == 1:
        cells += f'color=black:s={width // 2}x{height // 2}[s{n}];'
        n += 1
    stack = ''.join(f'[s{k}]' for k in range(n)) + (f'xstack=inputs={n}:layout={xstack_layout(n)},split[a][b];'
                                                     '[a]palettegen=max_colors=192[p];[b][p]paletteuse=dither=none')
    return subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *inputs, '-filter_complex', cells + stack,
                           '-frames:v', '1', out]).returncode


def sandbox_command(exe):
    """The sandbox, under xvfb-run when Linux has no display."""
    if not lpftools.WINDOWS and not os.environ.get('DISPLAY') and shutil.which('xvfb-run'):
        return ['xvfb-run', '-a', '-s', '-screen 0 1920x1080x24', exe]
    return [exe]


def main():
    p = argparse.ArgumentParser(description="Render the outcome catalogue's contact sheets.")
    p.add_argument('--only', default='', help='one entry id')
    p.add_argument('--preset', default=lpftools.default_preset())
    p.add_argument('--width', type=int, default=960)
    p.add_argument('--sheets-only', action='store_true', help='tile frames already saved; do not run the sandbox')
    p.add_argument('--out', default=os.path.join('docs', 'catalogue'), help='where the sheets go')
    a = p.parse_args()

    lpftools.need_ffmpeg()
    os.chdir(lpftools.ROOT)
    exe = None if a.sheets_only else lpftools.need_binary(a.preset, 'sandbox')
    height = a.width * 9 // 16
    failed = False
    try:
        os.makedirs(WORK, exist_ok=True)
        os.makedirs(a.out, exist_ok=True)
        with open(os.path.join('docs', 'catalogue', 'shots.txt')) as f:
            lines = f.read().splitlines()
    except OSError as e:
        sys.exit(str(e))
    for line in lines:
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        # id scene script ticks view   (view: follow, or camera:x,y,z,yawDeg,pitchDeg)
        entry, scene, script, ticks, view = line.split()[:5]
        if a.only and entry != a.only:
            continue
        frames = [int(t) for t in ticks.split(',')]
        shots = [os.path.join(WORK, f'{entry}_{t:04d}.png') for t in frames]
        if exe:
            for s in shots:
                try:
                    os.remove(s)
                except FileNotFoundError:
                    continue
            args = [*sandbox_command(exe), '--scene', scene, '--frames', str(max(frames)), '--screenshot-at', ticks,
                    '--screenshot', os.path.join(WORK, f'{entry}.png'), '--hide-ui', '--vsync', '0',
                    '--width', str(a.width), '--height', str(height), '--workers', '4']
            if script != '-':
                args += ['--script', f'scripts/{script}']
            if view == 'follow':
                args.append('--follow')
            elif view.startswith('camera:'):
                args += ['--camera', view[len('camera:'):]]
            subprocess.run(args, stdout=subprocess.DEVNULL)
        missing = [s for s in shots if not os.path.exists(s)]
        if missing:
            print(f"{entry}: missing {', '.join(missing)}")
            failed = True
            continue
        out = os.path.join(a.out, f'{entry}.png')
        if tile(shots, out, a.width, height) != 0 or not os.path.exists(out):
            print(f'{entry}: ffmpeg failed')
            failed = True
            continue
        print(f'{entry}: {len(shots)} frames, {os.path.getsize(out) / 1024:,.0f} KB')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
