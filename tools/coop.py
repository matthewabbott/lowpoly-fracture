#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""coop.py: agent-driven co-op sessions of the sandbox (one window per player), for testing multiplayer by hand or
by agent. Python 3, standard library only. Each sandbox listens on a loopback control port (app/sandbox/control.h);
this launches them, keeps where they are in build/coop/<name>/session.json, and sends them requests. Every command
prints the JSON replies, one line per player.

  python tools/coop.py launch [--scene track] [--players 2] [--delay 4] [--size 960x540] [--name NAME]
                              [--camera p1=x,y,z,yaw,pitch] [--script p1=file] [--bombard N] [--running] [--allow-input]
  python tools/coop.py p1 key V tap          any request to one player (p0 is the host), or to "all" of them
  python tools/coop.py p1 brief              short lines: the clock, what p1 drives, every car's place, heading,
                                             speed and distance from p1's camera (state: everything, as JSON)
  python tools/coop.py step 60               the session's clock: every machine steps 60 ticks, then holds
  python tools/coop.py turn p1 30            p1 is ready for 30 more ticks; returns once every player has asked (so
                                             it waits for the others' agents; one agent playing several players runs
                                             their turns at once: turn p0 30 & turn p1 30 & wait; or uses step)
  python tools/coop.py shot [p1|all] [--ui]  PNGs in build/coop/NAME/shots/ (all: one side by side, too)
  python tools/coop.py sync                  every player at one tick with one hash? (exit 1 if not)
  python tools/coop.py p1 net delay 120 40   p1's link held 120 ms and up to 40 more, each way (net stall MS: a pause)
  python tools/coop.py log p1 [lines]        the end of a player's log (its reports, a desync's)
  python tools/coop.py stop                  quit every window of the session
  python tools/coop.py test [name ...]       the scenarios in test/coop/*.py, each in its own session
The sandbox is $LPF_SANDBOX, else build/msvc-release/bin/sandbox.exe on Windows, build/gcc-release/bin/sandbox on
Linux (then clang-release). On Linux without a desktop (no DISPLAY), launch starts an Xvfb for the session (Mesa's
llvmpipe draws; build/coop/NAME/xvfb.log) and stop ends it; with DISPLAY set, the windows open there.
--name NAME picks the session on any command (default: "default"); several sessions may run at once. A relative
path given to shot or dump goes in build/coop/NAME/shots/; keep other scratch files there too (in a folder of your
player's), so agents sharing a machine do not overwrite each other's.

Requests a player takes (control.h has them all):
  state | key A-Z|0-9|SPACE|SHIFT|F1|F12 down|up|tap | mouse down|up | camera x y z [yaw pitch | at x y z]
  cmd <script line without its tick> | pause | run | step N | wait T | turn PEER N | shot PATH [ui] | dump PATH
  inject | net delay MS [JITTER] | net stall MS | quit

How the sandbox plays (tips for agents):
- The clock is held: nothing moves until step (from the host) or every player's turn. The same requests in the same
  order give the same session, hash for hash.
- A key acts as a person's would: V takes the nearest free car (or mech) within 25 m of the CAMERA (not of anything
  else), or leaves the one driven; so first point the camera near it: camera x y z at x y z. 1-7 pick a tool; the
  left button fires it at the screen's centre. While driving, the camera chases the car.
- Driving: hold keys with "key W down", step, then "key W up". W throttles, S brakes (then reverses once stopped), A
  steers left and D right, SPACE is the handbrake. Steering is gentle at speed (about 7 degrees in half a second at 10
  m/s, 20-25 at 3 m/s): slow down or brake to turn tightly. It also lags by the input delay, so let go a little early.
- Headings, and the camera's yaw, are degrees: 0 faces -z, 90 faces +x, 180 faces +z, 270 faces -x; y is up. A turns
  toward a lower heading, D toward a higher one.
- A player's input applies after the session's input delay (state's session.delay, 4 by default): step at least
  delay + 1 ticks before looking for what it did. A car's controller is -1 while nobody drives it: on the track the
  scene's driver then takes it round its laps, so free cars move from the first tick.
- A claim can lose: if two players press V on one car in one tick, the lower peer gets it, and the other's state
  shows a notice ("tick 120: car 1 went to peer 0 first"); a V that finds nothing free in reach says so too.
- A screenshot is a PNG: read it to see. --ui adds the sandbox's panel (the co-op line, a desync's report).
"""

import argparse
import importlib.util
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import time
import zlib

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _find_sandbox():
    """$LPF_SANDBOX, else the first build that has one (Windows: msvc-release; Linux: gcc-release, then the rest)"""
    if os.environ.get('LPF_SANDBOX'):
        return os.environ['LPF_SANDBOX']
    if os.name == 'nt':
        presets, exe = ('msvc-release', 'clangcl-release'), 'sandbox.exe'
    else:
        presets, exe = ('gcc-release', 'clang-release', 'gcc-debug'), 'sandbox'
    paths = [os.path.join(REPO, 'build', p, 'bin', exe) for p in presets]
    return next((p for p in paths if os.path.exists(p)), paths[0])


SANDBOX = _find_sandbox()
ROOT = os.path.join(REPO, 'build', 'coop')


class CoopError(Exception):
    pass


def check(condition, message):
    """A scenario's assertion: fails it with the message"""
    if not condition:
        raise AssertionError(message)


def until(probe, done, message, seconds=30.0):
    """Waits for what the other windows learn over the network (a stop, a refusal, ticks run): polls probe() until
    done(its value), and returns that value; fails the scenario with message and the last value if that takes longer
    than `seconds`. A bound on waiting, not on speed: a loaded machine takes longer, never fails sooner."""
    end = time.time() + seconds
    while True:
        value = probe()
        if done(value):
            return value
        if time.time() > end:
            raise AssertionError('%s (still %s after %.0f s)' % (message, value, seconds))
        time.sleep(0.05)


# ---- one sandbox ----

class Player:
    def __init__(self, peer, port, pid, log):
        self.peer, self.port, self.pid, self.log = peer, port, pid, log
        self.name = 'p%d' % peer
        self._socket = None
        self._buffer = b''

    def ask(self, line, timeout=30.0, ok=True):
        """Sends one request and returns its reply (a dict); raises CoopError on a refusal unless ok=False"""
        try:
            if self._socket is None:
                self._socket = socket.create_connection(('127.0.0.1', self.port), timeout=10.0)
            self._socket.settimeout(timeout)
            self._socket.sendall((line + '\n').encode())
            while b'\n' not in self._buffer:
                chunk = self._socket.recv(1 << 16)
                if not chunk:
                    raise CoopError('%s closed the connection (did it quit?)' % self.name)
                self._buffer += chunk
        except (socket.timeout, OSError) as e:
            self.close()
            raise CoopError('%s: no answer to "%s" (%s)' % (self.name, line, e))
        reply, self._buffer = self._buffer.split(b'\n', 1)
        result = json.loads(reply)
        if ok and not result.get('ok'):
            raise CoopError('%s refused "%s": %s' % (self.name, line, result.get('report') or result.get('error')))
        return result

    def state(self):
        return self.ask('state')

    def record(self):
        """What session.json keeps of it (Player(**record) makes it again)"""
        return {'peer': self.peer, 'port': self.port, 'pid': self.pid, 'log': self.log}

    def look_at(self, point, back=8.0, up=5.0):
        """The free camera behind and above a point, looking at it: V takes the car nearest the camera"""
        x, y, z = point
        return self.ask('camera %.3f %.3f %.3f at %.3f %.3f %.3f' % (x, y + up, z + back, x, y, z))

    def press(self, key):
        return self.ask('key %s tap' % key)

    def close(self):
        if self._socket is not None:
            self._socket.close()
        self._socket = None
        self._buffer = b''

    def tail(self, lines=20):
        try:
            with open(self.log, encoding='utf-8', errors='replace') as f:
                return ''.join(f.readlines()[-lines:])
        except OSError:
            return ''


def _wait_for(log, pattern, process, seconds=30.0):
    """The first match of pattern in a log a process is writing"""
    end = time.time() + seconds
    while time.time() < end:
        try:
            with open(log, encoding='utf-8', errors='replace') as f:
                m = re.search(pattern, f.read())
            if m:
                return m
        except OSError:
            pass
        if process.poll() is not None:
            raise CoopError('it exited (code %s) before printing "%s"; its log: %s' % (process.returncode, pattern, log))
        time.sleep(0.05)
    raise CoopError('nothing like "%s" in %s within %d s' % (pattern, log, seconds))


def _start(args, log, display=None):
    flags, env = 0, None
    if os.name == 'nt':
        flags = subprocess.CREATE_NO_WINDOW | subprocess.CREATE_NEW_PROCESS_GROUP
    elif display:
        env = dict(os.environ, DISPLAY=display)
    with open(log, 'w') as out:
        # Detached: no pipes of ours, so the shell that ran coop.py returns while the windows stay (and on POSIX in
        # a session of their own, so a Ctrl-C to coop.py does not reach them)
        return subprocess.Popen([SANDBOX] + args, cwd=REPO, stdin=subprocess.DEVNULL, stdout=out,
                                stderr=subprocess.STDOUT, close_fds=True, creationflags=flags, env=env,
                                start_new_session=os.name != 'nt')


def _screen_width(display=None):
    if os.name == 'nt':
        try:
            import ctypes
            return ctypes.windll.user32.GetSystemMetrics(0)
        except (ImportError, AttributeError, OSError):
            return 1920
    try:  # X11: the default screen's width, through Xlib itself (no xdpyinfo needed)
        import ctypes
        x11 = ctypes.CDLL('libX11.so.6')
        x11.XOpenDisplay.restype = ctypes.c_void_p
        x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        x11.XDefaultScreen.argtypes = x11.XDisplayWidth.argtypes = x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        x11.XDisplayWidth.argtypes = [ctypes.c_void_p, ctypes.c_int]
        handle = x11.XOpenDisplay((display or os.environ.get('DISPLAY', '')).encode())
        if handle:
            width = x11.XDisplayWidth(handle, x11.XDefaultScreen(handle))
            x11.XCloseDisplay(handle)
            return width
    except (OSError, AttributeError):
        pass
    return 1920


def _headless():
    """Linux without a desktop (no DISPLAY): the session's windows go on an X server of their own"""
    return os.name != 'nt' and sys.platform.startswith('linux') and not os.environ.get('DISPLAY')


def _start_xvfb(folder, players, size):
    """An Xvfb big enough to tile every window (Mesa's llvmpipe draws them); returns (display, pid)"""
    columns = min(players, 4)
    rows = (players + columns - 1) // columns
    width, height = max(1920, columns * (size[0] + 16)), max(1080, rows * (size[1] + 40))
    read, write = os.pipe()
    try:
        with open(os.path.join(folder, 'xvfb.log'), 'w') as out:
            process = subprocess.Popen(['Xvfb', '-displayfd', str(write), '-screen', '0', '%dx%dx24' % (width, height),
                                        '-nolisten', 'tcp'], stdin=subprocess.DEVNULL, stdout=out,
                                       stderr=subprocess.STDOUT, pass_fds=(write,), start_new_session=True)
    except FileNotFoundError:
        raise CoopError('no DISPLAY and no Xvfb to make one (apt install xvfb), or run from a desktop session')
    finally:
        os.close(write)
    number = b''
    with os.fdopen(read, 'rb') as f:  # Xvfb writes its display number once it accepts connections
        while not number.endswith(b'\n'):
            byte = f.read(1)
            if not byte:
                break
            number += byte
    if not number.strip().isdigit():
        _kill(process.pid)
        raise CoopError('Xvfb did not start; its log: %s' % os.path.join(folder, 'xvfb.log'))
    return ':' + number.strip().decode(), process.pid


# ---- a session ----

class Session:
    def __init__(self, name, players, scene, game=None, others=None, display=None, xvfb=0):
        self.name, self.players, self.scene, self.game = name, players, scene, game
        self.others = others or []  # sandboxes outside the session that stop with it (join_late's)
        self.display, self.xvfb = display, xvfb  # Linux without a desktop: the session's own Xvfb, and its pid
        self.dir = os.path.join(ROOT, name)

    @property
    def host(self):
        return self.players[0]

    def player(self, which):
        """p0..pN, or the host"""
        if which == 'host':
            return self.host
        m = re.fullmatch(r'p(\d+)', which)
        if not m or int(m.group(1)) >= len(self.players):
            raise CoopError('no player "%s" (this session has p0..p%d)' % (which, len(self.players) - 1))
        return self.players[int(m.group(1))]

    @staticmethod
    def launch(name='default', scene='track', players=2, delay=4, size=(960, 540), cameras=None, scripts=None,
               bombard=0, running=False, allow_input=False, physics='box3d'):
        """Starts one sandbox per player (p0 hosts), held, and returns once every one is in the session"""
        Session.stop_named(name)
        folder = os.path.join(ROOT, name)
        os.makedirs(os.path.join(folder, 'shots'), exist_ok=True)
        if not os.path.exists(SANDBOX):
            raise CoopError('no sandbox at %s (build it, or set LPF_SANDBOX)' % SANDBOX)
        cameras, scripts = cameras or {}, scripts or {}
        session = Session(name, [], scene)
        if _headless():
            session.display, session.xvfb = _start_xvfb(folder, players, size)
            session.save()
        columns = max(1, min(players, _screen_width(session.display) // (size[0] + 16)))
        common = ['--scene', scene, '--control', '0', '--background', '--width', str(size[0]), '--height',
                  str(size[1]), '--input-delay', str(delay)]
        common += [] if running else ['--paused']
        common += ['--allow-input'] if allow_input else []
        common += ['--bombard', str(bombard)] if bombard > 0 else []
        common += ['--physics', physics] if physics != 'box3d' else []
        try:
            for k in range(players):
                args = list(common)
                args += ['--window', '%d,%d' % ((k % columns) * (size[0] + 16), (k // columns) * (size[1] + 40))]
                if 'p%d' % k in cameras:
                    args += ['--camera', cameras['p%d' % k]]
                if 'p%d' % k in scripts:
                    args += ['--script', scripts['p%d' % k]]
                if players > 1:
                    args += ['--host', '127.0.0.1:0', '--peers', str(players - 1)] if k == 0 else ['--join', '127.0.0.1:%d' % session.game]
                log = os.path.join(folder, 'p%d.log' % k)
                process = _start(args, log, session.display)
                session.players.append(Player(k, 0, process.pid, log))
                session.save()  # at once: a launch that fails part way can still be stopped
                session.players[k].port = int(_wait_for(log, r'control 127\.0\.0\.1:(\d+)', process).group(1))
                if k == 0 and players > 1:
                    session.game = int(_wait_for(log, r'co-op: hosting \S+ on port (\d+)', process).group(1))
                session.save()
                if k > 0:
                    session._welcome(session.players[k])
            if players > 1:
                session.wait_running()
        except BaseException:
            session.stop()
            raise
        return session

    def _welcome(self, player, seconds=30.0):
        """Waits for a joiner's welcome, so peer ids follow the order of launch; fails at once if it was refused"""
        end = time.time() + seconds
        while True:
            state = player.state()
            if state.get('peer') == player.peer and state['session']['state'] == 'running':
                return
            if state['session']['state'] not in ('joining', 'running'):
                raise CoopError('p%d did not join: %s' % (player.peer, state['session']['report']))
            if time.time() > end:
                raise CoopError('p%d was not welcome as peer %d: %s' % (player.peer, player.peer, player.tail(5)))
            time.sleep(0.05)

    def join_late(self, label='late'):
        """Another sandbox joining the running session (the host refuses it: no catch-up yet); it stops with the
        session. Returns it as a Player."""
        log = os.path.join(self.dir, '%s.log' % label)
        process = _start(['--scene', self.scene, '--control', '0', '--background', '--width', '640', '--height', '360',
                          '--join', '127.0.0.1:%d' % self.game], log, self.display)
        player = Player(len(self.players) + len(self.others), 0, process.pid, log)
        self.others.append(player)
        self.save()  # so a stop from anywhere (the scenario runner's) ends it too
        player.port = int(_wait_for(log, r'control 127\.0\.0\.1:(\d+)', process).group(1))
        self.save()
        return player

    def wait_running(self, seconds=30.0):
        end = time.time() + seconds
        while True:
            states = [p.state() for p in self.players]
            if all(s['session']['state'] == 'running' for s in states):
                return states
            if any(s['session']['state'] not in ('joining', 'running') for s in states) or time.time() > end:
                raise CoopError('the session did not start: %s' % [s['session'] for s in states])
            time.sleep(0.05)

    def save(self):
        data = {'name': self.name, 'scene': self.scene, 'game': self.game, 'display': self.display, 'xvfb': self.xvfb,
                'players': [p.record() for p in self.players], 'others': [p.record() for p in self.others]}
        with open(os.path.join(self.dir, 'session.json'), 'w') as f:
            json.dump(data, f, indent=1)

    @staticmethod
    def load(name='default'):
        path = os.path.join(ROOT, name, 'session.json')
        if not os.path.exists(path):
            raise CoopError('no session "%s" (coop.py launch --name %s)' % (name, name))
        with open(path) as f:
            data = json.load(f)
        return Session(data['name'], [Player(**p) for p in data['players']], data['scene'], data.get('game'),
                       [Player(**p) for p in data.get('others', [])], data.get('display'), data.get('xvfb', 0))

    # -- the clock --

    def step(self, ticks):
        """Every machine steps `ticks` more, then holds; returns the host's reply (tick, hash)"""
        return self.host.ask('step %d' % ticks, timeout=30.0 + 0.05 * ticks)

    def turn(self, peer, ticks, timeout=600.0):
        """Player `peer` is ready for `ticks` more; returns once every player has asked, and the clock has moved"""
        player = Player(0, self.host.port, self.host.pid, self.host.log)  # its own connection: turns wait together
        try:
            return player.ask('turn %d %d' % (peer, ticks), timeout=timeout)
        finally:
            player.close()

    # -- looking --

    def states(self):
        return [p.state() for p in self.players]

    def vehicle(self, index):
        """A vehicle as the host sees it: controller (-1: the scene's driver), position, speed, hud"""
        return self.host.state()['vehicles'][index]

    def expect_sync(self):
        """Every player at one tick with one hash (after a step, all are); returns that tick"""
        states = self.states()
        ticks = {s['tick'] for s in states}
        hashes = {s['hash'] for s in states}
        check(len(ticks) == 1 and len(hashes) == 1,
              'out of step: %s' % ', '.join('p%d tick %d hash %s' % (i, s['tick'], s['hash']) for i, s in enumerate(states)))
        return ticks.pop()

    def shot(self, which=None, ui=False, label=None):
        """Screenshots of the players (all by default): their paths, and for several a side-by-side composite last"""
        players = self.players if which in (None, 'all') else [self.player(which)]
        tick = self.host.state()['tick']
        stem = label or 't%05d' % tick
        paths = []
        for p in players:
            path = os.path.join(self.dir, 'shots', '%s_%s%s.png' % (stem, p.name, '_ui' if ui else ''))
            p.ask('shot %s%s' % (path, ' ui' if ui else ''))
            paths.append(path)
        if len(paths) > 1:
            composite = os.path.join(self.dir, 'shots', '%s_all%s.png' % (stem, '_ui' if ui else ''))
            side_by_side(paths, composite)
            paths.append(composite)
        return paths

    # -- the end --

    def stop(self):
        alive = [p for p in self.players + self.others if _alive(p.pid)]
        for p in alive:
            try:
                if p.port > 0:
                    p.ask('quit', timeout=5.0, ok=False)
            except CoopError:
                pass
            p.close()
        end = time.time() + 5.0
        while any(_alive(p.pid) for p in alive) and time.time() < end:
            time.sleep(0.1)
        for p in alive:
            if _alive(p.pid):
                _kill(p.pid)
        if self.xvfb and _alive(self.xvfb, 'Xvfb'):
            _kill(self.xvfb, 15)
        try:
            os.remove(os.path.join(self.dir, 'session.json'))  # its pids may be reused by now
        except OSError:
            pass

    @staticmethod
    def stop_named(name):
        try:
            Session.load(name).stop()
        except (CoopError, OSError, ValueError, KeyError):
            pass


def _alive(pid, name='sandbox'):
    """Whether that pid is still a sandbox (or the named program)"""
    if os.name == 'nt':
        out = subprocess.run(['tasklist', '/FI', 'PID eq %d' % pid, '/NH'], capture_output=True, text=True).stdout
        return name in out.lower()
    try:  # Linux: by its name, so a reused pid is not taken for it, and an exited child not yet reaped is gone
        with open('/proc/%d/stat' % pid) as f:
            stat = f.read()
        return stat[stat.index('(') + 1:stat.rindex(')')] == name and stat[stat.rindex(')') + 2] != 'Z'
    except (OSError, ValueError, IndexError):
        pass
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _kill(pid, signal=9):
    """Ends a sandbox that did not quit when asked"""
    if os.name == 'nt':
        subprocess.run(['taskkill', '/PID', str(pid), '/F'], capture_output=True)
    else:
        try:
            os.kill(pid, signal)
        except OSError:
            pass


# ---- PNGs (the sandbox writes RGB8 with filter 0; the composite is compressed) ----

def read_png(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        raise CoopError('%s is not a PNG' % path)
    at, idat, width, height = 8, b'', 0, 0
    while at < len(data):
        length, kind = struct.unpack('>I4s', data[at:at + 8])
        body = data[at + 8:at + 8 + length]
        if kind == b'IHDR':
            width, height, depth, colour = struct.unpack('>IIBB', body[:10])
            if depth != 8 or colour != 2:
                raise CoopError('%s: only 8-bit RGB is read here' % path)
        elif kind == b'IDAT':
            idat += body
        at += 12 + length
    raw = zlib.decompress(idat)
    stride = 3 * width
    rows = []
    for y in range(height):
        row = raw[y * (stride + 1):(y + 1) * (stride + 1)]
        if row[0] != 0:
            raise CoopError('%s: a filtered row (only filter 0 is read here)' % path)
        rows.append(row[1:])
    return width, height, rows


def write_png(path, width, height, rows):
    raw = b''.join(b'\x00' + r for r in rows)

    def chunk(kind, body):
        return struct.pack('>I', len(body)) + kind + body + struct.pack('>I', zlib.crc32(kind + body) & 0xffffffff)
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)) +
                chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def side_by_side(paths, out, gap=8):
    images = [read_png(p) for p in paths]
    height = max(h for _, h, _ in images)
    width = sum(w for w, _, _ in images) + gap * (len(images) - 1)
    spacer = b'\x20\x20\x20' * gap
    rows = []
    for y in range(height):
        parts = [rows_[y] if y < h else b'\x20\x20\x20' * w for w, h, rows_ in images]
        rows.append(spacer.join(parts))
    write_png(out, width, height, rows)


# ---- scenarios (test/coop/*.py: each defines run(coop), which raises to fail) ----

def run_tests(names):
    folder = os.path.join(REPO, 'test', 'coop')
    files = sorted(f for f in os.listdir(folder) if f.endswith('.py') and not f.startswith('_'))
    chosen = [f for f in files if not names or f[:-3] in names]
    if names and len(chosen) != len(names):
        raise CoopError('no scenario named %s (there are: %s)' % (
            ', '.join(n for n in names if n + '.py' not in files), ', '.join(f[:-3] for f in files)))
    failed = []
    for f in chosen:
        spec = importlib.util.spec_from_file_location('coop_' + f[:-3], os.path.join(folder, f))
        if spec is None or spec.loader is None:
            raise CoopError('cannot load the scenario %s' % f)
        module = importlib.util.module_from_spec(spec)
        start = time.time()
        try:
            spec.loader.exec_module(module)
            module.run(sys.modules[__name__])
            print('PASS %s (%.1f s)' % (f[:-3], time.time() - start), flush=True)
        except (AssertionError, CoopError) as e:
            failed.append(f[:-3])
            print('FAIL %s: %s' % (f[:-3], e), flush=True)
        finally:
            Session.stop_named(f[:-3])
    print('%d of %d scenarios passed%s' % (len(chosen) - len(failed), len(chosen),
                                          ('; failed: ' + ', '.join(failed)) if failed else ''))
    return 1 if failed else 0


# ---- the command line ----

def _pairs(items):
    out = {}
    for item in items or []:
        key, _, value = item.partition('=')
        out[key] = value
    return out


def _print(name, reply):
    print('%s %s' % (name, json.dumps(reply, separators=(',', ':'))), flush=True)


def heading(forward):
    """Degrees, as the camera's yaw: 0 faces -z, 90 faces +x, 180 faces +z, 270 faces -x"""
    return math.degrees(math.atan2(forward[0], -forward[2])) % 360.0


def brief(name, state):
    """A player's state in a few lines: the clock, what it drives, and where everything is from its camera"""
    session = state.get('session', {})
    cam = state['camera']
    head = '%s tick %d (%s%s)' % (name, state['tick'], session.get('state', 'solo'),
                                  ', delay %d' % session['delay'] if 'delay' in session else '')
    if session.get('report'):
        head += ', report: %s' % session['report']
    head += '; drives car %d' % state['driving'] if state['driving'] >= 0 else (
        '; walks rig %d' % state['walking'] if state['walking'] >= 0 else '; on foot')
    head += '; camera (%.1f, %.1f, %.1f) yaw %d' % (cam['x'], cam['y'], cam['z'], round(cam['yaw']) % 360)
    head += '; keys %s' % (' '.join(state['keys']) or 'none')
    if state.get('notice'):
        head += '; notice: %s' % state['notice']
    lines = [head]
    for kind, items in (('car', state.get('vehicles', [])), ('rig', state.get('rigs', []))):
        for v in items:
            who = 'scene' if v['controller'] < 0 else 'p%d' % v['controller']
            if not v['alive'] or 'position' not in v:
                lines.append('  %s %d [%s] wrecked' % (kind, v['index'], who))
                continue
            x, y, z = v['position']
            far = math.sqrt((x - cam['x']) ** 2 + (y - cam['y']) ** 2 + (z - cam['z']) ** 2)
            lines.append('  %s %d [%s] at (%.1f, %.1f, %.1f) heading %d, %.1f m/s, %.1f m from the camera' % (
                kind, v['index'], who, x, y, z, round(heading(v['forward'])) % 360, v['speed'], far))
    return '\n'.join(lines)


def main(argv):
    if not argv or argv[0] in ('help', '-h', '--help'):
        print(__doc__)
        return 0
    name = 'default'
    if '--name' in argv:
        i = argv.index('--name')
        name = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    verb = argv[0]
    try:
        if verb == 'launch':
            a = argparse.ArgumentParser(prog='coop.py launch')
            a.add_argument('--scene', default='track')
            a.add_argument('--players', type=int, default=2)
            a.add_argument('--delay', type=int, default=4)
            a.add_argument('--size', default='960x540')
            a.add_argument('--camera', action='append', help='pK=x,y,z,yawDeg,pitchDeg')
            a.add_argument('--script', action='append', help='pK=file: that player\'s commands (scenes/script.h)')
            a.add_argument('--bombard', type=int, default=0)
            a.add_argument('--running', action='store_true', help='the clock runs at 60 Hz instead of held')
            a.add_argument('--allow-input', action='store_true', help='real keys and mouse count too')
            a.add_argument('--physics', default='box3d', choices=['box3d', 'integer'], help='the rigid-body backend')
            o = a.parse_args(argv[1:])
            w, _, h = o.size.partition('x')
            s = Session.launch(name, o.scene, o.players, o.delay, (int(w), int(h)), _pairs(o.camera), _pairs(o.script),
                               o.bombard, o.running, o.allow_input, o.physics)
            for p, st in zip(s.players, s.states()):
                _print(p.name, {'ok': True, 'port': p.port, 'pid': p.pid, 'tick': st['tick'], 'role': st['role'],
                                'session': st.get('session', {}).get('state', 'solo'), 'log': p.log})
            return 0
        if verb == 'test':
            return run_tests(argv[1:])
        s = Session.load(name)
        if verb == 'stop':
            s.stop()
            print('stopped %s' % name)
            return 0
        if verb == 'step':
            _print('p0', s.step(int(argv[1])))
            return 0
        if verb == 'turn':
            peer = s.player(argv[1]).peer
            reply = s.turn(peer, int(argv[2]))
            _print(argv[1], reply)
            print(brief(argv[1], s.player(argv[1]).state()))
            return 0
        if verb == 'shot':
            which = next((x for x in argv[1:] if not x.startswith('--')), 'all')
            for path in s.shot(which, '--ui' in argv):
                print(path)
            return 0
        if verb == 'sync':
            states = s.states()
            for p, st in zip(s.players, states):
                _print(p.name, {'tick': st['tick'], 'hash': st['hash'], 'session': st.get('session', {}).get('state')})
            same = len({(st['tick'], st['hash']) for st in states}) == 1
            print('in sync' if same else 'NOT in sync')
            return 0 if same else 1
        if verb == 'log':
            print(s.player(argv[1]).tail(int(argv[2]) if len(argv) > 2 else 20), end='')
            return 0
        # A request to a player, or to all of them
        targets = s.players if verb == 'all' else [s.player(verb)]
        words = argv[1:]
        if not words:
            raise CoopError('no request given (coop.py help)')
        if words[0] == 'brief':
            for p in targets:
                print(brief(p.name, p.state()))
            return 0
        if words[0] in ('shot', 'dump') and len(words) > 1 and not os.path.isabs(words[1]):
            # A relative path goes in the session's folder, not wherever the sandbox runs
            words[1] = os.path.join(s.dir, 'shots', words[1])
            if words[0] == 'shot' and not words[1].lower().endswith('.png'):
                words[1] += '.png'
        line = ' '.join(words)
        code = 0
        for p in targets:
            timeout = 600.0 if words[0] in ('wait', 'step', 'turn') else 30.0
            reply = p.ask(line, timeout=timeout, ok=False)
            _print(p.name, reply)
            code = code if reply.get('ok') else 1
        return code
    except CoopError as e:
        print('error: %s' % e, file=sys.stderr)
        return 2
    except (ValueError, IndexError):
        print('error: the arguments do not fit "%s" (coop.py help)' % ' '.join(argv), file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
