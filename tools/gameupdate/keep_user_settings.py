"""Runs a command that starts the test game and puts the player's settings file back exactly as it was before.

A test copy of the game shares the player's settings file (UserSettings.json in the user profile) with the installed
game. A newer game build rewrites that file when it closes: it raises the file version, drops options it no longer
knows and keeps list options by position, so values change. This wrapper keeps the file byte for byte:

    python keep_user_settings.py --snapshots <folder> -- <command> [arguments...]

  1. copies the settings file into --snapshots (name with the time);
  2. runs the command and waits for it;
  3. waits until no game process is left (--wait seconds), then copies the snapshot back and compares the SHA-256.

The exit code is the command's own; 3 when the file could not be put back (a game process was still running): the
snapshot stays in --snapshots and the message names it. Nothing else in the user profile is touched.
"""
import argparse
import hashlib
import os
import shutil
import subprocess
import sys
import time

GAME_EXE = 'Cyberpunk2077.exe'


def settings_path():
    return os.path.join(os.environ.get('LOCALAPPDATA', ''), 'CD Projekt Red', 'Cyberpunk 2077', 'UserSettings.json')


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest().upper()


def game_running():
    r = subprocess.run(['tasklist', '/FI', 'IMAGENAME eq ' + GAME_EXE, '/FO', 'CSV', '/NH'], capture_output=True, text=True)
    return GAME_EXE.lower() in r.stdout.lower()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--snapshots', required=True)
    ap.add_argument('--settings', default=settings_path())
    ap.add_argument('--wait', type=float, default=120.0)
    ap.add_argument('command', nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.command[1:] if a.command[:1] == ['--'] else a.command
    if not cmd:
        raise SystemExit('no command given after --')
    if not os.path.isfile(a.settings):
        raise SystemExit('settings file missing: ' + a.settings)
    if game_running():
        raise SystemExit('the game is running; close it first (the game writes the settings file when it closes)')
    os.makedirs(a.snapshots, exist_ok=True)
    snap = os.path.join(a.snapshots, 'UserSettings.%s.json' % time.strftime('%Y%m%d-%H%M%S'))
    shutil.copy2(a.settings, snap)
    before = sha(snap)
    print('USER_SETTINGS_SNAPSHOT %s (SHA-256 %s)' % (snap, before), flush=True)
    try:
        code = subprocess.run(cmd).returncode
    except OSError as e:
        print('command could not be started: %r' % e)
        code = 2
    end = time.time() + a.wait
    while game_running() and time.time() < end:
        time.sleep(2.0)
    if game_running():
        print('USER_SETTINGS_NOT_RESTORED: a game process is still running. After it closes copy\n  %s\nover\n  %s'
              % (snap, a.settings))
        return 3
    changed = sha(a.settings) != before
    shutil.copy2(snap, a.settings)
    if sha(a.settings) != before:
        print('USER_SETTINGS_NOT_RESTORED: the copy differs from the snapshot %s' % snap)
        return 3
    print('USER_SETTINGS_RESTORED (%s by the run)' % ('changed' if changed else 'not changed'), flush=True)
    return code


if __name__ == '__main__':
    sys.exit(main())
