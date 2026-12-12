"""Starts a test copy of the game once, waits for the start-up lines of the frameworks and the mod, closes the game and
collects the logs of that start.

    python start_check.py --game <test game folder> --out <folder for the logs>
        [--ready <regex>] [--expect <regex>]... [--forbid <regex>]... [--hold 20] [--timeout 300] [--close-grace 40]

Only a folder made by make_test_game.py is started (it holds test-game.json); the installed game is never started by
this tool. Nothing is typed or clicked: the game is started, watched through its log files and closed.

  --ready    a line matching this in any log of the start means "the game reached the point of interest"; without it,
             or when it never comes, the tool waits --timeout seconds
  --hold     seconds the game stays open after --ready (later log lines, e.g. of the first frames of the menu)
  --expect   has to match a line of some log of the start (may be given several times)
  --forbid   must not match any line of any log of the start (may be given several times)

Logs looked at: every file changed since the start under red4ext/logs, r6/logs and the executable folder with its
plugins (*.log, *.txt reports). They are copied to --out with their folders. The result is PASS when the game was
still running when the tool closed it, every --expect matched, no --forbid matched and no archive of the installed
game changed (make_test_game.py check). Exit code 0 = PASS, 1 = FAIL. start_check.json in --out holds the details.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))   # the tools folder
from utpp_paths import project_root  # noqa: E402

GAME_EXE = 'Cyberpunk2077.exe'
REPORTERS = ('REDEngineErrorReporter.exe', 'CrashReporter.exe')
LOG_ROOTS = [('red4ext/logs', True), ('r6/logs', True), ('bin/x64', False), ('bin/x64/plugins', True)]
LOG_SUFFIXES = ('.log', '.txt')
MAX_LOG_BYTES = 64 * 2 ** 20


def inside(path, root):
    path, root = os.path.normcase(os.path.abspath(path)), os.path.normcase(os.path.abspath(root))
    return path == root or path.startswith(root + os.sep)


def running(image):
    """Process ids of every running process with this image name."""
    r = subprocess.run(['tasklist', '/FI', 'IMAGENAME eq ' + image, '/FO', 'CSV', '/NH'], capture_output=True, text=True)
    ids = []
    for line in r.stdout.splitlines():
        parts = [p.strip('"') for p in line.split('","')]
        if len(parts) > 1 and parts[0].lower() == image.lower() and parts[1].isdigit():
            ids.append(int(parts[1]))
    return ids


def process_paths(image):
    """(process id, executable path) of every running process with this image name."""
    cmd = ("Get-CimInstance Win32_Process -Filter \"Name='%s'\" | ForEach-Object { '{0}|{1}' -f $_.ProcessId, $_.ExecutablePath }"
           % image)
    r = subprocess.run(['powershell', '-NoProfile', '-Command', cmd], capture_output=True, text=True)
    out = []
    for line in r.stdout.splitlines():
        pid, _, path = line.strip().partition('|')
        if pid.isdigit():
            out.append((int(pid), path))
    return out


def session_logs(game, since):
    found = []
    for rel, deep in LOG_ROOTS:
        base = os.path.join(game, *rel.split('/'))
        if not os.path.isdir(base):
            continue
        for d, dirs, names in os.walk(base):
            if not deep:
                dirs[:] = []
            for n in names:
                p = os.path.join(d, n)
                try:
                    st = os.stat(p)
                except OSError:
                    continue
                if n.lower().endswith(LOG_SUFFIXES) and st.st_mtime >= since - 2 and st.st_size <= MAX_LOG_BYTES:
                    found.append(p)
    return sorted(set(found))


AT_START = {}   # log file -> (size, its last bytes) when the game was started: only what is written after that belongs to this start
TAIL = 256


def all_logs(game):
    """Every log file under the watched folders, whatever its age."""
    return session_logs(game, 0.0)


def remember_logs(game):
    for p in all_logs(game):
        try:
            size = os.path.getsize(p)
            with open(p, 'rb') as f:
                f.seek(max(0, size - TAIL))
                AT_START[os.path.normcase(p)] = (size, f.read(TAIL))
        except OSError:
            pass


def read_lines(path):
    try:
        with open(path, 'rb') as f:
            size, tail = AT_START.get(os.path.normcase(path), (0, b''))
            if size and os.path.getsize(path) >= size:
                f.seek(max(0, size - TAIL))
                if f.read(TAIL) != tail:
                    f.seek(0)    # rewritten from the start by this session: all of it is new
            data = f.read()      # appended to: only the new part; a new or shorter file: all of it
    except OSError:
        return []
    for enc in ('utf-8', 'utf-16', 'cp1252'):
        try:
            return data.decode(enc).splitlines()
        except UnicodeError:
            continue
    return data.decode('utf-8', 'replace').splitlines()


def first_match(game, since, pattern):
    for p in session_logs(game, since):
        for i, line in enumerate(read_lines(p), 1):
            if pattern.search(line):
                return {'file': os.path.relpath(p, game), 'line': i, 'text': line.strip()[:400]}
    return None


def all_matches(game, since, pattern, limit=20):
    hits = []
    for p in session_logs(game, since):
        for i, line in enumerate(read_lines(p), 1):
            if pattern.search(line):
                hits.append({'file': os.path.relpath(p, game), 'line': i, 'text': line.strip()[:400]})
                if len(hits) >= limit:
                    return hits
    return hits


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--game', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--ready')
    ap.add_argument('--expect', action='append', default=[])
    ap.add_argument('--forbid', action='append', default=[])
    ap.add_argument('--hold', type=float, default=20.0)
    ap.add_argument('--timeout', type=float, default=300.0)
    ap.add_argument('--close-grace', type=float, default=40.0)
    ap.add_argument('--arg', action='append', default=[], help='extra argument of the game process (repeat), e.g. -skipStartScreen')
    a = ap.parse_args()

    root = project_root()
    game = os.path.abspath(a.game)
    out = os.path.abspath(a.out)
    exe = os.path.join(game, 'bin', 'x64', GAME_EXE)
    if not inside(game, root) or not os.path.isfile(os.path.join(game, 'test-game.json')):
        raise SystemExit('not a test game made by make_test_game.py (inside the project, with test-game.json): ' + game)
    if not inside(out, root):
        raise SystemExit('--out has to lie inside the project folder')
    if not os.path.isfile(exe):
        raise SystemExit('no executable: ' + exe)
    if running(GAME_EXE):
        raise SystemExit('the game is running already; close it first')
    ready = re.compile(a.ready) if a.ready else None
    expect = [re.compile(x) for x in a.expect]
    forbid = [re.compile(x) for x in a.forbid]
    os.makedirs(out, exist_ok=True)

    res = {'game': game, 'started': time.strftime('%Y-%m-%d %H:%M:%S'), 'events': []}

    def event(text):
        res['events'].append('%6.1f s  %s' % (time.time() - t0, text))
        print(res['events'][-1], flush=True)

    remember_logs(game)
    t0 = time.time()
    proc = subprocess.Popen([exe] + a.arg, cwd=os.path.dirname(exe), close_fds=True,
                            creationflags=0x00000008 | 0x00000200)   # DETACHED_PROCESS | NEW_PROCESS_GROUP
    event('started process %d' % proc.pid)
    seen_logs, ready_hit, ended = set(), None, None
    end = t0 + a.timeout
    while time.time() < end:
        code = proc.poll()
        if code is not None:
            ended = code
            event('the game ended by itself, exit code %d (0x%08X)' % (code, code & 0xFFFFFFFF))
            break
        for p in session_logs(game, t0):
            if p not in seen_logs:
                seen_logs.add(p)
                event('log ' + os.path.relpath(p, game))
        if ready:
            ready_hit = first_match(game, t0, ready)
            if ready_hit:
                event('ready: %s:%d  %s' % (ready_hit['file'], ready_hit['line'], ready_hit['text'][:160]))
                break
        time.sleep(1.0)
    else:
        event('no ready line within %.0f s' % a.timeout if ready else 'waited %.0f s' % a.timeout)
    if ended is None and ready_hit:
        hold_end = time.time() + a.hold
        while time.time() < hold_end:
            code = proc.poll()
            if code is not None:
                ended = code
                event('the game ended by itself while held, exit code %d (0x%08X)' % (code, code & 0xFFFFFFFF))
                break
            time.sleep(1.0)
    # close
    how = 'ended by itself'
    if ended is None:
        subprocess.run(['taskkill', '/PID', str(proc.pid)], capture_output=True, text=True)
        how = 'closed on request'
        try:
            proc.wait(a.close_grace)
        except subprocess.TimeoutExpired:
            subprocess.run(['taskkill', '/F', '/PID', str(proc.pid)], capture_output=True, text=True)
            how = 'closed by force after %.0f s' % a.close_grace
            try:
                proc.wait(30)
            except subprocess.TimeoutExpired:
                how = 'STILL RUNNING after a forced close'
        event('game ' + how)
    time.sleep(2.0)
    reporters = []
    for image in REPORTERS:
        for pid, path in process_paths(image):
            if path and inside(path, game):
                reporters.append({'image': image, 'pid': pid})
                subprocess.run(['taskkill', '/F', '/PID', str(pid)], capture_output=True, text=True)
                event('crash reporter %s (%d) of the test game was open: closed' % (image, pid))
    leftover = [pid for pid, path in process_paths(GAME_EXE) if path and inside(path, game)]
    if leftover:
        event('game processes of the test game still present: %s' % leftover)

    # collect
    logs = session_logs(game, t0)
    for p in logs:
        dst = os.path.join(out, os.path.relpath(p, game))
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        try:
            shutil.copyfile(p, dst)
        except OSError as e:
            event('could not copy %s: %r' % (p, e))
    res['logs'] = [os.path.relpath(p, game) for p in logs]
    res['expect'] = [{'pattern': x.pattern, 'hit': first_match(game, t0, x)} for x in expect]
    res['forbid'] = [{'pattern': x.pattern, 'hits': all_matches(game, t0, x)} for x in forbid]
    check = subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'make_test_game.py'),
                            'check', '--out', game], capture_output=True, text=True)
    res['links'] = (check.stdout.strip().splitlines() or ['(no output)'])[-1]
    res.update({'exit_code': ended, 'close': how, 'ready': ready_hit, 'reporters': reporters, 'leftover': leftover,
                'seconds': round(time.time() - t0, 1)})
    problems = []
    if ended is not None:
        problems.append('the game ended by itself (exit code %d)' % ended)
    if ready and not ready_hit:
        problems.append('no ready line')
    problems += ['expected line missing: ' + x['pattern'] for x in res['expect'] if not x['hit']]
    problems += ['forbidden line present: %s (%s:%d)' % (x['pattern'], x['hits'][0]['file'], x['hits'][0]['line'])
                 for x in res['forbid'] if x['hits']]
    if reporters:
        problems.append('a crash reporter was open')
    if leftover or how.startswith('STILL'):
        problems.append('the game did not close')
    if check.returncode != 0:
        problems.append('link check failed: ' + res['links'])
    res['problems'] = problems
    res['result'] = 'FAIL' if problems else 'PASS'
    with open(os.path.join(out, 'start_check.json'), 'w', encoding='utf-8') as f:
        json.dump(res, f, indent=1)
    for x in res['expect']:
        print('  expect %-50s %s' % (x['pattern'][:50], ('%s:%d' % (x['hit']['file'], x['hit']['line'])) if x['hit'] else 'MISSING'))
    for x in res['forbid']:
        print('  forbid %-50s %s' % (x['pattern'][:50], ('PRESENT %s:%d %s' % (x['hits'][0]['file'], x['hits'][0]['line'],
                                                                              x['hits'][0]['text'][:120])) if x['hits'] else 'absent'))
    print('  ' + res['links'])
    for p in problems:
        print('  PROBLEM: ' + p)
    print('START_CHECK=%s (%d logs in %s)' % (res['result'], len(logs), out))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
