"""Ragdoll set of the night runner: V is thrown down by a hit and stands up again (set "ragdoll", not part of "all").

Every case is one hit: the test entry Game.UTPPRagdollDebugHit(dirDeg, speed) (the episode path of a car hit without a car:
0 = from in front, 90 = from the left, 270 = from the right, 180 = from behind), or for the last case the game's own hit event
(OnCarHitPlayer) queued with a scripted car. The cases differ in the direction and in what V does at the hit: standing, fists
drawn, sprinting. A case is judged from the UTPP log lines after its RGRUN mark: the episode begins, the get-up begins and ends
with "getup done", and none of the failure lines appears. Between the cases V is put back at the start point (night.py
keep_near_home) after the get-up has ended.

The set needs ragdoll.enabled = true (read, never set; pass --option ragdoll.enabled=on while the default is off) and the
ragdoll archives in the game: without them the game plays its own knockdown and every case is SKIP with that reason.

With --ragdoll-metric the continuous body trace is switched on around the cases (put back afterwards) and the get-up metric
(tools/ragdoll/getup_metric.py, through bt_getup.py) runs on every case window. The same step works on any finished run:

  python -I Source\\tools\\gametest\\night.py --go --background --body male --set ragdoll --option ragdoll.enabled=on
  python -I Source\\tools\\gametest\\night.py --dry-run --set ragdoll
  python -I Source\\tools\\gametest\\bt_getup.py run --dir <game>\\red4ext\\logs --log <utpp-*.log> --out <folder>
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
import threading
import time
from contextlib import nullcontext
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from gt_input import file_size, read_since  # noqa: E402

SET_NAME = 'ragdoll'
PARTS: list[str] = []              # no pad parts of scenarios.json: the macro drives the pad itself
PLAIN_NAMES = (SET_NAME,)
HIT_SPEED = 12.0                   # m/s relative to V (the test entry clamps 1..40)
CASE_WAIT_S = 30.0                 # from the hit to the end line (the ragdoll lasts at most ~2.6 s, the get-up ~3 s)
STAND_S = 3.0                      # after the end line, before V is put back: longer than the metric window after the end line
                                   # (getup_metric.WINDOW_POST_S + 0.1 + bt_getup margin 0.5), so the teleport is not in its rows
CAR_QUEUE_S = 1.0                  # the hit event of the car case is queued this far ahead
CAR_DIST_M = 6.0                   # the scripted car stands this far from V
PAD_REFRESH_S = 0.1                # padd releases a non-neutral report that is not refreshed for 0.3 s (its watchdog)
SPRINT_MIN_M = 6.0                 # V must have run this far before the hit of a sprint case
TIME_LIMIT_S = 900.0
RUN_TAG, HIT_TAG, STAT_TAG, CAR_TAG, GOD_TAG, BT_TAG = 'RGRUN', 'RGHIT', 'RGSTAT', 'RGCAR', 'RGGOD', 'RGBT'

# ---------------------------------------------------------------------------------------------- cases
CASES = [
    {'key': 'front', 'dir': 0.0, 'item': 'empty', 'state': 'stand', 'kind': 'debug',
     'note': 'hit from in front (V is thrown backwards), standing'},
    {'key': 'left', 'dir': 90.0, 'item': 'empty', 'state': 'stand', 'kind': 'debug',
     'note': 'hit from the left, standing'},
    {'key': 'right', 'dir': 270.0, 'item': 'empty', 'state': 'stand', 'kind': 'debug',
     'note': 'hit from the right, standing'},
    {'key': 'back', 'dir': 180.0, 'item': 'empty', 'state': 'stand', 'kind': 'debug',
     'note': 'hit from behind (V falls forwards), standing'},
    {'key': 'front_fists', 'dir': 0.0, 'item': 'fists', 'state': 'stand', 'kind': 'debug',
     'note': 'hit from in front with the fists drawn'},
    {'key': 'front_sprint', 'dir': 0.0, 'item': 'empty', 'state': 'sprint', 'kind': 'debug',
     'note': 'hit from in front while sprinting'},
    {'key': 'back_sprint', 'dir': 180.0, 'item': 'empty', 'state': 'sprint', 'kind': 'debug',
     'note': 'hit from behind while sprinting (the usual way a car catches a runner)'},
    {'key': 'car_queue', 'dir': 0.0, 'item': 'empty', 'state': 'stand', 'kind': 'car',
     'note': "the game's own hit event (OnCarHitPlayer) queued with a scripted car; not a physical collision"},
]
CASE_KEYS = [c['key'] for c in CASES]
CASE_BY_KEY = {c['key']: c for c in CASES}

# ---------------------------------------------------------------------------------------------- log lines
RG_BEGIN = re.compile(r'\[utpp_ragdoll\] episode begin')
RG_START = re.compile(r'\[utpp_ragdoll\] start seq=(\d+) src=(\w+)')
RG_GETUP = re.compile(r'\[utpp_ragdoll\] getup begin seq=(\d+)')
RG_END = re.compile(r'\[utpp_ragdoll\] end seq=(\d+) why=(.*?) dt=([\d.]+)(.*)$')
RG_ABORT = re.compile(r'\[utpp_ragdoll\] abort seq=(\d+) phase=(\d+) why=(.*?) dt=')
RG_EPISODE_ABORT = re.compile(r'\[utpp_ragdoll\] episode abort')
RG_NO_COMPONENT = re.compile(r'no RagdollComponent')
RG_NO_EFFECT = re.compile(r'knockdown effect missing')
RG_IGNORED = re.compile(r'\[utpp_ragdoll\] hit ignored: (.*)')
GETUP_DONE = 'getup done'
STATUS_RE = re.compile(r'\bcomp=(\d)\b.*?\benabled=(\d)\b')
POS_RE = re.compile(r'\[night\] POS p=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+)')

# refusal texts of the test entry (UTPPRagdollDebugHit) that are no failure of the mod but a missing precondition
SKIP_REFUSALS = (('no RagdollComponent', 'no RagdollComponent on V: the ragdoll archives are not installed in the game'),
                 ('disabled', 'ragdoll.enabled is off'))
RETRY_REFUSALS = ('episode active', 'knockdown effect already applied', 'research probe episode active')


def echo_of(text: str | None, tag: str) -> tuple[bool | None, str]:
    """(ok, info) of the last '[night] <tag> ok=<true|false> <info>' line; (None, '') = no echo (command lost)."""
    found = ''
    for line in (text or '').splitlines():
        if f'[night] {tag} ok=' in line:
            found = line
    if not found:
        return None, ''
    info = found.split(f'[night] {tag} ok=', 1)[1]
    return info.startswith('true'), info.split(' ', 1)[1].strip() if ' ' in info else ''


# ---------------------------------------------------------------------------------------------- commands
def run_mark_cmd(key: str) -> str:
    return f"Game.UTPPLogLine('[night] {RUN_TAG} case={key}')"


def hit_cmd(key: str, dir_deg: float, speed: float = HIT_SPEED) -> str:
    """The case mark, then the test entry; echo '[night] RGHIT ok=<started> <answer of the entry>'."""
    return (run_mark_cmd(key) + f" local ok,r=pcall(function() return Game.UTPPRagdollDebugHit({dir_deg:.1f},{speed:.1f}) end) "
            f"Game.UTPPLogLine('[night] {HIT_TAG} ok='..tostring(ok and string.sub(tostring(r),1,7)=='started')..' '..tostring(r))")


def status_cmd() -> str:
    """Read-only: the ragdoll status of the mod; echo '[night] RGSTAT ok=<bool> ragdoll: phase=.. comp=<0|1> .. enabled=<0|1> ..'."""
    return ("local ok,e=pcall(function() return Game.UTPPRagdollStatus() end) "
            f"Game.UTPPLogLine('[night] {STAT_TAG} ok='..tostring(ok)..' '..tostring(e))")


def car_hit_cmd(key: str, speed_push: float = 6.0) -> str:
    """The case mark, then the game's own hit event queued CAR_QUEUE_S ahead with the car tagged by night.py (the scripted car
    spawned right before): the hit direction points from the car through V. Echo '[night] RGCAR ok=<queued> car=<bool>'."""
    import gt_night as gn
    return (run_mark_cmd(key) + " local car=false local ok,e=pcall(function() "
            "local v=Game.GetDynamicEntitySystem():GetTagged('" + gn.NIGHT_TAG + "')[1] local p=Game.GetPlayer() "
            "local a=v:GetWorldPosition() local b=p:GetWorldPosition() local dx=b.x-a.x local dy=b.y-a.y "
            "local l=math.sqrt(dx*dx+dy*dy) if l<0.01 then l=1 end dx=dx/l dy=dy/l car=true "
            f"local ev=OnCarHitPlayer.new() ev.hitDirection=Vector4.new(dx,dy,0,0) "
            f"ev.seperationImpulse=Vector4.new(dx*{speed_push:.1f},dy*{speed_push:.1f},1,0) ev.carId=v:GetEntityID() "
            f"Game.GetDelaySystem():DelayEvent(p,ev,{CAR_QUEUE_S:.1f},false) end) "
            f"Game.UTPPLogLine('[night] {CAR_TAG} ok='..tostring(ok)..' car='..tostring(car)..' '..tostring(e))")


GOD_ON_CMD = ("local ok,e=pcall(function() Game.GetGodModeSystem():AddGodMode(Game.GetPlayer():GetEntityID(), "
              f"gameGodModeType.Immortal, 'utpp_ragdoll_set') end) Game.UTPPLogLine('[night] {GOD_TAG} ok='..tostring(ok)..' on '..tostring(e))")
GOD_OFF_CMD = ("local ok,e=pcall(function() Game.GetGodModeSystem():RemoveGodMode(Game.GetPlayer():GetEntityID(), "
               f"gameGodModeType.Immortal, 'utpp_ragdoll_set') end) Game.UTPPLogLine('[night] {GOD_TAG} ok='..tostring(ok)..' off '..tostring(e))")
# the continuous body trace for the get-up metric: switched on only when it is not running yet, and mm.trace (the MOTION lines
# of the metric's M4) the same way; the owner flags are session variables of the CET Lua state
BT_ON_CMD = ("local ok,e=pcall(function() local c=GetMod('utpp_core') local st=tostring(Game.UTPPBodyPoseTraceStatus()) "
             "local was=(c and c.allLogs and c.allLogs.on==true) or st:find('active=1',1,true)~=nil local r='already running (left on)' "
             "UTPPRgBtOwned=false if not was then UTPPRgBtOwned=true r=tostring(Game.UTPPBodyPoseTraceContinuous(true)) end "
             "UTPPRgMmOwned=false if c and c.Effective('mm.trace')~=true then UTPPRgMmOwned=true c.Set('mm.trace',true,{noSave=true}) "
             f"r=r..' mmtrace=on' end return r end) Game.UTPPLogLine('[night] {BT_TAG} ok='..tostring(ok)..' on '..tostring(e))")
BT_OFF_CMD = ("local ok,e=pcall(function() if UTPPRgBtOwned then Game.UTPPBodyPoseTraceContinuous(false) UTPPRgBtOwned=false end "
              "if UTPPRgMmOwned then GetMod('utpp_core').Set('mm.trace',false,{noSave=true}) UTPPRgMmOwned=false end end) "
              f"Game.UTPPLogLine('[night] {BT_TAG} ok='..tostring(ok)..' off (only what the set switched on)')")


# ---------------------------------------------------------------------------------------------- pure judging
def parse_status(text: str | None) -> dict | None:
    """{'comp': bool, 'enabled': bool, 'text'} of the RGSTAT echo; None = no echo or not readable."""
    ok, info = echo_of(text, STAT_TAG)
    if not ok:
        return None
    m = STATUS_RE.search(info)
    if not m:
        return None
    return {'comp': m.group(1) == '1', 'enabled': m.group(2) == '1', 'text': info[:200]}


def preconditions(status: dict | None) -> tuple[bool, str]:
    """(ok, reason): the set needs ragdoll.enabled and the RagdollComponent on V (the archives); else a clear SKIP reason."""
    if status is None:
        return False, 'the ragdoll status of the mod is not readable (no RGSTAT echo: build without the ragdoll natives?)'
    if not status['enabled']:
        return False, 'ragdoll.enabled is off (pass --option ragdoll.enabled=on while it is off by default)'
    if not status['comp']:
        return False, 'no RagdollComponent on V: the ragdoll archives are not installed in the game (the game plays its own knockdown)'
    return True, ''


def hit_answer(text: str | None) -> dict:
    """The RGHIT echo: {'ok': True | False | None (lost), 'info', 'skip': reason | None, 'retry': bool}."""
    ok, info = echo_of(text, HIT_TAG)
    out = {'ok': ok, 'info': info, 'skip': None, 'retry': False}
    if ok is False:
        low = info.lower()
        for needle, why in SKIP_REFUSALS:
            if f'refused: {needle}'.lower() in low:
                out['skip'] = why
        out['retry'] = any(f'refused: {n}'.lower() in low for n in RETRY_REFUSALS)
    return out


def episode_of(text: str) -> dict:
    """The ragdoll episode lines of a log slice: begin count, the last start (seq, src), the get-up begins, the end lines (seq, why,
    rest) and every failure line."""
    ep: dict = {'begin': 0, 'start': None, 'getup': [], 'end': [], 'abort': [], 'episode_abort': 0, 'no_component': 0, 'no_effect': 0,
                'ignored': []}
    for line in text.splitlines():
        if RG_BEGIN.search(line):
            ep['begin'] += 1
        m = RG_START.search(line)
        if m:
            ep['start'] = (int(m.group(1)), m.group(2))
        m = RG_GETUP.search(line)
        if m:
            ep['getup'].append(int(m.group(1)))
        m = RG_END.search(line)
        if m:
            ep['end'].append({'seq': int(m.group(1)), 'why': m.group(2), 'rest': m.group(4)})
        m = RG_ABORT.search(line)
        if m:
            ep['abort'].append({'seq': int(m.group(1)), 'why': m.group(3)})
        if RG_EPISODE_ABORT.search(line):
            ep['episode_abort'] += 1
        if RG_NO_COMPONENT.search(line):
            ep['no_component'] += 1
        if RG_NO_EFFECT.search(line):
            ep['no_effect'] += 1
        m = RG_IGNORED.search(line)
        if m:
            ep['ignored'].append(m.group(1).strip())
    return ep


def finished(text: str) -> bool:
    """The earliest sure end of a case in its log slice: an end line, or an abort."""
    ep = episode_of(text)
    return bool(ep['end'] or ep['abort'] or ep['episode_abort'])


def judge(key: str, text: str, setup: dict | None = None) -> dict:
    """Verdict of case `key` from its log slice: {'verdict': PASS | FAIL | INVALID (the setup was not what the case needs),
    'checks': [{'check', 'found', 'need', 'ok'}], 'fails': [text of every failed check], 'seq': episode number or None}.
    `setup` = {'moved_m': metres V ran before the hit} for a sprint case (None: the setup is not judged, e.g. from a report)."""
    c = CASE_BY_KEY[key]
    ep = episode_of(text)
    seq, src = ep['start'] if ep['start'] else (None, None)
    want_src = 'carhit' if c['kind'] == 'car' else 'debug'
    ends = [e for e in ep['end'] if seq is not None and e['seq'] == seq]
    end = ends[-1] if ends else None
    checks = [
        {'check': 'episode begin (native layer took the body)', 'found': ep['begin'], 'need': 1, 'ok': ep['begin'] >= 1},
        {'check': f'start seq=N src={want_src}', 'found': int(src == want_src), 'need': 1, 'ok': src == want_src},
        {'check': 'getup begin of that episode', 'found': ep['getup'].count(seq) if seq is not None else 0, 'need': 1,
         'ok': seq is not None and seq in ep['getup']},
        {'check': f'end seq=N why={GETUP_DONE}', 'found': int(bool(end and end['why'] == GETUP_DONE)), 'need': 1,
         'ok': bool(end and end['why'] == GETUP_DONE)},
        {'check': 'get-up played by UTPP (end line getup=utpp)', 'found': int(bool(end and 'getup=utpp' in end['rest'])), 'need': 1,
         'ok': bool(end and 'getup=utpp' in end['rest'])},
        {'check': 'absent: episode abort', 'found': ep['episode_abort'], 'need': 0, 'ok': ep['episode_abort'] == 0},
        {'check': 'absent: abort seq=', 'found': len(ep['abort']), 'need': 0, 'ok': not ep['abort']},
        {'check': 'absent: no RagdollComponent', 'found': ep['no_component'], 'need': 0, 'ok': ep['no_component'] == 0},
        {'check': 'absent: knockdown effect missing', 'found': ep['no_effect'], 'need': 0, 'ok': ep['no_effect'] == 0},
        {'check': 'absent: hit ignored', 'found': len(ep['ignored']), 'need': 0, 'ok': not ep['ignored']},
    ]
    fails = []
    for ck in checks:
        if not ck['ok']:
            what = 'absent line found' if ck['check'].startswith('absent: ') else 'missing'
            fails.append(f'{what} {ck["found"]}/{ck["need"]}: {ck["check"]}')
    if ep['abort']:
        fails.append('abort reasons: ' + ', '.join(sorted({a['why'] for a in ep['abort']})))
    if end and end['why'] != GETUP_DONE:
        fails.append(f'the episode ended with why={end["why"]!r}')
    if ep['ignored']:
        fails.append('hit ignored: ' + ', '.join(sorted(set(ep['ignored']))))
    verdict = 'FAIL' if fails else 'PASS'
    if c['state'] == 'sprint' and setup is not None:
        moved = setup.get('moved_m')
        ok = moved is not None and moved >= SPRINT_MIN_M
        checks.append({'check': f'setup: V ran {SPRINT_MIN_M:.0f} m or more before the hit (moved {moved})', 'found': int(ok),
                       'need': 1, 'ok': ok, 'setup': True})
        if not ok:
            fails.append(f'setup wrong: V ran {moved} m before the hit, a sprint case needs {SPRINT_MIN_M:.0f} m')
            verdict = 'INVALID' if verdict == 'PASS' else verdict
    return {'verdict': verdict, 'checks': checks, 'fails': fails, 'seq': seq}


def moved_m(a: tuple | None, b: tuple | None) -> float | None:
    if not a or not b:
        return None
    return round(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5, 2)


def split_cases(text: str) -> dict:
    """{case key: its log slice} from a UTPP log text with RGRUN marks (a slice ends at the next mark; a repeated mark, e.g. a retry, replaces the earlier slice)."""
    out: dict = {}
    cur, buf = None, []
    rx = re.compile(r'\[night\] ' + RUN_TAG + r' case=(\w+)')
    for raw in text.splitlines():
        m = rx.search(raw)
        if m:
            if cur is not None:
                out.setdefault(cur, '\n'.join(buf))
            cur, buf = m.group(1), []
            continue
        if cur is not None:
            buf.append(raw)
    if cur is not None:
        out.setdefault(cur, '\n'.join(buf))
    return out


def report(paths) -> dict:
    """{case: verdict dict} from UTPP log files (oldest first); a case missing from the logs is absent."""
    text = ''
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as f:
            text += f.read() + '\n'
    return {k: judge(k, s) for k, s in split_cases(text).items() if k in CASE_BY_KEY}


# ---------------------------------------------------------------------------------------------- the get-up metric
def metric_command(python: str, log_dir: str, log_file: str, out_dir: str, snap: str | None = None) -> list[str]:
    cmd = [python, '-I', os.path.join(HERE, 'bt_getup.py'), 'run', '--dir', log_dir, '--log', log_file, '--out', out_dir]
    if snap:
        cmd += ['--snap', snap]
    return cmd


def read_metric_summary(out_dir: str) -> dict | None:
    p = os.path.join(out_dir, 'ragdoll_metric_summary.json')
    try:
        with open(p, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


# ---------------------------------------------------------------------------------------------- the macro
def _stamp(t: datetime) -> str:
    return t.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def _frame(stick: float, l3: bool):
    from gt_scenario import BUTTONS, Frame
    return Frame(0.0, (0.0, stick), (0.0, 0.0), 0.0, 0.0, BUTTONS['LS'] if l3 else 0)


def hold_frame(pad, guard, fr, seconds: float) -> None:
    """The frame held for `seconds`, sent again every PAD_REFRESH_S: one report would be released by the pad daemon after 0.3 s
    (the stick then drops back to neutral and V stops after a step)."""
    for _ in range(max(1, round(seconds / PAD_REFRESH_S))):
        pad.apply(fr)
        guard.wait(PAD_REFRESH_S)


class PadRefresh:
    """Keeps sending one frame from a thread while the caller does something else (the hit command through the file channel,
    sent without the pad so the console does not release it). Leaving the block stops the thread; the pad is not released here."""

    def __init__(self, pad, fr):
        self.pad, self.fr = pad, fr
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        while not self._stop.wait(PAD_REFRESH_S):
            try:
                self.pad.apply(self.fr)
            except Exception:  # noqa: BLE001 - a refused report (guard, daemon): the caller's release / the watchdog end the input
                return

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)


def sprint_up(night, pad, guard) -> None:
    """The stick forward, then L3 held as the playground cases do it (the game's sprint entry needs V already moving), then the
    stick alone: the sprint stays on. Every stage is refreshed (hold_frame). The pad is left as it is; the caller keeps refreshing
    it (PadRefresh) while the hit command goes out with pad=None so the console does not release it, and releases it afterwards."""
    hold_frame(pad, guard, _frame(1.0, False), 0.4)
    hold_frame(pad, guard, _frame(1.0, True), 0.7)
    hold_frame(pad, guard, _frame(1.0, False), 1.4)


def timeout_class(night):
    """night.py's ScenarioTimeout of the module the runner object lives in (night.py runs as __main__: importing it again would
    give another class)."""
    return sys.modules[type(night).__module__].ScenarioTimeout


def run_ragdoll_macro(night, pad, guard, plan, out: dict | None = None) -> dict:
    """The ragdoll cases, one hit each. `out` (the scenario record) is filled while it runs; returns `out` with 'verdict' PASS | FAIL |
    INVALID (every case that could be played had a wrong setup) | SKIP (ragdoll off / archives missing / status not readable),
    'fails', 'warnings', 'cases' (evidence per case)."""
    out = {} if out is None else out
    for key, empty in (('fails', []), ('invalid_fails', []), ('warnings', []), ('phase_windows', []), ('cases', {})):
        out.setdefault(key, empty)
    import gt_night as gn
    ScenarioTimeout = timeout_class(night)
    metric = bool(getattr(getattr(night, 'args', None), 'ragdoll_metric', False))
    ledger = getattr(night, 'settings', None)
    log_off0 = file_size(night.utpp_log) if night.utpp_log else 0
    entries: dict = {}
    snap_file = None
    try:
        text = night.console_verified(pad, guard, status_cmd(), lambda t: f'[night] {STAT_TAG} ok=' in t, 'ragdoll/status')
        ok, why = preconditions(parse_status(text))
        if not ok:
            out.update(verdict='SKIP', skip_reason=why)
            night.log(f'[ragdoll] skipped: {why}')
            return out
        if metric:
            snap_file = _metric_on(night, pad, guard, out, entries)
        for c in CASES:
            night.check_continue()
            _play_case(night, pad, guard, plan, c, out, ScenarioTimeout, gn)
    finally:
        _restore(night, pad, guard, entries, ledger)
    if out.get('verdict') == 'SKIP':
        return out
    if metric:
        if not _metric_run(night, out, log_off0, snap_file):
            out['invalid_fails'].append('get-up metric requested but not evaluated')
            out['metric_unevaluated'] = True
    played = [r for r in out['cases'].values() if r.get('verdict') in ('PASS', 'FAIL')]
    bad = [k for k, r in out['cases'].items() if r.get('verdict') == 'FAIL']
    out['fails'] += [f'{k}: ' + '; '.join(out['cases'][k]['fails']) for k in bad]
    if any(r.get('verdict') == 'INVALID' for r in out['cases'].values()):
        out['invalid_fails'] += [f'{k}: ' + '; '.join(r['fails'] or [r.get('reason', 'setup')])
                                 for k, r in out['cases'].items() if r.get('verdict') == 'INVALID']
    out['verdict'] = 'FAIL' if out['fails'] else ('PASS' if played and not out.get('metric_unevaluated') else 'INVALID')
    night.log(f'[ragdoll] {out["verdict"]}: ' + ', '.join(f'{k}={r.get("verdict")}' for k, r in out['cases'].items()))
    return out


def _restore(night, pad, guard, entries: dict, ledger) -> None:
    for name, (cmd, tag) in (('god', (GOD_OFF_CMD, GOD_TAG)), ('bt', (BT_OFF_CMD, BT_TAG))):
        entry = entries.get(name)
        if entry is None:
            continue
        try:
            txt = night.console_verified(pad, guard, cmd, lambda t, tag=tag: f'[night] {tag} ok=' in t, f'ragdoll/{name}_off')
            if ledger is not None and txt and f'[night] {tag} ok=true' in txt:
                ledger.mark_restored(entry)
        except Exception as e:  # noqa: BLE001 - the result must survive; the ledger restores it before the quit
            night.log(f'[ragdoll] {name} not put back: {type(e).__name__}')
    if getattr(night, 'pg_held', None):
        try:
            pad.release()
            night.pg_item_off(pad, guard, SET_NAME)
        except Exception as e:  # noqa: BLE001
            night.log(f'[ragdoll] the item was not put away: {type(e).__name__}')


def _metric_on(night, pad, guard, out: dict, entries: dict):
    """The body trace on (what it switched on, the ledger puts back) and the snapshot of the trace files before the cases."""
    snap = None
    try:
        snap = os.path.join(night.cycle_dir, 'ragdoll_bt_snapshot.json') if getattr(night, 'cycle_dir', None) else None
        r = subprocess.run([sys.executable, '-I', os.path.join(HERE, 'bt_getup.py'), 'snap', '--dir', night.args.log_dir, '--wait', '1.5'],
                           capture_output=True, text=True, timeout=60)
        if snap and r.returncode == 0 and r.stdout.strip():
            with open(snap, 'w', encoding='utf-8') as f:
                f.write(r.stdout.strip() + '\n')
        else:
            snap = None
    except (OSError, subprocess.SubprocessError) as e:
        out['warnings'].append(f'body-trace snapshot failed: {type(e).__name__}')
        snap = None
    txt = night.console_verified(pad, guard, BT_ON_CMD, lambda t: f'[night] {BT_TAG} ok=' in t, 'ragdoll/bt_on')
    ledger = getattr(night, 'settings', None)
    if ledger is not None:
        entries['bt'] = ledger.register('trace.bodyPose', 'off', 'continuous', SET_NAME, volatile=True, restore=(BT_OFF_CMD, BT_TAG))
    if not (txt and f'[night] {BT_TAG} ok=true' in txt):
        out['warnings'].append('the body trace could not be switched on: the get-up metric is not evaluable')
    return snap


def _metric_run(night, out: dict, log_off0: int, snap: str | None) -> bool:
    """The get-up metric on every case window of the log written since the set began (bt_getup.py run). True = evaluated."""
    try:
        if not night.utpp_log or not getattr(night, 'cycle_dir', None):
            out['warnings'].append('get-up metric: no log or no run folder')
            return False
        window = os.path.join(night.cycle_dir, 'ragdoll_log.txt')
        with open(window, 'w', encoding='utf-8') as f:
            f.write(read_since(night.utpp_log, log_off0))
        dest = os.path.join(night.cycle_dir, 'ragdoll_metric')
        cmd = metric_command(sys.executable, night.args.log_dir, window, dest, snap)
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
        for _ in range(2):          # the rows of the episode may not be flushed yet (exit 2): twice more, 15 s apart
            if r.returncode != 2:
                break
            time.sleep(15.0)
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
        summary = read_metric_summary(dest)
        out['metric'] = {'exit': r.returncode, 'summary': summary, 'dir': dest}
        night.log(f'[ragdoll] get-up metric exit {r.returncode}: ' + (json.dumps({k: v.get('overall') for k, v in summary['cases'].items()})
                                                                      if summary else r.stdout.strip()[-200:]))
        evaluated = bool(summary) and not any(v.get('overall') == 'ERROR' for k, v in summary['cases'].items() if k in out['cases'])
        if summary:
            for k, v in summary['cases'].items():
                if v.get('overall') == 'FAIL' and k in out['cases']:
                    out['cases'][k]['metric'] = v
                    out['fails'].append(f'{k}: get-up metric FAIL ({", ".join(v.get("failed", []))})')
        elif r.returncode == 2:
            out['warnings'].append('get-up metric: no usable body-trace CSV / log window (exit 2): not evaluated')
        return evaluated
    except (OSError, subprocess.SubprocessError) as e:
        out['warnings'].append(f'get-up metric failed to run: {type(e).__name__}: {e}')
        return False


def _setup_item(night, pad, guard, c: dict, rec: dict, ScenarioTimeout) -> str | None:
    """Fists in the hands by script (night.py pg_item_on, the same way the fists cases do it); None = ok, else why not. A failed
    request is not a miss of the playground (pg_misses is put back)."""
    misses, unusable = night.pg_misses, night.pg_unusable
    try:
        night.pg_item_on(pad, guard, f'{SET_NAME}_{c["key"]}', {'item': 'fists', 'group': SET_NAME}, rec)
        if not night.pg_item_still_held(pad, guard, f'{SET_NAME}_{c["key"]}', 'fists'):
            return 'the fists are not in the hands before the hit'
    except ScenarioTimeout as e:
        return str(e)
    finally:
        night.pg_misses, night.pg_unusable = misses, unusable
    return None


def _wait_end(night, guard, off: int, timeout: float) -> str:
    t_end = time.monotonic() + timeout
    text = ''
    while time.monotonic() < t_end:
        guard.wait(0.5)
        night.check_continue()
        text = read_since(night.utpp_log, off) if night.utpp_log else ''
        if finished(text):
            return text
    return text


def _play_case(night, pad, guard, plan, c: dict, out: dict, ScenarioTimeout, gn) -> None:
    key = c['key']
    rec = out['cases'].setdefault(key, {'note': c['note'], 'dir': c['dir'], 'item': c['item'], 'state': c['state']})
    night.log(f'[ragdoll] {key}: {c["note"]}')
    try:
        night.keep_near_home(pad, guard, plan, f'before ragdoll {key}')
    except ScenarioTimeout as e:
        night.log(f'[ragdoll] {key}: V not put back ({e}); the hit does not depend on the place')
    pad.release()
    if c['item'] == 'fists':
        why = _setup_item(night, pad, guard, c, rec, ScenarioTimeout)
        if why:
            rec.update(verdict='INVALID', reason=why, fails=[f'setup wrong: {why}'])
            night.log(f'[ragdoll] {key}: not played: {why}')
            return
    if c['state'] == 'sprint' and not night.use_file():
        rec.update(verdict='SKIP', reason='a sprint case needs the file command channel (the console would release the pad)', fails=[])
        night.log(f'[ragdoll] {key}: skipped ({rec["reason"]})')
        return
    god_entry = None
    if c['kind'] == 'car':
        god_entry = _car_setup(night, pad, guard, rec, out, gn)
        if rec.get('verdict'):
            return
    t0 = datetime.now()
    off = file_size(night.utpp_log)
    try:
        if c['state'] == 'sprint':
            sprint_up(night, pad, guard)
        for attempt in (1, 2):
            if c['kind'] == 'car':
                cmd, tag = car_hit_cmd(key), CAR_TAG
            else:
                cmd, tag = hit_cmd(key, c['dir']), HIT_TAG
            with (PadRefresh(pad, _frame(1.0, False)) if c['state'] == 'sprint' else nullcontext()):
                text = night.console_verified(None if c['state'] == 'sprint' else pad, guard, cmd, lambda t, tag=tag: f'[night] {tag} ok=' in t, f'ragdoll/{key}')
            if c['state'] == 'sprint':
                pad.release()
            if c['kind'] == 'car':
                ok, info = echo_of(text, CAR_TAG)
                if ok and 'car=true' in info:
                    break
                rec.update(verdict='INVALID', reason=f'the scripted car was not found or the hit event not queued ({info or "no echo"})',
                           fails=['setup wrong: no scripted car'])
                return
            ans = hit_answer(text)
            rec['answer'] = ans['info']
            if ans['ok']:
                break
            if ans['skip']:
                rec.update(verdict='SKIP', reason=ans['skip'], fails=[])
                night.log(f'[ragdoll] {key}: skipped ({ans["skip"]})')
                out['skipped_reason'] = ans['skip']
                return
            if ans['retry'] and attempt == 1:
                night.log(f'[ragdoll] {key}: {ans["info"]}: waiting for the previous episode, one more try')
                guard.wait(5.0)
                off = file_size(night.utpp_log)
                continue
            rec.update(verdict='INVALID' if ans['ok'] is None else 'FAIL', reason=ans['info'] or 'the hit command was lost',
                       fails=[f'the hit was not started: {ans["info"] or "no echo (command lost)"}'])
            night.log(f'[ragdoll] {key}: {rec["fails"][0]}')
            return
        text = _wait_end(night, guard, off, CASE_WAIT_S)
        guard.wait(STAND_S)
        text = read_since(night.utpp_log, off) if night.utpp_log else text
        setup = {}
        if c['state'] == 'sprint':
            moved = moved_before_hit(text)
            setup['moved_m'] = moved
            rec['moved_m'] = moved
        j = judge(key, text, setup)
        rec.update(verdict=j['verdict'], fails=j['fails'], checks=j['checks'], seq=j['seq'])
        out['phase_windows'].append({'label': f'ragdoll_{key}', 'start': _stamp(t0), 'end': _stamp(datetime.now())})
        night.log(f'[ragdoll] {key}: {j["verdict"]}' + (f' - {"; ".join(j["fails"])}' if j['fails'] else f' (seq {j["seq"]})'))
    finally:
        pad.release()
        if c['kind'] == 'car':
            _car_cleanup(night, pad, guard, god_entry)
        if c['item'] == 'fists' and getattr(night, 'pg_held', None):
            night.pg_item_off(pad, guard, f'{SET_NAME}_{key}')


def moved_before_hit(text: str) -> float | None:
    """Metres V ran from the first position line of a case slice to the last one before the hit (the RGRUN mark is written by the
    hit command itself, so the lines before it are the run-up). None = fewer than two position lines (NightAuto off)."""
    pts = []
    for line in text.splitlines():
        if f'[night] {RUN_TAG} ' in line or '[utpp_ragdoll] start seq=' in line:
            break
        m = POS_RE.search(line)
        if m:
            pts.append((float(m.group(1)), float(m.group(2))))
    return moved_m(pts[0], pts[-1]) if len(pts) >= 2 else None


def _car_setup(night, pad, guard, rec: dict, out: dict, gn):
    """The scripted car 6 m from V (night.py's codeware spawn), V immortal for the hit (a real hit hurts); returns the ledger entry
    of the god mode. rec['verdict'] is set when the setup failed."""
    pos = None
    try:
        pos = night.poll_pos(guard)
    except Exception:  # noqa: BLE001 - ScenarioTimeout: no position
        pos = None
    if not pos or not pos.get('p'):
        rec.update(verdict='INVALID', reason='V position not read: no place for the scripted car', fails=['setup wrong: no position'])
        return None
    x, y, z = pos['p'][:3]
    at = (x + CAR_DIST_M, y, z)
    txt = night.console_verified(pad, guard, gn.spawn_codeware_at_cmd(at, 90.0), lambda t: '[night] SPAWN codeware ok=' in t,
                                 'ragdoll/car')
    if not txt or '[night] SPAWN codeware ok=true' not in txt:
        rec.update(verdict='SKIP', reason='the scripted car could not be spawned', fails=[])
        night.log('[ragdoll] car_queue: skipped (the scripted car could not be spawned)')
        return None
    guard.wait(float(getattr(night.args, 'spawn_wait', 2.0) or 2.0))
    ledger = getattr(night, 'settings', None)
    entry = None
    if ledger is not None:
        entry = ledger.register('player.godmode', 'off', 'immortal', SET_NAME, volatile=True, restore=(GOD_OFF_CMD, GOD_TAG))
    night.console_verified(pad, guard, GOD_ON_CMD, lambda t: f'[night] {GOD_TAG} ok=' in t, 'ragdoll/god_on')
    return entry


def _car_cleanup(night, pad, guard, entry) -> None:
    try:
        txt = night.console_verified(pad, guard, GOD_OFF_CMD, lambda t: f'[night] {GOD_TAG} ok=' in t, 'ragdoll/god_off')
        if entry is not None and txt and f'[night] {GOD_TAG} ok=true' in txt:
            night.settings.mark_restored(entry)
        night.console(pad, guard, [__import__('gt_night').DESPAWN_CMD])
    except Exception as e:  # noqa: BLE001
        night.log(f'[ragdoll] car cleanup: {type(e).__name__}: {e}')


# ---------------------------------------------------------------------------------------------- dry run
def dry_run_lines(scenarios: dict | None = None) -> list[str]:
    lines = [f'== {SET_NAME}: V is hit and stands up again (not in "all"; one hit per case, the test entry Game.UTPPRagdollDebugHit)',
             '   needs   : ragdoll.enabled true (read; --option ragdoll.enabled=on) and the ragdoll archives (RagdollComponent on V); '
             'else the whole set is SKIP with that reason',
             f'   per case: keep_near_home (playground: home, facing the camera), item / sprint setup, mark "[night] {RUN_TAG} case=<key>" '
             f'+ the hit in one command, wait for the end line (up to {CASE_WAIT_S:.0f} s), {STAND_S:.0f} s standing, judge',
             '   proof   : "[utpp_ragdoll] episode begin", "start seq=N src=debug|carhit", "getup begin seq=N", '
             '"end seq=N why=getup done ... getup=utpp"; absent: "episode abort", "abort seq=", "no RagdollComponent", '
             '"knockdown effect missing", "hit ignored"',
             f'   sprint  : stick forward, L3 held 0.7 s, then the hit through the file command channel with the pad held; INVALID when V '
             f'ran less than {SPRINT_MIN_M:.0f} m',
             '   metric  : --ragdoll-metric = body trace on around the cases + bt_getup.py run (tools/ragdoll/getup_metric.py) on each '
             'case window']
    for c in CASES:
        lines.append(f'   {c["key"]:13}: ' + ('car event queued ' + f'{CAR_QUEUE_S:.0f} s ahead with a scripted car {CAR_DIST_M:.0f} m away, V immortal for it'
                                              if c['kind'] == 'car' else f'dir {c["dir"]:.0f} deg, {HIT_SPEED:.0f} m/s')
                     + f', item {c["item"]}, {c["state"]}: {c["note"]}')
    return lines


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == '--report':
        res = report(argv[1:])
        for k in CASE_KEYS:
            if k in res:
                print(f'{k:14} {res[k]["verdict"]}' + (f' - {"; ".join(res[k]["fails"])}' if res[k]['fails'] else ''))
        return 1 if any(r['verdict'] == 'FAIL' for r in res.values()) else 0
    print('\n'.join(dry_run_lines()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
