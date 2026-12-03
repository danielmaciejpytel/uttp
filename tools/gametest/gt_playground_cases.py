"""Test-playground cases of the in-game harness: vaults, jump-ups and climbs over the playground boxes, a sprint past a pillar
(camera side relief) and three fists cases on the open ground (night.py sets playground_traversal, playground_fists and
playground = both). Pure data and pure functions; night.py plays them (Night.playground_case). The set playground_video replays
the situations of a reference recording with each item in hand (empty, fists, pistol), a side camera for filming, and hood slides
over a parked car; case_clips.py cuts a 1x clip of each case from the run's recording.

Per case night.py: teleports V to the case start facing along the course, turns the camera along the course, teleports again
(the camera pulses leave V where she started), rotates the left stick by the remaining camera error (movement is camera relative),
puts the case's item in V's hands by script (fists, pistol; a playground_video case keeps it for the next case with the same
item), marks the start in the UTPP log ("[night] PGRUN case=<name>"), plays the pad
scenario of scenarios_playground.json and judges the case from the UTPP log lines after the mark (judge(): every proof regex
found at least its count, no 'absent' regex found, plus the facing check of f01, the one-jump-clip check of t05 and the finished-tail check of t07). The proof
lines are diagnostic log lines: without --diag night.py sets them to 'until' around each block of cases only; an explicit
--diag other than until is refused. No clear-path walk, blocked repeat or wheel recovery for them.

  python -I Source\\tools\\gametest\\gt_playground_cases.py --write               regenerate scenarios_playground.json from CASES
  python -I Source\\tools\\gametest\\gt_playground_cases.py --check               starts / courses / press windows against the layout
  python -I Source\\tools\\gametest\\gt_playground_cases.py --report <log> [...]  proofs per case from UTPP log files (oldest first)

Positions: world x, y; the third start value is the height of the standing surface above the playground floor (the anchor z of
playground_sites.json). Yaw: 0 = +Y, counter-clockwise. Run-ups: capsule trails of virtual pad runs on the playground.
"""
from __future__ import annotations

import json
import math
import os
import re
import sys
from dataclasses import replace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gt_playground as gpg  # noqa: E402

SCENARIO_FILE = os.path.join(HERE, 'scenarios_playground.json')
BASE_SCENARIO_FILE = os.path.join(HERE, 'scenarios.json')
PREFIX = 'pg_'
OPEN_CENTRE = (1537.96, 2185.95)          # open ground, no box within OPEN_RADIUS m (checked by check_layout)
OPEN_RADIUS = 14.5
CAMERA_TOL_DEG = 3.0                      # camera alignment along the course
CAMERA_MAX_DEG = 10.0                     # remaining error above this after the alignment: the case is not played
START_TOL_M = 0.35                        # V within this of the start after the teleport (horizontal and vertical)
TELEPORT_LIFT_M = 0.05
SETTLE_S = 1.0                            # log flush after the pad input
CAM_BOOM_M = 2.95                         # camera distance behind V (the fixed camera profile; camTrace dist=)
PREP_S = 60.0                             # added to the scenario time limit: teleports, camera pulses, fists request

# The options the cases rely on, as the menu registers them by default. night.py reads them (never sets them) before the first
# case of a cycle: a key the build lacks = every case SKIP, a key at another value = each case SKIP (config_mismatch);
# --playground-options-warn turns both into a WARNING line. The runner's own session settings plan is not changed by it.
EXPECTED = {
    'traversal.finishClip': True, 'traversal.obstacleContact': True, 'camera.sideRelief': True,
    'bodyturn.meleeFreeStrike': True, 'bodyturn.meleeStrikeTurn': True,
    'traversal.obstacleReach': True, 'traversal.dropVault': True, 'traversal.jumpStartGround': True,
    'traversal.rejectedFallback': True, 'mm.steadyAirPicks': True, 'mm.fastTurnExit': True, 'traversal.noClipVault': True,
    'camera.vaultRise': 0.6, 'camera.collision': True,
    'melee.fullBody': True, 'melee.guard': True, 'melee.guardFullBody': True, 'melee.aimTilt': True,
    'bodyturn.shooterMode': False, 'camera.side': 1, 'animation.pack': 'utpp',
}

# ---------------------------------------------------------------------------------------------- pad input of the cases
JOG = [[0, 0, 0], [0.4, 0, 1]]
SPRINT = [[0, 0, 0], [0.15, 0, 1]]        # + L3 at 0.3
WALK = [[0, 0, 0], [0.3, 0, 0.5]]         # stick 0.5 = walk
# L3 is held 0.6 s: the game's sprint entry reads the button as held (its value > 0) and needs V already moving
# (>= 0.5 m/s) with the stick past 0.9; a 0.12 s tap while V still accelerates from a stand was lost (no sprint at all)
L3 = {'t': 0.3, 'button': 'LS', 'hold': 0.6}
# measured run-ups: TRAIL[kind] = (pad lag s, [(s after the first motion, m)], steady m/s after the last point)
TRAIL = {
    'jog': (0.2, [(0, 0), (0.2, 0.13), (0.4, 0.41), (0.6, 0.84), (0.8, 1.42), (1.0, 2.17), (1.2, 2.91), (1.4, 3.68),
                  (1.6, 4.46)], 3.85),
    'sprint': (0.11, [(0, 0), (0.2, 0.13), (0.4, 0.42), (0.6, 1.0), (0.8, 1.77), (1.0, 2.87), (1.2, 4.12), (1.4, 5.45)], 7.0),
    'walk': (0.29, [(0, 0), (0.2, 0.13), (0.4, 0.41), (0.6, 0.75), (0.8, 1.08), (1.0, 1.40)], 1.62),
}


def run_up(kind: str, t: float) -> float:
    """Capsule distance (m) from the start at pad time t of the approach step."""
    lag, pts, v = TRAIL[kind]
    s = max(0.0, t - lag)
    for (s0, d0), (s1, d1) in zip(pts, pts[1:]):
        if s <= s1:
            return d0 + (d1 - d0) * (s - s0) / (s1 - s0)
    return pts[-1][1] + v * (s - pts[-1][0])


def still(name, dur, lt=0, **extra):
    return dict({'name': name, 'duration': dur, 'interp': 'linear', 'ls': [[0, 0, 0]], 'rs': [[0, 0, 0]],
                 'lt': [[0, lt]], 'rt': [[0, 0]], 'metrics': False}, **extra)


def moving(ramp, presses, release, hold=0.12, sprint=False):
    """Run-up with an A press at every time in `presses`; the stick is let go at `release` s (0.15 s ramp); 3 s after."""
    mag = ramp[-1][2]
    buttons = ([dict(L3)] if sprint else []) + [{'t': t, 'button': 'A', 'hold': hold} for t in presses]
    return [still('settle', 1.5),
            {'name': 'approach', 'duration': release, 'interp': 'linear', 'ls': ramp, 'buttons': buttons, 'metrics': False},
            {'name': 'release', 'duration': 3.0, 'interp': 'linear', 'ls': [[0, 0, mag], [0.15, 0, 0]], 'metrics': False}]


def standing(release=1.2):
    """Stand, then the stick forward and A in the same instant."""
    return [still('settle', 2.0),
            {'name': 'jump', 'duration': release, 'interp': 'linear', 'ls': [[0, 0, 0], [0.28, 0, 0], [0.3, 0, 1]],
             'buttons': [{'t': 0.3, 'button': 'A', 'hold': 0.35}], 'metrics': False},
            {'name': 'release', 'duration': 3.5, 'interp': 'linear', 'ls': [[0, 0, 1], [0.15, 0, 0]], 'metrics': False}]


def taps(*starts, length=0.15):
    """RT taps (step interpolation)."""
    keys = [[0, 0]]
    for t in starts:
        keys += [[t, 1], [round(t + length, 3), 0]]
    return {'keys': keys, 'interp': 'step'}


def draw_step():
    """The fists were requested by script before; one RT tap raises them."""
    return {'name': 'draw', 'duration': 2.0, 'interp': 'linear', 'ls': [[0, 0, 0]], 'rs': [[0, 0, 0]], 'lt': [[0, 0]],
            'rt': taps(0.1), 'metrics': False}


def punch_toward_camera():
    return [still('settle', 1.0), draw_step(),
            # stick back = toward the camera (movement is camera relative); three punches once V has turned and runs
            {'name': 'run_back', 'duration': 3.6, 'interp': 'linear', 'ls': [[0, 0, 0], [0.4, 0, -1]], 'lt': [[0, 0]],
             'rt': taps(1.5, 2.2, 2.9), 'metrics': False},
            {'name': 'release', 'duration': 2.5, 'interp': 'linear', 'ls': [[0, 0, -1], [0.15, 0, 0]], 'rt': [[0, 0]],
             'metrics': False}]


def run_then_strike(run_s=3.8, strikes=(3.0,)):
    """Fists drawn (the draw tap is a strike of its own), then a jog along the course with the guard stance up and RT taps
    while running; the first running strike comes long after the draw strike has ended."""
    return [still('settle', 1.0), draw_step(), still('guard_up', 1.5),
            {'name': 'run', 'duration': run_s, 'interp': 'linear', 'ls': [[0, 0, 0], [0.4, 0, 1]], 'lt': [[0, 0]],
             'rt': taps(*strikes), 'metrics': False},
            {'name': 'release', 'duration': 2.5, 'interp': 'linear', 'ls': [[0, 0, 1], [0.15, 0, 0]], 'rt': [[0, 0]],
             'metrics': False}]


def stand_strikes(strikes=(0.5, 1.6, 2.7)):
    """Fists drawn (the draw tap is a strike of its own), standing in the guard, three standing strikes with the guard between them,
    then a walk off forward out of the guard stance."""
    return [still('settle', 1.0), draw_step(), still('guard', 2.0),
            dict(still('strikes', 3.6), rt=taps(*strikes)), still('guard_after', 1.5),
            {'name': 'walk_off', 'duration': 2.5, 'interp': 'linear', 'ls': [[0, 0, 0], [0.3, 0, 0.5]], 'rs': [[0, 0, 0]],
             'lt': [[0, 0]], 'rt': [[0, 0]], 'metrics': False},
            {'name': 'release', 'duration': 1.5, 'interp': 'linear', 'ls': [[0, 0, 0.5], [0.15, 0, 0]], 'rt': [[0, 0]],
             'metrics': False}]


def block_orbit():
    def orbit(name, dur, rx):
        return {'name': name, 'duration': dur, 'interp': 'linear', 'ls': [[0, 0, 0]], 'lt': [[0, 1]], 'rt': [[0, 0]],
                'rs': [[0, 0, 0], [0.15, rx, 0], [dur - 0.15, rx, 0], [dur, 0, 0]], 'metrics': False}

    def raise_block(name):
        return {'name': name, 'duration': 1.5, 'interp': 'linear', 'ls': [[0, 0, 0]], 'rs': [[0, 0, 0]],
                'lt': [[0, 0], [0.1, 1]], 'rt': [[0, 0]], 'metrics': False}

    def lower_block(name):
        return {'name': name, 'duration': 1.5, 'interp': 'linear', 'ls': [[0, 0, 0]], 'rs': [[0, 0, 0]],
                'lt': [[0, 1], [0.1, 0]], 'rt': [[0, 0]], 'metrics': False}

    return [still('settle', 1.0), draw_step(),
            raise_block('block_1'), orbit('orbit_right_1', 1.5, 0.7), still('pause_1', 1.0, lt=1),
            orbit('orbit_left_1', 2.6, -0.7), still('pause_2', 1.0, lt=1), lower_block('lower_1'),
            raise_block('block_2'), orbit('orbit_left_2', 1.5, -0.7), still('pause_3', 1.0, lt=1),
            orbit('orbit_right_2', 2.6, 0.7), still('pause_4', 1.0, lt=1), lower_block('lower_2')]


def block_walk():
    return [still('settle', 1.0), draw_step(),
            {'name': 'block', 'duration': 1.5, 'interp': 'linear', 'ls': [[0, 0, 0]], 'rs': [[0, 0, 0]],
             'lt': [[0, 0], [0.1, 1]], 'rt': [[0, 0]], 'metrics': False},
            # walk magnitude 0.5: forward, then right, then back, block held all the way
            {'name': 'walk', 'duration': 6.3, 'interp': 'linear', 'lt': [[0, 1]], 'rt': [[0, 0]], 'rs': [[0, 0, 0]],
             'ls': [[0, 0, 0], [0.3, 0, 0.5], [2.3, 0, 0.5], [2.5, 0.5, 0], [4.3, 0.5, 0], [4.5, 0, -0.5],
                    [6.1, 0, -0.5], [6.3, 0, 0]], 'metrics': False},
            still('stand_in_block', 2.0, lt=1),
            {'name': 'lower', 'duration': 1.5, 'interp': 'linear', 'ls': [[0, 0, 0]], 'lt': [[0, 1], [0.1, 0]],
             'rt': [[0, 0]], 'metrics': False}]


# ---------------------------------------------------------------------------------------------- cases
ITEMS = ('empty', 'fists', 'pistol')    # what V holds during a case (night.py pg_item_on); a rifle is not offered: the
#                                         playground site has one ranged weapon only (playground_sites.json "weapon", a handgun)


def case(key, kind, start, yaw, steps, note, proof, *, speed=None, faces=(), release=None, end_limit=None,
         presses=0, rt_taps=0, absent=(), travel=(), cam_back=False, group=None, clear=None, item=None, cam_side=None,
         film=None, hold_yaw=None, requires=None, car=None, label=None, fresh_item=False):
    """start = (world x, world y, standing surface height above the playground floor); yaw: 0 = +Y, counter-clockwise.
    faces = [(world y of a front face the case jumps at, depth of that box along y, planned press time)].
    proof = [(regex over the case's log lines, minimum count)]; absent = regexes that must not appear.
    travel = extra world points the case walks through (open-ground cases).
    cam_back = the camera looks back along the course (V runs toward the camera: stick back, keyboard S).
    cam_side = camera yaw minus course yaw (deg, counter-clockwise like every game yaw): the camera looks at V from the side
    (e.g. -80: the camera looks 80 deg to the right of the course and stands on V's left); cam_back is cam_side 180.
    group = 'feedback': a case of the set playground_feedback only; 'video': of the set playground_video only (neither is in
    playground_traversal / _fists / playground).
    clear = run-up length (m along the course, any yaw) that must be free of boxes before the obstacle (check_layout).
    item = what V holds (ITEMS; default fists for a fists case, else empty). film = where the situation was seen in a
    reference recording (optional, free text). hold_yaw = (n, world yaw, tol): from the n-th traversal start line to the
    hand-back V's yaw stays within tol deg of that yaw. requires = {option key: value} read once per cycle; another value = the case is SKIP.
    car = {'side': 'driver' | 'passenger'}: a hood slide over the parked playground car (spawned for the car cases).
    label = the caption of the case's film clip (case_clips.py; a local captions file may replace it). fresh_item = the item
    is requested again even when the previous case left it in V's hands (the case judges what happens right after it comes
    out)."""
    if cam_back and cam_side is not None:
        raise ValueError(f'{key}: cam_back and cam_side together')
    item = item or ('fists' if kind == 'fists' else 'empty')
    if item not in ITEMS:
        raise ValueError(f'{key}: item {item!r} not in {ITEMS}')
    return {'key': key, 'kind': kind, 'start': start, 'yaw': yaw, 'steps': steps, 'note': note, 'proof': list(proof),
            'speed': speed, 'faces': list(faces), 'release': release, 'end_limit': end_limit, 'presses': presses,
            'rt_taps': rt_taps, 'absent': list(absent), 'travel': list(travel),
            'cam_back': bool(cam_back), 'group': group, 'clear': clear, 'item': item,
            'cam_side': None if cam_side is None else float(cam_side), 'film': film, 'hold_yaw': hold_yaw,
            'requires': dict(requires or {}), 'car': car, 'label': label,
            'fresh_item': bool(fresh_item)}


PILLAR_STACK = 'LevelBlock_Traversable13.StaticMesh'   # the 4.5 m stack p01 sprints past (x <= 1581.8, y 2206.1 .. 2213.1)
PILLAR_PAST_Y = 2206.1                                  # world y of its far end: V must still run when she passes it
TAIL = (r'UTPP trav tail: start', 1)
CONTACT = (r'UTPP trav contact: depth=', 1)
# traversal.noClipVault: a game vault the mod would leave to the game's own slide is refused (DLL check line, verdict 0)
REFUSED = (r'UTPP trav check: action=9 .*verdict=0 ', 1)
# a game vault that started (refused or not, the check line is not a start)
VAULT_START = r'UTPP trav: action=9 '

CASES = [
    case('t01_chain_run', 'trav', (1580.90, 2182.25, 0.0), 0.0, moving(JOG, [1.8, 2.92, 3.93, 4.95], 5.9),
         'jog hurdle chain: four 1 m boxes 4 m apart (the last one from the 0.2 m step), presses about 1.1 s apart',
         [(r'UTPP trav: action=9 .*Hurdle_1_0_run', 4), (r'UTPP trav contact: depth=', 4), TAIL,
          (r'UTPP trav tail: end reason=', 1), (r'camera vault rise ON', 1)],
         speed='jog', faces=[(2188.10, 0.2, 1.8), (2192.10, 0.5, 2.92), (2196.10, 0.2, 3.93), (2200.10, 0.5, 4.95)],
         release=5.9, end_limit=2205.7, presses=4),
    case('t02_hurdle_walk', 'trav', (1580.80, 2184.75, 0.0), 0.0, moving(WALK, [1.85], 3.5),
         'walking hurdle over the first 1 m box',
         [(r'UTPP trav: action=9 .*v=1\.\d .*Hurdle_1_0_walk', 1), CONTACT, TAIL, (r'UTPP trav tail: end reason=', 1)],
         speed='walk', faces=[(2188.10, 0.2, 1.85)], release=3.5, end_limit=2191.7, presses=1),
    case('t03_hurdle_sprint', 'trav', (1582.85, 2205.00, 0.0), 160.0, moving(SPRINT, [1.3], 1.9, sprint=True),
         'sprint hurdle over the 1.2 m box from the north side, course 160',
         [(r'UTPP trav: action=9 h=1\.20 .*v=[678]\.\d .*Hurdle_1_0_run', 1), CONTACT], presses=1),
    case('t04_wall_stand', 'trav', (1580.90, 2208.50, 1.0), 0.0, standing(),
         '2.5 m wall from the 1 m platform, from a stand',
         [(r'UTPP trav: action=8 .*Climb_Start_2_5_stand\S*.*alt=jumpStart', 1), CONTACT], presses=1),
    case('t05_wall_run', 'trav', (1580.90, 2206.55, 1.0), 0.0, moving(JOG, [0.88], 1.9, 0.2),
         '2.5 m wall, running jump; the take-off clip must stay until the climb',
         [(r'MMAIR phase=TakeOff', 1), (r'UTPP trav: action=8 .*Climb_Start_2_5_run\S*.*alt=jumpStart', 1), CONTACT],
         presses=1),
    case('t06_platform_sprint', 'trav', (1581.10, 2201.00, 0.0), 0.0, moving(SPRINT, [1.16], 1.65, sprint=True),
         '1 m platform, sprint (held press, mantle)',
         [(r'hold start v=[678]\.', 1), (r'UTPP trav: action=8 .*Mantle_1_0_run', 1), CONTACT], presses=1),
    case('t07_drop_run', 'trav', (1580.80, 2209.55, 3.5), 0.0, moving(JOG, [1.23], 2.4),
         '1 m box with a 3.5 m drop behind, jog: vault into the drop; a release tail (traversal.dropVaultFinish, when the '
         'game ends its vault before the montage end) must play to the montage end, nothing cuts it',
         [(r'UTPP trav: action=9 .*decision=Vault .*drop=1', 1), (r'camera vault rise OFF .*drop (ahead|hidden)', 1)],
         presses=1, absent=[r'UTPP trav tail: end reason=(?!landed\b)']),
    case('p01_pillar_sprint', 'pillar', (1582.35, 2218.00, 0.0), 182.0, moving(SPRINT, [], 2.7, sprint=True),
         'sprint south past the 4.5 m stack (x <= 1581.8, y 2206.1..2213.1) on the shoulder side: camera side relief',
         [(r'camera side relief ON', 1), (r'camera side relief OFF \(smallest shoulder offset', 1)]),
    case('f01_punch_at_camera', 'fists', (1537.96, 2193.00, 0.0), 0.0, punch_toward_camera(),
         'fists, no enemy: run toward the camera and punch three times',
         [(r'MMMASK on reasons=0x[13] ', 2)], rt_taps=4, travel=[(1537.96, 2179.0)]),
    case('f02_block_orbit', 'fists', (1537.96, 2185.95, 0.0), 0.0, block_orbit(),
         'fists: two standing blocks, the camera orbits right then left, then left then right',
         [(r'MMMELEEFULL on why=on .* state=(8|10) ', 2), (r'MMMELEEFULL off why=turn', 2),
          (r'UTPP MOTION .*clip=\d+:M_Neutral_Stand_Turn', 1)],
         rt_taps=1),
    case('f03_block_walk', 'fists', (1537.96, 2183.00, 0.0), 0.0, block_walk(),
         'fists: walk in block forward, right and back, then stand in block',
         [(r'MMMELEEFULL on why=on .* state=(8|10) ', 2), (r'MMMELEEFULL off why=speed', 1),
          (r'UTPP MOTION .*clip=\d+:\S*Walk', 1)],
         rt_taps=1, travel=[(1537.96, 2187.0), (1541.0, 2187.0), (1541.0, 2183.5)]),
    # the same jog hurdle with the camera ahead (stick forward, W) and behind (V runs toward the camera, S)
    case('t08_hurdle_jog_fwd', 'trav', (1580.90, 2182.25, 0.0), 0.0, moving(JOG, [1.8], 2.7),
         'jog hurdle over the first 1 m box, camera behind V (stick forward / W)',
         [(r'UTPP trav: action=9 .*Hurdle_1_0_run', 1), CONTACT],
         speed='jog', faces=[(2188.10, 0.2, 1.8)], release=2.7, end_limit=2191.7, presses=1),
    case('t09_hurdle_jog_back', 'trav', (1580.90, 2182.25, 0.0), 0.0, moving(JOG, [1.8], 2.7),
         'jog hurdle over the first 1 m box running toward the camera (stick back / S)',
         [(r'UTPP trav: action=9 .*Hurdle_1_0_run', 1), CONTACT],
         speed='jog', faces=[(2188.10, 0.2, 1.8)], release=2.7, end_limit=2191.7, presses=1, cam_back=True),
    # set playground_feedback: the situations of a player session (start, course and speed taken from its capsule trail);
    # the proofs only show that the situation happened, the options are compared from the logs
    case('u01_wide_block_sprint', 'trav', (1574.92, 2209.19, 0.0), -107.0, moving(SPRINT, [1.16], 1.65, sprint=True),
         'sprint at the 1 m box that is 2 m deep along the course (obliquely, course -107): the game vault (its slide would '
         'pass through the box) is refused and V climbs onto the box',
         [REFUSED, (r'UTPP trav: action=8 .*decision=Mantle', 1)], presses=1, group='feedback', clear=4.6,
         absent=[VAULT_START]),
    case('u02_oblique_jog', 'trav', (1577.65, 2204.32, 0.0), -138.0, moving(JOG, [1.53], 2.7),
         'jog obliquely (42 deg off the face normal) at the 1.2 m box, 0.5 m deep: the game reports it wider than it is '
         '(traversal.trueDepthVault on: hurdle; off: the game vault is refused and V climbs)',
         [(r'UTPP trav(?: check)?: action=9 .*decision=', 1)], presses=1, group='feedback', clear=4.4),
    case('u02_corner_sprint', 'trav', (1583.75, 2212.12, 0.0), 158.0, moving(SPRINT, [1.25], 1.9, sprint=True),
         'sprint very obliquely (68 deg) at the side of the 1 m box beside the 3.5 m stack: reported wide, the game vault '
         'is refused (no slide through the box)',
         [(r'UTPP trav(?: check)?: action=9 .*decision=', 1)], presses=1, group='feedback', clear=4.0),
    case('u03_stand_hurdle_back', 'trav', (1581.00, 2199.50, 0.2), 0.0, standing(),
         'stand hurdle over the 1.2 m box from the 0.2 m step toward the camera (stick back / S)',
         [(r'UTPP trav: action=9 .*v=0\.\d .*decision=', 1)], presses=1, cam_back=True, group='feedback', clear=0.2),
    case('u04_mantle_climb_jog', 'trav', (1581.10, 2201.00, 0.0), 0.0, moving(JOG, [1.63, 3.03], 4.9, hold=0.2),
         'jog: mantle onto the 1 m platform, then climb the 2.5 m stack on it, stick held after the climb',
         [(r'UTPP trav: action=8 .*decision=', 2)], presses=2, group='feedback', clear=4.7),
    case('u05_drop_vault_sprint', 'trav', (1572.80, 2198.60, 2.5), 0.0, moving(SPRINT, [1.25], 1.9, sprint=True),
         'sprint on the 2.5 m platform over its 1 m edge wall into the drop',
         [(r'UTPP trav: action=9 .*decision=Vault .*drop=1', 1)], presses=1, group='feedback', clear=4.85),
    case('u06_run_strike', 'fists', (1537.96, 2176.50, 0.0), 0.0, run_then_strike(),
         'fists: jog with the guard stance up and strike while running (the draw tap is a strike too, hence 2)',
         [(r'MMMASK on reasons=0x[13] ', 2)], rt_taps=2, travel=[(1537.96, 2190.0)], group='feedback'),
    case('u07_stand_strikes', 'fists', (1537.96, 2176.50, 0.0), 0.0, stand_strikes(),
         'fists: stand in the guard stance, three standing strikes, then walk off forward (melee.guardFullBody: the legs keep '
         'the guard stance through the strikes, a step into it and out of it, no foot slide)',
         # the guard stance engages: the full-body legs in PSM melee Idle (state 2) with the guard on; the guard itself turns on
         # once while the fists are drawn (before the case window), so the case checks it does not toggle with the pose owner
         [(r'MMMELEEFULL on why=on .* state=2 .* guard=1\b', 1)], absent=[r'MMGUARD off why=owner'], rt_taps=4,
         travel=[(1537.96, 2179.5)], group='feedback',
         requires={'melee.guardFullBody': True}),
]


# ---------------------------------------------------------------------------------------------- set playground_video
# The situations of a reference recording, each with the item V held there and, for an obstacle, also with the two other items (traversal is tested with empty hands, fists and a weapon). The
# camera looks at V from the side where the course allows it (the clip script crops on V); the hurdle-flip situations keep
# the camera of the recording (V runs toward it), because the flip turns V onto the camera yaw.
RELEASED = r'UTPP trav: released to game animation \(detail=9\)'     # the game's own slide (non-vehicle obstacle)
CLIMB_INSTEAD = (r'UTPP trav check: action=9 .*game vault refused -> climb', 1)
MANTLE = (r'UTPP trav: action=8 .*decision=Mantle .*result=Ok\(', 1)
CAR_AT = (1600.0, 2176.0)          # the site's car lane (playground_sites.json car.at), car yaw CAR_YAW: it faces -X
CAR_YAW = 90.0
HOOD_LON = 1.5                     # m ahead of the car centre: where V crosses the hood (planned; the crossing is logged)
CAR_SIDE_FACE_M = 1.0              # half width of the car (the side face V runs at)
CAR_PROOF = (r'UTPP trav: action=9 .*kind=1 .*decision=HoodSlide .*result=Ok\(', 1)   # the mod's hood slide (any montage)
CAR_OK = r'UTPP trav: action=9 .*kind=1 .*result=Ok\('
CAR_REFUSED = (r'UTPP trav check: action=9 .*kind=1 .*verdict=0', 1)  # no slide fits: the game's vault refused (it climbs)
TRUE_DEPTH = {'traversal.trueDepthVault': True}
KEEP_FACING = {'traversal.keepFacing': True}
DROP_FINISH = {'traversal.dropVaultFinish': True}
HOOD_SLIDE = {'traversal.hoodSlide': True}
REQUIRED_KEYS = sorted({**TRUE_DEPTH, **KEEP_FACING, **DROP_FINISH, **HOOD_SLIDE})   # every key a case may require


def press_at(kind: str, dist: float) -> float:
    """Pad time (s, 2 decimals) at which the run-up of `kind` has covered `dist` m (inverse of run_up)."""
    t = 0.0
    while run_up(kind, t) < dist:
        t += 0.01
    return round(t, 2)


def guard_run_strike():
    """Fists raised by script before the mark (no RT: the guard comes up by itself), stand, jog, and the FIRST strike of the
    episode while running with the guard up (in the reference recording the arms popped to the reference pose for one frame)."""
    return [still('guard_up', 2.0),
            {'name': 'run', 'duration': 4.2, 'interp': 'linear', 'ls': [[0, 0, 0], [0.4, 0, 1]], 'lt': [[0, 0]],
             'rt': taps(3.0), 'metrics': False},
            {'name': 'release', 'duration': 2.5, 'interp': 'linear', 'ls': [[0, 0, 1], [0.15, 0, 0]], 'rt': [[0, 0]],
             'metrics': False}]


REV_T = 2.1          # reverse_hurdle_back: the stick is pulled back here (V has jogged ~5.6 m, onto the 0.2 m step)


def reverse_hurdle_back():
    """Jog away from the camera over the 1.2 m box onto the step, pull the stick back (V turns round and runs at the
    camera) and jump over the same box from the step 0.85 s later."""
    return [still('settle', 1.5),
            {'name': 'approach', 'duration': REV_T + 1.9, 'interp': 'linear',
             'ls': [[0, 0, 0], [0.4, 0, 1], [REV_T, 0, 1], [REV_T + 0.15, 0, -1]],
             'buttons': [{'t': 1.0, 'button': 'A', 'hold': 0.12}, {'t': REV_T + 0.85, 'button': 'A', 'hold': 0.12}],
             'metrics': False},
            {'name': 'release', 'duration': 3.0, 'interp': 'linear', 'ls': [[0, 0, -1], [0.15, 0, 0]], 'metrics': False}]


# the second climb (onto the 1.9 m stack) starts while V still runs: the game's capsule speed at the climb start is at least
# 3 m/s (a stop on top of the first block shows as v=0.0 and the standing climb clip)
CLIMB_ON_THE_MOVE = r'UTPP trav: action=8 h=1\.9\d .*montage=\S*Climb_Start_2_5_(?:run|sprint)_'  # the 2 m climb starts on the move (not the standing clip)


def _car_case(item: str, side: str, speed: str) -> dict:
    """A run across the hood of the parked car: from the driver side (-Y of a car facing -X) running +Y, or from the passenger
    side running -Y; walk from 4 m, sprint from 6 m off the car axis, A pressed 1.0 m (walk) / 1.1 m (sprint) before its side.
    The hood slide (traversal.hoodSlide) plays only at a sprint with empty hands or fists (female V: the only body with hood slide
    montages): those cases need the mod's plan over the car and no game slide. At walking speed or with the pistol no slide
    fits by design: the game's vault is refused (verdict 0, the game climbs) and no mod plan over the car may be Ok."""
    fx, fy = gpg.forward_of_yaw(CAR_YAW)
    hx, hy = CAR_AT[0] + fx * HOOD_LON, CAR_AT[1] + fy * HOOD_LON
    off = 4.0 if speed == 'walk' else 6.0
    sign = -1.0 if side == 'driver' else 1.0
    start = (round(hx, 2), round(hy + sign * off, 2), 0.0)
    yaw = 0.0 if side == 'driver' else 180.0
    lead = 1.0 if speed == 'walk' else 1.1
    t = press_at(speed, off - CAR_SIDE_FACE_M - lead)
    steps = moving(WALK, [t], t + 1.8) if speed == 'walk' else moving(SPRINT, [t], t + 1.0, sprint=True)
    slide = speed == 'sprint' and item in ('empty', 'fists')
    proof, absent = ([CAR_PROOF], [RELEASED]) if slide else ([CAR_REFUSED], [CAR_OK])
    what = 'hood slide by the mod' if slide else 'no slide fits: the game vault refused (climb)'
    return case(f'c_{side}_{speed}_{item}', 'car', start, yaw, steps,
                f'{speed} across the hood of the parked car from the {side} side, {item}: {what}', proof,
                presses=1, absent=absent, group='video', item=item, cam_side=-80.0 if side == 'driver' else 80.0,
                clear=off - CAR_SIDE_FACE_M, car={'side': side}, requires=HOOD_SLIDE,
                label=f'Across the car hood from the {side} side, {speed}, {ITEM_EN[item]}')


ITEM_EN = {'empty': 'empty hands', 'fists': 'fists', 'pistol': 'pistol'}


def _video_obstacles(item: str) -> list:
    """The obstacle situations of the recording with `item` in hand (keys v<nn>_<what>_<item>)."""
    held = ITEM_EN[item]
    return [
        case(f'v01_mantle_climb_jog_{item}', 'trav', (1581.10, 2201.00, 0.0), 0.0, moving(JOG, [1.63, 3.03], 4.9, hold=0.2),
             f'jog, mantle onto the 1 m platform, then the 1.9 m climb onto the stack, stick held ({item})',
             [(r'UTPP trav: action=8 .*decision=', 2), (CLIMB_ON_THE_MOVE, 1)], presses=2, group='video', clear=4.7, item=item, cam_side=-80.0,
             absent=[RELEASED],
             label=f'Jog: mantle onto the 1 m block, then the 1.9 m climb, {held}'),
        case(f'v02_mantle_climb_sprint_{item}', 'trav', (1581.10, 2201.00, 0.0), 0.0,
             moving(SPRINT, [1.16, 2.42], 4.2, hold=0.2, sprint=True),
             f'sprint, mantle onto the 1 m platform, then the 1.9 m climb onto the stack, stick held ({item})',
             [(r'UTPP trav: action=8 .*decision=', 2), (CLIMB_ON_THE_MOVE, 1)], presses=2, group='video', clear=4.7, item=item, cam_side=-80.0,
             absent=[RELEASED],
             label=f'Sprint: mantle onto the 1 m block, then the 1.9 m climb, {held}'),
        case(f'v03_stand_hurdle_back_{item}', 'trav', (1581.00, 2199.50, 0.2), 0.0, standing(),
             f'on the 0.2 m step, stick back (V runs at the camera) and jump over the 1.2 m box; V must keep facing '
             f'the course, not turn onto the camera yaw ({item})',
             [(r'UTPP trav: action=9 .*decision=Hurdle', 1)], presses=1, cam_back=True, group='video', clear=0.2,
             item=item, hold_yaw=(1, 0.0, 60.0), absent=[RELEASED], requires=KEEP_FACING,
             label=f'Standing hurdle toward the camera, {held}'),
        case(f'v04_reverse_hurdle_back_{item}', 'trav', (1580.95, 2203.30, 0.0), 180.0, reverse_hurdle_back(),
             f'Jog away from the camera over the 1.2 m box onto the step, turn round and jump back over it '
             f'running at the camera; V must keep facing the course ({item})',
             [(r'UTPP trav: action=9 .*decision=Hurdle', 2)], presses=2, group='video', clear=2.0, item=item,
             hold_yaw=(2, 0.0, 60.0), absent=[RELEASED], requires=KEEP_FACING,
             label=f'Hurdle away and back toward the camera, {held}'),
        case(f'v05_drop_vault_sprint_{item}', 'trav', (1572.80, 2198.60, 2.5), 0.0, moving(SPRINT, [1.25], 1.9, sprint=True),
             f'sprint on the 2.5 m platform over its 1 m edge wall into the drop; the vault clip must play to the '
             f'fall ({item})',
             [(r'UTPP trav: action=9 .*decision=Vault .*drop=1', 1),
              (r'UTPP trav: action=9 .*decision=Vault .*drop=1.* finish=1', 1)], presses=1, group='video', clear=4.85,
             item=item, cam_side=-80.0, absent=[RELEASED], requires=DROP_FINISH,
             label=f'Sprint vault off the platform into the drop, {held}'),
        case(f'v06_wide_block_sprint_{item}', 'trav', (1574.92, 2209.19, 0.0), -107.0,
             moving(SPRINT, [1.16], 1.65, sprint=True),
             f'sprint at the 1 m box that is 2 m deep along the course: no game slide (it stretched the torso), V '
             f'climbs onto the box ({item})',
             [CLIMB_INSTEAD, MANTLE], presses=1, group='video', clear=4.6, item=item, cam_side=80.0,
             absent=[VAULT_START, RELEASED],
             label=f'Sprint at the deep block (climb, no slide), {held}'),
        case(f'v07_corner_sprint_{item}', 'trav', (1583.75, 2212.12, 0.0), 158.0, moving(SPRINT, [1.25], 1.9, sprint=True),
             f'sprint very obliquely at the side of the 1 m box beside the 3.5 m stack, reported wide: the oblique '
             f'vault is refused (no game slide from the wrong side), V climbs onto the box ({item})',
             [CLIMB_INSTEAD, MANTLE], presses=1, group='video', clear=4.0,
             item=item, cam_side=-80.0, absent=[VAULT_START, RELEASED], requires=TRUE_DEPTH,
             label=f'Oblique sprint at the narrow block (refused, V climbs onto the box), {held}'),
        case(f'v08_wide_block_jog_{item}', 'trav', (1575.65, 2208.94, 0.0), -100.0, moving(JOG, [1.48], 2.8),
             f'jog at the 1 m box that is 2 m deep along the course: no game slide, V climbs onto the box ({item})',
             [CLIMB_INSTEAD, MANTLE], presses=1, group='video', clear=3.0, item=item, cam_side=80.0,
             absent=[VAULT_START, RELEASED],
             label=f'Jog at the deep block (climb, no slide), {held}'),
    ]


def _video_cases() -> list:
    """playground_video, in run order: per item (empty, fists, pistol) the obstacle situations, the item's car runs and, with
    the fists, the guard strike; so the item changes twice and the car is spawned once and stays until the block ends."""
    out = []
    for item in ITEMS:
        out += _video_obstacles(item)
        if item == 'fists':
            out.append(case('v09_guard_first_strike', 'fists', (1537.96, 2176.50, 0.0), 0.0, guard_run_strike(),
                            'fists raised by script (no strike), jog, the first strike of the episode while running with '
                            'the guard up',
                            [(r'MMMASK on reasons=0x[13] ', 1)], rt_taps=1, travel=[(1537.96, 2191.5)], group='video',
                            cam_side=-80.0, label='First fists strike while running in guard', fresh_item=True))
        out += [_car_case(item, side, speed) for side in ('driver', 'passenger') for speed in ('walk', 'sprint')]
    return out


CASES += _video_cases()
CASE_NAMES = [PREFIX + c['key'] for c in CASES]
TRAVERSAL_NAMES = [PREFIX + c['key'] for c in CASES if c['kind'] != 'fists' and not c['group']]
FISTS_NAMES = [PREFIX + c['key'] for c in CASES if c['kind'] == 'fists' and not c['group']]
FEEDBACK_NAMES = ([PREFIX + c['key'] for c in CASES if c['group'] == 'feedback' and c['kind'] != 'fists']
                  + [PREFIX + c['key'] for c in CASES if c['group'] == 'feedback' and c['kind'] == 'fists'])
SET_TRAVERSAL, SET_FISTS, SET_ALL = 'playground_traversal', 'playground_fists', 'playground'
SET_FEEDBACK = 'playground_feedback'
VIDEO_NAMES = [PREFIX + c['key'] for c in CASES if c['group'] == 'video']     # in the order of _video_cases
SET_VIDEO = 'playground_video'
# the traversal cases run with empty hands, so the fists cases come last in 'playground' and in playground_feedback
SET_MEMBERS = {SET_TRAVERSAL: TRAVERSAL_NAMES, SET_FISTS: FISTS_NAMES, SET_ALL: TRAVERSAL_NAMES + FISTS_NAMES,
               SET_FEEDBACK: FEEDBACK_NAMES, SET_VIDEO: VIDEO_NAMES}


def is_case(name: str) -> bool:
    return name in CASE_NAMES


def case_of(name: str, anchor) -> dict:
    """The case of scenario `name` with 'xyz' (world start; z = anchor z + surface height) and 'name'."""
    c = CASES[CASE_NAMES.index(name)]
    x, y, h = c['start']
    return dict(c, name=name, xyz=(x, y, float(anchor[2]) + h), surface=h)


def course_target(c: dict, dist: float = 60.0) -> tuple[float, float]:
    """A world point `dist` m ahead of the start along the case yaw (the stick points to it)."""
    fx, fy = gpg.forward_of_yaw(c['yaw'])
    return c['start'][0] + fx * dist, c['start'][1] + fy * dist


def camera_offset(c: dict) -> float:
    """Camera yaw minus course yaw (deg, counter-clockwise): 0 = behind V along the course, 180 = cam_back, else cam_side."""
    if c.get('cam_back'):
        return 180.0
    return float(c.get('cam_side') or 0.0)


def camera_target(c: dict, dist: float = 60.0) -> tuple[float, float]:
    """The world point the camera is turned to: `dist` m from the start along the course yaw + camera_offset (the course
    target itself for a camera behind V, the point behind the start for a cam_back case)."""
    if not camera_offset(c):
        return course_target(c, dist)
    fx, fy = gpg.forward_of_yaw(c['yaw'] + camera_offset(c))
    return c['start'][0] + fx * dist, c['start'][1] + fy * dist


def camera_error(c: dict, off: float) -> float:
    """Camera error (deg) from `off` = bearing of the course target seen from the camera (+ = right). A camera turned
    camera_offset deg counter-clockwise from the course sees the course that many degrees to its right, so that bearing is
    the aim (180 for a cam_back case)."""
    k = camera_offset(c)
    if not k:
        return off
    return gpg.wrap_deg(off - k)


# ---------------------------------------------------------------------------------------------- scenarios file
def scenario_data(defaults: dict | None = None) -> dict:
    return {'note': 'Generated by gt_playground_cases.py --write from CASES: the pad input of the playground cases (night.py merges '
                    'these scenarios with scenarios.json). Edit CASES, not this file.',
            'defaults': dict(defaults or {}),
            'scenarios': {PREFIX + c['key']: {'description': f'test playground: {c["note"]}', 'steps': c['steps']} for c in CASES}}


def base_defaults(base_file: str = BASE_SCENARIO_FILE) -> dict:
    with open(base_file, encoding='utf-8') as f:
        return json.load(f).get('defaults', {})


def scenario_text(defaults: dict | None = None) -> str:
    return json.dumps(scenario_data(base_defaults() if defaults is None else defaults), indent=1) + '\n'


def write_scenarios(path: str = SCENARIO_FILE) -> str:
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(scenario_text())
    return path


def merge_scenarios(base: dict, extra: dict, extra_file: str = SCENARIO_FILE) -> dict:
    """base + the playground scenarios (both {name: Scenario}); a name in both is an error."""
    clash = sorted(set(base) & set(extra))
    if clash:
        raise ValueError(f'{os.path.basename(extra_file)}: scenario names already in the main scenario file: {clash}')
    out = dict(base)
    out.update(extra)
    return out


# ---------------------------------------------------------------------------------------------- commands
TP_TAG, MARK_TAG = 'PGTP', 'PGMARK'


def teleport_cmd(name: str, xyz, yaw: float) -> str:
    """Teleport V to `xyz` facing game yaw `yaw`. Echo '[night] PGTP ok=<bool> case=<name>'."""
    return ("local ok,e=pcall(function() Game.GetTeleportationFacility():Teleport(Game.GetPlayer(),"
            f"Vector4.new({xyz[0]:.2f},{xyz[1]:.2f},{xyz[2]:.2f},1),EulerAngles.new(0,0,{yaw:.1f})) end) "
            f"Game.UTPPLogLine('[night] PGTP ok='..tostring(ok)..' case={name}')")


def mark_cmd(name: str) -> str:
    """The case start in the UTPP log ('[night] PGRUN case=<name>') and its echo '[night] PGMARK ok=true'."""
    return f"Game.UTPPLogLine('[night] PGRUN case={name}') Game.UTPPLogLine('[night] PGMARK ok=true')"


def _rotate(sx: float, sy: float, deg: float) -> tuple[float, float]:
    """Stick vector rotated clockwise by deg (stick convention: 0 = forward, + = right; as gt_night.rotate_stick)."""
    a = math.radians(deg)
    return round(sx * math.cos(a) + sy * math.sin(a), 4), round(-sx * math.sin(a) + sy * math.cos(a), 4)


def rotate_scenario(sc, deg: float):
    """The same scenario with every left-stick key rotated clockwise by deg. The caller passes the bearing of the course target
    seen from the camera (+ = right of the camera forward), so 'stick forward' runs along the course."""
    from gt_scenario import Track
    steps = []
    for s in sc.steps:
        tracks = dict(s.tracks)
        if 'ls' in tracks:
            t = tracks['ls']
            tracks['ls'] = Track([(k[0],) + _rotate(k[1], k[2], deg) for k in t.keys], t.loop, t.interp, t.polar)
        steps.append(replace(s, tracks=tracks))
    return replace(sc, steps=steps)


def expected_differences(got: dict, expected: dict = EXPECTED) -> dict:
    """{key: (expected, read)} for every key of `expected` that was not read (read = None) or differs."""
    out = {}
    for k, v in expected.items():
        if k not in got:
            out[k] = (v, None)
            continue
        g = got[k]
        same = (g is v) if isinstance(v, bool) or isinstance(g, bool) else (
            abs(float(g) - float(v)) < 1e-6 if isinstance(v, (int, float)) and isinstance(g, (int, float)) else g == v)
        if not same:
            out[k] = (v, g)
    return out


# ---------------------------------------------------------------------------------------------- proofs from the log
LINE_RE = re.compile(r'^\[\d{4}-\d\d-\d\d (\d\d:\d\d:\d\d\.\d+)\].*?\[UTPP\] (.*)$')
GRT_RE = re.compile(r'UTPP GRT t=\S+ cap=([-\d.]+),([-\d.]+),([-\d.]+) yaw=([-\d.]+)')
CAM_RE = re.compile(r'camTrace .*?body=([-\d.]+) out=([-\d.]+) pitch=\S+ .*?freeMove=(\d) .*?dist=([\d.]+)/([\d.]+) .*?speed=([\d.]+)')
CLIP_RE = re.compile(r'^UTPP MOTION .*? clip=(\d+:\S+)')
MASK_RE = re.compile(r'UTPP MMMASK (?:on|off) reasons=0x([0-9A-Fa-f]+)')
MARK_RE = re.compile(r'\[night\] PGRUN case=(\S+)')
KEEP = ('UTPP trav:', 'UTPP trav check:', '[utpp_trav]', 'UTPP trav contact:', 'UTPP trav tail:', '[utpp_jump_probe]',
        'MMAIR phase=TakeOff', 'MMAIR phase=Recover', 'travRelease', 'camera vault rise', 'camera side relief', 'MMMELEEFULL',
        'MMMASK', 'MMGUARD', 'melee strike turn', '[night] FISTS')


def angle_diff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def seconds(t: str) -> float:
    h, m, s = t.split(':')
    return int(h) * 3600 + int(m) * 60 + float(s)


def trace(text: str) -> dict:
    """The case's log slice -> {'lines': proof lines (KEEP lines and UTPP MOTION lines, text after '[UTPP] '), 'cams':
    [(time, body yaw, camera yaw, freeMove, boom, full boom, speed, capsule xy)], 'mask': [(time, melee bit set)]}."""
    out = {'lines': [], 'cams': [], 'mask': []}
    pos = None
    for raw in text.splitlines():
        m = LINE_RE.match(raw.rstrip())
        if not m:
            continue
        t, body = m.groups()
        g = GRT_RE.search(body)
        if g:
            pos = (round(float(g[1]), 2), round(float(g[2]), 2))
            continue
        cm = CAM_RE.search(body)
        if cm:
            out['cams'].append((t, float(cm[1]), float(cm[2]), int(cm[3]), float(cm[4]), float(cm[5]), float(cm[6]), pos))
            continue
        if CLIP_RE.match(body):
            out['lines'].append(body)
            continue
        mm = MASK_RE.search(body)
        if mm:
            out['mask'].append((t, bool(int(mm[1], 16) & 1)))
        if any(k in body for k in KEEP):
            out['lines'].append(body)
    return out


def facing_verdict(cams, mask) -> tuple[bool, str]:
    """f01: every camera sample inside a melee mask span (MMMASK reasons bit 1, from its 'on' line to the line that clears the
    bit) from the moment V first runs facing the camera (> 150 deg off the camera yaw) must stay more than 120 deg off the
    camera yaw with UTPP movement active (freeMove=1). The spans checked must cover at least 1.4 s (punches 1 to 3 are 1.4 s
    apart) and hold at least 10 samples."""
    start = next((c[0] for c in cams if c[6] > 2.5 and angle_diff(c[1], c[2]) > 150), None)
    if start is None:
        return False, 'V never ran facing the camera'
    spans, since = [], None
    for t, on in mask:
        if on and since is None:
            since = t
        elif not on and since is not None:
            spans.append((since, t))
            since = None
    if since is not None:
        spans.append((since, cams[-1][0]))
    spans = [(max(a, start), b) for a, b in spans if b > start]
    inside = [c for c in cams if any(a <= c[0] <= b for a, b in spans)]
    if not inside:
        return False, f'no strike while V runs facing the camera (from {start}; melee spans {spans})'
    covered = sum(seconds(b) - seconds(a) for a, b in spans)
    low = min(angle_diff(c[1], c[2]) for c in inside)
    held = sum(1 for c in inside if c[3] == 0)
    return low > 120 and held == 0 and covered >= 1.4 and len(inside) >= 10, (
        f'strike spans {spans} ({covered:.1f} s, {len(inside)} samples): smallest facing-to-camera angle {low:.0f} deg, '
        f'samples with freeMove=0: {held}')


JUMP_START_RE = re.compile(r'Jump_\S*Start')
TAKE_OFF_PAIR_S = 0.05  # a MOTION line this close before the take-off line is of the same frame (another thread)


def jump_clips_to_climb(lines: list) -> list:
    """t05: the distinct jump clips from the first take-off to the first traversal action line; lines = [(seconds, text)]
    (timed_lines). The jump start clip playing at the take-off counts too: its MOTION line and the MMAIR take-off line come from
    different threads in the same frame, in either order, and the next MOTION line can already be the climb montage. Only a
    jump start clip (not a landing) logged at most TAKE_OFF_PAIR_S before the take-off line counts that way."""
    jumps, on, last = [], False, None
    for t, ln in lines:
        if 'MMAIR phase=TakeOff' in ln and not on:
            on = True
            if last and t - last[0] <= TAKE_OFF_PAIR_S and JUMP_START_RE.search(last[1]):
                jumps.append(last[1])
        elif 'UTPP trav: action=' in ln:
            break
        clip = CLIP_RE.match(ln)
        if clip:
            last = (t, clip[1])
        if on and clip and 'Jump' in clip[1] and clip[1] not in jumps:
            jumps.append(clip[1])
    return jumps


TAIL_START = 'UTPP trav tail: start'
TAIL_LANDED_RE = re.compile(r'UTPP trav tail: end reason=landed\b')


TRAV_START = 'UTPP trav: action='
HANDBACK_RE = re.compile(r'UTPP MMGATE gate=0x0 \(was 0x110\)')
BODY_RE = re.compile(r'camTrace .*?body=([-\d.]+) ')
SPEED_RE = re.compile(r'camTrace .*?speed=([\d.]+)')


def timed_lines(text: str) -> list:
    """[(seconds of the day, text after '[UTPP] ')] of a log slice."""
    out = []
    for raw in text.splitlines():
        m = LINE_RE.match(raw.rstrip())
        if m:
            out.append((seconds(m.group(1)), m.group(2)))
    return out


def yaw_hold_verdict(text: str, n: int, yaw: float, tol: float) -> tuple[bool, str]:
    """hold_yaw: V's yaw (GRT yaw=, camTrace body=) from the n-th traversal start line to the first hand-back after it (MMGATE
    gate 0x110 -> 0x0; 1.5 s when none comes) stays within tol deg of `yaw`. No sample in that window = not shown (fails)."""
    rows = timed_lines(text)
    starts = [t for t, b in rows if TRAV_START in b]
    if len(starts) < n:
        return False, f'traversal start {n} not in the log ({len(starts)} found)'
    t0 = starts[n - 1]
    t1 = next((t for t, b in rows if t > t0 and HANDBACK_RE.search(b)), t0 + 1.5)
    samples = []
    for t, b in rows:
        if t0 <= t <= t1:
            g = GRT_RE.search(b)
            m = g and g.group(4) or (BODY_RE.search(b) and BODY_RE.search(b).group(1))
            if m:
                samples.append(float(m))
    if not samples:
        return False, f'no yaw samples between the traversal start {n} and its hand-back'
    worst = max(samples, key=lambda a: angle_diff(a, yaw))
    return angle_diff(worst, yaw) <= tol, (f'yaw during traversal {n} ({len(samples)} samples, {t1 - t0:.2f} s): farthest '
                                           f'{worst:.1f} deg, {angle_diff(worst, yaw):.0f} deg off the course {yaw:g} '
                                           f'(limit {tol:g})')


def guard_strike_verdict(text: str, pre: str = '') -> tuple[bool, str]:
    """v09: the first strike of the slice (MMMASK on reasons bit 1) comes while the guard is up (the last MMGUARD line before
    it, the item setup before the mark included, says 'on') and while V runs (camTrace speed > 2.5 m/s just before it)."""
    rows = timed_lines(pre) + timed_lines(text)
    first = next((t for t, b in timed_lines(text) if re.search(r'MMMASK on reasons=0x[13] ', b)), None)
    if first is None:
        return False, 'no strike in the slice'
    guard = [b for t, b in rows if t <= first and 'MMGUARD ' in b]
    up = bool(guard) and 'MMGUARD on ' in guard[-1]
    speeds = [float(SPEED_RE.search(b).group(1)) for t, b in rows if t <= first and SPEED_RE.search(b)]
    v = speeds[-1] if speeds else None
    ok = up and v is not None and v > 2.5
    return ok, (f'first strike with the guard {"up" if up else "not up (" + (guard[-1][:60] if guard else "no MMGUARD line") + ")"}'
                f', speed {"-" if v is None else f"{v:.2f}"} m/s')


def trav_points(text: str) -> list:
    """[(capsule x, y, yaw) at each traversal start line] from the GRT line before it (None when none came before)."""
    out, pos = [], None
    for _, b in timed_lines(text):
        g = GRT_RE.search(b)
        if g:
            pos = (round(float(g.group(1)), 2), round(float(g.group(2)), 2), round(float(g.group(4)), 1))
        elif TRAV_START in b:
            out.append(pos)
    return out


def car_frame(x: float, y: float) -> tuple[float, float]:
    """(lon, lat) of a world point in the frame of the parked car (lon ahead of its centre, lat > 0 = driver side)."""
    fx, fy = gpg.forward_of_yaw(CAR_YAW)
    dx, dy = x - CAR_AT[0], y - CAR_AT[1]
    return round(dx * fx + dy * fy, 2), round(-(dx * fy - dy * fx), 2)


# ---------------------------------------------------------------------------------------------- setup proofs
# A case of the set playground_video proves its own setup from the log: what V held (the item of the case) and, for a car case,
# the speed band it was meant for. A wrong setup is the verdict INVALID (not a failure of the mod): the mod saw another
# situation than the case describes.
HANDS_CODE = {'empty': 0, 'fists': 1, 'pistol': 2}   # hands= of the mod's vehicle check line: empty / fists / ranged weapon
POS_HELD_RE = re.compile(r'\[night\] POS p=.*? w=(\d) .*? wi=(\S+)')
CAR_CHECK_RE = re.compile(r'UTPP trav check: action=9 .*? v=([\d.]+)\b.*? kind=1 .*? hands=(\d)')
SPRINT_MIN_MS = 6.5      # lowest speed of the hood slide sprint band (the mod's hood walk band ends there)
SPRINT_CLIP_RE = re.compile(r'^UTPP MOTION .*? clip=\d+:\S*Sprint')
# absent checks whose line is a failure of the mod whatever V held (judge keeps FAIL over a wrong setup): a vault start where V
# must climb, the hand-back to the game's slide
PASS_THROUGH = ('absent: ' + VAULT_START, 'absent: ' + RELEASED)


def held_of_pos(line: str) -> str | None:
    """What a POS line reports in V's hands: 'empty', 'fists' or 'pistol' (any other item drawn); None = no POS line."""
    m = POS_HELD_RE.search(line)
    if not m:
        return None
    w, wi = m.group(1), m.group(2)
    if w == '0' or wi == 'none':
        return 'empty'
    return 'fists' if 'fists' in wi.lower() else 'pistol'


def held_before_traversal(text: str, pre: str = '') -> tuple[str | None, str]:
    """(what V held, where it was read) from the last POS line before the first traversal line of the case (start or check
    line). The POS lines during a traversal are not used: the game hides a drawn weapon while V climbs (w=0 ub=4). Without a
    traversal line the first POS line of the slice is used. With no such POS line in the slice the last POS line of `pre` (the
    log from the item request to the mark) is used; None = no POS line in either."""
    first, last = None, None
    for _, b in timed_lines(text):
        if '[night] POS p=' in b:
            h = held_of_pos(b)
            first = h if first is None else first
            last = h
        elif TRAV_START in b or 'UTPP trav check: action=' in b:
            if last is not None:
                return last, 'last POS line before the first traversal line'
            break
    else:
        if first is not None:
            return first, 'first POS line of the case (no traversal line)'
    before = [held_of_pos(b) for _, b in timed_lines(pre) if '[night] POS p=' in b]
    if before:
        return before[-1], 'last POS line before the mark'
    return None, 'no POS line'


def setup_checks(c: dict, text: str, pre: str = '') -> list[dict]:
    """The setup proofs of a playground_video case (obstacle and car cases; the guard strike has its own verdict):
    - the item: the last POS line before the first traversal line (the game's view). A car case also reads hands= of the
      mod's vehicle check line (HANDS_CODE): with the item confirmed by the POS line, another hands= is the mod's misreading
      (a proof of the mod, FAIL; no 'setup' key); with another item in the POS line it is a setup error;
    - a car case: the speed band of the run-up (sprint: a sprint clip before the vault or v >= SPRINT_MIN_MS on the check
      line; walk: v below it). A V that never sprinted vaults nowhere or jumps short of the car.
    Each check {'check', 'found', 'need', 'ok', 'setup': True}; an item check also has 'item': True and 'unknown' (no POS line
    in the slice nor in `pre`, held_before_traversal)."""
    if c.get('group') != 'video' or c['kind'] not in ('trav', 'car'):
        return []
    out = []
    item = c['item']
    held, where = held_before_traversal(text, pre)
    seen = f'{where}: {held}' if held else where
    unknown = held is None           # no POS line in the slice or before the mark: the item is not proven either way
    if c.get('car'):
        m = next((CAR_CHECK_RE.search(b) for _, b in timed_lines(text) if CAR_CHECK_RE.search(b)), None)
        if m and held == item:
            # the game reports the item in V's hands: a hands= of another item is the mod's reading (a FAIL of the mod)
            got = int(m.group(2))
            out.append({'check': f'the mod read the {item} in the hands (vehicle check line hands={got}, want '
                                 f'{HANDS_CODE[item]}; {seen})',
                        'found': got, 'need': HANDS_CODE[item], 'ok': got == HANDS_CODE[item]})
        elif m:
            got = int(m.group(2))
            out.append({'check': f'setup: {item} in hands (vehicle check line hands={got}, want {HANDS_CODE[item]}; '
                                 f'{seen})',
                        'found': got, 'need': HANDS_CODE[item], 'ok': False, 'setup': True, 'item': True,
                        'unknown': unknown})
        else:
            out.append({'check': f'setup: {item} in hands ({seen}; no vehicle check line)',
                        'found': int(held == item), 'need': 1, 'ok': held == item, 'setup': True, 'item': True,
                        'unknown': unknown})
        sprint = 'sprint' in c['key']
        v = float(m.group(1)) if m else None
        if sprint:
            clip = False
            for _, b in timed_lines(text):
                if TRAV_START in b or 'UTPP trav check: action=' in b or 'MMAIR phase=TakeOff' in b:
                    break
                clip = clip or bool(SPRINT_CLIP_RE.match(b))
            ok = clip or (v is not None and v >= SPRINT_MIN_MS)
            why = 'a sprint clip before the vault' if clip else (f'v={v:.1f} m/s' if v is not None else 'no sprint clip, no check line')
            out.append({'check': f'setup: V sprinted at the car ({why})', 'found': int(ok), 'need': 1, 'ok': ok, 'setup': True})
        elif v is not None:
            ok = v < SPRINT_MIN_MS
            out.append({'check': f'setup: V walked at the car (v={v:.1f} m/s)', 'found': int(ok), 'need': 1, 'ok': ok,
                        'setup': True})
    else:
        out.append({'check': f'setup: {item} in hands ({seen})', 'found': int(held == item),
                    'need': 1, 'ok': held == item, 'setup': True, 'item': True, 'unknown': unknown})
    return out


def judge(name: str, text: str, pre: str = '') -> dict:
    """Verdict of case `name` from its log slice: {'verdict': PASS | FAIL | INVALID (setup wrong), 'checks': [{'check', 'found', 'need', 'ok'}],
    'fails': [text of each failed check], 'trav_at': [(x, y, yaw) at each traversal start] (+ 'car_frame' for a car case)}.
    pre = the log from the item request to the mark (v09 reads the guard state from it)."""
    c = CASES[CASE_NAMES.index(name)]
    tr = trace(text)
    checks = []
    for pat, need in c['proof']:
        n = sum(1 for ln in tr['lines'] if re.search(pat, ln))
        checks.append({'check': pat, 'found': n, 'need': need, 'ok': n >= need})
    for pat in c['absent']:
        n = sum(1 for ln in tr['lines'] if re.search(pat, ln))
        checks.append({'check': 'absent: ' + pat, 'found': n, 'need': 0, 'ok': n == 0})
    if c['key'] == 'f01_punch_at_camera':
        ok, why = facing_verdict(tr['cams'], tr['mask']) if tr['cams'] else (False, 'no camera trace lines')
        checks.append({'check': 'facing kept while punching: ' + why, 'found': int(ok), 'need': 1, 'ok': ok})
    if c['key'] == 't05_wall_run':
        jumps = jump_clips_to_climb(timed_lines(text))
        checks.append({'check': f'one jump clip from the take-off to the climb: {jumps}', 'found': len(jumps), 'need': 1,
                       'ok': len(jumps) == 1})
    if c['key'] == 't07_drop_run':
        starts = sum(1 for ln in tr['lines'] if TAIL_START in ln)
        landed = sum(1 for ln in tr['lines'] if TAIL_LANDED_RE.search(ln))
        checks.append({'check': f'every release tail plays to the montage end: {starts} started, {landed} ended landed',
                       'found': landed, 'need': starts, 'ok': landed == starts})
    if c.get('hold_yaw'):
        ok, why = yaw_hold_verdict(text, *c['hold_yaw'])
        checks.append({'check': 'facing held through the traversal: ' + why, 'found': int(ok), 'need': 1, 'ok': ok})
    if c['key'] == 'v09_guard_first_strike':
        ok, why = guard_strike_verdict(text, pre)
        checks.append({'check': 'first strike while running in guard: ' + why, 'found': int(ok), 'need': 1, 'ok': ok})
    setup = setup_checks(c, text, pre)
    bad = [ck for ck in setup if ck.get('setup') and not ck['ok']]
    bad_setup = [f'setup wrong ({ck["found"]}/{ck["need"]}): {ck["check"][len("setup: "):]}' for ck in bad]
    checks = [ck for ck in setup if not ck.get('setup')] + checks      # the mod's own reading of the hands is a proof
    setup = [ck for ck in setup if ck.get('setup')]
    fails = [f'{"absent line found" if ck["check"].startswith("absent: ") else "missing"} {ck["found"]}/{ck["need"]}: '
             f'{ck["check"]}' for ck in checks if not ck['ok']]
    verdict = 'FAIL' if fails else 'PASS'
    if bad:
        # a wrong setup makes the case INVALID (the mod's proofs judged another situation), unless a failure of the mod does
        # not depend on it: a pass-through line found (PASS_THROUGH: a vault start or a hand-back to the game's slide where V
        # must climb, whatever V held; the car cases' absent hood slide does depend on the item); no
        # traversal at all when only the item was wrong (the run-up was right); a failure while the item is only unknown
        absent_found = any(not ck['ok'] and ck['check'] in PASS_THROUGH for ck in checks)
        no_trav = not any(TRAV_START in b or 'UTPP trav check: action=' in b for _, b in timed_lines(text))
        item_only = all(ck.get('item') for ck in bad)
        unknown_only = all(ck.get('unknown') for ck in bad)
        if not (absent_found or (fails and ((no_trav and item_only) or unknown_only))):
            verdict = 'INVALID'
    out = {'verdict': verdict, 'checks': setup + checks, 'fails': bad_setup + fails, 'trav_at': trav_points(text)}
    if c.get('car'):
        out['car_frame'] = [car_frame(p[0], p[1]) if p else None for p in out['trav_at']]
    return out


# logged when the mod applies its settings: the traversal finish-clip and obstacle-contact natives exist only in a DLL built with
# them, so a run without these lines ran on an older build (its FAILs say nothing about the mod)
OPTION_LINES = ('UTPPSetMMTraversalFinishClip(', 'UTPPSetMMTraversalObstacleContact(', 'UTPPSetObstacleReach(',
                'UTPPSetDropVault(', 'UTPPSetMMSteadyAirPicks(', 'UTPPSetMMFastTurnExit(', 'UTPPSetJumpProbeLog(')
DLL_PROOF = (r'UTPPSetMMTraversalFinishClip\(1\) -> 1', r'UTPPSetMMTraversalObstacleContact\(1\) -> 1')


def split_cases(text: str) -> dict:
    """{case name: its log slice} from a UTPP log text with PGRUN marks (a slice ends at the next mark)."""
    out, cur, buf = {}, None, []
    for raw in text.splitlines():
        m = MARK_RE.search(raw)
        if m:
            if cur:
                out[cur] = '\n'.join(buf)
            cur, buf = m.group(1).strip('\'"'), []
            continue
        if cur:
            buf.append(raw)
    if cur:
        out[cur] = '\n'.join(buf)
    return out


def report(paths) -> dict:
    """Proofs per case from UTPP log files (rotated parts oldest first); prints and returns {case: judge()}."""
    text = ''
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as f:
            text += f.read()
    res = {}
    for name, part in split_cases(text).items():
        if not is_case(name):
            continue
        res[name] = j = judge(name, part)
        print(f'== {name}: {j["verdict"]}')
        for ck in j['checks']:
            print(f'    {"FOUND  " if ck["ok"] else "MISSING"} {ck["found"]}/{ck["need"]}  {ck["check"]}')
    print()
    for ln in text.splitlines():                  # the settings the mod applied (once at load and after every change)
        m = LINE_RE.match(ln.rstrip())
        if m and any(k in m.group(2) for k in OPTION_LINES):
            print(f'  {m.group(1)}  {m.group(2)[:200]}')
    for pat in DLL_PROOF:
        n = len(re.findall(pat, text))
        print(f'RUN {"FOUND  " if n else "MISSING"} {n}  {pat}  (natives of the current DLL; give every rotated log part, '
              'oldest first)')
    missing = [n for n in CASE_NAMES if n not in res]
    print(f'SUMMARY: {len(res)}/{len(CASE_NAMES)} cases in the log, PASS {sum(1 for j in res.values() if j["verdict"] == "PASS")}; '
          f'not in the log: {missing or "none"}')
    return res


# ---------------------------------------------------------------------------------------------- layout and press check
def check_layout(site: dict, layout_file: str, out=print) -> list[str]:
    """Per case: the start stands on a surface of the stated height; the straight course (to the last press, or to the farthest
    planned point) is free of boxes (capsule radius 0.4 m, 0.3 .. 1.7 m above the surface) except the boxes the case jumps at;
    planned presses fall inside the press window of their speed. Returns the problems."""
    sys.path.insert(0, os.path.join(HERE, '..', 'playground'))
    from make_stations import inside, top  # noqa: E402
    anchor = site['anchor']
    with open(layout_file, encoding='utf-8') as f:
        boxes = json.load(f)['boxes']
    solid = [b for b in boxes if b['name'] not in gpg.NOT_SOLID]

    def hits(x, y, h, pad=0.4):
        return sorted({b['name'] for b in solid if top(b) > h + 0.3 and b['center'][2] - b['half'][2] < h + 1.7
                       and inside(b, x - anchor[0], y - anchor[1], pad)})

    def line_free(key, x, y, h, yaw, length, skip, errs):
        dx, dy = gpg.forward_of_yaw(yaw)
        n = int(abs(length) / 0.05) + 1
        bad = {}
        for i in range(n + 1):
            s = length * i / n
            px, py = x + dx * s, y + dy * s
            if any(lo <= py <= hi for lo, hi in skip):
                continue
            for nm in hits(px, py, h):
                bad.setdefault(nm, (round(px, 2), round(py, 2)))
        if bad:
            errs.append(f'{key}: path blocked: {bad}')

    # target faces of the single-jump cases without press-window data (positions proven in earlier runs)
    proven = {'t03_hurdle_sprint': (2200.60, 2201.18), 't04_wall_stand': (2209.10, 2208.50),
              't05_wall_run': (2209.10, 2207.75), 't06_platform_sprint': (2206.10, 2204.20),
              't07_drop_run': (2212.90, 2212.20)}
    errs = []
    for c in CASES:
        key, (x, y, h), yaw = c['key'], c['start'], c['yaw']
        if h > 0 and not any(abs(top(b) - h) < 0.02 and inside(b, x - anchor[0], y - anchor[1], -0.4) for b in solid):
            errs.append(f'{key}: the surface of height {h} does not hold the whole capsule at the start')
        if hits(x, y, h, 0.35 if h > 0 else 0.4):
            errs.append(f'{key}: start inside/against {hits(x, y, h)}')
        cos = math.cos(math.radians(yaw))
        if c['kind'] == 'fists':
            for px, py in [(x, y)] + c['travel']:
                if math.dist((px, py), OPEN_CENTRE) > OPEN_RADIUS - 4.0:    # 3 m of camera boom + 1 m of margin
                    errs.append(f'{key}: point ({px}, {py}) is too close to the edge of the open ground')
        elif c['kind'] == 'pillar':
            length = run_up('sprint', c['steps'][1]['duration']) + 2.0
            line_free(key, x, y, h, yaw, length, [], errs)
            # the proof is the side relief beside the shoulder-side stack: start close to its face, still running past it
            stack = [b for b in solid if b['name'] == PILLAR_STACK]
            if not stack:
                errs.append(f'{key}: the stack {PILLAR_STACK} is not in the layout')
            else:
                face = anchor[0] + stack[0]['center'][0] + stack[0]['half'][0]
                if not 0.4 < x - face < 0.8:
                    errs.append(f'{key}: start is {x - face:.2f} m from the stack face (0.4 .. 0.8 m)')
                t_out = next((t / 100 for t in range(0, 600) if y + cos * run_up('sprint', t / 100) <= PILLAR_PAST_Y), None)
                if t_out is None or t_out > c['steps'][1]['duration']:
                    errs.append(f'{key}: the stick is let go before V has passed the stack (y {PILLAR_PAST_Y}; passed at '
                                f'{t_out} s, stick held {c["steps"][1]["duration"]} s)')
        elif c.get('clear') is not None:
            line_free(key, x, y, h, yaw, c['clear'], [], errs)
            if c['kind'] == 'car':
                # the parked car is not in the layout: its side must lie where the course reaches it
                lon, lat = car_frame(x, y)
                if abs(lon - HOOD_LON) > 0.05 or abs(abs(lat) - CAR_SIDE_FACE_M - c['clear']) > 0.05:
                    errs.append(f'{key}: start ({lon}, {lat}) in the car frame does not match the hood course')
        elif c['faces']:
            last = c['faces'][-1]
            end_press = y + cos * run_up(c['speed'], last[2])
            skip = [(f - 0.42, f + d + 0.42) for f, d, _ in c['faces']]
            line_free(key, x, y, h, yaw, (end_press - y) / cos, skip, errs)
            v = {'jog': 3.85, 'walk': 1.65}[c['speed']]
            reach = min(0.75 + 2.25 * min(v / 3.75, 1.0), 1.0 + v * 0.4)
            lo, hi = max(0.55, 0.12 * v), reach
            for face, _, t in c['faces']:
                dist = face - (y + cos * run_up(c['speed'], t))
                if not lo + 0.2 <= dist <= hi - 0.2:
                    errs.append(f'{key}: press at {dist:.2f} m before {face} is closer than 0.2 m to the window edge')
            if c['speed'] == 'jog':
                stop = y + run_up('jog', c['release']) + 1.3
            else:
                stop = end_press + v * 0.1 + 2.5 + v * max(0.0, c['release'] - last[2] - 1.0) + 0.3
            if stop > c['end_limit']:
                errs.append(f'{key}: planned stop {stop:.2f} beyond {c["end_limit"]}')
        else:
            face, press_y = proven[c['key']]
            line_free(key, x, y, h, yaw, (press_y - y) / cos, [(face - 0.42, face + 0.42)], errs)
        if camera_offset(c) not in (0.0, 180.0):
            # a side camera: the boom (CAM_BOOM_M behind the camera's look) must not start inside a box, at the start and
            # where the run-up ends (camera collision would pull it in front of V)
            cx, cy = gpg.forward_of_yaw(yaw + camera_offset(c))
            fx, fy = gpg.forward_of_yaw(yaw)
            run = c.get('clear') or 0.0
            for s in (0.0, run):
                px, py = x + fx * s - cx * CAM_BOOM_M, y + fy * s - cy * CAM_BOOM_M
                blocked = hits(px, py, h, 0.3)
                if blocked:
                    errs.append(f'{key}: side camera at ({px:.2f}, {py:.2f}) inside {blocked} ({s:g} m along the course)')
        out(f'  {key}: start ({x:.2f}, {y:.2f}, h {h}) yaw {yaw:.0f} - {c["kind"]}')
    r = 0.0
    while r < 15.0 and not hits(OPEN_CENTRE[0], OPEN_CENTRE[1], 0.0, r + 0.5):
        r += 0.5
    if r < OPEN_RADIUS:
        errs.append(f'open area radius only {r}')
    return errs


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ['--write']:
        print('written', write_scenarios())
        return 0
    if argv[:1] == ['--report']:
        report(argv[1:])
        return 0
    if argv[:1] == ['--check']:
        sys.path.insert(0, os.path.join(HERE, '..'))
        from utpp_paths import project_root
        site = gpg.load_sites()['playground']
        path = gpg.layout_path(site, project_root())
        if not os.path.isfile(path):
            print(f'layout file missing: {path}')
            return 2
        problems = check_layout(site, path)
        print('layout check:', 'OK' if not problems else problems)
        return 1 if problems else 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.exit(main())
