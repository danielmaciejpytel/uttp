"""Test-playground cases of the in-game harness: vaults, jump-ups and climbs over the playground boxes, a sprint past a pillar
(camera side relief) and three fists cases on the open ground (night.py sets playground_traversal, playground_fists and
playground = both). Pure data and pure functions; night.py plays them (Night.playground_case).

Per case night.py: teleports V to the case start facing along the course, turns the camera along the course, teleports again
(the camera pulses leave V where she started), rotates the left stick by the remaining camera error (movement is camera relative),
requests the fists by script for a fists case, marks the start in the UTPP log ("[night] PGRUN case=<name>"), plays the pad
scenario of scenarios_playground.json and judges the case from the UTPP log lines after the mark (judge(): every proof regex
found at least its count, no 'absent' regex found, plus the facing check of f01 and the one-jump-clip check of t05). The proof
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
    'melee.fullBody': True, 'melee.guard': True, 'melee.guardFullBody': False, 'melee.aimTilt': True,
    'bodyturn.shooterMode': False, 'camera.side': 1, 'animation.pack': 'utpp',
}

# ---------------------------------------------------------------------------------------------- pad input of the cases
JOG = [[0, 0, 0], [0.4, 0, 1]]
SPRINT = [[0, 0, 0], [0.15, 0, 1]]        # + L3 at 0.3
WALK = [[0, 0, 0], [0.3, 0, 0.5]]         # stick 0.5 = walk
L3 = {'t': 0.3, 'button': 'LS', 'hold': 0.12}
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
def case(key, kind, start, yaw, steps, note, proof, *, speed=None, faces=(), release=None, end_limit=None,
         presses=0, rt_taps=0, absent=(), travel=(), cam_back=False, group=None, clear=None):
    """start = (world x, world y, standing surface height above the playground floor); yaw: 0 = +Y, counter-clockwise.
    faces = [(world y of a front face the case jumps at, depth of that box along y, planned press time)].
    proof = [(regex over the case's log lines, minimum count)]; absent = regexes that must not appear.
    travel = extra world points the case walks through (open-ground cases).
    cam_back = the camera looks back along the course (V runs toward the camera: stick back, keyboard S).
    group = 'feedback': a case of the set playground_feedback only (not in playground_traversal / _fists / playground).
    clear = run-up length (m along the course, any yaw) that must be free of boxes before the obstacle (check_layout)."""
    return {'key': key, 'kind': kind, 'start': start, 'yaw': yaw, 'steps': steps, 'note': note, 'proof': list(proof),
            'speed': speed, 'faces': list(faces), 'release': release, 'end_limit': end_limit, 'presses': presses,
            'rt_taps': rt_taps, 'absent': list(absent), 'travel': list(travel),
            'cam_back': bool(cam_back), 'group': group, 'clear': clear}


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
         '1 m box with a 3.5 m drop behind, jog: vault into the drop, no release tail',
         [(r'UTPP trav: action=9 .*decision=Vault .*drop=1', 1), (r'camera vault rise OFF .*drop (ahead|hidden)', 1)],
         presses=1, absent=[r'UTPP trav tail: start']),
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
]
CASE_NAMES = [PREFIX + c['key'] for c in CASES]
TRAVERSAL_NAMES = [PREFIX + c['key'] for c in CASES if c['kind'] != 'fists' and not c['group']]
FISTS_NAMES = [PREFIX + c['key'] for c in CASES if c['kind'] == 'fists' and not c['group']]
FEEDBACK_NAMES = ([PREFIX + c['key'] for c in CASES if c['group'] == 'feedback' and c['kind'] != 'fists']
                  + [PREFIX + c['key'] for c in CASES if c['group'] == 'feedback' and c['kind'] == 'fists'])
SET_TRAVERSAL, SET_FISTS, SET_ALL = 'playground_traversal', 'playground_fists', 'playground'
SET_FEEDBACK = 'playground_feedback'
# the traversal cases run with empty hands, so the fists cases come last in 'playground' and in playground_feedback
SET_MEMBERS = {SET_TRAVERSAL: TRAVERSAL_NAMES, SET_FISTS: FISTS_NAMES, SET_ALL: TRAVERSAL_NAMES + FISTS_NAMES,
               SET_FEEDBACK: FEEDBACK_NAMES}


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


def camera_target(c: dict, dist: float = 60.0) -> tuple[float, float]:
    """The world point the camera is turned to: the course target, or the point behind the start for a cam_back case."""
    if not c.get('cam_back'):
        return course_target(c, dist)
    fx, fy = gpg.forward_of_yaw(c['yaw'])
    return c['start'][0] - fx * dist, c['start'][1] - fy * dist


def camera_error(c: dict, off: float) -> float:
    """Camera error (deg) from `off` = bearing of the course target seen from the camera (180 is right for a cam_back case)."""
    if not c.get('cam_back'):
        return off
    return (off % 360.0) - 180.0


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


def jump_clips_to_climb(lines: list) -> list:
    """t05: the distinct jump clips from the first take-off to the first traversal action line."""
    jumps, on = [], False
    for ln in lines:
        if 'MMAIR phase=TakeOff' in ln:
            on = True
        elif 'UTPP trav: action=' in ln:
            break
        clip = CLIP_RE.match(ln)
        if on and clip and 'Jump' in clip[1] and clip[1] not in jumps:
            jumps.append(clip[1])
    return jumps


def judge(name: str, text: str) -> dict:
    """Verdict of case `name` from its log slice: {'verdict': PASS | FAIL, 'checks': [{'check', 'found', 'need', 'ok'}],
    'fails': [text of each failed check]}."""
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
        jumps = jump_clips_to_climb(tr['lines'])
        checks.append({'check': f'one jump clip from the take-off to the climb: {jumps}', 'found': len(jumps), 'need': 1,
                       'ok': len(jumps) == 1})
    fails = [f'{"absent line found" if ck["check"].startswith("absent: ") else "missing"} {ck["found"]}/{ck["need"]}: '
             f'{ck["check"]}' for ck in checks if not ck['ok']]
    return {'verdict': 'FAIL' if fails else 'PASS', 'checks': checks, 'fails': fails}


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
