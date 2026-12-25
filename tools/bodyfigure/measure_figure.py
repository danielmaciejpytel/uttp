"""Figure of V in a pose recording: widths, clavicle angles, heights, bone lengths, hands on the gun and joint speed, state by state.

  python -I measure_figure.py RECORDING [--log LOG] [--json OUT.json]
  python -I measure_figure.py BEFORE --compare AFTER [--log LOG] [--compare-log LOG] [--json OUT.json]

RECORDING is a *.utpppose file, a folder with the segments of one session, or a run folder that has them in `logs`. The recorder starts a new
file when the rig of V changes (a drawn melee weapon): all files with the rig of the last one that shows V are measured together, the others
are named in a note. The mod log next to the recording (the newest that began before it, or --log) names the state of every frame; without a
log the whole recording is one row that is not judged. A part of the recording is chosen with an ending:
  RECORDING@2                    the second group of settings (see below)
  RECORDING@name                 the time the scenario `name` was played (gametest/plan.json of the run folder)
  RECORDING@HH:MM:SS-HH:MM:SS    local time

Frames with different settings of the figure (own proportions, shoulder and arm sliders, the older narrowing and figure options, standing
posture) are never mixed: every combination in the log is a group of its own, the first second after a change is left out. --compare needs
one group on each side.

Measured is the pose the mod hands to the kinematics: after the clavicle pass and the length stage, before the factors of body height, length,
width, depth and waist. So the wanted values hold for every setting of those sliders; the shoulder slider moves its wanted value. Lengths in
cm, angles in degrees, medians unless a column says otherwise. Model space: x right, y forward, z up.
  joints, elbows, hands   distance left to right (joints = upper arm joints, with the 5th and 95th percentile)
  back, down              direction of the clavicle in the resting frame of the chest, mean of both sides; back L, back R: each side
  arm back                an arm longer than the body's own arm (a held gun needs the reach): share of frames / longest, in per cent
  gun R, gun L            hand to the gun bone
  speed L, R              99th percentile of the speed of the shoulder joints against the chest bone, cm/s
A value outside the wanted figure (with its tolerance) carries a `*`; the list at the end says by how much. States the figure passes leave alone (traversal, dodge,
melee, the game's own poses) are shown without a judgement. Frames with a value that is not finite are left out and counted in a note.

A scale in the recorded bones is not part of any value. The first block of every file is looked at: a scale other than 1 on a measured bone or
its parents gives a note.

The recording holds each frame before and after the last write of the mod. Where that write changed a bone length, a table shows what it did to
the held gun inside one frame: movement along the barrel (wanted), across it, its turn, and both hands on the gun (all three should be 0).

Needs numpy and Windows (compressed recordings). Read-only on its inputs.
"""
import argparse
import datetime
import glob
import json
import os
import re
import sys

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'gametest'))
import pose_metrics as pm  # noqa: E402  (also puts tools/analysis on the import path)

SIDES = ('Left', 'Right')
BONES = ['Hips', 'Spine', 'Spine1', 'Spine2', 'Spine3', 'Neck', 'Head', 'WeaponRight'] + \
        [s + n for s in SIDES for n in ('Shoulder', 'Arm', 'ForeArm', 'Hand', 'UpLeg', 'Leg', 'Foot')]
# (bone, parent) of every measured length; the spine is the sum of its four bones
SEGMENTS = {'spine': [('Spine', 'Hips'), ('Spine1', 'Spine'), ('Spine2', 'Spine1'), ('Spine3', 'Spine2')], 'neck': [('Neck', 'Spine3')],
            'girdle': [('Shoulder', 'Spine3')], 'clavicle': [('Arm', 'Shoulder')], 'upper arm': [('ForeArm', 'Arm')],
            'forearm': [('Hand', 'ForeArm')], 'thigh': [('Leg', 'UpLeg')], 'calf': [('Foot', 'Leg')]}

# ------------------------------------------------------------------------------------------------------------------ wanted figure
# Forward lean of the chest bone at rest: the zero of the clavicle angles.
CHEST_LEAN_DEG = {'woman': 2.061, 'man': 1.197}
# Bone lengths of the body itself (cm).
OWN_CM = {'woman': {'spine': 35.74, 'neck': 14.52, 'girdle': 14.48, 'clavicle': 13.63, 'upper arm': 27.07, 'forearm': 25.68, 'thigh': 43.11, 'calf': 46.90},
          'man': {'spine': 39.09, 'neck': 15.90, 'girdle': 16.82, 'clavicle': 17.42, 'upper arm': 29.04, 'forearm': 27.53, 'thigh': 44.29, 'calf': 42.51}}
# Medians of the distance between the shoulder joints: lowest and highest over recordings with and without the standing posture option. A state
# that is not listed has no wanted value.
JOINTS_CM = {'woman': {'free arms': (27.1, 27.5), 'pistol 1H': (28.6, 28.6), 'pistol 2H low/ready': (27.9, 29.0), 'pistol 2H aim': (29.6, 30.1),
                       'long gun relaxed': (28.1, 28.5), 'long gun ready': (28.0, 28.4), 'long gun aim': (28.2, 28.9), 'reload': (28.4, 28.4)},
             'man': {'free arms': (35.3, 35.3), 'pistol 2H low/ready': (36.8, 36.9), 'pistol 2H aim': (37.2, 37.2),
                     'long gun relaxed': (36.6, 36.6), 'long gun ready': (36.5, 36.8), 'long gun aim': (36.6, 36.6), 'reload': (36.5, 36.6)}}
# Bands of the clavicle angles (back, down) with free arms and with a weapon; the man's slope is not changed.
CLAVICLE_DEG = {'woman': {'free': ((20, 26), (12, 18)), 'weapon': ((18, 24), (10, 18))}, 'man': {'free': ((21, 25), None), 'weapon': ((21, 25), None)}}
# Expected share of frames (%) with arm length given back, and the longest arm: the length of the other body's arm.
ARM_BACK_SHARE = {'free arms': 0, 'pistol 1H': 1, 'pistol 2H low/ready': 1, 'pistol 2H aim': 9, 'long gun relaxed': 3, 'long gun ready': 20,
                  'long gun aim': 24, 'reload': 8}
ARM_BACK_MOST = 7.3
ARM_OVER = 0.3                 # per cent; a longer arm counts as given back
MAN_ARM_SHARE, MAN_ARM_MOST = 1.0, 3.0      # the man has no length to give back; single frames of a clip change reach 2.2 per cent without it
TOL_JOINTS, TOL_ANGLE, TOL_LENGTH, TOL_SHARE = 0.5, 3.0, 0.10, 10.0    # cm, deg (half the width of the soft edge of the bands), cm, points
TOL_SIDE = 5.0                                                          # deg, one clavicle alone: a single side lies further from the band than the mean
TOL_SPEED = 1.10                                                        # after / before; the speed depends on what was played
GUN_ACROSS_CM, GUN_TURN_DEG, GUN_HAND_CM, GUN_HAND_MOST_CM = 0.05, 0.05, 0.10, 1.0   # inside one frame: p99.9, p99.9, p99.9, largest
STATES = list(ARM_BACK_SHARE)                                           # the judged states, in the order of the tables
STANDING_RELOAD = 'reload standing'
JUDGED = (*STATES, STANDING_RELOAD)
ONE_HAND = ('free arms', 'pistol 1H', 'reload', STANDING_RELOAD)       # the left hand does not hold the gun (all the time)
UNKNOWN = 'no state'

MIN_FRAMES = 40
SETTLE_S = 1.0                 # left out after a change of settings
STATE_AGE_S = 0.75             # a state line is written at least every 0.5 s
PAIR_S = (0.002, 0.1)          # neighbouring frames for speeds and steps
STEP_CM = 0.5                  # a trunk length that changes by more between two frames is a jump
SCALE_OFF = 0.001              # a recorded scale further from 1 gets a note
BARREL = np.array([0.0, 1.0, 0.0])


# ------------------------------------------------------------------------------------------------------------------ log
MOTION_RE = re.compile(r'UTPP MOTION t=.*? clip=-?\d+:(\S+) .*? ov=(\d)/(\d)/(\d)(\d)\b.*? trav=(\d+):.*? act=(\d+) reloadUpper=([\d.]+)')
MASK_RE = re.compile(r'UTPP MMMASK (?:on|off) reasons=0x([0-9A-Fa-f]+)')
GATE_RE = re.compile(r'UTPP MMGATE gate=0x([0-9A-Fa-f]+).*? psm=0x([0-9A-Fa-f]+)')
# Setting calls that change the measured pose; the text in the brackets is the value.
SETTING_RE = re.compile(r'UTPPSet(OwnProportions|BodyFigure|MotionShoulderNarrow|MotionFeminineFigure|MMNaturalStance|MMUprightPosture)\(([^)]*)\)(?: -> (\d))?')
NUMBER_RE = re.compile(r'-?\d+(?:\.\d+)?')
MASK_MELEE = 1
GATE_STATE, GATE_MELEE = 0x110, 0x400     # bits of the gate: the game's movement state, a melee action
PSM_DETAIL = 0x40                        # a movement state the mod may still draw (aim walk, jump)
GAITS = ((r'Jump|Fall|Land', 'jump'), (r'Slide', 'slide'), (r'Crouch', 'crouched'), (r'Sprint', 'sprint'), (r'Run', 'run'), (r'Walk', 'walk'),
         (r'Idle|Break|Stand_Turn', 'idle'))


def gate_state(gate, psm):
    """'' while the mod draws the body, otherwise who has it."""
    if gate & GATE_MELEE:
        return 'melee'
    return 'game pose' if gate & ~GATE_STATE or (gate and psm != PSM_DETAIL) else ''


def state_of(clip, overlay, aim, crouched, traversal, action, reload_upper, melee=False):
    """(state, gait) of one frame drawn by the mod; gait only for free arms."""
    if traversal:
        return 'traversal', ''
    if melee:
        return 'melee', ''
    if re.search(r'Dash|Dodge', clip):
        return 'dodge', ''
    if overlay not in (0, 1, 2, 3):
        return {4: 'injured', 5: 'game weapon pose'}.get(overlay, 'other'), ''
    if reload_upper >= 0.5:
        return STANDING_RELOAD, ''                     # the game's reload clip owns the arms and the clavicles
    if action == 2:
        return 'reload', ''
    if action:
        return 'firing', ''
    if overlay == 0:
        gait = next((name for pattern, name in GAITS if re.search(pattern, clip)), 'other')
        return 'free arms', 'crouched' if crouched and gait != 'jump' else gait
    if overlay == 2:
        return 'pistol 1H', ''
    if overlay == 3:
        return 'pistol 2H aim' if aim == 2 else 'pistol 2H low/ready', ''
    return 'long gun ' + {0: 'relaxed', 1: 'ready'}.get(aim, 'aim'), ''


class Steps:
    """A value that holds from its line in the log to the next one."""

    def __init__(self, rows, first):
        self.t = np.array([r[0] for r in rows], dtype=float)
        self.v = [first] + [r[1] for r in rows]

    def index(self, sec):
        return np.searchsorted(self.t, sec, 'right')

    def age(self, sec):
        i = self.index(sec)
        return np.where(i > 0, sec - np.concatenate([[0.0], self.t])[i], np.inf)


class Log:
    def __init__(self, path, day):
        motion, mask, gate, settings, now = [], [], [], [], {}
        for ts, line in self._lines(path, day):
            if 'UTPP MOTION t=' in line:
                m = MOTION_RE.search(line)
                if m:
                    clip, ov, aim, crouched, _, trav, act, reload_upper = m.groups()
                    motion.append((ts, (clip, int(ov), int(aim), crouched != '0', int(trav) != 0, int(act), float(reload_upper))))
            elif 'UTPP MMMASK ' in line:
                m = MASK_RE.search(line)
                if m:
                    mask.append((ts, bool(int(m.group(1), 16) & MASK_MELEE)))
            elif 'UTPP MMGATE ' in line:
                m = GATE_RE.search(line)
                if m:
                    gate.append((ts, gate_state(int(m.group(1), 16), int(m.group(2), 16))))
            elif 'UTPPSet' in line:
                m = SETTING_RE.search(line)
                if m and m.group(3) != '0' and now.get(m.group(1)) != m.group(2).strip():   # `-> 0` = refused
                    now = dict(now, **{m.group(1): m.group(2).strip()})
                    settings.append((ts, now))
        self.motion, self.mask, self.gate = Steps(motion, None), Steps(mask, False), Steps(gate, '')
        self.settings = Steps(settings, {})

    @staticmethod
    def _lines(path, day):
        if not path:
            return
        with pm.open_log_parts(path) as f:
            for line in f:
                if 'UTPP MOTION t=' in line or 'UTPP MMMASK ' in line or 'UTPP MMGATE ' in line or 'UTPPSet' in line:
                    m = pm.TS_RE.match(line)
                    if m:
                        yield (pm._ts(m) - day).total_seconds(), line

    def states(self, sec):
        """State and gait of every frame."""
        out, known = np.full((2, len(sec)), '', dtype=object), {}
        im, ik, ig = self.motion.index(sec), self.mask.index(sec), self.gate.index(sec)
        fresh = self.motion.age(sec) <= STATE_AGE_S
        for f in range(len(sec)):
            key = (im[f] if fresh[f] else 0, self.mask.v[ik[f]], self.gate.v[ig[f]])
            if key not in known:
                m = self.motion.v[key[0]]
                known[key] = (key[2], '') if key[2] else (UNKNOWN, '') if m is None else state_of(*m, melee=key[1])
            out[0, f], out[1, f] = known[key]
        return out


# ------------------------------------------------------------------------------------------------------------------ recording
def pose_files(path):
    if os.path.isfile(path):
        return [path]
    for folder in (path, os.path.join(path, 'logs')):
        found = sorted(glob.glob(os.path.join(folder, '*.utpppose')))
        if found:
            return found
    raise SystemExit('%s: no *.utpppose recording' % path)


def load_parts(path, files):
    """-> (Recording, data, start of the last file): all files that show the same rig as the last file of V, joined."""
    headers = sorted(((pm.phr.read_header(f), f) for f in files), key=lambda x: (x[0].start_key(), x[1]))
    counts = [h.rig_count for h, _ in headers]
    own = next((c for c in reversed(counts) if c in pm.BODY_OF_RIGCOUNT), None)
    if own is None:
        raise SystemExit('%s: not a recording of V in third person (%d bones)' % (path, counts[-1]))
    notes, parts = [], []
    others = [c for c in counts if c != own]
    if others:
        notes.append('%d of %d files show another rig (%s bones) and are left out' % (len(others), len(counts), ', '.join(map(str, sorted(set(others))))))
    for h, f in headers:
        if h.rig_count != own:
            continue
        try:
            parts.append(pm.load_recording([f], BONES))
        except ValueError as e:                                            # no complete block, or a damaged one
            notes.append('%s: %s; left out' % (os.path.basename(f), str(e).partition(' in ')[0]))
    if not parts:
        raise SystemExit('\n'.join(['%s: no frames of V' % path] + notes))
    last = parts[-1][0]
    same = [(r, d) for r, d in parts if (r.names, r.parent) == (last.names, last.parent)]
    if len(same) < len(parts):
        notes.append('%d files with another list of bones are left out' % (len(parts) - len(same)))
    rec = same[0][0]
    for r, d in same:
        d['sec'] = d['sec'] + (r.day - rec.day).total_seconds()
        notes += [n for n in r.notes if n not in notes]
    data = {k: np.concatenate([d[k] for _, d in same]) for k in ('sec', 'q', 't')}
    data['keep'] = same[0][1]['keep']
    rec.notes = notes + scale_note(same)
    return rec, data, rec.wall(same[-1][1]['sec'][0])


def scale_note(parts):
    """The kinematics used here know no scale: names the bones that were recorded with one (first block of every file)."""
    worst = {}
    for rec, data in parts:
        values = next(v for stream, _, _, _, v in pm.phr.iter_blocks(rec.group) if stream == 0)[:, data['keep']][..., 8:11]
        for i, k in enumerate(data['keep']):
            scale = values[:, i].ravel()
            off = np.where(np.isfinite(scale), np.abs(scale - 1.0), np.inf)
            if off.max() > max(SCALE_OFF, worst.get(rec.names[k], (0.0,))[0]):
                worst[rec.names[k]] = (off.max(), scale[off.argmax()])
    if not worst:
        return []
    shown = sorted(worst.items(), key=lambda x: -x[1][0])[:4]
    return ['SCALE: %d measured bones or parents were recorded with a scale other than 1 (%s); no value here contains it' % (
        len(worst), ', '.join('%s %.3f' % (n, v) for n, (_, v) in shown))]


def log_of(files, start):
    """The log next to the recording: of the sessions that had begun at `start`, the newest."""
    import gt_log
    stamp = (start + datetime.timedelta(seconds=1)).strftime('utpp-%Y-%m-%d-%H-%M-%S')
    begun = [p for p in gt_log.plugin_log_files(os.path.dirname(os.path.abspath(files[0]))) if os.path.basename(p)[:len(stamp)] <= stamp]
    return begun[-1] if begun else None


def split_selection(text):
    path, at, choice = text.rpartition('@')
    return (path, choice) if at and not os.path.exists(text) else (text, '')


def scenario_windows(path, name, day):
    import gt_posemeter
    plan = os.path.join(path, 'gametest', 'plan.json')
    if not os.path.isfile(plan):
        raise SystemExit('%s: no gametest/plan.json, scenario %r is not known' % (path, name))
    with open(plan, encoding='utf-8') as f:
        windows = gt_posemeter.build_windows([], json.load(f).get('runs', []))
    out = [((a - day).total_seconds(), (b - day).total_seconds()) for label, a, b in windows if label.partition('#')[0] == name]
    if not out:
        raise SystemExit('%s: scenario %r was not played (%s)' % (path, name, ', '.join(sorted({w[0].partition('#')[0] for w in windows}))))
    return out


def windows_of(path, choice, day, first):
    """Chosen time windows (s since midnight before the recording), or None for everything. first: time of the first frame."""
    if not choice or choice.isdigit():
        return None
    m = re.fullmatch(r'(\d\d?:\d\d:\d\d(?:\.\d+)?)-(\d\d?:\d\d:\d\d(?:\.\d+)?)', choice)
    if not m:
        return scenario_windows(path, choice, day)
    low, high = pm.phr.make_window(*m.groups())
    after_midnight = 86400.0 if high < first else 0.0
    return [(low + after_midnight, high + after_midnight)]


# ------------------------------------------------------------------------------------------------------------------ measures
def norm(v):
    return np.linalg.norm(v, axis=-1)


def chest_rest(body):
    """Model rotation of the chest bone at rest (its x along the spine, its z to the right)."""
    a = np.radians(CHEST_LEAN_DEG[body]) / 2
    return np.array([np.cos(a), np.sin(a), np.cos(a), np.sin(a)]) / np.sqrt(2)


def segment_cm(P, name):
    """Length of a segment per frame: [N, 1], or [N, 2] for left and right."""
    if name in ('spine', 'neck'):
        return sum(norm(P[a] - P[b]) for a, b in SEGMENTS[name])[:, None]
    (bone, parent), = SEGMENTS[name]
    return np.stack([norm(P[s + bone] - P[parent if parent == 'Spine3' else s + parent]) for s in SIDES], 1)


def bend_deg(a, b, c):
    u, v = b - a, c - b
    return np.degrees(np.arctan2(norm(np.cross(u, v)), (u * v).sum(-1)))


def measures(Q, P, body):
    """Values per frame. Q: model rotations, P: model positions in cm."""
    m = {k: norm(P['Left' + b] - P['Right' + b]) for k, b in (('joints', 'Arm'), ('elbows', 'ForeArm'), ('hands', 'Hand'))}
    to_chest = pm.qmul(np.broadcast_to(chest_rest(body), Q['Spine3'].shape), pm.qconj(Q['Spine3']))
    angles = []
    for s, sign in zip(SIDES, (-1.0, 1.0)):
        v = pm.qrotate(to_chest, P[s + 'Arm'] - P[s + 'Shoulder']) * [sign, 1.0, 1.0]
        angles.append((-np.degrees(np.arctan2(v[:, 1], v[:, 0])), -np.degrees(np.arctan2(v[:, 2], np.hypot(v[:, 0], v[:, 1])))))
    m['back'], m['down'] = np.mean(angles, axis=0)
    m['back L'], m['back R'] = (a[0] for a in angles)
    m['head'] = P['Head'][:, 2]
    for s in SIDES:
        m['knee ' + s[0]] = bend_deg(P[s + 'UpLeg'], P[s + 'Leg'], P[s + 'Foot'])
    lengths = {k: segment_cm(P, k) for k in SEGMENTS}
    m.update({k: v.mean(1) for k, v in lengths.items()})
    m['trunk'] = np.concatenate([lengths[k] for k in ('spine', 'neck', 'girdle', 'clavicle')], 1)     # every side for itself, for the jumps
    own = OWN_CM[body]
    m['arm over'] = 100.0 * ((lengths['upper arm'] + lengths['forearm']).max(1) / (own['upper arm'] + own['forearm']) - 1.0)
    for s in SIDES:
        if 'WeaponRight' in P:
            m['gun ' + s[0]] = norm(P[s + 'Hand'] - P['WeaponRight'])
        m['joint ' + s[0]] = P[s + 'Arm'] - P['Spine3']                    # vectors, for the speed
    return m


def joint_speed(sec, vector, inside):
    """99th percentile (cm/s) over neighbouring frames that are both inside."""
    dt = np.diff(sec)
    ok = inside[1:] & inside[:-1] & (dt > PAIR_S[0]) & (dt < PAIR_S[1])
    return float(np.percentile(norm(np.diff(vector, axis=0))[ok] / dt[ok], 99)) if ok.any() else None


def summary(m, sec, inside):
    med = lambda k: float(np.median(m[k][inside]))
    row = {k: med(k) for k in ('joints', 'elbows', 'hands', 'back', 'back L', 'back R', 'down', 'head', 'knee L', 'knee R', *SEGMENTS)}
    row['frames'] = int(inside.sum())
    row['joints p5'], row['joints p95'] = (float(x) for x in np.percentile(m['joints'][inside], (5, 95)))
    row['arm back share'] = 100.0 * float((m['arm over'][inside] > ARM_OVER).mean())
    row['arm back most'] = max(0.0, float(m['arm over'][inside].max()))
    for s in 'LR':
        if 'gun ' + s in m:
            row['gun ' + s] = med('gun ' + s)
        row['speed ' + s] = joint_speed(sec, m['joint ' + s], inside)
    return row


def within_frame(before, after, inside, two_hands):
    """What the last write did to the held gun: before / after = (rotations, positions) of the same frames."""
    (Q0, P0), (Q1, P1) = before, after
    pick = lambda x: x[inside]
    q0, q1 = pick(Q0['WeaponRight']), pick(Q1['WeaponRight'])
    barrel = pm.qrotate(q0, np.broadcast_to(BARREL, (len(q0), 3)))
    move = pick(P1['WeaponRight']) - pick(P0['WeaponRight'])
    along = (move * barrel).sum(1)
    across = norm(move - along[:, None] * barrel)
    turned = pm.qrotate(q1, np.broadcast_to(BARREL, (len(q1), 3)))
    turn = np.degrees(np.arctan2(norm(np.cross(barrel, turned)), (barrel * turned).sum(1)))
    on_gun = lambda q, P, hand: pm.qrotate(pm.qconj(q), pick(P[hand]) - pick(P['WeaponRight']))
    slip = {s[0]: norm(on_gun(q1, P1, s + 'Hand') - on_gun(q0, P0, s + 'Hand')) for s in SIDES}
    joints = lambda P: float(np.median(norm(pick(P['LeftArm']) - pick(P['RightArm']))))
    row = {'frames': int(inside.sum()), 'joints before': joints(P0), 'joints after': joints(P1), 'along': float(np.median(along)),
           'across': float(np.percentile(across, 99.9)), 'turn': float(np.percentile(turn, 99.9)),
           'head': float(np.median(pick(P1['Head'])[:, 2] - pick(P0['Head'])[:, 2]))}
    for s in 'LR' if two_hands else 'R':
        row['hand ' + s], row['hand %s most' % s] = float(np.percentile(slip[s], 99.9)), float(slip[s].max())
    return row


# ------------------------------------------------------------------------------------------------------------------ judgement
def wanted(state, key, body, slider=0.0):
    """(low, high) of a value of this state, tolerance included, or None. slider: shoulder width setting (cm)."""
    if state not in JUDGED:
        return None
    if key == 'joints':
        band = JOINTS_CM[body].get('reload' if state == STANDING_RELOAD else state)
        return (band[0] + slider - TOL_JOINTS, band[1] + slider + TOL_JOINTS) if band else None
    tolerance = {'back': TOL_ANGLE, 'down': TOL_ANGLE, 'back L': TOL_SIDE, 'back R': TOL_SIDE}.get(key)
    if tolerance and state not in ('pistol 2H aim', STANDING_RELOAD):      # there the reach / the game's clip decides
        band = CLAVICLE_DEG[body]['free' if state == 'free arms' else 'weapon'][key == 'down']
        return (band[0] - tolerance, band[1] + tolerance) if band else None
    if key in SEGMENTS:
        own = OWN_CM[body][key] + (slider / 2 / 0.91 if key == 'clavicle' else 0.0)     # 0.91: slope of the clavicle against the sideways axis
        return own - TOL_LENGTH, own + TOL_LENGTH
    if key == 'arm back share':
        return 0.0, MAN_ARM_SHARE if body == 'man' else ARM_BACK_SHARE['reload' if state == STANDING_RELOAD else state] + TOL_SHARE
    if key == 'arm back most':
        return 0.0, MAN_ARM_MOST if body == 'man' else ARM_BACK_MOST
    return None


def wanted_in_frame(key):
    high = {'across': GUN_ACROSS_CM, 'turn': GUN_TURN_DEG, 'hand L': GUN_HAND_CM, 'hand R': GUN_HAND_CM, 'hand L most': GUN_HAND_MOST_CM,
            'hand R most': GUN_HAND_MOST_CM}.get(key)
    return None if high is None else (0.0, high)


def off_by(value, limits):
    """How far a value lies outside its limits (signed), 0 inside, None without a judgement. A value that is no number is not inside."""
    if limits is None or value is None:
        return None
    return 0.0 if limits[0] <= value <= limits[1] else value - limits[0] if value < limits[0] else value - limits[1]


# ------------------------------------------------------------------------------------------------------------------ one recording
def shoulder_slider(settings, body):
    numbers = NUMBER_RE.findall(settings.get('BodyFigure', ''))           # female and male shoulder width, female and male arm distance
    return float(numbers[body == 'man']) if len(numbers) == 4 else 0.0


def analyze(recording, log_path=None):
    """-> dict(body, groups=[dict(number, settings, slider, rows={state: values}, gaits={gait: values}, in_frame={state: values}, ...)], ...)"""
    path, choice = split_selection(recording)
    files = pose_files(path)
    rec, data, start = load_parts(path, files)
    body = pm.BODY_OF_RIGCOUNT.get(rec.rig_count)
    missing = [b for b in BONES if b not in rec.cat and b != 'WeaponRight']
    if missing:
        raise SystemExit('%s: not a recording of V in third person (%d bones, without %s)' % (path, rec.rig_count, ', '.join(missing[:4])))
    order = np.argsort(data['sec'], kind='stable')
    for k in ('sec', 'q', 't'):
        data[k] = data[k][order]
    sec = data['sec']
    posed = []
    for stage in (0, 1):
        fk = pm.forward_kinematics(rec, data, stage, BONES)
        posed.append(({n: x[0] for n, x in fk.items()}, {n: x[1] * 100.0 for n, x in fk.items()}))
    if log_path is None:
        log_path = log_of(files, start)
    log = Log(log_path, rec.day)
    state, gait = log.states(sec)
    chosen = np.ones(len(sec), bool)
    windows = windows_of(path, choice, rec.day, sec[0])
    if windows is not None:
        chosen = np.any([(sec >= a) & (sec <= b) for a, b in windows], axis=0)
    chosen &= log.settings.age(sec) > SETTLE_S
    broken = chosen & ~np.all([np.isfinite(v).all(1) for pose in posed for part in pose for v in part.values()], axis=0)
    if broken.any():
        rec.notes.append('NOT FINITE: a bone in %d frames, the first at %s; these frames are left out' % (broken.sum(), pm.phr.clock(sec[broken][0])))
    chosen &= ~broken
    m = measures(*posed[1], body)
    changed = np.zeros(len(sec), bool)                                     # the last write changed a bone length
    for k in SEGMENTS:
        changed |= (np.abs(segment_cm(posed[1][1], k) - segment_cm(posed[0][1], k)) > 0.02).any(1)
    keys = [tuple(sorted(s.items())) for s in log.settings.v]
    numbers = {k: i + 1 for i, k in enumerate(dict.fromkeys(keys[i] for i in log.settings.index(sec[chosen])))}
    group_of = np.array([numbers.get(k, 0) for k in keys])[log.settings.index(sec)]
    out = dict(recording=os.path.basename(os.path.abspath(path)) + ('@' + choice if choice else ''), body=body, frames=int(chosen.sum()),
               log=os.path.basename(log_path) if log_path else None, notes=rec.notes, groups=[])
    for key, number in numbers.items():
        if choice.isdigit() and int(choice) != number:
            continue
        inside = chosen & (group_of == number)
        slider = shoulder_slider(dict(key), body)
        g = dict(number=number, settings=dict(key), slider=slider, frames=int(inside.sum()), start=pm.phr.clock(sec[inside][0]), rows={}, gaits={}, in_frame={}, short={})
        names = [s for s in JUDGED if s in state[inside]] + sorted(set(state[inside]) - set(JUDGED))
        for s in names:
            pick = inside & (state == s)
            if pick.sum() < MIN_FRAMES:
                g['short'][s] = int(pick.sum())
                continue
            g['rows'][s] = summary(m, sec, pick)
            if s in STATES and s != 'free arms' and 'WeaponRight' in rec.cat and (pick & changed).sum() >= MIN_FRAMES:
                g['in_frame'][s] = within_frame(*posed, pick & changed, s not in ONE_HAND)
        for name in dict.fromkeys([n for _, n in GAITS] + ['other']):
            pick = inside & (state == 'free arms') & (gait == name)
            if pick.sum() >= MIN_FRAMES:
                g['gaits'][name] = summary(m, sec, pick)
        if g['rows']:
            g.update(trunk_check(m, sec, inside & ~np.isin(state, ('game pose', UNKNOWN)), body, slider))
            g['changed share'] = 100.0 * float(changed[inside].mean())
            out['groups'].append(g)
        else:
            out['notes'].append('group %d, from %s, has no row. %s' % (number, g['start'], too_short(g)))
    if not out['groups']:
        raise SystemExit('\n'.join(['%s: no state with %d frames in the chosen part' % (recording, MIN_FRAMES)] + out['notes']))
    return out


def trunk_check(m, sec, inside, body, slider):
    """Share of the frames at the body's own neck and clavicle length, and the jumps of the trunk lengths between two frames."""
    if inside.sum() < 2:
        return {}
    at_own = np.ones(len(sec), bool)
    for k in ('neck', 'clavicle'):
        low, high = wanted('free arms', k, body, slider)
        at_own &= (m[k] >= low) & (m[k] <= high)
    dt = np.diff(sec)
    pair = inside[1:] & inside[:-1] & (dt < PAIR_S[1])
    steps = np.where(pair, np.abs(np.diff(m['trunk'], axis=0)).max(1), 0.0)
    first = int(np.argmax(steps))
    return {'own share': 100.0 * float(at_own[inside].mean()), 'length steps': int((steps > STEP_CM).sum()), 'largest step': float(steps[first]),
            'largest step at': pm.phr.clock(sec[first + 1])}


# ------------------------------------------------------------------------------------------------------------------ output
TABLES = [('Widths, angles, heights', [('joints', 1), ('elbows', 1), ('hands', 1), ('back', 1), ('back L', 1), ('back R', 1), ('down', 1), ('head', 1), ('knee L', 0), ('knee R', 0)]),
          ('Bone lengths', [(k, 2) for k in SEGMENTS]),
          ('Reach, gun, movement', [('arm back share', 0), ('arm back most', 1), ('gun R', 1), ('gun L', 1), ('speed L', 0), ('speed R', 0)])]
IN_FRAME = [('joints before', 1), ('joints after', 1), ('along', 1), ('across', 3), ('turn', 3), ('hand R', 3), ('hand R most', 2), ('hand L', 3),
            ('hand L most', 2), ('head', 1)]


def cell(value, digits, off=None):
    return '-' if value is None else '%.*f%s' % (digits, value, '' if off is None else '*' if off else ' ')


def print_table(title, head, rows, log):
    wide = [max(len(str(r[i])) for r in [head] + rows) for i in range(len(head))]
    log('')
    log(title)
    for r in [head] + rows:
        log('  ' + str(r[0]).ljust(wide[0]) + ''.join('  ' + str(c).rjust(w) for c, w in zip(r[1:], wide[1:])))


def describe(settings):
    return ', '.join('%s %s' % kv for kv in sorted(settings.items())) or 'no setting calls in the log'


def too_short(group):
    return 'Fewer than %d frames: %s' % (MIN_FRAMES, ', '.join('%s %d' % kv for kv in group['short'].items())) if group['short'] else ''


def result(values, judged):
    """The last line: 'nothing' only when there was something to judge."""
    return values or ('nothing' if judged else 'NOT JUDGED, no state of the wanted figure was measured')


def outside(group, body):
    """[(state, measure, value, (low, high), off by, digits)] of everything outside the wanted figure."""
    digits = {k: d for _, columns in TABLES for k, d in columns}
    digits.update(IN_FRAME)
    out = []
    for rows, limits in ((group['rows'], lambda s, k: wanted(s, k, body, group['slider'])), (group['in_frame'], lambda s, k: wanted_in_frame(k))):
        for s, row in rows.items():
            for k, v in row.items():
                off = off_by(v, limits(s, k))
                if off:
                    out.append((s, k, v, limits(s, k), off, max(digits.get(k, 1), 1)))
    return out


def report(res, log=print):
    log('%s: %s, %d frames, log %s' % (res['recording'], res['body'], res['frames'], res['log'] or 'missing'))
    for n in res['notes']:
        log('note: ' + n)
    for g in res['groups']:
        log('')
        log('=== group %d, from %s, %d frames: %s' % (g['number'], g['start'], g['frames'], describe(g['settings'])))
        for title, columns in TABLES:
            rows = []
            for s, row in g['rows'].items():
                line = [s, row['frames']]
                for k, d in columns:
                    line.append(cell(row.get(k), d, off_by(row.get(k), wanted(s, k, res['body'], g['slider']))))
                    if k == 'joints':
                        line.append('%.1f-%.1f' % (row['joints p5'], row['joints p95']))
                rows.append(line)
                if s == 'free arms':
                    for name, sub in g['gaits'].items():
                        line = ['   ' + name, sub['frames']]
                        for k, d in columns:
                            line.append(cell(sub.get(k), d) + ' ')
                            if k == 'joints':
                                line.append('%.1f-%.1f' % (sub['joints p5'], sub['joints p95']))
                        rows.append(line)
            head = ['state', 'frames']
            for k, _ in columns:
                head += [k + ' ', 'p5-p95'] if k == 'joints' else [k + ' ']
            print_table(title, head, rows, log)
        if g['in_frame']:
            print_table('Frames with changed bone lengths, before and after the last write (gun: median along the barrel, 99.9th percentile of the rest)', ['state', 'frames'] + [k + ' ' for k, _ in IN_FRAME],
                        [[s, r['frames']] + [cell(r.get(k), d, off_by(r.get(k), wanted_in_frame(k))) for k, d in IN_FRAME] for s, r in g['in_frame'].items()], log)
        log('')
        log('Bone lengths changed by the last write in %.1f %% of the frames.' % g['changed share'])
        if 'own share' in g:
            log("At the body's own neck and clavicle length: %.1f %% of the frames on foot. Jumps of a trunk length above %.1f cm: %d; largest step %.2f cm at %s."
                % (g['own share'], STEP_CM, g['length steps'], g['largest step'], g['largest step at']))
        if g['short']:
            log(too_short(g))
        found = outside(g, res['body'])
        log('Outside the wanted figure: %s' % result('%d values' % len(found) if found else '', set(g['rows']) & set(JUDGED)))
        for s, k, v, (low, high), off, d in found:
            log('  %-20s %-15s %8.*f   wanted %.*f to %.*f   %+.*f' % (s, k, d, v, d, low, d, high, d, off))


def single_group(res):
    if len(res['groups']) == 1:
        return res['groups'][0]
    raise SystemExit('%s holds %d groups of settings; choose one with @number:\n%s' % (
        res['recording'], len(res['groups']), '\n'.join('  @%d  %s, %d frames: %s' % (g['number'], g['start'], g['frames'], describe(g['settings'])) for g in res['groups'])))


def compare(before, after):
    """[dict(state, measure, before, after, change, low, high, verdict)] for the states of both recordings."""
    if before['body'] != after['body']:
        raise SystemExit('two bodies: %s and %s' % (before['body'], after['body']))
    a, b = single_group(before), single_group(after)
    out = []
    for s in a['rows']:
        if s not in b['rows']:
            continue
        for _, columns in TABLES:
            for k, _ in columns:
                x, y = a['rows'][s].get(k), b['rows'][s].get(k)
                if x is None or y is None:
                    continue
                limits = wanted(s, k, after['body'], b['slider'])
                if k.startswith('speed') and s in STATES:
                    limits = (0.0, x * TOL_SPEED)
                off = off_by(y, limits)
                verdict = '' if off is None else 'ok' if not off else 'outside by %+.2f' % off
                if off and not k.startswith('speed'):
                    was = abs(off_by(x, limits))
                    verdict += ', closer' if abs(off) < was - 0.02 else ', farther' if abs(off) > was + 0.02 else ', same'
                out.append(dict(state=s, measure=k, before=x, after=y, change=y - x, low=limits and limits[0], high=limits and limits[1], verdict=verdict))
    if not out:
        raise SystemExit('no state is in both recordings: %s / %s' % (', '.join(a['rows']), ', '.join(b['rows'])))
    return out


def report_comparison(before, after, rows, log=print):
    a, b = single_group(before), single_group(after)
    digits = {k: d for _, columns in TABLES for k, d in columns}
    log('%s before and after' % before['body'])
    for name, res, g in (('before', before, a), ('after', after, b)):
        log('%-6s %s, group %d, %d frames, log %s: %s' % (name, res['recording'], g['number'], g['frames'], res['log'] or 'missing', describe(g['settings'])))
        for n in res['notes'] + [too_short(g)] * bool(g['short']):
            log('       note: ' + n)
    for s in dict.fromkeys(r['state'] for r in rows):
        lines = []
        for r in rows:
            if r['state'] == s:
                d = digits[r['measure']]
                goal = '' if r['low'] is None else 'at most %.*f' % (d, r['high']) if r['low'] == 0.0 else '%.*f to %.*f' % (max(d, 1), r['low'], max(d, 1), r['high'])
                lines.append([r['measure'], '%.*f' % (d, r['before']), '%.*f' % (d, r['after']), '%+.*f' % (d, r['change']), goal, r['verdict']])
        print_table('%s (%d / %d frames)' % (s, a['rows'][s]['frames'], b['rows'][s]['frames']), ['measure', 'before', 'after', 'change', 'wanted', 'result'], lines, log)
    lonely = ['%s only %s' % (s, name) for name, x, y in (('before', a, b), ('after', b, a)) for s in x['rows'] if s not in y['rows']]
    log('')
    if lonely:
        log('Not compared: ' + ', '.join(lonely))
    judged = [r for r in rows if r['verdict']]
    bad = [r for r in judged if r['verdict'] != 'ok']
    log('Outside the wanted figure after: %s' % result('%d of %d judged values%s' % (len(bad), len(judged), '' if not bad else ' (%s)' % ', '.join(
        '%s %s' % (r['state'], r['measure']) for r in bad)) if judged else '', judged))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('recording')
    ap.add_argument('--compare', metavar='AFTER', help='a second recording: both side by side')
    ap.add_argument('--log', help='mod log of the recording (default: the one next to it)')
    ap.add_argument('--compare-log', help='mod log of the second recording')
    ap.add_argument('--json', help='also write the numbers to this file')
    a = ap.parse_args(argv)
    res = analyze(a.recording, a.log)
    if a.compare:
        after = analyze(a.compare, a.compare_log)
        rows = compare(res, after)
        report_comparison(res, after, rows)
        res = dict(before=res, after=after, comparison=rows)
    else:
        report(res)
    if a.json:
        with open(a.json, 'w', encoding='utf-8', newline='\n') as f:
            json.dump(res, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
