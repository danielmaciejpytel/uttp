"""Tests of measure_figure.py.

  python -I test_measure_figure.py

Small recordings are made up from known joint positions and written in the recording format into a temporary folder, with a matching mod log.
One test reads the stored slice of a real session (gametest/testdata). Needs numpy and Windows (the recording reader uses its compression API).
"""
import contextlib
import datetime
import io
import json
import os
import struct
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import measure_figure as mf  # noqa: E402  (also puts tools/gametest and tools/analysis on the import path)
import make_pose_metrics_fixture as mk  # noqa: E402

pm = mf.pm
HZ = 10_000_000
FPS = 50
T0 = 3600.0                                      # the recording starts at 01:00:00
PARENT = {'Root': None, 'Hips': 'Root', 'Spine': 'Hips', 'Spine1': 'Spine', 'Spine2': 'Spine1', 'Spine3': 'Spine2', 'Neck': 'Spine3', 'Head': 'Neck',
          'WeaponRight': 'RightHand'}
for _s in mf.SIDES:
    PARENT.update({_s + 'Shoulder': 'Spine3', _s + 'Arm': _s + 'Shoulder', _s + 'ForeArm': _s + 'Arm', _s + 'Hand': _s + 'ForeArm',
                   _s + 'UpLeg': 'Hips', _s + 'Leg': _s + 'UpLeg', _s + 'Foot': _s + 'Leg'})
NAMES = list(PARENT)
# Model rotation of the chest bone at rest.
CHEST_REST = {'woman': (0.706992, 0.012718, 0.706992, 0.012718), 'man': (0.707068, 0.007385, 0.707068, 0.007384)}
RIG_COUNT = {body: count for count, body in pm.BODY_OF_RIGCOUNT.items()}


def turn(axis, degrees):
    q = np.zeros(4)
    q['xyz'.index(axis)], q[3] = np.sin(np.radians(degrees) / 2), np.cos(np.radians(degrees) / 2)
    return q


def figure(body='woman', back=23.0, down=15.0, own=True, trunk=(0.0, 0.0, 0.0, 1.0), knee=25.0, **length):
    """(rotations, positions in cm) of a standing pose. `back` may be one angle for each side, `trunk` turns everything above the hips, `length`
    overrides single lengths."""
    size = dict(mf.OWN_CM[body])
    if body == 'woman' and not own:
        size.update({'spine': 32.65, 'neck': 17.45, 'girdle': 16.82, 'clavicle': 17.42, 'upper arm': 29.04, 'forearm': 27.53})
    size.update({k.replace('_', ' '): v for k, v in length.items()})
    Q = {n: np.array([0.0, 0.0, 0.0, 1.0]) for n in NAMES}
    P = {'Root': np.zeros(3), 'Hips': np.array([0.0, 0.0, 98.0])}
    up = np.array([0.0, 0.0, 1.0])
    rel = {'Spine%s' % i: up * size['spine'] / 4 * (k + 1) for k, i in enumerate(('', '1', '2', '3'))}
    chest = rel['Spine3']
    rel['Neck'] = chest + up * size['neck']
    rel['Head'] = rel['Neck'] + up * 13.6
    d = np.radians(down)
    for s, sign, b in zip(mf.SIDES, (-1.0, 1.0), np.radians(np.broadcast_to(back, 2))):
        root = np.array([sign * 1.8, 0.0, np.sqrt(size['girdle'] ** 2 - 1.8 ** 2)])
        rel[s + 'Shoulder'] = chest + root
        rel[s + 'Arm'] = rel[s + 'Shoulder'] + size['clavicle'] * np.array([sign * np.cos(d) * np.cos(b), -np.cos(d) * np.sin(b), -np.sin(d)])
        rel[s + 'ForeArm'] = rel[s + 'Arm'] + size['upper arm'] * np.array([sign * 0.28, 0.0, -0.96])
        rel[s + 'Hand'] = rel[s + 'ForeArm'] + size['forearm'] * np.array([sign * 0.6, 0.0, -0.8])
    for n, v in rel.items():
        P[n] = P['Hips'] + pm.qrotate(np.array(trunk, dtype=float), v)
    Q['Spine3'] = pm.qmul(np.array(trunk, dtype=float), np.array(CHEST_REST[body]))
    k = np.radians(knee)
    for s, sign in zip(mf.SIDES, (-1.0, 1.0)):
        P[s + 'UpLeg'] = P['Hips'] + [sign * 9.0, 0.0, 0.0]
        P[s + 'Leg'] = P[s + 'UpLeg'] + [0.0, 0.0, -size['thigh']]
        P[s + 'Foot'] = P[s + 'Leg'] + size['calf'] * np.array([0.0, -np.sin(k), -np.cos(k)])
    P['WeaponRight'] = P['RightHand'] + [0.0, 6.0, 8.0]
    return Q, P


def move(pose, offset, *names):
    Q, P = pose
    P = dict(P, **{n: P[n] + np.asarray(offset, dtype=float) for n in names})
    return dict(Q), P


def records(pose):
    """[bones, 12] local records of one pose."""
    Q, P = pose
    out = np.zeros((len(NAMES), 12), dtype=np.float32)
    for i, n in enumerate(NAMES):
        p = PARENT[n]
        inverse = pm.qconj(Q[p]) if p else np.array([0.0, 0.0, 0.0, 1.0])
        out[i, :3] = pm.qrotate(inverse, P[n] - (P[p] if p else 0.0)) / 100.0
        out[i, 3] = 1.0
        out[i, 4:8] = pm.qmul(inverse, Q[n])
        out[i, 8:] = 1.0
    return out


def write_recording(folder, frames, body='woman', stamp='2026-12-25-01-00-00', rig=None, edit=None):
    """frames: [(pose before the last write, pose after it)], or single poses for both. rig: another number of bones than V has; edit(values)
    changes the records [frame, bone, stage, 12]."""
    h = pm.pc.Header()
    h.max_frames, h.qpc_hz, h.arm_ticks = 300, HZ, 1_000_000
    h.utc = tuple(int(x) for x in stamp.split('-')) + (0,)
    h.rig, h.rig_count = 1, rig or RIG_COUNT[body]
    h.streams = {0: ['before_mm', 'after_mm_and_aim']}
    h.names, h.game_index = list(NAMES), list(range(len(NAMES)))
    h.hashes, h.parents = list(range(1, len(NAMES) + 1)), [NAMES.index(PARENT[n]) if PARENT[n] else -1 for n in NAMES]
    known = {}
    rec = lambda pose: known.setdefault(id(pose), records(pose))
    values = np.stack([np.stack([rec(f[0]), rec(f[1])], 1) if isinstance(f[0], tuple) else np.stack([rec(f)] * 2, 1) for f in frames])
    if edit:
        edit(values)
    meta = np.zeros((len(frames), 4), dtype=np.int64)
    meta[:, 0] = h.arm_ticks + np.arange(len(frames)) * (HZ // FPS)
    path = os.path.join(folder, 'utpp-pose-ring-%s.utpppose' % stamp)
    mk.write_capture(path, h, h.game_index, meta, values.reshape(len(frames), -1), algorithm=0)
    return path


def at(seconds):
    return '[%s] [info    ] [ 10844] [UTPP] ' % (datetime.datetime(2026, 12, 25) + datetime.timedelta(seconds=T0 + seconds)).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def motion(seconds, clip='M_Neutral_Stand_Idle_Loop', ov='0/0/00', trav=0, act=0, reload_upper=0.0):
    return at(seconds) + ('UTPP MOTION t=0.030 db=11:PSD_Dense_Stand_Idles clip=495:%s ct=8.373 cost=-0.010 blend=0.75(live) rot=orient start=0 ov=%s '
                          'w=0:1.00 aimW=0.00 air=mode0,ttl0.00,land00 trav=%d:-@0.00 act=%d reloadUpper=%.2f shot=1:0/0:0:0.000:0 body=woman '
                          'bundle=woman rig=0x1 rigId=0x2 map=1:71/73' % (clip, ov, trav, act, reload_upper))


def gate(seconds, bits, psm):
    return at(seconds) + 'UTPP MMGATE gate=0x%X (was 0x0) psm=0x%X detail=-1 loco=1 tpp=1 w=1.00 debounced=0 melee=0x0' % (bits, psm)


def write_log(folder, lines, stamp='2026-12-25-01-00-00'):
    with open(os.path.join(folder, 'utpp-%s.log' % stamp), 'w', encoding='utf-8') as f:
        f.write('\n'.join(sorted(lines)) + '\n')


def cut(path, keep):
    """Shortens a recording: to keep(size of the whole file, size of its header) bytes."""
    with open(path, 'rb') as f:
        data = f.read()
    with open(path, 'wb') as f:
        f.write(data[:keep(len(data), struct.unpack_from('<I', data, 12)[0])])


def steady(start, end, **kw):
    return [motion(t, **kw) for t in np.arange(start, end, 0.5)]


class Case(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = tmp.name

    def sub(self, name):
        path = os.path.join(self.dir, name)
        os.makedirs(path)
        return path

    def run_main(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(mf.main(list(argv)), 0)
        return out.getvalue()

    def outside(self, res):
        return {(s, k) for s, k, *_ in mf.outside(res['groups'][0], res['body'])}


class Measures(Case):
    def test_known_figure(self):
        for body, trunk in (('woman', turn('z', 40.0)), ('woman', pm.qmul(turn('z', -70.0), turn('x', -25.0))), ('man', turn('y', 12.0))):
            with self.subTest(body=body):
                back, down = 23.0, 15.0
                Q, P = figure(body, back, down, trunk=trunk, knee=32.0)
                folder = self.sub('%s%d' % (body, len(os.listdir(self.dir))))
                write_recording(folder, [(Q, P)] * 60, body)
                write_log(folder, steady(0, 2))
                res = mf.analyze(folder)
                self.assertEqual(res['body'], body)
                row = res['groups'][0]['rows']['free arms']
                self.assertEqual(row['frames'], 60)
                own = mf.OWN_CM[body]
                want = {k: own[k] for k in mf.SEGMENTS}
                want['joints'] = 2 * (1.8 + own['clavicle'] * np.cos(np.radians(down)) * np.cos(np.radians(back)))
                want['elbows'] = want['joints'] + 2 * 0.28 * own['upper arm']
                want['hands'] = want['elbows'] + 2 * 0.6 * own['forearm']
                want.update({'head': P['Head'][2], 'gun R': 10.0, 'gun L': np.linalg.norm(P['LeftHand'] - P['WeaponRight'])})
                for k, v in want.items():
                    self.assertAlmostEqual(row[k], v, delta=0.01, msg=k)
                for k, v in (('back', back), ('down', down), ('knee L', 32.0), ('knee R', 32.0)):
                    self.assertAlmostEqual(row[k], v, delta=0.02, msg=k)
                self.assertEqual(row['arm back share'], 0.0)

    def test_the_last_write_of_a_frame_counts(self):
        folder = self.sub('a')
        write_recording(folder, [(figure(own=False), figure())] * 60)
        write_log(folder, steady(0, 2))
        row = mf.analyze(folder)['groups'][0]['rows']['free arms']
        self.assertAlmostEqual(row['clavicle'], mf.OWN_CM['woman']['clavicle'], delta=0.01)

    def test_joint_speed_leaves_out_other_states(self):
        base = figure()
        shift = lambda cm: move(base, (0.0, cm, 0.0), 'LeftArm', 'LeftForeArm', 'LeftHand')
        frames = [shift(9.0 * (i % 2)) for i in range(30)] + [shift(0.4 * (i % 2)) for i in range(70)] + [shift(9.0 * ((i + 1) % 2)) for i in range(30)]
        folder = self.sub('a')
        write_recording(folder, frames)
        write_log(folder, steady(0, 0.5, clip='M_Neutral_Dash_F') + steady(0.59, 1.9) + steady(1.99, 2.6, clip='M_Neutral_Dash_F'))
        row = mf.analyze(folder)['groups'][0]['rows']['free arms']
        self.assertEqual(row['frames'], 70)
        self.assertAlmostEqual(row['speed L'], 0.4 * FPS, delta=0.1)                      # 0.4 cm per frame
        self.assertAlmostEqual(row['speed R'], 0.0, delta=0.1)

    def test_stored_slice_of_a_session(self):
        data = os.path.join(HERE, '..', 'gametest', 'testdata')
        res = mf.analyze(os.path.join(data, 'pose_metrics_core.utpppose'), os.path.join(data, 'pose_metrics_core.session.txt'))
        self.assertEqual((res['body'], res['frames']), ('woman', 295))
        row, = res['groups'][0]['rows'].values()
        self.assertAlmostEqual(row['upper arm'], 29.04, delta=0.02)
        self.assertAlmostEqual(row['spine'], 32.65, delta=0.02)


class Files(Case):
    def test_all_files_with_the_rig_of_the_body_are_measured(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 100)
        write_recording(folder, [figure()] * 60, stamp='2026-12-25-01-00-03', rig=793)
        write_log(folder, steady(0, 8))
        note = '1 of %d files show another rig (793 bones) and are left out'
        res = mf.analyze(folder)                                                      # ends with the other rig
        self.assertEqual((res['body'], res['frames'], res['notes']), ('woman', 100, [note % 2]))
        write_recording(folder, [figure(own=False)] * 80, stamp='2026-12-25-01-00-06')
        res = mf.analyze(folder)
        self.assertEqual((res['frames'], res['groups'][0]['rows']['free arms']['frames'], res['notes']), (180, 180, [note % 3]))
        self.assertAlmostEqual(res['groups'][0]['own share'], 100 * 100 / 180, delta=0.01)
        self.assertAlmostEqual(mf.analyze(folder + '@01:00:00-01:00:02')['frames'], 100, delta=1)
        self.assertAlmostEqual(mf.analyze(folder + '@01:00:06-01:00:08')['frames'], 80, delta=1)
        self.assertEqual(self.run_main(folder, '--compare', folder).count(note % 3), 2)
        other = self.sub('b')
        write_recording(other, [figure()] * 60, rig=793)
        with self.assertRaisesRegex(SystemExit, 'not a recording of V in third person \\(793 bones\\)'):
            mf.analyze(other)

    def test_files_that_were_cut_short(self):
        folder = self.sub('a')
        cut(write_recording(folder, [figure()] * 700), lambda size, header: size - 5000)   # blocks of 300 frames
        cut(write_recording(folder, [figure()] * 60, stamp='2026-12-25-01-00-20'), lambda size, header: header + 100)
        write_log(folder, steady(0, 22))
        res = mf.analyze(folder)
        self.assertEqual(res['frames'], 600)
        self.assertEqual([n.partition(': ')[2].partition(' (')[0] for n in res['notes']], ['no frames; left out', 'no trailer / truncated block'])
        self.assertEqual(self.run_main(folder, '--compare', folder).count('truncated block'), 2)

    def test_the_log_of_the_session_is_taken(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 100)
        write_log(folder, steady(-1800, -1790, ov='2/0/00'), stamp='2026-12-25-00-30-00')
        write_log(folder, steady(0, 2))
        write_log(folder, steady(7200, 7210, ov='2/0/00'), stamp='2026-12-25-03-00-00')
        res = mf.analyze(folder)
        self.assertEqual((res['log'], list(res['groups'][0]['rows'])), ('utpp-2026-12-25-01-00-00.log', ['free arms']))
        write_recording(folder, [figure()] * 80, stamp='2026-12-25-03-00-01')          # two sessions in one folder: the last one is judged
        rows = mf.analyze(folder)['groups'][0]['rows']
        self.assertEqual({k: v['frames'] for k, v in rows.items()}, {'pistol 1H': 80, 'no state': 100})
        late = self.sub('b')
        write_recording(late, [figure()] * 100)
        write_log(late, steady(600, 602), stamp='2026-12-25-01-10-00')
        self.assertIsNone(mf.analyze(late)['log'])

    def test_a_value_that_is_not_finite(self):
        bad = figure(back=6.5, down=6.4, own=False)
        whole = self.sub('whole')
        write_recording(whole, [bad] * 100)
        write_log(whole, steady(0, 2))
        expected = self.outside(mf.analyze(whole))

        def number(values):
            values[50, NAMES.index('LeftArm'), 1, 0] = np.nan

        def rotation(values):
            values[50, NAMES.index('Spine3'), 1, 4:8] = 0.0

        def gun_before_the_write(values):
            values[50, NAMES.index('WeaponRight'), 0, 4:8] = 0.0

        for i, edit in enumerate((number, rotation, gun_before_the_write)):
            with self.subTest(edit=edit.__name__):
                folder = self.sub('r%d' % i)
                write_recording(folder, [bad] * 100, edit=edit)
                write_log(folder, steady(0, 2))
                res = mf.analyze(folder)
                self.assertEqual((res['frames'], self.outside(res)), (99, expected))
                self.assertTrue(np.isfinite(res['groups'][0]['largest step']))
                self.assertRegex(res['notes'][0], 'NOT FINITE: a bone in 1 frames, the first at 01:00:01.000')
                self.assertIn('NOT FINITE', self.run_main(whole, '--compare', folder))
        self.assertTrue(mf.off_by(float('nan'), (1.0, 2.0)))                           # never 'inside'

    def test_a_recorded_scale_gives_a_note(self):
        def clavicles(values):
            values[:, NAMES.index('LeftShoulder'), 1, 8:11] = 1.25
            values[:, NAMES.index('RightShoulder'), 1, 9] = 0.9

        def root(values):
            values[:, NAMES.index('Root'), :, 8:11] = 1.1

        def rounding(values):
            values[..., 8:11] = 1.0004

        for i, (edit, notes) in enumerate(((clavicles, '2 measured bones .*LeftShoulder 1.250, RightShoulder 0.900'), (root, '1 measured bones .*Root 1.100'), (rounding, None))):
            with self.subTest(edit=edit.__name__):
                folder = self.sub('r%d' % i)
                write_recording(folder, [figure()] * 60, edit=edit)
                write_log(folder, steady(0, 2))
                found = mf.analyze(folder)['notes']
                self.assertEqual(len(found), 1 if notes else 0)
                if notes:
                    self.assertRegex(found[0], 'SCALE: ' + notes)


class States(Case):
    def test_state_of_a_frame(self):
        idle = ('M_Neutral_Stand_Idle_Loop', 0, 0, False, False, 0, 0.0)
        change = lambda **kw: tuple(kw.get(k, v) for k, v in zip(('clip', 'overlay', 'aim', 'crouched', 'traversal', 'action', 'reload'), idle))
        for want, args in ((('free arms', 'idle'), change()), (('free arms', 'run'), change(clip='M_Neutral_Run_Loop_F')),
                           (('free arms', 'crouched'), change(clip='M_Neutral_Walk_Loop_F', crouched=True)),
                           (('free arms', 'jump'), change(clip='M_Neutral_Jump_F_Land_Stand_Light_Lfoot')), (('pistol 1H', ''), change(overlay=2)),
                           (('pistol 2H low/ready', ''), change(overlay=3, aim=1)), (('pistol 2H aim', ''), change(overlay=3, aim=2)),
                           (('long gun relaxed', ''), change(overlay=1)), (('long gun ready', ''), change(overlay=1, aim=1)),
                           (('long gun aim', ''), change(overlay=1, aim=2)), (('reload', ''), change(overlay=1, action=2)),
                           (('reload standing', ''), change(overlay=1, action=2, reload=1.0)), (('firing', ''), change(overlay=1, aim=2, action=8)),
                           (('traversal', ''), change(traversal=True)), (('dodge', ''), change(clip='M_Neutral_Dash_F')),
                           (('injured', ''), change(overlay=4)), (('game weapon pose', ''), change(overlay=5))):
            self.assertEqual(mf.state_of(*args), want, args)
        self.assertEqual(mf.state_of(*idle, melee=True), ('melee', ''))

    def test_gate(self):
        for bits, psm, want in ((0, 0, ''), (0x110, 0x40, ''), (0x110, 0x9, 'game pose'), (0x100, 0x1, 'game pose'), (0x8, 0, 'game pose'),
                                (0x10, 0, 'game pose'), (0x118, 0x40, 'game pose'), (0x400, 0, 'melee')):
            self.assertEqual(mf.gate_state(bits, psm), want, (hex(bits), hex(psm)))

    def test_log_lines_name_the_frames(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 500)                                       # 10 s
        write_log(folder, steady(0, 2) + steady(2, 4, ov='1/2/00') + [gate(4, 0x110, 0x40)] + steady(4, 5, ov='1/2/00') + [gate(5, 0x100, 0x1)]
                  + steady(5, 6, ov='1/2/00') + [gate(6, 0, 0)] + [at(6) + 'UTPP MMMASK on reasons=0x1 (was 0x0) gate=0x0'] + steady(6, 7)
                  + [at(7) + 'UTPP MMMASK off reasons=0x0 (was 0x1) gate=0x0'] + steady(7, 8) + [motion(8)])
        rows = mf.analyze(folder)['groups'][0]['rows']
        got = {k: v['frames'] for k, v in rows.items()}
        for state, frames in (('free arms', 187), ('long gun aim', 150), ('game pose', 50), ('melee', 50), ('no state', 63)):    # the last line holds 0.75 s
            self.assertAlmostEqual(got.pop(state), frames, delta=2, msg=state)
        self.assertEqual(got, {})

    def test_settings_are_not_mixed(self):
        folder = self.sub('a')
        before, after = figure(own=False), figure()
        write_recording(folder, [before] * 150 + [after] * 150 + [before] * 150)
        write_log(folder, steady(0, 9) + [at(0) + 'UTPPSetOwnProportions(0); skin helpers', at(0) + 'UTPPSetBodyHeight(5.0, 0.0) -> 1',
                                          at(3) + 'UTPPSetOwnProportions(1); skin helpers', at(6) + 'UTPPSetOwnProportions(0); skin helpers',
                                          at(7.5) + 'UTPPSetOwnProportions(0); skin helpers', at(8) + 'UTPPSetMMNaturalStance(1) -> 0'])
        groups = mf.analyze(folder)['groups']
        self.assertEqual([g['settings'] for g in groups], [{'OwnProportions': '0'}, {'OwnProportions': '1'}])
        self.assertAlmostEqual(groups[0]['frames'], 200, delta=2)                      # without the second after each change
        self.assertAlmostEqual(groups[1]['frames'], 100, delta=2)
        self.assertAlmostEqual(groups[0]['rows']['free arms']['joints p5'], groups[0]['rows']['free arms']['joints p95'], delta=0.01)
        only = mf.analyze(folder + '@2')['groups']
        self.assertEqual([g['number'] for g in only], [2])

    def test_chosen_time(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 300)
        write_log(folder, steady(0, 6))
        self.assertAlmostEqual(mf.analyze(folder + '@01:00:02-01:00:04')['frames'], 100, delta=2)
        os.makedirs(os.path.join(folder, 'gametest'))
        runs = [dict(scenario=n, run=1, steps=[dict(name='stand', start='2026-12-25 01:00:0%d.000000' % a, end='2026-12-25 01:00:0%d.000000' % b)])
                for n, a, b in (('first', 0, 2), ('second', 3, 6))]
        with open(os.path.join(folder, 'gametest', 'plan.json'), 'w', encoding='utf-8') as f:
            json.dump(dict(runs=runs), f)
        self.assertAlmostEqual(mf.analyze(folder + '@second')['frames'], 150, delta=2)
        with self.assertRaisesRegex(SystemExit, 'first, second'):
            mf.analyze(folder + '@third')

    def test_chosen_time_after_midnight(self):
        folder, evening = self.sub('a'), 82790.0                                       # 23:59:50
        write_recording(folder, [figure()] * 1000, stamp='2026-12-25-23-59-50')
        write_log(folder, steady(evening, evening + 20), stamp='2026-12-25-23-59-50')
        for part, frames in (('00:00:02-00:00:06', 200), ('23:59:52-23:59:55', 150), ('23:59:55-00:00:05', 500)):
            self.assertAlmostEqual(mf.analyze(folder + '@' + part)['frames'], frames, delta=2, msg=part)

    def test_states_with_too_few_frames_are_named(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 200)
        write_log(folder, steady(0, 1.99) + steady(1.99, 2.76, ov='1/2/00') + steady(2.77, 4) + [at(3.5) + 'UTPPSetOwnProportions(0); skin helpers'])
        res = mf.analyze(folder)
        self.assertEqual((list(res['groups'][0]['rows']), res['groups'][0]['short']), (['free arms'], {'long gun aim': 39}))
        self.assertIn('Fewer than 40 frames: long gun aim 39', self.run_main(folder))
        self.assertIn('Fewer than 40 frames: long gun aim 39', self.run_main(folder, '--compare', folder))
        with self.assertRaisesRegex(SystemExit, '(?s)no state with 40 frames.*Fewer than 40 frames: free arms 25'):
            mf.analyze(folder + '@01:00:00-01:00:00.49')
        write_log(folder, steady(0, 4) + [at(2.5) + 'UTPPSetOwnProportions(0); skin helpers'])
        self.assertRegex(' '.join(mf.analyze(folder)['notes']), 'group 2, from 01:00:03.5\\d\\d, has no row. Fewer than 40 frames: free arms 2\\d')


class Judgement(Case):
    def judged(self, pose):
        folder = self.sub('r%d' % len(os.listdir(self.dir)))
        write_recording(folder, [pose] * 100)
        write_log(folder, steady(0, 2))
        return mf.analyze(folder)

    def test_wanted_figure_passes_and_the_long_skeleton_does_not(self):
        good = figure(back=24.4, down=15.0)
        self.assertEqual(self.outside(self.judged(good)), set())
        bad = self.outside(self.judged(figure(back=6.5, down=6.4, own=False)))
        self.assertEqual(bad, {('free arms', k) for k in ('joints', 'back', 'back L', 'back R', 'down', 'spine', 'neck', 'girdle', 'clavicle', 'upper arm', 'forearm', 'arm back share')})

    def test_limits(self):
        for state, key, body, slider, want in (('free arms', 'joints', 'woman', 0.0, (26.6, 28.0)), ('free arms', 'joints', 'woman', 5.0, (31.6, 33.0)),
                                               ('pistol 2H aim', 'joints', 'man', 0.0, (36.7, 37.7)), ('free arms', 'back', 'woman', 0.0, (17.0, 29.0)),
                                               ('long gun aim', 'down', 'woman', 0.0, (7.0, 21.0)), ('free arms', 'upper arm', 'woman', 0.0, (26.97, 27.17)),
                                               ('free arms', 'clavicle', 'man', -4.0, (17.32 - 2 / 0.91, 17.52 - 2 / 0.91)),
                                               ('long gun ready', 'arm back share', 'woman', 0.0, (0.0, 30.0))):
            np.testing.assert_allclose(mf.wanted(state, key, body, slider), want, atol=1e-9)
        for state, body, side in (('long gun ready', 'man', 16.9), ('long gun ready', 'woman', 27.3), ('pistol 2H low/ready', 'woman', 16.2)):   # planned single sides
            self.assertEqual([mf.off_by(side, mf.wanted(state, k, body)) for k in ('back L', 'back R')], [0.0, 0.0])
        for state, key, body in (('pistol 2H aim', 'back', 'woman'), ('pistol 2H aim', 'back L', 'man'), ('reload standing', 'back R', 'woman'), ('reload standing', 'back', 'woman'), ('free arms', 'down', 'man'), ('traversal', 'joints', 'man'),
                                 ('melee', 'upper arm', 'woman'), ('pistol 1H', 'joints', 'man'), ('free arms', 'elbows', 'woman')):
            self.assertIsNone(mf.wanted(state, key, body), (state, key, body))
        self.assertEqual([mf.off_by(v, (1.0, 2.0)) for v in (0.5, 1.0, 1.5, 2.0, 2.5)], [-0.5, 0.0, 0.0, 0.0, 0.5])

    def test_slider_of_the_body_in_the_recording(self):
        line = 'UTPPSetBodyFigure(shoulders female 2.0 male -3.0 cm, arms female 0.0 male 5.0 deg) -> 1'
        for body, want in (('woman', 2.0), ('man', -3.0)):
            folder = self.sub(body)
            write_recording(folder, [figure(body)] * 60, body)
            write_log(folder, steady(0, 2) + [at(-2) + line])
            self.assertEqual(mf.analyze(folder)['groups'][0]['slider'], want)

    def test_arm_length_given_back(self):
        one_arm = move(figure(), 2.0 * np.array([-0.6, 0.0, -0.8]), 'LeftHand')
        folder = self.sub('a')
        write_recording(folder, [figure()] * 80 + [one_arm] * 20)
        write_log(folder, steady(0, 2, ov='1/1/00'))
        row = mf.analyze(folder)['groups'][0]['rows']['long gun ready']
        self.assertAlmostEqual(row['arm back share'], 20.0, delta=0.01)
        self.assertAlmostEqual(row['arm back most'], 100 * 2.0 / (27.07 + 25.68), delta=0.02)

    def test_one_clavicle_left_as_it_was(self):
        folder = self.sub('a')
        write_recording(folder, [figure(back=(6.5, 24.4))] * 100)
        write_log(folder, steady(0, 2, ov='1/2/00'))
        res = mf.analyze(folder)
        row = res['groups'][0]['rows']['long gun aim']
        for k, v in (('back L', 6.5), ('back R', 24.4), ('back', 15.45)):
            self.assertAlmostEqual(row[k], v, delta=0.02, msg=k)
        self.assertEqual(self.outside(res), {('long gun aim', 'back L')})

    def test_the_man_has_no_arm_length_to_give_back(self):
        share, most = 'arm back share', 'arm back most'
        for state, overlay, act, factor, frames, marks in (
                ('free arms', '0/0/00', 0, 1.07, 16, {share, most}), ('long gun ready', '1/1/00', 0, 1.07, 56, {share, most}), ('long gun aim', '1/2/00', 0, 1.02, 16, {share}),
                ('reload', '1/1/00', 2, 1.07, 1, {most}), ('pistol 2H aim', '3/2/00', 0, 1.022, 1, set())):      # the last: one frame of a clip change, seen without any repair
            with self.subTest(state=state):
                folder, long_arms = self.sub(state), figure('man', upper_arm=29.04 * factor, forearm=27.53 * factor)
                write_recording(folder, [figure('man')] * (200 - frames) + [long_arms] * frames, 'man')
                write_log(folder, steady(0, 4, ov=overlay, act=act))
                res = mf.analyze(folder)
                self.assertAlmostEqual(res['groups'][0]['rows'][state][share], frames / 2, delta=0.01)
                self.assertEqual({k for s, k in self.outside(res) if k in (share, most)}, marks)

    def test_jump_of_one_side(self):
        folder = self.sub('a')
        lifted = move(figure(), (0.0, 0.0, 0.9), 'LeftShoulder', 'LeftArm', 'LeftForeArm', 'LeftHand')
        write_recording(folder, [figure()] * 60 + [lifted] + [figure()] * 39)
        write_log(folder, steady(0, 2))
        g = mf.analyze(folder)['groups'][0]
        self.assertEqual(g['length steps'], 2)
        self.assertAlmostEqual(g['largest step'], 0.89, delta=0.01)

    def test_jump_of_a_length(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 60 + [figure(neck=16.0)] + [figure()] * 39)
        write_log(folder, steady(0, 2))
        g = mf.analyze(folder)['groups'][0]
        self.assertEqual(g['length steps'], 2)
        self.assertAlmostEqual(g['largest step'], 16.0 - 14.52, delta=0.01)
        self.assertTrue(g['largest step at'].startswith('01:00:01.2'))
        self.assertAlmostEqual(g['own share'], 99.0, delta=0.01)


class InsideOneFrame(Case):
    def check(self, offset, hand_offset=None, barrel=None):
        before = figure(own=False)
        before[0]['WeaponRight'] = turn('z', 20.0)
        along = pm.qrotate(before[0]['WeaponRight'], mf.BARREL)
        Q, P = figure()
        for n in ('RightHand', 'LeftHand', 'WeaponRight'):
            P[n] = before[1][n] + 5.0 * along + offset
        P['LeftHand'] = P['LeftHand'] + (hand_offset if hand_offset is not None else 0.0)
        Q['WeaponRight'] = barrel if barrel is not None else before[0]['WeaponRight']
        folder = self.sub('r%d' % len(os.listdir(self.dir)))
        write_recording(folder, [(before, (Q, P))] * 60)
        write_log(folder, steady(0, 2, ov='1/2/00'))
        res = mf.analyze(folder)
        return res, res['groups'][0]['in_frame']['long gun aim'], {k for _, k in self.outside(res)} & {'across', 'turn', 'hand L', 'hand R', 'hand L most', 'hand R most'}

    def test_a_slide_along_the_barrel_is_right(self):
        res, row, bad = self.check(np.zeros(3))
        self.assertAlmostEqual(row['along'], 5.0, delta=0.01)
        for k in ('across', 'turn', 'hand L', 'hand R'):
            self.assertAlmostEqual(row[k], 0.0, delta=0.02, msg=k)
        self.assertGreater(row['joints before'], row['joints after'] + 5.0)
        self.assertEqual((bad, res['groups'][0]['changed share']), (set(), 100.0))

    def test_a_shift_across_a_turn_and_a_hand_off_the_gun_are_found(self):
        _, row, bad = self.check(np.array([0.0, 0.0, 0.5]))
        self.assertAlmostEqual(row['across'], 0.5, delta=0.01)
        self.assertEqual(bad, {'across'})
        _, row, bad = self.check(np.zeros(3), hand_offset=np.array([0.0, 0.0, 2.0]))
        self.assertAlmostEqual(row['hand L'], 2.0, delta=0.01)
        self.assertEqual(bad, {'hand L', 'hand L most'})
        _, row, bad = self.check(np.zeros(3), barrel=turn('z', 21.0))
        self.assertAlmostEqual(row['turn'], 1.0, delta=0.01)
        self.assertIn('turn', bad)

    def test_nothing_without_a_changed_length(self):
        folder = self.sub('a')
        write_recording(folder, [figure()] * 60)
        write_log(folder, steady(0, 2, ov='1/2/00'))
        g = mf.analyze(folder)['groups'][0]
        self.assertEqual((g['in_frame'], g['changed share']), ({}, 0.0))


class Output(Case):
    def pair(self):
        a, b = self.sub('a'), self.sub('b')
        for folder, pose in ((a, figure(back=6.5, down=6.4, own=False)), (b, figure(back=24.4))):
            write_recording(folder, [pose] * 100)
            write_log(folder, steady(0, 2))
        return a, b

    def test_report_and_json(self):
        a, _ = self.pair()
        out = os.path.join(self.dir, 'a.json')
        text = self.run_main(a, '--json', out)
        for part in ('a: woman, 100 frames', 'free arms', 'upper arm', 'Outside the wanted figure: 12 values'):
            self.assertIn(part, text)
        with open(out, encoding='utf-8') as f:
            self.assertEqual(json.load(f)['groups'][0]['rows']['free arms']['frames'], 100)

    def test_compare(self):
        a, b = self.pair()
        rows = {r['measure']: r for r in mf.compare(mf.analyze(a), mf.analyze(b))}
        self.assertAlmostEqual(rows['upper arm']['change'], 27.07 - 29.04, delta=0.01)
        self.assertEqual((rows['upper arm']['verdict'], rows['elbows']['verdict']), ('ok', ''))
        back = {r['measure']: r for r in mf.compare(mf.analyze(b), mf.analyze(a))}
        self.assertRegex(back['upper arm']['verdict'], r'outside by \+1\.87, farther')
        text = self.run_main(a, '--compare', b)
        for part in ('before a, group 1, 100 frames, log utpp-2026-12-25-01-00-00.log', 'after  b, group 1', 'free arms (100 / 100 frames)', 'after: 0 of 17 judged values'):
            self.assertIn(part, text)

    def test_compare_marks_faster_joints(self):
        base = figure()
        folders = []
        for step in (0.4, 0.42, 0.6):
            folders.append(self.sub('s%d' % len(folders)))
            write_recording(folders[-1], [move(base, (0.0, step * (i % 2), 0.0), 'LeftArm', 'LeftForeArm', 'LeftHand') for i in range(100)])
            write_log(folders[-1], steady(0, 2))
        first, same, faster = (mf.analyze(f) for f in folders)
        verdict = lambda other: next(r['verdict'] for r in mf.compare(first, other) if r['measure'] == 'speed L')
        self.assertEqual(verdict(same), 'ok')
        self.assertTrue(verdict(faster).startswith('outside by +'))

    def test_errors_say_what_is_missing(self):
        with self.assertRaisesRegex(SystemExit, 'no \\*.utpppose recording'):
            mf.analyze(self.dir)
        man = self.sub('man')
        write_recording(man, [figure('man')] * 60, 'man')
        write_log(man, steady(0, 2))
        a, _ = self.pair()
        with self.assertRaisesRegex(SystemExit, 'two bodies'):
            mf.compare(mf.analyze(a), mf.analyze(man))
        two = self.sub('two')
        write_recording(two, [figure()] * 300)
        write_log(two, steady(0, 6) + [at(3) + 'UTPPSetOwnProportions(0); skin helpers'])
        with self.assertRaisesRegex(SystemExit, '(?s)2 groups of settings.*@1.*@2'):
            mf.compare(mf.analyze(two), mf.analyze(a))

    def test_without_a_log_nothing_is_judged(self):
        folder = self.sub('a')
        write_recording(folder, [figure(own=False)] * 60)
        res = mf.analyze(folder)
        self.assertEqual((list(res['groups'][0]['rows']), self.outside(res)), (['no state'], set()))
        text = self.run_main(folder)
        self.assertIn('log missing', text)
        self.assertIn('Outside the wanted figure: NOT JUDGED', text)
        self.assertIn('Outside the wanted figure after: NOT JUDGED', self.run_main(folder, '--compare', folder))


if __name__ == '__main__':
    unittest.main()
