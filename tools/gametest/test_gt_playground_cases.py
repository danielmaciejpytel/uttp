"""Offline tests: test-playground cases (gt_playground_cases), the run order of --set full (gt_run_order), the per-scenario
facing of the playground and the summon_teleport car of vehicle_mount_exit (night.py, fake console)."""
import contextlib
import io
import itertools
import json
import math
import os
import shutil
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gt_night as gn  # noqa: E402
import gt_playground as gpg  # noqa: E402
import gt_playground_cases as pgc  # noqa: E402
import gt_run_order as ro  # noqa: E402
import gt_session  # noqa: E402
import gt_settings as gs  # noqa: E402
import night  # noqa: E402
from gt_scenario import load_scenarios  # noqa: E402
import test_gt_playground as tgp  # noqa: E402
from test_gt_playground import Guard  # noqa: E402

SAMPLE = os.path.join(HERE, 'testdata', 'playground_cases_sample.txt')


class Cases(unittest.TestCase):
    def test_sets_and_names(self):
        self.assertEqual(len(pgc.CASE_NAMES), 58)
        self.assertEqual(len(set(pgc.CASE_NAMES)), 58)
        self.assertTrue(all(n.startswith('pg_') for n in pgc.CASE_NAMES))
        self.assertEqual(gn.SETS['playground'], gn.SETS['playground_traversal'] + gn.SETS['playground_fists'])
        self.assertEqual(gn.SETS['playground_fists'], ['pg_f01_punch_at_camera', 'pg_f02_block_orbit', 'pg_f03_block_walk'])
        # the pillar sprint, then the hurdle run away from and toward the camera
        self.assertEqual(gn.SETS['playground_traversal'][-3:],
                         ['pg_p01_pillar_sprint', 'pg_t08_hurdle_jog_fwd', 'pg_t09_hurdle_jog_back'])
        # playground_feedback: its own cases only, fists last; none of them in the other playground sets
        fb = gn.SETS['playground_feedback']
        self.assertEqual(len(fb), 8)
        self.assertTrue(all(n.startswith('pg_u') for n in fb))
        self.assertEqual(fb[-2:], ['pg_u06_run_strike', 'pg_u07_stand_strikes'])
        self.assertFalse(set(fb) & set(gn.SETS['playground']))
        # playground_video: 8 obstacle situations x 3 items, the guard strike, 4 car runs x 3 items; grouped by item (two
        # item changes) and none of them in another playground set
        vid = gn.SETS['playground_video']
        self.assertEqual(len(vid), 37)
        items = [pgc.CASES[pgc.CASE_NAMES.index(n)]['item'] for n in vid]
        self.assertEqual(sum(1 for a, b in zip(items, items[1:]) if a != b), 2)
        self.assertEqual(items[0], 'empty')
        self.assertEqual(items[-1], 'pistol')
        self.assertFalse(set(vid) & set(gn.SETS['playground'] + fb))
        self.assertEqual(sorted(fb + vid + gn.SETS['playground']), sorted(pgc.CASE_NAMES))
        for situation in ('v01', 'v02', 'v03', 'v04', 'v05', 'v06', 'v07', 'v08'):
            self.assertEqual(sorted(pgc.CASES[pgc.CASE_NAMES.index(n)]['item'] for n in vid if n.startswith('pg_' + situation)),
                             ['empty', 'fists', 'pistol'], situation)
        self.assertEqual(sum(1 for n in vid if pgc.CASES[pgc.CASE_NAMES.index(n)]['car']), 12)
        self.assertTrue(all(pgc.CASES[pgc.CASE_NAMES.index(n)]['label'] for n in vid))
        self.assertFalse(any(pgc.is_case(n) for n in gn.resolve_sets('all')))      # 'all' keeps its meaning
        self.assertTrue(pgc.is_case('pg_t07_drop_run'))
        self.assertFalse(pgc.is_case('loco'))

    def test_scenario_file_is_the_generated_one(self):
        with open(pgc.SCENARIO_FILE, 'rb') as f:                        # bytes: the line endings too (LF)
            self.assertEqual(f.read(), pgc.scenario_text().encode('utf-8'))
        sc = load_scenarios(pgc.SCENARIO_FILE)
        self.assertEqual(sorted(sc), sorted(pgc.CASE_NAMES))
        self.assertGreater(sc['pg_t07_drop_run'].duration, 3.0)

    def test_scenario_input_shapes(self):
        """The pad input of every case does what the case is for: its A presses and RT taps, f02 turns the camera both ways
        with two blocks, f03 walks (stick <= 0.5) only while blocking, f01 pulls the stick fully back (running at the
        camera); a rotation turns the left stick only."""
        def edges(frames, on):
            return sum(1 for (_, a), (_, b) in zip(frames, frames[1:]) if on(b) and not on(a))
        scenarios = load_scenarios(pgc.SCENARIO_FILE)
        for c in pgc.CASES:
            n = pgc.PREFIX + c['key']
            with self.subTest(case=n):
                frames = list(scenarios[n].sample())
                self.assertEqual(edges(frames, lambda fr: bool(fr.buttons & 0x1000)), c['presses'])
                self.assertEqual(edges(frames, lambda fr: fr.rt > 0.5), c['rt_taps'])
                if n == 'pg_f02_block_orbit':
                    sx = [fr.rs[0] for _, fr in frames]
                    self.assertTrue(min(sx) < -0.6 and max(sx) > 0.6, 'the right stick does not go both ways')
                    self.assertEqual(edges(frames, lambda fr: fr.lt > 0.5), 2)
                if n == 'pg_f03_block_walk':
                    moved = [fr for _, fr in frames if math.hypot(*fr.ls) > 0.2]
                    self.assertTrue(moved)
                    self.assertFalse([fr for fr in moved if math.hypot(*fr.ls) > 0.51 or fr.lt < 0.99],
                                     'walking outside the block or faster than a walk')
                if n == 'pg_f01_punch_at_camera':
                    self.assertLessEqual(min(fr.ls[1] for _, fr in frames), -0.99)
                rot = pgc.rotate_scenario(scenarios[n], 90.0)
                for (_, fa), (_, fb) in zip(frames, rot.sample()):
                    self.assertLess(math.dist(gn.rotate_stick(fa.ls[0], fa.ls[1], 90.0), fb.ls), 0.02)
                    self.assertEqual(fa.rs, fb.rs)
        self.assertGreater(sum(c['presses'] for c in pgc.CASES), 0)
        self.assertGreater(sum(c['rt_taps'] for c in pgc.CASES), 0)

    def test_merge_refuses_a_name_clash(self):
        base = load_scenarios(pgc.BASE_SCENARIO_FILE)
        both = night.load_all_scenarios(pgc.BASE_SCENARIO_FILE)
        self.assertEqual(len(both), len(base) + len(pgc.CASE_NAMES))
        with self.assertRaises(ValueError):
            pgc.merge_scenarios(both, load_scenarios(pgc.SCENARIO_FILE))

    def test_start_placement(self):
        c = pgc.case_of('pg_t07_drop_run', (1588.8, 2164.1, 377.1))
        self.assertAlmostEqual(c['xyz'][2], 377.1 + c['surface'])
        self.assertEqual(c['xyz'][:2], c['start'][:2])
        tx, ty = pgc.course_target(c)                                   # yaw 0 = +Y
        self.assertAlmostEqual(tx, c['start'][0])
        self.assertAlmostEqual(ty, c['start'][1] + 60.0)
        c = pgc.case_of('pg_p01_pillar_sprint', (0.0, 0.0, 10.0))
        tx, ty = pgc.course_target(c, 10.0)
        fx, fy = gpg.forward_of_yaw(c['yaw'])
        self.assertAlmostEqual(math.hypot(tx - c['start'][0], ty - c['start'][1]), 10.0)
        self.assertAlmostEqual(gpg.yaw_of_forward(fx, fy), gpg.wrap_deg(c['yaw']), places=6)
        self.assertIn('Vector4.new(1.00,2.00,3.05,1)', pgc.teleport_cmd('x', (1.0, 2.0, 3.0 + pgc.TELEPORT_LIFT_M), 0.0))

    def test_rotate_scenario(self):
        sc = load_scenarios(pgc.SCENARIO_FILE)['pg_t07_drop_run']
        same = pgc.rotate_scenario(sc, 0.0)
        self.assertEqual([s.tracks['ls'].keys for s in same.steps if 'ls' in s.tracks],
                         [s.tracks['ls'].keys for s in sc.steps if 'ls' in s.tracks])
        right = pgc.rotate_scenario(sc, 90.0)                          # forward stick -> right stick
        k = [k for s in right.steps if 'ls' in s.tracks for k in s.tracks['ls'].keys if abs(k[1]) + abs(k[2]) > 0.5][0]
        self.assertAlmostEqual(k[1], 1.0, places=3)
        self.assertAlmostEqual(k[2], 0.0, places=3)

    def test_side_camera(self):
        """A side camera is turned cam_side deg counter-clockwise from the course; the course target is then that many degrees
        to its right, so the camera error is the bearing minus cam_side (cam_back: minus 180, as before)."""
        c = pgc.case_of('pg_v01_mantle_climb_jog_empty', (1588.8, 2164.1, 377.1))     # course +Y, cam_side -80
        self.assertEqual(pgc.camera_offset(c), -80.0)
        tx, ty = pgc.camera_target(c, 10.0)
        self.assertAlmostEqual(gpg.yaw_of_forward(tx - c['start'][0], ty - c['start'][1]), -80.0, places=6)
        # camera looking along the target: the course (+Y) is seen 80 deg to the LEFT of it -> bearing -80, error 0
        cf = gpg.forward_of_yaw(-80.0)
        off = gn.bearing_deg(c['start'][:2], cf, pgc.course_target(c))
        self.assertAlmostEqual(off, -80.0, places=4)
        self.assertAlmostEqual(pgc.camera_error(c, off), 0.0, places=4)
        self.assertAlmostEqual(pgc.camera_error(c, off + 7.0), 7.0, places=4)
        # the stick is rotated by that bearing: "stick forward" pushes 80 deg to the left of the camera = along the course
        sx, sy = gn.rotate_stick(0.0, 1.0, off)
        self.assertAlmostEqual(math.degrees(math.atan2(sx, sy)), -80.0, places=1)
        back = pgc.case_of('pg_v03_stand_hurdle_back_empty', (0.0, 0.0, 0.0))
        self.assertEqual(pgc.camera_offset(back), 180.0)
        for off in (179.0, -178.0, 175.5):
            self.assertAlmostEqual(pgc.camera_error(back, off), (off % 360.0) - 180.0)
        self.assertEqual(pgc.camera_error(pgc.case_of('pg_t07_drop_run', (0, 0, 0)), 4.0), 4.0)
        with self.assertRaises(ValueError):
            pgc.case('x', 'trav', (0, 0, 0), 0.0, [], 'n', [], cam_back=True, cam_side=80.0)
        with self.assertRaises(ValueError):
            pgc.case('x', 'trav', (0, 0, 0), 0.0, [], 'n', [], item='rifle')

    def test_car_cases_cross_the_hood(self):
        for n in pgc.VIDEO_NAMES:
            c = pgc.CASES[pgc.CASE_NAMES.index(n)]
            if not c['car']:
                continue
            with self.subTest(case=n):
                lon, lat = pgc.car_frame(c['start'][0], c['start'][1])
                self.assertAlmostEqual(lon, pgc.HOOD_LON, places=2)
                self.assertEqual(lat > 0, c['car']['side'] == 'driver')
                fx, fy = gpg.forward_of_yaw(c['yaw'])
                lon2, lat2 = pgc.car_frame(c['start'][0] + fx * 20, c['start'][1] + fy * 20)   # the course crosses the axis
                self.assertAlmostEqual(lon2, pgc.HOOD_LON, places=2)
                self.assertLess(lat * lat2, 0)
                self.assertEqual(c['requires'], pgc.HOOD_SLIDE)
                slide = n.endswith(('sprint_empty', 'sprint_fists'))           # the only ones a hood slide montage fits
                self.assertEqual((pgc.CAR_PROOF in c['proof'], pgc.RELEASED in c['absent']), (slide, slide))
                self.assertEqual((pgc.CAR_REFUSED in c['proof'], pgc.CAR_OK in c['absent']), (not slide, not slide))
        site = gpg.load_sites()['playground']['car']
        self.assertEqual((tuple(site['at'][:2]), site['yaw']), (pgc.CAR_AT, pgc.CAR_YAW))
        self.assertEqual(pgc.press_at('sprint', pgc.run_up('sprint', 1.3)), 1.3)

    def test_expected_differences(self):
        got = dict(pgc.EXPECTED, **{'camera.vaultRise': 0.6000001, 'camera.side': 0})
        got.pop('melee.guard')
        diff = pgc.expected_differences(got)
        self.assertEqual(set(diff), {'camera.side', 'melee.guard'})


class Proofs(unittest.TestCase):
    """Raw UTPP log lines of an in-game run of the cases (t07 passed; t02 and p01 missed proofs)."""

    def setUp(self):
        with open(SAMPLE, encoding='utf-8') as f:
            self.parts = pgc.split_cases(f.read())

    def test_split(self):
        self.assertEqual(list(self.parts), ['pg_t07_drop_run', 'pg_t02_hurdle_walk', 'pg_p01_pillar_sprint'])

    def test_drop_vault_passes(self):
        j = pgc.judge('pg_t07_drop_run', self.parts['pg_t07_drop_run'])
        self.assertEqual(j['verdict'], 'PASS', j)
        self.assertTrue(all(c['ok'] for c in j['checks']))
        self.assertTrue(any(c['check'].startswith('absent:') for c in j['checks']))

    def test_missing_proofs_fail(self):
        j = pgc.judge('pg_t02_hurdle_walk', self.parts['pg_t02_hurdle_walk'])
        self.assertEqual(j['verdict'], 'FAIL')
        self.assertTrue(any('Hurdle_1_0_walk' in f for f in j['fails']))
        self.assertFalse(any('trav contact' in f for f in j['fails']))        # that proof is in the slice
        j = pgc.judge('pg_p01_pillar_sprint', self.parts['pg_p01_pillar_sprint'])
        self.assertEqual((j['verdict'], len(j['fails'])), ('FAIL', 2))

    def test_report_shows_the_installed_dll_proof(self):
        import contextlib
        import io
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        p = os.path.join(d, 'utpp.log')
        with open(SAMPLE, encoding='utf-8') as f, open(p, 'w', encoding='utf-8') as g:
            g.write('[2026-11-25 18:10:01.000] [info    ] [1] [UTPP] UTPP CET settings UTPPSetMMTraversalFinishClip(1) -> 1\n'
                    + f.read())
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            res = pgc.report([p])
        text = out.getvalue()
        self.assertEqual(set(res), {'pg_t07_drop_run', 'pg_t02_hurdle_walk', 'pg_p01_pillar_sprint'})
        self.assertIn('UTPPSetMMTraversalFinishClip(1) -> 1', text)                      # the option line
        self.assertRegex(text, r'RUN FOUND\s+1\s+UTPPSetMMTraversalFinishClip')
        self.assertRegex(text, r'RUN MISSING\s+0\s+UTPPSetMMTraversalObstacleContact')

    @staticmethod
    def log(*rows) -> str:
        return '\n'.join(f'[2026-12-02 11:55:{t:06.3f}] [info    ] [1] [UTPP] {body}' for t, body in rows)

    @staticmethod
    def pos(t, wi='none'):
        """A NightAuto POS line: wi = what V holds ('none' = empty hands)."""
        return (t, f'UTPP CET [night] POS p=1581.31,2199.60,377.10 cf=0.000,1.000 v=1600.00,2176.00,377.47,0.000,1.000 src=tag '
                   f'w={0 if wi == "none" else 1} m=0 freeMove=1/0x0 psmW=0 ub=0 wi={wi} n=1')

    @staticmethod
    def grt(t, x, y, yaw):
        return (t, f'UTPP GRT t=1 cap={x},{y},377.300 yaw={yaw} L: hit=1')

    def test_hold_yaw(self):
        """v03: the stand hurdle toward the camera; the film's flip (yaw -7 -> -142 -> 174 while the traversal owns V) fails,
        a hurdle that keeps the course passes, no yaw sample in the window fails."""
        trav = (9.381, 'UTPP trav: action=9 h=1.00 ext=0.50 depth=0.50 back=1.00 v=0.0 kind=0 decision=Hurdle result=Ok(-) '
                       'montage=AM_M_Neutral_Traversal_Hurdle_1_0_stand_F_V2_Rfoot')
        back = (9.838, 'UTPP MMGATE gate=0x0 (was 0x110) psm=0x0 detail=-1')
        flip = self.log(self.pos(9.0), self.grt(9.30, 1581.31, 2199.6, -7.29), trav, self.grt(9.452, 1581.35, 2199.9, -53.2),
                        self.grt(9.553, 1581.38, 2200.2, -142.4), self.grt(9.655, 1581.42, 2200.6, 173.9), back,
                        self.grt(10.06, 1581.53, 2202.0, -155.0))
        j = pgc.judge('pg_v03_stand_hurdle_back_empty', flip)
        self.assertEqual(j['verdict'], 'FAIL')
        self.assertTrue(any('facing held' in f and '174 deg off' in f for f in j['fails']), j['fails'])
        self.assertEqual(j['trav_at'], [(1581.31, 2199.6, -7.3)])
        kept = self.log(self.pos(9.0), self.grt(9.30, 1581.31, 2199.6, -7.29), trav, self.grt(9.452, 1581.35, 2199.9, -9.0),
                        (9.5, 'UTPP CET [utpp_camera] camTrace t=1 body=-12.0 out=173.1 pitch=0 speed=3.5'),
                        self.grt(9.655, 1581.42, 2200.6, 3.0), back, self.grt(10.06, 1581.53, 2202.0, -155.0))
        j = pgc.judge('pg_v03_stand_hurdle_back_empty', kept)
        self.assertEqual(j['verdict'], 'PASS', j['fails'])
        ok, why = pgc.yaw_hold_verdict(self.log(trav, back), 1, 0.0, 60.0)
        self.assertFalse(ok)
        self.assertIn('no yaw samples', why)
        self.assertFalse(pgc.yaw_hold_verdict(kept, 2, 0.0, 60.0)[0])          # v04 checks the second hurdle

    def test_guard_strike(self):
        guard = (5.0, 'UTPP MMGUARD on why=on state=2 upper=0 loco=1')
        run = (7.9, 'UTPP CET [utpp_camera] camTrace t=1 body=0.0 out=0.0 pitch=0 speed=3.85')
        strike = (8.0, 'UTPP MMMASK on reasons=0x1 (was 0x0) gate=0x400')
        ok, why = pgc.guard_strike_verdict(self.log(run, strike), self.log(guard))      # the guard came up before the mark
        self.assertTrue(ok, why)
        self.assertEqual(pgc.judge('pg_v09_guard_first_strike', self.log(run, strike), self.log(guard))['verdict'], 'PASS')
        ok, why = pgc.guard_strike_verdict(self.log(run, strike))                      # no guard line at all
        self.assertFalse(ok)
        self.assertIn('no MMGUARD line', why)
        stand = (7.9, 'UTPP CET [utpp_camera] camTrace t=1 body=0.0 out=0.0 pitch=0 speed=0.00')
        self.assertFalse(pgc.guard_strike_verdict(self.log(stand, strike), self.log(guard))[0])   # standing strike
        self.assertFalse(pgc.guard_strike_verdict(self.log(run), self.log(guard))[0])             # no strike

    @staticmethod
    def car_check(t, v, hands, slide):
        """The mod's vehicle check line as an in-game run logged it."""
        mid = ('decision=HoodSlide result=Ok(-) montage=HoodSlide_vault_100cm_sprint verdict=1 (montage) hoodslide=slide'
               if slide else 'decision=Mantle result=Unsupported(hoodClimb) montage=- verdict=0 (game vault refused -> climb) '
                             'hoodslide=speed')
        return (t, f'UTPP trav check: action=9 h=1.03 ext=1.55 depth=1.54 v={v} kind=1 {mid} want=left hands={hands} axis=1 '
                   'profile=1 hits=5')

    def test_car_case_proof_and_frame(self):
        name = 'pg_c_driver_sprint_empty'
        sprint = (0.5, 'UTPP MOTION t=1 db=24:PSD_Dense_Stand_Sprint_Starts clip=483:M_Neutral_Sprint_Start_F_Lfoot ct=0.1')
        start = (1.1, 'UTPP trav: action=9 h=1.03 ext=1.55 depth=1.54 back=1.03 v=7.3 kind=1 decision=HoodSlide result=Ok(-) '
                      'montage=HoodSlide_vault_100cm_sprint start=4')
        hood = self.log(self.pos(0.2), sprint, self.grt(1.0, 1598.5, 2174.8, 0.0), self.car_check(1.1, 7.3, 0, True), start)
        j = pgc.judge(name, hood)
        self.assertEqual(j['verdict'], 'PASS', j['fails'])
        self.assertEqual(j['car_frame'], [(1.5, 1.2)])
        released = hood + '\n' + self.log((1.2, 'UTPP trav: released to game animation (detail=9)'))
        self.assertEqual(pgc.judge(name, released)['verdict'], 'FAIL')
        # a Hurdle of the table over the car is not the hood slide
        hurdle = hood.replace('decision=HoodSlide', 'decision=Hurdle')
        self.assertEqual(pgc.judge(name, hurdle)['verdict'], 'FAIL')
        # walking (or with the pistol) no slide fits: the refusal passes, a mod plan over the car fails
        refused = self.log(self.pos(0.2), self.grt(1.0, 1598.5, 2174.8, 0.0), self.car_check(1.05, 1.6, 0, False))
        self.assertEqual(pgc.judge('pg_c_driver_walk_empty', refused)['verdict'], 'PASS')
        walk_slide = self.log(self.pos(0.2), self.grt(1.0, 1598.5, 2174.8, 0.0), self.car_check(1.05, 1.6, 0, True), start)
        self.assertEqual(pgc.judge('pg_c_driver_walk_empty', walk_slide)['verdict'], 'FAIL')

    def test_car_case_setup_hands_and_sprint(self):
        """The pistol car cases of an in-game run logged hands=0 (the game had put the pistol away before the run-up): a setup
        error (INVALID), not a failure of the mod; the hands code of the item passes the setup. A fists sprint case that never
        sprinted (no sprint clip, a plain jump short of the car) is INVALID as well."""
        pistol = self.log(self.pos(0.2), self.car_check(1.0, 7.3, 0, True),
                          (1.0, 'UTPP trav: action=9 h=1.03 v=7.3 kind=1 decision=HoodSlide result=Ok(-) montage=x'))
        j = pgc.judge('pg_c_driver_sprint_pistol', pistol)
        self.assertEqual(j['verdict'], 'INVALID')
        self.assertIn('setup wrong (0/2): pistol in hands (vehicle check line hands=0, want 2; last POS line before the '
                      'first traversal line: empty)', j['fails'][0])
        # the game shows the pistol in V's hands but the mod read empty hands: the mod's failure, not the setup's
        misread = self.log(self.pos(0.2, 'Items.Preset_Kenshin_Default'), self.car_check(1.0, 7.3, 0, True),
                           (1.0, 'UTPP trav: action=9 h=1.03 v=7.3 kind=1 decision=HoodSlide result=Ok(-) montage=x'))
        j = pgc.judge('pg_c_driver_sprint_pistol', misread)
        self.assertEqual(j['verdict'], 'FAIL')
        self.assertIn('the mod read the pistol in the hands (vehicle check line hands=0, want 2', j['fails'][0])
        ok = self.log(self.pos(0.2, 'Items.Preset_Kenshin_Default'), self.car_check(1.0, 7.3, 2, False))
        self.assertEqual(pgc.judge('pg_c_driver_sprint_pistol', ok)['verdict'], 'PASS')
        fists = self.log(self.pos(0.2, 'Items.w_melee_004__fists_a'), self.car_check(1.0, 1.6, 1, False))
        self.assertEqual(pgc.judge('pg_c_driver_walk_fists', fists)['verdict'], 'PASS')
        jog = self.log(self.pos(0.2, 'Items.w_melee_004__fists_a'),
                       (0.9, 'UTPP MOTION t=1 db=15:PSD_Dense_Stand_Run_Loops clip=513:M_Neutral_Transition_Walk_to_Run_Rfoot'),
                       (1.0, 'UTPP MMAIR phase=TakeOff was=Ground action=takeoff'))
        j = pgc.judge('pg_c_driver_sprint_fists', jog)
        self.assertEqual(j['verdict'], 'INVALID')
        self.assertTrue(any('V sprinted at the car (no sprint clip, no check line)' in f for f in j['fails']), j['fails'])

    def test_obstacle_case_setup_item_from_pos(self):
        """An obstacle case reads the item from the last POS line before its first traversal line (the weapon is hidden while
        V climbs: w=0 ub=4 later in the slice does not count)."""
        trav = (2.0, 'UTPP trav: action=8 h=1.42 ext=2.60 depth=2.60 back=1.42 v=3.8 kind=0 decision=Mantle result=Ok(-) '
                     'montage=AM_M_Neutral_Traversal_Mantle_1_0_run_F_Lfoot start=10')
        climb = (2.5, 'UTPP CET [night] POS p=1,2,3 cf=0,1 v=- src=tag w=0 m=0 freeMove=0/0x20000 psmW=0 ub=4 wi=none n=2')
        drawn = self.log(self.pos(1.5, 'Items.Preset_Kenshin_Default'), trav, climb, (3.0, 'UTPP trav: action=8 h=1.99 ext=3.40 depth=3.40 back=1.99 v=4.9 kind=0 decision=Mantle result=Ok(-) montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot start=24'))
        self.assertEqual(pgc.held_before_traversal(drawn)[0], 'pistol')
        self.assertEqual(pgc.judge('pg_v01_mantle_climb_jog_pistol', drawn)['verdict'], 'PASS')
        lost = self.log(self.pos(1.5), trav, (3.0, 'UTPP trav: action=8 h=1.99 ext=3.40 depth=3.40 back=1.99 v=4.9 kind=0 decision=Mantle result=Ok(-) montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot start=24'))
        j = pgc.judge('pg_v01_mantle_climb_jog_pistol', lost)
        self.assertEqual(j['verdict'], 'INVALID')
        self.assertIn('pistol in hands (last POS line before the first traversal line: empty)', j['fails'][0])
        self.assertEqual(pgc.held_of_pos(self.pos(0, 'Items.w_melee_004__fists_a')[1]), 'fists')
        self.assertIsNone(pgc.held_of_pos('UTPP trav: action=9'))

    def test_second_climb_from_standing_fails(self):
        """The mantle-climb chain must not stop on top of the first block: a second climb on the standing clip is a FAIL; the running clip passes whatever the logged speed (a jump the wall stopped logs v=0.0 with vPlan)."""
        first = (2.0, 'UTPP trav: action=8 h=1.42 ext=2.60 depth=2.60 back=1.42 v=7.3 kind=0 decision=Mantle result=Ok(-) '
                      'montage=x start=10')
        moving = (3.0, 'UTPP trav: action=8 h=1.99 ext=3.40 depth=3.40 back=1.99 v=0.0 kind=0 decision=Mantle result=Ok(-) '
                       'montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot start=24 vPlan=2.8')
        stopped = (3.0, moving[1].replace('_run_F_', '_stand_F_').replace(' vPlan=2.8', ''))
        self.assertEqual(pgc.judge('pg_v02_mantle_climb_sprint_empty', self.log(self.pos(1.5), first, moving))['verdict'], 'PASS')
        self.assertEqual(pgc.judge('pg_v02_mantle_climb_sprint_empty', self.log(self.pos(1.5), first, stopped))['verdict'], 'FAIL')

    def test_wrong_item_does_not_hide_a_pass_through(self):
        """A wrong item makes a case INVALID only when the failures follow from it: a game vault start line (an absent line)
        is a FAIL whatever V held, and so is no traversal at all with only the item wrong."""
        vault = (2.0, 'UTPP trav: action=9 h=1.00 ext=2.09 depth=2.00 back=1.00 v=7.1 kind=0 decision=Vault result=Ok(-) '
                      'montage=x start=4')
        j = pgc.judge('pg_v06_wide_block_sprint_pistol', self.log(self.pos(1.5), vault))
        self.assertEqual(j['verdict'], 'FAIL', j['fails'])
        self.assertTrue(any(f.startswith('setup wrong') for f in j['fails']), j['fails'])
        self.assertTrue(any(f.startswith('absent line found') for f in j['fails']), j['fails'])
        j = pgc.judge('pg_v06_wide_block_sprint_pistol', self.log(self.pos(1.5)))
        self.assertEqual(j['verdict'], 'FAIL', j['fails'])                       # nothing happened at the box

    def test_item_read_from_before_the_mark(self):
        """No POS line in the slice before the first traversal line: the item is read from the last POS line before the mark;
        no POS line anywhere and no failure of the mod = INVALID (the item is not proven); with a failure = FAIL."""
        trav = (2.0, 'UTPP trav: action=8 h=1.42 ext=2.60 depth=2.60 back=1.42 v=3.8 kind=0 decision=Mantle result=Ok(-) '
                     'montage=AM_M_Neutral_Traversal_Mantle_1_0_run_F_Lfoot start=10')
        text = self.log(trav, (3.0, 'UTPP trav: action=8 h=1.99 ext=3.40 depth=3.40 back=1.99 v=4.9 kind=0 decision=Mantle result=Ok(-) montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot start=24'))
        pre = self.log(self.pos(0.5, 'Items.Preset_Kenshin_Default'))
        self.assertEqual(pgc.held_before_traversal(text, pre), ('pistol', 'last POS line before the mark'))
        self.assertEqual(pgc.judge('pg_v01_mantle_climb_jog_pistol', text, pre)['verdict'], 'PASS')
        j = pgc.judge('pg_v01_mantle_climb_jog_pistol', text)
        self.assertEqual(j['verdict'], 'INVALID', j['fails'])
        self.assertIn('pistol in hands (no POS line)', j['fails'][0])
        self.assertEqual(pgc.judge('pg_v01_mantle_climb_jog_pistol', '')['verdict'], 'FAIL')

    def test_absent_line_fails(self):
        tail = '\n[2026-11-25 18:11:57.000] [info    ] [1] [UTPP] UTPP trav tail: start pose=1.20 end=1.27'
        text = self.parts['pg_t07_drop_run'] + tail + '\n[2026-11-25 18:11:57.050] [info    ] [1] [UTPP] UTPP trav tail: end reason=fall x'
        self.assertEqual(pgc.judge('pg_t07_drop_run', text)['verdict'], 'FAIL')
        # a drop-vault tail that plays to the montage end (traversal.dropVaultFinish) passes
        text = self.parts['pg_t07_drop_run'] + tail + '\n[2026-11-25 18:11:57.050] [info    ] [1] [UTPP] UTPP trav tail: end reason=landed x'
        self.assertEqual(pgc.judge('pg_t07_drop_run', text)['verdict'], 'PASS')
        # a tail that starts and never logs its end (the window ends while it runs, or the end line is lost) is not proven
        text = self.parts['pg_t07_drop_run'] + tail
        self.assertEqual(pgc.judge('pg_t07_drop_run', text)['verdict'], 'FAIL')

    def test_t05_take_off_clip_logged_before_take_off(self):
        """The take-off clip's MOTION line can come a few ms before the MMAIR take-off line (another thread, same frame)."""
        start = [(1.0, 'UTPP MOTION t=1 db=18:PSD_Dense_Stand_Run_Starts clip=415:M_Neutral_Run_Start_F_Rfoot ct=0.5')]
        jump = (2.000, 'UTPP MOTION t=2 db=7:PSD_Dense_Jumps_Far clip=229:M_Neutral_Jump_F_Start_Sprint_Lfoot ct=0.300')
        air = (2.005, 'UTPP MMAIR phase=TakeOff was=Ground action=takeoff')
        climb = [(2.25, 'UTPP trav: action=8 h=1.99 decision=Mantle montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot'),
                 (2.25, 'UTPP MOTION t=3 db=-1:- clip=-1:- ct=0.810')]
        clip = '229:M_Neutral_Jump_F_Start_Sprint_Lfoot'
        self.assertEqual(pgc.jump_clips_to_climb(start + [jump, air] + climb), [clip])
        self.assertEqual(pgc.jump_clips_to_climb(start + [air, (2.006, jump[1])] + climb), [clip])
        self.assertEqual(pgc.jump_clips_to_climb(start + [air] + climb), [])
        two = start + [jump, air, (2.1, 'UTPP MOTION t=2.1 db=6:PSD_Dense_Jumps clip=233:M_Neutral_Jump_F_Start_Walk_Lfoot')] + climb
        self.assertEqual(len(pgc.jump_clips_to_climb(two)), 2)
        # a jump start logged long before the take-off is not the take-off clip
        self.assertEqual(pgc.jump_clips_to_climb(start + [(1.5, jump[1]), air] + climb), [])

    def test_t05_stale_landing_before_take_off_does_not_count(self):
        """A landing clip of an earlier hop, still the last MOTION line before the take-off, is not the take-off jump clip."""
        land = (2.000, 'UTPP MOTION t=2 db=8:PSD_Dense_Jumps_Land clip=240:M_Neutral_Jump_F_Land_Stand_Light_Lfoot ct=0.200')
        air = (2.005, 'UTPP MMAIR phase=TakeOff was=Ground action=takeoff')
        climb = [(2.25, 'UTPP trav: action=8 h=1.99 decision=Mantle montage=AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot')]
        self.assertEqual(pgc.jump_clips_to_climb([land, air] + climb), [])
        real = (2.02, 'UTPP MOTION t=2.02 db=7:PSD_Dense_Jumps_Far clip=229:M_Neutral_Jump_F_Start_Sprint_Lfoot ct=0.010')
        self.assertEqual(pgc.jump_clips_to_climb([land, air, real] + climb), ['229:M_Neutral_Jump_F_Start_Sprint_Lfoot'])


class RunOrder(unittest.TestCase):
    def write(self, data) -> str:
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        p = os.path.join(d, 'order.json')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(data if isinstance(data, str) else json.dumps(data))
        return p

    def test_default_file(self):
        entries = ro.load_order()
        names = [e['run'] for e in entries]
        self.assertEqual(names[0], 'playground_traversal')
        self.assertEqual(names[-1], 'vehicle_mount_exit')
        self.assertEqual(ro.validate_order(entries, gn.SETS, gn.MACROS, night.load_all_scenarios(pgc.BASE_SCENARIO_FILE)), [])
        full = gn.resolve_sets(ro.expand_spec(ro.FULL, entries))
        # every playground case runs in a full run, except the player-session reproductions of playground_feedback
        self.assertEqual([n for n in pgc.CASE_NAMES if n not in full and n not in pgc.FEEDBACK_NAMES
                          and n not in pgc.VIDEO_NAMES], [])

    def test_bad_files(self):
        with self.assertRaisesRegex(ro.OrderError, 'cannot be read'):
            ro.load_order(os.path.join(HERE, 'no_such_order.json'))
        with self.assertRaisesRegex(ro.OrderError, 'not valid JSON'):
            ro.load_order(self.write('{'))
        with self.assertRaisesRegex(ro.OrderError, 'non-empty list'):
            ro.load_order(self.write({'order': []}))
        with self.assertRaisesRegex(ro.OrderError, 'entry 2'):
            ro.load_order(self.write({'order': ['loco', 'a,b']}))

    def test_unknown_names_and_full(self):
        p = self.write({'order': ['loco', {'run': 'nope', 'note': 'x'}, 'full']})
        errs = ro.validate_order(ro.load_order(p), gn.SETS, gn.MACROS, {}, p)
        self.assertEqual(len(errs), 2)
        self.assertIn("entry 2 'nope': not a set, macro or scenario", errs[0])
        self.assertIn('"full" cannot be part', errs[1])

    def test_expand_and_args(self):
        entries = [{'run': 'jump_in_place', 'note': ''}, {'run': 'playground_fists', 'note': 'n'}]
        self.assertEqual(ro.expand_spec('loco,full,curb', entries), 'loco,jump_in_place,playground_fists,curb')
        p = self.write({'order': ['jump_in_place', 'playground_fists']})
        args = night.finalize_args(night.build_parser().parse_args(['--order', p]))      # --order alone = --set full
        self.assertEqual(args.set, 'jump_in_place,playground_fists')
        self.assertEqual(args.run_order['path'], p)
        with self.assertRaisesRegex(SystemExit, '--order needs --set full'):       # an order the run would not use
            night.finalize_args(night.build_parser().parse_args(['--order', p, '--set', 'loco']))
        bad = self.write({'order': ['jump_in_place', 'nope']})
        with self.assertRaisesRegex(SystemExit, 'nope'):
            night.finalize_args(night.build_parser().parse_args(['--set', 'full', '--order', bad]))
        lines = ro.plan_lines(entries + [{'run': 'pg_f01_punch_at_camera', 'note': ''}], gn.resolve_sets, p)
        self.assertIn('1.jump_in_place', lines[1])
        self.assertIn('[pg_f01_punch_at_camera]', lines[3])
        self.assertEqual(ro.parts_before_full('loco, full ,curb'), 'loco')
        lines = ro.plan_lines(entries, gn.resolve_sets, p, before=['jump_in_place', 'x'])   # '--set x,jump_in_place,full'
        self.assertIn('[jump_in_place]', lines[1])
        self.assertIn('3.pg_f01_punch_at_camera', lines[2])


class Pad:
    def release(self):
        pass


def setget_reply(values: dict, keys) -> str:
    """A SETGET echo as utpp_core answers it: typed values, a key without a value = nil."""
    def typed(v):
        if isinstance(v, bool):
            return 'boolean:' + str(v).lower()
        return ('string:' if isinstance(v, str) else 'number:') + str(v)
    return '[night] SETGET ok=true ' + ';'.join(f'{k}={typed(values[k]) if k in values else "nil:nil"}' for k in keys)


def expected_replies(n, values: dict) -> None:
    """Fake console answers to the option reads of pg_expected_check (batches of 7 keys)."""
    keys = list(pgc.EXPECTED)
    for i in range(0, len(keys), 7):
        n.replies[f'pg_expected_get{i // 7}'] = setget_reply(values, keys[i:i + 7])


def vpos(x, y, v=None, cf=(0.0, 1.0)):
    return {'p': (x, y, 50.0), 'cf': cf, 'v': v, 'vr': None, 'src': 'summon' if v else None, 'weapon': False, 'mounted': False}


class PlaygroundNight(unittest.TestCase):
    def setUp(self):
        # both shipped body saves stand on the playground; these tests use a male save without it for the legacy paths
        patch = mock.patch.dict(gt_session.BODY_SAVES, {'male': 'ManualSave-106'})
        patch.start()
        self.addCleanup(patch.stop)

    make = tgp.NightSite.make

    # ---- facing
    def test_parse_facing(self):
        self.assertEqual(gpg.parse_facing('camera')['offset'], 0.0)
        self.assertEqual(gpg.parse_facing('camera+180')['offset'], 180.0)
        self.assertEqual(gpg.parse_facing('camera-45.5')['offset'], -45.5)
        self.assertEqual(gpg.parse_facing('keep')['mode'], 'keep')
        for bad in ('cam', 'camera+200', 'keep+1', 7, ''):
            with self.assertRaises(gpg.SiteError):
                gpg.parse_facing(bad)

    def test_facing_lookup(self):
        site = {'facing': {'default': 'camera+10', 'scenarios': {'jump_in_place': 'keep',
                                                                  'weapon_aim': {'facing': 'camera-90', 'why': 'w'}}}}
        self.assertEqual(gpg.facing_of(site, ['jump_in_place'])['mode'], 'keep')
        f = gpg.facing_of(site, ['weapon_aim', 'weapon_draw_aim_holster'])
        self.assertEqual((f['offset'], f['source'], f['why']), (-90.0, 'weapon_aim', 'w'))
        self.assertEqual(gpg.facing_of(site, ['other'])['source'], 'default')
        self.assertEqual(gpg.facing_of(None, ['x'])['spec'], 'camera')
        self.assertEqual(gpg.facing_unknown(site, {'jump_in_place'}), ['weapon_aim'])
        sites = gpg.load_sites()
        self.assertEqual(gpg.facing_unknown(sites['playground'], set(night.load_all_scenarios(pgc.BASE_SCENARIO_FILE))
                                            | set(gn.MACROS)), [])

    def test_facing_keep_resets_only_the_position(self):
        n = self.make()
        n.site['cfg']['facing'] = {'default': 'camera', 'scenarios': {'jump_in_place': 'keep'}}
        n.facing_name = 'jump_in_place'
        n.replies['face'] = '[night] FACE ok=true yaw=33.0'
        n.answers = [vpos(130.0, 230.0, cf=(-1.0, 0.0)), vpos(100.0, 200.0, cf=(-1.0, 0.0))]
        n.keep_near_home(None, Guard(), {}, 'before jump_in_place')
        self.assertEqual(n.sent[0][1], gn.home_cmd((100.0, 200.0, 50.0), None))
        info = n.cycle['site_facing'][0]
        self.assertEqual((info['facing'], info['facing_source'], info['yaw_applied']), ('keep', 'jump_in_place', True))
        self.assertTrue(any('facing keep' in ln for ln in n.lines))
        self.assertFalse(any('WARNING' in ln for ln in n.lines))

    def test_facing_camera_offset(self):
        n = self.make()
        n.site['cfg']['facing'] = {'default': 'camera+180'}
        n.facing_name = 'run_arc_left'
        n.replies['face'] = '[night] FACE ok=true yaw=-88.0'                    # camera yaw 90 + 180 = -90
        n.answers = [vpos(130.0, 230.0, cf=(-1.0, 0.0)), vpos(100.0, 200.0, cf=(-1.0, 0.0))]
        n.keep_near_home(None, Guard(), {}, 'before run_arc_left')
        self.assertEqual(n.sent[0][1], gn.home_cmd((100.0, 200.0, 50.0), gpg.wrap_deg(270.0)))
        info = n.cycle['site_facing'][0]
        self.assertEqual((info['facing'], info['gap_deg'], info['yaw_applied']), ('camera+180', 2.0, True))

    # ---- summon_teleport
    def car_ok(self, n):
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=true'
        n.replies['summon_tp'] = ['[night] VEHTP ok=true found=0',
                                  '[night] VEHTP ok=true found=1 before=130.00,150.00,50.30 bike=false',
                                  '[night] VEHTP ok=true found=1 before=110.01,190.00,50.30 bike=false']

    def test_summon_teleport_puts_the_car_on_the_lane(self):
        n = self.make()
        self.car_ok(n)
        n.answers = [vpos(110.0, 187.5, v=(110.3, 190.2, 50.0))]
        ep = {'events': []}
        got = n.summon_teleport(None, Guard(), ep)
        self.assertIsNotNone(got)
        rec = ep['summon_teleport']
        self.assertEqual((rec['ok'], rec['polls'], rec['v_spot']), (True, 2, [110.0, 187.5, 50.0]))
        self.assertEqual((rec['pos_before_tp'], rec['second_pos_before_tp'], rec['bike'], rec['reused']),
                         ([130.0, 150.0, 50.3], [110.01, 190.0, 50.3], False, False))
        self.assertEqual([lab for lab, _ in n.sent], ['spawn/summon_teleport', 'vehicle/summon_tp', 'vehicle/summon_tp',
                                                       'vehicle/summon_tp', 'home'])
        self.assertEqual(n.sent[1][1], gn.summon_teleport_cmd((110.0, 190.0, 50.0), 90.0))
        self.assertIn('Vector4.new(110.00,190.00,50.30,1)', n.sent[1][1])
        self.assertEqual(n.sent[-1][1], gn.home_cmd((110.0, 187.5, 50.0), 90.0))
        self.assertEqual(n.vehicle_spawn_modes('mount'), ['summon_teleport'])

    def test_summon_teleport_without_an_entity_is_not_confirmed(self):
        n = self.make()
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=true'
        n.replies['summon_tp'] = '[night] VEHTP ok=true found=0'
        ep = {'events': []}
        with mock.patch.object(night, 'SUMMON_FIND_S', 0.0):
            self.assertIsNone(n.summon_teleport(None, Guard(), ep))
        self.assertIn('no summoned vehicle entity', ep['summon_teleport']['why'])
        self.assertIn('Codeware car on the lane was not confirmed', ep['summon_teleport']['why'])
        self.assertEqual([lab for lab, _ in n.sent][-1], 'spawn/codeware_lane')
        n = self.make()                                   # accepted, no entity in time: the Codeware car on the lane is used
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=true'
        n.replies['summon_tp'] = '[night] VEHTP ok=true found=0'
        n.replies['codeware_lane'] = '[night] SPAWN codeware ok=true 123'
        n.args.spawn_wait = 0.0
        n.answers = [vpos(110.0, 187.5, v=(110.3, 190.2, 50.0))]
        ep = {'events': []}
        with mock.patch.object(night, 'SUMMON_FIND_S', 0.0):
            self.assertIsNotNone(n.summon_teleport(None, Guard(), ep))
        rec = ep['summon_teleport']
        self.assertEqual((rec['ok'], rec['codeware_car'], rec['reused'], rec['summon_entity_missing']), (True, True, False, True))
        self.assertTrue(any('summon accepted but no summoned vehicle entity' in ln for ln in n.lines))

    def test_summon_teleport_refused_or_failed_summon(self):
        n = self.make()                                   # the command failed: no blackboard read at all
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=false r=nil'
        ep = {'events': []}
        self.assertIsNone(n.summon_teleport(None, Guard(), ep))
        self.assertIn('ok=false', ep['summon_teleport']['why'])
        self.assertEqual([lab for lab, _ in n.sent], ['spawn/summon_teleport'])
        n = self.make()                                   # refused, nothing on the blackboard: one read, no 20 s wait
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=false via=none'
        n.replies['summon_probe'] = '[night] SUMPROBE garageState=1\n[night] SUMPROBE restricted=false'
        n.replies['summon_tp'] = '[night] VEHTP ok=true found=0'
        n.replies['codeware_lane'] = '[night] SPAWN codeware ok=false nil'
        ep = {'events': []}
        self.assertIsNone(n.summon_teleport(None, Guard(), ep))
        self.assertIn('refused', ep['summon_teleport']['why'])
        self.assertIn('Codeware car on the lane was not confirmed', ep['summon_teleport']['why'])
        self.assertEqual(ep['summon_teleport']['probe'], {'garageState': '1', 'restricted': 'false'})
        self.assertEqual([lab for lab, _ in n.sent], ['spawn/summon_teleport', 'spawn/summon_probe', 'vehicle/summon_tp',
                                                      'spawn/codeware_lane'])
        n = self.make()                                   # refused, nothing there: the Codeware car on the lane is used
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=false via=none'
        n.replies['summon_probe'] = '[night] SUMPROBE restricted=false'
        n.replies['summon_tp'] = '[night] VEHTP ok=true found=0'
        n.replies['codeware_lane'] = '[night] SPAWN codeware ok=true 123'
        n.args.spawn_wait = 0.0
        n.answers = [vpos(110.0, 187.5, v=(110.3, 190.2, 50.0))]
        ep = {'events': []}
        self.assertIsNotNone(n.summon_teleport(None, Guard(), ep))
        self.assertEqual((ep['summon_teleport']['codeware_car'], ep['summon_teleport']['reused']), (True, False))
        self.assertNotIn('summon_tp', [lab.split('/')[-1] for lab, _ in n.sent][3:])   # no second blackboard teleport
        n = self.make()                                   # refused, an earlier vehicle still there: used, marked reused
        n.replies['summon_teleport'] = '[night] SPAWN summon ok=true r=false'
        n.replies['summon_tp'] = '[night] VEHTP ok=true found=1 before=1.00,2.00,3.00 bike=true'
        n.answers = [vpos(110.0, 187.5, v=(110.3, 190.2, 50.0))]
        ep = {'events': []}
        self.assertIsNotNone(n.summon_teleport(None, Guard(), ep))
        self.assertEqual((ep['summon_teleport']['reused'], ep['summon_teleport']['bike']), (True, True))
        self.assertTrue(any('REUSED' in ln for ln in n.lines))
        self.assertTrue(any('motorcycle' in ln for ln in n.lines))

    def test_summon_teleport_lost_echo_and_car_off_the_lane(self):
        n = self.make()
        n.replies['summon_teleport'] = None
        ep = {'events': []}
        self.assertIsNone(n.summon_teleport(None, Guard(), ep))
        self.assertIn('lost', ep['summon_teleport']['why'])
        self.assertEqual(len(n.sent), 1)
        n = self.make()
        self.car_ok(n)
        n.answers = [vpos(110.0, 187.5, v=(140.0, 190.0, 50.0))]               # the car drove on
        ep = {'events': []}
        self.assertIsNone(n.summon_teleport(None, Guard(), ep))
        self.assertIn('not on the lane', ep['summon_teleport']['why'])

    def test_parse_echoes(self):
        self.assertEqual(gn.parse_summon('x [night] SPAWN summon ok=true r=false'),
                         {'ok': True, 'accepted': False, 'via': None})
        self.assertEqual(gn.parse_summon('[night] SPAWN summon ok=true r=true via=car'),
                         {'ok': True, 'accepted': True, 'via': 'car'})
        self.assertIsNone(gn.parse_summon(None))
        tp = gn.parse_vehtp('[night] VEHTP ok=true found=1 before=1.50,-2.00,3.25 bike=false')
        self.assertEqual((tp['ok'], tp['found'], tp['before'], tp['bike']), (True, True, (1.5, -2.0, 3.25), False))
        self.assertIsNone(gn.parse_vehtp('[night] VEHTP ok=true found=1 before=1.50,-2.00,3.25 bike=nil')['bike'])
        cmd = gn.summon_teleport_cmd((1.0, 2.0, 3.0), 90.0)
        self.assertLess(cmd.index('GetWorldPosition'), cmd.index('Teleport(v'))       # read before the teleport: 'before='
        tp = gn.parse_vehtp('[night] VEHTP ok=false attempt to index nil')
        self.assertEqual((tp['ok'], tp['found']), (False, False))

    # ---- cases inside the harness
    def test_case_is_skipped_on_the_legacy_site(self):
        n = self.make('male')
        rec = n.playground_case(None, Guard(), {}, 'pg_t07_drop_run', {})
        self.assertEqual((rec['verdict'], rec['skip_reason']), ('SKIP', night.PG_CASE_SKIP))
        self.assertEqual(n.sent, [])

    # ---- the options gate, the misses counter, the diagnostic logs around the cases
    def case_night(self, values=None):
        """A playground night whose fake console answers the option reads with `values` (default: EXPECTED), the case setup
        replaced (no teleports) and an empty UTPP log."""
        n = self.make()
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        n.utpp_log = os.path.join(d, 'utpp.log')
        open(n.utpp_log, 'w').close()
        n.scenarios = load_scenarios(pgc.SCENARIO_FILE)
        n.pg_prepare = lambda pad, guard, plan, name, c, rec: n.scenarios[name]
        n.pg_item_still_held = lambda pad, guard, name, item: True           # the pre-mark hands check (own tests)
        n.pg_realign = lambda pad, guard, plan, name, c, rec: n.scenarios[name]  # after a second draw (own tests)
        n.played = []
        n.play = lambda pad, guard, name, plan, sc=None: n.played.append(name)
        n.replies.update({'pg_fists': '[night] FISTS ok=true', 'pg_fists_off': '[night] FISTS_OFF ok=true',
                          'pg_mark': '[night] PGMARK ok=true',
                          'pg_requires_get': setget_reply({k: True for k in pgc.REQUIRED_KEYS}, pgc.REQUIRED_KEYS)})
        expected_replies(n, pgc.EXPECTED if values is None else values)
        n.pg_misses, n.pg_expected, n.pg_unusable = 0, None, None
        return n

    def test_fists_case_puts_the_fists_away(self):
        n = self.case_night()
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_f02_block_orbit', {})
        self.assertEqual(n.played, ['pg_f02_block_orbit'])
        self.assertEqual([lab for lab, _ in n.sent], ['pg_expected_get0', 'pg_expected_get1', 'pg_expected_get2', 'pg_fists',
                                                     'pg_mark', 'pg_fists_off'])
        self.assertEqual(rec['verdict'], 'FAIL')                                    # empty log: no proof
        self.assertEqual(n.settings.open_entries(), [])
        self.assertEqual(n.cycle['playground_expected']['differs'], {})
        # the options are read once per cycle; a lost fists-off echo leaves the ledger entry for the restore before ExitGame
        n.sent.clear()
        n.replies['pg_fists_off'] = None
        n.playground_case(Pad(), Guard(), {}, 'pg_f03_block_walk', {})
        self.assertEqual([lab for lab, _ in n.sent], ['pg_fists', 'pg_mark', 'pg_fists_off'])
        self.assertEqual([e['key'] for e in n.settings.open_entries()], ['equipment.fists'])

    def test_older_fists_cases_draw_fresh_fists(self):
        """The older fists cases (playground_fists / _feedback) were made for a fresh draw: even back to back each one requests
        the fists before its mark and puts them away after it."""
        n = self.case_night()
        n.names = ['pg_f02_block_orbit', 'pg_f03_block_walk']
        for name in n.names:
            n.sent.clear()
            n.playground_case(Pad(), Guard(), {}, name, {})
            self.assertEqual([lab for lab, _ in n.sent if lab.startswith(('pg_fists', 'pg_mark'))],
                             ['pg_fists', 'pg_mark', 'pg_fists_off'])
            self.assertIsNone(getattr(n, 'pg_held', None))

    def test_video_items_kept_between_cases_and_put_away(self):
        """playground_video: the fists stay in V's hands from one fists case to the next and go away before the pistol case;
        the pistol is given once per cycle, drawn with its give command (the ledger holsters it) and put away at the block end;
        a video case waits for POS w=1 before the mark."""
        n = self.case_night()
        held = dict(vpos(0.0, 0.0), weapon=True)
        n.answers = [held] * 20
        n.names = ['pg_v08_wide_block_jog_fists', 'pg_c_driver_walk_fists', 'pg_v01_mantle_climb_jog_pistol', 'loco']
        n.pg_car_ready = lambda pad, guard, name, rec: n.sent.append(('pg_car', '')) or True
        n.ensure_ranged_weapon = lambda pad, guard: {'ok': True, 'in_slot': True, 'in_hand': True}
        n.replies.update({'pg_pistol': '[night] RF_GIVE ok=true handgun rec=x had n=1->1',
                          'pg_pistol_hand': '[night] RF_HAND ok=true hash=77 match=1 mag=6/6 total=100',
                          'pg_pistol_off': '[night] RF_HOLSTER ok=true'})
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_v08_wide_block_jog_fists', {'name': 'x'})
        self.assertEqual(rec['item_in_hand'], True)
        self.assertEqual([lab for lab, _ in n.sent], ['pg_expected_get0', 'pg_expected_get1', 'pg_expected_get2', 'pg_fists',
                                                     'pg_mark'])
        n.sent.clear()
        n.playground_case(Pad(), Guard(), {}, 'pg_c_driver_walk_fists', {})
        self.assertEqual([lab for lab, _ in n.sent], ['pg_requires_get', 'pg_car', 'pg_mark', 'pg_fists_off'])  # kept, then away
        n.sent.clear()
        n.playground_case(Pad(), Guard(), {}, 'pg_v01_mantle_climb_jog_pistol', {})
        self.assertEqual([lab for lab, _ in n.sent], ['pg_pistol', 'pg_pistol_hand', 'pg_mark', 'pg_pistol_off'])  # 'loco' next
        self.assertIn("TweakDBID.new('Items.Preset_Kenshin_Default')", n.sent[0][1])
        self.assertEqual(n.settings.open_entries(), [])
        self.assertIsNone(n.pg_held)

    def test_guard_strike_case_gets_fresh_fists(self):
        """v09 judges the first strike after the fists come out: fists left from the case before are put away and requested
        again, so the guard line falls between the request and the mark (the 'pre' slice)."""
        n = self.case_night()
        held = dict(vpos(0.0, 0.0), weapon=True)
        n.answers = [held, vpos(0.0, 0.0)] + [held] * 20       # case 1: w=1; v09: hands empty (w=0) before the request, w=1
        n.names = ['pg_v08_wide_block_jog_fists', 'pg_v09_guard_first_strike', 'pg_c_driver_walk_fists']
        n.playground_case(Pad(), Guard(), {}, 'pg_v08_wide_block_jog_fists', {})
        n.sent.clear()
        n.playground_case(Pad(), Guard(), {}, 'pg_v09_guard_first_strike', {})
        self.assertEqual([lab for lab, _ in n.sent], ['pg_fists_off', 'pg_fists', 'pg_mark'])
        self.assertEqual(n.pg_held['item'], 'fists')                                 # kept for the car run with fists

    def test_video_item_not_in_hand_is_a_setup_failure(self):
        n = self.case_night()
        n.answers = [vpos(0.0, 0.0)] * 20                                            # POS w=0 all the time
        with mock.patch.object(night.time, 'monotonic', side_effect=itertools.count(0.0, 5.0)):
            with self.assertRaises(night.ScenarioTimeout) as cm:
                n.playground_case(Pad(), Guard(), {}, 'pg_v05_drop_vault_sprint_fists', {})
        self.assertIn('not in the hands', str(cm.exception))
        self.assertEqual(n.played, [])
        self.assertEqual(n.sent[-1][0], 'pg_fists_off')                              # put away again

    def test_item_lost_after_the_setup_is_drawn_again(self):
        """The game may put a kept item away on its own (at the teleport of the next case). The hands are checked right before
        the mark; a lost item is drawn once more at the start (no second teleport), only the camera is aligned again; lost
        twice = this case cannot start, without a miss of the playground."""
        n = self.case_night()
        held = dict(vpos(0.0, 0.0), weapon=True)
        n.answers = [held] * 20
        n.pg_empty_hands = lambda pad, guard, name: None
        n.names = ['pg_v06_wide_block_sprint_fists', 'pg_v07_corner_sprint_fists']
        checks = iter([False, True])
        n.pg_item_still_held = lambda pad, guard, name, item: next(checks)
        prepared, realigned = [], []
        n.pg_prepare = lambda pad, guard, plan, name, c, rec: prepared.append(name) or n.scenarios[name]
        n.pg_realign = lambda pad, guard, plan, name, c, rec: realigned.append(name) or n.scenarios[name]
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_v06_wide_block_sprint_fists', {})
        self.assertTrue(rec['item_redrawn'])
        self.assertEqual((prepared, realigned), (['pg_v06_wide_block_sprint_fists'], ['pg_v06_wide_block_sprint_fists']))
        self.assertEqual([lab for lab, _ in n.sent][-4:], ['pg_fists', 'pg_fists_off', 'pg_fists', 'pg_mark'])
        n.sent.clear()
        n.pg_item_still_held = lambda pad, guard, name, item: False
        with self.assertRaises(night.ScenarioTimeout) as cm:
            n.playground_case(Pad(), Guard(), {}, 'pg_v07_corner_sprint_fists', {})
        self.assertIn('setup - the fists does not stay in the hands', str(cm.exception))
        self.assertNotIn('pg_mark', [lab for lab, _ in n.sent])
        self.assertEqual((n.pg_misses, n.pg_unusable), (0, None))

    def test_item_lost_at_every_teleport_keeps_the_cycle(self):
        """The game drops the item at every teleport of pg_prepare: the second draw comes after the teleport, so every case
        still starts, and lost items in a row do not make the playground unusable."""
        n = self.case_night()
        n.answers = [dict(vpos(0.0, 0.0), weapon=True)] * 40
        n.pg_empty_hands = lambda pad, guard, name: None
        names = ['pg_v06_wide_block_sprint_fists', 'pg_v07_corner_sprint_fists', 'pg_v08_wide_block_jog_fists']
        n.names = names
        hands = {'held': False}
        real_on = n.pg_item_on

        def item_on(pad, guard, name, c, rec):
            real_on(pad, guard, name, c, rec)
            hands['held'] = True

        def prepare(pad, guard, plan, name, c, rec):
            hands['held'] = False                         # the teleport drops it
            return n.scenarios[name]
        n.pg_item_on, n.pg_prepare = item_on, prepare
        n.pg_item_still_held = lambda pad, guard, name, item: hands['held']
        for name in names:
            rec = n.playground_case(Pad(), Guard(), {}, name, {})
            self.assertTrue(rec.get('item_redrawn'), name)
        self.assertEqual(n.played, names)
        self.assertIsNone(n.pg_unusable)
        # dropped at the start too (also after the second draw): each case fails alone, the cycle goes on
        n.played.clear()
        n.pg_item_still_held = lambda pad, guard, name, item: False
        for name in names[:2]:
            with self.assertRaises(night.ScenarioTimeout):
                n.playground_case(Pad(), Guard(), {}, name, {})
        self.assertEqual((n.pg_misses, n.pg_unusable), (0, None))
        n.pg_item_still_held = lambda pad, guard, name, item: hands['held']
        n.playground_case(Pad(), Guard(), {}, names[2], {})
        self.assertEqual(n.played, [names[2]])

    def test_realign_after_the_second_draw_does_not_teleport(self):
        n = self.case_night()
        del n.pg_realign
        name = 'pg_v06_wide_block_sprint_fists'
        c = pgc.case_of(name, n.site['cfg']['anchor'])
        x, y, z = c['xyz']
        n.answers = [{'p': (x, y, z), 'cf': None, 'v': None, 'vr': None, 'src': None, 'weapon': True, 'mounted': False}] * 4
        aligned = []
        n.camera_align = lambda *a, **k: aligned.append(k.get('why'))
        n.level_camera = lambda *a, **k: None
        n.pg_teleport = lambda *a, **k: self.fail('no teleport after the second draw')
        rec = {}
        with self.assertRaises(night.ScenarioTimeout):            # cf unknown: the camera error cannot be read
            n.pg_realign(Pad(), Guard(), {}, name, c, rec)
        self.assertEqual(aligned, ['pg-realign'])
        n.answers = [{'p': (x + 1.0, y, z), 'cf': None, 'v': None, 'vr': None, 'src': None, 'weapon': True,
                      'mounted': False}] * 4
        with self.assertRaises(night.ScenarioTimeout) as cm:
            n.pg_realign(Pad(), Guard(), {}, name, c, rec)
        self.assertIn('not at the start', str(cm.exception))

    def test_hands_before_the_mark_read_from_the_pos_line(self):
        n = self.case_night()
        del n.pg_item_still_held
        n.answers = [vpos(0.0, 0.0)] * 4
        with open(n.utpp_log, 'w', encoding='utf-8') as f:
            f.write('[2026-12-02 21:42:46.924] [info    ] [1] [UTPP] UTPP CET [night] POS p=1574.92,2209.19,377.10 cf=0.988,0.157 '
                    'v=1600.00,2176.00,377.47,0.000,1.000 src=tag w=0 m=0 freeMove=1/0x0 psmW=0 ub=0 wi=none n=1140\n')
        self.assertFalse(n.pg_item_still_held(Pad(), Guard(), 'pg_v06_wide_block_sprint_pistol', 'pistol'))
        self.assertTrue(any('hands before the mark: empty (want pistol)' in ln for ln in n.lines))
        with open(n.utpp_log, 'a', encoding='utf-8') as f:
            f.write('[2026-12-02 21:42:47.400] [info    ] [1] [UTPP] UTPP CET [night] POS p=1574.92,2209.19,377.10 cf=0.988,0.157 '
                    'v=- src=tag w=1 m=0 freeMove=1/0x0 psmW=6 ub=0 wi=Items.Preset_Kenshin_Default n=1141\n')
        self.assertTrue(n.pg_item_still_held(Pad(), Guard(), 'pg_v06_wide_block_sprint_pistol', 'pistol'))

    def test_car_cases_skip_on_male_v(self):
        n = self.case_night()
        for body in ('male', 'man'):
            n.body = body
            rec = n.playground_case(Pad(), Guard(), {}, 'pg_c_driver_sprint_empty', {})
            self.assertEqual((rec['verdict'], rec['skip_reason']), ('SKIP', night.PG_CAR_BODY_SKIP))
        self.assertEqual(n.played, [])

    def test_required_option_skips_only_its_case(self):
        n = self.case_night()
        n.pg_empty_hands = lambda pad, guard, name: None
        n.replies['pg_requires_get'] = '[night] SETGET ok=true traversal.trueDepthVault=boolean:false'
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_v07_corner_sprint_empty', {})
        self.assertEqual(rec['verdict'], 'SKIP')
        self.assertIn('traversal.trueDepthVault=False (expected True)', rec['skip_reason'])
        n.sent.clear()
        n.playground_case(Pad(), Guard(), {}, 'pg_v07_corner_sprint_fists', {})        # read once per cycle
        self.assertEqual(n.sent, [])
        self.assertIsNone(n.pg_unusable)
        # played (empty log: no traversal, no POS line - a failure, not an unscored setup)
        self.assertEqual(n.playground_case(Pad(), Guard(), {}, 'pg_v06_wide_block_sprint_empty', {})['verdict'], 'FAIL')
        self.assertEqual(n.played, ['pg_v06_wide_block_sprint_empty'])

    def test_parked_car_spawned_once_and_removed_at_the_block_end(self):
        n = self.case_night()
        n.replies['pg_car'] = '[night] SPAWN codeware ok=true 12'
        n.args.spawn_wait = 0.0
        n.answers = [vpos(108.0, 186.0, v=(110.2, 190.1, 50.0))]                       # the site lane of make_site
        consoled = []
        n.console = lambda pad, guard, cmds, **k: consoled.append(cmds)
        rec = {}
        n.pg_car_ready(Pad(), Guard(), 'pg_c_driver_walk_empty', rec)
        n.pg_car_ready(Pad(), Guard(), 'pg_c_driver_sprint_empty', rec)
        self.assertEqual([lab for lab, _ in n.sent], ['pg_car'])
        self.assertEqual(n.sent[0][1], gn.spawn_codeware_at_cmd((110.0, 190.0, 50.0), 90.0))
        self.assertEqual(rec['car']['dist_m'], 0.22)
        n.pg_block_end(Pad(), Guard())
        self.assertEqual(consoled, [[gn.DESPAWN_CMD]])
        self.assertFalse(n.pg_car)
        n = self.case_night()                                                           # the car is not on the lane
        n.replies['pg_car'] = '[night] SPAWN codeware ok=true 12'
        n.args.spawn_wait = 0.0
        n.answers = [vpos(108.0, 186.0)]
        self.assertFalse(n.pg_car_ready(Pad(), Guard(), 'pg_c_driver_walk_empty', {}))
        self.assertTrue(n.pg_car)                                                       # removed at the block end all the same
        self.assertIn('not on the lane', n.pg_car_unusable)
        self.assertEqual(n.pg_misses, 0)                                                # not a miss: the other cases run on
        n.sent.clear()
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_c_driver_sprint_empty', {})    # every car case: SKIP, nothing sent
        self.assertEqual(rec['verdict'], 'SKIP')
        self.assertTrue(rec['skip_reason'].startswith(night.PG_CAR_SKIP))
        self.assertEqual([lab for lab, _ in n.sent], ['pg_expected_get0', 'pg_expected_get1', 'pg_expected_get2',
                                                     'pg_requires_get'])
        self.assertIsNone(n.pg_unusable)

    def test_lost_fists_echoes_count_as_misses_in_a_row(self):
        n = self.case_night()
        n.replies['pg_fists'] = None
        for name in ('pg_f01_punch_at_camera', 'pg_f02_block_orbit'):
            with self.assertRaises(night.ScenarioTimeout):
                n.playground_case(Pad(), Guard(), {}, name, {})
        self.assertTrue(n.pg_unusable.startswith('2 cases in a row could not start'))
        self.assertEqual(n.played, [])
        n.sent.clear()
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_f03_block_walk', {})
        self.assertEqual((rec['verdict'], n.sent), ('SKIP', []))
        # a confirmed fists echo starts the count again
        n = self.case_night()
        n.replies['pg_fists'] = [None, '[night] FISTS ok=true', None]
        with self.assertRaises(night.ScenarioTimeout):
            n.playground_case(Pad(), Guard(), {}, 'pg_f01_punch_at_camera', {})
        n.playground_case(Pad(), Guard(), {}, 'pg_f02_block_orbit', {})
        with self.assertRaises(night.ScenarioTimeout):
            n.playground_case(Pad(), Guard(), {}, 'pg_f03_block_walk', {})
        self.assertIsNone(n.pg_unusable)

    def test_an_option_at_another_value_skips_each_case(self):
        n = self.case_night(dict(pgc.EXPECTED, **{'bodyturn.shooterMode': True}))
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_t07_drop_run', {})
        self.assertEqual(rec['verdict'], 'SKIP')
        self.assertTrue(rec['skip_reason'].startswith(night.PG_CONFIG_SKIP + ': bodyturn.shooterMode=True'))
        self.assertEqual(rec['config_mismatch'], {'bodyturn.shooterMode': {'expected': False, 'read': True}})
        self.assertEqual(n.played, [])
        self.assertIsNone(n.pg_unusable)
        self.assertEqual(gn.macro_failures([dict(rec, name='pg_t07_drop_run', run=1)]), [])     # not a mod FAIL
        n.sent.clear()
        self.assertEqual(n.playground_case(Pad(), Guard(), {}, 'pg_t01_chain_run', {})['verdict'], 'SKIP')
        self.assertEqual(n.sent, [])                                                # read once per cycle
        # --playground-options-warn: a WARNING line, the case is played and judged
        n = self.case_night(dict(pgc.EXPECTED, **{'bodyturn.shooterMode': True}))
        n.args.playground_options_warn = True
        n.pg_empty_hands = lambda pad, guard, name: None
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_t07_drop_run', {})
        self.assertEqual((rec['verdict'], n.played), ('FAIL', ['pg_t07_drop_run']))
        self.assertIn('bodyturn.shooterMode', rec['config_mismatch'])

    def test_an_option_the_build_lacks_skips_every_case(self):
        vals = dict(pgc.EXPECTED)
        vals.pop('traversal.finishClip')
        n = self.case_night(vals)
        rec = n.playground_case(Pad(), Guard(), {}, 'pg_t07_drop_run', {})
        self.assertEqual(rec['verdict'], 'SKIP')
        self.assertIn("build lacks ['traversal.finishClip']", rec['skip_reason'])
        self.assertTrue(rec['skip_reason'].startswith(night.PG_UNUSABLE_SKIP))
        n.sent.clear()
        self.assertEqual(n.playground_case(Pad(), Guard(), {}, 'pg_f01_punch_at_camera', {})['verdict'], 'SKIP')
        self.assertEqual((n.sent, n.played), ([], []))
        # no echo at all: not readable, also every case SKIP
        n = self.case_night()
        for k in range(3):
            n.replies[f'pg_expected_get{k}'] = None
        self.assertEqual(n.playground_case(Pad(), Guard(), {}, 'pg_t07_drop_run', {})['verdict'], 'SKIP')
        self.assertIn('not readable', n.pg_unusable)

    def test_two_misses_skip_the_remaining_cases_only(self):
        n = self.make()
        n.pg_misses = 0
        with self.assertRaises(night.ScenarioTimeout):
            n.pg_fail('x')
        self.assertIsNone(n.pg_unusable)
        with self.assertRaises(night.ScenarioTimeout):          # not a CycleError: the rest of the set runs on
            n.pg_fail('y')
        self.assertIn('(last: y)', n.pg_unusable)
        rec = n.playground_case(None, Guard(), {}, 'pg_t01_chain_run', {})
        self.assertEqual(rec['verdict'], 'SKIP')
        self.assertTrue(rec['skip_reason'].startswith(night.PG_UNUSABLE_SKIP + ': 2 cases in a row'))
        self.assertEqual(n.sent, [])

    def test_a_failed_case_counts_in_the_summary(self):
        recs = [{'name': 'pg_t02_hurdle_walk', 'run': 1, 'verdict': 'FAIL', 'fails': ['missing 0/1: x']},
                {'name': 'pg_t07_drop_run', 'run': 1, 'verdict': 'PASS', 'fails': []},
                {'name': 'pg_f01_punch_at_camera', 'run': 1, 'verdict': 'SKIP'}]
        fails = gn.macro_failures(recs)
        self.assertEqual([f['scenario'] for f in fails], ['pg_t02_hurdle_walk#1'])
        self.assertEqual(gn.overall_with_macros('PASS', fails, gn.macro_invalid(recs)), 'FAIL')

    def test_diag_scoped_to_the_playground_cases(self):
        def fin(*argv):
            return night.finalize_args(night.build_parser().parse_args(list(argv)))
        args = fin('--set', 'playground_traversal')
        self.assertEqual((args.diag, args.diag_auto), ('keep', True))                 # the session logging is untouched
        args = fin('--set', 'playground', '--diag', 'keep')
        self.assertEqual((args.diag, args.diag_auto), ('keep', False))
        self.assertFalse(fin('--set', 'loco').diag_auto)
        args = fin('--set', 'full', '--body', 'both')
        # a mixed set: the walking scenarios are scored from the trace lines, so 'until' for the whole session
        self.assertEqual((args.diag, args.diag_auto, night.pg_diag_problem(args)), ('until', False, None))
        # an explicit --diag other than until: refused only when a body of the run is on the playground site
        self.assertIn('--diag off', night.pg_diag_problem(fin('--set', 'full', '--body', 'female', '--diag', 'off')))
        self.assertIn('--diag off', night.pg_diag_problem(fin('--set', 'full', '--body', 'both', '--diag', 'off')))
        self.assertIsNone(night.pg_diag_problem(fin('--set', 'full', '--body', 'male', '--diag', 'off')))
        self.assertIsNone(night.pg_diag_problem(fin('--set', 'full', '--body', 'female', '--diag', 'until')))
        self.assertIsNone(night.pg_diag_problem(fin('--set', 'loco', '--body', 'female', '--diag', 'off')))

    def test_diag_on_and_off_around_a_block(self):
        n = self.case_night()
        n.args.diag_auto = True
        n.replies['pg_diag_get'] = ('[night] SETGET ok=true ' + ';'.join(
            [f'{gs.DIAG_KEY}=string:off'] + [f'{k}=boolean:false' for k in gs.DIAG_DEPS]))
        n.replies['pg_diag_set'] = '[night] SETSET ok=true all'
        n.replies['pg_diag_restore'] = '[night] SETSET ok=true all'
        n.pg_diag_on(Pad(), Guard())
        n.pg_diag_on(Pad(), Guard())                       # the next case of the block: nothing sent again
        self.assertEqual([lab for lab, _ in n.sent], ['pg_diag_get', 'pg_diag_set'])
        self.assertIn("'until'", n.sent[1][1])
        self.assertEqual([e['key'] for e in n.settings.open_entries()], [gs.DIAG_KEY])
        n.pg_diag_off(Pad(), Guard())
        self.assertEqual(n.sent[-1][0], 'pg_diag_restore')
        self.assertIn("'off'", n.sent[-1][1])
        self.assertEqual(n.settings.open_entries(), [])
        self.assertEqual(n.cycle['playground_diag'][0]['off'], 'restored')
        n.sent.clear()
        n.pg_diag_off(Pad(), Guard())                       # nothing open: nothing sent
        self.assertEqual(n.sent, [])
        # a lost restore echo leaves the entry for the ledger restore before ExitGame
        n.replies['pg_diag_restore'] = None
        n.pg_diag_on(Pad(), Guard())
        n.pg_diag_off(Pad(), Guard())
        self.assertEqual([e['key'] for e in n.settings.open_entries()], [gs.DIAG_KEY])
        # a switch that cannot be read first: the playground cases of the cycle are SKIP
        n = self.case_night()
        n.args.diag_auto = True
        n.pg_diag_on(Pad(), Guard())
        self.assertIn('diagnostic logs could not be switched on', n.pg_unusable)
        # --diag given, or the legacy site: nothing is sent
        m = self.make('male')
        m.args.diag_auto = True
        m.pg_diag_on(Pad(), Guard())
        self.assertEqual(m.sent, [])

    def test_session_settings_conflict_with_the_expected_options(self):
        def fin(*argv):
            return night.finalize_args(night.build_parser().parse_args(list(argv)))
        self.assertEqual(night.pg_session_conflicts(fin('--set', 'full')), {})
        self.assertEqual(night.pg_session_conflicts(fin('--set', 'full', '--settings', 'shipped')), {})
        self.assertEqual(night.pg_session_conflicts(fin('--set', 'full', '--shooter-mode', 'on')),
                         {'bodyturn.shooterMode': (True, False)})
        self.assertEqual(night.pg_session_conflicts(fin('--set', 'full', '--option', 'bodyturn.shooterMode=on')),
                         {'bodyturn.shooterMode': (True, False)})

    def test_a_malformed_option_is_refused_before_the_launch(self):
        def fin(*argv):
            return night.finalize_args(night.build_parser().parse_args(list(argv)))
        self.assertTrue(any('--option' in e for e in night.validate_args(fin('--option', 'mm.idleBreaks'))))
        self.assertFalse(any('--option' in e for e in night.validate_args(fin('--option', 'mm.idleBreaks=neutral'))))
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(night.dry_run(fin('--set', 'full', '--option', 'mm.idleBreaks')), 1)
        self.assertIn("--option 'mm.idleBreaks': KEY=VALUE expected", out.getvalue())


if __name__ == '__main__':
    unittest.main()
