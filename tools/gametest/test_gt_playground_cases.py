"""Offline tests: test-playground cases (gt_playground_cases), the run order of --set full (gt_run_order), the per-scenario
facing of the playground and the summon_teleport car of vehicle_mount_exit (night.py, fake console)."""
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
import gt_settings as gs  # noqa: E402
import night  # noqa: E402
from gt_scenario import load_scenarios  # noqa: E402
import test_gt_playground as tgp  # noqa: E402
from test_gt_playground import Guard  # noqa: E402

SAMPLE = os.path.join(HERE, 'testdata', 'playground_cases_sample.txt')


class Cases(unittest.TestCase):
    def test_sets_and_names(self):
        self.assertEqual(len(pgc.CASE_NAMES), 20)
        self.assertEqual(len(set(pgc.CASE_NAMES)), 20)
        self.assertTrue(all(n.startswith('pg_') for n in pgc.CASE_NAMES))
        self.assertEqual(gn.SETS['playground'], gn.SETS['playground_traversal'] + gn.SETS['playground_fists'])
        self.assertEqual(gn.SETS['playground_fists'], ['pg_f01_punch_at_camera', 'pg_f02_block_orbit', 'pg_f03_block_walk'])
        # the pillar sprint, then the hurdle run away from and toward the camera
        self.assertEqual(gn.SETS['playground_traversal'][-3:],
                         ['pg_p01_pillar_sprint', 'pg_t08_hurdle_jog_fwd', 'pg_t09_hurdle_jog_back'])
        # playground_feedback: its own cases only, fists last; none of them in the other playground sets
        fb = gn.SETS['playground_feedback']
        self.assertEqual(len(fb), 7)
        self.assertTrue(all(n.startswith('pg_u') for n in fb))
        self.assertEqual(fb[-1], 'pg_u06_run_strike')
        self.assertFalse(set(fb) & set(gn.SETS['playground']))
        self.assertEqual(sorted(fb + gn.SETS['playground']), sorted(pgc.CASE_NAMES))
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

    def test_absent_line_fails(self):
        text = self.parts['pg_t07_drop_run'] + '\n[2026-11-25 18:11:57.000] [info    ] [1] [UTPP] UTPP trav tail: start x'
        self.assertEqual(pgc.judge('pg_t07_drop_run', text)['verdict'], 'FAIL')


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
        self.assertEqual([n for n in pgc.CASE_NAMES if n not in full and n not in pgc.FEEDBACK_NAMES], [])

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
        n.played = []
        n.play = lambda pad, guard, name, plan, sc=None: n.played.append(name)
        n.replies.update({'pg_fists': '[night] FISTS ok=true', 'pg_fists_off': '[night] FISTS_OFF ok=true',
                          'pg_mark': '[night] PGMARK ok=true'})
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


if __name__ == '__main__':
    unittest.main()
