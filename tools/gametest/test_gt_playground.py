"""Playground site of the in-game harness: gt_playground geometry (yaw maths, route check, heading choice, sites file, a missing
layout) and the night.py parts that use it (site choice, facing teleport, car lane, route check, weapon step, dry-run lines)."""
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
import gt_playground as gp  # noqa: E402
import gt_session  # noqa: E402
import night  # noqa: E402
from utpp_paths import project_root  # noqa: E402

ANCHOR = (100.0, 200.0, 50.0)


def box(name, c, h, **kw):
    return dict({'name': name, 'center': list(c), 'half': list(h)}, **kw)


def layout_data(extra=()):
    """A 40 x 40 m floor (anchor at its centre) with a wall 10 m north of the anchor across x -5..5."""
    return {'boxes': [box('floor', (0, 0, -0.5), (20, 20, 0.5)), box('ceiling', (0, 0, 10.5), (20, 20, 0.5)),
                      box('wall', (0, 10, 1.0), (5, 0.2, 1.0))] + list(extra)}


def make_site(tmp, layout_rel='layout.json'):
    return {'save': 'ManualSave-116', 'anchor': list(ANCHOR), 'layout': layout_rel, 'home': [100.0, 200.0, 50.0],
            'car': {'at': [110.0, 190.0, 50.0], 'yaw': 90.0}, 'weapon': {'family': 'handgun', 'record': 'Items.Preset_Kenshin_Default'}}


class YawMaths(unittest.TestCase):
    def test_camera_yaw_from_the_forward_vector(self):
        self.assertAlmostEqual(gp.yaw_of_forward(0.0, 1.0), 0.0)
        self.assertAlmostEqual(gp.yaw_of_forward(-1.0, 0.0), 90.0)     # counter-clockwise: yaw 90 looks along -X
        self.assertAlmostEqual(gp.yaw_of_forward(1.0, 0.0), -90.0)
        for yaw in (-170.0, -45.0, 0.0, 30.0, 135.0):
            self.assertAlmostEqual(gp.yaw_of_forward(*gp.forward_of_yaw(yaw)), yaw, places=6)

    def test_yaw_gap_wraps(self):
        self.assertAlmostEqual(gp.yaw_gap(179.0, -179.0), 2.0)
        self.assertAlmostEqual(gp.yaw_gap(178.7, 0.0), 178.7)
        self.assertAlmostEqual(gp.yaw_gap(-10.0, 10.0), 20.0)

    def test_camera_frame_to_world(self):
        # camera at yaw 90 (looking along -X): forward 10 m -> -X, right 2 m -> +Y (camera right = (f.y, -f.x))
        (x, y), = gp.to_world([(2.0, 10.0)], (0.0, 0.0), 90.0)
        self.assertAlmostEqual(x, -10.0)
        self.assertAlmostEqual(y, 2.0)
        # the same convention as gt_night.approach_stick: a target ahead and to the right gives a stick to the right
        sx, sy, _ = gn.approach_stick((0.0, 0.0), gp.forward_of_yaw(90.0), (x, y), mag=1.0)
        self.assertGreater(sx, 0.0)
        self.assertGreater(sy, 0.0)

    def test_resample_spacing_and_end(self):
        pts = gp.resample([(0.0, 1.0), (0.0, 2.0)])
        self.assertEqual(pts[0], (0.0, 0.0))
        self.assertAlmostEqual(pts[-1][1], 2.0)
        self.assertTrue(all(math.dist(a, b) <= gp.ROUTE_STEP_M + 1e-9 for a, b in zip(pts, pts[1:])))

    def test_heading_offsets_closest_first(self):
        self.assertEqual(gp.heading_offsets(), [0.0, 45.0, -45.0, 90.0, -90.0, 135.0, -135.0, 180.0])


class LayoutGeometry(unittest.TestCase):
    def setUp(self):
        self.lay = gp.Layout(layout_data(), ANCHOR)

    def test_floor_and_ceiling_are_no_obstacles_the_wall_is(self):
        self.assertEqual([b.name for b in self.lay.solid], ['wall'])
        self.assertIsNone(self.lay.blocker(100.0, 200.0))
        self.assertEqual(self.lay.blocker(100.0, 210.0), 'wall')
        self.assertEqual(self.lay.blocker(100.0, 209.5), 'wall')             # within the capsule radius of the face
        self.assertIsNone(self.lay.blocker(100.0, 209.0))
        self.assertEqual(self.lay.blocker(119.9, 200.0), 'off the floor')

    def test_band_limits(self):
        low = box('curb', (0, -5, 0.05), (2, 0.5, 0.05))                     # 10 cm high: below the band
        high = box('beam', (0, -8, 2.5), (2, 0.5, 0.2))                       # 2.3-2.7 m: above the head
        lay = gp.Layout(layout_data([low, high]), ANCHOR)
        self.assertNotIn('curb', [b.name for b in lay.solid])
        self.assertNotIn('beam', [b.name for b in lay.solid])

    def test_tilted_plate_blocks_only_where_it_is_in_the_band(self):
        a = math.radians(20.0) / 2                                           # 20 deg about +X, rising towards +Y
        ramp = box('ramp', (0, -10, 2.0), (2, 6, 0.1), quat=[math.sin(a), 0.0, 0.0, math.cos(a)])
        lay = gp.Layout(layout_data([ramp]), ANCHOR)
        self.assertEqual(lay.blocker(100.0, 200.0 - 15.0), 'ramp')         # low end: the plate is at knee height
        self.assertIsNone(lay.blocker(100.0, 200.0 - 5.5))                   # high end: above 1.9 m, V walks under it

    def test_route_block_reports_the_first_blocked_point(self):
        route = gp.to_world(gp.resample([(0.0, 15.0)]), (100.0, 200.0), 0.0)
        blk = self.lay.route_block(route)
        self.assertEqual(blk['by'], 'wall')
        self.assertAlmostEqual(blk['along_m'], 9.4, delta=0.3)
        self.assertIsNone(self.lay.route_block(gp.to_world(gp.resample([(0.0, 15.0)]), (100.0, 200.0), 180.0)))

    def test_free_run(self):
        self.assertAlmostEqual(self.lay.free_run(100.0, 200.0, 0.0), 9.5, delta=0.5)
        self.assertAlmostEqual(self.lay.free_run(100.0, 200.0, 90.0), 19.5, delta=0.5)


class HeadingChoice(unittest.TestCase):
    def setUp(self):
        self.lay = gp.Layout(layout_data(), ANCHOR)
        self.home = (100.0, 200.0, 50.0)

    def test_the_current_camera_is_kept_when_the_route_fits(self):
        ch = gp.choose_heading(self.lay, self.home, [(0.0, 8.0)], 0.0, tol=10.0)
        self.assertEqual((ch['heading'], ch['offset'], ch['rejected']), (0.0, 0.0, []))

    def test_a_blocked_route_turns_to_the_closest_free_heading(self):
        ch = gp.choose_heading(self.lay, self.home, [(0.0, 15.0)], 0.0, tol=10.0)
        self.assertEqual(ch['offset'], 45.0)                               # +45 (yaw 45, north-west) passes west of the wall
        self.assertEqual(ch['heading'], 45.0)
        self.assertEqual(ch['rejected'][0]['by'], 'wall')

    def test_the_tolerance_rejects_a_route_that_only_just_misses(self):
        # straight north-west from 5 m west of the wall end: free at yaw 0 for a long way, not when turned 20 deg right
        lay = gp.Layout(layout_data([box('post', (-3.0, 10.0, 1.0), (0.3, 0.3, 1.0))]), ANCHOR)
        home = (100.0 - 6.0, 200.0, 50.0)
        self.assertIsNone(gp.route_fits(lay, home, gp.resample([(0.0, 15.0)]), 0.0, 0.0))
        self.assertIsNotNone(gp.route_fits(lay, home, gp.resample([(0.0, 15.0)]), 0.0, 20.0))

    def test_no_heading_fits(self):
        ch = gp.choose_heading(self.lay, self.home, [(0.0, 60.0)], 0.0, tol=0.0)
        self.assertIsNone(ch['heading'])
        self.assertEqual(len(ch['rejected']), 8)

    def test_route_points_come_from_the_route_estimate(self):
        sc = night.load_scenarios(os.path.join(HERE, 'scenarios.json'))['sprint_start_stop']
        pts: list = []
        est = gn.route_estimate(sc, points=pts)
        self.assertEqual(est, gn.route_estimate(sc))                        # the polyline does not change the estimate
        self.assertAlmostEqual(math.dist((0.0, 0.0), pts[-1]), est['net_m'], delta=0.05)


class SitesFile(unittest.TestCase):
    def test_the_shipped_file_is_valid_and_points_at_the_playground_save(self):
        sites = gp.load_sites()
        self.assertEqual(sites['playground']['save'], gt_session.BODY_SAVES['male'])
        for body in ('female', 'male'):
            self.assertEqual(gp.resolve_site('auto', body, sites, gt_session.BODY_SAVES), 'playground', body)
        self.assertFalse(os.path.isabs(sites['playground']['layout']))

    def test_validation(self):
        good = make_site(None)
        gp.validate_site('playground', good)
        for key, bad in (('home', [1, 2]), ('anchor', None), ('layout', 'C:/abs/layout.json' if os.name == 'nt' else '/abs/l.json'),
                         ('car', {'at': [1, 2, 3]}), ('weapon', {'family': 'handgun'}), ('save', '')):
            with self.subTest(key=key), self.assertRaises(gp.SiteError):
                gp.validate_site('playground', dict(good, **{key: bad}))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, 's.json')
            with open(p, 'w', encoding='utf-8') as f:
                json.dump({'sites': {}}, f)
            with self.assertRaises(gp.SiteError):
                gp.load_sites(p)

    def test_site_choice(self):
        sites = {'playground': make_site(None)}
        saves = gt_session.BODY_SAVES
        self.assertEqual(gp.resolve_site('auto', 'female', sites, saves), 'playground')
        self.assertEqual(gp.resolve_site('auto', 'male', sites, saves), 'legacy')
        self.assertEqual(gp.resolve_site('auto', None, sites, saves), 'legacy')      # --body keep: unknown save
        self.assertEqual(gp.resolve_site('auto', 'female', None, saves), 'legacy')
        self.assertEqual(gp.resolve_site('playground', None, sites, saves), 'playground')
        self.assertEqual(gp.resolve_site('playground', 'male', sites, saves), 'legacy')      # not the playground save
        self.assertEqual(gp.resolve_site('legacy', 'female', sites, saves), 'legacy')

    def test_a_missing_layout_is_reported_not_raised(self):
        with tempfile.TemporaryDirectory() as d:
            lay, why = gp.load_layout(make_site(None, 'nowhere/layout.json'), d)
            self.assertIsNone(lay)
            self.assertIn('layout file missing', why)
            p = os.path.join(d, 'bad.json')
            with open(p, 'w', encoding='utf-8') as f:
                f.write('{"boxes": []}')
            lay, why = gp.load_layout(make_site(None, 'bad.json'), d)
            self.assertIsNone(lay)
            self.assertIn('unreadable', why)


REAL = gp.load_sites()['playground']
REAL_LAYOUT, _ = gp.load_layout(REAL, project_root())


@unittest.skipIf(REAL_LAYOUT is None, 'playground layout file not present')
class RealLayout(unittest.TestCase):
    """Free runs with a 0.4 m capsule measured independently on the same layout (+-1 m): they pin the yaw convention and the
    box maths (tilted plates, a head-height bar)."""

    def test_free_runs(self):
        for (x, y, yaw), want in {(1542.8, 2182.3, 0.0): 59.0, (1542.8, 2182.3, -90.0): 72.0, (1542.8, 2182.3, -45.0): 83.5,
                                  (1542.8, 2182.3, 180.0): 37.5, (1600.0, 2176.0, 90.0): 77.0}.items():
            with self.subTest(x=x, y=y, yaw=yaw):
                self.assertAlmostEqual(REAL_LAYOUT.free_run(x, y, yaw), want, delta=1.0)

    def test_site_points_are_free(self):
        self.assertIsNone(REAL_LAYOUT.blocker(*REAL['home'][:2], 3.0))
        self.assertGreater(REAL_LAYOUT.free_run(*REAL['car']['at'][:2], REAL['car']['yaw'], radius=3.0), 60.0)
        # the scripted car stands 3 m right / 2 m ahead of V, along V's facing: its own lane is free for the drive too
        f = gp.forward_of_yaw(REAL['car']['yaw'])
        r = (f[1], -f[0])
        cx, cy = REAL['car']['at'][0] + r[0] * 3 + f[0] * 2, REAL['car']['at'][1] + r[1] * 3 + f[1] * 2
        self.assertGreater(REAL_LAYOUT.free_run(cx, cy, REAL['car']['yaw'], radius=1.5), 40.0)

    def test_every_walking_part_of_all_and_states_has_a_heading(self):
        scen = night.load_scenarios(os.path.join(HERE, 'scenarios.json'))
        for n, part in night.walking_parts(gn.resolve_sets('all') + gn.resolve_sets('states'), scen):
            pts: list = []
            gn.route_estimate(scen[part], points=pts)
            with self.subTest(part=part):
                self.assertIsNotNone(gp.choose_heading(REAL_LAYOUT, REAL['home'], pts, 0.0, tol=20.0)['heading'])


class Guard:
    def __init__(self):
        self.waited = 0.0

    def wait(self, s):
        self.waited += s


def pos(x, y, cf=(0.0, 1.0), weapon=False, mounted=False):
    return {'p': (x, y, 50.0), 'cf': cf, 'v': None, 'vr': None, 'src': None, 'weapon': weapon, 'mounted': mounted}


class NightSite(unittest.TestCase):
    def setUp(self):
        # both shipped body saves stand on the playground; these tests use a male save without it for the legacy paths
        patch = mock.patch.dict(gt_session.BODY_SAVES, {'male': 'ManualSave-106'})
        patch.start()
        self.addCleanup(patch.stop)

    def make(self, body='female', site='auto', layout=True):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp, ignore_errors=True)
        args = night.build_parser().parse_args(['--out-root', 'unused', '--log-dir', tmp, '--site', site])
        n = night.Night(args, runner=lambda c, **k: None)
        n.settings.pending_path = None
        n.cycle = {'name': 't', 'steps': [], 'scenarios': []}
        n.lines = []
        n.log = n.lines.append
        n.scenario_deadline = None
        n.auto_pos = True
        n.body = n.body_arg = body
        n.sent = []
        n.answers = []
        n.poll_pos = lambda guard, pad=None, timeout=None, newer_than=None: n.answers.pop(0) if n.answers else None
        n.replies = {}

        def console_verified(pad, guard, cmd, echo, label, timeout=3.0):
            n.sent.append((label, cmd))
            r = n.replies.get(label.split('/')[-1], '[night] HOME ok=true nil')
            return r.pop(0) if isinstance(r, list) else r
        n.console_verified = console_verified
        n.resolve_site()
        if n.on_playground():
            n.site['layout'] = gp.Layout(layout_data(), ANCHOR) if layout else None
            n.site['cfg'] = make_site(None)
            n.home = (100.0, 200.0, 50.0)
        return n

    def test_site_per_body(self):
        self.assertTrue(self.make('female').on_playground())
        self.assertFalse(self.make('male').on_playground())
        self.assertFalse(self.make(None).on_playground())
        self.assertTrue(self.make(None, site='playground').on_playground())
        self.assertFalse(self.make('female', site='legacy').on_playground())
        n = self.make('male')
        self.assertEqual(n.cycle['site']['name'], 'legacy')
        self.assertTrue(any('[site] legacy' in ln for ln in n.lines))

    def test_facing_teleport_uses_the_camera_yaw_and_checks_the_gap(self):
        n = self.make()
        n.replies['face'] = '[night] FACE ok=true yaw=88.0'
        n.answers = [pos(130.0, 230.0, cf=(-1.0, 0.0)), pos(100.0, 200.0, cf=(-1.0, 0.0))]   # camera yaw 90
        self.assertTrue(n.keep_near_home(None, Guard(), {}, 'before x'))
        self.assertEqual(n.sent[0][1], gn.home_cmd((100.0, 200.0, 50.0), 90.0))
        self.assertIn('EulerAngles.new(0,0,90.0)', n.sent[0][1])
        self.assertEqual(n.sent[1][1], gn.face_read_cmd())
        info = n.cycle['site_facing'][0]
        self.assertEqual((info['yaw_applied'], info['gap_deg'], info['dist_m']), (True, 2.0, 0.0))

    def test_v_facing_away_from_the_camera_is_a_warning(self):
        n = self.make()
        n.replies['face'] = '[night] FACE ok=true yaw=179.0'
        n.answers = [pos(100.0, 200.0), pos(100.0, 200.0)]                                    # camera yaw 0
        n.keep_near_home(None, Guard(), {}, 'before x')
        self.assertFalse(n.cycle['site_facing'][0]['yaw_applied'])
        self.assertTrue(any('WARNING: V does not face the camera' in ln for ln in n.lines))

    def test_legacy_keeps_the_radius_rule_and_the_old_command(self):
        n = self.make('male')
        n.home = (100.0, 200.0, 50.0)
        n.answers = [pos(110.0, 200.0)]
        self.assertFalse(n.keep_near_home(None, Guard(), {}, 'before x'))        # 10 m < 30 m
        self.assertEqual(n.sent, [])
        self.assertIn('p:GetWorldYaw()', gn.home_cmd((1, 2, 3)))

    def test_vehicle_spawn_modes(self):
        self.assertEqual(self.make().vehicle_spawn_modes(), ['codeware'])
        self.assertEqual(self.make('male').vehicle_spawn_modes()[-1], 'codeware')
        self.assertNotEqual(self.make('male').vehicle_spawn_modes(), ['codeware'])

    def test_route_clear_by_layout_skips_the_look_ahead(self):
        n = self.make()
        n.scenarios = {'short_north': night.parse_scenario('short_north', {'steps': [
            {'name': 'go', 'duration': 2.0, 'interp': 'step', 'ls': [[0, 0, 1], [2.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        n.replies['face'] = '[night] FACE ok=true yaw=0.0'
        n.answers = [pos(103.0, 200.0)] + [pos(100.0, 200.0)] * 2
        n.look_ahead = lambda *a, **k: self.fail('look-ahead walked')
        out = n.clear_path(None, Guard(), {'runs': []}, 'short_north')
        self.assertEqual(out['result'], 'clear')
        self.assertEqual(out['layout']['offset'], 0.0)
        self.assertTrue(any('route clear by layout' in ln for ln in n.lines))
        self.assertEqual(sum(1 for lab, _ in n.sent if lab == 'home'), 1)      # V was 3 m away: put back once

    def test_a_fresh_facing_is_not_repeated(self):
        n = self.make()
        n.scenarios = {'short_north': night.parse_scenario('short_north', {'steps': [
            {'name': 'go', 'duration': 2.0, 'interp': 'step', 'ls': [[0, 0, 1], [2.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        n.replies['face'] = '[night] FACE ok=true yaw=0.0'
        n.answers = [pos(120.0, 200.0)] + [pos(100.0, 200.0)] * 2
        n.keep_near_home(None, Guard(), {}, 'before short_north')
        for here in (pos(100.0, 200.1), pos(100.0, 200.0)):          # also exactly at the start point (distance 0)
            n.answers = [here]
            self.assertEqual(n.clear_path(None, Guard(), {'runs': []}, 'short_north')['result'], 'clear')
        self.assertEqual(sum(1 for lab, _ in n.sent if lab == 'home'), 1)

    def test_face_forward_on_the_playground_teleports_in_place(self):
        n = self.make()
        n.play = lambda *a, **k: self.fail('face push played')
        n.replies['face'] = '[night] FACE ok=true yaw=0.0'
        n.answers = [pos(103.0, 205.0), pos(103.0, 205.0)]
        n.face_forward(None, Guard(), {}, {'stick': (0.0, 0.8)})
        self.assertEqual(n.sent[0][1], gn.home_cmd((103.0, 205.0, 50.0), 0.0))
        m = self.make('male')
        played = []
        m.play = lambda *a, **k: played.append(a[2]) or {}
        m.face_forward(None, Guard(), {}, {'stick': (0.0, 0.8)})
        self.assertEqual((played, m.sent), (['clear_probe'], []))

    def test_blocked_route_turns_the_camera_first(self):
        n = self.make()
        n.args.align_tol = 10.0
        n.scenarios = {'long_north': night.parse_scenario('long_north', {'steps': [
            {'name': 'go', 'duration': 4.5, 'interp': 'step', 'ls': [[0, 0, 1], [4.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        n.replies['face'] = '[night] FACE ok=true yaw=0.0'
        n.answers = [pos(100.0, 200.0)] * 3 + [pos(100.0, 200.0, cf=gp.forward_of_yaw(46.0))] * 3
        turned = []
        n.camera_align = lambda pad, g, plan, known, target, ep, **k: turned.append(target) or \
            pos(100.0, 200.0, cf=gp.forward_of_yaw(46.0))
        out = n.clear_path(None, Guard(), {'runs': []}, 'long_north')
        self.assertEqual(out['result'], 'clear')
        self.assertEqual(out['layout']['heading'], 45.0)
        self.assertEqual(len(turned), 1)
        self.assertLess(turned[0][0], 100.0)                                   # yaw 45 = north-west

    def test_without_a_layout_the_look_ahead_is_used(self):
        n = self.make(layout=False)
        walked = []
        n.scenarios = {'short_north': night.parse_scenario('short_north', {'steps': [
            {'name': 'go', 'duration': 1.0, 'interp': 'step', 'ls': [[0, 0, 1], [1.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        n.play = lambda *a, **k: walked.append(a[2]) or {}
        n.answers = [pos(100.0, 200.0), pos(100.0, 201.0)]
        out = n.clear_path(None, Guard(), {'runs': []}, 'short_north')
        self.assertEqual(walked, ['clear_probe'])
        self.assertNotIn('layout', out)

    def test_weapon_step_once_per_cycle_and_only_on_the_playground(self):
        n = self.make()
        n.replies.update({'pick': '[night] RF_PICK ok=true handgun rec=Items.Preset_Kenshin_Default type=Wea_Handgun n=0 ammo=0 seen=x=Wea_Handgun',
                          'give': '[night] RF_GIVE ok=true handgun rec=Items.Preset_Kenshin_Default given n=0->1 ammo=0->90 scope=none',
                          'hand': '[night] RF_HAND ok=true hash=5 match=1 mag=8/8 total=98',
                          'slot': '[night] RF_SLOT ok=true slot=0 match=0 queued=1',
                          'slot-read': '[night] RF_SLOT ok=true slot=5 match=1 queued=0',
                          'holster': '[night] RF_HOLSTER ok=true nil'})
        n.answers = [pos(100.0, 200.0, weapon=True), pos(100.0, 200.0, weapon=False)]
        info = n.ensure_ranged_weapon(None, Guard())
        self.assertTrue(info['ok'])
        self.assertEqual(info['pick'], {'n': 0, 'ammo': 0})
        self.assertEqual([lab for lab, _ in n.sent], ['site/pick', 'site/give', 'site/hand', 'site/slot', 'site/slot-read',
                                                         'site/holster'])
        self.assertTrue(any('n=0 ammo=0' in ln for ln in n.lines))
        n.ensure_ranged_weapon(None, Guard())
        self.assertTrue(info['in_slot'])
        self.assertEqual(len(n.sent), 6)                                       # once per cycle
        m = self.make('male')
        self.assertIsNone(m.ensure_ranged_weapon(None, Guard()))
        self.assertEqual(m.sent, [])

    def test_the_site_follows_the_asked_body_not_the_log_body(self):
        n = self.make(None)
        n.body = 'female'                                   # door_spot read the body from the log in an earlier cycle
        n.resolve_site()
        self.assertFalse(n.on_playground())
        self.assertIsNone(n.cycle['site']['body'])

    def test_forced_playground_is_refused_for_a_body_with_another_save(self):
        n = self.make('male', site='playground')
        self.assertFalse(n.on_playground())
        self.assertTrue(any('--site playground refused for --body male' in ln for ln in n.lines))

    def test_an_unknown_weapon_family_falls_back_to_legacy(self):
        real = gp.load_sites
        try:
            gp.load_sites = lambda: {'playground': dict(real()['playground'], weapon={'family': 'handgunn', 'record': 'x'})}
            n = self.make()
        finally:
            gp.load_sites = real
        self.assertFalse(n.on_playground())
        self.assertTrue(any("weapon family 'handgunn' unknown" in ln for ln in n.lines))

    def _route_not_at_home(self, n):
        n.scenarios = {'short_north': night.parse_scenario('short_north', {'steps': [
            {'name': 'go', 'duration': 2.0, 'interp': 'step', 'ls': [[0, 0, 1], [2.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        walked = []
        n.look_ahead = lambda *a, **k: walked.append('look_ahead') or True
        out = n.clear_path(None, Guard(), {'runs': []}, 'short_north')
        self.assertFalse(any('route clear by layout' in ln for ln in n.lines))
        self.assertEqual(out['layout']['result'], 'V not at the start point')
        return walked

    def test_a_lost_teleport_falls_back_to_the_look_ahead(self):
        n = self.make()
        n.replies['home'] = '[night] HOME ok=false x'
        n.answers = [pos(130.0, 230.0)] * 3                 # V stays 40 m away, at the end of the previous route
        self.assertEqual(self._route_not_at_home(n), ['look_ahead'])

    def test_a_mounted_v_falls_back_to_the_look_ahead(self):
        n = self.make()
        n.answers = [pos(130.0, 230.0, mounted=True)] * 3
        self.assertEqual(self._route_not_at_home(n), ['look_ahead'])
        self.assertEqual([lab for lab, _ in n.sent], [])

    def test_the_repeat_after_a_block_walks_the_look_ahead_from_home(self):
        n = self.make()
        n.scenarios = {'short_north': night.parse_scenario('short_north', {'steps': [
            {'name': 'go', 'duration': 2.0, 'interp': 'step', 'ls': [[0, 0, 1], [2.0, 0, 0]], 'rs': [[0, 0, 0]]}]})}
        n.replies['face'] = '[night] FACE ok=true yaw=0.0'
        n.answers = [pos(103.0, 200.0)] + [pos(100.0, 200.0)] * 2
        walked = []
        n.look_ahead = lambda *a, **k: walked.append('look_ahead') or True
        n.layout_route = lambda *a, **k: self.fail('layout used for the repeat')
        out = n.clear_path(None, Guard(), {'runs': []}, 'short_north', after_block=True)
        self.assertEqual(walked, ['look_ahead'])
        self.assertTrue(out['after_block'])
        self.assertEqual(sum(1 for lab, _ in n.sent if lab == 'home'), 1)      # put back at the start point first

    def test_reface_after_the_teleport_is_read_from_the_attempt(self):
        ln = '[2026-11-30 10:00:{s:06.3f}] [info] [1] [UTPP] UTPP MMTRACE tick clip={c} f=1 cost=0 |v|=0.00'
        text = '\n'.join([ln.format(s=1.0, c='F_Neutral_Walk_Loop_F'), ln.format(s=1.5, c='F_Walk_Reface_Start_F_L_180'),
                          ln.format(s=9.0, c='F_Walk_Reface_Start_F_R_180')])
        self.assertEqual(gn.first_reface_180(text), 'F_Walk_Reface_Start_F_L_180')
        self.assertIsNone(gn.first_reface_180('\n'.join([ln.format(s=1.0, c='Idle'), ln.format(s=9.0, c='Walk_Reface_Start_F_R_180')])))
        n = self.make()
        n.cycle['site_facing'] = [{'teleported': True}]
        log = os.path.join(n.args.log_dir, 'utpp.log')
        with open(log, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
        n.utpp_log = log
        n.note_reface('walk_x', 0)
        self.assertEqual(n.cycle['site_facing'][-1]['reface_after_teleport'], 'F_Walk_Reface_Start_F_L_180')
        self.assertTrue(any('WARNING - the body still turned round' in ln for ln in n.lines))

    def test_vehicle_exit_uses_summon_teleport_on_the_playground_in_the_dry_run(self):
        args = night.build_parser().parse_args(['--set', 'all', '--body', 'female'])
        text = '\n'.join(night.site_plan_lines(args, night.load_scenarios(os.path.join(HERE, 'scenarios.json')),
                                               gn.resolve_sets('all')))
        self.assertIn('vehicle_mount_exit: spawn mode summon_teleport', text)
        self.assertIn('SKIP (' + night.PLAYGROUND_VEHICLE_SKIP + ')', text)
        self.assertIn('facing per scenario (site default camera)', text)

    def test_dry_run_lines(self):
        args = night.build_parser().parse_args(['--set', 'states', '--body', 'both'])
        lines = night.site_plan_lines(args, night.load_scenarios(os.path.join(HERE, 'scenarios.json')), gn.resolve_sets('states'))
        text = '\n'.join(lines)
        self.assertIn('site (female = ManualSave-116): playground', text)
        self.assertIn('site (male = ManualSave-106): legacy', text)
        if REAL_LAYOUT is not None:
            self.assertIn('slide_sprint: route', text)
            self.assertNotIn('NO heading fits', text)


if __name__ == '__main__':
    unittest.main()
