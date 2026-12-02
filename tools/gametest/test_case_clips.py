"""Offline tests: case_clips.py (1x clips of the playground cases of a night run) - temp folders only, ffmpeg not run."""
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import case_clips as cc  # noqa: E402


def line(t: str, body: str) -> str:
    return f'[2026-12-02 {t}] [info    ] [1] [UTPP] {body}\n'


class CaseClips(unittest.TestCase):
    def run_dir(self) -> str:
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        run = os.path.join(d, '20261202-120000')
        os.makedirs(os.path.join(run, 'logs'))
        video = os.path.join(run, 'rec.mp4')
        open(video, 'wb').close()
        with open(os.path.join(run, 'summary.json'), 'w', encoding='utf-8') as f:
            json.dump({'recording': {'path': video}, 'clock': {'video_start': '2026-12-02 12:00:00.000000',
                                                                'duration_s': 120.0, 'clock_offset_s': 0.5}}, f)
        with open(os.path.join(run, 'cycle.json'), 'w', encoding='utf-8') as f:
            json.dump({'scenarios': [{'name': 'pg_v06_wide_block_sprint_fists', 'verdict': 'FAIL'},
                                     {'name': 'pg_v09_guard_first_strike', 'verdict': 'PASS'}]}, f)
        # rotated part (older) and the current part
        with open(os.path.join(run, 'logs', 'utpp-2026-12-02-11-59-50.1.log'), 'w', encoding='utf-8') as f:
            f.write(line('12:00:10.500', '[night] PGRUN case=pg_v06_wide_block_sprint_fists')
                    + line('12:00:13.000', 'UTPP trav: action=8 h=1.00 ext=2.09 depth=2.00 decision=Mantle')
                    + line('12:00:13.800', 'UTPP MMGATE gate=0x0 (was 0x110) psm=0x0 detail=-1')
                    + line('12:00:14.200', 'UTPP trav: action=8 h=1.90 decision=Mantle')
                    + line('12:00:15.500', 'UTPP MMGATE gate=0x0 (was 0x110) psm=0x0 detail=-1'))
        with open(os.path.join(run, 'logs', 'utpp-2026-12-02-11-59-50.log'), 'w', encoding='utf-8') as f:
            f.write(line('12:00:20.500', '[night] PGRUN case=pg_v09_guard_first_strike')
                    + line('12:00:21.000', 'UTPP MMGUARD on why=on')
                    + line('12:00:25.000', 'UTPP MMMASK on reasons=0x1 (was 0x0)')
                    + line('12:00:40.000', '[night] PGRUN case=loco_not_a_case')
                    + line('12:00:41.000', '[night] PGRUN case=pg_t07_drop_run')
                    + line('12:00:42.000', 'x'))
        with open(os.path.join(run, 'logs', 'utpp-feed-2026-12-02-11-59-50.txt'), 'w') as f:
            f.write('not a log')
        return run

    def test_log_parts_oldest_first(self):
        run = self.run_dir()
        self.assertEqual([os.path.basename(p) for p in cc.log_parts(run)],
                         ['utpp-2026-12-02-11-59-50.1.log', 'utpp-2026-12-02-11-59-50.log'])

    def test_plan(self):
        run = self.run_dir()
        video, items, why = cc.plan(run)
        self.assertEqual((video, why), (os.path.join(run, 'rec.mp4'), ''))
        self.assertEqual([it['name'] for it in items], ['pg_v06_wide_block_sprint_fists', 'pg_v09_guard_first_strike',
                                                        'pg_t07_drop_run'])
        v06, v09, t07 = items
        # first traversal at 12:00:13.0 = 13.0 s - 0.5 s clock offset = video 12.5 s, 2.5 s before it; the last hand-back (of the
        # second traversal) at video 15.0 s, 3.5 s after it
        self.assertEqual((v06['start'], v06['end'], v06['key_why']), (10.0, 18.5, 'traversal'))
        self.assertIn('Sprint at the deep block', v06['caption'])
        self.assertTrue(v06['caption'].endswith(' - failed'))
        # the strike: never before the mark (20.0 s), cut at the next mark (39.5 s)
        self.assertEqual((v09['start'], v09['end'], v09['key_why']), (22.0, 28.0, 'strike'))
        self.assertTrue(v09['caption'].endswith(' - passed'))
        # no key line: mark + 3 s; the clip ends with the log
        self.assertEqual((t07['start'], t07['end'], t07['key_why']), (41.0, 41.5, 'mark'))
        self.assertEqual(cc.plan(run, name_filter='v09')[1][0]['name'], 'pg_v09_guard_first_strike')

    def test_local_captions(self):
        """A local captions file replaces a case's caption and the verdict words; what it lacks keeps the default."""
        run = self.run_dir()
        cap = os.path.join(run, 'captions.json')
        with open(cap, 'w', encoding='utf-8') as f:
            json.dump({'cases': {'pg_v09_guard_first_strike': 'First strike in guard é'}, 'verdicts': {'PASS': 'ok'}},
                      f, ensure_ascii=False)
        self.assertEqual(cc.load_captions(os.path.join(run, 'none.json')), {})
        items = cc.plan(run, captions=cc.load_captions(cap))[1]
        self.assertEqual(items[1]['caption'], 'First strike in guard é - ok')         # non-ASCII kept
        self.assertTrue(items[0]['caption'].startswith('Sprint at the deep block'))
        self.assertTrue(items[0]['caption'].endswith(' - failed'))

    def test_cut_command_and_make_clips(self):
        run = self.run_dir()
        video, items, _ = cc.plan(run)
        out = os.path.join(run, 'clips')
        seen = []

        def runner(cmd, check):
            seen.append(cmd)
            cap = cmd[cmd.index('-vf') + 1]
            self.assertIn('crop=iw*0.6:ih*0.6:', cap)
            self.assertIn('scale=1280:-2', cap)
            self.assertIn('textfile=', cap)
            self.assertIn('-n', cmd)                                      # never replaces an existing file
            self.assertNotIn('-y', cmd)
            path = cmd[cmd.index('-vf') + 1].split("textfile='")[1].split("'")[0].replace('\\:', ':')
            with open(path, encoding='utf-8') as f:
                self.assertTrue(f.read())
            open(cmd[-1], 'wb').close()
        done = cc.make_clips(run, out, items, video, 'ffmpeg', 0.6, (0.5, 0.55), 1280, runner=runner)
        self.assertEqual(len(done), 3)
        self.assertEqual(sorted(os.listdir(out)), ['01_pg_v06_wide_block_sprint_fists.mp4',
                                                   '02_pg_v09_guard_first_strike.mp4', '03_pg_t07_drop_run.mp4'])
        self.assertEqual(seen[0][seen[0].index('-ss') + 1], '10.00')
        self.assertEqual(seen[0][seen[0].index('-t') + 1], '8.50')
        self.assertFalse(os.path.exists(os.path.join(run, 'README.md')))           # not a Media folder: no README row
        # a second cut into the same folder replaces nothing
        seen.clear()
        again = cc.make_clips(run, out, items, video, 'ffmpeg', 0.6, (0.5, 0.55), 1280, runner=runner)
        self.assertEqual((again, seen), ([], []))

    def test_no_recording(self):
        run = self.run_dir()
        os.remove(os.path.join(run, 'rec.mp4'))
        self.assertEqual(cc.plan(run)[1:], ([], 'no usable recording in the run'))

    def test_project_root_is_the_outermost(self):
        root = cc.project_root()
        self.assertTrue(os.path.isdir(os.path.join(root, 'Source')))
        self.assertTrue(os.path.isdir(os.path.join(root, 'Build')))
        self.assertTrue(cc.default_out('X/20261202-191143', 'playground_video').endswith(
            os.path.join('Media', 'mp4', '2026-12-02_playground_video_20261202-191143')))


class ClipWindow(unittest.TestCase):
    """The window of a case clip in an in-game run whose recording started at 21:33:23.279: the car hood slide of
    pg_c_driver_sprint_pistol (mark 21:44:02.534, vehicle check / slide start 21:44:05.515, hand-back 21:44:06.400, next mark
    21:44:12.565) is at video second 642.236 and must lie inside the clip, 2.5 s after its start."""
    V0 = cc._t('2026-12-02 21:33:23.279')
    SPAN = {'name': 'pg_c_driver_sprint_pistol', 'mark': cc._t('2026-12-02 21:44:02.534'),
            'key': cc._t('2026-12-02 21:44:05.515'), 'key_why': 'traversal', 'last': cc._t('2026-12-02 21:44:06.400'),
            'end': cc._t('2026-12-02 21:44:12.565')}

    def test_event_inside_the_window(self):
        a, b = cc.clip_window(self.SPAN, self.V0, 0.0, 2.5, 3.5, 682.43)
        event = (self.SPAN['key'] - self.V0).total_seconds()
        self.assertAlmostEqual(event, 642.236, places=3)
        self.assertAlmostEqual(a, 639.736, places=3)
        self.assertAlmostEqual(b, 646.621, places=3)
        self.assertTrue(a <= event <= b)
        self.assertGreaterEqual(a, (self.SPAN['mark'] - self.V0).total_seconds())     # never before the mark
        # a clock offset moves the whole window (log time - offset = video time)
        a2, b2 = cc.clip_window(self.SPAN, self.V0, 0.25, 2.5, 3.5, 682.43)
        self.assertAlmostEqual((a - a2, b - b2), (0.25, 0.25))

    def test_failure_clip_of_a_playground_case_uses_the_case_window(self):
        """A failing playground case used to be cut whole (its teleports, camera alignment and settle first: 17 s with the slide
        at 10 s); it gets the case window now."""
        import failure_clips as fc
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        run = os.path.join(d, '20261202-213150')
        os.makedirs(os.path.join(run, 'logs'))
        video = os.path.join(run, 'rec.mp4')
        open(video, 'wb').close()
        with open(os.path.join(run, 'summary.json'), 'w', encoding='utf-8') as f:
            json.dump({'recording': {'path': video},
                       'clock': {'video_start': '2026-12-02 21:33:23.279000', 'duration_s': 682.43, 'clock_offset_s': 0.0},
                       'scenario_verdicts': {'pg_c_driver_sprint_pistol#1': {'verdict': 'FAIL', 'fails': ['missing 0/1: x']},
                                             'loco_walk#1': {'verdict': 'FAIL', 'fails': ['y']}}}, f)
        with open(os.path.join(run, 'cycle.json'), 'w', encoding='utf-8') as f:
            json.dump({'scenarios': [{'name': 'pg_c_driver_sprint_pistol', 'run': 1, 'start': '2026-12-02 21:43:57.373701',
                                      'end': '2026-12-02 21:44:10.508651'},
                                     {'name': 'loco_walk', 'run': 1, 'start': '2026-12-02 21:44:20.000000',
                                      'end': '2026-12-02 21:44:30.000000'}]}, f)
        with open(os.path.join(run, 'logs', 'utpp-2026-12-02-21-32-01.log'), 'w', encoding='utf-8') as f:
            f.write(line('21:44:00.514', '[night] PGTP ok=true case=pg_c_driver_sprint_pistol')
                    + line('21:44:02.534', '[night] PGRUN case=pg_c_driver_sprint_pistol')
                    + line('21:44:05.515', 'UTPP trav check: action=9 h=1.03 v=7.3 kind=1 decision=HoodSlide verdict=1')
                    + line('21:44:05.515', 'UTPP trav: action=9 h=1.03 v=7.3 kind=1 decision=HoodSlide result=Ok(-)')
                    + line('21:44:06.400', 'UTPP MMGATE gate=0x0 (was 0x110) psm=0x0 detail=-1')
                    + line('21:44:12.565', '[night] PGRUN case=pg_c_passenger_walk_pistol'))
        _, items = fc.collect(run, 2.0)
        case = next(it for it in items if it['name'] == 'pg_c_driver_sprint_pistol_r1')
        self.assertAlmostEqual(case['start'], 639.736, places=2)
        self.assertAlmostEqual(case['end'], 646.621, places=2)
        self.assertEqual(case['window'], 'traversal')
        other = next(it for it in items if it['name'] == 'loco_walk_r1')                 # not a playground case: whole + pad
        self.assertAlmostEqual(other['start'], (cc._t('2026-12-02 21:44:20') - self.V0).total_seconds() - 2.0, places=2)


if __name__ == '__main__':
    unittest.main()
