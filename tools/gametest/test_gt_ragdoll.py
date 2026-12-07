"""Offline tests: the ragdoll set of the night runner (gt_ragdoll): judging of a case from log lines, the status / hit answers, the
macro against a fake console that writes the log lines the mod writes, the set registration, and bt_getup.py run."""
import argparse
import json
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import bt_getup  # noqa: E402
import gt_night as gn  # noqa: E402
import gt_ragdoll as gr  # noqa: E402
import gt_session  # noqa: E402
import night  # noqa: E402
import test_gt_playground as tgp  # noqa: E402

PREFIX = '[2026-12-07 10:00:00.000] [info    ] [1] [UTPP] '
STATUS_OK = ('ragdoll: phase=0 native=0 getupState=0 seq=0 comp=1 enabled=1 impulseScale=1.00 maxSeconds=2.50 getUpPush=1 getUp=1 '
             'eligible=yes')


def episode(seq=3, src='debug', end_why='getup done', getup='utpp', begin=True, getup_begin=True, end=True):
    lines = []
    if begin:
        lines.append('[utpp_ragdoll] episode begin (state=1)')
    lines.append(f'[utpp_ragdoll] start seq={seq} src={src} push=impulse dir=(0.0,-1.0,0.0) speed=12.0 carSpeed=12.0 impulse=0.0')
    if getup_begin:
        lines.append(f'[utpp_ragdoll] getup begin seq={seq} clip=2 pre=(1,2,3)')
    if end:
        lines.append(f'[utpp_ragdoll] end seq={seq} why={end_why} dt=5.10 effectRemoved=1 effectLeft=0 pushed=1 getup={getup}')
    return '\n'.join(PREFIX + ln for ln in lines) + '\n'


def read_log(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def pos_line(x, y):
    return f'{PREFIX}[night] POS p={x:.2f},{y:.2f},50.00 cf=0.0,1.0 v=nil\n'


class Judge(unittest.TestCase):
    def test_pass(self):
        j = gr.judge('front', episode())
        self.assertEqual((j['verdict'], j['fails'], j['seq']), ('PASS', [], 3))

    def test_every_missing_proof_line_fails(self):
        for kw, needle in ((dict(begin=False), 'episode begin'), (dict(getup_begin=False), 'getup begin'),
                           (dict(end=False), 'end seq')):
            with self.subTest(kw):
                j = gr.judge('left', episode(**kw))
                self.assertEqual(j['verdict'], 'FAIL')
                self.assertTrue(any(needle in f for f in j['fails']), j['fails'])

    def test_other_end_reason_and_vanilla_getup_fail(self):
        j = gr.judge('back', episode(end_why='effect gone'))
        self.assertEqual(j['verdict'], 'FAIL')
        self.assertTrue(any("why='effect gone'" in f for f in j['fails']))
        j = gr.judge('back', episode(getup='vanilla'))
        self.assertEqual(j['verdict'], 'FAIL')
        self.assertTrue(any('getup=utpp' in f for f in j['fails']))

    def test_failure_lines_fail_even_with_an_end_line(self):
        for extra in ('[utpp_ragdoll] episode abort', '[utpp_ragdoll] abort seq=3 phase=1 why=knockdown effect missing dt=0.40',
                      '[utpp_ragdoll] hit: no RagdollComponent on V (asset package not loaded): vanilla knockdown',
                      '[utpp_ragdoll] hit ignored: menu'):
            with self.subTest(extra):
                j = gr.judge('right', episode() + PREFIX + extra + '\n')
                self.assertEqual(j['verdict'], 'FAIL')

    def test_end_of_another_episode_does_not_count(self):
        text = episode(seq=2) + episode(seq=3, end=False)
        j = gr.judge('front', text)
        self.assertEqual(j['seq'], 3)
        self.assertEqual(j['verdict'], 'FAIL')

    def test_car_case_wants_the_carhit_source(self):
        self.assertEqual(gr.judge('car_queue', episode(src='carhit'))['verdict'], 'PASS')
        self.assertEqual(gr.judge('car_queue', episode(src='debug'))['verdict'], 'FAIL')
        self.assertEqual(gr.judge('front', episode(src='carhit'))['verdict'], 'FAIL')

    def test_sprint_setup(self):
        self.assertEqual(gr.judge('front_sprint', episode(), {'moved_m': 8.0})['verdict'], 'PASS')
        j = gr.judge('front_sprint', episode(), {'moved_m': 1.0})
        self.assertEqual(j['verdict'], 'INVALID')
        self.assertTrue(any('setup wrong' in f for f in j['fails']))
        self.assertEqual(gr.judge('front_sprint', episode(), {'moved_m': None})['verdict'], 'INVALID')
        self.assertEqual(gr.judge('front_sprint', episode())['verdict'], 'PASS')      # a report from a log does not judge the setup
        # a mod failure stays a failure when the setup is wrong too
        self.assertEqual(gr.judge('front_sprint', episode(end=False), {'moved_m': 1.0})['verdict'], 'FAIL')

    def test_moved_before_hit_reads_the_run_up_only(self):
        text = pos_line(0, 0) + pos_line(0, 4) + pos_line(0, 9) + f'{PREFIX}[night] RGRUN case=x\n' + pos_line(0, 30) + episode()
        self.assertEqual(gr.moved_before_hit(text), 9.0)
        self.assertIsNone(gr.moved_before_hit(pos_line(0, 0) + episode()))
        self.assertIsNone(gr.moved_before_hit(episode()))

    def test_sprint_input_is_refreshed_inside_the_pad_watchdog(self):
        # the pad daemon releases a report not refreshed for 0.3 s: one frame per stage left V walking in bursts of 0.3 s (0.6 m run-up)
        pad, guard = FakePad(), FakeGuard()
        gr.sprint_up(None, pad, guard)
        frames = [f for f in pad.frames if f != 'release']
        self.assertGreaterEqual(len(frames), 24)                                  # 2.5 s at one report per 0.1 s
        self.assertTrue(all(f.ls == (0.0, 1.0) for f in frames))
        self.assertEqual({bool(f.buttons) for f in frames}, {True, False})        # L3 held in the middle stage only
        self.assertLessEqual(gr.PAD_REFRESH_S, 0.15)

    def test_pad_refresh_sends_while_the_block_runs(self):
        pad = FakePad()
        with gr.PadRefresh(pad, gr._frame(1.0, False)):
            time.sleep(0.35)
        n = len(pad.frames)
        self.assertGreaterEqual(n, 2)
        time.sleep(0.25)
        self.assertEqual(len(pad.frames), n)                                      # stopped on leaving the block

    def test_finished(self):
        self.assertFalse(gr.finished(episode(end=False)))
        self.assertTrue(gr.finished(episode()))
        self.assertTrue(gr.finished(PREFIX + '[utpp_ragdoll] episode abort\n'))


class Answers(unittest.TestCase):
    def test_status(self):
        st = gr.parse_status(f'[night] RGSTAT ok=true {STATUS_OK}')
        self.assertEqual((st['comp'], st['enabled']), (True, True))
        self.assertEqual(gr.preconditions(st), (True, ''))
        off = gr.parse_status(STATUS_OK.replace('enabled=1', 'enabled=0').join(['[night] RGSTAT ok=true ', '']))
        ok, why = gr.preconditions(off)
        self.assertFalse(ok)
        self.assertIn('ragdoll.enabled is off', why)
        nocomp = gr.parse_status('[night] RGSTAT ok=true ' + STATUS_OK.replace('comp=1', 'comp=0'))
        ok, why = gr.preconditions(nocomp)
        self.assertFalse(ok)
        self.assertIn('no RagdollComponent', why)
        self.assertIsNone(gr.parse_status('[night] RGSTAT ok=false boom'))
        self.assertIsNone(gr.parse_status('[night] RGSTAT ok=true ragdoll: no player'))
        self.assertFalse(gr.preconditions(None)[0])

    def test_hit_answer(self):
        self.assertTrue(gr.hit_answer('[night] RGHIT ok=true started seq=1 dir=(0,-1,0) speed=12.0')['ok'])
        a = gr.hit_answer('[night] RGHIT ok=false refused: no RagdollComponent')
        self.assertEqual((a['ok'], bool(a['skip'])), (False, True))
        self.assertTrue(gr.hit_answer('[night] RGHIT ok=false refused: disabled')['skip'])
        a = gr.hit_answer('[night] RGHIT ok=false refused: episode active')
        self.assertEqual((a['skip'], a['retry']), (None, True))
        self.assertEqual(gr.hit_answer('[night] RGHIT ok=false refused: menu')['retry'], False)
        self.assertIsNone(gr.hit_answer('nothing')['ok'])

    def test_commands(self):
        c = gr.hit_cmd('left', 90.0)
        self.assertIn('RGRUN case=left', c)
        self.assertIn('Game.UTPPRagdollDebugHit(90.0,12.0)', c)
        self.assertLess(c.index('RGRUN'), c.index('UTPPRagdollDebugHit'))
        car = gr.car_hit_cmd('car_queue')
        for part in ('RGRUN case=car_queue', 'OnCarHitPlayer.new()', 'DelayEvent', gn.NIGHT_TAG, 'RGCAR ok='):
            self.assertIn(part, car)
        self.assertLess(len(c), 470)
        self.assertLess(len(car), 900)

    def test_split_and_report(self):
        text = (f'{PREFIX}[night] RGRUN case=front\n' + episode() + f'{PREFIX}[night] RGRUN case=left\n' + episode(end=False)
                + f'{PREFIX}[night] RGRUN case=unknown\n')
        parts = gr.split_cases(text)
        self.assertEqual(list(parts), ['front', 'left', 'unknown'])
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, 'utpp.log')
            with open(p, 'w', encoding='utf-8') as f:
                f.write(text)
            rep = gr.report([p])
        self.assertEqual({k: v['verdict'] for k, v in rep.items()}, {'front': 'PASS', 'left': 'FAIL'})

    def test_set_is_registered_and_not_in_all(self):
        self.assertEqual(gn.resolve_sets('ragdoll'), ['ragdoll'])
        self.assertEqual(gn.validate_sets(['ragdoll'], {}), [])
        self.assertNotIn('ragdoll', gn.SETS['all'])
        keys = [c['key'] for c in gr.CASES]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual({c['dir'] for c in gr.CASES if c['kind'] == 'debug' and c['state'] == 'stand' and c['item'] == 'empty'},
                         {0.0, 90.0, 270.0, 180.0})
        self.assertTrue(any(c['item'] == 'fists' for c in gr.CASES))
        self.assertTrue(any(c['state'] == 'sprint' for c in gr.CASES))
        self.assertTrue(any(c['kind'] == 'car' for c in gr.CASES))


class MetricWindow(unittest.TestCase):
    def test_v_stands_longer_than_the_metric_window_after_the_end_line(self):
        sys.path.insert(0, os.path.join(HERE, '..', 'ragdoll'))
        import getup_metric as gm
        # bt_getup collect trims the CSV to end + WINDOW_POST_S + 0.1 + margin; the put-back teleport must come after that
        # 0.5 = the default --margin of bt_getup.py collect / run
        self.assertGreater(gr.STAND_S, gm.WINDOW_POST_S + 0.1 + 0.5)


class RingSegments(unittest.TestCase):
    """The continuous body trace writes compact ring segments (utpp-pose-ring-*.utpppose); bt_getup converts the new ones."""

    def test_snapshot_lists_ring_segments_and_sees_them_grow(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(bt_getup.sizes(d), {})
            with open(os.path.join(d, 'utpp-pose-ring-2026-12-07-04-33-27.utpppose'), 'wb') as f:
                f.write(b'x' * 10)
            self.assertEqual(bt_getup.sizes(d), {'utpp-pose-ring-2026-12-07-04-33-27.utpppose': 10})

    def test_no_new_segment_converts_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            name = 'utpp-pose-ring-2026-12-07-04-33-27.utpppose'
            p = os.path.join(d, name)
            with open(p, 'wb') as f:
                f.write(b'x' * 10)
            snap = os.path.join(d, 'snap.json')
            with open(snap, 'w', encoding='utf-8') as f:
                json.dump({'time': os.path.getmtime(p) + 100.0, 'files': {name: 10}}, f)
            self.assertEqual(bt_getup.ring_to_csv(d, snap, os.path.join(d, 'tmp')), 0)


class FakeGuard:
    def wait(self, s):
        time.sleep(min(s, 0.002))


class FakePad:
    def __init__(self):
        self.frames = []

    def release(self):
        self.frames.append('release')

    def apply(self, fr):
        self.frames.append(fr)


class Macro(unittest.TestCase):
    """The macro against a fake console: every command writes the log lines the mod writes for it."""

    def setUp(self):
        patch = mock.patch.dict(gt_session.BODY_SAVES, {'male': 'ManualSave-106'})
        patch.start()
        self.addCleanup(patch.stop)
        wait = mock.patch.object(gr, 'CASE_WAIT_S', 0.05)
        wait.start()
        self.addCleanup(wait.stop)
        stand = mock.patch.object(gr, 'STAND_S', 0.0)
        stand.start()
        self.addCleanup(stand.stop)

    def make(self, status=STATUS_OK, hit_answer='started seq=3 dir=(0,-1,0) speed=12.0', episode_kw=None, car_found=True):
        n = tgp.NightSite.make(self, 'male', site='legacy')
        d = tempfile.mkdtemp()
        self.addCleanup(__import__('shutil').rmtree, d, True)
        n.utpp_log = os.path.join(d, 'utpp.log')
        open(n.utpp_log, 'w', encoding='utf-8').close()
        n.cycle_dir = d
        n.use_file = lambda: True
        n.keep_near_home = lambda *a, **k: False
        n.pg_item_on = lambda pad, guard, name, c, rec: setattr(n, 'pg_held', {'item': c['item'], 'entry': None})
        n.pg_item_still_held = lambda pad, guard, name, item: True

        def item_off(pad, guard, name):
            n.pg_held = None
        n.pg_item_off = item_off
        n.answers = [{'p': (100.0, 200.0, 50.0), 'cf': (0.0, 1.0), 'v': None, 'vr': None, 'src': None, 'weapon': False,
                      'mounted': False}] * 4
        n.console = lambda pad, guard, cmds, settle=None: None
        n.hits = []
        kw = dict(episode_kw or {})

        def write(text):
            with open(n.utpp_log, 'a', encoding='utf-8') as f:
                f.write(text)

        def console_verified(pad, guard, cmd, echo, label, timeout=3.0):
            n.sent.append((label, cmd, pad))
            if label == 'ragdoll/status':
                write(f'{PREFIX}[night] RGSTAT ok=true {status}\n')
            elif label.startswith('ragdoll/') and label.split('/')[1] in gr.CASE_KEYS:
                key = label.split('/')[1]
                n.hits.append(key)
                if key == 'car_queue':
                    write(f'{PREFIX}[night] RGRUN case={key}\n{PREFIX}[night] RGCAR ok=true car={str(car_found).lower()} nil\n')
                    if car_found:
                        write(episode(src='carhit', **kw))
                    return read_log(n.utpp_log)
                if gr.CASE_BY_KEY[key]['state'] == 'sprint':
                    write(pos_line(100, 200) + pos_line(100, 209))
                ok = hit_answer.startswith('started')
                write(f'{PREFIX}[night] RGRUN case={key}\n{PREFIX}[night] RGHIT ok={str(ok).lower()} {hit_answer}\n')
                if ok:
                    write(episode(**kw))
            elif label == 'ragdoll/car':
                write(f'{PREFIX}[night] SPAWN codeware ok=true 12345\n')
            elif label == 'ragdoll/god_on':
                write(f'{PREFIX}[night] RGGOD ok=true on nil\n')
            elif label == 'ragdoll/god_off':
                write(f'{PREFIX}[night] RGGOD ok=true off nil\n')
            return read_log(n.utpp_log)
        n.console_verified = console_verified
        n.sent = []
        return n

    def run_macro(self, n, pad=None):
        return gr.run_ragdoll_macro(n, pad or FakePad(), FakeGuard(), {}, {})

    def test_every_case_passes(self):
        n = self.make()
        out = self.run_macro(n)
        self.assertEqual(out['verdict'], 'PASS', out['fails'])
        self.assertEqual(n.hits, gr.CASE_KEYS)
        self.assertEqual({k: r['verdict'] for k, r in out['cases'].items()}, {k: 'PASS' for k in gr.CASE_KEYS})
        self.assertEqual(len(out['phase_windows']), len([c for c in gr.CASES]))
        # the sprint hit is sent without the pad (the console would release it), the others with it
        pads = {lab.split('/')[1]: pad for lab, _, pad in n.sent if lab.split('/')[1] in gr.CASE_KEYS}
        self.assertIsNone(pads['front_sprint'])
        self.assertIsNotNone(pads['front'])
        self.assertEqual(out['cases']['back_sprint']['moved_m'], 9.0)

    def test_fists_are_put_away_and_the_car_removed(self):
        n = self.make()
        removed = []
        n.console = lambda pad, guard, cmds, settle=None: removed.extend(cmds)
        self.run_macro(n)
        self.assertIsNone(n.pg_held)
        self.assertIn(gn.DESPAWN_CMD, removed)
        labels = [lab for lab, _, _ in n.sent]
        self.assertEqual(labels.count('ragdoll/god_on'), 1)
        self.assertEqual(labels.count('ragdoll/god_off'), 1)
        self.assertTrue(all(e['state'] == 'restored' for e in n.settings.entries if e['key'] == 'player.godmode'))

    def test_skip_without_archives_or_when_off(self):
        n = self.make(status=STATUS_OK.replace('comp=1', 'comp=0'))
        out = self.run_macro(n)
        self.assertEqual(out['verdict'], 'SKIP')
        self.assertIn('no RagdollComponent', out['skip_reason'])
        self.assertEqual(n.hits, [])
        n = self.make(status=STATUS_OK.replace('enabled=1', 'enabled=0'))
        out = self.run_macro(n)
        self.assertEqual(out['verdict'], 'SKIP')
        self.assertIn('ragdoll.enabled', out['skip_reason'])

    def test_refusal_of_the_entry_skips_the_case(self):
        n = self.make(hit_answer='refused: no RagdollComponent')
        out = self.run_macro(n)
        self.assertEqual({r['verdict'] for k, r in out['cases'].items() if k != 'car_queue'}, {'SKIP'})
        self.assertNotEqual(out['verdict'], 'FAIL')

    def test_a_missing_get_up_fails_the_set(self):
        n = self.make(episode_kw={'end': False})
        out = self.run_macro(n)
        self.assertEqual(out['verdict'], 'FAIL')
        self.assertTrue(any(f.startswith('front: ') for f in out['fails']))

    def test_a_scripted_car_that_is_not_found_is_a_setup_problem(self):
        n = self.make(car_found=False)
        out = self.run_macro(n)
        self.assertEqual(out['cases']['car_queue']['verdict'], 'INVALID')
        self.assertEqual(out['verdict'], 'PASS')          # the other cases ran and passed

    def test_a_sprint_that_did_not_run_is_invalid_not_a_pass(self):
        n = self.make()
        with mock.patch.object(gr, 'moved_before_hit', lambda text: 0.5):
            out = self.run_macro(n)
        self.assertEqual(out['cases']['front_sprint']['verdict'], 'INVALID')
        self.assertIn('front_sprint', ' '.join(out['invalid_fails']))
        self.assertEqual(out['verdict'], 'PASS')

    def test_sprint_cases_need_the_file_channel(self):
        n = self.make()
        n.use_file = lambda: False
        out = self.run_macro(n)
        self.assertEqual(out['cases']['front_sprint']['verdict'], 'SKIP')
        self.assertNotIn('front_sprint', n.hits)


class BtGetupRun(unittest.TestCase):
    def args(self, d, log):
        return argparse.Namespace(dir=d, log=log, out=os.path.join(d, 'out'), snap='', metric=bt_getup.DEFAULT_METRIC, margin=0.5,
                                  utc_offset_hours=None)

    def test_no_mark_is_exit_2(self):
        with tempfile.TemporaryDirectory() as d:
            log = os.path.join(d, 'utpp.log')
            with open(log, 'w', encoding='utf-8') as f:
                f.write(episode())
            self.assertEqual(bt_getup.cmd_run(self.args(d, log)), 2)

    def test_every_case_window_goes_through_collect(self):
        with tempfile.TemporaryDirectory() as d:
            log = os.path.join(d, 'utpp.log')
            with open(log, 'w', encoding='utf-8') as f:
                f.write(f'{PREFIX}[night] RGRUN case=front\n' + episode(seq=1) + f'{PREFIX}[night] RGRUN case=left\n' + episode(seq=2))
            seen = []

            def fake_collect(ns):
                seen.append((os.path.basename(ns.out), read_log(ns.log_window).count('start seq=')))
                ok = os.path.basename(ns.out) == 'front'
                with open(os.path.join(ns.out, 'getup_metric.json'), 'w', encoding='utf-8') as f:
                    json.dump({'overall_pass': ok, 'metrics': {'M1': {'pass': True}, 'M2': {'pass': ok}}}, f)
                return 0
            with mock.patch.object(bt_getup, 'cmd_collect', fake_collect):
                rc = bt_getup.cmd_run(self.args(d, log))
            self.assertEqual(rc, 1)
            self.assertEqual(seen, [('front', 1), ('left', 1)])
            with open(os.path.join(d, 'out', 'ragdoll_metric_summary.json'), encoding='utf-8') as f:
                summary = json.load(f)
            self.assertEqual(summary['cases']['front'], {'exit': 0, 'failed': [], 'overall': 'PASS'})
            self.assertEqual(summary['cases']['left'], {'exit': 1, 'failed': ['M2'], 'overall': 'FAIL'})

    def test_a_case_that_cannot_be_evaluated_is_exit_2(self):
        with tempfile.TemporaryDirectory() as d:
            log = os.path.join(d, 'utpp.log')
            with open(log, 'w', encoding='utf-8') as f:
                f.write(f'{PREFIX}[night] RGRUN case=front\n' + episode())
            with mock.patch.object(bt_getup, 'cmd_collect', lambda ns: 2):
                self.assertEqual(bt_getup.cmd_run(self.args(d, log)), 2)


if __name__ == '__main__':
    unittest.main()
