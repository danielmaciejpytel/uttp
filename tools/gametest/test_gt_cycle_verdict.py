"""Offline tests of the cycle verdict: harness verdict -> summary 'overall', cycle result and the exit status of night.main."""
from __future__ import annotations

import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import types
import unittest
from datetime import datetime
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gt_night as gn  # noqa: E402
import gt_session  # noqa: E402
import night  # noqa: E402

T0 = datetime(2026, 11, 14, 14, 0, 0)
FAILED = {'overall': 'FAIL', 'counts': {'PASS': 60, 'FAIL': 2, 'SKIP': 16, 'ABORTED': 0}, 'aborted_runs': []}
PASSED = {'overall': 'PASS', 'counts': {'PASS': 6, 'FAIL': 0, 'SKIP': 7, 'ABORTED': 0}, 'aborted_runs': []}
UNSCORED = {'overall': 'PASS', 'counts': {'PASS': 0, 'FAIL': 0, 'SKIP': 3, 'ABORTED': 0}, 'aborted_runs': []}
EXPECTED = {'name': 'x', 'run': 1, 'verdict': 'SKIP', 'skip_reason': night.PG_CAR_BODY_SKIP, 'expected_skip': True}
UNEXPECTED = {'name': 'y', 'run': 1, 'verdict': 'SKIP', 'skip_reason': night.PG_CAR_SKIP}


def run_of(*metrics):
    return {'scenario': 'a', 'run': 1, 'steps': [{'name': f's{i}', 'metrics': m} for i, m in enumerate(metrics)]}


class CycleOverallTests(unittest.TestCase):
    def check(self, want, harness, runs=(), records=(), failures=(), invalid=(), observation=False):
        v = gn.cycle_overall(harness, runs, records, list(failures), list(invalid))
        self.assertEqual((v['overall'], v['observation_only']), (want, observation), v)
        ok = want == 'PASS' or observation
        self.assertEqual(gn.result_with_overall('ok', v) == 'ok', ok, v)
        return v

    def test_verdicts(self):
        self.check('PASS', PASSED, [run_of(True)])
        self.check('FAIL', FAILED, [run_of(True)])
        self.check('INVALID', {'error': "KeyError('x')"}, [run_of(True)])
        self.check('INVALID', None, [run_of(True)])                       # played, no log to analyse
        self.check('INVALID', {'overall': None}, [run_of(True)])
        self.check('NOT_RUN', None)                                       # nothing played
        self.check('NOT_RUN', UNSCORED, [run_of(True, False)])            # a step with metrics that gave no score
        self.check('NOT_RUN', UNSCORED, [run_of(False)], [UNEXPECTED])
        self.check('NOT_RUN', None, records=[UNEXPECTED])
        self.check('NOT_RUN', None, records=[EXPECTED, UNEXPECTED])
        self.check('NOT_RUN', UNSCORED, [run_of(True)], [EXPECTED])       # an expected skip does not excuse an unscored step

    def test_expected_skips_stay_ok(self):
        self.check('NOT_RUN', UNSCORED, [run_of(False, False)], [{'name': 'a', 'run': 1}], observation=True)
        self.check('PASS', UNSCORED, [run_of(False)], [{'name': 'm', 'run': 1, 'verdict': 'PASS'}])   # macro set
        self.check('PASS', None, records=[{'name': 'm', 'run': 1, 'verdict': 'PASS'}, {'name': 'n', 'run': 1, 'verdict': 'SKIP'}])
        self.check('NOT_RUN', UNSCORED, [run_of(False)], [EXPECTED], observation=True)
        self.check('NOT_RUN', None, records=[EXPECTED], observation=True)

    def test_a_macro_failure_wins_over_a_crashed_analysis(self):
        f = [{'scenario': 'm#1', 'macros': [], 'verdict': 'FAIL', 'fails': []}]
        self.check('FAIL', {'error': 'x'}, [run_of(True)], failures=f)

    def test_a_result_that_is_not_ok_is_kept(self):
        v = gn.cycle_overall(FAILED, [], [], [], [])
        self.assertEqual(gn.result_with_overall('failed: early stop: x', v), 'failed: early stop: x')


class NightExitTests(unittest.TestCase):
    """The whole chain: run_cycle -> collect -> result -> exit status of main, with only the game side replaced."""

    def run_main(self, analysis, collect_error=None, metrics=True, late_error=None, keyboard_only=False):
        d = tempfile.mkdtemp(prefix='cv_')
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        log = os.path.join(d, 'utpp-2026-11-14-14-00-00.log')
        open(log, 'w').close()
        seen = {}
        stubs = ('check_user_idle', 'check_continue', 'stop_padd', 'apply_graphics', 'install', 'start_idler', 'stop_idler', 'arm',
                 'marker', 'perf_status', 'report_load', 'stop_recording', 'report_budget', 'reload_in_session', 'bg_input',
                 'secure_session_files', 'restore_settings_leave', 'start_pose_meter', 'ensure_closed')

        def run_scenarios(n, plan):
            n.utpp_log = log
            if keyboard_only:           # every scenario refused in a background run: a record, no played run
                plan['runs'] = []
                n.cycle['scenarios'] = [{'name': 'a', 'run': 1, 'start': T0, 'end': T0, 'verdict': 'SKIP',
                                         'skip_reason': 'needs keyboard', 'expected_skip': True}]
                return
            plan['runs'] = [run_of(metrics)]
            n.cycle['scenarios'] = [{'name': 'a', 'run': 1, 'start': T0, 'end': T0}]

        def analyze(gdir, ra, log_override=None):
            if isinstance(analysis, Exception):
                raise analysis
            with open(os.path.join(gdir, 'summary.json'), 'w', encoding='utf-8') as f:
                json.dump(dict(analysis, steps=[]), f)

        real_collect = night.Night.collect

        def collect(n, rec, plan):
            if collect_error:
                raise collect_error
            seen['summary'] = real_collect(n, rec, plan)
            return seen['summary']
        patches = [mock.patch.object(night.Night, name, lambda *a, **k: None) for name in stubs]
        if late_error:                  # a step of the collect after the verdict and the first summary.json
            patches.append(mock.patch.object(night.Night, 'finish_deep_check', mock.Mock(side_effect=late_error)))
        patches += [mock.patch.object(night.Night, 'launch', lambda n: log),
                    mock.patch.object(night.Night, 'start_recording', lambda n: None),
                    mock.patch.object(night.Night, 'run_scenarios', run_scenarios),
                    mock.patch.object(night.Night, 'collect', collect),
                    mock.patch.object(night.Night, 'pids', lambda n: []),
                    mock.patch.object(night.gt_run, 'analyze_dir', analyze),
                    mock.patch.object(night, 'CET_DIR', os.path.join(d, 'cet')),
                    mock.patch.object(night, 'IS_WINDOWS', True),
                    mock.patch.object(night, 'keep_awake'), mock.patch.object(night, 'install_signal_handlers'),
                    mock.patch('gt_win32.Win32Api', lambda: types.SimpleNamespace()),
                    mock.patch.object(gt_session.SaveSession, 'restore_leftover', lambda s: None)]
        for p in patches:
            p.start()
        try:
            out = io.StringIO()
            root = os.path.join(d, 'night')
            with contextlib.redirect_stdout(out):
                rc = night.main(['--go', '--out-root', root, '--log-dir', d, '--set', 'kbd_taps', '--body', 'keep', '--graphics', 'keep', '--no-media-move',
                                 '--no-failure-clips', '--no-pose-meter'])
            name = next(f for f in os.listdir(root) if f.startswith('night_') and f.endswith('.json'))
            with open(os.path.join(root, name), encoding='utf-8') as f:
                result = json.load(f)[0]
        finally:
            for p in reversed(patches):
                p.stop()
        return rc, result, seen.get('summary')

    def test_a_harness_fail_fails_the_cycle_and_the_exit_status(self):
        rc, result, summary = self.run_main(FAILED)
        self.assertEqual((rc, result.get('overall')), (1, 'FAIL'))
        self.assertTrue(result['result'].startswith('harness FAIL: harness steps: PASS 60, FAIL 2'), result)
        self.assertEqual((summary['overall'], summary['result']), ('FAIL', result['result']))

    def test_a_crashed_analysis_is_invalid_never_pass(self):
        rc, result, summary = self.run_main(RuntimeError('broken log'))
        self.assertEqual((rc, summary['overall']), (1, 'INVALID'))
        self.assertIn('broken log', result['result'])

    def test_a_crashed_collect_is_invalid(self):
        rc, result, _ = self.run_main(PASSED, collect_error=OSError('disk'))
        self.assertEqual((rc, result.get('overall')), (1, 'INVALID'))
        self.assertTrue(result['result'].startswith('harness INVALID: collect failed'), result)

    def test_a_crash_after_the_verdict_is_invalid_in_the_summary_too(self):
        written = []
        real_write = night.Night.write_summary

        def keep(n, summary):
            real_write(n, summary)
            with open(os.path.join(n.cycle_dir, 'summary.json'), encoding='utf-8') as f:
                written.append(json.load(f))
        with mock.patch.object(night.Night, 'write_summary', keep):
            rc, result, _ = self.run_main(PASSED, late_error=OSError('disk'))
        self.assertEqual((rc, result['overall']), (1, 'INVALID'))
        self.assertEqual(written[0]['overall'], 'PASS')
        self.assertEqual((written[-1]['overall'], written[-1]['result']), ('INVALID', result['result']))

    def test_expected_skips_only_exit_zero(self):
        rc, result, summary = self.run_main(PASSED, keyboard_only=True)
        self.assertEqual((rc, result['result'], summary['overall']), (0, 'ok', 'NOT_RUN'))

    def test_nothing_scored_is_not_run(self):
        rc, result, summary = self.run_main(UNSCORED)
        self.assertEqual((rc, summary['overall']), (1, 'NOT_RUN'))

    def test_an_observation_only_run_is_not_run_but_ok(self):
        rc, result, summary = self.run_main(UNSCORED, metrics=False)
        self.assertEqual((rc, result['result'], summary['overall']), (0, 'ok', 'NOT_RUN'))
        self.assertTrue(summary['observation_only'])

    def test_a_passing_run_stays_ok(self):
        rc, result, summary = self.run_main(PASSED)
        self.assertEqual((rc, result['result'], summary['overall']), (0, 'ok', 'PASS'))


if __name__ == '__main__':
    unittest.main()
