"""Offline tests of affected_tests.py: exit codes, the list file, git and tool failures. A temporary git repository and a
made-up build graph; ninja and ctest are replaced, nothing is built.

  python -I tools/testing/test_affected_tests.py
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import affected_tests as at  # noqa: E402


class AffectedTests(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix='aff_')
        self.addCleanup(shutil.rmtree, self.root, True)
        self.src = os.path.join(self.root, 'Source')
        self.build = os.path.join(self.root, 'Build', 'UTPP')
        os.makedirs(self.build)
        for rel in ('plugin/UTPP/src/A.cpp', 'plugin/UTPP/src/A.hpp', 'plugin/UTPP/src/M.cpp', 'plugin/UTPP/src/Main.cpp',
                    'plugin/UTPP/tests/ATest.cpp', 'plugin/UTPP/tests/labels.cmake', 'plugin/UTPP/CMakeLists.txt',
                    'plugin/UTPP/cet/init.lua', 'plugin/UTPP/scripts/x.reds', 'tools/y.py', 'README.md'):
            self.write(rel, 'one\n')
        self.git('init', '-q')
        self.git('add', '-A')
        self.git('-c', 'user.name=t', '-c', 'user.email=t@example.invalid', 'commit', '-q', '-m', 'base')
        p = lambda rel: os.path.join(self.src, rel).replace('\\', '/').replace(':', '$:').replace(' ', '$ ')
        with open(os.path.join(self.build, 'build.ninja'), 'w', encoding='utf-8') as f:
            for obj, cpp in (('a.obj', 'plugin/UTPP/tests/ATest.cpp'), ('src.obj', 'plugin/UTPP/src/A.cpp'),
                             ('m.obj', 'plugin/UTPP/src/M.cpp')):
                f.write(f'build {obj}: CXX_COMPILER__t {p(cpp)}\n')
            f.write('build a.exe: CXX_EXECUTABLE_LINKER__a a.obj src.obj\n')
            f.write('build m.exe: CXX_EXECUTABLE_LINKER__m m.obj\n')
        hdr = os.path.join(self.src, 'plugin/UTPP/src/A.hpp')
        self.deps = f'a.obj: #deps 1, deps mtime 1 (VALID)\n    {hdr}\n\nsrc.obj: #deps 1, deps mtime 1 (VALID)\n    {hdr}\n\n' \
                    'm.obj: #deps 0, deps mtime 1 (VALID)\n'
        self.tests = [{'name': 'a_test', 'command': [os.path.join(self.build, 'a.exe')], 'properties': []},
                      {'name': 'm_mut', 'command': [os.path.join(self.build, 'm.exe')],
                       'properties': [{'name': 'LABELS', 'value': ['mutation']}]}]
        self.fail_tool = None
        real = at.run_tool

        def fake(cmd, cwd=None):
            if cmd[0] == 'git':
                return real(cmd, cwd)
            kind = 'deps' if 'deps' in cmd else 'ctest'
            if self.fail_tool == kind:
                raise at.ToolError(f'{kind} failed with exit code 1')
            return self.deps if kind == 'deps' else json.dumps({'tests': self.tests})
        patcher = mock.patch.object(at, 'run_tool', fake)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.list = os.path.join(self.root, 'list.txt')

    def write(self, rel, text):
        path = os.path.join(self.src, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)

    def git(self, *args):
        subprocess.run(['git', '-C', self.src, *args], check=True, capture_output=True)

    def run_it(self, *args, stale=True):
        if stale:
            with open(self.list, 'w') as f:
                f.write('stale_test\n')
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                code = at.main(['--src', self.src, '--build', self.build, '--list-file', self.list, *args])
            except SystemExit as e:
                code = e.code
        listed = None
        if os.path.exists(self.list):
            with open(self.list) as f:
                listed = f.read().split()
        return code, listed, out.getvalue()

    def test_covered_change_lists_the_test(self):
        self.write('plugin/UTPP/src/A.hpp', 'two\n')
        self.assertEqual(self.run_it()[:2], (0, ['a_test']))

    def test_no_change_and_documentation_only(self):
        self.assertEqual(self.run_it()[:2], (3, None))
        self.write('README.md', 'two\n')
        self.assertEqual(self.run_it()[:2], (3, None))

    def test_lua_reds_python_are_not_covered(self):
        for rel in ('plugin/UTPP/cet/init.lua', 'plugin/UTPP/scripts/x.reds', 'tools/y.py'):
            code, listed, out = self.run_it('--files', os.path.join(self.src, rel))
            self.assertEqual((code, listed), (4, None), rel)
            self.assertIn('NOT COVERED: ' + rel.lower(), out)

    def test_covered_and_uncovered_together(self):
        self.write('plugin/UTPP/src/A.cpp', 'two\n')
        self.write('plugin/UTPP/cet/init.lua', 'two\n')
        self.assertEqual(self.run_it()[:2], (4, ['a_test']))

    def test_source_no_test_compiles_and_new_file(self):
        self.write('plugin/UTPP/src/Main.cpp', 'two\n')
        self.assertEqual(self.run_it()[0], 4)
        self.git('checkout', '-q', '--', '.')
        self.write('plugin/UTPP/src/New.cpp', 'new\n')
        code, _, out = self.run_it()
        self.assertEqual(code, 4)
        self.assertIn('new.cpp', out)

    def test_mutation_only_file_with_no_mut(self):
        self.write('plugin/UTPP/src/M.cpp', 'two\n')
        self.assertEqual(self.run_it()[:2], (0, ['m_mut']))
        code, listed, out = self.run_it('--no-mut')
        self.assertEqual((code, listed), (4, None))
        self.assertIn('only mutation tests', out)

    def test_registration_files_need_the_full_suite(self):
        self.write('plugin/UTPP/CMakeLists.txt', 'two\n')
        self.assertEqual(self.run_it()[:2], (2, None))
        self.write('plugin/UTPP/src/A.cpp', 'two\n')
        self.write('tools/y.py', 'two\n')
        self.assertEqual(self.run_it()[:2], (2, ['a_test']))          # full suite wins over "not covered"

    def test_folder_argument_of_a_test_covers_its_files(self):
        self.write('plugin/UTPP/tests/data/f.feed', 'x\n')
        self.assertEqual(self.run_it()[:2], (4, None))
        self.tests[0]['command'].append(os.path.join(self.src, 'plugin', 'UTPP', 'tests', 'data'))
        self.assertEqual(self.run_it()[:2], (0, ['a_test']))

    def test_nested_repository_is_not_a_change(self):
        nested = os.path.join(self.src, '.local', 'copy')
        os.makedirs(nested)
        subprocess.run(['git', '-C', nested, 'init', '-q'], check=True, capture_output=True)
        with open(os.path.join(nested, 'f.txt'), 'w') as f:
            f.write('x')
        code, _, out = self.run_it()
        self.assertEqual(code, 3)
        self.assertIn('skipped nested repository', out)

    def test_directory_arguments(self):
        code, listed, out = self.run_it('--files', 'src')
        self.assertEqual((code, listed), (4, ['a_test', 'm_mut']))    # Main.cpp: no test
        self.assertIn('main.cpp', out)
        self.assertEqual(self.run_it('--files', os.path.join(self.src, 'plugin/UTPP/tests/ATest.cpp'))[:2], (0, ['a_test']))

    def test_deleted_file_counts_and_unknown_path_is_an_error(self):
        os.remove(os.path.join(self.src, 'plugin/UTPP/src/A.cpp'))
        self.assertEqual(self.run_it()[:2], (0, ['a_test']))
        self.assertEqual(self.run_it('--files', 'src/A.cpp')[:2], (0, ['a_test']))
        self.assertEqual(self.run_it('--files', 'src/Nothing.cpp')[:2], (1, None))
        os.makedirs(os.path.join(self.src, 'empty'))
        self.assertEqual(self.run_it('--files', os.path.join(self.src, 'empty'))[:2], (1, None))

    def test_failures_exit_1_and_remove_the_old_list(self):
        self.write('plugin/UTPP/src/A.cpp', 'two\n')
        self.assertEqual(self.run_it('--base', 'no-such-revision')[:2], (1, None))
        for kind in ('deps', 'ctest'):
            self.fail_tool = kind
            self.assertEqual(self.run_it()[:2], (1, None), kind)
        self.fail_tool = None
        good, self.deps = self.deps, ''
        self.assertEqual(self.run_it()[:2], (1, None))                # no dependency records at all
        self.deps = good.split('m.obj')[0]
        self.assertEqual(self.run_it()[:2], (1, None))                # one test object without a record
        self.deps = good
        tests, self.tests = self.tests, []
        self.assertEqual(self.run_it()[:2], (1, None))                # ctest lists nothing
        self.tests = tests + [{'name': 'gone_test', 'properties': []}]
        self.assertEqual(self.run_it()[:2], (1, None))                # a test without its executable
        self.tests = tests
        os.remove(os.path.join(self.build, 'build.ninja'))
        self.assertEqual(self.run_it()[:2], (1, None))

    def test_foreign_build_directory_is_refused(self):
        with open(os.path.join(self.build, 'CMakeCache.txt'), 'w') as f:
            f.write('CMAKE_HOME_DIRECTORY:INTERNAL=' + os.path.join(self.root, 'other', 'plugin', 'UTPP') + '\n')
        code, listed, out = self.run_it()
        self.assertEqual((code, listed), (1, None))
        self.assertIn('was configured from', out)

    def test_usage_error_is_not_the_full_suite_code(self):
        self.assertEqual(self.run_it('--no-such-option', stale=False)[0], 1)
        self.assertEqual(self.run_it('--files', stale=False)[0], 1)

    def test_run_builds_first_and_never_hides_a_failure(self):
        self.write('plugin/UTPP/src/A.cpp', 'two')
        real_run = subprocess.run
        for build_rc, test_rc, extra, want in ((0, 0, False, 0), (5, 0, False, 5), (0, 8, False, 8), (0, 0, True, 4)):
            if extra:
                self.write('plugin/UTPP/cet/init.lua', 'two')
            calls = []

            def run(cmd, **kw):
                if cmd[0] == 'git':
                    return real_run(cmd, **kw)
                calls.append('build' if '--build' in cmd else 'test')
                return subprocess.CompletedProcess(cmd, build_rc if '--build' in cmd else test_rc)
            with mock.patch.object(at.subprocess, 'run', run):
                self.assertEqual(self.run_it('--run')[0], want)
            self.assertEqual(calls, ['build'] if build_rc else ['build', 'test'])

    def test_real_helper_failure_is_a_tool_error(self):
        mock.patch.stopall()
        with self.assertRaises(at.ToolError):
            at.run_tool([sys.executable, '-c', 'raise SystemExit(7)'])
        with self.assertRaises(at.ToolError):
            at.run_tool([os.path.join(self.root, 'missing.exe')])


if __name__ == '__main__':
    unittest.main()
