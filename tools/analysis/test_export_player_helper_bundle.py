"""Checks of the helper bundle exporter and the rig signature tool: closure rule for descendants, signature consistency and refusal
of a bundle whose rig signature differs from the expected one. The tests that need the player deformer graph or a recorded merged rig
are skipped when that data is absent."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import helper_rig_signature as S  # noqa: E402
import export_player_helper_bundle as X  # noqa: E402

ROOT = HERE.parents[2]
MERGED_MAN = ROOT / 'Build' / 'test-data' / 'body_helper_man' / 'merged_rig.json'
WRIST = ['l_Wrist_2_JNT', 'l_wrist_A_mscl_JNT', 'l_wrist_B_mscl_JNT', 'l_wrist_C_mscl_JNT']


def chain(n):
    """Synthetic rig: bone i has hash 1000+i and parent i-1."""
    return [1000 + i for i in range(n)], [i - 1 for i in range(n)]


def have_graph(body='man'):
    try:
        return all(Path(p).exists() for p in X.E.BODY_FILES[body])
    except Exception:
        return False


class SignatureTest(unittest.TestCase):
    def test_wrong_fingerprint_is_refused(self):
        hashes, parents = chain(8)
        bones, fp = S.closure_signature(hashes, parents, [1003])
        self.assertEqual(bones, 4)
        self.assertTrue(S.check(hashes, parents, [1003], bones, fp))
        self.assertFalse(S.check(hashes, parents, [1003], bones, fp ^ 1))
        self.assertFalse(S.check(hashes, parents, [1003], bones + 1, fp))

    def test_layout_change_of_a_bundle_bone_changes_the_fingerprint(self):
        hashes, parents = chain(8)
        bones, fp = S.closure_signature(hashes, parents, [1003])
        moved = list(parents)
        moved[3] = 0
        self.assertFalse(S.check(hashes, moved, [1003], bones, fp))
        other = list(parents)
        other[6] = 2  # a bone outside the closure: no effect
        self.assertTrue(S.check(hashes, other, [1003], bones, fp))

    def test_cli_expect_refuses_a_wrong_fingerprint(self):
        hashes, parents = chain(8)
        bones, fp = S.closure_signature(hashes, parents, [1003])
        with tempfile.TemporaryDirectory() as d:
            rig = Path(d) / 'rig.json'
            rig.write_text(json.dumps({'hashes': ['%016X' % h for h in hashes], 'parents': parents}))
            binding = Path(d) / 'binding.dat'
            binding.write_text('UTPP_HELPER_BINDING 1\nOWNED %016X 0\nEND\n' % 1003)
            run = lambda *extra: subprocess.run([sys.executable, '-I', str(HERE / 'helper_rig_signature.py'), str(rig), str(binding), *extra],  # noqa: E731
                                                capture_output=True, text=True)
            ok = run('--expect', str(bones), '%x' % fp)
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
            bad = run('--expect', str(bones), '%x' % (fp ^ 0x10))
            self.assertEqual(bad.returncode, 1)
            self.assertIn('bundle refused', bad.stdout)


@unittest.skipUnless(have_graph('man'), 'player deformer graph not available')
class ClosureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ev = X.E.Evaluator(body='man')

    def test_owned_parent_without_its_helper_children_is_refused(self):
        with self.assertRaises(ValueError):
            X.check_closure(self.ev, ['l_Wrist_2_JNT'])
        with self.assertRaises(ValueError):
            X.check_closure(self.ev, WRIST[:3])
        self.assertEqual(X.check_closure(self.ev, WRIST), [])
        self.assertEqual(X.check_closure(self.ev, WRIST[1:]), [])  # children may be owned without their parent

    def test_core_bone_is_refused(self):
        with self.assertRaises(ValueError):
            X.check_closure(self.ev, ['LeftHand'])

    def test_merged_rig_helper_child_must_be_owned(self):
        # merged rig: Spine3 <- a helper of the graph <- another helper of the graph (not a child in the deformer rig)
        a, b = 'l_lowLeg_back_A_mscl_JNT', 'l_lowLeg_back_B_mscl_JNT'
        hashes = [X.fnv64('Spine3'), X.fnv64(a), X.fnv64(b), 0x1234]
        with self.assertRaises(ValueError):
            X.check_closure(self.ev, [a], (hashes, [-1, 0, 1, 1]))
        # a merged-rig child the graph does not drive is compensated
        self.assertEqual(X.check_closure(self.ev, [a, b], (hashes, [-1, 0, 1, 1])), [0x1234])

    @unittest.skipUnless(MERGED_MAN.exists(), 'recorded merged rig not available')
    def test_export_signature_matches_the_tool_and_a_wrong_expectation_refuses(self):
        exporter = HERE / 'export_player_helper_bundle.py'
        with tempfile.TemporaryDirectory() as d:
            owned = Path(d) / 'owned.txt'
            owned.write_text('\n'.join(WRIST) + '\n')
            out = Path(d) / 'bundle'
            r = subprocess.run([sys.executable, '-I', str(exporter), '--body', 'man', '--owned', str(owned), '--merged-rig', str(MERGED_MAN),
                                '--out-dir', str(out), '--manifest', str(Path(d) / 'm.json')], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            sig = json.loads((Path(d) / 'm.json').read_text())['rig_signature']
            rig = json.loads(MERGED_MAN.read_text())
            bones, fp = S.closure_signature([int(h, 16) for h in rig['hashes']], rig['parents'], S.binding_roots(out / 'binding.dat'))
            self.assertEqual((sig['closure_bones'], sig['closure_fingerprint']), (bones, '0x%016x' % fp))
            refused = Path(d) / 'refused'
            r = subprocess.run([sys.executable, '-I', str(exporter), '--body', 'man', '--owned', str(owned), '--merged-rig', str(MERGED_MAN),
                                '--out-dir', str(refused), '--expect-closure', str(bones), '0x%016x' % (fp ^ 1)], capture_output=True, text=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn('Bundle refused', r.stderr)
            self.assertFalse(refused.exists(), 'a refused bundle writes no files')
            r = subprocess.run([sys.executable, '-I', str(exporter), '--body', 'man', '--owned', str(owned), '--merged-rig', str(MERGED_MAN),
                                '--out-dir', str(refused), '--expect-closure', str(bones), '0x%016x' % fp], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertEqual((refused / 'binding.dat').read_bytes(), (out / 'binding.dat').read_bytes())


WOMAN = ROOT / 'Build' / 'test-data' / 'body_helper_woman'


@unittest.skipUnless(have_graph('woman') and have_graph('woman_base') and (WOMAN / 'program.ir').exists(), 'female deformer graphs or bundle not available')
class BaseGraphTest(unittest.TestCase):
    def export(self, out, owned, *extra):
        return subprocess.run([sys.executable, '-I', str(HERE / 'export_player_helper_bundle.py'), '--body', 'woman', '--owned', str(owned),
                               '--merged-rig', str(WOMAN / 'merged_rig.json'), '--out-dir', str(out), *extra], capture_output=True, text=True)

    def test_base_graph_differs_from_the_player_bundle_in_constants_only(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / 'base'
            r = self.export(out, WOMAN / 'owned.txt', '--graph', 'base', '--same-wiring-as', str(WOMAN / 'program.ir'))
            self.assertEqual(r.returncode, 0, r.stderr)
            base, player = (out / 'program.ir').read_text(), (WOMAN / 'program.ir').read_text()
            self.assertEqual(X.wiring(base), X.wiring(player))
            self.assertNotEqual(base, player)

    def test_another_wiring_is_refused_and_writes_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            owned, out = Path(d) / 'owned.txt', Path(d) / 'refused'
            owned.write_text('\n'.join(WRIST) + '\n')
            r = self.export(out, owned, '--graph', 'base', '--same-wiring-as', str(WOMAN / 'program.ir'))
            self.assertNotEqual(r.returncode, 0)
            self.assertIn('Bundle refused', r.stderr)
            self.assertFalse(out.exists())

    def test_wiring_sees_every_operand_and_no_constant(self):
        lines = (WOMAN / 'program.ir').read_text().splitlines()
        rows = [(i, t) for i, t in enumerate(line.split() for line in lines) if t[:1] == ['OP']]

        def differs(want, token):
            i, t = next((i, t) for i, t in rows if want(t))
            t = list(t)
            at = token(t) if callable(token) else token
            t[at] = str(int(float(t[at])) + 1)
            return X.wiring('\n'.join(lines[:i] + [' '.join(t)] + lines[i + 1:])) != X.wiring('\n'.join(lines))
        kind = lambda k: lambda t: int(t[1]) == k  # noqa: E731
        with_input, with_channel = (lambda t: int(t[34]) > 0), (lambda t: int(t[35 + 2 * int(t[34])]) > 0)
        channel = lambda k: lambda t: 36 + 2 * int(t[34]) + k  # noqa: E731
        for name, want, token in (('target', kind(X.OP_LIMIT), 3), ('a', kind(X.OP_LIMIT), 4), ('b', kind(X.OP_LIMIT), 5), ('c', kind(X.OP_LIMIT), 6),
                                  ('set method', kind(X.OP_SET), 7), ('lower limit mask', kind(X.OP_LIMIT), 7), ('upper limit mask', kind(X.OP_LIMIT), 8),
                                  ('track register', kind(X.OP_SPLINETRACK), 8), ('input node', with_input, 35), ('channel target', with_channel, channel(0)),
                                  ('channel parent', with_channel, channel(1)), ('channel kind', with_channel, channel(2))):
            self.assertTrue(differs(want, token), name)
        for name, want, token in (('vector', kind(X.OP_LIMIT), 15), ('transform', kind(X.OP_LIMIT), 24), ('input weight', with_input, 36),
                                  ('channel multiplier', with_channel, channel(3))):
            self.assertFalse(differs(want, token), name)
        node = next(i for i, line in enumerate(lines) if line.startswith('NODE'))
        t = lines[node].split()
        t[3] = str(int(t[3]) + 1)
        self.assertNotEqual(X.wiring('\n'.join(lines[:node] + [' '.join(t)] + lines[node + 1:])), X.wiring('\n'.join(lines)))


if __name__ == '__main__':
    unittest.main()
