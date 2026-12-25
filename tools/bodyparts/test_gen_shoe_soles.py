"""Offline tests for gen_shoe_soles.py: the repository files, broken rows, the depth rule on a small made-up shoe.
Run: python -I -B Source\\tools\\bodyparts\\test_gen_shoe_soles.py"""
import contextlib
import importlib.util
import io
import json
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("gen_shoe_soles", HERE / "gen_shoe_soles.py")
gs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gs)


def run(*args):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = gs.main([str(a) for a in args])
    return code, out.getvalue()


class RepositoryFiles(unittest.TestCase):
    def test_check_is_green(self):
        self.assertEqual(run("--check"), (0, "SHOE_SOLES=OK 66 meshes, 54 turning\n"))

    def test_known_hash(self):  # value read in the game for this mesh
        self.assertEqual(gs.fnv1a64(r"Base\characters\garment\player_equipment\feet\s1_055_shoe__converse\s1_055_pma_shoe__converse.mesh"),
                         6432505443445988078)

    def test_every_table_row_comes_from_the_csv(self):
        text = gs.DEFAULT_OUT.read_text(encoding="ascii")
        for r in gs.read_rows(gs.DEFAULT_CSV):
            self.assertIn('["%s"] = { body = "%s", angle = %s, flat = %s, tip = %s, kind' % (
                r["path_hash"], gs.GENDER[r["body"]], r["angle_deg"], r["flat_deg"], r["tip_before_cm"] or "0.00"), text)


class BrokenFiles(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.csv, self.lua = Path(tmp.name) / "soles.csv", Path(tmp.name) / "soles.lua"
        self.rows = gs.read_rows(gs.DEFAULT_CSV)

    def check(self, table=True):
        self.csv.write_bytes(gs.csv_text(self.rows).encode())
        if table:
            self.lua.write_bytes(gs.render(self.rows).encode())
        return run("--check", "--csv", self.csv, "--out", self.lua)

    def turned(self):
        return next(r for r in self.rows if float(r["angle_deg"]) > 5)

    def test_copy_is_green(self):
        self.assertEqual(self.check()[0], 0)

    def test_stale_and_missing_table(self):
        self.check()
        self.turned()["angle_deg"] = "5.00"
        code, out = self.check(table=False)
        self.assertEqual(code, 1)
        self.assertIn("soles.lua differs from soles.csv", out)
        self.lua.unlink()
        self.assertEqual(self.check(table=False)[0], 1)

    def test_rows(self):
        cases = {
            "wrong hash": (dict(path_hash="1"), "is not the hash of its path"),
            "too large": (dict(angle_deg="20.25", eye_deg="30.00", max_deg="30.00"), "outside 0..20"),
            "negative": (dict(angle_deg="-0.25"), "outside 0..20"),
            "no number": (dict(angle_deg="nan"), "outside 0..20"),
            "above the judged angle": (dict(eye_deg="1.00"), "is above eye_deg"),
            "above the limit of the movement": (dict(max_deg="1.00"), "is above eye_deg"),
            "flat foot below the other angle": (dict(flat_deg="1.00"), "is outside angle_deg..20"),
            "flat foot above the judged angle": (dict(eye_deg="19.00", flat_max_deg="20.00", flat_deg="19.50"), "is above eye_deg '19.00' or flat_max_deg"),
            "flat foot above its limit": (dict(eye_deg="19.00", flat_max_deg="18.00", flat_deg="18.50"), "or flat_max_deg '18.00'"),
            "flat limit below the other one": (dict(eye_deg="19.00", max_deg="18.50", flat_max_deg="18.25", flat_deg="18.00"), "or that is below max_deg"),
            "no angle but a flat one": (dict(angle_deg="0.00"), "or the shoe turns nothing else"),
            "no tip height": (dict(tip_before_cm=""), "its tip has no height"),
            "unknown body": (dict(body="cat"), "is not man or woman"),
            "slashes": (dict(mesh_path="base/x/s1_001_pma_shoe.mesh"), "is not a depot path"),
            "no footwear": (dict(mesh_path=r"base\x\h1_001_pma_hat.mesh"), "neither outfit, shoe nor foot"),
        }
        for name, (change, message) in cases.items():
            with self.subTest(name):
                row = self.turned()
                saved = dict(row)
                row.update(change)
                code, out = self.check(table=False)
                row.update(saved)
                self.assertEqual(code, 1)
                self.assertIn(message, out)

    def test_other_body(self):
        row = self.turned()
        row["body"] = {"man": "woman", "woman": "man"}[row["body"]]
        self.assertIn("is not made for the", "\n".join(gs.problems(self.rows)))

    def test_mesh_listed_twice(self):
        self.rows.append(dict(self.turned(), id="copy"))
        code, out = self.check(table=False)
        self.assertEqual(code, 1)
        self.assertIn("mesh listed 2 times", out)

    def test_a_wrong_csv_writes_no_table(self):
        self.turned()["path_hash"] = "1"
        self.csv.write_bytes(gs.csv_text(self.rows).encode())
        self.assertEqual(run("--csv", self.csv, "--out", self.lua)[0], 1)
        self.assertFalse(self.lua.exists())


# ---------------------------------------------------------------- the depth rule on a shoe with plain numbers
# The toe joint stands 14 cm in front of the ankle and 3 cm over the ground; its z axis points to the right, as on the skeletons of
# the game. The sole is flat (z = 0) up to the toe joint and rises in front of it with RISE deg: a turn by RISE lays it down.
NAME, RISE = "s1_900_pma_shoe__test", 12.0
ANKLE, BALL = np.array([0.0, 0.0, 0.08]), np.array([0.0, 0.14, 0.03])
AXES = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]])                  # of the toe joint; quaternion (0.5, 0.5, 0.5, 0.5)


UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])                   # y up (glb) -> z up


FINE, COARSE = np.arange(-0.05, 0.2401, 0.005), np.array([-0.05, 0.09, 0.14, 0.145, 0.24])   # rows of vertices along the foot


def write_glb(path, rise, drop=0.0, rows=FINE):
    joints, points, bones, faces = ["LeftFoot", "LeftToeBase", "RightFoot", "RightToeBase"], [], [], []
    for side, (x, rise) in enumerate(zip((-0.10, 0.10), rise if isinstance(rise, tuple) else (rise, rise))):
        for n, y in enumerate(rows):
            if n:                                                    # two squares of two triangles to the row before
                i = len(points)
                faces += [t for c in (i, i + 1) for t in ((c - 3, c - 2, c), (c - 2, c + 1, c))]
            for dx in (-0.03, 0.0, 0.03):
                front = y > BALL[1] + 0.001
                r = np.radians(rise)
                # a point of the raised part is the flat one turned up about the toe joint
                dy, dz = y - BALL[1], -BALL[2] - drop
                p = (BALL[1] + np.cos(r) * dy - np.sin(r) * dz, BALL[2] + np.sin(r) * dy + np.cos(r) * dz) if front else (y, 0.0)
                points.append((x + dx, p[1], -p[0]))                 # y up, forward = -z
                bones.append((2 * side + front, 0, 0, 0))
    ibm = []
    for x in (-0.10, 0.10):
        for joint, axes in ((ANKLE, np.eye(3)), (BALL, AXES)):
            m = np.eye(4)
            m[:3, :3], m[:3, 3] = UP.T @ axes @ UP, UP.T @ (joint + [x, 0, 0])
            ibm.append(np.linalg.inv(m).T)
    parts = [np.array(points, np.float32), np.array(bones, np.uint8), np.tile(np.array([1, 0, 0, 0], np.float32), (len(points), 1)),
             np.array(ibm, np.float32), np.array(faces, np.uint32)]
    views, blob = [], b""
    for a in parts:
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": a.nbytes})
        blob += a.tobytes()
    acc = [{"bufferView": i, "componentType": c, "count": n, "type": t}
           for i, (c, n, t) in enumerate([(5126, len(points), "VEC3"), (5121, len(points), "VEC4"), (5126, len(points), "VEC4"), (5126, 4, "MAT4"),
                                        (5125, 3 * len(faces), "SCALAR")])]
    head = json.dumps({"asset": {"version": "2.0"}, "nodes": [{"name": n} for n in joints], "skins": [{"joints": [0, 1, 2, 3], "inverseBindMatrices": 3}],
                       "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "JOINTS_0": 1, "WEIGHTS_0": 2}, "indices": 4}]}],
                       "bufferViews": views, "accessors": acc, "buffers": [{"byteLength": len(blob)}]}).encode()
    head += b" " * (-len(head) % 4)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(struct.pack("<4sII", b"glTF", 2, 28 + len(head) + len(blob)) + struct.pack("<I4s", len(head), b"JSON") + head
                     + struct.pack("<I4s", len(blob), b"BIN\0") + blob)


def write_rig(path):
    names, parents, places = ["Root"], [-1], [np.zeros(3)]
    for side, x in (("Left", -0.10), ("Right", 0.10)):
        names += [side + "Foot", side + "ToeBase"]
        parents += [0, len(parents)]
        places += [ANKLE + [x, 0, 0], BALL - ANKLE]
    path.write_text(json.dumps({"Data": {"RootChunk": {
        "boneNames": [{"$value": n} for n in names], "boneParentIndexes": parents,
        "boneTransforms": [{"Translation": dict(zip("XYZ", map(float, p))),
                            "Rotation": dict.fromkeys("ijkr", 0.5) if "Toe" in n else dict(i=0, j=0, k=0, r=1)}
                           for n, p in zip(names, places)]}}}))


class DepthRule(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        write_rig(self.dir / "rig.json")
        self.rigs = {"man": gs.rest_pose(self.dir / "rig.json")}

    def measure(self, eye, limit=None, rise=RISE, drop=0.0, rows=FINE, flat=None):
        write_glb(self.dir / "base" / (NAME + ".glb"), rise, drop, rows)
        return gs.measured({"body": "man", "id": "test", "eye_deg": str(eye), "max_deg": str(eye if limit is None else limit),
                            "flat_max_deg": "" if flat is None else str(flat), "mesh_path": "base\\x\\%s.mesh" % NAME}, self.dir, self.rigs)

    def test_judged_angle_lays_the_tip_down(self):
        r = self.measure(RISE)
        self.assertEqual((r["angle_deg"], r["cut_by"]), ("12.00", ""))
        # tip 8 cm in front of the joint, flat again at 12 deg
        self.assertAlmostEqual(float(r["tip_before_cm"]), 3 + 8 * np.sin(np.radians(12)) - 3 * np.cos(np.radians(12)), delta=0.11)
        self.assertEqual([abs(float(r[c])) for c in ("tip_after_cm", "middle_after_cm", "ball_after_cm")], [0, 0, 0])

    def test_depth_rule_cuts_a_larger_angle(self):
        r = self.measure(18)
        angle = float(r["angle_deg"])
        self.assertEqual(r["cut_by"], "depth rule")
        self.assertTrue(12 < angle < 14, angle)
        self.assertGreaterEqual(min(float(r["tip_after_cm"]), float(r["middle_after_cm"])), -0.155)
        # the next step would be too deep: the end of the sole is 10 cm in front of the joint
        self.assertGreater(10 * np.sin(np.radians(angle + gs.STEP - RISE)) - 3 * (1 - np.cos(np.radians(angle + gs.STEP - RISE))), gs.DEEPER)

    def test_depth_of_the_untouched_shoe_is_allowed(self):  # the raised part lies 0.5 cm under the flat one when turned down
        self.assertLess(float(self.measure(12, drop=0.005)["angle_deg"]), 12)
        r = self.measure(3, rise=0, drop=0.005)
        self.assertEqual((r["angle_deg"], r["cut_by"]), ("0.00", "depth rule, under 1.5 deg"))

    def test_large_triangles_measure_like_small_ones(self):  # no vertex between 0.5 and 10 cm in front of the joint
        for eye in (RISE, 18):
            fine, coarse = self.measure(eye), self.measure(eye, rows=COARSE)
            self.assertEqual(coarse["angle_deg"], fine["angle_deg"])
            for c in gs.CM_COLUMNS:
                self.assertAlmostEqual(float(coarse[c]), float(fine[c]), delta=0.06)

    def test_two_different_feet(self):  # the smaller angle for both, the centimetres of the foot where they are worse
        one, both = self.measure(18), self.measure(18, rise=(12.0, 14.0))
        self.assertEqual(both["angle_deg"], one["angle_deg"])
        self.assertAlmostEqual(float(both["tip_before_cm"]), float(self.measure(18, rise=14.0)["tip_before_cm"]), delta=0.011)
        self.assertGreater(float(both["tip_after_cm"]), float(one["tip_after_cm"]) + 0.2)
        self.assertEqual((both["middle_after_cm"], both["ball_after_cm"]), (one["middle_after_cm"], one["ball_after_cm"]))

    def test_limit_of_the_movement_and_small_angles(self):
        r = self.measure(12, limit=7.5)
        self.assertEqual((r["angle_deg"], r["cut_by"], r["max_deg"]), ("7.50", "", "7.50"))
        r = self.measure(1.25)
        self.assertEqual((r["angle_deg"], r["cut_by"]), ("0.00", "under 1.5 deg"))
        self.assertEqual(r["tip_before_cm"], r["tip_after_cm"])

    def test_a_flat_foot_has_a_limit_of_its_own(self):
        whole, plain, both = self.measure(12), self.measure(12, limit=7.5), self.measure(12, limit=7.5, flat=12)
        self.assertEqual((plain["angle_deg"], plain["flat_deg"], plain["flat_max_deg"]), ("7.50", "7.50", "7.50"))
        self.assertEqual((both["angle_deg"], both["flat_deg"], both["flat_max_deg"], both["cut_by"]), ("7.50", "12.00", "12.00", ""))
        self.assertEqual([both[c] for c in gs.CM_COLUMNS], [whole[c] for c in gs.CM_COLUMNS])   # the rest pose is a flat foot
        r = self.measure(18, limit=7.5, flat=18)
        self.assertEqual((r["angle_deg"], r["flat_deg"], r["cut_by"]), ("7.50", self.measure(18)["angle_deg"], ""))
        r = self.measure(12, limit=1.25, flat=12)
        self.assertEqual((r["angle_deg"], r["flat_deg"]), ("0.00", "0.00"))

    def test_nothing_to_turn_needs_no_mesh(self):
        r = gs.measured({"body": "man", "id": "x", "eye_deg": "0", "max_deg": "0", "mesh_path": r"base\x\s1_901_pma_none.mesh"}, self.dir, {})
        self.assertEqual((r["angle_deg"], r["tip_before_cm"], r["path_hash"]), ("0.00", "", str(gs.fnv1a64(r"base\x\s1_901_pma_none.mesh"))))

    def test_command_line(self):  # a new shoe: only the judged values and the path are given
        write_glb(self.dir / "base" / (NAME + ".glb"), RISE)
        table, lua = self.dir / "soles.csv", self.dir / "soles.lua"
        row = {"body": "man", "id": "test", "eye_deg": "12", "max_deg": "12", "mesh_path": "base\\x\\%s.mesh" % NAME}
        table.write_bytes(gs.csv_text([row]).encode())
        args = ("--measure", self.dir, "--csv", table, "--out", lua, "--rig-man", self.dir / "rig.json", "--rig-woman", self.dir / "rig.json")
        before = table.read_bytes()
        self.assertEqual(run(*args, "--check")[0], 1)
        self.assertEqual((table.read_bytes(), lua.exists()), (before, False))   # a check writes nothing
        self.assertEqual(run(*args)[0], 0)
        self.assertEqual(run(*args, "--check")[0], 0)
        self.assertIn('body = "male", angle = 12.00, flat = 12.00, tip = %s, kind = "shoe"' % gs.read_rows(table)[0]["tip_before_cm"], lua.read_text())


if __name__ == "__main__":
    unittest.main()
