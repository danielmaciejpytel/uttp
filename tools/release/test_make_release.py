"""Offline tests for make_release.py (no game access, no staging). Run: python -I -B Source\\tools\\release\\test_make_release.py"""
import contextlib
import importlib.util
import io
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("make_release", HERE / "make_release.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)


class ManifestGuard(unittest.TestCase):
    def test_default_is_not_the_protected_file(self):
        self.assertNotEqual(mr._norm(mr.DEFAULT_MANIFEST), mr._norm(mr.PROTECTED_MANIFEST))
        self.assertTrue(mr.DEFAULT_MANIFEST.name.endswith("-game251.json"))
        self.assertRegex(mr.DEFAULT_MANIFEST.name, r"^[A-Za-z0-9_-]+\.json$")  # the installer's -ManifestName rule

    def test_protected_refused_even_with_overwrite(self):
        for ow in (False, True):
            self.assertIsNotNone(mr.check_manifest_target(mr.PROTECTED_MANIFEST, ow))
        # different spelling of the same file (case, redundant segments)
        alt = str(mr.PROTECTED_MANIFEST.parent / ".." / "inventory" / mr.PROTECTED_MANIFEST.name.upper())
        self.assertIsNotNone(mr.check_manifest_target(alt, True))

    def test_existing_needs_flag_new_is_free(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "m.json"
            self.assertIsNone(mr.check_manifest_target(p, False))  # new path
            p.write_text("{}")
            self.assertIsNotNone(mr.check_manifest_target(p, False))
            self.assertIsNone(mr.check_manifest_target(p, True))


class GeneratedTexts(unittest.TestCase):
    def setUp(self):
        self.old = (mr.NOTICE_MOTIONBRICKS, mr.NOTICE_KIMODO)

    def tearDown(self):
        mr.NOTICE_MOTIONBRICKS, mr.NOTICE_KIMODO = self.old

    def texts(self):
        errs = []
        return mr.gen_readme().decode(), mr.gen_notices(errs).decode(), errs

    def test_readme_content(self):
        r, _, _ = self.texts()
        for s in ("utpp_interactrange.disable", "utpp_locomotion.disable", "Input Loader", "two-handed blunt weapons", "2.50", "2.51"):
            self.assertIn(s, r)
        self.assertNotIn("free-look", r.lower())
        self.assertNotIn("{", r)

    def test_nvidia_conditional(self):
        mr.NOTICE_MOTIONBRICKS, mr.NOTICE_KIMODO = True, False
        r, n, errs = self.texts()
        self.assertEqual(errs, [])
        self.assertIn("NVIDIA MotionBricks", n)
        self.assertIn("NVIDIA Open Model Agreement", n)
        self.assertNotIn("Kimodo", n)
        self.assertIn("or NVIDIA", r)
        mr.NOTICE_KIMODO = True
        _, n, _ = self.texts()
        self.assertIn("NVIDIA Kimodo", n)
        self.assertIn("NVIDIA Open Model License", n)
        mr.NOTICE_MOTIONBRICKS = mr.NOTICE_KIMODO = False
        r, n, _ = self.texts()
        self.assertNotIn("NVIDIA", n)
        self.assertNotIn("NVIDIA", r)

    def test_texts_pass_own_scanner(self):
        for mb, kim in ((True, False), (True, True), (False, False)):
            mr.NOTICE_MOTIONBRICKS, mr.NOTICE_KIMODO = mb, kim
            F = mr.Findings()
            r, n, _ = self.texts()
            mr.scan_text(mr.README_REL, r, F)
            mr.scan_text(mr.NOTICES_REL, n, F)
            bad = [i for i in F.items if i["level"] in ("FAIL", "WARN")]
            self.assertEqual(bad, [], bad)

    def test_package_without_the_authored_reload(self):
        with_reload, without = mr.gen_readme().decode(), mr.gen_readme(nue=False).decode()
        for s in ("utpp_nue_reload.archive", "utpp_reload_gate"):
            self.assertIn(s, with_reload)
            self.assertNotIn(s, without)
        self.assertNotIn("{", without)
        self.assertNotIn("\r\n\r\n\r\n", without)
        F = mr.Findings()   # the code asks whether the reload scripts are there: their names are no reason to refuse the package
        mr.scan_text(mr.README_REL, without, F)
        tree = Path(mr.__file__).resolve().parents[2] / "plugin" / "UTPP"
        for rel, sub, _ in mr.CODE:
            if Path(sub).suffix in mr.TEXT_EXT:
                mr.scan_text(rel, (tree / sub).read_text(encoding="utf-8"), F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])

    def test_derived_and_sourcepack_wording(self):
        _, n, _ = self.texts()
        self.assertIn("GASPALS 1.2", n)
        self.assertIn("Polygon Hive", n)
        self.assertIn("CD PROJEKT RED", n)
        self.assertNotIn("mocap", n.lower())


class ReadmeRequirements(unittest.TestCase):
    def readme_for(self, game):
        old = mr.GAME_VERSION
        mr.GAME_VERSION = game
        try:
            return " ".join(mr.gen_readme().decode().split())
        finally:
            mr.GAME_VERSION = old

    def test_requirements_per_game_version(self):
        want = {"2.50": ("Made for Cyberpunk 2077 2.50 (exe 3.0.88.46235)", "RED4ext 1.31.1", "Cyber Engine Tweaks 1.38.1", "Codeware 1.21.4",
                         "ArchiveXL 1.28.8", "Input Loader 0.2.6", "Mod Settings 0.2.30", "UTPP 0.2.51"),
                "2.51": ("Made for Cyberpunk 2077 2.51 (exe 3.0.88.65183)", "RED4ext 1.32.0", "Cyber Engine Tweaks 1.39.2", "Codeware 1.22.1",
                         "ArchiveXL 1.29.1", "Input Loader 0.2.7", "Mod Settings 0.2.39", "UTPP 0.2.5.")}
        for game, words in want.items():
            r = self.readme_for(game)
            for s in words + ("redscript 0.5.32", "Native Settings UI (tested with 1.96)", "the mod looks up its code through the game's address table",
                              "the game starts and runs without it", "New defaults since 0.2.0"):
                self.assertIn(s, r, game)
            self.assertNotIn("{", r)
        self.assertNotIn("Codeware 1.22", self.readme_for("2.50"))
        self.assertNotIn("Codeware 1.21", self.readme_for("2.51"))

    def test_version_comes_from_the_project_file(self):
        self.assertEqual(mr.GAME_OF_VERSION["0.2.5"], "2.50")
        self.assertEqual(mr.GAME_VERSION, mr.GAME_OF_VERSION.get(mr.VERSION, "2.51"))
        self.assertIn("project(UTPP VERSION %s " % mr.VERSION, (mr.Path(mr.__file__).resolve().parents[2] / "plugin" / "UTPP" / "CMakeLists.txt").read_text(encoding="utf-8"))

    def test_melee_line_follows_decision(self):
        on = " ".join(mr.gen_readme(True).decode().split())
        self.assertIn("two-handed blunt weapons", on)
        self.assertIn("Mantis Blades and Gorilla Arms", on)
        off = mr.gen_readme(False).decode()
        self.assertNotIn("two-handed blunt weapons", off)
        self.assertIn("not part of this version", off)
        self.assertNotIn("{", off)


class DayOfBuild(unittest.TestCase):
    def test_pins_and_files(self):
        data = {p: (g, s, h) for g, p, s, h in mr.DAYOF_DATA}
        code = {p: (g, h) for g, p, _, h in mr.DAYOF_CODE}
        for p, (g, s, h) in data.items():
            self.assertEqual(len(h), 64)
            self.assertGreater(s, 0)
        for p, (g, h) in code.items():
            self.assertEqual(len(h), 64)
        want = {
            "melee": {mr.P_ARC + "utpp_melee.archive", mr.P_REDS + "utpp_melee.reds", mr.P_ARC + "utpp_melee_tpp.archive.xl",
                      mr.P_DATA + "utpp_melee_pose_female.bin", mr.P_DATA + "utpp_melee_pose_male.bin"},
            "car": {mr.P_ARC + "utpp_vehicle_car.archive"} | {mr.P_REDS + n + ".reds" for n in (
                "utpp_vehicle_approach", "utpp_vehicle_approach_table", "utpp_vehicle_door", "utpp_vehicle_door_timing")},
        }
        for g, files in want.items():
            have = {p for p, v in data.items() if v[0] == g} | {p for p, v in code.items() if v[0] == g}
            self.assertEqual(have, files)
        self.assertEqual(data[mr.P_ARC + "utpp_melee.archive"][1:], (30162944,
                         "2ef8f80ebfacccc57da9a3228f0d7a33c6f4d6c8a5da7dad05ad69db2f7134b4"))  # fists + knife, katana, blunt, baton, two-handed blunt, arm blades
        # the bike archive was checked in game (2026-11-10) and is pinned in the core DATA list, not in a day-of group
        self.assertNotIn(mr.P_ARC + "utpp_vehicle_bike.archive", [r for r, _ in mr.DATA_PENDING])
        self.assertNotIn(mr.P_ARC + "utpp_vehicle_bike.archive", data)
        self.assertEqual({r: (n, s) for r, n, s in mr.DATA}[mr.P_ARC + "utpp_vehicle_bike.archive"],
                         (2105344, "9f6a1d1bdcbb89de14805dc9f4246601dc19f9f66d86912f0c3d65acb756746a"))

    def test_no_duplicates_with_core_lists(self):
        core = {r for r, _, _ in mr.DATA} | {r for r, _, _ in mr.CODE} | {r for r, _, _ in mr.DATA_NUE}
        core |= {r for r, _, _ in mr.CODE_NUE} | {r for r, _, _ in mr.TRANSFORMS}
        for _, p, *_ in mr.DAYOF_DATA + mr.DAYOF_CODE:
            self.assertNotIn(p, core)

    def test_parse(self):
        self.assertEqual(mr.parse_dayof("melee=ship, car=skip"), ({"melee": "ship", "car": "skip"}, None))
        self.assertEqual(mr.parse_dayof(""), ({}, None))
        for bad in ("melee", "melee=yes", "bike=ship", "melee=ship,melee=skip"):
            self.assertIsNotNone(mr.parse_dayof(bad)[1], bad)

    def test_plan_follows_decisions(self):
        import argparse
        for dec, melee, car in (({"melee": "ship", "car": "ship"}, True, True), ({"melee": "skip", "car": "ship"}, False, True),
                                ({"melee": "ship", "car": "skip"}, True, False), ({}, True, True)):
            a = argparse.Namespace(game=r"X:\nogame", code_tree=r"X:\notree", dll=r"X:\none.dll", dry_run=False, nue=True, dayof=dec,
                                   data_roots=[r"X:\nodata"])
            ents = mr.build_plan(a, [])
            rels = {e.rel for e in ents}
            self.assertEqual(mr.P_ARC + "utpp_melee.archive" in rels, melee)
            self.assertEqual(mr.P_REDS + "utpp_melee.reds" in rels, melee)
            self.assertEqual(mr.P_ARC + "utpp_melee_tpp.archive.xl" in rels, melee)
            self.assertEqual(mr.P_REDS + "utpp_vehicle_door.reds" in rels, car)
            for e in ents:
                if e.rel in (mr.P_REDS + "utpp_melee.reds", mr.P_REDS + "utpp_vehicle_door.reds"):
                    self.assertTrue(e.expect_sha)

    def test_final_run_needs_decisions(self):
        import contextlib
        import io
        out = mr.ROOT / "Build" / "work" / "release-tool-20261109" / "test-undecided-out"
        self.assertFalse(out.exists())
        for spec in ("", "melee=ship"):
            argv = ["make_release.py", "--code-tree", str(mr.ROOT / "Source"), "--dll", "x.dll", "--out", str(out),
                    "--manifest", str(out / "m.json"), "--day-of-build", spec]
            old = sys.argv
            sys.argv = argv
            buf = io.StringIO()
            try:
                with contextlib.redirect_stdout(buf):
                    rc = mr.main()
            finally:
                sys.argv = old
            self.assertEqual(rc, 2)
            self.assertIn("day-of-build decision missing", buf.getvalue())
            self.assertIn("Day-of-build checklist", buf.getvalue())
            self.assertFalse(out.exists())


MELEE_SHA = next(s for _, p, _, s in mr.DAYOF_DATA if p == mr.P_ARC + "utpp_melee.archive")


def states_text(*lines):
    return "x\n// UTPP_STATES_TABLE begin\n" + "".join("  %s\n" % l for l in lines) + "  // UTPP_STATES_TABLE end\n"


def state_line(var, mask):
    return 'if Equals(n, n"%s") { return %d; }' % (var, mask)


class ParriedGraph(unittest.TestCase):
    KNIFE = {"w_melee_fists": "generic", "w_melee_knife": "per-strike", "w_melee_katana": "generic"}

    def plan(self, reds_lines, dec, kinds=None):
        """build_plan against a scratch code tree whose utpp_melee.reds holds the given state lines (no game, no staging)."""
        import argparse
        from unittest import mock
        with tempfile.TemporaryDirectory() as d:
            sc = Path(d) / "plugin" / "UTPP" / "scripts"
            sc.mkdir(parents=True)
            (sc / "utpp_melee.reds").write_text(states_text(*reds_lines), encoding="utf-8")
            a = argparse.Namespace(game=r"X:\nogame", code_tree=d, dll=r"X:\none.dll", dry_run=False, nue=True, dayof=dec,
                                   data_roots=[r"X:\nodata"])
            errs = []
            with mock.patch.dict(mr.PARRIED_CLIPS, {MELEE_SHA: kinds or self.KNIFE}):
                ents = mr.build_plan(a, errs)
            return ents, [e for e in errs if "parried graph rule" in e]

    def test_pin(self):
        self.assertEqual(mr.GRAPH_SHA, "D5786BB159CEC4AD8A334B15B6762785A5B587E1DF0664A79DE91F0CFDC87449".lower())
        self.assertEqual(mr.GRAPH_REL, mr.P_ARC + "utpp_melee_parried_graph.archive")
        self.assertEqual(mr.GRAPH_SIZE, 53248)
        self.assertNotIn(mr.GRAPH_REL, [p for _, p, _, _ in mr.DAYOF_DATA])  # optional: not one of the melee group's pinned files

    def test_rule(self):
        t = lambda *l: states_text(*[state_line(v, m) for v, m in l])
        # fists only: generic parried clips, no graph (0.1.0 configuration)
        self.assertEqual(mr.parried_graph_rule(t(("w_melee_fists", 3669472)), MELEE_SHA), (False, []))
        # the combined fists archive of the game copy (d683748f..., to be pinned): fists generic too
        combined = "d683748f5339f7b6955f7f79c9a39a5f1a7602016967881dc0df64d4258656cf"
        self.assertEqual(mr.parried_graph_rule(t(("w_melee_fists", 3669472)), combined), (False, []))
        # the real script of the tree with the pinned pack: knife, katana, blunt, baton and two-handed blunt have per-strike parried
        # clips -> graph
        real =(mr.ROOT / "Source" / "plugin" / "UTPP" / "scripts" / "utpp_melee.reds").read_text(encoding="utf-8")
        self.assertEqual(mr.parried_graph_rule(real, MELEE_SHA), (True, []))
        self.assertEqual(mr.parse_states_table(real), ({"w_melee_fists": 3669472, "w_melee_knife": 3668192, "w_melee_katana": 3669472,
                                                        "w_melee_one_hand_blunt": 3669472, "w_melee_baton": 3669472,
                                                        "w_two_hand_blunt": 3669472, "mantis_blade": 1568224}, []))
        # the same lines without the Parried bit (graph-less fallback): not needed
        self.assertEqual(mr.parried_graph_rule(t(("w_melee_knife", 3668160), ("w_melee_katana", 3669440),
                                                 ("w_melee_one_hand_blunt", 3669440), ("w_melee_baton", 3669440),
                                                 ("w_two_hand_blunt", 3669440)), MELEE_SHA), (False, []))
        from unittest import mock
        with mock.patch.dict(mr.PARRIED_CLIPS, {MELEE_SHA: self.KNIFE}):
            self.assertEqual(mr.parried_graph_rule(t(("w_melee_knife", 3668192)), MELEE_SHA), (True, []))
            self.assertEqual(mr.parried_graph_rule(t(("w_melee_fists", 3669472), ("w_melee_knife", 3668192)), MELEE_SHA), (True, []))
            # Parried bit off (graph-less knife 3668160 / katana 3669440): not needed
            self.assertEqual(mr.parried_graph_rule(t(("w_melee_knife", 3668160), ("w_melee_katana", 3669440)), MELEE_SHA), (False, []))
            # katana with the bit but only generic clips (kind says so): not needed
            self.assertEqual(mr.parried_graph_rule(t(("w_melee_katana", 3669472)), MELEE_SHA), (False, []))
            # a weapon with the bit that is not classified: plan error
            needed, problems = mr.parried_graph_rule(t(("w_melee_hammer", 3669472)), MELEE_SHA)
            self.assertTrue(problems and "w_melee_hammer" in problems[0])
        # an unknown melee archive with a Parried line: plan error (fists too: the pin and the table move together)
        needed, problems = mr.parried_graph_rule(t(("w_melee_fists", 3669472)), "0" * 64)
        self.assertTrue(problems)
        # unparseable / duplicate lines and missing markers are problems, never skipped
        for text in (states_text('if (Equals(n, n"w_melee_fists")) { return 3669472; }'),
                     states_text(state_line("w_melee_fists", 3669472), state_line("w_melee_fists", 3669472)), "no markers"):
            self.assertTrue(mr.parried_graph_rule(text, MELEE_SHA)[1], text)
        # comments and blank lines between the markers are fine
        self.assertEqual(mr.parse_states_table(states_text("// note", "", state_line("w_melee_fists", 5)))[0], {"w_melee_fists": 5})

    def test_plan_includes_graph_only_when_needed(self):
        shipped = {"melee": "ship", "car": "skip"}
        ents, errs = self.plan([state_line("w_melee_fists", 3669472)], shipped)
        self.assertEqual((errs, mr.GRAPH_REL in {e.rel for e in ents}), ([], False))
        ents, errs = self.plan([state_line("w_melee_fists", 3669472), state_line("w_melee_knife", 3668192)], shipped)
        self.assertEqual(errs, [])
        g = [e for e in ents if e.rel == mr.GRAPH_REL]
        self.assertEqual(len(g), 1)
        self.assertEqual((g[0].kind, g[0].group, g[0].expect_sha, g[0].expect_size), ("data", "melee", mr.GRAPH_SHA, 53248))
        ents, errs = self.plan([state_line("w_melee_knife", 3668160)], shipped)
        self.assertEqual((errs, mr.GRAPH_REL in {e.rel for e in ents}), ([], False))
        # melee skipped: the group's files, the graph included, stay out even if the script were shipped
        ents, errs = self.plan([state_line("w_melee_knife", 3668192)], {"melee": "skip", "car": "skip"})
        self.assertEqual((errs, mr.GRAPH_REL in {e.rel for e in ents}), ([], False))
        # unclassified Parried-bit weapon: plan error, no graph guessed
        ents, errs = self.plan([state_line("w_melee_hammer", 3669472)], shipped)
        self.assertEqual(len(errs), 1)
        self.assertNotIn(mr.GRAPH_REL, {e.rel for e in ents})

    def test_current_configuration_includes_graph(self):
        import argparse
        a = argparse.Namespace(game=r"X:\nogame", code_tree=str(mr.ROOT / "Source"), dll=r"X:\none.dll", dry_run=False, nue=True,
                               dayof={"melee": "ship", "car": "ship"}, data_roots=[r"X:\nodata"])
        errs = []
        ents = mr.build_plan(a, errs)
        g = [e for e in ents if e.rel == mr.GRAPH_REL]
        self.assertEqual([(e.group, e.expect_sha, e.expect_size) for e in g], [("melee", mr.GRAPH_SHA, mr.GRAPH_SIZE)])
        self.assertFalse([e for e in errs if e.startswith("parried graph rule:")], errs)
        # melee skipped: no graph
        a.dayof = {"melee": "skip", "car": "ship"}
        self.assertNotIn(mr.GRAPH_REL, {e.rel for e in mr.build_plan(a, [])})

    def test_texts_unchanged_without_graph_and_licence_with_it(self):
        self.assertEqual(mr.gen_readme(True), mr.gen_readme(True, False))
        errs = []
        self.assertEqual(mr.gen_notices(errs), mr.gen_notices(errs, False))
        off_r, off_n = mr.gen_readme(True).decode(), mr.gen_notices(errs).decode()
        on_r, on_n = mr.gen_readme(True, True).decode(), mr.gen_notices(errs, True).decode()
        self.assertNotIn("player_melee", off_r + off_n)
        self.assertIn("player_melee.animgraph", on_r)
        self.assertIn("conflicts with other mods", on_r)
        self.assertIn("modified copy of the game's own", on_n)
        self.assertIn("CD PROJEKT RED", on_n)
        self.assertIn("no third-party content", on_n)
        # the graph note sits inside the game-derived section, before the open-source section
        self.assertLess(on_n.index("player_melee.animgraph"), on_n.index("== Open-source code"))
        self.assertGreater(on_n.index("player_melee.animgraph"), on_n.index("== Content derived from Cyberpunk 2077 =="))
        # melee skipped: no graph text even if graph were requested
        self.assertNotIn("player_melee", mr.gen_readme(False, True).decode())
        F = mr.Findings()
        mr.scan_text(mr.README_REL, on_r, F)
        mr.scan_text(mr.NOTICES_REL, on_n, F)
        self.assertEqual([i for i in F.items if i["level"] in ("FAIL", "WARN")], [])


class ShoeSoles(unittest.TestCase):
    """The packer refuses a package whose table of the shoe soles is not the one of the CSV in the code tree."""
    TREE = HERE.parents[1]
    REL = mr.P_CET + "utpp_body/shoe_soles.lua"

    def findings(self, texts):
        F = mr.Findings()
        mr.check_shoe_soles(texts, F, self.TREE)
        return F.items

    def test_committed_table_passes(self):
        text = (self.TREE / "plugin" / "UTPP" / "cet" / "utpp_body" / "shoe_soles.lua").read_text(encoding="ascii")
        self.assertEqual(self.findings({self.REL: text}), [])
        self.assertEqual(self.findings({self.REL: text.replace("\n", "\r\n")}), [])
        for texts in ({}, {self.REL: text.replace("angle = 14.00", "angle = 13.75")}):
            found = self.findings(texts)
            self.assertEqual([(i["level"], i["check"]) for i in found], [("FAIL", "shoe-soles")], found)


class ManifestParts(unittest.TestCase):
    """The packer refuses a package whose DLL, redscript file and CET file do not carry the code tree's manifest id."""
    TREE = HERE.parents[1]

    def setUp(self):
        self.gen = mr.load_manifest_generator(self.TREE)
        self.texts = {mr.P_CET + "utpp_core/utpp_manifest.lua": (self.TREE / self.gen.LUA).read_text(encoding="ascii"),
                      mr.P_REDS + "utpp_manifest.reds": (self.TREE / self.gen.REDS).read_text(encoding="ascii")}
        self.want = self.gen.parse_id(self.gen.LUA, self.texts[mr.P_CET + "utpp_core/utpp_manifest.lua"])
        self.dll = b"\0x\0" + (self.gen.MARKER + self.want).encode("ascii") + b"\0"

    def findings(self, texts, dll):
        F = mr.Findings()
        mr.check_manifest_parts(texts, dll, F, self.gen, self.want)
        return F.items

    def test_matching_parts_pass(self):
        self.assertEqual(self.findings(self.texts, self.dll), [])

    def test_committed_files_equal_the_sources(self):
        self.assertEqual(self.gen.compute(), self.want)
        for rel, text in self.gen.render(self.want).items():
            self.assertEqual((self.TREE / rel).read_bytes(), text.encode("ascii"), rel)

    def test_each_mismatching_or_missing_part_fails(self):
        for rel in list(self.texts):
            for bad in (self.texts[rel].replace(self.want, "0" * 16), None):
                texts = dict(self.texts)
                if bad is None:
                    del texts[rel]
                else:
                    texts[rel] = bad
                found = self.findings(texts, self.dll)
                self.assertEqual(len(found), 1, found)
                self.assertIn(rel, str(found[0]))
        for dll in (None, b"no marker", self.dll.replace(self.want.encode(), b"0" * 16)):
            found = self.findings(self.texts, dll)
            self.assertEqual(len(found), 1, found)
            self.assertIn(mr.DLL_REL, str(found[0]))

    def test_parts_are_in_the_ship_list(self):
        rels = {rel for rel, _, _ in mr.CODE}
        self.assertTrue(set(self.texts) <= rels)


class ShipLists(unittest.TestCase):
    def all_paths(self):
        p = [r for r, _, _ in mr.DATA] + [r for r, _, _ in mr.DATA_NUE] + [r for r, _ in mr.DATA_PENDING]
        p += [r for r, _, _ in mr.TRANSFORMS] + [r for r, _, _ in mr.CODE] + [r for r, _, _ in mr.CODE_NUE]
        p += [r for _, r, _, _ in mr.DAYOF_DATA] + [r for _, r, _, _ in mr.DAYOF_CODE]
        return [x.lower() for x in p]

    def test_excluded_and_included(self):
        for p in self.all_paths():
            self.assertNotIn("_probe", p)
            self.assertNotIn("utpp_testcmd", p)
            self.assertNotIn("utpp_bisect", p)
            self.assertNotIn("ragdoll_poc", p)
            self.assertNotIn("ragdoll_graph", p)
            self.assertNotIn("ragdoll_probe", p)
        # the early pose write stage is built into the DLL: no early pose file of any name ships
        for p in self.all_paths():
            self.assertNotIn("early-pose", p)
            self.assertNotIn("early_pose", p)


class RagdollShipping(unittest.TestCase):
    ARC = mr.P_ARC + "utpp_ragdoll.archive"

    def test_pinned_files_are_in_the_ship_lists(self):
        data = {r: (s, h) for r, s, h in mr.DATA}
        for rel in (self.ARC, mr.P_DATA + "utpp_getup_man.utpptrav", mr.P_DATA + "utpp_getup_woman.utpptrav"):
            self.assertIn(rel, data)
            size, sha = data[rel]
            self.assertGreater(size, 0)
            self.assertRegex(sha, r"^[0-9a-f]{64}$")
        self.assertIn(self.ARC + ".xl", [r for r, _, _ in mr.CODE])
        self.assertRegex(mr.CODE_EXPECT[self.ARC + ".xl"], r"^[0-9a-f]{64}$")
        # sidecars of the get-up data stay out of the package
        self.assertFalse([r for r in data if "contacts" in r or "getup_report" in r])

    def test_xl_in_the_code_tree_matches_its_pin(self):
        import hashlib
        xl = HERE.parents[1] / "plugin" / "UTPP" / "archive" / "utpp_ragdoll.archive.xl"
        self.assertEqual(hashlib.sha256(xl.read_bytes()).hexdigest(), mr.CODE_EXPECT[self.ARC + ".xl"])
        text = xl.read_text(encoding="utf-8")
        self.assertNotIn("NOT FOR RELEASE", text.upper())
        self.assertNotIn("LOCAL TEST", text.upper())
        for ent in ("player_wa_fpp.ent", "player_ma_fpp.ent", "player_wa_fpp_ep1.ent", "player_ma_fpp_ep1.ent"):
            self.assertIn(ent, text)

    def fails(self, rels):
        F = mr.Findings()
        mr.check_forbidden_names(rels, True, F)
        return [i["check"] for i in F.items if i["level"] == "FAIL"]

    def test_pair_and_names(self):
        arc, xl = self.ARC, self.ARC + ".xl"
        self.assertEqual(self.fails([arc, xl]), [])
        self.assertEqual(self.fails([arc]), ["ragdoll-pair"])
        self.assertEqual(self.fails([xl]), ["ragdoll-pair"])
        self.assertEqual(self.fails([]), [])
        for old in ("utpp_ragdoll_poc.archive", "utpp_ragdoll_poc.archive.xl", "utpp_ragdoll_graph.archive", "other_ragdoll.archive"):
            self.assertIn("forbidden-file", self.fails([arc, xl, mr.P_ARC + old]), old)
        self.assertIn("forbidden-file", self.fails([mr.P_ARC + "utpp_ragdoll_probe.archive"]))
        self.assertIn("forbidden-file", self.fails([mr.P_CET + "utpp_ragdoll_probe/init.lua"]))
        self.assertEqual(self.fails([mr.P_DATA + "utpp_getup_man.utpptrav"]), [])

    def test_texts_mention_the_feature_and_pass_the_scanner(self):
        r = mr.gen_readme().decode()
        n = mr.gen_notices([]).decode()
        for s in ("utpp_ragdoll.archive", "player_woman_skeleton.rig", "player_base.animgraph", "Ragdoll when hit by a vehicle", "conflicts"):
            self.assertIn(s, r)
        for s in ("utpp_ragdoll.archive", "utpp_getup_man.utpptrav"):
            self.assertIn(s, n)
        F = mr.Findings()
        mr.scan_text(mr.README_REL, r, F)
        mr.scan_text(mr.NOTICES_REL, n, F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])


class FindSource(unittest.TestCase):
    def setUp(self):
        mr._INDEX_CACHE.clear()  # the folder index is built once per run; these tests change the folders between calls
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.game = self.root / "game"
        self.data = self.root / "Data"
        (self.game / "red4ext" / "plugins" / "UTPP" / "older").mkdir(parents=True)
        self.data.mkdir()

    def tearDown(self):
        self.tmp.cleanup()

    @staticmethod
    def pin(content):
        import hashlib
        return len(content), hashlib.sha256(content).hexdigest()

    def test_data_folder_first_then_the_package_path_in_the_game(self):
        rel = mr.P_DATA + "a.bin"
        (self.game / mr.native(rel)).parent.mkdir(parents=True)
        (self.game / mr.native(rel)).write_bytes(b"tested")
        size, sha = self.pin(b"tested")
        self.assertEqual(mr.find_source(self.game, rel, size, sha, [self.data]), self.game / mr.native(rel))
        mr._INDEX_CACHE.clear()
        (self.data / "other_name.bin").write_bytes(b"tested")
        self.assertEqual(mr.find_source(self.game, rel, size, sha, [self.data]), self.data / "other_name.bin")

    def test_found_by_content_under_any_name(self):
        rel = mr.P_DATA + "new_name.bin"
        (self.game / "red4ext" / "plugins" / "UTPP" / "older" / "old_name.bin").write_bytes(b"tested")
        size, sha = self.pin(b"tested")
        self.assertEqual(mr.find_source(self.game, rel, size, sha, [self.data]).name, "old_name.bin")
        (self.game / "red4ext" / "plugins" / "UTPP" / "older" / "old_name.bin").unlink()
        (self.data / "elsewhere.bin").write_bytes(b"tested")
        mr._INDEX_CACHE.clear()
        self.assertEqual(mr.find_source(self.game, rel, size, sha, [self.data]).name, "elsewhere.bin")

    def test_same_size_other_content_is_never_used(self):
        rel = mr.P_DATA + "x.bin"
        (self.data / "x.bin").write_bytes(b"other!")
        (self.game / mr.native(rel)).parent.mkdir(parents=True)
        (self.game / mr.native(rel)).write_bytes(b"differ")
        size, sha = self.pin(b"tested")
        self.assertEqual(len(b"other!"), size)
        self.assertIsNone(mr.find_source(self.game, rel, size, sha, [self.data]))

    def test_missing_source_is_a_plan_error_and_package_path_is_reported(self):
        import argparse
        a = argparse.Namespace(game=str(self.game), code_tree=str(self.root / "tree"), dll=str(self.root / "none.dll"),
                               dry_run=False, nue=True, dayof={"melee": "skip", "car": "skip"}, data_roots=[str(self.data)])
        errs = []
        ents = mr.build_plan(a, errs)
        self.assertTrue([e for e in errs if "no file with the pinned size and SHA-256" in e])
        self.assertIn(mr.P_DATA + "utpp_base.utppmm", {e.rel for e in ents})


class CodePins(unittest.TestCase):
    def test_code_pins_equal_the_code_tree(self):
        import hashlib
        tree = mr.ROOT / "Source" / "plugin" / "UTPP"
        if not tree.is_dir():
            self.skipTest("no code tree")
        want = {sub: sha for _, _, sub, sha in mr.DAYOF_CODE}
        want.update({"archive/utpp_camera.archive.xl": mr.CODE_EXPECT[mr.P_ARC + "utpp_camera.archive.xl"]})
        for sub, sha in want.items():
            self.assertEqual(hashlib.sha256((tree / sub).read_bytes()).hexdigest(), sha, sub)

    def test_every_code_file_exists(self):
        tree = mr.ROOT / "Source" / "plugin" / "UTPP"
        if not tree.is_dir():
            self.skipTest("no code tree")
        for _, sub, _ in mr.CODE + mr.CODE_NUE:
            self.assertTrue((tree / sub).is_file(), sub)
        for _, _, sub, _ in mr.DAYOF_CODE:
            self.assertTrue((tree / sub).is_file(), sub)


class MeleeRegistration(unittest.TestCase):
    """The pinned melee registration file of the code tree (archive/utpp_melee_tpp.archive.xl)."""

    @staticmethod
    def entries(text):
        out, cur, key = [], None, None
        for raw in text.splitlines():
            line = raw.split("#", 1)[0].rstrip()
            if not line.strip():
                continue
            if line.startswith("  - entity:"):
                cur = {"entity": []}
                out.append(cur)
                key = "entity"
            elif line.startswith("      - ") and key == "entity":
                cur["entity"].append(line.strip()[2:])
            elif line.startswith("    ") and ":" in line:
                k, v = (s.strip() for s in line.split(":", 1))
                key = k
                cur[k] = [x.strip() for x in v.strip("[]").split(",")] if k == "vars" else (int(v) if k == "priority" else v)
        return out

    def setUp(self):
        p = mr.ROOT / "Source" / "plugin" / "UTPP" / "archive" / "utpp_melee_tpp.archive.xl"
        if not p.is_file():
            self.skipTest("no code tree")
        self.all = self.entries(p.read_text(encoding="utf-8"))

    def test_strong_arms_play_the_fist_sets(self):
        wa = ["base\\characters\\entities\\player\\player_wa_fpp.ent", "ep1\\characters\\entities\\player\\player_wa_fpp_ep1.ent"]
        ma = ["base\\characters\\entities\\player\\player_ma_fpp.ent", "ep1\\characters\\entities\\player\\player_ma_fpp_ep1.ent"]
        sa = [(e["set"], e["component"], e["priority"], e["entity"]) for e in self.all if "w_strong_arms" in e["vars"]]
        self.assertEqual(sorted(sa), sorted([
            ("utpp\\melee\\utpp_default_melee_weapon.anims", "root", 199, wa),
            ("utpp\\melee\\utpp_pma_default_melee_weapon.anims", "root", 199, ma),
            ("utpp\\melee\\utpp_pwa_fists.anims", "root", 127, wa),
            ("utpp\\melee\\utpp_pma_fists.anims", "root", 127, ma)]))
        for e in self.all:
            if "w_strong_arms" in e["vars"]:
                self.assertEqual(e["vars"], ["w_strong_arms", "utpp_melee_tpp"])
        # each strong arms entry registers exactly the set of the matching fists entry, same entities, component and priority
        fists = {(e["set"], e["component"], e["priority"], tuple(e["entity"])) for e in self.all if e["vars"][0] == "w_melee_fists"}
        self.assertEqual({(s, c, p, tuple(en)) for s, c, p, en in sa}, fists)

    def test_modifier_paths_and_cyberware_clip_unchanged(self):
        # the StrongArms modifier gates only the cyberware's own set on the extension component, never the root fists path
        sm = [(e["set"], e["component"], e["priority"], e["vars"]) for e in self.all if "StrongArms" in e["vars"]]
        self.assertEqual(sorted(sm), [
            ("utpp\\melee\\utpp_pma_strongarms_melee_fists.anims", "EP1 animsets", 127, ["StrongArms", "utpp_melee_tpp"]),
            ("utpp\\melee\\utpp_pwa_strongarms_melee_fists.anims", "EP1 animsets", 127, ["StrongArms", "utpp_melee_tpp"])])
        for e in self.all:
            self.assertIn("utpp_melee_tpp", e["vars"], e["set"])      # every entry stays behind the wrapper variable

    def test_arm_blade_sets(self):
        wa = ["base\\characters\\entities\\player\\player_wa_fpp.ent", "ep1\\characters\\entities\\player\\player_wa_fpp_ep1.ent"]
        ma = ["base\\characters\\entities\\player\\player_ma_fpp.ent", "ep1\\characters\\entities\\player\\player_ma_fpp_ep1.ent"]
        mb = [(e["set"], e["component"], e["priority"], e["vars"], e["entity"]) for e in self.all if "mantis_blade" in e["vars"]]
        self.assertEqual(sorted(mb), sorted([
            ("utpp\\melee\\utpp_pwa_mantisblade.anims", "root", 127, ["mantis_blade", "utpp_melee_tpp"], wa),
            ("utpp\\melee\\utpp_pma_mantisblade.anims", "root", 127, ["mantis_blade", "utpp_melee_tpp"], ma)]))


class ReleaseTexts(unittest.TestCase):
    def test_menu_and_report_sections_in_the_readme(self):
        r = mr.gen_readme().decode()
        for s in ("Animation pack: Mod Settings > Ultimate Third Person > General > Animation pack", "Game Animations",
                  "How to report a problem", "Diagnostic logs", "utpp-report-(date).txt", "data\\recoil"):
            self.assertIn(s, r)
        self.assertNotIn("v2\\recoil", r)
        self.assertNotIn("contain your game install path", r)

    APPROVED = ("Animation data. The motion-matching databases, overlays, traversal and lean tables shipped with UTPP are original "
                "work. They are based on licensed GASPALS 1.2 content by Polygon Hive, then heavily modified, extended, tuned and "
                "blended with the game's own animations for Cyberpunk 2077. The GASPALS content was used under a purchased license.")

    def test_user_approved_animation_data_wording(self):
        r = mr.gen_readme().decode().replace("\r\n", "\n")
        n = mr.gen_notices([]).decode().replace("\r\n", "\n")
        self.assertIn(self.APPROVED, r)
        self.assertIn(self.APPROVED, n)
        self.assertNotIn("used with permission", r + n)

    def test_legacy_names_are_flagged_outside_the_licence_texts(self):
        F = mr.Findings()
        mr.scan_text(mr.P_REDS + "x.reds", "let a = utpp_v2; // gasp m360 Fortnite base_r13c", F)
        self.assertGreaterEqual(len([i for i in F.items if i["check"] == "legacy-name"]), 2)
        F = mr.Findings()
        mr.scan_text(mr.README_REL, "GASPALS 1.2 licence", F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])
        F = mr.Findings()  # json tables hold game / source clip names; a real project path is still a dev path
        mr.scan_text(mr.P_DATA + "t.json", '"asset": "AM_M_Neutral_Hurdle_F_V2_Lfoot"', F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])
        mr.scan_text(mr.P_REDS + "p.reds", 'x = "D:' + r"\\" + "Ultimate Third Person Project" + r"\\" + 'Data"', F)
        self.assertEqual([i["check"] for i in F.items if i["level"] == "FAIL"], ["dev-path"])
        F = mr.Findings()  # the display name inside a redscript string ends in an escaped quote, not a path separator
        mr.scan_text(mr.P_REDS + "q.reds", r'"\"Ultimate Third Person Project\", \"Game Animations\""', F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])
        F = mr.Findings()  # ordinary game paths are not version suffixes
        mr.scan_text(mr.P_REDS + "y.reds", 'r6\\scripts\\UTPP; x64; player_wa_fpp_ep1.ent; w_melee_fists', F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])

    def test_required_checks(self):
        F = mr.Findings()
        mr.check_required({}, F, set())
        self.assertGreaterEqual(len([i for i in F.items if i["check"] == "required"]), 4)
        texts = {
            mr.P_REDS + "utpp_modsettings.reds": '@runtimeProperty("ModSettings.displayName", "Animation pack") '
                                                  '@runtimeProperty("ModSettings.displayName", "Diagnostic logs")',
            mr.P_CET + "utpp_core/init.lua": 'M.Register({ key = M.PACK_KEY, section = "general", type = "choice", default = "utpp",\n'
                'choices = { { "utpp", "Ultimate Third Person Project" }, { "game", "Game Animations" } },\n label = "Animation pack" })\n'
                'M.Register({ key = M.DIAG_KEY, section = "general", type = "choice", default = "off",\n'
                'choices = { { "timed", "On for 5 minutes" }, { "until", "On until switched off" } },\n label = "Diagnostic logs" })',
            mr.README_REL: mr.gen_readme().decode(),
            mr.NOTICES_REL: mr.gen_notices([]).decode(),
            mr.LICENSE_REL: open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'LICENSE'), encoding='utf-8').read(),
        }
        F = mr.Findings()
        mr.check_required(texts, F, set())
        self.assertEqual([i for i in F.items if i["level"] in ("FAIL", "WARN")], [], F.items)
        F = mr.Findings()
        mr.check_required(texts, F, {mr.P_DLL + "early-pose-experiment.txt"})
        self.assertTrue([i for i in F.items if i["check"] == "forbidden-file"])
        texts[mr.P_CET + "utpp_core/init.lua"] = texts[mr.P_CET + "utpp_core/init.lua"].replace('default = "off"', 'default = "timed"')
        F = mr.Findings()
        mr.check_required(texts, F, set())
        self.assertTrue([i for i in F.items if i["check"] == "default-off"])

    def test_readme_describes_the_defaults_revision(self):
        core = mr.P_CET + "utpp_core/init.lua"

        def level(revision, dry_run):
            F = mr.Findings()
            mr.check_required({core: "M.DEFAULTS_REVISION = %d -- raised with every changed default" % revision}, F, set(), dry_run)
            return [i["level"] for i in F.items if i["check"] == "readme-defaults"]
        self.assertEqual(level(mr.README_DEFAULTS_REVISION, False), [])
        self.assertEqual(level(mr.README_DEFAULTS_REVISION + 1, False), ["FAIL"])
        self.assertEqual(level(mr.README_DEFAULTS_REVISION + 1, True), ["WARN"])

    def test_readme_describes_the_height_of_v(self):
        rel = mr.P_CET + "utpp_motion/init.lua"
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "plugin", "UTPP", "cet", "utpp_motion", "init.lua"),
                  encoding="utf-8") as f:
            motion = f.read()

        def level(text, dry_run):
            F = mr.Findings()
            mr.check_required({rel: text}, F, set(), dry_run)
            return [i["level"] for i in F.items if i["check"] == "readme-defaults"]
        self.assertEqual(level(motion, False), [])
        self.assertEqual(motion.count("female = 7.5"), 1)
        self.assertEqual(level(motion.replace("female = 7.5", "female = 5"), False), ["FAIL"])
        self.assertEqual(level(motion.replace("female = 7.5", "female = 5"), True), ["WARN"])
        self.assertEqual(level(motion.replace("HEIGHT_ZERO_CM", "HEIGHT_CM"), False), ["FAIL"])
        female, male = mr.README_HEIGHT_ZERO_CM
        r = " ".join(mr.gen_readme().decode().split())  # the game's bodies are 179 and 180 cm tall
        self.assertIn("(female V about %g cm, male V about %g cm)" % (179 + female, 180 + male), r)
        self.assertIn("(-%g and -%g give the game's height)" % (female, male), r)
        text = (Path(mr.__file__).resolve().parents[2] / "plugin" / "UTPP" / "cet" / "utpp_core" / "init.lua").read_text(encoding="utf-8")
        self.assertRegex(text, r"M\.DEFAULTS_REVISION\s*=\s*\d+")   # the line the check reads

    def test_readme_describes_the_figure_of_v(self):
        plugin = Path(mr.__file__).resolve().parents[2] / "plugin" / "UTPP"
        page = (plugin / "scripts" / "utpp_modsettings.reds").read_text(encoding="utf-8")
        r = " ".join(mr.gen_readme().decode().split())
        update = r[r.index("New defaults since 0.2.51"):r.index("New defaults since 0.2.0")]
        for kind, name in (("displayName", "Natural body proportions"), ("category", "Body: female V"), ("category", "Body: male V")):
            self.assertIn('ModSettings.%s", "%s"' % (kind, name), page)  # the names the player sees
            self.assertIn('"%s"' % name, update)
        for s in ("slimmer figure", "shoulders of both bodies", "bone lengths"):
            self.assertIn(s, update)
        # the stored values that an update does not keep (utpp_core ownShoulderWidth and the range of the two lean options)
        core = (plugin / "cet" / "utpp_core" / "init.lua").read_text(encoding="utf-8")
        self.assertIn("local function ownShoulderWidth(cm) return clamp(cm, 0, 5) end", core)
        self.assertIn("any other value you chose stays, except a shoulder width of the female V below 0: it becomes 0", r)
        motion = (plugin / "cet" / "utpp_motion" / "init.lua").read_text(encoding="utf-8")
        for key, name in (("mm.leanScale", "Body lean"), ("mm.leanHeadScale", "Head lean")):
            self.assertRegex(motion, r'key = "%s"[^\n]*max = 1[,.]' % key.replace(".", r"\."))
            self.assertIn('ModSettings.displayName", "%s' % name, page)
        self.assertIn('and "Body lean" or "Head lean" above 1, which becomes 1.', r)
        pack = r[r.index('"Game Animations" ='):r.index("V turns with the camera, as in the game")]
        self.assertIn("V has the height and figure of the game", pack)

    def test_help_names_every_skin_data_folder(self):
        out = io.StringIO()
        with mock.patch.object(sys, "argv", ["make_release.py", "--help"]), contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            mr.main()
        words = out.getvalue().replace(",", " ").split()
        for folder in mr.SKIN_SOURCE_DIR.values():
            self.assertIn(folder, words)

    def test_test_command_module_is_never_shipped(self):
        F = mr.Findings()
        mr.check_forbidden_names([mr.P_CET + "utpp_testcmd/init.lua"], True, F)
        self.assertEqual([i["check"] for i in F.items if i["level"] == "FAIL"], ["forbidden-file"])
        F = mr.Findings()
        mr.scan_text(mr.P_CET + "utpp_core/init.lua", 'local t = GetMod("utpp_testcmd")', F)
        self.assertTrue([i for i in F.items if i["check"] == "probe-name" and i["level"] == "FAIL"])

    def test_test_host_plugin_is_never_shipped(self):
        for rel in ("red4ext/plugins/UTPPTestHost/UTPPTestHost.dll", mr.P_DLL + "UTPPTestHost.dll"):
            F = mr.Findings()
            mr.check_forbidden_names([rel], True, F)
            self.assertEqual([i["check"] for i in F.items if i["level"] == "FAIL"], ["forbidden-file"], rel)
        for line in ('Game.UTPPTestBackgroundInput(true)', 'local s = Game.UTPPTestBackgroundInputStatus()'):
            F = mr.Findings()
            mr.scan_text(mr.P_CET + "utpp_core/init.lua", line, F)
            self.assertTrue([i for i in F.items if i["check"] == "probe-name" and i["level"] == "FAIL"], line)
        for p in ShipLists().all_paths():
            self.assertNotIn("utpptesthost", p)
        F = mr.Findings()   # the release plugin itself stays allowed
        mr.check_forbidden_names([mr.P_DLL + "UTPP.dll"], True, F)
        self.assertEqual([i for i in F.items if i["level"] == "FAIL"], [])

    def test_stage_dir_must_be_inside_the_project_stages(self):
        import contextlib
        import io
        out = mr.ROOT / "Build" / "work" / "release-tool-20261109" / "test-stage-dir-out"
        for stage in (str(mr.ROOT), str(mr.ROOT / "Build"), str(mr.ROOT / "Build" / "stages" / "a" / "b"), r"X:\elsewhere"):
            old = sys.argv
            sys.argv = ["make_release.py", "--code-tree", str(mr.ROOT / "Source"), "--dll", "x.dll", "--out", str(out),
                        "--stage-dir", stage, "--day-of-build", "melee=ship,car=ship"]
            buf = io.StringIO()
            try:
                with contextlib.redirect_stdout(buf):
                    rc = mr.main()
            finally:
                sys.argv = old
            self.assertEqual(rc, 2, stage)
            self.assertIn("--stage-dir", buf.getvalue())
            self.assertFalse(out.exists())


class DllAge(unittest.TestCase):
    def test_a_source_newer_than_the_dll_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            files = {"CMakeLists.txt": "add_library(UTPP SHARED\n  src/Main.cpp # entry\n  src/A.hpp)\ntarget_sources(UTPP PRIVATE src/world/B.cpp)\n"
                                       "# target_sources(UTPP PRIVATE src/Old.cpp)\nadd_executable(bench src/Bench.cpp)\n",
                     "src/Main.cpp": '#include "A.hpp"\n', "src/A.hpp": '#include "mm/Deep.hpp"\n', "src/mm/Deep.hpp": "",
                     "src/world/B.cpp": '#include "../A.hpp"\n', "src/Old.cpp": "", "src/Bench.cpp": "", "UTPP.dll": ""}
            for name, text in files.items():
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_text(text, encoding="utf-8")
                os.utime(root / name, (1000, 1000))
            self.assertEqual(sorted(p.name for p in mr.dll_sources(root)), ["A.hpp", "B.cpp", "Deep.hpp", "Main.cpp"])

            def levels(dry_run=False):
                F = mr.Findings()
                mr.check_dll_age(root, root / "UTPP.dll", F, dry_run)
                return [(i["check"], i["level"]) for i in F.items]
            self.assertEqual(levels(), [])
            for name in ("src/Old.cpp", "src/Bench.cpp"):   # not in the DLL
                os.utime(root / name, (2000, 2000))
            self.assertEqual(levels(), [])
            os.utime(root / "src/mm/Deep.hpp", (2000, 2000))
            self.assertEqual(levels(), [("stale-dll", "FAIL")])
            self.assertEqual(levels(True), [("stale-dll", "WARN")])
            os.utime(root / "UTPP.dll", (3000, 3000))
            self.assertEqual(levels(), [])

    def test_the_real_tree_is_covered(self):
        names = {p.name for p in mr.dll_sources(Path(mr.__file__).resolve().parents[2] / "plugin" / "UTPP")}
        for name in ("Main.cpp", "MotionDriver.cpp", "MotionPose.hpp", "FkHook.cpp", "LootHead.cpp"):
            self.assertIn(name, names)


class LocalRules(unittest.TestCase):
    def test_the_file_of_the_project_is_used_in_a_worktree(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            tool = root / "Build" / "wt" / "x" / "Source" / "tools" / "release"
            shared = root / "Source" / "tools" / "release" / "scan_needles.local.json"
            tool.mkdir(parents=True)
            shared.parent.mkdir(parents=True)
            shared.write_text("{}", encoding="utf-8")
            self.assertEqual(mr.local_rules_file(tool, root), shared)
            own = tool / shared.name
            own.write_text("{}", encoding="utf-8")
            self.assertEqual(mr.local_rules_file(tool, root), own)


class ChooserTransform(unittest.TestCase):
    PAIRS = [('"licence": "old header text",', '"licence": "%s",' % mr.LICENCE_NEUTRAL),
             ('"generator": "old generator text",', '"generator": "UTPP data tools",')]

    def setUp(self):
        self._saved = (mr.CHOOSER_REPL, mr.CHOOSER_PRIOR)
        mr.CHOOSER_REPL, mr.CHOOSER_PRIOR = list(self.PAIRS), '"licence": "earlier neutral text",'

    def tearDown(self):
        mr.CHOOSER_REPL, mr.CHOOSER_PRIOR = self._saved

    def doc(self, pairs):
        return ("{\n" + "\n".join(" " + s for s in pairs) + '\n "format": 1\n}').encode("utf-8")

    def test_old_text_replaced(self):
        out = mr.xform_chooser(self.doc([o for o, _ in mr.CHOOSER_REPL])).decode("utf-8")
        for old, new in mr.CHOOSER_REPL:
            self.assertEqual(out.count(new), 1)
            self.assertNotIn(old, out)

    def test_already_neutral_is_kept(self):
        neutral = self.doc([n for _, n in mr.CHOOSER_REPL])
        self.assertEqual(mr.xform_chooser(neutral), neutral)
        # the database label follows the shipped file name (no work names of bakes)
        lab = mr.xform_chooser(neutral.replace(b'"format"', b'"database_file": "work9.utppmm", "format"', 1), 'x/utpp_motion_woman.chooser.json')
        self.assertIn(b'"database_file": "utpp_motion_woman.utppmm"', lab)
        self.assertNotIn(b'work9', lab)

    def test_unknown_text_fails(self):
        with self.assertRaises(ValueError):
            mr.xform_chooser(self.doc(['"licence": "something else",']))


class SkinHelperAudit(unittest.TestCase):
    """Skin helper data: seven files under skin_helpers, mode.txt, hashes = the DLL's approved table, DLL carries the hashes."""

    @staticmethod
    def h(seed):
        import hashlib
        return hashlib.sha256(seed.encode()).hexdigest()

    def setUp(self):
        self.hash = {(b, f): self.h(b + f) for b in mr.SKIN_BUNDLES for f in mr.SKIN_BUNDLE_FILES}
        self.table = {b: (self.hash[(b, "program.ir")], self.hash[(b, "binding.dat")]) for b in mr.SKIN_BUNDLES}
        self.shipped = {mr.P_SKIN + b + "/" + f: self.hash[(b, f)] for b, f in self.hash}
        self.shipped[mr.SKIN_MODE_REL] = self.h("mode")
        self.shipped[mr.DLL_REL] = self.h("dll")
        self.dll = b"MZ..." + b"".join(x.encode() + b"\0" for x in self.hash.values())

    def audit(self, shipped=None, mode=mr.SKIN_MODE_BYTES, table=None, err=None, dll=None):
        F = mr.Findings()
        mr.check_skin_helpers(self.shipped if shipped is None else shipped, mode, self.table if table is None else table, err,
                              self.dll if dll is None else dll, F)
        return F

    def fails(self, F, check=None):
        return [i for i in F.items if i["level"] == "FAIL" and (check is None or i["check"] == check)]

    def header(self, *entries):
        return "namespace x {\ninline constexpr std::array<Approved,%d> kApproved{{\n%s}};\n}\n" % (len(entries), "".join(entries))

    @staticmethod
    def entry(body, prog, bind, trailer="40, 0, 619, 113, 0x9623ba2b1bcfdbbdull"):
        return '    {kBody%s,\n     "%s",\n     "%s",\n     %s},\n' % (body, prog, bind, trailer)

    def test_good_package_passes(self):
        self.assertEqual(self.fails(self.audit()), [])
        self.assertEqual(len(mr.SKIN_RELS), 7)
        self.assertEqual(mr.SKIN_MODE_BYTES, b"APPLY\n")

    def test_missing_and_extra_files(self):
        s = dict(self.shipped)
        del s[mr.P_SKIN + "woman/binding.dat"]
        F = self.audit(s)
        self.assertEqual([i["file"] for i in self.fails(F, "skin-helpers-set")], [mr.P_SKIN + "woman/binding.dat"])
        s = dict(self.shipped)
        del s[mr.SKIN_MODE_REL]
        self.assertEqual(len(self.fails(self.audit(s, mode=None), "skin-helpers-set")), 1)
        for extra in (mr.P_SKIN + "notes.txt", mr.P_SKIN + "man/expected.txt", mr.P_SKIN + "child/program.ir", mr.P_SKIN.upper() + "MAN/EXTRA.IR"):
            s = dict(self.shipped)
            s[extra] = self.h(extra)
            self.assertEqual([i["file"] for i in self.fails(self.audit(s), "skin-helpers-set")], [extra], extra)

    def test_mode_must_be_exact(self):
        for bad in (b"APPLY\r\n", b"APPLY", b"OFF\n", b"\xef\xbb\xbfAPPLY\n", b"APPLY\n\n", b"", b"apply\n"):
            F = self.audit(mode=bad)
            self.assertEqual(len(self.fails(F, "skin-helpers-mode")), 1, bad)

    def test_wrong_hash_and_body_swap(self):
        s = dict(self.shipped)
        s[mr.P_SKIN + "man/program.ir"] = self.h("other")
        F = self.audit(s)
        self.assertEqual([i["file"] for i in self.fails(F, "skin-helpers-hash")], [mr.P_SKIN + "man/program.ir"])
        self.assertIn(self.hash[("man", "program.ir")], self.fails(F, "skin-helpers-hash")[0]["detail"])
        # the man bundle in the woman folder (and vice versa) is approved for the other body only: not "any approved hash"
        s = dict(self.shipped)
        for f in mr.SKIN_BUNDLE_FILES:
            s[mr.P_SKIN + "man/" + f], s[mr.P_SKIN + "woman/" + f] = self.shipped[mr.P_SKIN + "woman/" + f], self.shipped[mr.P_SKIN + "man/" + f]
        self.assertEqual(len(self.fails(self.audit(s), "skin-helpers-hash")), 4)
        # the woman's two bundles are of the same body, but each belongs to its own folder
        s = dict(self.shipped)
        for f in mr.SKIN_BUNDLE_FILES:
            s[mr.P_SKIN + "woman_mesh/" + f] = self.shipped[mr.P_SKIN + "woman/" + f]
        self.assertEqual(sorted(i["file"] for i in self.fails(self.audit(s), "skin-helpers-hash")),
                         sorted(mr.P_SKIN + "woman_mesh/" + f for f in mr.SKIN_BUNDLE_FILES))

    def test_dll_must_contain_every_approved_hash(self):
        for key, hx in self.hash.items():
            F = self.audit(dll=self.dll.replace(hx.encode(), b"0" * 64))
            self.assertEqual(len(self.fails(F, "skin-helpers-dll")), 1, key)
            self.assertIn(hx, self.fails(F, "skin-helpers-dll")[0]["detail"])
        F = self.audit(dll=b"MZ old dll")
        self.assertEqual(len(self.fails(F, "skin-helpers-dll")), 6)
        # upper-case spelling is not the compiled literal
        self.assertEqual(len(self.fails(self.audit(dll=self.dll.upper()), "skin-helpers-dll")), 6)

    def test_unreadable_table_fails_clearly(self):
        F = self.audit(table={}, err="table kApproved not found")
        f = self.fails(F, "skin-helpers-hash")
        self.assertEqual(len(f), 1)
        self.assertIn("cannot read the approved hashes", f[0]["detail"])
        self.assertIn("kApproved", f[0]["detail"])

    def test_header_parser(self):
        p, b = self.table["man"], self.table["woman"]
        m = self.table["woman_mesh"]
        mesh = "76, 0, 619, 149, 0xd6940ae390b64977ull, Variant::MeshLengths"
        both = self.entry("Woman", *b) + self.entry("Woman", *m, trailer=mesh)
        good = self.header(self.entry("Man", *p), both)
        self.assertEqual(mr.parse_approved_table(good), (self.table, None))
        # comments inside the block (even with hashes) and order do not matter
        noisy = self.header("    // {kBodyMan, \"%s\", \"%s\"},\n" % (self.h("c1"), self.h("c2")), both, self.entry("Man", *p))
        self.assertEqual(mr.parse_approved_table(noisy), (self.table, None))
        bad = {
            "empty": "",
            "no table": "int x = 1;",
            "empty table": self.header(),
            "missing woman": self.header(self.entry("Man", *p), self.entry("Woman", *m, trailer=mesh)),
            "missing woman_mesh": self.header(self.entry("Man", *p), self.entry("Woman", *b)),
            "duplicate man": self.header(self.entry("Man", *p), self.entry("Man", *b), both),
            "two rig-length woman entries": self.header(self.entry("Man", *p), both, self.entry("Woman", *m)),
            "mesh lengths for the man": self.header(self.entry("Man", *p), both, self.entry("Man", *m, trailer=mesh)),
            "unknown variant": self.header(self.entry("Man", *p), both, self.entry("Woman", *m, trailer="Variant::Other")),
            "unknown body": self.header(self.entry("Man", *p), both, self.entry("Child", *b)),
            "short hash": self.header(self.entry("Man", p[0][:60], p[1]), both),
            "upper-case hash": self.header(self.entry("Man", p[0].upper(), p[1]), both),
            "garbled": "constexpr x kApproved{{ {kBodyMan, 1, 2}, {kBodyWoman} }};",
        }
        for name, text in bad.items():
            table, err = mr.parse_approved_table(text)
            self.assertTrue(err, name)
            self.assertEqual(table, {}, name)

    def test_real_header_parses_into_every_bundle(self):
        tree = Path(mr.__file__).resolve().parents[2]   # the code tree this tool belongs to
        hpp = tree / "plugin" / "UTPP" / mr.native(mr.SKIN_HEADER_SUB)
        if not hpp.is_file():
            self.skipTest("no code tree")
        table, err = mr.load_approved_table(tree)
        self.assertIsNone(err)
        self.assertEqual(sorted(table), sorted(mr.SKIN_BUNDLES))
        for pair in table.values():
            self.assertTrue(all(len(x) == 64 for x in pair))
        table, err = mr.load_approved_table(mr.ROOT / "Source" / "nope")
        self.assertTrue(err)

    def test_plan_ships_exactly_the_seven_files(self):
        import argparse
        a = argparse.Namespace(game=r"X:\nogame", code_tree=r"X:\notree", dll=r"X:\none.dll", dry_run=False, nue=True,
                               dayof={"melee": "skip", "car": "skip"}, data_roots=[r"X:\nodata"], skin_data_root=r"X:\noskin")
        ents = mr.build_plan(a, [])
        skin = {e.rel: e for e in ents if e.rel.startswith(mr.P_SKIN)}
        self.assertEqual(set(skin), set(mr.SKIN_RELS))
        self.assertEqual(skin[mr.SKIN_MODE_REL].data, b"APPLY\n")
        self.assertEqual(skin[mr.SKIN_MODE_REL].kind, "gen")
        for rel, e in skin.items():
            if rel != mr.SKIN_MODE_REL:
                self.assertEqual(e.kind, "skin")
                self.assertIsNone(e.expect_sha)   # not pinned here: the DLL's table is the pin
        self.assertEqual(skin[mr.P_SKIN + "woman/program.ir"].src.parent.name, "body_helper_woman")
        self.assertEqual(skin[mr.P_SKIN + "man/binding.dat"].src.parent.name, "body_helper_man")
        self.assertEqual(skin[mr.P_SKIN + "woman_mesh/binding.dat"].src.parent.name, "body_helper_woman_mesh")
        # the default source folder is the project's Build\test-data
        a.skin_data_root = None
        ents = mr.build_plan(a, [])
        self.assertEqual(next(e for e in ents if e.rel == mr.P_SKIN + "man/program.ir").src,
                         mr.ROOT / "Build" / "test-data" / "body_helper_man" / "program.ir")
        del a.skin_data_root   # tests of other classes build the plan without the option
        mr.build_plan(a, [])

    def test_old_folder_name_is_refused_everywhere(self):
        old = mr.P_DLL + mr.OLD_SKIN_FOLDER + "/man/program.ir"
        for rel in (old, old.upper(), mr.P_DLL + "x/" + mr.OLD_SKIN_FOLDER + ".txt"):
            F = mr.Findings()
            mr.check_forbidden_names([rel], True, F)
            self.assertEqual([i["check"] for i in F.items if i["level"] == "FAIL"], ["forbidden-file"], rel)
        F = mr.Findings()
        mr.check_forbidden_names(mr.SKIN_RELS, True, F)
        self.assertEqual(F.items, [])   # the new layout passes the name rules
        for text in ("local p = 'helper_candidate/mode.txt'", "-- was helper_candidate", "// helper_candidate"):
            F = mr.Findings()
            mr.scan_text(mr.P_REDS + "x.reds", text, F)
            self.assertEqual([i["check"] for i in F.items if i["level"] == "FAIL"], ["legacy-name"], text)   # comments fail too
        F = mr.Findings()
        mr.scan_text(mr.P_REDS + "x.reds", "let dir = skin_helpers;", F)
        self.assertEqual([i for i in F.items if i["level"] in ("FAIL", "WARN")], [])
        # binary scan: the data files and the DLL are checked for the old name in ASCII and UTF-16
        with tempfile.TemporaryDirectory() as d:
            for enc in ("ascii", "utf-16le"):
                p = Path(d) / ("f_" + enc)
                p.write_bytes(b"..." + mr.OLD_SKIN_FOLDER.encode(enc) + b"...")
                hits = mr.pass_file(p, True, utf16=True)[2]
                self.assertEqual({h[0] for h in hits}, {"legacy-name"}, enc)
            F = mr.Findings()
            p = Path(d) / "UTPP.dll"
            p.write_bytes(b"MZ" + mr.OLD_SKIN_FOLDER.encode() + b"\0")
            mr.scan_dll(p, F, mr.DLL_REL, False)
            self.assertTrue([i for i in F.items if i["check"] == "legacy-name"])

    def test_texts_mention_the_data_and_stay_truthful(self):
        r = mr.gen_readme().decode()
        n = mr.gen_notices([]).decode()
        self.assertIn("skin_helpers", r)
        self.assertIn("mode.txt", r)
        self.assertIn("skin helper data", n)
        self.assertLess(n.index("skin helper data"), n.index("== Open-source code"))
        self.assertGreater(n.index("skin helper data"), n.index("== Content derived from Cyberpunk 2077 =="))
        self.assertNotIn(mr.OLD_SKIN_FOLDER, r + n)
        self.assertNotIn("{", r)


class PoseWriteStage(unittest.TestCase):
    """The early pose write stage is built into the DLL: the DLL must contain its load line, and no early pose file of any name
    ships (such a file can only switch the stage off)."""

    def setUp(self):
        import argparse
        self.args = argparse.Namespace(game=r"X:\nogame", code_tree=r"X:\notree", dll=r"X:\none.dll", dry_run=False, nue=True,
                                       dayof={"melee": "skip", "car": "skip"}, data_roots=[r"X:\nodata"], skin_data_root=r"X:\noskin")

    def test_plan_and_readme_have_no_early_pose_file(self):
        rels = {e.rel for e in mr.build_plan(self.args, [])}
        self.assertFalse([r for r in rels if "early-pose" in r.lower() or "early_pose" in r.lower()])
        for melee in (True, False):
            self.assertNotIn("early-pose", mr.gen_readme(melee).decode())

    def test_every_early_pose_name_fails(self):
        for name in (mr.EARLY_POSE_REL, mr.P_DLL + "early-pose-experiment.txt", mr.P_DLL + "data/utpp_early_pose.txt"):
            F = mr.Findings()
            mr.check_required({}, F, {name})
            self.assertEqual([i["file"] for i in F.items if i["check"] == "forbidden-file"], [name], name)

    def test_dll_must_contain_the_built_in_stage(self):
        F = mr.Findings()
        mr.check_pose_stage(b"\x00MZ..." + mr.POSE_STAGE_MARKER + b"%s catalogValid=%d\x00", F)
        self.assertEqual(F.items, [])
        for dll in (b"MZ UTPP early pose experiment: owner=Mapping catalogValid=%d\x00", None):  # older DLL / no DLL
            F = mr.Findings()
            mr.check_pose_stage(dll, F)
            self.assertEqual([(i["level"], i["check"]) for i in F.items], [("FAIL", "pose-stage")])

    def test_early_pose_options_are_gone(self):
        argv = sys.argv
        try:   # refused by the argument parser before anything is read or written
            sys.argv = ["make_release.py", "--code-tree", r"X:\notree", "--dll", r"X:\none.dll", "--out", r"X:\noout",
                        "--early-pose", "switch.txt"]
            with self.assertRaises(SystemExit) as cm, contextlib.redirect_stderr(io.StringIO()):
                mr.main()
            self.assertEqual(cm.exception.code, 2)
        finally:
            sys.argv = argv


class ScriptLayout(unittest.TestCase):
    """The scripts ship next to the DLL; the place where older versions kept them holds one file without code per script."""
    DLL = b"\x00MZ..." + mr.SCRIPTS_MARKER + b"\\plugins\\UTPP\\scripts added to the script compilation\x00"

    def plan(self, nue=True):
        import argparse
        a = argparse.Namespace(game=r"X:\nogame", code_tree=r"X:\notree", dll=r"X:\none.dll", dry_run=False, nue=nue, dayof={},
                               data_roots=[r"X:\nodata"])
        return mr.build_plan(a, [])

    def test_places(self):
        self.assertEqual(mr.P_REDS, "red4ext/plugins/UTPP/scripts/")
        self.assertEqual(mr.P_REDS_OLD, "r6/scripts/UTPP/")
        self.assertNotIn(b"native func", mr.SCRIPT_STUB)
        self.assertNotIn(b"func ", mr.SCRIPT_STUB)
        self.assertTrue(mr.SCRIPT_STUB.startswith(b"//"))
        for line in mr.SCRIPT_STUB.splitlines():
            self.assertTrue(line.startswith(b"//"), line)

    def test_plan_has_one_empty_file_per_script(self):
        for nue in (True, False):
            ents = self.plan(nue)
            scripts = {e.rel[len(mr.P_REDS):] for e in ents if e.rel.startswith(mr.P_REDS)}
            old = {e.rel[len(mr.P_REDS_OLD):]: e for e in ents if e.rel.startswith(mr.P_REDS_OLD)}
            self.assertIn("utpp.reds", scripts)
            self.assertEqual("utpp_reload_gate.reds" in scripts, nue)
            self.assertEqual(scripts, set(old))
            for name, e in old.items():
                self.assertEqual((e.kind, e.data), ("gen", mr.SCRIPT_STUB), name)
            self.assertFalse([e.rel for e in ents if e.rel.lower().startswith("r6/scripts/") and not e.rel.startswith(mr.P_REDS_OLD)])
            self.assertTrue(all(e.rel.endswith(".reds") for e in ents if e.rel.startswith(mr.P_REDS)))

    def good(self):
        return {mr.P_REDS + "utpp.reds": b"native func UTPPGetStatus() -> String;\n", mr.P_REDS + "utpp_body.reds": b"// body\n",
                mr.P_REDS_OLD + "utpp.reds": mr.SCRIPT_STUB, mr.P_REDS_OLD + "utpp_body.reds": mr.SCRIPT_STUB}

    def checks(self, files, dll=None):
        F = mr.Findings()
        mr.check_script_layout(files, self.DLL if dll is None else dll, F)
        return [(i["level"], i["check"], i["file"]) for i in F.items]

    def test_good_layout_passes(self):
        self.assertEqual(self.checks(self.good()), [])

    def test_dll_must_add_the_scripts(self):
        F = mr.Findings()
        mr.check_script_layout(self.good(), b"MZ an older build", F)
        self.assertEqual([(i["level"], i["check"], i["file"]) for i in F.items], [("FAIL", "script-layout", mr.DLL_REL)])
        F = mr.Findings()
        mr.check_script_layout(self.good(), None, F)
        self.assertEqual([(i["level"], i["check"], i["file"]) for i in F.items], [("FAIL", "script-layout", mr.DLL_REL)])

    def test_missing_extra_and_wrong_files(self):
        files = self.good()
        del files[mr.P_REDS_OLD + "utpp_body.reds"]
        self.assertEqual(self.checks(files), [("FAIL", "script-layout", mr.P_REDS_OLD + "utpp_body.reds")])
        files = self.good()
        files[mr.P_REDS_OLD + "utpp_old.reds"] = mr.SCRIPT_STUB
        self.assertEqual(self.checks(files), [("FAIL", "script-layout", mr.P_REDS_OLD + "utpp_old.reds")])
        files = self.good()
        files[mr.P_REDS_OLD + "utpp.reds"] = b"native func UTPPGetStatus() -> String;\n"   # a real script at the old place
        self.assertEqual(self.checks(files), [("FAIL", "script-layout", mr.P_REDS_OLD + "utpp.reds")])
        files = self.good()
        files["r6/scripts/other/x.reds"] = b"// x\n"
        self.assertEqual(self.checks(files), [("FAIL", "script-layout", "r6/scripts/other/x.reds")])
        self.assertEqual(self.checks({}), [("FAIL", "script-layout", mr.P_REDS)])

    def test_readme_names_the_new_place(self):
        text = " ".join(mr.gen_readme(True).decode().split())
        self.assertIn("red4ext\\plugins\\UTPP\\scripts\\utpp_reload_gate.reds", text)
        self.assertNotIn("r6\\scripts\\UTPP\\utpp_", text)   # no script is named at the old place
        self.assertIn("The game scripts of the mod are in red4ext\\plugins\\UTPP\\scripts (older versions kept them in "
                      "r6\\scripts\\UTPP; the files there are now empty and that folder may be deleted).", text)
        self.assertIn("They are loaded only together with UTPP.dll", text)


if __name__ == "__main__":
    unittest.main(verbosity=2)
