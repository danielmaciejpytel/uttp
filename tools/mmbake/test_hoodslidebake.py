"""Tests of hoodslidebake.py: helpers always; the full bake (both bodies, temporary folder) when the player animation set is unbundled.

usage: python -I test_hoodslidebake.py [--root <project>]
"""
import json
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hoodslidebake as H  # noqa: E402

FAILS = []


def expect(ok, what):
    print(("ok   " if ok else "FAIL ") + what)
    if not ok:
        FAILS.append(what)


def test_helpers():
    ix = {"Hips": 0, "LeftFoot": 1, "RightFoot": 2}
    W = np.zeros((6, 3, 3))
    W[:, 1, 0] = [0.0, -0.2, -0.4, -0.4, -0.05, 0.0]
    W[:, 2, 0] = [0.0, -0.1, -0.3, -0.3, 0.0, 0.0]
    lab, m, x = H.side_of(W, ix)
    expect(lab == "L" and m < -0.2 and abs(x[2] + 0.35) < 1e-12, "side_of: feet left of the hips = L")
    lab2, m2, _ = H.side_of(-W, ix)
    expect(lab2 == "R" and abs(m + m2) < 1e-12, "side_of: mirrored = R, same magnitude")
    W2 = np.zeros((4, 3, 3))
    W2[:, 1, 0] = [0.3, -0.3, 0.3, -0.3]
    W2[:, 2, 0] = W2[:, 1, 0]
    expect(H.side_of(W2, ix)[0] == "?", "side_of: swing to both sides = ?")
    expect(H.side_of(np.zeros((3, 3, 3)), ix)[0] == "?", "side_of: no frame past the latch distance = ?")
    dz = H.warp_dz(12, (2, 4, "LeftHand"), (8, 10, "LeftFoot"), -0.3)
    expect(dz[2] == 0 and abs(dz[3] + 0.15) < 1e-12 and all(dz[4:9] == -0.3) and abs(dz[9] + 0.15) < 1e-12 and dz[10] == 0 and dz[11] == 0,
           "warp_dz: ramp over FrontLedge, hold, ramp back over BackFloor")
    p = np.zeros((5, 3))
    p[:, 1] = [0, 0.1, 0.2, 0.3, 0.4]
    expect(np.allclose(H.speed(p), 3.0), "speed: 0.1 m per 30 fps frame = 3 m/s")


def montage_text(side=True):
    lines = ["M HoodSlide_x x 0.033333 1.000000 0.150000 SmoothStep 0.250000 SmoothStep 1 -1.000000 Vault 30.000000 2 0"]
    if side:
        lines.append("SIDE L")
    lines += ["SEC Default 0.000000 -",
              "W FrontLedge 0.000000 0.000000 0 0 RootMotionModifier_SkewWarp 1 1 0 1 DEFAULT 1.000000 BONE attach LeftHand 0.1 0.2 0.9 0.0",
              "R 0.000000 0.000000 0.000000 0.000000", "R 0.000000 0.100000 0.000000 0.000000", "C Distance_From_Ledge -",
              "P 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 1.000000",
              "P 0.000000 0.000000 0.000000 0.000000 0.000000 0.000000 1.000000", "E"]
    return "\n".join(["utpp-traversal 2", "RIG r 0x0000000000000000 1", "POSEBONES 1 Root", "COUNT 1"] + lines + ["END", ""])


def test_parser():
    t = montage_text()
    m = H.parse_hoodslide(t)["montages"][0]
    expect(m["side"] == "L" and m["frames"] == 2 and m["windows"][0]["contact"] == "LeftHand", "parser: SIDE, frames, W contact")
    s = H.strip_side(t)
    expect("SIDE" not in s and s == montage_text(side=False) and H.parse_hoodslide(s)["montages"][0]["side"] is None,
           "strip_side: the file without SIDE lines (old grammar) parses, side unknown")
    bad = t.replace("SIDE L", "SIDE X")
    try:
        H.parse_hoodslide(bad)
        expect(False, "parser rejects SIDE X")
    except ValueError:
        expect(True, "parser rejects SIDE X")


def fk_positions(MC, par, pose, nb):
    P = np.array(pose, dtype=float).reshape(len(pose), nb, 7)
    return MC.fk_world(par, P[..., :3], P[..., 3:])[:, :, :3, 3]


def test_bake(root):
    src = os.path.join(root, "Extracted", "game", "player-anims", "glb", "base", "animations", "player", "female", "body",
                       "player_exploration.anims.glb")
    if not os.path.isfile(src) or not os.path.isdir(os.path.join(root, *H.MELEE_WORK.split("/"))):
        print("skip bake: player animation set / player rig work area not found")
        return
    AG, MC, NR = H._libs(root)
    with tempfile.TemporaryDirectory() as tmp:
        texts = {}
        for body in ("woman", "man"):
            rep = H.bake_body(root, body, tmp, fixture_dir=tmp)
            expect(len(rep["montages"]) == 2 * len(H.CLIPS), "%s: every clip measured, native and mirror" % body)
            # pairs: opposite side, mirrored root path, same windows and frames
            ok_pair = True
            for clip in H.CLIPS:
                a, b = rep["montages"]["HoodSlide_" + clip], rep["montages"]["HoodSlide_mirror_" + clip]
                ok_pair &= {"L": "R", "R": "L", "?": "?"}[a["side"]] == b["side"] and abs(a["side_mean_m"] + b["side_mean_m"]) < 1e-3
                ok_pair &= a["frames"] == b["frames"] and abs(a["root_disp"][0] + b["root_disp"][0]) < 1e-3
                ok_pair &= abs(a["root_disp"][1] - b["root_disp"][1]) < 1e-3
            expect(ok_pair, "%s: native / mirror pairs: opposite side, root x -> -x, same frames" % body)
            expect(all(not v["errors"] for k, v in rep["montages"].items() if k not in rep["missing"]) and
                   all(rep["montages"][k]["errors"] for k in rep["missing"]), "%s: written montages pass every gate, missing ones list why" % body)
            eq_mirrors = [rep["montages"]["HoodSlide_mirror_" + c] for c in H.CLIPS if c.endswith("_equipped")]
            expect(all("helpers" in m for m in eq_mirrors), "%s: hand helper distances reported for every _equipped mirror" % body)
            expect(all("HoodSlide_mirror_" + c in rep["missing"] for c in H.CLIPS if c.endswith("_equipped")
                       if rep["montages"]["HoodSlide_mirror_" + c].get("frontledge", {}).get("hand") == "RightHand"),
                   "%s: an _equipped mirror planting the weapon hand is not written" % body)
            path = os.path.join(tmp, "utpp_hoodslide_%s.utpptrav" % body)
            if rep["file"] is None:
                expect(not os.path.isfile(path), "%s: no montage passed -> no file" % body)
                continue
            data = open(path, "rb").read()
            texts[body] = data
            expect(rep["file"]["bytes"] == len(data) and b"\r" not in data, "%s: report lists the file size, LF line ends" % body)
            parsed = H.parse_hoodslide(data.decode("ascii"))
            names = [m["name"] for m in parsed["montages"]]
            expect(names == [k for k in rep["montages"] if k not in rep["missing"]], "%s: file = the montages that passed, in order" % body)
            expect(len(parsed["bones"]) == 73 and parsed["bones"][:3] == ["Root", "Trajectory", "Hips"], "%s: 73 pose bones" % body)
            P = NR.Player(body)
            par = P.par[:73]
            ix = {n: i for i, n in enumerate(parsed["bones"])}
            ok_w = ok_side = ok_root = True
            for m in parsed["montages"]:
                tg = [w["target"] for w in m["windows"]]
                ok_w &= tg == ["FrontLedge", "BackFloor"] and m["action"] == "Vault"
                ok_w &= m["windows"][0]["contact"] in ("LeftHand", "RightHand") and m["windows"][1]["contact"] == "Root"
                Wp = fk_positions(MC, par, m["pose"], 73)
                ok_side &= H.side_of(Wp, ix)[0] == m["side"]
                pz = np.array(m["pose"]).reshape(m["frames"], 73, 7)
                ok_root &= bool(np.allclose(pz[:, 0, :3], 0.0) and np.allclose(np.abs(pz[:, 0, 6]), 1.0))
                # FrontLedge offset = the contact hand of the written pose at the end frame
                w = m["windows"][0]
                ok_w &= bool(np.allclose(Wp[w["end_frame"], ix[w["contact"]]], w["offset"], atol=2e-6))
            expect(ok_w, "%s: W FrontLedge (hand, offset = FK hand at the end frame) and W BackFloor (Root) in every montage" % body)
            expect(ok_side, "%s: SIDE = the side re-measured on the written pose" % body)
            expect(ok_root, "%s: Root identity on every frame" % body)
            by = {m["name"]: m for m in parsed["montages"]}
            ok_r = True
            for nm, m in by.items():
                mate = by.get(nm.replace("HoodSlide_mirror_", "HoodSlide_") if "_mirror_" in nm else nm.replace("HoodSlide_", "HoodSlide_mirror_"))
                if mate is not None:
                    ra, rb = np.array(m["root"]), np.array(mate["root"])
                    ok_r &= bool(np.allclose(ra[:, 0], -rb[:, 0], atol=2e-6) and np.allclose(ra[:, 1], rb[:, 1], atol=2e-6))
            expect(ok_r, "%s: R lines of a pair: x -> -x, y equal" % body)
            fx = json.loads(open(os.path.join(tmp, "hoodslide_mirror_pose_%s.json" % body), "rb").read())
            expect(len(fx["bones"]) == 73 and len(fx["native"]) == 73 and len(fx["mirror"]) == 73 and fx["clip"] == "vault_100cm_idle",
                   "%s: mirror parity fixture (73 bones, one frame)" % body)
        if "woman" in texts:
            H.bake_body(root, "woman", tmp)
            expect(open(os.path.join(tmp, "utpp_hoodslide_woman.utpptrav"), "rb").read() == texts["woman"], "deterministic: the same bytes twice")


def main():
    root = None
    if "--root" in sys.argv:
        root = sys.argv[sys.argv.index("--root") + 1]
    test_helpers()
    test_parser()
    try:
        root = H.project_root(root)
    except SystemExit:
        print("skip bake: project root not found")
        root = None
    if root:
        test_bake(root)
    print("%d failure(s)" % len(FAILS))
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
