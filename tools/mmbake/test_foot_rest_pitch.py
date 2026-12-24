"""Tests of foot_rest_pitch.py (feet of retargeted clips turned to the resting pitch of the rig).

python test_foot_rest_pitch.py [--db DB.utppmm]
Synthetic rig (raised heel, 42.7 deg) with a database and a montage file (no project data): a planted foot gets the resting
pitch, the toe keeps its rotation in the model, the ankle and all other bones keep their bytes, the search sections stay
identical; the ankle of a raised foot in contact follows the ball within its limits; a joined clip keeps its right feet; a flat rig, corrected input, a montage file without poses and a foreign rig are refused. With --db the invariants are
checked on a real database as well. Every check prints passed / FAILED; exit 0 only if nothing failed.
"""
from __future__ import annotations

import argparse
import math
import os
import struct
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import append_unindexed_clips as A  # noqa: E402
import foot_rest_pitch as F  # noqa: E402

RESULTS = []
BONES = ["Root", "Hips"] + [s + b for s in ("Left", "Right") for b in ("UpLeg", "Leg", "Foot", "Heel", "ToeBase")]
PARENTS = [-1, 0, 1, 2, 3, 4, 5, 1, 7, 8, 9, 10]
ESZ = {"STRS": 1, "BONE": 16, "RIGR": 28, "CLIP": 32, "CLP2": 32, "FFLG": 4, "SCHM": 32, "SCHC": 76, "NORM": 32, "NRMV": 4,
       "DBAS": 96, "DENT": 32, "DROW": 20, "DFEA": 4, "DBOX": 4, "CRVN": 8, "CURV": 8, "EVNT": 24, "RTZ_": 8, "ROOT": 16, "CONT": 8}


def check(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(("passed " if ok else "FAILED ") + name + (" " + str(info) if info != "" else ""))


def raises(fn, text=""):
    try:
        fn()
    except SystemExit as e:
        return text in str(e)
    return False


def rx(deg):
    h = math.radians(deg) / 2
    return np.array([math.sin(h), 0, 0, math.cos(h)])


def rig_rest(pitch):
    """Local rest pose; the foot looks along +y, the ankle -> ball segment points `pitch` deg down; odd bone axes on purpose."""
    rest = np.zeros((len(BONES), 7))
    rest[:, 6] = 1
    rest[1, :3] = (0, 0, 0.95)
    foot_len, r = 0.15, math.radians(pitch)
    ball = np.array([0, foot_len * math.cos(r), foot_len * math.sin(r)])
    for u, x in ((2, -0.1), (7, 0.1)):
        k = u + 1
        rest[u, :3] = (x, 0, -0.04)
        rest[k, :3] = (0, 0, -0.42)
        rest[k + 1, :3] = (0, 0, -0.38)
        qf = np.array([0.5, 0.5, 0.5, 0.5]) if x < 0 else F.qnorm(np.array([0.1, -0.7, 0.2, 0.68]))
        rest[k + 1, 3:7] = qf
        rest[k + 2, :3] = F.qrot(F.qconj(qf), ball * 0.4)
        rest[k + 2, 3:7] = F.qnorm(np.array([0.05, 0.1, -0.02, 0.99]))
        q_heel = F.qmul(qf, rest[k + 2, 3:7])
        rest[k + 3, :3] = F.qrot(F.qconj(q_heel), ball * 0.6)
        rest[k + 3, 3:7] = F.qconj(q_heel)          # the toe rests flat in the model
    return rest


def poses(rest, foot_pitches, yaw=25.0, knee=0.0):
    """Frames whose feet point `p` deg down (the way the retarget writes them), turned by a yaw at the hips; toes flat."""
    rig = F.Rig(BONES, PARENTS, rest)
    out = np.repeat(rest[None], len(foot_pitches), 0)
    h = math.radians(yaw) / 2
    qy = np.array([0, 0, math.sin(h), math.cos(h)])
    out[:, 1, 3:7] = qy
    for side in F.SIDES:
        i = rig.index[side + "Foot"]
        out[:, i - 2, 3:7], out[:, i - 1, 3:7] = rx(knee * 0.5), rx(-knee)
        qf, base = rig.rest[i, 3:7], float(rig.foot_pitch(rig.rest, side))
        for f, p in enumerate(foot_pitches):
            turn = rx(p - base)
            out[f, i, 3:7] = F.qmul(rx(knee * 0.5), F.qmul(turn, qf))
            q_heel = F.qmul(F.qmul(turn, qf), rig.rest[i + 1, 3:7])
            out[f, i + 2, 3:7] = F.qconj(q_heel)
    return out


def database(rest, pose, contact, rig_hash=A.RIG_IDENTITY["player_woman_skeleton"], clip="Clip"):
    n, nb = pose.shape[:2]
    blob, offs = bytearray(b"\0"), {}
    for s in BONES + [clip, "Curve"]:
        offs[s] = len(blob)
        blob += s.encode() + b"\0"
    while len(blob) % 4:
        blob += b"\0"
    data = {"STRS": bytes(blob), "BONE": b"".join(struct.pack("<IiII", offs[x], p, len(x), 0) for x, p in zip(BONES, PARENTS)),
            "RIGR": rest.astype("<f4").tobytes(), "CLIP": struct.pack("<IIIIIIQ", offs[clip], 0, n, 0, 0, 0, 0),
            "CLP2": struct.pack("<IIIIffII", 0, 0, 0, 0, 1.0, (n - 1) / 30.0, 0, 0), "FFLG": np.zeros(n, "<u4").tobytes(),
            "CRVN": struct.pack("<II", offs["Curve"], 0), "CURV": np.zeros((n, 2), "<f4").tobytes(),
            "RTZ_": np.zeros((n, 2), "<f4").tobytes(), "POSE": pose.astype("<f4").tobytes(),
            "ROOT": np.zeros((n, 4), "<f4").tobytes(), "CONT": np.asarray(contact, "<f4").tobytes(),
            "DFEA": np.arange(7, dtype="<f4").tobytes()}
    esz = dict(ESZ, POSE=28 * nb)
    order = ["STRS", "BONE", "RIGR", "CLIP", "CLP2", "FFLG", "SCHM", "SCHC", "NORM", "NRMV", "DBAS", "DENT", "DROW", "DFEA", "DBOX",
             "CRVN", "CURV", "EVNT", "RTZ_", "POSE", "ROOT", "CONT"]
    secs = [(s, len(data.get(s, b"")) // esz[s], esz[s], data.get(s, b"")) for s in order]
    hdr = dict(rig_hash=rig_hash, flags=0, num_frames=n, num_bones=nb, num_clips=1, num_schemas=0, num_channels=0, num_norms=0,
               num_databases=0, num_entries=0, num_rows=0, num_curves=1, num_events=0, fps=30, bound_sm_size=16, bound_lr_size=64,
               max_dims=0, dfea_floats=7, dbox_floats=0)
    return A.write_bytes(None, hdr, secs)


def angle(a, b):
    return np.degrees(2 * np.arccos(np.clip(np.abs(np.sum(np.asarray(a) * np.asarray(b), -1)), 0, 1)))


def invariants(tag, old, new, moved=False):
    """What must hold between a database and its corrected copy. moved: raised feet in contact may move the ankle."""
    a, b = A.Db(old), A.Db(new)
    rig = F.Rig.from_db(a)
    same = [s for s, *_ in a.sections if s != "POSE" and a.by_id[s] != b.by_id[s]]
    check(tag + ": every section except POSE identical", not same and len(old) == len(new), same)
    shape = (a.h["num_frames"], a.h["num_bones"], 7)
    pa, pb = (np.frombuffer(d.by_id["POSE"][3], "<f4").reshape(shape) for d in (a, b))
    touched = sorted(rig.names[i] for i in range(shape[1]) if not np.array_equal(pa[:, i], pb[:, i]))
    want = [s + b for s in F.SIDES for b in (("Foot", "Leg", "ToeBase", "UpLeg") if moved else ("Foot", "ToeBase"))]
    check(tag + ": only the feet%s and toes change" % (", legs" if moved else ""), touched == want, touched)
    check(tag + ": bone translations unchanged", np.array_equal(pa[..., :3], pb[..., :3]))
    step = max(1, shape[0] // 4000)
    worst = [0.0, 0.0]
    for side in F.SIDES:
        (fa, _), (fb, _) = rig.world(pa[::step], side + "Foot"), rig.world(pb[::step], side + "Foot")
        worst[0] = max(worst[0], float(np.abs(fa - fb).max()))
        worst[1] = max(worst[1], float(angle(rig.world(pa[::step], side + "ToeBase")[1], rig.world(pb[::step], side + "ToeBase")[1]).max()))
    check(tag + ": the ankle %s (m) and the toe keeps its rotation in the model (deg)" % ("moves 3 cm at most" if moved else "stays"),
          worst[0] < (F.ANKLE_MOVE_MAX + 1e-5 if moved else 1e-6) and worst[1] < 0.1, worst)
    return rig, pa, pb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--db", default="")
    a = ap.parse_args()
    raised, flat = rig_rest(-42.7), rig_rest(-24.5)
    pitches = [F.SOURCE_REST_PITCH_DEG] * 12 + [-50.0, -65.0, -10.0]
    contact = [[1, 1]] * 6 + [[0, 0]] * 9
    old = database(raised, poses(raised, pitches), contact)
    new, rep = F.correct_database(old)
    rig, pa, pb = invariants("synthetic", old, new)
    for side in F.SIDES:
        before, after = rig.foot_pitch(pa, side), rig.foot_pitch(pb, side)
        check("synthetic: %s foot, planted frames get the resting pitch" % side.lower(), np.abs(after[:6] + 42.7).max() < 0.05,
              (before[0], after[0]))
        check("synthetic: %s foot, every other frame turns by the same angle" % side.lower(),
              np.abs((after - before) - (F.SOURCE_REST_PITCH_DEG * -1 - 42.7)).max() < 0.05, np.round(after - before, 3).tolist())
        z0, z1 = rig.world(pa[0], side + "ToeBase")[0][2], rig.world(pb[0], side + "ToeBase")[0][2]
        rest_z = rig.world(rig.rest, side + "ToeBase")[0][2]
        check("synthetic: %s ball back at its resting height" % side.lower(), z0 - rest_z > 0.03 and abs(z1 - rest_z) < 1e-3, (z0, z1, rest_z))
    # raised heels: contact, the heel rises; the same poses without the ankle move for comparison
    lift = [F.SOURCE_REST_PITCH_DEG] * 6 + [F.SOURCE_REST_PITCH_DEG - x for x in (5, 10, 15, 20, 25, 30, 35, 40)]
    bent = poses(raised, lift, knee=30.0)
    r0 = F.Rig(BONES, PARENTS, raised)
    foot = math.hypot(*F.SOURCE_FOOT["Left"]) * r0.world(raised, "Hips")[0][2] / F.SOURCE_PELVIS_HEIGHT
    for f, p in enumerate(lift):  # the ankles as high as the source's foot of that pitch lifts them
        rise = foot * (math.sin(math.radians(-p)) - math.sin(math.radians(-F.SOURCE_REST_PITCH_DEG)))
        bent[f, 1, 2] += r0.world(raised, "LeftFoot")[0][2] + rise - r0.world(bent[f], "LeftFoot")[0][2]
    heel = database(raised, bent, [[1, 1]] * len(lift))
    hnew, hrep = F.correct_database(heel)
    rig, pa, pb = invariants("raised heel", heel, hnew, moved=True)
    plain = pa.astype(float).copy()
    index = {n: i for i, n in enumerate(BONES)}
    plain[:, :, 3:7] = F.turn_feet(F.Rig(BONES, PARENTS, raised), BONES, plain[:, :, 3:7])
    for side in F.SIDES:
        rest_z = rig.world(rig.rest, side + "ToeBase")[0][2]
        z0, z1 = (rig.world(p, side + "ToeBase")[0][:, 2] - rest_z for p in (plain, pb))
        check("raised heel: %s ball back toward the ground, never below its rest" % side.lower(),
              z0[8:].min() > 0.004 and (z1[8:] < z0[8:] - 0.003).all() and z1.min() > -2e-3 and np.abs(z1[:6]).max() < 2e-3,
              (np.round(z0, 4).tolist(), np.round(z1, 4).tolist()))
        check("raised heel: %s foot keeps its rotation in the model" % side.lower(),
              angle(rig.world(plain, side + "Foot")[1], rig.world(pb, side + "Foot")[1]).max() < 0.1)
        flex = [2 * np.degrees(np.arccos(np.clip(np.abs(p[:, index[side + "Leg"], 6]), 0, 1))) for p in (plain, pb)]
        check("raised heel: the %s knee opens within the limit" % side.lower(), (flex[0] - flex[1]).max() < F.KNEE_OPEN_MAX_DEG + 0.05,
              np.round(flex[0] - flex[1], 2).tolist())
        straight = F.raised_heels(rig, np.where(np.isfinite(plain), plain, 0), np.zeros((len(lift), 2)))[0]
        check("raised heel: without contact the %s leg keeps its values" % side.lower(), np.array_equal(straight, plain))
    check("report: ankle move and knee opening", 0.005 < hrep["ankle_move_max_m"] <= F.ANKLE_MOVE_MAX + 1e-9
          and hrep["knee_opening_max_deg"] <= F.KNEE_OPEN_MAX_DEG + 1e-9, hrep)

    # a clip joined from a game clip (right feet) and a retargeted one
    joint = [-42.7] * 11 + list(np.linspace(-42.7, F.SOURCE_REST_PITCH_DEG, 14)) + [F.SOURCE_REST_PITCH_DEG] * 15
    mix = database(raised, poses(raised, joint), [[0, 0]] * 27 + [[1, 1]] * 13, clip="VX_Exit_Idle_test")
    mnew, mixrep = F.correct_database(mix)
    a0, b0 = (np.frombuffer(A.Db(x).by_id["POSE"][3], "<f4").reshape(40, len(BONES), 7) for x in (mix, mnew))
    p1 = rig.foot_pitch(b0, "Left")
    check("joined clip: the right feet at its start stay byte for byte", np.array_equal(a0[:11], b0[:11]) and mixrep["mixed_clips"] == ["VX_Exit_Idle_test"])
    check("joined clip: the end gets the resting pitch, no step", np.abs(p1[27:] + 42.7).max() < 0.05 and np.abs(np.diff(p1)).max() < 4.0,
          np.round(p1, 1).tolist())
    flat_q = poses(flat, pitches)[:, :, 3:7]
    check("turn_feet: a rig that rests like the source keeps its clip", F.turn_feet(F.Rig(BONES, PARENTS, flat), BONES, flat_q) is flat_q)

    check("report: planted pitch before and after", abs(rep["planted_pitch_before"][0] - F.SOURCE_REST_PITCH_DEG) < 0.05
          and abs(rep["planted_pitch_after"][0] + 42.7) < 0.05, rep)
    check("a corrected database is refused", raises(lambda: F.correct_database(new), "already has the resting pitch"))
    check("a rig that rests at the source pitch is refused", raises(
        lambda: F.correct_database(database(flat, poses(flat, pitches), contact)), "nothing to correct"))

    # montage file: the first joint of the file is the hips, the root is not stored
    names = BONES[1:]

    def montage(p, bones=names, head="utpp-traversal 2"):
        rows = ["P " + " ".join("%.6f" % x for x in fr[[BONES.index(b) for b in bones]].ravel()) for fr in p]
        return "\n".join([head, "RIG player_woman_skeleton 0x0 10", "POSEBONES %d " % len(bones) + " ".join(bones), "M One",
                          "T 0.5 1 2 3"] + rows + ["END", ""])
    rg = F.Rig(BONES, PARENTS, raised)
    text = montage(poses(raised, pitches))
    out, mrep = F.correct_montages(text, rg)
    keep = [(x, y) for x, y in zip(text.split("\n"), out.split("\n")) if not x.startswith("P ")]
    check("montage: every line without a pose identical", all(x == y for x, y in keep) and mrep["frames"] == len(pitches))

    def read(t):
        full = np.repeat(raised[None], len(pitches), 0)
        full[:, 1:] = np.array([x.split(" ")[1:] for x in t.split("\n") if x.startswith("P ")], float).reshape(len(pitches), -1, 7)
        return full
    ma, mb = read(text), read(out)
    check("montage: planted feet at the resting pitch, other bones unchanged",
          all(np.abs(rg.foot_pitch(mb, s)[:12] + 42.7).max() < 0.05 for s in F.SIDES)
          and all(np.array_equal(ma[:, i], mb[:, i]) for i, n in enumerate(BONES) if not n.endswith(("Foot", "ToeBase"))))
    check("montage: the toe keeps its rotation in the model",
          max(float(angle(rg.world(ma, s + "ToeBase")[1], rg.world(mb, s + "ToeBase")[1]).max()) for s in F.SIDES) < 0.1)
    check("montage: corrected input is refused", raises(lambda: F.correct_montages(out, rg), "already corrected"))
    check("montage: a file without pose lines is refused", raises(
        lambda: F.correct_montages(text.replace("utpp-traversal 2", "utpp-traversal 1"), rg), "format 2"))
    check("montage: an unknown bone is refused", raises(
        lambda: F.correct_montages(text.replace("LeftHeel", "LeftHoof"), rg), "does not have"))

    with tempfile.TemporaryDirectory() as d:
        pd, pt, po = (os.path.join(d, x) for x in ("a.utppmm", "a.utpptrav", "b.out"))
        open(pd, "wb").write(old)
        open(pt, "wb").write(text.encode())

        def run(*args):
            return subprocess.run([sys.executable, os.path.join(HERE, "foot_rest_pitch.py"), *args], capture_output=True, text=True)
        r = run("--in", pd, "--out", po)
        check("command line: database", r.returncode == 0 and open(po, "rb").read() == new, r.stderr[-200:])
        r = run("--in", pt, "--out", po, "--rig-db", pd)
        check("command line: montage file", r.returncode == 0 and open(po, "rb").read() == out.encode(), r.stderr[-200:])
        check("command line: a montage file needs --rig-db", run("--in", pt, "--out", po).returncode != 0)
        check("command line: the input is never overwritten", run("--in", pd, "--out", pd).returncode != 0
              and open(pd, "rb").read() == old)
        open(pd, "wb").write(database(raised, poses(raised, pitches), contact, rig_hash=A.RIG_IDENTITY["player_man_skeleton"]))
        check("command line: a montage file of another rig is refused", run("--in", pt, "--out", po, "--rig-db", pd).returncode != 0)
    if a.db:
        real = open(a.db, "rb").read()
        try:
            fixed, _ = F.correct_database(real)
            invariants("real database", real, fixed, moved=True)
        except SystemExit as e:
            check("real database: already corrected", "resting pitch" in str(e), str(e))
    bad = [n for n, ok in RESULTS if not ok]
    print("%d checks, %d failed" % (len(RESULTS), len(bad)))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
