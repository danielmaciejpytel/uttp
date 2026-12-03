"""Tests of append_unindexed_clips.py (entry-less clips appended to a v2 motion database).

python test_append_unindexed_clips.py [--old base.utppmm --new appended.utppmm]
Synthetic database and clips (no project data): round trip without clips is byte-identical; appended clips get no entry,
db_mask 0 and no selectable frame; every existing section stays a byte prefix (or byte-identical); loop / curve / event /
frame-flag records follow the baker rules; duplicates, a foreign rig and scaled clips are refused; a changed existing byte is
detected. With --old/--new the section identity of two real files is checked as well.
Every check prints passed / FAILED; exit 0 only if nothing failed.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import append_unindexed_clips as A  # noqa: E402
import mmbake_motion as M  # noqa: E402

RESULTS = []
BONES = ["Root", "Trajectory", "Hips"]
PARENTS = [-1, 0, 0]
CFG1 = {"bones": {"root": "Root", "trajectory": "Trajectory", "hips": "Hips", "left_foot": "Hips", "right_foot": "Hips"},
        "loop": {"name_regex": "_Loop(_|$)", "max_pose_delta_m": 0.01}, "scale_tolerance": 1e-5}
CURVES = [("Disable_AO", 0), ("MoveData_Speed", 1)]
ORDER = ["STRS", "BONE", "RIGR", "CLIP", "CLP2", "FFLG", "SCHM", "SCHC", "NORM", "NRMV", "DBAS", "DENT", "DROW", "DFEA",
         "DBOX", "CRVN", "CURV", "EVNT", "RTZ_", "POSE", "ROOT", "CONT"]


def check(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(("passed " if ok else "FAILED ") + name + (" " + info if info else ""))


def raises(fn):
    try:
        fn()
    except SystemExit:
        return True
    return False


def synthetic_db(rig_hash=A.RIG_IDENTITY["player_woman_skeleton"], n0=5):
    """One existing clip 'B_Existing' of n0 frames, two curves, no database (enough for the append tool)."""
    blob = bytearray(b"\0")
    offs = {}
    for s in BONES + ["B_Existing"] + [c for c, _ in CURVES]:
        offs[s] = len(blob)
        blob += s.encode() + b"\0"
    while len(blob) % 4:
        blob += b"\0"
    bone = b"".join(struct.pack("<IiII", offs[n], p, len(n), 0) for n, p in zip(BONES, PARENTS))
    rigr = np.zeros((3, 7), "<f4")
    rigr[:, 6] = 1
    clip = struct.pack("<IIIIIIQ", offs["B_Existing"], 0, n0, M.CF_RTZ_NONE, 0, n0, 1)
    clp2 = struct.pack("<IIIIffII", 0, 0, 0, 0, 1.0, (n0 - 1) / 30.0, 0, 0)
    ff = np.full(n0, M.FF_SELECTABLE | M.FF_INDEXED, "<u4")
    pose = np.zeros((n0, 3, 7), "<f4")
    pose[..., 6] = 1
    pose[:, 2, 2] = 1.0
    data = {"STRS": bytes(blob), "BONE": bone, "RIGR": rigr.tobytes(), "CLIP": clip, "CLP2": clp2, "FFLG": ff.tobytes(),
            "CRVN": b"".join(struct.pack("<II", offs[c], u) for c, u in CURVES),
            "CURV": np.zeros((n0, 3), "<f4").tobytes(), "RTZ_": np.zeros((n0, 2), "<f4").tobytes(), "POSE": pose.tobytes(),
            "ROOT": np.arange(n0 * 4, dtype="<f4").tobytes(), "CONT": np.ones((n0, 2), "<f4").tobytes()}
    esz = {"STRS": 1, "BONE": 16, "RIGR": 28, "CLIP": 32, "CLP2": 32, "FFLG": 4, "SCHM": 32, "SCHC": 76, "NORM": 32, "NRMV": 4,
           "DBAS": 96, "DENT": 32, "DROW": 20, "DFEA": 4, "DBOX": 4, "CRVN": 8, "CURV": 12, "EVNT": 24, "RTZ_": 8, "POSE": 84,
           "ROOT": 16, "CONT": 8}
    secs = []
    for sid in ORDER:
        d = data.get(sid, b"")
        secs.append((sid, len(d) // esz[sid], esz[sid], d))
    hdr = dict(rig_hash=rig_hash, flags=0, num_frames=n0, num_bones=3, num_clips=1, num_schemas=0, num_channels=0, num_norms=0,
               num_databases=1, num_entries=0, num_rows=0, num_curves=len(CURVES), num_events=0, fps=30, bound_sm_size=16,
               bound_lr_size=64, max_dims=0, dfea_floats=0, dbox_floats=0)
    return A.write_bytes(None, hdr, secs)


def synthetic_clip(d, name, n=12, loop=False, rig="player_woman_skeleton", scale=1.0, curves=None, notifies=None):
    frames = []
    for f in range(n):
        ph = 2 * math.pi * f / (n - 1)
        hips_z = 1.0 + (0.02 * math.sin(ph) if loop else 0.001 * f)
        yaw = 0.0 if loop else 0.02 * f
        traj = [0.01 * f, 0.0, 0.0, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2), 1, 1, 1]
        frames.append({"bones": [[0, 0, 0, 0, 0, 0, 1, 1, 1, 1], traj, [0, 0, hips_z, 0, 0, 0, 1, scale, 1, 1]]})
    c = {"format": "utppclip", "version": 1, "source_clip": name, "fps": 30, "num_frames": n, "bone_names": BONES, "rig": rig,
         "frames": frames, "curves": dict(curves or {}), "notifies": list(notifies or []), "retarget": {"hip_ratio": 1.25}}
    c["curves"].setdefault("contact_l", [1.0] * n)
    c["curves"].setdefault("contact_r", [0.5] * n)
    p = os.path.join(d, name + ".utppclip.json")
    json.dump(c, open(p, "w"))
    return p


def unpack_clip(db, i):
    return struct.unpack_from("<IIIIIIQ", db.by_id["CLIP"][3], 32 * i)


def unpack_clp2(db, i):
    return struct.unpack_from("<IIIIffII", db.by_id["CLP2"][3], 32 * i)


def run_synthetic():
    old = synthetic_db()
    rules = [(__import__("re").compile(r"^BP_AnimNotify_FoleyEvent_(?P<event>[A-Za-z]+)_(?P<side>[LR])_C$"), "Foley.Event.{event}", "{side}")]
    with tempfile.TemporaryDirectory() as d:
        same, man = A.append(old, [], CFG1)
        check("round trip without clips is byte-identical", same == old and man == [])
        n = 12
        dao = [0.0] * 3 + [1.0] * (n - 3)
        p1 = synthetic_clip(d, "A_Break_v01", n, curves={"disable_ao": dao, "movedata_speed": [5.0] * n},
                            notifies=[{"trigger_time": 0.1, "duration": 0.0, "class": "BP_AnimNotify_FoleyEvent_Walk_L_C"},
                                      {"trigger_time": 0.2, "duration": 0.1, "class": "AnimNotifyState_PoseSearchExcludeFromDatabase"}])
        p2 = synthetic_clip(d, "Z_Idle_Loop", n, loop=True)
        new, man = A.append(old, [p2, p1], CFG1, rules)
        rep = A.verify_append(old, new)
        check("existing sections are byte prefixes / identical", all(v["ok"] for v in rep["sections"].values()))
        check("header changes only counts, size and CRCs",
              set(rep["header_changed_fields"]) <= {"file_size", "num_frames", "num_clips", "num_events", "payload_crc32", "header_crc32"})
        db = A.Db(new)
        names = db.clip_names()
        check("appended after the existing clips in name order", names == ["B_Existing", "A_Break_v01", "Z_Idle_Loop"], str(names))
        check("manifest indices", [m["index"] for m in man] == [1, 2] and [m["first_frame"] for m in man] == [5, 5 + n])
        a, z = unpack_clip(db, 1), unpack_clip(db, 2)
        check("no database membership, no selectable frame", a[5] == 0 and a[6] == 0 and z[5] == 0 and z[6] == 0)
        check("entries / rows / databases unchanged", db.h["num_entries"] == 0 and db.h["num_rows"] == 0 and db.h["num_databases"] == 1)
        check("counts", db.h["num_clips"] == 3 and db.h["num_frames"] == 5 + 2 * n and db.h["num_events"] == 1)
        check("non-loop flags", a[3] == M.CF_RTZ_NONE and a[4] == 0, hex(a[3]))
        check("loop flags + period", z[3] == (M.CF_LOOP | M.CF_ENDS_POSE_MATCH | M.CF_NAME_LOOP | M.CF_RTZ_NONE) and z[4] == n - 1, hex(z[3]))
        c2 = unpack_clp2(db, 1)
        check("CLP2 events / curve mask / hip ratio / length", c2[0] == 0 and c2[1] == 1 and c2[3] == 1 and abs(c2[4] - 1.25) < 1e-7
              and abs(c2[5] - (n - 1) / 30.0) < 1e-6 and c2[6] == 0, str(c2))
        ff = np.frombuffer(db.by_id["FFLG"][3], "<u4")
        fa, fz = ff[5:5 + n], ff[5 + n:]
        check("FFLG clip start / end / loop duplicate", fa[0] & M.FF_CLIP_START and fa[-1] & M.FF_CLIP_END and fz[-1] & M.FF_LOOP_DUPLICATE
              and not fa[-1] & M.FF_LOOP_DUPLICATE and not (ff[5:] & (M.FF_SELECTABLE | M.FF_INDEXED | M.FF_BLOCK_TRANSITION)).any())
        tt = np.arange(n) / 30.0
        exp_x = (tt >= 0.2 - 1e-6) & (tt <= 0.3 + 1e-6)
        check("FFLG excluded notify window", np.array_equal((fa & M.FF_EXCLUDED_NOTIFY) != 0, exp_x))
        cv = np.frombuffer(db.by_id["CURV"][3], "<f4").reshape(-1, 3)
        cm = cv[:, 0].view("<u4")
        check("CURV alpha curve copied with presence bit, m/s curve not copied",
              (cm[5:5 + n] == 1).all() and np.allclose(cv[5:5 + n, 1], dao) and (cv[5:5 + n, 2] == 0).all() and (cm[5 + n:] == 0).all())
        ev = struct.unpack_from("<IffIII", db.by_id["EVNT"][3], 0)
        check("EVNT from the foley notify", ev[0] == 1 and abs(ev[1] - 0.1) < 1e-6 and ev[5] == M.EVF_SIDE_LEFT
              and db.string_at(ev[3]) == "Foley.Event.Walk")
        cont = np.frombuffer(db.by_id["CONT"][3], "<f4").reshape(-1, 2)
        check("CONT from contact curves", np.allclose(cont[5:, 0], 1.0) and np.allclose(cont[5:, 1], 0.5))
        root = np.frombuffer(db.by_id["ROOT"][3], "<f4").reshape(-1, 4)
        k = np.arange(n - 1)
        check("ROOT non-loop steps in the frame's own Trajectory frame (last = copy of previous)",
              np.allclose(root[5:5 + n - 1, 0], 0.01 * np.cos(0.02 * k), atol=1e-6)
              and np.allclose(root[5:5 + n - 1, 1], -0.01 * np.sin(0.02 * k), atol=1e-6)
              and np.allclose(root[5:5 + n - 1, 2], 0.02, atol=1e-6) and np.allclose(root[5 + n - 1], root[5 + n - 2]))
        check("ROOT loop last frame continues into frame 1", np.allclose(root[5 + 2 * n - 1, :2], [0.01, 0.0], atol=1e-6))
        pose = np.frombuffer(db.by_id["POSE"][3], "<f4").reshape(-1, 3, 7)
        check("POSE rows of the clip", np.allclose(pose[5 + 4, 2, 2], 1.004, atol=1e-6) and np.allclose(pose[5:, 0, 6], 1.0))
        check("chained append keeps the first append as prefix",
              all(v["ok"] for v in A.verify_append(new, A.append(new, [synthetic_clip(d, "C_More_v01", 6)], CFG1)[0])["sections"].values()))
        check("duplicate clip refused", raises(lambda: A.append(new, [p1], CFG1)))
        check("same clip twice refused", raises(lambda: A.append(old, [p1, p1], CFG1)))
        check("foreign rig refused", raises(lambda: A.append(old, [synthetic_clip(d, "M_Other", 6, rig="player_man_skeleton")], CFG1)))
        check("scaled clip refused (no SCAL section)", raises(lambda: A.append(old, [synthetic_clip(d, "S_Scaled", 6, scale=1.01)], CFG1)))
        # flip one bit of the existing clip's num_frames, file otherwise valid (CRCs recomputed)
        hb = A.write_bytes(None, A.Db(new).serialize(A.Db(new).h), [
            (s[0], s[1], s[2], (s[3][:8] + bytes([s[3][8] ^ 1]) + s[3][9:]) if s[0] == "CLIP" else s[3]) for s in A.Db(new).sections])
        check("changed existing byte detected", raises(lambda: A.verify_append(old, hb)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--old", default=None)
    ap.add_argument("--new", default=None)
    a = ap.parse_args()
    run_synthetic()
    if a.old and a.new:
        rep = A.verify_append(open(a.old, "rb").read(), open(a.new, "rb").read())
        check("real files: section identity", all(v["ok"] for v in rep["sections"].values()), json.dumps(rep["header_changed_fields"]))
    else:
        print("not run   real files (pass --old / --new)")
    nf = sum(1 for _, ok in RESULTS if not ok)
    print(f"{len(RESULTS) - nf} passed, {nf} failed")
    return 1 if nf else 0


if __name__ == "__main__":
    sys.exit(main())
