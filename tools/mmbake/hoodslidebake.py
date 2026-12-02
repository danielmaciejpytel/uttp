"""hoodslidebake.py - write the player's vault clips as hood slide montages utpp_hoodslide_<body>.utpptrav (.utpptrav version 2).

Reads the player animation set player_exploration.anims (unbundled glTF under Extracted/game/player-anims, never modified) and writes,
per body, one montage per source clip and one per mirrored source clip (left <-> right, tools/melee/npc_retarget.py Donor(mirror=True):
pose mirrored across the sagittal plane, root path x -> -x), so the runtime can pick the side the legs swing to:
  <out>/utpp_hoodslide_<body>.utpptrav   montages HoodSlide_<clip> and HoodSlide_mirror_<clip> that pass every gate
  <out>/hoodslide_report_<body>.json     side curves, windows, gates, clearance, helper distances, missing montages

Source clips (CLIPS): vault_100cm_{idle,walk,sprint}, vault_200cm_sprint and the same with _equipped. The number in the name is the
obstacle depth the game picks the clip for (100cm / 200cm), not its height; vault_10cm_* is left out (a hood is >= 1 m deep).

File grammar = FORMAT_TRAVERSAL.txt version 2 (as the dodge and get-up files, a separate file the traversal planner never reads), plus one
optional line per montage right after the M line:
  SIDE L|R|?        the side the legs swing to, measured on the written pose (see side_of): L = V's left, R = V's right, ? = undecided
                    (|side| < SIDE_MIN_M); a "?" montage is not used for a slide (at most as a vault without a side requirement).
  M line            length = (frames-1)/fps, rate 1.0, blend in 0.15 / out 0.25 SmoothStep, action Vault, fps 30, rtz 0.
  SEC               Default 0; Support = start of the FrontLedge window (the hand reaches for the top); Slide = the FrontLedge
                    contact frame (hand planted, the body passes over); Recover = the BackFloor landing frame.
  W FrontLedge      contact frame k = the frame in the first half of the clip, with the hips rising (world z) and the hand
                    between HAND_MIN_Z_M and HAND_MAX_Z_M (a 0.6 - 1.3 m top), where one hand (LeftHand / RightHand) has the
                    lowest world speed (root path applied, central difference), below PLANT_SPEED_MS (a planted hand);
                    window [k - FL_LEAD, k]; contact bone = that hand, offset = its FK position at k in the Root frame (the
                    pose is in place relative to the Root, as travbake); flags as the Vault montages of travbake (SkewWarp,
                    warp translation 1, rotation 1, ignore z 0, warp to feet 1, DEFAULT, 1.0, BONE attach). No plant = no montage.
  W BackFloor       landing frame j = the first frame after the hips peak and k where one foot has world speed below
                    LAND_SPEED_MS (0.6 m/s: the sprint landings keep rolling at 0.4 - 0.5 m/s) and its sole below LAND_SOLE_M
                    (0.06 m: the man's idle clip ends with the soles 4 - 5 cm up); window [max(k + 1, j - BF_LEAD), j];
                    contact Root, offset 0.
  R lines           the clip's Root track (x y 0 yaw); the game's vault root motion moves along +Y only (the height is in the Hips).
  P lines           local pose of the first 73 rig joints (the motion database bones), Root = identity, unchanged from the clip
                    (hips not recentred: the montage is a traversal montage, the root path carries the body).
Side metric (side_of): x = mean(LeftFoot, RightFoot).x - Hips.x in the Root frame (game axes, +x = V's right) per frame; over the
frames with |x| > SIDE_FRAME_M (0.09 m, the runtime's leg-side latch distance) the mean of x weighted by |x|; L below -SIDE_MIN_M,
R above +SIDE_MIN_M, "?" otherwise.
Gates (a montage that fails one is not written and is listed under "missing"): finite values, unit quaternions, every non-Root/Hips
local translation equal to the rig reference (bone lengths, 1 mm), no joint step above the native source clip's largest step, soles
above -0.03 m, the hard anatomy gate (tools/melee/anatomy_gate.py, deltas off: the pose is not edited, the mirror is a reflection),
both W windows found, clearance over a box of height CLEAR_GATE_H (1.0 m) under the simulated warp (see clearance) not below -0.03 m
for knees / ankles / toes / hips. _equipped mirrors also need the hand-helper gate: the arm IK helpers (arm_*_ik*, *Arm_Hand_IK_JNT)
are not part of the 73 pose bones, so at runtime they come from the game graph, which keeps playing the NATIVE clip; every helper that
sits on its hand in the native clip (within HELPER_ON_HAND_M on every frame) must stay within HELPER_TOL_M of the MIRRORED hand of the
same side on every frame including the last (no helper sits on its hand in the game's vault clips: the gate has nothing to check
there and the report lists the distances); and the mirror's FrontLedge hand must not be the weapon hand (RightHand).
Clearance (also the R9 measure at 0.55 / 1.0 / 1.2 m): the authored top = FK z of the contact hand at k (report hand_top_z); a SkewWarp
with ignore z 0 moves the root by dz = h - hand_top_z, ramped linearly over the FrontLedge window, held to the BackFloor window and
ramped back to 0 over it (the landing is on the floor). Box: along the root path from (contact hand y - BOX_IN_M) for the clip depth
(1.0 / 2.0 m from the name), infinite sideways; clearance = min z of the joint over the box minus h (4x linear upsampling). The report
lists per height the clearance per joint group, the lowest sole on the floor before the box (take-off: a negative value is how much the
knees would have to fold to keep the planted foot on the floor) and the highest lower sole in the FrontLedge window (the feet float).

usage: python -I hoodslidebake.py --root <project> --out <dir> [--body woman|man ...] [--fixture <dir>]
  --fixture  also writes hoodslide_mirror_pose_<body>.json (rest locals, one native frame and its offline mirror, 73 bones) for a
             runtime mirror parity test.
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "melee"))
import travbake as T  # noqa: E402

SET = "player_exploration"
SUB = {"woman": "female", "man": "male"}
RIG_JSON = {"woman": "Extracted/game/json/vanilla/player_woman_skeleton.rig.json",
            "man": "Extracted/game/json/vanilla-man/player_man_skeleton.rig.json"}
MELEE_WORK = "Build/work/melee-anim-20261107"
CLIPS = ("vault_100cm_idle", "vault_100cm_walk", "vault_100cm_sprint", "vault_200cm_sprint",
         "vault_100cm_idle_equipped", "vault_100cm_walk_equipped", "vault_100cm_sprint_equipped", "vault_200cm_sprint_equipped")
NUM_POSE_BONES = 73
FPS = 30.0
BLEND_IN = 0.15
BLEND_OUT = 0.25
MIN_SOLE = -0.03
BONE_TOL = 1e-3
SIDE_FRAME_M = 0.09
SIDE_MIN_M = 0.10
HAND_MIN_Z_M = 0.60
HAND_MAX_Z_M = 1.30
PLANT_SPEED_MS = 1.0
FL_LEAD = 5
BF_LEAD = 7
LAND_SPEED_MS = 0.6
LAND_SOLE_M = 0.06
BOX_IN_M = 0.10
CLEAR_GATE_H = 1.0
CLEAR_MIN = -0.03
HEIGHTS = (0.55, 1.0, 1.20)
HELPER_ON_HAND_M = 0.01
HELPER_TOL_M = 0.01
HELPERS = ("arm_%s_ik", "arm_%s_ik_offset", "arm_%s_ik_weapon", "Torso_%sArm_Hand_IK_JNT", "Torso_World_%sArm_Hand_IK_JNT")
CLEAR_JOINTS = (("ankle", ("LeftFoot", "RightFoot")), ("toe", ("LeftToeBase", "RightToeBase")), ("knee", ("LeftLeg", "RightLeg")),
                ("hips", ("Hips",)))


def _libs(root):
    import melee_common as MC  # noqa: E402
    MC.WORK = os.path.join(root, *MELEE_WORK.split("/"))
    import anatomy_gate as AG  # noqa: E402
    import npc_retarget as NR  # noqa: E402
    return AG, MC, NR


def quat_angle_deg(a, b):
    d = np.abs(np.sum(a * b, axis=-1))
    return np.degrees(2.0 * np.arccos(np.clip(d, -1.0, 1.0)))


def mat_yaw(Rm):
    f = Rm[:, 1]
    return math.atan2(-f[0], f[1])


def side_of(W, ix):
    """(label, weighted mean x, per-frame x) of pose positions W [T,N,3] (Root frame, game axes)."""
    x = 0.5 * (W[:, ix["LeftFoot"], 0] + W[:, ix["RightFoot"], 0]) - W[:, ix["Hips"], 0]
    sel = np.abs(x) > SIDE_FRAME_M
    m = float(np.sum(x[sel] * np.abs(x[sel])) / np.sum(np.abs(x[sel]))) if sel.any() else 0.0
    return ("L" if m < -SIDE_MIN_M else "R" if m > SIDE_MIN_M else "?"), m, x


def speed(p):
    """central-difference speed [T] of a world path [T,3] (one-sided at the ends)."""
    v = np.zeros(len(p))
    v[1:-1] = np.linalg.norm(p[2:] - p[:-2], axis=-1) * FPS / 2.0
    v[0] = np.linalg.norm(p[1] - p[0]) * FPS
    v[-1] = np.linalg.norm(p[-1] - p[-2]) * FPS
    return v


def windows(Wp, world, soles, ix):
    """(FrontLedge (start, end, hand), BackFloor (start, end, foot)) frames, None where not found."""
    n = len(Wp)
    hz = world[:, ix["Hips"], 2]
    best = None
    for f in range(1, n // 2 + 1):
        if not hz[min(f + 1, n - 1)] - hz[f - 1] > 0.0:
            continue
        for h in ("LeftHand", "RightHand"):
            if not HAND_MIN_Z_M <= Wp[f, ix[h], 2] <= HAND_MAX_Z_M:
                continue
            v = speed(world[:, ix[h]])[f]
            if v < PLANT_SPEED_MS and (best is None or v < best[0]):
                best = (v, f, h)
    if best is None:
        return None, None
    k, hand = best[1], best[2]
    fl = (max(0, k - FL_LEAD), k, hand)
    kp = int(np.argmax(hz))
    vs = {s: speed(world[:, ix[s + "Foot"]]) for s in ("Left", "Right")}
    for f in range(max(kp, k) + 1, n):
        for i, s in enumerate(("Left", "Right")):
            if vs[s][f] < LAND_SPEED_MS and soles[f, i] < LAND_SOLE_M:
                return fl, (max(k + 1, f - BF_LEAD), f, s + "Foot")
    return fl, None


def warp_dz(n, fl, bf, dz):
    """root z offset per frame of a SkewWarp (ignore z 0) to a top dz above the authored one, back to the floor at BackFloor."""
    out = np.zeros(n)
    s, e = fl[0], fl[1]
    for f in range(n):
        if f <= s:
            a = 0.0
        elif f < e:
            a = (f - s) / float(e - s)
        elif f <= bf[0]:
            a = 1.0
        elif f < bf[1]:
            a = 1.0 - (f - bf[0]) / float(bf[1] - bf[0])
        else:
            a = 0.0
        out[f] = a * dz
    return out


def clearance(world, soles, ix, fl, bf, hand_top, h, depth):
    """clearance (m) of the joint groups over a box of height h, lowest take-off sole before the box, highest lower sole in the
    FrontLedge window, under the simulated warp."""
    n = len(world)
    dz = warp_dz(n, fl, bf, h - hand_top)
    P = world.copy()
    P[:, :, 2] += dz[:, None]
    up = np.concatenate([np.linspace(P[i], P[i + 1], 4, endpoint=False) for i in range(n - 1)] + [P[-1:]])
    y0 = world[fl[1], ix[fl[2]], 1] - BOX_IN_M
    out = {"h": h, "dz": round(h - hand_top, 4)}
    for nm, js in CLEAR_JOINTS:
        m = None
        for j in js:
            ins = (up[:, ix[j], 1] >= y0) & (up[:, ix[j], 1] <= y0 + depth)
            if ins.any():
                v = float((up[ins, ix[j], 2] - h).min())
                m = v if m is None else min(m, v)
        out["clear_" + nm] = None if m is None else round(m, 4)
    s = soles + dz[:, None]
    before = [f for f in range(n) if max(world[f, ix["LeftFoot"], 1], world[f, ix["RightFoot"], 1]) < y0]
    out["takeoff_sole_min"] = round(float(s[before].min()), 4) if before else None
    out["frontledge_lower_sole_max"] = round(float(s[fl[0]:fl[1] + 1].min(axis=1).max()), 4)
    return out


def rig_rest(root, body):
    rc = T.load_json(os.path.join(root, RIG_JSON[body]))["Data"]["RootChunk"]
    names = [b["$value"] if isinstance(b, dict) else b for b in rc["boneNames"]]
    out = {}
    for n, t in zip(names, rc["boneTransforms"]):
        tr = t["Translation"]
        out[n] = np.array([float(tr["X"]), float(tr["Y"]), float(tr["Z"])])
    return out


def helper_check(P, native, mirror, ix):
    """per helper: max distance to its hand in the native clip, max distance of the NATIVE helper to the MIRRORED hand."""
    out = {}
    for side, S in (("left", "Left"), ("right", "Right")):
        hand = P.ix[S + "Hand"]
        for pat in HELPERS:
            nm = pat % (side if pat.startswith("arm_") else S)
            j = P.ix[nm]
            d_nat = np.linalg.norm(native.W[:, j, :3, 3] - native.W[:, hand, :3, 3], axis=-1)
            d_mir = np.linalg.norm(native.W[:, j, :3, 3] - mirror.W[:, hand, :3, 3], axis=-1)
            out[nm] = dict(native_max=round(float(d_nat.max()), 4), on_hand=bool(d_nat.max() <= HELPER_ON_HAND_M),
                           mirror_max=round(float(d_mir.max()), 4), mirror_last=round(float(d_mir[-1]), 4))
    return out


def clip_data(AG, MC, NR, P, clip, mirror, rest, native=None):
    d = NR.Donor(P, clip, SET, mirror=mirror)
    lt = np.array(d.lt, dtype=np.float64)[:, :NUM_POSE_BONES].copy()
    lq = np.array(d.lr, dtype=np.float64)[:, :NUM_POSE_BONES].copy()
    par = P.par[:NUM_POSE_BONES]
    names = P.names[:NUM_POSE_BONES]
    ix = {nm: i for i, nm in enumerate(names)}
    if any(p >= NUM_POSE_BONES for p in par) or par[ix["Hips"]] != ix["Root"]:
        raise SystemExit("pose bone hierarchy unexpected")
    n = len(lt)
    err = []
    if not (np.all(np.isfinite(lt)) and np.all(np.isfinite(lq))):
        err.append("non-finite")
    qn = np.linalg.norm(lq, axis=-1)
    if np.max(np.abs(qn - 1.0)) > 1e-4:
        err.append("quaternion norm %.6f" % float(np.max(np.abs(qn - 1.0))))
    lq = lq / qn[..., None]
    if not (np.allclose(lt[:, ix["Root"]], 0.0, atol=1e-6) and np.allclose(np.abs(lq[:, ix["Root"], 3]), 1.0, atol=1e-6)):
        err.append("Root not identity")
    for i, nm in enumerate(names):
        if nm in ("Root", "Hips"):
            continue
        dev = float(np.max(np.linalg.norm(lt[:, i] - rest[nm], axis=-1)))
        if dev > BONE_TOL:
            err.append("bone %s translation off the rig reference by %.4f m" % (nm, dev))
    W4 = MC.fk_world(par, lt, lq)
    Wp = W4[:, :, :3, 3]
    world = np.einsum("tij,tnj->tni", d.root_R, Wp) + d.root_t[:, None]
    src = native["lq_src"] if native is not None else lq
    step = quat_angle_deg(lq[1:], lq[:-1]).max()
    step_src = quat_angle_deg(src[1:], src[:-1]).max()
    if step > step_src + 0.01:
        err.append("joint step %.1f deg above the source clip (%.1f)" % (step, step_src))
    soles = NR.sole_heights(P, np.concatenate([world, np.zeros((n, len(P.names) - NUM_POSE_BONES, 3))], axis=1))
    if soles.min() < MIN_SOLE:
        err.append("sole %.3f m" % float(soles.min()))
    rg = AG.Rig(list(P.ref["names"]), P.ref["parents"], P.ref["rest"])
    g = AG.gate(W4, W4, np.arange(n, dtype=float), rg, deltas=False)
    if not g["passed"]:
        err.append("anatomy gate: %s" % json.dumps(g["violations"][:3]))
    label, side_m, side_x = side_of(Wp, ix)
    fl, bf = windows(Wp, world, soles, ix)
    rep = dict(clip=clip, mirror=mirror, frames=n, dur=round((n - 1) / FPS, 4), missing_joints=len(d.missing),
               root_disp=[round(float(x), 3) for x in d.root_t[-1] - d.root_t[0]], side=label, side_mean_m=round(side_m, 4),
               side_curve=[round(float(x), 3) for x in side_x], max_joint_step_deg=round(float(step), 2),
               source_max_joint_step_deg=round(float(step_src), 2), sole_min=round(float(soles.min()), 4),
               hips_z_max=round(float(world[:, ix["Hips"], 2].max()), 4),
               anatomy_gate=dict(passed=g["passed"], margin_min=g["margin_min"]))
    if fl is None:
        err.append("no FrontLedge contact frame")
    if bf is None:
        err.append("no BackFloor landing frame")
    if fl is not None and bf is not None:
        hand_top = float(Wp[fl[1], ix[fl[2]], 2])
        depth = 2.0 if "_200cm_" in clip else 1.0
        rep["frontledge"] = dict(start=fl[0], end=fl[1], hand=fl[2], hand_top_z=round(hand_top, 4),
                                 hand_speed_ms=round(float(speed(world[:, ix[fl[2]]])[fl[1]]), 4))
        rep["backfloor"] = dict(start=bf[0], end=bf[1], foot=bf[2])
        rep["clearance"] = [clearance(world, soles, ix, fl, bf, hand_top, h, depth) for h in HEIGHTS]
        cg = clearance(world, soles, ix, fl, bf, hand_top, CLEAR_GATE_H, depth)
        low = [k for k in ("clear_ankle", "clear_toe", "clear_knee", "clear_hips") if cg[k] is not None and cg[k] < CLEAR_MIN]
        if low:
            err.append("clearance at %.2f m: %s" % (CLEAR_GATE_H, ", ".join("%s %.3f" % (k, cg[k]) for k in low)))
    rep["errors"] = err
    traj = np.zeros((n, 4))
    traj[:, :2] = d.root_t[:, :2]
    traj[:, 3] = [mat_yaw(Rm) for Rm in d.root_R]
    return dict(donor=d, lt=lt, lq=lq, lq_src=lq, traj=traj, names=names, rep=rep, fl=fl, bf=bf, Wp=Wp)


def montage_lines(name, seq, c):
    frames = len(c["lt"])
    fl, bf = c["fl"], c["bf"]
    lines = ["M %s %s %s 1.000000 %s SmoothStep %s SmoothStep 1 -1.000000 Vault 30.000000 %d 0" % (
        name, seq, T.f6((frames - 1) / FPS), T.f6(BLEND_IN), T.f6(BLEND_OUT), frames)]
    lines.append("SIDE %s" % c["rep"]["side"])
    lines.append("SEC Default 0.000000 -")
    lines.append("SEC Support %s -" % T.f6(fl[0] / FPS))
    lines.append("SEC Slide %s -" % T.f6(fl[1] / FPS))
    lines.append("SEC Recover %s -" % T.f6(bf[1] / FPS))
    off = c["Wp"][fl[1], c["names"].index(fl[2])]
    lines.append("W FrontLedge %s %s %d %d RootMotionModifier_SkewWarp 1 1 0 1 DEFAULT 1.000000 BONE attach %s %s %s %s 0.000000" % (
        T.f6(fl[0] / FPS), T.f6(fl[1] / FPS), fl[0], fl[1], fl[2], T.f6(off[0]), T.f6(off[1]), T.f6(off[2])))
    lines.append("W BackFloor %s %s %d %d RootMotionModifier_SkewWarp 1 0 0 1 DEFAULT 1.000000 NONE None Root "
                 "0.000000 0.000000 0.000000 0.000000" % (T.f6(bf[0] / FPS), T.f6(bf[1] / FPS), bf[0], bf[1]))
    for f in range(frames):
        tr = c["traj"][f]
        lines.append("R %s %s %s %s" % (T.f6(tr[0]), T.f6(tr[1]), T.f6(0.0), T.f6(tr[3])))
    lines.append("C Distance_From_Ledge -")
    lt, lq = c["lt"], c["lq"]
    for f in range(frames):
        lines.append(T.pose_line([[lt[f, b, 0], lt[f, b, 1], lt[f, b, 2], lq[f, b, 0], lq[f, b, 1], lq[f, b, 2], lq[f, b, 3]]
                                  for b in range(len(c["names"]))]))
    lines.append("E")
    return lines


def write_fixture(P, body, c_nat, c_mir, out_dir):
    """rest locals + one native frame + its offline mirror (73 bones, game axes) at the FrontLedge contact frame of the native clip."""
    f = c_nat["fl"][1] if c_nat["fl"] else len(c_nat["lt"]) // 2
    names = c_nat["names"]
    rest_lt, rest_lr = P.ref["rest_lt"], P.ref["rest_lr"]

    def row(lt, lq):
        return [[round(float(v), 7) for v in list(lt[b]) + list(lq[b])] for b in range(len(names))]
    fx = dict(body=body, clip=c_nat["rep"]["clip"], frame=int(f), bones=list(names), parents=[int(p) for p in P.par[:NUM_POSE_BONES]],
              note="locals x y z qx qy qz qw, game axes, Root = identity; mirror = npc_retarget.mirror_locals of the native frame",
              rest=row(rest_lt[:NUM_POSE_BONES], rest_lr[:NUM_POSE_BONES]), native=row(c_nat["lt"][f], c_nat["lq"][f]),
              mirror=row(c_mir["lt"][f], c_mir["lq"][f]))
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "hoodslide_mirror_pose_%s.json" % body), "wb") as fh:
        fh.write((json.dumps(fx, indent=0) + "\n").encode("ascii"))


def bake_body(root, body, out_dir, fixture_dir=None):
    AG, MC, NR = _libs(root)
    NR.NPC_DIR = os.path.join(root, "Extracted", "game", "player-anims", "glb", "base", "animations", "player", SUB[body], "body")
    P = NR.Player(body)
    rig_names, _, rig_hash = T.rig_info(os.path.join(root, RIG_JSON[body]))
    if list(rig_names) != list(P.names):
        raise SystemExit("player glb joint order differs from the rig")
    rest = rig_rest(root, body)
    report = {"body": body, "set": SET, "montages": {}, "missing": {}}
    blocks = []
    names = None
    for clip in CLIPS:
        nat = clip_data(AG, MC, NR, P, clip, False, rest)
        mir = clip_data(AG, MC, NR, P, clip, True, rest, native=nat)
        if mir["rep"]["side"] != {"L": "R", "R": "L", "?": "?"}[nat["rep"]["side"]]:
            mir["rep"]["errors"].append("mirror side %s does not oppose the native %s" % (mir["rep"]["side"], nat["rep"]["side"]))
        if clip.endswith("_equipped"):
            hc = helper_check(P, nat["donor"], mir["donor"], P.ix)
            mir["rep"]["helpers"] = hc
            bad = [k for k, v in hc.items() if v["on_hand"] and v["mirror_max"] > HELPER_TOL_M]
            if bad:
                mir["rep"]["errors"].append("hand helpers off the mirrored hand: %s" % ", ".join(
                    "%s %.3f m" % (k, hc[k]["mirror_max"]) for k in bad))
            if mir["fl"] is not None and mir["fl"][2] == "RightHand":
                mir["rep"]["errors"].append("FrontLedge contact on the weapon hand (RightHand)")
        if fixture_dir and clip == "vault_100cm_idle":
            write_fixture(P, body, nat, mir, fixture_dir)
        for c, mname, seq in ((nat, "HoodSlide_" + clip, clip), (mir, "HoodSlide_mirror_" + clip, "mirror_" + clip)):
            report["montages"][mname] = c["rep"]
            if c["rep"]["errors"]:
                report["missing"][mname] = c["rep"]["errors"]
                continue
            names = c["names"]
            blocks.append(montage_lines(mname, seq, c))
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "utpp_hoodslide_%s.utpptrav" % body)
    if not blocks:
        # no montage passed: no file (a stale one from an earlier bake is removed), the report says why
        if os.path.isfile(path):
            os.remove(path)
        report["file"] = None
        with open(os.path.join(out_dir, "hoodslide_report_%s.json" % body), "wb") as fh:
            fh.write(json.dumps(report, indent=1).encode("utf-8"))
        return report
    rig_name = os.path.basename(RIG_JSON[body]).split(".")[0]
    out = ["utpp-traversal 2", "RIG %s 0x%016x %d" % (rig_name, rig_hash, len(rig_names)),
           "POSEBONES %d %s" % (len(names), " ".join(names)), "COUNT %d" % len(blocks)]
    for b in blocks:
        out += b
    out.append("END")
    data = ("\n".join(out) + "\n").encode("ascii")
    with open(path, "wb") as fh:
        fh.write(data)
    report["file"] = {"name": os.path.basename(path), "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                      "count": len(blocks)}
    with open(os.path.join(out_dir, "hoodslide_report_%s.json" % body), "wb") as fh:
        fh.write(json.dumps(report, indent=1).encode("utf-8"))
    return report


def parse_hoodslide(text):
    """minimal reader of the file (grammar above): montages with name, sequence, side, frames, sections, windows, root, pose."""
    lines = text.split("\n")
    if lines[-1] != "":
        raise ValueError("no final newline")
    lines = lines[:-1]
    i = 0

    def nxt():
        nonlocal i
        i += 1
        return lines[i - 1].split(" ")
    t = nxt()
    if t != ["utpp-traversal", "2"]:
        raise ValueError("header")
    t = nxt()
    if t[0] != "RIG" or len(t) != 4:
        raise ValueError("RIG")
    t = nxt()
    if t[0] != "POSEBONES" or len(t) != int(t[1]) + 2:
        raise ValueError("POSEBONES")
    bones = t[2:]
    t = nxt()
    if t[0] != "COUNT":
        raise ValueError("COUNT")
    out = []
    for _ in range(int(t[1])):
        t = nxt()
        if t[0] != "M" or len(t) != 15:
            raise ValueError("M")
        m = dict(name=t[1], sequence=t[2], action=t[11], frames=int(t[13]), side=None, sections=[], windows=[], root=[], pose=[])
        t = nxt()
        if t[0] == "SIDE":
            if len(t) != 2 or t[1] not in ("L", "R", "?"):
                raise ValueError("SIDE")
            m["side"] = t[1]
            t = nxt()
        while t[0] == "SEC":
            m["sections"].append((t[1], float(t[2])))
            t = nxt()
        while t[0] == "W":
            if len(t) != 20:
                raise ValueError("W")
            m["windows"].append(dict(target=t[1], start=float(t[2]), end=float(t[3]), start_frame=int(t[4]), end_frame=int(t[5]),
                                     flags=t[6:16], contact=t[15], offset=[float(x) for x in t[16:19]]))
            t = nxt()
        for k in range(m["frames"]):
            if k:
                t = nxt()
            if t[0] != "R" or len(t) != 5:
                raise ValueError("R")
            m["root"].append([float(x) for x in t[1:]])
        t = nxt()
        if t[0] != "C":
            raise ValueError("C")
        for k in range(m["frames"]):
            t = nxt()
            if t[0] != "P" or len(t) != 7 * len(bones) + 1:
                raise ValueError("P")
            m["pose"].append([float(x) for x in t[1:]])
        if nxt() != ["E"]:
            raise ValueError("E")
        out.append(m)
    if nxt() != ["END"] or i != len(lines):
        raise ValueError("END")
    return dict(bones=bones, montages=out)


def strip_side(text):
    """the file without its SIDE lines (readable by a reader that predates SIDE)."""
    return "".join(l for l in text.splitlines(True) if not l.startswith("SIDE "))


def project_root(arg):
    if arg:
        return arg
    p = HERE
    for _ in range(8):
        if os.path.isdir(os.path.join(p, "Extracted")) and os.path.isdir(os.path.join(p, *MELEE_WORK.split("/"))):
            return p
        p = os.path.dirname(p)
    raise SystemExit("project root not found (--root)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root")
    ap.add_argument("--out", required=True)
    ap.add_argument("--body", action="append", choices=("woman", "man"))
    ap.add_argument("--fixture")
    a = ap.parse_args()
    root = project_root(a.root)
    for body in a.body or ["woman", "man"]:
        r = bake_body(root, body, a.out, a.fixture)
        f = r["file"]
        print(body, "no montage passed the gates: no file" if f is None else "%s %d %s montages %d" % (
            f["name"], f["bytes"], f["sha256"], f["count"]))
        for k, c in r["montages"].items():
            fl, bf = c.get("frontledge"), c.get("backfloor")
            cl = {x["h"]: x for x in c.get("clearance", [])}
            print("  %-40s side %s %+.3f n %d FL %s BF %s top %s clear(1.0) knee %s ankle %s hips %s step %.1f sole %.3f %s" % (
                k, c["side"], c["side_mean_m"], c["frames"], "%d-%d %s" % (fl["start"], fl["end"], fl["hand"]) if fl else "-",
                "%d-%d %s" % (bf["start"], bf["end"], bf["foot"]) if bf else "-", fl["hand_top_z"] if fl else "-",
                cl[1.0]["clear_knee"] if cl else "-", cl[1.0]["clear_ankle"] if cl else "-", cl[1.0]["clear_hips"] if cl else "-",
                c["max_joint_step_deg"], c["sole_min"], "OK" if not c["errors"] else "MISSING " + "; ".join(c["errors"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
