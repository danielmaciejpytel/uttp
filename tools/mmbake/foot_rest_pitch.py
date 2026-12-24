#!/usr/bin/env python3
"""Turn the feet of retargeted clips to the resting pitch of the rig they play on.

  python foot_rest_pitch.py --in A.utppmm|A.utpptrav --out B [--rig-db DB.utppmm] [--report OUT.json]

The retarget aims a foot in the world direction of the source foot (ankle -> ball), which points 24.6 deg down on flat ground.
The man's rig rests at the same pitch. The woman's rig rests at 42.7 deg: her foot, and every shoe made for it, stands on a
raised heel. With the source direction her planted foot is turned toe-up by the difference: the ball hovers about 4 cm above
the ground and the weight is on the heel.

This tool adds the constant difference (rest pitch of the rig - rest pitch of the source) about the lateral axis of the rest
pose to both feet of every frame and takes it out of the toes again:
  - the toe keeps its rotation in the model, the root and all other bones keep their values;
  - a rig whose rest pitch equals the source's gets no change (refused below MIN_CORRECTION_DEG).
A foot on a high heel has less room to roll over the ball: with the ankle on the source's track the ball leaves the ground while
the heel rises (crouch idle: 2.7 cm in the air all the time). In a database the ankle of a foot in contact therefore follows the
ball (raised_heels): at most ANKLE_MOVE_MAX, the knee opens at most KNEE_OPEN_MAX_DEG, nothing changes on a flat foot. The search
data of a database are copied unchanged: the move is a function of the foot's own pose, so equal poses stay equal.
Clips joined from a game clip and a retargeted one (MIXED) already start with the right feet: the turn fades in over the joint.
The bakers of overlays, get-up and traversal montages call turn_feet / turn_clip on the clips they read; a new motion database of
the woman (bake_motion_db.py) has to go through this tool as its last step.
Input kinds: a motion database (.utppmm, rest pose from its RIGR section) or a montage file (.utpptrav format 2, rest pose from
--rig-db, a database of the same rig). A file whose planted feet already have the resting pitch is refused.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import append_unindexed_clips as A  # noqa: E402

SOURCE_REST_PITCH_DEG = -24.568   # ankle -> ball of the source skeleton's bind pose
MIN_CORRECTION_DEG = 2.0
SOURCE_PELVIS_HEIGHT = 0.9312     # m, bind pose of the source skeleton
SOURCE_FOOT = {"Left": (-0.0054, 0.1377, -0.0630), "Right": (0.0054, 0.1377, -0.0630)}  # m, ankle -> ball, forward = +y
MIXED = re.compile(r"^VX_Exit_")  # clips with the feet of the rig up to frame MIXED_FADE[0], of the source from MIXED_FADE[1] on
MIXED_FADE = (10, 26)
ANKLE_MOVE_MAX = 0.03             # m
KNEE_OPEN_MAX_DEG = 6.0           # the knee opens at most this much over the clip
KNEE_STRAIGHT_DEG, KNEE_SOFT_DEG = 8.0, 8.0  # the move never straightens a knee beyond 180 - 8 deg, approached softly
HEEL_RAMP_DEG = 8.0               # heel raise from which the ankle follows fully
CONTACT_FADE = 4                  # frames before and after a contact over which the ankle move fades
PLANTED_SPAN_DEG = 6.0            # a file is "already corrected" when its typical planted pitch is this near the rig's rest pitch
SIDES = ("Left", "Right")


# ------------------------------------------------------------------------------------------------------ quaternions (x y z w)

def qmul(a, b):
    x1, y1, z1, w1 = np.moveaxis(np.asarray(a, float), -1, 0)
    x2, y2, z2, w2 = np.moveaxis(np.asarray(b, float), -1, 0)
    return np.stack([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2], -1)


def qconj(q):
    return np.asarray(q, float) * np.array([-1.0, -1.0, -1.0, 1.0])


def qrot(q, v):
    q, v = np.asarray(q, float), np.asarray(v, float)
    t = 2.0 * np.cross(q[..., :3], v)
    return v + q[..., 3:4] * t + np.cross(q[..., :3], t)


def qnorm(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


# ------------------------------------------------------------------------------------------------------ rig

class Rig:
    """Names, parents and local rest transforms (n x 7) of the exported bones."""

    def __init__(self, names, parents, rest):
        self.names, self.parents, self.rest = list(names), list(parents), np.asarray(rest, float)
        self.index = {n: i for i, n in enumerate(self.names)}

    @classmethod
    def from_db(cls, db):
        n = db.h["num_bones"]
        return cls(db.bone_names(), A.parents_of(db), np.frombuffer(db.by_id["RIGR"][3], "<f4").reshape(n, 7))

    def chain(self, bone):
        out, i = [], self.index[bone]
        while i >= 0:
            out.append(i)
            i = self.parents[i]
        return out[::-1]

    def world(self, local, bone):
        """(position, rotation) of a bone from local transforms (..., n, 7)."""
        local = np.asarray(local, float)
        p, q = np.zeros(local.shape[:-2] + (3,)), np.zeros(local.shape[:-2] + (4,))
        q[..., 3] = 1.0
        for i in self.chain(bone):
            p = p + qrot(q, local[..., i, :3])
            q = qnorm(qmul(q, local[..., i, 3:7]))
        return p, q

    def foot_pitch(self, local, side):
        a, t = self.world(local, side + "Foot")[0], self.world(local, side + "ToeBase")[0]
        d = t - a
        return np.degrees(np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1])))

    def between(self, side):
        """Bones between the foot and the toe (the heel joint), foot and toe excluded."""
        c = self.chain(side + "ToeBase")
        return c[c.index(self.index[side + "Foot"]) + 1:-1]


def corrections(rig):
    """side -> (constant local turn C of the foot, correction in degrees): new foot = foot * C."""
    out = {}
    for side in SIDES:
        rest_pitch = float(rig.foot_pitch(rig.rest, side))
        deg = rest_pitch - SOURCE_REST_PITCH_DEG
        a, qf = rig.world(rig.rest, side + "Foot")
        d = rig.world(rig.rest, side + "ToeBase")[0] - a
        fwd = np.array([d[0], d[1], 0.0]) / math.hypot(d[0], d[1])
        lateral = np.array([fwd[1], -fwd[0], 0.0])          # forward x up: a positive turn raises the toe
        h = math.radians(deg) / 2.0
        turn = np.append(lateral * math.sin(h), math.cos(h))
        out[side] = (qmul(qmul(qconj(qf), turn), qf), deg)
    return out


def turned(rig, corr, side, foot_q, toe_q, between_q, weight=None):
    """New local rotations of the foot and the toe; between_q = local rotations of the bones between them; weight (per frame, 0..1):
    share of the turn."""
    c = corr[side][0]
    if weight is not None:
        half = np.arccos(np.clip(c[3], -1.0, 1.0)) * np.asarray(weight, float)[:, None]
        c = np.concatenate([c[:3] / np.linalg.norm(c[:3]) * np.sin(half), np.cos(half)], 1)
    m = np.zeros(np.shape(foot_q))
    m[..., 3] = 1.0
    for q in between_q:
        m = qmul(m, q)
    return qnorm(qmul(foot_q, c)), qnorm(qmul(qmul(qmul(qconj(m), qconj(c)), m), toe_q))


def turn_feet(rig, names, rot):
    """Local rotations (frames, bones, 4) of a retargeted clip with the feet at the resting pitch of the rig (names = the bones of rot);
    the input itself for a rig that rests like the source."""
    corr = corrections(rig)
    if max(abs(corr[s][1]) for s in SIDES) < MIN_CORRECTION_DEG:
        return rot
    out, index = rot.copy(), {n: i for i, n in enumerate(names)}
    for side in SIDES:
        f, t = index[side + "Foot"], index[side + "ToeBase"]
        out[:, f], out[:, t] = turned(rig, corr, side, rot[:, f], rot[:, t], [rot[:, index[rig.names[i]]] for i in rig.between(side)])
    return out


def turn_clip(rig, clip):
    """turn_feet for a loaded .utppclip.json (its frames are changed in place)."""
    rot = np.array([[b[3:7] for b in f["bones"]] for f in clip["frames"]], float)
    new = turn_feet(rig, clip["bone_names"], rot)
    if new is not rot:
        for i in [clip["bone_names"].index(s + b) for s in SIDES for b in ("Foot", "ToeBase")]:
            for f, frame in enumerate(clip["frames"]):
                frame["bones"][i][3:7] = [float(x) for x in new[f, i]]
    return clip


# ------------------------------------------------------------------------------------------------------ raised heels

def smooth01(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3.0 - 2.0 * x)


def round_max(a, b, k):
    """max(a, b) with a rounded corner of k."""
    h = np.maximum(k - np.abs(a - b), 0.0) / k
    return np.maximum(a, b) + 0.25 * k * h * h


def contact_weight(contact, clips):
    """0..1 per frame: 1 while the contact is on, fading over CONTACT_FADE frames. clips = [(first frame, frames, loop)]."""
    w = np.zeros(len(contact))
    for first, n, loop in clips:
        on = np.flatnonzero(contact[first:first + n] > 0.5)
        if not len(on):
            continue
        near = np.concatenate([on - (n - 1), on, on + (n - 1)]) if loop else on
        d = np.abs(np.arange(n)[:, None] - near[None, :]).min(1)
        w[first:first + n] = smooth01(1.0 - d / (CONTACT_FADE + 1.0))
    return w


def raised_heels(rig, pose, weight):
    """pose (frames, bones, 7; feet already turned) with the ankles moved so that the ball of a raised foot stays where the source has
    it. weight (frames, 2). Hips, bone lengths and the model rotations of foot and toe stay; the knee keeps its plane."""
    out = np.array(pose, float)
    ratio = rig.world(rig.rest, "Hips")[0][2] / SOURCE_PELVIS_HEIGHT
    moved, opened = np.zeros((len(pose), 2)), np.zeros((len(pose), 2))
    for k, side in enumerate(SIDES):
        iu, il, ifo = (rig.index[side + b] for b in ("UpLeg", "Leg", "Foot"))
        rest_foot, q0 = rig.world(rig.rest, side + "Foot")
        rest_ball = rig.world(rig.rest, side + "ToeBase")[0]
        own, src = rest_ball - rest_foot, ratio * np.array(SOURCE_FOOT[side])
        own_l, src_l = qrot(qconj(q0), own), qrot(qconj(q0), src)   # both foot vectors in the frame of the rig's foot
        hip, q_up = rig.world(pose, side + "UpLeg")
        knee, q_leg = rig.world(pose, side + "Leg")
        ankle, q_foot = rig.world(pose, side + "Foot")
        n = len(pose)
        tile = lambda v: np.broadcast_to(v, (n, 3))  # noqa: E731
        # the source ball is ankle + yaw(own - src) + q src, the rig's own ball ankle + q own
        d = qmul(q_foot, np.broadcast_to(qconj(q0), (n, 4)))
        yaw = np.where(np.hypot(d[:, 2], d[:, 3]) > 1e-6, 2.0 * np.arctan2(d[:, 2], d[:, 3]), 0.0)
        o = own - src
        move = np.stack([np.cos(yaw) * o[0] - np.sin(yaw) * o[1], np.sin(yaw) * o[0] + np.cos(yaw) * o[1], np.full(n, o[2])], -1)
        move = move + qrot(q_foot, tile(src_l - own_l))
        v = qrot(q_foot, tile(src_l))
        pitch = np.degrees(np.arctan2(v[:, 2], np.hypot(v[:, 0], v[:, 1])))
        move = move * smooth01((SOURCE_REST_PITCH_DEG - pitch) / HEEL_RAMP_DEG)[:, None]
        # never below the ball's resting height (a ball that is lower already stays)
        z0 = ankle[:, 2] + qrot(q_foot, tile(own_l))[:, 2] - rest_ball[2]
        z1 = round_max(z0 + move[:, 2], np.minimum(z0, 0.0), 0.004)
        move[:, 2] = np.where(move[:, 2] < 0, np.minimum(z1 - z0, 0.0), move[:, 2])
        size = np.linalg.norm(move, axis=1)
        move = move * np.clip(-round_max(-size, -ANKLE_MOVE_MAX, 0.3 * ANKLE_MOVE_MAX) / np.maximum(size, 1e-9), 0, 1)[:, None]
        move = move * np.asarray(weight, float)[:, k:k + 1]
        # two bones: hip -> knee -> ankle to the moved ankle
        goal, thigh, shin = ankle + move, knee - hip, ankle - knee
        a, b = np.linalg.norm(thigh, axis=1), np.linalg.norm(shin, axis=1)
        flex0 = np.arccos(np.clip(np.sum(thigh * shin, 1) / (a * b), -1, 1))
        dist = np.linalg.norm(goal - hip, axis=1)
        want = np.arccos(np.clip((dist ** 2 - a ** 2 - b ** 2) / (2 * a * b), -1, 1))
        lim, soft = math.radians(KNEE_STRAIGHT_DEG), math.radians(KNEE_SOFT_DEG)
        held = np.where(want < lim + soft, lim + soft * np.exp(np.minimum(want - lim - soft, 0) / soft), want)
        flex = np.where(want < flex0, np.minimum(np.maximum(want, held), flex0), want)
        top = math.radians(KNEE_OPEN_MAX_DEG)
        flex = np.where(flex < flex0, flex0 - np.clip(-round_max(flex - flex0, -top, 0.5 * top), 0, None), flex)
        still = np.linalg.norm(move, axis=1) < 1e-7
        flex = np.where(still, flex0, flex)
        normal = np.cross(thigh, shin)
        normal = normal / np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)
        hinge = qrot(q_leg, tile(np.array([0.0, 0.0, -1.0])))       # knee axis of the rig, for an almost straight leg
        w = smooth01((np.degrees(flex0) - 10.0) / 10.0)[:, None]
        axis = hinge * (1 - w) + normal * w
        axis = axis / np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-9)
        half = 0.5 * (flex - flex0)[:, None]
        q_knee = np.concatenate([axis * np.sin(half), np.cos(half)], 1)
        reach = thigh + qrot(q_knee, shin)
        u, t = reach / np.linalg.norm(reach, axis=1, keepdims=True), (goal - hip) / dist[:, None]
        swing = qnorm(np.concatenate([np.cross(u, t), 1.0 + np.sum(u * t, -1, keepdims=True)], -1))
        q_up1, q_leg1 = qmul(swing, q_up), qmul(swing, qmul(q_knee, q_leg))
        q_hips = rig.world(pose, rig.names[rig.parents[iu]])[1]
        for i, q in ((iu, qmul(qconj(q_hips), q_up1)), (il, qmul(qconj(q_up1), q_leg1)), (ifo, qmul(qconj(q_leg1), q_foot))):
            q = qnorm(q) * np.where(np.sum(q * pose[:, i, 3:7], 1) < 0, -1.0, 1.0)[:, None]
            out[:, i, 3:7] = np.where(still[:, None], pose[:, i, 3:7], q)
        moved[:, k], opened[:, k] = np.linalg.norm(move, axis=1), np.degrees(flex0 - flex)
    return out, moved, opened


def planted_pitch(rig, pose, planted):
    """Median pitch of the flat planted feet: (left, right); None without such frames."""
    out = []
    for k, side in enumerate(SIDES):
        p = rig.foot_pitch(pose[planted[k]], side) if planted[k].any() else np.zeros(0)
        out.append(float(np.median(p)) if p.size else None)
    return out


def refuse_if_corrected(rig, corr, pitches, what):
    for side, p in zip(SIDES, pitches):
        if p is not None and abs(p - (SOURCE_REST_PITCH_DEG + corr[side][1])) < PLANTED_SPAN_DEG:
            raise SystemExit("%s: the planted %s foot already has the resting pitch (%.1f deg)" % (what, side.lower(), p))


def check_correction(corr, what):
    if max(abs(corr[s][1]) for s in SIDES) < MIN_CORRECTION_DEG:
        raise SystemExit("%s: the rig rests at the source pitch, nothing to correct" % what)


# ------------------------------------------------------------------------------------------------------ motion database

def correct_database(data):
    """(new bytes, report). Only leg, foot and toe rotations of the POSE section differ."""
    db = A.Db(data)
    rig = Rig.from_db(db)
    corr = corrections(rig)
    check_correction(corr, "database")
    nf, nb = db.h["num_frames"], db.h["num_bones"]
    pose = np.frombuffer(db.by_id["POSE"][3], "<f4").reshape(nf, nb, 7).copy()
    cont = np.frombuffer(db.by_id["CONT"][3], "<f4").reshape(nf, 2)
    planted = [cont[:, k] >= 0.99 for k in range(2)]
    before = planted_pitch(rig, pose, planted)
    refuse_if_corrected(rig, corr, before, "database")
    clips = [struct.unpack_from("<IIII", db.by_id["CLIP"][3], 32 * i) for i in range(db.h["num_clips"])]
    share = np.ones(nf)
    mixed = [(n, c) for n, c in zip(db.clip_names(), clips) if MIXED.match(n)]
    for _, (_, first, n, _) in mixed:
        share[first:first + n] = smooth01((np.arange(n) - MIXED_FADE[0]) / float(MIXED_FADE[1] - MIXED_FADE[0]))
    for side in SIDES:
        f, t = rig.index[side + "Foot"], rig.index[side + "ToeBase"]
        between = [pose[:, i, 3:7].astype(float) for i in rig.between(side)]
        nq, tq = turned(rig, corr, side, pose[:, f, 3:7].astype(float), pose[:, t, 3:7].astype(float), between, share)
        keep = share == 0.0
        nq[keep], tq[keep] = pose[keep, f, 3:7], pose[keep, t, 3:7]
        pose[:, f, 3:7], pose[:, t, 3:7] = nq.astype("<f4"), tq.astype("<f4")
    spans = [(first, n, bool(flags & 1)) for _, first, n, flags in clips]
    weight = np.stack([contact_weight(cont[:, k], spans) for k in range(2)], 1) * share[:, None]
    new, moved, opened = raised_heels(rig, pose.astype(float), weight)
    changed = moved.max(1) >= 1e-7
    pose[changed] = new[changed].astype("<f4")
    after = planted_pitch(rig, pose, planted)
    sections = [(s, c, e, pose.tobytes() if s == "POSE" else d) for s, c, e, d in db.sections]
    out = A.write_bytes(None, db.serialize(dict(db.h)), sections)
    return out, dict(kind="database", frames=nf, correction_deg=[corr[s][1] for s in SIDES], planted_pitch_before=before,
                     planted_pitch_after=after, mixed_clips=[n for n, _ in mixed], ankle_move_max_m=float(moved.max()),
                     knee_opening_max_deg=float(opened.max()))


# ------------------------------------------------------------------------------------------------------ montage file

def correct_montages(text, rig):
    """(new text, report) of a .utpptrav format 2 file: the foot and toe rotations of every P line."""
    corr = corrections(rig)
    check_correction(corr, "montage file")
    lines = text.split("\n")
    head = next((x for x in lines[:8] if x.startswith("POSEBONES ")), None)
    if not lines[0].startswith("utpp-traversal 2") or head is None:
        raise SystemExit("not a montage file of format 2 (no pose lines)")
    names = head.split(" ")[2:]
    index = {n: i for i, n in enumerate(names)}
    if any(rig.index.get(n) is None for n in names):
        raise SystemExit("the montage file names a bone the rig database does not have")
    rows = [i for i, x in enumerate(lines) if x.startswith("P ")]
    val = np.array([lines[i].split(" ")[1:] for i in rows], dtype=float).reshape(len(rows), len(names), 7)
    full = np.repeat(rig.rest[None], len(rows), 0)
    for n, i in index.items():
        full[:, rig.index[n]] = val[:, i]
    low = [np.abs(rig.foot_pitch(full, s) - SOURCE_REST_PITCH_DEG) < 1.5 for s in SIDES]   # flat feet of the source
    rest = [np.abs(rig.foot_pitch(full, s) - (SOURCE_REST_PITCH_DEG + corr[s][1])) < 1.5 for s in SIDES]
    if sum(int(x.sum()) for x in rest) > sum(int(x.sum()) for x in low):
        raise SystemExit("montage file: more feet at the resting pitch than at the source pitch, already corrected")
    for side in SIDES:
        f, t = index[side + "Foot"], index[side + "ToeBase"]
        between = [full[:, i, 3:7] for i in rig.between(side)]
        nq, tq = turned(rig, corr, side, val[:, f, 3:7], val[:, t, 3:7], between)
        for r, i in enumerate(rows):
            tok = lines[i].split(" ")
            tok[1 + 7 * f + 3:1 + 7 * f + 7] = ["%.6f" % (x + 0.0) for x in nq[r]]
            tok[1 + 7 * t + 3:1 + 7 * t + 7] = ["%.6f" % (x + 0.0) for x in tq[r]]
            lines[i] = " ".join("0.000000" if x == "-0.000000" else x for x in tok)
    return "\n".join(lines), dict(kind="montages", frames=len(rows), correction_deg=[corr[s][1] for s in SIDES],
                                  flat_source_frames=[int(x.sum()) for x in low])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--in", dest="src", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--rig-db", default="")
    ap.add_argument("--report", default="")
    a = ap.parse_args(argv)
    if os.path.abspath(a.src) == os.path.abspath(a.out):
        raise SystemExit("--out must be another file")
    data = open(a.src, "rb").read()
    if data[:14] == b"utpp-traversal":
        if not a.rig_db:
            raise SystemExit("--rig-db is needed for a montage file")
        db = A.Db(open(a.rig_db, "rb").read())
        text = data.decode("utf-8")
        m = re.search(r"^RIG (\S+) ", text, re.M)
        if not m or A.RIG_IDENTITY.get(m.group(1)) != db.rig_hash:
            raise SystemExit("the montage file and --rig-db have different rigs")
        out, rep = correct_montages(text, Rig.from_db(db))
        out = out.encode("utf-8")
    else:
        out, rep = correct_database(data)
    with open(a.out, "wb") as f:
        f.write(out)
    rep.update(input=os.path.basename(a.src), output=os.path.basename(a.out), bytes=len(out))
    if a.report:
        with open(a.report, "w", encoding="utf-8", newline="\n") as f:
            json.dump(rep, f, indent=1)
    print(json.dumps(rep))
    return 0


if __name__ == "__main__":
    sys.exit(main())
