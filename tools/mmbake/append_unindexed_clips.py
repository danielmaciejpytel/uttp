#!/usr/bin/env python3
"""Append entry-less clips to an existing motion database (.utppmm format v2) without touching any existing byte of its
sections.

  python append_unindexed_clips.py --db IN.utppmm --out OUT.utppmm --clip A.utppclip.json [--clip B ...]
                                   [--clip-list FILE] [--v2-config CFG.json] [--config config/default.json]
                                   [--report OUT.json]

An entry-less clip has no DENT entry, no DROW row and db_mask 0: the matcher never searches it, the runtime can only play it
by index (forced playback). Clips are appended in ascending name order AFTER every existing clip, so:
  - existing clip indices, frame indices, features, normalization, databases, entries, rows and boxes do not change;
  - every section of the input is a byte prefix of the same section of the output; sections without per-clip or per-frame
    records (BONE, RIGR, SCHM, SCHC, NORM, NRMV, DBAS, DENT, DROW, DFEA, DBOX, CRVN) are byte-identical;
  - the header differs only in file_size, num_frames, num_clips, num_events, payload_crc32 and header_crc32.
A literal byte prefix of the whole FILE is impossible: CLIP grows, so every later section moves (FORMAT.txt: sections are
contiguous, 16-byte aligned). The section-level identity is checked after writing (verify_append) and the run fails
otherwise. With no clip the output is byte-identical to the input (round trip check of the section parser).

Per appended clip (same rules as the v2 baker for a source pack clip without database rows):
  CLIP   name, first_frame, num_frames, flags LOOP / ENDS_POSE_MATCH / NAME_LOOP / RTZ_NONE (RTZ_PRESENT with a root_z
         track), loop_period, num_selectable 0, db_mask 0;
  CLP2   events, rtz_source, curve_mask, hip_ratio, length_s = (N - 1) / 30, added 0, recomputed_curve_mask 0;
  FFLG   CLIP_START, CLIP_END, LOOP_DUPLICATE (loops), EXCLUDED_NOTIFY inside PoseSearchExcludeFromDatabase states;
  CURV   clip curves whose name matches a CRVN curve (case-insensitive) with unit alpha (0), copied unchanged; curves with
         a physical unit (m/s, m, phase) are not copied (they need the baker's per-family modifier rules) and are reported;
  EVNT   notifies of the clip file matched by events.class_rules of --v2-config (none without it);
  RTZ_   root_z / vz as the baker (0 without a root_z track); POSE, ROOT, CONT as the baker. Loop = name matches the
         config loop regex AND first / last pose within max_pose_delta_m (UE bLoop of the source clip is reported by the
         caller, not read here).
The database must not have a SCAL section; a clip with a scale deviation above the config tolerance is refused (adding
SCAL would change the header flags and every frame's layout).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import struct
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mmbake_motion as M  # noqa: E402

# Rig identity hashes of the two V rigs (FORMAT.txt, "Rig identity").
RIG_IDENTITY = {"player_woman_skeleton": 0xF62810A88A8BFDA9, "player_man_skeleton": 0xAFE2CFEDCF97CDF7}
GROWING = ("STRS", "CLIP", "CLP2", "FFLG", "CURV", "EVNT", "RTZ_", "POSE", "ROOT", "CONT")
HEADER_CHANGED = {(16, 24): "file_size", (36, 40): "num_frames", (44, 48): "num_clips", (76, 80): "num_events",
                  (92, 96): "payload_crc32", (96, 100): "header_crc32"}
EXCLUDE_NOTIFY_CLASSES = ("AnimNotifyState_PoseSearchExcludeFromDatabase",)


# ---------------------------------------------------------------------------------------------------------- file model

class Db:
    """Parsed v2 file: header fields, flags and the ordered section list [(id, count, elem, bytes)]."""

    def __init__(self, data: bytes):
        b, h, _ = M.read_v2(data)
        self.data = data
        self.h = h
        self.flags = struct.unpack_from("<I", b, 32)[0]
        self.rig_hash = struct.unpack_from("<Q", b, 24)[0]
        if struct.unpack_from("<Q", b, 16)[0] != len(b):
            raise SystemExit("file_size field differs from the file size")
        if zlib.crc32(b[128:]) & 0xFFFFFFFF != h["pcrc"]:
            raise SystemExit("payload CRC mismatch")
        hb = bytearray(b[:128])
        struct.pack_into("<I", hb, 96, 0)
        if zlib.crc32(bytes(hb)) & 0xFFFFFFFF != struct.unpack_from("<I", b, 96)[0]:
            raise SystemExit("header CRC mismatch")
        self.sections = []
        for i in range(h["nsec"]):
            sid, cnt, esz, _, off, size = struct.unpack_from("<IIIIQQ", b, h["table"] + M.SECTION_ENTRY_SIZE * i)
            self.sections.append([struct.pack("<I", sid).decode("ascii"), cnt, esz, bytes(b[off:off + size])])
        self.by_id = {s[0]: s for s in self.sections}
        for need in GROWING + ("BONE", "CRVN"):
            if need not in self.by_id:
                raise SystemExit(f"section {need} missing")
        if "SCAL" in self.by_id or self.flags & 1:
            raise SystemExit("databases with a SCAL section are not supported")

    def strings(self):
        blob = self.by_id["STRS"][3]
        out, i = {}, 0
        while i < len(blob):
            j = blob.index(b"\0", i)
            s = blob[i:j].decode("utf-8")
            out.setdefault(s, i)
            i = j + 1
        return out

    def string_at(self, off):
        blob = self.by_id["STRS"][3]
        return blob[off:blob.index(b"\0", off)].decode("utf-8")

    def bone_names(self):
        bone = self.by_id["BONE"][3]
        return [self.string_at(struct.unpack_from("<I", bone, 16 * i)[0]) for i in range(self.h["num_bones"])]

    def clip_names(self):
        clip = self.by_id["CLIP"][3]
        return [self.string_at(struct.unpack_from("<I", clip, 32 * i)[0]) for i in range(self.h["num_clips"])]

    def curve_names(self):
        crvn = self.by_id["CRVN"][3]
        return [(self.string_at(struct.unpack_from("<I", crvn, 8 * k)[0]), struct.unpack_from("<I", crvn, 8 * k + 4)[0])
                for k in range(self.h["num_curves"])]

    def serialize(self, h):
        hdr = dict(rig_hash=self.rig_hash, flags=self.flags, num_frames=h["num_frames"], num_bones=h["num_bones"],
                   num_clips=h["num_clips"], num_schemas=h["num_schemas"], num_channels=h["num_channels"],
                   num_norms=h["num_norms"], num_databases=h["num_databases"], num_entries=h["num_entries"],
                   num_rows=h["num_rows"], num_curves=h["num_curves"], num_events=h["num_events"], fps=h["fps"],
                   bound_sm_size=h["sm"], bound_lr_size=h["lr"], max_dims=h["max_dims"], dfea_floats=h["dfea_floats"],
                   dbox_floats=h["dbox_floats"])
        return hdr


def write_bytes(path, hdr, sections):
    """M.write_v2 into memory (it writes the file and returns the bytes); path None = no file."""
    if path is None:
        import tempfile
        fd, tmp = tempfile.mkstemp(suffix=".utppmm")
        os.close(fd)
        try:
            return M.write_v2(tmp, hdr, [tuple(s) for s in sections])
        finally:
            os.remove(tmp)
    os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
    return M.write_v2(path, hdr, [tuple(s) for s in sections])


# ---------------------------------------------------------------------------------------------------------- clips

def load_event_rules(v2_config):
    if not v2_config:
        return []
    cfg = M.load_json(v2_config)
    return [(re.compile(r["regex"]), r["tag"], r["side"]) for r in cfg["events"]["class_rules"]]


def build_clip(path, cfg1, names, parents, curve_names, ev_rules, scale_tol):
    c = M.ClipData(path, cfg1, names, parents)
    raw = M.load_json(path)
    N = c.N
    info = {"name": c.name, "path": path, "num_frames": N, "fps": M.FPS, "rig": c.rig, "hip_ratio": float(np.float32(c.hip_ratio))}
    scale_dev = float(np.abs(c.S - 1.0).max())
    info["scale_dev"] = scale_dev
    if scale_dev > scale_tol:
        raise SystemExit(f"{path}: scale deviation {scale_dev:g} > {scale_tol:g} (the database has no SCAL section)")
    c.loop = bool(c.name_loop and c.ends_match)
    info.update(loop=c.loop, name_loop=bool(c.name_loop), ends_match=bool(c.ends_match), pose_delta_m=c.pose_delta)
    if c.name_loop and not c.ends_match:
        info["warning"] = f"name loop but first/last pose differ by {c.pose_delta:.4f} m: stored as non-loop"
    rtz_src = M.RTZ_SRC_ROOT_Z if c.root_z is not None else M.RTZ_SRC_NONE
    flags = (M.CF_LOOP if c.loop else 0) | (M.CF_ENDS_POSE_MATCH if c.ends_match else 0) \
        | (M.CF_NAME_LOOP if c.name_loop else 0) | (M.CF_RTZ_PRESENT if rtz_src == M.RTZ_SRC_ROOT_Z else M.CF_RTZ_NONE)
    # frame flags
    ff = np.zeros(N, np.uint32)
    ff[0] |= M.FF_CLIP_START
    ff[N - 1] |= M.FF_CLIP_END
    if c.loop:
        ff[N - 1] |= M.FF_LOOP_DUPLICATE
    tt = np.arange(N) / M.FPS
    for n in raw.get("notifies", []):
        if (n.get("class") or "") in EXCLUDE_NOTIFY_CLASSES:
            t0, du = float(n["trigger_time"]), float(n.get("duration", 0.0))
            ff[(tt >= t0 - 1e-6) & (tt <= t0 + du + 1e-6)] |= M.FF_EXCLUDED_NOTIFY
    # curves (alpha only)
    NC = len(curve_names)
    curv = np.zeros((N, NC), np.float64)
    cmask = 0
    copied, skipped = [], []
    lower = {k.lower(): v for k, v in c.curves_clip.items()}
    for k, (cn, unit) in enumerate(curve_names):
        v = lower.get(cn.lower())
        if v is None:
            continue
        if unit != 0 or len(v) != N:
            skipped.append(cn)
            continue
        curv[:, k] = np.asarray(v, float)
        cmask |= 1 << k
        copied.append(cn)
    for k in lower:
        if k not in {cn.lower() for cn, _ in curve_names} and k not in ("contact_l", "contact_r"):
            skipped.append(k)
    info.update(curves_copied=copied, curves_not_copied=sorted(set(skipped)), curve_mask=cmask)
    info["has_contacts"] = all(k in lower and len(lower[k]) == N for k in ("contact_l", "contact_r"))
    # events (source pack notify rules)
    evs = []
    for n in raw.get("notifies", []):
        cls = n.get("class") or ""
        for rx, tag, side in ev_rules:
            m = rx.match(cls)
            if m:
                sd = side.format(**m.groupdict()) if side else ""
                evs.append((float(n["trigger_time"]), float(n.get("duration", 0.0)), tag.format(**m.groupdict()), cls, sd))
                break
    evs.sort(key=lambda x: (x[0], x[2], x[4]))
    # root steps (as the baker)
    Ta, Tn = c.T.copy(), np.empty_like(c.T)
    Tn[:-1] = c.T[1:]
    if c.loop:
        Tn[-1] = c.root_at(np.array([2 * N]))[0]
    else:
        Ta[-1], Tn[-1] = c.T[-2], c.T[-1]
    r = np.zeros((N, 4))
    r[:, 0:2] = M.rot2(-Ta[:, 2], Tn[:, :2] - Ta[:, :2])
    r[:, 2] = Tn[:, 2] - Ta[:, 2]
    rtz = np.zeros((N, 2))
    if c.root_z is not None:
        z = c.root_z
        rtz[1:-1, 1] = (z[2:] - z[:-2]) * M.FPS / 2.0
        rtz[0, 1] = (z[1] - z[0]) * M.FPS
        rtz[-1, 1] = (z[-1] - z[-2]) * M.FPS
        rtz[:, 0] = z
    info.update(events=len(evs), length_s=float(np.float32((N - 1) / M.FPS)), flags=flags, rtz_source=rtz_src)
    return dict(info=info, flags=flags, rtz_src=rtz_src, ff=ff, curv=curv, cmask=cmask, evs=evs,
                pose=np.concatenate([c.P, c.Q], axis=-1).astype("<f4"), root=r.astype("<f4"), rtz=rtz.astype("<f4"),
                cont=c.contacts.astype("<f4"), hip_ratio=float(c.hip_ratio), loop=c.loop)


# ---------------------------------------------------------------------------------------------------------- append

def parents_of(db):
    bone = db.by_id["BONE"][3]
    return [struct.unpack_from("<i", bone, 16 * i + 4)[0] for i in range(db.h["num_bones"])]


def append(db_bytes, clip_paths, cfg1, ev_rules=(), out_path=None):
    db = Db(db_bytes)
    h = dict(db.h)
    names = db.bone_names()
    parents = parents_of(db)
    existing = db.clip_names()
    curve_names = db.curve_names()
    scale_tol = float(cfg1.get("scale_tolerance", 1e-5))
    built = [build_clip(p, cfg1, names, parents, curve_names, list(ev_rules), scale_tol) for p in clip_paths]
    built.sort(key=lambda x: x["info"]["name"])
    seen = set(existing)
    for x in built:
        nm = x["info"]["name"]
        if nm in seen:
            raise SystemExit(f"clip {nm} is already in the database (or given twice)")
        seen.add(nm)
        rig = x["info"]["rig"]
        if rig not in RIG_IDENTITY:
            raise SystemExit(f"{x['info']['path']}: unknown rig {rig!r}")
        if RIG_IDENTITY[rig] != db.rig_hash:
            raise SystemExit(f"{x['info']['path']}: rig {rig} does not match the database rig identity {db.rig_hash:#018x}")
    if not built:
        out = write_bytes(out_path, db.serialize(h), db.sections)
        return out, []
    # strings: existing blob unchanged (already NUL-padded to 4), new strings after it
    sec = {s[0]: s for s in [list(x) for x in db.sections]}
    smap = db.strings()
    blob = bytearray(sec["STRS"][3])

    def add(s):
        if s in smap:
            return smap[s]
        off = len(blob)
        blob.extend(s.encode("utf-8") + b"\0")
        smap[s] = off
        return off

    nf0, nc0, ne0, NC = h["num_frames"], h["num_clips"], h["num_events"], h["num_curves"]
    first, ev_cursor = nf0, ne0
    clip_b, clp2_b, ffl, curv, evnt, rtz, pose, root, cont = (bytearray(), bytearray(), [], [], bytearray(), [], [], [], [])
    manifest = []
    for i, x in enumerate(built):
        inf = x["info"]
        N = inf["num_frames"]
        clip_b += struct.pack("<IIIIIIQ", add(inf["name"]), first, N, x["flags"], N - 1 if x["loop"] else 0, 0, 0)
        clp2_b += struct.pack("<IIIIffII", ev_cursor, len(x["evs"]), x["rtz_src"], x["cmask"], float(x["hip_ratio"]),
                              float(np.float32((N - 1) / M.FPS)), 0, 0)
        for (tt, du, tag, cls, sd) in x["evs"]:
            fl = (M.EVF_SIDE_LEFT if sd == "L" else M.EVF_SIDE_RIGHT if sd == "R" else 0) | (M.EVF_STATE if du > 0 else 0)
            evnt += struct.pack("<IffIII", nc0 + i, tt, du, add(tag), add(cls), fl)
        ffl.append(x["ff"])
        cv = np.zeros((N, NC + 1), np.float32)
        cv.view(np.uint32)[:, 0] = x["cmask"]
        cv[:, 1:] = x["curv"].astype(np.float32)
        curv.append(cv)
        rtz.append(x["rtz"])
        pose.append(x["pose"])
        root.append(x["root"])
        cont.append(x["cont"])
        manifest.append(dict(inf, index=nc0 + i, first_frame=first, first_event=ev_cursor))
        first += N
        ev_cursor += len(x["evs"])
    while len(blob) % 4:
        blob += b"\x00"
    nf1 = first
    ext = {
        "STRS": bytes(blob),
        "CLIP": sec["CLIP"][3] + bytes(clip_b),
        "CLP2": sec["CLP2"][3] + bytes(clp2_b),
        "FFLG": sec["FFLG"][3] + np.concatenate(ffl).astype("<u4").tobytes(),
        "CURV": sec["CURV"][3] + np.concatenate(curv).astype("<f4").tobytes(),
        "EVNT": sec["EVNT"][3] + bytes(evnt),
        "RTZ_": sec["RTZ_"][3] + np.concatenate(rtz).astype("<f4").tobytes(),
        "POSE": sec["POSE"][3] + np.concatenate(pose).astype("<f4").tobytes(),
        "ROOT": sec["ROOT"][3] + np.concatenate(root).astype("<f4").tobytes(),
        "CONT": sec["CONT"][3] + np.concatenate(cont).astype("<f4").tobytes(),
    }
    counts = {"STRS": len(blob), "CLIP": nc0 + len(built), "CLP2": nc0 + len(built), "EVNT": ev_cursor}
    sections = []
    for sid, cnt, esz, data in db.sections:
        if sid in ext:
            data = ext[sid]
            cnt = counts.get(sid, nf1)
        sections.append((sid, cnt, esz, data))
    h.update(num_frames=nf1, num_clips=nc0 + len(built), num_events=ev_cursor)
    out = write_bytes(out_path, db.serialize(h), sections)
    verify_append(db_bytes, out)
    return out, manifest


def verify_append(old: bytes, new: bytes):
    """Section-level prefix identity (see the module docstring). Returns a dict report; raises SystemExit on a violation."""
    a, b = Db(old), Db(new)
    rep = {"sections": {}}
    if [s[0] for s in a.sections] != [s[0] for s in b.sections]:
        raise SystemExit("section order / ids differ")
    for (sid, ca, ea, da), (_, cb, eb, dbb) in zip(a.sections, b.sections):
        if ea != eb:
            raise SystemExit(f"{sid}: element size changed")
        if sid in GROWING:
            ok = dbb[:len(da)] == da and cb >= ca
            rep["sections"][sid] = {"kind": "prefix", "old_bytes": len(da), "new_bytes": len(dbb), "ok": ok}
        else:
            ok = da == dbb and ca == cb
            rep["sections"][sid] = {"kind": "identical", "bytes": len(da), "ok": ok}
        if not ok:
            raise SystemExit(f"{sid}: existing bytes changed")
    ha, hb = bytearray(old[:128]), bytearray(new[:128])
    for (lo, hi) in HEADER_CHANGED:
        ha[lo:hi] = b"\0" * (hi - lo)
        hb[lo:hi] = b"\0" * (hi - lo)
    if ha != hb:
        raise SystemExit("header changed outside file_size / num_frames / num_clips / num_events / CRCs")
    rep["header_changed_fields"] = sorted(v for (lo, hi), v in HEADER_CHANGED.items() if old[lo:hi] != new[lo:hi])
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--db", required=True, help="input .utppmm (v2, read only)")
    ap.add_argument("--out", required=True, help="output .utppmm (must differ from --db)")
    ap.add_argument("--clip", action="append", default=[], help="utppclip json to append (repeatable)")
    ap.add_argument("--clip-list", default=None, help="text file, one utppclip path per line (# comments)")
    ap.add_argument("--config", default=os.path.join(HERE, "config", "default.json"), help="bones / loop rule / scale tolerance")
    ap.add_argument("--v2-config", default=None, help="baker data file: events.class_rules (no events without it)")
    ap.add_argument("--report", default=None, help="write the clip list + section identity report here (json)")
    a = ap.parse_args(argv)
    if os.path.abspath(a.db) == os.path.abspath(a.out):
        raise SystemExit("--out must differ from --db")
    paths = list(a.clip)
    if a.clip_list:
        base = os.path.dirname(os.path.abspath(a.clip_list))
        for ln in open(a.clip_list, encoding="utf-8"):
            ln = ln.strip()
            if ln and not ln.startswith("#"):
                paths.append(ln if os.path.isabs(ln) else os.path.join(base, ln))
    cfg1 = M.load_json(a.config)
    old = open(a.db, "rb").read()
    out, manifest = append(old, paths, cfg1, load_event_rules(a.v2_config), a.out)
    rep = verify_append(old, out)
    res = {"input": os.path.basename(a.db), "input_sha256": hashlib.sha256(old).hexdigest(),
           "output": os.path.basename(a.out), "output_sha256": hashlib.sha256(out).hexdigest(),
           "clips_before": Db(old).h["num_clips"], "clips_after": Db(out).h["num_clips"], "appended": manifest,
           "identity": rep}
    if a.report:
        with open(a.report, "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1)
    print(f"appended {len(manifest)} clips: {res['clips_before']} -> {res['clips_after']} clips, sha256 {res['output_sha256']}")
    print("sections: " + ", ".join(f"{k}:{v['kind']}" for k, v in rep["sections"].items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
