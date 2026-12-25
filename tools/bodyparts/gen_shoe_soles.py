"""Toe angle per piece of footwear: writes plugin/UTPP/cet/utpp_body/shoe_soles.lua from shoe_sole_angles.csv.

Many shoe meshes are modelled with the tip of the sole bent upwards, so the tip stands in the air while the foot rests flat.
A turn of the toe bone about its own joint, tip down, closes the gap. The angle belongs to the shoe; the table names the mesh by
the hash of its depot path, the only key that is the same for every item and colour that draws it.

usage: python -I tools/bodyparts/gen_shoe_soles.py                    table from the CSV
       python -I tools/bodyparts/gen_shoe_soles.py --check            exit 1 when the CSV is wrong or the table is stale
       python -I tools/bodyparts/gen_shoe_soles.py --measure DIR      measure every shoe again (glb exports of the meshes as
                                                                      DIR/<base|ep1>/<mesh name>.glb), write the CSV and the table
       python -I tools/bodyparts/gen_shoe_soles.py --measure DIR --check   compare only, exit 1 on a difference
       --csv FILE, --out FILE   other files; --rig-man FILE, --rig-woman FILE   skeletons as json (rest pose), with --measure

shoe_sole_angles.csv, one row per mesh (centimetres above the ground in the rest pose of the body, degrees with the tip down +):
  body, id, mesh_path   man | woman, a readable name, depot path of the mesh
  eye_deg               angle judged on pictures of the mesh: sole straight, no fold; 0 = nothing to turn
  max_deg               upper limit from the movement (recorded steps) for a foot on the ground in any pose; equal to eye_deg when
                        it adds none
  flat_max_deg          the same limit for a foot that stands flat, at least max_deg; empty = max_deg
  path_hash             fnv1a64 of the lower-case path with backslashes, decimal
  angle_deg, cut_by     the result and the rule that made it smaller than min(eye_deg, max_deg)
  flat_deg              the result for a foot that stands flat, by the same rule up to min(eye_deg, flat_max_deg)
  *_cm                  lowest point of a zone before / after the turn by flat_deg, of the foot where it is worse: the higher tip, the
                        deeper middle and ball (empty in rows that are not turned); tip_before_cm goes into the table
A new shoe: add a row with body, id, eye_deg, max_deg and mesh_path, then run --measure.

THE DEPTH RULE
  Zones along the foot, each by the lowest point of its surface (points on the triangles, not only their corners): heel (the last 5 cm), ball (within 2 cm of the toe joint), tip (the last 2 cm in
  front) and middle (between ball and tip). angle_deg is the largest angle up to min(eye_deg, max_deg), in steps of 0.25, at which
  no zone of either foot lies more than 0.15 cm deeper under the ground than in the untouched shoe. Under 1.5 deg the turn is not
  worth a bend: 0.
"""
import argparse
import csv
import io
import json
import math
import struct
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
STAGE = HERE.parents[1]
DEFAULT_CSV = HERE / "shoe_sole_angles.csv"
DEFAULT_OUT = STAGE / "plugin" / "UTPP" / "cet" / "utpp_body" / "shoe_soles.lua"

CM_COLUMNS = ["tip_before_cm", "tip_after_cm", "middle_after_cm", "ball_after_cm"]
COLUMNS = ["body", "path_hash", "eye_deg", "max_deg", "flat_max_deg", "angle_deg", "flat_deg", "cut_by"] + CM_COLUMNS + ["id", "mesh_path"]
GENDER = {"woman": "female", "man": "male"}
FILE_MARK = {"woman": "_pwa_", "man": "_pma_"}                      # body mark in the mesh names of the game
KINDS = {"t2_": "outfit", "s1_": "shoe", "l0_": "foot", "t0_": "foot"}   # by the start of the mesh name
MAX_ANGLE = 20.0                                                    # limit of the native UTPPSetSoleAngle

STEP, DEEPER, WORTH = 0.25, 0.15, 1.5                               # deg, cm, deg
HEEL, BALL, TIP = 5.0, 2.0, 2.0                                     # cm along the foot
BAND = 4.5                                                          # cm above the lowest point that still count as sole
SAMPLE = 0.3                                                        # cm between the points taken on the triangles of a sole


def fnv1a64(path):
    h = 0xCBF29CE484222325
    for b in path.lower().encode("utf-8"):
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def mesh_name(row):
    return row["mesh_path"].split("\\")[-1].rsplit(".", 1)[0]


def kind(row):
    """outfit (a suit with its own boots) | shoe | foot (the bare foot of a body mesh) | None"""
    return next((k for start, k in KINDS.items() if mesh_name(row).startswith(start)), None)


# ---------------------------------------------------------------- CSV and table
def read_rows(path):
    with open(path, encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def csv_text(rows):
    out = io.StringIO()
    w = csv.DictWriter(out, COLUMNS, lineterminator="\n")
    w.writeheader()
    w.writerows({c: r.get(c, "") or "" for c in COLUMNS} for r in rows)
    return out.getvalue()


def number(text):
    try:
        v = float(text)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def problems(rows):
    """What is wrong with the rows of the CSV, as one line each."""
    out = []
    if not rows:
        return ["no rows"]
    for r in rows:
        name = r.get("id") or r.get("mesh_path") or "?"
        path = r.get("mesh_path") or ""
        if r.get("body") not in GENDER:
            out.append("%s: body '%s' is not man or woman" % (name, r.get("body")))
        elif FILE_MARK[r["body"]] not in path:
            out.append("%s: the mesh is not made for the %s" % (name, r["body"]))
        if "/" in path or not path.endswith((".mesh", ".morphtarget")):
            out.append("%s: mesh_path '%s' is not a depot path with backslashes" % (name, path))
        elif kind(r) is None:
            out.append("%s: neither outfit, shoe nor foot (mesh name %s)" % (name, mesh_name(r)))
        if r.get("path_hash") != str(fnv1a64(path)):
            out.append("%s: path_hash %s is not the hash of its path (%d)" % (name, r.get("path_hash"), fnv1a64(path)))
        eye, top, angle, flat, flat_top = (number(r.get(c)) for c in ("eye_deg", "max_deg", "angle_deg", "flat_deg", "flat_max_deg"))
        if angle is None or not 0.0 <= angle <= MAX_ANGLE:
            out.append("%s: angle_deg '%s' is outside 0..%g" % (name, r.get("angle_deg"), MAX_ANGLE))
        elif eye is None or top is None or angle > min(eye, top) + 1e-9:
            out.append("%s: angle_deg %s is above eye_deg '%s' or max_deg '%s'" % (name, r["angle_deg"], r.get("eye_deg"), r.get("max_deg")))
        elif flat is None or not angle <= flat <= MAX_ANGLE or (angle == 0 and flat != 0):
            out.append("%s: flat_deg '%s' is outside angle_deg..%g, or the shoe turns nothing else" % (name, r.get("flat_deg"), MAX_ANGLE))
        elif flat_top is None or flat_top < top or flat > min(eye, flat_top) + 1e-9:
            out.append("%s: flat_deg %s is above eye_deg '%s' or flat_max_deg '%s', or that is below max_deg" % (name, r["flat_deg"], r.get("eye_deg"), r.get("flat_max_deg")))
        elif angle > 0 and not (number(r.get("tip_before_cm")) or 0) > 0:
            out.append("%s: turned, but its tip has no height (tip_before_cm '%s')" % (name, r.get("tip_before_cm")))
    for h, n in Counter(r.get("path_hash") for r in rows).items():
        if n > 1:
            out.append("mesh listed %d times: %s" % (n, ", ".join(r.get("id") or "?" for r in rows if r.get("path_hash") == h)))
    return out


def render(rows):
    lines = [
        "-- GENERATED by gen_shoe_soles.py from shoe_sole_angles.csv - do not edit by hand.",
        "-- Turn of the toes per piece of footwear (degrees, tip down) that lays its sole on the ground, by the hash of the mesh path:",
        "-- angle for a foot on the ground in any pose, flat for one that stands flat; tip = height of the untouched tip (cm).",
        "-- kind: outfit = suit with its own boots, shoe, foot = bare foot of a body mesh. Angle 0 = known, nothing to turn.",
        "return {",
        "  version = 1,",
        "  generator = \"gen_shoe_soles.py\",",
        "  hash = \"fnv1a64(lower(path), '\\\\')\",",
        "  soles = {",
    ]
    for r in rows:
        lines.append('    ["%s"] = { body = "%s", angle = %.2f, flat = %.2f, tip = %.2f, kind = "%s" }, -- %s'
                     % (r["path_hash"], GENDER[r["body"]], float(r["angle_deg"]), float(r["flat_deg"]), number(r["tip_before_cm"]) or 0, kind(r), mesh_name(r)))
    return "\n".join(lines + ["  },", "}", ""])


# ---------------------------------------------------------------- measurement (numpy only here)
def rest_pose(path):
    """{bone: 4x4 model matrix} of a serialized skeleton; x right, y forward, z up, metres"""
    import numpy as np
    root = json.loads(Path(path).read_text(encoding="utf-8"))["Data"]["RootChunk"]
    names, out = [b["$value"] for b in root["boneNames"]], []
    for parent, b in zip(root["boneParentIndexes"], root["boneTransforms"]):
        x, y, z, w = (float(b["Rotation"][k]) for k in "ijkr")
        m = np.eye(4)
        m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        m[:3, 3] = [float(b["Translation"][k]) for k in "XYZ"]
        out.append(m if int(parent) < 0 else out[int(parent)] @ m)
    return dict(zip(names, out))


class Mesh:
    """Skinned glb, all parts together: v (vertices, z up, metres), w (vertices x joints), f (triangles), ibm (inverse bind matrices)."""

    def __init__(self, path):
        import numpy as np
        types = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
        width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
        data = Path(path).read_bytes()
        size = struct.unpack_from("<I", data, 12)[0]
        g, start = json.loads(data[20:20 + size]), 20 + size + 8

        def read(i):
            a = g["accessors"][i]
            view, n, d = g["bufferViews"][a["bufferView"]], width[a["type"]], np.dtype(types[a["componentType"]])
            at, row = start + view.get("byteOffset", 0) + a.get("byteOffset", 0), d.itemsize * n
            raw = np.lib.stride_tricks.as_strided(np.frombuffer(data, np.uint8, offset=at), (a["count"], row),
                                                  (view.get("byteStride", 0) or row, 1))
            x = np.frombuffer(raw.tobytes(), d).reshape(a["count"], n).astype(float)
            return x / np.iinfo(d).max if a.get("normalized") else x

        skin = g["skins"][0]
        up = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])   # y up -> z up
        self.joints = [g["nodes"][j]["name"] for j in skin["joints"]]
        self.ibm = up @ read(skin["inverseBindMatrices"]).reshape(-1, 4, 4).transpose(0, 2, 1) @ np.linalg.inv(up)
        verts, weights, faces, first = [], [], [], 0
        for p in (p for m in g["meshes"] for p in m["primitives"]):
            part, v = p["attributes"], read(p["attributes"]["POSITION"])
            w = np.zeros((len(v), len(self.joints)))
            for k in range(4):
                if "JOINTS_%d" % k not in part:
                    break
                for j, x in zip(read(part["JOINTS_%d" % k]).astype(int).T, read(part["WEIGHTS_%d" % k]).T):
                    np.add.at(w, (np.arange(len(v)), j), x)
            verts.append(v)
            weights.append(w)
            faces.append(read(p["indices"]).astype(int).reshape(-1, 3) + first)
            first += len(v)
        self.v, self.w, self.f = np.concatenate(verts) @ up[:3, :3].T, np.concatenate(weights), np.concatenate(faces)


def surface_points(x, faces):
    """Points on the triangles at most SAMPLE cm apart, corners included: (corner numbers, corner shares), points x 3 each."""
    import numpy as np
    longest = np.linalg.norm(x[faces] - x[np.roll(faces, 1, 1)], axis=2).max(1)
    steps, corners, shares = np.maximum(np.ceil(longest / SAMPLE), 1).astype(int), [], []
    for n in np.unique(steps):
        i, j = np.mgrid[0:n + 1, 0:n + 1]
        inside = i + j <= n
        share = np.stack([i[inside], j[inside], n - i[inside] - j[inside]], 1) / n
        some = faces[steps == n]
        corners.append(np.repeat(some, len(share), 0))
        shares.append(np.tile(share, (len(some), 1)))
    return np.concatenate(corners), np.concatenate(shares)


def zone_heights(mesh, pose, side, angles):
    """Lowest point (cm over the ground) of heel, ball, middle, tip of one sole for every toe angle: angles x 4."""
    import numpy as np
    if side + "ToeBase" not in mesh.joints:
        raise SystemExit("the mesh has no toe joint: it cannot be turned (eye_deg has to be 0)")
    foot, toe = mesh.joints.index(side + "Foot"), mesh.joints.index(side + "ToeBase")
    ankle, ball = (100 * np.linalg.inv(mesh.ibm[j])[:3, 3] for j in (foot, toe))
    ahead = (ball - ankle)[:2] / np.linalg.norm((ball - ankle)[:2])
    x, held = 100 * mesh.v, mesh.w.sum(1) > 1e-6
    f = mesh.f[(np.sign(x[mesh.f, 0].mean(1)) == (-1 if side == "Left" else 1)) & held[mesh.f].all(1)]
    f = f[x[f, 2].min(1) < x[f, 2].min() + BAND]
    k, f = np.unique(f, return_inverse=True)                        # vertices of the sole, triangles by their place in k
    f = f.reshape(-1, 3)
    corner, part = surface_points(x[k], f)                          # a point of a triangle moves as the same mix of its corners
    low = (x[k, 2][corner] * part).sum(1) < x[k, 2].min() + BAND
    corner, part = corner[low], part[low]
    along = (((x[k, :2] - ball[:2]) @ ahead)[corner] * part).sum(1)

    share = mesh.w[k][:, [foot, toe]]
    total = share.sum(1)
    share = np.where(total > 0, share[:, 1] / np.where(total > 0, total, 1), 0)      # toe joint against foot joint
    points = np.c_[mesh.v[k], np.ones(len(k))]
    on_foot, on_toe = 100 * points @ mesh.ibm[foot].T, 100 * points @ mesh.ibm[toe].T
    foot_z = on_foot[:, :3] @ pose[side + "Foot"][2, :3] + 100 * pose[side + "Foot"][2, 3]
    row, height = pose[side + "ToeBase"][2, :3], 100 * pose[side + "ToeBase"][2, 3]
    a = np.radians(angles)[:, None]                                 # turn about -z of the toe joint: tip down on both feet
    toe_z = (row[0] * (np.cos(a) * on_toe[:, 0] + np.sin(a) * on_toe[:, 1])
             + row[1] * (np.cos(a) * on_toe[:, 1] - np.sin(a) * on_toe[:, 0]) + row[2] * on_toe[:, 2] + height)
    z = share * toe_z + (1 - share) * foot_z
    z = sum(z[:, corner[:, n]] * part[:, n] for n in range(3))
    tip = along > along.max() - TIP
    zones = along < along.min() + HEEL, abs(along) < BALL, (along > BALL) & ~tip, tip
    return np.stack([z[:, q].min(1) for q in zones], 1)


def measured(row, folder, rigs):
    """The row with path_hash, angle_deg, flat_deg, cut_by and the centimetre columns made anew by the depth rule."""
    import numpy as np
    row = dict(row, path_hash=str(fnv1a64(row["mesh_path"])), angle_deg="0.00", flat_deg="0.00", cut_by="", **{c: "" for c in CM_COLUMNS})
    eye, top = float(row["eye_deg"]), float(row["max_deg"])
    flat_top = float(row.get("flat_max_deg") or top)
    row["eye_deg"], row["max_deg"], row["flat_max_deg"] = ("%.2f" % v for v in (eye, top, flat_top))
    limit, flat_limit = min(eye, top), min(eye, max(top, flat_top))
    if limit <= 0:
        return row
    glb = Path(folder) / row["mesh_path"].split("\\")[0] / (mesh_name(row) + ".glb")
    mesh, angles = Mesh(glb), np.arange(0, flat_limit + 0.01, STEP)
    z = {side: zone_heights(mesh, rigs[row["body"]], side, angles) for side in ("Left", "Right")}
    depth = {side: np.maximum(-h, 0) for side, h in z.items()}
    fits = [(d - d[:1]).max(1) <= DEEPER + 1e-6 for d in depth.values()]
    angle, flat = (min(float(angles[f & (angles <= most + 1e-9)].max()) for f in fits) for most in (limit, flat_limit))
    if angle < limit:
        row["cut_by"] = "depth rule"
    if angle < WORTH:
        angle, flat, row["cut_by"] = 0.0, 0.0, (row["cut_by"] + ", " if row["cut_by"] else "") + "under %g deg" % WORTH
    at = int(np.searchsorted(angles, flat))
    before, after = (np.stack([h[i] for h in z.values()]) for i in (0, at))
    row["angle_deg"], row["flat_deg"] = "%.2f" % angle, "%.2f" % flat
    row.update(zip(CM_COLUMNS, ("%.2f" % v for v in (before[:, 3].max(), after[:, 3].max(), after[:, 2].min(), after[:, 1].min()))))
    return row


def default_rigs():
    sys.path.insert(0, str(HERE.parent))
    from utpp_paths import project_root
    base = Path(project_root()) / "Extracted" / "game" / "json"
    return {"man": base / "vanilla-man" / "player_man_skeleton.rig.json", "woman": base / "vanilla" / "player_woman_skeleton.rig.json"}


# ---------------------------------------------------------------- command line
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="compare instead of writing")
    ap.add_argument("--measure", type=Path, metavar="DIR", help="folder with the glb exports of the meshes")
    ap.add_argument("--csv", type=Path, default=DEFAULT_CSV)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    ap.add_argument("--rig-man", type=Path)
    ap.add_argument("--rig-woman", type=Path)
    a = ap.parse_args(argv)
    rows, wrong = read_rows(a.csv), []
    if a.measure:
        paths = {b: p or default_rigs()[b] for b, p in (("man", a.rig_man), ("woman", a.rig_woman))}
        rigs = {b: rest_pose(p) for b, p in paths.items()}
        new = [measured(r, a.measure, rigs) for r in rows]
        for old, r in zip(rows, new):
            diff = ["%s %s -> %s" % (c, old.get(c) or "-", r[c] or "-") for c in COLUMNS if (old.get(c) or "") != r[c]]
            if diff:
                print("%-44s %s" % (r["id"], ", ".join(diff)))
                wrong.append("%s: the measurement gives another row" % r["id"])
        print("measured %d meshes, %d rows differ" % (len(new), len(wrong)))
        rows = new
    wrong = (wrong if a.check else []) + problems(rows)
    if not wrong:
        text, table = csv_text(rows).encode("utf-8"), render(rows).encode("ascii")
        if a.check:
            if a.csv.read_bytes() != text:
                wrong.append("%s: columns or line ends differ from the written form" % a.csv.name)
            if not a.out.is_file() or a.out.read_bytes() != table:
                wrong.append("%s differs from %s: run tools/bodyparts/gen_shoe_soles.py" % (a.out.name, a.csv.name))
        else:
            if a.measure:
                a.csv.write_bytes(text)
            a.out.write_bytes(table)
    for w in wrong:
        print("FAIL", w)
    if wrong:
        return 1
    turning = sum(float(r["angle_deg"]) > 0 for r in rows)
    print("SHOE_SOLES=%s %d meshes, %d turning" % ("OK" if a.check else "WROTE", len(rows), turning))
    return 0


if __name__ == "__main__":
    sys.exit(main())
