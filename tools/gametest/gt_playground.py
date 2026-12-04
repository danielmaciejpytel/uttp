"""Test playground site for the in-game harness (night.py --site): where V starts, which way the camera looks and whether a
scenario's route fits the playground, from the playground layout (boxes relative to the playground anchor).

    sites = load_sites()                     # playground_sites.json next to this file (validated)
    site = resolve_site('auto', 'female')    # 'playground' | 'legacy'
    layout, why = load_layout(sites['playground'])   # None + a reason when the layout file is missing
    choose_heading(layout, home, route_points, cam_yaw, tol)

Conventions
  game yaw (deg): 0 = +Y, counter-clockwise (yaw 90 looks along -X); camera yaw from the POS line forward cf: atan2(-cf.x, cf.y)
  camera frame of a route (gt_night.route_estimate points): x right, y forward of the camera at the scenario start
  layout boxes: 'center' / 'half' (m) relative to the anchor, z = 0 at the floor top; 'quat' (x, y, z, w) or 'yaw_deg'
  a route point is blocked when a vertical capsule (radius CAPSULE_R) meets a box between BAND[0] and BAND[1] above the floor,
  or leaves the floor; the floor and the ceiling are no obstacles, the walls are
  facing (optional "facing" of a site): how V is turned when she is put back at the start point before a scenario,
  {"default": spec, "scenarios": {name: spec | {"facing": spec, "why": text}}}; spec = "camera" (V faces the camera),
  "camera+N" / "camera-N" (V faces the camera yaw + N deg, counter-clockwise like every game yaw: camera+90 = V looks to the
  left of the camera, camera+180 = V faces the camera itself) or "keep" (V keeps her yaw, only the position is reset); a
  macro part is looked up by its own name first, then by the macro's name, then the default ("camera")
"""
from __future__ import annotations

import json
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
SITES_FILE = os.path.join(HERE, 'playground_sites.json')
SITE_CHOICES = ('auto', 'playground', 'legacy')
CAPSULE_R = 0.4                 # m, V's capsule radius for the route check
BAND = (0.15, 1.9)              # m above the floor: what V's body can run into (lower = a step, higher = above the head)
BAND_SAMPLES = 8
ROUTE_STEP_M = 0.25             # spacing of the checked route points
HEADING_STEP_DEG = 45.0
NOT_SOLID = ('floor', 'ceiling')
FACING_DEFAULT = 'camera'
FACING_RE = re.compile(r'^(?:camera(?:([+-])(\d+(?:\.\d+)?))?|(keep))$')


class SiteError(ValueError):
    pass


# ---------------------------------------------------------------------------------------------- yaw / camera maths

def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def yaw_of_forward(fx: float, fy: float) -> float:
    """Game yaw (deg) of a horizontal forward vector (the POS line's cf)."""
    return math.degrees(math.atan2(-fx, fy)) + 0.0     # + 0.0: no '-0.0' in the console commands


def forward_of_yaw(yaw: float) -> tuple[float, float]:
    a = math.radians(yaw)
    return -math.sin(a), math.cos(a)


def yaw_gap(a: float, b: float) -> float:
    """|a - b| in degrees, 0..180."""
    return abs(wrap_deg(a - b))


def to_world(points, home, cam_yaw: float) -> list[tuple[float, float]]:
    """Camera-frame route points (x right, y forward) -> world (x, y) for a camera with yaw `cam_yaw` and V at `home`."""
    fx, fy = forward_of_yaw(cam_yaw)
    rx, ry = fy, -fx
    return [(home[0] + x * rx + y * fx, home[1] + x * ry + y * fy) for x, y in points]


def resample(points, step: float = ROUTE_STEP_M) -> list[tuple[float, float]]:
    """The route from (0, 0) through `points`, as points at most `step` m apart (the check never jumps over a thin wall)."""
    out = [(0.0, 0.0)]
    for p in points:
        x0, y0 = out[-1]
        d = math.hypot(p[0] - x0, p[1] - y0)
        if d < step:
            continue
        n = int(d // step)
        for k in range(1, n + 1):
            t = k * step / d
            out.append((x0 + (p[0] - x0) * t, y0 + (p[1] - y0) * t))
    if points and math.hypot(points[-1][0] - out[-1][0], points[-1][1] - out[-1][1]) > 1e-6:
        out.append(tuple(points[-1]))
    return out


# ---------------------------------------------------------------------------------------------- sites

def load_sites(path: str = SITES_FILE) -> dict:
    """playground_sites.json -> {'playground': {...}}; raises SiteError on a missing key or a wrong value."""
    with open(path, encoding='utf-8') as f:
        data = json.load(f)
    sites = data.get('sites') if isinstance(data, dict) else None
    if not isinstance(sites, dict) or 'playground' not in sites:
        raise SiteError(f'{os.path.basename(path)}: "sites" with a "playground" entry expected')
    for name, s in sites.items():
        validate_site(name, s)
    return sites


def _vec(v, n: int, what: str) -> list[float]:
    if not isinstance(v, (list, tuple)) or len(v) != n:
        raise SiteError(f'{what}: {n} numbers expected, got {v!r}')
    out = []
    for x in v:
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
            raise SiteError(f'{what}: {n} numbers expected, got {v!r}')
        out.append(float(x))
    return out


def validate_site(name: str, s) -> None:
    if not isinstance(s, dict):
        raise SiteError(f'site {name}: an object expected')
    for key in ('save', 'layout'):
        if not isinstance(s.get(key), str) or not s[key].strip():
            raise SiteError(f'site {name}: "{key}" (text) missing')
    if os.path.isabs(s['layout']):
        raise SiteError(f'site {name}: "layout" must be relative to the project folder')
    _vec(s.get('anchor'), 3, f'site {name} anchor')
    _vec(s.get('home'), 3, f'site {name} home')
    car = s.get('car')
    if not isinstance(car, dict):
        raise SiteError(f'site {name}: "car" {{"at": [x, y, z], "yaw": deg}} missing')
    _vec(car.get('at'), 3, f'site {name} car.at')
    _vec([car.get('yaw')], 1, f'site {name} car.yaw')
    w = s.get('weapon')
    if not isinstance(w, dict) or not isinstance(w.get('family'), str) or not isinstance(w.get('record'), str):
        raise SiteError(f'site {name}: "weapon" {{"family", "record"}} missing')
    validate_facing(name, s.get('facing'))


# ---------------------------------------------------------------------------------------------- facing per scenario

def parse_facing(spec) -> dict:
    """'camera' | 'camera+N' | 'camera-N' | 'keep' -> {'spec', 'mode': 'camera' | 'keep', 'offset': deg | None}; SiteError
    for anything else."""
    m = FACING_RE.match(spec.replace(' ', '')) if isinstance(spec, str) else None
    if not m:
        raise SiteError(f'facing {spec!r}: "camera", "camera+<deg>", "camera-<deg>" or "keep" expected')
    if m.group(3):
        return {'spec': 'keep', 'mode': 'keep', 'offset': None}
    off = float(m.group(2) or 0.0) * (-1.0 if m.group(1) == '-' else 1.0)
    if abs(off) > 180.0:
        raise SiteError(f'facing {spec!r}: the offset must be within -180 .. 180 deg')
    return {'spec': spec.replace(' ', ''), 'mode': 'camera', 'offset': off}


def _facing_entry(v) -> tuple:
    """A scenarios entry -> (spec, why)."""
    if isinstance(v, dict):
        return v.get('facing'), v.get('why') or ''
    return v, ''


def validate_facing(name: str, f) -> None:
    if f is None:
        return
    if not isinstance(f, dict):
        raise SiteError(f'site {name}: "facing" must be an object {{"default", "scenarios"}}')
    if 'default' in f:
        parse_facing(f['default'])
    sc = f.get('scenarios', {})
    if not isinstance(sc, dict):
        raise SiteError(f'site {name}: facing "scenarios" must map scenario names to a facing')
    for n, v in sc.items():
        spec, why = _facing_entry(v)
        try:
            parse_facing(spec)
        except SiteError as e:
            raise SiteError(f'site {name}: facing of {n}: {e}') from None
        if not isinstance(why, str):
            raise SiteError(f'site {name}: facing of {n}: "why" must be text')


def facing_of(site: dict | None, names) -> dict:
    """The facing of the first of `names` (a macro part, then the macro) listed in the site's facing scenarios, else the site
    default, else "camera": parse_facing() plus 'why' and 'source' (the name it was found under, or 'default')."""
    f = (site or {}).get('facing') or {}
    table = f.get('scenarios') or {}
    for n in names:
        if n and n in table:
            spec, why = _facing_entry(table[n])
            return dict(parse_facing(spec), why=why, source=n)
    return dict(parse_facing(f.get('default', FACING_DEFAULT)), why='', source='default')


def facing_unknown(site: dict | None, known) -> list:
    """Scenario names of the site's facing table that are neither a scenario nor a macro (`known`)."""
    table = ((site or {}).get('facing') or {}).get('scenarios') or {}
    return sorted(n for n in table if n not in known)


def resolve_site(choice: str, body: str | None, sites: dict | None, body_saves: dict) -> str:
    """'playground' or 'legacy'. auto = playground when the body's save is the playground save (an unknown save, --body keep,
    is legacy). playground = forced, except for a body whose known save is not the playground save (legacy: the playground
    floor is not in that save); with --body keep the save is unknown and the choice is kept."""
    if choice == 'legacy':
        return 'legacy'
    pg = (sites or {}).get('playground') or {}
    save = body_saves.get(body) if body else None
    on_floor = [s for s in [pg.get('save')] + list(pg.get('other_saves') or []) if s]
    if choice == 'playground':
        return 'legacy' if save and on_floor and save not in on_floor else 'playground'
    return 'playground' if save and save in on_floor else 'legacy'


def layout_path(site: dict, root: str) -> str:
    return os.path.join(root, *site['layout'].replace('\\', '/').split('/'))


# ---------------------------------------------------------------------------------------------- layout geometry

def _rot(b: dict):
    """Rows of the box rotation matrix (local -> anchor frame)."""
    if 'quat' in b:
        x, y, z, w = (float(v) for v in b['quat'])
        return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
                (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
                (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
    a = math.radians(float(b.get('yaw_deg', 0.0)))
    return ((math.cos(a), -math.sin(a), 0.0), (math.sin(a), math.cos(a), 0.0), (0.0, 0.0, 1.0))


class _Box:
    __slots__ = ('name', 'c', 'h', 'r', 'ext')

    def __init__(self, b: dict):
        self.name = b['name']
        self.c = tuple(float(v) for v in b['center'])
        self.h = tuple(float(v) for v in b['half'])
        self.r = _rot(b)
        # half extents of the anchor-frame bounding box
        self.ext = tuple(sum(abs(self.r[i][j]) * self.h[j] for j in range(3)) for i in range(3))

    def z_range(self) -> tuple[float, float]:
        return self.c[2] - self.ext[2], self.c[2] + self.ext[2]

    def hits(self, x: float, y: float, radius: float, zs) -> bool:
        """Does the vertical segment at (x, y), sampled at heights zs, come within `radius` (horizontally, box frame) of the box?"""
        if abs(x - self.c[0]) > self.ext[0] + radius or abs(y - self.c[1]) > self.ext[1] + radius:
            return False
        r, c, h = self.r, self.c, self.h
        dx, dy = x - c[0], y - c[1]
        for z in zs:
            dz = z - c[2]
            q = [r[0][j] * dx + r[1][j] * dy + r[2][j] * dz for j in range(3)]       # R^T (p - c)
            d = [max(abs(q[j]) - h[j], 0.0) for j in range(3)]
            if d[2] <= 1e-6 and math.hypot(d[0], d[1]) <= radius:
                return True
        return False


class Layout:
    """The playground boxes in world coordinates (anchor = world position of the layout origin, layout yaw 0)."""

    def __init__(self, data: dict, anchor, band=BAND):
        self.anchor = tuple(float(v) for v in anchor[:3])
        boxes = data.get('boxes') or []
        floor = next((b for b in boxes if b.get('name') == 'floor'), None)
        if floor is None:
            raise SiteError('layout: no "floor" box')
        self.floor = _Box(floor)
        self.zs = [band[0] + (band[1] - band[0]) * k / (BAND_SAMPLES - 1) for k in range(BAND_SAMPLES)]
        self.solid = []
        for b in boxes:
            if b.get('name') in NOT_SOLID:
                continue
            box = _Box(b)
            lo, hi = box.z_range()
            if hi > band[0] and lo < band[1]:
                self.solid.append(box)

    def blocker(self, x: float, y: float, radius: float = CAPSULE_R) -> str | None:
        """Name of what blocks a capsule standing at world (x, y): a box, or 'off the floor'; None = free."""
        lx, ly = x - self.anchor[0], y - self.anchor[1]
        f = self.floor
        if abs(lx - f.c[0]) > f.h[0] - radius or abs(ly - f.c[1]) > f.h[1] - radius:
            return 'off the floor'
        for b in self.solid:
            if b.hits(lx, ly, radius, self.zs):
                return b.name
        return None

    def free_run(self, x: float, y: float, yaw: float, radius: float = CAPSULE_R, step: float = 0.5,
                 limit: float = 200.0) -> float:
        """Free distance (m) from (x, y) along `yaw` before the capsule is blocked."""
        fx, fy = forward_of_yaw(yaw)
        s = 0.0
        while s < limit and self.blocker(x + fx * s, y + fy * s, radius) is None:
            s += step
        return s

    def route_block(self, world_points, radius: float = CAPSULE_R) -> dict | None:
        """First blocked point of a world route: {'index', 'at': (x, y), 'by', 'along_m'}; None = the whole route is free."""
        along = 0.0
        prev = None
        for i, (x, y) in enumerate(world_points):
            if prev is not None:
                along += math.hypot(x - prev[0], y - prev[1])
            prev = (x, y)
            by = self.blocker(x, y, radius)
            if by is not None:
                return {'index': i, 'at': (round(x, 2), round(y, 2)), 'by': by, 'along_m': round(along, 1)}
        return None


def load_layout(site: dict, root: str) -> tuple[Layout | None, str]:
    """(Layout, path) or (None, reason): a missing or unreadable layout file is not an error, the caller falls back."""
    path = layout_path(site, root)
    if not os.path.isfile(path):
        return None, f'layout file missing: {path}'
    try:
        with open(path, encoding='utf-8') as f:
            return Layout(json.load(f), site['anchor']), path
    except (OSError, ValueError, KeyError, TypeError) as e:
        return None, f'layout file unreadable ({type(e).__name__}: {e}): {path}'


# ---------------------------------------------------------------------------------------------- heading choice

def heading_offsets(step: float = HEADING_STEP_DEG) -> list[float]:
    """0, +step, -step, +2 step, ... up to 180: the heading closest to the current camera first."""
    out = [0.0]
    k = 1
    while k * step < 180.0:
        out += [k * step, -k * step]
        k += 1
    if abs(k * step - 180.0) < 1e-6:
        out.append(180.0)
    return out


def route_fits(layout: Layout, home, route, cam_yaw: float, tol: float = 0.0, radius: float = CAPSULE_R) -> dict | None:
    """None when the route (camera-frame points, resampled) is free for a camera at cam_yaw and at cam_yaw +- tol (the camera
    turn only settles within a tolerance), else the first block found {'yaw', 'index', 'at', 'by', 'along_m'}."""
    for y in ([cam_yaw] + ([cam_yaw - tol, cam_yaw + tol] if tol > 0 else [])):
        blk = layout.route_block(to_world(route, home, y), radius)
        if blk is not None:
            return dict(blk, yaw=round(wrap_deg(y), 1))
    return None


def choose_heading(layout: Layout, home, points, cam_yaw: float, tol: float = 0.0, radius: float = CAPSULE_R,
                   step: float = HEADING_STEP_DEG) -> dict:
    """Camera yaw for a route from `home`: the candidate (current camera + 0, +-45, +-90 ...) closest to the current camera whose
    whole route fits. {'heading': yaw | None, 'offset': deg | None, 'route_m', 'rejected': [{'offset', 'by', 'along_m'}]}."""
    route = resample(points)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(route, route[1:]))
    out = {'heading': None, 'offset': None, 'route_m': round(length, 1), 'rejected': []}
    for off in heading_offsets(step):
        yaw = wrap_deg(cam_yaw + off)
        blk = route_fits(layout, home, route, yaw, tol, radius)
        if blk is None:
            out.update(heading=round(yaw, 1), offset=off)
            return out
        out['rejected'].append({'offset': off, 'by': blk['by'], 'along_m': blk['along_m']})
    return out
