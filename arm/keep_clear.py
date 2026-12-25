"""
Keep a fitted part clear of the arm it is on: the wrist camera mount's
`keep_clear:` rule, from the robot's profile.

The mount's bracket stands out from the gripper, so a folded arm can
drive it into its own shoulder. The profile says which links the part
must keep clear of (`of`) and by how much (`clearance_mm`). The part's
link and every link after it (on the SO-101: the mount, its camera
board and lens, the gripper's servo, the moving jaw) are the moving
side, as points; each link in `of` is a grid of cells, `clearance_mm`
on a side, marking where its surface is, grown by one cell each way. A
moving point in a marked cell is within reach of that link: within
`clearance_mm` of its surface for certain, a few millimetres more at
most.

`hits(q)` counts those points at a pose. A move is refused when it
raises the count from where the arm is (`refuses(now, then)`): a pose
already in contact (the mount fitted to a folded arm) can still be left.
The lab does the same in lab.js (keepClear), from the same profile and
meshes; arm/test_keep_clear.py holds the two to the same poses.

Needs numpy and the fetched description (make so101-fetch).
"""
import json
import math
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'lab'))   # build_lab: the URDF as the lab reads it
import build_lab  # noqa: E402  (parse_urdf, mesh_path, VENDOR: what the lab is built from)


_BUILT = {}


def _rpy(r):
    return np.array(build_lab._rpy_matrix(r))


def _frame(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = _rpy(rpy)
    m[:3, 3] = xyz
    return m


def _about(axis, q):
    """A turn of q radians about a unit axis, as a 4 x 4."""
    x, y, z = np.asarray(axis, float) / (np.linalg.norm(axis) or 1.0)
    c, s, t = math.cos(q), math.sin(q), 1 - math.cos(q)
    m = np.eye(4)
    m[:3, :3] = [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                 [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                 [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
    return m


def triangles(data):
    """An STL's triangles, (n, 3, 3), binary or ASCII, in its own units."""
    if data[:5] == b'solid' and b'facet' in data[:512]:
        values = [float(v) for line in data.decode('ascii', 'replace').splitlines()
                  if line.strip().startswith('vertex') for v in line.split()[1:4]]
        return np.array(values).reshape(-1, 3, 3)
    count = int.from_bytes(data[80:84], 'little')
    rows = np.frombuffer(data[84:84 + 50 * count],
                         dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return rows['v'].reshape(-1, 3, 3).astype(float)


def surface(tris, step):
    """
    Points over every triangle, no farther apart than `step` along an
    edge: each triangle split into n x n, n from its longest edge. The lab
    spreads them the same way.
    """
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    edge = np.max([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1),
                   np.linalg.norm(a - c, axis=1)], axis=0)
    ns = np.maximum(1, np.ceil(edge / step).astype(int))
    out = []
    for n in np.unique(ns):
        pick = ns == n
        ij = np.array([(i, j) for i in range(n + 1) for j in range(n + 1 - i)], float) / n
        aa, ab, ac = a[pick], b[pick] - a[pick], c[pick] - a[pick]
        out.append((aa[:, None, :] + ij[None, :, :1] * ab[:, None, :]
                    + ij[None, :, 1:] * ac[:, None, :]).reshape(-1, 3))
    return np.vstack(out) if out else np.zeros((0, 3))


def first_in_each(p, side):
    """The points `p` that are the first in their cube of `side`, in order: their indices."""
    at = np.floor(p / side).astype(np.int64)
    at -= at.min(axis=0)
    size = at.max(axis=0) + 1
    # One number per cube: sorted ten times as fast as rows of three.
    _, first = np.unique((at[:, 0] * size[1] + at[:, 1]) * size[2] + at[:, 2], return_index=True)
    return np.sort(first)


def _move(m, p):
    return p @ m[:3, :3].T + m[:3, 3]


def board_and_lens(camera):
    """
    The camera board (32 x 32 x 1.6 mm) and its lens (8.4 mm long, 9 to
    10 mm across) as points, in the mount's frame, metres: drawn where the
    lab draws them, from the profile's camera (at_mm, look, up).
    """
    at = np.array(camera['at_mm']) / 1000
    look = np.array(camera['look'], float)
    look /= np.linalg.norm(look)
    up = np.array(camera['up'], float)
    up -= look * up.dot(look)
    up /= np.linalg.norm(up)
    side = np.cross(up, -look)
    pts = []
    grid = np.linspace(-0.016, 0.016, 33)
    for depth in (-0.0092 - 0.0008, -0.0092 + 0.0008):
        for a in grid:
            for b in grid:
                pts.append(at + a * side + b * up + depth * look)
    for t in np.linspace(-0.0084, 0.0, 9):
        r = 0.005 + (0.0045 - 0.005) * (t + 0.0084) / 0.0084
        for k in range(16):
            turn = 2 * math.pi * k / 16
            pts.append(at + t * look + r * (math.cos(turn) * side + math.sin(turn) * up))
    return np.array(pts)


class KeepClear:
    """One fitted part's keep_clear rule, ready to check poses against."""

    def __init__(self, root, profile, name):
        root = pathlib.Path(root)
        part = profile['fitted'][name]
        rule = part['keep_clear']
        self.name, self.title = name, part['title']
        self.cell = rule['clearance_mm'] / 1000
        self.of = list(rule['of'])
        urdf = root / build_lab.VENDOR / profile['description']['urdf']
        links, joints = build_lab.parse_urdf(urdf.read_text())
        self.joints = {j['child']: j for j in joints}
        self.base = next(n for n in links if n not in self.joints)

        def visuals(link, swap=None):
            out = []
            for v in links[link]['visuals']:
                if swap and v['mesh'] == part['replaces']:
                    data = (root / part['mesh']['file']).read_bytes()
                    scale = [part['mesh']['scale']] * 3
                else:
                    data = build_lab.mesh_path(urdf.parent, v['file']).read_bytes()
                    scale = v['scale']
                tris = triangles(data) * np.array(scale)
                out.append(_move(_frame(v['xyz'], v['rpy']), tris.reshape(-1, 3)).reshape(-1, 3, 3))
                if swap and v['mesh'] == part['replaces'] and part.get('camera'):
                    self._rig = _frame(v['xyz'], v['rpy'])
            return np.vstack(out) if out else np.zeros((0, 3, 3))

        # The moving side: the part's link, with the part in place of the
        # mesh it replaces, and every link after it.
        self._rig = None
        moving = [part['parent']]
        while True:
            more = [c for c, j in self.joints.items() if j['parent'] in moving and c not in moving]
            if not more:
                break
            moving += more
        self.points = {}
        half = self.cell / 2
        for link in moving:
            p = surface(visuals(link, swap=link == part['parent']), half)
            if link == part['parent'] and part.get('camera') and self._rig is not None:
                p = np.vstack([p, _move(self._rig, board_and_lens(part['camera']))])
            if len(p):
                # One point per half-cell: no farther apart than that.
                self.points[link] = p[first_in_each(p, half)]
        # The links to keep clear of: cells on their surface, grown by one.
        self.grids = {}
        for link in self.of:
            p = surface(visuals(link), half)
            lo = np.floor(p.min(axis=0) / self.cell).astype(int) - 2
            idx = np.floor(p / self.cell).astype(int) - lo
            shape = idx.max(axis=0) + 3
            occ = np.zeros(shape, bool)
            occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
            grown = occ.copy()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        grown |= np.roll(np.roll(np.roll(occ, dx, 0), dy, 1), dz, 2)
            self.grids[link] = (lo, grown)

    @classmethod
    def from_profile(cls, profile, root=ROOT):
        """
        The first fitted part with a keep_clear rule, or None. Built once
        per part and description (about 2 s), then kept.
        """
        for name, part in ((profile or {}).get('fitted') or {}).items():
            if isinstance(part, dict) and part.get('keep_clear'):
                key = (str(root), name, json.dumps(part, sort_keys=True, default=str),
                       json.dumps(profile.get('description'), sort_keys=True, default=str))
                if key not in _BUILT:
                    _BUILT[key] = cls(root, profile, name)
                return _BUILT[key]
        return None

    def frames(self, q):
        """Every link's pose in the base's frame at q ({joint: radians}; missing ones at 0)."""
        out = {self.base: np.eye(4)}

        def place(link):
            if link not in out:
                j = self.joints[link]
                turn = _about(j['axis'], q.get(j['name'], 0.0)) if j['type'] in ('revolute', 'continuous') \
                    else np.eye(4)
                out[link] = place(j['parent']) @ _frame(j['xyz'], j['rpy']) @ turn
            return out[link]
        for link in list(self.points) + self.of:
            place(link)
        return out

    def touching(self, q):
        """{link in `of`: how many moving points are within reach of it} at q, the non-zero ones."""
        f = self.frames(q)
        out = {}
        for link, (lo, grid) in self.grids.items():
            into = np.linalg.inv(f[link])
            count = 0
            for mover, pts in self.points.items():
                idx = np.floor(_move(into @ f[mover], pts) / self.cell).astype(int) - lo
                inside = np.all((idx >= 0) & (idx < grid.shape), axis=1)
                if inside.any():
                    i = idx[inside]
                    count += int(grid[i[:, 0], i[:, 1], i[:, 2]].sum())
            if count:
                out[link] = count
        return out

    def hits(self, q):
        """How many moving points are within reach of a link in `of`, at q."""
        return sum(self.touching(q).values())

    def refuses(self, now, then):
        """Whether a move from pose `now` to pose `then` brings the part closer in."""
        after = self.hits(then)
        return after > 0 and after > self.hits(now)


def plain(link):
    """'upper_arm_link' -> 'upper arm': a link as a sentence says it."""
    return link.removesuffix('_link').replace('_', ' ')
