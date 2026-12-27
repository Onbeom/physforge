"""Solid shapes placed in the box domain and their conversion to solid cells.

A shape is a dict in the case file (``geometry.obstacles``). Every shape has
  name       free text
  mode       "solid" (default) or "hole" (removes solid made by earlier shapes)
  transform  optional {"translate": [..], "rotate": deg or [rx, ry, rz] deg, "scale": s or [sx, sy, sz]}
             applied after the shape's own placement (scale, then rotate about the origin, then translate)

Types (all lengths in metres)
  box       min, max                                  (axis-aligned before the transform)
  cylinder  center, radius, [axis "x"|"y"|"z", length]   2D: a circle
  sphere    center, radius                            2D: a circle
  naca      code "0012", chord, position (leading edge), angle (deg, nose up), [span [z0, z1]], [points]
  polygon   points [[x, y], ...] (one loop) or loops [[[x, y], ...], ...] (even-odd), [z [z0, z1]]
  file      path, [unit "mm"|"cm"|"m"|"in"|"ft"], [section_z (m) for a 3D file in a 2D domain], [z [z0, z1]]
            for 2D drawings in a 3D domain

A cell is solid when its centre lies inside. Shapes are applied in order.
"""
from __future__ import annotations

import math

import numpy as np

SHAPE_TYPES = ("box", "cylinder", "sphere", "naca", "polygon", "file")
UNITS = {"m": 1.0, "cm": 0.01, "mm": 0.001, "in": 0.0254, "ft": 0.3048, "um": 1e-6}


# ----------------------------------------------------------------------------- transforms
def rotation_matrix(rot, dim: int) -> np.ndarray:
    if dim == 2:
        a = math.radians(float(rot if not isinstance(rot, (list, tuple)) else (rot[-1] if rot else 0.0)))
        c, s = math.cos(a), math.sin(a)
        return np.array([[c, -s], [s, c]])
    if not isinstance(rot, (list, tuple)):
        rot = [0.0, 0.0, float(rot or 0.0)]
    rx, ry, rz = (math.radians(float(v)) for v in (list(rot) + [0, 0, 0])[:3])
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


class Transform:
    """x_world = R @ (S * x_local) + t."""

    def __init__(self, spec: dict | None, dim: int):
        spec = spec or {}
        self.dim = dim
        t = list(spec.get("translate", [0.0] * dim))
        self.t = np.array((t + [0.0] * dim)[:dim], dtype=float)
        s = spec.get("scale", 1.0)
        s = [s] * dim if not isinstance(s, (list, tuple)) else (list(s) + [1.0] * dim)[:dim]
        self.s = np.array(s, dtype=float)
        if np.any(self.s == 0):
            raise ValueError("배율(scale)은 0이 될 수 없습니다")
        self.R = rotation_matrix(spec.get("rotate", 0.0), dim)

    def forward(self, pts: np.ndarray) -> np.ndarray:
        return (pts * self.s) @ self.R.T + self.t

    def inverse(self, pts: np.ndarray) -> np.ndarray:
        return ((pts - self.t) @ self.R) / self.s


# ----------------------------------------------------------------------------- 2D helpers
def naca4(code: str, chord: float = 1.0, n: int = 160, closed_te: bool = True) -> np.ndarray:
    """NACA 4-digit section (cosine spacing), leading edge at (0, 0), chord along +x. Closed loop."""
    code = str(code).strip()
    if len(code) != 4 or not code.isdigit():
        raise ValueError(f"NACA 4자리 코드가 아닙니다: {code}")
    m = int(code[0]) / 100.0
    p = int(code[1]) / 10.0
    t = int(code[2:]) / 100.0
    beta = np.linspace(0.0, math.pi, n)
    x = 0.5 * (1 - np.cos(beta))
    a4 = -0.1036 if closed_te else -0.1015
    yt = 5 * t * (0.2969 * np.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 + a4 * x**4)
    if m > 0 and p > 0:
        yc = np.where(x < p, m / p**2 * (2 * p * x - x**2), m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * x - x**2))
        dyc = np.where(x < p, 2 * m / p**2 * (p - x), 2 * m / (1 - p) ** 2 * (p - x))
    else:
        yc = np.zeros_like(x)
        dyc = np.zeros_like(x)
    th = np.arctan(dyc)
    xu, yu = x - yt * np.sin(th), yc + yt * np.cos(th)
    xl, yl = x + yt * np.sin(th), yc - yt * np.cos(th)
    pts = np.concatenate([np.stack([xu[::-1], yu[::-1]], 1), np.stack([xl[1:], yl[1:]], 1)])
    return pts * chord


def points_in_loops(loops, xy: np.ndarray) -> np.ndarray:
    """Even-odd inside test of points against several closed loops."""
    from matplotlib.path import Path
    inside = np.zeros(len(xy), dtype=bool)
    for loop in loops:
        loop = np.asarray(loop, dtype=float)
        if len(loop) < 3:
            continue
        inside ^= Path(loop).contains_points(xy)
    return inside


# ----------------------------------------------------------------------------- triangle meshes
def mesh_inside_columns(tris: np.ndarray, xs: np.ndarray, cols: np.ndarray, axis: int = 0) -> np.ndarray:
    """Inside test of a closed triangle mesh for points on straight columns.

    tris: (T, 3, 3) world coordinates. Rays run along ``axis``; ``cols`` (C, 2) are the two other
    coordinates of each column (in increasing axis order) and ``xs`` (N,) the positions along the
    ray. Returns (C, N) booleans (parity of crossings beyond each point).
    """
    other = [a for a in range(3) if a != axis]
    C = len(cols)
    out = np.zeros((C, len(xs)), dtype=bool)
    if C == 0 or len(tris) == 0:
        return out
    # nudge rays off vertices and edges
    span = float(np.ptp(tris.reshape(-1, 3), axis=0).max() or 1.0)
    cols = cols + span * 1e-9 * np.array([0.6180339887, 0.4142135624])
    order1 = np.argsort(cols[:, 0], kind="stable")
    c1 = cols[order1, 0]
    P = tris[:, :, other]           # (T, 3, 2) projected
    X = tris[:, :, axis]            # (T, 3)
    lo = P.min(axis=1)
    hi = P.max(axis=1)
    hit_col, hit_x = [], []
    a0 = np.searchsorted(c1, lo[:, 0], "left")
    a1 = np.searchsorted(c1, hi[:, 0], "right")
    counts = a1 - a0
    keep = counts > 0
    tri_idx = np.repeat(np.nonzero(keep)[0], counts[keep])
    if len(tri_idx) == 0:
        return out
    starts = np.repeat(a0[keep], counts[keep])
    offs = np.arange(len(tri_idx)) - np.repeat(np.cumsum(counts[keep]) - counts[keep], counts[keep])
    col_idx = order1[starts + offs]
    # second coordinate filter
    q = cols[col_idx]
    ok = (q[:, 1] >= lo[tri_idx, 1]) & (q[:, 1] <= hi[tri_idx, 1])
    tri_idx, col_idx, q = tri_idx[ok], col_idx[ok], q[ok]
    for s in range(0, len(tri_idx), 2_000_000):
        ti, ci, qq = tri_idx[s:s + 2_000_000], col_idx[s:s + 2_000_000], q[s:s + 2_000_000]
        p0, p1, p2 = P[ti, 0], P[ti, 1], P[ti, 2]
        v0, v1, v2 = p1 - p0, p2 - p0, qq - p0
        den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]
        good = np.abs(den) > 1e-30
        den = np.where(good, den, 1.0)
        u = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den
        v = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
        inside = good & (u >= 0) & (v >= 0) & (u + v <= 1)
        xi = X[ti, 0] + u * (X[ti, 1] - X[ti, 0]) + v * (X[ti, 2] - X[ti, 0])
        hit_col.append(ci[inside])
        hit_x.append(xi[inside])
    if not hit_col:
        return out
    hc = np.concatenate(hit_col)
    hx = np.concatenate(hit_x)
    if len(hc) == 0:
        return out
    order = np.lexsort((hx, hc))
    hc, hx = hc[order], hx[order]
    bounds = np.searchsorted(hc, np.arange(C + 1))
    for c in np.nonzero(bounds[1:] > bounds[:-1])[0]:
        xh = hx[bounds[c]:bounds[c + 1]]
        beyond = len(xh) - np.searchsorted(xh, xs, side="right")
        out[c] = (beyond % 2) == 1
    return out


# ----------------------------------------------------------------------------- shapes
def _vec(v, dim, fill=0.0):
    v = list(v) if isinstance(v, (list, tuple)) else [v]
    return np.array((v + [fill] * dim)[:dim], dtype=float)


def shape_loops_2d(shape: dict):
    """Closed loops (local coordinates) of a 2D shape, or None if not a loop shape."""
    t = shape.get("type", "box")
    if t == "naca":
        pts = naca4(shape.get("code", "0012"), float(shape.get("chord", 1.0)), int(shape.get("points", 160)))
        return [pts]
    if t == "polygon":
        if "loops" in shape:
            return [np.asarray(lp, dtype=float)[:, :2] for lp in shape["loops"]]
        return [np.asarray(shape["points"], dtype=float)[:, :2]]
    return None


def naca_transform(shape: dict, dim: int) -> Transform:
    """Leading edge at ``position``; positive ``angle`` raises the nose (angle of attack)."""
    pos = _vec(shape.get("position", [0.0] * dim), dim)
    if dim == 3:
        pos[2] = 0.0  # the spanwise extent is given by ``span`` in world z
    ang = -float(shape.get("angle", 0.0))
    return Transform({"translate": pos.tolist(), "rotate": ang if dim == 2 else [0, 0, ang]}, dim)


def inside(shape: dict, pts: np.ndarray, dim: int, mesh_loader=None) -> np.ndarray:
    """Inside test for world points (N, dim) (analytic shapes only; files go through voxelize)."""
    tf = Transform(shape.get("transform"), dim)
    p = tf.inverse(pts)
    t = shape.get("type", "box")
    if t == "box":
        lo, hi = _vec(shape["min"], dim), _vec(shape["max"], dim)
        return np.all((p >= lo) & (p <= hi), axis=1)
    if t in ("cylinder", "sphere"):
        c = _vec(shape.get("center", [0.0] * dim), dim)
        r = float(shape["radius"])
        d = p - c
        if dim == 2 or t == "sphere":
            return (d ** 2).sum(axis=1) <= r * r
        ax = "xyz".index(shape.get("axis", "z"))
        other = [a for a in range(3) if a != ax]
        rad = (d[:, other] ** 2).sum(axis=1) <= r * r
        L = shape.get("length")
        if L is None:
            return rad
        return rad & (np.abs(d[:, ax]) <= 0.5 * float(L))
    if t in ("naca", "polygon"):
        loops = shape_loops_2d(shape)
        q = p
        if t == "naca":
            q = naca_transform(shape, dim).inverse(p)
        res = points_in_loops(loops, q[:, :2])
        if dim == 3:
            z = shape.get("span", shape.get("z"))
            if z is not None:
                res &= (q[:, 2] >= float(z[0])) & (q[:, 2] <= float(z[1]))
        return res
    raise ValueError(f"알 수 없는 형상 종류 '{t}'")


def voxelize(grid, shapes, base_dir=None, cache=None) -> np.ndarray:
    """Solid mask (grid.n) from the shape list, applied in order (solid adds, hole removes)."""
    mask = np.zeros(grid.n, dtype=bool)
    if not shapes:
        return mask
    dim = grid.dim
    centres = grid.cell_centres()
    pts = np.stack([c.ravel() for c in centres], axis=1)
    for sh in shapes:
        t = sh.get("type", "box")
        if t == "file":
            inside_mask = _file_inside(sh, grid, base_dir, cache)
        else:
            inside_mask = inside(sh, pts, dim).reshape(grid.n)
        if sh.get("mode", "solid") == "hole":
            mask &= ~inside_mask
        else:
            mask |= inside_mask
    return mask


def _file_inside(sh: dict, grid, base_dir, cache) -> np.ndarray:
    from .cadio import load_geometry
    geo = load_geometry(sh["path"], base_dir=base_dir, cache=cache)
    dim = grid.dim
    scale = UNITS.get(sh.get("unit", "mm"), 1.0)
    if geo["kind"] == "loops":           # 2D drawing (DXF, airfoil .dat)
        # like a polygon shape: the drawing lies in the local xy plane, extruded over local z (3D);
        # world cell centres are taken back to local coordinates through the full transform
        loops = [np.asarray(lp, float)[:, :2] * scale for lp in geo["loops"]]
        centres = grid.cell_centres()
        pts = np.stack([c.ravel() for c in centres], axis=1)
        q = Transform(sh.get("transform"), dim).inverse(pts)
        res = points_in_loops(loops, q[:, :2])
        if dim == 3:
            z = sh.get("z")
            if z is not None:
                res &= (q[:, 2] >= float(z[0])) & (q[:, 2] <= float(z[1]))
        return res.reshape(grid.n)
    tris = np.asarray(geo["triangles"], dtype=float) * scale
    tf3 = Transform(sh.get("transform"), 3)
    tris = tf3.forward(tris.reshape(-1, 3)).reshape(-1, 3, 3)
    xs = grid.xc[0]
    if dim == 3:
        Y, Z = np.meshgrid(grid.xc[1], grid.xc[2], indexing="ij")
        cols = np.stack([Y.ravel(), Z.ravel()], axis=1)
        ins = mesh_inside_columns(tris, xs, cols, axis=0)          # (ny*nz, nx)
        return ins.T.reshape(grid.n)
    zc = sh.get("section_z")
    if zc is None:
        zc = 0.5 * (tris[:, :, 2].min() + tris[:, :, 2].max())
    cols = np.stack([grid.xc[1], np.full(grid.n[1], float(zc))], axis=1)
    ins = mesh_inside_columns(tris, xs, cols, axis=0)              # (ny, nx)
    return ins.T


def _finite(v, n=None) -> bool:
    try:
        vals = [float(x) for x in (v if isinstance(v, (list, tuple)) else [v])]
    except (TypeError, ValueError):
        return False
    return all(math.isfinite(x) for x in vals) and (n is None or len(vals) >= n)


def validate_shape(sh, i: int, dim: int, origin, size) -> list:
    """[(level, message)] for one shape (Korean messages, level 'error' or 'warning')."""
    out = []
    E = lambda m: out.append(("error", f"형상 {i + 1}: {m}"))  # noqa: E731
    W = lambda m: out.append(("warning", f"형상 {i + 1}: {m}"))  # noqa: E731
    if not isinstance(sh, dict):
        E("형상 정의가 객체가 아닙니다.")
        return out
    t = sh.get("type", "box")
    if t not in SHAPE_TYPES:
        E(f"알 수 없는 종류 '{t}'")
        return out
    if sh.get("mode", "solid") not in ("solid", "hole"):
        E("mode 는 solid 또는 hole 이어야 합니다.")
    tf = sh.get("transform") or {}
    for k in ("translate", "rotate", "scale"):
        if k in tf and not _finite(tf[k]):
            E(f"변환({k}) 값이 숫자가 아닙니다.")
    if "scale" in tf and _finite(tf["scale"]) and any(
            float(x) == 0 for x in (tf["scale"] if isinstance(tf["scale"], (list, tuple)) else [tf["scale"]])):
        E("배율은 0이 될 수 없습니다.")
    try:
        if t == "box":
            lo, hi = sh["min"], sh["max"]
            if not (_finite(lo, dim) and _finite(hi, dim)):
                E("min/max 는 유한한 숫자여야 합니다.")
            elif any(float(h) <= float(l) for l, h in zip(lo[:dim], hi[:dim])):
                E("최소 좌표가 최대 좌표보다 작아야 합니다.")
        elif t in ("cylinder", "sphere"):
            if not _finite(sh.get("center", [0] * dim), dim):
                E("중심 좌표가 숫자가 아닙니다.")
            if not _finite(sh.get("radius")) or float(sh["radius"]) <= 0:
                E("반지름은 0보다 커야 합니다.")
            if t == "cylinder" and sh.get("length") is not None and (
                    not _finite(sh["length"]) or float(sh["length"]) <= 0):
                E("길이는 0보다 커야 합니다.")
            if t == "cylinder" and sh.get("axis", "z") not in ("x", "y", "z"):
                E("축은 x, y, z 중 하나여야 합니다.")
        elif t == "naca":
            naca4(sh.get("code", "0012"))
            if not _finite(sh.get("chord", 1.0)) or float(sh.get("chord", 1.0)) <= 0:
                E("시위 길이는 0보다 커야 합니다.")
            if not _finite(sh.get("angle", 0.0)):
                E("받음각이 숫자가 아닙니다.")
        elif t == "polygon":
            loops = shape_loops_2d(sh)
            if not loops or any(len(lp) < 3 or not np.isfinite(lp).all() for lp in loops):
                E("다각형에는 유한한 좌표 3개 이상이 필요합니다.")
        elif t == "file":
            if not sh.get("path"):
                E("파일 경로가 없습니다.")
            elif sh.get("unit", "mm") not in UNITS:
                E(f"단위는 {', '.join(UNITS)} 중 하나여야 합니다.")
            else:
                from .cadio import GeometryImportError, load_geometry
                try:
                    geo = load_geometry(sh["path"])
                    for msg in geo.get("warnings", []):
                        W(msg)
                except GeometryImportError as e:
                    E(str(e))
    except (KeyError, TypeError, ValueError) as e:
        E(f"값을 확인하세요 ({e}).")
    if not out:
        try:
            lo, hi = bounds(sh, dim)
            o = np.asarray(origin, float)[:dim]
            s = np.asarray(size, float)[:dim]
            if np.any(hi < o - 1e-12) or np.any(lo > o + s + 1e-12):
                W("영역 밖에 있어 아무 셀도 막지 않습니다.")
            elif np.any(lo < o - 1e-12) or np.any(hi > o + s + 1e-12):
                W("영역 밖으로 나갑니다. 안쪽 부분만 쓰입니다.")
        except Exception:
            pass
    return out


def outline_2d(shape: dict, base_dir=None, cache=None):
    """World-coordinate closed loops for drawing a shape in 2D (None if not available)."""
    dim = 2
    t = shape.get("type", "box")
    tf = Transform(shape.get("transform"), dim)
    if t == "box":
        lo, hi = _vec(shape["min"], 2), _vec(shape["max"], 2)
        loop = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
        return [tf.forward(loop)]
    if t in ("cylinder", "sphere"):
        c = _vec(shape.get("center", [0, 0]), 2)
        r = float(shape["radius"])
        a = np.linspace(0, 2 * np.pi, 97)
        return [tf.forward(np.stack([c[0] + r * np.cos(a), c[1] + r * np.sin(a)], 1))]
    if t in ("naca", "polygon"):
        loops = shape_loops_2d(shape)
        if t == "naca":
            loops = [naca_transform(shape, 2).forward(lp) for lp in loops]
        return [tf.forward(lp) for lp in loops]
    if t == "file":
        try:
            from .cadio import load_geometry
            geo = load_geometry(shape["path"], base_dir=base_dir, cache=cache)
        except Exception:
            return None
        if geo["kind"] == "loops":
            s = UNITS.get(shape.get("unit", "mm"), 1.0)
            return [tf.forward(np.asarray(lp, float)[:, :2] * s) for lp in geo["loops"]]
    return None


def bounds(shape: dict, dim: int, base_dir=None, cache=None):
    """Axis-aligned world bounding box (lo, hi) of a shape."""
    t = shape.get("type", "box")
    if t == "file":
        from .cadio import load_geometry
        geo = load_geometry(shape["path"], base_dir=base_dir, cache=cache)
        s = UNITS.get(shape.get("unit", "mm"), 1.0)
        if geo["kind"] == "loops":
            pts = np.concatenate([np.asarray(lp, float)[:, :2] for lp in geo["loops"]]) * s
            if dim == 3:
                z = shape.get("z") or [0.0, 0.0]
                pts = np.concatenate([np.column_stack([pts, np.full(len(pts), float(z[0]))]),
                                      np.column_stack([pts, np.full(len(pts), float(z[1]))])])
            pts = Transform(shape.get("transform"), dim).forward(pts)
        else:
            pts = np.asarray(geo["triangles"], float).reshape(-1, 3) * s
            pts = Transform(shape.get("transform"), 3).forward(pts)[:, :dim]
        return pts.min(axis=0), pts.max(axis=0)
    if dim == 2:
        loops = outline_2d(shape)
        pts = np.concatenate(loops)
        return pts.min(axis=0), pts.max(axis=0)
    tf = Transform(shape.get("transform"), 3)
    if t == "box":
        lo, hi = _vec(shape["min"], 3), _vec(shape["max"], 3)
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    elif t in ("cylinder", "sphere"):
        c = _vec(shape.get("center", [0, 0, 0]), 3)
        r = float(shape["radius"])
        h = np.full(3, r)
        if t == "cylinder" and shape.get("length") is not None:
            h["xyz".index(shape.get("axis", "z"))] = 0.5 * float(shape["length"])
        corners = np.array([[c[0] + sx * h[0], c[1] + sy * h[1], c[2] + sz * h[2]]
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    else:
        loops = shape_loops_2d(shape)
        pts = np.concatenate(loops)
        if t == "naca":
            pts = naca_transform(shape, 2).forward(pts)
        z = shape.get("span", shape.get("z", [0.0, 0.0]))
        corners = np.concatenate([np.column_stack([pts, np.full(len(pts), float(z[0]))]),
                                  np.column_stack([pts, np.full(len(pts), float(z[1]))])])
    w = tf.forward(corners)
    return w.min(axis=0), w.max(axis=0)
