"""Meshes of solids: boxes directly, CAD files and combinations of simple solids with Netgen.

Netgen (LGPL) brings its own OpenCASCADE, which must not meet the one of the CAD reader in one process,
and it can crash on a broken shape. So it always runs in a process of its own.
"""
from __future__ import annotations

import json
import multiprocessing
import tempfile
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from importlib.util import find_spec
from pathlib import Path

import numpy as np

from ...core.case import CaseError
from ...geometry import cadio
from . import elements

UNITS = {"mm": 1e-3, "cm": 1e-2, "m": 1.0, "in": 0.0254, "ft": 0.3048}
BOX_FACES = {"xmin": 1, "xmax": 2, "ymin": 3, "ymax": 4, "zmin": 5, "zmax": 6}
SURFACES = (".stl", ".obj", ".ply", ".off", ".3mf", ".gltf", ".glb")       # files of triangles
ORDER = {frozenset(e): k for k, e in enumerate(map(tuple, elements.EDGES))}


def netgen_available() -> bool:
    return find_spec("netgen") is not None


def _shape(solids):
    from netgen import occ
    body = None
    for i, s in enumerate(solids):
        kind = s.get("type")
        if kind == "box":
            one = occ.Box(occ.Pnt(*s["min"]), occ.Pnt(*s["max"]))
        elif kind == "cylinder":
            a, b = np.asarray(s["start"], float), np.asarray(s["end"], float)
            one = occ.Cylinder(occ.Pnt(*a), occ.Dir(*(b - a)), r=float(s["radius"]), h=float(np.linalg.norm(b - a)))
        elif kind == "sphere":
            one = occ.Sphere(occ.Pnt(*s["center"]), float(s["radius"]))
        else:
            raise ValueError(f"geometry.solids[{i}].type: box, cylinder, sphere 중 하나여야 합니다 ({kind})")
        if s.get("op", "add") == "cut":
            if body is None:
                raise ValueError("geometry.solids: 첫 번째는 더하는(add) 입체여야 합니다")
            body = body - one
        else:
            body = one if body is None else body + one
    return body


def _netgen(geometry: dict, mesh: dict) -> dict:
    """Runs in the other process. Everything in metres on return."""
    from netgen import occ
    from netgen.meshing import MeshingParameters
    scale = 1.0
    if geometry["type"] == "file":
        path = Path(geometry["path"])
        scale = UNITS[geometry.get("unit", "mm")]
        if path.suffix.lower() == ".stl":
            from netgen.stl import STLGeometry
            geo, solid = STLGeometry(str(path)), None
        else:
            geo = occ.OCCGeometry(str(path))
            solid = geo.shape
            if len(solid.solids) == 0:
                raise ValueError("파일에 속이 찬 입체가 없습니다 (면만 있음)")
            if len(solid.solids) > 1:                       # parts that touch share their faces
                geo = occ.OCCGeometry(occ.Glue(list(solid.solids)))
                solid = geo.shape
    else:
        unit = 1e3                                          # OpenCASCADE's tolerances are made for millimetres
        scale = 1e-3
        solids = [{k: ((np.asarray(v, float) * unit).tolist() if k in ("min", "max", "start", "end", "center") else v * unit if k == "radius" else v)
                   for k, v in s.items()} for s in geometry["solids"]]
        solid = _shape(solids)
        geo = occ.OCCGeometry(solid)
    size = mesh.get("size")
    if size:
        size = float(size) / scale
    else:                                                   # about one (quadratic) element through a wall
        box = solid.bounding_box
        size = max(2 * solid.mass / sum(f.mass for f in solid.faces), np.linalg.norm(np.array([box[1][i] - box[0][i] for i in range(3)])) / 60)
    options = MeshingParameters(maxh=size, grading=float(mesh.get("grading", 0.3)), curvaturesafety=float(mesh.get("curvature", 2.0)),
                                segmentsperedge=1.0, parallel_meshing=False)
    for r in mesh.get("refine") or []:
        lo, hi = (np.asarray(p, float) / scale for p in r["box"])
        h = float(r["size"]) / scale
        steps = [np.linspace(a, b, max(2, int(np.ceil((b - a) / (2 * h))) + 1)) for a, b in zip(lo, hi)]
        if np.prod([len(s) for s in steps]) > 200000:
            raise ValueError("mesh.refine: 상자에 비해 크기가 너무 작습니다")
        for p in np.stack(np.meshgrid(*steps), -1).reshape(-1, 3):
            options.RestrictH(*(float(c) for c in p), h)
    m = geo.GenerateMesh(options)
    m.SecondOrder()
    e3, e2 = m.Elements3D().NumPy(), m.Elements2D().NumPy()
    if len(e3) == 0:
        raise ValueError("부피 격자를 만들지 못했습니다: 겉면이 닫혀 있는지 확인하세요")
    return {"x": np.asarray(m.Coordinates(), float) * scale, "tets": e3["nodes"][:, :10].astype(np.int64) - 1, "part": e3["index"].astype(int),
            "tri": e2["nodes"][:, :3].astype(np.int64) - 1, "face": e2["index"].astype(int)}


def _clean(d: dict):
    """Netgen's numbering -> ours: positive elements, our edge order, unused nodes gone, outward triangles."""
    x, t = d["x"], d["tets"]
    corners = t[:, :4]
    v = np.einsum("ea,ea->e", np.cross(x[corners[:, 1]] - x[corners[:, 0]], x[corners[:, 2]] - x[corners[:, 0]]), x[corners[:, 3]] - x[corners[:, 0]])
    # Netgen's place of each edge's middle node, found by position
    ends = x[corners[:, elements.EDGES]].mean(2)
    near = np.argmin(np.linalg.norm(x[t[:, 4:]][:, None] - ends[:, :, None], axis=3), axis=2)
    middle = [int(np.bincount(near[:, k], minlength=6).argmax()) for k in range(6)]
    if sorted(middle) != list(range(6)):
        raise ValueError("격자의 번호 순서를 알 수 없습니다")
    t = np.hstack([corners, t[:, 4:][:, middle]])
    flip = v < 0
    order = [0, 2, 1, 3]
    edges = [ORDER[frozenset((order[a], order[b]))] for a, b in elements.EDGES]
    t[flip] = np.hstack([t[flip][:, order], t[flip][:, 4:][:, edges]])
    # curved edges may fold an element that is thin: those get straight edges
    for _ in range(5):
        L = np.vstack([np.eye(4), elements.TET4[0], elements.TET14[0]])
        bad = np.any(elements.jacobian(x[t], L)[1] <= 0, axis=1)
        if not bad.any():
            break
        x[t[bad][:, 4:]] = x[t[bad][:, elements.EDGES]].mean(2)
    # surface: triangles of the tetrahedra that Netgen lists as surface, with our middle nodes
    n = len(x)
    f = t[:, elements.FACES]                                # (e, 4, 3)
    key = np.sort(f.reshape(-1, 3), axis=1)
    if n > 2e6:
        raise ValueError("격자가 너무 큽니다 (점 200만 개 이상)")
    key = (key[:, 0] * n + key[:, 1]) * n + key[:, 2]
    s = np.sort(d["tri"], axis=1)
    want = (s[:, 0] * n + s[:, 1]) * n + s[:, 2]
    unique, first, count = np.unique(key, return_index=True, return_counts=True)
    outside = {int(k): int(i) for k, i, c in zip(unique, first, count) if c == 1}
    rows = [(outside[int(k)], int(face)) for k, face in zip(want, d["face"]) if int(k) in outside]
    if len(rows) != len(outside):
        raise ValueError("격자의 겉면이 부피와 맞지 않습니다")
    where, face = np.array(rows).T
    e, side = where // 4, where % 4
    corner = f.reshape(-1, 3)[where]
    mids = np.array([[4 + ORDER[frozenset((int(l[a]), int(l[b])))] for a, b in elements.TRI_EDGES] for l in elements.FACES])[side]
    tri = np.hstack([corner, np.take_along_axis(t[e], mids, 1)])
    used, new = np.unique(t, return_inverse=True)
    back = np.full(n, -1)
    back[used] = np.arange(len(used))
    return x[used], new.reshape(t.shape), d["part"], back[tri], face


def _closed(path: Path) -> np.ndarray:
    """The triangles of a surface file, points that coincide made equal. Netgen never ends on an open surface."""
    tris = cadio._read(path, path.suffix.lower())["triangles"]
    if len(tris) == 0:
        raise CaseError(f"파일에 삼각형이 없습니다: {path.name}")
    step = 1e-6 * np.ptp(tris.reshape(-1, 3), axis=0).max()
    points, i = np.unique(np.round(tris.reshape(-1, 3) / step).astype(np.int64), axis=0, return_inverse=True)
    i = i.reshape(-1, 3)
    i = i[(i[:, 0] != i[:, 1]) & (i[:, 1] != i[:, 2]) & (i[:, 2] != i[:, 0])]
    edges = np.concatenate([i[:, [0, 1]], i[:, [1, 2]], i[:, [2, 0]]])
    there, back = (np.sort(edges[:, a] * len(points) + edges[:, 1 - a]) for a in (0, 1))
    if len(there) != len(back) or np.any(there != back):
        loose = len(np.setxor1d(there, back))
        raise CaseError(f"겉면이 닫혀 있지 않습니다 ({path.name}: 짝이 없거나 방향이 어긋난 모서리 {loose}개). 속이 찬 모양이어야 구조 계산을 할 수 있습니다")
    return points[i] * step


def _write_stl(path: Path, tris):
    a = np.zeros(len(tris), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    a["v"], a["n"] = tris, n / np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]       # Netgen reads the normals
    path.write_bytes(b"\0" * 80 + np.uint32(len(tris)).tobytes() + a.tobytes())


def _run_netgen(geometry, mesh, should_stop) -> dict:
    if not netgen_available():
        raise CaseError("CAD 모양의 구조 계산에는 격자 생성기 Netgen 이 필요합니다: pip install netgen-mesher")
    with tempfile.TemporaryDirectory(prefix="physforge_mesh_") as folder:
        if geometry["type"] == "file" and Path(geometry["path"]).suffix.lower() in SURFACES:
            tris = _closed(Path(geometry["path"]))
            geometry = {**geometry, "path": str(Path(folder) / "surface.stl")}
            _write_stl(Path(geometry["path"]), tris)
            if not mesh.get("size"):                        # as for solids: about one (quadratic) element through a wall
                volume = abs(np.einsum("ij,ij->", tris[:, 0], np.cross(tris[:, 1], tris[:, 2]))) / 6
                area = np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1).sum() / 2
                span = np.linalg.norm(np.ptp(tris.reshape(-1, 3), axis=0))
                mesh = {**mesh, "size": max(2 * volume / area, span / 60) * UNITS[geometry.get("unit", "mm")]}
        pool = ProcessPoolExecutor(1, multiprocessing.get_context("spawn"))
        try:
            job = pool.submit(_netgen, geometry, mesh)
            while True:
                try:
                    return job.result(timeout=0.2)
                except TimeoutError:
                    if job.done():
                        raise
                    if should_stop and should_stop():
                        raise Stopped() from None
        finally:
            for p in list((pool._processes or {}).values()):
                p.terminate()
            pool.shutdown(wait=True, cancel_futures=True)


class Stopped(Exception):
    """The user stopped the mesher."""


_KEPT: dict = {}


def _mesh(spec: str, should_stop):
    d = json.loads(spec)
    geometry, mesh = d["geometry"], d["mesh"]
    try:
        if geometry["type"] == "box":
            size = np.asarray(geometry["size"], float)
            cells = mesh.get("cells") or np.maximum(np.ceil(size / float(mesh.get("size") or size.min()) - 1e-9), 1).astype(int).tolist()
            x, tets, tri, part, face = elements.box(geometry.get("origin", [0, 0, 0]), size, cells)
        else:
            x, tets, part, tri, face = _clean(_run_netgen(geometry, mesh, should_stop))
        return elements.Assembly(x, tets, part, tri, face)
    except BrokenProcessPool as e:
        raise CaseError("격자 생성기가 이 모양에서 멈췄습니다: 겉면이 겹치거나 뚫려 있는지 확인하고 mesh.size 를 바꿔 보세요") from e
    except (CaseError, Stopped):
        raise
    except Exception as e:                                  # Netgen reports in its own exception types
        raise CaseError(f"격자를 만들지 못했습니다: {e}") from e


def mesh_of(case: dict, should_stop=None) -> elements.Assembly:
    """The mesh of a case. The last few are kept: identification changes values, not shapes."""
    geometry = dict(case.get("geometry") or {})
    spec = {"geometry": geometry, "mesh": case.get("mesh") or {}}
    if geometry.get("type") == "file":
        p = Path(geometry.get("path", ""))
        if not p.is_file():
            raise CaseError(f"형상 파일이 없습니다: {p}")
        spec["stamp"] = [p.stat().st_mtime_ns, p.stat().st_size]
    key = json.dumps(spec, sort_keys=True)
    if key not in _KEPT:
        made = _mesh(key, should_stop)
        while len(_KEPT) > 1:
            _KEPT.pop(next(iter(_KEPT)), None)
        _KEPT[key] = made
    return _KEPT[key]
