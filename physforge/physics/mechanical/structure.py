"""Linear elastic bodies: static loads, natural frequencies, vibration, and stiffness between attachments."""
from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import scipy.sparse as sp
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from ...core.case import CaseError
from . import elements, linear
from .mesher import BOX_FACES, mesh_of

AXES = "xyz"
STRESS = ("xx", "yy", "zz", "xy", "yz", "zx")


def numbers(value, n, what) -> np.ndarray:
    try:
        v = np.asarray(value, float)
    except (TypeError, ValueError):
        v = np.empty(0)
    if v.shape != (n,) or not np.all(np.isfinite(v)):
        raise CaseError(f"{what}: 숫자 {n}개여야 합니다 ({value!r})")
    return v


def lame(m: dict, what="material"):
    """Lame's constants (lambda, mu) and the density."""
    values = []
    for k, name in (("young", "탄성계수"), ("poisson", "푸아송비"), ("density", "밀도")):
        v = m.get(k)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v):
            raise CaseError(f"{what}.{k}: {name}를 숫자로 적어 주세요 ({v!r})")
        values.append(float(v))
    E, nu, rho = values
    if not E > 0 or not rho > 0:
        raise CaseError(f"{what}: 탄성계수와 밀도는 0보다 커야 합니다")
    if not -1 < nu < 0.4999:
        raise CaseError(f"{what}.poisson: -1 과 0.4999 사이여야 합니다 ({nu})")
    return E * nu / (1 + nu) / (1 - 2 * nu), E / 2 / (1 + nu), rho


def cross(r) -> np.ndarray:
    return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])


def select(body: elements.Assembly, on, what) -> np.ndarray:
    """Triangle numbers of a place on the surface: a face number or box face name, a list of them, or a dict with
    any of faces, plane + at, cylinder + center + radius, box (all given conditions together)."""
    if on is None:
        raise CaseError(f"{what}.on: 어느 면인지 적어 주세요")
    if not isinstance(on, dict):
        on = {"faces": on if isinstance(on, list) else [on]}
    x = body.x[body.tri]                                    # (t, 6, 3)
    ok, tol = np.ones(len(x), bool), float(on.get("tolerance", 1e-6 * np.ptp(body.x, axis=0).max()))
    if "faces" in on:
        ids = []
        for f in on["faces"] if isinstance(on["faces"], list) else [on["faces"]]:
            i = BOX_FACES.get(f, f)
            if i not in body.tri_face:
                raise CaseError(f"{what}.on: 없는 면입니다: {f!r} (1 ~ {int(body.tri_face.max())}, 상자는 xmin ~ zmax)")
            ids.append(i)
        ok &= np.isin(body.tri_face, ids)
    if "plane" in on:
        a = AXES.index(on["plane"]) if on["plane"] in tuple(AXES) else None
        if a is None:
            raise CaseError(f"{what}.on.plane: x, y, z 중 하나여야 합니다")
        at = {"min": body.x[:, a].min(), "max": body.x[:, a].max()}.get(on.get("at"), on.get("at"))
        ok &= np.all(np.abs(x[..., a] - float(at)) <= tol, axis=1)
    if "cylinder" in on:
        a = AXES.index(on["cylinder"])
        side = [b for b in range(3) if b != a]
        c, r = numbers(on["center"], 2, f"{what}.on.center"), float(on["radius"])
        ok &= np.all(np.abs(np.linalg.norm(x[..., side] - c, axis=2) - r) <= float(on.get("tolerance", 0.02 * r)), axis=1)
    if "box" in on:
        lo, hi = (numbers(p, 3, f"{what}.on.box") for p in on["box"])
        ok &= np.all((x >= lo - tol) & (x <= hi + tol), axis=(1, 2))
    if not ok.any():
        raise CaseError(f"{what}.on: 이 조건에 맞는 면이 없습니다 ({on})")
    return np.flatnonzero(ok)


@dataclass
class Result:
    body: elements.Assembly
    mass: dict
    faces: list
    u: np.ndarray | None = None
    stress: np.ndarray | None = None        # at nodes (n, 6)
    von_mises: np.ndarray | None = None
    strain: np.ndarray | None = None
    reactions: dict = field(default_factory=dict)
    loads: dict = field(default_factory=dict)
    stress_error: float = 0.0
    frequencies: np.ndarray | None = None
    shapes: np.ndarray | None = None        # (n, 3, modes), mass-normalised
    participation: np.ndarray | None = None
    rigid_modes: int = 0
    interfaces: dict = field(default_factory=dict)
    response: dict = field(default_factory=dict)
    messages: list = field(default_factory=list)
    converged: bool = True
    diverged: bool = False
    stopped: bool = False
    message: str = ""
    iterations: int = 1
    residual_names: tuple = ()
    history: list = field(default_factory=list)


class Structure:
    """The equations of one case. Everything that depends on the shape alone is kept in the (cached) mesh."""

    def __init__(self, case: dict, should_stop=None):
        self.case = case
        body = self.body = mesh_of(case, should_stop)
        n = self.n = body.n
        base = case.get("material") or {}
        self.lame = {}
        for p in body.parts:
            m = {**base, **((case.get("parts") or {}).get(str(p)) or {})}
            self.lame[p] = lame(m, "material" if m == base else f"parts.{p}")
        for p in case.get("parts") or {}:
            if p not in {str(q) for q in body.parts}:
                raise CaseError(f"parts.{p}: 없는 부품 번호입니다 (있는 번호: {', '.join(map(str, body.parts))})")
        self.K = body.stiffness({p: v[:2] for p, v in self.lame.items()})
        self.M = body.mass({p: v[2] for p, v in self.lame.items()})
        self.fixed, self.given = np.zeros(3 * n, bool), np.zeros(3 * n)
        self.holds: dict = {}                               # support -> its unknowns
        self.springs: dict = {}                             # support -> its stiffness matrix (3 n)
        supports = dict(case.get("supports") or {})
        self.interfaces = {}
        for name, s in (case.get("interfaces") or {}).items():
            tris = select(body, s.get("on"), f"interfaces.{name}")
            self.interfaces[name] = (tris, numbers(s["at"], 3, f"interfaces.{name}.at") if s.get("at") is not None else self.centre(tris))
        if not supports and self.interfaces:                # held at its first attachment
            first = next(iter(self.interfaces))
            supports = {first: {"on": case["interfaces"][first]["on"], "type": "fixed"}}
        for name, s in supports.items():
            self._support(name, s)
        self.masses = []                                    # (6-column motion operator, 6 x 6 mass matrix)
        for name, s in (case.get("masses") or {}).items():
            what = f"masses.{name}"
            tris = select(body, s.get("on"), what)
            at = numbers(s["at"], 3, f"{what}.at") if s.get("at") is not None else self.centre(tris)
            m = s.get("mass")
            if isinstance(m, bool) or not isinstance(m, (int, float)) or not np.isfinite(m) or m < 0:
                raise CaseError(f"{what}.mass: 0 이상의 숫자여야 합니다 ({m!r})")
            I = numbers(s.get("inertia", [0, 0, 0]), 3, f"{what}.inertia")
            self.masses.append((self.spread(tris, at), np.diag([m] * 3 + list(I)), float(m), at))
        self._solver = self._free = None

    # --- places --------------------------------------------------------------------------------------------
    def centre(self, tris) -> np.ndarray:
        w = self.body.tri_weight[tris]
        return np.einsum("eq,eqa->a", w, self.body.tri_point[tris]) / w.sum()

    def spread(self, tris, at) -> np.ndarray:
        """(3 n, 6): nodal forces of a unit force or moment that acts at the point `at` and is handed to a face
        without stiffening it. Its transpose gives the mean motion of the face as seen at that point."""
        b = self.body
        w, r = b.tri_weight[tris], b.tri_point[tris] - self.centre(tris)
        area = w.sum()
        J = np.einsum("eq,eqa,eqa->", w, r, r) * np.eye(3) - np.einsum("eq,eqa,eqb->ab", w, r, r)
        out = np.zeros((3 * self.n, 6))
        for k in range(3):
            out[:, k] = b.surface_load(tris, np.broadcast_to(np.eye(3)[k] / area, r.shape)).ravel()
            turn = np.linalg.lstsq(J, np.eye(3)[k], rcond=1e-12)[0]
            out[:, 3 + k] = b.surface_load(tris, np.cross(turn, r)).ravel()
        out[:, :3] += out[:, 3:] @ cross(at - self.centre(tris))
        return out

    def _support(self, name, s):
        what = f"supports.{name}"
        tris = select(self.body, s.get("on"), what)
        kind = s.get("type", "fixed")
        if kind == "spring":
            k = numbers(s.get("stiffness"), 3, f"{what}.stiffness")
            if np.any(k < 0):
                raise CaseError(f"{what}.stiffness: 0 이상이어야 합니다")
            self.springs[name] = sp.kron(self.body.surface_mass(tris) / self.body.tri_weight[tris].sum(), sp.diags(k), format="csr")
            self.K = (self.K + self.springs[name]).tocsr()
            return
        if kind not in ("fixed", "displacement"):
            raise CaseError(f"{what}.type: fixed, displacement, spring 중 하나여야 합니다 ({kind})")
        move = {a: 0.0 for a in s.get("axes", "xyz")} if kind == "fixed" else dict(s.get("value") or {})
        if not move or any(a not in AXES for a in move):
            raise CaseError(f"{what}: 방향은 x, y, z 로 적어 주세요")
        nodes = np.unique(self.body.tri[tris])
        mine = []
        for a, v in move.items():
            dof = 3 * nodes + AXES.index(a)
            if np.any(self.fixed[dof] & (self.given[dof] != float(v))):
                raise CaseError(f"{what}: 다른 받침과 겹치는 곳에서 변위가 서로 다릅니다")
            mine.append(dof[~self.fixed[dof]])
            self.fixed[dof], self.given[dof] = True, float(v)
        self.holds[name] = np.concatenate(mine)

    # --- mass ---------------------------------------------------------------------------------------------
    def times_mass(self, V) -> np.ndarray:
        out = (self.M @ V.reshape(self.n, -1)).reshape(V.shape)
        for D, M6, _, _ in self.masses:
            out = out + D @ (M6 @ (D.T @ V))
        return out

    def mass_properties(self) -> dict:
        b = self.body
        rho = np.array([self.lame[p][2] for p in b.parts])[np.searchsorted(b.parts, b.part)]
        m = float(rho @ b.volume)
        first, second = np.einsum("e,e,ea->a", rho, b.volume, b.centroid), np.einsum("e,eab->ab", rho, b.second)
        for _, M6, k, at in self.masses:
            m, first, second = m + k, first + k * at, second + k * np.outer(at, at)
        c = first / m
        S = second - m * np.outer(c, c)
        I = np.trace(S) * np.eye(3) - S + sum((M6[3:, 3:] for _, M6, _, _ in self.masses), np.zeros((3, 3)))
        return {"mass": m, "volume": float(b.volume.sum()), "center": c.tolist(), "inertia": I.tolist()}

    # --- solving --------------------------------------------------------------------------------------------
    def free_motions(self) -> np.ndarray:
        """(3 n, k): the rigid motions that no support resists, of every separate piece."""
        if self._free is not None:
            return self._free
        t = self.body.tets
        links = sp.coo_matrix((np.ones(9 * len(t)), (np.repeat(t[:, 0], 9), t[:, 1:].ravel())), shape=(self.n, self.n))
        self.pieces, piece = connected_components(links, directed=False)
        out = []
        for k in range(self.pieces):
            mine = piece == k
            x = self.body.x[mine]
            R = np.zeros((3 * self.n, 6))
            R[np.repeat(mine, 3)] = linear.rigid((x - x.mean(0)) / np.ptp(x, axis=0).max())
            G = R[self.fixed].T @ R[self.fixed] / max(int(np.sum(self.fixed & np.repeat(mine, 3))), 1)
            for S in self.springs.values():
                own = R.T @ (S @ R)
                top = np.trace(own)
                G = G + (own / top if top > 0 else 0)
            w, V = np.linalg.eigh(G)
            loose = R @ V[:, w < 1e-9]
            loose[self.fixed] = 0
            out.append(loose)
        self._free = np.hstack(out)
        return self._free

    def solver(self):
        if self._solver is None:
            self._solver = linear.Solver(self.K, self.body.x, self.fixed)
        return self._solver

    def loads(self):
        """(nodal forces that can vibrate, nodal forces of gravity, {load: total force})."""
        f, weight, totals = np.zeros(3 * self.n), np.zeros(3 * self.n), {}
        self.notes = []
        for name, s in (self.case.get("loads") or {}).items():
            what, kind = f"loads.{name}", s.get("type")
            if kind == "gravity":
                g = numbers(s.get("vector", [0, 0, -9.81]), 3, f"{what}.vector")
                one = self.times_mass(np.tile(g, self.n))
                weight += one
            else:
                one = self._load(what, kind, s)
                f += one
            totals[name] = one.reshape(-1, 3).sum(0).tolist()
        return f, weight, totals

    def _load(self, what, kind, s):
        body = self.body
        if kind == "flow":
            return self._flow(what, s)
        tris = select(body, s.get("on"), what)
        if kind == "pressure":
            p = float(numbers([s.get("pressure")], 1, f"{what}.pressure")[0])
            return body.surface_load(tris, -p * body.tri_normal[tris]).ravel()
        if kind in ("force", "moment"):
            v = numbers(s.get("vector"), 3, f"{what}.vector")
            at = numbers(s["at"], 3, f"{what}.at") if s.get("at") is not None else self.centre(tris)
            return self.spread(tris, at) @ (np.append(v, [0, 0, 0]) if kind == "force" else np.append([0, 0, 0], v))
        raise CaseError(f"{what}.type: force, moment, pressure, gravity, flow 중 하나여야 합니다 ({kind})")

    def _flow(self, what, s):
        """Pressure and wall shear of a flow result. The force of every wall cell of the flow is handed to the part
        of this surface nearest to it, so the total is that of the flow whatever the two meshes are."""
        body, path = self.body, Path(str(s.get("file", "")))
        if not path.is_file():
            raise CaseError(f"{what}.file: 유체 결과의 벽 파일(.walls.csv 또는 .obstacles.csv)이 없습니다: {path}")
        with path.open(encoding="utf-8") as fh:
            rows = list(csv.DictReader(line for line in fh if not line.startswith("#")))
        need = ("x", "y", "z", "area", "nx", "ny", "nz", "pressure")
        if not rows or any(k not in rows[0] for k in need):
            raise CaseError(f"{what}.file: 3D 결과의 벽 파일이어야 합니다 (열 {', '.join(need)})")
        if s.get("sides"):
            rows = [r for r in rows if r.get("side") in s["sides"]]
        c = {k: np.array([float(r[k]) for r in rows]) for k in (*need, *(f"tau_{a}" for a in AXES)) if k in rows[0]}
        if not len(rows):
            raise CaseError(f"{what}.sides: 그런 벽이 없습니다: {s['sides']}")
        at = np.column_stack([c[a] for a in AXES]) + numbers(s.get("offset", [0, 0, 0]), 3, f"{what}.offset")
        out = np.column_stack([c["n" + a] for a in AXES])   # from the fluid into the solid
        tau = np.column_stack([c.get(f"tau_{a}", np.zeros(len(at))) for a in AXES])
        force = ((c["pressure"] + float(s.get("reference_pressure", 0.0)))[:, None] * out + tau) * c["area"][:, None]
        tris = select(body, s["on"], what) if s.get("on") is not None else np.arange(len(body.tri))
        p, normal, w = (a[tris].reshape(-1, *a.shape[2:]) for a in (body.tri_point, body.tri_normal, body.tri_weight))
        size = np.sqrt(c["area"])
        turn = 1.5 * np.median(size)                        # facing another way counts like a distance of this size
        cells, points = np.hstack([at, turn * out]), np.hstack([p, -turn * normal])
        gap, k = cKDTree(cells).query(points)
        k = np.where(gap <= 2 * size[k], k, len(cells))     # the rest of the surface is not wetted by this flow
        share = np.append(np.bincount(k, w, len(cells) + 1)[:-1], 0.0)
        traction = np.where(share[k, None] > 0, np.vstack([force, np.zeros(3)])[k] / np.where(share[k, None] > 0, share[k, None], 1), 0)
        lost = np.flatnonzero(share[:-1] == 0)
        gap, j = cKDTree(points).query(cells)
        if len(lost):                                       # finer than this surface: to the nearest point
            np.add.at(traction, j[lost], force[lost] / w[j[lost], None])
        if np.median(gap / size) > 2:
            self.notes.append(f"{what}: 유체의 벽이 이 모양의 겉면에서 멀리 떨어져 있습니다 (가운데 값 {np.median(gap):.3g} m). 좌표가 같은지 확인하세요")
        return body.surface_load(tris, traction.reshape(len(tris), -1, 3)).ravel()

    def static(self):
        """Displacements (3 n), reactions and load totals."""
        loose = self.free_motions().shape[1]
        if loose:
            apart = f" 이 모양은 서로 떨어진 조각 {self.pieces}개로 되어 있어 조각마다 받침이 있어야 합니다." if self.pieces > 1 else ""
            raise CaseError(f"받침이 부족합니다: 힘을 받으면 그대로 밀려나는 방향이 {loose}개 있습니다. supports 를 더 적어 주세요.{apart}")
        f, weight, totals = self.loads()
        f = f + weight
        u = self.given + self.solver().solve(np.where(self.fixed, 0.0, f - self.K @ self.given) if self.given.any() else f)
        r = self.K @ u - f
        reactions = {}
        for name, dof in self.holds.items():
            v = np.zeros(3 * self.n)
            v[dof] = r[dof]
            reactions[name] = v.reshape(-1, 3).sum(0).tolist()
        for name, S in self.springs.items():
            reactions[name] = (-(S @ u)).reshape(-1, 3).sum(0).tolist()
        return u, reactions, totals

    def modes(self, count):
        """Frequencies (Hz), mass-normalised shapes (3 n, m) and the number of free rigid motions left out."""
        still = self.free_motions()
        solver = self.solver() if not still.shape[1] else None
        if solver is None:                                  # K alone has no inverse: some mass is added for the solver only
            x = self.body.x - self.body.x.mean(0)
            bend = np.zeros((3 * self.n, 9))
            for i in range(9):
                bend[i % 3::3, i] = x[:, i // 3] ** 2
            bend[self.fixed] = 0
            bend -= still @ np.linalg.solve(still.T @ self.times_mass(still), still.T @ self.times_mass(bend))
            shift = float(np.min(np.sum(bend * (self.K @ bend), axis=0) / np.sum(bend * self.times_mass(bend), axis=0)))
            solver = linear.Solver(self.K + shift * sp.kron(self.M, sp.eye(3), format="csr"), self.body.x, self.fixed)
        lam, V = linear.modes(solver, lambda v: self.K @ v, self.times_mass, count, still if still.shape[1] else None)
        return np.sqrt(np.maximum(lam, 0)) / 2 / np.pi, V, still.shape[1]

    def attachments(self) -> dict:
        """Stiffness and mass between rigid attachments, everything in between condensed (Guyan 1965)."""
        if not self.interfaces:
            return {}
        names = list(self.interfaces)
        fixed = np.zeros(3 * self.n, bool)
        T = np.zeros((3 * self.n, 6 * len(names)))
        own = [n for n in self.holds if n not in names or (self.case.get("supports") or {})]
        for n in own:
            fixed[self.holds[n]] = True
        ground = bool(own or self.springs)
        for i, name in enumerate(names):
            tris, at = self.interfaces[name]
            dof = (3 * np.unique(self.body.tri[tris])[:, None] + np.arange(3)).ravel()
            if fixed[dof].any():
                raise CaseError(f"interfaces.{name}: 다른 부착면이나 받침과 겹칩니다")
            fixed[dof] = True
            T[dof, 6 * i: 6 * i + 6] = linear.rigid(self.body.x - at)[dof]
        F = T - linear.Solver(self.K, self.body.x, fixed).solve(self.K @ T)
        F[fixed] = T[fixed]
        K, M = F.T @ (self.K @ F), F.T @ self.times_mass(F)
        K, M = 0.5 * (K + K.T), 0.5 * (M + M.T)
        out = {"order": ["x", "y", "z", "rx", "ry", "rz"], "names": names, "points": [self.interfaces[n][1].tolist() for n in names],
               "stiffness": K.tolist(), "mass": M.tolist(), "between": {}}
        start = 0 if ground else 1
        if len(names) > start:
            C = np.linalg.inv(K[6 * start:, 6 * start:])
            for i, name in enumerate(names[start:]):
                c = C[6 * i: 6 * i + 6, 6 * i: 6 * i + 6]
                out["between"][name] = {"held": own + list(self.springs) if ground else [names[0]], "flexibility": c.tolist(), "stiffness": np.linalg.inv(c).tolist()}
        return out

    # --- values at a point -----------------------------------------------------------------------------------
    def locate(self, point, what="probe"):
        """(element, shape function values) of the material point nearest to a place."""
        p = numbers(point, 3, what)
        b = self.body
        near = cKDTree(b.x).query(p, k=min(8, b.n))[1]
        e = np.flatnonzero(np.isin(b.tets, near).any(axis=1))
        X = b.x[b.tets[e]]
        L = np.full((len(e), 4), 0.25)
        for _ in range(12):                                 # Newton's method for the place inside curved elements
            N = np.concatenate([L * (2 * L - 1), 4 * L[:, elements.EDGES[:, 0]] * L[:, elements.EDGES[:, 1]]], axis=1)
            miss = p - np.einsum("ei,eia->ea", N, X)
            J = np.einsum("eia,eib->eab", X, np.stack([elements.slope(row[None], elements.EDGES)[0] for row in L]))
            d = np.linalg.solve(J, miss[..., None])[..., 0]
            d *= np.minimum(1.0, 0.5 / np.maximum(np.abs(d).max(1), 1e-300))[:, None]
            L[:, 1:] += d
            L[:, 0] = 1 - L[:, 1:].sum(1)
        k = int(np.argmax(L.min(1)))
        inside = np.clip(L[k], 0, None)
        inside /= inside.sum()
        N = elements.shape(inside[None], elements.EDGES)[0]
        gap = float(np.linalg.norm(N @ X[k] - p))
        if gap > 0.05 * np.ptp(b.x, axis=0).max():
            raise CaseError(f"{what}: 물체에서 {gap:.3g} m 떨어진 자리입니다")
        return int(e[k]), N

    def probe(self, name_or_point, what):
        p = (self.case.get("probes") or {}).get(name_or_point) if isinstance(name_or_point, str) else {"point": name_or_point}
        if not p:
            raise CaseError(f"{what}: probes 에 없는 이름입니다: {name_or_point!r}")
        return self.locate(p.get("point"), what)

    def at(self, place, field):
        """Interpolate nodal values (n, ...) to a place from `probe`."""
        e, N = place
        return np.tensordot(N, field[self.body.tets[e]], axes=(0, 0))

    # --- stress --------------------------------------------------------------------------------------------
    def stress(self, u):
        """Stress and strain at the nodes (n, 6) and the estimated relative error of the stress."""
        b = self.body
        U = u.reshape(-1, 3)
        out_s, out_e, worst = np.zeros((b.n, 6)), np.zeros((b.n, 6)), np.full(b.n, -1.0)
        back = np.linalg.inv(elements.TET4[0])              # corner values of the linear field through the four points
        both = np.vstack([back, back[elements.EDGES].mean(1)])          # corners, then middles of edges
        diff = total = 0.0
        for p in b.parts:
            lam, mu, _ = self.lame[p]
            E, nu = mu * (3 * lam + 2 * mu) / (lam + mu), lam / 2 / (lam + mu)
            sum_e, count = np.zeros((b.n, 6)), np.zeros(b.n)
            chosen = np.flatnonzero(b.part == p)
            eps_all = np.empty((len(chosen), 4, 6))
            for s in range(0, len(chosen), 20000):
                e = chosen[s: s + 20000]
                g, _ = elements.jacobian(b.x[b.tets[e]], elements.TET4[0])
                H = np.einsum("eqia,eib->eqba", g, U[b.tets[e]])            # du_b / dx_a
                eps = np.stack([H[..., 0, 0], H[..., 1, 1], H[..., 2, 2], H[..., 0, 1] + H[..., 1, 0], H[..., 1, 2] + H[..., 2, 1], H[..., 2, 0] + H[..., 0, 2]], -1)
                eps_all[s: s + 20000] = eps
                node = np.einsum("iq,eqk->eik", both, eps)
                v = b.volume[e]
                for k in range(6):
                    sum_e[:, k] += np.bincount(b.tets[e].ravel(), (node[..., k] * v[:, None]).ravel(), b.n)
                count += np.bincount(b.tets[e].ravel(), np.repeat(v, 10), b.n)
            here = count > 0
            eps_node = np.zeros((b.n, 6))
            eps_node[here] = sum_e[here] / count[here, None]

            def hooke(eps):
                tr = eps[..., :3].sum(-1, keepdims=True)
                return np.concatenate([lam * tr + 2 * mu * eps[..., :3], mu * eps[..., 3:]], -1)
            sig = hooke(eps_node)
            smooth = hooke(np.einsum("qi,eik->eqk", elements.shape(elements.TET4[0], elements.EDGES), eps_node[b.tets[chosen]]))
            raw = hooke(eps_all)

            def energy(s):
                tr = s[..., :3].sum(-1)
                return ((1 + nu) * (np.sum(s[..., :3] ** 2, -1) + 2 * np.sum(s[..., 3:] ** 2, -1)) - nu * tr ** 2) / E
            diff += float(np.sum(energy(smooth - raw) * b.volume[chosen, None] / 4))
            total += float(np.sum(energy(raw) * b.volume[chosen, None] / 4))
            vm = mises(sig)
            take = here & (vm > worst)                      # on a shared face: the part that is stressed more
            out_s[take], out_e[take], worst[take] = sig[take], eps_node[take], vm[take]
        return out_s, out_e, float(np.sqrt(diff / total)) if total > 0 else 0.0


def mises(s) -> np.ndarray:
    x, y, z, xy, yz, zx = np.moveaxis(s, -1, 0)
    return np.sqrt(0.5 * ((x - y) ** 2 + (y - z) ** 2 + (z - x) ** 2) + 3 * (xy ** 2 + yz ** 2 + zx ** 2))


def damping_of(case, m) -> np.ndarray:
    d = case.get("damping") or {}
    z = d.get("ratio", 0.02)
    z = np.asarray(z if isinstance(z, list) else [z], float)
    if not np.all(np.isfinite(z)) or np.any(z < 0) or np.any(z >= 1):
        raise CaseError("damping.ratio: 0 이상 1 미만이어야 합니다 (모드마다 다르면 목록으로)")
    return np.append(z, np.full(max(m - len(z), 0), z[-1]))[:m]


class Vibration:
    """Steady vibration from the modes, with the static share of the modes that were left out."""

    def __init__(self, s: Structure, freq, shapes, excite: dict):
        self.s = s
        self.w, self.V = 2 * np.pi * np.asarray(freq), shapes
        self.zeta = damping_of(s.case, len(freq))
        self.kind = excite.get("type", "base")
        if self.kind == "base":
            a = excite.get("axis", "z")
            if a not in tuple(AXES):
                raise CaseError("analysis.response.axis: x, y, z 중 하나여야 합니다")
            self.axis = AXES.index(a)
            one = np.zeros(3 * s.n)
            one[self.axis::3] = 1
            self.f = -s.times_mass(one)                     # seen from the moving base
        elif self.kind == "force":
            self.f, self.axis = s.loads()[0], None
        else:
            raise CaseError("analysis.response.type: base(바닥 흔들기) 또는 force(힘) 여야 합니다")
        self.q = self.V.T @ self.f
        self.rest = s.solver().solve(self.f) - self.V @ (self.q / self.w ** 2)

    def at(self, place, axis, hz) -> np.ndarray:
        """Complex amplitude: acceleration / base acceleration, or displacement for the given forces (m)."""
        w = 2 * np.pi * np.atleast_1d(np.asarray(hz, float))[:, None]
        k = AXES.index(axis)
        phi = self.s.at(place, self.V.reshape(self.s.n, 3, -1))[k]
        rest = self.s.at(place, self.rest.reshape(-1, 3))[k]
        u = (phi * self.q / (self.w ** 2 - w ** 2 + 2j * self.zeta * self.w * w)).sum(1) + rest
        return u if self.kind == "force" else (1.0 if k == self.axis else 0.0) - w[:, 0] ** 2 * u
