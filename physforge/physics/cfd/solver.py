"""Steady incompressible Navier-Stokes solver: staggered-grid finite volume, SIMPLE/SIMPLEC.

Works for 2D and 3D box domains with the same code. Velocity component d is
stored on the faces normal to axis d; pressure and turbulence quantities at
cell centres (Harlow & Welch staggered arrangement, Patankar 1980).

Units: SI everywhere. Pressure is gauge pressure (Pa) relative to the
operating pressure; for closed domains it is relative to the reference cell.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from . import fvm
from .boundary import NO_SLIP, inlet_profile, inward_sign, normalise_bcs, side_axis, side_names
from .grid import AXES, Grid

ALGORITHMS = ("SIMPLE", "SIMPLEC")
TURBULENCE_MODELS = ("laminar", "k-omega-sst")

# Defaults (see MECHANICS.md): under-relaxation 0.3 pressure / 0.7 momentum for SIMPLE.
DEFAULT_RELAX = {"SIMPLE": {"pressure": 0.3, "momentum": 0.7},
                 "SIMPLEC": {"pressure": 1.0, "momentum": 0.9}}
DEFAULT_TURB_RELAX = 0.8
DEFAULT_TOL = 1e-5
DEFAULT_MAX_ITER = 2000


def _sl(dim, axis, start, stop):
    idx = [slice(None)] * dim
    idx[axis] = slice(start, stop)
    return tuple(idx)


def build_grid(case: dict) -> Grid:
    geo = case["geometry"]
    mesh = case["mesh"]
    return Grid(geo["size"], mesh["cells"], mesh.get("grading"), geo.get("origin"))


def solid_mask(grid: Grid, obstacles) -> np.ndarray:
    """Solid cells from the obstacle shapes (box, cylinder, sphere, NACA, polygon, CAD file)."""
    from ...geometry.shapes import voxelize
    return voxelize(grid, obstacles or [])


@dataclass
class Component:
    """Geometry of the staggered control volumes for one velocity component."""

    d: int
    shape: tuple
    W: list = field(default_factory=list)       # CV widths per axis (1-D)
    A: list = field(default_factory=list)       # CV face areas normal to each axis (broadcast)
    vol: np.ndarray | None = None
    pos: list = field(default_factory=list)
    face_pos: list = field(default_factory=list)
    delta: list = field(default_factory=list)   # interior neighbour distances (broadcast or full)
    fixed: np.ndarray | None = None
    fixed_val: np.ndarray | None = None
    outlet_low: bool = False
    outlet_high: bool = False
    p_low: float = 0.0
    p_high: float = 0.0
    solid_fixed: np.ndarray | None = None
    buried: np.ndarray | None = None  # faces with solid on both sides


@dataclass
class SolveResult:
    grid: Grid
    U: list
    p: np.ndarray
    solid: np.ndarray
    rho: float
    mu: float
    bcs: dict
    turbulence: str
    k: np.ndarray | None = None
    omega: np.ndarray | None = None
    mu_t: np.ndarray | None = None
    wall_distance: np.ndarray | None = None
    history: list = field(default_factory=list)  # list of dicts {iteration, residual names...}
    iterations: int = 0
    converged: bool = False
    stopped: bool = False
    diverged: bool = False
    elapsed_s: float = 0.0
    residual_names: list = field(default_factory=list)
    # Set only for results read from a file without face velocities: U is then a reconstruction,
    # and these stored values are the ones to show and to export again.
    cell_U: list | None = None
    stored_vorticity: np.ndarray | None = None
    stored_mass_flow: dict | None = None
    temperature: np.ndarray | None = None   # K, cell centres (energy equation)
    k_cells: np.ndarray | None = None       # effective conductivity used, W/(m K)
    cp: float | None = None
    wall_mu: dict | None = None             # effective wall viscosity per wall (wall functions)
    temperature_default: float | None = None  # K, inflow temperature where a side gives none (initial T)


class FlowSolver:
    """SIMPLE-family solver for a box domain with optional block obstacles."""

    def __init__(self, case: dict, grid: Grid | None = None):
        self.case = case
        self.grid = grid or build_grid(case)
        g = self.grid
        self.dim = g.dim
        mat = case["material"]
        self.rho = float(mat["density"])
        self.mu = float(mat["viscosity"])
        if not (0 < self.rho < np.inf and 0 < self.mu < np.inf):
            raise ValueError("density and viscosity must be positive finite numbers")
        model = case.get("model", {})
        self.turbulence = model.get("turbulence", "laminar")
        if self.turbulence not in TURBULENCE_MODELS:
            raise ValueError(f"unknown turbulence model '{self.turbulence}'")
        grav = list(model.get("gravity", [0.0] * self.dim))
        self.gravity = (grav + [0.0] * self.dim)[: self.dim]
        self.bcs = normalise_bcs(case["boundaries"], self.dim)
        sol = case.get("solver", {})
        self.algorithm = str(sol.get("algorithm", "SIMPLE")).upper()
        if self.algorithm not in ALGORITHMS:
            raise ValueError(f"unknown algorithm '{self.algorithm}'")
        self.scheme = sol.get("scheme", "second_order_upwind")
        if self.scheme not in fvm.SCHEMES:
            raise ValueError(f"unknown convection scheme '{self.scheme}'")
        relax = dict(DEFAULT_RELAX[self.algorithm])
        relax.update({k: v for k, v in (sol.get("relaxation") or {}).items() if k in ("pressure", "momentum")})
        self.alpha_u = float(relax["momentum"])
        self.alpha_p = float(relax["pressure"])
        self.alpha_t = float((sol.get("relaxation") or {}).get("turbulence", DEFAULT_TURB_RELAX))
        for name, val in (("momentum", self.alpha_u), ("pressure", self.alpha_p), ("turbulence", self.alpha_t)):
            if not (0.0 < val <= 1.0):
                raise ValueError(f"under-relaxation factor for {name} must be in (0, 1]")
        self.max_iter = int(sol.get("max_iterations", DEFAULT_MAX_ITER))
        self.tol = float(sol.get("tolerance", DEFAULT_TOL))
        if not (0 < self.tol < np.inf):
            raise ValueError("tolerance must be a positive finite number")
        self.linear_method = sol.get("linear_solver", "auto")
        self.solid = solid_mask(g, case["geometry"].get("obstacles"))
        self.has_outlet = any(bc["type"] == "pressure_outlet" for bc in self.bcs.values())
        self.u_ref = self._reference_speed()
        self.comps = [self._make_component(d) for d in range(self.dim)]
        self.U = [np.zeros(c.shape) for c in self.comps]
        init = case.get("initial", {})
        v0 = list(init.get("velocity", [0.0] * self.dim))
        v0 = (v0 + [0.0] * self.dim)[: self.dim]
        for d, c in enumerate(self.comps):
            self.U[d][:] = float(v0[d])
            self.U[d][c.fixed] = c.fixed_val[c.fixed]
        self.p = np.full(g.n, float(init.get("pressure", 0.0)))
        self._require_finite_input()
        self.ref_cell = self._reference_cell()
        self.closed_regions = self._closed_regions()
        self._stress_T = None
        self.mu_t = None
        self.turb = None
        if self.turbulence == "k-omega-sst":
            from .turbulence import SSTModel
            self.turb = SSTModel(self)
            self.mu_t = self.turb.mu_t
        self.walls = None
        treatment = model.get("wall_treatment", "resolved")
        from .wallfunc import WALL_TREATMENTS, WallModel
        if treatment not in WALL_TREATMENTS:
            raise ValueError(f"unknown wall treatment '{treatment}'")
        if self.turb is not None and treatment == "automatic":
            self.walls = WallModel(self)
        self.energy = None
        if model.get("energy"):
            from .energy import EnergyModel
            self.energy = EnergyModel(self)
        self.cell_area = []
        for a in range(self.dim):
            A = np.ones([1] * self.dim)
            for b in range(self.dim):
                if b != a:
                    A = A * g.bshape(g.dx[b], b)
            self.cell_area.append(A)
        self._res_scale = {}
        # absolute floor for the continuity scale: 1e-6 of a characteristic mass flow
        a_char = float(np.prod(g.size)) ** ((self.dim - 1) / self.dim)
        self._mass_floor = 1e-6 * self.rho * self.u_ref * a_char
        self.history = []

    # ------------------------------------------------------------------
    def _reference_speed(self) -> float:
        speeds = [1e-6]
        for bc in self.bcs.values():
            if bc["type"] == "velocity_inlet":
                speeds.append(abs(float(bc["speed"])))
            elif bc["type"] == "moving_wall":
                speeds.append(float(np.linalg.norm(bc["velocity"])))
        v0 = self.case.get("initial", {}).get("velocity", [0.0])
        speeds.append(float(np.linalg.norm(v0)))
        return max(speeds)

    def _require_finite_input(self):
        values = [self.p, self.gravity, *self.U]
        for bc in self.bcs.values():
            values += [bc[k] for k in ("speed", "pressure", "velocity", "turbulence_intensity", "viscosity_ratio")
                       if k in bc]
        if not all(np.isfinite(np.asarray(v, dtype=float)).all() for v in values):
            raise ValueError("boundary values, gravity and initial values must be finite numbers")

    def _reference_cell(self):
        fluid = np.argwhere(~self.solid)
        if len(fluid) == 0:
            raise ValueError("the whole domain is blocked by obstacles")
        return tuple(fluid[0])

    def _closed_regions(self):
        """[(mask, ref_cell)] for every face-connected fluid region without a pressure outlet."""
        from scipy import ndimage
        g = self.grid
        dim = self.dim
        labels, count = ndimage.label(~self.solid, structure=ndimage.generate_binary_structure(dim, 1))
        open_labels = set()
        for side, bc in self.bcs.items():
            if bc["type"] != "pressure_outlet":
                continue
            a, end = side_axis(side)
            layer = labels[_sl(dim, a, 0, 1)] if end == 0 else labels[_sl(dim, a, g.n[a] - 1, g.n[a])]
            open_labels.update(int(v) for v in np.unique(layer) if v > 0)
        out = []
        for lab in range(1, count + 1):
            if lab in open_labels:
                continue
            mask = labels == lab
            out.append((mask, tuple(np.argwhere(mask)[0])))
        return out

    def _make_component(self, d: int) -> Component:
        g = self.grid
        dim = g.dim
        shape = tuple(g.n[a] + (1 if a == d else 0) for a in range(dim))
        c = Component(d=d, shape=shape)
        for a in range(dim):
            if a == d:
                w = np.diff(np.concatenate([[g.xf[a][0]], g.xc[a], [g.xf[a][-1]]]))
                c.pos.append(g.xf[a])
                c.face_pos.append(g.xc[a])
                c.delta.append(g.bshape(g.dx[a], a))
            else:
                w = g.dx[a]
                c.pos.append(g.xc[a])
                c.face_pos.append(g.xf[a][1:-1])
                c.delta.append(g.bshape(np.diff(g.xc[a]), a))
            c.W.append(w)
        vol = np.ones([1] * dim)
        for a in range(dim):
            vol = vol * g.bshape(c.W[a], a)
        c.vol = np.broadcast_to(vol, shape).copy()
        for a in range(dim):
            A = np.ones([1] * dim)
            for b in range(dim):
                if b != a:
                    A = A * g.bshape(c.W[b], b)
            c.A.append(A)
        # fixed faces: solids and normal-velocity boundaries
        pad = [(0, 0)] * dim
        pad[d] = (1, 1)
        sp = np.pad(self.solid, pad, constant_values=False)
        solid_fixed = sp[_sl(dim, d, 0, -1)] | sp[_sl(dim, d, 1, None)]
        c.solid_fixed = solid_fixed
        se = np.pad(self.solid, pad, mode="edge")
        c.buried = se[_sl(dim, d, 0, -1)] & se[_sl(dim, d, 1, None)]
        fixed = solid_fixed.copy()
        val = np.zeros(shape)
        for end, side in ((0, f"{AXES[d]}min"), (1, f"{AXES[d]}max")):
            bc = self.bcs[side]
            idx = _sl(dim, d, 0, 1) if end == 0 else _sl(dim, d, shape[d] - 1, shape[d])
            if bc["type"] == "pressure_outlet":
                if end == 0:
                    c.outlet_low, c.p_low = True, float(bc["pressure"])
                else:
                    c.outlet_high, c.p_high = True, float(bc["pressure"])
                continue
            fixed[idx] = True
            if bc["type"] == "velocity_inlet":
                coords = {b: g.xc[b] for b in range(dim) if b != d}
                prof = np.broadcast_to(inlet_profile(g, side, self.bcs, coords), val[idx].shape)
                # normalise over the open faces so the delivered flow is exactly speed x open area,
                # also when an obstacle covers part of the inlet
                w = np.ones([1] * dim)
                for b in range(dim):
                    if b != d:
                        w = w * g.bshape(g.dx[b], b)
                w = np.broadcast_to(w, prof.shape) * ~solid_fixed[idx]
                if w.sum() <= 0:
                    raise ValueError(f"{side}: the velocity inlet is completely blocked by obstacles")
                mean = float((prof * w).sum() / w.sum())
                if mean > 0:
                    prof = prof / mean
                v = inward_sign(side) * float(bc["speed"]) * prof
                val[idx] = np.broadcast_to(v, val[idx].shape)
            else:
                val[idx] = 0.0
        val[solid_fixed] = 0.0
        c.fixed = fixed
        c.fixed_val = val
        return c

    # ------------------------------------------------------------------
    def mu_eff_cells(self):
        if self.mu_t is None:
            return None
        return self.mu + self.mu_t

    def _tangential_bc(self, side: str, d: int):
        """(kind, D-multiplier-uses-viscosity, value) for component d on a side normal to another axis."""
        bc = self.bcs[side]
        t = bc["type"]
        if t == "wall":
            return True, 0.0
        if t == "moving_wall":
            return True, float(bc["velocity"][d])
        if t == "velocity_inlet":
            return True, 0.0
        # pressure outlet / symmetry: zero gradient, backflow carries 0 tangential velocity
        return False, 0.0

    def momentum_system(self, d: int, mu_cell):
        g = self.grid
        dim = self.dim
        c = self.comps[d]
        rho = self.rho
        Ud = self.U[d]
        axes = []
        for a in range(dim):
            if a == d:
                F = rho * 0.5 * (Ud[_sl(dim, a, 0, -1)] + Ud[_sl(dim, a, 1, None)]) * c.A[a]
                mu_f = self.mu if mu_cell is None else mu_cell
                D = mu_f * c.A[a] / c.delta[a]
                lo = fvm.BoundaryFace("value", F=rho * Ud[_sl(dim, a, 0, 1)] * c.A[a], D=0.0,
                                      val=Ud[_sl(dim, a, 0, 1)])
                hi = fvm.BoundaryFace("value", F=rho * Ud[_sl(dim, a, -1, None)] * c.A[a], D=0.0,
                                      val=Ud[_sl(dim, a, -1, None)])
                axes.append(fvm.AxisFaces(c.pos[a], c.face_pos[a], F, D, lo, hi, c.buried))
                continue
            Ua = self.U[a]
            G = Ua * g.bshape(g.dx[d] * 0.5, d)
            pad = [(0, 0)] * dim
            pad[d] = (1, 1)
            Gp = np.pad(G, pad)
            Fd = Gp[_sl(dim, d, 0, -1)] + Gp[_sl(dim, d, 1, None)]
            for b in range(dim):
                if b not in (a, d):
                    Fd = Fd * g.bshape(g.dx[b], b)
            Fd = rho * Fd
            n_a = g.n[a]
            F_int = Fd[_sl(dim, a, 1, n_a)]
            if mu_cell is None:
                mu_int = self.mu
                mu_lo = mu_hi = self.mu
            else:
                # linear (distance-weighted) interpolation to the CV edge, exact for affine fields
                mu_dface = fvm.to_faces(mu_cell, d, g.xc[d], g.xf[d])
                mu_edges = fvm.to_faces(mu_dface, a, g.xc[a], g.xf[a])
                mu_int = mu_edges[_sl(dim, a, 1, n_a)]
                mu_lo = mu_edges[_sl(dim, a, 0, 1)]
                mu_hi = mu_edges[_sl(dim, a, n_a, n_a + 1)]
            D = mu_int * c.A[a] / c.delta[a]
            if self.solid.any():
                D = self._conductance_with_obstacles(c, a, mu_cell, D)
            ends = []
            for end, side, Fb, mub in ((0, f"{AXES[a]}min", Fd[_sl(dim, a, 0, 1)], mu_lo),
                                       (1, f"{AXES[a]}max", Fd[_sl(dim, a, n_a, n_a + 1)], mu_hi)):
                dirichlet, val = self._tangential_bc(side, d)
                if dirichlet:
                    half = (g.dx[a][0] if end == 0 else g.dx[a][-1]) * 0.5
                    mu_b = self.mu if self.bcs[side]["type"] in NO_SLIP else mub
                    if self.walls is not None and self.bcs[side]["type"] in NO_SLIP:
                        mu_b = self.wall_face_mu(side, d)
                    Db = mu_b * c.A[a] / half
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=Db, val=val))
                else:
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=0.0))
            axes.append(fvm.AxisFaces(c.pos[a], c.face_pos[a], F_int, D, ends[0], ends[1], c.buried))

        # pressure force and body force
        b_extra = np.zeros(c.shape)
        n_d = g.n[d]
        p = self.p
        b_extra[_sl(dim, d, 1, n_d)] = (p[_sl(dim, d, 0, n_d - 1)] - p[_sl(dim, d, 1, n_d)]) * c.A[d]
        if c.outlet_low:
            b_extra[_sl(dim, d, 0, 1)] = (c.p_low - p[_sl(dim, d, 0, 1)]) * c.A[d]
        if c.outlet_high:
            b_extra[_sl(dim, d, n_d, n_d + 1)] = (p[_sl(dim, d, n_d - 1, n_d)] - c.p_high) * c.A[d]
        if self.gravity[d] != 0.0:
            b_extra += rho * self.gravity[d] * c.vol
        if self.energy is not None:
            b_extra += self.energy.buoyancy(d, c)
        if mu_cell is not None and self._stress_T is not None:
            # d/dx_j (mu_eff du_j/dx_i) = (d mu_eff/dx_j)(du_j/dx_i) for incompressible flow, explicit
            b_extra += fvm.to_faces(self._stress_T[d], d, g.xc[d], g.xf[d]) * c.vol
        sysm = fvm.assemble(Ud, axes, self.scheme, c.vol, b_extra=b_extra)
        sysm.fixed = c.fixed
        sysm.fixed_val = c.fixed_val
        return sysm

    def wall_face_mu(self, side: str, d: int):
        """Effective wall viscosity on the wall faces of the velocity-d CVs next to box side `side`.

        Like obstacle walls, each CV face is split into the two halves lying in the pressure cells
        it straddles, and each half uses its own cell's wall-function viscosity. The result is the
        area-weighted mean of the two cells, so the friction taken from the flow is exactly
        sum(mu_w * dx * u_cell) / (dy/2), the wall force reported by post.wall_data.
        """
        g = self.grid
        dim = self.dim
        a = AXES.index(side[0])
        n_a = g.n[a]
        layer = self.walls.box_mu(side)[_sl(dim, a, 0, 1) if side.endswith("min") else _sl(dim, a, n_a - 1, n_a)]
        hw = g.bshape(g.dx[d] * 0.5, d)
        pad = [(0, 0)] * dim
        pad[d] = (1, 1)
        num = np.pad(layer * hw, pad)
        den = np.pad(np.broadcast_to(hw, layer.shape), pad)
        n_d = g.n[d]
        num = num[_sl(dim, d, 0, n_d + 1)] + num[_sl(dim, d, 1, n_d + 2)]
        den = den[_sl(dim, d, 0, n_d + 1)] + den[_sl(dim, d, 1, n_d + 2)]
        return num / den

    def _conductance_with_obstacles(self, c: Component, a: int, mu_cell, D_open):
        """Tangential diffusion conductance of component c.d along axis a next to obstacles.

        Every momentum CV face has two halves, one in each pressure cell it straddles. A half on an
        obstacle surface is a wall (molecular viscosity, half a cell away); a half between two fluid
        cells keeps the normal expression. The friction taken from the flow is then exactly the
        viscous force reported by post.obstacle_forces, also at block corners.
        """
        g = self.grid
        dim = self.dim
        d = c.d
        n_a = g.n[a]
        shape = tuple(n_a - 1 if b == a else c.shape[b] for b in range(dim))
        D_open = np.broadcast_to(D_open, shape)
        if n_a < 2:
            return D_open
        lo_s = self.solid[_sl(dim, a, 0, -1)]
        hi_s = self.solid[_sl(dim, a, 1, None)]
        wall = lo_s ^ hi_s
        half = np.where(hi_s, g.bshape(g.dx[a][:-1] * 0.5, a), g.bshape(g.dx[a][1:] * 0.5, a))
        mu_f = self.mu if mu_cell is None else fvm.to_faces(mu_cell, a, g.xc[a], g.xf[a])[_sl(dim, a, 1, n_a)]
        mu_wall = self.mu
        if self.walls is not None:
            mw_hi = self.walls.obstacle_mu(a, "hi")
            mw_lo = self.walls.obstacle_mu(a, "lo")
            if mw_hi is not None and mw_lo is not None:
                mu_wall = np.where(hi_s, mw_hi[_sl(dim, a, 0, -1)], mw_lo[_sl(dim, a, 1, None)])
        per_area = np.where(wall, mu_wall / half, np.where(lo_s, 0.0, mu_f / c.delta[a]))
        area = g.bshape(g.dx[d] * 0.5, d)
        for b in range(dim):
            if b not in (a, d):
                area = area * g.bshape(g.dx[b], b)
        pad = [(0, 0)] * dim
        pad[d] = (1, 1)
        G = np.pad(per_area * area, pad)
        near = np.pad(wall, pad)
        lower, upper = _sl(dim, d, 0, -1), _sl(dim, d, 1, None)
        return np.where(near[lower] | near[upper], G[lower] + G[upper], D_open)

    # ------------------------------------------------------------------
    def _solve(self, A, b, x0, kind):
        return fvm.solve_linear(A, b.ravel(), x0.ravel(), self.dim, kind=kind,
                                method=self.linear_method).reshape(x0.shape)

    def pressure_correction(self, dcoef):
        g = self.grid
        dim = self.dim
        rho = self.rho
        n = g.n
        aP = np.zeros(n)
        anb = {}
        imbalance = np.zeros(n)
        for a in range(dim):
            Ua = self.U[a]
            A = self.cell_area[a]
            coef = rho * dcoef[a] * A  # on faces of axis a, shape n with +1 on a
            hi = coef[_sl(dim, a, 1, None)].copy()
            lo = coef[_sl(dim, a, 0, -1)].copy()
            # interior connections only; boundary faces handled below
            hi_int = hi.copy()
            hi_int[_sl(dim, a, n[a] - 1, n[a])] = 0.0
            lo_int = lo.copy()
            lo_int[_sl(dim, a, 0, 1)] = 0.0
            anb[(a, +1)] = hi_int
            anb[(a, -1)] = lo_int
            aP += hi + lo  # boundary faces: only outlet faces have d != 0 (p'_b = 0)
            imbalance += rho * (Ua[_sl(dim, a, 0, -1)] - Ua[_sl(dim, a, 1, None)]) * A
        fixed = (self.solid | (aP <= fvm.TINY)).copy()
        for _mask, ref in self.closed_regions:
            fixed[ref] = True
        sysm = fvm.LinearSystem(n)
        sysm.aP = aP
        sysm.anb = anb
        sysm.b = imbalance.copy()
        sysm.fixed = fixed
        sysm.fixed_val = np.zeros(n)
        sysm.apply_fixed()
        pc = self._solve(sysm.matrix(), sysm.b, np.zeros(n), "pressure")
        pc[fixed] = 0.0
        mass_res = float(np.abs(imbalance[~self.solid]).sum())
        return pc, mass_res

    def correct(self, pc, dcoef):
        g = self.grid
        dim = self.dim
        n = g.n
        for a in range(dim):
            pad = [(0, 0)] * dim
            pad[a] = (1, 1)
            pp = np.pad(pc, pad)  # p'_b = 0 outside (only used where d != 0, i.e. outlets)
            self.U[a] += dcoef[a] * (pp[_sl(dim, a, 0, -1)] - pp[_sl(dim, a, 1, None)])
            c = self.comps[a]
            self.U[a][c.fixed] = c.fixed_val[c.fixed]
        self.p += self.alpha_p * pc
        for mask, ref in self.closed_regions:
            self.p[mask] -= self.p[ref]
        self.p[self.solid] = 0.0
        _ = n

    # ------------------------------------------------------------------
    def residual_names(self):
        names = ["continuity"] + [f"{AXES[d]}-velocity" for d in range(self.dim)]
        if self.turb is not None:
            names += ["k", "omega"]
        if self.energy is not None:
            names += ["energy"]
        return names

    def _scaled(self, name, num, den):
        if name == "continuity":
            hist = self._res_scale.setdefault(name, [])
            if len(hist) < 5:
                hist.append(num)
            scale = max(max(hist), self._mass_floor, fvm.TINY)
            return num / scale
        return num / max(den, fvm.TINY)

    def _transpose_stress(self, mu_cell):
        """Cell-centred sum_j (d mu_eff / dx_j)(d u_j / dx_i) for each component i."""
        from .post import velocity_gradients
        g = self.grid
        grads = velocity_gradients(g, self.U, self.bcs, self.solid)
        dmu = [fvm.cell_gradient(mu_cell, j, g.xc[j], g.xf[j], self.solid) for j in range(self.dim)]
        out = []
        for i in range(self.dim):
            s = sum(dmu[j] * grads[j][i] for j in range(self.dim))
            out.append(np.where(self.solid, 0.0, s))
        return out

    def iterate(self):
        """One SIMPLE/SIMPLEC iteration. Returns dict of scaled residuals."""
        if self.walls is not None:
            self.walls.update()
        mu_cell = self.mu_eff_cells()
        self._stress_T = self._transpose_stress(mu_cell) if mu_cell is not None else None
        res = {}
        dcoef = []
        U_old = [u.copy() for u in self.U]
        systems = []
        for d in range(self.dim):
            sysm = self.momentum_system(d, mu_cell)
            systems.append(sysm)
        for d, sysm in enumerate(systems):
            num, den = sysm.residual(U_old[d])
            den += self.u_ref * 1e-3 * float(np.abs(sysm.aP[~sysm.fixed]).sum())
            res[f"{AXES[d]}-velocity"] = self._scaled(f"{AXES[d]}-velocity", num, den)
            sysm.relax(self.alpha_u, U_old[d])
            free = ~sysm.fixed
            if self.algorithm == "SIMPLEC":
                denom = np.maximum(sysm.aP - sysm.sum_anb, 1e-12 * sysm.aP)
            else:
                denom = sysm.aP
            dd = np.where(free, self.comps[d].A[d] / np.maximum(denom, fvm.TINY), 0.0)
            dcoef.append(dd)
            sysm.apply_fixed()
            self.U[d] = self._solve(sysm.matrix(), sysm.b, U_old[d], "momentum")
        pc, mres = self.pressure_correction(dcoef)
        res["continuity"] = self._scaled("continuity", mres, 1.0)
        self.correct(pc, dcoef)
        if self.turb is not None:
            rk, rw = self.turb.update()
            res["k"] = rk
            res["omega"] = rw
            self.mu_t = self.turb.mu_t
        if self.energy is not None:
            res["energy"] = self.energy.update()
        return res

    def run(self, monitor=None, should_stop=None) -> SolveResult:
        t0 = time.perf_counter()
        names = self.residual_names()
        converged = stopped = diverged = False
        it = 0
        for it in range(1, self.max_iter + 1):
            res = self.iterate()
            rec = {"iteration": it}
            rec.update(res)
            self.history.append(rec)
            vals = [res[k] for k in names]
            if not all(np.isfinite(vals)) or not all(np.isfinite(u).all() for u in self.U) or (
                    self.energy is not None and not np.isfinite(self.energy.T).all()):
                diverged = True
                break
            if max(np.abs(u).max() for u in self.U) > 1e4 * max(self.u_ref, 1e-3) + 1e3:
                diverged = True
                break
            if monitor is not None:
                monitor(it, rec)
            if it > 5 and max(vals) < self.tol:
                converged = True
                break
            if should_stop is not None and should_stop():
                stopped = True
                break
        return SolveResult(
            grid=self.grid, U=[u.copy() for u in self.U], p=self.p.copy(), solid=self.solid.copy(),
            rho=self.rho, mu=self.mu, bcs=self.bcs, turbulence=self.turbulence,
            k=None if self.turb is None else self.turb.k.copy(),
            omega=None if self.turb is None else self.turb.omega.copy(),
            mu_t=None if self.mu_t is None else self.mu_t.copy(),
            wall_distance=None if self.turb is None else self.turb.y.copy(),
            history=list(self.history), iterations=it, converged=converged, stopped=stopped,
            diverged=diverged, elapsed_s=time.perf_counter() - t0, residual_names=names,
            temperature=None if self.energy is None else self.energy.T.copy(),
            k_cells=None if self.energy is None else self.energy.conductivity(),
            cp=None if self.energy is None else self.energy.cp,
            temperature_default=None if self.energy is None else self.energy.T0,
            wall_mu=None if self.walls is None else {k: v.copy() for k, v in self.walls.mu_w.items()},
        )


def side_list(dim):
    return side_names(dim)


def side_axis_of(side):
    return side_axis(side)
