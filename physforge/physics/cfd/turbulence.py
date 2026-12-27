"""k-omega SST turbulence model (Menter, Kuntz & Langtry 2003), wall-resolved.

The model is solved on the cell-centred grid after each SIMPLE pressure
correction. Walls use the low-Reynolds treatment: k = 0 at the wall and
omega_wall = 10 * 6 nu / (beta1 * y1^2) (Menter 1994), so the first cell
centre should sit at y+ ~ 1 (use mesh grading toward walls).
"""
from __future__ import annotations

import numpy as np

from . import fvm
from .boundary import NO_SLIP, inlet_turbulence
from .grid import AXES

# Model constants (Menter et al. 2003)
BETA_STAR = 0.09
A1 = 0.31
ALPHA1, BETA1, SIGMA_K1, SIGMA_W1 = 5.0 / 9.0, 0.075, 0.85, 0.5
ALPHA2, BETA2, SIGMA_K2, SIGMA_W2 = 0.44, 0.0828, 1.0, 0.856
PROD_LIMIT = 10.0  # production limiter c1


def _sl(dim, axis, start, stop):
    idx = [slice(None)] * dim
    idx[axis] = slice(start, stop)
    return tuple(idx)


def wall_distance(grid, bcs, solid) -> np.ndarray:
    """Distance from each cell centre to the nearest no-slip surface (m)."""
    dim = grid.dim
    centres = grid.cell_centres()
    y = np.full(grid.n, 1e10)
    for a in range(dim):
        for end in (0, 1):
            side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
            if bcs[side]["type"] in NO_SLIP:
                plane = grid.xf[a][0] if end == 0 else grid.xf[a][-1]
                y = np.minimum(y, np.abs(centres[a] - plane))
    if solid.any():
        y = np.minimum(y, np.sqrt(_squared_distance_to_solids(grid, solid)))
    return np.maximum(y, 1e-12)


def _squared_distance_to_solids(grid, solid):
    """Exact squared distance from cell centres to the solid cells (as boxes, not as points).

    dist^2 = min over solid cells of the sum of squared gaps per axis; the minimum is taken one axis
    at a time, which is exact because the gap along an axis depends only on the indices of that axis.
    """
    d2 = np.where(solid, 0.0, np.inf)
    for a in range(grid.dim):
        x, lo, hi = grid.xc[a], grid.xf[a][:-1], grid.xf[a][1:]
        gap = np.maximum(np.maximum(lo[None, :] - x[:, None], x[:, None] - hi[None, :]), 0.0)
        src = np.moveaxis(d2, a, -1)
        out = np.empty_like(src)
        for i in range(grid.n[a]):
            out[..., i] = (src + gap[i] ** 2).min(axis=-1)
        d2 = np.moveaxis(out, -1, a)
    return d2


class SSTModel:
    def __init__(self, solver):
        self.s = solver
        g = solver.grid
        self.g = g
        self.dim = g.dim
        self.rho = solver.rho
        self.mu = solver.mu
        self.scheme = solver.case.get("solver", {}).get("turbulence_scheme", "upwind")
        if self.scheme not in fvm.SCHEMES:
            raise ValueError(f"unknown turbulence convection scheme '{self.scheme}'")
        self.y = wall_distance(g, solver.bcs, solver.solid)
        self.vol = g.cell_volumes()
        self.area = []
        for a in range(self.dim):
            A = np.ones([1] * self.dim)
            for b in range(self.dim):
                if b != a:
                    A = A * g.bshape(g.dx[b], b)
            self.area.append(A)
        # free-stream / inlet turbulence
        k0 = w0 = None
        self.side_vals = {}
        for side, bc in solver.bcs.items():
            if bc["type"] in ("velocity_inlet", "pressure_outlet"):
                speed = float(bc.get("speed", solver.u_ref)) if bc["type"] == "velocity_inlet" else solver.u_ref
                kb, wb = inlet_turbulence(bc, speed, self.rho, self.mu)
                self.side_vals[side] = (kb, wb)
                if bc["type"] == "velocity_inlet" and k0 is None:
                    k0, w0 = kb, wb
        if k0 is None:
            k0, w0 = inlet_turbulence({}, solver.u_ref, self.rho, self.mu)
        init = solver.case.get("initial", {})
        k0 = float(init.get("k", k0))
        w0 = float(init.get("omega", w0))
        if not (0.0 <= k0 < np.inf and 0.0 < w0 < np.inf):
            raise ValueError("initial k must be >= 0 and initial omega > 0")
        self.k_floor = 1e-14 * max(solver.u_ref, 1e-3) ** 2
        self.w_floor = 1e-10
        self.k = np.full(g.n, k0)
        self.omega = np.full(g.n, w0)
        self.solid_w = self._solid_omega()
        self.k[solver.solid] = 0.0
        self.omega[solver.solid] = self.solid_w[solver.solid]
        self.F1 = np.ones(g.n)
        self.S2 = np.zeros(g.n)
        self.mu_t = np.where(solver.solid, 0.0, self.rho * self.k / self.omega)
        self.alpha = solver.alpha_t

    # ------------------------------------------------------------------
    def _solid_omega(self):
        """Omega shown in solid cells (display and export only).

        One number per cell cannot serve faces with different cell sizes, so the equations use
        obstacle_wall_terms() instead.
        """
        g = self.g
        dim = self.dim
        solid = self.s.solid
        h = np.full(g.n, np.inf)
        own = np.full(g.n, np.inf)
        for a in range(dim):
            half = np.broadcast_to(g.bshape(g.dx[a] * 0.5, a), g.n)
            own = np.minimum(own, half)
            if g.n[a] < 2:
                continue
            lo, hi = _sl(dim, a, 0, -1), _sl(dim, a, 1, None)
            # solid at i, fluid at i+1  -> distance from the face to the fluid centre
            cand = np.where(solid[lo] & ~solid[hi], half[hi], np.inf)
            h[lo] = np.minimum(h[lo], cand)
            cand = np.where(solid[hi] & ~solid[lo], half[lo], np.inf)
            h[hi] = np.minimum(h[hi], cand)
        h = np.where(np.isfinite(h), h, own)
        return 60.0 * self.mu / (self.rho * BETA1 * h ** 2)

    def wall_omega(self, a, end):
        dy = (self.g.dx[a][0] if end == 0 else self.g.dx[a][-1]) * 0.5
        return 60.0 * self.mu / (self.rho * BETA1 * dy * dy)

    def velocity_gradients(self):
        """grad[i][j] = d u_i / d x_j at cell centres (with boundary values)."""
        from .post import velocity_gradients
        return velocity_gradients(self.g, self.s.U, self.s.bcs, self.s.solid)

    def obstacle_wall_terms(self, which):
        """(aP, b) that obstacle surfaces add to the fluid cells: D*(phi_wall - phi_P) per face.

        Same treatment as a box wall: molecular viscosity over half the fluid cell; k = 0 and the
        omega wall value of that very face.
        """
        g = self.g
        dim = self.dim
        solid = self.s.solid
        aP = np.zeros(g.n)
        b = np.zeros(g.n)
        for a in range(dim):
            if g.n[a] < 2:
                continue
            half = np.broadcast_to(g.bshape(g.dx[a] * 0.5, a), g.n)
            D = self.mu * np.broadcast_to(self.area[a], g.n) / half
            val = 0.0 if which == "k" else 60.0 * self.mu / (self.rho * BETA1 * half ** 2)
            lo, hi = _sl(dim, a, 0, -1), _sl(dim, a, 1, None)
            for cell, other in ((lo, hi), (hi, lo)):
                face = np.where(~solid[cell] & solid[other], D[cell], 0.0)
                aP[cell] += face
                b[cell] += face * (val if which == "k" else val[cell])
        return aP, b

    # ------------------------------------------------------------------
    def _scalar_axes(self, gamma, which):
        """Face descriptions for k (which='k') or omega on the cell grid."""
        s = self.s
        g = self.g
        dim = self.dim
        axes = []
        for a in range(dim):
            n_a = g.n[a]
            Ua = s.U[a]
            A = self.area[a]
            F = self.rho * Ua[_sl(dim, a, 1, n_a)] * A
            gf = fvm.to_faces(gamma, a, g.xc[a], g.xf[a])[_sl(dim, a, 1, n_a)]
            D = gf * A / g.bshape(np.diff(g.xc[a]), a)
            solid = s.solid
            if solid.any() and n_a > 1:
                # no link to the solid cell: obstacle_wall_terms() adds the wall for each face
                D = np.where(solid[_sl(dim, a, 0, -1)] ^ solid[_sl(dim, a, 1, None)], 0.0, D)
            ends = []
            for end in (0, 1):
                side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
                bc = s.bcs[side]
                Fb = self.rho * (Ua[_sl(dim, a, 0, 1)] if end == 0 else Ua[_sl(dim, a, n_a, n_a + 1)]) * A
                half = (g.dx[a][0] if end == 0 else g.dx[a][-1]) * 0.5
                t = bc["type"]
                if t in NO_SLIP and s.walls is not None and which == "k":
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=0.0))   # wall function: no k flux
                elif t in NO_SLIP:
                    val = 0.0 if which == "k" else self.wall_omega(a, end)
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=self.mu * A / half, val=val))
                elif t == "velocity_inlet":
                    kb, wb = self.side_vals[side]
                    gb = gamma[_sl(dim, a, 0, 1)] if end == 0 else gamma[_sl(dim, a, -1, None)]
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=gb * A / half, val=kb if which == "k" else wb))
                elif t == "pressure_outlet":
                    kb, wb = self.side_vals[side]
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=kb if which == "k" else wb))
                else:  # symmetry
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=0.0))
            axes.append(fvm.AxisFaces(g.xc[a], g.xf[a][1:-1], F, D, ends[0], ends[1], solid))
        return axes

    def update(self):
        s = self.s
        g = self.g
        dim = self.dim
        rho, mu = self.rho, self.mu
        solid = s.solid
        grads = self.velocity_gradients()
        S2 = np.zeros(g.n)
        for i in range(dim):
            for j in range(dim):
                sij = 0.5 * (grads[i][j] + grads[j][i])
                S2 += 2.0 * sij * sij
        S = np.sqrt(S2)
        self.S2 = S2
        k = np.maximum(self.k, self.k_floor)
        w = np.maximum(self.omega, self.w_floor)
        y = self.y
        nu = mu / rho
        gk = [fvm.cell_gradient(k, a, g.xc[a], g.xf[a], solid) for a in range(dim)]
        gw = [fvm.cell_gradient(w, a, g.xc[a], g.xf[a], solid) for a in range(dim)]
        dkdw = sum(gk[a] * gw[a] for a in range(dim))
        cd = 2.0 * rho * SIGMA_W2 / w * dkdw
        cdkw = np.maximum(cd, 1e-10)
        sq = np.sqrt(k)
        arg1 = np.minimum(np.maximum(sq / (BETA_STAR * w * y), 500.0 * nu / (y * y * w)),
                          4.0 * rho * SIGMA_W2 * k / (cdkw * y * y))
        F1 = np.tanh(arg1 ** 4)
        arg2 = np.maximum(2.0 * sq / (BETA_STAR * w * y), 500.0 * nu / (y * y * w))
        F2 = np.tanh(arg2 ** 2)
        self.F1 = F1
        mut = self.mu_t
        # --- k equation
        sigma_k = F1 * SIGMA_K1 + (1 - F1) * SIGMA_K2
        Pk = mut * S2
        Pk_lim = np.minimum(Pk, PROD_LIMIT * BETA_STAR * rho * k * w)
        wall_aP, wall_b = self.obstacle_wall_terms("k")
        if s.walls is not None:
            m_log, P_log = s.walls.log_production()
            Pk_lim = np.where(m_log, P_log, Pk_lim)
            wall_aP, wall_b = np.zeros(g.n), np.zeros(g.n)   # no k flux through obstacle surfaces
        sys_k = fvm.assemble(k, self._scalar_axes(mu + sigma_k * mut, "k"), self.scheme, self.vol,
                             Sc=Pk_lim, Sp=-BETA_STAR * rho * w - wall_aP / self.vol, b_extra=wall_b)
        sys_k.fixed = solid.copy()
        sys_k.fixed_val = np.zeros(g.n)
        rk_num, rk_den = sys_k.residual(k)
        sys_k.relax(self.alpha, k)
        sys_k.apply_fixed()
        k_new = s._solve(sys_k.matrix(), sys_k.b, k, "momentum")
        k_new = np.maximum(k_new, self.k_floor)
        # --- omega equation
        sigma_w = F1 * SIGMA_W1 + (1 - F1) * SIGMA_W2
        alpha = F1 * ALPHA1 + (1 - F1) * ALPHA2
        beta = F1 * BETA1 + (1 - F1) * BETA2
        S2_lim = np.minimum(S2, PROD_LIMIT / A1 * BETA_STAR * w * np.maximum(A1 * w, S * F2))
        cross = 2.0 * (1.0 - F1) * rho * SIGMA_W2 / w * dkdw
        Sc = alpha * rho * S2_lim + np.maximum(cross, 0.0)
        Sp = -beta * rho * w + np.minimum(cross, 0.0) / w
        wall_aP, wall_b = self.obstacle_wall_terms("omega")
        sys_w = fvm.assemble(w, self._scalar_axes(mu + sigma_w * mut, "omega"), self.scheme, self.vol,
                             Sc=Sc, Sp=Sp - wall_aP / self.vol, b_extra=wall_b)
        sys_w.fixed = solid.copy()
        sys_w.fixed_val = self.solid_w.copy()
        if s.walls is not None:
            m_w, w_wall = s.walls.omega_cells()
            sys_w.fixed = sys_w.fixed | m_w
            sys_w.fixed_val = np.where(m_w, w_wall, sys_w.fixed_val)
        rw_num, rw_den = sys_w.residual(w)
        sys_w.relax(self.alpha, w)
        sys_w.apply_fixed()
        w_new = s._solve(sys_w.matrix(), sys_w.b, w, "momentum")
        w_new = np.maximum(w_new, self.w_floor)
        self.k = np.where(solid, 0.0, k_new)
        self.omega = np.where(solid, self.solid_w, w_new)
        # eddy viscosity with the SST limiter
        self.mu_t = np.where(solid, 0.0, rho * A1 * self.k / np.maximum(A1 * self.omega, S * F2))
        return rk_num / max(rk_den, fvm.TINY), rw_num / max(rw_den, fvm.TINY)
