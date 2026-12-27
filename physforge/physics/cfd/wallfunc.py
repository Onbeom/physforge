"""Automatic near-wall treatment for k-omega SST (case key ``model.wall_treatment = "automatic"``).

For every fluid cell next to a no-slip surface (box walls and obstacle faces) the friction
velocity blends the viscous-sublayer and log-law values,

    u_vis = sqrt(nu U / y),  u_log = U / (ln(y+)/kappa + B),  u_tau = (u_vis^4 + u_log^4)^(1/4),

with y the distance of the cell centre from the wall and U the tangential speed relative to the
wall. The wall shear stress rho u_tau^2 enters the momentum equations through an effective wall
viscosity mu_w = rho u_tau^2 y / U; omega in the wall cell is sqrt(omega_vis^2 + omega_log^2) with
omega_vis = 6 nu/(beta1 y^2) and omega_log = u_tau/(sqrt(beta*) kappa y); k has no flux through the
wall and, in the log layer (y+ > 11), its production is tau_w u_tau/(kappa y).
On a fine mesh (y+ ~ 1) this reduces to the wall-resolved treatment.
"""
from __future__ import annotations

import numpy as np

from .boundary import NO_SLIP
from .grid import AXES

KAPPA = 0.41
B_LOG = 5.2
YPLUS_LOG = 11.06
WALL_TREATMENTS = ("resolved", "automatic")


def _sl(dim, axis, start, stop):
    idx = [slice(None)] * dim
    idx[axis] = slice(start, stop)
    return tuple(idx)


def friction_velocity(U, y, nu, iterations=10):
    u_vis = np.sqrt(nu * U / y)
    ut = u_vis.copy()
    for _ in range(iterations):
        yp = np.maximum(ut * y / nu, 1.0)
        u_log = U / (np.log(yp) / KAPPA + B_LOG)
        ut = (u_vis ** 4 + u_log ** 4) ** 0.25
    return ut


class WallModel:
    """Wall cells and their wall-function values, refreshed once per outer iteration."""

    def __init__(self, solver):
        self.s = solver
        g = solver.grid
        dim = g.dim
        solid = solver.solid
        self.entries = []   # (key, axis, mask (n), wall velocity (dim))
        for a in range(dim):
            for end in (0, 1):
                side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
                bc = solver.bcs[side]
                if bc["type"] not in NO_SLIP:
                    continue
                m = np.zeros(g.n, dtype=bool)
                m[_sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, g.n[a] - 1, g.n[a])] = True
                m &= ~solid
                vel = np.array(bc.get("velocity", [0.0] * dim) if bc["type"] == "moving_wall" else [0.0] * dim,
                               dtype=float)
                self.entries.append((("box", side), a, m, vel))
            if solid.any() and g.n[a] > 1:
                lo, hi = _sl(dim, a, 0, -1), _sl(dim, a, 1, None)
                m_hi = np.zeros(g.n, dtype=bool)    # wall on the high side of the cell
                m_hi[lo] = ~solid[lo] & solid[hi]
                m_lo = np.zeros(g.n, dtype=bool)    # wall on the low side of the cell
                m_lo[hi] = ~solid[hi] & solid[lo]
                self.entries.append((("obs", a, "hi"), a, m_hi, np.zeros(dim)))
                self.entries.append((("obs", a, "lo"), a, m_lo, np.zeros(dim)))
        self.half = [np.broadcast_to(g.bshape(g.dx[a] * 0.5, a), g.n) for a in range(dim)]
        self.mu_w = {key: np.full(g.n, solver.mu) for key, *_ in self.entries}
        self.u_tau = {key: np.zeros(g.n) for key, *_ in self.entries}
        self.y_plus = {key: np.zeros(g.n) for key, *_ in self.entries}
        self.cell_velocity = None   # optional stored cell velocities (results read from a file)

    def update(self):
        s = self.s
        g = s.grid
        dim = g.dim
        nu = s.mu / s.rho
        if self.cell_velocity is not None:
            uc = self.cell_velocity
        else:
            uc = [0.5 * (u[_sl(dim, d, 0, -1)] + u[_sl(dim, d, 1, None)]) for d, u in enumerate(s.U)]
        for key, a, m, vel in self.entries:
            if not m.any():
                continue
            U = np.sqrt(sum((uc[c] - vel[c]) ** 2 for c in range(dim) if c != a))[m]
            y = self.half[a][m]
            Uc = np.maximum(U, 1e-30)
            ut = friction_velocity(Uc, y, nu)
            mw = np.full(g.n, s.mu)
            mw[m] = np.maximum(s.rho * ut ** 2 * y / Uc, s.mu)
            self.mu_w[key] = mw
            u_tau = np.zeros(g.n)
            u_tau[m] = ut
            self.u_tau[key] = u_tau
            yp = np.zeros(g.n)
            yp[m] = ut * y / nu
            self.y_plus[key] = yp

    # --- for the momentum equations -------------------------------------------
    def box_mu(self, side):
        return self.mu_w.get(("box", side))

    def obstacle_mu(self, a, where):
        return self.mu_w.get(("obs", a, where))

    # --- for the SST equations --------------------------------------------------
    def omega_cells(self):
        """(mask, omega) for all wall cells: blended sublayer / log-layer omega (largest over walls)."""
        from .turbulence import BETA1, BETA_STAR
        s = self.s
        g = s.grid
        nu = s.mu / s.rho
        mask = np.zeros(g.n, dtype=bool)
        w = np.zeros(g.n)
        for key, a, m, _vel in self.entries:
            if not m.any():
                continue
            y = self.half[a][m]
            ut = self.u_tau[key][m]
            w_vis = 6.0 * nu / (BETA1 * y * y)
            w_log = ut / (np.sqrt(BETA_STAR) * KAPPA * y)
            w[m] = np.maximum(w[m], np.sqrt(w_vis ** 2 + w_log ** 2))
            mask |= m
        return mask, w

    def log_production(self):
        """(mask, P) with P = tau_w u_tau / (kappa y) in wall cells inside the log layer."""
        s = self.s
        g = s.grid
        mask = np.zeros(g.n, dtype=bool)
        P = np.zeros(g.n)
        for key, a, m, _vel in self.entries:
            yp = self.y_plus[key]
            sel = m & (yp > YPLUS_LOG)
            if not sel.any():
                continue
            ut = self.u_tau[key][sel]
            y = self.half[a][sel]
            P[sel] = np.maximum(P[sel], s.rho * ut ** 3 / (KAPPA * y))
            mask |= sel
        return mask, P
