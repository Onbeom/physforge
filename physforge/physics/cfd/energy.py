"""Energy equation (temperature) with conjugate heat transfer and Boussinesq buoyancy.

Steady, constant properties per material:
  fluid:  rho cp u.grad(T) = div((k + cp mu_t / Pr_t) grad T)
  solid:  0 = div(k_s grad T) + q'''
Solid cells (obstacles) are part of the temperature field; the face conductivity between two
cells is the distance-weighted harmonic mean, which is exact for 1D conduction across layers.

Case keys
  model.energy                 true to solve temperature
  material.specific_heat       cp  J/(kg K)
  material.conductivity        k   W/(m K)
  material.thermal_expansion   beta 1/K (buoyancy; with model.gravity)
  model.reference_temperature  T_ref K (buoyancy reference, default = initial temperature)
  initial.temperature          K
  boundaries.<side>.temperature            inlet temperature / outlet backflow temperature (K)
  boundaries.<side>.thermal = {"type": "adiabatic" | "temperature" | "heat_flux" | "convection",
                               "temperature": K, "heat_flux": W/m^2 (into the domain), "h": W/(m^2 K),
                               "t_inf": K}                                (walls)
  geometry.obstacles[i].thermal = {"conductivity": W/(m K), "heat_power": W (W/m in 2D),
                                   "temperature": K (held fixed, optional)}
"""
from __future__ import annotations

import numpy as np

from . import fvm
from .boundary import NO_SLIP
from .grid import AXES

PR_T = 0.85                 # turbulent Prandtl number
DEFAULT_SOLID_K = 237.0     # W/(m K), aluminium
DEFAULT_T = 293.15          # K
THERMAL_BC_TYPES = ("adiabatic", "temperature", "heat_flux", "convection")


def _sl(dim, axis, start, stop):
    idx = [slice(None)] * dim
    idx[axis] = slice(start, stop)
    return tuple(idx)


def wall_thermal(bc: dict) -> dict:
    th = dict(bc.get("thermal") or {})
    th.setdefault("type", "adiabatic")
    return th


class EnergyModel:
    def __init__(self, solver):
        from ...geometry.shapes import voxelize
        self.s = solver
        g = solver.grid
        self.g = g
        self.dim = g.dim
        case = solver.case
        mat = case["material"]
        self.cp = float(mat.get("specific_heat", 1007.0))
        self.k_f = float(mat.get("conductivity", 0.0257))
        self.beta = float(mat.get("thermal_expansion", 0.0))
        if not (self.cp > 0 and self.k_f > 0 and np.isfinite(self.beta)):
            raise ValueError("specific_heat and conductivity must be positive")
        init = case.get("initial", {})
        self.T0 = float(init.get("temperature", DEFAULT_T))
        self.T_ref = float(case.get("model", {}).get("reference_temperature", self.T0))
        self.alpha = float((case.get("solver", {}).get("relaxation") or {}).get("energy", 1.0))
        if not (0.0 < self.alpha <= 1.0):
            raise ValueError("under-relaxation factor for energy must be in (0, 1]")
        self.scheme = case.get("solver", {}).get("energy_scheme", solver.scheme)
        self.vol = g.cell_volumes()
        self.area = []
        for a in range(self.dim):
            A = np.ones([1] * self.dim)
            for b in range(self.dim):
                if b != a:
                    A = A * g.bshape(g.dx[b], b)
            self.area.append(A)
        # per-cell solid properties: later shapes win, holes give the cells back to the fluid
        self.k_solid = np.full(g.n, DEFAULT_SOLID_K)
        self.q_vol = np.zeros(g.n)
        self.fixed = np.zeros(g.n, dtype=bool)
        self.fixed_val = np.zeros(g.n)
        owner = np.full(g.n, -1)
        shapes = case["geometry"].get("obstacles") or []
        masks = []
        for i, sh in enumerate(shapes):
            m = voxelize(g, [dict(sh, mode="solid")])
            masks.append(m)
            if sh.get("mode", "solid") == "hole":
                owner[m] = -1
            else:
                owner[m] = i
        owner[~solver.solid] = -1
        for i, sh in enumerate(shapes):
            cells = owner == i
            if not cells.any():
                continue
            th = sh.get("thermal") or {}
            self.k_solid[cells] = float(th.get("conductivity", DEFAULT_SOLID_K))
            P = float(th.get("heat_power", 0.0))
            if P:
                self.q_vol[cells] = P / float(self.vol[cells].sum())
            if th.get("temperature") is not None:
                self.fixed[cells] = True
                self.fixed_val[cells] = float(th["temperature"])
        self.owner = owner
        self.T = np.full(g.n, self.T0)
        self.T[self.fixed] = self.fixed_val[self.fixed]

    # ------------------------------------------------------------------
    def conductivity(self):
        s = self.s
        k = np.full(self.g.n, self.k_f)
        if s.mu_t is not None:
            k = k + self.cp * s.mu_t / PR_T
        return np.where(s.solid, self.k_solid, k)

    def _faces(self, kc):
        g = self.g
        s = self.s
        dim = self.dim
        rho_cp = s.rho * self.cp
        axes = []
        self._flux_b = []   # boundary heat-flux sources per axis end
        for a in range(dim):
            n_a = g.n[a]
            Ua = s.U[a]
            A = self.area[a]
            F = rho_cp * Ua[_sl(dim, a, 1, n_a)] * A
            if n_a > 1:
                dl = g.bshape(g.dx[a][:-1] * 0.5, a)
                dr = g.bshape(g.dx[a][1:] * 0.5, a)
                kl = kc[_sl(dim, a, 0, -1)]
                kr = kc[_sl(dim, a, 1, None)]
                D = A / (dl / kl + dr / kr)       # series resistance = harmonic mean
            else:
                D = np.zeros(1)
            ends = []
            for end in (0, 1):
                side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
                bc = s.bcs[side]
                Fb = rho_cp * (Ua[_sl(dim, a, 0, 1)] if end == 0 else Ua[_sl(dim, a, n_a, n_a + 1)]) * A
                half = (g.dx[a][0] if end == 0 else g.dx[a][-1]) * 0.5
                kb = kc[_sl(dim, a, 0, 1)] if end == 0 else kc[_sl(dim, a, n_a - 1, n_a)]
                t = bc["type"]
                if t == "velocity_inlet":
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=kb * A / half,
                                                 val=float(bc.get("temperature", self.T0))))
                elif t == "pressure_outlet":
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=float(bc.get("temperature", self.T0))))
                elif t in NO_SLIP:
                    th = wall_thermal(bc)
                    if th["type"] == "temperature":
                        ends.append(fvm.BoundaryFace("value", F=Fb, D=kb * A / half, val=float(th["temperature"])))
                    elif th["type"] == "convection":
                        Db = A / (half / kb + 1.0 / float(th["h"]))
                        ends.append(fvm.BoundaryFace("value", F=Fb, D=Db, val=float(th["t_inf"])))
                    else:
                        ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=0.0))
                        if th["type"] == "heat_flux":
                            self._flux_b.append((a, end, float(th["heat_flux"]) * A))
                else:  # symmetry: no heat crosses
                    ends.append(fvm.BoundaryFace("value", F=Fb, D=0.0, val=0.0))
            axes.append(fvm.AxisFaces(g.xc[a], g.xf[a][1:-1], F, D, ends[0], ends[1], None))
        return axes

    def update(self):
        g = self.g
        dim = self.dim
        kc = self.conductivity()
        axes = self._faces(kc)
        b_extra = self.q_vol * self.vol
        for a, end, qA in self._flux_b:
            sl = _sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, g.n[a] - 1, g.n[a])
            add = np.zeros(g.n)
            add[sl] = np.broadcast_to(qA, add[sl].shape)
            b_extra = b_extra + add
        T = self.T
        sysm = fvm.assemble(T, axes, self.scheme, self.vol, b_extra=b_extra)
        sysm.fixed = self.fixed
        sysm.fixed_val = self.fixed_val
        num, den = sysm.residual(T)
        span = max(float(np.ptp(T)), 1.0)
        den += 1e-3 * span * float(np.abs(sysm.aP[~self.fixed]).sum())
        sysm.relax(self.alpha, T)
        sysm.apply_fixed()
        self.T = self.s._solve(sysm.matrix(), sysm.b, T, "momentum")
        self.k_cells = kc
        return num / max(den, fvm.TINY)

    def buoyancy(self, d: int, comp) -> np.ndarray:
        """Boussinesq force on the staggered CVs of component d: -rho beta (T - T_ref) g_d V."""
        s = self.s
        if self.beta == 0.0 or s.gravity[d] == 0.0:
            return 0.0
        Tf = fvm.to_faces(self.T, d, self.g.xc[d], self.g.xf[d])
        return -s.rho * self.beta * (Tf - self.T_ref) * s.gravity[d] * comp.vol


# ----------------------------------------------------------------------------- post-processing
def wall_heat(res) -> dict:
    """Heat entering the fluid through each no-slip side: W (W/m in 2D) and mean flux W/m^2."""
    if getattr(res, "temperature", None) is None:
        return {}
    g = res.grid
    dim = g.dim
    T = res.temperature
    kc = res.k_cells
    out = {}
    for a in range(dim):
        A = np.ones([1] * dim)
        for b in range(dim):
            if b != a:
                A = A * g.bshape(g.dx[b], b)
        for end in (0, 1):
            side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
            bc = res.bcs[side]
            if bc["type"] not in NO_SLIP:
                continue
            sl = _sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, g.n[a] - 1, g.n[a])
            half = (g.dx[a][0] if end == 0 else g.dx[a][-1]) * 0.5
            TP = T[sl]
            k = kc[sl]
            th = wall_thermal(bc)
            if th["type"] == "temperature":
                q = k * (float(th["temperature"]) - TP) / half
            elif th["type"] == "convection":
                q = (float(th["t_inf"]) - TP) / (half / k + 1.0 / float(th["h"]))
            elif th["type"] == "heat_flux":
                q = np.full(TP.shape, float(th["heat_flux"]))
            else:
                q = np.zeros(TP.shape)
            Ab = np.broadcast_to(A, TP.shape)
            Tw = np.full(TP.shape, float(th["temperature"])) if th["type"] == "temperature" else TP + q * half / k
            qa = q * Ab
            out[side] = {"q": q, "T_wall": Tw, "heat_rate": float(qa.sum()),
                         "mean_heat_flux": float(qa.sum() / Ab.sum()), "mean_wall_temperature": float(Tw.mean())}
    return out


def heat_summary(res) -> dict | None:
    """Heat through walls and enthalpy carried through open sides (JSON-friendly)."""
    if getattr(res, "temperature", None) is None:
        return None
    out = {"walls": {s: {k: v for k, v in d.items() if k in ("heat_rate", "mean_heat_flux", "mean_wall_temperature")}
                     for s, d in wall_heat(res).items()}}
    g = res.grid
    dim = g.dim
    flows = {}
    cond = {}
    T_in = getattr(res, "temperature_default", None)   # what the solver uses when a side gives no T
    T_in = DEFAULT_T if T_in is None else float(T_in)
    for a in range(dim):
        A = np.ones([1] * dim)
        for b in range(dim):
            if b != a:
                A = A * g.bshape(g.dx[b], b)
        for end in (0, 1):
            side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
            bc = res.bcs[side]
            if bc["type"] not in ("velocity_inlet", "pressure_outlet"):
                continue
            n = res.U[a].shape[a]
            u = res.U[a][_sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, n - 1, n)]
            Tc = res.temperature[_sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, g.n[a] - 1, g.n[a])]
            out_flux = (u if end == 1 else -u) * np.broadcast_to(A, u.shape)
            Tb = np.where(out_flux > 0, Tc, float(bc.get("temperature", T_in)))
            flows[side] = float((res.rho * res.cp * out_flux * Tb).sum())
            kc = getattr(res, "k_cells", None)
            if bc["type"] == "velocity_inlet" and kc is not None:
                # the inlet temperature is a fixed value half a cell away: heat also conducts through it
                kb = kc[_sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, g.n[a] - 1, g.n[a])]
                half = 0.5 * (g.dx[a][0] if end == 0 else g.dx[a][-1])
                T_b = float(bc.get("temperature", T_in))
                cond[side] = float((kb * np.broadcast_to(A, Tc.shape) * (Tc - T_b) / half).sum())
    out["enthalpy_outflow"] = flows   # W relative to 0 K; differences between sides are the heat carried away
    out["conduction_outflow"] = cond  # W conducted out through inlets (fixed inflow temperature)
    solids = res.temperature[res.solid]
    out["temperature_min"] = float(res.temperature.min())
    out["temperature_max"] = float(res.temperature.max())
    if solids.size:
        out["solid_temperature_max"] = float(solids.max())
    return out


def bulk_temperature(res, axis: int, index: int) -> float:
    """Mixing-cup temperature on the cell plane ``index`` normal to ``axis``."""
    g = res.grid
    dim = g.dim
    U = res.U[axis]
    u = 0.5 * (U[_sl(dim, axis, index, index + 1)] + U[_sl(dim, axis, index + 1, index + 2)])
    T = res.temperature[_sl(dim, axis, index, index + 1)]
    A = np.ones([1] * dim)
    for b in range(dim):
        if b != axis:
            A = A * g.bshape(g.dx[b], b)
    w = u * np.broadcast_to(A, u.shape)
    return float((w * T).sum() / w.sum())
