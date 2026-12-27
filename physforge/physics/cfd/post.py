"""Post-processing of a solved flow: cell fields, wall loads, mass flow, sampling.

2D results are per unit depth (1 m in z): forces in N/m, mass flow in kg/(s*m).
"""
from __future__ import annotations

import numpy as np

from . import fvm
from .boundary import NO_SLIP
from .grid import AXES


def _sl(dim, axis, start, stop):
    idx = [slice(None)] * dim
    idx[axis] = slice(start, stop)
    return tuple(idx)


def cell_velocity(res) -> list:
    if res.cell_U is not None:  # read from a file without face velocities: the stored cell values are exact
        return res.cell_U
    dim = res.grid.dim
    return [0.5 * (u[_sl(dim, d, 0, -1)] + u[_sl(dim, d, 1, None)]) for d, u in enumerate(res.U)]


def speed(res) -> np.ndarray:
    return np.sqrt(sum(c * c for c in cell_velocity(res)))


def _tangential_value(bcs, side, comp, edge):
    bc = bcs[side]
    t = bc["type"]
    if t in ("wall", "velocity_inlet"):
        return np.zeros_like(edge)
    if t == "moving_wall":
        return np.full_like(edge, float(bc["velocity"][comp]))
    return edge.copy()


def velocity_gradients(grid, U, bcs, solid=None):
    """grad[i][j] = d u_i / d x_j at cell centres, using the values on walls and obstacle surfaces."""
    dim = grid.dim
    grads = [[None] * dim for _ in range(dim)]
    for i in range(dim):
        Ui = U[i]
        Uc = 0.5 * (Ui[_sl(dim, i, 0, -1)] + Ui[_sl(dim, i, 1, None)])
        for j in range(dim):
            if i == j:
                grads[i][j] = (Ui[_sl(dim, i, 1, None)] - Ui[_sl(dim, i, 0, -1)]) / grid.bshape(grid.dx[i], i)
                continue
            lo = _tangential_value(bcs, f"{AXES[j]}min", i, Uc[_sl(dim, j, 0, 1)])
            hi = _tangential_value(bcs, f"{AXES[j]}max", i, Uc[_sl(dim, j, -1, None)])
            grads[i][j] = fvm.cell_gradient(Uc, j, grid.xc[j], grid.xf[j], solid, lo, hi, wall=0.0)
    return grads


def vorticity(res):
    """2D: omega_z (1/s). 3D: vorticity magnitude (1/s)."""
    if res.stored_vorticity is not None:
        return res.stored_vorticity
    g = velocity_gradients(res.grid, res.U, res.bcs, res.solid)
    if res.grid.dim == 2:
        w = g[1][0] - g[0][1]
    else:
        wx = g[2][1] - g[1][2]
        wy = g[0][2] - g[2][0]
        wz = g[1][0] - g[0][1]
        w = np.sqrt(wx * wx + wy * wy + wz * wz)
    return np.where(res.solid, 0.0, w)


def mu_eff(res):
    if res.mu_t is None:
        return np.full(res.grid.n, res.mu)
    return res.mu + res.mu_t


def wall_data(res) -> dict:
    """Per no-slip side: face centres, areas, pressure, shear and integrated forces."""
    grid = res.grid
    dim = grid.dim
    uc = cell_velocity(res)
    out = {}
    for a in range(dim):
        for end in (0, 1):
            side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
            bc = res.bcs[side]
            if bc["type"] not in NO_SLIP:
                continue
            sl = _sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, grid.n[a] - 1, grid.n[a])
            half = (grid.dx[a][0] if end == 0 else grid.dx[a][-1]) * 0.5
            area = np.ones([1] * dim)
            for b in range(dim):
                if b != a:
                    area = area * grid.bshape(grid.dx[b], b)
            area = np.broadcast_to(area, res.p[sl].shape)
            p = res.p[sl]
            mu_w = res.mu  # wall-resolved: eddy viscosity vanishes at the wall
            wm = getattr(res, "wall_mu", None)
            if wm and ("box", side) in wm:          # wall functions: effective wall viscosity per cell
                mu_w = wm[("box", side)][sl]
            shear = []
            for c in range(dim):
                if c == a:
                    shear.append(np.zeros_like(p))
                    continue
                uw = float(bc["velocity"][c]) if bc["type"] == "moving_wall" else 0.0
                shear.append(mu_w * (uc[c][sl] - uw) / half)
            solid = res.solid[sl]
            mask = ~solid
            n_out = np.zeros(dim)
            n_out[a] = -1.0 if end == 0 else 1.0
            fp = np.array([float((p * area * n_out[c])[mask].sum()) for c in range(dim)])
            fv = np.array([float((shear[c] * area)[mask].sum()) for c in range(dim)])
            tau_mag = np.sqrt(sum(s * s for s in shear))
            utau = np.sqrt(tau_mag / res.rho)
            yplus = utau * half * res.rho / res.mu
            coords = []
            for b in range(dim):
                if b == a:
                    coords.append(np.full(p.shape, grid.xf[a][0] if end == 0 else grid.xf[a][-1]))
                else:
                    coords.append(np.broadcast_to(grid.bshape(grid.xc[b], b), p.shape))
            out[side] = {
                "axis": a, "normal_out": n_out.tolist(), "coords": coords, "area": np.array(area),
                "pressure": p, "shear": shear, "yplus": yplus, "mask": mask,
                "force_pressure": fp.tolist(), "force_viscous": fv.tolist(),
                "force_total": (fp + fv).tolist(),
                "mean_shear": float(tau_mag[mask].mean()) if mask.any() else 0.0,
                "max_yplus": float(yplus[mask].max()) if mask.any() else 0.0,
            }
    return out


def obstacle_surface(res) -> list:
    """Faces between fluid and obstacle cells, one entry per direction: centres, areas, outward normal
    (from the fluid into the obstacle), pressure and shear stress of the fluid on the obstacle."""
    grid = res.grid
    dim = grid.dim
    uc = cell_velocity(res)
    me = np.full(grid.n, res.mu)  # wall-resolved: the eddy viscosity vanishes at the surface
    wm = getattr(res, "wall_mu", None) or {}
    s = res.solid
    out = []
    for a in range(dim):
        area = np.ones([1] * dim)
        for b in range(dim):
            if b != a:
                area = area * grid.bshape(grid.dx[b], b)
        # fluid cell at index i, solid at i+1 -> obstacle face normal +a seen from fluid
        for direction in (+1, -1):
            low, high = _sl(dim, a, 0, -1), _sl(dim, a, 1, None)
            cell, other = (low, high) if direction > 0 else (high, low)
            fluid = ~s[cell] & s[other]
            if not fluid.any():
                continue

            def pick(v):
                return np.broadcast_to(v, res.p.shape)[cell][fluid]
            face = grid.xf[a][1:-1]  # inner faces, one between every two cells
            coords = [np.broadcast_to(grid.bshape(face if b == a else grid.xc[b], b), fluid.shape)[fluid] for b in range(dim)]
            mw = wm.get(("obs", a, "hi" if direction > 0 else "lo"), me)
            half = 0.5 * pick(grid.bshape(grid.dx[a], a))
            shear = [np.zeros(int(fluid.sum())) if c == a else pick(mw) * pick(uc[c]) / half for c in range(dim)]
            normal = np.zeros(dim)
            normal[a] = direction
            out.append({"axis": a, "normal": normal, "coords": coords, "area": pick(area), "pressure": pick(res.p), "shear": shear})
    return out


def obstacle_forces(res) -> dict | None:
    """Total pressure and viscous force exerted by the fluid on all obstacles."""
    if not res.solid.any():
        return None
    fp = np.zeros(res.grid.dim)
    fv = np.zeros(res.grid.dim)
    for f in obstacle_surface(res):
        fp += f["normal"] * float((f["pressure"] * f["area"]).sum())
        fv += [float((t * f["area"]).sum()) for t in f["shear"]]
    return {"force_pressure": fp.tolist(), "force_viscous": fv.tolist(), "force_total": (fp + fv).tolist()}


def mass_flow(res) -> dict:
    """Mass flow through each open side, kg/s (kg/(s*m) in 2D); positive = leaving the domain."""
    if res.stored_mass_flow is not None:
        return dict(res.stored_mass_flow)
    grid = res.grid
    dim = grid.dim
    out = {}
    for a in range(dim):
        area = np.ones([1] * dim)
        for b in range(dim):
            if b != a:
                area = area * grid.bshape(grid.dx[b], b)
        for end in (0, 1):
            side = f"{AXES[a]}{'min' if end == 0 else 'max'}"
            if res.bcs[side]["type"] not in ("velocity_inlet", "pressure_outlet"):
                continue
            n = res.U[a].shape[a]
            sl = _sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, n - 1, n)
            flux = res.rho * res.U[a][sl] * area
            sign = -1.0 if end == 0 else 1.0
            out[side] = float(sign * flux.sum())
    return out


def boundary_pressure(res, side) -> np.ndarray:
    """Pressure on the boundary faces of a side.

    Pressure outlets return the prescribed value; other sides extrapolate linearly
    from the first two cell layers (one layer only: the cell value).
    """
    grid = res.grid
    dim = grid.dim
    a = AXES.index(side[0])
    end = 0 if side.endswith("min") else 1
    n = grid.n[a]
    first = _sl(dim, a, 0, 1) if end == 0 else _sl(dim, a, n - 1, n)
    p1 = res.p[first]
    bc = res.bcs.get(side, {})
    if bc.get("type") == "pressure_outlet":
        return np.full(p1.shape, float(bc.get("pressure", 0.0)))
    if n < 2:
        return p1.copy()
    second = _sl(dim, a, 1, 2) if end == 0 else _sl(dim, a, n - 2, n - 1)
    p2 = res.p[second]
    if end == 0:
        xb, x1, x2 = grid.xf[a][0], grid.xc[a][0], grid.xc[a][1]
    else:
        xb, x1, x2 = grid.xf[a][-1], grid.xc[a][-1], grid.xc[a][-2]
    pb = p1 + (p1 - p2) * (xb - x1) / (x1 - x2)
    ok = ~res.solid[second]
    return np.where(ok, pb, p1)


def side_average_pressure(res, side) -> float:
    grid = res.grid
    a = AXES.index(side[0])
    end = 0 if side.endswith("min") else 1
    sl = _sl(grid.dim, a, 0, 1) if end == 0 else _sl(grid.dim, a, grid.n[a] - 1, grid.n[a])
    area = np.ones([1] * grid.dim)
    for b in range(grid.dim):
        if b != a:
            area = area * grid.bshape(grid.dx[b], b)
    area = np.broadcast_to(area, res.p[sl].shape)
    m = ~res.solid[sl]
    if not m.any():
        return 0.0
    pb = boundary_pressure(res, side)
    return float((pb * area)[m].sum() / area[m].sum())


def sample_line(res, values: np.ndarray, p0, p1, n=101):
    """Linear interpolation of a cell field along a straight line."""
    from scipy.interpolate import RegularGridInterpolator
    grid = res.grid
    interp = RegularGridInterpolator(tuple(grid.xc), values, bounds_error=False, fill_value=None)
    t = np.linspace(0.0, 1.0, n)
    pts = np.outer(1 - t, np.asarray(p0, float)) + np.outer(t, np.asarray(p1, float))
    return pts, interp(pts)


def summary(res) -> dict:
    sp = speed(res)
    fluid = ~res.solid
    out = {
        "iterations": res.iterations,
        "converged": bool(res.converged),
        "stopped": bool(res.stopped),
        "diverged": bool(res.diverged),
        "elapsed_s": round(res.elapsed_s, 3),
        "max_speed": float(sp[fluid].max()) if fluid.any() else 0.0,
        "pressure_min": float(res.p[fluid].min()) if fluid.any() else 0.0,
        "pressure_max": float(res.p[fluid].max()) if fluid.any() else 0.0,
        "mass_flow": mass_flow(res),
        "walls": {s: {k: v for k, v in d.items() if k in ("force_pressure", "force_viscous", "force_total",
                                                           "mean_shear", "max_yplus")}
                  for s, d in wall_data(res).items()},
        "obstacles": obstacle_forces(res),
        "heat": _heat(res),
        "final_residuals": {k: v for k, v in (res.history[-1] if res.history else {}).items() if k != "iteration"},
    }
    inlets = [s for s, bc in res.bcs.items() if bc["type"] == "velocity_inlet"]
    outlets = [s for s, bc in res.bcs.items() if bc["type"] == "pressure_outlet"]
    if inlets and outlets:
        out["pressure_drop"] = float(np.mean([side_average_pressure(res, s) for s in inlets])
                                     - np.mean([side_average_pressure(res, s) for s in outlets]))
    return out


def _heat(res):
    from .energy import heat_summary
    return heat_summary(res)
