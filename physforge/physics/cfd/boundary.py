"""Boundary-condition definitions for the box domain.

Each side of the box ("xmin", "xmax", "ymin", "ymax" and in 3D "zmin",
"zmax") carries exactly one condition. Velocities are SI (m/s), pressures
are gauge pressures in Pa relative to the operating/reference pressure.
"""
from __future__ import annotations

import numpy as np

from .grid import AXES

BC_TYPES = ("velocity_inlet", "pressure_outlet", "wall", "moving_wall", "symmetry")
NO_SLIP = ("wall", "moving_wall")
INLET_PROFILES = ("uniform", "parabolic", "power_1_7")

# Default inlet turbulence: 5 % intensity and turbulent/laminar viscosity ratio 10
# (common commercial-solver defaults; see MECHANICS.md, marked estimated).
DEFAULT_INTENSITY = 0.05
DEFAULT_VISC_RATIO = 10.0


def side_names(dim: int) -> list[str]:
    return [f"{AXES[a]}{e}" for a in range(dim) for e in ("min", "max")]


def side_axis(side: str) -> tuple[int, int]:
    """Return (axis, end) with end 0 for 'min', 1 for 'max'."""
    return AXES.index(side[0]), (0 if side.endswith("min") else 1)


def inward_sign(side: str) -> float:
    return 1.0 if side.endswith("min") else -1.0


def normalise_bcs(raw: dict, dim: int) -> dict:
    out = {}
    for s in side_names(dim):
        bc = dict(raw.get(s, {"type": "wall"}))
        t = bc.get("type", "wall")
        if t not in BC_TYPES:
            raise ValueError(f"{s}: unknown boundary type '{t}'")
        if t == "velocity_inlet":
            bc.setdefault("speed", 1.0)
            bc.setdefault("profile", "uniform")
            bc.setdefault("turbulence_intensity", DEFAULT_INTENSITY)
            bc.setdefault("viscosity_ratio", DEFAULT_VISC_RATIO)
        elif t == "pressure_outlet":
            bc.setdefault("pressure", 0.0)
            bc.setdefault("turbulence_intensity", DEFAULT_INTENSITY)
            bc.setdefault("viscosity_ratio", DEFAULT_VISC_RATIO)
        elif t == "moving_wall":
            v = list(bc.get("velocity", [0.0] * dim))
            v = (v + [0.0] * dim)[:dim]
            ax, _ = side_axis(s)
            v[ax] = 0.0  # a wall cannot move through itself
            bc["velocity"] = v
        out[s] = bc
    return out


def inlet_profile(grid, side: str, bcs: dict, coords: dict) -> np.ndarray:
    """Shape factor of the inlet profile (mean value 1 over the side).

    coords maps each transverse axis to the 1-D coordinates where the profile is
    wanted; the result broadcasts over the transverse axes. The profile knows
    which neighbouring sides are no-slip walls, so a half channel with a
    symmetry plane gets a one-sided profile.
    """
    bc = bcs[side]
    kind = bc.get("profile", "uniform")
    a_n, _ = side_axis(side)
    shape_factor = np.ones([1] * grid.dim)
    if kind == "uniform":
        return shape_factor
    for b in range(grid.dim):
        if b == a_n:
            continue
        lo_wall = bcs[f"{AXES[b]}min"]["type"] in NO_SLIP
        hi_wall = bcs[f"{AXES[b]}max"]["type"] in NO_SLIP
        if not (lo_wall or hi_wall):
            continue
        L = grid.size[b]
        s = (np.asarray(coords[b], dtype=float) - grid.origin[b]) / L
        if lo_wall and hi_wall:
            w = np.minimum(s, 1.0 - s) * 2.0
        elif lo_wall:
            w = s
        else:
            w = 1.0 - s
        w = np.clip(w, 0.0, 1.0)
        if kind == "parabolic":
            f = (2.0 * w - w * w) * 1.5          # mean of 2w-w^2 over [0,1] = 2/3
        elif kind == "power_1_7":
            f = w ** (1.0 / 7.0) * (8.0 / 7.0)   # mean of w^(1/7) = 7/8
        else:
            raise ValueError(f"unknown inlet profile '{kind}'")
        shape_factor = shape_factor * grid.bshape(f, b)
    return shape_factor


def inlet_turbulence(bc: dict, speed: float, rho: float, mu: float) -> tuple[float, float]:
    """k [m^2/s^2] and omega [1/s] from intensity and viscosity ratio."""
    I = float(bc.get("turbulence_intensity", DEFAULT_INTENSITY))
    ratio = float(bc.get("viscosity_ratio", DEFAULT_VISC_RATIO))
    k = max(1.5 * (abs(speed) * I) ** 2, 1e-12)
    omega = rho * k / (mu * max(ratio, 1e-6))
    return k, omega
