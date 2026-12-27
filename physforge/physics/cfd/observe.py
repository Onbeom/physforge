"""What instruments in a flow would show, for the inverse problem (core/identify.py). docs/IDENTIFY_FORMAT.md, 5."""
from __future__ import annotations

import numpy as np
from scipy.interpolate import RegularGridInterpolator

from ...core.case import CaseError
from . import post
from .grid import AXES

UNITS = {"viscosity": "Pa*s", "density": "kg/m^3", "specific_heat": "J/(kg*K)", "conductivity": "W/(m*K)", "thermal_expansion": "1/K",
         "speed": "m/s", "velocity": "m/s", "pressure": "Pa", "temperature": "K", "heat_flux": "W/m^2", "h": "W/(m^2*K)", "t_inf": "K", "heat_power": "W",
         "turbulence_intensity": "", "viscosity_ratio": "", "gravity": "m/s^2"}


def parameters(case: dict) -> dict:
    """path -> (value, unit) of the numbers a flow measurement may be asked for."""
    out = {}

    def add(path, node):
        for k, v in (node or {}).items():
            if k not in UNITS:
                continue
            if isinstance(v, list):
                out.update({f"{path}.{k}[{i}]": (float(x), UNITS[k]) for i, x in enumerate(v)})
            elif isinstance(v, (int, float)) and not isinstance(v, bool):
                out[f"{path}.{k}"] = (float(v), UNITS[k])
    add("material", case.get("material"))
    for side, bc in (case.get("boundaries") or {}).items():
        add(f"boundaries.{side}", bc)
        add(f"boundaries.{side}.thermal", bc.get("thermal"))
    for i, ob in enumerate((case.get("geometry") or {}).get("obstacles") or []):
        add(f"geometry.obstacles[{i}].thermal", ob.get("thermal"))
    return out


class Probe:
    """Values between the cell centres of a solved flow."""

    def __init__(self, res):
        self.res, self.grid = res, res.grid
        self._made: dict = {}

    def place(self, spec, what, key="position", solid=False) -> np.ndarray:
        g = self.grid
        try:
            p = np.asarray(spec.get(key), float)
        except (TypeError, ValueError):
            p = np.empty(0)
        if p.shape != (g.dim,) or not np.all(np.isfinite(p)):
            raise CaseError(f"{what}: {key} 에 좌표 {g.dim}개를 적어 주세요 ({spec.get(key)!r})")
        lo, hi = np.array([x[0] for x in g.xf]), np.array([x[-1] for x in g.xf])
        if np.any(p < lo - 1e-9 * (hi - lo)) or np.any(p > hi + 1e-9 * (hi - lo)):
            raise CaseError(f"{what}: {key} {p.tolist()} 은 계산 영역 밖입니다")
        cell = tuple(min(int(np.searchsorted(g.xf[a], p[a], side="right")) - 1, g.n[a] - 1) for a in range(g.dim))
        if not solid and self.res.solid[cell]:
            raise CaseError(f"{what}: {key} {p.tolist()} 은 물체 안입니다")
        return p

    def _field(self, key, make):
        if key not in self._made:
            axes, values = make()
            self._made[key] = RegularGridInterpolator(tuple(axes), values, bounds_error=False, fill_value=None)
        return self._made[key]

    def _component(self, d):
        """A velocity component where it is calculated, with the values on the sides of the domain added."""
        g, r = self.grid, self.res
        if r.cell_U is not None:                            # a result file without face velocities
            return g.xc, r.cell_U[d]
        axes, v = [g.xf[a] if a == d else g.xc[a] for a in range(g.dim)], r.U[d]
        for a in range(g.dim):
            if a != d:
                low, high = (post._tangential_value(r.bcs, f"{AXES[a]}{end}", d, np.take(v, [i], axis=a)) for end, i in (("min", 0), ("max", -1)))
                v = np.concatenate([low, v, high], axis=a)
                axes[a] = np.concatenate([[g.xf[a][0]], g.xc[a], [g.xf[a][-1]]])
        return axes, v

    def velocity(self, p, axis=None) -> float:
        dims = range(self.grid.dim) if axis is None else [axis]
        v = [float(self._field(("u", d), lambda d=d: self._component(d))(p)[0]) for d in dims]
        return v[0] if axis is not None else float(np.linalg.norm(v))

    def pressure(self, p) -> float:
        """Cells inside obstacles have no pressure: the value comes from the fluid cells around the point."""
        fluid = (~self.res.solid).astype(float)
        weight = float(self._field("fluid", lambda: (self.grid.xc, fluid))(p)[0])
        if self.res.solid.any() and weight < 0.999:
            q = np.array([np.clip(p[a], self.grid.xc[a][0], self.grid.xc[a][-1]) for a in range(self.grid.dim)])
            return float(self._field("p*", lambda: (self.grid.xc, self.res.p * fluid))(q)[0]) / float(self._field("fluid", None)(q)[0])
        return float(self._field("p", lambda: (self.grid.xc, self.res.p))(p)[0])

    def temperature(self, p) -> float:
        return float(self._field("T", lambda: (self.grid.xc, self.res.temperature))(p)[0])


def observe(case, res, segment) -> dict:
    out, probe, summary = {}, Probe(res), post.summary(res)
    dim = res.grid.dim
    for c in segment.outputs:
        q, spec, what = c.quantity, c.spec, f"{segment.id} · {c.key}"
        if c.t is not None:
            raise CaseError(f"{what}: 정상 유동 계산은 시간 기록이 아니라 segments[].values 의 값 하나씩을 받습니다")

        def axis():
            if spec.get("axis") not in tuple(AXES[:dim]):
                raise CaseError(f"{what}: axis 는 {', '.join(AXES[:dim])} 중 하나여야 합니다")
            return AXES.index(spec["axis"])

        def side(among, kind):
            if spec.get("target") not in among:
                raise CaseError(f"{what}: target 은 {kind} 중 하나여야 합니다: {', '.join(among) or '없음'}")
            return among[spec["target"]]
        if q in ("temperature", "heat_rate", "wall_temperature", "max_temperature") and res.temperature is None:
            raise CaseError(f"{what}: 온도를 계산하지 않는 조건입니다 (model.energy)")
        if q == "velocity":
            v = probe.velocity(probe.place(spec, what), axis() if spec.get("axis") else None)
        elif q == "pressure":
            v = probe.pressure(probe.place(spec, what))
            if spec.get("reference") is not None:
                v -= probe.pressure(probe.place(spec, what, "reference"))
        elif q == "temperature":
            v = probe.temperature(probe.place(spec, what, solid=True))
        elif q == "pressure_drop":
            if "pressure_drop" not in summary:
                raise CaseError(f"{what}: 입구와 출구가 있어야 합니다")
            v = summary["pressure_drop"]
        elif q == "force":
            if spec.get("target") in (None, "obstacles"):
                if summary["obstacles"] is None:
                    raise CaseError(f"{what}: 물체가 없습니다")
                v = summary["obstacles"]["force_total"][axis()]
            else:
                v = side(summary["walls"], "벽")["force_total"][axis()]
        elif q in ("mass_flow", "volume_flow"):
            v = side(summary["mass_flow"], "입구와 출구") / (res.rho if q == "volume_flow" else 1.0)
        elif q in ("heat_rate", "wall_temperature"):
            v = side(summary["heat"]["walls"], "벽")["heat_rate" if q == "heat_rate" else "mean_wall_temperature"]
        elif q == "max_temperature":
            v = summary["heat"]["temperature_max"]
        else:
            continue
        out[c.key] = (None, v)
    return out
