"""Read a 'physforge.result' JSON file back into a SolveResult (for viewing and re-export)."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .boundary import normalise_bcs
from .export import RESULT_FORMAT
from .grid import AXES
from .solver import SolveResult, build_grid


def _unflat(values, shape):
    return np.asarray(values, dtype=float).reshape(shape, order="F")


def load_result(path) -> SolveResult:
    p = Path(path)
    doc = json.loads(p.read_text(encoding="utf-8"))
    if doc.get("format") != RESULT_FORMAT:
        raise ValueError(f"{p.name}: 결과 파일이 아닙니다 (format={doc.get('format')})")
    major = str(doc.get("format_version", "1")).split(".")[0]
    if major != "1":
        raise ValueError(f"{p.name}: 지원하지 않는 결과 형식 버전 {doc.get('format_version')}")
    case = doc["case"]
    grid = build_grid(case)
    n = tuple(grid.n)
    dim = grid.dim
    fields = doc["fields"]
    fv = doc.get("face_velocity")
    U = []
    rebuilt = False
    for d in range(dim):
        key = f"{AXES[d]}_faces_{['u', 'v', 'w'][d]}"
        if fv and key in fv:
            U.append(_unflat(fv[key]["values"], tuple(fv[key]["shape"])))
        else:  # rebuild face values from cell centres (approximate) when faces were not exported
            rebuilt = True
            c = _unflat(fields[["u", "v", "w"][d]], n)
            pad = [(0, 0)] * dim
            pad[d] = (1, 1)
            cp = np.pad(c, pad, mode="edge")
            sl0 = [slice(None)] * dim
            sl1 = [slice(None)] * dim
            sl0[d] = slice(0, -1)
            sl1[d] = slice(1, None)
            U.append(0.5 * (cp[tuple(sl0)] + cp[tuple(sl1)]))
    phys = doc.get("physics", {})
    rho = float(phys.get("density", case["material"]["density"]))
    mu = float(phys.get("dynamic_viscosity", case["material"]["viscosity"]))
    k = _unflat(fields["k"], n) if "k" in fields else None
    om = _unflat(fields["omega"], n) if "omega" in fields else None
    mut = _unflat(fields["nu_t"], n) * rho if "nu_t" in fields else None
    conv = doc.get("convergence", {})
    T = _unflat(fields["T"], n) if "T" in fields else None
    names = ["continuity"] + [f"{AXES[d]}-velocity" for d in range(dim)] + (["k", "omega"] if k is not None else [])         + (["energy"] if T is not None else [])
    history = _read_residuals(p, names)
    if not history and conv.get("final_residuals"):
        rec = {"iteration": conv.get("iterations", 0)}
        rec.update(conv["final_residuals"])
        history = [rec]
    res = SolveResult(
        grid=grid, U=U, p=_unflat(fields["p"], n), solid=_unflat(fields["solid"], n).astype(bool),
        rho=rho, mu=mu, bcs=normalise_bcs(case["boundaries"], dim),
        turbulence=phys.get("turbulence", "laminar"), k=k, omega=om, mu_t=mut, history=history,
        iterations=int(conv.get("iterations", 0)), converged=bool(conv.get("converged", False)),
        elapsed_s=float(doc.get("derived", {}).get("summary", {}).get("elapsed_s", 0.0)), residual_names=names,
    )
    if rebuilt:  # keep the exact stored values; averaging the rebuilt faces again would smooth them
        res.cell_U = [_unflat(fields[["u", "v", "w"][d]], n) for d in range(dim)]
        res.stored_vorticity = _unflat(fields["vorticity"], n) if "vorticity" in fields else None
        res.stored_mass_flow = doc.get("derived", {}).get("mass_flow")
    if T is not None:
        from .energy import EnergyModel  # noqa: F401  (properties for heat post-processing)
        res.temperature = T
        res.cp = float(case["material"].get("specific_heat", 1007.0))
        res.temperature_default = float(case.get("initial", {}).get("temperature", 293.15))
        res.k_cells = _conductivity_from_case(case, grid, res)
    res.wall_mu = _wall_mu(doc, case, res)
    res.case = case
    return res


def _wall_mu(doc, case, res):
    """Wall-function viscosity: the stored values, else recomputed from the stored velocities (older files)."""
    n = tuple(res.grid.n)
    wf = doc.get("wall_functions")
    if wf:
        out = {}
        for w in wf.get("walls", []):
            key = ("box", w["side"]) if w["wall"] == "box" else ("obs", int(w["axis"]), w["where"])
            arr = np.full(int(np.prod(n)), res.mu)
            arr[np.asarray(w["cells"], dtype=int)] = np.asarray(w["mu_w"], dtype=float)
            out[key] = arr.reshape(n, order="F")
        return out
    model = case.get("model", {})
    if model.get("turbulence") != "k-omega-sst" or model.get("wall_treatment") != "automatic":
        return None
    from types import SimpleNamespace
    from .wallfunc import WallModel
    shim = SimpleNamespace(grid=res.grid, solid=res.solid, bcs=res.bcs, mu=res.mu, rho=res.rho,
                           U=res.U if res.cell_U is None else None)
    wm = WallModel(shim)
    if res.cell_U is not None:   # rebuilt faces: the stored cell values are the exact ones
        wm.cell_velocity = res.cell_U
    wm.update()
    return {k: v.copy() for k, v in wm.mu_w.items()}


def _conductivity_from_case(case, grid, res):
    """Molecular conductivity per cell (eddy part from nu_t when present) for heat post-processing."""
    from .energy import DEFAULT_SOLID_K, PR_T
    from ...geometry.shapes import voxelize
    kf = float(case["material"].get("conductivity", 0.0257))
    k = np.full(grid.n, kf)
    if res.mu_t is not None:
        k = k + res.cp * res.mu_t / PR_T
    ks = np.full(grid.n, DEFAULT_SOLID_K)
    for sh in case["geometry"].get("obstacles") or []:
        m = voxelize(grid, [dict(sh, mode="solid")])
        if sh.get("mode", "solid") != "hole":
            ks[m] = float((sh.get("thermal") or {}).get("conductivity", DEFAULT_SOLID_K))
    return np.where(res.solid, ks, k)


def _read_residuals(json_path: Path, names):
    stem = json_path.name[: -len(".result.json")] if json_path.name.endswith(".result.json") else json_path.stem
    csv = json_path.with_name(f"{stem}.residuals.csv")
    if not csv.exists():
        return []
    hist = []
    header = None
    for line in csv.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#"):
            continue
        parts = line.split(",")
        if header is None:
            header = parts
            continue
        rec = {"iteration": int(parts[0])}
        for h, v in zip(header[1:], parts[1:]):
            try:
                rec[h] = float(v)
            except ValueError:
                pass
        hist.append(rec)
    return hist
