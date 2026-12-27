"""Result export for external programs (e.g. a C++ robot simulator).

Format "physforge.result" version 1.2.0 (1.0.0 + temperature + obstacle surfaces), described in docs/RESULT_FORMAT.md.
Files written for a case named NAME:

  NAME.result.json     full result: metadata, grid, cell fields, face velocities, derived loads
  NAME.cells.csv       one row per cell (x fastest), '#' metadata lines on top
  NAME.walls.csv       one row per wall boundary face: pressure, shear stress, y+
  NAME.obstacles.csv   one row per face of an obstacle: pressure and shear stress on it
  NAME.residuals.csv   convergence history
  NAME.case.json       the exact case that produced the result
"""
from __future__ import annotations

import datetime as _dt
import json
from pathlib import Path

import numpy as np

from ... import __version__
from ...core.case import result_name, safe_name, save_case
from . import post
from .grid import AXES

RESULT_FORMAT = "physforge.result"
RESULT_FORMAT_VERSION = "1.2.0"   # 1.1: temperature, heat flux; 1.2: NAME.obstacles.csv (both additive)

UNITS = {
    "system": "SI",
    "length": "m",
    "velocity": "m/s",
    "pressure": "Pa (gauge, relative to the operating pressure; closed domains: relative to the reference cell)",
    "density": "kg/m^3",
    "dynamic_viscosity": "Pa*s",
    "k": "m^2/s^2",
    "omega": "1/s",
    "nu_t": "m^2/s",
    "vorticity": "1/s",
    "temperature": "K",
    "heat_flux": "W/m^2 (positive = into the fluid)",
    "heat_rate": "W (3D) or W/m per unit depth (2D)",
    "wall_shear_stress": "Pa",
    "force": "N (3D) or N/m per unit depth (2D)",
    "mass_flow": "kg/s (3D) or kg/(s*m) per unit depth (2D)",
}


def coordinate_system(grid) -> dict:
    return {
        "type": "cartesian",
        "handedness": "right",
        "axes": list(AXES[: grid.dim]),
        "origin": grid.origin,
        "description": ("x to the right, y up" + (", z toward the viewer" if grid.dim == 3 else
                        "; 2D results are per unit depth in z")),
        "domain_min": grid.origin,
        "domain_max": [o + s for o, s in zip(grid.origin, grid.size)],
    }


def _flat(a: np.ndarray) -> list:
    """Flatten with x varying fastest (index = i + nx*j + nx*ny*k) and 9 significant digits.

    Non-finite numbers (a diverged run) become null so the file stays standard JSON.
    """
    return [float(f"{v:.9g}") if np.isfinite(v) else None for v in np.asarray(a, dtype=float).ravel(order="F")]


def _strict(obj):
    """Replace NaN/Infinity anywhere in a JSON-able structure by None."""
    if isinstance(obj, float):
        return obj if np.isfinite(obj) else None
    if isinstance(obj, (np.floating,)):
        return float(obj) if np.isfinite(obj) else None
    if isinstance(obj, (np.integer,)):
        return int(obj)
    if isinstance(obj, dict):
        return {k: _strict(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_strict(v) for v in obj]
    return obj


def _fields(res) -> dict:
    uc = post.cell_velocity(res)
    names = ["u", "v", "w"][: res.grid.dim]
    f = {n: uc[i] for i, n in enumerate(names)}
    f["p"] = res.p
    f["speed"] = post.speed(res)
    f["vorticity"] = post.vorticity(res)
    if res.k is not None:
        f["k"] = res.k
        f["omega"] = res.omega
        f["nu_t"] = res.mu_t / res.rho
    if getattr(res, "temperature", None) is not None:
        f["T"] = res.temperature
    return f


FIELD_INFO = {
    "u": ("m/s", "x component of velocity at the cell centre"),
    "v": ("m/s", "y component of velocity at the cell centre"),
    "w": ("m/s", "z component of velocity at the cell centre"),
    "p": ("Pa", "gauge static pressure at the cell centre"),
    "speed": ("m/s", "velocity magnitude"),
    "vorticity": ("1/s", "2D: z-vorticity dv/dx - du/dy; 3D: vorticity magnitude"),
    "k": ("m^2/s^2", "turbulent kinetic energy"),
    "omega": ("1/s", "specific dissipation rate"),
    "nu_t": ("m^2/s", "turbulent (eddy) kinematic viscosity"),
    "T": ("K", "temperature (fluid and solid cells; energy equation)"),
    "solid": ("-", "1 = cell inside an obstacle (velocity, pressure, k and nu_t are 0 there; omega holds the wall value), 0 = fluid"),
}


def export_result(case: dict, res, out_dir, formats=("json", "csv"), name: str | None = None,
                  include_faces: bool = True) -> list[Path]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    name = safe_name(result_name(name, case))
    grid = res.grid
    dim = grid.dim
    fields = _fields(res)
    summ = post.summary(res)
    created = _dt.datetime.now(_dt.timezone.utc).isoformat(timespec="seconds")
    written = []
    files = {}
    if "csv" in formats:
        files.update({"cells_csv": f"{name}.cells.csv", "walls_csv": f"{name}.walls.csv",
                      "residuals_csv": f"{name}.residuals.csv"})
        if res.solid.any():
            files["obstacles_csv"] = f"{name}.obstacles.csv"
    files["case_json"] = f"{name}.case.json"
    meta = {
        "format": RESULT_FORMAT,
        "format_version": RESULT_FORMAT_VERSION,
        "generator": {"name": "PhysForge", "version": __version__, "module": "cfd",
                      "method": "finite volume, staggered Cartesian grid, " + str(case.get("solver", {}).get("algorithm", "SIMPLE"))},
        "created_utc": created,
        "case_name": case.get("name", name),
        "units": UNITS,
        "coordinate_system": coordinate_system(grid),
    }
    grid_info = {
        "type": "structured_cartesian",
        "dimension": dim,
        "cells": list(grid.n),
        "cell_count": grid.ncells,
        "origin": grid.origin,
        "size": grid.size,
        "index_order": "x fastest: index = i + nx*j" + (" + nx*ny*k" if dim == 3 else ""),
        "grading": grid.grading,
    }
    for a in range(dim):
        grid_info[f"{AXES[a]}_faces"] = [float(f"{v:.12g}") for v in grid.xf[a]]
        grid_info[f"{AXES[a]}_centers"] = [float(f"{v:.12g}") for v in grid.xc[a]]

    if "json" in formats:
        doc = dict(meta)
        doc["grid"] = grid_info
        doc["physics"] = {
            "model": "incompressible, steady, Newtonian",
            "turbulence": res.turbulence,
            "density": res.rho,
            "dynamic_viscosity": res.mu,
            "gravity": case.get("model", {}).get("gravity", [0.0] * dim),
            "boundaries": res.bcs,
            "obstacles": case.get("geometry", {}).get("obstacles", []),
        }
        doc["convergence"] = {
            "converged": bool(res.converged),
            "iterations": res.iterations,
            "tolerance": case.get("solver", {}).get("tolerance"),
            "final_residuals": summ["final_residuals"],
            "residual_definition": (
                "momentum: sum|r| / (sum|aP*phi| + 1e-3*U_ref*sum(aP)); k, omega: sum|r| / sum|aP*phi|; continuity: "
                "sum|mass imbalance| / max(largest of the first 5 iterations, 1e-6*rho*U_ref*V^((d-1)/d))"),
        }
        doc["fields"] = {
            "location": "cell_center",
            "info": {k: {"unit": FIELD_INFO[k][0], "description": FIELD_INFO[k][1]}
                     for k in list(fields) + ["solid"]},
            "solid": [int(v) for v in res.solid.ravel(order="F")],
        }
        for k, v in fields.items():
            doc["fields"][k] = _flat(v)
        if include_faces and res.cell_U is None:  # rebuilt faces are approximate: never export them as exact
            doc["face_velocity"] = {
                "description": ("exact staggered-grid face velocities; component d lives on faces normal to "
                                "axis d; shape has one more entry along that axis; x fastest ordering"),
            }
            for d in range(dim):
                key = f"{AXES[d]}_faces_{['u', 'v', 'w'][d]}"
                doc["face_velocity"][key] = {"shape": list(res.U[d].shape), "values": _flat(res.U[d])}
        wm = getattr(res, "wall_mu", None)
        if wm:
            doc["wall_functions"] = {
                "description": ("effective wall viscosity mu_w (Pa s) of the automatic wall treatment in the wall "
                                "cells next to each wall; cells = flat cell indices (x fastest), other cells use "
                                "the molecular viscosity"),
                "walls": [_wall_entry(key, arr, res.mu) for key, arr in wm.items()],
            }
        doc["derived"] = {
            "summary": {k: summ[k] for k in ("max_speed", "pressure_min", "pressure_max", "elapsed_s")},
            "pressure_drop": summ.get("pressure_drop"),
            "mass_flow": summ["mass_flow"],
            "walls": summ["walls"],
            "obstacles": summ["obstacles"],
        }
        if summ.get("heat"):
            doc["derived"]["heat"] = summ["heat"]
        doc["files"] = files
        doc["case"] = case
        p = out / f"{name}.result.json"
        p.write_text(json.dumps(_strict(doc), ensure_ascii=False, separators=(",", ":"), allow_nan=False),
                     encoding="utf-8")
        written.append(p)

    if "csv" in formats:
        written += _write_csvs(out, name, meta, grid, res, fields)
    written.append(save_case(case, out / f"{name}.case.json"))
    return written


def _wall_entry(key, arr, mu) -> dict:
    """JSON form of one wall-function viscosity array: ("box", side) or ("obs", axis, "hi"/"lo")."""
    flat = np.asarray(arr, dtype=float).ravel(order="F")
    sel = np.flatnonzero(flat != mu)
    if key[0] == "box":
        out = {"wall": "box", "side": key[1]}
    else:
        out = {"wall": "obstacle", "axis": int(key[1]), "where": key[2]}
    out["cells"] = sel.tolist()
    out["mu_w"] = _flat(flat[sel])
    return out


def _header(meta, grid, kind) -> str:
    dim = grid.dim
    lines = [
        f"# format={RESULT_FORMAT}.{kind}",
        f"# format_version={RESULT_FORMAT_VERSION}",
        f"# generator=PhysForge {meta['generator']['version']}",
        f"# created_utc={meta['created_utc']}",
        f"# case_name={meta['case_name']}",
        "# units=SI; coordinates m; velocity m/s; pressure Pa (gauge); shear Pa; k m^2/s^2; omega 1/s; nu_t m^2/s; "
        "T K; q_wall W/m^2",
        "# coordinate_system=cartesian right-handed; x right, y up" + ("; z toward viewer" if dim == 3 else "; 2D per unit depth"),
        f"# origin={','.join(f'{v:.9g}' for v in grid.origin)}",
        f"# size={','.join(f'{v:.9g}' for v in grid.size)}",
        f"# grid=structured_cartesian; dimension={dim}; cells={','.join(str(v) for v in grid.n)}",
        "# order=x fastest (index = i + nx*j" + (" + nx*ny*k)" if dim == 3 else ")"),
    ]
    return "\n".join(lines) + "\n"


def _write_csvs(out: Path, name, meta, grid, res, fields) -> list[Path]:
    dim = grid.dim
    written = []
    # cells
    idx = np.indices(grid.n)
    centres = grid.cell_centres()
    cols = [("ix", idx[0]), ("iy", idx[1])] + ([("iz", idx[2])] if dim == 3 else [])
    cols += [(AXES[a], centres[a]) for a in range(dim)]
    cols += [(k, v) for k, v in fields.items()]
    cols += [("solid", res.solid.astype(int))]
    data = np.stack([np.asarray(c, dtype=float).ravel(order="F") for _, c in cols], axis=1)
    int_cols = {"ix", "iy", "iz", "solid"}
    fmt = ["%d" if n in int_cols else "%.9g" for n, _ in cols]
    p = out / f"{name}.cells.csv"
    with p.open("w", encoding="utf-8", newline="") as fh:
        fh.write(_header(meta, grid, "cells"))
        fh.write(",".join(n for n, _ in cols) + "\n")
        np.savetxt(fh, data, delimiter=",", fmt=fmt)
    written.append(p)
    # walls
    p = out / f"{name}.walls.csv"
    with p.open("w", encoding="utf-8", newline="") as fh:
        fh.write(_header(meta, grid, "walls"))
        hdr = ["side"] + list(AXES[:dim]) + ["area"] + [f"n{AXES[a]}" for a in range(dim)] + ["pressure"] + \
              [f"tau_{AXES[a]}" for a in range(dim)] + ["yplus"]
        from .energy import wall_heat
        heat = wall_heat(res)
        if heat:
            hdr += ["T_wall", "q_wall"]
        fh.write(",".join(hdr) + "\n")
        for side, wd in post.wall_data(res).items():
            m = wd["mask"].ravel(order="F")
            arrs = [np.asarray(c, dtype=float).ravel(order="F")[m] for c in wd["coords"]]
            arrs.append(np.asarray(wd["area"], dtype=float).ravel(order="F")[m])
            nrows = len(arrs[0])
            for a in range(dim):
                arrs.append(np.full(nrows, wd["normal_out"][a]))
            arrs.append(wd["pressure"].ravel(order="F")[m])
            arrs += [np.asarray(s, dtype=float).ravel(order="F")[m] for s in wd["shear"]]
            arrs.append(wd["yplus"].ravel(order="F")[m])
            if heat:
                hs = heat[side]
                arrs.append(np.asarray(hs["T_wall"], dtype=float).ravel(order="F")[m])
                arrs.append(np.asarray(hs["q"], dtype=float).ravel(order="F")[m])
            block = np.stack(arrs, axis=1)
            for row in block:
                fh.write(side + "," + ",".join(f"{v:.9g}" for v in row) + "\n")
    written.append(p)
    # obstacles: what a structural calculation of the obstacle needs
    if res.solid.any():
        p = out / f"{name}.obstacles.csv"
        with p.open("w", encoding="utf-8", newline="") as fh:
            fh.write(_header(meta, grid, "obstacles"))
            fh.write(",".join([*AXES[:dim], "area", *(f"n{a}" for a in AXES[:dim]), "pressure", *(f"tau_{a}" for a in AXES[:dim])]) + "\n")
            for f in post.obstacle_surface(res):
                normal = [np.full(len(f["area"]), v) for v in f["normal"]]
                np.savetxt(fh, np.column_stack([*f["coords"], f["area"], *normal, f["pressure"], *f["shear"]]), delimiter=",", fmt="%.9g")
        written.append(p)
    # residuals
    p = out / f"{name}.residuals.csv"
    names = res.residual_names
    with p.open("w", encoding="utf-8", newline="") as fh:
        fh.write(_header(meta, grid, "residuals"))
        fh.write("iteration," + ",".join(names) + "\n")
        for rec in res.history:
            fh.write(str(rec["iteration"]) + "," + ",".join(f"{rec.get(n, float('nan')):.6e}" for n in names) + "\n")
    written.append(p)
    return written
