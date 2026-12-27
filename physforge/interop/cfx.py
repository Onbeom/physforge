"""CFX interoperability through CFX's own command-line tools and open formats.

Settings: CCL text from ``*.out`` / ``*.ccl`` directly, or from ``*.def`` / ``*.res`` with
``cfx5cmds -read -definition <file> -text <out.ccl>`` (installed with CFX).
Results: ``cfx5export -ensight -ascii`` writes EnSight Gold (an open format) which is read here
and sampled onto a PhysForge grid for viewing, export and comparison.
Export: a CCL physics file for CFX-Pre (see ``case_to_ccl``).
"""
from __future__ import annotations

import ast
import glob
import math
import operator
import os
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np


class CFXError(ValueError):
    pass


# ----------------------------------------------------------------------------- tools
def find_cfx_bin() -> Path | None:
    env = os.environ.get("PHYSFORGE_CFX_BIN")
    if env and Path(env, "cfx5cmds.exe").exists():
        return Path(env)
    import shutil
    on_path = shutil.which("cfx5cmds") or shutil.which("cfx5cmds.exe")
    if on_path:
        return Path(on_path).parent
    pats = []
    for drive in ("C:", "D:", "E:"):   # <vendor folder>/[<edition>/]v<release>/CFX/bin
        pats += [f"{drive}/Program Files/*/v*/CFX/bin", f"{drive}/Program Files/*/*/v*/CFX/bin",
                 f"{drive}/*/v*/CFX/bin", f"{drive}/*/*/v*/CFX/bin"]
    hits = []
    for p in pats:
        hits += [Path(h) for h in glob.glob(p) if Path(h, "cfx5cmds.exe").exists()]
    return sorted(hits)[-1] if hits else None


def _run(tool: str, args, timeout=900):
    b = find_cfx_bin()
    if b is None:
        raise CFXError("CFX 가 설치된 위치를 찾지 못했습니다. 환경 변수 PHYSFORGE_CFX_BIN 에 CFX\\bin 폴더를 적어 주세요.")
    r = subprocess.run([str(b / tool)] + [str(a) for a in args], capture_output=True, timeout=timeout,
                       creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if r.returncode != 0:
        msg = (r.stdout + r.stderr).decode("utf-8", "replace")[-600:]
        raise CFXError(f"{tool} 실행 실패: {msg}")
    return r


# ----------------------------------------------------------------------------- CCL
def ccl_text_from_file(path) -> str:
    p = Path(path)
    ext = p.suffix.lower()
    if ext in (".ccl", ".out", ".txt"):
        return p.read_text(encoding="utf-8", errors="ignore")
    if ext in (".def", ".res", ".mdef", ".bak"):
        out = Path(tempfile.mkdtemp(prefix="physforge_cfx_")) / (p.stem + ".ccl")
        _run("cfx5cmds.exe", ["-read", "-definition", p, "-text", out])
        return out.read_text(encoding="utf-8", errors="ignore")
    if ext == ".cfx":
        guess = [p.with_name(p.stem.replace("_pre", "_def") + ".def"), p.with_suffix(".def")]
        for g in guess:
            if g.exists():
                return ccl_text_from_file(g)
        raise CFXError("CFX-Pre 케이스(.cfx)는 직접 읽지 않습니다. CFX-Pre 에서 'Write Solver Input File'(.def)을 "
                       "만들거나 계산 결과(.res)·솔버 기록(.out)을 가져오세요.")
    raise CFXError(f"CFX 설정 파일이 아닙니다: {p.name}")


def parse_ccl(text: str) -> dict:
    """Nested dict of the LIBRARY / FLOW / ... blocks (keys like 'BOUNDARY: inlet')."""
    lines = [ln.rstrip() for ln in text.splitlines()]
    # join continuation lines ending with a backslash
    joined, buf = [], ""
    for ln in lines:
        if ln.endswith("\\"):
            buf += ln[:-1] + " "
            continue
        joined.append(buf + ln)
        buf = ""
    root: dict = {}
    stack = [root]
    started = False
    for ln in joined:
        s = ln.strip()
        if not s or s.startswith("#") or s.startswith("+") or s.startswith("|"):
            continue
        if not started:
            if re.match(r"^(LIBRARY|FLOW|COMMAND FILE|EXECUTION CONTROL|SIMULATION CONTROL)\s*:", s):
                started = True
            else:
                continue
        if s == "END" or s.startswith("END "):
            if len(stack) > 1:
                stack.pop()
            if len(stack) == 1:
                started = False
            continue
        m = re.match(r"^([A-Z][A-Z0-9 _/\-]*)(:\s*(.*))?$", s)
        if m and (s.endswith(":") or (m.group(2) and "=" not in s)):
            key = m.group(1).strip() + (": " + m.group(3).strip() if m.group(3) else "")
            child: dict = {}
            stack[-1][key] = child
            stack.append(child)
            continue
        if "=" in s:
            k, v = s.split("=", 1)
            stack[-1][k.strip()] = v.strip()
    return root


def _find(d: dict, prefix: str) -> list:
    return [(k, v) for k, v in d.items() if isinstance(v, dict) and k.split(":")[0].strip() == prefix]


def _first(d: dict, prefix: str) -> dict:
    hits = _find(d, prefix)
    return hits[0][1] if hits else {}


# ----------------------------------------------------------------------------- CEL expressions
_OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv,
        ast.Pow: operator.pow, ast.USub: operator.neg, ast.UAdd: operator.pos}
_FUNCS = {"sin": math.sin, "cos": math.cos, "tan": math.tan, "sqrt": math.sqrt, "exp": math.exp, "log": math.log,
          "abs": abs, "min": min, "max": max}


# SI factor of each unit name (CFX unit strings: names separated by spaces, powers as ^n)
UNIT_SI = {
    "": 1.0, "m": 1.0, "cm": 1e-2, "mm": 1e-3, "um": 1e-6, "micron": 1e-6, "km": 1e3, "in": 0.0254, "ft": 0.3048,
    "yd": 0.9144, "mile": 1609.344,
    "s": 1.0, "ms": 1e-3, "min": 60.0, "h": 3600.0, "hr": 3600.0, "day": 86400.0,
    "kg": 1.0, "g": 1e-3, "tonne": 1e3, "lb": 0.45359237, "lbm": 0.45359237, "slug": 14.5939029,
    "N": 1.0, "kN": 1e3, "dyne": 1e-5, "lbf": 4.4482216152605,
    "Pa": 1.0, "hPa": 1e2, "kPa": 1e3, "MPa": 1e6, "GPa": 1e9, "bar": 1e5, "mbar": 1e2, "atm": 101325.0,
    "psi": 6894.757293168361, "torr": 133.32236842105263, "mmHg": 133.322387415,
    "J": 1.0, "kJ": 1e3, "MJ": 1e6, "cal": 4.184, "kcal": 4184.0, "BTU": 1055.05585262,
    "W": 1.0, "kW": 1e3, "MW": 1e6, "hp": 745.69987158227,
    "K": 1.0, "C": 1.0, "F": 5.0 / 9.0, "R": 5.0 / 9.0,
    "mol": 1.0, "kmol": 1e3, "L": 1e-3, "l": 1e-3,
    "P": 0.1, "cP": 1e-3, "poise": 0.1,
    "rad": 1.0, "radian": 1.0, "degree": math.pi / 180.0, "deg": math.pi / 180.0, "rev": 2 * math.pi,
    "Hz": 1.0, "rpm": 2 * math.pi / 60.0,
}
# absolute temperature scales: K = (value + offset) * factor
TEMPERATURE_SCALES = {"K": (0.0, 1.0), "C": (273.15, 1.0), "F": (459.67, 5.0 / 9.0), "R": (0.0, 5.0 / 9.0)}
_NUM = r"(?<![\w.])((?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)"


def unit_factor(unit: str):
    """SI factor of a CFX unit string such as 'm s^-1' or 'W m^-2 K^-1' (None if unknown).

    Temperature units inside a compound unit are differences (1 C = 1 K, 1 F = 5/9 K)."""
    f = 1.0
    for tok in unit.split():
        name, _, power = tok.partition("^")
        if name not in UNIT_SI:
            return None
        try:
            e = float(power.strip("()")) if power else 1.0
        except ValueError:
            return None
        f *= UNIT_SI[name] ** e
    return f


def to_si(value: float, unit: str):
    """A CFX quantity in SI. A lone temperature unit is an absolute temperature: 25 [C] = 298.15 K."""
    u = unit.strip()
    if u in TEMPERATURE_SCALES:
        off, fac = TEMPERATURE_SCALES[u]
        return (value + off) * fac
    f = unit_factor(u)
    return None if f is None else value * f


def _units_to_si(expr: str):
    """Expression text with every 'number [unit]' replaced by its SI value (None: unknown unit)."""
    bad = []

    def num_unit(m):
        v = to_si(float(m.group(1)), m.group(2))
        if v is None:
            bad.append(m.group(2))
            return m.group(0)
        return f"({v!r})"

    def neg_unit(m):   # a leading minus belongs to the quantity: -25 [C] = 248.15 K
        v = to_si(-float(m.group(2)), m.group(3))
        if v is None:
            bad.append(m.group(3))
            return m.group(0)
        return f"{m.group(1)}({v!r})"

    e = re.sub(r"(^\s*|[(,*/+\-^=]\s*)-\s*" + _NUM + r"\s*\[([^\]]*)\]", neg_unit, expr)
    e = re.sub(_NUM + r"\s*\[([^\]]*)\]", num_unit, e)

    def bare(m):   # unit after a name or bracket: a factor only
        f = unit_factor(m.group(1).strip())
        if f is None:
            bad.append(m.group(1))
            return m.group(0)
        return f"*({f!r})"

    e = re.sub(r"\[([^\]]*)\]", bare, e)
    return None if bad else e


def eval_cel(expr: str, names: dict, depth=0):
    """Numeric value (SI units) of a simple CEL expression; None if not numeric or a unit is unknown."""
    if depth > 20:
        return None
    e = _units_to_si(expr)
    if e is None:
        return None
    e = e.replace("^", "**").strip()
    if not e or "@" in e or "(" in e and re.search(r"[a-zA-Z_]+\(\)", e):
        return None

    def ev(node):
        if isinstance(node, ast.Expression):
            return ev(node.body)
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)):
            return float(node.value)
        if isinstance(node, ast.BinOp) and type(node.op) in _OPS:
            return _OPS[type(node.op)](ev(node.left), ev(node.right))
        if isinstance(node, ast.UnaryOp) and type(node.op) in _OPS:
            return _OPS[type(node.op)](ev(node.operand))
        if isinstance(node, ast.Name):
            if node.id == "pi":
                return math.pi
            if node.id in names:
                v = eval_cel(names[node.id], names, depth + 1)
                if v is None:
                    raise ValueError(node.id)
                return v
            raise ValueError(node.id)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in _FUNCS:
            return _FUNCS[node.func.id](*[ev(a) for a in node.args])
        raise ValueError("unsupported")

    try:
        return float(ev(ast.parse(e, mode="eval")))
    except (ValueError, SyntaxError, ZeroDivisionError, TypeError, OverflowError):
        return None


# ----------------------------------------------------------------------------- CCL -> case
TURB_MAP = {"SST": "k-omega-sst", "Laminar": "laminar", "None (Laminar)": "laminar", "k epsilon": "k-omega-sst",
            "k omega": "k-omega-sst", "BSL": "k-omega-sst"}


def ccl_to_case(ccl: dict, name="cfx_import", extents=None):
    """PhysForge case + notes (Korean) from parsed CCL. Geometry: domain from ``extents`` if given."""
    notes = []
    lib = _first(ccl, "LIBRARY")
    exprs = _first(_first(lib, "CEL"), "EXPRESSIONS")
    flows = _find(ccl, "FLOW")
    if not flows:
        raise CFXError("CCL 에서 FLOW 블록을 찾지 못했습니다")
    flow = flows[0][1]
    domain = _first(flow, "DOMAIN")
    fluid_def = _first(domain, "FLUID DEFINITION")
    mat_name = fluid_def.get("Material", "")
    mats = {k.split(":", 1)[1].strip(): v for k, v in _find(lib, "MATERIAL")}
    props = _first(mats.get(mat_name, {}), "PROPERTIES")
    rho = eval_cel(_first(props, "EQUATION OF STATE").get("Density", ""), exprs)
    mu = eval_cel(_first(props, "DYNAMIC VISCOSITY").get("Dynamic Viscosity", ""), exprs)
    cp = eval_cel(_first(props, "SPECIFIC HEAT CAPACITY").get("Specific Heat Capacity", ""), exprs)
    k = eval_cel(_first(props, "THERMAL CONDUCTIVITY").get("Thermal Conductivity", ""), exprs)
    beta = eval_cel(_first(props, "THERMAL EXPANSIVITY").get("Thermal Expansivity", ""), exprs)
    if rho is None or mu is None:
        notes.append(f"재료 '{mat_name}' 의 밀도·점성을 CCL 에서 찾지 못해 공기 값을 넣었습니다.")
    material = {"name": "custom", "density": rho or 1.225, "viscosity": mu or 1.7894e-05}
    if cp:
        material["specific_heat"] = cp
    if k:
        material["conductivity"] = k
    if beta:
        material["thermal_expansion"] = beta
    models = _first(domain, "FLUID MODELS")
    tm = _first(models, "TURBULENCE MODEL").get("Option", "Laminar")
    turbulence = TURB_MAP.get(tm, "k-omega-sst")
    if tm not in ("SST", "Laminar", "None (Laminar)"):
        notes.append(f"난류 모델 '{tm}' 은(는) 없어서 k-ω SST 로 바꿨습니다.")
    wf = _first(models, "TURBULENT WALL FUNCTIONS").get("Option", "Automatic")
    heat = _first(models, "HEAT TRANSFER MODEL")
    energy = heat.get("Option", "None") in ("Thermal Energy", "Total Energy")
    T_iso = eval_cel(heat.get("Fluid Temperature", ""), exprs)
    if heat.get("Option") == "Total Energy":
        notes.append("Total Energy(압축성 에너지)는 비압축성 온도식으로 계산합니다.")
    solver = _first(flow, "SOLVER CONTROL")
    conv = _first(solver, "CONVERGENCE CONTROL")
    crit = _first(solver, "CONVERGENCE CRITERIA")
    max_it = eval_cel(conv.get("Maximum Number of Iterations", ""), exprs)
    notes.append(f"CFX 수렴 기준 {crit.get('Residual Type', 'RMS')} {crit.get('Residual Target', '?')} 은 정의가 달라 "
                 "PhysForge 기본값(정규화 잔차 1e-5)을 썼습니다.")
    gravity = [0.0, 0.0, 0.0]
    buoy = _first(_first(domain, "DOMAIN MODELS"), "BUOYANCY MODEL")
    if buoy.get("Option") == "Buoyant":
        gravity = [eval_cel(buoy.get(f"Gravity {c} Component", "0"), exprs) or 0.0 for c in "XYZ"]
    boundaries = []
    for key, bc in _find(domain, "BOUNDARY"):
        bname = key.split(":", 1)[1].strip()
        btype = bc.get("Boundary Type", "")
        cond = _first(bc, "BOUNDARY CONDITIONS")
        mm = _first(cond, "MASS AND MOMENTUM")
        item = {"name": bname, "type": btype, "option": mm.get("Option", ""), "location": bc.get("Location", "")}
        if btype == "INLET":
            sp = eval_cel(mm.get("Normal Speed", ""), exprs)
            if sp is None and any(f"{c} Velocity" in mm for c in "UVW"):   # Cartesian components
                vel = [eval_cel(mm.get(f"{c} Velocity", "0 [m s^-1]"), exprs) for c in "UVW"]
                sp = float(np.linalg.norm(vel)) if all(v is not None for v in vel) else None
            item["speed"] = sp
            tt = _first(cond, "HEAT TRANSFER").get("Static Temperature")
            item["temperature"] = eval_cel(tt or "", exprs)
            ti = _first(cond, "TURBULENCE").get("Option", "")
            item["intensity"] = {"Low Intensity and Eddy Viscosity Ratio": 0.01,
                                 "Medium Intensity and Eddy Viscosity Ratio": 0.05,
                                 "High Intensity and Eddy Viscosity Ratio": 0.10}.get(ti)
            fi = eval_cel(_first(cond, "TURBULENCE").get("Fractional Intensity", ""), exprs)
            if fi is not None:
                item["intensity"] = fi
            evr = eval_cel(_first(cond, "TURBULENCE").get("Eddy Viscosity Ratio", ""), exprs)
            if evr is not None:
                item["viscosity_ratio"] = evr
        elif btype in ("OUTLET", "OPENING"):
            item["pressure"] = eval_cel(mm.get("Relative Pressure", "0"), exprs) or 0.0
        elif btype == "WALL":
            item["slip"] = mm.get("Option", "No Slip Wall") not in ("No Slip Wall", "")
            wv = _first(mm, "WALL VELOCITY")
            if wv:
                vel = [eval_cel(wv.get(f"Wall {c}", "0"), exprs) for c in "UVW"]
                if all(v is not None for v in vel) and any(vel):
                    item["velocity"] = vel
                elif any(v is None for v in vel):
                    notes.append(f"벽 '{bname}' 의 움직이는 벽 속도를 읽지 못했습니다 (CFX 식/단위 확인).")
            item["thermal"] = _wall_thermal(_first(cond, "HEAT TRANSFER"), exprs, bname, notes)
        boundaries.append(item)
    dim = 3
    size = [1.0, 1.0, 1.0]
    origin = [0.0, 0.0, 0.0]
    if extents is not None:
        lo, hi = np.asarray(extents[0], float), np.asarray(extents[1], float)
        size = (hi - lo).tolist()
        origin = lo.tolist()
        if size[2] < 0.05 * max(size[0], size[1]):
            dim = 2
            notes.append(f"CFX 영역의 z 두께({size[2]:.3g} m)가 얇아 2D 로 가져왔습니다.")
    else:
        notes.append("영역 크기는 CCL 에 없어 1 m 로 두었습니다. 형상 단계에서 맞추고 CAD(STEP) 파일을 가져오세요.")
    bcs = _map_boundaries(boundaries, dim, notes, energy=bool(energy))
    case = {
        "format": "physforge.case", "format_version": "1.0", "physics": "cfd", "name": name,
        "description": "CFX 설정에서 가져온 조건 (형상·경계 위치는 확인 필요)",
        "geometry": {"type": "box", "dimension": dim, "origin": origin[:dim], "size": size[:dim], "obstacles": []},
        "mesh": {"cells": [80, 60, 20][:dim], "grading": [{"type": "uniform"}] * dim},
        "material": material,
        "model": {"flow": "incompressible", "time": "steady", "turbulence": turbulence, "gravity": gravity[:dim],
                  "energy": bool(energy), "wall_treatment": "automatic" if turbulence != "laminar" and wf == "Automatic"
                  else "resolved"},
        "boundaries": bcs,
        "initial": {"velocity": [0.0] * dim, "pressure": 0.0},
        "solver": {"algorithm": "SIMPLEC", "scheme": "second_order_upwind",
                   "max_iterations": int(max(max_it or 0, 2000)), "tolerance": 1e-5,
                   "relaxation": {"pressure": 1.0, "momentum": 0.9, "turbulence": 0.8}, "linear_solver": "auto"},
        "output": {"formats": ["json", "csv"]},
        "source": {"program": "CFX", "boundaries": boundaries},
    }
    inlet = next((b for b in boundaries if b["type"] == "INLET" and b.get("speed")), None)
    if inlet:
        case["initial"]["velocity"][0] = float(inlet["speed"])
    if T_iso and not energy:
        case["initial"]["temperature"] = T_iso
    if buoy.get("Option") == "Buoyant":
        tref = eval_cel(buoy.get("Buoyancy Reference Temperature", ""), exprs)
        if tref is not None:
            case["model"]["reference_temperature"] = tref
    return case, notes


def _wall_thermal(ht: dict, exprs: dict, bname: str, notes: list):
    """PhysForge wall thermal condition from a CFX wall HEAT TRANSFER block (None if not given)."""
    opt = ht.get("Option")
    if not opt:
        return None
    if opt == "Adiabatic":
        return {"type": "adiabatic"}
    if opt == "Fixed Temperature":
        T = eval_cel(ht.get("Fixed Temperature", ""), exprs)
        if T is not None:
            return {"type": "temperature", "temperature": T}
    elif opt == "Heat Flux":
        q = eval_cel(ht.get("Heat Flux in", ""), exprs)
        if q is not None:
            return {"type": "heat_flux", "heat_flux": q}
    elif opt == "Heat Transfer Coefficient":
        h = eval_cel(ht.get("Heat Transfer Coefficient", ""), exprs)
        T = eval_cel(ht.get("Outside Temperature", ""), exprs)
        if h is not None and T is not None:
            return {"type": "convection", "h": h, "t_inf": T}
    notes.append(f"벽 '{bname}' 의 열 조건 '{opt}' 을(를) 옮기지 못했습니다. 조건 설정에서 직접 넣으세요.")
    return None


def _bc_from_item(b: dict, energy: bool, notes: list) -> dict:
    """PhysForge boundary from one CFX boundary item."""
    t = b["type"]
    if t == "INLET":
        speed = b.get("speed")
        if speed is None:
            notes.append(f"입구 '{b['name']}' 의 속도를 읽지 못해 1 m/s 로 두었습니다. 조건 설정에서 고치세요.")
            speed = 1.0
        bc = {"type": "velocity_inlet", "speed": float(speed), "profile": "uniform",
              "turbulence_intensity": b.get("intensity") or 0.05,
              "viscosity_ratio": b.get("viscosity_ratio") or 10.0}
        if b.get("temperature"):
            bc["temperature"] = b["temperature"]
        return bc
    if t in ("OUTLET", "OPENING"):
        return {"type": "pressure_outlet", "pressure": float(b.get("pressure", 0.0))}
    if t == "SYMMETRY":
        return {"type": "symmetry"}
    if b.get("slip"):
        return {"type": "symmetry"}
    bc = {"type": "moving_wall", "velocity": list(b["velocity"])} if b.get("velocity") else {"type": "wall"}
    if energy and b.get("thermal"):
        bc["thermal"] = dict(b["thermal"])
    return bc


def _map_boundaries(items, dim, notes, energy=False):
    """Box sides from CFX boundaries.

    A boundary named like a box side (xmin, xmax, ... as written by ``case_to_ccl``) goes to that
    side. The others go by type: inlet -> xmin, outlet -> xmax, opening -> ymax, symmetry -> zmin/zmax
    (3D), and the remaining sides are walls (with the walls' common thermal condition, if any).
    """
    names = ["xmin", "xmax", "ymin", "ymax"] + (["zmin", "zmax"] if dim == 3 else [])
    sides = {s: {"type": "wall"} for s in names}
    used = []
    named = set()
    rest = []
    for b in items:
        key = b["name"].strip().lower()
        if key in sides and key not in named:
            sides[key] = _bc_from_item(b, energy, notes)
            named.add(key)
            used.append(f"{b['name']} → {key}")
        else:
            rest.append(b)

    def put(side, b, label):
        if side in named:
            return False
        sides[side] = _bc_from_item(b, energy, notes)
        named.add(side)
        used.append(f"{b['name']} → {label}")
        return True

    inlet = next((b for b in rest if b["type"] == "INLET"), None)
    outlet = next((b for b in rest if b["type"] == "OUTLET"), None)
    opening = next((b for b in rest if b["type"] == "OPENING"), None)
    sym = [b for b in rest if b["type"] == "SYMMETRY"]
    walls = [b for b in rest if b["type"] == "WALL"]
    if inlet:
        put("xmin", inlet, "왼쪽(속도 입구)")
    if outlet:
        put("xmax", outlet, "오른쪽(압력 출구)")
    if opening:
        put("ymax", opening, "위(압력 출구, CFX 의 열린 경계)")
    if sym and dim == 3 and "zmin" not in named and "zmax" not in named:
        sides["zmin"] = {"type": "symmetry"}
        sides["zmax"] = {"type": "symmetry"}
        named.update({"zmin", "zmax"})
        used.append(f"{sym[0]['name']} → 앞·뒤(대칭면)")
    if walls:
        thermals = [b.get("thermal") for b in walls]
        common = thermals[0] if thermals and all(t == thermals[0] for t in thermals) else None
        moving = [b for b in walls if b.get("velocity")]
        if energy and common:
            for sd in names:
                if sd not in named and sides[sd]["type"] == "wall":
                    sides[sd]["thermal"] = dict(common)
        elif energy and any(thermals):
            notes.append("벽마다 열 조건이 달라 자동으로 나누지 못했습니다: "
                         + "; ".join(f"{b['name']} {b.get('thermal') or '없음'}" for b in walls)
                         + " — 조건 설정에서 면별로 넣으세요.")
        if moving:
            notes.append("움직이는 벽 " + ", ".join(b["name"] for b in moving)
                         + " 은(는) 위치를 알 수 없어 조건 설정에서 면을 골라 넣으세요.")
        used.append("벽 " + ", ".join(w["name"] for w in walls) + " → 나머지 벽 또는 물체 표면 (형상에서 물체를 넣으세요)")
    notes.append("경계 대응: " + "; ".join(used))
    return sides


# ----------------------------------------------------------------------------- results (EnSight Gold ASCII)
VOLUME_ELEMENTS = ("tetra4", "pyramid5", "penta6", "hexa8", "tetra10", "pyramid13", "penta15", "hexa20", "nfaced")
VAR_MAP = {"Velocity": "U", "Pressure": "p", "Temperature": "T", "Turbulence Kinetic Energy": "k",
           "Turbulence Eddy Frequency": "omega", "Eddy Viscosity": "mu_t"}


def export_ensight(res_file, out_dir) -> Path:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stem = out / Path(res_file).stem
    _run("cfx5export.exe", ["-ensight", "-ascii", "-corrected", "-name", stem, res_file])
    case = stem.with_suffix(".case")
    if not case.exists():
        raise CFXError("cfx5export 가 EnSight 파일을 만들지 못했습니다")
    return case


def read_ensight(case_file) -> dict:
    """Node coordinates and node variables of the volume parts: {'xyz': (N,3), 'vars': {name: array}}."""
    case_file = Path(case_file)
    text = case_file.read_text(encoding="utf-8", errors="ignore").splitlines()
    geom = None
    variables = []
    for ln in text:
        s = ln.strip()
        if s.startswith("model:"):
            geom = s.split(":", 1)[1].split()[-1]
        m = re.match(r"(scalar|vector) per node:\s+(?:\d+\s+)?(\S+)\s+(\S+)$", s)
        if m:
            variables.append((m.group(1), m.group(2).replace("_", " "), m.group(3)))
    lines = (case_file.parent / geom).read_text(encoding="utf-8", errors="ignore").splitlines()
    node_ids = any(ln.strip().lower().startswith("node id given") for ln in lines[:6])
    elem_ids = any(ln.strip().lower().startswith("element id given") for ln in lines[:6])
    parts, i = [], 0
    while i < len(lines):
        if lines[i].strip() == "part":
            pid = int(lines[i + 1])
            i += 3
            assert lines[i].strip() == "coordinates"
            n = int(lines[i + 1])
            i += 2 + (n if node_ids else 0)
            xyz = np.array(lines[i:i + 3 * n], dtype=float).reshape(3, n).T
            i += 3 * n
            volume = False
            while i < len(lines) and lines[i].strip() != "part":
                et = lines[i].strip()
                if et in VOLUME_ELEMENTS:
                    volume = True
                    ne = int(lines[i + 1])
                    i += 2 + (ne if elem_ids else 0) + ne
                elif re.match(r"^[a-z]+\d*$", et):
                    ne = int(lines[i + 1])
                    i += 2 + (ne if elem_ids else 0) + ne
                else:
                    i += 1
            parts.append((pid, n, xyz, volume))
        else:
            i += 1
    vol_parts = [p for p in parts if p[3]]
    out = {"xyz": np.concatenate([p[2] for p in vol_parts]), "vars": {}}
    for kind, name, fname in variables:
        vl = (case_file.parent / fname).read_text(encoding="utf-8", errors="ignore").splitlines()
        vals, j = {}, 1
        while j < len(vl):
            if vl[j].strip() == "part":
                pid = int(vl[j + 1])
                n = next(p[1] for p in parts if p[0] == pid)
                ncomp = 3 if kind == "vector" else 1
                arr = np.array(vl[j + 3:j + 3 + ncomp * n], dtype=float)
                vals[pid] = arr.reshape(ncomp, n).T if ncomp == 3 else arr
                j += 3 + ncomp * n
            else:
                j += 1
        key = VAR_MAP.get(name, name)
        out["vars"][key] = np.concatenate([vals[p[0]] for p in vol_parts])
    return out


def cloud_to_result(cloud: dict, case: dict, k_neighbours: int = 8):
    """Sample a CFX node cloud onto the case's Cartesian grid (inverse-distance weights).

    Cells with no CFX node within 1.5 cell widths are marked solid (bodies cut out of the CFX
    mesh show up as obstacles). Returns a SolveResult usable for viewing and export.
    """
    from scipy.spatial import cKDTree
    from ..physics.cfd.boundary import normalise_bcs
    from ..physics.cfd.solver import SolveResult, build_grid
    grid = build_grid(case)
    dim = grid.dim
    xyz = cloud["xyz"]
    if dim == 2:   # thin slab: project every node onto the x-y plane (values average over the thickness)
        pts = xyz[:, :2]
        vars_ = cloud["vars"]
    else:
        pts = xyz
        vars_ = cloud["vars"]
    tree = cKDTree(pts)
    centres = np.stack([c.ravel() for c in grid.cell_centres()], axis=1)
    k = max(1, min(int(k_neighbours), len(pts)))
    if len(pts) == 0:
        raise CFXError("CFX 결과에 노드가 없습니다")
    dist, idx = tree.query(centres, k=k)
    if k == 1:   # cKDTree drops the neighbour axis for k = 1
        dist, idx = dist[:, None], idx[:, None]
    w = 1.0 / np.maximum(dist, 1e-12) ** 2
    w /= w.sum(axis=1, keepdims=True)
    # a cell is solid when its nearest CFX node is much farther than that node's own spacing
    # (inside a body the nearest nodes are the closely spaced surface nodes)
    scale = float(np.ptp(pts, axis=0).max() or 1.0)
    _, first = np.unique(np.round(pts / (scale * 1e-9)).astype(np.int64), axis=0, return_index=True)
    upts = pts[first]
    kk = min(5, len(upts))
    if kk >= 2:
        spacing_u = cKDTree(upts).query(upts, k=kk)[0][:, 1:].mean(axis=1)   # typical local node spacing
    else:
        spacing_u = np.full(len(upts), np.inf)    # a single node: no spacing, nothing is solid
    spacing = cKDTree(upts).query(pts, k=1)[1]
    spacing = spacing_u[spacing]
    hloc = np.min([np.broadcast_to(grid.bshape(d, a), grid.n).ravel() for a, d in enumerate(grid.dx)], axis=0)
    solid = (dist[:, 0] > 2.5 * spacing[idx[:, 0]] + 0.5 * hloc).reshape(grid.n)

    def sample(v):
        return (w[:, :, None] * v[idx]).sum(axis=1) if v.ndim == 2 else (w * v[idx]).sum(axis=1)

    vel = sample(vars_["U"]) if "U" in vars_ else np.zeros((len(centres), 3))
    uc = [vel[:, d].reshape(grid.n) * ~solid for d in range(dim)]
    # staggered faces from the cell values (simple averages; the exact CFX fluxes are not kept)
    U = []
    for d in range(dim):
        pad = [(0, 0)] * dim
        pad[d] = (1, 1)
        cp_ = np.pad(uc[d], pad, mode="edge")
        sl0 = [slice(None)] * dim
        sl1 = [slice(None)] * dim
        sl0[d] = slice(0, -1)
        sl1[d] = slice(1, None)
        U.append(0.5 * (cp_[tuple(sl0)] + cp_[tuple(sl1)]))
    p = sample(vars_["p"]).reshape(grid.n) if "p" in vars_ else np.zeros(grid.n)
    rho = float(case["material"]["density"])
    res = SolveResult(grid=grid, U=U, p=np.where(solid, 0.0, p), solid=solid, rho=rho,
                      mu=float(case["material"]["viscosity"]), bcs=normalise_bcs(case["boundaries"], dim),
                      turbulence=case["model"]["turbulence"],
                      k=sample(vars_["k"]).reshape(grid.n) if "k" in vars_ else None,
                      omega=sample(vars_["omega"]).reshape(grid.n) if "omega" in vars_ else None,
                      mu_t=sample(vars_["mu_t"]).reshape(grid.n) if "mu_t" in vars_ else None,
                      history=[], iterations=0, converged=True, residual_names=[])
    if res.k is not None and res.mu_t is None:
        res.mu_t = np.zeros(grid.n)
    if res.mu_t is not None and res.k is None:
        res.k = np.zeros(grid.n)
        res.omega = np.ones(grid.n)
    res.cell_U = uc
    res.case = case
    if "T" in vars_ and case["model"].get("energy"):
        res.temperature = sample(vars_["T"]).reshape(grid.n)
        res.cp = float(case["material"].get("specific_heat", 1007.0))
        res.temperature_default = float(case.get("initial", {}).get("temperature", 293.15))
        res.k_cells = np.full(grid.n, float(case["material"].get("conductivity", 0.0257)))
    return res


def import_results(res_file, cells=None, work_dir=None):
    """CFX .res -> (case, SolveResult, notes): settings via cfx5cmds, fields via cfx5export/EnSight."""
    work = Path(work_dir or tempfile.mkdtemp(prefix="physforge_cfx_"))
    ccl = parse_ccl(ccl_text_from_file(res_file))
    ens = export_ensight(res_file, work)
    cloud = read_ensight(ens)
    lo, hi = cloud["xyz"].min(axis=0), cloud["xyz"].max(axis=0)
    case, notes = ccl_to_case(ccl, name=Path(res_file).stem, extents=(lo, hi))
    dim = len(case["geometry"]["size"])
    if cells is None:
        L = np.asarray(case["geometry"]["size"], float)
        h = float(np.prod(L)) ** (1.0 / dim) / (160 if dim == 2 else 48)
        cells = [int(max(8, min(400, round(v / h)))) for v in L]
    case["mesh"]["cells"] = list(cells)[:dim]
    res = cloud_to_result(cloud, case)
    notes.append(f"CFX 결과(노드 {len(cloud['xyz']):,}개)를 {' × '.join(map(str, case['mesh']['cells']))} 격자로 옮겼습니다. "
                 "물체가 있던 곳은 노드가 없어 고체 셀로 표시됩니다.")
    return case, res, notes


# ----------------------------------------------------------------------------- export to CFX
def case_to_ccl(case: dict) -> str:
    """CCL physics for CFX-Pre: boundaries named after the box sides (xmin, xmax, ...).

    Import the mesh separately (for example from the exported STEP geometry) and give its
    boundary regions the same names, then load this file with File > Import > CCL.
    """
    from ..physics.cfd.boundary import normalise_bcs
    dim = len(case["geometry"]["size"])
    m = case["material"]
    model = case.get("model", {})
    bcs = normalise_bcs(case["boundaries"], dim)
    turb = "SST" if model.get("turbulence") == "k-omega-sst" else "Laminar"
    energy = bool(model.get("energy"))
    T0 = float(case.get("initial", {}).get("temperature", 293.15))
    L = []
    w = L.append
    w("LIBRARY:")
    w("  MATERIAL: PhysForge Fluid")
    w("    Material Group = User")
    w("    Option = Pure Substance")
    w("    Thermodynamic State = Liquid")
    w("    PROPERTIES:")
    w("      Option = General Material")
    w("      EQUATION OF STATE:")
    w(f"        Density = {m['density']} [kg m^-3]")
    w("        Molar Mass = 1.0 [kg kmol^-1]")
    w("        Option = Value")
    w("      END")
    w("      DYNAMIC VISCOSITY:")
    w(f"        Dynamic Viscosity = {m['viscosity']} [Pa s]")
    w("        Option = Value")
    w("      END")
    if energy:
        w("      SPECIFIC HEAT CAPACITY:")
        w("        Option = Value")
        w(f"        Specific Heat Capacity = {m.get('specific_heat', 1007.0)} [J kg^-1 K^-1]")
        w("        Specific Heat Type = Constant Pressure")
        w("      END")
        w("      THERMAL CONDUCTIVITY:")
        w("        Option = Value")
        w(f"        Thermal Conductivity = {m.get('conductivity', 0.0257)} [W m^-1 K^-1]")
        w("      END")
        if m.get("thermal_expansion"):
            w("      THERMAL EXPANSIVITY:")
            w("        Option = Value")
            w(f"        Thermal Expansivity = {m['thermal_expansion']} [K^-1]")
            w("      END")
    w("    END")
    w("  END")
    w("END")
    w("FLOW: Flow Analysis 1")
    w("  ANALYSIS TYPE:")
    w("    Option = Steady State")
    w("  END")
    w("  DOMAIN: Default Domain")
    w("    Domain Type = Fluid")
    w("    Location = PhysForge domain")
    for side, bc in bcs.items():
        t = bc["type"]
        w(f"    BOUNDARY: {side}")
        w(f"      Location = {side}")
        if t == "velocity_inlet":
            w("      Boundary Type = INLET")
            w("      BOUNDARY CONDITIONS:")
            w("        MASS AND MOMENTUM:")
            w(f"          Normal Speed = {bc['speed']} [m s^-1]")
            w("          Option = Normal Speed")
            w("        END")
            if energy:
                w("        HEAT TRANSFER:")
                w("          Option = Static Temperature")
                w(f"          Static Temperature = {bc.get('temperature', T0)} [K]")
                w("        END")
            if turb == "SST":
                w("        TURBULENCE:")
                w("          Option = Intensity and Eddy Viscosity Ratio")
                w(f"          Fractional Intensity = {bc.get('turbulence_intensity', 0.05)}")
                w(f"          Eddy Viscosity Ratio = {bc.get('viscosity_ratio', 10.0)}")
                w("        END")
            w("      END")
        elif t == "pressure_outlet":
            w("      Boundary Type = OUTLET")
            w("      BOUNDARY CONDITIONS:")
            w("        MASS AND MOMENTUM:")
            w("          Option = Static Pressure")
            w(f"          Relative Pressure = {bc.get('pressure', 0.0)} [Pa]")
            w("        END")
            w("      END")
        elif t == "symmetry":
            w("      Boundary Type = SYMMETRY")
        else:
            w("      Boundary Type = WALL")
            w("      BOUNDARY CONDITIONS:")
            w("        MASS AND MOMENTUM:")
            if t == "moving_wall":
                v = (list(bc.get("velocity", [0, 0, 0])) + [0, 0, 0])[:3]
                w("          Option = No Slip Wall")
                w("          WALL VELOCITY:")
                w("            Option = Cartesian Components")
                w(f"            Wall U = {v[0]} [m s^-1]")
                w(f"            Wall V = {v[1]} [m s^-1]")
                w(f"            Wall W = {v[2]} [m s^-1]")
                w("          END")
            else:
                w("          Option = No Slip Wall")
            w("        END")
            if energy:
                th = bc.get("thermal") or {"type": "adiabatic"}
                w("        HEAT TRANSFER:")
                if th["type"] == "temperature":
                    w("          Option = Fixed Temperature")
                    w(f"          Fixed Temperature = {th['temperature']} [K]")
                elif th["type"] == "heat_flux":
                    w("          Option = Heat Flux")
                    w(f"          Heat Flux in = {th['heat_flux']} [W m^-2]")
                elif th["type"] == "convection":
                    w("          Option = Heat Transfer Coefficient")
                    w(f"          Heat Transfer Coefficient = {th['h']} [W m^-2 K^-1]")
                    w(f"          Outside Temperature = {th['t_inf']} [K]")
                else:
                    w("          Option = Adiabatic")
                w("        END")
            w("      END")
        w("    END")
    w("    DOMAIN MODELS:")
    w("      BUOYANCY MODEL:")
    g = (list(model.get("gravity", [0.0] * dim)) + [0.0, 0.0, 0.0])[:3]
    if energy and any(g) and m.get("thermal_expansion"):
        w("        Option = Buoyant")
        w(f"        Buoyancy Reference Temperature = {model.get('reference_temperature', T0)} [K]")
        for c, gv in zip("XYZ", g):
            w(f"        Gravity {c} Component = {gv} [m s^-2]")
    else:
        w("        Option = Non Buoyant")
    w("      END")
    w("      DOMAIN MOTION:")
    w("        Option = Stationary")
    w("      END")
    w("      REFERENCE PRESSURE:")
    w("        Reference Pressure = 1 [atm]")
    w("      END")
    w("    END")
    w("    FLUID DEFINITION: Fluid 1")
    w("      Material = PhysForge Fluid")
    w("      Option = Material Library")
    w("    END")
    w("    FLUID MODELS:")
    w("      HEAT TRANSFER MODEL:")
    if energy:
        w("        Option = Thermal Energy")
    else:
        w(f"        Fluid Temperature = {T0} [K]")
        w("        Option = Isothermal")
    w("      END")
    w("      TURBULENCE MODEL:")
    w(f"        Option = {turb}")
    w("      END")
    if turb == "SST":
        w("      TURBULENT WALL FUNCTIONS:")
        w("        Option = Automatic")
        w("      END")
    w("    END")
    w("  END")
    sol = case.get("solver", {})
    w("  SOLVER CONTROL:")
    w("    ADVECTION SCHEME:")
    w("      Option = High Resolution")
    w("    END")
    w("    CONVERGENCE CONTROL:")
    w(f"      Maximum Number of Iterations = {int(sol.get('max_iterations', 2000))}")
    w("      Timescale Control = Auto Timescale")
    w("    END")
    w("    CONVERGENCE CRITERIA:")
    w("      Residual Target = 1.E-5")
    w("      Residual Type = RMS")
    w("    END")
    w("  END")
    w("END")
    return "\n".join(L) + "\n"
