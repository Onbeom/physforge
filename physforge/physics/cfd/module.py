"""CFD physics module: box domain, incompressible steady flow, laminar or k-omega SST."""
from __future__ import annotations

import copy

import numpy as np

from ...core.registry import Issue, PhysicsModule, register
from . import fvm, post
from .boundary import BC_TYPES, INLET_PROFILES, NO_SLIP, side_axis, side_names
from .grid import AXES, GRADING_TYPES, Grid
from .solver import ALGORITHMS, TURBULENCE_MODELS, FlowSolver, build_grid, solid_mask

# Material presets (public property data, see MECHANICS.md section 2).
MATERIALS = {
    "air": {"label": "공기 (15 °C, 표준 대기)", "density": 1.225, "viscosity": 1.7894e-05,
            "specific_heat": 1007.0, "conductivity": 0.02476, "thermal_expansion": 0.00347},
    "water": {"label": "물 (20 °C)", "density": 998.2, "viscosity": 0.0010016,
              "specific_heat": 4182.0, "conductivity": 0.598, "thermal_expansion": 0.000207},
    "air_25c": {"label": "공기 (25 °C, 1 atm)", "density": 1.184, "viscosity": 1.849e-05,
                "specific_heat": 1007.0, "conductivity": 0.02551, "thermal_expansion": 0.003354},
    "water_15c": {"label": "물 (15 °C)", "density": 999.1, "viscosity": 0.001138,
                  "specific_heat": 4185.0, "conductivity": 0.589, "thermal_expansion": 0.000151},
    "custom": {"label": "직접 입력", "density": 1.0, "viscosity": 0.01,
               "specific_heat": 1000.0, "conductivity": 0.1, "thermal_expansion": 0.0},
}

# Solid materials for obstacles (thermal conductivity W/(m K); standard property tables)
SOLID_MATERIALS = {
    "aluminium": {"label": "알루미늄", "conductivity": 237.0},
    "copper": {"label": "구리", "conductivity": 401.0},
    "steel": {"label": "탄소강", "conductivity": 60.5},
    "stainless": {"label": "스테인리스강 (304)", "conductivity": 14.9},
    "glass": {"label": "유리", "conductivity": 1.4},
    "plastic": {"label": "플라스틱 (ABS 부근)", "conductivity": 0.2},
}

BC_LABELS = {
    "velocity_inlet": "속도 입구",
    "pressure_outlet": "압력 출구",
    "wall": "벽 (정지)",
    "moving_wall": "움직이는 벽",
    "symmetry": "대칭면",
}

SIDE_LABELS = {
    "xmin": "왼쪽 (x 최소)", "xmax": "오른쪽 (x 최대)",
    "ymin": "아래 (y 최소)", "ymax": "위 (y 최대)",
    "zmin": "뒤 (z 최소)", "zmax": "앞 (z 최대)",
}

SCHEME_LABELS = {
    "upwind": "1차 풍상 (안정, 덜 정확)",
    "hybrid": "하이브리드",
    "power_law": "멱법칙 (Patankar)",
    "second_order_upwind": "2차 풍상 (권장)",
    "central": "중심 차분 (2차)",
}

TURB_LABELS = {"laminar": "층류", "k-omega-sst": "난류: k-ω SST"}


def _base(name, description, size, cells, material, boundaries, turbulence="laminar",
          grading=None, obstacles=None, solver=None, initial=None):
    dim = len(size)
    case = {
        "format": "physforge.case",
        "format_version": "1.0",
        "physics": "cfd",
        "name": name,
        "description": description,
        "geometry": {"type": "box", "dimension": dim, "origin": [0.0] * dim, "size": list(size),
                     "obstacles": obstacles or []},
        "mesh": {"cells": list(cells), "grading": grading or [{"type": "uniform"} for _ in range(dim)]},
        "material": dict(material),
        "model": {"flow": "incompressible", "time": "steady", "turbulence": turbulence, "gravity": [0.0] * dim},
        "boundaries": boundaries,
        "initial": initial or {"velocity": [0.0] * dim, "pressure": 0.0},
        "solver": {"algorithm": "SIMPLEC", "scheme": "second_order_upwind", "max_iterations": 2000,
                   "tolerance": 1e-5, "relaxation": {"pressure": 1.0, "momentum": 0.9, "turbulence": 0.8},
                   "linear_solver": "auto"},
        "output": {"formats": ["json", "csv"]},
    }
    if solver:
        case["solver"].update(solver)
    return case


def _mat(key):
    m = MATERIALS[key]
    return {"name": key, **{k: v for k, v in m.items() if k != "label"}}


def template_cases() -> dict:
    t = {}
    t["cavity"] = ("공동 유동 (Re=100, 검증용)", _base(
        "cavity_re100", "위쪽 벽이 1 m/s로 움직이는 정사각형 공동. Ghia(1982) 데이터와 비교할 수 있습니다.",
        [1.0, 1.0], [48, 48], {"name": "custom", "density": 1.0, "viscosity": 0.01},
        {"xmin": {"type": "wall"}, "xmax": {"type": "wall"}, "ymin": {"type": "wall"},
         "ymax": {"type": "moving_wall", "velocity": [1.0, 0.0]}}))
    t["channel"] = ("평행평판 유동 (공기, 층류)", _base(
        "channel_air", "두 평판 사이로 공기가 흐릅니다. 출구 쪽에서 포물선 속도 분포가 됩니다.",
        [0.2, 0.02], [80, 20], _mat("air"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.1, "profile": "uniform"},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "wall"}, "ymax": {"type": "wall"}}))
    t["step"] = ("후향 계단 유동 (물)", _base(
        "backward_step_water", "계단 뒤에서 생기는 재순환 영역을 봅니다.",
        [0.3, 0.02], [120, 24], _mat("water"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.01, "profile": "parabolic"},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "wall"}, "ymax": {"type": "wall"}},
        obstacles=[{"type": "box", "name": "step", "min": [0.0, 0.0], "max": [0.04, 0.01]}]))
    t["block"] = ("사각 기둥 주위 유동 (항력)", _base(
        "square_block_water", "채널 안 사각 기둥에 걸리는 힘(항력·양력)을 계산합니다.",
        [0.5, 0.1], [150, 40], _mat("water"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.002, "profile": "uniform"},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "symmetry"}, "ymax": {"type": "symmetry"}},
        obstacles=[{"type": "box", "name": "block", "min": [0.1, 0.04], "max": [0.12, 0.06]}]))
    t["duct3d"] = ("3D 사각 덕트 (층류)", _base(
        "square_duct_3d", "정사각형 단면 덕트의 3차원 층류. 마찰계수 fRe=56.9와 비교됩니다.",
        [0.06, 0.01, 0.01], [30, 12, 12], _mat("water"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.005, "profile": "parabolic"},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "wall"}, "ymax": {"type": "wall"},
         "zmin": {"type": "wall"}, "zmax": {"type": "wall"}}))
    t["turbulent_channel"] = ("난류 채널 (공기, k-ω SST)", _base(
        "turbulent_half_channel_air", "높이 0.1 m 채널의 아래 절반(위는 대칭면). 벽 근처 격자를 촘촘히 했습니다.",
        [3.0, 0.05], [40, 60], _mat("air"),
        {"xmin": {"type": "velocity_inlet", "speed": 10.0, "profile": "power_1_7",
                  "turbulence_intensity": 0.05, "viscosity_ratio": 10.0},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "wall"}, "ymax": {"type": "symmetry"}},
        turbulence="k-omega-sst",
        grading=[{"type": "uniform"}, {"type": "wall_refined", "first_cell": 6e-05, "side": "min"}],
        initial={"velocity": [10.0, 0.0], "pressure": 0.0},
        solver={"tolerance": 1e-5, "max_iterations": 3000}))
    t["cavity3d"] = ("3D 공동 유동 (Re=100)", _base(
        "cavity3d_re100", "정육면체 공동의 3차원 유동. 위쪽 벽이 x 방향으로 움직입니다.",
        [1.0, 1.0, 1.0], [20, 20, 20], {"name": "custom", "density": 1.0, "viscosity": 0.01},
        {"xmin": {"type": "wall"}, "xmax": {"type": "wall"}, "ymin": {"type": "wall"},
         "ymax": {"type": "moving_wall", "velocity": [1.0, 0.0, 0.0]},
         "zmin": {"type": "wall"}, "zmax": {"type": "wall"}}))
    hb = _base(
        "heated_block_air", "바닥 벽에 붙은 발열 부품(5 W/m)을 공기 흐름이 식힙니다. 온도 계산 예제입니다.",
        [0.2, 0.04], [100, 32], _mat("air"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.2, "profile": "parabolic", "temperature": 293.15},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0, "temperature": 293.15},
         "ymin": {"type": "wall", "thermal": {"type": "adiabatic"}},
         "ymax": {"type": "wall", "thermal": {"type": "temperature", "temperature": 293.15}}},
        obstacles=[{"type": "box", "name": "발열 부품", "min": [0.05, 0.0], "max": [0.07, 0.01], "mode": "solid",
                    "thermal": {"conductivity": 237.0, "heat_power": 5.0}}],
        initial={"velocity": [0.2, 0.0], "pressure": 0.0, "temperature": 293.15})
    hb["model"]["energy"] = True
    t["heated_block"] = ("발열 부품 냉각 (공기, 온도)", hb)
    nc = _base(
        "natural_convection_air", "왼쪽 벽 303 K, 오른쪽 벽 293 K 인 2 cm 상자 안 공기의 자연대류 (Ra ≈ 1e4).",
        [0.02, 0.02], [40, 40], _mat("air"),
        {"xmin": {"type": "wall", "thermal": {"type": "temperature", "temperature": 303.15}},
         "xmax": {"type": "wall", "thermal": {"type": "temperature", "temperature": 293.15}},
         "ymin": {"type": "wall"}, "ymax": {"type": "wall"}},
        initial={"velocity": [0.0, 0.0], "pressure": 0.0, "temperature": 298.15},
        solver={"tolerance": 1e-6})
    nc["model"].update({"energy": True, "gravity": [0.0, -9.81], "reference_temperature": 298.15})
    t["natural_convection"] = ("자연대류 (가열된 상자, 온도)", nc)
    af = _base(
        "naca0012_airfoil", "NACA 0012 익형(시위 0.2 m, 받음각 5°) 주위 공기 층류 (Re ≈ 1000).",
        [1.2, 0.6], [180, 100], _mat("air"),
        {"xmin": {"type": "velocity_inlet", "speed": 0.073, "profile": "uniform"},
         "xmax": {"type": "pressure_outlet", "pressure": 0.0},
         "ymin": {"type": "symmetry"}, "ymax": {"type": "symmetry"}},
        obstacles=[{"type": "naca", "name": "NACA 0012", "code": "0012", "chord": 0.2, "angle": 5.0,
                    "position": [0.3, 0.3], "mode": "solid",
                    "transform": {"translate": [0.0, 0.0], "rotate": 0.0, "scale": 1.0}}],
        grading=[{"type": "focus", "start": 0.22, "end": 0.6, "growth": 1.08},
                 {"type": "focus", "start": 0.22, "end": 0.38, "growth": 1.08}],
        initial={"velocity": [0.073, 0.0], "pressure": 0.0})
    t["airfoil"] = ("NACA 익형 주위 유동 (층류)", af)
    return t


def reynolds_estimate(case: dict):
    """(Re, length, speed, basis-text) estimate for beginner guidance."""
    try:
        dim = len(case["geometry"]["size"])
        size = [float(s) for s in case["geometry"]["size"]]
        rho = float(case["material"]["density"])
        mu = float(case["material"]["viscosity"])
        bcs = case["boundaries"]
    except (KeyError, TypeError, ValueError):
        return None
    if rho <= 0 or mu <= 0 or not isinstance(bcs, dict):
        return None
    best = None
    for side in side_names(dim):
        bc = bcs.get(side, {})
        if bc.get("type") == "velocity_inlet":
            a, _ = side_axis(side)
            trans = [size[b] for b in range(dim) if b != a]
            if dim == 2:
                L = trans[0]
                # half channel with symmetry: full channel height is twice the domain
                basis = "입구 높이"
            else:
                L = 4 * trans[0] * trans[1] / (2 * (trans[0] + trans[1]))
                basis = "입구 수력직경"
            U = abs(float(bc.get("speed", 0.0)))
            body = _body_length(case, dim)
            if body:   # external flow around bodies: the body size sets the regime
                L, basis = body, "물체 크기"
            best = (rho * U * L / mu, L, U, basis)
            break
        if bc.get("type") == "moving_wall" and best is None:
            U = float(np.linalg.norm(bc.get("velocity", [0.0])))
            a, _ = side_axis(side)
            L = max(size[b] for b in range(dim) if b != a)
            best = (rho * U * L / mu, L, U, "벽 길이")
    return best


def _body_length(case, dim):
    """Largest extent of the solid shapes (m), or None."""
    from ...geometry.shapes import bounds
    best = 0.0
    for ob in (case.get("geometry", {}) or {}).get("obstacles") or []:
        if not isinstance(ob, dict) or ob.get("mode", "solid") == "hole":
            continue
        try:
            lo, hi = bounds(ob, dim)
            best = max(best, float(np.max(hi - lo)))
        except Exception:
            continue
    return best or None


def _finite_positive(value) -> bool:
    return 0.0 < float(value) < float("inf")  # False for NaN


MAX_CHECKED_CELLS = 5_000_000  # validation builds the real grid only up to this size


def _finite(value) -> bool:
    try:
        return bool(np.isfinite(float(value)))
    except (TypeError, ValueError, OverflowError):
        return False


def _finite_list(values) -> bool:
    return isinstance(values, (list, tuple)) and all(_finite(v) for v in values)


class CFDModule(PhysicsModule):
    key = "cfd"
    title = "유체 (CFD)"
    title_en = "Fluid dynamics"
    available = True
    summary = "비압축성 정상 유동 · 2D/3D · 층류/난류(k-ω SST) · 유한체적법 SIMPLE/SIMPLEC"

    def default_case(self) -> dict:
        return copy.deepcopy(template_cases()["cavity"][1])

    def templates(self) -> dict:
        return template_cases()

    def residual_names(self, case):
        dim = len(case["geometry"]["size"])
        names = ["continuity"] + [f"{AXES[d]}-velocity" for d in range(dim)]
        if case.get("model", {}).get("turbulence") == "k-omega-sst":
            names += ["k", "omega"]
        return names

    # ------------------------------------------------------------------
    def validate(self, case: dict) -> list[Issue]:
        issues: list[Issue] = []
        E = lambda st, msg, f="": issues.append(Issue(st, "error", msg, f))  # noqa: E731
        W = lambda st, msg, f="": issues.append(Issue(st, "warning", msg, f))  # noqa: E731
        geo = case.get("geometry", {})
        size = geo.get("size")
        dim = len(size) if isinstance(size, list) else 0
        if dim not in (2, 3):
            E("geometry", "영역 크기는 2개(2D) 또는 3개(3D) 값이어야 합니다.", "geometry.size")
            return issues
        try:
            if not all(_finite_positive(s) for s in size):
                E("geometry", "영역의 가로·세로(·깊이)는 0보다 큰 유한한 값이어야 합니다.", "geometry.size")
        except (TypeError, ValueError):
            E("geometry", "영역 크기에 숫자가 아닌 값이 있습니다.", "geometry.size")
            return issues
        origin = geo.get("origin") or [0.0] * dim
        if not _finite_list(origin) or len(origin) != dim:
            E("geometry", f"영역의 시작 좌표(origin)는 유한한 숫자 {dim}개여야 합니다.", "geometry.origin")
            return issues
        from ...geometry.shapes import validate_shape
        for i, ob in enumerate(geo.get("obstacles", []) or []):
            for lvl, msg in validate_shape(ob, i, dim, origin, size):
                (E if lvl == "error" else W)("geometry", msg, f"geometry.obstacles[{i}]")
        mesh = case.get("mesh", {})
        cells = mesh.get("cells")
        if not isinstance(cells, list) or len(cells) != dim:
            E("mesh", f"격자 셀 수는 {dim}개 값이어야 합니다.", "mesh.cells")
        else:
            try:
                if any(float(c) != int(c) for c in cells):
                    raise ValueError
                cells = [int(c) for c in cells]
                if any(c < 2 for c in cells[:2]) or any(c < 1 for c in cells):
                    E("mesh", "각 방향 셀 수는 2 이상이어야 합니다.", "mesh.cells")
                total = int(np.prod(cells))
                limit = 120_000 if dim == 2 else 60_000
                if total > limit:
                    W("mesh", f"셀이 {total:,}개입니다. 계산이 매우 오래 걸릴 수 있습니다.", "mesh.cells")
            except (TypeError, ValueError, OverflowError):
                E("mesh", "셀 수는 정수여야 합니다.", "mesh.cells")
        self._check_grading(mesh.get("grading"), dim, E)
        mat = case.get("material", {})
        try:
            if not (_finite_positive(mat.get("density", 0)) and _finite_positive(mat.get("viscosity", 0))):
                E("setup", "밀도와 점성계수는 0보다 큰 유한한 값이어야 합니다.", "material")
        except (TypeError, ValueError):
            E("setup", "밀도·점성계수에 숫자가 아닌 값이 있습니다.", "material")
        bcs = case.get("boundaries", {})
        types = {}
        for s in side_names(dim):
            bc = bcs.get(s)
            if not bc or bc.get("type") not in BC_TYPES:
                E("setup", f"{SIDE_LABELS[s]} 경계조건을 정해 주세요.", f"boundaries.{s}")
                continue
            types[s] = bc["type"]
            for key, label in (("pressure", "압력"), ("turbulence_intensity", "난류 강도"), ("viscosity_ratio", "점성비")):
                if key in bc and not (_finite(bc[key]) and (key == "pressure" or float(bc[key]) >= 0)):
                    E("setup", f"{SIDE_LABELS[s]}: {label} 값이 올바르지 않습니다.", f"boundaries.{s}.{key}")
            if bc["type"] == "moving_wall" and not _finite_list(bc.get("velocity", [])):
                E("setup", f"{SIDE_LABELS[s]}: 벽 속도는 유한한 숫자여야 합니다.", f"boundaries.{s}.velocity")
            if bc.get("profile", "uniform") not in INLET_PROFILES:
                E("setup", f"{SIDE_LABELS[s]}: 알 수 없는 입구 속도 분포입니다.", f"boundaries.{s}.profile")
            if bc["type"] == "velocity_inlet":
                try:
                    if not np.isfinite(float(bc.get("speed", 0))):
                        E("setup", f"{SIDE_LABELS[s]}: 유입 속도는 유한한 값이어야 합니다.", f"boundaries.{s}.speed")
                    elif float(bc.get("speed", 0)) <= 0:
                        W("setup", f"{SIDE_LABELS[s]}: 유입 속도가 0 이하입니다.", f"boundaries.{s}.speed")
                except (TypeError, ValueError):
                    E("setup", f"{SIDE_LABELS[s]}: 유입 속도는 숫자여야 합니다.", f"boundaries.{s}.speed")
        tv = list(types.values())
        if "velocity_inlet" in tv and "pressure_outlet" not in tv:
            E("setup", "속도 입구가 있으면 압력 출구가 하나 이상 필요합니다 (질량 보존).", "boundaries")
        gravity = case.get("model", {}).get("gravity") or []
        if not _finite_list(gravity):
            E("setup", "중력은 유한한 숫자여야 합니다.", "model.gravity")
            gravity = []
        init = case.get("initial") or {}
        if not _finite_list(init.get("velocity") or []) or not _finite(init.get("pressure", 0.0)):
            E("setup", "초기 속도와 압력은 유한한 숫자여야 합니다.", "initial")
        if not (_finite(init.get("k", 0.0)) and float(init.get("k", 0.0)) >= 0
                and _finite(init.get("omega", 1.0)) and float(init.get("omega", 1.0)) > 0):
            E("setup", "초기 k는 0 이상, omega는 0보다 큰 유한한 값이어야 합니다.", "initial")
        drives = ("velocity_inlet" in tv or "moving_wall" in tv or "pressure_outlet" in tv
                  or any(abs(float(g)) > 0 for g in gravity))
        if types and not drives:
            W("setup", "유동을 일으키는 조건(입구, 움직이는 벽)이 없습니다. 결과가 정지 상태일 수 있습니다.", "boundaries")
        turb = case.get("model", {}).get("turbulence", "laminar")
        if turb not in TURBULENCE_MODELS:
            E("setup", f"알 수 없는 유동 모델 '{turb}'", "model.turbulence")
        if case.get("model", {}).get("energy"):
            self._check_energy(case, dim, E, W)
        if not issues_have_errors(issues):
            self._check_flow_path(case, types, E, W)
        re = None if issues_have_errors(issues) else reynolds_estimate(case)
        if re:
            Re = re[0]
            limit = 5e5 if re[3] == "물체 크기" else 2300   # external flows stay laminar much longer
            if turb == "laminar" and Re > limit and "velocity_inlet" in tv:
                W("setup", f"레이놀즈 수가 약 {Re:,.0f}로 큽니다. 실제 유동은 난류일 가능성이 높으니 "
                           "'난류: k-ω SST'를 권장합니다.", "model.turbulence")
            if turb == "k-omega-sst" and isinstance(cells, list):
                yp = self.estimate_first_yplus(case)
                auto = case.get("model", {}).get("wall_treatment", "resolved") == "automatic"
                if yp is not None and not auto and yp > 5:
                    W("mesh", f"벽 첫 셀의 y+가 약 {yp:.0f}로 예상됩니다. 벽 해상 방식은 y+≈1이 좋습니다. "
                              "격자의 '벽 근처 첫 셀 높이'를 줄이거나 '자동 벽함수'를 고르세요.", "mesh.grading")
                elif yp is not None and auto and yp > 300:
                    W("mesh", f"벽 첫 셀의 y+가 약 {yp:.0f}로 너무 큽니다. 벽함수도 y+ 300 이하가 좋습니다.",
                      "mesh.grading")
        wt = case.get("model", {}).get("wall_treatment", "resolved")
        if wt not in ("resolved", "automatic"):
            E("setup", f"알 수 없는 벽 처리 방식 '{wt}'", "model.wall_treatment")
        sol = case.get("solver", {})
        if str(sol.get("algorithm", "SIMPLE")).upper() not in ALGORITHMS:
            E("solve", "알고리즘은 SIMPLE 또는 SIMPLEC 이어야 합니다.", "solver.algorithm")
        if sol.get("scheme", "second_order_upwind") not in fvm.SCHEMES:
            E("solve", "알 수 없는 대류항 기법입니다.", "solver.scheme")
        if sol.get("turbulence_scheme", "upwind") not in fvm.SCHEMES:
            E("solve", "알 수 없는 난류 대류항 기법입니다.", "solver.turbulence_scheme")
        for k, v in (sol.get("relaxation") or {}).items():
            try:
                if not (0 < float(v) <= 1):
                    E("solve", f"완화계수({k})는 0보다 크고 1 이하여야 합니다.", f"solver.relaxation.{k}")
            except (TypeError, ValueError):
                E("solve", f"완화계수({k})는 숫자여야 합니다.", f"solver.relaxation.{k}")
        try:
            if float(sol.get("max_iterations", 1)) != int(sol.get("max_iterations", 1)):
                E("solve", "최대 반복 횟수는 정수여야 합니다.", "solver.max_iterations")
            elif int(sol.get("max_iterations", 1)) < 1:
                E("solve", "최대 반복 횟수는 1 이상이어야 합니다.", "solver.max_iterations")
            if not _finite_positive(sol.get("tolerance", 1e-5)):
                E("solve", "수렴 기준은 0보다 큰 유한한 값이어야 합니다.", "solver.tolerance")
        except (TypeError, ValueError, OverflowError):
            E("solve", "반복 횟수·수렴 기준은 숫자여야 합니다.", "solver")
        return issues

    @staticmethod
    def _check_grading(grading, dim, E):
        if grading is None:
            return
        if not isinstance(grading, list) or len(grading) != dim or not all(isinstance(g, dict) for g in grading):
            E("mesh", f"격자 분포(grading)는 방향마다 하나씩 {dim}개여야 합니다.", "mesh.grading")
            return
        for a, g in enumerate(grading):
            kind = g.get("type", "uniform")
            where = f"mesh.grading[{a}]"
            if kind not in GRADING_TYPES:
                E("mesh", f"{AXES[a]} 방향: 알 수 없는 격자 분포 '{kind}'", where)
            elif "ratio" in g and not (_finite(g["ratio"]) and float(g["ratio"]) > 0):
                E("mesh", f"{AXES[a]} 방향: 격자 비율은 0보다 큰 유한한 값이어야 합니다.", where)
            elif kind == "focus":
                if not (_finite(g.get("start")) and _finite(g.get("end"))) or float(g["end"]) <= float(g["start"]):
                    E("mesh", f"{AXES[a]} 방향: 조밀 구간의 끝이 시작보다 커야 합니다.", where)
                elif not (_finite(g.get("growth", 1.1)) and 1.0 <= float(g.get("growth", 1.1)) <= 2.0):
                    E("mesh", f"{AXES[a]} 방향: 성장률은 1 과 2 사이여야 합니다.", where)
            elif kind == "wall_refined":
                if "first_cell" in g and not (_finite(g["first_cell"]) and float(g["first_cell"]) > 0):
                    E("mesh", f"{AXES[a]} 방향: 첫 셀 높이는 0보다 큰 유한한 값이어야 합니다.", where)
                elif g.get("side", "both") not in ("min", "max", "both"):
                    E("mesh", f"{AXES[a]} 방향: side 는 min, max, both 중 하나여야 합니다.", where)

    @staticmethod
    def _check_energy(case, dim, E, W):
        from .energy import THERMAL_BC_TYPES
        mat = case.get("material", {})
        for key, label in (("specific_heat", "비열"), ("conductivity", "열전도율")):
            v = mat.get(key)
            if v is None or not _finite(v) or float(v) <= 0:
                E("setup", f"온도 계산에는 유체의 {label}({key})가 0보다 커야 합니다.", f"material.{key}")
        if not _finite(mat.get("thermal_expansion", 0.0)):
            E("setup", "열팽창계수는 숫자여야 합니다.", "material.thermal_expansion")
        if not _finite((case.get("initial") or {}).get("temperature", 293.15)):
            E("setup", "초기 온도는 숫자여야 합니다.", "initial.temperature")
        for side, bc in (case.get("boundaries") or {}).items():
            if not isinstance(bc, dict):
                continue
            if bc.get("type") in ("velocity_inlet", "pressure_outlet") and not _finite(bc.get("temperature", 293.15)):
                E("setup", f"{SIDE_LABELS.get(side, side)}: 온도는 숫자여야 합니다.", f"boundaries.{side}.temperature")
            th = bc.get("thermal")
            if bc.get("type") in ("wall", "moving_wall") and th:
                t = th.get("type", "adiabatic")
                where = f"boundaries.{side}.thermal"
                if t not in THERMAL_BC_TYPES:
                    E("setup", f"{SIDE_LABELS.get(side, side)}: 알 수 없는 열 조건 '{t}'", where)
                elif t == "temperature" and not _finite(th.get("temperature")):
                    E("setup", f"{SIDE_LABELS.get(side, side)}: 벽 온도를 입력하세요.", where)
                elif t == "heat_flux" and not _finite(th.get("heat_flux")):
                    E("setup", f"{SIDE_LABELS.get(side, side)}: 열유속을 입력하세요.", where)
                elif t == "convection" and not (_finite(th.get("h")) and float(th["h"]) > 0
                                                and _finite(th.get("t_inf"))):
                    E("setup", f"{SIDE_LABELS.get(side, side)}: 대류 계수 h(>0)와 바깥 온도를 입력하세요.", where)
        for i, ob in enumerate(case.get("geometry", {}).get("obstacles") or []):
            th = (ob or {}).get("thermal") or {}
            if "conductivity" in th and not (_finite(th["conductivity"]) and float(th["conductivity"]) > 0):
                E("setup", f"형상 {i + 1}: 고체 열전도율은 0보다 커야 합니다.", f"geometry.obstacles[{i}].thermal")
            for k in ("heat_power", "temperature"):
                if th.get(k) is not None and not _finite(th[k]):
                    E("setup", f"형상 {i + 1}: {k} 는 숫자여야 합니다.", f"geometry.obstacles[{i}].thermal")
        g = case.get("model", {}).get("gravity") or []
        if any(_finite(v) and abs(float(v)) > 0 for v in g) and float(mat.get("thermal_expansion", 0.0) or 0.0) == 0:
            W("setup", "중력이 있지만 열팽창계수가 0 이라 자연대류(부력)가 계산되지 않습니다.", "material.thermal_expansion")

    @staticmethod
    def _check_flow_path(case, types, E, W):
        """Checks that need the real grid: reachable first-cell height, blocked inlets, closed-off inlets."""
        from scipy import ndimage
        if np.prod([float(c) for c in case["mesh"]["cells"]]) > MAX_CHECKED_CELLS:
            return  # far beyond what can be solved; do not allocate the grid just to check it
        grid = build_grid(case)
        for a, g in enumerate(case["mesh"].get("grading") or []):
            if g.get("type") == "wall_refined" and "first_cell" in g:
                ends = {"min": [0], "max": [-1]}.get(g.get("side", "both"), [0, -1])
                got = max(float(grid.dx[a][e]) for e in ends)
                if got > 1.01 * float(g["first_cell"]):
                    W("mesh", f"{AXES[a]} 방향: 셀 수가 적어 벽 첫 셀 높이 {float(g['first_cell']):g} m를 맞출 수 없습니다 "
                              f"(실제 {got:.3g} m). 셀 수를 늘리세요.", f"mesh.grading[{a}]")
        solid = solid_mask(grid, case["geometry"].get("obstacles"))
        if solid.all():
            E("geometry", "장애물이 영역 전체를 막고 있습니다.", "geometry.obstacles")
            return
        labels, _count = ndimage.label(~solid)
        reach = {"velocity_inlet": {}, "pressure_outlet": {}}
        for side, kind in types.items():
            if kind in reach:
                a, end = side_axis(side)
                layer = np.take(labels, 0 if end == 0 else grid.n[a] - 1, axis=a)
                reach[kind][side] = set(np.unique(layer).tolist()) - {0}
        drained = set().union(*reach["pressure_outlet"].values()) if reach["pressure_outlet"] else set()
        for side, regions in reach["velocity_inlet"].items():
            if not regions:
                E("setup", f"{SIDE_LABELS[side]}: 입구가 장애물로 완전히 막혀 있습니다.", f"boundaries.{side}")
            elif regions - drained:
                E("setup", f"{SIDE_LABELS[side]}: 들어온 유체가 나갈 출구까지 이어지는 길이 장애물로 막혀 있습니다.",
                  f"boundaries.{side}")

    def estimate_first_yplus(self, case):
        re = reynolds_estimate(case)
        if not re:
            return None
        Re, L, U, _ = re
        if Re <= 0:
            return None
        try:
            grid = build_grid(case)
        except Exception:
            return None
        rho = float(case["material"]["density"])
        mu = float(case["material"]["viscosity"])
        cf = 0.073 * max(Re * 2.0, 1e3) ** -0.25
        utau = U * np.sqrt(cf / 2)
        worst = 0.0
        for side in side_names(grid.dim):
            if case["boundaries"].get(side, {}).get("type") in NO_SLIP:
                a, end = side_axis(side)
                h = grid.dx[a][0] if end == 0 else grid.dx[a][-1]
                worst = max(worst, rho * utau * 0.5 * h / mu)
        return worst

    # ------------------------------------------------------------------
    def build_mesh(self, case: dict) -> Grid:
        return build_grid(case)

    def mesh_info(self, case: dict, grid: Grid) -> dict:
        info = grid.describe()
        solid = solid_mask(grid, case["geometry"].get("obstacles"))
        info["solid_cells"] = int(solid.sum())
        info["fluid_cells"] = grid.ncells - int(solid.sum())
        info["max_aspect_ratio"] = grid.aspect_ratio_max()
        return info

    def solve(self, case, mesh=None, monitor=None, should_stop=None):
        solver = FlowSolver(case, mesh)
        res = solver.run(monitor=monitor, should_stop=should_stop)
        res.case = case
        return res

    def export(self, case, result, out_dir, formats=("json", "csv"), name=None):
        from .export import export_result
        return export_result(case, result, out_dir, formats=formats, name=name)

    def summarize(self, case, result) -> dict:
        return post.summary(result)

    # --- identification (core/identify.py) -----------------------------
    def identify_method(self, case) -> dict:
        # smooth, slow, and stopped at a tolerance: no global search, and steps well above what is left of the residuals
        return {"global": "none", "step": 0.02}

    def parameters(self, case) -> dict:
        from .observe import parameters
        return parameters(case)

    def observe(self, case, segment) -> dict:
        from .observe import observe
        res = self.solve(case)
        if res.diverged or not res.converged:
            raise ArithmeticError("발산했습니다" if res.diverged else f"{res.iterations}번 반복해도 수렴하지 않았습니다 (solver.max_iterations 를 늘리거나 완화계수를 낮추세요)")
        return observe(case, res, segment)


def convert_dimension(case: dict, dim: int) -> dict:
    """Return a copy of the case switched to 2D or 3D, keeping every value that still applies.

    2D -> 3D adds a z extent (default: as deep as the y size) with symmetry planes on
    zmin/zmax, so the flow stays the same as the 2D case until the user changes them.
    """
    c = copy.deepcopy(case)
    old = len(c["geometry"]["size"])
    if old == dim:
        return c

    def fit(v, fill):
        v = list(v)
        return (v + [fill] * dim)[:dim]

    g = c["geometry"]
    depth = float(g["size"][1]) if dim == 3 else 0.0
    g["size"] = fit(g["size"], depth)
    g["origin"] = fit(g.get("origin", [0.0] * old), 0.0)
    g["dimension"] = dim
    z0 = g["origin"][-1] if dim == 3 else 0.0
    z1 = (g["origin"][-1] + g["size"][-1]) if dim == 3 else 0.0
    for ob in g.get("obstacles", []) or []:
        t = ob.get("type", "box")
        if t == "box":
            ob["min"] = fit(ob["min"], z0)
            ob["max"] = fit(ob["max"], z1)
        elif t in ("cylinder", "sphere"):
            ob["center"] = fit(ob.get("center", [0.0] * old), 0.5 * (z0 + z1))
        elif t == "naca":
            ob["position"] = fit(ob.get("position", [0.0] * old), 0.0)
            if dim == 3:
                ob["span"] = [z0, z1]
        elif t in ("polygon", "file") and dim == 3:
            ob.setdefault("z", [z0, z1])
        tf = ob.get("transform")
        if tf and isinstance(tf.get("translate"), list):
            tf["translate"] = fit(tf["translate"], 0.0)
    m = c["mesh"]
    m["cells"] = fit(m["cells"], max(4, int(m["cells"][1]) // 2) if dim == 3 else 1)
    m["grading"] = fit(m.get("grading", [{"type": "uniform"}] * old), {"type": "uniform"})
    c["model"]["gravity"] = fit(c["model"].get("gravity", [0.0] * old), 0.0)
    c["initial"]["velocity"] = fit(c["initial"].get("velocity", [0.0] * old), 0.0)
    b = c["boundaries"]
    for s, bc in b.items():
        if bc.get("type") == "moving_wall":
            bc["velocity"] = fit(bc.get("velocity", [0.0] * old), 0.0)
    if dim == 3:
        b.setdefault("zmin", {"type": "symmetry"})
        b.setdefault("zmax", {"type": "symmetry"})
    else:
        b.pop("zmin", None)
        b.pop("zmax", None)
    return c


def issues_have_errors(issues) -> bool:
    return any(i.level == "error" for i in issues)


register(CFDModule())
