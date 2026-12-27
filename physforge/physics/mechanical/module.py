"""Structural mechanics: linear elasticity of solids (finite elements, ten-node tetrahedra). docs/MECHANICAL.md."""
from __future__ import annotations

import base64
import csv
import json
from pathlib import Path

import numpy as np

from ...core.case import CaseError, safe_name, save_case
from ...core.registry import Issue, PhysicsModule, register
from . import elements, mesher, structure
from .structure import AXES, STRESS, Result, Structure, Vibration, lame, mises, numbers

MATERIALS = {
    "aluminium_6061": {"name": "알루미늄 6061", "young": 68.9e9, "poisson": 0.33, "density": 2700.0},
    "steel": {"name": "강철", "young": 200e9, "poisson": 0.3, "density": 7850.0},
    "pla": {"name": "PLA (3D 프린터, 어림값)", "young": 3.0e9, "poisson": 0.35, "density": 1240.0},
    "abs": {"name": "ABS (어림값)", "young": 2.2e9, "poisson": 0.35, "density": 1050.0},
}


def _case(name, description, geometry, mesh, material="aluminium_6061", **sections) -> dict:
    return {"physics": "mechanical", "name": name, "description": description, "geometry": geometry, "mesh": mesh,
            "material": dict(MATERIALS[material]), "supports": {}, "loads": {}, "masses": {}, "interfaces": {}, "probes": {},
            "damping": {"ratio": 0.02}, "analysis": {"static": True, "modes": 4, "response": None},
            "output": {"formats": ["json", "csv", "vtu"]}, **sections}


def template_cases() -> dict:
    return {
        "cantilever": ("외팔보", _case(
            "cantilever", "한쪽 끝을 고정한 막대의 다른 끝을 누릅니다. 처짐과 고유 진동수를 손으로 계산한 값과 비교할 수 있습니다.",
            {"type": "box", "origin": [0.0, 0.0, 0.0], "size": [0.2, 0.02, 0.01]}, {"cells": [24, 3, 2]},
            supports={"root": {"on": "xmin", "type": "fixed"}}, loads={"tip": {"on": "xmax", "type": "force", "vector": [0.0, 0.0, -20.0]}},
            probes={"tip": {"point": [0.2, 0.01, 0.005]}},
            analysis={"static": True, "modes": 4, "response": {"type": "base", "axis": "z", "from": 10.0, "to": 600.0, "points": 200}})),
        "plate_with_hole": ("구멍 뚫린 판", _case(
            "plate_with_hole", "당기는 판의 구멍 옆에 응력이 몰립니다. 격자 생성기 Netgen 이 필요합니다.",
            {"type": "solids", "solids": [{"type": "box", "min": [-0.05, -0.025, 0.0], "max": [0.05, 0.025, 0.002]},
                                          {"type": "cylinder", "op": "cut", "start": [0.0, 0.0, -0.001], "end": [0.0, 0.0, 0.003], "radius": 0.005}]},
            {"size": 0.003, "grading": 0.3, "curvature": 4.0, "refine": []}, "steel",
            supports={"left": {"on": {"plane": "x", "at": "min"}, "type": "fixed", "axes": "x"},
                      "side": {"on": {"plane": "x", "at": "min", "box": [[-0.06, -0.026, -0.001], [-0.04, 0.026, 0.003]]}, "type": "fixed", "axes": "yz"}},
            loads={"pull": {"on": {"plane": "x", "at": "max"}, "type": "force", "vector": [1000.0, 0.0, 0.0]}},
            analysis={"static": True, "modes": 0, "response": None})),
        "camera_bracket": ("카메라 받침", _case(
            "camera_bracket", "카메라를 단 L 모양 받침. 부착면 사이의 강성과 흔들림을 구합니다. 격자 생성기 Netgen 이 필요합니다.",
            {"type": "solids", "solids": [{"type": "box", "min": [0.0, 0.0, 0.0], "max": [0.04, 0.03, 0.003]},
                                          {"type": "box", "min": [0.0, 0.0, 0.0], "max": [0.003, 0.03, 0.05]}]},
            {"size": 0.003, "grading": 0.3, "curvature": 2.0, "refine": []}, "pla",
            masses={"camera": {"on": {"plane": "x", "at": "min", "box": [[-0.001, -0.001, 0.02], [0.001, 0.031, 0.051]]},
                               "mass": 0.07, "at": [-0.012, 0.015, 0.038], "inertia": [1.5e-5, 1.0e-5, 1.0e-5]}},
            interfaces={"base": {"on": {"plane": "z", "at": "min"}}, "camera": {"on": {"plane": "x", "at": "min", "box": [[-0.001, -0.001, 0.02], [0.001, 0.031, 0.051]]}}},
            loads={"weight": {"type": "gravity", "vector": [0.0, 0.0, -9.81]}},
            probes={"top": {"point": [0.0, 0.015, 0.05]}},
            analysis={"static": True, "modes": 4, "response": {"type": "base", "axis": "x", "from": 5.0, "to": 300.0, "points": 200}})),
    }


class MechanicalModule(PhysicsModule):
    key = "mechanical"
    title = "구조 (Mechanical)"
    title_en = "Structural mechanics"
    available = True
    summary = "선형 탄성: 변위·응력, 고유 진동수, 진동, 부착면 사이 강성"
    sections = {"geometry": ["geometry"], "mesh": ["mesh"],
                "setup": ["material", "parts", "supports", "loads", "masses", "interfaces", "probes", "damping"],
                "solve": ["analysis"], "results": ["output"]}

    # --- case -----------------------------------------------------------
    def default_case(self) -> dict:
        return template_cases()["cantilever"][1]

    def templates(self) -> dict:
        return template_cases()

    def progress(self, case, done):
        a = case.get("analysis") or {}
        steps = 2 + bool(a.get("static", True)) + bool(case.get("interfaces")) + bool(a.get("modes") or a.get("response"))
        return min(done / steps, 1.0)

    def validate(self, case) -> list[Issue]:
        out = []

        def check(stage, what, test):
            try:
                test()
            except (CaseError, ValueError, TypeError, KeyError) as e:
                out.append(Issue(stage, "error", str(e) if isinstance(e, CaseError) else f"{what}: 값을 읽을 수 없습니다 ({e!r})", what))

        def shape():
            g = case.get("geometry") or {}
            kind = g.get("type")
            if kind == "box":
                if np.any(numbers(g.get("size"), 3, "geometry.size") <= 0):
                    raise CaseError("geometry.size: 모두 0보다 커야 합니다")
                numbers(g.get("origin", [0, 0, 0]), 3, "geometry.origin")
            elif kind == "file":
                if not Path(str(g.get("path", ""))).is_file():
                    raise CaseError(f"형상 파일이 없습니다: {g.get('path')}")
                if g.get("unit", "mm") not in ("mm", "cm", "m", "in", "ft"):
                    raise CaseError(f"geometry.unit: mm, cm, m, in, ft 중 하나여야 합니다 ({g.get('unit')})")
            elif kind == "solids":
                if not g.get("solids"):
                    raise CaseError("geometry.solids: 입체를 하나 이상 적어 주세요")
            else:
                raise CaseError(f"geometry.type: box, solids, file 중 하나여야 합니다 ({kind})")

        def grid():
            m = case.get("mesh") or {}
            if m.get("cells") is not None:
                n = numbers(m["cells"], 3, "mesh.cells")
                if np.any(n < 1) or np.any(n != np.round(n)):
                    raise CaseError("mesh.cells: 1 이상의 정수여야 합니다")
                if np.prod(n) * 6 > 400000:
                    out.append(Issue("mesh", "warning", "격자가 매우 큽니다. 메모리 16 GB 이상이 필요할 수 있습니다", "mesh.cells"))
            if m.get("size") is not None and not float(numbers([m["size"]], 1, "mesh.size")[0]) > 0:
                raise CaseError("mesh.size: 0보다 커야 합니다")

        def stuff():
            lame(case.get("material") or {})
            for p, m in (case.get("parts") or {}).items():
                lame({**(case.get("material") or {}), **m}, f"parts.{p}")
        check("geometry", "geometry", shape)
        check("mesh", "mesh", grid)
        check("setup", "material", stuff)
        check("setup", "damping", lambda: structure.damping_of(case, 1))
        a = case.get("analysis") or {}
        held = bool(case.get("supports") or case.get("interfaces"))
        if a.get("static", True) and not held:
            out.append(Issue("setup", "error", "정적 계산에는 받침(supports)이 필요합니다", "supports"))
        if a.get("static", True) and held and not case.get("loads") and not any((s or {}).get("type") == "displacement" for s in (case.get("supports") or {}).values()):
            out.append(Issue("setup", "warning", "하중이 없어 변위와 응력이 0 입니다", "loads"))
        if a.get("response"):
            r = a["response"]
            check("solve", "analysis.response", lambda: numbers([r.get("from", 1.0), r.get("to", 1000.0), r.get("points", 200)], 3, "analysis.response"))
            if not held:
                out.append(Issue("solve", "error", "진동 계산에는 받침(supports)이 필요합니다", "supports"))
            if not case.get("probes"):
                out.append(Issue("solve", "error", "진동 계산에는 볼 자리(probes)가 필요합니다", "probes"))
        return out

    # --- pipeline --------------------------------------------------------
    def build_mesh(self, case):
        return structure.mesh_of(case)

    def solve(self, case, mesh=None, monitor=None, should_stop=None):
        a = case.get("analysis") or {}
        steps = iter(range(1, 99))

        def step(text):
            if monitor:
                monitor(next(steps), {"step": text})
            return bool(should_stop and should_stop())
        step("격자")
        try:
            s = Structure(case, should_stop)
        except mesher.Stopped:
            return Result(None, {}, [], converged=False, stopped=True, message="격자를 만드는 중에 멈췄습니다")
        out = Result(s.body, s.mass_properties(), faces(s.body))
        try:
            if a.get("static", True):
                if step("변위"):
                    out.stopped, out.converged = True, False
                    return out
                u, out.reactions, out.loads = s.static()
                out.u = u.reshape(-1, 3)
                out.stress, out.strain, out.stress_error = s.stress(u)
                out.von_mises = mises(out.stress)
                out.messages += s.notes
                if out.stress_error > 0.1:
                    out.messages.append(f"응력의 어림 오차가 {100 * out.stress_error:.0f} % 입니다. 응력을 쓰려면 격자를 더 잘게 하세요 (변위는 훨씬 정확합니다)")
            if s.interfaces:
                if step("부착면 사이 강성"):
                    out.stopped, out.converged = True, False
                    return out
                out.interfaces = s.attachments()
            count = int(a.get("modes") or 0)
            r = a.get("response")
            if count or r:
                if step("고유 진동수"):
                    out.stopped, out.converged = True, False
                    return out
                f, V, out.rigid_modes = s.modes(max(count, 10 if r else 0))
                keep = max(count, 1)
                out.frequencies, out.shapes = f[:keep], V[:, :keep].reshape(s.n, 3, -1)
                one = np.tile(np.eye(3), (s.n, 1))
                out.participation = (V[:, :keep].T @ s.times_mass(one)) ** 2           # effective mass (kg) per direction
                if r:
                    v = Vibration(s, f, V, r)
                    hz = np.linspace(float(r.get("from", 1.0)), float(r.get("to", 1000.0)), int(r.get("points", 200)))
                    hz = np.unique(np.append(hz, [x for x in f if hz[0] <= x <= hz[-1]]))      # peaks are never between two points
                    out.response = {"type": v.kind, "axis": r.get("axis", "z") if v.kind == "base" else None, "frequency": hz, "unit": "" if v.kind == "base" else "m",
                                    "values": {name: {ax: v.at(s.probe(name, f"probes.{name}"), ax, hz) for ax in AXES} for name in case.get("probes") or {}}}
                    if hz[-1] > 0.5 * f[-1]:
                        out.messages.append(f"{0.5 * f[-1]:.0f} Hz 위의 진동은 계산에 넣은 모드({len(f)}개, {f[-1]:.0f} Hz 까지)로는 부정확합니다")
            out.probes = {name: s.at(s.probe(name, f"probes.{name}"), out.u).tolist() for name in case.get("probes") or {}} if out.u is not None else {}
        except ArithmeticError as e:
            out.converged, out.diverged, out.message = False, True, str(e)
        return out

    def summarize(self, case, r) -> dict:
        if r.body is None:                                      # stopped before there was a mesh
            return {"physics": "mechanical", "messages": r.messages, "message": r.message}
        out = {"physics": "mechanical", "nodes": r.body.n, "elements": len(r.body.tets), "mass_properties": r.mass, "messages": r.messages, "message": r.message}
        if r.u is not None:
            size = np.linalg.norm(r.u, axis=1)
            i, j = int(np.argmax(size)), int(np.argmax(r.von_mises))
            out.update(max_displacement=float(size[i]), max_displacement_at=r.body.x[i].tolist(), max_von_mises=float(r.von_mises[j]),
                       max_von_mises_at=r.body.x[j].tolist(), stress_error=r.stress_error, reactions=r.reactions, loads=r.loads, probes=getattr(r, "probes", {}))
        if r.frequencies is not None:
            out.update(frequencies=[float(f) for f in r.frequencies], free_motions=r.rigid_modes, effective_mass=r.participation.tolist())
        if r.interfaces:
            out["interfaces"] = r.interfaces
        if r.response:
            out["response_peak"] = {name: {ax: {"value": float(np.abs(y).max()), "frequency": float(r.response["frequency"][int(np.argmax(np.abs(y)))])} for ax, y in v.items()}
                                    for name, v in r.response["values"].items()}
        return out

    def export(self, case, r, out_dir, formats=None, name=None) -> list:
        formats = formats or (case.get("output") or {}).get("formats") or ("json", "csv")
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        base = safe_name(name or case.get("name") or "mechanical")
        files = [save_case(case, out / f"{base}.case.json")]
        if r.body is None:
            return files
        if "json" in formats:
            p = out / f"{base}.result.json"
            p.write_text(json.dumps({"format": "physforge.mechanical_result", "format_version": "1.0", "name": base, "summary": self.summarize(case, r), "faces": r.faces},
                                    ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
            files.append(p)

        def table(suffix, head, rows):
            p = out / f"{base}.{suffix}.csv"
            with p.open("w", encoding="utf-8", newline="") as fh:
                w = csv.writer(fh, lineterminator="\n")
                w.writerow(head)
                w.writerows([f"{x:.9g}" for x in row] for row in rows)
            files.append(p)
        if "csv" in formats:
            if r.u is not None:
                table("nodes", ["x", "y", "z", "ux", "uy", "uz", *("s_" + k for k in STRESS), "von_mises"], np.column_stack([r.body.x, r.u, r.stress, r.von_mises]))
            if r.response:
                names = [(n, ax) for n in r.response["values"] for ax in AXES]
                values = [r.response["values"][n][ax] for n, ax in names]
                table("response", ["frequency", *(f"{n}_{ax}_{k}" for n, ax in names for k in ("amplitude", "phase"))],
                      np.column_stack([r.response["frequency"], *(c for y in values for c in (np.abs(y), np.angle(y)))]))
        if "vtu" in formats:
            files.append(write_vtu(out / f"{base}.vtu", r))
        return files

    # --- identification --------------------------------------------------
    def identify_method(self, case) -> dict:
        return {"global": "none", "step": 0.005}

    def parameters(self, case) -> dict:
        out = {f"material.{k}": (float(v), {"young": "Pa", "density": "kg/m^3"}.get(k, "")) for k, v in (case.get("material") or {}).items() if k in ("young", "poisson", "density")}
        for p, m in (case.get("parts") or {}).items():
            out.update({f"parts.{p}.{k}": (float(v), {"young": "Pa", "density": "kg/m^3"}.get(k, "")) for k, v in m.items() if k in ("young", "poisson", "density")})
        z = (case.get("damping") or {}).get("ratio", 0.02)
        out.update({"damping.ratio": (float(z), "")} if not isinstance(z, list) else {f"damping.ratio[{i}]": (float(v), "") for i, v in enumerate(z)})
        for name, s in (case.get("supports") or {}).items():
            if s.get("type") == "spring":
                out.update({f"supports.{name}.stiffness[{i}]": (float(v), "N/m") for i, v in enumerate(s["stiffness"])})
        for name, s in (case.get("loads") or {}).items():
            if s.get("type") == "pressure":
                out[f"loads.{name}.pressure"] = (float(s["pressure"]), "Pa")
            elif "vector" in s:
                unit = {"force": "N", "moment": "N*m", "gravity": "m/s^2"}[s["type"]]
                out.update({f"loads.{name}.vector[{i}]": (float(v), unit) for i, v in enumerate(s["vector"])})
        for name, s in (case.get("masses") or {}).items():
            out[f"masses.{name}.mass"] = (float(s["mass"]), "kg")
            out.update({f"masses.{name}.at[{i}]": (float(v), "m") for i, v in enumerate(s.get("at") or [])})
        return out

    def observe(self, case, segment) -> dict:
        s = Structure(case)
        out, static, modal, shaken = {}, None, None, {}
        for c in segment.outputs:
            q, spec, what = c.quantity, c.spec, f"{segment.id} · {c.key}"
            if c.t is not None:
                raise CaseError(f"{what}: 구조 계산은 시간 기록이 아니라 segments[].values 의 값 하나씩을 받습니다")
            axis = spec.get("axis", "")
            if q in ("displacement", "strain", "reaction") and static is None:
                static = s.static()
            if q in ("displacement", "strain", "response") and spec.get("position") is None and not spec.get("target"):
                raise CaseError(f"{what}: target(probes 의 이름) 또는 position 을 적어 주세요")
            if q in ("displacement", "reaction", "response") and axis not in tuple(AXES):
                raise CaseError(f"{what}: axis 는 x, y, z 중 하나여야 합니다")
            place = spec.get("position") if spec.get("position") is not None else spec.get("target")
            if q == "displacement":
                out[c.key] = (None, s.at(s.probe(place, what), static[0].reshape(-1, 3))[AXES.index(axis)])
            elif q == "strain":
                d = numbers(spec["direction"], 3, f"{what}.direction") if spec.get("direction") is not None else np.eye(3)[AXES.index(axis)]
                d = d / np.linalg.norm(d)
                if "strain" not in shaken:
                    shaken["strain"] = s.stress(static[0])[1]
                e = s.at(s.probe(place, what), shaken["strain"])
                out[c.key] = (None, float(e[:3] @ d ** 2 + e[3] * d[0] * d[1] + e[4] * d[1] * d[2] + e[5] * d[2] * d[0]))
            elif q == "reaction":
                if spec.get("target") not in static[1]:
                    raise CaseError(f"{what}: 없는 받침입니다: {spec.get('target')!r}")
                out[c.key] = (None, static[1][spec["target"]][AXES.index(axis)])
            elif q in ("natural_frequency", "response"):
                if modal is None:
                    most = max([int(k.spec.get("mode", 1)) for k in segment.outputs if k.quantity == "natural_frequency"] + [10 if any(k.quantity == "response" for k in segment.outputs) else 1])
                    modal = s.modes(most)
                if q == "natural_frequency":
                    out[c.key] = (None, modal[0][int(spec.get("mode", 1)) - 1])
                    continue
                excite = (case.get("analysis") or {}).get("response") or {"type": "base", "axis": axis}
                if "v" not in shaken:
                    shaken["v"] = Vibration(s, modal[0], modal[1], excite)
                out[c.key] = (None, float(np.abs(shaken["v"].at(s.probe(place, what), axis, numbers([spec.get("frequency")], 1, f"{what}.frequency")))[0]))
        return out


def faces(body: elements.Assembly) -> list:
    """What there is to choose from: every face of the shape with its area, centre and direction."""
    out = []
    for f in np.unique(body.tri_face):
        k = body.tri_face == f
        w = body.tri_weight[k]
        normal = np.einsum("eq,eqa->a", w, body.tri_normal[k]) / w.sum()
        flat = np.linalg.norm(normal) > 0.9999
        out.append({"face": int(f), "area": float(w.sum()), "center": (np.einsum("eq,eqa->a", w, body.tri_point[k]) / w.sum()).tolist(),
                    "normal": normal.tolist() if flat else None, "flat": bool(flat)})
    return out


def write_vtu(path: Path, r: Result) -> Path:
    """An unstructured grid with quadratic tetrahedra for ParaView and similar programs."""
    b = r.body

    def data(name, a, kind="Float64", parts=1):
        raw = np.ascontiguousarray(a).tobytes()
        text = base64.b64encode(np.uint64(len(raw)).tobytes() + raw).decode()
        return f'<DataArray type="{kind}" Name="{name}" NumberOfComponents="{parts}" format="binary">{text}</DataArray>'
    fields = []
    if r.u is not None:
        fields += [data("displacement", r.u, parts=3), data("von_mises", r.von_mises), data("stress", r.stress, parts=6)]
    if r.shapes is not None:
        fields += [data(f"mode_{i + 1}_{f:.4g}Hz", r.shapes[:, :, i], parts=3) for i, f in enumerate(r.frequencies)]
    n = len(b.tets)
    cells = b.tets[:, [0, 1, 2, 3, 4, 7, 5, 6, 8, 9]].astype(np.int64)
    path.write_text('<?xml version="1.0"?>\n<VTKFile type="UnstructuredGrid" version="1.0" byte_order="LittleEndian" header_type="UInt64"><UnstructuredGrid>'
                    f'<Piece NumberOfPoints="{b.n}" NumberOfCells="{n}"><PointData>{"".join(fields)}</PointData><CellData>{data("part", b.part.astype(np.int64), "Int64")}</CellData>'
                    f'<Points>{data("points", b.x, parts=3)}</Points><Cells>{data("connectivity", cells, "Int64")}{data("offsets", 10 * np.arange(1, n + 1, dtype=np.int64), "Int64")}'
                    f'{data("types", np.full(n, 24, np.uint8), "UInt8")}</Cells></Piece></UnstructuredGrid></VTKFile>\n', encoding="ascii")
    return path


register(MechanicalModule())
