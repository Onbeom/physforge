"""Input panels made from the case itself: every value of a stage gets a filled-in box, items can be added and removed.

Used for the disciplines that have no hand-made panel (structure, motion). Nothing is hidden: optional values
are shown with their defaults (OPTIONAL), and a stage can also be edited as text.
"""
from __future__ import annotations

import copy
import json
import re
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

from ..core.case import get_path
from ..core.registry import STAGE_KEYS, get_module
from ..core.workflow import stage_label
from ..physics.mechanical.module import MATERIALS
from .theme import COL

BOX = {"type": "box", "min": [0.0, 0.0, 0.0], "max": [0.02, 0.02, 0.02]}
CYLINDER = {"type": "cylinder", "op": "cut", "start": [0.0, 0.0, -0.01], "end": [0.0, 0.0, 0.03], "radius": 0.003}
SPHERE = {"type": "sphere", "op": "add", "center": [0.0, 0.0, 0.0], "radius": 0.01}
PLANE = {"plane": "z", "at": "min"}
TABLE = {"type": "table", "times": [0.0, 1.0], "values": [0.0, 0.5]}

# What may be missing in a file, with the value that is used then.
OPTIONAL = {
    ("mechanical", "mesh"): {"refine": []}, ("mechanical", "parts"): {}, ("mechanical", "damping"): {"ratio": 0.02},
    ("mechanical", "analysis"): {"static": True, "modes": 4, "response": None},
    ("motion", "model"): {"gravity": [0.0, 0.0, -9.81], "timestep": 0.002, "integrator": "implicitfast", "floor": False, "free": False,
                          "height": 0.0, "settle": 5.0, "preroll": 1.0, "start": "fit"},
    ("motion", "command"): {"delay": 0.0}, ("motion", "output"): {"period": 0.01},
}
SECTION_LABELS = {
    "geometry": "형상", "mesh": "격자", "material": "재료", "parts": "부품마다 다른 재료", "supports": "받침", "loads": "하중", "masses": "붙은 물건 (점질량)",
    "interfaces": "부착면 (사이 강성을 구할 자리)", "probes": "값을 볼 자리", "damping": "감쇠", "analysis": "무엇을 계산할까", "output": "저장",
    "model": "모형", "actuator": "모터", "current": "모터 전류", "command": "명령", "drive": "두 바퀴 제어기", "drag": "공기 · 물 저항", "input": "움직임 명령",
    "initial": "처음 상태", "duration": "계산할 시간",
}
LABELS = {   # last key of the path: (label, unit)
    "type": ("종류", ""), "origin": ("원점", "m"), "size": ("크기", "m"), "cells": ("나누는 수 x y z", ""), "grading": ("크기 변화 (0.1 고름 ~ 1 급함)", ""),
    "curvature": ("둥근 곳 잘게", ""), "refine": ("더 잘게 할 곳", ""), "path": ("파일", ""), "file": ("파일", ""), "unit": ("파일의 단위", ""),
    "solids": ("입체", ""), "op": ("더하기 · 파내기", ""), "min": ("작은 모서리", "m"), "max": ("큰 모서리", "m"), "start": ("시작점", "m"), "end": ("끝점", "m"),
    "center": ("중심", "m"), "radius": ("반지름", "m"), "name": ("이름", ""), "young": ("탄성계수", "Pa"), "poisson": ("푸아송비", ""), "density": ("밀도", "kg/m³"),
    "on": ("자리", ""), "faces": ("면 번호 · 이름", ""), "plane": ("평면의 방향", ""), "at": ("위치", "m"), "box": ("이 상자 안에서만", "m"), "cylinder": ("원통의 축", ""),
    "tolerance": ("허용 거리", "m"), "axes": ("막는 방향", ""), "value": ("값", ""), "vector": ("x y z", ""), "pressure": ("압력 (누르면 +)", "Pa"), "sides": ("쓸 벽", ""),
    "offset": ("더할 값 · 옮길 거리", ""), "reference_pressure": ("더할 기준 압력", "Pa"), "stiffness": ("강성", ""), "mass": ("질량", "kg"), "inertia": ("관성 xx yy zz", "kg·m²"),
    "point": ("자리", "m"), "ratio": ("감쇠비", ""), "static": ("변위와 응력", ""), "modes": ("고유 진동수 개수", ""), "response": ("진동 응답", ""), "axis": ("방향", ""),
    "from": ("시작", "Hz"), "to": ("끝", "Hz"), "points": ("점의 수", ""), "formats": ("파일 형식", ""), "gravity": ("중력", "m/s²"), "timestep": ("걸음 크기", "s"),
    "integrator": ("적분 방법", ""), "floor": ("바닥 넣기", ""), "free": ("바닥에서 떼기 (차)", ""), "height": ("바닥 위 높이", "m"), "settle": ("먼저 가라앉히는 시간", "s"),
    "preroll": ("기록과 비교할 때 앞서 돌리는 시간", "s"), "duration": ("시간", "s"), "period": ("저장 간격", "s"), "delay": ("늦음", "s"), "joint": ("관절", ""),
    "kp": ("위치 이득 kp", ""), "kv": ("속도 이득 kv", ""), "force": ("힘", ""), "lag": ("느린 정도 (1차 지연)", "s"), "left": ("왼쪽 모터", ""), "right": ("오른쪽 모터", ""),
    "track": ("바퀴 간격", "m"), "quantity": ("무엇을", ""), "target": ("대상", ""), "times": ("시각", "s"), "values": ("값", ""), "amplitude": ("크기", ""),
    "frequency": ("빠르기", "Hz"), "body": ("몸체", ""), "speed": ("속도", "m/s"), "wind": ("바람", "m/s"), "velocity": ("속도", ""), "per_torque": ("힘 하나에 전류", "A/(N·m)"),
    "mjcf": ("모형 글 (MJCF)", ""),
}
XYZ = {"x": "x", "y": "y", "z": "z"}
WAVE = {"table": "표 (시각마다 값)", "constant": "일정", "sine": "사인파", "triangle": "삼각파"}
CHOICES = [  # (pattern of the path, {value: label})
    (r"geometry\.type", {"box": "상자", "solids": "입체 더하고 빼기", "file": "CAD 파일"}), (r"geometry\.unit", {u: u for u in ("mm", "cm", "m", "in", "ft")}),
    (r"solids\[\d+\]\.type", {"box": "상자", "cylinder": "원기둥", "sphere": "구"}), (r"solids\[\d+\]\.op", {"add": "더하기", "cut": "파내기"}),
    (r"supports\.[^.]+\.type", {"fixed": "고정", "displacement": "정해진 변위", "spring": "용수철"}),
    (r"loads\.[^.]+\.type", {"force": "힘", "moment": "모멘트", "pressure": "압력", "gravity": "중력", "flow": "유체 결과"}),
    (r"response\.type", {"base": "바닥 흔들기 (몇 배로 흔들리나)", "force": "하중 흔들기"}), (r"\.(plane|cylinder)", XYZ), (r"response\.axis", XYZ),
    (r"model\.integrator", {"implicitfast": "implicitfast (기본)", "implicit": "implicit", "rk4": "rk4 (정밀)", "euler": "euler"}),
    (r"model\.start", {"fit": "불확실한 만큼 맞춤", "measured": "잰 그대로"}),
    (r"actuator\.[^.]+\.type", {"position": "위치 제어", "velocity": "속도 제어", "motor": "힘"}), (r"input\[\d+\]\.type", WAVE),
    (r"input\[\d+\]\.quantity", {"joint_position_command": "관절 각도", "joint_velocity_command": "관절 속도", "joint_torque_command": "관절 힘",
                                 "actuator_command": "모터에 그대로", "body_velocity_command": "차의 속도"}),
]
SHAPES = [  # (pattern of a "type", {type: what belongs to it})
    (r"geometry\.type", {"box": {"type": "box", "origin": [0.0, 0.0, 0.0], "size": [0.1, 0.02, 0.01]}, "solids": {"type": "solids", "solids": [BOX]},
                         "file": {"type": "file", "path": "", "unit": "mm"}}),
    (r"solids\[\d+\]\.type", {"box": BOX, "cylinder": CYLINDER, "sphere": SPHERE}),
    (r"supports\.[^.]+\.type", {"fixed": {"on": PLANE, "type": "fixed", "axes": "xyz"}, "displacement": {"on": PLANE, "type": "displacement", "value": {"z": 0.0}},
                                "spring": {"on": PLANE, "type": "spring", "stiffness": [1e5, 1e5, 1e5]}}),
    (r"loads\.[^.]+\.type", {"force": {"on": PLANE, "type": "force", "vector": [0.0, 0.0, -10.0]}, "moment": {"on": PLANE, "type": "moment", "vector": [0.0, 0.1, 0.0]},
                             "pressure": {"on": PLANE, "type": "pressure", "pressure": 1000.0}, "gravity": {"type": "gravity", "vector": [0.0, 0.0, -9.81]},
                             "flow": {"type": "flow", "file": "", "offset": [0.0, 0.0, 0.0], "reference_pressure": 0.0}}),
    (r"input\[\d+\]\.type", {"table": TABLE, "constant": {"type": "constant", "value": 0.0},
                             **{k: {"type": k, "offset": 0.0, "amplitude": 0.5, "frequency": 0.5, "start": 0.0} for k in ("sine", "triangle")}}),
]
PLACES = {"plane": ("평면", PLANE), "faces": ("면 번호 · 이름", {"faces": "1"}), "cylinder": ("원통", {"cylinder": "z", "center": [0.0, 0.0], "radius": 0.005}),
          "box": ("상자 안의 면", {"box": [[0.0, 0.0, 0.0], [0.01, 0.01, 0.01]]})}
ITEMS = {  # what the ＋ button offers: (label, section, value); the section is a dict of names or a list
    ("mechanical", "geometry"): [("입체", "geometry.solids", BOX)],
    ("mechanical", "mesh"): [("더 잘게 할 곳", "mesh.refine", {"box": [[0.0, 0.0, 0.0], [0.01, 0.01, 0.01]], "size": 0.001})],
    ("mechanical", "setup"): [
        ("받침", "supports", {"on": PLANE, "type": "fixed", "axes": "xyz"}), ("하중: 힘", "loads", {"on": PLANE, "type": "force", "vector": [0.0, 0.0, -10.0]}),
        ("하중: 압력", "loads", {"on": PLANE, "type": "pressure", "pressure": 1000.0}), ("하중: 중력", "loads", {"type": "gravity", "vector": [0.0, 0.0, -9.81]}),
        ("하중: 유체 결과", "loads", {"type": "flow", "file": "", "offset": [0.0, 0.0, 0.0], "reference_pressure": 0.0}),
        ("붙은 물건", "masses", {"on": PLANE, "mass": 0.1, "at": [0.0, 0.0, 0.0], "inertia": [0.0, 0.0, 0.0]}), ("부착면", "interfaces", {"on": PLANE}),
        ("볼 자리", "probes", {"point": [0.0, 0.0, 0.0]}), ("부품 재료", "parts", {"young": 68.9e9, "poisson": 0.33, "density": 2700.0})],
    ("motion", "setup"): [
        ("모터", "actuator", {"type": "position", "joint": "", "kp": 10.0, "kv": 0.5, "force": 5.0}), ("움직임 명령", "input", {"quantity": "joint_position_command", "target": "", **TABLE}),
        ("두 바퀴 제어기", "drive", {"left": "", "right": "", "radius": 0.033, "track": 0.288}), ("차 속도 명령", "input", {"quantity": "body_velocity_command", "axis": "x", **TABLE}),
        ("공기 · 물 저항", "drag", {"body": "", "axis": [1.0, 0.0, 0.0], "speed": [0.5, 1.0], "force": [0.01, 0.04], "wind": [0.0, 0.0, 0.0]})],
}
HELP = {
    ("mechanical", "geometry"): "계산할 물건의 모양입니다. 오른쪽 그림의 숫자가 면 번호입니다. 길이는 미터입니다.",
    ("mechanical", "mesh"): "물건을 작은 사면체로 나눕니다. 작을수록 정확하고 오래 걸립니다. 상자는 나누는 수로, 다른 모양은 크기로 정합니다.",
    ("mechanical", "setup"): "재료, 어디를 잡고 어디를 누르는지 정합니다.",
    ("mechanical", "solve"): "무엇을 계산할지 고릅니다.",
    ("motion", "geometry"): "움직일 물건의 모형입니다. URDF 또는 MJCF 파일을 고르거나 예제를 씁니다.",
    ("motion", "mesh"): "모형에 있는 모든 몸체와 관절의 값입니다. 두 번 눌러 고칩니다. 고친 값만 조건 파일에 적힙니다.",
    ("motion", "setup"): "모터와, 시간에 따라 어떻게 움직이라고 할지 정합니다.",
    ("motion", "solve"): "얼마 동안 계산할지 정합니다.",
}
FILES = {"geometry.path": [("형상 (STEP IGES BREP STL OBJ …)", "*.step *.stp *.iges *.igs *.brep *.stl *.obj *.3mf *.ply *.off *.glb *.gltf")],
         "loads": [("유체 결과의 벽 파일", "*.obstacles.csv *.walls.csv *.csv")], "drag": [("속도-힘 표", "*.csv")], "model.file": [("로봇 모형", "*.urdf *.xml *.mjcf")]}


def number(text: str, old=None):
    """A number from an entry box; whole numbers stay whole."""
    v = float(text)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError(text)
    return int(v) if isinstance(old, int) and v.is_integer() else v


def show(v) -> str:
    return "" if v is None else f"{v:.12g}" if isinstance(v, float) else str(v)


def _match(table, path):
    return next((v for p, v in table if re.search(p + "$", path)), None)


class CasePanel:
    """The boxes of one stage."""

    def __init__(self, fb, app, system, stage, case):
        self.fb, self.app, self.b, self.s, self.stage, self.case = fb, app, fb.b, system, stage, case
        self.physics, self.units = system.physics, {}
        self.mod = get_module(system.physics)
        try:
            self.units = {p: u for p, (_, u) in self.mod.parameters(case).items()}
        except Exception:                                       # not a complete case yet
            pass
        n = STAGE_KEYS.index(stage) + 1
        fb.title(f"{'①②③④⑤'[n - 1]} {stage_label(self.physics, stage)}", HELP.get((self.physics, stage), ""))

    def draw(self):
        fb = self.fb
        if (self.physics, self.stage) == ("motion", "mesh"):
            self.table()
        else:
            for sec in self.mod.sections[self.stage]:
                now, extra = self.case.get(sec), OPTIONAL.get((self.physics, sec), {})
                if now is None and not extra:
                    continue
                value = {**extra, **now} if isinstance(now, dict) else extra if now is None else now
                if (self.physics, sec) == ("motion", "initial"):        # every joint, those left out start at 0
                    value = {k: {**dict.fromkeys(self._names("joint"), 0.0), **(value.get(k) or {})} for k in ("joint", "velocity")}
                if value in ({}, []):
                    continue
                if isinstance(value, (dict, list)):
                    fb.section(SECTION_LABELS.get(sec, sec))
                if sec == "material":
                    known = next((k for k, m in MATERIALS.items() if all(value.get(q) == m[q] for q in ("young", "poisson", "density"))), "")
                    fb.combo("재료 고르기", None, {"": "직접 넣기", **{k: m["name"] for k, m in MATERIALS.items()}}, value=known,
                             on_change=lambda k: k and self.put("material", dict(MATERIALS[k]), True))
                self.value(sec, value)
            if (self.physics, self.stage) == ("motion", "setup"):
                fb.section("모터의 모든 값 (모형 파일에 있는 것까지)")
                self.table(9)
        items = ITEMS.get((self.physics, self.stage), [])
        if (self.physics, self.stage) == ("mechanical", "geometry") and self.case["geometry"].get("type") != "solids":
            items = []
        if items:
            fb.section("더하기")
            for k in range(0, len(items), 3):
                fb.buttons([("＋ " + label, lambda a=sec, b=v, c=label: self.add(a, b, c), None) for label, sec, v in items[k: k + 3]])
        if (self.physics, self.stage) == ("motion", "geometry"):
            fb.buttons([("모형 파일 고르기 (URDF · MJCF)…", self.pick_model, "Accent.TButton")])
        fb.buttons([("이 단계를 글로 고치기 (JSON)…", self.as_text, None)])

    # --- values ---------------------------------------------------------------------------------------------
    def put(self, path, value, rebuild=False):
        self.b.set(path, value)
        if rebuild:
            self.app.on_case_changed(rebuild=True)

    def label(self, path, name):
        text, unit = LABELS.get(name, (name, ""))
        if path == "mesh.size":
            text = "사면체 크기 (비우면 자동)"
        if self.physics == "motion" and path.startswith("drive.radius"):
            text = "제어기가 쓰는 반지름"
        if self.physics == "motion" and path.startswith("actuator") and name == "force":
            text = "낼 수 있는 가장 큰 힘"
        return text, self.units.get(path) or self.units.get(path + "[0]") or unit

    def value(self, path, v, name=None):
        name = name or re.split(r"[.\[]", path)[-1]
        fb = self.fb
        if name == "on":
            return self.place(path, v)
        if isinstance(v, dict):
            for k, x in v.items():
                sub = f"{path}.{k}"
                if isinstance(x, dict) and k != "on":
                    fixed = {"response": "진동 응답", "value": "변위", "joint": "처음 각도 · 자리", "velocity": "처음 속도"} if path in ("analysis", "initial") or k == "value" else {}
                    self.head(sub, fixed.get(k, k), removable=k not in fixed or k == "response")
                self.value(sub, x, k)
            return None
        text, unit = self.label(path, name)
        if isinstance(v, list) and v and isinstance(v[0], dict):
            for i, x in enumerate(v):
                self.head(f"{path}[{i}]", f"{SECTION_LABELS.get(name, text)} {i + 1}", removable=True)
                self.value(f"{path}[{i}]", x, name)
            return None
        if name == "response" and v is None:
            return fb.combo(text, None, {False: "계산 안 함", True: "계산"}, value=False, on_change=lambda on: on and self.put(
                path, {"type": "base", "axis": "z", "from": 5.0, "to": 500.0, "points": 200}, True))
        if name in ("mjcf",):
            return fb.note(f"모형이 조건 안에 글로 들어 있습니다 ({len(v)} 글자). 아래 '글로 고치기' 로 바꿀 수 있습니다.")
        if isinstance(v, bool):
            return fb.combo(text, path, {True: "예", False: "아니요"}, value=v)
        choice = _match(CHOICES, path)
        if choice and not isinstance(v, (int, float)):
            shapes = _match(SHAPES, path)
            return fb.combo(text, None if shapes else path, choice, value=v, on_change=(lambda k: self.retype(path, k, shapes)) if shapes else None)
        row = fb._next()
        ttk.Label(fb.p, text=text, style="Panel.TLabel").grid(row=row, column=0, sticky="w", padx=(14, 6), pady=2)
        box = ttk.Frame(fb.p, style="Panel.TFrame")
        box.grid(row=row, column=1, columnspan=3, sticky="w", pady=2)
        if isinstance(v, list) and v and isinstance(v[0], list):
            for i, x in enumerate(v):
                line = ttk.Frame(box, style="Panel.TFrame")
                line.pack(anchor="w")
                self.boxes(line, f"{path}[{i}]", x, unit)
        elif isinstance(v, list) and 0 < len(v) <= 3 and name not in ("times", "values", "speed", "force", "formats", "sides"):
            self.boxes(box, path, v, unit)
        else:
            self.entry(box, path, v, 26 if isinstance(v, (str, list)) else 14)
            files = next((t for p, t in FILES.items() if path.startswith(p)), None) if name in ("file", "path") else None
            if files:
                ttk.Button(box, text="…", width=3, command=lambda: self.pick_file(path, files)).pack(side="left", padx=2)
            if unit:
                ttk.Label(box, text=unit, style="Sub.TLabel").pack(side="left", padx=4)
        return None

    def boxes(self, parent, path, values, unit):
        for i, x in enumerate(values):
            self.entry(parent, f"{path}[{i}]", x, 9)
        if unit:
            ttk.Label(parent, text=unit, style="Sub.TLabel").pack(side="left", padx=4)

    def entry(self, parent, path, v, width):
        """A box for a number, a text, or a list written with commas."""
        many = isinstance(v, list)
        start = ", ".join(map(show, v)) if many else show(v)
        var, state = tk.StringVar(value=start), {"text": start, "job": None}
        e = ttk.Entry(parent, textvariable=var, width=width)
        e.pack(side="left", padx=(0, 3))

        def one(text, old):
            text = text.strip()
            if not text and (old is None or path == "mesh.size"):
                return None
            if isinstance(old, (int, float)):
                return number(text, old)
            try:                                                # "min" or 0.02; a face number or its name
                return number(text, 0)
            except ValueError:
                return text

        def commit(_e=None):
            state["job"] = None
            text = var.get()
            if text == state["text"]:
                return
            try:
                new = [one(x, v[0] if v else "") for x in text.split(",") if x.strip()] if many else one(text, v)
            except ValueError:
                e.configure(style="Bad.TEntry")
                return
            e.configure(style="TEntry")
            state["text"] = text
            self.put(path, new)

        def later(_e=None):
            if state["job"]:
                e.after_cancel(state["job"])
            state["job"] = e.after(700, commit)
        for key in ("<Return>", "<FocusOut>"):
            e.bind(key, commit)
        e.bind("<KeyRelease>", later)

    def place(self, path, on):
        """Where on the surface: a plane, faces, a cylinder, or everything in a box."""
        if not isinstance(on, dict):
            on = {"faces": on}
        kind = next((k for k in ("plane", "cylinder", "faces", "box") if k in on), "plane")
        self.fb.combo("자리", None, {k: t for k, (t, _) in PLACES.items()}, value=kind, on_change=lambda k: self.put(path, copy.deepcopy(PLACES[k][1]), True))
        where = self.b.get(path)
        for k, v in on.items():
            if k == "faces":
                self.value(f"{path}.faces" if isinstance(where, dict) else path, v, "faces")
            else:
                self.value(f"{path}.{k}", v, k)
        if kind != "box" and "box" not in on:
            self.fb.buttons([("상자로 더 좁히기", lambda: self.put(path + ".box", [[-1.0, -1.0, -1.0], [1.0, 1.0, 1.0]], True), None)])

    def retype(self, path, kind, shapes):
        """Another type needs other values; what both have is kept."""
        owner = path.rsplit(".", 1)[0]
        old, new = self.b.get(owner) or {}, copy.deepcopy(shapes[kind])
        new.update({k: old[k] for k in old if k != "type" and (k in new or k in ("name", "quantity", "target", "axis") and path.startswith("input"))})
        self.put(owner, new)
        if owner == "geometry":
            self.b.set("mesh", {"cells": [20, 4, 2]} if kind == "box" else {"size": None, "grading": 0.3, "curvature": 2.0, "refine": []})
        self.app.on_case_changed(rebuild=True)

    # --- items ----------------------------------------------------------------------------------------------
    def head(self, path, text, removable):
        f = ttk.Frame(self.fb.p, style="Panel.TFrame")
        f.grid(row=self.fb._next(), column=0, columnspan=4, sticky="ew", padx=10, pady=(6, 0))
        ttk.Label(f, text="▪ " + text, style="Sec.TLabel").pack(side="left")
        if removable:
            ttk.Button(f, text="빼기", style="Tool.TButton", command=lambda: self.remove(path)).pack(side="right", padx=4)

    def add(self, section, value, label):
        value, now = copy.deepcopy(value), self.b.get(section)
        if section in ("input", "drag", "geometry.solids", "mesh.refine"):
            self.put(section, [*(now or []), value], True)
            return
        now = dict(now or {})
        if section == "drive":
            if now:
                return
            motors = [*self._names("actuator"), "", ""]
            self.put(section, {**value, "left": motors[0], "right": motors[1]}, True)
            return
        first = {"parts": "1", "actuator": next(iter(self._names("joint")), "motor")}.get(section, {"supports": "support", "loads": "load", "masses": "mass", "interfaces": "face", "probes": "point"}.get(section, "item"))
        name, i = first, 2
        while name in now:
            name, i = f"{first}{i}", i + 1
        name = simpledialog.askstring(label, "이름 (부품 재료는 부품 번호)", initialvalue=name, parent=self.app.root)
        if not name or not name.strip():
            return
        name = name.strip().replace(".", "_")
        if name in now:
            messagebox.showinfo(label, f"'{name}' 은(는) 이미 있습니다.", parent=self.app.root)
            return
        if section == "actuator":
            value["joint"] = name if name in self._names("joint") else first
        self.put(section, {**now, name: value}, True)

    def _names(self, section):
        return dict.fromkeys(p.split(".")[1] for p in self.units if p.startswith(section + "."))

    def remove(self, path):
        owner, last = re.fullmatch(r"(.*?)(?:\.([^.\[]+)|\[(\d+)\])", path).group(1), re.split(r"[.\[]", path)[-1].rstrip("]")
        now = copy.deepcopy(self.b.get(owner))
        if path == "analysis.response":
            now[last] = None
        else:
            del now[int(last) if isinstance(now, list) else last]
        self.put(owner, now, True)

    def pick_file(self, path, kinds):
        p = filedialog.askopenfilename(parent=self.app.root, title="파일 고르기", filetypes=[*kinds, ("모든 파일", "*.*")])
        if p:
            self.put(path, p, True)

    def pick_model(self):
        p = filedialog.askopenfilename(parent=self.app.root, title="로봇 모형", filetypes=[*FILES["model.file"], ("모든 파일", "*.*")])
        if not p:
            return
        model = {**{k: v for k, v in (self.b.get("model") or {}).items() if k != "mjcf"}, "file": p}
        self.b.set("model", model)
        for sec in ("joint", "body", "geom", "actuator", "input", "current"):      # they name parts of the old model
            self.b.set(sec, [] if sec == "input" else {})
        self.b.set("initial", {"joint": {}, "velocity": {}})
        self.b.set("drive", None)
        self.app.on_case_changed(rebuild=True)
        self.app.msg("정보", f"모형을 {Path(p).name} 으로 바꿨습니다. 옛 모형의 관절 · 모터 · 명령 값은 비웠습니다.", self.s.id)

    def as_text(self):
        secs = self.mod.sections[self.stage]
        case = self.app.project.effective_case(self.s)
        TextEditor(self.app, f"{self.s.id} · {stage_label(self.physics, self.stage)}", {k: case[k] for k in secs if k in case}, self._from_text)

    def _from_text(self, doc):
        secs = self.mod.sections[self.stage]
        if not isinstance(doc, dict) or set(doc) - set(secs):
            raise ValueError(f"이 단계의 항목만 적을 수 있습니다: {', '.join(secs)}")
        for k, v in doc.items():
            self.b.set(k, v)
        for k in secs:
            if k not in doc and self.b.get(k) is not None:
                self.b.remove(k)
        self.app.on_case_changed(rebuild=True)

    # --- all values of a model --------------------------------------------------------------------------------
    def table(self, height=22):
        secs = tuple(s + "." for s in self.mod.sections[self.stage])
        try:
            values = {p: v for p, v in self.mod.parameters(self.case).items() if p.startswith(secs)}
        except Exception as e:
            self.fb.note(f"모형을 읽지 못했습니다: {e}", "Err.TLabel")
            return
        ValueTable(self.fb, values, lambda p: get_path(self.case, p) is not None, lambda p, v: self.put(p, v), height)


class ValueTable:
    """Path, value and unit of many values, with a filter; double click to change one."""

    def __init__(self, fb, values, changed, put=None, height=22):
        self.values, self.changed, self.put = dict(values), changed, put
        bar = ttk.Frame(fb.p, style="Panel.TFrame")
        bar.grid(row=fb._next(), column=0, columnspan=4, sticky="ew", padx=10)
        ttk.Label(bar, text="찾기", style="Panel.TLabel").pack(side="left")
        self.find = tk.StringVar()
        ttk.Entry(bar, textvariable=self.find, width=24).pack(side="left", padx=6)
        self.find.trace_add("write", lambda *_: self.fill())
        self.tree = ttk.Treeview(fb.p, columns=("value", "unit"), height=height)
        for c, t, w in (("#0", "값", 215), ("value", "지금", 90), ("unit", "단위", 75)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor="w")
        self.tree.tag_configure("mine", foreground=COL["accent"])
        self.tree.grid(row=fb._next(), column=0, columnspan=4, sticky="ew", padx=10, pady=4)
        self.tree.bind("<Double-1>", self.edit)
        self.fill()

    def fill(self):
        self.tree.delete(*self.tree.get_children())
        words = self.find.get().split()
        for p, (v, unit) in self.values.items():
            if all(w in p for w in words):
                self.tree.insert("", "end", iid=p, text=p, values=(f"{v:.6g}", unit), tags=("mine",) if self.changed(p) else ())

    def edit(self, _e=None):
        for p in self.tree.selection():
            v, unit = self.values[p]
            new = simpledialog.askstring("값 고치기", f"{p} [{unit}]", initialvalue=show(v), parent=self.tree)
            try:
                new = None if new is None else number(new)
            except ValueError:
                messagebox.showerror("값 고치기", f"숫자가 아닙니다: {new}", parent=self.tree)
                return
            if new is not None and self.put:
                self.put(p, new)
                self.values[p] = (new, unit)
                self.tree.item(p, values=(f"{new:.6g}", unit), tags=("mine",))


class TextEditor(tk.Toplevel):
    """A part of a case as JSON text."""

    def __init__(self, app, title, doc, apply):
        super().__init__(app.root)
        self.title(title)
        self.geometry("760x620")
        self.transient(app.root)
        self.apply = apply
        bar = ttk.Frame(self, padding=6)
        bar.pack(side="bottom", fill="x")
        self.problem = ttk.Label(bar, text="", style="Err.TLabel", wraplength=480)
        self.problem.pack(side="left", fill="x", expand=True)
        ttk.Button(bar, text="닫기", command=self.destroy).pack(side="right", padx=4)
        ttk.Button(bar, text="적용", style="Accent.TButton", command=self.commit).pack(side="right")
        self.text = tk.Text(self, font=app.fonts["mono"], wrap="none", undo=True)
        self.text.pack(fill="both", expand=True)
        self.text.insert("1.0", json.dumps(doc, indent=2, ensure_ascii=False))

    def commit(self):
        try:
            self.apply(json.loads(self.text.get("1.0", "end")))
        except ValueError as e:
            self.problem.configure(text=f"적용하지 못했습니다: {e}")
        else:
            self.destroy()
