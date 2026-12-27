"""Input panels for each stage. Every input box starts filled with a usable default."""
from __future__ import annotations

import tkinter as tk
from tkinter import ttk

import numpy as np

from ..core import workflow as wf
from ..core.case import get_path
from ..physics.cfd import fvm
from ..physics.cfd.boundary import side_names
from ..physics.cfd.grid import AXES
from ..physics.cfd.module import (BC_LABELS, MATERIALS, SCHEME_LABELS, SIDE_LABELS, TURB_LABELS,
                                  reynolds_estimate)
from ..physics.cfd.solver import DEFAULT_RELAX, DEFAULT_TURB_RELAX
from .plots import FIELD_LABELS, Tooltip
from .theme import COL, STATUS_COL

PROFILE_LABELS = {"uniform": "균일", "parabolic": "포물선 (층류 발달)", "power_1_7": "1/7 멱법칙 (난류 발달)"}
GRADING_LABELS = {"uniform": "균일", "min": "최소 쪽 벽 조밀", "max": "최대 쪽 벽 조밀", "both": "양쪽 벽 조밀",
                  "focus": "물체 주변 조밀"}


class ScrollFrame(ttk.Frame):
    def __init__(self, master):
        super().__init__(master, style="Panel.TFrame")
        self.canvas = tk.Canvas(self, bg=COL["panel"], highlightthickness=0)
        self.vsb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, style="Panel.TFrame")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(self._win, width=e.width))
        self.canvas.configure(yscrollcommand=self.vsb.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.vsb.pack(side="right", fill="y")
        self.bind_all("<MouseWheel>", self._wheel, add="+")
        for button in ("<Button-4>", "<Button-5>"):             # the wheel of X11
            self.bind_all(button, self._wheel, add="+")

    def _wheel(self, e):
        w = self.winfo_containing(e.x_root, e.y_root)
        while w is not None:
            if w is self.canvas:
                self.canvas.yview_scroll({4: -3, 5: 3}.get(e.num, int(-e.delta / 120)), "units")
                return
            w = getattr(w, "master", None)

    def clear(self):
        for c in self.inner.winfo_children():
            c.destroy()
        self.canvas.yview_moveto(0)


class FormBuilder:
    """Grid-based form rows bound to case paths through the binder."""

    def __init__(self, parent, binder, fonts):
        self.p = parent
        self.b = binder
        self.fonts = fonts
        self.r = 0
        self.p.columnconfigure(1, weight=1)

    def _next(self):
        self.r += 1
        return self.r - 1

    def title(self, text, sub=""):
        ttk.Label(self.p, text=text, style="Head.TLabel").grid(row=self._next(), column=0, columnspan=4, sticky="w",
                                                              padx=10, pady=(10, 0))
        if sub:
            self.note(sub)

    def note(self, text, style="Sub.TLabel"):
        lb = ttk.Label(self.p, text=text, style=style, wraplength=360, justify="left")
        lb.grid(row=self._next(), column=0, columnspan=4, sticky="w", padx=10, pady=(2, 4))
        return lb

    def section(self, text):
        f = ttk.Frame(self.p, style="Panel.TFrame")
        f.grid(row=self._next(), column=0, columnspan=4, sticky="ew", padx=6, pady=(10, 2))
        ttk.Label(f, text=text, style="Sec.TLabel").pack(side="left", padx=4)
        tk.Frame(f, height=1, bg=COL["line"]).pack(side="left", fill="x", expand=True, padx=6)

    def label(self, text, row=None, col=0, tip=""):
        lb = ttk.Label(self.p, text=text, style="Panel.TLabel")
        lb.grid(row=self.r if row is None else row, column=col, sticky="w", padx=(14, 6), pady=2)
        if tip:
            Tooltip(lb, tip)
        return lb

    def entry(self, label, path, unit="", kind=float, scale=1.0, minv=None, maxv=None, tip="", width=12,
              on_commit=None, parent=None, row=None, col=1, positive=False):
        p = parent or self.p
        rr = self._next() if row is None else row
        if label:
            lb = ttk.Label(p, text=label, style="Panel.TLabel")
            lb.grid(row=rr, column=col - 1, sticky="w", padx=(14, 6), pady=2)
            if tip:
                Tooltip(lb, tip)
        val = self.b.get(path)
        var = tk.StringVar(value=_fmt(val, kind, scale))
        e = ttk.Entry(p, textvariable=var, width=width)
        e.grid(row=rr, column=col, sticky="w", pady=2)
        if unit:
            ttk.Label(p, text=unit, style="Sub.TLabel").grid(row=rr, column=col + 1, sticky="w", padx=(4, 10))
        if tip:
            Tooltip(e, tip)
        state = {"job": None, "shown": var.get()}

        def commit(_e=None):
            state["job"] = None
            if var.get() == state["shown"]:             # looked at, not changed: the box shows fewer digits than the value has
                e.configure(style="TEntry")
                return
            txt = var.get().strip().replace(",", ".")
            try:
                v = kind(float(txt)) if kind is int else kind(txt)
                if kind is float:
                    v = v / scale
                if (minv is not None and v < minv) or (maxv is not None and v > maxv) or (positive and v <= 0):
                    raise ValueError
            except (ValueError, TypeError):
                e.configure(style="Bad.TEntry")
                return
            e.configure(style="TEntry")
            state["shown"] = var.get()
            if self.b.get(path) != v:
                self.b.set(path, v)
                if on_commit:
                    on_commit(v)

        def later(_e=None):
            if state["job"]:
                e.after_cancel(state["job"])
            state["job"] = e.after(600, commit)

        e.bind("<Return>", commit)
        e.bind("<FocusOut>", commit)
        e.bind("<KeyRelease>", later)
        return var

    def combo(self, label, path, options: dict, tip="", on_change=None, width=22, value=None, parent=None,
              row=None, col=1):
        p = parent or self.p
        rr = self._next() if row is None else row
        if label:
            lb = ttk.Label(p, text=label, style="Panel.TLabel")
            lb.grid(row=rr, column=col - 1, sticky="w", padx=(14, 6), pady=2)
            if tip:
                Tooltip(lb, tip)
        cur = value if value is not None else (self.b.get(path) if path else None)
        labels = list(options.values())
        var = tk.StringVar(value=options.get(cur, labels[0] if labels else ""))
        cb = ttk.Combobox(p, textvariable=var, values=labels, state="readonly", width=width)
        cb.grid(row=rr, column=col, columnspan=2, sticky="w", pady=2)
        inv = {v: k for k, v in options.items()}

        def changed(_e=None):
            key = inv.get(var.get())
            if path:
                self.b.set(path, key)
            if on_change:
                on_change(key)

        cb.bind("<<ComboboxSelected>>", changed)
        return var

    def buttons(self, items):
        f = ttk.Frame(self.p, style="Panel.TFrame")
        f.grid(row=self._next(), column=0, columnspan=4, sticky="w", padx=10, pady=6)
        out = []
        for text, cmd, style in items:
            b = ttk.Button(f, text=text, command=cmd, style=style or "TButton")
            b.pack(side="left", padx=(0, 6))
            out.append(b)
        return out


def _fmt(v, kind, scale=1.0):
    if v is None:
        return ""
    if kind is int:
        return str(int(v))
    if kind is float:
        try:
            return f"{float(v) * scale:.6g}"
        except (TypeError, ValueError):
            return str(v)
    return str(v)


# ----------------------------------------------------------------------
# Stage panels
# ----------------------------------------------------------------------
def linked_banner(fb: FormBuilder, app, system, stage):
    if stage in system.links:
        src = system.links[stage]
        fb.note(f"↳ 이 단계는 시스템 {src}의 데이터를 함께 씁니다. 여기서 바꾸면 {src}도 바뀝니다.", "Warn.TLabel")
        fb.buttons([(f"연결 끊기 (복사본으로 따로 쓰기)", lambda: app.unlink(system.id, stage), None)])


def geometry_panel(fb: FormBuilder, app, system, case):
    dim = len(case["geometry"]["size"])
    fb.title("① 형상 — 계산 영역", "유체가 흐르는 영역을 직사각형(2D) 또는 직육면체(3D)로 정합니다. 단위는 미터(m)입니다.")
    linked_banner(fb, app, system, "geometry")
    fb.combo("차원", None, {2: "2D (평면)", 3: "3D (공간)"}, value=dim,
             tip="3D로 바꾸면 z 방향 깊이와 앞/뒤 경계(기본: 대칭면)가 추가됩니다.",
             on_change=lambda d: app.change_dimension(system, int(d)))
    fb.section("영역 크기")
    names = {0: "가로 (x)", 1: "세로 (y)", 2: "깊이 (z)"}
    for a in range(dim):
        fb.entry(names[a], f"geometry.size[{a}]", "m", positive=True)
    fb.section("원점 (영역의 최소 모서리 좌표)")
    for a in range(dim):
        fb.entry(f"{AXES[a]}0", f"geometry.origin[{a}]", "m")
    fb.section("물체 (고체 형상)")
    fb.note("유체 안의 고체입니다. 위에서부터 차례로 적용되며, '구멍'은 앞의 고체를 파냅니다 "
            "(예: 큰 상자 + 원기둥 구멍 = 관 내부 유동). 물체에 걸리는 힘(항력·양력)이 결과에 나옵니다.")
    obs = case["geometry"].get("obstacles", []) or []
    for i, ob in enumerate(obs):
        shape_editor(fb, app, system, i, ob, dim)
    fb.buttons([("+ 상자", lambda: app.add_shape(system, "box"), None),
                ("+ 원기둥" if dim == 3 else "+ 원", lambda: app.add_shape(system, "cylinder"), None),
                ("+ NACA 익형", lambda: app.add_shape(system, "naca"), None)])
    fb.buttons(([("+ 구", lambda: app.add_shape(system, "sphere"), None)] if dim == 3 else []) +
               [("+ 다각형", lambda: app.add_shape(system, "polygon"), None),
                ("CAD·도면 파일 가져오기…", lambda: app.import_shape_file(system), "Accent.TButton")])
    fb.note("가져올 수 있는 파일: STEP·IGES·BREP, STL·OBJ·3MF·PLY·OFF·glTF, DXF(·DWG*), 익형 좌표 .dat. "
            "*DWG 는 무료 ODA File Converter 가 있을 때. 그 밖의 형식은 원래 프로그램에서 STEP/STL 로 내보내세요.")


SHAPE_LABELS = {"box": "상자", "cylinder": "원기둥/원", "sphere": "구", "naca": "NACA 익형",
                "polygon": "다각형", "file": "CAD 파일"}


def _vec_entries(fb, fr, row, label, path, n, unit="m", width=8):
    ttk.Label(fr, text=label, style="Panel.TLabel").grid(row=row, column=0, sticky="w", padx=(0, 6))
    sub = ttk.Frame(fr, style="Panel.TFrame")
    sub.grid(row=row, column=1, columnspan=3, sticky="w")
    for a in range(n):
        ttk.Label(sub, text=AXES[a], style="Sub.TLabel").grid(row=0, column=2 * a, padx=(4, 1))
        fb.entry("", f"{path}[{a}]", "", parent=sub, row=0, col=2 * a + 1, width=width)
    if unit:
        ttk.Label(sub, text=unit, style="Sub.TLabel").grid(row=0, column=2 * n, padx=4)


def _range_entries(fb, fr, row, label, path):
    ttk.Label(fr, text=label, style="Panel.TLabel").grid(row=row, column=0, sticky="w")
    fb.entry("", f"{path}[0]", "", parent=fr, row=row, col=1, width=9)
    ttk.Label(fr, text="~", style="Panel.TLabel").grid(row=row, column=2)
    fb.entry("", f"{path}[1]", "m", parent=fr, row=row, col=3, width=9)


def shape_editor(fb, app, system, i, ob, dim):
    t = ob.get("type", "box")
    base = f"geometry.obstacles[{i}]"
    title = f"{i + 1}. {ob.get('name', SHAPE_LABELS.get(t, t))}  [{SHAPE_LABELS.get(t, t)}]"
    fr = ttk.LabelFrame(fb.p, text=title, padding=(6, 2))
    fr.grid(row=fb._next(), column=0, columnspan=4, sticky="ew", padx=10, pady=3)
    top = ttk.Frame(fr, style="Panel.TFrame")
    top.grid(row=0, column=0, columnspan=4, sticky="w")
    fb.combo("", f"{base}.mode", {"solid": "고체", "hole": "구멍 (빼기)"}, parent=top, row=0, col=1, width=10,
             value=ob.get("mode", "solid"))
    ttk.Button(top, text="영역 가운데로", style="Tool.TButton",
               command=lambda: app.center_shape(system, i)).grid(row=0, column=3, padx=4)
    ttk.Button(top, text="삭제", style="Tool.TButton",
               command=lambda: app.remove_obstacle(system, i)).grid(row=0, column=4)
    r = 1
    if t == "box":
        for a in range(dim):
            ttk.Label(fr, text=f"{AXES[a]} 범위", style="Panel.TLabel").grid(row=r, column=0, sticky="w")
            fb.entry("", f"{base}.min[{a}]", "", parent=fr, row=r, col=1, width=9)
            ttk.Label(fr, text="~", style="Panel.TLabel").grid(row=r, column=2)
            fb.entry("", f"{base}.max[{a}]", "m", parent=fr, row=r, col=3, width=9)
            r += 1
    elif t in ("cylinder", "sphere"):
        _vec_entries(fb, fr, r, "중심", f"{base}.center", dim)
        r += 1
        fb.entry("반지름", f"{base}.radius", "m", parent=fr, row=r, col=1, positive=True, width=9)
        r += 1
        if t == "cylinder" and dim == 3:
            fb.combo("축 방향", f"{base}.axis", {"x": "x", "y": "y", "z": "z"}, parent=fr, row=r, col=1, width=6)
            r += 1
            fb.entry("길이", f"{base}.length", "m", parent=fr, row=r, col=1, positive=True, width=9)
            r += 1
    elif t == "naca":
        fb.entry("NACA 코드", f"{base}.code", "4자리 (예: 0012, 2412)", kind=str, parent=fr, row=r, col=1, width=8)
        r += 1
        fb.entry("시위 길이", f"{base}.chord", "m", parent=fr, row=r, col=1, positive=True, width=9)
        r += 1
        _vec_entries(fb, fr, r, "앞전 위치", f"{base}.position", 2)
        r += 1
        fb.entry("받음각", f"{base}.angle", "° (+ 는 앞전이 위로)", parent=fr, row=r, col=1, width=9)
        r += 1
        if dim == 3:
            _range_entries(fb, fr, r, "폭 z 범위", f"{base}.span")
            r += 1
    elif t == "polygon":
        polygon_entry(app, fr, r, base, ob)
        r += 1
        if dim == 3:
            _range_entries(fb, fr, r, "z 범위", f"{base}.z")
            r += 1
    elif t == "file":
        from pathlib import Path
        ttk.Label(fr, text=Path(ob.get("path", "")).name, style="Sec.TLabel").grid(
            row=r, column=0, columnspan=3, sticky="w")
        ttk.Button(fr, text="다른 파일…", style="Tool.TButton",
                   command=lambda: app.import_shape_file(system, replace=i)).grid(row=r, column=3, sticky="e")
        r += 1
        fb.combo("파일 단위", f"{base}.unit", {"mm": "mm", "cm": "cm", "m": "m", "in": "inch", "ft": "ft"},
                 parent=fr, row=r, col=1, width=6, on_change=lambda k: app.refresh_panel())
        r += 1
        info = app.shape_info(ob, dim)
        if info:
            ttk.Label(fr, text=info, style="Sub.TLabel", wraplength=330, justify="left").grid(
                row=r, column=0, columnspan=4, sticky="w")
            r += 1
        kind = app.shape_kind(ob)
        if dim == 2 and kind == "mesh":
            fb.entry("자를 높이 z", f"{base}.section_z", "m (3D 모델의 단면)", parent=fr, row=r, col=1, width=9)
            r += 1
        if dim == 3 and kind == "loops":
            _range_entries(fb, fr, r, "z 범위", f"{base}.z")
            r += 1
    ttk.Label(fr, text="이동 · 회전 · 배율", style="Sub.TLabel").grid(row=r, column=0, sticky="w", pady=(4, 0))
    r += 1
    _vec_entries(fb, fr, r, "이동", f"{base}.transform.translate", dim)
    r += 1
    if dim == 2:
        fb.entry("회전", f"{base}.transform.rotate", "° (반시계)", parent=fr, row=r, col=1, width=9)
    else:
        _vec_entries(fb, fr, r, "회전", f"{base}.transform.rotate", 3, unit="° (x, y, z 축 순서)")
    r += 1
    fb.entry("배율", f"{base}.transform.scale", "배", parent=fr, row=r, col=1, positive=True, width=9)
    r += 1
    energy = bool(app.project.effective_case(system).get("model", {}).get("energy"))
    if energy and ob.get("mode", "solid") != "hole":
        from ..physics.cfd.module import SOLID_MATERIALS
        th = ob.get("thermal") or {}
        ttk.Label(fr, text="열 (온도 계산)", style="Sub.TLabel").grid(row=r, column=0, sticky="w", pady=(4, 0))
        r += 1

        def set_solid(key, base=base):
            app.binder.set(f"{base}.thermal.conductivity", SOLID_MATERIALS[key]["conductivity"])
            app.refresh_panel()

        cur = next((k for k, v in SOLID_MATERIALS.items()
                    if abs(v["conductivity"] - float(th.get("conductivity", 237.0))) < 1e-9), None)
        fb.combo("고체 재료", None, {k: v["label"] for k, v in SOLID_MATERIALS.items()},
                 value=cur or "aluminium", on_change=set_solid, parent=fr, row=r, col=1, width=16)
        r += 1
        if "conductivity" not in th:
            app.binder.set_quiet(f"{base}.thermal.conductivity", 237.0)
        fb.entry("열전도율", f"{base}.thermal.conductivity", "W/(m·K)", parent=fr, row=r, col=1, positive=True, width=9)
        r += 1
        fb.entry("발열량", f"{base}.thermal.heat_power", "W" if dim == 3 else "W/m (깊이 1 m 당)",
                 parent=fr, row=r, col=1, width=9)
        r += 1
        fixed = th.get("temperature") is not None

        def set_fixed(on, base=base):
            app.binder.set(f"{base}.thermal.temperature", 330.0 if on else None)
            app.refresh_panel()

        fb.combo("온도 고정", None, {False: "아니오 (계산)", True: "예 (고정)"}, value=fixed, on_change=set_fixed,
                 parent=fr, row=r, col=1, width=12)
        r += 1
        if fixed:
            fb.entry("고정 온도", f"{base}.thermal.temperature", "K", parent=fr, row=r, col=1, width=9)


def polygon_entry(app, fr, row, base, ob):
    """Points as text: 'x,y; x,y; ...' (one loop)."""
    pts = ob.get("points") or (ob.get("loops") or [[]])[0]
    txt = "; ".join(f"{p[0]:.6g},{p[1]:.6g}" for p in pts)
    ttk.Label(fr, text="꼭짓점 (x,y; …)", style="Panel.TLabel").grid(row=row, column=0, sticky="w")
    var = tk.StringVar(value=txt)
    e = ttk.Entry(fr, textvariable=var, width=34)
    e.grid(row=row, column=1, columnspan=3, sticky="w")

    def commit(_e=None):
        try:
            new = [[float(c) for c in item.split(",")[:2]] for item in var.get().split(";") if item.strip()]
            if len(new) < 3 or any(len(q) < 2 for q in new):
                raise ValueError
        except ValueError:
            e.configure(style="Bad.TEntry")
            return
        e.configure(style="TEntry")
        app.binder.set(f"{base}.points", new)
        if "loops" in ob:
            app.binder.set(f"{base}.loops", [new])

    e.bind("<Return>", commit)
    e.bind("<FocusOut>", commit)


def mesh_panel(fb: FormBuilder, app, system, case, info):
    dim = len(case["geometry"]["size"])
    fb.title("② 격자 — 계산 칸 나누기", "영역을 작은 칸(셀)으로 나눕니다. 칸이 많을수록 정확하지만 느려집니다. "
                                    "벽 근처를 촘촘히 하면 벽 마찰을 더 정확히 계산합니다.")
    linked_banner(fb, app, system, "mesh")
    fb.section("방향별 셀 수와 분포")
    for a in range(dim):
        fb.entry(f"{AXES[a]} 방향 셀 수", f"mesh.cells[{a}]", "개", kind=int, minv=1, maxv=2000)
        g = (case["mesh"].get("grading") or [{"type": "uniform"}] * dim)[a]
        if g.get("type") == "wall_refined":
            cur = g.get("side", "both")
        elif g.get("type", "uniform") in ("uniform", "focus"):
            cur = g.get("type", "uniform")
        else:
            cur = None
        if cur is None:
            fb.note(f"  {AXES[a]} 방향: 파일에서 지정한 분포({g.get('type')}, 비율 {g.get('ratio')})를 사용합니다.")
            continue
        size = float(case["geometry"]["size"][a])
        n = int(case["mesh"]["cells"][a])
        first = float(g.get("first_cell", size / n / 5.0))

        def set_grading(key, a=a, first=first):
            if key == "uniform":
                app.binder.set(f"mesh.grading[{a}]", {"type": "uniform"})
            elif key == "focus":
                app.focus_mesh(system, axes=[a])
            else:
                app.binder.set(f"mesh.grading[{a}]", {"type": "wall_refined", "side": key, "first_cell": first})
            app.refresh_panel()

        fb.combo(f"{AXES[a]} 방향 분포", None, GRADING_LABELS, value=cur, on_change=set_grading,
                 tip="벽 쪽을 조밀하게 하면 첫 셀 높이를 직접 정할 수 있고, '물체 주변 조밀'은 정한 구간에 셀을 모읍니다.")
        if cur == "focus":
            fr = ttk.Frame(fb.p, style="Panel.TFrame")
            fr.grid(row=fb._next(), column=0, columnspan=4, sticky="w", padx=14)
            ttk.Label(fr, text="  조밀 구간", style="Panel.TLabel").grid(row=0, column=0, sticky="w")
            fb.entry("", f"mesh.grading[{a}].start", "", parent=fr, row=0, col=1, width=8)
            ttk.Label(fr, text="~", style="Panel.TLabel").grid(row=0, column=2)
            fb.entry("", f"mesh.grading[{a}].end", "m", parent=fr, row=0, col=3, width=8)
            fb.entry("  바깥쪽 성장률", f"mesh.grading[{a}].growth", "배 (1.05~1.2)", minv=1.0, maxv=2.0)
        elif cur != "uniform":
            fb.entry(f"  벽 첫 셀 높이", f"mesh.grading[{a}].first_cell", "m", positive=True,
                     tip="난류(k-ω SST)는 y+≈1이 되도록 작게 잡습니다.")
    if case["geometry"].get("obstacles"):
        fb.buttons([("물체 주변에 셀 모으기 (모든 방향)", lambda: app.focus_mesh(system), None)])
    fb.section("격자 정보")
    if info:
        lines = [f"총 셀 수: {info['cell_count']:,}  (유체 {info['fluid_cells']:,} · 장애물 {info['solid_cells']:,})",
                 "최소 셀 크기: " + ", ".join(f"{AXES[a]} {v:.3g} m" for a, v in enumerate(info["min_cell_size"])),
                 "최대 셀 크기: " + ", ".join(f"{AXES[a]} {v:.3g} m" for a, v in enumerate(info["max_cell_size"])),
                 f"최대 종횡비: {info['max_aspect_ratio']:.1f}"]
        if info.get("yplus") is not None:
            lines.append(f"예상 벽 첫 셀 y+: 약 {info['yplus']:.1f}  (k-ω SST 권장 ≈ 1)")
        fb.note("\n".join(lines), "Panel.TLabel")
        est = estimate_time(info["cell_count"], dim)
        fb.note(f"예상 계산 시간: {est}")
    fb.buttons([("격자 다시 그리기", app.refresh_panel, None)])


def estimate_time(n, dim):
    per_it = n * (2.5e-6 if dim == 2 else 6e-6)
    total = per_it * 600
    if total < 60:
        return f"약 {max(1, round(total))}초 (반복 600회 기준, 대략)"
    return f"약 {total / 60:.0f}분 (반복 600회 기준, 대략)"


def setup_panel(fb: FormBuilder, app, system, case):
    dim = len(case["geometry"]["size"])
    fb.title("③ 조건 설정 — 유체와 경계", "어떤 유체가, 어디로 들어와서 어디로 나가는지 정합니다.")
    linked_banner(fb, app, system, "setup")
    fb.section("유체 (재료)")
    mat = case.get("material", {})
    preset = mat.get("name", "custom") if mat.get("name") in MATERIALS else "custom"

    def set_mat(key):
        m = MATERIALS[key]
        app.binder.set("material", {"name": key, **{k: v for k, v in m.items() if k != "label"}})
        app.refresh_panel()

    fb.combo("유체 종류", None, {k: v["label"] for k, v in MATERIALS.items()}, value=preset, on_change=set_mat)
    fb.entry("밀도 ρ", "material.density", "kg/m³", positive=True)
    fb.entry("점성계수 μ", "material.viscosity", "Pa·s", positive=True, tip="동점성계수 ν = μ/ρ")
    re = reynolds_estimate(case)
    if re:
        Re, L, U, basis = re
        if basis == "물체 크기":
            regime = "물체 경계층은 층류 영역" if Re < 5e5 else "물체 경계층도 난류 영역"
        else:
            regime = "층류 영역" if Re < 2000 else ("천이 영역" if Re < 4000 else "난류 영역")
        fb.note(f"레이놀즈 수 Re ≈ {Re:,.0f}  ({basis} {L:.3g} m, 속도 {U:.3g} m/s 기준 · {regime})", "Panel.TLabel")
    fb.section("유동 모델")
    fb.combo("모델", "model.turbulence", TURB_LABELS, on_change=lambda k: app.refresh_panel(),
             tip="Re가 대략 2300을 넘는 내부 유동은 난류입니다. 난류는 벽 근처 격자를 촘촘히 하세요.")
    if case.get("model", {}).get("turbulence") == "k-omega-sst":
        fb.combo("벽 처리", "model.wall_treatment",
                 {"resolved": "벽 해상 (첫 셀 y+≈1, 정확)", "automatic": "자동 벽함수 (y+ 1~300, 거친 격자 가능)"},
                 value=case.get("model", {}).get("wall_treatment", "resolved"), on_change=lambda k: app.on_case_changed(),
                 tip="자동 벽함수는 격자가 촘촘하면 벽 해상과 같고, 거칠면 로그 법칙으로 벽 마찰을 계산합니다.")
    g = case.get("model", {}).get("gravity", [0.0] * dim)
    fr = ttk.Frame(fb.p, style="Panel.TFrame")
    rr = fb._next()
    ttk.Label(fb.p, text="중력 가속도", style="Panel.TLabel").grid(row=rr, column=0, sticky="w", padx=(14, 6))
    fr.grid(row=rr, column=1, columnspan=3, sticky="w")
    for a in range(dim):
        fb.entry("", f"model.gravity[{a}]", "", parent=fr, row=0, col=a * 2 + 1, width=7)
        ttk.Label(fr, text=AXES[a], style="Sub.TLabel").grid(row=0, column=a * 2, padx=(4, 1))
    ttk.Label(fr, text="m/s²", style="Sub.TLabel").grid(row=0, column=dim * 2 + 1, padx=4)
    energy = bool(case.get("model", {}).get("energy"))

    def set_energy(on):
        app.binder.set("model.energy", bool(on))
        if on:
            m = case.get("material", {})
            preset = MATERIALS.get(m.get("name"), MATERIALS["custom"])
            for key in ("specific_heat", "conductivity", "thermal_expansion"):
                if key not in m:
                    app.binder.set(f"material.{key}", preset[key])
            if "temperature" not in (case.get("initial") or {}):
                app.binder.set("initial.temperature", 293.15)
        app.refresh_panel()

    fb.combo("온도 계산", None, {False: "끄기", True: "켜기 (열전달·자연대류)"}, value=energy, on_change=set_energy,
             tip="켜면 유체와 고체 물체의 온도, 벽 열유속, 부력(자연대류)을 계산합니다.")
    if energy:
        fb.entry("비열 cp", "material.specific_heat", "J/(kg·K)", positive=True)
        fb.entry("열전도율 k", "material.conductivity", "W/(m·K)", positive=True)
        fb.entry("열팽창계수 β", "material.thermal_expansion", "1/K (부력용, 이상기체 ≈ 1/T)", minv=0)
        fb.entry("초기 온도", "initial.temperature", "K (°C + 273.15)")
        fb.entry("부력 기준 온도", "model.reference_temperature", "K (비우면 초기 온도)")
        fb.note("부력(자연대류)은 위의 중력 가속도가 0이 아니고 열팽창계수가 0보다 클 때 계산됩니다.")
    fb.section("경계조건 (각 면)")
    turb = case.get("model", {}).get("turbulence") == "k-omega-sst"
    for s in side_names(dim):
        bc = case["boundaries"].get(s, {"type": "wall"})
        box = ttk.LabelFrame(fb.p, text=SIDE_LABELS[s], padding=(6, 2))
        box.grid(row=fb._next(), column=0, columnspan=4, sticky="ew", padx=10, pady=3)
        box.columnconfigure(1, weight=1)

        def set_type(key, s=s):
            new = {"type": key}
            if key == "velocity_inlet":
                new.update({"speed": 1.0, "profile": "uniform", "turbulence_intensity": 0.05, "viscosity_ratio": 10.0})
            elif key == "pressure_outlet":
                new.update({"pressure": 0.0, "turbulence_intensity": 0.05, "viscosity_ratio": 10.0})
            elif key == "moving_wall":
                v = [0.0] * dim
                v[1 if s[0] != "y" else 0] = 1.0
                new["velocity"] = v
            app.binder.set(f"boundaries.{s}", new)
            app.refresh_panel()

        fb.combo("종류", None, BC_LABELS, value=bc.get("type", "wall"), on_change=set_type, parent=box, row=0, col=1)
        t = bc.get("type")
        row = 1
        if t == "velocity_inlet":
            fb.entry("유입 속도", f"boundaries.{s}.speed", "m/s", parent=box, row=row, col=1, minv=0)
            fb.combo("속도 분포", f"boundaries.{s}.profile", PROFILE_LABELS, parent=box, row=row + 1, col=1,
                     tip="입구 속도의 모양. 이미 발달한 유동이면 포물선(층류) 또는 1/7 멱법칙(난류).")
            row += 2
        if t in ("velocity_inlet", "pressure_outlet") and turb:
            fb.entry("난류 강도", f"boundaries.{s}.turbulence_intensity", "%", scale=100.0, parent=box, row=row, col=1,
                     minv=0, tip="보통 1%(낮음) · 5%(보통) · 10%(높음)")
            fb.entry("난류 점성비", f"boundaries.{s}.viscosity_ratio", "μt/μ", parent=box, row=row + 1, col=1,
                     positive=True)
            row += 2
        if t == "pressure_outlet":
            fb.entry("출구 압력 (게이지)", f"boundaries.{s}.pressure", "Pa", parent=box, row=row, col=1)
            row += 1
        if t == "moving_wall":
            a_n = AXES.index(s[0])
            for c in range(dim):
                if c == a_n:
                    continue
                fb.entry(f"벽 속도 {AXES[c]}", f"boundaries.{s}.velocity[{c}]", "m/s", parent=box, row=row, col=1)
                row += 1
        if energy:
            row = thermal_bc_fields(fb, app, box, row, s, bc)
    fb.section("초기값 (계산 시작 값)")
    for a in range(dim):
        fb.entry(f"속도 {AXES[a]}", f"initial.velocity[{a}]", "m/s")
    fb.entry("압력", "initial.pressure", "Pa")


THERMAL_LABELS = {"adiabatic": "단열 (열 안 통함)", "temperature": "온도 고정", "heat_flux": "열유속 지정",
                  "convection": "바깥 공기와 대류"}


def thermal_bc_fields(fb, app, box, row, side, bc):
    t = bc.get("type")
    if t in ("velocity_inlet", "pressure_outlet"):
        lab = "유입 온도" if t == "velocity_inlet" else "역류 온도"
        fb.entry(lab, f"boundaries.{side}.temperature", "K", parent=box, row=row, col=1)
        return row + 1
    if t not in ("wall", "moving_wall"):
        ttk.Label(box, text="열: 대칭면 (열 안 통함)", style="Sub.TLabel").grid(row=row, column=0, columnspan=3, sticky="w")
        return row + 1
    th = bc.get("thermal") or {"type": "adiabatic"}

    def set_th(key, side=side):
        new = {"type": key}
        if key == "temperature":
            new["temperature"] = 303.15
        elif key == "heat_flux":
            new["heat_flux"] = 100.0
        elif key == "convection":
            new.update({"h": 10.0, "t_inf": 293.15})
        app.binder.set(f"boundaries.{side}.thermal", new)
        app.refresh_panel()

    fb.combo("열 조건", None, THERMAL_LABELS, value=th.get("type", "adiabatic"), on_change=set_th,
             parent=box, row=row, col=1)
    row += 1
    tt = th.get("type", "adiabatic")
    if tt == "temperature":
        fb.entry("벽 온도", f"boundaries.{side}.thermal.temperature", "K", parent=box, row=row, col=1)
        row += 1
    elif tt == "heat_flux":
        fb.entry("열유속", f"boundaries.{side}.thermal.heat_flux", "W/m² (+ = 유체로 들어감)", parent=box, row=row, col=1)
        row += 1
    elif tt == "convection":
        fb.entry("대류 계수 h", f"boundaries.{side}.thermal.h", "W/(m²·K)", parent=box, row=row, col=1, positive=True)
        fb.entry("바깥 온도", f"boundaries.{side}.thermal.t_inf", "K", parent=box, row=row + 1, col=1)
        row += 2
    return row


def solve_panel(fb: FormBuilder, app, system, case, status):
    fb.title("④ 계산 — 풀이 설정과 실행", "모든 값에는 기본값이 들어 있습니다. 수렴이 잘 안 되면 완화계수를 낮추세요.")
    linked_banner(fb, app, system, "solve")
    sol = case.get("solver", {})

    def set_alg(key):
        # switch the relaxation defaults together with the algorithm when they are still the defaults
        old = "SIMPLEC" if key == "SIMPLE" else "SIMPLE"
        rel = sol.get("relaxation", {})
        if (abs(rel.get("pressure", -1) - DEFAULT_RELAX[old]["pressure"]) < 1e-12 and
                abs(rel.get("momentum", -1) - DEFAULT_RELAX[old]["momentum"]) < 1e-12):
            app.binder.set("solver.relaxation.pressure", DEFAULT_RELAX[key]["pressure"])
            app.binder.set("solver.relaxation.momentum", DEFAULT_RELAX[key]["momentum"])
        app.refresh_panel()

    fb.section("풀이 방법")
    fb.combo("압력-속도 연성", "solver.algorithm", {"SIMPLE": "SIMPLE", "SIMPLEC": "SIMPLEC (빠름, 권장)"},
             on_change=set_alg, tip="SIMPLEC는 압력 완화계수를 1로 둘 수 있어 보통 더 빨리 수렴합니다.")
    fb.combo("대류항 기법", "solver.scheme", {k: v for k, v in SCHEME_LABELS.items() if k in fvm.SCHEMES})
    fb.section("완화계수 (0 초과 1 이하)")
    alg = str(sol.get("algorithm", "SIMPLE")).upper()
    d = DEFAULT_RELAX.get(alg, DEFAULT_RELAX["SIMPLE"])
    fb.entry("압력", "solver.relaxation.pressure", f"기본 {d['pressure']:g}", minv=1e-6, maxv=1.0)
    fb.entry("운동량", "solver.relaxation.momentum", f"기본 {d['momentum']:g}", minv=1e-6, maxv=1.0)
    if case.get("model", {}).get("turbulence") == "k-omega-sst":
        fb.entry("난류 (k, ω)", "solver.relaxation.turbulence", f"기본 {DEFAULT_TURB_RELAX:g}", minv=1e-6, maxv=1.0)
    fb.section("멈춤 조건")
    fb.entry("최대 반복 횟수", "solver.max_iterations", "회", kind=int, minv=1)
    fb.entry("수렴 기준 (잔차)", "solver.tolerance", "", minv=1e-14, maxv=1.0,
             tip="모든 정규화 잔차가 이 값보다 작아지면 멈춥니다.")
    fb.section("실행")
    st = wf.STATUS_LABELS.get(status, "")
    lb = fb.note(f"상태: {st}", "Panel.TLabel")
    lb.configure(foreground=STATUS_COL.get(status, COL["ink"]))
    btns = fb.buttons([("▶ 계산 시작", lambda: app.solve_system(system.id), "Accent.TButton"),
                       ("■ 멈춤", app.stop_solve, None)])
    if system.running:
        btns[0].state(["disabled"])
    else:
        btns[1].state(["disabled"])
    app.progress_label = fb.note(app.progress_text(system), "Sub.TLabel")


def results_panel(fb: FormBuilder, app, system, case, summary):
    fb.title("⑤ 결과 — 속도·압력 분포와 유선", "그림 위에서 확대/이동은 아래 도구막대를 쓰세요.")
    res = system.result
    if res is None:
        fb.note("아직 결과가 없습니다. ④ 계산 블록에서 ▶ 계산 시작을 누르세요.", "Warn.TLabel")
        return
    if summary:
        state = "수렴" if summary["converged"] else ("발산 — 완화계수를 낮추세요" if summary["diverged"] else
                                                   ("사용자가 멈춤" if summary["stopped"] else "최대 반복 도달 (미수렴)"))
        lines = [f"상태: {state} · 반복 {summary['iterations']}회 · {summary['elapsed_s']:.1f}초",
                 f"최대 속도: {summary['max_speed']:.4g} m/s",
                 f"압력 범위: {summary['pressure_min']:.4g} ~ {summary['pressure_max']:.4g} Pa"]
        if summary.get("pressure_drop") is not None:
            lines.append(f"입구-출구 압력차: {summary['pressure_drop']:.4g} Pa")
        unit_f = "N" if res.grid.dim == 3 else "N/m"
        unit_m = "kg/s" if res.grid.dim == 3 else "kg/(s·m)"
        for s, m in summary.get("mass_flow", {}).items():
            lines.append(f"질량유량 {SIDE_LABELS[s]}: {m:+.4g} {unit_m} (+ = 나감)")
        ob = summary.get("obstacles")
        if ob:
            ft = ob["force_total"]
            lines.append("장애물에 걸리는 힘: " + ", ".join(f"F{AXES[a]}={ft[a]:.4g}" for a in range(len(ft))) + f" {unit_f}")
        for s, w in summary.get("walls", {}).items():
            ft = w["force_total"]
            lines.append(f"벽 {SIDE_LABELS[s]} 힘: " + ", ".join(f"{v:.3g}" for v in ft) +
                         f" {unit_f} · 최대 y+ {w['max_yplus']:.2g}")
        heat = summary.get("heat")
        if heat:
            unit_q = "W" if res.grid.dim == 3 else "W/m"
            lines.append(f"온도 범위: {heat['temperature_min']:.2f} ~ {heat['temperature_max']:.2f} K"
                         + (f", 고체 최고 {heat['solid_temperature_max']:.2f} K" if "solid_temperature_max" in heat else ""))
            for s, hw in heat.get("walls", {}).items():
                if abs(hw["heat_rate"]) > 0:
                    lines.append(f"열 {SIDE_LABELS[s]}: {hw['heat_rate']:+.4g} {unit_q} (+ 는 유체로), 평균 벽 온도 "
                                 f"{hw['mean_wall_temperature']:.2f} K")
            flows = heat.get("enthalpy_outflow") or {}
            if len(flows) >= 2:
                carried = sum(flows.values()) + sum((heat.get("conduction_outflow") or {}).values())
                lines.append(f"유체가 실어 나간 열 (출구 - 입구, 입구 전도 포함): {carried:+.4g} {unit_q}")
        fb.note("\n".join(lines), "Panel.TLabel")
    fb.section("그림 설정")
    opts = app.view_opts
    fields = {k: FIELD_LABELS[k][0] for k in ("speed", "u", "v", "w", "p", "vorticity", "k", "omega", "nu_t", "T")
              if not (k == "w" and res.grid.dim == 2) and not (k in ("k", "omega", "nu_t") and res.k is None)
              and not (k == "T" and getattr(res, "temperature", None) is None)}

    def setopt(k, v):
        opts[k] = v
        app.show_plot()

    modes = {"contour": "분포도 (색 + 유선)", "lines": "중심선 그래프 (검증 비교)"} if res.grid.dim == 2 else \
        {"contour": "단면 분포도"}
    fb.combo("그림 종류", None, modes, value=opts.get("mode", "contour"), on_change=lambda k: setopt("mode", k))
    fb.combo("표시할 값", None, fields, value=opts.get("field", "speed"), on_change=lambda k: setopt("field", k))
    fr = ttk.Frame(fb.p, style="Panel.TFrame")
    fr.grid(row=fb._next(), column=0, columnspan=4, sticky="w", padx=12, pady=2)
    for key, text, default in (("streamlines", "유선", True), ("vectors", "속도 벡터", False),
                               ("show_mesh", "격자선", False)):
        var = tk.BooleanVar(value=opts.get(key, default))
        ttk.Checkbutton(fr, text=text, variable=var,
                        command=lambda key=key, var=var: setopt(key, var.get())).pack(side="left", padx=4)
    if res.grid.dim == 3:
        fb.combo("단면 방향", None, {0: "x 일정 (y-z 면)", 1: "y 일정 (x-z 면)", 2: "z 일정 (x-y 면)"},
                 value=opts.get("slice_axis", 2), on_change=lambda k: setopt("slice_axis", int(k)))
        rr = fb._next()
        ttk.Label(fb.p, text="단면 위치", style="Panel.TLabel").grid(row=rr, column=0, sticky="w", padx=(14, 6))
        sc = ttk.Scale(fb.p, from_=0.0, to=1.0, value=opts.get("slice_pos", 0.5), length=180)
        sc.grid(row=rr, column=1, columnspan=2, sticky="w")
        sc.bind("<ButtonRelease-1>", lambda e: setopt("slice_pos", float(sc.get())))
    fb.section("내보내기 (다른 프로그램용)")
    fb.note("JSON과 CSV로 저장합니다. 단위(SI), 좌표계, 격자 정보, 형식 버전이 파일에 함께 적힙니다.")
    fb.buttons([("결과 내보내기…", lambda: app.export_result(system.id), "Accent.TButton")])
    if system.export_dir:
        fb.note(f"최근 저장 위치: {system.export_dir}")


def result_lines(physics, s) -> list:
    """The numbers of a structure or motion result in words."""
    out = []


    def xyz(v):                                                 # rounding errors beside the large values are zero
        return ", ".join(f"{x if abs(x) > 1e-7 * max(map(abs, v)) else 0:.4g}" for x in v)
    if physics == "mechanical" and s:
        m = s["mass_properties"]
        out += [f"질량 {m['mass']:.5g} kg · 무게중심 ({xyz(m['center'])}) m"]
        if "max_displacement" in s:
            out += [f"가장 큰 변위 {1e3 * s['max_displacement']:.4g} mm · ({xyz(s['max_displacement_at'])}) m 에서",
                    f"가장 큰 응력 {s['max_von_mises'] / 1e6:.4g} MPa · ({xyz(s['max_von_mises_at'])}) m 에서 (어림 오차 {100 * s['stress_error']:.0f} %)"]
            out += [f"받침 {k} 의 힘 ({xyz(v[:3])}) N" for k, v in s["reactions"].items()]
            out += [f"자리 {k} 의 변위 ({xyz([1e3 * x for x in v])}) mm" for k, v in s["probes"].items()]
        if s.get("frequencies"):
            out.append("고유 진동수 " + ", ".join(f"{f:.4g}" for f in s["frequencies"]) + " Hz" + (f" (받침이 없어 저절로 움직이는 방향 {s['free_motions']}개 뺌)" if s["free_motions"] else ""))
        for k, v in (s.get("response_peak") or {}).items():
            a, top = max(v.items(), key=lambda q: q[1]["value"])
            out.append(f"자리 {k}: {a} 방향이 {top['frequency']:.4g} Hz 에서 가장 크게 흔들림 ({top['value']:.4g})")
        if s.get("interfaces"):
            out.append("부착면 사이 강성 · 유연도는 내보낸 result.json 에 있습니다")
    elif physics == "motion" and s:
        out += [f"{s['duration']:.4g}초 · {s['steps']:,}걸음"] + [f"{k} 끝값 {v if abs(v) > 1e-9 else 0:.5g}" for k, v in s["final"].items() if not k.startswith("energy")][:16]
        out += [f"{k} 가장 큰 값 {v:.5g}" for k, v in s["max_abs"].items()][:16]
    return out


def numeric_ok(v) -> bool:
    try:
        return np.isfinite(float(v))
    except (TypeError, ValueError):
        return False


__all__ = ["ScrollFrame", "FormBuilder", "geometry_panel", "mesh_panel", "setup_panel", "solve_panel",
           "results_panel", "get_path"]
