"""PhysForge desktop window (Tk + matplotlib). The engine runs in a worker thread."""
from __future__ import annotations

import copy
import datetime as _dt
import json
import os
import queue
import sys
import threading
import time
import tkinter as tk

import numpy as np
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

from .. import APP_NAME, __version__
from ..core import workflow as wf
from ..core.case import CaseError, get_path, load_case, save_case, set_path
from ..core.registry import STAGE_KEYS, all_modules, get_module
from ..physics.cfd.export import RESULT_FORMAT_VERSION
from ..physics.cfd.module import convert_dimension
from ..physics.cfd.solver import solid_mask
from . import forms, plots_more
from .case_forms import CasePanel
from .plots import PlotPanel, configure_fonts
from .schematic import ProjectCanvas
from .theme import COL, setup_style
from . import theme

DEBUG = bool(os.environ.get("PHYSFORGE_DEBUG"))


class Binder:
    """Reads the effective case of the selected system; writes to whichever system owns the section."""

    def __init__(self, app):
        self.app = app

    @property
    def system(self):
        return self.app.current_system()

    def get(self, path):
        s = self.system
        if s is None or not path:
            return None
        return get_path(self.app.project.effective_case(s), path)

    def set_quiet(self, path, value):
        """Write a default without triggering a redraw (used while a panel is being built)."""
        s = self.system
        if s is None:
            return
        set_path(self._owner(s, path).case, path, copy.deepcopy(value))

    def _owner(self, s, path):
        stage = wf.stage_of(s.physics, path.split(".")[0].split("[")[0])
        return self.app.project.section_owner(s, stage) if stage else s

    def remove(self, section):
        """Take a whole section out of the case."""
        if self.system is not None:
            self._owner(self.system, section).case.pop(section, None)

    def set(self, path, value):
        s = self.system
        if s is None:
            return
        set_path(self._owner(s, path).case, path, copy.deepcopy(value))
        self.app.on_case_changed()


class App:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.fonts = setup_style(root)
        configure_fonts(theme.FONT_FAMILY)
        root.title(f"{APP_NAME} — 시뮬레이션 작업대")
        root.geometry("1440x960")
        self._set_icon()
        root.minsize(1100, 700)
        self.project = wf.Project()
        self.binder = Binder(self)
        self.view_opts = {"mode": "contour", "field": "speed", "streamlines": True, "vectors": False,
                          "show_mesh": False, "slice_axis": 2, "slice_pos": 0.5}
        self.sel: tuple[str, str] | None = None
        self.q: queue.Queue = queue.Queue()
        self.stop_event = threading.Event()
        self.worker: threading.Thread | None = None
        self.live: dict[str, list] = {}
        self.progress_label = None
        self._change_job = None
        self._last_canvas = 0.0
        self._last_plot = 0.0
        self._shown_issues: dict[str, set] = {}
        self._mesher: threading.Thread | None = None       # shapes that take a while are meshed beside the window
        self._mesh_errors: dict[str, tuple] = {}           # system -> (hash of its shape, what went wrong)
        self._build()
        self.root.after(150, self._poll)

    # ------------------------------------------------------------------ UI
    def _set_icon(self):
        """Small teal diamond drawn at run time (no image files)."""
        n = 32
        img = tk.PhotoImage(width=n, height=n)
        for y in range(n):
            row = []
            for x in range(n):
                d = abs(x - n / 2 + 0.5) + abs(y - n / 2 + 0.5)
                row.append("#0f766e" if d < 13 else ("#14b8a6" if d < 15 else "#16323a"))
            img.put("{" + " ".join(row) + "}", to=(0, y))
        self._icon = img
        self.root.iconphoto(True, img)

    def _build(self):
        f = self.fonts
        self._menus()
        bar = tk.Frame(self.root, bg=COL["header"], height=44)
        bar.pack(side="top", fill="x")
        tk.Label(bar, text="◆ " + APP_NAME, bg=COL["header"], fg=COL["header_ink"], font=f["big"]).pack(side="left",
                                                                                                       padx=12)
        tk.Label(bar, text="형상 → 격자 → 조건 → 계산 → 결과", bg=COL["header"], fg="#9fd8cf",
                 font=f["base"]).pack(side="left", padx=4)
        tb = tk.Frame(bar, bg=COL["header"])
        tb.pack(side="right", padx=8)
        for text, cmd in (("＋ 새 해석", lambda: self.add_system("cfd")), ("📂 열기", self.open_file),
                          ("💾 저장", self.save_project), ("▶ 계산", self.solve_selected),
                          ("▶▶ 모두 계산", self.solve_all), ("■ 멈춤", self.stop_solve),
                          ("⇶ 여러 조건 계산", self.open_batch), ("⇆ 역계산", self.open_identify), ("⇪ 결과 내보내기", self.export_selected)):
            b = tk.Button(tb, text=text, command=cmd, bg="#1f4a52", fg="white", activebackground=COL["accent_mid"],
                          relief="flat", padx=10, pady=4, font=f["base"], bd=0, cursor="hand2")
            b.pack(side="left", padx=3, pady=6)

        status = tk.Frame(self.root, bg=COL["panel"], height=24)
        status.pack(side="bottom", fill="x")
        self.status_var = tk.StringVar(value="준비됨")
        ttk.Label(status, textvariable=self.status_var, style="Status.TLabel").pack(side="left", padx=8)
        ttk.Label(status, text=f"{APP_NAME} {__version__} · 엔진/GUI 분리 · 결과 형식 physforge.result {RESULT_FORMAT_VERSION} · 단위 SI",
                  style="Status.TLabel").pack(side="right", padx=8)

        main = ttk.Panedwindow(self.root, orient="horizontal")
        main.pack(fill="both", expand=True)
        # --- toolbox
        left = ttk.Frame(main, style="Panel.TFrame", width=220)
        main.add(left, weight=0)
        ttk.Label(left, text="도구 상자", style="Bar.TLabel", anchor="w", padding=(8, 4)).pack(fill="x")
        self.toolbox = ttk.Treeview(left, show="tree", selectmode="browse", height=18)
        self.toolbox.pack(fill="both", expand=True, padx=2, pady=2)
        self.toolbox.tag_configure("off", foreground="#9ca3af")
        self.toolbox.tag_configure("grp", font=f["bold"])
        self._toolbox_items = {}
        g1 = self.toolbox.insert("", "end", text="해석 시스템", open=True, tags=("grp",))
        for m in all_modules():
            iid = self.toolbox.insert(g1, "end", text=("  " if m.available else "  ") + m.title +
                                      ("" if m.available else " (설치 필요)"), tags=() if m.available else ("off",))
            self._toolbox_items[iid] = ("module", m.key)
        g2 = self.toolbox.insert("", "end", text="예제로 시작", open=True, tags=("grp",))
        for m in all_modules():
            if m.available:
                g = self.toolbox.insert(g2, "end", text=m.title, open=m.key == "cfd", tags=("grp",))
                for key, (label, _case) in m.templates().items():
                    self._toolbox_items[self.toolbox.insert(g, "end", text=label)] = ("template", (m.key, key))
        self.toolbox.bind("<Double-1>", self._toolbox_add)
        self.toolbox.bind("<ButtonRelease-1>", self._toolbox_drop)
        self.toolbox.bind("<<TreeviewSelect>>", self._toolbox_desc)
        self.tool_desc = ttk.Label(left, text="더블클릭하거나 오른쪽 흐름도로 끌어다 놓으면 해석이 추가됩니다.",
                                   style="Sub.TLabel", wraplength=200, justify="left", padding=6)
        self.tool_desc.pack(fill="x")

        right = ttk.Panedwindow(main, orient="vertical")
        main.add(right, weight=1)
        # --- project canvas
        top = ttk.Frame(right, style="Panel.TFrame")
        right.add(top, weight=0)
        ttk.Label(top, text="프로젝트 흐름도  ·  블록을 누르면 열리고, 다른 해석 줄로 끌어다 놓으면 그 단계까지 공유됩니다",
                  style="Bar.TLabel", anchor="w", padding=(8, 4)).pack(fill="x")
        cv_frame = ttk.Frame(top, style="Panel.TFrame")
        cv_frame.pack(fill="both", expand=True)
        self.canvas = ProjectCanvas(cv_frame, self, f, height=250)
        vsb = ttk.Scrollbar(cv_frame, orient="vertical", command=self.canvas.yview)
        hsb = ttk.Scrollbar(cv_frame, orient="horizontal", command=self.canvas.xview)
        self.canvas.configure(yscrollcommand=vsb.set, xscrollcommand=hsb.set)
        vsb.pack(side="right", fill="y")
        hsb.pack(side="bottom", fill="x")
        self.canvas.pack(fill="both", expand=True)
        # --- details
        detail = ttk.Panedwindow(right, orient="horizontal")
        right.add(detail, weight=1)
        self.form_area = forms.ScrollFrame(detail)
        detail.add(self.form_area, weight=0)
        self.form_area.configure(width=420)
        self.plot = PlotPanel(detail, f)
        detail.add(self.plot, weight=1)
        # --- messages
        msgf = ttk.Frame(right, style="Panel.TFrame")
        right.add(msgf, weight=0)
        ttk.Label(msgf, text="메시지", style="Bar.TLabel", anchor="w", padding=(8, 2)).pack(fill="x")
        cols = ("kind", "text", "sys", "time")
        self.msgs = ttk.Treeview(msgf, columns=cols, show="headings", height=4)
        for c, t, w in zip(cols, ("종류", "내용", "시스템", "시각"), (60, 760, 60, 80)):
            self.msgs.heading(c, text=t)
            self.msgs.column(c, width=w, anchor="w", stretch=(c == "text"))
        self.msgs.tag_configure("오류", foreground=COL["error"])
        self.msgs.tag_configure("경고", foreground="#b45309")
        self.msgs.pack(fill="both", expand=True)
        self._panes = (main, right, detail)
        self.root.after(200, self.layout_sashes)

    def layout_sashes(self):
        main, right, detail = self._panes
        self.root.update_idletasks()
        h = right.winfo_height()
        w = detail.winfo_width()
        if h < 300:
            self.root.after(200, self.layout_sashes)
            return
        try:
            main.sashpos(0, 230)
            right.sashpos(0, 345)
            right.sashpos(1, max(460, h - 110))
            detail.sashpos(0, min(440, max(320, int(w * 0.36))))
        except tk.TclError:
            pass

    def _menus(self):
        m = tk.Menu(self.root)
        fm = tk.Menu(m, tearoff=False)
        fm.add_command(label="새 프로젝트", command=self.new_project)
        fm.add_command(label="열기 (프로젝트·조건·결과 JSON)…", command=self.open_file)
        fm.add_command(label="프로젝트 저장", command=self.save_project)
        fm.add_command(label="다른 이름으로 프로젝트 저장…", command=lambda: self.save_project(ask=True))
        fm.add_separator()
        fm.add_command(label="선택한 해석의 조건을 JSON으로 저장…", command=self.save_case_selected)
        fm.add_command(label="결과 내보내기 (JSON+CSV)…", command=self.export_selected)
        fm.add_separator()
        fm.add_command(label="CFX 설정 가져오기 (.out .ccl .def .res)…", command=self.import_cfx_settings)
        fm.add_command(label="CFX 결과 가져오기 (.res, 비교용)…", command=self.import_cfx_results)
        fm.add_command(label="선택한 해석을 CFX 설정(CCL)으로 내보내기…", command=self.export_cfx_ccl)
        fm.add_separator()
        fm.add_command(label="끝내기", command=self.root.destroy)
        m.add_cascade(label="파일", menu=fm)
        am = tk.Menu(m, tearoff=False)
        for mod in all_modules():
            am.add_command(label=f"{mod.title} 추가", command=lambda k=mod.key: self.add_system(k),
                           state="normal" if mod.available else "disabled")
        tm = tk.Menu(am, tearoff=False)
        for mod in all_modules():
            if mod.available:
                one = tk.Menu(tm, tearoff=False)
                for key, (label, _c) in mod.templates().items():
                    one.add_command(label=label, command=lambda p=mod.key, k=key: self.add_template(k, p))
                tm.add_cascade(label=mod.title, menu=one)
        am.add_cascade(label="예제로 시작", menu=tm)
        m.add_cascade(label="해석", menu=am)
        cm = tk.Menu(m, tearoff=False)
        cm.add_command(label="선택한 해석 계산", command=self.solve_selected)
        cm.add_command(label="모두 계산 (다시 계산 필요한 것만)", command=self.solve_all)
        cm.add_command(label="멈춤", command=self.stop_solve)
        cm.add_separator()
        cm.add_command(label="여러 조건 한 번에 계산…", command=self.open_batch)
        cm.add_command(label="역계산: 잰 결과와 맞는 값 찾기…", command=self.open_identify)
        m.add_cascade(label="계산", menu=cm)
        hm = tk.Menu(m, tearoff=False)
        hm.add_command(label="처음 쓰는 분께", command=self.show_guide)
        hm.add_command(label="정보", command=self.show_about)
        m.add_cascade(label="도움말", menu=hm)
        self.root.config(menu=m)

    # ------------------------------------------------------------------ toolbox
    def _toolbox_desc(self, _e=None):
        sel = self.toolbox.selection()
        item = self._toolbox_items.get(sel[0]) if sel else None
        if not item:
            return
        kind, key = item
        if kind == "module":
            mod = next(m for m in all_modules() if m.key == key)
            txt = mod.summary + (f"\n\n계획: {mod.planned}" if mod.planned else "")
        else:
            label, case = get_module(key[0]).templates()[key[1]]
            txt = f"{label}\n{case.get('description', '')}"
        self.tool_desc.configure(text=txt)

    def _toolbox_add(self, _e=None):
        sel = self.toolbox.selection()
        item = self._toolbox_items.get(sel[0]) if sel else None
        if not item:
            return
        kind, key = item
        if kind == "module":
            self.add_system(key)
        else:
            self.add_template(key[1], key[0])

    def _toolbox_drop(self, e):
        w = self.root.winfo_containing(e.x_root, e.y_root)
        if w is self.canvas:
            self._toolbox_add()

    # ------------------------------------------------------------------ messages
    def msg(self, kind, text, sid=""):
        t = _dt.datetime.now().strftime("%H:%M:%S")
        self.msgs.insert("", 0, values=(kind, text, sid, t), tags=(kind,))
        kids = self.msgs.get_children()
        for k in kids[300:]:
            self.msgs.delete(k)

    def _report_issues(self, s):
        try:
            issues = self.project.issues(s)
        except Exception as e:
            issues = []
            self.msg("오류", f"조건을 읽을 수 없습니다: {e}", s.id)
        cur = {(i.level, i.message) for i in issues}
        old = self._shown_issues.get(s.id, set())
        for lvl, text in sorted(cur - old):
            self.msg({"error": "오류", "warning": "경고"}.get(lvl, "정보"), text, s.id)
        self._shown_issues[s.id] = cur

    # ------------------------------------------------------------------ systems
    def current_system(self):
        if not self.sel:
            return None
        try:
            return self.project.get(self.sel[0])
        except KeyError:
            return None

    def add_system(self, physics, case=None, title=""):
        try:
            s = self.project.add_system(physics, case, title)
        except KeyError as e:
            messagebox.showinfo(APP_NAME, str(e).strip("'\""))
            return None
        self._auto_mesh(s)
        self.msg("정보", f"해석 {s.id} '{s.title}'을(를) 추가했습니다. 블록을 차례로 눌러 값을 확인하세요.", s.id)
        self.canvas.redraw()
        self.select(s.id, "geometry")
        return s

    def add_template(self, key, physics="cfd"):
        label, case = get_module(physics).templates()[key]
        return self.add_system(physics, case, label)

    def select(self, sid, stage):
        self.sel = (sid, stage)
        self.canvas.selected = self.sel
        self.canvas.redraw()
        s = self.current_system()
        if s:
            self._report_issues(s)
        self.refresh_panel()
        self.show_plot()

    def system_menu(self, sid, x, y):
        s = self.project.get(sid)
        m = tk.Menu(self.root, tearoff=False)
        m.add_command(label="이름 바꾸기…", command=lambda: self.rename(sid))
        m.add_command(label="복제 (독립 복사본)", command=lambda: self.duplicate(sid))
        m.add_command(label="계산", command=lambda: self.solve_system(sid))
        m.add_command(label="조건을 JSON으로 저장…", command=lambda: self.save_case(sid))
        m.add_command(label="결과 내보내기…", command=lambda: self.export_result(sid),
                      state="normal" if s.result is not None else "disabled")
        m.add_separator()
        m.add_command(label="삭제", command=lambda: self.delete_system(sid))
        m.tk_popup(x, y)

    def block_menu(self, sid, stage, x, y):
        s = self.project.get(sid)
        m = tk.Menu(self.root, tearoff=False)
        m.add_command(label=f"{wf.stage_label(s.physics, stage)} 열기", command=lambda: self.select(sid, stage))
        if stage in s.links:
            m.add_command(label="연결 끊기 (복사본으로 따로 쓰기)", command=lambda: self.unlink(sid, stage))
        if stage in ("solve", "results"):
            m.add_command(label="계산", command=lambda: self.solve_system(sid))
        m.add_separator()
        m.add_command(label="다른 해석으로 끌어다 놓으면 이 단계까지 공유됩니다", state="disabled")
        m.tk_popup(x, y)

    def rename(self, sid):
        s = self.project.get(sid)
        name = simpledialog.askstring(APP_NAME, "새 이름", initialvalue=s.title, parent=self.root)
        if name:
            s.title = name
            self.canvas.redraw()

    def duplicate(self, sid):
        s = self.project.duplicate(sid)
        self.msg("정보", f"{sid}을(를) 복제해 {s.id}를 만들었습니다.", s.id)
        self.select(s.id, "setup")

    def delete_system(self, sid):
        s = self.project.get(sid)
        if s.running:
            messagebox.showinfo(APP_NAME, "계산 중인 해석은 지울 수 없습니다. 먼저 멈추세요.")
            return
        if not messagebox.askyesno(APP_NAME, f"해석 {sid} '{s.title}'을(를) 삭제할까요?"):
            return
        self.project.remove_system(sid)
        self.msg("정보", f"해석 {sid}을(를) 삭제했습니다.")
        if self.project.systems:
            self.select(self.project.systems[0].id, "geometry")
        else:
            self.sel = None
            self.canvas.redraw()
            self.form_area.clear()
            self.plot.message("해석이 없습니다. 왼쪽 도구 상자에서 추가하세요.")

    def link_systems(self, source, stage, target):
        try:
            linked = self.project.link(target, stage, source)
        except ValueError as e:
            self.msg("경고", str(e), target)
            return
        names = "·".join(wf.stage_label(self.project.get(target).physics, s) for s in linked)
        self._auto_mesh(self.project.get(target))
        self.msg("정보", f"{target}이(가) {source}의 {names}을(를) 함께 씁니다. (블록 오른쪽 클릭 → 연결 끊기)", target)
        self.select(target, stage)

    def unlink(self, sid, stage):
        self.project.unlink(sid, stage)
        self.msg("정보", f"{sid}의 {wf.stage_label(self.project.get(sid).physics, stage)} 연결을 끊었습니다. 지금 값은 복사본으로 남습니다.", sid)
        self.refresh_panel()
        self.canvas.redraw()

    def change_dimension(self, s, dim):
        if s.links:
            self.msg("경고", "다른 해석과 연결된 상태에서는 차원을 바꿀 수 없습니다. 먼저 연결을 끊으세요.", s.id)
            self.refresh_panel()
            return
        if any(s.id in o.links.values() for o in self.project.systems):
            self.msg("경고", "다른 해석이 이 해석의 데이터를 쓰고 있어 차원을 바꿀 수 없습니다.", s.id)
            self.refresh_panel()
            return
        s.case = convert_dimension(s.case, dim)
        self.msg("정보", f"{s.id}을(를) {dim}D로 바꿨습니다." + (" 앞/뒤 면은 대칭면으로 두었습니다." if dim == 3 else ""), s.id)
        self.on_case_changed(rebuild=True)

    def add_obstacle(self, s):
        case = self.project.effective_case(s)
        size, org = case["geometry"]["size"], case["geometry"].get("origin", [0.0] * len(case["geometry"]["size"]))
        obs = list(case["geometry"].get("obstacles", []) or [])
        lo = [o + sz * (0.3 if a == 0 else 0.4) for a, (o, sz) in enumerate(zip(org, size))]
        hi = [o + sz * (0.4 if a == 0 else 0.6) for a, (o, sz) in enumerate(zip(org, size))]
        obs.append({"type": "box", "name": f"블록 {len(obs) + 1}", "min": lo, "max": hi})
        self.binder.set("geometry.obstacles", obs)
        self.refresh_panel()

    # ------------------------------------------------------------------ shapes
    def _new_transform(self, dim):
        return {"translate": [0.0] * dim, "rotate": 0.0 if dim == 2 else [0.0, 0.0, 0.0], "scale": 1.0}

    def add_shape(self, s, kind):
        case = self.project.effective_case(s)
        dim = len(case["geometry"]["size"])
        size = [float(v) for v in case["geometry"]["size"]]
        org = [float(v) for v in (case["geometry"].get("origin") or [0.0] * dim)]
        mid = [o + 0.5 * L for o, L in zip(org, size)]
        r = 0.1 * min(size[:2])
        obs = list(case["geometry"].get("obstacles", []) or [])
        n = len(obs) + 1
        if kind == "box":
            sh = {"type": "box", "name": f"상자 {n}", "min": [m - r for m in mid], "max": [m + r for m in mid]}
        elif kind == "cylinder":
            sh = {"type": "cylinder", "name": f"원기둥 {n}" if dim == 3 else f"원 {n}", "center": mid, "radius": r}
            if dim == 3:
                sh.update({"axis": "z", "length": size[2]})
        elif kind == "sphere":
            sh = {"type": "sphere", "name": f"구 {n}", "center": mid, "radius": r}
        elif kind == "naca":
            chord = 0.4 * size[0]
            sh = {"type": "naca", "name": f"익형 {n}", "code": "0012", "chord": chord, "angle": 0.0,
                  "position": [mid[0] - 0.5 * chord, mid[1]] + ([0.0] if dim == 3 else [])}
            if dim == 3:
                sh["span"] = [org[2], org[2] + size[2]]
        elif kind == "polygon":
            sh = {"type": "polygon", "name": f"다각형 {n}",
                  "points": [[mid[0] - r, mid[1] - r], [mid[0] + r, mid[1] - r], [mid[0], mid[1] + r]]}
            if dim == 3:
                sh["z"] = [org[2], org[2] + size[2]]
        else:
            return
        sh["mode"] = "solid"
        sh["transform"] = self._new_transform(dim)
        obs.append(sh)
        self.binder.set("geometry.obstacles", obs)
        self.refresh_panel()

    def add_obstacle(self, s):  # kept for older callers
        self.add_shape(s, "box")

    def shape_kind(self, ob):
        try:
            from ..geometry.cadio import load_geometry
            return load_geometry(ob["path"])["kind"]
        except Exception:
            return None

    def shape_info(self, ob, dim):
        """One line with the imported size in metres (to check the unit)."""
        try:
            from ..geometry.shapes import bounds
            from ..geometry.cadio import load_geometry
            geo = load_geometry(ob["path"])
            lo, hi = bounds(ob, dim)
            ext = " × ".join(f"{v:.4g}" for v in (hi - lo))
            what = f"삼각형 {len(geo['triangles']):,}개" if geo["kind"] == "mesh" else f"윤곽선 {len(geo['loops'])}개"
            return f"{what} · 크기 {ext} m · 위치 {', '.join(f'{v:.3g}' for v in lo)} ~ {', '.join(f'{v:.3g}' for v in hi)} m"
        except Exception as e:
            return f"읽기 오류: {e}"

    def center_shape(self, s, i):
        """Move a shape so its bounding box centre sits at the domain centre."""
        from ..geometry.shapes import bounds
        case = self.project.effective_case(s)
        dim = len(case["geometry"]["size"])
        obs = list(case["geometry"].get("obstacles", []) or [])
        if not (0 <= i < len(obs)):
            return
        try:
            lo, hi = bounds(obs[i], dim)
        except Exception as e:
            self.msg("경고", f"형상 크기를 알 수 없습니다: {e}", s.id)
            return
        org = np.asarray(case["geometry"].get("origin") or [0.0] * dim, float)
        mid = org + 0.5 * np.asarray(case["geometry"]["size"], float)
        tf = dict(obs[i].get("transform") or self._new_transform(dim))
        t = np.asarray((list(tf.get("translate", [0.0] * dim)) + [0.0] * dim)[:dim], float)
        tf["translate"] = (t + mid - 0.5 * (lo + hi)).tolist()
        obs[i] = dict(obs[i], transform=tf)
        self.binder.set("geometry.obstacles", obs)
        self.refresh_panel()

    def focus_mesh(self, s, axes=None, margin=0.5, growth=1.1):
        """Put the cells around the solid shapes: uniform zone = bodies' box + margin, growing outside."""
        from ..geometry.shapes import bounds
        case = self.project.effective_case(s)
        dim = len(case["geometry"]["size"])
        org = np.asarray(case["geometry"].get("origin") or [0.0] * dim, float)
        size = np.asarray(case["geometry"]["size"], float)
        boxes = []
        for ob in case["geometry"].get("obstacles", []) or []:
            if ob.get("mode", "solid") == "hole":
                continue
            try:
                boxes.append(bounds(ob, dim))
            except Exception:
                continue
        if not boxes:
            self.msg("경고", "고체 물체가 없어 조밀하게 할 위치를 정할 수 없습니다.", s.id)
            return
        lo = np.min([b[0] for b in boxes], axis=0)
        hi = np.max([b[1] for b in boxes], axis=0)
        ext = np.maximum(hi - lo, 1e-9)
        grading = list(case["mesh"].get("grading") or [{"type": "uniform"}] * dim)
        for a in (axes if axes is not None else range(dim)):
            pad = margin * float(max(ext[a], 0.25 * ext.max()))
            a0 = max(float(org[a]), float(lo[a]) - pad)
            a1 = min(float(org[a] + size[a]), float(hi[a]) + pad)
            if a1 - a0 >= 0.95 * size[a]:
                grading[a] = {"type": "uniform"}
            else:
                grading[a] = {"type": "focus", "start": a0, "end": a1, "growth": growth}
        self.binder.set("mesh.grading", grading)
        self.msg("정보", "물체 주변에 셀을 모았습니다. 셀 수는 그대로이고, 그림의 격자선으로 확인하세요.", s.id)
        self.refresh_panel()

    def import_shape_file(self, s, replace=None, path=None):
        from ..geometry import cadio
        exts = " ".join(f"*{e}" for e in cadio.SUPPORTED_EXT)
        p = path or filedialog.askopenfilename(
            title="CAD·도면 파일 가져오기",
            filetypes=[("CAD·도면·3D 모델", exts), ("모든 파일", "*.*")])
        if not p:
            return
        ext = Path(p).suffix.lower()
        if ext not in cadio.SUPPORTED_EXT:
            messagebox.showinfo("가져올 수 없는 형식", cadio.guidance(ext))
            self.msg("경고", cadio.guidance(ext).splitlines()[0], s.id)
            return
        try:
            geo = cadio.load_geometry(p)
        except Exception as e:
            messagebox.showerror("가져오기 실패", str(e))
            self.msg("오류", f"가져오기 실패: {e}", s.id)
            return
        case = self.project.effective_case(s)
        dim = len(case["geometry"]["size"])
        obs = list(case["geometry"].get("obstacles", []) or [])
        unit = "mm" if ext not in (".dat", ".csv", ".txt") else "m"
        sh = {"type": "file", "name": Path(p).stem, "path": str(Path(p).resolve()), "unit": unit, "mode": "solid",
              "transform": self._new_transform(dim)}
        if geo["kind"] == "mesh" and dim == 2:
            z = geo["triangles"][:, :, 2]
            sh["section_z"] = float(0.5 * (z.min() + z.max())) * 0.001
        if geo["kind"] == "loops" and dim == 3:
            org = case["geometry"].get("origin") or [0.0] * 3
            sh["z"] = [float(org[2]), float(org[2]) + float(case["geometry"]["size"][2])]
        if replace is not None and 0 <= replace < len(obs):
            keep = {k: obs[replace][k] for k in ("name", "mode", "transform", "unit") if k in obs[replace]}
            sh.update(keep)
            sh["path"] = str(Path(p).resolve())
            obs[replace] = sh
        else:
            obs.append(sh)
        self.binder.set("geometry.obstacles", obs)
        self.msg("정보", f"'{Path(p).name}' 을(를) 가져왔습니다. 단위(기본 mm)와 크기를 확인하고, 필요하면 "
                       f"'영역 가운데로' 또는 이동·회전·배율로 맞추세요.", s.id)
        self.refresh_panel()

    def remove_obstacle(self, s, i):
        obs = list(self.project.effective_case(s)["geometry"].get("obstacles", []) or [])
        if 0 <= i < len(obs):
            obs.pop(i)
            self.binder.set("geometry.obstacles", obs)
            self.refresh_panel()

    # ------------------------------------------------------------------ panels & plots
    def on_case_changed(self, rebuild=False):
        if self._change_job:
            self.root.after_cancel(self._change_job)
        self._change_job = self.root.after(350, lambda: self._after_change(rebuild))

    def _after_change(self, rebuild):
        self._change_job = None
        s = self.current_system()
        if s:
            self._report_issues(s)
        for other in self.project.systems:
            self._auto_mesh(other)
        self.canvas.redraw()
        if rebuild:
            self.refresh_panel()
        self.show_plot()

    def refresh_panel(self):
        self.form_area.clear()
        s = self.current_system()
        if not s:
            return
        stage = self.sel[1]
        fb = forms.FormBuilder(self.form_area.inner, self.binder, self.fonts)
        try:
            case = self.project.effective_case(s)
            if s.physics != "cfd":
                self._other_panel(fb, s, stage, case)
            elif stage == "geometry":
                forms.geometry_panel(fb, self, s, case)
            elif stage == "mesh":
                info = None
                try:
                    grid = self._mesh(s)
                    info = get_module(s.physics).mesh_info(case, grid)
                    if case.get("model", {}).get("turbulence") == "k-omega-sst":
                        info["yplus"] = get_module(s.physics).estimate_first_yplus(case)
                except Exception as e:
                    fb.note(f"격자를 만들 수 없습니다: {e}", "Err.TLabel")
                forms.mesh_panel(fb, self, s, case, info)
            elif stage == "setup":
                forms.setup_panel(fb, self, s, case)
            elif stage == "solve":
                forms.solve_panel(fb, self, s, case, self.project.statuses(s)["solve"])
            else:
                summ = get_module(s.physics).summarize(case, s.result) if s.result is not None else None
                forms.results_panel(fb, self, s, case, summ)
        except Exception as e:  # keep the window usable whatever the case file contains
            if DEBUG:
                raise
            fb.note(f"이 단계를 표시하지 못했습니다: {e}", "Err.TLabel")

    def _other_panel(self, fb, s, stage, case):
        """Structure and motion: boxes made from the case, and what their results have to say."""
        forms.linked_banner(fb, self, s, stage)
        panel = CasePanel(fb, self, s, stage, case)
        if stage != "results":
            panel.draw()
        if stage == "mesh" and s.physics == "mechanical" and s.mesh is not None:
            fb.note(f"사면체 {len(s.mesh.tets):,}개, 절점 {s.mesh.n:,}개", "Panel.TLabel")
        if stage == "solve":
            fb.buttons([("▶ 계산 시작", lambda: self.solve_system(s.id), "Accent.TButton"), ("■ 멈춤", self.stop_solve, None)])
            self.progress_label = fb.note(self.progress_text(s), "Panel.TLabel")
        if stage != "results":
            return
        r = s.result
        if r is None:
            fb.note("아직 결과가 없습니다. ④ 계산에서 ▶ 계산 시작을 누르세요.", "Warn.TLabel")
            return
        for text in ([r.message] if r.message else []) + list(getattr(r, "messages", [])):
            fb.note(text, "Warn.TLabel")
        views = plots_more.solid_views(r) if s.physics == "mechanical" else plots_more.motion_views(get_module("motion").columns(r.model.case, r))
        if views:
            fb.combo("보기", None, views, value=self.view_opts.get(s.physics), on_change=lambda k: (self.view_opts.update({s.physics: k}), self.show_plot()), width=28)
        fb.note("\n".join(forms.result_lines(s.physics, get_module(s.physics).summarize(case, r) if getattr(r, "body", r) is not None else {})), "Panel.TLabel")
        fb.section("내보내기 (다른 프로그램용)")
        fb.note("JSON · CSV 와, 구조는 ParaView 에서 여는 VTU 로도 저장합니다. 단위는 SI 입니다.")
        fb.buttons([("결과 내보내기…", lambda: self.export_result(s.id), "Accent.TButton")])
        fb.section("저장할 것")
        panel.draw()

    def _mesh_beside(self, s):
        """Mesh a solid without stopping the window; _poll shows it when it is there."""
        want = self.project.stage_hash(s, "mesh")
        if self._mesher and self._mesher.is_alive() or self._mesh_errors.get(s.id, ("",))[0] == want:
            return
        case, module = self.project.effective_case(s), get_module(s.physics)

        def work():
            try:
                self.q.put(("mesh", s.id, (want, module.build_mesh(case), "")))
            except Exception as e:
                self.q.put(("mesh", s.id, (want, None, str(e))))
        self._mesher = threading.Thread(target=work, daemon=True)
        self._mesher.start()

    def _auto_mesh(self, s):
        """Meshing a box is instant, so keep every valid system's mesh current."""
        if s.physics == "mechanical":
            if not s.running and (s.mesh is None or s.mesh_hash != self.project.stage_hash(s, "mesh")) and \
                    not [i for i in self.project.issues(s) if i.level == "error" and i.stage in ("geometry", "mesh")]:
                self._mesh_beside(s)
            return
        try:
            errs = [i for i in self.project.issues(s) if i.level == "error" and i.stage in ("geometry", "mesh")]
            if not errs and (s.mesh is None or s.mesh_hash != self.project.stage_hash(s, "mesh")):
                self.project.build_mesh(s)
        except Exception:
            pass

    def _mesh(self, s):
        if s.mesh is None or s.mesh_hash != self.project.stage_hash(s, "mesh"):
            self.project.build_mesh(s)
        return s.mesh

    def show_plot(self):
        s = self.current_system()
        if not s:
            self.plot.message("해석을 추가하세요")
            return
        stage = self.sel[1]
        try:
            case = self.project.effective_case(s)
            errors = [i for i in self.project.issues(s) if i.level == "error"]
            if s.physics != "cfd":
                self._other_plot(s, stage, case, errors)
                return
            geo_err = [i for i in errors if i.stage in ("geometry", "mesh")]
            if stage == "geometry":
                if [i for i in errors if i.stage == "geometry"]:
                    self.plot.message("형상 값을 확인하세요")
                else:
                    grid = solid = None
                    try:
                        grid = self._mesh(s)
                        solid = solid_mask(grid, case["geometry"].get("obstacles"))
                    except Exception:
                        pass
                    self.plot.show_geometry(case, grid, solid)
            elif stage == "mesh":
                if geo_err:
                    self.plot.message("형상·격자 값을 확인하세요")
                else:
                    grid = self._mesh(s)
                    self.plot.show_mesh(case, grid, solid_mask(grid, case["geometry"].get("obstacles")))
            elif stage == "setup":
                if geo_err:
                    self.plot.message("형상·격자 값을 확인하세요")
                else:
                    self.plot.show_setup(case)
            elif stage == "solve":
                hist = self.live.get(s.id) if s.running else (s.result.history if s.result is not None else [])
                names = get_module(s.physics).residual_names(case)
                self.plot.show_residuals(hist or [], names, case.get("solver", {}).get("tolerance"),
                                         f"잔차 그래프 — {s.id} {s.title}")
            else:
                if s.result is None:
                    self.plot.message("결과가 없습니다.\n④ 계산 블록에서 계산을 시작하세요.")
                else:
                    self.plot.show_results(s.result, s.result.case if hasattr(s.result, "case") else case,
                                           self.view_opts)
        except Exception as e:
            self.plot.message(f"그림을 그리지 못했습니다:\n{e}")

    def _other_plot(self, s, stage, case, errors):
        r = s.result
        if stage in ("results", "solve") and r is not None and not s.running:
            if s.physics == "mechanical":
                plots_more.show_solid(self.plot, r, self.view_opts.get("mechanical", ""))
            else:
                plots_more.show_motion(self.plot, get_module("motion").columns(r.model.case, r), self.view_opts.get("motion", ""), f"— {s.id} {s.title}")
            return
        if s.running:
            self.plot.message("계산하는 중입니다")
        elif errors:
            self.plot.message("입력값을 확인하세요\n" + "\n".join(e.message for e in errors[:4]))
        elif s.physics == "motion":
            self.plot.message("④ 계산에서 계산하면 시간에 따른 움직임이 나옵니다")
        elif s.mesh is None or s.mesh_hash != self.project.stage_hash(s, "mesh"):
            wrong = self._mesh_errors.get(s.id, ("", ""))
            self._auto_mesh(s)
            self.plot.message("격자를 만들지 못했습니다\n" + wrong[1] if wrong[0] == self.project.stage_hash(s, "mesh") else "모양을 읽고 격자를 만드는 중입니다…")
        else:
            from ..physics.mechanical.module import faces
            title = {"geometry": "형상과 면 번호", "mesh": f"격자 — 사면체 {len(s.mesh.tets):,}개"}.get(stage, "받침 · 하중 자리")
            plots_more.show_shape(self.plot, s.mesh, title, faces(s.mesh) if stage == "geometry" else None, stage == "mesh",
                                  {k: case.get(k) for k in plots_more.SPOT} if stage in ("setup", "solve", "results") else None)

    # ------------------------------------------------------------------ solving
    def progress_text(self, s):
        if s.running and s.physics != "cfd":
            last = (self.live.get(s.id) or [{}])[-1]
            return f"{100 * s.progress:.0f} % · {last['step']} 계산 중" if last.get("step") else f"{100 * s.progress:.0f} % · {last.get('time', 0):.2f}초까지"
        if s.running:
            h = self.live.get(s.id) or []
            if h:
                last = h[-1]
                worst = max(v for k, v in last.items() if k != "iteration")
                return f"반복 {last['iteration']}회 · 가장 큰 잔차 {worst:.2e}"
            return "시작하는 중…"
        if s.result is not None:
            took = getattr(s.result, "elapsed_s", None)
            return "마지막 계산" + (f": {s.result.iterations}회" if s.physics == "cfd" else "") + (f", {took:.1f}초" if took is not None else "")
        if s.error:
            return f"오류: {s.error}"
        return ""

    def solve_selected(self):
        s = self.current_system()
        if s:
            self.solve_system(s.id)
        else:
            self.msg("경고", "먼저 해석을 고르세요.")

    def solve_system(self, sid):
        self._start_solve([sid])

    def solve_all(self):
        todo = []
        for s in self.project.systems:
            st = self.project.statuses(s)["solve"]
            if st in (wf.READY, wf.OUTDATED, wf.FAILED):
                todo.append(s.id)
        if not todo:
            self.msg("정보", "다시 계산할 해석이 없습니다.")
            return
        self._start_solve(todo)

    def _start_solve(self, sids):
        if self.worker and self.worker.is_alive():
            self.msg("경고", "이미 계산 중입니다. 끝나거나 멈춘 뒤 다시 시도하세요.")
            return
        ok = []
        for sid in sids:
            s = self.project.get(sid)
            errs = [i for i in self.project.issues(s) if i.level == "error"]
            if errs:
                self.msg("오류", f"계산할 수 없습니다: {errs[0].message}", sid)
                continue
            ok.append(sid)
        if not ok:
            return
        self.stop_event.clear()
        for sid in ok:
            self.live[sid] = []
        self.worker = threading.Thread(target=self._worker, args=(ok,), daemon=True)
        self.worker.start()
        self.msg("정보", "계산 시작: " + ", ".join(ok))
        if self.sel and self.sel[0] in ok and self.sel[1] in ("solve", "results"):
            self.select(self.sel[0], "solve")

    def _worker(self, sids):
        for sid in sids:
            if self.stop_event.is_set():
                break
            s = self.project.get(sid)
            case, module, t0 = self.project.effective_case(s), get_module(s.physics), time.monotonic()

            def monitor(it, rec, sid=sid, s=s, case=case, module=module):
                s.progress = module.progress(case, it)
                self.q.put(("it", sid, rec))

            try:
                self.q.put(("start", sid, None))
                res = self.project.solve(s, monitor=monitor, should_stop=self.stop_event.is_set)
                if not hasattr(res, "elapsed_s"):
                    res.elapsed_s = time.monotonic() - t0
                self.q.put(("done", sid, res))
            except Exception as e:
                self.q.put(("error", sid, f"{type(e).__name__}: {e}"))
        self.q.put(("idle", None, None))

    def stop_solve(self):
        if self.worker and self.worker.is_alive():
            self.stop_event.set()
            self.msg("정보", "멈추는 중… (현재 반복이 끝나면 멈춥니다)")

    def _poll(self):
        changed = False
        n = 0
        try:
            while n < 500:
                kind, sid, data = self.q.get_nowait()
                n += 1
                if kind == "it":
                    self.live.setdefault(sid, []).append(data)
                    changed = True
                elif kind == "start":
                    self.status_var.set(f"계산 중: {sid}")
                    changed = True
                elif kind == "mesh":
                    want, mesh, wrong = data
                    s = next((x for x in self.project.systems if x.id == sid), None)
                    if s is not None and mesh is not None:
                        s.mesh, s.mesh_hash = mesh, want
                    elif s is not None:
                        self._mesh_errors[sid] = (want, wrong)
                        self.msg("오류", f"격자를 만들지 못했습니다: {wrong}", sid)
                    self._mesher = None
                    for x in self.project.systems:              # changed meanwhile, or waiting
                        self._auto_mesh(x)
                    self.canvas.redraw()
                    if self.sel and self.sel[0] == sid:
                        self.show_plot()
                        if self.sel[1] == "mesh" and mesh is not None:
                            self.refresh_panel()
                elif kind == "done":
                    res = data
                    s_cfd = self.project.get(sid).physics == "cfd"
                    state = ("수렴했습니다" if s_cfd else "계산했습니다") if res.converged else ("발산했습니다 — 완화계수를 낮추세요" if res.diverged else
                                                             ("멈췄습니다" if res.stopped else "최대 반복에 도달했습니다 (미수렴)"))
                    self.msg("정보" if res.converged else "경고",
                             f"계산 끝: {state} ({f'{res.iterations}회, ' if s_cfd else ''}{res.elapsed_s:.1f}초)", sid)
                    if self.sel and self.sel[0] == sid and self.sel[1] == "solve" and not res.diverged:
                        self.select(sid, "results")
                    else:
                        self.canvas.redraw()
                        self.refresh_panel()
                        self.show_plot()
                elif kind == "error":
                    self.msg("오류", f"계산 실패: {data}", sid)
                    self.canvas.redraw()
                    self.refresh_panel()
                elif kind == "idle":
                    self.status_var.set("준비됨")
                    self.canvas.redraw()
        except queue.Empty:
            pass
        now = time.monotonic()
        if changed:
            if now - self._last_canvas > 0.5:
                self.canvas.redraw()
                self._last_canvas = now
            s = self.current_system()
            if s and s.running and self.sel[1] == "solve" and now - self._last_plot > 0.4:
                case = self.project.effective_case(s)
                names = get_module(s.physics).residual_names(case)
                if s.physics == "cfd" and not self.plot.update_residuals(self.live.get(s.id, []), names):
                    self.show_plot()
                if self.progress_label is not None:
                    try:
                        self.progress_label.configure(text=self.progress_text(s))
                    except tk.TclError:
                        self.progress_label = None
                self._last_plot = now
            run = [x for x in self.project.systems if x.running]
            if run:
                h = self.live.get(run[0].id) or []
                if h:
                    self.status_var.set(f"계산 중: {run[0].id} · " + (f"반복 {h[-1]['iteration']}회" if "iteration" in h[-1] else self.progress_text(run[0])))
        self.root.after(150, self._poll)

    # ------------------------------------------------------------------ files
    def new_project(self):
        if self.worker and self.worker.is_alive():
            self.msg("경고", "계산 중에는 새 프로젝트를 만들 수 없습니다.")
            return
        self.project = wf.Project()
        self.sel = None
        self.live.clear()
        self._shown_issues.clear()
        self.add_template("cavity")

    def open_file(self, p=None):
        p = p or filedialog.askopenfilename(
            title="열기", filetypes=[("PhysForge 프로젝트·조건·결과 (JSON)", "*.json"), ("모든 파일", "*.*")])
        if not p:
            return
        try:
            data = json.loads(Path(p).read_text(encoding="utf-8"))
            fmt = data.get("format")
            if fmt == wf.PROJECT_FORMAT:
                if self.worker and self.worker.is_alive():
                    self.msg("경고", "계산 중에는 프로젝트를 바꿀 수 없습니다.")
                    return
                self.project = wf.Project.from_json(data)
                self.project.path = p
                self.live.clear()
                self._shown_issues.clear()
                loaded = self._load_saved_results(Path(p).parent)
                self.msg("정보", f"프로젝트를 열었습니다: {p} (저장된 결과 {loaded}개 불러옴)")
                if self.project.systems:
                    self.select(self.project.systems[0].id, "results" if loaded else "geometry")
                else:
                    self.canvas.redraw()
            elif fmt == "physforge.result":
                from ..physics.cfd.result_io import load_result
                res = load_result(p)
                s = self.add_system("cfd", res.case, (res.case.get("name") or Path(p).stem) + " (결과 파일)")
                if s:
                    s.result = res
                    s.result_hash = self.project.stage_hash(s, "solve")
                    self.msg("정보", f"결과 파일을 해석 {s.id}로 열었습니다: {p}", s.id)
                    self.select(s.id, "results")
            elif fmt == "physforge.identify":
                self.open_identify(p)
            elif fmt == "physforge.measurement":
                self.open_identify().add_files([p])
            elif fmt in ("physforge.mechanical_result", "physforge.motion_result", "physforge.parameters"):
                raise CaseError("이 결과 파일은 화면에서 열지 않습니다. 옆에 있는 .case.json 을 열어 다시 계산하세요"
                                if fmt != "physforge.parameters" else "역계산 결과입니다. 역계산 창에서 설정 파일(identify.json)을 여세요")
            else:
                case = load_case(p)
                s = self.add_system(case.get("physics", "cfd"), case, case.get("name") or Path(p).stem)
                if s:
                    self.msg("정보", f"조건 파일을 새 해석 {s.id}로 불러왔습니다: {p}", s.id)
        except Exception as e:
            if DEBUG:
                raise
            messagebox.showerror("열기 실패", f"{p}\n\n{e}")

    def _load_saved_results(self, base: Path) -> int:
        from ..physics.cfd.result_io import load_result
        n = 0
        for s in self.project.systems:
            if not s.result_file:
                continue
            f = (base / s.result_file)
            if not f.exists():
                self.msg("경고", f"저장된 결과 파일이 없습니다: {f}", s.id)
                continue
            try:
                saved_hash = s.result_hash
                s.result = load_result(f)
                s.result_hash = saved_hash
                n += 1
            except Exception as e:
                self.msg("경고", f"결과를 불러오지 못했습니다: {e}", s.id)
        return n

    def save_project(self, ask=False, path=None):
        p = path or self.project.path
        if ask or not p:
            p = filedialog.asksaveasfilename(title="프로젝트 저장", defaultextension=".pfproj.json",
                                             filetypes=[("PhysForge 프로젝트", "*.pfproj.json"), ("JSON", "*.json")])
            if not p:
                return
        pp = Path(p)
        stem = pp.name.split(".")[0]
        res_dir = pp.parent / f"{stem}_results"
        saved = 0
        for s in self.project.systems:
            if s.result is None or s.running:
                continue
            case = s.result.case if hasattr(s.result, "case") else self.project.effective_case(s)
            try:
                get_module(s.physics).export(case, s.result, res_dir / s.id, name=s.id)
                if s.physics == "cfd":                      # the others are calculated again when they are needed
                    s.result_file = f"{stem}_results/{s.id}/{s.id}.result.json"
                saved += 1
            except Exception as e:
                self.msg("경고", f"결과 저장 실패: {e}", s.id)
        pp.write_text(json.dumps(self.project.to_json(), indent=2, ensure_ascii=False), encoding="utf-8")
        self.project.path = str(pp)
        self.msg("정보", f"프로젝트 저장: {pp}" + (f" (결과 {saved}개는 {res_dir.name} 폴더에)" if saved else ""))

    def save_case_selected(self):
        s = self.current_system()
        if s:
            self.save_case(s.id)

    def save_case(self, sid):
        s = self.project.get(sid)
        p = filedialog.asksaveasfilename(title="조건 저장 (JSON)", defaultextension=".json",
                                         initialfile=f"{s.case.get('name', sid)}.json",
                                         filetypes=[("PhysForge 조건 (JSON)", "*.json")])
        if not p:
            return
        case = self.project.effective_case(s)
        case["name"] = case.get("name") or s.title
        save_case(case, p)
        self.msg("정보", f"조건 저장: {p}", sid)

    def export_selected(self):
        s = self.current_system()
        if s is None or s.result is None:
            self.msg("경고", "내보낼 결과가 없습니다. 먼저 계산하세요.")
            return
        self.export_result(s.id)

    def export_result(self, sid, out_dir=None):
        s = self.project.get(sid)
        if s.result is None:
            return
        d = out_dir or filedialog.askdirectory(title="결과를 저장할 폴더")
        if not d:
            return
        case = s.result.case if hasattr(s.result, "case") else self.project.effective_case(s)
        try:
            files = get_module(s.physics).export(case, s.result, d)
        except Exception as e:
            self.msg("오류", f"내보내기 실패: {e}", sid)
            return
        s.export_dir = d
        self.msg("정보", f"결과 {len(files)}개 파일 저장: {d}", sid)
        if self.sel and self.sel[0] == sid and self.sel[1] == "results":
            self.refresh_panel()

    # ------------------------------------------------------------------ CFX
    def import_cfx_settings(self, path=None):
        from ..interop import cfx
        p = path or filedialog.askopenfilename(
            title="CFX 설정 가져오기",
            filetypes=[("CFX 설정·결과", "*.out *.ccl *.def *.res *.cfx"), ("모든 파일", "*.*")])
        if not p:
            return None
        try:
            self.root.configure(cursor="watch")
            self.root.update()
            case, notes = cfx.ccl_to_case(cfx.parse_ccl(cfx.ccl_text_from_file(p)), name=Path(p).stem)
        except Exception as e:
            messagebox.showerror("CFX 설정 가져오기 실패", str(e))
            return None
        finally:
            self.root.configure(cursor="")
        s = self.add_system("cfd", case, f"{Path(p).stem} (CFX 설정)")
        if s:
            for n in notes:
                self.msg("정보", n, s.id)
            self.select(s.id, "setup")
        return s

    def import_cfx_results(self, path=None):
        from ..interop import cfx
        p = path or filedialog.askopenfilename(title="CFX 결과 가져오기",
                                               filetypes=[("CFX 결과", "*.res"), ("모든 파일", "*.*")])
        if not p:
            return None
        try:
            self.root.configure(cursor="watch")
            self.root.update()
            case, res, notes = cfx.import_results(p)
        except Exception as e:
            messagebox.showerror("CFX 결과 가져오기 실패", str(e))
            return None
        finally:
            self.root.configure(cursor="")
        s = self.add_system("cfd", case, f"{Path(p).stem} (CFX 결과)")
        if s:
            s.result = res
            s.result_hash = self.project.stage_hash(s, "solve")
            for n in notes:
                self.msg("정보", n, s.id)
            self.select(s.id, "results")
        return s

    def export_cfx_ccl(self):
        from ..interop import cfx
        s = self.current_system()
        if s is None:
            return
        if s.physics != "cfd":
            self.msg("경고", "CCL 로는 유체 해석만 내보낼 수 있습니다.", s.id)
            return
        p = filedialog.asksaveasfilename(title="CFX 설정(CCL) 저장", defaultextension=".ccl",
                                         initialfile=f"{s.case.get('name', s.id)}.ccl",
                                         filetypes=[("CFX Command Language", "*.ccl")])
        if not p:
            return
        Path(p).write_text(cfx.case_to_ccl(self.project.effective_case(s)), encoding="utf-8")
        self.msg("정보", f"CCL 저장: {p}. CFX-Pre 에서 격자를 불러오고 경계 영역 이름을 xmin·xmax 등으로 맞춘 뒤 "
                       "File → Import → CCL 로 불러오세요.", s.id)

    def open_batch(self):
        from .batch_dialog import BatchDialog
        s = self.current_system()
        base = self.project.effective_case(s) if s else None
        BatchDialog(self, base, f"{s.id} {s.title}" if s else "")

    def open_identify(self, file=None):
        from .identify_dialog import IdentifyDialog
        return IdentifyDialog(self, self.current_system(), file)

    def show_guide(self):
        messagebox.showinfo("처음 쓰는 분께", (
            "1. 왼쪽 '도구 상자'에서 예제나 '유체 (CFD)'를 더블클릭해 해석을 추가합니다.\n"
            "2. 흐름도의 블록을 왼쪽부터 차례로 누릅니다: 형상 → 격자 → 조건 설정 → 계산 → 결과.\n"
            "   모든 입력 칸에는 기본값이 들어 있으니 필요한 것만 바꾸세요.\n"
            "3. 블록의 색 띠와 글자가 상태입니다: ✔ 완료 · ▶ 실행 대기 · ⟳ 다시 계산 필요 · ? 입력 필요.\n"
            "4. ④ 계산에서 ▶ 계산 시작을 누르면 잔차 그래프가 그려지고, 끝나면 ⑤ 결과가 열립니다.\n"
            "5. 블록을 다른 해석 줄로 끌어다 놓으면 그 단계까지(예: 형상·격자) 함께 씁니다.\n"
            "6. '여러 조건 계산'으로 값 하나를 여러 개로 바꿔 한 번에 계산할 수 있습니다.\n"
            "7. 결과는 '결과 내보내기'로 JSON·CSV(단위·좌표계·격자·형식 버전 포함)로 저장됩니다.\n"
            "8. '역계산'은 거꾸로 합니다: 실제로 잰 결과를 넣으면 그 결과가 나오는 물성치와 계수를 찾습니다.\n"
            "   떼어 둔 기록에서도 나아질 때만 채택하고, 기록으로 정할 수 없는 값은 그렇다고 알려 줍니다."))

    def show_about(self):
        messagebox.showinfo("정보", (
            f"{APP_NAME} {__version__}\n\n"
            "유한체적법(엇갈림 격자) · SIMPLE/SIMPLEC · 2D/3D · 층류 / k-ω SST 난류\n"
            "구조: 선형 탄성 유한요소 (10절점 사면체) · 고유 진동수 · 진동 응답\n"
            "운동: 강체 다물체 (MuJoCo) · 역계산: 잰 결과에서 물성치와 계수 찾기\n"
            "계산 엔진은 GUI 없이 명령줄에서도 실행됩니다:\n  python main.py run 조건.json\n  python main.py identify 역계산.json"))

    # ------------------------------------------------------------------ start-up content
    def load_start(self):
        self.add_template("cavity")
        self.msg("정보", "시작 안내: 블록을 왼쪽부터 눌러 값을 확인한 뒤 ④ 계산에서 ▶ 계산 시작을 누르세요. "
                       "(도움말 → 처음 쓰는 분께)")

    def load_demo(self):
        """Pre-solved small project used by --screenshot."""
        a = self.add_template("cavity")
        set_path(a.case, "mesh.cells", [40, 40])
        b = self.add_template("channel")
        c = self.add_system("cfd", get_module("cfd").templates()["cavity"][1], "공동 유동 (Re=400)")
        self.project.link(c.id, "mesh", a.id)
        set_path(c.case, "material.viscosity", 0.0025)
        for s in (a, b, c):
            self._auto_mesh(s)
        for s in (a, b):
            self.project.solve(s)
            self.msg("정보", f"계산 끝: 수렴했습니다 ({s.result.iterations}회, {s.result.elapsed_s:.1f}초)", s.id)
        self.msg("정보", f"{c.id}이(가) {a.id}의 형상·격자를 함께 씁니다.", c.id)
        self.select(a.id, "results")


def run_gui(argv=None) -> int:
    argv = list(argv or [])
    shot = None
    if "--screenshot" in argv:
        i = argv.index("--screenshot")
        if i + 1 >= len(argv):
            print("--screenshot needs a file name", file=sys.stderr)
            return 2
        shot = argv[i + 1]
    root = tk.Tk()
    if shot:
        root.withdraw()
    app = App(root)
    if shot:
        app.load_demo()
        from .capture import capture, show_behind_without_focus
        show_behind_without_focus(root)
        root.update()
        app.layout_sashes()
        root.update()
        app.show_plot()
        state = {"frames": 0}

        def tick():
            state["frames"] += 1
            root.update_idletasks()
            if state["frames"] < 120:
                root.after(16, tick)
            else:
                ok = capture(root, shot)
                print(("saved " if ok else "could not save ") + str(shot))
                root.destroy()

        root.after(16, tick)
    else:
        app.load_start()
    root.mainloop()
    return 0
