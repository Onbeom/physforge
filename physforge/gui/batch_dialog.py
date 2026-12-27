"""'여러 조건 한 번에 계산' dialog: case files and/or a parameter sweep of the current system."""
from __future__ import annotations

import copy
import json
import os
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from ..core.batch import BATCH_FORMAT, run_batch
from ..core.case import free_name, load_case, safe_name, set_path, stamp
from ..core.registry import get_module
from ..physics.cfd.boundary import side_names
from ..physics.cfd.grid import AXES
from ..physics.cfd.module import SIDE_LABELS


def default_output_dir() -> Path:
    """A folder the user can always write to (the install folder may be read-only)."""
    docs = Path.home() / "Documents"
    return (docs if docs.is_dir() else Path.home()) / "PhysForge"


def sweep_parameters(case: dict) -> dict:
    """label -> case path for parameters a beginner usually varies."""
    if case.get("physics", "cfd") != "cfd":
        return {f"{p} [{unit}]" if unit else p: p for p, (_, unit) in get_module(case["physics"]).parameters(case).items()}
    dim = len(case["geometry"]["size"])
    out = {}
    for s in side_names(dim):
        bc = case["boundaries"].get(s, {})
        if bc.get("type") == "velocity_inlet":
            out[f"유입 속도 · {SIDE_LABELS[s]} [m/s]"] = f"boundaries.{s}.speed"
        if bc.get("type") == "pressure_outlet":
            out[f"출구 압력 · {SIDE_LABELS[s]} [Pa]"] = f"boundaries.{s}.pressure"
        if bc.get("type") == "moving_wall":
            a = AXES.index(s[0])
            c = 0 if a != 0 else 1
            out[f"벽 속도 {AXES[c]} · {SIDE_LABELS[s]} [m/s]"] = f"boundaries.{s}.velocity[{c}]"
    out["점성계수 μ [Pa·s]"] = "material.viscosity"
    out["밀도 ρ [kg/m³]"] = "material.density"
    for a in range(dim):
        out[f"{AXES[a]} 방향 셀 수"] = f"mesh.cells[{a}]"
        out[f"영역 크기 {AXES[a]} [m]"] = f"geometry.size[{a}]"
    return out


class BatchDialog(tk.Toplevel):
    def __init__(self, app, base_case: dict | None, base_title: str = ""):
        super().__init__(app.root)
        self.app = app
        self.title("여러 조건 한 번에 계산")
        self.geometry("760x560")
        self.transient(app.root)
        self.base = copy.deepcopy(base_case) if base_case else None
        self.cases: list[tuple[str, dict]] = []
        self.q = queue.Queue()
        self.stop = threading.Event()
        self.worker = None
        pad = dict(padx=8, pady=4)
        top = ttk.Frame(self, padding=8, style="Panel.TFrame")
        top.pack(fill="x")
        ttk.Label(top, text="① 조건 파일(JSON) 여러 개를 고르거나, ② 현재 시스템을 바탕으로 값 하나를 여러 개로 바꿔 계산합니다. "
                            "결과는 조건마다 JSON·CSV로 저장되고, batch_summary.csv에 한 줄씩 요약됩니다.",
                  style="Sub.TLabel", wraplength=720).pack(anchor="w")
        f1 = ttk.LabelFrame(self, text="① 조건 파일 추가", padding=6)
        f1.pack(fill="x", **pad)
        ttk.Button(f1, text="조건 파일 고르기…", command=self.add_files).pack(side="left")
        f2 = ttk.LabelFrame(self, text=f"② 현재 시스템{(' (' + base_title + ')') if base_title else ''}에서 값 바꾸기",
                            padding=6)
        f2.pack(fill="x", **pad)
        self.params = sweep_parameters(self.base) if self.base else {}
        self.param_var = tk.StringVar(value=next(iter(self.params), ""))
        ttk.Label(f2, text="바꿀 값").grid(row=0, column=0, sticky="w")
        ttk.Combobox(f2, textvariable=self.param_var, values=list(self.params), state="readonly",
                     width=34).grid(row=0, column=1, sticky="w", padx=4)
        ttk.Label(f2, text="값들 (쉼표로)").grid(row=0, column=2, sticky="w", padx=(10, 2))
        self.values_var = tk.StringVar(value="0.5, 1, 2")
        ttk.Entry(f2, textvariable=self.values_var, width=20).grid(row=0, column=3, sticky="w")
        b = ttk.Button(f2, text="목록에 추가", command=self.add_sweep)
        b.grid(row=0, column=4, padx=6)
        if not self.base:
            b.state(["disabled"])
        f3 = ttk.Frame(self, padding=(8, 0))
        f3.pack(fill="both", expand=True)
        cols = ("name", "status", "iters", "time")
        self.tree = ttk.Treeview(f3, columns=cols, show="headings", height=10)
        for c, t, w in zip(cols, ("조건 이름", "상태", "반복", "시간(초)"), (360, 150, 70, 80)):
            self.tree.heading(c, text=t)
            self.tree.column(c, width=w, anchor="w")
        self.tree.pack(fill="both", expand=True)
        f4 = ttk.Frame(self, padding=8)
        f4.pack(fill="x")
        ttk.Label(f4, text="결과 폴더").pack(side="left")
        self.out_var = tk.StringVar(value=str(default_output_dir() / "batch_results"))
        ttk.Entry(f4, textvariable=self.out_var, width=48).pack(side="left", padx=4)
        ttk.Button(f4, text="…", width=3, command=self.pick_out).pack(side="left")
        ttk.Label(f4, text="동시 계산").pack(side="left", padx=(10, 2))
        self.jobs_var = tk.IntVar(value=1)
        ttk.Spinbox(f4, from_=1, to=max(1, (os.cpu_count() or 2) // 2), textvariable=self.jobs_var,
                    width=4).pack(side="left")
        f5 = ttk.Frame(self, padding=8)
        f5.pack(fill="x")
        self.run_btn = ttk.Button(f5, text="▶ 모두 계산", style="Accent.TButton", command=self.run)
        self.run_btn.pack(side="left")
        ttk.Button(f5, text="■ 멈춤 (현재 조건 후)", command=self.stop.set).pack(side="left", padx=6)
        ttk.Button(f5, text="목록 비우기", command=self.clear).pack(side="left")
        ttk.Button(f5, text="배치 파일로 저장…", command=self.save_spec).pack(side="left", padx=6)
        ttk.Button(f5, text="닫기", command=self.destroy).pack(side="right")
        self.after(200, self.poll)

    # ------------------------------------------------------------------
    def _add(self, name, case):
        name = free_name(name, (n for n, _ in self.cases))
        case = copy.deepcopy(case)
        case["name"] = name
        self.cases.append((name, case))
        self.tree.insert("", "end", iid=str(len(self.cases) - 1), values=(name, "대기", "", ""))

    def add_files(self):
        paths = filedialog.askopenfilenames(parent=self, title="조건 파일 고르기",
                                            filetypes=[("PhysForge 조건 (JSON)", "*.json"), ("모든 파일", "*.*")])
        for p in paths:
            try:
                c = load_case(p)
                self._add(c.get("name") or Path(p).stem, c)
            except Exception as e:
                messagebox.showerror("불러오기 실패", f"{p}\n{e}", parent=self)

    def add_sweep(self):
        path = self.params.get(self.param_var.get())
        if not path:
            return
        vals = []
        for t in self.values_var.get().replace(";", ",").split(","):
            t = t.strip()
            if not t:
                continue
            try:
                v = float(t)
                if "cells" in path:
                    v = int(v)
                vals.append(v)
            except ValueError:
                messagebox.showerror("값 오류", f"'{t}'는 숫자가 아닙니다.", parent=self)
                return
        short = path.split(".")[-1].replace("[", "").replace("]", "")
        for v in vals:
            c = copy.deepcopy(self.base)
            set_path(c, path, v)
            self._add(safe_name(f"{self.base.get('name', 'case')}_{short}={v:g}"), c)

    def clear(self):
        if self.worker and self.worker.is_alive():
            return
        self.cases.clear()
        for i in self.tree.get_children():
            self.tree.delete(i)

    def pick_out(self):
        d = filedialog.askdirectory(parent=self, title="결과 폴더")
        if d:
            self.out_var.set(d)

    def save_spec(self):
        p = filedialog.asksaveasfilename(parent=self, defaultextension=".json", title="배치 파일 저장",
                                         filetypes=[("배치 파일 (JSON)", "*.json")])
        if not p:
            return
        spec = {"format": BATCH_FORMAT, "format_version": "1.0", "output_dir": self.out_var.get(),
                "jobs": int(self.jobs_var.get()), "cases": []}
        if self.cases:
            spec["base_case"] = stamp(self.cases[0][1])
            spec["cases"] = [{"name": n, "case": c} for n, c in self.cases]
        Path(p).write_text(json.dumps(spec, indent=2, ensure_ascii=False), encoding="utf-8")
        self.app.msg("정보", f"배치 파일 저장: {p}")

    def run(self):
        if not self.cases or (self.worker and self.worker.is_alive()):
            return
        self.stop.clear()
        self.run_btn.state(["disabled"])
        out = self.out_var.get()
        jobs = max(1, int(self.jobs_var.get()))
        cases = list(self.cases)
        for i in range(len(cases)):
            self.tree.set(str(i), "status", "대기")

        def work():
            try:
                run_batch(cases, out, jobs=jobs,
                          on_done=lambda i, r: self.q.put(("done", i, r)),
                          on_progress=lambda i, n, it, rec: self.q.put(("it", i, it)),
                          should_stop=self.stop.is_set)
                self.q.put(("finished", out, None))
            except Exception as e:
                self.q.put(("error", str(e), None))

        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()
        self.app.msg("정보", f"{len(cases)}개 조건 계산 시작 → {out}")

    def poll(self):
        try:
            while True:
                kind, a, b = self.q.get_nowait()
                if kind == "it":
                    if a % 1 == 0 and self.tree.exists(str(a)):
                        self.tree.set(str(a), "status", "계산 중")
                        self.tree.set(str(a), "iters", str(b))
                elif kind == "done":
                    st = {"converged": "수렴", "not_converged": "미수렴", "diverged": "발산", "stopped": "멈춤",
                          "failed": "실패"}.get(b["status"], b["status"])
                    if self.tree.exists(str(a)):
                        self.tree.set(str(a), "status", st + (f" — {b['message']}" if b.get("message") else ""))
                        self.tree.set(str(a), "iters", str(b["iterations"]))
                        self.tree.set(str(a), "time", f"{b['elapsed_s']:.1f}")
                elif kind == "finished":
                    self.run_btn.state(["!disabled"])
                    self.app.msg("정보", f"여러 조건 계산 끝. 요약: {Path(a) / 'batch_summary.csv'}")
                elif kind == "error":
                    self.run_btn.state(["!disabled"])
                    self.app.msg("오류", f"여러 조건 계산 오류: {a}")
        except queue.Empty:
            pass
        if self.winfo_exists():
            self.after(250, self.poll)
