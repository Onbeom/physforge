"""'역계산' window: measurements in, values of the model out (core/identify.py), and into the analysis if accepted."""
from __future__ import annotations

import copy
import glob
import json
import queue
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, simpledialog, ttk

from ..core import identify
from ..core.case import safe_name, set_path
from ..core.measurement import override
from ..core.registry import get_module
from .batch_dialog import default_output_dir
from .case_forms import number, show
from .plots import PlotPanel
from .plots_more import read_comparison, show_comparison
from .theme import COL

USE = {"fit": "맞추기", "holdout": "확인용", "candidate": "다음 실험 후보", "ignore": "안 씀"}
ROLE = {"output": "비교", "input": "모형에 넣기", "off": "안 씀"}
WHOLE = "나누지 않고 한 번에"
VERDICT = {"determined": "정해짐", "group": "묶음으로만", "undetermined": "안 정해짐"}
METHOD_LABELS = {
    "global": "전체 찾기 (cma · none)", "evaluations": "전체 찾기 계산 수 (0 = 값마다 150)", "starts": "시작점 수", "seed": "난수 씨앗",
    "loss_scale": "잡음의 몇 배부터 덜 셀까", "local_iterations": "정밀 맞추기 최대 횟수", "step": "미분 걸음", "folds": "떼어 둘 묶음 수",
    "precision": "정해졌다고 할 폭 (값의 비)", "misfit_limit": "남은 오차 한계 (잡음의 배)", "prior_limit": "미리 아는 값에서 벗어날 한계 (배)",
    "apply_groups": "묶음으로만 정해진 값도 넣기", "jobs": "동시 계산 (0 = 최대 8)"}


class IdentifyDialog(tk.Toplevel):
    def __init__(self, app, system=None, file=None):
        super().__init__(app.root)
        self.app, self.sid, self.q = app, system.id if system else None, queue.Queue()
        self.title("역계산 — 잰 결과와 맞는 값 찾기")
        self.geometry("1240x820")
        self.transient(app.root)
        self.stop, self.worker = threading.Event(), None
        self.forward = {"type": "builtin", "case": app.project.effective_case(system)} if system else None
        self.model_name = f"{system.id} · {system.title}" if system else "(아직 없음)"
        self.files: list[str] = []
        self.parts = [{"name": "", "unknowns": [], "columns": {}}]    # the stages; one without a name: not divided
        self.part = 0                               # the one that is shown
        self.columns: dict = {}                     # measured column -> (quantity, role in the file)
        self.known: dict = {}                       # path -> (value, unit)
        self.segments: dict = {}                    # id -> [use in the file, use now, record, columns]
        self.extra: dict = {}                       # keys of an opened file that have no box here
        self.points: list = []
        self.result, self.compare = None, {}
        self._build()
        if file:
            self.open_spec(file)
        elif system:
            self._set_method(get_module(system.physics).identify_method(self.forward["case"]))
            self._describe()
        self.after(150, self._poll)

    @property
    def unknowns(self) -> list:
        return self.parts[self.part]["unknowns"]

    @unknowns.setter
    def unknowns(self, new):
        self.parts[self.part]["unknowns"] = new

    # --- window -----------------------------------------------------------------------------------------------
    def _build(self):
        bottom = ttk.Frame(self, padding=8)
        bottom.pack(side="bottom", fill="x")
        ttk.Label(bottom, text="결과 폴더").pack(side="left")
        self.out = tk.StringVar(value=str(default_output_dir() / "identify_results"))
        ttk.Entry(bottom, textvariable=self.out, width=44).pack(side="left", padx=4)
        ttk.Button(bottom, text="…", width=3, command=self._pick_out).pack(side="left")
        self.resume = tk.BooleanVar(value=False)
        tk.Checkbutton(bottom, text="멈춘 계산 이어 하기", variable=self.resume, bg=COL["bg"]).pack(side="left", padx=10)
        ttk.Button(bottom, text="닫기", command=self.close).pack(side="right")
        self.stop_button = ttk.Button(bottom, text="■ 멈춤", command=self.stop.set, state="disabled")
        self.stop_button.pack(side="right", padx=4)
        self.run_button = ttk.Button(bottom, text="▶ 찾기 시작", style="Accent.TButton", command=self.start)
        self.run_button.pack(side="right", padx=4)
        self.state = tk.StringVar(value="① 모형을 확인하고 ② 잰 기록을 넣고 ③ 찾을 값을 고르세요.")
        ttk.Label(self, textvariable=self.state, style="Status.TLabel", padding=(8, 3)).pack(side="bottom", fill="x")
        main = ttk.Panedwindow(self, orient="horizontal")
        main.pack(fill="both", expand=True)
        left, right = ttk.Frame(main, padding=6), ttk.Notebook(main)
        main.add(left, weight=1)
        main.add(right, weight=1)

        f = ttk.LabelFrame(left, text="① 모형 (앞 계산)", padding=4)
        f.pack(fill="x")
        self.model_label = ttk.Label(f, text=self.model_name, style="Panel.TLabel", wraplength=380)
        self.model_label.pack(side="left", fill="x", expand=True)
        ttk.Button(f, text="설정 저장…", command=self.save_spec).pack(side="right")
        ttk.Button(f, text="설정 열기…", command=self.open_spec).pack(side="right", padx=4)

        way = ttk.LabelFrame(left, text="④ 방법", padding=4)          # before the lists, so that they give way in a low window
        way.pack(side="bottom", fill="x", pady=4)

        f = ttk.LabelFrame(left, text="② 잰 기록 (두 번 누르면 쓰임새가 바뀝니다)", padding=4)
        f.pack(fill="both", expand=True, pady=4)
        self.seg_tree = self._tree(f, (("#0", "구간", 180), ("use", "쓰임새", 90), ("record", "기록", 120), ("columns", "잰 것", 150)), 3, self._cycle)
        self._buttons(f, ("＋ 측정 파일…", self.add_files), ("모두 빼기", self.clear_files), ("잰 열 쓰임새…", self.edit_columns))

        f = ttk.LabelFrame(left, text="③ 찾을 값 (두 번 눌러 범위와 미리 아는 값을 적습니다)", padding=4)
        f.pack(fill="both", expand=True)
        bar = ttk.Frame(f, style="Panel.TFrame")
        bar.pack(fill="x", pady=(0, 3))
        ttk.Label(bar, text="단계", style="Panel.TLabel").pack(side="left", padx=(0, 4))
        self.part_name = tk.StringVar(value=WHOLE)
        self.part_box = ttk.Combobox(bar, textvariable=self.part_name, state="readonly", width=22, values=[WHOLE])
        self.part_box.pack(side="left")
        self.part_box.bind("<<ComboboxSelected>>", lambda _e: self.show_part(self.part_box.current()))
        for text, command in (("＋ 단계…", self.add_part), ("이름…", self.rename_part), ("－ 단계", self.drop_part)):
            ttk.Button(bar, text=text, command=command).pack(side="left", padx=(4, 0))
        self.un_tree = self._tree(f, (("#0", "값", 190), ("initial", "처음", 65), ("range", "찾을 범위", 115), ("prior", "미리 아는 값", 100), ("unit", "단위", 75)), 3, self.edit_unknown)
        self._buttons(f, ("＋ 값 고르기…", self.pick_values), ("＋ 센서 어긋남…", self.pick_sensor), ("고치기…", self.edit_unknown), ("빼기", self.drop_unknown))

        f = way
        self.method = {}
        for i, (k, v) in enumerate(identify.METHOD.items()):
            r, c = divmod(i, 2)
            ttk.Label(f, text=METHOD_LABELS.get(k, k), style="Panel.TLabel").grid(row=r, column=2 * c, sticky="w", padx=(4, 4))
            var = self.method[k] = tk.BooleanVar(value=v) if isinstance(v, bool) else tk.StringVar(value=show(v))
            (ttk.Checkbutton(f, variable=var) if isinstance(v, bool) else ttk.Entry(f, textvariable=var, width=8)).grid(row=r, column=2 * c + 1, sticky="w", pady=1)

        tab = ttk.Frame(right)
        right.add(tab, text="결과")
        self.banner = tk.Label(tab, text="아직 계산하지 않았습니다", anchor="w", justify="left", bg=COL["panel"], fg=COL["sub"], font=self.app.fonts["bold"], padx=8, pady=6, wraplength=560)
        self.banner.pack(fill="x")
        self.res_tree = self._tree(tab, (("#0", "값", 185), ("initial", "처음", 70), ("value", "찾은 값", 75), ("ci", "95 % 구간", 130), ("verdict", "판정", 75), ("unit", "단위", 70)), 9, None)
        self.res_tree.bind("<<TreeviewSelect>>", self._note)
        for tag, colour in (("determined", "#15803d"), ("group", "#b45309"), ("undetermined", COL["sub"])):
            self.res_tree.tag_configure(tag, foreground=colour)
        bar = ttk.Frame(tab, padding=4)
        bar.pack(fill="x")
        self.apply_button = ttk.Button(bar, text="찾은 값을 해석에 넣기", style="Accent.TButton", command=self.apply, state="disabled")
        self.apply_button.pack(side="left")
        self.words = tk.Text(tab, height=9, wrap="word", font=self.app.fonts["base"], bg=COL["panel"], relief="flat", padx=8)
        self.words.pack(fill="both", expand=True)
        self.words.configure(state="disabled")
        tab = ttk.Frame(right)
        right.add(tab, text="잰 값과 비교")
        self.which = tk.StringVar()
        self.which_box = ttk.Combobox(tab, textvariable=self.which, state="readonly", width=40)
        self.which_box.pack(anchor="w", padx=6, pady=4)
        self.which_box.bind("<<ComboboxSelected>>", lambda _e: show_comparison(self.plot, self.compare, self.which.get()))
        self.plot = PlotPanel(tab, self.app.fonts)
        self.plot.pack(fill="both", expand=True)
        self.plot.fig.set_layout_engine("tight")                    # fits again whenever the size changes
        self.plot.message("계산이 끝나면 구간마다 잰 값과 계산을 함께 그립니다")
        tab = ttk.Frame(right)
        right.add(tab, text="진행")
        self.progress = PlotPanel(tab, self.app.fonts)
        self.progress.pack(fill="both", expand=True)
        self.progress.fig.set_layout_engine("tight")
        self.progress.message("찾는 동안 남은 오차가 줄어드는 모습이 나옵니다")
        self.tabs = right
        self.protocol("WM_DELETE_WINDOW", self.close)

    def _tree(self, parent, columns, height, on_double):
        f = ttk.Frame(parent)
        f.pack(fill="both", expand=True)
        t = ttk.Treeview(f, columns=[c for c, _, _ in columns[1:]], height=height)
        for c, text, w in columns:
            t.heading(c, text=text)
            t.column(c, width=w, anchor="w")
        bar = ttk.Scrollbar(f, orient="vertical", command=t.yview)
        t.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        t.pack(fill="both", expand=True)
        if on_double:
            t.bind("<Double-1>", lambda _e: on_double())
        return t

    @staticmethod
    def _buttons(parent, *items):
        f = ttk.Frame(parent, style="Panel.TFrame")
        f.pack(fill="x", pady=(3, 0))
        for text, command in items:
            ttk.Button(f, text=text, command=command).pack(side="left", padx=(0, 4))

    def _pick_out(self):
        d = filedialog.askdirectory(parent=self, title="결과 폴더")
        if d:
            self.out.set(d)

    def _set_method(self, values):
        for k, v in values.items():
            if k in self.method:
                self.method[k].set(v if isinstance(v, bool) else show(v))

    # --- the file ---------------------------------------------------------------------------------------------
    def spec(self) -> dict:
        """What the window says, as a physforge.identify document."""
        method = {}
        for k, var in self.method.items():
            text = var.get()
            default = identify.METHOD[k]
            if isinstance(default, bool):
                method[k] = bool(text)
            elif isinstance(default, str):
                method[k] = text.strip()
            elif not text.strip():
                method[k] = None if k == "loss_scale" else default
            else:
                try:
                    method[k] = number(text, default)
                except ValueError:
                    raise ValueError(f"④ 방법의 '{METHOD_LABELS.get(k, k)}': 숫자가 아닙니다 ({text})") from None
        doc = {"format": identify.IDENTIFY_FORMAT, "format_version": "1.0", **self.extra, "forward": self.forward, "measurements": self.files}
        parts = [{k: v for k, v in p.items() if v or k == "unknowns"} for p in self.parts]
        doc |= {"stages": parts} if parts[0].get("name") else parts[0]
        doc["method"] = method
        now = {i: s[1] for i, s in self.segments.items()}
        if any(s[1] != s[0] for s in self.segments.values()):
            doc["segments"] = [glob.escape(i) for i, u in now.items() if u != "ignore"]
            doc["holdout"] = [glob.escape(i) for i, u in now.items() if u == "holdout"]
        return doc

    def save_spec(self, path=None):
        p = path or filedialog.asksaveasfilename(parent=self, title="역계산 설정 저장", defaultextension=".json", filetypes=[("역계산 설정 (JSON)", "*.json")])
        if not p:
            return None
        try:
            text = json.dumps(self.spec(), indent=2, ensure_ascii=False)
        except ValueError as e:
            messagebox.showerror("역계산", str(e), parent=self)
            return None
        Path(p).parent.mkdir(parents=True, exist_ok=True)
        Path(p).write_text(text, encoding="utf-8", newline="\n")
        return Path(p)

    def open_spec(self, path=None):
        p = path or filedialog.askopenfilename(parent=self, title="역계산 설정 열기", filetypes=[("역계산 설정 (JSON)", "*.json"), ("모든 파일", "*.*")])
        if not p:
            return
        try:
            doc, folder = identify.load_spec(p)
            files = [str(f.resolve()) for f in identify._measurement_files(doc, folder)]
            parts = [{**s, "name": name, "unknowns": one.get("unknowns") or [], "columns": one["columns"]} for s, (name, one) in zip(doc.get("stages") or [], identify._stages(doc))]
        except (OSError, ValueError) as e:
            messagebox.showerror("설정 열기 실패", str(e), parent=self)
            return
        self.forward = copy.deepcopy(doc.get("forward")) or self.forward
        if isinstance((self.forward or {}).get("case"), str):
            self.forward["case"] = str((folder / self.forward["case"]).resolve())
        if (self.forward or {}).get("type") == "external" and not self.forward.get("cwd"):
            self.forward["cwd"] = str(folder)
        self.sid = None if doc.get("forward") else self.sid
        self.model_name = "바깥 계산기: " + " ".join(map(str, self.forward.get("command", []))) if self.forward.get("type") == "external" else \
            f"조건: {self.forward['case'] if isinstance(self.forward.get('case'), str) else (self.forward.get('case') or {}).get('name', '')}"
        self.model_label.configure(text=self.model_name)
        self.files = files
        self.parts = copy.deepcopy(parts or [{"name": "", "unknowns": doc.get("unknowns") or [], "columns": doc.get("columns") or {}}])
        self.extra = {k: v for k, v in doc.items() if k not in ("format", "format_version", "forward", "measurements", "unknowns", "columns", "method", "stages")}
        self.segments = {}
        self._set_method(doc.get("method") or {})
        self.show_part(0)
        self._describe()

    # --- stages -----------------------------------------------------------------------------------------------
    def show_part(self, i):
        self.part = i
        names = [f"{k + 1} · {p['name']}" if p["name"] else WHOLE for k, p in enumerate(self.parts)]
        self.part_box.configure(values=names)
        self.part_name.set(names[i])
        self._fill_unknowns()

    def _ask_name(self, now):
        name = simpledialog.askstring("단계", "단계의 이름", initialvalue=now, parent=self)
        name = (name or "").strip()
        if name in [p["name"] for p in self.parts]:
            messagebox.showinfo("단계", f"이미 있는 이름입니다: {name}", parent=self)
            return ""
        return name

    def add_part(self, name=None):
        """Solve in turn: what the first stage finds is held in the next (command -> wheels, then wheels -> body)."""
        name = name or self._ask_name(f"{len(self.parts) + 1}단계")
        if name:
            self.parts[0]["name"] = self.parts[0]["name"] or "1단계"
            self.parts.append({"name": name, "unknowns": [], "columns": {}})
            self.show_part(len(self.parts) - 1)

    def rename_part(self):
        if self.parts[0]["name"]:
            name = self._ask_name(self.parts[self.part]["name"])
            if name:
                self.parts[self.part]["name"] = name
                self.show_part(self.part)

    def drop_part(self):
        if len(self.parts) > 1:
            del self.parts[self.part]
            if len(self.parts) == 1:
                self.parts[0]["name"] = ""
            self.show_part(min(self.part, len(self.parts) - 1))

    def role(self, column) -> str:
        """What the shown stage does with a measured column."""
        said = override(self.parts[self.part]["columns"], column)
        return "off" if not said.get("use", True) else said.get("role", self.columns[column][1])

    def set_role(self, column, role):
        rules, name = self.parts[self.part]["columns"], glob.escape(column)
        rule = {k: v for k, v in rules.pop(name, {}).items() if k not in ("use", "role")}
        now = override(rules, column)
        if role == "off" or not now.get("use", True):
            rule["use"] = role != "off"
        if role != "off" and role != now.get("role", self.columns[column][1]):
            rule["role"] = role
        if rule:
            rules[name] = rule                      # last: it wins over patterns

    def edit_columns(self):
        if not self.columns:
            messagebox.showinfo("잰 열", "먼저 측정 파일을 넣어 주세요.", parent=self)
            return
        ColumnRoles(self)

    # --- measurements -------------------------------------------------------------------------------------------
    def add_files(self, paths=None):
        paths = paths or filedialog.askopenfilenames(parent=self, title="측정 파일 (measurement.json)", filetypes=[("PhysForge 측정 (JSON)", "*.json"), ("모든 파일", "*.*")])
        self.files += [str(Path(p).resolve()) for p in paths if str(Path(p).resolve()) not in self.files]
        self._describe()

    def clear_files(self):
        self.files, self.segments, self.columns = [], {}, {}
        self._fill_segments()

    def _cycle(self):
        for i in self.seg_tree.selection():
            s = self.segments[i]
            order = {"fit": ["fit", "holdout", "ignore"]}.get(s[0], [s[0], "ignore"])
            s[1] = order[(order.index(s[1]) + 1) % len(order)]
        self._fill_segments()

    def _fill_segments(self):
        picked = self.seg_tree.selection()
        self.seg_tree.delete(*self.seg_tree.get_children())
        for i, (_, use, record, columns) in self.segments.items():
            self.seg_tree.insert("", "end", iid=i, text=i, values=(USE.get(use, use), record, ", ".join(columns)))
        self.seg_tree.selection_set([i for i in picked if i in self.segments])

    def _describe(self):
        """Read the files and the model, away from the window (an outside program may take a while to start)."""
        if not self.forward or self.worker and self.worker.is_alive():
            return
        doc = {"format": identify.IDENTIFY_FORMAT, "forward": self.forward, "measurements": self.files}
        old = {i: s[1] for i, s in self.segments.items()}
        hold = {k: self.extra.pop(k) for k in ("segments", "holdout") if k in self.extra}
        self.state.set("기록과 모형을 읽는 중…")

        def work():
            try:
                found = identify.describe_spec(doc)
                if hold:                                        # what the opened file chose, beside what the records say
                    def key(s):
                        return s["record"], s["id"].removeprefix(s["record"] + "/")
                    chosen = {key(s): s["use"] for s in identify.describe_spec({**doc, **hold})["segments"]}
                    old.update({s["id"]: chosen.get(key(s), "ignore") for s in found["segments"]})
                self.q.put(("described", (found, old)))
            except Exception as e:
                self.q.put(("error", f"기록이나 모형을 읽지 못했습니다: {e}"))
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    # --- unknowns ------------------------------------------------------------------------------------------------
    def _fill_unknowns(self):
        self.un_tree.delete(*self.un_tree.get_children())
        for x in self.unknowns:
            p = x["path"]
            value, unit = self.known.get(p, (x.get("initial"), ""))
            value = x.get("initial", value)
            lo, hi = x.get("min"), x.get("max")
            if value is not None and value > 0:
                lo, hi = value / 10 if lo is None else lo, value * 10 if hi is None else hi
            prior = x.get("prior")
            self.un_tree.insert("", "end", iid=p, text=p, values=(
                "" if value is None else f"{value:.5g}", "? 적어 주세요" if lo is None or hi is None else f"{lo:.4g} ~ {hi:.4g}",
                f"{prior['value']:.5g} ± {prior['sigma']:.2g}" if prior else "", unit))

    def add_unknowns(self, paths):
        have = {x["path"] for x in self.unknowns}
        self.unknowns += [{"path": p} for p in paths if p not in have]
        self._fill_unknowns()

    def pick_values(self):
        if not self.known:
            messagebox.showinfo("찾을 값", "먼저 모형이 있어야 합니다. 해석을 고르고 다시 열거나 설정 파일을 여세요.", parent=self)
            return
        Picker(self, "찾을 값 고르기", {p: f"{v:.5g} {u}" for p, (v, u) in self.known.items()}, self.add_unknowns)

    def pick_sensor(self):
        columns = dict.fromkeys(c for s in self.segments.values() for c in s[3])
        names = {f"sensor.{c}.{k}": t for c in columns for k, t in (("offset", "치우침"), ("scale", "배율"), ("delay", "시간 어긋남 [s]"))}
        if not names:
            messagebox.showinfo("센서 어긋남", "먼저 측정 파일을 넣어 주세요.", parent=self)
            return
        Picker(self, "센서의 어긋남", names, self.add_unknowns)

    def drop_unknown(self):
        gone = set(self.un_tree.selection())
        self.unknowns = [x for x in self.unknowns if x["path"] not in gone]
        self._fill_unknowns()

    def edit_unknown(self):
        for p in self.un_tree.selection()[:1]:
            UnknownEditor(self, next(x for x in self.unknowns if x["path"] == p))

    # --- running ---------------------------------------------------------------------------------------------------
    def start(self):
        if self.worker and self.worker.is_alive():
            return
        empty = next((p["name"] for p in self.parts if not p["unknowns"]), None)
        missing = "모형이 없습니다" if not self.forward else "② 측정 파일을 넣어 주세요" if not self.files else \
            (f"단계 '{empty}': " if empty else "") + "③ 찾을 값을 하나 이상 골라 주세요" if empty is not None else ""
        if missing:
            messagebox.showinfo("역계산", missing, parent=self)
            return
        out = Path(self.out.get())
        path = self.save_spec(out / "identify.json")
        if path is None:
            return
        resume = self.resume.get()
        self.stop.clear()
        self.points, self.result, self.compare = [], None, {}
        self.res_tree.delete(*self.res_tree.get_children())
        self._say(self.banner, "계산하는 중…", COL["sub"])
        self._tell("")
        self.apply_button.configure(state="disabled")
        self.run_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.tabs.select(2)

        def work():
            try:
                doc = identify.run(path, out, resume=resume, on_progress=lambda e: self.q.put(("progress", e)), should_stop=self.stop.is_set)
                self.q.put(("finished", (doc, read_comparison(out / "comparison.csv"))))
            except identify.Stopped as e:
                self.q.put(("stopped", str(e)))
            except Exception as e:
                self.q.put(("error", str(e) or type(e).__name__))
        self.worker = threading.Thread(target=work, daemon=True)
        self.worker.start()

    def _poll(self):
        drawn = False
        try:
            while True:
                kind, data = self.q.get_nowait()
                if kind == "progress":
                    if data["event"] == "stage":
                        self.state.set(data["message"])
                    elif data["event"] == "progress" and data.get("error") is not None:
                        self.points.append((data["points"], data["error"]))
                        part = f"{data['part']} · " if "part" in data else ""
                        part += f"{100 * data['fraction']:.0f} % · " if data.get("fraction") is not None else ""
                        self.state.set(f"{part}계산 {data['points']}번 · 남은 오차 {data['error']:.4g} (잡음의 배수)")
                        drawn = True
                elif kind == "described":
                    doc, old = data
                    self.known = {p["path"]: (p["value"], p["unit"]) for p in doc["parameters"]}
                    self.columns = {c["column"]: (c["quantity"], c["role"]) for c in doc["columns"]}
                    self.segments = {s["id"]: [s["use"], old.get(s["id"], s["use"]), s["record"], s["columns"]] for s in doc["segments"]}
                    self._fill_segments()
                    self._fill_unknowns()
                    self.state.set(" · ".join([f"모형의 값 {len(self.known)}개, 구간 {len(self.segments)}개를 읽었습니다", *doc["notes"][:2]]))
                elif kind == "finished":
                    self._idle()
                    self.show_result(*data)
                elif kind in ("stopped", "error"):
                    self._idle()
                    self._say(self.banner, data, COL["error"] if kind == "error" else COL["sub"])
                    self.state.set(data)
                    self.tabs.select(0)
        except queue.Empty:
            pass
        if drawn:
            self._draw_progress()
        if self.winfo_exists():
            self.after(200, self._poll)

    def _idle(self):
        self.run_button.configure(state="normal")
        self.stop_button.configure(state="disabled")

    def _draw_progress(self):
        fig = self.progress.fig
        fig.clear()
        ax = fig.add_subplot(111)
        ax.semilogy(*zip(*self.points), color="#0f766e", lw=1.6)
        ax.axhline(1, color="#9ca3af", ls="--", lw=1)
        ax.set_xlabel("계산한 횟수")
        ax.set_ylabel("남은 오차 (잡음의 배수, 1 이면 잡음만 남음)")
        ax.grid(alpha=0.3, which="both")
        self.progress.draw()

    # --- result ----------------------------------------------------------------------------------------------------
    @staticmethod
    def _say(label, text, colour):
        label.configure(text=text, fg=colour)

    def _tell(self, text):
        self.words.configure(state="normal")
        self.words.delete("1.0", "end")
        self.words.insert("1.0", text)
        self.words.configure(state="disabled")

    def show_result(self, doc, compare=None):
        self.result, self.compare = doc, compare or {}
        some = " · ".join(f"{s['name']} {'채택' if s['accepted'] else '채택 안 함'}" for s in doc.get("stages") or [])
        if doc["accepted"] and doc["rejected_because"]:
            self._say(self.banner, f"일부만 채택 ({some}): " + " / ".join(doc["rejected_because"]), "#b45309")
        elif doc["accepted"]:
            self._say(self.banner, "채택: 떼어 둔 기록에서도 나아졌습니다" + (f" ({some})" if some else ""), "#15803d")
        else:
            self._say(self.banner, "채택하지 않음: " + " / ".join(doc["rejected_because"]), COL["error"])
        self.res_tree.delete(*self.res_tree.get_children())
        for i, p in enumerate(doc["parameters"]):
            ci = f"{p['ci95'][0]:.4g} ~ {p['ci95'][1]:.4g}" if p["ci95"] else "—"
            self.res_tree.insert("", "end", iid=str(i), text=p["path"], tags=(p["verdict"],),
                                 values=(f"{p['initial']:.5g}", f"{p['value']:.5g}", ci, VERDICT[p["verdict"]], p["unit"]))
        lines = []
        for part in doc.get("stages") or [doc]:
            e, head = part["error"], f"[{part['name']}] " if doc.get("stages") else ""
            lines.append(f"{head}남은 오차 (잡음의 배수): 처음 {e['fit']['before']:.3g} → {e['fit']['after']:.3g}")
            for k, name in (("holdout", "확인용 기록"), ("cross_validation", "돌아가며 떼어 둔 기록")):
                if e.get(k):
                    lines.append(f"{head}{name}: {e[k]['before']:.3g} → {e[k]['after']:.3g} ({e[k]['of']}묶음 중 {e[k]['improved']}묶음에서 나아짐)")
        lines += ["", *(g["note"] for g in doc["groups"]), *("주의: " + w for w in doc["warnings"])]
        lines += ["다음에 재면 좋은 것: " + n["description"] + (f" → {', '.join(n['determines'])} 이(가) 정해집니다" if n.get("determines") else "") for n in doc["next_experiments"]]
        self._tell("\n".join(lines))
        names = list(dict.fromkeys(s for s, _ in self.compare))
        self.which_box.configure(values=names)
        if names:
            self.which.set(names[0])
            show_comparison(self.plot, self.compare, names[0])
        if doc["accepted"] and self._target() and any(p["apply"] for p in doc["parameters"]):
            self.apply_button.configure(state="normal")
        self.state.set(f"끝났습니다 ({doc.get('seconds', 0):.0f}초). 결과: {Path(self.out.get()) / 'parameters.json'}")
        self.tabs.select(0)

    def _note(self, _e=None):
        for i in self.res_tree.selection()[:1]:
            p = self.result["parameters"][int(i)]
            self.state.set(f"{p['path']}: {p['note'] or '원하는 정밀도로 정해졌습니다'}")

    def _target(self):
        return next((s for s in self.app.project.systems if s.id == self.sid), None)

    def apply(self):
        """Accepted values go into a copy of the analysis, so the model before and after can be compared."""
        s = self._target()
        if s is None or not self.result:
            return
        values = {p["path"]: p["value"] for p in self.result["parameters"] if p["apply"]}
        new = self.app.project.duplicate(s.id)
        new.title = f"{s.title} (역계산)"
        for path, v in values.items():
            set_path(new.case, path, v)
        self.app.msg("정보", f"찾은 값 {len(values)}개를 {s.id} 의 복사본 {new.id} 에 넣었습니다: " + ", ".join(f"{p} = {v:.5g}" for p, v in values.items()), new.id)
        self.app.select(new.id, "setup")
        self.app.on_case_changed()
        self.apply_button.configure(state="disabled")

    def close(self):
        if self.worker and self.worker.is_alive() and str(self.stop_button["state"]) == "normal":
            if not messagebox.askyesno("역계산", "계산을 멈추고 닫을까요? 그때까지의 계산은 결과 폴더에 남아 이어 할 수 있습니다.", parent=self):
                return
            self.stop.set()
        self.destroy()


class ColumnRoles(tk.Toplevel):
    """What the shown stage does with each measured column: compare it, give it to the model, or leave it out."""

    def __init__(self, parent):
        super().__init__(parent)
        self.parent = parent
        self.title("잰 열 쓰임새 — " + parent.part_name.get())
        self.geometry("560x420")
        self.transient(parent)
        ttk.Label(self, text="두 번 누르면 바뀝니다. '모형에 넣기'는 잰 값을 그대로 모형에 주고 비교하지 않습니다 "
                  "(예: 잰 바퀴 각을 넣고 몸의 움직임만 맞추기).", wraplength=530, padding=8).pack(fill="x")
        ttk.Button(self, text="닫기", command=self.destroy).pack(side="bottom", anchor="e", padx=8, pady=6)
        self.tree = parent._tree(self, (("#0", "열", 170), ("quantity", "잰 것", 190), ("role", "쓰임새", 120)), 10, self.cycle)
        self.fill()

    def fill(self):
        picked = self.tree.selection()
        self.tree.delete(*self.tree.get_children())
        for c, (quantity, _) in self.parent.columns.items():
            self.tree.insert("", "end", iid=c, text=c, values=(quantity, ROLE[self.parent.role(c)]))
        self.tree.selection_set(picked)

    def cycle(self):
        for c in self.tree.selection():
            order = ["output", "input", "off"] if self.parent.columns[c][1] == "output" else ["input", "off"]
            self.parent.set_role(c, order[(order.index(self.parent.role(c)) + 1) % len(order)])
        self.fill()


class Picker(tk.Toplevel):
    """Choose names from a long list."""

    def __init__(self, parent, title, names: dict, on_done):
        super().__init__(parent)
        self.title(title)
        self.geometry("520x560")
        self.transient(parent)
        self.names, self.on_done = names, on_done
        top = ttk.Frame(self, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="찾기").pack(side="left")
        self.find = tk.StringVar()
        ttk.Entry(top, textvariable=self.find, width=30).pack(side="left", padx=6)
        self.find.trace_add("write", lambda *_: self.fill())
        bar = ttk.Frame(self, padding=6)
        bar.pack(side="bottom", fill="x")
        ttk.Label(bar, text="Ctrl · Shift 로 여러 개").pack(side="left")
        ttk.Button(bar, text="닫기", command=self.destroy).pack(side="right")
        ttk.Button(bar, text="넣기", style="Accent.TButton", command=self.done).pack(side="right", padx=4)
        self.tree = ttk.Treeview(self, columns=("now",), selectmode="extended")
        self.tree.heading("#0", text="값")
        self.tree.heading("now", text="지금")
        self.tree.column("#0", width=330)
        self.tree.pack(fill="both", expand=True, padx=6)
        self.tree.bind("<Double-1>", lambda _e: self.done())
        self.fill()

    def fill(self):
        self.tree.delete(*self.tree.get_children())
        words = self.find.get().split()
        for p, now in self.names.items():
            if all(w in p for w in words):
                self.tree.insert("", "end", iid=p, text=p, values=(now,))

    def done(self):
        self.on_done(self.tree.selection())
        self.destroy()


class UnknownEditor(tk.Toplevel):
    """Range, prior knowledge and wanted precision of one unknown."""

    FIELDS = (("initial", "처음 값"), ("min", "가장 작은 값"), ("max", "가장 큰 값"), ("prior.value", "미리 아는 값 (자로 잰 치수 등)"),
              ("prior.sigma", "그 값의 오차 (표준편차)"), ("precision", "정해졌다고 할 95 % 반폭"))

    def __init__(self, parent, x):
        super().__init__(parent)
        self.parent, self.x, self.vars = parent, x, {}
        value, unit = parent.known.get(x["path"], (None, ""))
        self.title(x["path"])
        self.transient(parent)
        f = ttk.Frame(self, padding=10, style="Panel.TFrame")
        f.pack(fill="both", expand=True)
        filled = {"initial": value, **({"min": value / 10, "max": value * 10} if value is not None and value > 0 else {}),
                  "precision": 0.2 * abs(value) if value else None, **{k: x[k] for k in ("initial", "min", "max", "precision") if x.get(k) is not None}}
        prior = x.get("prior") or {}
        for i, (k, text) in enumerate(self.FIELDS):
            ttk.Label(f, text=text, style="Panel.TLabel").grid(row=i, column=0, sticky="w", pady=3)
            now = prior.get(k[6:]) if k.startswith("prior") else filled.get(k)
            self.vars[k] = (tk.StringVar(value="" if now is None else f"{now:.8g}"), "" if now is None else f"{now:.8g}")
            ttk.Entry(f, textvariable=self.vars[k][0], width=16).grid(row=i, column=1, padx=6)
            ttk.Label(f, text=unit, style="Sub.TLabel").grid(row=i, column=2, sticky="w")
        self.also = tk.StringVar(value=json.dumps(x["also"], ensure_ascii=False) if x.get("also") else "")
        ttk.Label(f, text="함께 움직일 값 (경로, 쉼표로)", style="Panel.TLabel").grid(row=9, column=0, sticky="w", pady=3)
        ttk.Entry(f, textvariable=self.also, width=34).grid(row=9, column=1, columnspan=2, padx=6)
        self.problem = ttk.Label(f, text="비운 칸은 기본값을 씁니다. 미리 아는 값은 있을 때만 적습니다.", style="Sub.TLabel", wraplength=380)
        self.problem.grid(row=10, column=0, columnspan=3, sticky="w", pady=6)
        ttk.Button(f, text="확인", style="Accent.TButton", command=self.done).grid(row=11, column=1, sticky="e")
        self.bind("<Return>", lambda _e: self.done())

    def done(self):
        new = {"path": self.x["path"], **{k: v for k, v in self.x.items() if k in ("scale", "unit")}}
        try:
            for k, (var, start) in self.vars.items():
                text = var.get().strip()
                if not text or (text == start and not k.startswith("prior") and k not in self.x):   # still the default
                    continue
                v = self.x[k] if text == start and k in self.x else number(text)
                if k.startswith("prior"):
                    new.setdefault("prior", {})[k[6:]] = v
                else:
                    new[k] = v
            if len(new.get("prior", {"": 0, " ": 0})) != 2:
                raise ValueError("미리 아는 값과 그 오차를 둘 다 적거나 둘 다 비워 주세요")
            also = self.also.get().strip()
            if also:
                new["also"] = json.loads(also) if also.startswith("[") else [p.strip() for p in also.split(",") if p.strip()]
        except ValueError as e:
            self.problem.configure(text=str(e), style="Err.TLabel")
            return
        self.x.clear()
        self.x.update(new)
        self.parent._fill_unknowns()
        self.destroy()
