"""The window itself: every stage of every example can be shown, and what is typed reaches the case.
Needs a display (xvfb-run is enough); skipped without one."""
import copy
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import numpy as np  # noqa: E402

from physforge.core import identify  # noqa: E402
from physforge.core.registry import all_modules, get_module  # noqa: E402

try:
    import tkinter as tk
    _root = tk.Tk()
    _root.destroy()
    HERE = True
except Exception:
    HERE = False


@unittest.skipUnless(HERE, "no display")
class Window(unittest.TestCase):
    def setUp(self):
        from physforge.gui.app import App
        self.root = tk.Tk()
        self.root.withdraw()
        self.wrong = []
        self.root.report_callback_exception = lambda *a: self.wrong.append(a)
        self.app = App(self.root)
        self.addCleanup(self.shut)
        self.spin(0.1)

    def shut(self):
        for job in self.root.tk.splitlist(self.root.tk.call("after", "info")):
            self.root.tk.call("after", "cancel", job)
        self.root.destroy()

    def tearDown(self):
        self.assertEqual(self.wrong, [])

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            self.root.update()
            time.sleep(0.005)

    def entries(self, widget=None):
        from tkinter import ttk
        w = widget or self.app.form_area.inner
        return [c for c in w.winfo_children() if type(c) is ttk.Entry] + [e for c in w.winfo_children() for e in self.entries(c)]

    def test_every_stage_of_every_example(self):
        errors = []
        self.app.msg = lambda kind, text, *a: errors.append(text) if kind == "오류" else None
        for m in all_modules():
            if not m.available:
                continue
            for key in m.templates():
                with self.subTest(physics=m.key, template=key):
                    s = self.app.add_template(key, m.key)
                    before = copy.deepcopy(s.case)
                    for stage in ("geometry", "mesh", "setup", "solve", "results"):
                        self.app.select(s.id, stage)
                        for e in self.entries():                # looking at a number must not change it
                            e.event_generate("<FocusOut>")
                        self.root.update_idletasks()
                    self.assertEqual(s.case, before)
        self.assertEqual(errors, [])

    def test_a_number_that_is_typed_reaches_the_case(self):
        s = self.app.add_template("cantilever", "mechanical")
        self.app.select(s.id, "setup")
        young = next(e for e in self.entries() if e.get() == f"{s.case['material']['young']:.12g}")
        young.delete(0, "end")
        young.insert(0, "7.123456789e10")
        young.event_generate("<FocusOut>")
        self.assertEqual(s.case["material"]["young"], 7.123456789e10)

    def test_items_are_added_and_taken_away(self):
        from physforge.gui import forms
        from physforge.gui.case_forms import CasePanel
        s = self.app.add_template("cantilever", "mechanical")
        self.app.select(s.id, "setup")
        panel = CasePanel(forms.FormBuilder(self.app.form_area.inner, self.app.binder, self.app.fonts), self.app, s, "setup", s.case)
        n = len(s.case["loads"])
        with mock.patch("physforge.gui.case_forms.simpledialog.askstring", return_value="own.weight"):
            panel.add("loads", {"type": "gravity", "vector": [0.0, 0.0, -9.81]}, "중력")
        self.assertEqual(s.case["loads"]["own_weight"], {"type": "gravity", "vector": [0.0, 0.0, -9.81]})      # a dot would split the path
        self.assertEqual(len(s.case["loads"]), n + 1)
        panel.remove("loads.own_weight")
        self.assertEqual(len(s.case["loads"]), n)

    def test_solid_and_motion_results_are_drawn(self):
        from physforge.gui import plots_more
        for physics, key in (("mechanical", "camera_bracket"), ("motion", "rover")):
            with self.subTest(physics=physics):
                s = self.app.add_template(key, physics)
                if physics == "motion":
                    s.case["duration"] = 0.5
                self.spin(30, lambda: physics == "motion" or s.mesh is not None)
                self.app.solve_system(s.id)
                self.spin(0.2)
                self.spin(60, lambda: not self.app.worker.is_alive())
                self.spin(0.5)
                self.assertIsNotNone(s.result)
                views = plots_more.solid_views(s.result) if physics == "mechanical" else \
                    plots_more.motion_views(get_module("motion").columns(s.result.model.case, s.result))
                self.assertGreaterEqual(len(views), 4)
                for v in views:
                    self.app.view_opts[physics] = v
                    self.app.show_plot()
                    self.assertTrue(self.app.plot.fig.axes)
                    self.app.plot.canvas.draw()

    def test_identification_from_the_window(self):
        from physforge.gui.identify_dialog import IdentifyDialog
        motion = get_module("motion")
        s = self.app.add_template("pendulum", "motion")
        s.case["duration"] = 3.0
        rng = np.random.default_rng(1)
        with tempfile.TemporaryDirectory() as folder:
            files = []
            for i, start in enumerate((1.2, 0.7, 1.0)):
                true = copy.deepcopy(s.case)
                true["joint"] = {"hinge": {"damping": 0.004, "frictionloss": 0.0}}
                true["initial"] = {"joint": {"hinge": start}}
                h = motion.solve(true)
                t, q = h.t[::10], motion.columns(true, h)["q.hinge"][0][::10]
                np.savetxt(Path(folder) / f"q{i}.csv", np.column_stack([t, q + 0.002 * rng.standard_normal(len(t))]), delimiter=",", header="t,q", comments="")
                p = Path(folder) / f"swing{i}.json"
                p.write_text(json.dumps({"format": "physforge.measurement", "format_version": "1.0", "name": f"swing{i}",
                                         "series": [{"file": f"q{i}.csv", "columns": {"q": {"quantity": "joint_position", "target": "hinge", "unit": "rad", "sigma": 0.002}}}],
                                         "segments": [{"name": "s", "t0": 0.0, "t1": 3.0}]}), encoding="utf-8")
                files.append(str(p))
            s.case["joint"] = {"hinge": {"damping": 0.01, "frictionloss": 0.0}}
            w = IdentifyDialog(self.app, s)
            self.spin(10, lambda: bool(w.known))
            w.add_files(files)
            self.spin(10, lambda: bool(w.segments))
            w.seg_tree.selection_set([list(w.segments)[2]])
            w._cycle()                                          # the third record is kept for the check
            w.add_unknowns(["joint.hinge.damping"])
            w.method["global"].set("none")
            w.out.set(str(Path(folder) / "out"))
            w.start()
            self.spin(60, lambda: w.result is not None or not w.worker.is_alive())
            self.spin(0.5, lambda: w.result is not None)
            self.assertIsNotNone(w.result, w.state.get())
            self.assertTrue(w.result["accepted"], w.result["rejected_because"])
            self.assertEqual(w.result["segments"], {"fit": 2, "holdout": 1, "candidate": 0})
            w.apply()
            self.assertAlmostEqual(self.app.project.systems[-1].case["joint"]["hinge"]["damping"], 0.004, delta=2e-4)
            self.assertEqual(s.case["joint"]["hinge"]["damping"], 0.01)          # the first model stays
            first = w.spec()
            w.close()
            again = IdentifyDialog(self.app, None, str(Path(folder) / "out" / "identify.json"))
            self.spin(10, lambda: bool(again.segments))
            second = again.spec()
            self.assertEqual({k: v for k, v in first.items() if k != "forward"}, {k: v for k, v in second.items() if k != "forward"})
            identify.describe_spec(second)
            again.close()

    def test_stages_in_the_window(self):
        """Command -> wheels, then measured wheels -> body: made in the window, saved, opened again and run."""
        from physforge.gui.identify_dialog import ColumnRoles, IdentifyDialog
        from tests.test_identify import SIGMA, UNKNOWNS, record
        with tempfile.TemporaryDirectory() as folder:
            rng = np.random.default_rng(5)
            for i in range(4):
                record(folder, f"r{i}", [("rot", 5 + i), ("str", 4 + i)], rng=rng, weak=0.8)
            p = Path(folder) / "id.json"
            robot = str(Path(__file__).resolve().parent / "data" / "fake_robot.py")
            p.write_text(json.dumps({"format": "physforge.identify", "format_version": "1.0", "measurements": ["*/measurement.json"],
                                     "forward": {"type": "external", "command": [sys.executable, robot]}, "method": {"global": "none", "jobs": 4}, "unknowns": UNKNOWNS[2:]}))
            w = IdentifyDialog(self.app, None, str(p))
            self.spin(20, lambda: bool(w.columns))
            w.add_part("몸")
            w.unknowns = copy.deepcopy(UNKNOWNS[:2])
            d = ColumnRoles(w)
            d.tree.selection_set(["ql", "qr"])
            d.cycle()                                           # 비교 -> 모형에 넣기
            self.assertEqual([w.role(c) for c in (*SIGMA, "left")], ["input", "input", "output", "output", "input"])
            w.show_part(0)
            d.tree.selection_set(["s", "yaw"])
            d.cycle(), d.cycle()                                # -> 안 씀
            self.assertEqual([w.role(c) for c in SIGMA], ["output", "output", "off", "off"])
            d.cycle(), d.cycle(), d.cycle()                     # once round leaves the same
            self.assertEqual(w.parts[0]["columns"], {"s": {"use": False}, "yaw": {"use": False}})
            d.destroy()
            saved = w.save_spec(Path(folder) / "two.json")
            doc = json.loads(saved.read_text(encoding="utf-8"))
            self.assertEqual([s["name"] for s in doc["stages"]], ["1단계", "몸"])
            self.assertNotIn("unknowns", doc)
            w.close()
            w = IdentifyDialog(self.app, None, str(saved))
            self.spin(20, lambda: bool(w.columns))
            self.assertEqual(w.spec()["stages"], doc["stages"])
            w.out.set(str(Path(folder) / "out"))
            w.start()
            self.spin(60, lambda: w.result is not None or not w.worker.is_alive())
            self.spin(0.5, lambda: w.result is not None)
            self.assertIsNotNone(w.result, w.state.get())
            self.assertEqual([s["accepted"] for s in w.result["stages"]], [False, True])
            self.assertIn("일부만 채택", w.banner.cget("text"))
            self.assertEqual(len(w.res_tree.get_children()), 4)
            self.assertIn("몸 · r0/str_1", w.which_box.cget("values"))
            w.drop_part()
            self.assertEqual((w.part_name.get(), "stages" in w.spec()), ("나누지 않고 한 번에", False))
            w.close()

    def test_an_invalid_method_value_is_said_and_not_run(self):
        from physforge.gui.identify_dialog import IdentifyDialog
        s = self.app.add_template("pendulum", "motion")
        w = IdentifyDialog(self.app, s)
        self.spin(10, lambda: bool(w.known))
        w.method["step"].set("작게")
        with mock.patch("physforge.gui.identify_dialog.messagebox.showerror") as said:
            self.assertIsNone(w.save_spec("/nonexistent/x.json"))
        self.assertIn("숫자가 아닙니다", said.call_args[0][1])
        w.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
