"""Regression tests for the findings of the independent (Codex) review of commit 635e67b."""
import copy
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from physforge.core.batch import run_batch  # noqa: E402
from physforge.core.registry import get_module  # noqa: E402
from physforge.physics.cfd import post  # noqa: E402
from physforge.physics.cfd.export import export_result  # noqa: E402
from physforge.physics.cfd.grid import Grid  # noqa: E402
from physforge.physics.cfd.module import template_cases  # noqa: E402
from physforge.physics.cfd.result_io import load_result  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

INF, NAN = float("inf"), float("nan")


def channel(cells, profile="uniform", obstacles=None, size=(2.0, 1.0), **solver):
    case = copy.deepcopy(template_cases()["channel"][1])
    dim = len(size)
    case.update(name="ch", material={"density": 1.0, "viscosity": 1.0})
    case["geometry"].update(size=list(size), origin=[0.0] * dim, dimension=dim, obstacles=obstacles or [])
    case["mesh"] = {"cells": list(cells), "grading": [{"type": "uniform"}] * dim}
    case["model"] = {"turbulence": "laminar", "gravity": [0.0] * dim}
    case["initial"] = {"velocity": [0.0] * dim, "pressure": 0.0}
    case["boundaries"] = {"xmin": {"type": "velocity_inlet", "speed": 1.0, "profile": profile},
                          "xmax": {"type": "pressure_outlet", "pressure": 0.0},
                          "ymin": {"type": "wall"}, "ymax": {"type": "wall"}}
    if dim == 3:
        case["boundaries"].update(zmin={"type": "wall"}, zmax={"type": "wall"})
    case["solver"] = {"algorithm": "SIMPLEC", "scheme": "upwind", "max_iterations": 600, "tolerance": 1e-8, **solver}
    return case


def errors(case):
    return [i.message for i in get_module("cfd").validate(case) if i.level == "error"]


class PartlyBlockedInlet(unittest.TestCase):
    def test_flow_rate_is_speed_times_open_area(self):
        slab = [{"min": [0.0, 0.0], "max": [0.5, 0.75]}]
        for profile in ("uniform", "parabolic", "power_1_7"):
            case = channel([16, 8], profile, slab)
            self.assertEqual(errors(case), [])
            res = FlowSolver(case).run()
            self.assertTrue(res.converged)
            flow = post.mass_flow(res)
            self.assertAlmostEqual(flow["xmin"], -0.25, places=12, msg=profile)
            self.assertAlmostEqual(flow["xmax"], 0.25, places=6, msg=profile)

    def test_flow_rate_3d_graded(self):
        ob = [{"min": [0.0, 0.0, 0.0], "max": [0.5, 0.5, 0.4]}]
        case = channel([4, 8, 6], "parabolic", ob, size=(2.0, 1.0, 1.0))
        case["mesh"]["grading"] = [{"type": "uniform"}, {"type": "two_sided", "ratio": 4}, {"type": "one_sided", "ratio": 3}]
        s = FlowSolver(case)
        g = s.grid
        area = np.outer(g.dx[1], g.dx[2])
        opened = ~s.solid[0]
        self.assertTrue(0 < opened.sum() < opened.size)
        self.assertAlmostEqual(float((s.U[0][0] * area).sum()), float(area[opened].sum()), places=12)

    def test_blocked_paths_are_errors(self):
        full = channel([16, 8], obstacles=[{"min": [0.0, 0.0], "max": [0.5, 1.0]}])
        self.assertTrue(any("완전히 막혀" in m for m in errors(full)))
        with self.assertRaises(ValueError):
            FlowSolver(full)
        dam = channel([16, 8], obstacles=[{"min": [1.0, 0.0], "max": [1.25, 1.0]}])
        self.assertTrue(any("출구까지" in m for m in errors(dam)))


class GridAndNames(unittest.TestCase):
    def test_wall_refined_both_sides_for_odd_and_even_cells(self):
        for n in (3, 4, 5, 6, 7, 21, 40):
            g = Grid([1.0, 1.0], [2, n], [{"type": "uniform"}, {"type": "wall_refined", "first_cell": 0.02, "side": "both"}])
            self.assertAlmostEqual(g.dx[1][0], 0.02, places=9, msg=n)
            np.testing.assert_allclose(g.dx[1], g.dx[1][::-1], atol=1e-12)
            self.assertAlmostEqual(g.dx[1].sum(), 1.0)
        for n in (5, 6, 9):
            g = Grid([1.0, 1.0], [2, n], [{"type": "uniform"}, {"type": "two_sided", "ratio": 5}])
            self.assertAlmostEqual(g.dx[1][n // 2] / g.dx[1][0], 5.0)
            self.assertAlmostEqual(g.dx[1][n // 2] / g.dx[1][-1], 5.0)

    def test_unreachable_first_cell_gives_a_warning(self):
        case = channel([16, 2])
        case["mesh"]["grading"][1] = {"type": "wall_refined", "first_cell": 0.02, "side": "both"}
        self.assertTrue(any(i.level == "warning" and "첫 셀 높이" in i.message for i in get_module("cfd").validate(case)))

    def test_blank_batch_name_uses_the_same_name_as_the_exporter(self):
        cases = []
        for name, inner, mu in (("", "A_B", 1.0), ("A_B", "A_B", 2.0), ("", "", 3.0), ("case", "x", 4.0), (None, "a b", 5.0)):
            c = copy.deepcopy(template_cases()["cavity"][1])
            c["mesh"]["cells"] = [4, 4]
            c["solver"]["max_iterations"] = 1
            c["material"]["viscosity"] = mu
            c["name"] = inner
            cases.append((name, c))
        with tempfile.TemporaryDirectory() as tmp:
            recs = run_batch(cases, tmp)
            got = [json.loads(Path(next(f for f in r["files"] if f.endswith(".result.json"))).read_text(encoding="utf-8"))
                   ["physics"]["dynamic_viscosity"] for r in recs]
        self.assertEqual(got, [1.0, 2.0, 3.0, 4.0, 5.0])

    def test_stored_mass_flow_survives_a_result_without_faces(self):
        case = channel([6, 4], "parabolic", max_iterations=5)
        res = FlowSolver(case).run()
        with tempfile.TemporaryDirectory() as tmp:
            export_result(case, res, tmp, include_faces=False)
            back = load_result(Path(tmp) / "ch.result.json")
        self.assertTrue(res.U[0].std() > 0)
        self.assertEqual(set(post.mass_flow(back)), {"xmin", "xmax"})
        for side, v in post.mass_flow(res).items():
            self.assertAlmostEqual(post.mass_flow(back)[side], v, places=8)


class BadInputIsRejected(unittest.TestCase):
    CASES = [
        ("boundaries.xmax.pressure", NAN), ("boundaries.xmin.speed", INF), ("boundaries.xmin.profile", "round"),
        ("boundaries.xmin.turbulence_intensity", NAN), ("boundaries.ymin", {"type": "moving_wall", "velocity": [NAN, 0]}),
        ("model.gravity", [NAN, 0]), ("geometry.origin", [INF, 0]), ("geometry.size", [NAN, 1]),
        ("geometry.obstacles", [{"min": [NAN, 0], "max": [1, 1]}]),
        ("mesh.grading", [{"type": "one_sided", "ratio": 0}, {"type": "uniform"}]),
        ("mesh.grading", [{"type": "one_sided", "ratio": -1}, {"type": "uniform"}]),
        ("mesh.grading", [{"type": "stretchy"}, {"type": "uniform"}]),
        ("mesh.grading", [{"type": "wall_refined", "first_cell": -1}, {"type": "uniform"}]),
        ("mesh.cells", [INF, 8]), ("mesh.cells", [3.9, 8]), ("material.density", INF),
        ("solver.turbulence_scheme", "nonsense"), ("solver.max_iterations", 2.5), ("solver.max_iterations", INF),
        ("initial.omega", 0), ("initial.k", -1), ("initial.velocity", [NAN, 0]), ("initial.pressure", INF),
    ]

    def test_validation_reports_an_error(self):
        self.assertEqual(errors(channel([8, 8])), [])
        for path, bad in self.CASES:
            with self.subTest(path=path, bad=bad):
                case = channel([8, 8])
                *parents, last = path.split(".")
                node = case
                for p in parents:
                    node = node[p]
                node[last] = bad
                self.assertTrue(errors(case))

    def test_huge_grid_is_checked_without_building_it(self):
        self.assertEqual(errors(channel([10**9, 10**9])), [])

    def test_every_template_is_still_valid(self):
        for key, (_label, case) in template_cases().items():
            self.assertEqual(errors(case), [], key)

    def test_solver_refuses_what_validation_refuses(self):
        for path, bad in (("boundaries.xmax.pressure", NAN), ("model.gravity", [NAN, 0]), ("geometry.origin", [INF, 0]),
                          ("mesh.cells", [3.9, 8]), ("mesh.grading", [{"type": "one_sided", "ratio": -1}, {}])):
            case = channel([8, 8])
            a, b = path.split(".")[0], path.split(".")[1:]
            node = case[a]
            for p in b[:-1]:
                node = node[p]
            node[b[-1]] = bad
            with self.subTest(path=path), self.assertRaises(ValueError):
                FlowSolver(case)


if __name__ == "__main__":
    unittest.main()
