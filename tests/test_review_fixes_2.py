"""Regression tests for the findings of the independent (Codex) review of commit dd0aa45.

Common rule behind A, B, C and E: an obstacle surface must act exactly like a box wall. The value
stored inside a solid cell is only for display and must never reach a fluid equation.
"""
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

from physforge.core.batch import expand_batch, run_batch  # noqa: E402
from physforge.core.case import save_case  # noqa: E402
from physforge.core.registry import get_module  # noqa: E402
from physforge.physics.cfd import fvm, post  # noqa: E402
from physforge.physics.cfd.export import export_result  # noqa: E402
from physforge.physics.cfd.module import template_cases  # noqa: E402
from physforge.physics.cfd.result_io import load_result  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402
from physforge.physics.cfd.turbulence import BETA1, wall_distance  # noqa: E402

WALLS2 = {s: {"type": "wall"} for s in ("xmin", "xmax", "ymin", "ymax")}


def box(size, cells, bcs, mu=1.0, rho=1.0, turbulence="laminar", obstacles=None, grading=None, **solver):
    dim = len(size)
    case = {
        "geometry": {"size": list(size), "obstacles": obstacles or []},
        "mesh": {"cells": list(cells), "grading": grading or [{"type": "uniform"}] * dim},
        "material": {"density": rho, "viscosity": mu},
        "model": {"turbulence": turbulence},
        "boundaries": bcs,
        "solver": {"algorithm": "SIMPLEC", "max_iterations": 100, "tolerance": 1e-6},
    }
    case["solver"].update(solver)
    return case


class ObstacleSurfaceIsAWall(unittest.TestCase):
    def test_a_momentum_uses_molecular_viscosity_at_obstacle(self):
        s = FlowSolver(box([3, 1], [6, 4], WALLS2, obstacles=[{"min": [0, 0.5], "max": [3, 1]}]))
        mu_cell = np.where(s.solid, 1.0, 10.0)  # mu = 1, mu_t = 9 in the fluid
        sysm = s.momentum_system(0, mu_cell)
        # u on interior x-faces, fluid row j=1 below solid row j=2: mu*A/(dy/2) = 1*0.5/0.125
        wall = sysm.aP[2:5, 1] - sysm.anb[(0, 1)][2:5, 1] - sysm.anb[(0, -1)][2:5, 1] - sysm.anb[(1, -1)][2:5, 1]
        np.testing.assert_allclose(wall, 4.0)

    def test_a_momentum_loss_equals_reported_obstacle_force(self):
        """Friction taken out of the x-momentum equation == reported force_viscous, block corners included."""
        s = FlowSolver(box([4, 3], [8, 6], WALLS2, obstacles=[{"min": [1.5, 0], "max": [2.5, 1.0]}],
                           max_iterations=1))
        res = s.run()
        c = s.comps[0]
        s.U[0][:] = np.where(c.fixed, 0.0, np.random.default_rng(1).uniform(0.5, 1.5, c.shape))
        s.U[1][:] = 0.0
        link = s.momentum_system(0, np.where(s.solid, 1.0, 10.0)).anb[(1, -1)]  # mu = 1, mu_t = 9
        j = 2  # first fluid row above the block (solid rows 0 and 1, columns 3 and 4)
        friction = 0.0
        for i in range(1, 8):
            on_block = int(s.solid[i - 1, j - 1]) + int(s.solid[i, j - 1])
            if on_block:  # the half faces beside the block still see ordinary fluid (mu_eff, full distance)
                beside = (2 - on_block) * 0.25 * 10.0 / 0.5
                friction += (link[i, j] - beside) * s.U[0][i, j]
        res.U = [u.copy() for u in s.U]
        self.assertAlmostEqual(friction, post.obstacle_forces(res)["force_viscous"][0], places=10)

    def test_b_each_obstacle_face_has_its_own_wall_omega(self):
        s = FlowSolver(box([2, 1], [4, 4], WALLS2, turbulence="k-omega-sst",
                           obstacles=[{"min": [0.5, 0.25], "max": [1.0, 0.5]}]))
        self.assertEqual(np.argwhere(s.solid).tolist(), [[1, 1]])
        aP, b = s.turb.obstacle_wall_terms("omega")
        wx, wy = 60.0 / (BETA1 * 0.25 ** 2), 60.0 / (BETA1 * 0.125 ** 2)
        self.assertAlmostEqual(wx, 12800.0)
        self.assertAlmostEqual(wy, 51200.0)
        np.testing.assert_allclose(b[0, 1] / aP[0, 1], wx)
        np.testing.assert_allclose(b[2, 1] / aP[2, 1], wx)
        np.testing.assert_allclose(b[1, 0] / aP[1, 0], wy)
        np.testing.assert_allclose(b[1, 2] / aP[1, 2], wy)
        np.testing.assert_allclose(aP[0, 1], 1.0 * 0.25 / 0.25)   # molecular viscosity * A / half cell
        np.testing.assert_allclose(aP[1, 0], 1.0 * 0.5 / 0.125)

    def test_b_solid_cell_values_never_enter_the_equations(self):
        bcs = dict(WALLS2, ymax={"type": "moving_wall", "velocity": [1.0, 0.0]})
        ob = [{"min": [0.4, 0.0], "max": [0.6, 0.4]}]
        out = []
        for junk in (None, 1e12):
            s = FlowSolver(box([1, 1], [10, 10], bcs, mu=1e-3, turbulence="k-omega-sst", obstacles=ob,
                               turbulence_scheme="second_order_upwind", linear_solver="direct"))
            for _ in range(3):
                s.iterate()
                if junk is not None:
                    s.turb.omega[s.solid] = junk
                    s.turb.k[s.solid] = junk
            f = ~s.solid
            out.append((s.turb.k[f].copy(), s.turb.omega[f].copy(), s.U[0].copy()))
        for a, b in zip(*out):
            np.testing.assert_allclose(a, b, rtol=1e-9, atol=1e-14)

    def test_c_velocity_gradient_sees_the_surface_not_the_solid_centre(self):
        s = FlowSolver(box([1, 1], [8, 8], WALLS2, obstacles=[{"min": [0, 0.5], "max": [1, 1]}]))
        g = s.grid
        U = [np.where(s.comps[0].solid_fixed, 0.0, g.bshape(0.5 - g.xc[1], 1) * np.ones(s.U[0].shape)),
             np.zeros(s.U[1].shape)]
        grads = post.velocity_gradients(g, U, s.bcs, s.solid)
        np.testing.assert_allclose(grads[0][1][2:-2, 3], -1.0)
        np.testing.assert_allclose(grads[0][1][2:-2, 2], -1.0)

    def test_e_wall_distance_is_exact(self):
        s = FlowSolver(box([1, 1], [4, 4], {k: {"type": "symmetry"} for k in WALLS2},
                           obstacles=[{"min": [0.25, 0.25], "max": [0.5, 0.5]}]))
        y = wall_distance(s.grid, s.bcs, s.solid)
        self.assertAlmostEqual(y[2, 2], np.hypot(0.125, 0.125))
        self.assertAlmostEqual(y[3, 3], np.hypot(0.375, 0.375))
        self.assertAlmostEqual(y[3, 1], 0.375)

    def _channel(self, slab, dim=2):
        """Half channel whose lower wall is a box wall (slab=False) or an obstacle (slab=True)."""
        ny, h = 16, 0.5
        dy = h / ny
        extra = 4 if slab else 0
        size = [2.0, h + extra * dy]
        cells = [12, ny + extra]
        obstacles = [{"min": [0.0, 0.0], "max": [2.0, extra * dy - 0.25 * dy]}] if slab else []
        bcs = {"xmin": {"type": "velocity_inlet", "speed": 1.0, "profile": "uniform"},
               "xmax": {"type": "pressure_outlet", "pressure": 0.0},
               "ymin": {"type": "wall"}, "ymax": {"type": "symmetry"}}
        if dim == 3:
            size.append(0.3)
            cells.append(2)
            for ob in obstacles:
                ob["min"].append(0.0)
                ob["max"].append(0.3)
            bcs.update(zmin={"type": "symmetry"}, zmax={"type": "symmetry"})
        return size, cells, bcs, obstacles, extra

    def _compare(self, turbulence, mu, dim=2):
        fields = []
        for slab in (False, True):
            size, cells, bcs, obstacles, extra = self._channel(slab, dim)
            s = FlowSolver(box(size, cells, bcs, mu=mu, turbulence=turbulence, obstacles=obstacles,
                               scheme="second_order_upwind", max_iterations=900, tolerance=1e-9))
            res = s.run()
            self.assertTrue(res.converged, res.history[-1])
            cut = (slice(None), slice(extra, None))
            f = {"u": res.U[0][cut], "p": res.p[cut], "vorticity": post.vorticity(res)[cut]}
            if res.k is not None:
                f.update(k=res.k[cut], omega=res.omega[cut], mu_t=res.mu_t[cut])
                self.assertGreater(res.mu_t.max(), 5 * mu)  # the turbulence model really acts here
            f["wall"] = np.array(post.obstacle_forces(res)["force_viscous"][0] if slab else
                                 post.wall_data(res)["ymin"]["force_viscous"][0])
            fields.append(f)
        for key in fields[0]:
            a, b = fields[0][key], fields[1][key]
            np.testing.assert_allclose(a, b, rtol=0, atol=2e-6 * np.abs(a).max(), err_msg=key)

    def test_obstacle_wall_equals_box_wall_laminar(self):
        self._compare("laminar", 1e-2)

    def test_obstacle_wall_equals_box_wall_sst(self):
        self._compare("k-omega-sst", 1e-4)

    def test_obstacle_wall_equals_box_wall_sst_3d(self):
        self._compare("k-omega-sst", 1e-4, dim=3)


class EarlierFixesStayFixed(unittest.TestCase):
    """The review showed that some earlier regression tests would miss the bug coming back."""

    def test_2_obstacle_diffusion_of_k_ignores_eddy_viscosity(self):
        s = FlowSolver(box([1, 1], [4, 4], WALLS2, turbulence="k-omega-sst",
                           obstacles=[{"min": [0.5, 0.0], "max": [1.0, 1.0]}]))
        s.turb.mu_t = np.where(s.solid, 0.0, 99.0)
        aP, b = s.turb.obstacle_wall_terms("k")
        np.testing.assert_allclose(aP[1, :], 1.0 * 0.25 / 0.125)
        np.testing.assert_allclose(b, 0.0)

    def test_6_momentum_uses_distance_weighted_edge_viscosity(self):
        grading = [{"type": "one_sided", "ratio": 8}] * 2
        s = FlowSolver(box([1, 1], [4, 4], WALLS2, grading=grading))
        g = s.grid
        X, Y = g.cell_centres()
        sysm = s.momentum_system(0, 1 + 2 * X + 3 * Y)
        i, j = 2, 1  # u-face i, edge between rows j and j+1
        mu = 1 + 2 * g.xf[0][i] + 3 * g.xf[1][j + 1]
        expect = mu * (g.xc[0][i] - g.xc[0][i - 1]) / (g.xc[1][j + 1] - g.xc[1][j])
        self.assertAlmostEqual(sysm.anb[(1, 1)][i, j], expect, places=12)

    def test_7_continuity_scale_has_an_absolute_floor(self):
        s = FlowSolver(box([1, 1], [4, 4], dict(WALLS2, ymax={"type": "moving_wall", "velocity": [1.0, 0.0]})))
        self.assertGreater(s._mass_floor, 0.0)
        self.assertAlmostEqual(s._scaled("continuity", 1e-3 * s._mass_floor, 1.0), 1e-3)

    def test_single_cell_axes_give_the_right_matrix(self):
        for n in ((3, 1, 2), (1, 3, 2), (3, 2, 1), (1, 1)):
            rng = np.random.default_rng(3)
            sysm = fvm.LinearSystem(n)
            sysm.aP = rng.uniform(5, 6, n)
            for a in range(len(n)):
                for sgn in (1, -1):
                    c = rng.uniform(0.1, 1, n)
                    idx = [slice(None)] * len(n)
                    idx[a] = -1 if sgn > 0 else 0
                    c[tuple(idx)] = 0.0
                    sysm.anb[(a, sgn)] = c
            phi = rng.uniform(-1, 1, n)
            direct = sysm.aP * phi
            for (a, sgn), c in sysm.anb.items():
                nb = np.zeros(n)
                src, dst = [slice(None)] * len(n), [slice(None)] * len(n)
                src[a], dst[a] = (slice(1, None), slice(0, -1)) if sgn > 0 else (slice(0, -1), slice(1, None))
                nb[tuple(dst)] = phi[tuple(src)]
                direct -= c * nb
            np.testing.assert_allclose((sysm.matrix() @ phi.ravel()).reshape(n), direct, atol=1e-13)


class BatchAndFiles(unittest.TestCase):
    def _tiny(self, name, mu=1.0):
        c = copy.deepcopy(template_cases()["cavity"][1])
        c["mesh"]["cells"] = [4, 4]
        c["solver"]["max_iterations"] = 2
        c["material"]["viscosity"] = mu
        c["name"] = name
        return c

    def test_d_batch_names_that_share_a_file_name_are_kept_apart(self):
        base = self._tiny("base")
        names = ["A B", "A_B", "a b", "A_B_2", "A/B"]
        spec = {"base_case": base, "cases": [{"name": n, "set": {"material.viscosity": 1.0 + i}}
                                              for i, n in enumerate(names)]}
        with tempfile.TemporaryDirectory() as tmp:
            for jobs, sub in ((1, "one"), (2, "two")):
                recs = run_batch(expand_batch(spec), Path(tmp) / sub, jobs=jobs)
                self.assertEqual(len(recs), len(names))
                mus = []
                for r in recs:
                    f = [p for p in r["files"] if p.endswith(".result.json")]
                    self.assertEqual(len(f), 1, r)
                    mus.append(json.loads(Path(f[0]).read_text(encoding="utf-8"))["physics"]["dynamic_viscosity"])
                self.assertEqual(mus, [1.0, 2.0, 3.0, 4.0, 5.0])
            # callers that build the list themselves (the GUI) are protected too
            recs = run_batch([("A B", self._tiny("A B", 1.0)), ("A_B", self._tiny("A_B", 2.0))], Path(tmp) / "gui")
            self.assertEqual(len({p for r in recs for p in r["files"]}), sum(len(r["files"]) for r in recs))

    def test_f_only_finite_positive_tolerance_is_accepted(self):
        mod = get_module("cfd")
        for bad in (float("inf"), float("nan"), 0.0, -1.0):
            c = self._tiny("t")
            c["solver"]["tolerance"] = bad
            self.assertTrue([i for i in mod.validate(c) if i.level == "error"], bad)
            with self.assertRaises(ValueError):
                FlowSolver(c)
        c = self._tiny("t")
        c["solver"]["max_iterations"] = float("inf")
        self.assertTrue([i for i in mod.validate(c) if i.level == "error"])

    def test_g_result_without_faces_keeps_its_cell_values(self):
        s = FlowSolver(box([1, 1], [4, 4], WALLS2, max_iterations=1))
        res = s.run()
        res.U[0][:] = s.grid.bshape(s.grid.xf[0] ** 2, 0)
        case = dict(s.case, name="nofaces")
        with tempfile.TemporaryDirectory() as tmp:
            export_result(case, res, tmp, include_faces=False)
            first = json.loads((Path(tmp) / "nofaces.result.json").read_text(encoding="utf-8"))
            back = load_result(Path(tmp) / "nofaces.result.json")
            np.testing.assert_allclose(post.cell_velocity(back)[0], post.cell_velocity(res)[0], rtol=1e-8)
            export_result(case, back, Path(tmp) / "again")
            second = json.loads((Path(tmp) / "again" / "nofaces.result.json").read_text(encoding="utf-8"))
        for key in ("u", "v", "speed", "vorticity"):
            np.testing.assert_allclose(first["fields"][key], second["fields"][key], rtol=1e-6, atol=1e-8, err_msg=key)
        self.assertEqual(first["derived"]["mass_flow"], second["derived"]["mass_flow"])
        self.assertNotIn("face_velocity", second)  # approximate faces must not be exported as exact

    def test_h_json_files_use_lf(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertNotIn(b"\r", save_case(self._tiny("lf"), Path(tmp) / "lf.json").read_bytes())
            run_batch([("lf", self._tiny("lf"))], tmp)
            for p in Path(tmp).iterdir():
                self.assertNotIn(b"\r", p.read_bytes(), p.name)


if __name__ == "__main__":
    unittest.main()
