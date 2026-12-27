"""Regression tests for the findings of the independent (Codex) review of commit 07249e9."""
import copy
import os
import sys
import unittest

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.physics.cfd import fvm, post  # noqa: E402
from physforge.physics.cfd.grid import Grid  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402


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


WALLS2 = {s: {"type": "wall"} for s in ("xmin", "xmax", "ymin", "ymax")}


class ReviewFixes(unittest.TestCase):
    def test_1_transpose_stress_for_variable_viscosity(self):
        """u=y, v=x, mu_eff = 1 + x: interior y-momentum gains 2.0 per volume (full symmetric stress)."""
        s = FlowSolver(box([1, 1], [6, 6], WALLS2))
        g = s.grid
        s.U[0][:] = g.bshape(g.xc[1], 1) * np.ones(s.U[0].shape)      # u = y on x-faces
        s.U[1][:] = g.bshape(g.xc[0], 0) * np.ones(s.U[1].shape)      # v = x on y-faces
        X = g.cell_centres()[0]

        def row_residual(mu_cell):
            s._stress_T = s._transpose_stress(mu_cell) if mu_cell is not None else None
            sysm = s.momentum_system(1, mu_cell)
            A = sysm.matrix()
            phi = s.U[1]
            return (sysm.b.ravel() - A @ phi.ravel()).reshape(phi.shape) / s.comps[1].vol

        diff = row_residual(1.0 + X) - row_residual(None)
        inner = diff[2:-2, 2:-2]
        np.testing.assert_allclose(inner, 2.0, atol=1e-9)

    def test_2_sst_obstacle_conductance_uses_half_cell(self):
        bcs = dict(WALLS2, ymax={"type": "moving_wall", "velocity": [1.0, 0.0]})
        s = FlowSolver(box([1, 1], [4, 4], bcs, turbulence="k-omega-sst",
                           obstacles=[{"min": [0.5, 0.0], "max": [1.0, 1.0]}]))
        axes = s.turb._scalar_axes(np.full(s.grid.n, 1.0), "k")
        D = np.broadcast_to(axes[0].D, (3, 4))
        # interface between cell 1 (fluid) and cell 2 (solid): mu*A/(dx/2) = 1*0.25/0.125 = 2
        # (added by obstacle_wall_terms; the solid cell itself is not linked)
        aP, _b = s.turb.obstacle_wall_terms("k")
        np.testing.assert_allclose(aP[1, :], 2.0)
        np.testing.assert_allclose(D[1, :], 0.0)
        np.testing.assert_allclose(D[0, :], 1.0)   # fluid-fluid: Gamma*A/dx = 0.25/0.25
        # wall omega held in the solid uses the fluid half-cell distance
        w = s.turb.solid_w[2, 0]
        self.assertAlmostEqual(w, 60.0 * 1.0 / (1.0 * 0.075 * 0.125 ** 2), places=6)

    def test_3_obstacle_shear_uses_molecular_viscosity(self):
        bcs = dict(WALLS2, ymax={"type": "moving_wall", "velocity": [1.0, 0.0]})
        s = FlowSolver(box([1, 1], [4, 4], bcs, obstacles=[{"min": [0.5, 0.0], "max": [1.0, 1.0]}],
                           max_iterations=3))
        res = s.run()
        res.U[1][:] = np.where(s.comps[1].fixed, 0.0, 1.0)
        f0 = post.obstacle_forces(res)["force_viscous"]
        res.mu_t = np.zeros(res.grid.n)
        res.mu_t[1, :] = 9.0
        f1 = post.obstacle_forces(res)["force_viscous"]
        np.testing.assert_allclose(f0, f1)

    def test_4_each_closed_region_gets_a_pressure_reference(self):
        slab = [{"min": [0.4, 0.0], "max": [0.6, 1.0]}]
        bcs = dict(WALLS2, ymax={"type": "moving_wall", "velocity": [1.0, 0.0]})
        s = FlowSolver(box([1, 1], [6, 4], bcs, obstacles=slab))
        self.assertEqual(len(s.closed_regions), 2)
        res = s.run()
        self.assertTrue(np.isfinite(res.p).all())
        for mask, ref in s.closed_regions:
            self.assertEqual(res.p[ref], 0.0)
        bcs2 = dict(bcs, xmax={"type": "pressure_outlet", "pressure": 0.0})
        s2 = FlowSolver(box([1, 1], [6, 4], bcs2, obstacles=slab))
        self.assertEqual(len(s2.closed_regions), 1)
        self.assertTrue(s2.closed_regions[0][0][0, 0])  # the left compartment

    def test_5_single_cell_axis_boundary_signs(self):
        phi = np.zeros(1)
        ax = fvm.AxisFaces(pos=np.array([0.5]), face_pos=np.array([]), F=np.zeros(0), D=np.zeros(0),
                           low=fvm.BoundaryFace("value", F=1.0, D=0.0, val=1.0),
                           high=fvm.BoundaryFace("value", F=1.0, D=0.0, val=0.0))
        sysm = fvm.assemble(phi, [ax], "upwind", 1.0)
        self.assertAlmostEqual(float(sysm.b[0] / sysm.aP[0]), 1.0)

    def test_6_edge_viscosity_interpolation_is_exact_for_affine_fields(self):
        g = Grid([1, 1], [4, 4], [{"type": "one_sided", "ratio": 8}] * 2)
        X, Y = g.cell_centres()
        mu = 1 + X + 2 * Y
        edges = fvm.to_faces(fvm.to_faces(mu, 0, g.xc[0], g.xf[0]), 1, g.xc[1], g.xf[1])
        XF, YF = np.meshgrid(g.xf[0], g.xf[1], indexing="ij")
        np.testing.assert_allclose(edges[1:-1, 1:-1], (1 + XF + 2 * YF)[1:-1, 1:-1], rtol=1e-12)

    def test_7_exact_initial_field_converges(self):
        bcs = {"xmin": {"type": "velocity_inlet", "speed": 1.0}, "xmax": {"type": "pressure_outlet"},
               "ymin": {"type": "symmetry"}, "ymax": {"type": "symmetry"},
               "zmin": {"type": "symmetry"}, "zmax": {"type": "symmetry"}}
        case = box([1, 1, 1], [4, 5, 3], bcs, grading=[{"type": "one_sided", "ratio": 3}] * 3)
        case["initial"] = {"velocity": [1.0, 0.0, 0.0]}
        res = FlowSolver(case).run()
        self.assertTrue(res.converged, res.history[-1])

    def test_8_pressure_drop_uses_boundary_pressures(self):
        bcs = {"xmin": {"type": "velocity_inlet", "speed": 1.0}, "xmax": {"type": "pressure_outlet", "pressure": 0.0},
               "ymin": {"type": "symmetry"}, "ymax": {"type": "symmetry"}}
        s = FlowSolver(box([1, 1], [4, 1], bcs, max_iterations=1))
        res = s.run()
        res = copy.copy(res)
        res.p = (1.0 - s.grid.xc[0]).reshape(4, 1)
        self.assertAlmostEqual(post.side_average_pressure(res, "xmax"), 0.0)
        self.assertAlmostEqual(post.side_average_pressure(res, "xmin"), 1.0)


if __name__ == "__main__":
    unittest.main()
