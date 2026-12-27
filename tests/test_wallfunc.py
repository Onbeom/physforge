"""Automatic wall treatment for k-omega SST: fine and coarse meshes in a turbulent half channel."""
import os
import sys
import unittest

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.physics.cfd import post  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402
from physforge.physics.cfd.wallfunc import friction_velocity  # noqa: E402

NU = 2.0 / 13750.0
DEAN = 0.073 * (2.0 / NU) ** -0.25


def channel(ny, grading, treatment, nx=40, L=120.0):
    case = {
        "geometry": {"size": [L, 1.0]},
        "mesh": {"cells": [nx, ny], "grading": [{"type": "uniform"}, grading]},
        "material": {"density": 1.0, "viscosity": NU},
        "model": {"turbulence": "k-omega-sst", "wall_treatment": treatment},
        "boundaries": {"xmin": {"type": "velocity_inlet", "speed": 1.0, "profile": "power_1_7"},
                       "xmax": {"type": "pressure_outlet", "pressure": 0.0},
                       "ymin": {"type": "wall"}, "ymax": {"type": "symmetry"}},
        "solver": {"algorithm": "SIMPLEC", "max_iterations": 3000, "tolerance": 1e-6},
        "initial": {"velocity": [1.0, 0.0]},
    }
    res = FlowSolver(case).run()
    wd = post.wall_data(res)["ymin"]
    i = int(0.85 * nx)
    return res, float(np.asarray(wd["shear"][0])[i, 0]) / 0.5, float(wd["yplus"][i, 0])


class WallFunctions(unittest.TestCase):
    def test_blend_limits(self):
        nu, y = 1e-5, 1e-3
        # viscous sublayer: u_tau^2 = nu U / y
        U = 1e-4
        self.assertAlmostEqual(float(friction_velocity(np.array([U]), np.array([y]), nu)[0]),
                               np.sqrt(nu * U / y), delta=1e-3 * np.sqrt(nu * U / y))
        # log layer: U+ = ln(y+)/0.41 + 5.2 at y+ = 200
        ut = 0.05
        yy = 200 * nu / ut
        U = ut * (np.log(200) / 0.41 + 5.2)
        self.assertAlmostEqual(float(friction_velocity(np.array([U]), np.array([yy]), nu)[0]), ut, delta=0.01 * ut)

    def test_fine_mesh_matches_resolved(self):
        fine = {"type": "wall_refined", "first_cell": 4e-3, "side": "min"}
        _, cf_r, _ = channel(48, fine, "resolved")
        res, cf_a, yp = channel(48, fine, "automatic")
        print(f"\n[wall functions, fine mesh] y+={yp:.2f} Cf resolved={cf_r:.5f} automatic={cf_a:.5f}")
        self.assertTrue(res.converged)
        self.assertLess(yp, 2.0)
        self.assertAlmostEqual(cf_a / cf_r, 1.0, delta=0.03)

    def test_coarse_mesh_log_layer(self):
        for ny in (6, 10):
            res, cf, yp = channel(ny, {"type": "uniform"}, "automatic")
            print(f"\n[wall functions, ny={ny}] y+={yp:.1f} Cf/Dean={cf / DEAN:.3f}")
            self.assertTrue(res.converged)
            self.assertGreater(yp, 15.0)
            self.assertAlmostEqual(cf / DEAN, 1.0, delta=0.12)


if __name__ == "__main__":
    unittest.main()
