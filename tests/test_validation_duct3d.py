"""Validation: fully developed laminar flow in a 3D square duct.

Exact result for a square duct (Shah & London 1978): Darcy friction factor
times Reynolds number f*Re = 56.91, with f = -(dp/dx) D / (0.5 rho U^2) and
Re = rho U D / mu (D = side = hydraulic diameter).

Case: D = 1, Lx = 6, rho = 1, mu = 0.1 (Re = 10), U = 1, parabolic inlet,
mesh 24 x 12 x 12, walls on the four y/z sides. dp/dx from the mean pressure
of each cross-section over 3 < x < 5.5.
"""
import os
import sys
import time
import unittest

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import numpy as np  # noqa: E402

from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

D = 1.0
LX = 6.0
UB = 1.0
RHO = 1.0
MU = 0.1
FRE_EXACT = 56.91
FRE_TOL = 0.03  # measured 55.83 (about 2 % low on 12 x 12 cross-section cells)


def duct_case():
    return {
        "geometry": {"size": [LX, D, D]},
        "mesh": {"cells": [24, 12, 12]},
        "material": {"density": RHO, "viscosity": MU},
        "boundaries": {
            "xmin": {"type": "velocity_inlet", "speed": UB, "profile": "parabolic"},
            "xmax": {"type": "pressure_outlet", "pressure": 0.0},
            "ymin": {"type": "wall"}, "ymax": {"type": "wall"},
            "zmin": {"type": "wall"}, "zmax": {"type": "wall"},
        },
        "solver": {"algorithm": "SIMPLEC", "max_iterations": 2000, "tolerance": 1e-6},
    }


class SquareDuct3D(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        t0 = time.perf_counter()
        cls.res = FlowSolver(duct_case()).run()
        cls.elapsed = time.perf_counter() - t0

    def test_friction_factor(self):
        r = self.res
        self.assertFalse(r.diverged)
        g = r.grid
        pm = r.p.mean(axis=(1, 2))  # uniform cross-section cells -> area-weighted mean
        x = g.xc[0]
        m = (x > 3.0) & (x < 5.5)
        dpdx = float(np.polyfit(x[m], pm[m], 1)[0])
        # f*Re = -dp/dx * 2 D^2 / (mu U); with the nominal inlet speed and with the
        # bulk velocity actually delivered by the discrete inlet profile.
        fre = -dpdx * D / (0.5 * RHO * UB ** 2) * RHO * UB * D / MU
        area = g.dx[1][:, None] * g.dx[2][None, :]
        ub_actual = float((r.U[0][0] * area).sum()) / (D * D)
        fre_bulk = -dpdx * 2.0 * D * D / (MU * ub_actual)
        print(f"\n[duct3d 24x12x12] iterations={r.iterations} converged={r.converged} "
              f"time={self.elapsed:.1f}s  fRe={fre:.3f} with nominal U (ratio {fre / FRE_EXACT:.4f}); "
              f"fRe={fre_bulk:.3f} with delivered bulk U={ub_actual:.5f} (ratio {fre_bulk / FRE_EXACT:.4f}); "
              f"exact {FRE_EXACT}")
        self.assertTrue(r.converged)
        self.assertLess(abs(fre / FRE_EXACT - 1.0), FRE_TOL)
        self.assertLess(abs(fre_bulk / FRE_EXACT - 1.0), FRE_TOL)

    def test_mass_conservation(self):
        r = self.res
        g = r.grid
        area = g.dx[1][:, None] * g.dx[2][None, :]
        q_in = float((r.U[0][0] * area).sum())
        q_out = float((r.U[0][-1] * area).sum())
        self.assertAlmostEqual(q_out / q_in, 1.0, delta=1e-4)

    def test_cross_section_symmetry(self):
        # the developed profile must be symmetric under y <-> z and under reflections
        u = self.res.U[0][-5]
        scale = float(np.abs(u).max())
        self.assertLess(float(np.abs(u - u.T).max()) / scale, 1e-3)
        self.assertLess(float(np.abs(u - u[::-1, :]).max()) / scale, 1e-3)


class InletProfileFlowRate(unittest.TestCase):
    """The inlet 'speed' of a shaped profile should be the mean velocity over the inlet.

    boundary.inlet_profile documents "mean value 1 over the side", but the
    analytic shape is sampled at cell centres without renormalisation, so the
    delivered flow rate exceeds speed * area by the midpoint-rule error
    (+0.70 % on a 12 x 12 duct, +1.39 % on a 6-cell 2D channel). Only the
    solver constructor is used here, no iterations.
    """

    @staticmethod
    def delivered_over_nominal(case):
        s = FlowSolver(case)
        g = s.grid
        area = np.ones([1] * (g.dim - 1))
        for a in range(1, g.dim):
            area = area * np.asarray(g.dx[a]).reshape([-1 if b == a - 1 else 1 for b in range(g.dim - 1)])
        q = float((s.U[0][0] * area).sum())
        speed = case["boundaries"]["xmin"]["speed"]
        return q / (speed * float(np.prod(g.size[1:])))

    def test_uniform_inlet_exact(self):
        case = duct_case()
        case["boundaries"]["xmin"]["profile"] = "uniform"
        self.assertAlmostEqual(self.delivered_over_nominal(case), 1.0, delta=1e-12)

    def test_parabolic_inlet_delivers_nominal_flow(self):
        ratio = self.delivered_over_nominal(duct_case())
        self.assertAlmostEqual(ratio, 1.0, delta=1e-6,
                               msg=f"parabolic inlet delivers {ratio:.5f} x speed*area")


if __name__ == "__main__":
    unittest.main(verbosity=2)
