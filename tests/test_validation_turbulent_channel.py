"""Validation: fully developed turbulent channel flow with k-omega SST.

Half channel: wall at ymin, symmetry at ymax (half height h = 1), length
L = 120 h, bulk velocity U = 1 with a 1/7-power inlet profile,
nu = 2/13750 so Re = U * 2h / nu = 13750. Wall-resolved mesh: 40 x 48 cells,
first cell height 4e-3 (grading "wall_refined", side "min").

Checks at x ~ 0.85 L:
  * skin friction Cf = tau_w / (0.5 rho U^2) vs Dean (1978): Cf = 0.073 Re^-0.25  (within 10 %)
  * log law u+ = ln(y+)/0.41 + 5.2 for 30 < y+ < 0.3 Re_tau     (max relative deviation < 10 %)
  * first-cell y+ < 2 (wall-resolved treatment)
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

H = 1.0
L = 120.0
U = 1.0
NU = 2.0 / 13750.0
NX, NY = 40, 48
FIRST = 4e-3
KAPPA, B = 0.41, 5.2
CF_TOL = 0.10       # measured ratio 0.928
LOGLAW_TOL = 0.10


def channel_case():
    return {
        "geometry": {"size": [L, H]},
        "mesh": {"cells": [NX, NY],
                 "grading": [{"type": "uniform"},
                             {"type": "wall_refined", "first_cell": FIRST, "side": "min"}]},
        "material": {"density": 1.0, "viscosity": NU},
        "model": {"turbulence": "k-omega-sst"},
        "boundaries": {
            "xmin": {"type": "velocity_inlet", "speed": U, "profile": "power_1_7"},
            "xmax": {"type": "pressure_outlet", "pressure": 0.0},
            "ymin": {"type": "wall"},
            "ymax": {"type": "symmetry"},
        },
        "solver": {"algorithm": "SIMPLEC", "max_iterations": 4000, "tolerance": 1e-6},
        "initial": {"velocity": [U, 0.0]},
    }


class TurbulentHalfChannel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        t0 = time.perf_counter()
        cls.res = FlowSolver(channel_case()).run()
        cls.elapsed = time.perf_counter() - t0
        r = cls.res
        g = r.grid
        i = int(0.85 * NX)
        cls.x_station = float(g.xc[0][i])
        cls.u = 0.5 * (r.U[0][i, :] + r.U[0][i + 1, :])   # cell-centre u in column i
        cls.y = g.xc[1]
        cls.tau = NU * 1.0 * cls.u[0] / cls.y[0]          # rho = 1; wall distance of first centre
        cls.utau = float(np.sqrt(cls.tau))
        cls.re = U * 2 * H / NU
        cls.re_tau = cls.utau * H / NU

    def test_grid_first_cell(self):
        g = self.res.grid
        self.assertAlmostEqual(float(g.dx[1][0]), FIRST, delta=1e-6 * FIRST)
        self.assertAlmostEqual(float(g.xf[1][-1]), H, places=12)

    def test_converged(self):
        r = self.res
        print(f"\n[turbulent channel] iterations={r.iterations} converged={r.converged} "
              f"time={self.elapsed:.1f}s  station x={self.x_station:.1f} (x/L={self.x_station / L:.3f})")
        self.assertFalse(r.diverged)
        self.assertTrue(r.converged)

    def test_skin_friction_vs_dean(self):
        cf = self.tau / (0.5 * U ** 2)
        dean = 0.073 * self.re ** -0.25
        ratio = cf / dean
        print(f"\n[turbulent channel] Re={self.re:.0f} Cf={cf:.5f} Dean={dean:.5f} ratio={ratio:.3f} "
              f"Re_tau={self.re_tau:.0f}")
        self.assertLess(abs(ratio - 1.0), CF_TOL)

    def test_log_law(self):
        yp = self.y * self.utau / NU
        up = self.u / self.utau
        m = (yp > 30.0) & (yp < 0.3 * self.re_tau)
        self.assertGreaterEqual(int(m.sum()), 3, "too few cells in the log layer")
        law = np.log(yp[m]) / KAPPA + B
        dev = np.abs(up[m] - law) / law
        print(f"\n[turbulent channel] log law: {int(m.sum())} cells with 30 < y+ < {0.3 * self.re_tau:.0f}, "
              f"max relative deviation {dev.max():.2%}")
        self.assertLess(float(dev.max()), LOGLAW_TOL)

    def test_first_cell_yplus(self):
        yp1 = float(self.y[0] * self.utau / NU)
        print(f"\n[turbulent channel] first-cell y+ = {yp1:.3f}")
        self.assertLess(yp1, 2.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
