"""Validation: laminar plane Poiseuille flow between parallel plates.

Exact fully developed solution (plates at y=0 and y=H, mean velocity U):
    u(y)  = 1.5 U (1 - (2y/H - 1)^2)
    dp/dx = -12 mu U / H^2

Case: H = 0.01 m, L = 0.1 m, water (rho 998.2, mu 0.001003), U = 0.001 m/s
(Re_H ~ 10, entrance length ~ 0.06 H Re ~ 0.6 H, so the outlet half is
fully developed). Mesh 60 x 20, SIMPLEC, tolerance 1e-7.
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

H = 0.01
L = 0.1
U = 0.001
RHO = 998.2
MU = 0.001003
NX, NY = 60, 20

PROFILE_TOL = 0.01          # outlet profile, uniform inlet (measured 0.25 %)
DEVELOPED_PROFILE_TOL = 0.005  # every x station, parabolic inlet
DPDX_TOL = 0.02             # measured 0.5 %


def exact_u(y):
    return 1.5 * U * (1.0 - (2.0 * np.asarray(y) / H - 1.0) ** 2)


def exact_dpdx():
    return -12.0 * MU * U / H ** 2


def make_case(profile="uniform", dim=2, nz=2):
    bcs = {
        "xmin": {"type": "velocity_inlet", "speed": U, "profile": profile},
        "xmax": {"type": "pressure_outlet", "pressure": 0.0},
        "ymin": {"type": "wall"},
        "ymax": {"type": "wall"},
    }
    size = [L, H]
    cells = [NX, NY]
    if dim == 3:
        size.append(H)
        cells.append(nz)
        bcs["zmin"] = {"type": "symmetry"}
        bcs["zmax"] = {"type": "symmetry"}
    return {
        "geometry": {"size": size},
        "mesh": {"cells": cells},
        "material": {"density": RHO, "viscosity": MU},
        "boundaries": bcs,
        "solver": {"algorithm": "SIMPLEC", "max_iterations": 3000, "tolerance": 1e-7},
    }


def solve(case):
    t0 = time.perf_counter()
    res = FlowSolver(case).run()
    return res, time.perf_counter() - t0


def fitted_dpdx(res, p2d):
    """Slope of the cross-section mean pressure over the downstream half x > L/2."""
    x = res.grid.xc[0]
    m = x > 0.5 * L
    pm = p2d.mean(axis=1)
    return float(np.polyfit(x[m], pm[m], 1)[0])


class PoiseuilleUniformInlet2D(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.res, cls.elapsed = solve(make_case("uniform"))

    def test_solver_converged(self):
        r = self.res
        print(f"\n[poiseuille 2D uniform] iterations={r.iterations} converged={r.converged} "
              f"time={self.elapsed:.1f}s")
        self.assertTrue(r.converged)
        self.assertFalse(r.diverged)

    def test_outlet_profile(self):
        r = self.res
        u_out = r.U[0][-1, :]
        err = float(np.abs(u_out - exact_u(r.grid.xc[1])).max() / (1.5 * U))
        print(f"\n[poiseuille 2D uniform] outlet profile max error / (1.5U) = {err:.4%}")
        self.assertLess(err, PROFILE_TOL)

    def test_pressure_gradient(self):
        r = self.res
        dpdx = fitted_dpdx(r, r.p)
        ratio = dpdx / exact_dpdx()
        print(f"\n[poiseuille 2D uniform] dp/dx = {dpdx:.6g} Pa/m, exact {exact_dpdx():.6g}, "
              f"ratio {ratio:.4f}")
        self.assertLess(abs(ratio - 1.0), DPDX_TOL)

    def test_mass_conservation(self):
        r = self.res
        flux_in = float((r.U[0][0, :] * r.grid.dx[1]).sum())
        flux_out = float((r.U[0][-1, :] * r.grid.dx[1]).sum())
        self.assertAlmostEqual(flux_in, U * H, delta=1e-12)
        self.assertAlmostEqual(flux_out / flux_in, 1.0, delta=1e-4)


class PoiseuilleParabolicInlet2D(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.res, cls.elapsed = solve(make_case("parabolic"))

    def test_profile_everywhere(self):
        r = self.res
        self.assertTrue(r.converged)
        ex = exact_u(r.grid.xc[1])
        errs = np.abs(r.U[0] - ex[None, :]).max(axis=1) / (1.5 * U)  # one value per x-face
        worst = int(np.argmax(errs))
        print(f"\n[poiseuille 2D parabolic] iterations={r.iterations} time={self.elapsed:.1f}s "
              f"max profile error over all x-faces = {errs.max():.4%} (at x = {r.grid.xf[0][worst]:.4g} m)")
        self.assertLess(float(errs.max()), DEVELOPED_PROFILE_TOL)

    def test_pressure_gradient(self):
        r = self.res
        ratio = fitted_dpdx(r, r.p) / exact_dpdx()
        print(f"\n[poiseuille 2D parabolic] dp/dx ratio {ratio:.4f}")
        self.assertLess(abs(ratio - 1.0), DPDX_TOL)


class PoiseuilleUniformInlet3D(unittest.TestCase):
    """The same plates through the 3D code path: nz = 2 with symmetry on zmin/zmax."""

    @classmethod
    def setUpClass(cls):
        cls.res, cls.elapsed = solve(make_case("uniform", dim=3, nz=2))

    def test_solver_converged(self):
        r = self.res
        print(f"\n[poiseuille 3D nz=2] iterations={r.iterations} converged={r.converged} "
              f"time={self.elapsed:.1f}s")
        self.assertTrue(r.converged)

    def test_outlet_profile(self):
        r = self.res
        ex = exact_u(r.grid.xc[1])
        errs = [float(np.abs(r.U[0][-1, :, k] - ex).max() / (1.5 * U)) for k in range(r.grid.n[2])]
        print(f"\n[poiseuille 3D nz=2] outlet profile max error / (1.5U) per z-layer = "
              + ", ".join(f"{e:.4%}" for e in errs))
        self.assertLess(max(errs), PROFILE_TOL)

    def test_pressure_gradient(self):
        r = self.res
        ratios = [fitted_dpdx(r, r.p[:, :, k]) / exact_dpdx() for k in range(r.grid.n[2])]
        print(f"\n[poiseuille 3D nz=2] dp/dx ratio per z-layer = " + ", ".join(f"{q:.4f}" for q in ratios))
        for q in ratios:
            self.assertLess(abs(q - 1.0), DPDX_TOL)

    def test_no_spanwise_flow(self):
        r = self.res
        self.assertLess(float(np.abs(r.U[2]).max()), 1e-6 * U)
        # z-layers identical
        self.assertLess(float(np.abs(r.U[0][:, :, 0] - r.U[0][:, :, 1]).max()), 1e-6 * U)


if __name__ == "__main__":
    unittest.main(verbosity=2)
