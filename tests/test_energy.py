"""Energy equation: conduction, conjugate heat transfer, forced and natural convection."""
import os
import sys
import unittest

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.physics.cfd.energy import bulk_temperature, wall_heat  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402


def walls(**thermal):
    b = {s: {"type": "wall"} for s in ("xmin", "xmax", "ymin", "ymax")}
    for side, th in thermal.items():
        b[side] = {"type": "wall", "thermal": th}
    return b


def case(size, cells, bcs, mat=None, obstacles=None, gravity=None, solver=None, energy=True, initial=None):
    c = {
        "geometry": {"size": list(size), "obstacles": obstacles or []},
        "mesh": {"cells": list(cells)},
        "material": dict({"density": 1.0, "viscosity": 1.0, "specific_heat": 1.0, "conductivity": 1.0}, **(mat or {})),
        "model": {"energy": energy, "gravity": gravity or [0.0, 0.0]},
        "boundaries": bcs,
        "initial": initial or {"temperature": 0.0},
        "solver": dict({"algorithm": "SIMPLEC", "max_iterations": 3000, "tolerance": 1e-8}, **(solver or {})),
    }
    return c


class Conduction(unittest.TestCase):
    def test_linear_profile(self):
        c = case([1.0, 0.2], [20, 2], walls(xmin={"type": "temperature", "temperature": 400.0},
                                             xmax={"type": "temperature", "temperature": 300.0}),
                 initial={"temperature": 350.0})
        res = FlowSolver(c).run()
        x = res.grid.xc[0]
        np.testing.assert_allclose(res.temperature[:, 0], 400.0 - 100.0 * x, atol=1e-6)
        q = wall_heat(res)
        self.assertAlmostEqual(q["xmin"]["heat_rate"], 100.0 * 0.2, places=5)   # k dT/dx * height
        self.assertAlmostEqual(q["xmax"]["heat_rate"], -100.0 * 0.2, places=5)

    def test_two_layers_conjugate(self):
        ob = [{"type": "box", "min": [0.5, 0.0], "max": [1.0, 0.1], "thermal": {"conductivity": 10.0}}]
        c = case([1.0, 0.1], [40, 2], walls(xmin={"type": "temperature", "temperature": 1.0},
                                             xmax={"type": "temperature", "temperature": 0.0}), obstacles=ob)
        res = FlowSolver(c).run()
        q = 1.0 / (0.5 / 1.0 + 0.5 / 10.0)
        x = res.grid.xc[0]
        exact = np.where(x < 0.5, 1.0 - q * x, 1.0 - q * 0.5 - q * (x - 0.5) / 10.0)
        np.testing.assert_allclose(res.temperature[:, 0], exact, atol=1e-8)

    def test_heat_generation_in_solid(self):
        kf, ks, qv = 1.0, 2.0, 8.0
        ob = [{"type": "box", "min": [0.25, 0.0], "max": [0.75, 0.1],
               "thermal": {"conductivity": ks, "heat_power": qv * 0.5 * 0.1}}]
        c = case([1.0, 0.1], [40, 2], walls(xmin={"type": "temperature", "temperature": 0.0},
                                             xmax={"type": "temperature", "temperature": 0.0}), obstacles=ob)
        res = FlowSolver(c).run()
        x = res.grid.xc[0]
        G = qv * 0.5
        Ti = (G / 2) * 0.25 / kf
        exact = np.where(x < 0.25, (G / 2) * x / kf, np.where(
            x > 0.75, (G / 2) * (1 - x) / kf, Ti + qv / (2 * ks) * (0.0625 - (x - 0.5) ** 2)))
        # second-order FV: the face between a source cell and its neighbour sees the half-cell
        # parabola only through its mean, an error of q dx^2 / (8 k_s) = 3e-4 here
        np.testing.assert_allclose(res.temperature[:, 0], exact, atol=qv * 0.025 ** 2 / (4 * ks))

    def test_fixed_temperature_body_and_convection_wall(self):
        ob = [{"type": "box", "min": [0.4, 0.0], "max": [0.6, 0.1], "thermal": {"temperature": 50.0}}]
        c = case([1.0, 0.1], [20, 2], walls(xmin={"type": "convection", "h": 2.0, "t_inf": 10.0},
                                             xmax={"type": "heat_flux", "heat_flux": 0.0}), obstacles=ob)
        res = FlowSolver(c).run()
        # left part: series resistance 1/h + distance/k + half a body cell (default aluminium, 237 W/mK)
        # between t_inf = 10 K and the fixed 50 K body-cell centre
        q = (50.0 - 10.0) / (1 / 2.0 + 0.4 / 1.0 + 0.025 / 237.0)
        x = res.grid.xc[0]
        left = x < 0.4
        np.testing.assert_allclose(res.temperature[left, 0], 10.0 + q * (1 / 2.0 + x[left]), atol=1e-6)
        np.testing.assert_allclose(res.temperature[x > 0.6, 0], 50.0, atol=1e-6)   # adiabatic right part


class ChannelNusselt(unittest.TestCase):
    """Fully developed laminar flow between plates: Nu (D_h = 2H) = 8.235 (heat flux), 7.54 (wall temperature)."""

    def run_channel(self, thermal, L=20.0, nx=160, ny=24, mu=0.05, k=0.025):
        bcs = {"xmin": {"type": "velocity_inlet", "speed": 1.0, "profile": "parabolic", "temperature": 0.0},
               "xmax": {"type": "pressure_outlet", "temperature": 0.0},
               "ymin": {"type": "wall", "thermal": thermal}, "ymax": {"type": "wall", "thermal": thermal}}
        c = case([L, 1.0], [nx, ny], bcs, mat={"viscosity": mu, "conductivity": k},
                 solver={"tolerance": 1e-7, "max_iterations": 4000}, initial={"temperature": 0.0, "velocity": [1, 0]})
        return FlowSolver(c).run()

    def nusselt(self, res, i, k, wall_T=None, q=None):
        g = res.grid
        Tb = bulk_temperature(res, 0, i)
        dTb = (bulk_temperature(res, 0, i + 5) - bulk_temperature(res, 0, i - 5)) / (g.xc[0][i + 5] - g.xc[0][i - 5])
        q_w = 1.0 * 1.0 * 1.0 * 1.0 * dTb / 2.0 if q is None else q   # rho cp U_mean H dTb/dx over two walls
        if wall_T is None:
            dy = g.dx[1][0]
            wall_T = res.temperature[i, 0] + q_w * 0.5 * dy / k
        h = q_w / (wall_T - Tb)
        return h * 2.0 / k

    def test_constant_heat_flux(self):
        res = self.run_channel({"type": "heat_flux", "heat_flux": 1.0})
        self.assertTrue(res.converged)
        i = int(0.8 * res.grid.n[0])
        Nu = self.nusselt(res, i, 0.025, q=1.0)
        print(f"\n[channel heat flux] Nu = {Nu:.3f} (8.235)")
        self.assertAlmostEqual(Nu, 8.235, delta=0.03 * 8.235)

    def test_constant_wall_temperature(self):
        res = self.run_channel({"type": "temperature", "temperature": 1.0})
        self.assertTrue(res.converged)
        i = int(0.6 * res.grid.n[0])
        Nu = self.nusselt(res, i, 0.025, wall_T=1.0)
        print(f"\n[channel wall temperature] Nu = {Nu:.3f} (7.54)")
        self.assertAlmostEqual(Nu, 7.54, delta=0.03 * 7.54)


class NaturalConvection(unittest.TestCase):
    """de Vahl Davis (1983) square cavity, Pr = 0.71: mean Nu = 1.118 (Ra 1e3), 2.243 (Ra 1e4)."""

    def run_cavity(self, Ra, n=40):
        bcs = walls(xmin={"type": "temperature", "temperature": 1.0}, xmax={"type": "temperature", "temperature": 0.0})
        c = case([1.0, 1.0], [n, n], bcs, mat={"viscosity": 0.71, "thermal_expansion": 1.0},
                 gravity=[0.0, -Ra * 0.71], solver={"algorithm": "SIMPLE", "tolerance": 1e-6, "max_iterations": 3000},
                 initial={"temperature": 0.5})
        c["model"]["reference_temperature"] = 0.5
        return FlowSolver(c).run()

    def test_ra_1e3_and_1e4(self):
        for Ra, ref in ((1e3, 1.118), (1e4, 2.243)):
            res = self.run_cavity(Ra)
            Nu = wall_heat(res)["xmin"]["mean_heat_flux"]
            print(f"\n[de Vahl Davis Ra={Ra:g}] Nu = {Nu:.3f} ({ref}), iterations {res.iterations}")
            self.assertTrue(res.converged)
            self.assertAlmostEqual(Nu, ref, delta=0.03 * ref)


if __name__ == "__main__":
    unittest.main()
