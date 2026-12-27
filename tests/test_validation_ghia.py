"""Validation: 2D lid-driven cavity against Ghia, Ghia & Shin (1982).

Reference: U. Ghia, K. N. Ghia, C. T. Shin, J. Comput. Phys. 48 (1982) 387-411,
Table I (u on the vertical centreline x = 0.5) and Table II (v on the
horizontal centreline y = 0.5). Data in tests/data/ghia1982.json.

Case: unit square, rho = 1, mu = 1/Re, lid ymax moving with [1, 0],
SIMPLEC, second-order upwind.

Default run: Re = 100 on 64 x 64 (tolerance 0.01 on the max abs error).
With PHYSFORGE_SLOW=1 also Re = 400 on 96 x 96 (0.02) and Re = 1000 on
128 x 128 (0.03).

Reference values listed under "suspect_points" in the data file (currently
one: Re = 400, v at x = 0.9063, which looks like a misprint) are reported but
excluded from the maximum error.
"""
import json
import os
import sys
import time
import unittest

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

import numpy as np  # noqa: E402

from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

DATA_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "ghia1982.json")
SLOW = os.environ.get("PHYSFORGE_SLOW", "") == "1"


def load_ghia():
    with open(DATA_FILE, encoding="utf-8") as fh:
        return json.load(fh)


def cavity_case(re, n, max_iterations=3000, tolerance=1e-6):
    return {
        "geometry": {"size": [1.0, 1.0]},
        "mesh": {"cells": [n, n]},
        "material": {"density": 1.0, "viscosity": 1.0 / re},
        "boundaries": {
            "xmin": {"type": "wall"},
            "xmax": {"type": "wall"},
            "ymin": {"type": "wall"},
            "ymax": {"type": "moving_wall", "velocity": [1.0, 0.0]},
        },
        "solver": {"algorithm": "SIMPLEC", "scheme": "second_order_upwind",
                   "max_iterations": max_iterations, "tolerance": tolerance},
    }


def suspect_mask(data, line, coord_key, re):
    """True for reference points listed in data["suspect_points"] (excluded from the max error)."""
    coords = np.asarray(data[line][coord_key])
    mask = np.zeros(len(coords), dtype=bool)
    for sp in data.get("suspect_points", []):
        if sp["line"] == line and sp["re"] == str(re):
            mask |= np.isclose(coords, sp[coord_key])
    return mask


def centreline_errors(res, data, re, report=None):
    """Max |u - u_ghia| on x = 0.5 and max |v - v_ghia| on y = 0.5.

    Points listed in data["suspect_points"] are excluded from the maxima; their
    errors are appended to ``report`` (a list) when given.
    """
    g = res.grid
    nx, ny = g.n
    assert nx % 2 == 0 and ny % 2 == 0, "centreline faces need even cell counts"
    # u lives on x-faces; face nx//2 is at x = 0.5. Wall values: u = 0 at y = 0, u = 1 at y = 1.
    u_line = res.U[0][nx // 2, :]
    yy = np.concatenate([[g.xf[1][0]], g.xc[1], [g.xf[1][-1]]])
    uu = np.concatenate([[0.0], u_line, [1.0]])
    tu = data["u_vertical_centreline"]
    u_ref = np.asarray(tu["u"][str(re)])
    u_num = np.interp(np.asarray(tu["y"]), yy, uu)
    # v lives on y-faces; face ny//2 is at y = 0.5. Wall values: v = 0 at x = 0 and x = 1.
    v_line = res.U[1][:, ny // 2]
    xx = np.concatenate([[g.xf[0][0]], g.xc[0], [g.xf[0][-1]]])
    vv = np.concatenate([[0.0], v_line, [0.0]])
    tv = data["v_horizontal_centreline"]
    v_ref = np.asarray(tv["v"][str(re)])
    v_num = np.interp(np.asarray(tv["x"]), xx, vv)
    eu = np.abs(u_num - u_ref)
    ev = np.abs(v_num - v_ref)
    su = suspect_mask(data, "u_vertical_centreline", "y", re)
    sv = suspect_mask(data, "v_horizontal_centreline", "x", re)
    if report is not None:
        for k in np.flatnonzero(su):
            report.append(f"u at y={tu['y'][k]}: ghia {u_ref[k]:+.5f}, computed {u_num[k]:+.5f}")
        for k in np.flatnonzero(sv):
            report.append(f"v at x={tv['x'][k]}: ghia {v_ref[k]:+.5f}, computed {v_num[k]:+.5f}")
    return float(eu[~su].max()), float(ev[~sv].max())


class GhiaDataFile(unittest.TestCase):
    def test_data_consistent(self):
        d = load_ghia()
        self.assertIn("source", d)
        ny = len(d["u_vertical_centreline"]["y"])
        nx = len(d["v_horizontal_centreline"]["x"])
        self.assertEqual(ny, 17)
        self.assertEqual(nx, 17)
        for re in ("100", "400", "1000"):
            u = d["u_vertical_centreline"]["u"][re]
            v = d["v_horizontal_centreline"]["v"][re]
            self.assertEqual(len(u), ny)
            self.assertEqual(len(v), nx)
            # wall values
            self.assertEqual(u[0], 1.0)
            self.assertEqual(u[-1], 0.0)
            self.assertEqual(v[0], 0.0)
            self.assertEqual(v[-1], 0.0)
        # suspect points must refer to existing entries with the listed value
        for sp in d.get("suspect_points", []):
            line = d[sp["line"]]
            key = "x" if sp["line"] == "v_horizontal_centreline" else "y"
            vals = line["v" if key == "x" else "u"][sp["re"]]
            k = line[key].index(sp[key])
            self.assertEqual(vals[k], sp["value"])


class GhiaCavity(unittest.TestCase):
    data = None

    @classmethod
    def setUpClass(cls):
        cls.data = load_ghia()

    def check(self, re, n, tol, max_iterations=3000):
        t0 = time.perf_counter()
        res = FlowSolver(cavity_case(re, n, max_iterations=max_iterations)).run()
        dt = time.perf_counter() - t0
        suspects = []
        eu, ev = centreline_errors(res, self.data, re, report=suspects)
        print(f"\n[ghia Re={re} {n}x{n}] iterations={res.iterations} converged={res.converged} "
              f"time={dt:.1f}s  max|u-u_ghia|={eu:.4f}  max|v-v_ghia|={ev:.4f}  (tolerance {tol})")
        for line in suspects:
            print(f"[ghia Re={re}] excluded suspect reference point: {line}")
        self.assertFalse(res.diverged)
        self.assertLess(eu, tol)
        self.assertLess(ev, tol)
        return res

    def test_re100_64(self):
        self.check(100, 64, 0.01)

    @unittest.skipUnless(SLOW, "slow: set PHYSFORGE_SLOW=1")
    def test_re400_96(self):
        self.check(400, 96, 0.02, max_iterations=6000)

    @unittest.skipUnless(SLOW, "slow: set PHYSFORGE_SLOW=1")
    def test_re1000_128(self):
        self.check(1000, 128, 0.03, max_iterations=6000)


if __name__ == "__main__":
    unittest.main(verbosity=2)
