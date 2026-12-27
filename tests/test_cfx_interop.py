"""CFX settings (CCL) and results (EnSight Gold) exchange; no CFX installation needed."""
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.interop import cfx  # noqa: E402
from physforge.physics.cfd import post  # noqa: E402

CCL = """
 LIBRARY:
   CEL:
     EXPRESSIONS:
       C = 1 [m]
       Mu = 1.831e-05 [kg m^-1 s^-1]
       ReC = 1000000
       Uin = ReC * Mu / (C * rou)
       rou = 1.185[kg m^-3]
       FD = force_x()@wall
     END
   END
   MATERIAL: Air at 25 C
     Option = Pure Substance
     PROPERTIES:
       EQUATION OF STATE:
         Density = 1.185 [kg m^-3]
         Option = Value
       END
       DYNAMIC VISCOSITY:
         Dynamic Viscosity = 1.831E-05 [kg m^-1 s^-1]
         Option = Value
       END
     END
   END
 END
 FLOW: Flow Analysis 1
   DOMAIN: Default Domain
     BOUNDARY: inlet
       Boundary Type = INLET
       BOUNDARY CONDITIONS:
         MASS AND MOMENTUM:
           Normal Speed = Uin
           Option = Normal Speed
         END
         TURBULENCE:
           Option = Medium Intensity and Eddy Viscosity Ratio
         END
       END
     END
     BOUNDARY: outlet
       Boundary Type = OUTLET
       BOUNDARY CONDITIONS:
         MASS AND MOMENTUM:
           Option = Average Static Pressure
           Relative Pressure = 0 [Pa]
         END
       END
     END
     BOUNDARY: wall
       Boundary Type = WALL
     END
     FLUID DEFINITION: Fluid 1
       Material = Air at 25 C
     END
     FLUID MODELS:
       HEAT TRANSFER MODEL:
         Fluid Temperature = 25 [C]
         Option = Isothermal
       END
       TURBULENCE MODEL:
         Option = SST
       END
       TURBULENT WALL FUNCTIONS:
         Option = Automatic
       END
     END
   END
   SOLVER CONTROL:
     CONVERGENCE CONTROL:
       Maximum Number of Iterations = 500
     END
     CONVERGENCE CRITERIA:
       Residual Target = 1.E-4
       Residual Type = RMS
     END
   END
 END
"""


def write_ensight(d: Path, xyz, U, p):
    n = len(xyz)
    (d / "r.case").write_text("FORMAT\ntype: ensight gold\nGEOMETRY\nmodel: r.geom\nVARIABLE\n"
                              "scalar per node: Pressure r.s01\nvector per node: Velocity r.v02\n")
    lines = ["EnSight test", "test", "node id given", "element id given", "part", "         1", "domain",
             "coordinates", str(n)] + [str(i + 1) for i in range(n)]
    for c in range(3):
        lines += [f"{v:.6e}" for v in xyz[:, c]]
    lines += ["tetra4", "1", "1", "1 2 3 4"]
    (d / "r.geom").write_text("\n".join(lines) + "\n")
    (d / "r.s01").write_text("Pressure\npart\n         1\ncoordinates\n" + "\n".join(f"{v:.6e}" for v in p) + "\n")
    (d / "r.v02").write_text("Velocity\npart\n         1\ncoordinates\n" +
                             "\n".join(f"{v:.6e}" for c in range(3) for v in U[:, c]) + "\n")


class CCLImport(unittest.TestCase):
    def test_expressions(self):
        names = {"a": "2 [m]", "b": "a * 3 + sin(pi/2)", "c": "b^2"}
        self.assertAlmostEqual(cfx.eval_cel("c", names), 49.0)
        self.assertIsNone(cfx.eval_cel("force_x()@wall", names))

    def test_ccl_to_case(self):
        case, notes = cfx.ccl_to_case(cfx.parse_ccl(CCL), "t", extents=([-1, -1, 0], [3, 1, 0.05]))
        self.assertEqual(case["model"]["turbulence"], "k-omega-sst")
        self.assertEqual(case["model"]["wall_treatment"], "automatic")
        self.assertAlmostEqual(case["material"]["density"], 1.185)
        self.assertAlmostEqual(case["boundaries"]["xmin"]["speed"], 1e6 * 1.831e-5 / 1.185, places=6)
        self.assertEqual(case["boundaries"]["xmax"]["type"], "pressure_outlet")
        self.assertEqual(len(case["geometry"]["size"]), 2)    # thin slab -> 2D
        self.assertTrue(any("경계 대응" in n for n in notes))

    def test_ccl_round_trip(self):
        from physforge.physics.cfd.module import template_cases
        src = template_cases()["heated_block"][1]
        text = cfx.case_to_ccl(src)
        back, _ = cfx.ccl_to_case(cfx.parse_ccl(text))
        self.assertAlmostEqual(back["material"]["density"], src["material"]["density"])
        self.assertAlmostEqual(back["material"]["viscosity"], src["material"]["viscosity"])
        self.assertTrue(back["model"]["energy"])
        self.assertAlmostEqual(back["boundaries"]["xmin"]["speed"], 0.2)
        self.assertIn("Fixed Temperature = 293.15 [K]", text)

    def test_cfx_files_need_the_tools_or_text(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "case_pre.cfx"
            p.write_bytes(b"\0")
            with self.assertRaises(cfx.CFXError):
                cfx.ccl_text_from_file(p)


class ResultImport(unittest.TestCase):
    def test_ensight_cloud_on_grid(self):
        rng = np.random.default_rng(1)
        xyz = np.column_stack([rng.uniform(0, 2, 6000), rng.uniform(0, 1, 6000), rng.uniform(0, 0.02, 6000)])
        body = (xyz[:, 0] - 0.6) ** 2 + (xyz[:, 1] - 0.5) ** 2 < 0.1 ** 2
        xyz = xyz[~body]
        # add closely spaced surface nodes on the body
        a = np.linspace(0, 2 * np.pi, 400, endpoint=False)
        ring = np.column_stack([0.6 + 0.1 * np.cos(a), 0.5 + 0.1 * np.sin(a), np.full(len(a), 0.01)])
        xyz = np.concatenate([xyz, ring])
        U = np.column_stack([np.full(len(xyz), 3.0), np.zeros(len(xyz)), np.zeros(len(xyz))])
        p = 10.0 - 2.0 * xyz[:, 0]
        with tempfile.TemporaryDirectory() as d:
            write_ensight(Path(d), xyz, U, p)
            cloud = cfx.read_ensight(Path(d) / "r.case")
        self.assertEqual(cloud["xyz"].shape, xyz.shape)
        case, _ = cfx.ccl_to_case(cfx.parse_ccl(CCL), "t", extents=(xyz.min(0), xyz.max(0)))
        case["mesh"]["cells"] = [80, 40]
        res = cfx.cloud_to_result(cloud, case)
        uc = post.cell_velocity(res)[0]
        fluid = ~res.solid
        self.assertAlmostEqual(float(np.median(uc[fluid])), 3.0, places=6)
        X, Y = res.grid.cell_centres()
        inside = (X - 0.6) ** 2 + (Y - 0.5) ** 2 < 0.07 ** 2
        far = (X - 0.6) ** 2 + (Y - 0.5) ** 2 > 0.2 ** 2
        self.assertTrue(res.solid[inside].all())
        self.assertFalse(res.solid[far].any())
        self.assertLess(float(np.abs(res.p[far] - (10.0 - 2.0 * X[far])).max()), 0.15)


if __name__ == "__main__":
    unittest.main()
