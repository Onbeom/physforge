"""The numbers in mechanics.json must be the numbers the engine actually uses."""
import json
import os
import sys
import unittest

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.physics.cfd import boundary, solver, turbulence  # noqa: E402
from physforge.physics.cfd.module import MATERIALS, template_cases  # noqa: E402
from physforge.physics.cfd.export import RESULT_FORMAT_VERSION  # noqa: E402
from physforge.core.case import CASE_FORMAT_VERSION  # noqa: E402


class MechanicsSheetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(APP, "mechanics.json"), encoding="utf-8") as fh:
            sheet = json.load(fh)
        cls.v = {item["name"]: item["value"] for item in sheet["values"]}
        cls.estimated = {item["name"] for item in sheet["values"] if item.get("estimated")}
        for item in sheet["values"]:
            assert ("source" in item) != bool(item.get("estimated")), item["name"]

    def test_materials(self):
        self.assertEqual(MATERIALS["air"]["density"], self.v["air density"])
        self.assertEqual(MATERIALS["air"]["viscosity"], self.v["air dynamic viscosity"])
        self.assertEqual(MATERIALS["water"]["density"], self.v["water density"])
        self.assertEqual(MATERIALS["water"]["viscosity"], self.v["water dynamic viscosity"])
        self.assertEqual(MATERIALS["air_25c"]["density"], self.v["air 25C density (preset)"])
        self.assertEqual(MATERIALS["air_25c"]["viscosity"], self.v["air 25C dynamic viscosity (preset)"])
        self.assertEqual(MATERIALS["water_15c"]["density"], self.v["water 15C density (preset)"])
        self.assertEqual(MATERIALS["water_15c"]["viscosity"], self.v["water 15C dynamic viscosity (preset)"])

    def test_solver_defaults(self):
        self.assertEqual(solver.DEFAULT_RELAX["SIMPLE"]["pressure"], self.v["SIMPLE pressure relaxation"])
        self.assertEqual(solver.DEFAULT_RELAX["SIMPLE"]["momentum"], self.v["SIMPLE momentum relaxation"])
        self.assertEqual(solver.DEFAULT_RELAX["SIMPLEC"]["pressure"], self.v["SIMPLEC pressure relaxation"])
        self.assertEqual(solver.DEFAULT_RELAX["SIMPLEC"]["momentum"], self.v["SIMPLEC momentum relaxation"])
        self.assertEqual(solver.DEFAULT_TURB_RELAX, self.v["turbulence (k, omega) relaxation"])
        self.assertEqual(solver.DEFAULT_TOL, self.v["convergence tolerance (scaled residuals)"])
        self.assertEqual(solver.DEFAULT_MAX_ITER, self.v["maximum iterations default"])
        for _label, case in template_cases().values():
            self.assertEqual(case["solver"]["scheme"], self.v["default convection scheme"])
            self.assertEqual(case["solver"]["algorithm"], self.v["default algorithm in templates"])

    def test_relaxation_range_enforced(self):
        case = template_cases()["cavity"][1]
        for bad in (0.0, 1.5, -0.2):
            c = json.loads(json.dumps(case))
            c["solver"]["relaxation"]["momentum"] = bad
            with self.assertRaises(ValueError):
                solver.FlowSolver(c)
        c = json.loads(json.dumps(case))
        c["solver"]["relaxation"]["momentum"] = self.v["under-relaxation factor maximum"]
        solver.FlowSolver(c)

    def test_boundary_defaults(self):
        self.assertEqual(boundary.DEFAULT_INTENSITY, self.v["inlet turbulence intensity default"])
        self.assertEqual(boundary.DEFAULT_VISC_RATIO, self.v["inlet turbulent viscosity ratio default"])

    def test_sst_constants(self):
        self.assertEqual(turbulence.BETA_STAR, self.v["SST beta*"])
        self.assertEqual(turbulence.A1, self.v["SST a1"])
        self.assertAlmostEqual(turbulence.ALPHA1, self.v["SST alpha1"], places=6)
        self.assertEqual(turbulence.BETA1, self.v["SST beta1"])
        self.assertEqual(turbulence.SIGMA_K1, self.v["SST sigma_k1"])
        self.assertEqual(turbulence.SIGMA_W1, self.v["SST sigma_w1"])
        self.assertEqual(turbulence.ALPHA2, self.v["SST alpha2"])
        self.assertEqual(turbulence.BETA2, self.v["SST beta2"])
        self.assertEqual(turbulence.SIGMA_K2, self.v["SST sigma_k2"])
        self.assertEqual(turbulence.SIGMA_W2, self.v["SST sigma_w2"])
        self.assertEqual(turbulence.PROD_LIMIT, self.v["SST production limiter c1"])

    def test_formats(self):
        self.assertEqual(RESULT_FORMAT_VERSION, self.v["result format version"])
        self.assertEqual(CASE_FORMAT_VERSION, self.v["case format version"])

    def test_inlet_profile_means(self):
        """Profiles keep the mean speed: peak/mean = 1.5 (parabolic) and 8/7 (1/7 power law)."""
        import numpy as np
        from physforge.physics.cfd.grid import Grid
        g = Grid([1.0, 1.0], [4, 2000])
        bcs = boundary.normalise_bcs({"xmin": {"type": "velocity_inlet", "profile": "parabolic"},
                                      "xmax": {"type": "pressure_outlet"}, "ymin": {"type": "wall"},
                                      "ymax": {"type": "wall"}}, 2)
        f = boundary.inlet_profile(g, "xmin", bcs, {1: g.xc[1]}).ravel()
        self.assertAlmostEqual(float(np.mean(f)), 1.0, places=4)
        self.assertAlmostEqual(float(f.max()), self.v["parabolic inlet peak / mean"], places=4)
        bcs["xmin"]["profile"] = "power_1_7"
        bcs["ymax"]["type"] = "symmetry"
        f = boundary.inlet_profile(g, "xmin", bcs, {1: g.xc[1]}).ravel()
        self.assertAlmostEqual(float(np.mean(f)), 1.0, places=2)
        self.assertAlmostEqual(float(f.max()), self.v["1/7 power-law inlet peak / mean"], places=3)


class NewConstants(MechanicsSheetTest):
    def test_energy_and_wall_function_constants(self):
        from physforge.physics.cfd import energy, wallfunc
        self.assertEqual(energy.PR_T, self.v["turbulent Prandtl number"])
        self.assertEqual(energy.DEFAULT_SOLID_K, self.v["default solid conductivity (aluminium)"])
        self.assertEqual(wallfunc.KAPPA, self.v["wall function kappa"])
        self.assertEqual(wallfunc.B_LOG, self.v["wall function B"])
        self.assertEqual(wallfunc.YPLUS_LOG, self.v["wall function log-layer switch y+"])
        self.assertEqual(MATERIALS["air"]["specific_heat"], self.v["air specific heat"])
        self.assertEqual(MATERIALS["air"]["conductivity"], self.v["air conductivity"])
        self.assertEqual(MATERIALS["water"]["specific_heat"], self.v["water specific heat"])
        self.assertEqual(MATERIALS["water"]["conductivity"], self.v["water conductivity"])
        self.assertEqual(MATERIALS["water"]["thermal_expansion"], self.v["water thermal expansion 20C"])
        from physforge.geometry import cadio, flatten
        self.assertEqual(flatten.CURVE_REL_TOL, self.v["DXF curve flattening tolerance (fraction of curve size)"])
        self.assertEqual(cadio.CHAIN_REL_TOL, self.v["DXF line joining tolerance (fraction of piece size)"])
        from physforge.geometry import dxf_occ
        self.assertEqual(dxf_occ.OCC_FUZZY_REL, self.v["DXF kernel fuzzy tolerance (fraction of cluster size)"])
        self.assertEqual(dxf_occ.FRAME_SIZE, self.v["DXF kernel frame size"])
        self.assertEqual(dxf_occ.NEAR_REL, self.v["DXF kernel cluster distance (fraction of part size)"])
        self.assertEqual(dxf_occ.MAX_TURN, self.v["DXF kernel piece turning limit"])
        self.assertEqual(dxf_occ.MIN_PART_REL, self.v["DXF kernel tiny closed shape threshold (fraction of cluster size)"])
        self.assertEqual(dxf_occ.TINY_REL, self.v["DXF merged tiny outline size (fraction of the largest outline)"])
        self.assertEqual(list(dxf_occ.GATHER_STEPS), self.v["DXF kernel gathering distances (x merged tiny outline size)"])
        self.assertEqual(dxf_occ.GATHER_RUNS, self.v["DXF kernel tries to find the spots that must be gathered"])
        self.assertEqual(dxf_occ.PLATE_SLOPE, self.v["DXF kernel thin plate slope (parting of two lines from one spot / their length)"])
        self.assertEqual(dxf_occ.MAX_DIRECTIONS, self.v["DXF kernel line directions"])
        self.assertEqual(cadio.ARC_PIECE_DEG, self.v["DXF arc piece angle (exact rational quadratic)"])

    def test_identification(self):
        from physforge.core import estimate, identify
        from physforge.core.registry import get_module
        m = identify.METHOD
        for name, key in (("global search starts", "starts"), ("loss scale (soft L1), noise standard deviations", "loss_scale"),
                          ("local iterations", "local_iterations"), ("finite-difference step (fraction of the range)", "step"),
                          ("parts for the left-out check", "folds"), ("wanted precision (95 % half width / value)", "precision"),
                          ("misfit limit (remaining error / noise)", "misfit_limit"), ("prior limit (standard deviations)", "prior_limit")):
            self.assertEqual(m[key], self.v[name], name)
        for physics in ("mechanical", "cfd"):
            self.assertEqual(get_module(physics).identify_method({})["step"], self.v[f"finite-difference step, {physics}"])
        self.assertEqual(list(estimate.STEPS), self.v["step multiples compared"])
        self.assertEqual(estimate.DOUBT, self.v["weight of the slopes' possible error"])
        self.assertEqual(estimate.SHAKY, self.v["slopes less sure than this are measured over longer steps"])
        self.assertEqual(estimate.LONGEST, self.v["longest finite-difference step (fraction of the range)"])
        for value, name in ((estimate.LOOK, "jumps: ratio of the distances looked at"), (estimate.SMALL, "jumps: left over in a smooth model (standard deviations of the noise)"),
                            (estimate.CURVED, "jumps: part of the next distance's curvature allowed"), (estimate.BESIDE, "jumps: part of what a distance does allowed"),
                            (estimate.FAR, "jumps: looked at until the model has changed by this many times the remaining error"),
                            (estimate.WRONG, "jumps: error of the slopes allowed (part of one standard deviation's effect)"),
                            (estimate.CLOUD, "cloud: widest (standard deviation / range)"), (estimate.SHARE, "cloud: largest share of the jumps in the information"),
                            (estimate.SHRINK, "cloud: smallest ratio of its variance between rounds"), (estimate.STILL, "cloud: settled below this part of the standard deviation"),
                            (estimate.AROUND, "looking around: first distance (standard deviations of the answer)"),
                            (estimate.CHANGED, "looking around: part of the expected change that has to be seen"),
                            (list(estimate.NEARBY), "looking around: parts of the distance at which the mean is taken"),
                            (estimate.ROUNDS, "cloud: most rounds"), (estimate.HOLLOW, "cloud: deepest accidental hollow (minus log likelihood)")):
            self.assertEqual(value, self.v[name], name)
        self.assertEqual(identify.END_GAP, self.v["part of a segment a calculation may miss at its ends"])
        self.assertEqual(identify.BEYOND, self.v["half widths beyond a limit that are not accepted"])
        self.assertEqual(estimate.RANGE_SD, self.v["search range as weak knowledge (standard deviation / range)"])
        self.assertEqual(estimate.PULL, self.v["pull towards the initial values in the global search"])

    def test_structures_and_motion(self):
        from physforge.physics.mechanical import linear
        from physforge.physics.mechanical.module import MATERIALS as SOLIDS, template_cases as shapes
        from physforge.physics.motion import simulate
        for key, name in (("aluminium_6061", "aluminium 6061"), ("steel", "steel"), ("pla", "PLA"), ("abs", "ABS")):
            for k, what in (("young", "Young's modulus"), ("poisson", "Poisson's ratio"), ("density", "density")):
                self.assertEqual(SOLIDS[key][k], self.v[f"{name} {what}"])
        self.assertIn("PLA Young's modulus", self.estimated)
        self.assertEqual(linear.DIRECT, self.v["unknowns up to which the structure is factorised directly"])
        for _label, case in shapes().values():
            self.assertEqual(case["damping"]["ratio"], self.v["damping ratio default"])
        self.assertEqual(simulate.START_SPAN, self.v["length of the record used for its starting state"])
        self.assertEqual(simulate.START_STEPS, self.v["corrections of the starting state, at most"])
        self.assertEqual(simulate.HELD, self.v["inertia added to a joint that follows its record, times the largest inertia of the model"])


if __name__ == "__main__":
    unittest.main()
