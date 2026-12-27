"""Values of a flow found again from what instruments would show."""
import copy
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from physforge.core import identify
from physforge.core.case import CaseError
from physforge.core.registry import get_module
from physforge.physics.cfd.observe import Probe


def channel(**material):
    """Air between two plates, the lower one heated."""
    c = copy.deepcopy(get_module("cfd").templates()["channel"][1])
    c["mesh"]["cells"] = [20, 10]
    c["model"]["energy"] = True
    c["boundaries"]["xmin"].update(profile="parabolic", temperature=293.15)
    c["boundaries"]["ymin"]["thermal"] = {"type": "heat_flux", "heat_flux": 20.0}
    c["material"].update(material)
    return c


class Instruments(unittest.TestCase):
    def test_probes_read_the_known_profile(self):
        c = channel()
        r = get_module("cfd").solve(c)
        p, U, h = Probe(r), 0.1, 0.02
        for y in (0.0, 0.0004, 0.003, 0.009, 0.0195, 0.02):
            self.assertAlmostEqual(p.velocity(np.array([0.15, y]), 0), 6 * U * y / h * (1 - y / h), delta=0.004)
        self.assertAlmostEqual((p.pressure(np.array([0.05, 0.01])) - p.pressure(np.array([0.15, 0.01]))) / (12 * c["material"]["viscosity"] * U / h ** 2 * 0.1), 1, delta=0.03)

    def test_pressure_beside_an_obstacle_ignores_its_cells(self):
        c = copy.deepcopy(get_module("cfd").templates()["heated_block"][1])
        c["mesh"]["cells"], c["model"]["energy"], c["boundaries"]["xmax"]["pressure"] = [40, 16], False, 1000.0
        p = Probe(get_module("cfd").solve(c))
        for x in ([0.0495, 0.005], [0.06, 0.0101], [0.0701, 0.002]):      # touching three faces of the block
            self.assertAlmostEqual(p.pressure(np.array(x)), 1000, delta=1)


class FlowValues(unittest.TestCase):
    def test_viscosity_and_heat_flux_are_found(self):
        M = get_module("cfd")
        true = channel(viscosity=2.3e-5)
        true["boundaries"]["ymin"]["thermal"]["heat_flux"] = 26.0
        rng, segments = np.random.default_rng(2), []
        for i, speed in enumerate((0.1, 0.14, 0.2, 0.25, 0.3)):
            true["boundaries"]["xmin"]["speed"] = speed
            r = M.solve(true)
            self.assertTrue(r.converged)
            p = Probe(r)
            values = [{"quantity": "pressure", "position": [0.05, 0.01], "reference": [0.18, 0.01], "unit": "Pa", "sigma": 1e-4}]
            values += [{"quantity": "temperature", "position": [x, y], "unit": "K", "sigma": 0.05} for x, y in ((0.1, 0.003), (0.18, 0.003), (0.19, 0.008))]
            for v in values:
                at = np.array(v["position"])
                exact = p.temperature(at) if v["quantity"] == "temperature" else p.pressure(at) - p.pressure(np.array(v["reference"]))
                v["value"] = exact + v["sigma"] * rng.standard_normal()
            segments.append({"name": f"v{i}", "set": {"boundaries.xmin.speed": speed}, "values": values})
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "m.json").write_text(json.dumps({"format": "physforge.measurement", "format_version": "1.0", "name": "tunnel", "series": [], "segments": segments}))

            def run(paths, out):
                spec = {"format": "physforge.identify", "format_version": "1.0", "forward": {"type": "builtin", "case": channel()}, "measurements": ["m.json"],
                        "unknowns": [{"path": p} for p in paths]}
                (d / "id.json").write_text(json.dumps(spec))
                doc = identify.run(d / "id.json", d / out)
                return doc, {p["path"]: p for p in doc["parameters"]}
            heat = "boundaries.ymin.thermal.heat_flux"
            doc, p = run(["material.viscosity", heat], "a")
            self.assertTrue(doc["accepted"], doc["rejected_because"])
            self.assertEqual({v["verdict"] for v in p.values()}, {"determined"})
            self.assertAlmostEqual(p["material.viscosity"]["value"] / 2.3e-5, 1, delta=0.03)
            self.assertAlmostEqual(p[heat]["value"] / 26, 1, delta=0.02)
            self.assertLess(doc["calculated_points"], 120)
        with self.assertRaisesRegex(CaseError, "물체 안|영역 밖"):
            p = Probe(r)
            p.place({"position": [0.3, 0.01]}, "x")
        self.assertIn(heat, M.parameters(true))


if __name__ == "__main__":
    unittest.main()
