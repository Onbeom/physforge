"""Case files, path helpers, batch expansion and CFD case validation."""
import copy
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from physforge.core.batch import expand_batch  # noqa: E402
from physforge.core.case import (CASE_FORMAT, CASE_FORMAT_VERSION, CaseError, deep_merge,  # noqa: E402
                                 get_path, load_case, safe_name, save_case, set_path)
from physforge.core.registry import get_module  # noqa: E402
from physforge.physics.cfd.module import reynolds_estimate, template_cases  # noqa: E402


def template(name):
    return copy.deepcopy(template_cases()[name][1])


def issues_of(case):
    return get_module("cfd").validate(case)


def levels(issues, level):
    return [i for i in issues if i.level == level]


class CaseFileRoundTrip(unittest.TestCase):
    def test_save_load_round_trip(self):
        case = template("cavity")
        case.pop("format")
        case.pop("format_version")
        with tempfile.TemporaryDirectory() as tmp:
            p = save_case(case, Path(tmp) / "sub" / "c.json")
            self.assertTrue(p.exists())
            raw = json.loads(p.read_text(encoding="utf-8"))
            self.assertEqual(raw["format"], CASE_FORMAT)
            self.assertEqual(raw["format"], "physforge.case")
            self.assertEqual(raw["format_version"], CASE_FORMAT_VERSION)
            self.assertEqual(raw["format_version"], "1.0")
            self.assertEqual(raw["physics"], "cfd")
            back = load_case(p)
        expected = dict(case, format="physforge.case", format_version="1.0")
        self.assertEqual(back, expected)

    def test_save_does_not_mutate(self):
        case = {"name": "x", "geometry": {"size": [1, 1]}}
        before = copy.deepcopy(case)
        with tempfile.TemporaryDirectory() as tmp:
            save_case(case, Path(tmp) / "x.json")
        self.assertEqual(case, before)

    def test_unicode_name_round_trip(self):
        case = template("channel")
        case["description"] = "한글 설명 ✓"
        with tempfile.TemporaryDirectory() as tmp:
            back = load_case(save_case(case, Path(tmp) / "u.json"))
        self.assertEqual(back["description"], "한글 설명 ✓")

    def test_missing_format_is_accepted_and_stamped(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "bare.json"
            p.write_text(json.dumps({"name": "bare"}), encoding="utf-8")
            c = load_case(p)
        self.assertEqual(c["format"], "physforge.case")
        self.assertEqual(c["format_version"], "1.0")
        self.assertEqual(c["physics"], "cfd")

    def test_defaults_are_merged_under_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "partial.json"
            p.write_text(json.dumps({"solver": {"max_iterations": 7}}), encoding="utf-8")
            c = load_case(p, defaults={"solver": {"max_iterations": 100, "tolerance": 1e-5}})
        self.assertEqual(c["solver"], {"max_iterations": 7, "tolerance": 1e-5})


class CaseFileErrors(unittest.TestCase):
    def _write(self, tmp, text):
        p = Path(tmp) / "bad.json"
        p.write_text(text, encoding="utf-8")
        return p

    def test_bad_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = self._write(tmp, '{"name": "x",,}')
            with self.assertRaises(CaseError):
                load_case(p)

    def test_wrong_format(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = self._write(tmp, json.dumps({"format": "physforge.result", "name": "x"}))
            with self.assertRaises(CaseError):
                load_case(p)

    def test_wrong_major_version(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = self._write(tmp, json.dumps({"format": "physforge.case", "format_version": "2.0"}))
            with self.assertRaises(CaseError):
                load_case(p)

    def test_minor_version_accepted(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = self._write(tmp, json.dumps({"format": "physforge.case", "format_version": "1.7"}))
            c = load_case(p)
        self.assertEqual(c["format_version"], "1.0")  # re-stamped with the writer's version

    def test_top_level_not_object(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = self._write(tmp, "[1, 2, 3]")
            with self.assertRaises(CaseError):
                load_case(p)

    def test_case_error_is_value_error(self):
        self.assertTrue(issubclass(CaseError, ValueError))


class PathHelpers(unittest.TestCase):
    def test_get_set_list_index(self):
        case = template("cavity")
        self.assertEqual(get_path(case, "boundaries.ymax.velocity[0]"), 1.0)
        set_path(case, "boundaries.ymax.velocity[0]", 2.5)
        self.assertEqual(case["boundaries"]["ymax"]["velocity"], [2.5, 0.0])
        self.assertEqual(get_path(case, "boundaries.ymax.velocity[0]"), 2.5)

    def test_get_missing_returns_default(self):
        case = template("cavity")
        self.assertIsNone(get_path(case, "boundaries.zmax.type"))
        self.assertEqual(get_path(case, "boundaries.ymax.velocity[5]", "d"), "d")
        self.assertEqual(get_path(case, "material.nope", 3), 3)

    def test_set_creates_missing_containers(self):
        case = {}
        set_path(case, "material.viscosity", 0.02)
        set_path(case, "initial.velocity[1]", 4.0)
        set_path(case, "geometry.obstacles[0].min", [0.1, 0.1])
        self.assertEqual(case["material"], {"viscosity": 0.02})
        self.assertEqual(case["initial"]["velocity"], [0.0, 4.0])
        self.assertEqual(case["geometry"]["obstacles"], [{"min": [0.1, 0.1]}])

    def test_empty_path_raises(self):
        with self.assertRaises(CaseError):
            set_path({}, "", 1)

    def test_deep_merge(self):
        a = {"solver": {"tolerance": 1e-5, "relaxation": {"pressure": 0.3}}, "x": [1]}
        b = {"solver": {"relaxation": {"momentum": 0.7}}, "x": [2]}
        m = deep_merge(a, b)
        self.assertEqual(m["solver"], {"tolerance": 1e-5, "relaxation": {"pressure": 0.3, "momentum": 0.7}})
        self.assertEqual(m["x"], [2])
        self.assertEqual(a["solver"]["relaxation"], {"pressure": 0.3})  # inputs untouched

    def test_safe_name(self):
        self.assertEqual(safe_name("a b/c"), "a_b_c")
        self.assertEqual(safe_name("공동_Re=100"), "공동_Re_100")
        self.assertEqual(safe_name("..."), "case")


class BatchExpansion(unittest.TestCase):
    def test_sweep_product_2x3(self):
        """Sweep: one parameter with 3 values x one with 2 values -> 6 uniquely named cases."""
        base = template("cavity")
        spec = {
            "format": "physforge.batch", "format_version": "1.0",
            "base_case": base,
            "sweep": {"boundaries.ymax.velocity[0]": [0.5, 1.0, 2.0],
                      "material.viscosity": [0.01, 0.02]},
        }
        out = expand_batch(spec)
        self.assertEqual(len(out), 6)
        names = [n for n, _ in out]
        self.assertEqual(len(set(names)), 6, names)
        combos = set()
        for n, c in out:
            self.assertEqual(c["name"], n)
            self.assertEqual(c["format"], "physforge.case")
            combos.add((c["boundaries"]["ymax"]["velocity"][0], c["material"]["viscosity"]))
        self.assertEqual(combos, {(u, m) for u in (0.5, 1.0, 2.0) for m in (0.01, 0.02)})
        # base not mutated
        self.assertEqual(base["boundaries"]["ymax"]["velocity"][0], 1.0)

    def test_cases_with_set_and_base_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            save_case(template("cavity"), Path(tmp) / "base.json")
            spec = {
                "format": "physforge.batch",
                "base_case": "base.json",
                "cases": [
                    {"name": "Re400", "set": {"material.viscosity": 0.0025}},
                    {"name": "Re1000", "set": {"material.viscosity": 0.001, "mesh.cells": [64, 64]}},
                    {"set": {"solver.max_iterations": 10}},
                ],
            }
            out = expand_batch(spec, Path(tmp))
        self.assertEqual([n for n, _ in out][:2], ["Re400", "Re1000"])
        self.assertEqual(out[0][1]["material"]["viscosity"], 0.0025)
        self.assertEqual(out[1][1]["mesh"]["cells"], [64, 64])
        self.assertEqual(out[1][1]["material"]["viscosity"], 0.001)
        self.assertEqual(out[2][1]["solver"]["max_iterations"], 10)
        self.assertEqual(out[2][0], "cavity_re100_3")  # default name: base name + position
        self.assertEqual(len({n for n, _ in out}), 3)

    def test_duplicate_names_are_made_unique(self):
        spec = {"base_case": template("cavity"),
                "cases": [{"name": "same"}, {"name": "same"}, {"name": "same"}]}
        names = [n for n, _ in expand_batch(spec)]
        self.assertEqual(names, ["same", "same_2", "same_3"])

    def test_case_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            save_case(template("channel"), Path(tmp) / "a.json")
            c2 = template("cavity")
            c2.pop("name")
            save_case(c2, Path(tmp) / "b.json")
            out = expand_batch({"format": "physforge.batch", "case_files": ["a.json", "b.json"]}, Path(tmp))
        self.assertEqual([n for n, _ in out], ["channel_air", "b"])

    def test_base_only(self):
        out = expand_batch({"base_case": template("cavity")})
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0][0], "cavity_re100")

    def test_errors(self):
        with self.assertRaises(CaseError):
            expand_batch({"format": "physforge.case"})
        with self.assertRaises(CaseError):
            expand_batch({"cases": [{"name": "x"}]})
        with self.assertRaises(CaseError):
            expand_batch({"sweep": {"material.viscosity": [1, 2]}})


class CFDValidation(unittest.TestCase):
    def test_templates_have_no_errors(self):
        for key, (_label, case) in template_cases().items():
            errs = levels(issues_of(case), "error")
            self.assertEqual(errs, [], f"template {key}: {errs}")

    def test_inlet_without_outlet_is_error(self):
        case = template("channel")
        case["boundaries"]["xmax"] = {"type": "wall"}
        errs = levels(issues_of(case), "error")
        self.assertTrue(any(i.field == "boundaries" and i.stage == "setup" for i in errs), errs)

    def test_nonpositive_density_is_error(self):
        for rho in (0.0, -1.0):
            case = template("channel")
            case["material"]["density"] = rho
            errs = levels(issues_of(case), "error")
            self.assertTrue(any(i.field == "material" for i in errs), errs)

    def test_negative_viscosity_is_error(self):
        case = template("channel")
        case["material"]["viscosity"] = -0.001
        self.assertTrue(any(i.field == "material" for i in levels(issues_of(case), "error")))

    def test_zero_viscosity_is_error_not_crash(self):
        for name in ("channel", "cavity"):  # velocity_inlet branch and moving_wall branch
            case = template(name)
            case["material"]["viscosity"] = 0.0
            errs = levels(issues_of(case), "error")  # currently raises ZeroDivisionError
            self.assertTrue(any(i.field == "material" for i in errs), errs)

    def test_relaxation_out_of_range_is_error(self):
        case = template("channel")
        case["solver"]["relaxation"]["momentum"] = 1.5
        errs = levels(issues_of(case), "error")
        self.assertTrue(any(i.field == "solver.relaxation.momentum" and i.stage == "solve" for i in errs), errs)
        case["solver"]["relaxation"]["momentum"] = 0.0
        self.assertTrue(levels(issues_of(case), "error"))

    def test_laminar_high_re_warning(self):
        case = template("channel")
        case["boundaries"]["xmin"]["speed"] = 50.0
        re = reynolds_estimate(case)[0]
        self.assertAlmostEqual(re, 68458, delta=100)
        iss = issues_of(case)
        self.assertEqual(levels(iss, "error"), [])
        warns = levels(iss, "warning")
        self.assertTrue(any(i.field == "model.turbulence" for i in warns), warns)
        # turbulent model removes that warning
        case["model"]["turbulence"] = "k-omega-sst"
        self.assertFalse(any(i.field == "model.turbulence" for i in issues_of(case)))

    def test_low_re_no_turbulence_warning(self):
        self.assertFalse(any(i.field == "model.turbulence" for i in issues_of(template("channel"))))

    def test_other_errors(self):
        case = template("cavity")
        case["geometry"]["size"] = [1.0]
        self.assertTrue(levels(issues_of(case), "error"))
        case = template("cavity")
        case["mesh"]["cells"] = [1, 10]
        self.assertTrue(any(i.field == "mesh.cells" for i in levels(issues_of(case), "error")))
        case = template("cavity")
        case["solver"]["algorithm"] = "PISO"
        self.assertTrue(any(i.field == "solver.algorithm" for i in levels(issues_of(case), "error")))
        case = template("cavity")
        case["solver"]["scheme"] = "quick"
        self.assertTrue(any(i.field == "solver.scheme" for i in levels(issues_of(case), "error")))
        case = template("cavity")
        case["boundaries"]["xmin"] = {"type": "inlet"}
        self.assertTrue(any(i.field == "boundaries.xmin" for i in levels(issues_of(case), "error")))
        case = template("block")
        case["geometry"]["obstacles"][0]["max"] = [0.05, 0.06]  # max x < min x
        self.assertTrue(any(i.field == "geometry.obstacles[0]" for i in levels(issues_of(case), "error")))


if __name__ == "__main__":
    unittest.main(verbosity=2)
