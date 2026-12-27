"""Project / system / stage-link model (physforge.core.workflow)."""
import copy
import csv
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

APP_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if APP_DIR not in sys.path:
    sys.path.insert(0, APP_DIR)

from physforge.core import workflow as wf  # noqa: E402
from physforge.core.batch import run_batch  # noqa: E402
from physforge.core.registry import get_module  # noqa: E402
from physforge.core.workflow import Project  # noqa: E402
from physforge.physics.cfd.module import template_cases  # noqa: E402


def tiny_cavity(name="tiny", n=8, iters=15):
    case = copy.deepcopy(template_cases()["cavity"][1])
    case["name"] = name
    case["mesh"]["cells"] = [n, n]
    case["solver"]["max_iterations"] = iters
    return case


def tiny_channel(name="chan"):
    case = copy.deepcopy(template_cases()["channel"][1])
    case["name"] = name
    case["mesh"]["cells"] = [10, 6]
    case["solver"]["max_iterations"] = 10
    return case


class Linking(unittest.TestCase):
    def setUp(self):
        self.p = Project("test")
        self.a = self.p.add_system("cfd", tiny_cavity("a"))
        self.b = self.p.add_system("cfd", tiny_channel("b"))

    def test_ids_and_titles(self):
        self.assertEqual((self.a.id, self.b.id), ("A", "B"))
        self.assertEqual(self.a.title, "a")
        self.assertEqual(self.a.case["physics"], "cfd")

    def test_link_mesh_also_links_geometry(self):
        linked = self.p.link(self.b.id, "mesh", self.a.id)
        self.assertEqual(linked, ["geometry", "mesh"])
        self.assertEqual(self.b.links, {"geometry": "A", "mesh": "A"})
        eff = self.p.effective_case(self.b)
        self.assertEqual(eff["geometry"], self.a.case["geometry"])
        self.assertEqual(eff["mesh"], self.a.case["mesh"])
        # sections of unlinked stages stay B's own
        self.assertEqual(eff["boundaries"], self.b.case["boundaries"])
        self.assertEqual(eff["material"], self.b.case["material"])

    def test_editing_source_geometry_changes_target(self):
        self.p.link(self.b.id, "mesh", self.a.id)
        own_before = copy.deepcopy(self.b.case["geometry"])
        self.p.update_case(self.a, {"geometry": {"size": [2.0, 0.5]}})
        self.assertEqual(self.p.effective_case(self.b)["geometry"]["size"], [2.0, 0.5])
        self.assertEqual(self.b.case["geometry"], own_before)  # B's own copy untouched

    def test_editing_linked_section_through_target_edits_owner(self):
        self.p.link(self.b.id, "geometry", self.a.id)
        self.assertIs(self.p.section_owner(self.b, "geometry"), self.a)
        self.p.update_case(self.b, {"geometry": {"size": [3.0, 1.0]}})
        self.assertEqual(self.a.case["geometry"]["size"], [3.0, 1.0])
        self.assertEqual(self.p.effective_case(self.b)["geometry"]["size"], [3.0, 1.0])
        # an unlinked section is written to B itself
        self.p.update_case(self.b, {"material": {"viscosity": 0.5}})
        self.assertEqual(self.b.case["material"]["viscosity"], 0.5)
        self.assertNotEqual(self.a.case["material"]["viscosity"], 0.5)

    def test_unlink_materializes(self):
        self.p.link(self.b.id, "mesh", self.a.id)
        self.p.update_case(self.a, {"geometry": {"size": [2.0, 0.5]}, "mesh": {"cells": [9, 7]}})
        self.p.unlink(self.b.id, "geometry")  # also removes the later "mesh" link
        self.assertEqual(self.b.links, {})
        self.assertEqual(self.b.case["geometry"]["size"], [2.0, 0.5])
        self.assertEqual(self.b.case["mesh"]["cells"], [9, 7])
        # independent afterwards
        self.p.update_case(self.a, {"geometry": {"size": [5.0, 5.0]}})
        self.assertEqual(self.p.effective_case(self.b)["geometry"]["size"], [2.0, 0.5])

    def test_unlink_later_stage_keeps_earlier_link(self):
        self.p.link(self.b.id, "mesh", self.a.id)
        self.p.unlink(self.b.id, "mesh")
        self.assertEqual(self.b.links, {"geometry": "A"})
        self.assertEqual(self.b.case["mesh"], self.a.case["mesh"])

    def test_can_link_refuses_self_and_cycles(self):
        ok, why = self.p.can_link(self.a.id, "geometry", self.a.id)
        self.assertFalse(ok)
        self.assertTrue(why)
        self.p.link(self.b.id, "mesh", self.a.id)
        ok, why = self.p.can_link(self.a.id, "geometry", self.b.id)
        self.assertFalse(ok)
        self.assertTrue(why)
        with self.assertRaises(ValueError):
            self.p.link(self.a.id, "geometry", self.b.id)
        # indirect cycle C -> B -> A, then A -> C
        c = self.p.add_system("cfd", tiny_cavity("c"))
        self.p.link(c.id, "geometry", self.b.id)
        self.assertFalse(self.p.can_link(self.a.id, "geometry", c.id)[0])
        # a legal link is accepted
        self.assertTrue(self.p.can_link(c.id, "setup", self.a.id)[0])

    def test_results_stage_not_linkable(self):
        ok, _ = self.p.can_link(self.b.id, "results", self.a.id)
        self.assertFalse(ok)

    def test_link_setup_chains_all_earlier_stages(self):
        linked = self.p.link(self.b.id, "setup", self.a.id)
        self.assertEqual(linked, ["geometry", "mesh", "setup"])
        eff = self.p.effective_case(self.b)
        for sec in ("geometry", "mesh", "material", "model", "boundaries", "initial"):
            self.assertEqual(eff[sec], self.a.case[sec], sec)
        self.assertEqual(eff["solver"], self.b.case["solver"])

    def test_remove_source_materializes_dependants(self):
        self.p.link(self.b.id, "mesh", self.a.id)
        geo = copy.deepcopy(self.a.case["geometry"])
        self.p.remove_system(self.a.id)
        self.assertEqual([s.id for s in self.p.systems], ["B"])
        self.assertEqual(self.b.links, {})
        self.assertEqual(self.b.case["geometry"], geo)

    def test_duplicate_uses_effective_case(self):
        self.p.link(self.b.id, "geometry", self.a.id)
        d = self.p.duplicate(self.b.id)
        self.assertEqual(d.links, {})
        self.assertEqual(d.case["geometry"], self.a.case["geometry"])
        self.assertEqual(d.case["boundaries"], self.b.case["boundaries"])

    def test_json_round_trip(self):
        self.p.link(self.b.id, "mesh", self.a.id)
        data = json.loads(json.dumps(self.p.to_json()))
        self.assertEqual(data["format"], "physforge.project")
        q = Project.from_json(data)
        self.assertEqual([s.id for s in q.systems], ["A", "B"])
        self.assertEqual(q.get("B").links, {"geometry": "A", "mesh": "A"})
        self.assertEqual(q.effective_case(q.get("B")), self.p.effective_case(self.b))
        with self.assertRaises(ValueError):
            Project.from_json({"format": "something.else"})


class Statuses(unittest.TestCase):
    def setUp(self):
        self.p = Project()
        self.s = self.p.add_system("cfd", tiny_cavity("s"))

    def test_lifecycle(self):
        st = self.p.statuses(self.s)
        self.assertEqual(st["geometry"], wf.DONE)
        self.assertEqual(st["mesh"], wf.READY)
        self.assertEqual(st["setup"], wf.DONE)
        self.assertEqual(st["solve"], wf.READY)
        self.assertEqual(st["results"], wf.NEEDS_INPUT)

        res = self.p.solve(self.s)
        self.assertIsNotNone(res)
        self.assertFalse(self.s.running)
        st = self.p.statuses(self.s)
        self.assertIn(st["solve"], (wf.DONE, wf.WARNING))
        self.assertEqual(st["solve"], wf.DONE if res.converged else wf.WARNING)
        self.assertEqual(st["mesh"], wf.DONE)  # solve builds the mesh
        self.assertEqual(st["results"], wf.DONE)

        self.p.update_case(self.s, {"material": {"viscosity": 0.02}})
        st = self.p.statuses(self.s)
        self.assertEqual(st["solve"], wf.OUTDATED)
        self.assertEqual(st["results"], wf.OUTDATED)
        self.assertEqual(st["mesh"], wf.DONE)  # material does not affect the mesh

        self.p.update_case(self.s, {"mesh": {"cells": [10, 10]}})
        self.assertEqual(self.p.statuses(self.s)["mesh"], wf.OUTDATED)

    def test_solver_settings_make_result_outdated(self):
        self.p.solve(self.s)
        self.p.update_case(self.s, {"solver": {"max_iterations": 16}})
        self.assertEqual(self.p.statuses(self.s)["solve"], wf.OUTDATED)

    def test_output_section_does_not_outdate(self):
        self.p.solve(self.s)
        before = self.p.statuses(self.s)["solve"]
        self.p.update_case(self.s, {"output": {"formats": ["json"]}})
        self.assertEqual(self.p.statuses(self.s)["solve"], before)

    def test_errors_block_later_stages(self):
        self.p.update_case(self.s, {"mesh": {"cells": [1, 8]}})
        st = self.p.statuses(self.s)
        self.assertEqual(st["geometry"], wf.DONE)
        self.assertEqual(st["mesh"], wf.NEEDS_INPUT)
        self.assertEqual(st["setup"], wf.NEEDS_INPUT)
        self.assertEqual(st["solve"], wf.NEEDS_INPUT)

    def test_linked_source_edit_outdates_target_result(self):
        t = self.p.add_system("cfd", tiny_cavity("t"))
        self.p.link(t.id, "mesh", self.s.id)
        self.p.solve(t)
        self.assertIn(self.p.statuses(t)["solve"], (wf.DONE, wf.WARNING))
        self.p.update_case(self.s, {"geometry": {"size": [1.0, 2.0]}})
        st = self.p.statuses(t)
        self.assertEqual(st["mesh"], wf.OUTDATED)
        self.assertEqual(st["solve"], wf.OUTDATED)

    def test_every_stage_of_a_structure_and_a_motion_is_watched(self):
        for physics, template, change, stage in (
                ("mechanical", "cantilever", {"loads": {"extra": {"type": "gravity", "vector": [0.0, 0.0, -1.0]}}}, "solve"),
                ("mechanical", "cantilever", {"material": {"young": 1.0e9}}, "solve"),
                ("motion", "pendulum", {"joint": {"hinge": {"damping": 0.02}}}, "solve"),
                ("motion", "pendulum", {"duration": 0.3}, "solve")):
            with self.subTest(physics=physics, change=change):
                case = copy.deepcopy(get_module(physics).templates()[template][1])
                if physics == "motion":
                    case["duration"] = 0.2
                s = self.p.add_system(physics, case)
                self.p.solve(s)
                self.assertIn(self.p.statuses(s)[stage], (wf.DONE, wf.WARNING))
                self.p.update_case(s, change)
                self.assertEqual(self.p.statuses(s)[stage], wf.OUTDATED)

    def test_a_batch_lists_the_numbers_of_every_physics(self):
        beam = copy.deepcopy(get_module("mechanical").templates()["cantilever"][1])
        beam["analysis"] = {"static": True, "modes": 1, "response": None}
        swing = copy.deepcopy(get_module("motion").templates()["pendulum"][1])
        swing["duration"] = 0.1
        with tempfile.TemporaryDirectory() as d:
            run_batch([("beam", beam), ("swing", swing), ("flow", tiny_cavity())], d)
            with open(os.path.join(d, "batch_summary.csv"), encoding="utf-8", newline="") as fh:
                beam, swing, flow = csv.DictReader(fh)
        self.assertGreater(float(beam["max_displacement"]), 0)
        self.assertGreater(float(beam["frequency_1"]), 0)
        self.assertLess(float(swing["final.q.hinge"]), 1.0)
        self.assertEqual((flow["max_displacement"], swing["max_speed"]), ("", ""))
        self.assertGreater(float(flow["max_speed"]), 0)

    def test_stages_of_different_physics_are_not_linked(self):
        s = self.p.add_system("mechanical", copy.deepcopy(get_module("mechanical").templates()["cantilever"][1]))
        for stage in wf.LINKABLE:
            self.assertFalse(self.p.can_link(s.id, stage, self.s.id)[0])
            self.assertFalse(self.p.can_link(self.s.id, stage, s.id)[0])

    def test_validation_errors_block_solve(self):
        self.s.case["solver"]["algorithm"] = "PISO"  # solve-stage error
        st = self.p.statuses(self.s)
        self.assertEqual(st["setup"], wf.DONE)
        self.assertEqual(st["solve"], wf.NEEDS_INPUT)
        self.s.case["solver"]["algorithm"] = "SIMPLEC"
        self.s.case["material"]["viscosity"] = -1.0  # setup-stage error
        st = self.p.statuses(self.s)
        self.assertEqual(st["setup"], wf.NEEDS_INPUT)
        self.assertEqual(st["solve"], wf.NEEDS_INPUT)

    def test_exception_in_solve_reports_failed(self):
        self.assertEqual(self.p.statuses(self.s)["solve"], wf.READY)
        with mock.patch("physforge.physics.cfd.module.FlowSolver.run", side_effect=ValueError("solver stopped")):
            with self.assertRaises(ValueError):
                self.p.solve(self.s)
        self.assertFalse(self.s.running)
        self.assertTrue(self.s.error)
        self.assertEqual(self.p.statuses(self.s)["solve"], wf.FAILED)

    def test_obstacle_filling_the_whole_box_is_a_validation_error(self):
        self.s.case["geometry"]["obstacles"] = [{"type": "box", "min": [0.0, 0.0], "max": [1.0, 1.0]}]
        self.assertEqual(self.p.statuses(self.s)["solve"], wf.NEEDS_INPUT)
        with self.assertRaises(ValueError):
            self.p.solve(self.s)


if __name__ == "__main__":
    unittest.main(verbosity=2)
