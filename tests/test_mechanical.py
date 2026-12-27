"""Linear elasticity against beams, plates and masses with a known answer; loads from the flow; stiffness from tests."""
import copy
import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from physforge.core import identify
from physforge.core.case import CaseError, get_path, load_case, save_case
from physforge.core.registry import get_module
from physforge.physics.cfd import module as _cfd  # noqa: F401 (registers it)
from physforge.physics.mechanical import linear, mesher
from physforge.physics.mechanical.module import template_cases
from physforge.physics.mechanical.structure import Structure, Vibration, mises

NETGEN = mesher.netgen_available()
E, NU, RHO = 70e9, 0.3, 2700.0
L, B, H = 0.2, 0.02, 0.01                                   # a beam along x
AREA, IY = B * H, B * H ** 3 / 12
FIRST = 1.8751 ** 2 / 2 / np.pi * np.sqrt(E * IY / (RHO * AREA * L ** 4))      # first bending mode of a clamped beam


def beam(cells=(20, 2, 2), **sections):
    return {"physics": "mechanical", "geometry": {"type": "box", "size": [L, B, H]}, "mesh": {"cells": list(cells)},
            "material": {"young": E, "poisson": NU, "density": RHO}, "supports": {"root": {"on": "xmin"}}, **sections}


def tip_of(s, u):
    return s.at(s.locate([L, B / 2, H / 2]), u.reshape(-1, 3))


class KnownAnswers(unittest.TestCase):
    def test_clamped_beam_bends_as_beam_theory_says(self):
        s = Structure(beam((40, 4, 4), loads={"tip": {"on": "xmax", "type": "force", "vector": [0, 0, -20]}}))
        u, reactions, loads = s.static()
        shear = 20 * L / (5 / 6 * AREA * E / 2 / (1 + NU))
        self.assertAlmostEqual(tip_of(s, u)[2] / -(20 * L ** 3 / 3 / E / IY + shear), 1, delta=0.01)
        np.testing.assert_allclose(reactions["root"], [0, 0, 20], atol=1e-6)
        np.testing.assert_allclose(loads["tip"], [0, 0, -20], atol=1e-9)
        sigma, strain, error = s.stress(u)
        middle = s.locate([L / 2, B / 2, H])
        self.assertAlmostEqual(s.at(middle, sigma)[0] / (20 * L / 2 * H / 2 / IY), 1, delta=0.01)
        self.assertAlmostEqual(s.at(middle, strain)[1] / s.at(middle, strain)[0], -NU, delta=0.02)
        self.assertLess(error, 0.06)

    def test_moment_and_force_at_a_distance(self):
        far = Structure(beam(loads={"t": {"on": "xmax", "type": "force", "vector": [0, 0, -5], "at": [L + 0.1, B / 2, H / 2]}})).static()[0]
        both = Structure(beam(loads={"t": {"on": "xmax", "type": "force", "vector": [0, 0, -5]},
                                     "m": {"on": "xmax", "type": "moment", "vector": [0, 0.5, 0]}})).static()[0]
        np.testing.assert_allclose(far, both, atol=1e-9 * np.abs(far).max())
        s = Structure(beam((40, 4, 4), loads={"m": {"on": "xmax", "type": "moment", "vector": [0, 0.5, 0]}}))
        self.assertAlmostEqual(tip_of(s, s.static()[0])[2] / (-0.5 * L ** 2 / 2 / E / IY), 1, delta=0.01)

    def test_own_weight_and_given_displacement(self):
        s = Structure(beam((40, 4, 4), loads={"w": {"type": "gravity", "vector": [0, 0, -9.81]}}))
        u, reactions, _ = s.static()
        q = RHO * AREA * 9.81
        self.assertAlmostEqual(tip_of(s, u)[2] / (-q * L ** 4 / 8 / E / IY), 1, delta=0.01)
        self.assertAlmostEqual(reactions["root"][2], q * L, places=8)
        s = Structure(beam(supports={"a": {"on": "xmin", "axes": "x"}, "b": {"on": "xmax", "type": "displacement", "value": {"x": 1e-4}},
                                     "c": {"on": "ymin", "axes": "y"}, "d": {"on": "zmin", "axes": "z"}}))
        u, reactions, _ = s.static()                        # a plain pull: exact
        self.assertAlmostEqual(reactions["b"][0] / (E * AREA * 1e-4 / L), 1, places=9)
        np.testing.assert_allclose(s.stress(u)[0][:, 0], E * 1e-4 / L, rtol=1e-8)

    def test_natural_frequencies(self):
        s = Structure(beam((40, 4, 4)))
        f, V, free = s.modes(3)
        self.assertEqual(free, 0)
        self.assertAlmostEqual(f[0] / FIRST, 1, delta=0.01)
        np.testing.assert_allclose(V.T @ s.times_mass(V), np.eye(3), atol=1e-8)
        s = Structure(beam((40, 4, 4), supports={}))        # free in space
        f, V, free = s.modes(2)
        self.assertEqual(free, 6)
        self.assertAlmostEqual(f[0] / (FIRST * (4.7300 / 1.8751) ** 2), 1, delta=0.01)

    def test_block_on_springs(self):
        c = beam((4, 1, 1), supports={"feet": {"on": "zmin", "type": "spring", "stiffness": [1e4, 2e4, 3e4]}},
                 loads={"w": {"type": "gravity", "vector": [0, 0, -9.81]}})
        s = Structure(c)
        m = RHO * AREA * L
        u, reactions, _ = s.static()
        self.assertAlmostEqual(tip_of(s, u)[2] / (-m * 9.81 / 3e4), 1, delta=1e-3)
        self.assertAlmostEqual(reactions["feet"][2], m * 9.81, places=7)
        up = np.sqrt(3e4 / m) / 2 / np.pi
        self.assertLess(np.min(np.abs(s.modes(6)[0] / up - 1)), 1e-3)

    def test_attached_mass_far_from_the_face(self):
        m, d = 0.5, 0.05
        c = beam((40, 4, 4), masses={"camera": {"on": "xmax", "mass": m, "at": [L + d, B / 2, H / 2], "inertia": [0, 1e-4, 0]}})
        s = Structure(c)
        k = E * IY * np.array([[12 / L ** 3, 6 / L ** 2], [6 / L ** 2, 4 / L]])       # tip deflection z and slope of a beam (dz/dx)
        M = np.array([[m, m * d], [m * d, 1e-4 + m * d * d]]) + RHO * AREA * L / 420 * np.array([[156, 22 * L], [22 * L, 4 * L * L]])
        k[0, 1] = k[1, 0] = -k[0, 1]
        M[0, 1] = M[1, 0] = m * d - RHO * AREA * L / 420 * 22 * L
        w = np.sqrt(np.linalg.eigvals(np.linalg.solve(M, k)).real.min())
        self.assertAlmostEqual(s.modes(1)[0][0] / (w / 2 / np.pi), 1, delta=0.01)
        p = s.mass_properties()
        self.assertAlmostEqual(p["mass"], m + RHO * AREA * L)
        self.assertAlmostEqual(p["center"][0], (m * (L + d) + RHO * AREA * L * L / 2) / p["mass"])
        beam_i = RHO * AREA * L * (L ** 2 + H ** 2) / 12
        apart = m * RHO * AREA * L / p["mass"] * (L / 2 + d) ** 2
        self.assertAlmostEqual(p["inertia"][1][1], beam_i + 1e-4 + apart)

    def test_stiffness_between_attachments(self):
        s = Structure(beam((40, 4, 4), supports={}, interfaces={"a": {"on": "xmin"}, "b": {"on": "xmax"}}))
        r = s.attachments()
        K, M, C = np.array(r["stiffness"]), np.array(r["mass"]), np.array(r["between"]["b"]["flexibility"])
        self.assertAlmostEqual(C[0, 0] / (L / E / AREA), 1, delta=0.01)
        self.assertAlmostEqual(C[2, 2] / (L ** 3 / 3 / E / IY + L / (5 / 6 * AREA * E / 2 / (1 + NU))), 1, delta=0.015)
        self.assertAlmostEqual(C[4, 4] / (L / E / IY), 1, delta=0.015)
        self.assertAlmostEqual(C[2, 4] / (-L ** 2 / 2 / E / IY), 1, delta=0.015)
        R = np.vstack([linear.rigid(np.array([p])) for p in ([0, B / 2, H / 2], [L, B / 2, H / 2])])     # moves both ends as one body
        T = np.zeros((12, 6))
        for i in range(2):
            T[6 * i: 6 * i + 3], T[6 * i + 3: 6 * i + 6, 3:] = R[3 * i: 3 * i + 3], np.eye(3)
        self.assertLess(np.abs(K @ T).max(), 1e-6 * np.abs(K).max())
        total = T.T @ M @ T
        self.assertAlmostEqual(total[0, 0] / (RHO * AREA * L), 1, places=9)
        self.assertAlmostEqual(total[4, 4] / (RHO * AREA * L * (L ** 2 + H ** 2) / 3), 1, places=6)

    def test_shaking_the_base(self):
        c = beam((20, 2, 2), masses={"m": {"on": "xmax", "mass": 10.0}}, damping={"ratio": 0.03})
        s = Structure(c)
        f, V, _ = s.modes(8)
        v = Vibration(s, f, V, {"type": "base", "axis": "z"})
        r = np.array([0.02, 0.5, 1.0, 1.5])
        T = np.abs(v.at(s.locate([L, B / 2, H / 2]), "z", r * f[0]))
        one = np.abs(1 + r ** 2 / (1 - r ** 2 + 2j * 0.03 * r))       # one mass on a spring, damping of the mode
        np.testing.assert_allclose(T, one, rtol=0.01)
        c["loads"] = {"push": {"on": "xmax", "type": "force", "vector": [0, 0, 1]}}
        s = Structure(c)
        v = Vibration(s, f, V, {"type": "force"})           # very slowly shaken: the static answer
        place = s.locate([L, B / 2, H / 2])
        self.assertAlmostEqual(abs(v.at(place, "z", 1e-3)[0]) / s.at(place, s.static()[0].reshape(-1, 3))[2], 1, places=6)

    def test_answers_converge_with_the_mesh(self):
        """Without Poisson's ratio the clamped end is smooth: errors of the energy fall with the fourth power."""
        def energy(n):
            c = beam((4 * n, n, n), loads={"p": {"on": "zmax", "type": "pressure", "pressure": 1e4}})
            c["material"]["poisson"], c["geometry"]["size"] = 0.0, [0.04, 0.01, 0.01]
            s = Structure(c)
            u = s.static()[0]
            return u @ (s.K @ u)
        e = [energy(n) for n in (1, 2, 4, 8)]
        self.assertTrue(e[0] < e[1] < e[2] < e[3])          # a mesh is always a little too stiff
        self.assertGreater((e[1] - e[0]) / (e[2] - e[1]), 5)
        self.assertGreater((e[2] - e[1]) / (e[3] - e[2]), 5)

    def test_both_solvers_agree(self):
        s = Structure(beam((16, 3, 3), loads={"t": {"on": "xmax", "type": "force", "vector": [1, 2, 3]}}))
        u, f = s.static()[0], s.modes(4)[0]
        s._solver = linear.Solver(s.K, s.body.x, s.fixed, direct=0)
        self.assertIsNone(s._solver.lu)
        np.testing.assert_allclose(s.static()[0], u, atol=1e-7 * np.abs(u).max())
        self.assertLess(s._solver.iterations, 120)
        np.testing.assert_allclose(s.modes(4)[0], f, rtol=1e-6)


@unittest.skipUnless(NETGEN, "netgen not installed")
class CadShapes(unittest.TestCase):
    def solids(self, *solids, **mesh):
        return {"physics": "mechanical", "geometry": {"type": "solids", "solids": list(solids)}, "mesh": mesh, "material": {"young": E, "poisson": NU, "density": RHO}}

    def test_patch(self):
        """Any uniform strain is reproduced exactly on an irregular mesh; almost so where elements are curved."""
        block = {"type": "box", "min": [0, 0, 0], "max": [0.03, 0.02, 0.02]}
        for cut, volume, close in (({"type": "box", "op": "cut", "min": [0.01, 0.005, 0.005], "max": [0.02, 0.015, 0.015]}, 1e-6, 1e-10),
                                   ({"type": "sphere", "op": "cut", "center": [0.015, 0.01, 0.01], "radius": 0.005}, 4 / 3 * np.pi * 0.005 ** 3, 1e-4)):
            s = Structure(self.solids(block, cut))
            G = 1e-3 * np.array([[1.0, 0.3, -0.2], [0.5, -0.7, 0.4], [0.1, 0.6, 0.8]])
            exact = (s.body.x @ G.T).ravel()
            outer = np.unique(s.body.tri)
            self.assertGreater(s.n - len(outer), 100)       # there is an inside to be solved for
            s.fixed[(3 * outer[:, None] + np.arange(3)).ravel()] = True
            s.given = np.where(s.fixed, exact, 0.0)
            u = s.static()[0]
            np.testing.assert_allclose(u, exact, atol=close * np.abs(exact).max())
            lam, mu = E * NU / (1 + NU) / (1 - 2 * NU), E / 2 / (1 + NU)
            e = (G + G.T) / 2
            S = lam * np.trace(e) * np.eye(3) + 2 * mu * e
            want = [S[0, 0], S[1, 1], S[2, 2], S[0, 1], S[1, 2], S[2, 0]]
            np.testing.assert_allclose(s.stress(u)[0], np.tile(want, (s.n, 1)), atol=10 * close * np.abs(want).max())
            self.assertAlmostEqual(s.body.volume.sum() / (0.03 * 0.02 * 0.02 - volume), 1, delta=2e-3)

    def test_stress_beside_a_hole(self):
        c = copy.deepcopy(template_cases()["plate_with_hole"][1])
        r = get_module("mechanical").solve(c)
        q = 1 - 0.01 / 0.05                                 # Peterson's curve for a hole in a pulled strip
        factor = 2 + 0.284 * q - 0.6 * q ** 2 + 1.32 * q ** 3
        self.assertAlmostEqual(r.von_mises.max() / (1000 / (0.04 * 0.002)) / factor, 1, delta=0.03)

    def test_step_stl_and_parts(self):
        from concurrent.futures import ProcessPoolExecutor
        from multiprocessing import get_context
        with tempfile.TemporaryDirectory() as d, ProcessPoolExecutor(1, get_context("spawn")) as pool:
            pool.submit(write_shapes, d).result()
            for name, volume, parts in (("beam.step", 20000, 1), ("two.step", 20000, 2), ("beam.stl", 20000, 1)):
                case = {"physics": "mechanical", "geometry": {"type": "file", "path": name, "unit": "mm"}, "mesh": {}, "material": {"young": E, "poisson": NU, "density": RHO},
                        "supports": {"r": {"on": {"plane": "x", "at": "min"}}}, "loads": {"t": {"on": {"plane": "x", "at": "max"}, "type": "force", "vector": [0, 0, -10]}}}
                s = Structure(load_case(save_case(case, Path(d) / "c.json")))         # the file is found beside the case
                self.assertAlmostEqual(s.body.volume.sum() * 1e9 / volume, 1, places=6, msg=name)
                self.assertEqual(len(s.body.parts), parts)
                self.assertAlmostEqual(tip_mm(s) / (10 * 0.1 ** 3 / 3 / E / (0.02 * 0.01 ** 3 / 12)), 1, delta=0.03, msg=name)
            soft = Structure({**case, "geometry": {**case["geometry"], "path": str(Path(d) / "two.step")}, "parts": {"1": {"young": E / 2}, "2": {"young": E / 2}}})
            self.assertAlmostEqual(tip_mm(soft) / tip_mm(Structure({**case, "geometry": {**case["geometry"], "path": str(Path(d) / "two.step")}})), 2, places=6)
            with self.assertRaisesRegex(CaseError, "조각 2개"):
                Structure({**case, "geometry": {**case["geometry"], "path": str(Path(d) / "apart.step")}}).static()
            text = (Path(d) / "beam.stl").read_text().split("endfacet")
            (Path(d) / "open.stl").write_text("endfacet".join(text[1:]))
            for bad, why in (("open.stl", "닫혀 있지 않습니다"), ("none.step", "없습니다")):
                with self.assertRaisesRegex(CaseError, why):
                    Structure({**case, "geometry": {**case["geometry"], "path": str(Path(d) / bad)}})

    def test_local_refinement_and_stop(self):
        c = self.solids({"type": "box", "min": [0, 0, 0], "max": [0.05, 0.02, 0.01]}, size=0.005)
        fine = copy.deepcopy(c)
        fine["mesh"]["refine"] = [{"box": [[0, 0, 0], [0.005, 0.02, 0.01]], "size": 0.001}]
        self.assertGreater(len(mesher.mesh_of(fine).tets), 3 * len(mesher.mesh_of(c).tets))
        c["mesh"]["size"] = 0.0049
        M = get_module("mechanical")
        r = M.solve(c, should_stop=lambda: True)
        self.assertTrue(r.stopped)
        self.assertIn("멈췄습니다", M.summarize(c, r)["message"])
        with tempfile.TemporaryDirectory() as d:                # nothing to write but the case
            self.assertEqual([p.name for p in M.export(c, r, d, name="s")], ["s.case.json"])


def tip_mm(s):
    u = s.static()[0].reshape(-1, 3)
    return -u[np.argmin(np.linalg.norm(s.body.x - [0.1, 0.01, 0.005], axis=1)), 2]


def write_shapes(folder):
    """In a process of its own, like everything that uses Netgen."""
    from netgen import occ
    from netgen.meshing import MeshingParameters

    def box(a, b):
        return occ.Box(occ.Pnt(a, 0, 0), occ.Pnt(b, 20, 10))
    one = box(0, 100)
    one.WriteStep(f"{folder}/beam.step")
    occ.Compound([box(0, 50), box(50, 100)]).WriteStep(f"{folder}/two.step")
    occ.Compound([box(0, 50), box(60, 100)]).WriteStep(f"{folder}/apart.step")
    occ.OCCGeometry(one).GenerateMesh(MeshingParameters(maxh=10)).Export(f"{folder}/beam.stl", "STL Format")


class FromTheFlow(unittest.TestCase):
    def test_pressure_and_shear_of_another_mesh_arrive_in_full(self):
        """A flow result on the top of the beam: cells coarser and finer than the beam's own."""
        with tempfile.TemporaryDirectory() as d:
            for n in ((7, 1), (90, 11)):
                x, y = ((np.arange(k) + 0.5) * w / k for k, w in zip(n, (L, B)))
                rows = [(a, b, H, L * B / n[0] / n[1], 0, 0, -1, 200 + 1000 * a, 30, 0, 0) for a in x for b in y]
                p = Path(d) / "flow.obstacles.csv"
                with p.open("w", newline="") as fh:
                    fh.write("# comment\n")
                    csv.writer(fh).writerows([["x", "y", "z", "area", "nx", "ny", "nz", "pressure", "tau_x", "tau_y", "tau_z"], *rows])
                s = Structure(beam((40, 4, 4), loads={"air": {"type": "flow", "file": str(p)}}))
                u, reactions, loads = s.static()
                force = [30 * L * B, 0, -(200 + 1000 * L / 2) * L * B]
                np.testing.assert_allclose(loads["air"], force, atol=1e-9)
                np.testing.assert_allclose(reactions["root"], np.negative(force), atol=1e-7)
                q0, q1 = 200 * B, 1000 * L * B              # beam: uniform load and one that grows towards the tip
                bend = q0 * L ** 4 / 8 + 11 * q1 * L ** 4 / 120
                self.assertAlmostEqual(tip_of(s, u)[2] / (-bend / E / IY), 1, delta=0.03)
                self.assertFalse(s.notes)
            s = Structure(beam(loads={"air": {"type": "flow", "file": str(p), "offset": [0, 0, 1.0]}}))
            s.static()
            self.assertIn("떨어져 있습니다", s.notes[0])

    def test_obstacle_of_a_flow_case(self):
        C = get_module("cfd")
        full = copy.deepcopy(C.templates()["duct3d"][1])
        full["name"], full["mesh"]["cells"], full["geometry"]["size"] = "duct", [12, 9, 9], [0.06, 0.03, 0.03]
        full["geometry"]["obstacles"] = [{"type": "box", "min": [0.02, 0.01, 0.0], "max": [0.03, 0.02, 0.02]}]
        self.assertFalse([i.message for i in C.validate(full) if i.level == "error"])
        r = C.solve(full)
        with tempfile.TemporaryDirectory() as d:
            files = [p.name for p in C.export(full, r, d, ("csv",))]
            self.assertIn("duct.obstacles.csv", files)
            total = C.summarize(full, r)["obstacles"]["force_total"]
            s = Structure({"physics": "mechanical", "geometry": {"type": "box", "origin": [0.02, 0.01, 0.0], "size": [0.01, 0.01, 0.02]}, "mesh": {"cells": [3, 3, 6]},
                           "material": {"young": 3e9, "poisson": 0.35, "density": 1240}, "supports": {"floor": {"on": "zmin"}},
                           "loads": {"air": {"type": "flow", "file": str(Path(d) / "duct.obstacles.csv")}}})
            u, reactions, loads = s.static()
        np.testing.assert_allclose(loads["air"], total, rtol=1e-6, atol=1e-9)
        self.assertGreater(u.reshape(-1, 3)[:, 0].max(), 0)


class Identification(unittest.TestCase):
    def test_stiffness_density_and_damping_from_a_beam_test(self):
        """Frequencies alone only know E / rho; a known mass on the tip separates them."""
        base = beam((16, 2, 1), masses={"weight": {"on": "xmax", "mass": 0.0}}, loads={"push": {"on": "xmax", "type": "force", "vector": [0, 0, 0]}},
                    probes={"tip": {"point": [L, B / 2, H / 2]}}, damping={"ratio": 0.02})
        true = {"material": {"young": 63e9, "poisson": NU, "density": 2850.0}, "damping": {"ratio": 0.011}}
        rng = np.random.default_rng(1)
        M = get_module("mechanical")

        def segment(name, mass, use):
            c = copy.deepcopy({**base, **true})
            c["masses"]["weight"]["mass"] = mass
            s = Structure(c)
            f, V, _ = s.modes(10)
            peak = abs(Vibration(s, f, V, {"type": "base", "axis": "z"}).at(s.probe("tip", "tip"), "z", f[0])[0])
            v = [{"quantity": "natural_frequency", "mode": i + 1, "value": f[i] * (1 + 1e-3 * rng.standard_normal()), "unit": "Hz", "sigma": 1e-3 * f[i]} for i in range(2)]
            v.append({"quantity": "response", "target": "tip", "axis": "z", "frequency": float(f[0]), "value": peak * (1 + 0.02 * rng.standard_normal()), "unit": "", "sigma": 0.02 * peak})
            return {"name": name, "use": use, "set": {"masses.weight.mass": mass}, "values": v}
        unknowns = [{"path": "material.young", "min": 40e9, "max": 100e9}, {"path": "material.density", "min": 2000, "max": 4000}, {"path": "damping.ratio", "min": 0.002, "max": 0.1}]
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)

            def run(segments, out):
                (d / "m.json").write_text(json.dumps({"format": "physforge.measurement", "format_version": "1.0", "name": "beam", "series": [], "segments": segments}))
                (d / "id.json").write_text(json.dumps({"format": "physforge.identify", "format_version": "1.0", "forward": {"type": "builtin", "case": base},
                                                       "measurements": ["m.json"], "unknowns": unknowns, "method": {"jobs": 4}}))
                doc = identify.run(d / "id.json", d / out)
                return doc, {p["path"]: p for p in doc["parameters"]}
            doc, p = run([segment(f"bare{i}", 0.0, "fit") for i in range(4)] + [segment("with", 0.2, "candidate")], "a")
            self.assertEqual(p["material.young"]["verdict"], "group")
            self.assertEqual(p["material.density"]["verdict"], "group")
            self.assertAlmostEqual(p["damping.ratio"]["value"], 0.011, delta=0.0006)
            self.assertIn("with", json.dumps(doc["next_experiments"], ensure_ascii=False))
            doc, p = run([segment(f"m{i}", 0.05 * i, "fit") for i in range(5)], "b")
            self.assertTrue(doc["accepted"], doc["rejected_because"])
            for path, value in (("material.young", 63e9), ("material.density", 2850.0), ("damping.ratio", 0.011)):
                self.assertEqual(p[path]["verdict"], "determined", p[path])
                self.assertAlmostEqual(p[path]["value"] / value, 1, delta=0.03 if path != "damping.ratio" else 0.05)
        self.assertIn("material.young", M.parameters(base))


class Cases(unittest.TestCase):
    def test_templates_run_and_export(self):
        M = get_module("mechanical")
        for name, (_, case) in M.templates().items():
            if case["geometry"]["type"] != "box" and not NETGEN:
                continue
            with self.subTest(name), tempfile.TemporaryDirectory() as d:
                self.assertFalse([i.message for i in M.validate(case) if i.level == "error"])
                r = M.solve(case)
                self.assertTrue(r.converged, r.message)
                files = {p.name.split(".", 1)[1]: p for p in M.export(case, r, d, ("json", "csv", "vtu"))}
                doc = json.loads(files["result.json"].read_text(encoding="utf-8"))
                self.assertEqual(doc["summary"]["elements"], len(r.body.tets))
                self.assertAlmostEqual(doc["summary"]["max_von_mises"], mises(r.stress).max())
                self.assertEqual(len(files["nodes.csv"].read_text().splitlines()), r.body.n + 1)
                self.assertIn("UnstructuredGrid", files["vtu"].read_text())
                for path in M.parameters(case):
                    self.assertIsInstance(get_path(case, path), (int, float), path)

    def test_wrong_input_is_named(self):
        M = get_module("mechanical")
        good = template_cases()["cantilever"][1]
        for path, value, why in (("material.young", -1, "탄성계수"), ("material.poisson", 0.5, "poisson"), ("geometry.size", [1, 0, 1], "size"), ("geometry.type", "ball", "type"),
                                 ("mesh.cells", [2, 2.5, 1], "cells"), ("damping.ratio", 1.2, "damping"), ("supports", {}, "받침")):
            c = copy.deepcopy(good)
            node = c
            *way, last = path.split(".")
            for k in way:
                node = node[k]
            node[last] = value
            self.assertTrue(any(why in i.message for i in M.validate(c) if i.level == "error"), path)
        for change, why in (({"supports": {"a": {"on": "left"}}}, "없는 면"), ({"supports": {"a": {"on": "xmin", "axes": "x"}}}, "받침이 부족"),
                            ({"loads": {"a": {"on": "xmax", "type": "push"}}}, "type"), ({"loads": {"a": {"on": {"plane": "x", "at": 0.05}, "type": "pressure", "pressure": 1}}}, "맞는 면이 없습니다"),
                            ({"probes": {"a": {"point": [9, 9, 9]}}}, "떨어진 자리"), ({"parts": {"7": {"young": 1e9}}}, "없는 부품")):
            with self.assertRaisesRegex(CaseError, why):
                M.solve({**copy.deepcopy(good), **change})


if __name__ == "__main__":
    unittest.main()
