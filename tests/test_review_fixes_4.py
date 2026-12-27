"""Regression tests for the fourth review (0.2.0): wall-function friction, CAD transforms,
DXF arcs, drawings in 3D, CFX units and wall heat, few CFX nodes, focus grading, inflow temperature."""
import base64
import json
import os
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest import mock

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.geometry import cadio, shapes  # noqa: E402
from physforge.interop import cfx  # noqa: E402
from physforge.physics.cfd import post  # noqa: E402
from physforge.physics.cfd.grid import Grid, focus_faces  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

HAS_EZDXF = __import__("importlib").util.find_spec("ezdxf") is not None
HAS_OCP = __import__("importlib").util.find_spec("OCP") is not None

CUBE_V = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], float)
CUBE_F = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                   [2, 3, 7], [2, 7, 6], [1, 2, 6], [1, 6, 5], [3, 0, 4], [3, 4, 7]])


class WallFunctionFriction(unittest.TestCase):
    def test_reported_friction_is_the_friction_in_the_momentum_equations(self):
        """Strongly graded mesh: post.wall_data must equal sum(mu_b A/(dy/2) (u - u_wall)) of the solver."""
        case = {
            "geometry": {"size": [3.0, 0.5]},
            "mesh": {"cells": [24, 6], "grading": [{"type": "one_sided", "ratio": 27.0}, {"type": "uniform"}]},
            "material": {"density": 1.0, "viscosity": 1e-4},
            "model": {"turbulence": "k-omega-sst", "wall_treatment": "automatic"},
            "boundaries": {"xmin": {"type": "velocity_inlet", "speed": 1.0}, "xmax": {"type": "pressure_outlet"},
                           "ymin": {"type": "wall"}, "ymax": {"type": "moving_wall", "velocity": [0.3, 0.0]}},
            "solver": {"algorithm": "SIMPLEC", "max_iterations": 40, "tolerance": 1e-12},
            "initial": {"velocity": [1.0, 0.0]},
        }
        s = FlowSolver(case)
        res = s.run()
        g = s.grid
        W = np.diff(np.concatenate([[g.xf[0][0]], g.xc[0], [g.xf[0][-1]]]))   # u-CV widths
        wd = post.wall_data(res)
        for side, layer, uw in (("ymin", 0, 0.0), ("ymax", -1, 0.3)):
            mu_b = s.wall_face_mu(side, 0)[:, 0]
            self.assertGreater(float(np.ptp(mu_b)), 0.0)   # wall functions really vary along the wall
            half = 0.5 * g.dx[1][layer]
            F = float((mu_b * W * (res.U[0][:, layer] - uw) / half).sum())
            self.assertAlmostEqual(wd[side]["force_viscous"][0] / F, 1.0, places=10)


class CADTransforms(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.d = Path(self._tmp.name)
        cadio._MEM.clear()

    def tearDown(self):
        self._tmp.cleanup()

    def test_gltf_node_hierarchy(self):
        pos = CUBE_V.astype("<f4").tobytes()
        idx = CUBE_F.astype("<u2").ravel().tobytes()
        buf = pos + idx
        s45 = float(np.sqrt(0.5))
        doc = {
            "asset": {"version": "2.0"},
            "buffers": [{"byteLength": len(buf),
                         "uri": "data:application/octet-stream;base64," + base64.b64encode(buf).decode()}],
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": len(pos)},
                            {"buffer": 0, "byteOffset": len(pos), "byteLength": len(idx)}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 8, "type": "VEC3"},
                          {"bufferView": 1, "componentType": 5123, "count": 36, "type": "SCALAR"}],
            "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
            "nodes": [{"translation": [1.0, 0.0, 0.0], "children": [1]},
                      {"mesh": 0, "scale": [2.0, 1.0, 1.0], "rotation": [0.0, 0.0, s45, s45]},
                      {"mesh": 0, "matrix": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 5, 1]}],
            "scenes": [{"nodes": [0, 2]}], "scene": 0,
        }
        p = self.d / "m.gltf"
        p.write_text(json.dumps(doc), encoding="utf-8")
        t = cadio.read_gltf(p) / 1000.0        # millimetres -> metres
        self.assertEqual(t.shape, (24, 3, 3))
        a, b = t[:12].reshape(-1, 3), t[12:].reshape(-1, 3)
        np.testing.assert_allclose(a.min(0), [0, 0, 0], atol=1e-6)    # x2 in x, 90 deg about z, +1 in x
        np.testing.assert_allclose(a.max(0), [1, 2, 1], atol=1e-6)
        np.testing.assert_allclose(b.min(0), [0, 0, 5], atol=1e-6)    # column-major matrix: +5 in z
        np.testing.assert_allclose(b.max(0), [1, 1, 6], atol=1e-6)

    def test_3mf_build_and_component_transforms(self):
        ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
        verts = "".join(f'<vertex x="{10 * x}" y="{10 * y}" z="{10 * z}"/>' for x, y, z in CUBE_V)
        tris = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in CUBE_F)
        model = (f'<?xml version="1.0"?><model unit="millimeter" xmlns="{ns}"><resources>'
                 f'<object id="1" type="model"><mesh><vertices>{verts}</vertices><triangles>{tris}</triangles></mesh></object>'
                 '<object id="2" type="model"><components>'
                 '<component objectid="1" transform="1 0 0 0 1 0 0 0 1 100 0 0"/></components></object>'
                 '</resources><build><item objectid="2" transform="2 0 0 0 1 0 0 0 1 0 50 0"/></build></model>')
        rels = ('<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
                'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        p = self.d / "m.3mf"
        with zipfile.ZipFile(p, "w") as z:
            z.writestr("_rels/.rels", rels)
            z.writestr("3D/3dmodel.model", model)
        t = cadio.read_3mf(p).reshape(-1, 3)
        np.testing.assert_allclose(t.min(0), [200, 50, 0])     # (p + 100 x) scaled 2 in x, then +50 y
        np.testing.assert_allclose(t.max(0), [220, 60, 10])

    @unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
    def test_dxf_bulges_are_arcs(self):
        import ezdxf
        doc = ezdxf.new()
        m = doc.modelspace()
        m.add_lwpolyline([(0, 0, 0, 0, 1), (2, 0, 0, 0, 1)], format="xyseb", close=True)    # circle r = 1
        m.add_lwpolyline([(10, 0), (12, 0, 0, 0, 1), (12, 2), (10, 2)], format="xyseb", close=True)
        p = self.d / "b.dxf"
        doc.saveas(p)
        loops = cadio.read_dxf(p)["loops"]
        self.assertEqual(len(loops), 2)

        def area(L):
            x, y = L[:, 0], L[:, 1]
            return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

        areas = sorted(area(L) for L in loops)
        self.assertAlmostEqual(areas[0], np.pi, delta=0.01 * np.pi)
        self.assertAlmostEqual(areas[1], 4 + np.pi / 2, delta=0.01 * (4 + np.pi / 2))

    def test_drawing_in_3d_follows_the_3d_transform(self):
        pts = [[0.0, 0.0], [0.4, 0.0], [0.4, 0.2], [0.0, 0.2]]
        p = self.d / "sq.csv"
        p.write_text("\n".join(f"{x},{y}" for x, y in pts), encoding="utf-8")
        tf = {"translate": [0.3, 0.6, 0.2], "rotate": [90.0, 0.0, 30.0]}
        g = Grid([1.0, 1.0, 1.0], [20, 20, 20])
        f = shapes.voxelize(g, [{"type": "file", "path": str(p), "unit": "m", "z": [0.0, 0.3], "transform": tf}])
        ref = shapes.voxelize(g, [{"type": "polygon", "points": pts, "z": [0.0, 0.3], "transform": tf}])
        self.assertGreater(int(ref.sum()), 50)
        self.assertTrue(np.array_equal(f, ref))
        lo, hi = shapes.bounds({"type": "file", "path": str(p), "unit": "m", "z": [0.0, 0.3], "transform": tf}, 3)
        lo2, hi2 = shapes.bounds({"type": "polygon", "points": pts, "z": [0.0, 0.3], "transform": tf}, 3)
        np.testing.assert_allclose(lo, lo2, atol=1e-12)
        np.testing.assert_allclose(hi, hi2, atol=1e-12)

    @unittest.skipUnless(HAS_OCP, "OpenCASCADE (OCP) not installed")
    def test_cache_failures_do_not_stop_import(self):
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
        from OCP.gp import gp_Pnt
        from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
        w = STEPControl_Writer()
        w.Transfer(BRepPrimAPI_MakeBox(gp_Pnt(0, 0, 0), gp_Pnt(10, 20, 30)).Shape(), STEPControl_AsIs)
        p = self.d / "box.step"
        w.Write(str(p))
        with mock.patch.object(cadio, "cache_dir", side_effect=PermissionError("read-only")):
            geo = cadio.load_geometry(p)
        self.assertGreater(len(geo["triangles"]), 0)
        cadio._MEM.clear()
        with mock.patch.object(cadio, "cache_dir", return_value=self.d), \
                mock.patch.object(cadio.np, "savez_compressed", side_effect=OSError("disk full")):
            geo = cadio.load_geometry(p)
        self.assertGreater(len(geo["triangles"]), 0)


class CFXUnitsAndWalls(unittest.TestCase):
    def test_units_become_si(self):
        cases = {"25 [C]": 298.15, "-25 [C]": 248.15, "68 [F]": 293.15, "300 [K]": 300.0, "10 [mm]": 0.01,
                 "2 [bar]": 2e5, "1 [atm]": 101325.0, "36 [km h^-1]": 10.0, "0.5 [W m^-1 C^-1]": 0.5,
                 "3 [kPa]": 3000.0, "1.5 [m s^-1]": 1.5, "2 [cm] * 3": 0.06, "1.2[kg m^-3]": 1.2}
        for text, want in cases.items():
            self.assertAlmostEqual(cfx.eval_cel(text, {}), want, places=9, msg=text)
        self.assertAlmostEqual(cfx.eval_cel("Tin", {"Tin": "20 [C]"}), 293.15, places=9)
        self.assertIsNone(cfx.eval_cel("4 [furlong]", {}))

    def _case(self):
        from physforge.physics.cfd.module import template_cases
        c = json.loads(json.dumps(template_cases()["heated_block"][1]))
        b = c["boundaries"]
        b["ymin"] = {"type": "wall", "thermal": {"type": "temperature", "temperature": 400.0}}
        b["ymax"] = {"type": "wall", "thermal": {"type": "convection", "h": 12.5, "t_inf": 280.0}}
        b["xmax"] = {"type": "pressure_outlet", "pressure": 3.0}
        return c

    def test_round_trip_keeps_every_side(self):
        src = self._case()
        back, notes = cfx.ccl_to_case(cfx.parse_ccl(cfx.case_to_ccl(src)))
        for side in ("xmin", "xmax", "ymin", "ymax"):
            self.assertEqual(back["boundaries"][side]["type"], src["boundaries"][side]["type"], side)
        self.assertEqual(back["boundaries"]["ymin"]["thermal"], {"type": "temperature", "temperature": 400.0})
        self.assertEqual(back["boundaries"]["ymax"]["thermal"], {"type": "convection", "h": 12.5, "t_inf": 280.0})
        self.assertAlmostEqual(back["boundaries"]["xmax"]["pressure"], 3.0)

    def test_unnamed_walls_keep_their_common_heat_condition(self):
        src = self._case()
        src["boundaries"]["ymax"] = {"type": "wall", "thermal": {"type": "temperature", "temperature": 400.0}}
        text = cfx.case_to_ccl(src)
        text = text.replace("BOUNDARY: ymin", "BOUNDARY: hot wall").replace("BOUNDARY: ymax", "BOUNDARY: top wall")
        text = text.replace("Fixed Temperature = 400.0 [K]", "Fixed Temperature = 126.85 [C]")
        back, _ = cfx.ccl_to_case(cfx.parse_ccl(text))
        for side in ("ymin", "ymax"):
            th = back["boundaries"][side]["thermal"]
            self.assertEqual(th["type"], "temperature")
            self.assertAlmostEqual(th["temperature"], 400.0, places=9)

    def test_few_nodes(self):
        cloud = {"xyz": np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
                 "vars": {"U": np.array([[1.0, 0, 0], [2.0, 0, 0], [3.0, 0, 0]]), "p": np.array([1.0, 2.0, 3.0])}}
        case, _ = cfx.ccl_to_case(cfx.parse_ccl(cfx.case_to_ccl(self._case())), extents=([0, 0, 0], [1, 1, 0.01]))
        case["mesh"]["cells"] = [4, 4]
        for k in (8, 1):
            res = cfx.cloud_to_result(cloud, case, k_neighbours=k)
            self.assertEqual(res.p.shape, (4, 4))
            self.assertTrue(np.isfinite(res.p).all())


class FocusGrading(unittest.TestCase):
    def test_cells_grow_away_from_the_zone(self):
        rng = np.random.default_rng(4)
        for _ in range(300):
            L = float(rng.uniform(0.5, 20))
            n = int(rng.integers(3, 120))
            a, b = sorted(rng.uniform(0, L, 2))
            g = float(rng.uniform(1.0, 1.5))
            f = focus_faces(L, n, a, b, g)
            d = np.diff(f)
            msg = f"L={L} n={n} a={a} b={b} g={g}"
            self.assertEqual(len(d), n, msg)
            self.assertTrue((d > 0).all(), msg)
            self.assertAlmostEqual(f[0], 0.0, msg=msg)
            self.assertAlmostEqual(f[-1], L, msg=msg)
            h = d.min()
            fine = np.flatnonzero(d <= h * (1 + 1e-9))
            i0, i1 = fine[0], fine[-1]
            self.assertTrue(np.allclose(d[i0:i1 + 1], h, rtol=1e-9), msg)       # one uniform zone
            self.assertTrue((np.diff(d[i1:]) >= -1e-12 * L).all(), msg)       # growing to the right
            self.assertTrue((np.diff(d[:i0 + 1][::-1]) >= -1e-12 * L).all(), msg)   # growing to the left
            if b - a > 0 and n >= 3:
                self.assertLessEqual(f[i0], a + 1e-9 * L, msg)                # the zone is covered
                self.assertGreaterEqual(f[i1 + 1], b - 1e-9 * L, msg)

    def test_typical_growth(self):
        d = np.diff(focus_faces(1.0, 40, 0.4, 0.6, 1.1))
        r = d[1:] / d[:-1]
        self.assertLess(max(r.max(), (1 / r).max()), 1.11)


class InflowTemperature(unittest.TestCase):
    def test_inlet_without_temperature_uses_the_initial_temperature(self):
        case = {
            "geometry": {"size": [2.0, 1.0]},
            "mesh": {"cells": [20, 10]},
            "material": {"density": 1.0, "viscosity": 0.05, "specific_heat": 1.0, "conductivity": 0.05},
            "model": {"energy": True},
            "boundaries": {"xmin": {"type": "velocity_inlet", "speed": 1.0}, "xmax": {"type": "pressure_outlet"},
                           "ymin": {"type": "wall", "thermal": {"type": "temperature", "temperature": 400.0}},
                           "ymax": {"type": "wall"}},
            "initial": {"temperature": 350.0},
            "solver": {"algorithm": "SIMPLEC", "max_iterations": 3000, "tolerance": 1e-9},
        }
        res = FlowSolver(case).run()
        from physforge.physics.cfd.energy import heat_summary
        h = heat_summary(res)
        Q = float((res.U[0][0, :] * res.grid.dx[1]).sum())
        self.assertAlmostEqual(h["enthalpy_outflow"]["xmin"] / (-350.0 * Q), 1.0, places=10)
        net = sum(h["enthalpy_outflow"].values()) + sum(h["conduction_outflow"].values())
        q_walls = sum(w["heat_rate"] for w in h["walls"].values())
        self.assertAlmostEqual(net / q_walls, 1.0, delta=2e-3)    # energy balance closes


if __name__ == "__main__":
    unittest.main()
