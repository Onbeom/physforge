"""Shapes, CAD/mesh import and voxelisation."""
import math
import os
import struct
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.geometry import cadio, shapes  # noqa: E402
from physforge.physics.cfd.grid import Grid  # noqa: E402


def cube_tris(lo, hi):
    x0, y0, z0 = lo
    x1, y1, z1 = hi
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                  [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], float)
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return v[np.array(f)], v, f


def sphere_tris(r, n=24):
    th = np.linspace(0, np.pi, n + 1)
    ph = np.linspace(0, 2 * np.pi, 2 * n + 1)
    P = np.array([[r * np.sin(t) * np.cos(p), r * np.sin(t) * np.sin(p), r * np.cos(t)] for t in th for p in ph])
    idx = lambda i, j: i * (2 * n + 1) + j  # noqa: E731
    tris = []
    for i in range(n):
        for j in range(2 * n):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            tris += [(a, b, c), (a, c, d)]
    return P[np.array(tris)]


def write_binary_stl(path, tris):
    with open(path, "wb") as fh:
        fh.write(b"\0" * 80 + struct.pack("<I", len(tris)))
        for t in tris:
            fh.write(struct.pack("<3f", 0, 0, 0) + struct.pack("<9f", *np.asarray(t, float).ravel()) + b"\0\0")


def cell_area(grid, mask):
    v = grid.cell_volumes()
    return float(v[mask].sum())


class Shapes2D(unittest.TestCase):
    g = Grid([1.0, 1.0], [200, 200])

    def test_circle_area(self):
        m = shapes.voxelize(self.g, [{"type": "cylinder", "center": [0.5, 0.5], "radius": 0.2}])
        self.assertAlmostEqual(cell_area(self.g, m), math.pi * 0.04, delta=0.01 * math.pi * 0.04)

    def test_hole_and_rotation(self):
        box = {"type": "box", "min": [0.3, 0.3], "max": [0.7, 0.7]}
        hole = {"type": "cylinder", "center": [0.5, 0.5], "radius": 0.1, "mode": "hole"}
        m = shapes.voxelize(self.g, [box, hole])
        self.assertAlmostEqual(cell_area(self.g, m), 0.16 - math.pi * 0.01, delta=0.003)
        rot = dict(box, min=[-0.2, -0.2], max=[0.2, 0.2], transform={"rotate": 45, "translate": [0.5, 0.5]})
        m2 = shapes.voxelize(self.g, [rot])
        self.assertAlmostEqual(cell_area(self.g, m2), 0.16, delta=0.004)
        self.assertFalse(m2[int(0.5 * 200) + 37, 100 + 37])  # corner region of the unrotated box is free

    def test_naca_area_and_angle(self):
        pts = shapes.naca4("0012", 1.0, 200)
        poly_area = 0.5 * abs(np.dot(pts[:, 0], np.roll(pts[:, 1], 1)) - np.dot(pts[:, 1], np.roll(pts[:, 0], 1)))
        self.assertAlmostEqual(poly_area, 0.0822, delta=0.002)   # 0.685 t c^2
        g = Grid([2.0, 1.0], [400, 200])
        m = shapes.voxelize(g, [{"type": "naca", "code": "0012", "chord": 1.0, "position": [0.5, 0.5], "angle": 10}])
        self.assertAlmostEqual(cell_area(g, m), poly_area, delta=0.05 * poly_area)
        # nose up: the leading edge region is lower than the trailing edge region
        lo, hi = shapes.bounds({"type": "naca", "code": "0012", "chord": 1.0, "position": [0.5, 0.5], "angle": 10}, 2)
        self.assertLess(lo[1], 0.5 - 0.15)
        self.assertAlmostEqual(hi[0], 0.5 + math.cos(math.radians(10)), delta=0.01)

    def test_polygon_even_odd(self):
        outer = [[0.2, 0.2], [0.8, 0.2], [0.8, 0.8], [0.2, 0.8]]
        inner = [[0.4, 0.4], [0.6, 0.4], [0.6, 0.6], [0.4, 0.6]]
        m = shapes.voxelize(self.g, [{"type": "polygon", "loops": [outer, inner]}])
        self.assertAlmostEqual(cell_area(self.g, m), 0.36 - 0.04, delta=0.003)


class Meshes(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_stl_cube_matches_box(self):
        g = Grid([1.0, 1.0, 1.0], [20, 20, 20])
        tris, _, _ = cube_tris([200, 300, 400], [700, 800, 900])   # millimetres
        p = self.d / "cube.stl"
        write_binary_stl(p, tris)
        m = shapes.voxelize(g, [{"type": "file", "path": str(p), "unit": "mm"}])
        ref = shapes.voxelize(g, [{"type": "box", "min": [0.2, 0.3, 0.4], "max": [0.7, 0.8, 0.9]}])
        self.assertTrue(np.array_equal(m, ref))

    def test_sphere_volume_and_2d_section(self):
        tris = sphere_tris(300.0, 32) + 500.0
        p = self.d / "sphere.stl"
        write_binary_stl(p, tris)
        g = Grid([1.0, 1.0, 1.0], [40, 40, 40])
        m = shapes.voxelize(g, [{"type": "file", "path": str(p), "unit": "mm"}])
        self.assertAlmostEqual(cell_area(g, m), 4 / 3 * math.pi * 0.027, delta=0.05 * 4 / 3 * math.pi * 0.027)
        g2 = Grid([1.0, 1.0], [200, 200])
        m2 = shapes.voxelize(g2, [{"type": "file", "path": str(p), "unit": "mm", "section_z": 0.5}])
        self.assertAlmostEqual(cell_area(g2, m2), math.pi * 0.09, delta=0.02 * math.pi * 0.09)

    def test_text_formats_round_trip(self):
        tris, v, f = cube_tris([0, 0, 0], [10, 10, 10])
        (self.d / "c.obj").write_text("".join(f"v {a} {b} {c}\n" for a, b, c in v) +
                                      "".join(f"f {i + 1} {j + 1} {k + 1}\n" for i, j, k in f))
        (self.d / "c.off").write_text(f"OFF\n{len(v)} {len(f)} 0\n" + "".join(f"{a} {b} {c}\n" for a, b, c in v) +
                                      "".join(f"3 {i} {j} {k}\n" for i, j, k in f))
        (self.d / "c.ply").write_text("ply\nformat ascii 1.0\nelement vertex 8\nproperty float x\nproperty float y\n"
                                      "property float z\nelement face 12\nproperty list uchar int vertex_indices\n"
                                      "end_header\n" + "".join(f"{a} {b} {c}\n" for a, b, c in v) +
                                      "".join(f"3 {i} {j} {k}\n" for i, j, k in f))
        (self.d / "c_ascii.stl").write_text("solid c\n" + "".join(
            "facet normal 0 0 0\nouter loop\n" + "".join(f"vertex {a} {b} {c}\n" for a, b, c in t) +
            "endloop\nendfacet\n" for t in tris) + "endsolid c\n")
        model = ('<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
                 '<resources><object id="1" type="model"><mesh><vertices>' +
                 "".join(f'<vertex x="{a}" y="{b}" z="{c}"/>' for a, b, c in v) + "</vertices><triangles>" +
                 "".join(f'<triangle v1="{i}" v2="{j}" v3="{k}"/>' for i, j, k in f) +
                 "</triangles></mesh></object></resources></model>")
        with zipfile.ZipFile(self.d / "c.3mf", "w") as z:
            z.writestr("3D/3dmodel.model", model)
        for name in ("c.obj", "c.off", "c.ply", "c_ascii.stl", "c.3mf"):
            geo = cadio.load_geometry(self.d / name)
            self.assertEqual(geo["kind"], "mesh")
            self.assertEqual(len(geo["triangles"]), 12, name)
            self.assertAlmostEqual(float(np.ptp(geo["triangles"].reshape(-1, 3), axis=0).max()), 10.0, places=6)

    def test_airfoil_dat(self):
        pts = shapes.naca4("2412", 1.0, 60)
        (self.d / "af.dat").write_text("NACA 2412\n" + "".join(f" {x:.6f} {y:.6f}\n" for x, y in pts))
        geo = cadio.load_geometry(self.d / "af.dat")
        self.assertEqual(geo["kind"], "loops")
        self.assertEqual(len(geo["loops"][0]), len(pts))

    def test_unsupported_formats_explain(self):
        for ext in (".skp", ".f3d", ".sldprt", ".idw", ".3dm", ".xyz"):
            p = self.d / ("model" + ext)
            p.write_bytes(b"x")
            with self.assertRaises(cadio.GeometryImportError) as cm:
                cadio.load_geometry(p)
            self.assertIn("STEP", str(cm.exception))

    @unittest.skipUnless(__import__("importlib").util.find_spec("ezdxf"), "ezdxf not installed")
    def test_dxf_loops(self):
        import ezdxf
        doc = ezdxf.new()
        msp = doc.modelspace()
        msp.add_lwpolyline([(100, 100), (900, 100), (900, 900), (100, 900)], close=True)
        msp.add_circle((500, 500), 200)
        p = self.d / "d.dxf"
        doc.saveas(p)
        g = Grid([1.0, 1.0], [200, 200])
        m = shapes.voxelize(g, [{"type": "file", "path": str(p), "unit": "mm"}])
        self.assertAlmostEqual(cell_area(g, m), 0.64 - math.pi * 0.04, delta=0.01)

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_step_box(self):
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
        from OCP.gp import gp_Pnt
        from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
        shp = BRepPrimAPI_MakeBox(gp_Pnt(200, 300, 400), gp_Pnt(700, 800, 900)).Shape()
        w = STEPControl_Writer()
        w.Transfer(shp, STEPControl_AsIs)
        p = self.d / "box.step"
        w.Write(str(p))
        g = Grid([1.0, 1.0, 1.0], [20, 20, 20])
        m = shapes.voxelize(g, [{"type": "file", "path": str(p), "unit": "mm"}])
        ref = shapes.voxelize(g, [{"type": "box", "min": [0.2, 0.3, 0.4], "max": [0.7, 0.8, 0.9]}])
        self.assertTrue(np.array_equal(m, ref))


class FlowAroundShapes(unittest.TestCase):
    def test_cylinder_in_channel_runs_and_has_drag(self):
        from physforge.physics.cfd import post
        from physforge.physics.cfd.solver import FlowSolver
        case = {
            "geometry": {"size": [0.4, 0.1], "obstacles": [{"type": "cylinder", "center": [0.1, 0.05], "radius": 0.01}]},
            "mesh": {"cells": [80, 20]},
            "material": {"density": 998.2, "viscosity": 0.001},
            "boundaries": {"xmin": {"type": "velocity_inlet", "speed": 0.002}, "xmax": {"type": "pressure_outlet"},
                           "ymin": {"type": "symmetry"}, "ymax": {"type": "symmetry"}},
            "solver": {"algorithm": "SIMPLEC", "max_iterations": 400, "tolerance": 1e-5},
        }
        res = FlowSolver(case).run()
        self.assertTrue(np.isfinite(res.p).all())
        f = post.obstacle_forces(res)
        self.assertGreater(f["force_total"][0], 0.0)
        self.assertLess(abs(f["force_total"][1]), 0.2 * f["force_total"][0])


if __name__ == "__main__":
    unittest.main()
