"""Regression tests for the review findings R19 and R20: small holes beside a wall, DXF block
references, hidden layers, mixed hatching, messages of an empty drawing."""
import math
import os
import sys
import tempfile
import time
import unittest
from importlib.util import find_spec
from pathlib import Path

import numpy as np

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, APP)

from physforge.geometry import cadio, dxf_occ  # noqa: E402
from physforge.geometry.shapes import points_in_loops  # noqa: E402

HAS_EZDXF = find_spec("ezdxf") is not None
HAS_OCP = find_spec("OCP") is not None
SQUARE = [(0, 0), (10, 0), (10, 10), (0, 10)]


def read(build, setup=None):
    import ezdxf
    doc = ezdxf.new()
    if setup:
        setup(doc)
    build(doc.modelspace())
    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "c.dxf"
        doc.saveas(p)
        return cadio.read_dxf(p)


def inside(loops, pts):
    return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)


def area(loops):
    """Area of the solid (outlines combine by even-odd; here nested or separate, never crossing)."""
    total = 0.0
    for i, lp in enumerate(loops):
        x, y = lp[:, 0], lp[:, 1]
        depth = sum(inside([o], [lp[0]])[0] for j, o in enumerate(loops) if j != i)
        total += (-1) ** depth * 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))
    return total


class KernelRequired(unittest.TestCase):
    def setUp(self):
        os.environ["PHYSFORGE_REQUIRE_DXF_KERNEL"] = "1"

    def tearDown(self):
        os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL", None)


@unittest.skipUnless(HAS_EZDXF and HAS_OCP, "ezdxf or OpenCASCADE (OCP) not installed")
class SmallHolesBesideAWall(KernelRequired):
    """R19-1: a hole that does not touch the wall stays a hole, whatever the wall is made of."""

    def test_straight_wall(self):
        for gap in (1e-6, 1e-4, 5e-4):
            for r in (1e-6, 1e-5, 1e-3):
                loops = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_circle((gap + r, 5), r)))["loops"]
                self.assertEqual(inside(loops, [(gap + r, 5), (5, 5)]), [False, True], (gap, r))

    def test_long_tail_on_the_wall(self):
        for x in (0.011, 0.02, 0.05, 5.0):
            loops = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_circle((x, 5), 0.01),
                                    m.add_line((10, 5), (1e7, 5))))["loops"]
            self.assertEqual(inside(loops, [(x, 5), (2, 2)]), [False, True], x)

    def test_round_wall_with_and_without_a_bridge(self):
        for gap in (1e-5, 1e-4, 5e-4):
            for k in range(7):
                a = math.radians(11 + 50 * k)
                v = np.array([math.cos(a), math.sin(a)])
                r = 2e-6
                for bridge in (False, True):
                    def build(m):
                        m.add_circle((0, 0), 10)
                        m.add_circle(tuple(v * (10 - gap - r)), r)
                        if bridge:
                            m.add_line(tuple(v * 10), tuple(v * (10 - gap)))
                    loops = read(build)["loops"]
                    self.assertEqual(len(loops), 2, (gap, k, bridge))
                    if gap > 5e-5:       # nearer than the wall's polyline is to its circle (4.7e-5 here)
                        self.assertEqual(inside(loops, [tuple(v * (10 - gap - r)), (0, 0)]), [False, True], (gap, k, bridge))

    def test_touching_shapes_are_still_inner_lines(self):
        for k in range(7):
            a = math.radians(11 + 50 * k)
            v = np.array([math.cos(a), math.sin(a)])
            for r in (1e-3, 1e-5, 2e-6, 5e-8, 1e-8):
                loops = read(lambda m: (m.add_circle((0, 0), 10), m.add_circle(tuple(v * (10 - r)), r)))["loops"]
                self.assertEqual((len(loops), inside(loops, [(0, 0), tuple(9.99 * v)])), (1, [True, True]), (k, r))
        # a turned square with a 1e7 tail: the circle touches between two points of its polyline
        a = math.radians(33)
        v, w = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        pts = [tuple(p) for p in (0 * v, 10 * v, 10 * v + 10 * w, 10 * w)]
        loops = read(lambda m: (m.add_lwpolyline(pts, close=True), m.add_circle(tuple(5 * w + 0.01 * v), 0.01),
                                m.add_line(pts[1], tuple(1e7 * v))))["loops"]
        self.assertEqual(inside(loops, [tuple(5 * w + 0.01 * v), tuple(5 * w + 5 * v)]), [True, True])


@unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
class PlainMethodStraightWall(unittest.TestCase):
    """The same rule in the plain graph method (no OpenCASCADE): straight lines are what was drawn."""

    def test_square_hole_beside_a_straight_wall(self):
        keep = cadio.USE_KERNEL
        cadio.USE_KERNEL = False
        try:
            for gap in (2e-5, 1e-4, 3e-4):
                hole = [(gap, 5), (gap + 1, 5), (gap + 1, 6), (gap, 6)]
                loops = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_lwpolyline(hole, close=True)))["loops"]
                self.assertEqual(inside(loops, [(0.5, 5.5), (5, 5)]), [False, True], gap)
        finally:
            cadio.USE_KERNEL = keep

    def test_a_shape_touching_a_shallow_arc_is_an_inner_line(self):
        """R20-2: the arc is flat enough for two points, but it was not drawn straight."""
        def build(m):
            m.add_lwpolyline([(0, 0, 1e-5), (10, 0, 0), (10, 10, 0), (0, 10, 0)], format="xyb", close=True)
            m.add_lwpolyline([(5, -5e-5), (6, 1), (4, 1)], close=True)       # its tip is the middle of the arc
        keep = cadio.USE_KERNEL
        try:
            for cadio.USE_KERNEL in (True, False):
                loops = read(build)["loops"]
                self.assertEqual((len(loops), inside(loops, [(5, 0.5)])), (1, [True]), cadio.USE_KERNEL)
        finally:
            cadio.USE_KERNEL = keep


@unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
class HiddenLayers(unittest.TestCase):
    """R20-3: what the CAD program does not show is not read, and the layers are named."""

    def _read(self, build, **layers):
        def setup(d):
            for name, state in layers.items():
                getattr(d.layers.new(name), state)()
            b = d.blocks.new("B")
            b.add_circle((0, 0), 1)                                           # layer 0: that of the reference
            b.add_circle((5, 0), 1, dxfattribs={"layer": "OWN"})
            d.blocks.new("OUTER").add_blockref("B", (0, 0))                   # layer 0 again
        res = read(build, setup)
        said = [w for w in res.get("warnings", []) if "레이어" in w]
        return inside(res["loops"], [(0, 0), (5, 0), (20, 0)]), said

    def test_layers_that_are_off_or_frozen(self):
        def build(on, name="B"):
            def f(m):
                m.add_circle((20, 0), 1)
                m.add_blockref(name, (0, 0), dxfattribs={"layer": on})
            return f
        for name in ("B", "OUTER"):
            with self.subTest(name):
                self.assertEqual(self._read(build("0", name)), ([True, True, True], []))
                seen, said = self._read(build("X", name), X="off")            # only its layer 0 goes
                self.assertEqual((seen, len(said)), ([False, True, True], 1))
                self.assertIn(": X (", said[0])
                seen, said = self._read(build("X", name), X="freeze")         # all of it goes
                self.assertEqual((seen, len(said)), ([False, False, True], 1))
                seen, said = self._read(build("X", name), OWN="off")
                self.assertEqual((seen, len(said)), ([True, False, True], 1))
                self.assertIn(": OWN (", said[0])

    def test_the_same_block_on_a_shown_and_a_hidden_layer(self):
        def build(m):
            m.add_blockref("B", (0, 0), dxfattribs={"layer": "X"})
            m.add_blockref("B", (20, 0))
            m.add_text("title", dxfattribs={"layer": "Y"})
        seen, said = self._read(build, X="off", Y="off")
        self.assertEqual(seen, [False, True, True])
        self.assertIn(": X (", said[0])                                       # hidden text is not worth a word


@unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
class BlockReferences(unittest.TestCase):
    """R19-2: INSERT is drawn where it is placed."""

    @staticmethod
    def _plate(doc, name="PLATE", base=(0, 0)):
        b = doc.blocks.new(name, base_point=base)
        b.add_lwpolyline([(0, 0), (4, 0), (4, 2), (0, 2)], close=True)
        b.add_circle((1, 1), 0.5)
        return b

    def test_moved_scaled_turned_and_mirrored(self):
        whole = 8 - math.pi * 0.25
        for scale in ((1, 1), (2, 2), (3, 1), (-1, 1), (2, -0.5)):
            for ang in (0, 30, 90, 217):
                res = read(lambda m: m.add_blockref("PLATE", (100, -50), dxfattribs={
                    "xscale": scale[0], "yscale": scale[1], "zscale": 1, "rotation": ang}),
                    lambda d: self._plate(d, base=(1, 1)))
                self.assertNotIn("warnings", {k: v for k, v in res.items() if HAS_OCP or k != "warnings"})
                loops = res["loops"]
                c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))

                def at(x, y):
                    x, y = (x - 1) * scale[0], (y - 1) * scale[1]
                    return (100 + c * x - s * y, -50 + s * x + c * y)
                probe = [at(1, 1), at(1.45, 1), at(1.55, 1), at(1, 1.45), at(1, 1.55), at(3.9, 1.9), at(4.1, 1), at(2, 2.1)]
                self.assertEqual(inside(loops, probe), [False, False, True, False, True, True, False, False], (scale, ang))
                self.assertAlmostEqual(area(loops) / (whole * abs(scale[0] * scale[1])), 1.0, delta=1e-4)

    def test_all_curve_kinds_keep_their_shape_under_uneven_scaling(self):
        def outline(m, sx=1.0, sy=1.0, curves=True):
            m.add_lwpolyline([(0, 0, 0), (4, 0, 0.7), (4, 2, 0), (0, 2, 0)], format="xyb", close=True)
            m.add_ellipse((10, 0), major_axis=(2, 1, 0), ratio=0.4)
            m.add_ellipse((10, 5), major_axis=(2, 1, 0), ratio=0.4, start_param=0.5, end_param=3.0)
            m.add_line(m[-1].start_point, m[-1].end_point)
            m.add_arc((20, 0), 2, 20, 250)
            m.add_line(m[-1].start_point, m[-1].end_point)
            m.add_spline().set_closed([(30, 0, 0), (32, 0, 0), (32, 2, 0), (30, 2, 0)], degree=3)
        flat = read(outline)["loops"]
        placed = read(lambda m: m.add_blockref("B", (5, 7), dxfattribs={"xscale": 3, "yscale": 0.5, "zscale": 1}),
                      lambda d: outline(d.blocks.new("B")))["loops"]
        self.assertEqual(len(flat), 5)
        self.assertEqual(len(placed), 5)
        def place(q):                        # whole and half ellipse begin at the same x
            return round(float(q[:, 0].min()), 3), round(float(q[:, 1].min()), 3)
        for a, b in zip(sorted(flat, key=place), sorted(placed, key=place)):
            want = a * [3, 0.5] + [5, 7]
            size = float(np.hypot(*(want.max(0) - want.min(0))))
            for P, Q in ((want, b), (b, want)):
                self.assertLess(dxf_occ._seg_dist(P[:1].repeat(2, 0), np.vstack([Q, Q[:1]])) / size, 1e-4)
                gaps = [dxf_occ._seg_dist(p[None].repeat(2, 0), np.vstack([Q, Q[:1]])) for p in P[:: max(1, len(P) // 40)]]
                self.assertLess(max(gaps) / size, 1e-4)

    def test_nested_and_array(self):
        def setup(d):
            self._plate(d)
            mid = d.blocks.new("PAIR", base_point=(10, 0))
            mid.add_blockref("PLATE", (10, 0))
            mid.add_blockref("PLATE", (20, 0), dxfattribs={"rotation": 90, "xscale": 0.5, "yscale": 2})
        loops = read(lambda m: m.add_blockref("PAIR", (0, 100), dxfattribs={
            "xscale": 2, "yscale": 1, "zscale": 1, "rotation": 30}), setup)["loops"]
        self.assertEqual(len(loops), 4)
        self.assertAlmostEqual(area(loops) / (2 * 2 * (8 - math.pi / 4)), 1.0, delta=1e-4)
        c, s = math.cos(math.radians(30)), math.sin(math.radians(30))

        def at(x, y):
            return (2 * c * x - s * y, 100 + 2 * s * x + c * y)
        # second plate: x' = 20 - 2 y, y' = x / 2 in PAIR, then moved by the base point (10, 0)
        self.assertEqual(inside(loops, [at(3, 1), at(1, 1), at(10 - 2 * 1, 0.5), at(10 - 2 * 1, 1.5), at(5, 1)]),
                         [True, False, False, True, False])
        res = read(lambda m: m.add_blockref("PLATE", (0, 0), dxfattribs={
            "row_count": 3, "column_count": 4, "row_spacing": 5, "column_spacing": 6, "rotation": 90}), setup)
        self.assertEqual(len(res["loops"]), 24)
        for i in range(3):
            for j in range(4):               # turned by 90 degrees with the block: (x, y) -> (-y, x)
                self.assertEqual(inside(res["loops"], [(-(5 * i + 1), 6 * j + 3), (-(5 * i + 1), 6 * j + 1)]), [True, False], (i, j))

    def test_block_and_drawing_lines_close_one_outline(self):
        def setup(d):
            b = d.blocks.new("HALF")
            b.add_line((0, 0), (1, 0))
            b.add_arc((1, 1), 1, -90, 90)
            b.add_line((1, 2), (0, 2))
        loops = read(lambda m: (m.add_blockref("HALF", (0.1, 0.2), dxfattribs={"rotation": 25}),
                                m.add_blockref("HALF", (0.1, 0.2), dxfattribs={"rotation": 25, "xscale": -1})), setup)["loops"]
        self.assertEqual(len(loops), 1)
        self.assertAlmostEqual(area(loops), 4 + math.pi, delta=1e-3)

    def test_tilted_reference_and_faces(self):
        for z in (0.0, 5.0):
            loops = read(lambda m: m.add_blockref("PLATE", (1, 2, z), dxfattribs={
                "extrusion": (0, math.sin(math.radians(60)), math.cos(math.radians(60)))}), self._plate)["loops"]
            self.assertAlmostEqual(area(loops) / (0.5 * (8 - math.pi / 4)), 1.0, delta=1e-3)
        mirrored = read(lambda m: m.add_blockref("PLATE", (1, 2), dxfattribs={"extrusion": (0, 0, -1)}), self._plate)["loops"]
        self.assertEqual(inside(mirrored, [(-1 - 3, 3), (-1 - 1, 3), (-1 + 1, 3)]), [True, False, False])

        def faces(d):
            d.blocks.new("F", base_point=(1, 0, 0)).add_3dface([(1, 0, 0), (2, 0, 0), (2, 1, 0), (1, 1, 3)])
        tri = read(lambda m: m.add_blockref("F", (10, 0, 7), dxfattribs={"xscale": 2, "yscale": 3, "zscale": 4}), faces)["triangles"]
        self.assertEqual(tri.shape, (2, 3, 3))
        np.testing.assert_allclose(tri[1], [[10, 0, 7], [12, 3, 7], [10, 3, 19]], atol=1e-12)

    def test_nested_references_land_where_the_dxf_rules_put_them(self):
        """Against the DXF definition written out by hand (insert + turn x scale x (point - base), then
        the object coordinate system): uneven scales inside turned blocks shear, tilted ones too."""
        from ezdxf.math import OCS
        rng = np.random.default_rng(20)
        corners = np.array([(0, 0, 0), (4, 0, 0), (5, 3, 0), (0, 2, 0)], float)

        def place(P, base, at, d):
            c, s = math.cos(math.radians(d["rotation"])), math.sin(math.radians(d["rotation"]))
            x, y, z = ((P - base) * [d["xscale"], d["yscale"], d["zscale"]]).T
            ocs = OCS(d["extrusion"])
            return np.array([tuple(ocs.to_wcs(tuple(q))) for q in np.stack([c * x - s * y, s * x + c * y, z], 1) + at])

        for case in range(24):
            tilted = case % 2 == 1
            want = []

            def build(m):
                d, name, base, pts = m.doc, "P", np.append(rng.uniform(-3, 3, 2), 0.0), corners
                d.blocks.new(name, base_point=tuple(base)).add_lwpolyline(corners[:, :2], close=True)
                for level in range(3):
                    normal = rng.normal(size=3) if tilted and level != 1 else np.array([0, 0, rng.choice([-1.0, 1.0])])
                    at = np.append(rng.uniform(-9, 9, 2), rng.uniform(-9, 9) if tilted else 0.0)
                    how = {"xscale": rng.uniform(0.3, 3) * rng.choice([-1, 1]), "yscale": rng.uniform(0.3, 3),
                           "zscale": rng.uniform(0.3, 3), "rotation": rng.uniform(0, 360),
                           "extrusion": tuple(normal / np.linalg.norm(normal))}
                    space, up = (m, None) if level == 2 else (None, np.append(rng.uniform(-2, 2, 2), 0.0))
                    if space is None:
                        space = d.blocks.new(f"N{level}", base_point=tuple(up))
                    space.add_blockref(name, tuple(at), dxfattribs=how)
                    pts, name, base = place(pts, base, at, how), f"N{level}", up
                want.append(pts[:, :2])
            loops = read(build)["loops"]
            self.assertEqual([len(lp) for lp in loops], [4], case)
            gap = np.abs(want[0][:, None] - loops[0][None]).max(2)
            self.assertLess(max(gap.min(0).max(), gap.min(1).max()), 1e-9, case)

    def test_what_cannot_be_read_is_said(self):
        def setup(d):
            self._plate(d)
            loop = d.blocks.new("LOOP")
            loop.add_lwpolyline([(20, 0), (21, 0), (21, 1), (20, 1)], close=True)
            loop.add_blockref("LOOP", (5, 0))
            hidden = d.blocks.new("STATES")
            hidden.add_lwpolyline([(0, 20), (2, 20), (2, 22), (0, 22)], close=True)
            hidden.add_circle((1, 21), 0.5).dxf.invisible = 1
        res = read(lambda m: (m.add_blockref("PLATE", (0, 0)), m.add_blockref("NOWHERE", (0, 0)),
                              m.add_blockref("LOOP", (0, 0)), m.add_blockref("STATES", (0, 0)),
                              m.add_solid([(0, 0), (1, 0), (0, 1)]), m.add_text("A")), setup)
        text = " ".join(res["warnings"])
        for word in ("NOWHERE", "LOOP", "SOLID"):
            self.assertIn(word, text)
        self.assertNotIn("TEXT", text)
        self.assertEqual(inside(res["loops"], [(3, 1), (1, 1), (20.5, 0.5), (25.5, 0.5), (1, 21)]), [True, False, True, False, True])


class MixedHatchingAndMessages(unittest.TestCase):
    @staticmethod
    def _parts(polys):
        return [([(p - p[0], np.zeros(len(p)), p[0])], object()) for p in polys]

    @staticmethod
    def _hatch(ang, n, o=(0.0, 0.0)):
        a = math.radians(ang)
        v, w = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        return [np.array([w * i / n + o, w * i / n + v + o]) for i in range(n)]

    def test_groups_match_comparing_every_pair(self):
        rng = np.random.default_rng(7)
        for t in range(40):
            polys = []
            for _ in range(int(rng.integers(5, 45))):
                ang = math.radians(float(rng.choice([45, -45, 10, 10.3]) if t % 2 else rng.uniform(0, 180)))
                p = rng.uniform(0, 1, 2)
                v = np.array([math.cos(ang), math.sin(ang)]) * float(rng.choice([0.05, 0.2, 0.8]))
                polys.append(np.array([p, p + v]) * 10.0 ** (t % 9 - 4))
            parts = self._parts(polys)
            n = len(polys)
            size = [dxf_occ._size(p) for p in polys]
            same = np.eye(n, dtype=bool)
            for i in range(n):
                for j in range(i):
                    tol = dxf_occ.NEAR_REL * max(size[i], size[j])
                    same[i, j] = same[j, i] = dxf_occ._seg_dist(polys[i] - polys[i][0], polys[j] - polys[i][0]) <= tol
            for _ in range(7):
                same = (same.astype(int) @ same.astype(int)) > 0
            want = sorted({tuple(np.flatnonzero(row).tolist()) for row in same})
            self.assertEqual(sorted(tuple(g) for g in dxf_occ._clusters(parts, polys)), want, t)

    def test_mixed_hatching_is_fast(self):
        n = 3000
        apart = [p for i in range(n) for p in (np.array([[0, i / n], [.49, i / n + .49]]), np.array([[1, i / n], [.51, i / n + .49]]))]
        for polys, groups in ((self._hatch(45, n) + self._hatch(-45, n, (3, 0)), 2 * n), (apart, 2 * n),
                              (self._hatch(30, n) + self._hatch(-20, n, (3, 0)) + self._hatch(75, n, (0, 3)), 3 * n)):
            t0 = time.time()
            self.assertEqual(len(dxf_occ._clusters(self._parts(polys), polys)), groups)
            self.assertLess(time.time() - t0, 5.0)

    def test_an_empty_drawing_leaves_no_old_message(self):
        dxf_occ.WARNINGS.append("message of an earlier drawing")
        self.assertIsNone(dxf_occ.outlines([]))
        self.assertEqual(dxf_occ.WARNINGS, [])


if __name__ == "__main__":
    unittest.main()
