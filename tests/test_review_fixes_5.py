"""Regression tests for the fifth review (0.2.0): wall functions in saved results, CEL unary minus,
DXF circles in a mirrored plane and periodic splines, CCL thermal expansion, zero inlet speed."""
import json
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
from physforge.physics.cfd.export import export_result  # noqa: E402
from physforge.physics.cfd.result_io import load_result  # noqa: E402
from physforge.physics.cfd.solver import FlowSolver  # noqa: E402

HAS_EZDXF = __import__("importlib").util.find_spec("ezdxf") is not None


def cadio_error():
    from physforge.geometry import cadio
    return cadio.GeometryImportError


class SavedWallFunctions(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = {
            "name": "wf_graded",
            "geometry": {"size": [3.0, 0.5]},
            "mesh": {"cells": [12, 6], "grading": [{"type": "one_sided", "ratio": 27.0}, {"type": "uniform"}]},
            "material": {"density": 1.0, "viscosity": 1e-4},
            "model": {"turbulence": "k-omega-sst", "wall_treatment": "automatic"},
            "boundaries": {"xmin": {"type": "velocity_inlet", "speed": 1.0}, "xmax": {"type": "pressure_outlet"},
                           "ymin": {"type": "wall"}, "ymax": {"type": "symmetry"}},
            "solver": {"algorithm": "SIMPLEC", "max_iterations": 300, "tolerance": 1e-7},
            "initial": {"velocity": [1.0, 0.0]},
        }
        cls.res = FlowSolver(cls.case).run()
        cls.F = post.wall_data(cls.res)["ymin"]["force_viscous"][0]

    def _reload(self, drop_key=False):
        with tempfile.TemporaryDirectory() as d:
            files = export_result(self.case, self.res, d, formats=("json",), name="wf")
            p = next(f for f in files if str(f).endswith(".result.json"))
            if drop_key:      # a file written before the wall-function values were stored
                doc = json.loads(Path(p).read_text(encoding="utf-8"))
                del doc["wall_functions"]
                Path(p).write_text(json.dumps(doc), encoding="utf-8")
            return load_result(p)

    def test_reopened_result_keeps_the_wall_friction(self):
        back = self._reload()     # the file keeps 9 significant digits
        self.assertAlmostEqual(post.wall_data(back)["ymin"]["force_viscous"][0] / self.F, 1.0, delta=1e-8)

    def test_older_file_recomputes_the_wall_functions(self):
        back = self._reload(drop_key=True)
        self.assertAlmostEqual(post.wall_data(back)["ymin"]["force_viscous"][0] / self.F, 1.0, delta=1e-3)


class CELUnaryMinus(unittest.TestCase):
    def test_negative_temperature_in_any_position(self):
        cases = {"-25 [C]": 248.15, "2 * -25 [C]": 496.3, "2 * (-25 [C])": 496.3, "0 + -25 [C]": 248.15,
                 "30 [C] - 25 [C]": 5.0, "Ta - -25 [C]": 300.0 - 248.15, "2*-25[C]": 496.3}
        for text, want in cases.items():
            self.assertAlmostEqual(cfx.eval_cel(text, {"Ta": "300 [K]"}), want, places=9, msg=text)


@unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
class DXFCurves(unittest.TestCase):
    def _loops(self, build):
        import ezdxf
        from physforge.geometry import cadio
        doc = ezdxf.new()
        build(doc.modelspace())
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "c.dxf"
            doc.saveas(p)
            return cadio.read_dxf(p)["loops"]

    @staticmethod
    def _area(L):
        x, y = L[:, 0], L[:, 1]
        return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))

    def test_circle_in_a_mirrored_plane(self):
        loops = self._loops(lambda m: m.add_circle((2, 3), 1, dxfattribs={"extrusion": (0, 0, -1)}))
        self.assertEqual(len(loops), 1)
        np.testing.assert_allclose(loops[0].min(0), [-3, 2], atol=1e-6)    # world centre (-2, 3)
        np.testing.assert_allclose(loops[0].max(0), [-1, 4], atol=1e-6)
        self.assertAlmostEqual(self._area(loops[0]), np.pi, delta=0.01 * np.pi)

    def test_closed_periodic_spline(self):
        def build(m):
            m.add_spline().set_closed([(0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0)], degree=3)
        loops = self._loops(build)
        self.assertEqual(len(loops), 1)
        L = loops[0]
        np.testing.assert_allclose(L.min(0), [1 / 12, 1 / 12], atol=1e-6)   # uniform cubic B-spline of a square
        np.testing.assert_allclose(L.max(0), [23 / 12, 23 / 12], atol=1e-6)
        self.assertAlmostEqual(self._area(L), 2.71111, delta=0.005)

    def test_periodic_spline_with_its_own_knots_and_weights(self):
        """Repeated knots and weights are kept; a spline flagged only 'periodic' is a closed loop too."""
        def base(m):
            e = m.add_spline()
            e.set_closed([(0, 0, 0), (4, 0, 0), (4, 3, 0), (0, 3, 0)], degree=3)
            return e

        def repeated(m):
            base(m).knots = [-3, -3, -1, 0, 1, 1, 3, 4, 5, 5, 7]

        def rational(m):
            e = base(m)
            e.knots = [-3, -3, -1, 0, 1, 1, 3, 4, 5, 5, 7]
            e.weights = [1, 2, 3, 1, 1, 2, 3]
            e.dxf.flags |= 4

        def periodic_only(m):
            base(m).dxf.flags = 2

        def heavy_weight(m):     # degree 5, one weight 10000: the curve hugs one control point
            e = m.add_spline()
            e.set_open_uniform([(0, 0, 0), (4, 0, 0), (4, 3, 0), (2, 4, 0), (0, 3, 0), (0, 0, 0)], degree=5)
            e.weights = [10000, 1, 1, 1, 1, 1]
            e.dxf.flags = 5

        loops = self._loops(heavy_weight)
        self.assertEqual(len(loops), 1)
        self.assertAlmostEqual(self._area(loops[0] - loops[0].mean(0)) / 0.121261117, 1.0, delta=1e-3)

        # reference areas: the stored B-spline evaluated independently (scipy / ezdxf, as reported in review)
        for build, ref in ((repeated, 7.711111106), (rational, 6.689217920), (periodic_only, 8.1333332)):
            loops = self._loops(build)
            self.assertEqual(len(loops), 1, build.__name__)
            self.assertAlmostEqual(self._area(loops[0]) / ref, 1.0, delta=1e-3, msg=build.__name__)


    def test_result_does_not_depend_on_the_position(self):
        """Far from the origin: periodic spline keeps its shape, an open spline stays open."""
        def square(o, flags):
            def build(m):
                e = m.add_spline()
                e.set_open_uniform([(o, o, 0), (o + 4, o, 0), (o + 4, o + 3, 0), (o, o + 3, 0)], degree=3)
                e.dxf.flags = flags
            return build

        ref = self._loops(square(0.0, 2))
        self.assertEqual(len(ref), 1)
        a0 = self._area(ref[0])
        for o in (1e6, 1e9):
            moved = self._loops(square(o, 2))
            self.assertEqual(len(moved), 1)
            self.assertAlmostEqual(self._area(moved[0] - o) / a0, 1.0, delta=1e-6)
        for o in (0.0, 1e6, 1e10):
            self.assertEqual(self._loops(square(o, 0)), [], o)    # ends 3 apart: not a loop


@unittest.skipUnless(HAS_EZDXF, "ezdxf not installed")
class DXFGuaranteedFlattening(unittest.TestCase):
    """Sixth review: the polyline stays within 2e-5 of the curve's size for any weights or shape."""

    def _loops(self, build):
        return DXFCurves._loops(self, build)

    @staticmethod
    def _dense(t, c, w, k, n=100001):
        from scipy.interpolate import BSpline
        c = np.asarray(c, float)
        w = np.asarray(w, float)
        u = np.linspace(t[k], t[len(c)], n)
        return BSpline(t, c * w[:, None], k)(u) / BSpline(t, w, k)(u)[:, None]

    @staticmethod
    def _max_dist(ref, poly):
        P = np.vstack([poly, poly[:1]])
        A, B = P[:-1], P[1:]
        d = B - A
        L2 = np.maximum((d * d).sum(1), 1e-300)
        best = np.full(len(ref), np.inf)
        for i in range(0, len(ref), 500):
            r = ref[i:i + 500]
            s = np.clip(((r[:, None] - A[None]) * d[None]).sum(2) / L2[None], 0, 1)
            best[i:i + 500] = np.linalg.norm(r[:, None] - (A[None] + s[..., None] * d[None]), axis=2).min(1)
        return best.max()

    @staticmethod
    def _dists(ref, poly):
        """Distance of every reference point to the closed polyline."""
        P = np.vstack([poly, poly[:1]])
        A, B = P[:-1], P[1:]
        d = B - A
        L2 = np.maximum((d * d).sum(1), 1e-300)
        best = np.full(len(ref), np.inf)
        for i in range(0, len(ref), 500):
            r = ref[i:i + 500]
            s_ = np.clip(((r[:, None] - A[None]) * d[None]).sum(2) / L2[None], 0, 1)
            best[i:i + 500] = np.linalg.norm(r[:, None] - (A[None] + s_[..., None] * d[None]), axis=2).min(1)
        return best

    def _check(self, loop, ref):
        size = float(np.linalg.norm(ref.max(0) - ref.min(0)))
        self.assertLess(self._max_dist(ref, loop) / size, 2e-5 * 1.001)

    def test_huge_weight_and_s_curve(self):
        cps = [(0, 0), (4, 0), (4, 3), (2, 4), (0, 3), (0, 0)]
        t5 = np.array([0.0] * 6 + [1.0] * 6)
        for W in (1e4, 1e16):
            def build(m, W=W):
                e = m.add_spline()
                e.set_open_uniform([(x, y, 0) for x, y in cps], degree=5)
                e.weights = [W, 1, 1, 1, 1, 1]
                e.dxf.flags = 5
            loops = self._loops(build)
            self.assertEqual(len(loops), 1)
            self._check(loops[0], self._dense(t5, cps, [W, 1, 1, 1, 1, 1], 5, 20001)[::2])
        s_cps = [(0, -0.9), (1 / 3, 67 / 60), (2 / 3, -41 / 30), (1, 1.65)]   # y = 10(u-.4)(u-.45)(u-.5)

        def s_curve(m):
            m.add_spline().set_open_uniform([(x, y, 0) for x, y in s_cps], degree=3)
            m.add_line((1, 1.65), (0, -0.9))
        loops = self._loops(s_curve)
        # the closing line crosses the S curve: with crossings cut, each lobe may be its own outline
        self.assertGreaterEqual(len(loops), 1)
        ref = self._dense(np.array([0.0] * 4 + [1.0] * 4), s_cps, [1] * 4, 3, 20001)
        size = float(np.linalg.norm(ref.max(0) - ref.min(0)))
        near = np.min([self._dists(ref, lp) for lp in loops], axis=0)
        self.assertLess(float(near.max()) / size, 2e-5 * 1.001)

    def test_small_gaps_and_tiny_shapes_stay_open(self):
        for o in (0.0, 1e10):
            def gap(m, o=o):
                m.add_spline().set_open_uniform(
                    [(x + o, y + o, 0) for x, y in [(0, 0), (4, 0), (4, 3), (0, 0.0001)]], degree=3)
            self.assertEqual(self._loops(gap), [], o)

        def tiny(m):
            m.add_spline().set_open_uniform(
                [(x * 1e-8, y * 1e-8, 0) for x, y in [(0, 0), (4, 0), (4, 3), (0, 3)]], degree=3)
        self.assertEqual(self._loops(tiny), [])

    def test_extreme_weights_breaks_and_far_neighbours(self):
        """Seventh review: tiny weighted curves, geometric weights, broken splines, mixed positions."""
        from physforge.geometry import flatten as F

        def both(ref, poly):
            size = float(np.linalg.norm(ref.max(0) - ref.min(0)))
            return self._max_dist(ref, poly) / size, self._max_dist(poly, np.vstack([ref, ref[-1:]])) / size

        t3 = np.array([0.0] * 4 + [1.0] * 4)
        for W in (1e12, 1e16):     # the whole curve is ~1e-12 of its control polygon
            parts = F.flatten_bspline(t3, [(0, 0), (1, 0), (0, 1), (0, 0)], [W, 1, 1, W], 3)
            self.assertEqual(len(parts), 1)
            ref = self._dense(t3, [(0, 0), (1, 0), (0, 1), (0, 0)], [W, 1, 1, W], 3, 20001)
            for r in both(ref, parts[0][0] + parts[0][1]):
                self.assertLess(r, 2e-5)
        z = np.linspace(0, 1, 20001)
        parabola = np.column_stack([2 * z, 2 * z * (1 - z)])
        for Q in (1e16, 1e20, 1e100):  # weights Q^2, Q, 1: the parabola (2z, 2z(1-z))
            q, o = F.flatten_bspline([0, 0, 0, 1, 1, 1], [(0, 0), (1, 1), (2, 0)], [Q * Q, Q, 1], 2)[0]
            P = q + o
            self.assertGreater(float(np.diff(P[:, 0]).min()), 0.0)          # in order along the curve
            for r in both(parabola, P):
                self.assertLess(r, 2e-5)
        parts = F.flatten_bspline([0, 0, 0.5, 0.5, 1, 1], [(0, 0), (2, 0), (100, 0), (102, 0)], [1] * 4, 1)
        self.assertEqual([(q + o).tolist() for q, o in parts], [[[0, 0], [2, 0]], [[100, 0], [102, 0]]])

        def far_line_then_tiny_circle(m):
            m.add_line((1e10, 1e10), (1e10 + 1, 1e10))
            m.add_circle((0, 0), 1e-8)
        loops = self._loops(far_line_then_tiny_circle)
        self.assertEqual(len(loops), 1)
        self.assertGreater(len(np.unique(loops[0], axis=0)), 100)
        np.testing.assert_allclose(loops[0].max(0), [1e-8, 1e-8], rtol=1e-6)

        keep = F.MAX_POINTS
        try:
            F.MAX_POINTS = 5
            z = np.zeros(2)
            pieces = ([(np.array([[i, 0], [i + 1, 0]], float), np.zeros(2), z) for i in range(3)]
                      + [(np.array([[3 + i, 0], [3.5 + i, 0], [4 + i, 0]], float), np.zeros(3), z)
                         for i in range(3)])
            with self.assertRaises(F.FlattenError):
                F.flatten_pieces(pieces)
        finally:
            F.MAX_POINTS = keep

    def test_tiny_weights_far_parts_and_open_ends(self):
        """Eighth review: no weight floor, gaps judged by neighbouring pieces, open stays open anywhere."""
        from physforge.geometry import flatten as F
        # weights 1e-150 .. 1e150: the curve passes (3/7, 3/7) near u = 1e-150
        out = F.flatten_bspline([0] * 4 + [1] * 4, [(0, 0), (0, 1), (1, 0), (0, 0)], [1e-150, 1, 1e150, 1e-150], 3)
        self.assertEqual(len(out), 1)
        P = out[0][0] + out[0][1]
        size = float(np.linalg.norm(P.max(0) - P.min(0)))
        self.assertLess(self._max_dist(np.array([[3 / 7, 3 / 7]]), P) / size, 2e-5)
        parts = F.flatten_bspline([0, 0, 1, 1, 2, 2, 3, 3], [(0, 0), (1, 0), (1, .1), (2, .1), (1e10, 0), (1e10 + 1, 0)],
                                  [1] * 6, 1)
        self.assertEqual(len(parts), 3)                     # three separate segments
        np.testing.assert_allclose(parts[1][0] + parts[1][1], [[1, .1], [2, .1]])
        for o in (0.0, 1e10):
            def open_spline(m, o=o):
                m.add_spline().set_open_uniform(
                    [(o, o, 0), (o + .001, o, 0), (o + .001, o + .001, 0), (o, o + 6e-6, 0)], degree=3)
            self.assertEqual(self._loops(open_spline), [], o)

    def test_breaks_from_knots_far_bulges_and_any_scale(self):
        """Ninth review: breaks only at knots of multiplicity degree+1 and never re-joined; small bulge
        arcs far away; numbers scaled so any finite size works."""
        from physforge.geometry import flatten as F

        def spline(cps, knots, w, k, flags):
            def build(m):
                e = m.add_spline()
                e.dxf.degree = k
                e.control_points = [(x, y, 0) for x, y in cps]
                e.knots = knots
                e.weights = w
                e.dxf.flags = flags
            return build

        for flags in range(8):
            self.assertEqual(self._loops(spline([(0, 0), (1, 0), (1, 5e-7), (1, 1), (0, 0)], [0, 0, 1, 1, 2, 3, 3],
                                                [1] * 5, 1, flags)), [], flags)
            self.assertEqual(self._loops(spline([(0, 0), (1e10, 1e10), (1, 0), (1, .1), (1, 1), (0, 0)],
                                                [0, 0, 0, 1, 1, 1, 2, 2, 2], [1, 1e-200, 1, 1, 1, 1], 2, flags)),
                             [], flags)
        parts = F.flatten_bspline([0, 0, 0, 1, 1, 1, 2, 2, 2], [(0, 0), (1e10, 1e10), (1, 0), (1, .1), (1, 1), (0, 0)],
                                  [1, 1e-200, 1, 1, 1, 1], 2)
        self.assertEqual(len(parts), 2)
        np.testing.assert_allclose((parts[1][0] + parts[1][1])[0], [1, .1])
        for o, s in ((1e10, .01), (1e10, .001), (1e6, 1e-8)):
            loops = self._loops(lambda m, o=o, s=s: m.add_lwpolyline([(o - s, o, 1), (o + s, o, 1)],
                                                                     format="xyb", close=True))
            self.assertEqual(len(loops), 1, (o, s))
        z = np.linspace(0, 1, 4001)
        ref = np.column_stack([2 * z, 2 * z * (1 - z)])
        for sc in (1e-200, 1e-160, 1e155, 1e300):
            q, org = F.flatten_bspline([0, 0, 0, 1, 1, 1], sc * np.array([(0, 0), (1, 1), (2, 0)]), [1, 1, 1], 2)[0]
            P = (q + org) / sc
            self.assertLess(self._max_dist(ref, P) / float(np.linalg.norm([2, .5])), 2e-5, sc)

    def test_closure_at_extreme_sizes_and_light_far_points(self):
        """Tenth review: closure judged without squares; spans measured from their heaviest point;
        finite results at the largest floats; break detection in linear time."""
        from physforge.geometry import flatten as F

        def spline(cps, knots, w, k):
            def build(m):
                e = m.add_spline()
                e.dxf.degree = k
                e.control_points = [(x, y, 0) for x, y in cps]
                e.knots = knots
                e.weights = w
            return build

        for s in (1e-200, 1e155, 1e300):
            open_ = s * np.array([[0, 0], [1, 0], [1, 1], [0, .2]])
            shut = s * np.array([[0, 0], [1, 0], [1, 1], [0, 0]])
            self.assertEqual(self._loops(spline(open_, [0] * 4 + [1] * 4, [1] * 4, 3)), [], s)
            self.assertEqual(len(self._loops(spline(shut, [0] * 4 + [1] * 4, [1] * 4, 3))), 1, s)
        t = np.arange(-2, 5, dtype=float)
        for O in (1e10, 1e16):     # a far control point of negligible weight
            c = np.array([[O, O], [0, 0], [.001, .001], [.002, 0]])
            w = np.array([1e-200, 1, 1, 1])
            q, o = F.flatten_bspline(t, c, w, 2)[0]
            P = q + o
            ref = self._dense(t, c, w, 2, 20001)
            np.testing.assert_allclose(P[-1], [.0015, .0005], rtol=1e-12)
            size = float(np.linalg.norm(ref.max(0) - ref.min(0)))
            self.assertLess(self._max_dist(ref, P) / size, 2e-5)
        M = np.finfo(float).max
        q, o = F.flatten_bspline([0, 0, 1, 1], [[0, 0], [M, 0]], [1, 1], 1)[0]
        self.assertTrue(np.all(np.isfinite(q + o)))
        self.assertEqual(float((q + o)[-1, 0]), M)

    def test_outline_with_a_tail_in_any_order_and_exact_arcs(self):
        """Eleventh review: loops found as a graph (lines hanging off an outline do not hide it, any
        order or direction); circles and arcs exact at any size."""
        import itertools
        lines = [((-1, 0), (0, 0)), ((0, 0), (1, 0)), ((1, 0), (1, 1)), ((1, 1), (0, 1)), ((0, 1), (0, 0))]
        for perm in itertools.permutations(range(5)):
            for flip in (0, 5, 21, 31):
                def build(m, perm=perm, flip=flip):
                    for n_, i in enumerate(perm):
                        a, b = lines[i]
                        m.add_line(*((b, a) if flip >> n_ & 1 else (a, b)))
                loops = self._loops(build)
                self.assertEqual(len(loops), 1, (perm, flip))
                self.assertAlmostEqual(DXFCurves._area(loops[0]), 1.0, places=12)
        for r in (1e-13, 1e-300, 1e300):         # (beside a circle of radius 1 one of the two is merged: test_tiny_shapes)
            loops = self._loops(lambda m, r=r: m.add_circle((0, 0), r))
            self.assertEqual(len(loops), 1, r)
            q = loops[0] / r
            self.assertLess(float(np.abs(np.hypot(q[:, 0], q[:, 1]) - 1).max()), 1e-12, r)
        loops = self._loops(lambda m: m.add_circle((5, 5), 2))
        q = loops[0] - [5, 5]
        self.assertLess(float(np.abs(np.hypot(q[:, 0], q[:, 1]) - 2).max()), 1e-12)   # vertices on the circle

    def test_inner_lines_duplicates_holes_and_huge_bulges(self):
        """Twelfth review: the outer boundary of each connected drawing is the outline (diagonals, shared
        edges, duplicated lines only divide it), bridges and tails are dropped, separate inner loops are
        holes; bulges are worked out from the bulge value itself."""
        import itertools
        import random
        sq = [((0, 0), (1, 0)), ((1, 0), (1, 1)), ((1, 1), (0, 1)), ((0, 1), (0, 0))]

        def areas(lines, perm, flip):
            def build(m):
                for n_, i in enumerate(perm):
                    a, b = lines[i]
                    m.add_line(*((b, a) if flip >> n_ & 1 else (a, b)))
            return sorted(round(DXFCurves._area(lp), 9) for lp in self._loops(build))

        cases = [(sq + [((0, 0), (1, 1))], [1.0]),                                  # diagonal
                 (sq + [((0, 0), (1, 0))], [1.0]),                                  # duplicated edge
                 (sq + [((1, 0), (0, 0)), ((0, 0), (1, 0))], [1.0]),                # three copies, mixed directions
                 (sq + [((-1, 0), (0, 0))], [1.0])]                                 # tail
        for lines, want in cases:
            for perm in itertools.permutations(range(len(lines))):
                for flip in (0, 0b10101, 0b11111):
                    self.assertEqual(areas(lines, perm, flip), want, (lines, perm, flip))
        two = [((0, 0), (1, 0)), ((1, 0), (2, 0)), ((2, 0), (2, 1)), ((2, 1), (1, 1)), ((1, 1), (0, 1)),
               ((0, 1), (0, 0)), ((1, 0), (1, 1))]
        nested = [((0, 0), (2, 0)), ((2, 0), (2, 2)), ((2, 2), (0, 2)), ((0, 2), (0, 0)), ((.5, .5), (1.5, .5)),
                  ((1.5, .5), (1.5, 1.5)), ((1.5, 1.5), (.5, 1.5)), ((.5, 1.5), (.5, .5))]
        rng = random.Random(7)
        for lines, want in ((two, [2.0]), (nested, [1.0, 4.0]), (nested + [((0, 0), (.5, .5))], [1.0, 4.0])):
            for _ in range(40):
                perm = rng.sample(range(len(lines)), len(lines))
                self.assertEqual(areas(lines, perm, rng.getrandbits(len(lines))), want, (lines, perm))
        for b in (1e20, -1e20, 1e14):
            loops = self._loops(lambda m, b=b: m.add_lwpolyline([(0, 0, b), (1, 0, 0)], format="xyb", close=True))
            self.assertEqual(len(loops), 1)
            self.assertAlmostEqual(float(np.abs(loops[0][:, 1]).max()) / (abs(b) / 2), 1.0, places=9)

    def test_closed_entities_in_the_graph_and_tangent_arcs(self):
        """Thirteenth review: closed polylines and circles go through the same graph (duplicates and
        shared edges do not cancel the solid); curves leaving a node in the same direction are ordered
        by curvature (internally tangent arcs)."""
        import itertools
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist()

        sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
        self.assertEqual(inside(self._loops(lambda m: [m.add_lwpolyline(sq, close=True) for _ in range(2)]),
                                [(.2, .3), (.7, .2)]), [True, True])
        self.assertEqual(inside(self._loops(lambda m: [m.add_circle((0, 0), 1) for _ in range(2)]),
                                [(0, 0), (.5, .5)]), [True, True])

        def square_and_lines(m):
            m.add_lwpolyline(sq, close=True)
            for a, b in zip(sq, sq[1:] + sq[:1]):
                m.add_line(a, b)
        self.assertEqual(inside(self._loops(square_and_lines), [(.2, .3)]), [True])
        loops = self._loops(lambda m: (m.add_lwpolyline(sq, close=True),
                                       m.add_lwpolyline([(0, 0), (1, 0), (1, 1)], close=True)))
        self.assertEqual(inside(loops, [(.2, .3), (.7, .2)]), [True, True])
        loops = self._loops(lambda m: (m.add_lwpolyline([(0, 0), (2, 0), (2, 2), (0, 2)], close=True),
                                       m.add_lwpolyline([(.5, .5), (1.5, .5), (1.5, 1.5), (.5, 1.5)], close=True)))
        self.assertEqual(inside(loops, [(.2, .2), (1, 1)]), [True, False])              # separate inner loop: hole
        for r in (0.5, 1.0, 1.5):                       # a circle inside another, touching it at (2, 0)
            arcs = [((0, 0), 2, 0, 180), ((0, 0), 2, 180, 360), ((2 - r, 0), r, 0, 180), ((2 - r, 0), r, 180, 360)]
            for perm in itertools.permutations(range(4)):
                loops = self._loops(lambda m, perm=perm: [m.add_arc(*arcs[i]) for i in perm])
                self.assertEqual(inside(loops, [(-1.5, 0), (2 - r, 0.5 * r), (0, 1.9)]), [True, True, True],
                                 (r, perm))
        arcs = [((0, 0), 2, 0, 180), ((0, 0), 2, 180, 360), ((3, 0), 1, 0, 180), ((3, 0), 1, 180, 360)]
        for perm in itertools.permutations(range(4)):  # touching from outside: both discs
            loops = self._loops(lambda m, perm=perm: [m.add_arc(*arcs[i]) for i in perm])
            self.assertEqual(inside(loops, [(0, 0), (3, 0), (2, 1.5)]), [True, True, False], perm)
        unit = [((0, 0), 1, 0, 180), ((0, 0), 1, 180, 360), ((2, 0), 1, 0, 180), ((2, 0), 1, 180, 360)]
        xs, ys = np.linspace(-1.2, 3.2, 441), np.linspace(-1.2, 1.2, 241)
        X, Y = np.meshgrid(xs, ys)
        grid = np.stack([X.ravel(), Y.ravel()], 1)
        for perm in itertools.permutations(range(4)):  # two unit circles touching: area 2 pi
            loops = self._loops(lambda m, perm=perm: [m.add_arc(*unit[i]) for i in perm])
            area = points_in_loops(loops, grid).sum() * (xs[1] - xs[0]) * (ys[1] - ys[0])
            self.assertAlmostEqual(area / np.pi, 2.0, delta=0.02, msg=perm)

    def test_same_curve_drawn_twice_in_different_ways(self):
        """Fourteenth review: edges are cut where another end touches them and copies of one curve
        become one edge (a bulge circle over two ARCs, an arc split differently, a spline over an
        arc, overlapping collinear lines); curvatures equal within rounding."""
        import itertools
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        probe, want = [(0, 0), (0, 1), (0, -1), (1.5, 0), (3, 0)], [True, True, True, True, False]
        ents = [lambda m: m.add_lwpolyline([(2, 0, 1), (-2, 0, 1)], format="xyb", close=True),
                lambda m: m.add_arc((0, 0), 2, 0, 180), lambda m: m.add_arc((0, 0), 2, 180, 360)]
        for p in itertools.permutations(range(3)):
            self.assertEqual(inside(self._loops(lambda m, p=p: [ents[i](m) for i in p]), probe), want, p)
        for arcs in ([(0, 180), (180, 360), (0, 120), (120, 180)], [(0, 180), (180, 360), (90, 270), (270, 90)]):
            for p in itertools.permutations(range(4)):
                loops = self._loops(lambda m, p=p, arcs=arcs: [m.add_arc((0, 0), 2, *arcs[i]) for i in p])
                self.assertEqual(inside(loops, probe), want, (arcs, p))

        def half_spline(m):          # the upper half circle as an exact rational quadratic spline
            e = m.add_spline()
            e.dxf.degree = 2
            e.control_points = [(2, 0, 0), (2, 2, 0), (0, 2, 0), (-2, 2, 0), (-2, 0, 0)]
            e.knots = [0, 0, 0, 1, 1, 2, 2, 2]
            e.weights = [1, np.sqrt(.5), 1, np.sqrt(.5), 1]
        for first in (True, False):
            def build(m, first=first):
                if first:
                    half_spline(m)
                m.add_arc((0, 0), 2, 0, 180)
                m.add_arc((0, 0), 2, 180, 360)
                if not first:
                    half_spline(m)
            self.assertEqual(inside(self._loops(build), probe), want, first)
        lines = [((0, 0), (2, 0)), ((1, 0), (3, 0)), ((3, 0), (3, 1)), ((3, 1), (0, 1)), ((0, 1), (0, 0))]
        for p in itertools.permutations(range(5)):
            loops = self._loops(lambda m, p=p: [m.add_line(*lines[i]) for i in p])
            self.assertEqual(inside(loops, [(.5, .5), (2.5, .5), (4, .5)]), [True, True, False], p)
        for bad in (float("nan"), float("inf")):
            with self.assertRaises(cadio_error()):
                self._loops(lambda m, bad=bad: m.add_arc((0, 0), 1, bad, 180))

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_kernel_overlaps_touches_and_crossings(self):
        """Fifteenth review, through OpenCASCADE: copies of a circle split anywhere, a circle touched
        from outside in the middle of another one at any angle, tiny sizes, and crossing outlines (now
        cut: two overlapping rectangles give their union)."""
        import itertools
        import math
        from physforge.geometry import cadio as cio
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        keep = cio._chain
        used = []

        def watch(edges, *a, **k):
            used.append(len(edges))
            return keep(edges, *a, **k)
        cio._chain = watch
        try:
            arcs = [(0, 30), (30, 180), (180, 181), (181, 360)]
            ents = [lambda m: m.add_circle((0, 0), 2)] + [
                (lambda a, b: (lambda m: m.add_arc((0, 0), 2, a, b)))(a, b) for a, b in arcs]
            probe, want = [(0, 0), (0, 1.5), (0, -1.5), (1.5, 0), (3, 0)], [True, True, True, True, False]
            for p in itertools.permutations(range(5)):
                self.assertEqual(inside(self._loops(lambda m, p=p: [ents[i](m) for i in p]), probe), want, p)
            a1 = math.radians(1)
            loops = self._loops(lambda m: (m.add_circle((0, 0), 2), m.add_ellipse(
                (0, 0), major_axis=(2 * math.cos(a1), 2 * math.sin(a1), 0), ratio=1)))
            self.assertEqual(inside(loops, probe), want)
            for deg in (0, 17, 30, 45, 73, 90):
                v = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])

                def touching(m, c=3 * v, deg=deg):
                    m.add_circle((0, 0), 2)
                    m.add_arc(tuple(c), 1, 180 + deg, 360 + deg)
                    m.add_arc(tuple(c), 1, deg, 180 + deg)
                far = 2.5 * v + 1.5 * np.array([-v[1], v[0]])
                self.assertEqual(inside(self._loops(touching), [(0, 0), tuple(3 * v), tuple(far)]),
                                 [True, True, False], deg)
            loops = self._loops(lambda m: (m.add_lwpolyline([(0, 0), (2, 0), (2, 1), (0, 1)], close=True),
                                           m.add_lwpolyline([(1, -.5), (3, -.5), (3, .5), (1, .5)], close=True)))
            self.assertEqual(inside(loops, [(.5, .5), (1.5, .25), (2.5, 0), (2.5, .8)]), [True, True, True, False])
        finally:
            cio._chain = keep
        self.assertEqual(sum(used), 0)       # all of it went through the kernel
        v = np.array([math.cos(math.pi / 6), math.sin(math.pi / 6)])
        for s_ in (1e-110, 1e-200):          # tiny circle with a tail (kernel or not: no division by zero)
            loops = self._loops(lambda m, s_=s_: (m.add_circle((0, 0), 2 * s_), m.add_line(tuple(2 * s_ * v), tuple(3 * s_ * v))))
            self.assertEqual(inside([lp / s_ for lp in loops], [(0, 0), tuple(2.5 * v)]), [True, False])

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_kernel_tangent_circles_self_crossing_and_scales(self):
        """Sixteenth review, through OpenCASCADE: two CIRCLEs touching (inside and outside) at any
        angle, a self-crossing spline with a line through it, a single closed cubic, a tiny circle
        on a very long line (graph method for that cluster), aligned lines in linear time."""
        import math
        import os
        import time
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        os.environ["PHYSFORGE_REQUIRE_DXF_KERNEL"] = "1"
        try:
            for k in range(0, 120, 7):
                a = math.radians(3 * k)
                v = np.array([math.cos(a), math.sin(a)])
                n_ = np.array([-v[1], v[0]])
                loops = self._loops(lambda m, v=v: (m.add_circle((0, 0), 2), m.add_circle(tuple(3 * v), 1)))
                self.assertEqual(inside(loops, [(0, 0), tuple(3 * v), tuple(2.4 * v + 1.2 * n_)]), [True, True, False], k)
                loops = self._loops(lambda m, v=v: (m.add_circle((0, 0), 2), m.add_circle(tuple(v), 1)))
                self.assertEqual(inside(loops, [(0, 0), tuple(v), tuple(-1.5 * v)]), [True, True, True], k)

            def crossing(m, extra):
                m.add_spline().set_open_uniform([(-1, 0, 0), (3, 3, 0), (-3, 3, 0), (1, 0, 0)], degree=3)
                m.add_line((1, 0), (-1, 0))
                if extra is not None:
                    m.add_line((extra, 0), (extra, 3))
            for extra in (None, 0.0, 0.1):    # both lobes stay solid whatever line is drawn through them
                self.assertEqual(inside(self._loops(lambda m, e=extra: crossing(m, e)), [(0.2, 2), (0, 0.4), (0, 1.5)]),
                                 [True, True, True], extra)
            loops = self._loops(lambda m: m.add_spline().set_open_uniform(
                [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 0)], degree=3))
            self.assertEqual(inside(loops, [(0.25, 0.25)]), [True])
            segs = []
            for i in range(1000):
                y = 3 * i
                segs += [((0, y), (1, y)), ((1, y), (1, y + 1)), ((1, y + 1), (0, y + 1)), ((0, y + 1), (0, y))]
            t0 = time.time()
            self.assertEqual(len(self._loops(lambda m: [m.add_line(a, b) for a, b in segs])), 1000)
            self.assertLess(time.time() - t0, 60.0)
        finally:
            os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL", None)
        loops = self._loops(lambda m: (m.add_circle((0, 0), 0.001), m.add_line((0.001, 0), (10_000_000, 0))))
        self.assertEqual(inside(loops, [(0, 0)]), [True])

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_kernel_faces_high_order_contact_residue_and_hatching(self):
        """Seventeenth review: faces from OCCT (curves touching with equal direction and curvature),
        tiny residual lines worked out on their own, dense parallel lines in near-linear time."""
        import math
        import os
        import time
        from physforge.geometry import dxf_occ
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        def rot(pts, a):
            ca, sa = math.cos(a), math.sin(a)
            return [(ca * x - sa * y, sa * x + ca * y) for x, y in pts]

        curves = [[(-1, 1), (0, -1), (1, 1)], [(-1, .5), (-1 / 3, 1 / 6), (1 / 3, -5 / 6), (1, 1.5)]]
        os.environ["PHYSFORGE_REQUIRE_DXF_KERNEL"] = "1"
        try:
            for k in range(0, 24, 5):
                a = math.radians(15 * k)
                for order in ((0, 1), (1, 0)):   # y = x^2 and y = x^2 + 0.5 x^3: same tangent and curvature
                    def build(m, a=a, order=order):
                        for i in order:
                            pts = curves[i]
                            m.add_spline().set_open_uniform([(x, y, 0) for x, y in rot(pts, a)], degree=len(pts) - 1)
                            close = rot([pts[-1], (1, -2), (-1, -2), pts[0]], a)
                            for p0, p1 in zip(close, close[1:]):
                                m.add_line(p0, p1)
                    probe = rot([(0, -1), (0.9, 0.95), (-0.95, 0.85), (0, 0.5)], a)
                    self.assertEqual(inside(self._loops(build), probe), [True, True, True, False], (k, order))
        finally:
            os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL", None)
        for t in (None, 1e-8, 3e-7, 3.4e-7):    # a residual line along an edge changes nothing
            def rects(m, t=t):
                m.add_lwpolyline([(0, 0), (2, 0), (2, 1), (0, 1)], close=True)
                m.add_lwpolyline([(1, -.5), (3, -.5), (3, .5), (1, .5)], close=True)
                if t:
                    m.add_line((0, 0), (t, 0))
            self.assertEqual(inside(self._loops(rects), [(1.5, .25), (.5, .5), (2.5, -.25), (2.5, .8)]),
                             [True, True, True, False], t)
        v = (math.cos(math.radians(30)), math.sin(math.radians(30)))
        for extra in (False, True):
            def oval(m, extra=extra):
                m.add_ellipse((0, 0), major_axis=(2 * v[0], 2 * v[1], 0), ratio=0.5)
                m.add_circle((1.5 * v[0], 1.5 * v[1]), 0.5)
                if extra:
                    m.add_line((-2 * v[0], -2 * v[1]), (-2 * v[0] - 1e-7, -2 * v[1]))
            self.assertEqual(inside(self._loops(oval), [(0, 0), (1.5 * v[0], 1.5 * v[1])]), [True, True], extra)
        polys = [np.array([[0., i / 5000], [1., i / 5000]]) for i in range(5000)]
        parts = [([(p - p[0], np.zeros(2), p[0])], object()) for p in polys]
        t0 = time.time()
        self.assertEqual(len(dxf_occ._clusters(parts, polys)), 5000)
        self.assertLess(time.time() - t0, 30.0)

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_kernel_axis_lines_tiny_boundary_pieces_and_diagonal_hatching(self):
        """Eighteenth review: an ellipse with its axis drawn (the rectangle around the group is found
        by tight boxes), outlines made partly of tiny pieces, tiny shapes touching an outline, and
        diagonal hatching in near-linear time."""
        import math
        import os
        import time
        from physforge.geometry import dxf_occ
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        os.environ["PHYSFORGE_REQUIRE_DXF_KERNEL"] = "1"
        try:
            for ratio in (0.25, 0.5, 0.9):
                for k in range(0, 36, 5):
                    a = math.radians(10 * k)
                    v = (math.cos(a), math.sin(a))
                    loops = self._loops(lambda m, v=v, ratio=ratio: (
                        m.add_ellipse((0, 0), major_axis=(10 * v[0], 10 * v[1], 0), ratio=ratio),
                        m.add_line((-10 * v[0], -10 * v[1]), (10 * v[0], 10 * v[1]))))
                    nrm = (-v[1], v[0])
                    # (0.8 a, 0.9 b) in the ellipse's own axes is outside it but inside its bounding box
                    corner = (8 * v[0] + 9 * ratio * nrm[0], 8 * v[1] + 9 * ratio * nrm[1])
                    middle = (5 * ratio * nrm[0], 5 * ratio * nrm[1])
                    self.assertEqual(inside(loops, [middle, corner]), [True, False], (ratio, k))
            loops = self._loops(lambda m: m.add_lwpolyline(
                [(0, 0), (1e-7, 0), (2e-7, 0), (3e-7, 0), (1, 0), (1, 1), (0, 1)], close=True))
            self.assertEqual(inside(loops, [(.5, .5), (.01, .01)]), [True, True])
            loops = self._loops(lambda m: [m.add_line(a, b) for a, b in [
                ((1e-7, 0), (1, 0)), ((1, 0), (1, 1)), ((1, 1), (0, 1)), ((0, 1), (0, 0)), ((1, 1), (1 + 1e-7, 1))]])
            self.assertEqual(loops, [])                      # an open square stays open
            for r in (1e-7, 1e-5):
                loops = self._loops(lambda m, r=r: (m.add_lwpolyline([(0, 0), (10, 0), (10, 10), (0, 10)], close=True),
                                                    m.add_circle((r, 5), r)))
                self.assertEqual(inside(loops, [(5, 5), (r, 5)]), [True, True], r)
        finally:
            os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL", None)
        v, n_ = np.array([2 ** -.5, 2 ** -.5]), np.array([-2 ** -.5, 2 ** -.5])
        polys = [np.array([n_ * i / 3000, n_ * i / 3000 + v]) for i in range(3000)]
        parts = [([(p - p[0], np.zeros(2), p[0])], object()) for p in polys]
        t0 = time.time()
        self.assertEqual(len(dxf_occ._clusters(parts, polys)), 3000)
        self.assertLess(time.time() - t0, 30.0)

    @unittest.skipUnless(__import__("importlib").util.find_spec("OCP"), "OpenCASCADE (OCP) not installed")
    def test_kernel_tiny_holes_with_bridges_collinear_gaps_and_fallback_warning(self):
        """Nineteenth review: a tiny hole joined to the outline by a line stays a hole; collinear but
        separate pieces are not touching; hatching at any angle is fast; the plain method warns."""
        import math
        import time
        from physforge.geometry import dxf_occ
        from physforge.geometry.shapes import points_in_loops

        def inside(loops, pts):
            return points_in_loops(loops, np.asarray(pts, float)).tolist() if loops else [False] * len(pts)

        sq = [(0, 0), (10, 0), (10, 10), (0, 10)]
        for r in (1e-6, 1e-5, 1e-3, 0.5):        # (smaller than 1e-7 of the square: merged, test_tiny_shapes)
            loops = self._loops(lambda m, r=r: (m.add_lwpolyline(sq, close=True), m.add_circle((5, 5), r),
                                                m.add_line((0, 5), (5 - r, 5))))
            self.assertEqual(inside(loops, [(5, 5), (2, 2)]), [False, True], r)
        s_ = 1e-5
        loops = self._loops(lambda m: (m.add_lwpolyline(sq, close=True),
                                       m.add_lwpolyline([(5, 5), (5 + s_, 5), (5 + s_, 5 + s_), (5, 5 + s_)], close=True),
                                       m.add_line((0, 5), (4.9999, 5))))
        self.assertEqual(inside(loops, [(5 + s_ / 2, 5 + s_ / 2), (2, 2)]), [False, True])
        self.assertAlmostEqual(float(dxf_occ._seg_seg_many(np.array([0., 0]), np.array([1., 0]),
                                                           np.array([[2., 0]]), np.array([[3., 0]]))[0]), 1.0)
        self.assertAlmostEqual(dxf_occ._seg_dist(np.array([[0., 0], [1, 0]]), np.array([[2., 0], [3, 0]])), 1.0)
        for ang in (30, 45):
            a = math.radians(ang)
            v, n_ = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
            polys = [np.array([n_ * i / 4000, n_ * i / 4000 + v]) for i in range(4000)]
            parts = [([(p - p[0], np.zeros(2), p[0])], object()) for p in polys]
            t0 = time.time()
            self.assertEqual(len(dxf_occ._clusters(parts, polys)), 4000)
            self.assertLess(time.time() - t0, 20.0, ang)
        keep = dxf_occ.available
        dxf_occ.available = lambda: False
        try:
            import ezdxf
            from physforge.geometry import cadio as cio
            doc = ezdxf.new()
            doc.modelspace().add_lwpolyline([(0, 0), (2, 0), (2, 1), (0, 1)], close=True)
            with tempfile.TemporaryDirectory() as d:
                path = Path(d) / "w.dxf"
                doc.saveas(path)
                self.assertTrue(cio.read_dxf(path).get("warnings"))
        finally:
            dxf_occ.available = keep

    def test_mixed_outline_closes_at_any_size_and_place(self):
        def outline(o, s):
            def build(m):
                m.add_line((o, o), (o + 4 * s, o))
                m.add_arc((o + 4 * s, o + s), s, -90, 90)
                m.add_spline().set_open_uniform(
                    [(o + 4 * s, o + 2 * s, 0), (o + 2 * s, o + 3 * s, 0), (o, o + 2 * s, 0)], degree=2)
                m.add_line((o, o + 2 * s), (o, o))
            return build
        for s, o in ((1e-8, 0.0), (1e-8, 1e6), (1.0, 0.0), (1.0, 1e10), (1e8, 1e10)):
            self.assertEqual(len(self._loops(outline(o, s))), 1, (s, o))

    def test_many_control_points_and_circles(self):
        th = np.linspace(0, 20, 20005)

        def wave(m):
            m.add_spline().set_open_uniform([(x, np.sin(x), 0) for x in th], degree=3)
            m.add_line((20, np.sin(20)), (0, 0))
        loops = self._loops(wave)
        self.assertGreaterEqual(len(loops), 1)          # the closing line crosses the wave: lobes
        self.assertLess(sum(len(lp) for lp in loops), 1_000_000)
        loops = self._loops(lambda m: m.add_circle((5, 5), 2))
        r = np.linalg.norm(loops[0] - [5, 5], axis=1)
        self.assertLess(float(np.abs(r - 2).max()), 1e-6)          # vertices on the circle
        self.assertGreater(float(r.min()), 2 * (1 - 1e-6))


class CCLRoundTrip(unittest.TestCase):
    def _case(self):
        from physforge.physics.cfd.module import template_cases
        return json.loads(json.dumps(template_cases()["natural_convection"][1]))

    def test_thermal_expansion_survives(self):
        src = self._case()
        src["material"]["thermal_expansion"] = 0.001
        src["model"]["reference_temperature"] = 321.0
        back, _ = cfx.ccl_to_case(cfx.parse_ccl(cfx.case_to_ccl(src)))
        self.assertAlmostEqual(back["material"]["thermal_expansion"], 0.001)
        self.assertAlmostEqual(back["model"]["reference_temperature"], 321.0)
        self.assertTrue(any(back["model"]["gravity"]))

    def test_zero_inlet_speed_is_kept(self):
        from physforge.physics.cfd.module import template_cases
        src = json.loads(json.dumps(template_cases()["heated_block"][1]))
        text = cfx.case_to_ccl(src).replace("Normal Speed = 0.2 [m s^-1]", "Normal Speed = 0 [m s^-1]")
        back, _ = cfx.ccl_to_case(cfx.parse_ccl(text))
        self.assertEqual(back["boundaries"]["xmin"]["speed"], 0.0)
        text = cfx.case_to_ccl(src).replace("Normal Speed = 0.2 [m s^-1]", "Normal Speed = Unknown")
        back, notes = cfx.ccl_to_case(cfx.parse_ccl(text))
        self.assertEqual(back["boundaries"]["xmin"]["speed"], 1.0)
        self.assertTrue(any("속도를 읽지 못해" in n for n in notes))
        cart = ("Option = Cartesian Velocity Components\n          U Velocity = 0 [m s^-1]\n"
                "          V Velocity = 0 [m s^-1]\n          W Velocity = 0 [m s^-1]")
        text = cfx.case_to_ccl(src).replace("Normal Speed = 0.2 [m s^-1]\n          Option = Normal Speed", cart)
        self.assertIn("U Velocity = 0", text)
        back, notes = cfx.ccl_to_case(cfx.parse_ccl(text))
        self.assertEqual(back["boundaries"]["xmin"]["speed"], 0.0)
        self.assertFalse(any("속도를 읽지 못해" in n for n in notes))
        text = text.replace("V Velocity = 0 [m s^-1]", "V Velocity = 2 [m s^-1]")
        back, _ = cfx.ccl_to_case(cfx.parse_ccl(text))
        self.assertAlmostEqual(back["boundaries"]["xmin"]["speed"], 2.0)


if __name__ == "__main__":
    unittest.main()
