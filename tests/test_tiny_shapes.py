"""Closed shapes far smaller than the drawing are merged with what they lie in, and never take the
outline that runs through them with them (R20-4 and what was found while solving it)."""
import math
import os
import unittest

import numpy as np

from physforge.geometry import cadio, dxf_occ
from tests.test_review_fixes_6 import SQUARE, KernelRequired, inside, read


def area(loop):
    p = np.asarray(loop) - loop[0]
    q = np.roll(p, -1, axis=0)
    return abs(0.5 * float((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum()))


class TinyShapesAreMerged(KernelRequired):
    def test_each_place_a_tiny_circle_can_be_in(self):
        for r in (2e-7, 5e-8, 1e-9, 1e-13):
            for where in ((5, 5), (1e-5 + r, 5), (r, 5), (0, 5), (-r, 5), (-1e-5 - r, 5), (-5, 5), (0, 0)):
                out = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_circle(where, r)))
                self.assertEqual(len(out["loops"]), 1, (r, where))
                self.assertAlmostEqual(area(out["loops"][0]), 100.0, delta=1e-4)
                apart = where not in ((r, 5), (0, 5), (-r, 5), (0, 0))
                if apart:                    # a shape of its own is gone: that is said
                    self.assertIn("아주 작은 닫힌 도형 1개", out["warnings"][0], (r, where))

    def test_round_wall_at_every_angle(self):
        """R20-4: a tiny circle touching a round wall from inside was left as a hole."""
        for k in range(60):
            a = 2 * math.pi * k / 60 + 1.75e-6
            v = np.array([math.cos(a), math.sin(a)])
            for r in (5e-8, 5e-7):
                loops = read(lambda m: (m.add_circle((0, 0), 10), m.add_circle(tuple(v * (10 - r)), r)))["loops"]
                self.assertEqual(len(loops), 1, (k, r))

    def test_sizes_far_apart(self):
        """Of two circles 1e13 and more apart in size the large one stays, exactly."""
        import warnings
        for r in (1e-13, 1e-300, 1e300, 1e307):
            with warnings.catch_warnings():
                warnings.simplefilter("error")
                big = max(r, 1)
                out = read(lambda m: (m.add_circle((0, 0), min(r, 1)), m.add_circle((3 * big, 0), big)))
            self.assertEqual(len(out["loops"]), 1, r)
            self.assertNotIn("inf", out["warnings"][0])
            q = out["loops"][0] / big - [3, 0]
            self.assertLess(float(np.abs(np.hypot(q[:, 0], q[:, 1]) - 1).max()), 1e-12, r)

    def test_ordinary_small_shapes_stay(self):
        for r in (1e-5, 1e-3, 0.1):
            out = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_circle((5, 5), r)))
            self.assertEqual((len(out["loops"]), out.get("warnings")), (2, None), r)
            self.assertEqual(inside(out["loops"], [(5, 5), (2, 2)]), [False, True], r)

    def test_open_lines_do_not_count_as_the_drawing(self):
        """Only closed outlines are something to be merged with: a long line is not."""
        for r in (1e-3, 1e-9):
            loops = read(lambda m: (m.add_line((r, 0), (1e7, 0)), m.add_circle((0, 0), r)))["loops"]
            self.assertEqual(inside(loops, [(0, 0)]), [True], r)

    def test_without_the_kernel(self):
        keep, cadio.USE_KERNEL = cadio.USE_KERNEL, False
        try:
            out = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_circle((5, 5), 5e-8)))
            self.assertEqual(len(out["loops"]), 1)
            self.assertIn("아주 작은 닫힌 도형 1개", out["warnings"][-1])
        finally:
            cadio.USE_KERNEL = keep


class OutlinesThroughTinyShapes(KernelRequired):
    """An outline that runs through a tiny closed shape used to disappear without a word."""

    def one_square(self, build, note, delta=1e-3):
        out = read(build)
        big = max((area(lp) for lp in out["loops"]), default=0.0)
        self.assertAlmostEqual(big, 100.0, delta=delta, msg=str(note))
        self.assertFalse([w for w in out.get("warnings", []) if "OpenCASCADE" in w], note)

    def rest(self, m):
        for a, b in (((10, 0), (0, 0)), ((0, 0), (0, 10)), ((0, 10), (10, 10))):
            m.add_line(a, b)

    def test_shape_between_two_lines(self):
        for s in np.logspace(-9.5, -3, 27):
            def ring(m):
                m.add_circle((10, 5), s)
                m.add_line((10, 5 - s), (10, 0))
                m.add_line((10, 5 + s), (10, 10))
                self.rest(m)
            self.one_square(ring, ("circle", s))

            def many(m, n=60):               # the same circle drawn in short steps
                at = [(10 + s * math.cos(a), 5 + s * math.sin(a)) for a in 2 * math.pi * np.arange(n) / n]
                m.add_lwpolyline(at, close=True)
                m.add_line(at[3 * n // 4], (10, 0))
                m.add_line(at[n // 4], (10, 10))
                self.rest(m)
            self.one_square(many, ("steps", s))

    def test_curls(self):
        """A polyline that crosses itself many times in a tiny place, also where sizes are close to the
        kernel's own limit (1e-9): its face maker then loses the outline or finds none."""
        rng = np.random.default_rng(5)
        for n in range(400):
            s = 10 * 10 ** rng.uniform(-9.5, -4)
            curl = [(10 + s * x, 5 + s * y) for x, y in rng.uniform(-1, 1, (int(rng.integers(3, 14)), 2))]
            a = rng.uniform(0, 2 * math.pi)
            turn = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
            pts = (np.array([(0, 0), (10, 0), *curl, (10, 10), (0, 10)]) @ turn + rng.uniform(-50, 50, 2)).tolist()
            self.one_square(lambda m: m.add_lwpolyline(pts, close=True), (n, s), delta=40 * s + 1e-6)

    def test_a_curve_in_tiny_steps_is_not_gathered_into_one_point(self):
        for n in (400, 4000):
            r = 1e-3                         # steps down to 1e-7 of the square
            at = [(10 + r * math.cos(a), 5 + r * math.sin(a)) for a in 2 * math.pi * np.arange(n) / n]
            loops = read(lambda m: (m.add_lwpolyline(SQUARE, close=True), m.add_lwpolyline(at, close=True)))["loops"]
            self.assertEqual(inside(loops, [(10 + r / 2, 5), (10 - r / 2, 5), (10 + 2 * r, 5)]), [True, True, False], n)

    def test_thin_plates_stay(self):
        """A plate thinner than any limit here is not gathered away (found in the 29th review)."""
        c_shape = [(0, 0), (10, 0), (10, 2), (2, 2), (2, 8), (10, 8), (10, 10), (0, 10)]
        for width in (1e-4, 1e-6, 1e-7):
            for x1 in (8, 2.01):             # its tip is inside the extent of the drawing: that alone does not tell
                loops = read(lambda m: (m.add_lwpolyline(c_shape, close=True), m.add_lwpolyline(
                    [(2, 5), (x1, 5), (x1, 5 + width), (2, 5 + width)], close=True)))["loops"]
                self.assertEqual(inside(loops, [((2 + x1) / 2, 5 + width / 2), (1, 5), (5, 6)]), [True, True, False],
                                 (width, x1))
        for n in (20, 400):                  # teeth 5e-7 wide, 1e-3 long
            teeth = [p for i in range(n) for y in [5 + i / n]
                     for p in ((10, y), (10.001, y), (10.001, y + 5e-7), (10, y + 5e-7))]
            loops = read(lambda m: m.add_lwpolyline([(0, 0), (10, 0), *teeth, (10, 10), (0, 10)], close=True))["loops"]
            self.assertTrue(all(inside(loops, [(10.0005, 5 + i / n + 2.5e-7) for i in range(n)])), n)

    def test_thin_plate_beside_a_tangle(self):
        """Gathering the tangle takes neither the plate nor the body (found in the 30th review)."""
        knots = [[(2, 1), (-1, -1), (3, -1), (-1, -2), (4, 0)],
                 [(-1, 3), (4, -4), (1, 4), (-3, -3), (4, -3), (-2, -1), (-4, 2)],
                 [(2.8, -6.4), (-5.7, -5.3), (-1.8, 7.9)]]
        for knot, length in ((0, 0.001), (0, 0.0023), (0, 0.003), (1, 0.01), (2, 0.01)):
            size, width = (1e-7, 5e-7) if knot < 2 else (1e-8, 2.2e-7)
            body = [(0, 0), (10, 0), (10, 2), (2, 2), (2, 8), (10, 8),
                    *(np.array(knots[knot]) * size + 10).tolist(), (0, 10)]
            out = read(lambda m: (m.add_lwpolyline(body, close=True), m.add_lwpolyline(
                [(2, 5), (2 + length, 5), (2 + length, 5 + width), (2, 5 + width)], close=True)))
            probes = [(2 + 0.75 * length, 5 + width / 2), (1, 5), (5, 6)]
            self.assertEqual(inside(out["loops"], probes), [True, True, False], (knot, length))
            self.assertNotIn("빠졌습니다", " ".join(out.get("warnings", [])))

    def test_a_plate_away_from_the_tangle_is_not_touched(self):
        """Widening plates, and plates that end inside the wall, keep their narrow end (31st review)."""
        knot = 10 + 1e-9 * np.array([[-174, -39], [38, 102], [-208, -258], [-21, 155], [33, 84], [-238, -236]])
        body = [(0, 0), (10, 0), (10, 2), (2, 2), (2, 8), (10, 8), *knot.tolist(), (0, 10)]
        a = 1.2
        turn = 100 * np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])

        def at(p):
            return np.asarray(p) @ turn + [200000, -900000]
        for w0, w1, deep in ((4e-7, 3.9e-6, 0), (4e-7, 4e-7, 1e-7), (9e-7, 9e-7, 5e-7), (6e-8, 1e-4, 1e-7), (3e-6, 2e-3, 3e-6)):
            plate = [(2 - deep, 5), (2.01, 5), (2.01, 5 + w1), (2 - deep, 5 + w0)]
            loops = read(lambda m: (m.add_lwpolyline(at(body), close=True), m.add_lwpolyline(at(plate), close=True)))["loops"]
            probes = [(2 + x, 5 + 0.6 * (w0 + (w1 - w0) * x / 0.01)) for x in (1e-4, 1e-3, 5e-3, 9e-3)]
            self.assertEqual(inside(loops, at([*probes, (1, 5), (5, 6)])), [True] * 5 + [False], (w0, w1, deep))

    def test_steps_and_notches_away_from_the_tangle_stay(self):
        """Only the spots that have to be are gathered (32nd review: a notch became two slopes)."""
        knot = (10 + 1e-9 * np.array([[-174, -39], [38, 102], [-208, -258], [-21, 155], [33, 84], [-238, -236]])).tolist()
        notch = [(1.996, 5), (2.5, 5), (2.5, 5.000002), (2.3, 5.000002), (2.3, 5.0000008), (2.2, 5.0000008), (2.2, 5.000002),
                 (1.996, 5.000002)]
        steps = [(2, 5), (2.03, 5), (2.03, 5 + 4e-7), (2.02, 5 + 4e-7), (2.02, 5 + 9e-7), (2.01, 5 + 9e-7), (2.01, 5 + 3e-6), (2, 5 + 3e-6)]
        for plate, probes, answer in (
                (notch, [(2.1, 5.0000016), (2.15, 5.0000012), (2.25, 5.0000004), (2.25, 5.0000012), (2.4, 5.0000016)], [1, 1, 1, 0, 1]),
                (steps, [(2.005, 5 + 2.7e-6), (2.015, 5 + 8e-7), (2.015, 5 + 1.2e-6), (2.025, 5 + 3.5e-7), (2.025, 5 + 6e-7)], [1, 1, 0, 1, 0])):
            out = read(lambda m: (m.add_lwpolyline(
                [(0, 0), (10, 0), (10, 2), (2, 2), (2, 8), (10, 8), *knot, (0, 10)], close=True), m.add_lwpolyline(plate, close=True)))
            self.assertIn("모았습니다 (1곳", out["warnings"][0])
            self.assertEqual(inside(out["loops"], [*probes, (1, 5), (5, 7)]), [bool(x) for x in answer] + [True, False])

    def test_which_spots_are_needed(self):
        rng = np.random.default_rng(32)
        for n in (1, 2, 5, 40, 300):
            for some in (1, 2, 4):
                need, seen = set(rng.choice(n, min(some, n), replace=False).tolist()), []

                def works(spots):
                    seen.append(spots)
                    return need <= set(spots)
                self.assertEqual(set(dxf_occ._needed(list(range(n)), works)), need)
                self.assertLessEqual(len(seen), dxf_occ.GATHER_RUNS)
        got = dxf_occ._needed(list(range(1000)), lambda spots: set(range(0, 1000, 3)) <= set(spots))
        self.assertLessEqual(set(range(0, 1000, 3)), set(got))        # out of tries: too many stay, none is missing

    def test_lost_boundary_is_noticed(self):
        """Outlines that do not cover the edges they were made from are made again with small tangles
        gathered; if no try covers them all, the best one is used and what is missing is told."""
        from unittest import mock
        reaches = []

        def spots(group, ends, polys, reach):
            reaches.append(reach)
            return [((0, 0), {group[0]})]

        def draw(m):
            m.add_lwpolyline(SQUARE, close=True)
            m.add_circle((10, 5), 1)
        place = np.zeros(2)
        with mock.patch.object(dxf_occ, "_spots", spots), \
                mock.patch.object(dxf_occ, "_lacking", mock.Mock(side_effect=[(3, place), (2, place), (0.0, None)])):
            out = read(draw)
        # the first try gathers nothing; of two tries that gather the same only one is made
        self.assertEqual(len(reaches), 3)
        self.assertAlmostEqual(reaches[2] / reaches[0], 10.0)
        self.assertAlmostEqual(area(out["loops"][0]), 100 + math.pi / 2, delta=1e-3)
        self.assertIn("점으로 모았습니다", out["warnings"][0])

        os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL")
        with mock.patch.object(dxf_occ, "_lacking", return_value=(3.0, place)):
            out = read(draw)
        self.assertIn("빠졌습니다", out["warnings"][0])
        self.assertAlmostEqual(area(out["loops"][0]), 100 + math.pi / 2, delta=1e-3)

    def test_the_outline_that_lacks_less_is_used(self):
        from unittest import mock
        square = np.array(SQUARE, float)
        os.environ.pop("PHYSFORGE_REQUIRE_DXF_KERNEL")
        for left, kept in ((1.0, 100.0), (30.0, 101.0)):
            small = dxf_occ.Outline(square + [0, 0], [], np.zeros(2))
            err = dxf_occ.Lost([small], left, np.zeros(2), lambda loops: (5.0, np.ones(2)))
            with mock.patch.object(dxf_occ, "_fuse_cluster", side_effect=err):
                out = read(lambda m: m.add_lwpolyline([(0, 0), (10.1, 0), (10.1, 10), (0, 10)], close=True))
            self.assertAlmostEqual(area(out["loops"][0]), kept, delta=1e-6)
            self.assertIn("빠졌습니다", out["warnings"][0])

    def test_what_lacking_means(self):
        square = np.array(SQUARE, float)
        sides = [np.array([a, b]) for a, b in zip(square, np.roll(square, -1, axis=0))]
        chord, bump = np.array([[0.0, 0], [10, 10]]), np.array([[0.0, 0], [-1, 5], [0, 10]])
        plate = [np.array([(10.0, 5), (10.003, 5)]), np.array([(10.003, 5), (10.003, 5 + 5e-7)])]

        def lack(loops, polys, slack=1e-6):
            return dxf_occ._lacking(loops, polys, [slack] * len(polys))
        self.assertEqual(lack([square], [*sides, chord]), (0.0, None))
        self.assertGreater(lack([square], [*sides, bump])[0], 7)
        length, place = lack([square], [*sides, *plate])      # the far end counts, not only the middle
        self.assertGreater(length, 0.002)
        self.assertAlmostEqual(place[0], 10.003)
        self.assertEqual(lack([square], [side + [0, 5e-7] for side in sides])[0], 0.0)
        self.assertGreater(lack([square], [side - [2e-6, 2e-6] for side in sides])[0], 10)
        self.assertAlmostEqual(lack([], sides)[0], 40)


if __name__ == "__main__":
    unittest.main()
