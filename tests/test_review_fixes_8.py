"""Problems found by the 22nd and 23rd independent review: 95 % intervals from few records, and the calculated times."""
from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np
from scipy.stats import t as student

from physforge.core import estimate, identify
from physforge.core.case import CaseError
from physforge.core.forward import ForwardError
from physforge.core.measurement import Column, Segment


def run(model, segments, unknowns, **method):
    with tempfile.TemporaryDirectory() as d:
        store = identify._Store(Path(d) / "store", "test", False)
        m = {**identify.METHOD, "global": "none", "jobs": 1, **method}
        p = identify.Problem(unknowns, {}, segments, model, store, 1, m["loss_scale"] or np.inf, lambda e: None, None)
        p.folder = Path(d)
        try:
            return identify._Identification(p, m, [], model).run()
        finally:
            p.close()
            store.close()


class Model:
    starts_from_measurements = False

    def __init__(self, f, t=None):
        self.f, self.t = f, t

    def run(self, p, s):
        out = {}
        for c in s.outputs:
            t = c.t if self.t is None else np.asarray(self.t, float)
            out[c.key] = (t, self.f(p, t))
        return out


def segment(i, sigma=0.1, **columns):
    return Segment(str(i), str(i), str(i), "fit", 0.0, 1.0, {}, outputs=[Column(k, k, {}, t, y, sigma) for k, (t, y) in columns.items()])


def line(lengths, tells=None):
    """Records of y = a + b x, x from -1 to 1 (or less: how much of b a record shows)."""
    return [np.c_[np.ones(m), np.linspace(-1, 1, m) * k] for m, k in zip(lengths, tells or [1] * len(lengths))]


def contains(records, spread, noise, trials=3000, seed=1):
    """How often the intervals contain the truth; every record has values of its own, scattered by spread."""
    rng, n = np.random.default_rng(seed), records[0].shape[1]
    J, groups = np.vstack(records), np.repeat(np.arange(len(records)), [len(x) for x in records])
    solve, hit = np.linalg.pinv(J), np.zeros(n)
    exact, first, asked = estimate.multiplier, [], [0]

    def multiplier(*a):                                        # depends on J only: the same calls in every trial
        if len(first) <= asked[0]:
            first.append(exact(*a))
        asked[0] += 1
        return first[asked[0] - 1]
    with mock.patch.object(estimate, "multiplier", multiplier):
        for _ in range(trials):
            asked[0] = 0
            r = np.concatenate([x @ rng.normal(0, spread, n) + rng.normal(0, noise, len(x)) for x in records])
            off = solve @ r
            know = estimate.knowledge(J / noise, (r - J @ off) / noise, groups, np.zeros(n), np.full(n, 0.2))
            hit += np.abs(off) <= know.half * 0.2
    return hit / trials


class FewRecords(unittest.TestCase):
    """R22-1, R23-1, R23-2: records that tell unequally much, or different things, were counted as if all told the same."""

    def test_equal_records_give_student_t(self):
        for g in (2, 3, 5, 12):
            means = np.arange(g) - (g - 1) / 2
            half = estimate.knowledge(np.full((30 * g, 1), 10.0), np.repeat(means, 30), np.repeat(np.arange(g), 30), np.zeros(1), np.ones(1)).half[0]
            self.assertAlmostEqual(half * 10 / (student.ppf(0.975, g - 1) * np.std(means, ddof=1) / np.sqrt(g)), 1, delta=0.01)

    def test_records_of_different_length(self):
        for lengths in ((10, 100, 1000), (100, 1000), (30, 50, 80, 200, 500, 60)):
            for spread, noise in ((0.1, 0.005), (0.02, 0.1)):
                part = contains(line(lengths), spread, noise)
                self.assertTrue(np.all((part > 0.935) & (part < 0.985)), (lengths, spread, part))

    def test_only_some_records_tell_the_value(self):
        for few in (2, 3):                                     # b shows in 2 or 3 of 8 records
            part = contains(line([60] * 8, [1] * few + [0] * (8 - few)), 0.1, 0.01)
            self.assertGreater(part.min(), 0.935, (few, part))

    def test_records_that_tell_three_values_together(self):
        ways = np.array([[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]], float)
        for times in (1, 2):                                   # 4 and 8 records
            part = contains([np.repeat(w[None], 40, 0) for w in np.repeat(ways, times, 0)], 0.1, 0.005)
            self.assertTrue(np.all((part > 0.935) & (part < 0.975)), (times, part))

    def test_a_record_that_tells_a_thousand_times_more(self):
        rng = np.random.default_rng(23)
        J, r = np.concatenate([np.ones(30), 1000 * np.ones(30)])[:, None], rng.normal(0, 1, 60)
        know = estimate.knowledge(J, r, np.repeat([0, 1], 30), np.zeros(1), np.full(1, 0.02))
        self.assertTrue(np.all(np.isfinite(know.half)) and know.half[0] > 0)

    def test_multipliers_against_random_numbers(self):
        rng = np.random.default_rng(5)
        for _ in range(6):
            g, m = int(rng.integers(2, 9)), int(rng.integers(9, 20))
            answer, moves = rng.normal(size=m), rng.normal(size=(g, m)) * rng.lognormal(0, 1, (g, 1))
            c, z = estimate.multiplier(answer, moves), rng.normal(size=(200000, m))
            x = z @ moves.T
            seen = np.sqrt((g - 1) / g * np.sum((x - x.mean(axis=1, keepdims=True)) ** 2, axis=1))
            self.assertAlmostEqual(np.mean(np.abs(z @ answer) > c * seen), 0.05, delta=0.003)

    def test_a_small_multiplier_is_found(self):
        c = estimate.multiplier(np.array([1e-3, 0]), np.array([[1.0, 0], [-1.0, 0]]))
        self.assertTrue(0 < c < 0.1, c)


class Clocks(unittest.TestCase):
    """R22-2, R23-4: the calculated times were compared with those of other columns, or the range of a delay was added to
    what may be missing."""

    @staticmethod
    def delay(lo=-0.2, hi=0.2):
        return identify.Unknown("sensor.y.delay", 0.02, lo, hi, False, column="y", kind="delay")

    def test_every_column_has_its_own_times(self):
        first, second = np.linspace(0, 0.4, 20), np.linspace(0.6, 1, 20)
        doc = run(Model(lambda p, t: p["a"] * t), [segment(i, y=(first, first), z=(second, second)) for i in range(3)],
                  [identify.Unknown("a", 0.5, 0, 2, False)])
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertAlmostEqual(doc["parameters"][0]["value"], 1, delta=1e-4)

    def test_a_clock_that_is_looked_for_may_be_off(self):
        t = np.linspace(0, 1, 100)
        for clock in (t, t - 0.08):                            # from the start of the segment, or on the shifted clock
            doc = run(Model(lambda p, x: np.sin(5 * x), clock), [segment(i, 0.01, y=(t, np.sin(5 * (t - 0.08)))) for i in range(3)], [self.delay()])
            self.assertAlmostEqual(doc["parameters"][0]["value"], 0.08, delta=1e-3)
            self.assertTrue(doc["accepted"], doc["rejected_because"])
            self.assertIn("비교에서 뺐습니다", " ".join(doc["warnings"]))

    def test_a_model_that_starts_from_the_measured_state(self):
        class Shifted(Model):
            starts_from_measurements = True                    # its clock moves with every delay that is tried
        t = np.linspace(0, 1, 100)
        doc = run(Shifted(lambda p, x: np.sin(5 * x)), [segment(i, 0.01, y=(t, np.sin(5 * (t - 0.08)))) for i in range(3)], [self.delay()])
        self.assertAlmostEqual(doc["parameters"][0]["value"], 0.08, delta=1e-3)

    def test_half_a_calculation_is_not_stretched(self):
        t = np.linspace(0, 1, 101)
        for wide in (0.03, 0.5):
            with self.assertRaisesRegex(CaseError, "덮지 못합니다"):
                run(Model(lambda p, x: p["a"] * x, np.linspace(0, 0.5, 51)), [segment(i, 0.001, y=(t, np.minimum(t, 0.5))) for i in range(4)],
                    [identify.Unknown("a", 0.3, 0, 2, False), self.delay(-wide, wide)])

    def test_every_delay_is_compared_with_the_same_samples(self):
        t = np.linspace(0, 1, 101)
        s = segment(0, y=(t, t))
        k = identify._overlap(t, s.outputs[0], s, (-0.1, 0.3))
        self.assertTrue(np.allclose((t[k][0], t[k][-1]), (0.3, 0.9), atol=0.011), t[k])
        with self.assertRaisesRegex(identify.ForwardError, "범위를 좁히거나"):
            identify._overlap(t, s.outputs[0], s, (-0.8, 0.8))

    def test_another_clock_is_still_noticed(self):
        t = np.linspace(0, 1, 100)
        for unknown in (self.delay(), identify.Unknown("a", 0.5, 0, 2, False)):
            with self.assertRaisesRegex(CaseError, "덮지 못합니다"):
                run(Model(lambda p, x: 0 * x, t + 2), [segment(i, y=(t, t)) for i in range(2)], [unknown])

    def test_a_calculation_that_ends_early_fails_for_that_value_only(self):
        class Early(Model):
            def run(self, p, s):
                t = np.linspace(0, 1 if p["a"] < 1.5 else 0.5, 101)
                return {"y": (t, p["a"] * t)}
        t = np.linspace(0, 1, 101)
        doc = run(Early(None), [segment(i, 0.01, y=(t, t)) for i in range(3)], [identify.Unknown("a", 1.4, 0, 2, False)])
        self.assertAlmostEqual(doc["parameters"][0]["value"], 1, delta=1e-3)

    def test_the_same_time_twice(self):
        t = np.repeat([0, 0.25, 0.5, 0.75, 0.99], 2)
        s = segment(0, y=(np.array([0, 0.5, 1.0]), np.ones(3)))
        identify._check_times(t, s.outputs[0], s, (0.0, 0.0))


class CalculatedPoints(unittest.TestCase):
    def test_every_set_of_values_counts_once(self):
        seen, t = set(), np.linspace(0, 1, 40)
        m = Model(lambda p, t: p["a"] + p["b"] * t)
        calculate = m.run
        m.run = lambda p, s: seen.add((p["a"], p["b"])) or calculate(p, s)
        rng = np.random.default_rng(0)
        doc = run(m, [segment(i, y=(t, 0.3 + 0.6 * t + rng.normal(0, 0.1, 40))) for i in range(6)], [identify.Unknown(k, 0.5, 0, 1, False) for k in "ab"])
        self.assertEqual(doc["calculated_points"], len(seen))


class TheSameFolderTwice(unittest.TestCase):
    def test_each_calculation_reads_its_own(self):
        """Started twice by mistake, or continued twice: the results of the two are not mixed up."""
        for resume in (False, True):
            with tempfile.TemporaryDirectory() as d:
                first = identify._Store(Path(d), "test", False)
                first.put("0", [np.zeros(1)])
                stores = [first, identify._Store(Path(d), "test", resume)]
                for k in range(20):
                    for s in stores[::1 if k % 3 else -1]:
                        s.put(f"{k}", [np.full(4, k + 100.0 * stores.index(s))])
                for n, s in enumerate(stores):
                    for k in range(20):
                        self.assertEqual(s.get(f"{k}")[0].tolist(), [k + 100.0 * n] * 4)
                    s.close()
                again = identify._Store(Path(d), "test", True)
                self.assertTrue(again.resumed)
                self.assertTrue(all(again.get(f"{k}")[0][0] % 100 == k for k in range(20)))
                again.close()


class Jumps:
    """y = a cos(k t) + b t, and jumps: a little change of a or b makes every sample jump by about size."""
    starts_from_measurements = False

    def __init__(self, size, fine=3e4, stops=None):
        self.size, self.stops = size, stops
        rng = np.random.default_rng(3)
        self.f, self.p = rng.normal(size=(4, 8, 2)) * fine, rng.uniform(0, 6.28, (4, 8))
        self.mix = rng.normal(size=(4, 8, 60)) / 2

    def values(self, i, p, t):
        z = np.sin(self.f[i] @ np.array([p["a"], p["b"]]) + self.p[i])
        return p["a"] * np.cos((1 + i) * t) + p["b"] * t + self.size * z @ self.mix[i]

    def run(self, p, s):
        if self.stops and p["a"] < self.stops:
            raise identify.ForwardError("nothing here")
        t = s.outputs[0].t
        return {"y": (t, self.values(int(s.id), p, t))}


TWO = [identify.Unknown("a", 0.9, 0, 2, False), identify.Unknown("b", 1.4, 0, 3, False)]
ALL = np.ones(2, bool)


def jumping(size, seed, sigma=0.05, truth=(1.0, 1.0), **more):
    """Four records of a model that jumps by size, and what identification makes of them."""
    m, rng, t = Jumps(size, **more), np.random.default_rng(seed), np.linspace(0, 1, 60)
    return m, [segment(i, sigma, y=(t, m.values(i, dict(zip("ab", truth)), t) + rng.normal(0, sigma, 60))) for i in range(4)]


def waves(rng, records, values, samples, size=0.1, lengths=(1.2, 3.5)):
    """Jumps of every length, size: as a part of the noise; f(record, u)."""
    f, z, mix = 10 ** rng.uniform(*lengths, (records, 30)), rng.uniform(0, 6.28, (records, 30)), rng.normal(size=(records, 30, samples))
    way, a = rng.normal(size=(records, 30, values)), f ** -0.2
    way *= (f / np.linalg.norm(way, axis=2))[..., None]
    a *= size * np.sqrt(2) / np.linalg.norm(a, axis=1, keepdims=True)
    return lambda i, u: a[i] * np.sin(way[i] @ u + z[i]) @ mix[i]


class ModelsThatJump(unittest.TestCase):
    def test_the_intervals_contain_the_truth(self):
        """Jumps of half the noise and of twice the noise: values are found, and the intervals say what they are worth."""
        for size in (0.025, 0.1):
            inside, wide = [], []
            for seed in range(10):
                doc = run(*(lambda m, s: (m, s))(*jumping(size, seed)), TWO, precision=0.3)
                self.assertTrue(doc["accepted"], doc["rejected_because"])
                self.assertAlmostEqual(doc["model_jitter"] / (size / 0.05), 1, delta=0.4)
                self.assertTrue(any("들쭉날쭉" in w for w in doc["warnings"]))
                for p in doc["parameters"]:
                    self.assertEqual(p["verdict"], "determined")
                    inside.append(p["ci95"][0] <= 1 <= p["ci95"][1])
                    wide.append(p["ci95"][1] - p["ci95"][0])
            self.assertGreaterEqual(np.mean(inside), 0.9, size)
            self.assertLess(np.median(wide), 0.2 if size < 0.05 else 0.4)      # and not by saying nothing

    def test_jumps_that_all_records_share(self):
        """Comparing the records does not show them, nor is there anything to compare with one record."""
        for records in (4, 1):
            inside = []
            for seed in range(16):
                rng, t = np.random.default_rng(100 + seed), np.linspace(0, 1, 60)
                m = Jumps(0.1)
                m.f[:], m.p[:] = rng.normal(size=(8, 2)) * 3e4, rng.uniform(0, 6.28, 8)
                m.mix[:] = np.cumsum(rng.normal(size=(8, 60)), axis=1) / 12
                doc = run(m, [segment(i, y=(t, m.values(i, {"a": 1, "b": 1}, t) + rng.normal(0, 0.05, 60))) for i in range(records)], TWO, precision=0.3)
                inside += [p["ci95"] is None or p["ci95"][0] <= 1 <= p["ci95"][1] for p in doc["parameters"]]
            self.assertGreaterEqual(np.mean(inside), 0.9, records)

    def test_a_smooth_model_is_not_touched(self):
        m, segments = jumping(0.0, 1)
        with mock.patch.object(estimate, "settle", side_effect=AssertionError):
            doc = run(m, segments, TWO)
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertIsNone(doc["model_jitter"])

    def test_curved_is_not_jumping(self):
        """The answer is known to 1e-5 of the range and the model is far from linear over a tenth of it."""
        t = np.linspace(0, 1, 200)

        def evaluate(us):
            return [(np.exp(-t / (0.01 + u[0] ** 2)) * (1 + u[1] ** 3) + u[1] * t) * 1e4 for u in us]
        y = evaluate([np.array([0.6, 0.4])])[0]
        shifted = lambda us: [r - y for r in evaluate(us)]
        for start in np.random.default_rng(1).uniform(0.35, 0.65, (10, 2)):
            fit = estimate.least_squares(shifted, start, ALL, 0.002)
            self.assertFalse(estimate.unsteady(shifted, fit, ALL, 0.002, np.inf, 200))

    def test_a_vibration_is_not_jumping(self):
        """Far from the answer the phase wraps around, near to it all is smooth."""
        t, low, high = np.arange(0, 10, 0.02), np.array([1, 0.01, 0.1]), np.array([10, 1, 1.0])
        seen = 0
        for seed in range(20):
            rng = np.random.default_rng(seed)
            u, sigma = rng.uniform(0.2, 0.8, 3), 10 ** rng.uniform(-4, -1)

            def swing(u):
                w, d, a = low + (high - low) * u
                return a * np.exp(-d * t) * np.cos(w * t)
            y = swing(u) + rng.normal(0, sigma, len(t))
            evaluate = lambda us: [(swing(u) - y) / sigma for u in us]
            fit = estimate.least_squares(evaluate, u + rng.normal(0, 0.005, 3), np.ones(3, bool), 0.002)
            seen += estimate.unsteady(evaluate, fit, np.ones(3, bool), 0.002, np.inf, len(t))
        self.assertLessEqual(seen, 2)                               # it was more than half of them

    def test_smooth_shapes_are_not_jumping(self):
        """R24-1: what falls faster than the square, answers at a limit, and a model that ends close to the answer."""
        shapes = [lambda x, c: 20 * (x - c), lambda x, c: np.expm1(20 * (x - c)) / 2, lambda x, c: np.expm1(100 * (x - c)) / 2,
                  lambda x, c: 100 * (x - c) ** 3 + 5 * (x - c), lambda x, c: 5 * np.tanh(20 * (x - c)), lambda x, c: 20 * (x * x - c * c)]
        weight, one = np.linspace(0.5, 1.5, 40), np.ones(1, bool)
        for k, f in enumerate(shapes):
            for c in (0.0, 0.004, 0.03, 0.5, 1.0):
                if k == 2 and c == 1:
                    continue                                     # exp(100): one step of the slopes is far too long for it
                for end in (2.0, c + 0.05):
                    evaluate = lambda us: [weight * f(u[0], c) if u[0] < end else None for u in us]
                    fit = estimate.least_squares(evaluate, np.array([min(c + 0.03, 0.97)]), one, 0.002)
                    self.assertAlmostEqual(fit.u[0], c, delta=0.01)
                    self.assertFalse(estimate.unsteady(evaluate, fit, one, 0.002, np.inf, 40), (k, c, end))

    def test_a_steep_curve_is_still_found(self):
        t = np.linspace(0, 1, 40)
        doc = run(Model(lambda p, t: np.full(len(t), np.expm1(100 * (p["a"] - 0.5)) / 2)), [segment(i, 1, y=(t, 0 * t)) for i in range(4)],
                  [identify.Unknown("a", 0.45, 0, 1, False)], loss_scale=None)
        self.assertTrue(doc["accepted"] and doc["model_jitter"] is None, doc["rejected_because"])
        self.assertAlmostEqual(doc["parameters"][0]["value"], 0.5, delta=1e-4)

    def test_jumps_along_what_is_hardly_known(self):
        """a + b is known well and hides that the slopes of a - b are those of slow, small jumps (a tenth of the noise)."""
        applied = wrong = 0
        for seed in range(12):
            rng, t = np.random.default_rng(seed), np.linspace(0, 1, 60)
            f, z, mix = rng.normal(size=(4, 8, 2)) * 50, rng.uniform(0, 6.28, (4, 8)), rng.normal(size=(4, 8, 60)) / 2
            m, truth = Jumps(0), dict(zip("ab", rng.uniform(0.6, 1.4, 2)))
            m.values = lambda i, p, t: 1.5 * (p["a"] + p["b"]) * t + 0.025 * (p["a"] - p["b"]) * np.cos((1 + i) * t) + \
                0.005 * np.sin(f[i] @ np.array([p["a"], p["b"]]) + z[i]) @ mix[i]
            doc = run(m, [segment(i, 0.05, y=(t, m.values(i, truth, t) + rng.normal(0, 0.05, 60))) for i in range(4)],
                      [identify.Unknown(k, 1, 0, 2, False) for k in "ab"], precision=0.6)
            self.assertIsNotNone(doc["model_jitter"])
            for p in doc["parameters"]:
                applied += p["apply"]
                wrong += p["apply"] and not p["ci95"][0] <= truth[p["path"]] <= p["ci95"][1]
        self.assertGreater(applied, 12)
        self.assertLessEqual(wrong, 0.15 * applied)                 # it was 0.4

    def test_jumps_are_seen_at_every_scale(self):
        rng, J = np.random.default_rng(1), np.random.default_rng(2).normal(size=(200, 2)) * 5
        for fine in (100, 1e3, 1e4, 1e6):
            f, p, mix = rng.normal(size=(6, 2)) * fine, rng.uniform(0, 6, 6), rng.normal(size=(6, 200)) / 2

            def evaluate(us):
                return [J @ (u - 0.5) + np.sin(f @ u + p) @ mix for u in us]
            for start in np.random.default_rng(3).uniform(0.4, 0.6, (10, 2)):
                fit = estimate.least_squares(evaluate, start, ALL, 0.002)
                self.assertTrue(estimate.unsteady(evaluate, fit, ALL, 0.002, np.inf, 200), fine)

    def test_jumps_are_no_information(self):
        """However large they are: what is left is never more than there was, and nothing about what has no effect."""
        rng = np.random.default_rng(1)
        for _ in range(500):
            n = rng.integers(1, 5)
            B = rng.normal(size=(rng.integers(1, 7), n)) * 10 ** rng.uniform(-2, 2)
            Z = rng.normal(size=(n, n))
            M = estimate.certain(B, Z.T @ Z * 10 ** rng.uniform(-3, 2))
            left = np.linalg.eigvalsh(B.T @ B - (B @ M).T @ (B @ M))
            self.assertGreater(left[0], -1e-8 * np.linalg.norm(B) ** 2)
        B = np.array([[1.0, 1.0]])
        self.assertAlmostEqual(float((B @ estimate.certain(B, np.diag([1, 0.01])) @ [1, -1])[0]), 0)
        np.testing.assert_allclose(estimate.certain(np.eye(2), 10 * np.eye(2)), 0, atol=1e-12)

        m, segments = jumping(0.05, 4)                           # c does nothing but make the model jump
        m.values = lambda i, p, t, f=m.values: f(i, {**p, "a": p["a"] + 1e-3 * p["c"]}, t)
        doc = run(m, segments, [*TWO, identify.Unknown("c", 0.5, 0, 1, False)], precision=0.3)
        self.assertEqual([p["verdict"] for p in doc["parameters"]], ["determined", "determined", "undetermined"])

    def test_where_nothing_can_be_calculated_is_no_answer(self):
        """The model stops working just beside the answer; the answer is still found. Without any neighbours it is refused."""
        m, segments = jumping(0.0, 2, stops=0.995)
        doc = run(m, segments, [identify.Unknown("a", 1.2, 0, 2, False), TWO[1]], precision=0.3)
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        for p in doc["parameters"]:
            self.assertTrue(p["ci95"][0] <= 1 <= p["ci95"][1], p)
        steps = lambda us: [np.zeros(9) if np.allclose(u, 0.5) else None for u in us]
        self.assertIsNone(estimate.settle(steps, np.full(2, 0.5), ALL, ALL, np.inf, 9, np.zeros(9, int)))

    def test_an_answer_at_the_edge_of_what_can_be_calculated(self):
        """The smooth model reaches farther than the calculation: the answer has to be a place where there is one. And
        slow jumps seen from one side only draw the answer away from the edge: the interval allows for that."""
        t = np.linspace(0, 1, 80)
        for lengths, enough in ((4, 5), 9), ((1.2, 3.5), 8):
            inside = []
            for seed in range(10):
                rng = np.random.default_rng(seed)
                calculated, measured = (waves(rng, 4, 1, 80, 0.4, lengths) for _ in range(2))

                def y(i, a, jump):
                    return 15 * a * (0.5 + t) + jump(i, np.array([a]))

                def calculate(p, s):
                    if p["a"] < 0.499:
                        raise ForwardError("too small")
                    return {"y": (t, y(int(s.id), p["a"], calculated))}
                m = Model(None)
                m.run = calculate
                doc = run(m, [segment(i, 1, y=(t, y(i, 0.5, measured) + rng.normal(0, 1, 80))) for i in range(4)],
                          [identify.Unknown("a", 0.7, 0, 1, False)])
                a = doc["parameters"][0]
                self.assertGreaterEqual(a["value"], 0.499)
                self.assertLess(doc["error"]["fit"]["all_found"], 1.5)
                inside.append(a["ci95"][0] <= 0.5 <= a["ci95"][1])
            self.assertGreaterEqual(sum(inside), enough)

    def test_the_interval_reaches_every_place_that_fits(self):
        C, moves = np.diag([1e-4, 1e-4, 4e-4]), [np.array([0.2, 0.1, 0]), np.array([0, 0.02, 0.1]), np.array([0.1, 0.05, 0]), np.array([0.01, 0, 0])]
        whole = C + identify.widened(C, moves)
        for d in moves:                                          # sqrt(2) standard deviations at most, in every direction
            self.assertLessEqual(d @ np.linalg.solve(whole, d), 2 + 1e-9)
        self.assertGreater(whole[0, 1] / np.sqrt(whole[0, 0] * whole[1, 1]), 0.9)      # and what moved together is known to
        self.assertEqual(np.abs(identify.widened(C, [np.array([0.01, 0, 0])])).max(), 0)

    def test_jumps_do_not_tell_two_values_apart(self):
        """y = a + 0.03 b: jumps once made slopes, or hollows, that told a from b (R22-3, R23-3)."""
        rng = np.random.default_rng(3)
        for size in (0.0001, 0.0002, 0.001, 0.06):                               # 0.5 % to 3 times the noise
            for _ in range(4):
                f, k = rng.uniform(100, 250), rng.uniform(1, 3)
                m = Model(lambda p, t: p["a"] + 0.03 * p["b"] + size * np.sin(f * p["b"] + np.arange(len(t)) * k))
                t = np.arange(100.0) / 100
                y = m.f({"a": 0.8, "b": 4}, t)
                doc = run(m, [segment(i, 0.02, y=(t, y + rng.normal(0, 0.02, 100))) for i in range(4)],
                          [identify.Unknown("a", 0.3, 0, 2, False), identify.Unknown("b", 10, 1, 50, False)])
                self.assertFalse(any(p["apply"] for p in doc["parameters"]), (size, doc["parameters"]))

    def test_waves_shorter_than_the_cloud(self):
        """A place that fits much better than all around it may be one of many: it is named, but not taken for the answer."""
        t = np.linspace(0, 1, 50)
        rng, mix = np.random.default_rng(5), np.random.default_rng(6).normal(size=(4, 50))

        class Waves(Model):
            def run(self, p, s):
                z = 1e-3 * np.sin(4e4 * p["a"] + int(s.id))
                return {"y": (t, 3 * (p["a"] - 1) * (0.2 + t) + np.sin(60 * (p["a"] - 1)) * np.cos(3 * t) + z * mix[int(s.id)])}
        segments = [segment(i, 0.02, y=(t, rng.normal(0, 0.02, 50))) for i in range(4)]
        for start, low, high in ((0.98, 0, 2), (1.01, 0, 2), (0.985, 0.98, 1.02)):
            doc = run(Waves(None), segments, [identify.Unknown("a", start, low, high, False)])
            p = doc["parameters"][0]
            self.assertTrue(p["ci95"][0] <= 1 <= p["ci95"][1], p)
            self.assertEqual(any("좁혀" in w for w in doc["warnings"]), start == 1.01)
        self.assertTrue(doc["accepted"], doc["rejected_because"])               # the last one: a range without waves
        self.assertLess(p["ci95"][1] - p["ci95"][0], 2e-3)

    def test_a_floor_beside_a_wall(self):
        """b hardly matters above 0.8 and very much below: the end of the wall is no answer although the slopes there are steep.

        Such is the contact stiffness of a wheel in a simulator. Before looking around, 5.3 [5.1, 5.6] was applied where 8 was true."""
        t, inside, applied = np.linspace(0, 1, 300), [], 0

        def y(i, p, jump):
            u = np.array([p["a"], p["b"]]) / 2
            wall = 0.02 * np.logaddexp(0, (0.4 - u[1]) / 0.02)
            return 8 * p["a"] * np.sin((1 + i) * t) + (60 * wall - 0.8 * u[1]) * np.cos((2 + i) * t) + jump(i, u)
        for seed in range(12):
            rng = np.random.default_rng(seed)
            calculated, measured = waves(rng, 4, 2, 300), waves(rng, 4, 2, 300)
            m = Model(None)
            m.run = lambda p, s: {"y": (t, y(int(s.id), p, calculated))}
            true = {"a": 1.0, "b": rng.uniform(1.0, 1.5)}
            doc = run(m, [segment(i, 1, y=(t, y(i, true, measured) + rng.normal(0, 1, 300))) for i in range(4)],
                      [identify.Unknown("a", 0.6, 0, 2, False), identify.Unknown("b", 1, 0, 2, False)], precision=0.3)
            a, b = doc["parameters"]
            self.assertTrue(a["apply"], doc["rejected_because"])
            inside.append(a["ci95"][0] <= 1 <= a["ci95"][1])
            if b["apply"]:
                applied += 1
                self.assertTrue(b["ci95"][0] <= true["b"] <= b["ci95"][1], (seed, true, b))
        self.assertGreater(np.mean(inside), 0.8)
        self.assertGreater(applied, 0)                          # and not by never saying anything

    def missed(self, shape, seeds) -> int:
        """Three values, two combinations of which are known well and one hardly. The number of values applied with an
        interval that does not contain the truth. shape(x): what the combinations do to the three parts of the signal."""
        t, out = np.linspace(0, 1, 100), 0
        for seed in seeds:
            rng = np.random.default_rng(seed)
            Q = np.linalg.qr(rng.normal(size=(3, 3)))[0]
            true = 0.5 + 0.22 * Q[:, 2]
            calculated, measured = waves(rng, 5, 3, 100, 0.2), waves(rng, 5, 3, 100, 0.2)

            def y(i, u, jump):
                return shape(Q.T @ (u - 0.5)) @ [np.sin((i + 1) * t), np.cos((i + 1) * t), np.cos((i + 3) * t)] + jump(i, u)
            m = Model(None)
            m.run = lambda p, s: {"y": (t, y(int(s.id), np.array([p[k] for k in "abc"]), calculated))}
            doc = run(m, [segment(i, 1, y=(t, y(i, true, measured) + rng.normal(0, 1, 100))) for i in range(5)],
                      [identify.Unknown(k, 0.5, 0, 1, False) for k in "abc"], precision=0.2, **{"global": "cma", "evaluations": 120})
            out += sum(p["apply"] and not p["ci95"][0] <= v <= p["ci95"][1] for p, v in zip(doc["parameters"], true))
        return out

    def test_a_bent_floor(self):
        """The place that fits as well is not straight ahead, and where one value goes there the others go, too."""
        def shape(x):
            return np.array([30 * (x[0] - 5 * x[2] ** 2), 30 * x[1], 1.2 * np.logaddexp(0, (-0.08 - x[2]) / 0.02) - 0.1 * x[2]])
        self.assertLessEqual(self.missed(shape, (1, 5, 10, 16, 17, 19)), 3)      # straight ahead: 10

    def test_two_valleys(self):
        """Fits that stopped in a hollow on the way to the other valley are not worse places."""
        def shape(x):
            return np.array([30 * x[0], 30 * x[1], 30 * (x[2] ** 2 - 0.04)])
        self.assertLessEqual(self.missed(shape, range(1, 9)), 3)                    # 18 without another look at them

    def test_what_is_held_stays(self):
        m, segments = jumping(0.05, 5)
        J = np.random.default_rng(1).normal(size=(80, 2)) * 5
        jitter = np.random.default_rng(2).normal(size=(6, 80)) / 2

        def evaluate(us):
            return [J @ (u - 0.5) + np.sin(1e4 * (u[0] + 2 * u[1]) + np.arange(6)) @ jitter for u in us]
        f = estimate.settle(evaluate, np.array([0.3, 0.6]), ALL, np.array([True, False]), np.inf, 80, np.zeros(80, int))
        self.assertEqual(f.u[1], 0.6)
        self.assertTrue(np.all(np.linalg.norm(f.J, axis=0) > 0))     # its slopes are known all the same
        again = estimate.settle(evaluate, np.array([0.3, 0.6]), ALL, np.array([True, False]), np.inf, 80, np.zeros(80, int))
        np.testing.assert_array_equal(f.u, again.u)                  # the same points every time: a stopped run can go on

    def test_what_settle_promises(self):
        """On models of every kind: what is held stays, the answer can be calculated, and what is said of it is true where it is."""
        off = {}
        for seed in (*range(300), 884):
            rng = np.random.default_rng([26, seed])
            n, m = int(rng.integers(1, 7)), 80
            J, true, noise = rng.normal(size=(m, n)) * 10 ** rng.uniform(0.3, 1.5, n), rng.uniform(0.2, 0.8, n), rng.normal(size=m)
            waves, phase, size = rng.normal(size=(8, n)) * 1e5, rng.uniform(0, 6.28, 8), rng.choice([0.05, 0.3, 1])
            jumps = rng.normal(size=(8, m)) / 2 * size
            wall, side, often = rng.normal(size=n), rng.choice([-0.05, 0, 0.05, 9]), rng.choice([0.5, 0.95, 9])

            def works(u):
                return wall @ (u - true) <= side * np.linalg.norm(wall) and np.sin(waves[0] @ u) < often

            def smooth(u):
                return J @ (u - true) - noise
            move = rng.random(n) < rng.choice([0.6, 1])
            start = np.clip(true + rng.normal(size=n) * 0.03, 0, 1)
            f = estimate.settle(lambda us: [smooth(u) + np.sin(waves @ u + phase) @ jumps if works(u) else None for u in us],
                                start.copy(), np.ones(n, bool), move, np.inf, m, np.repeat(np.arange(4), m // 4), seed)
            if f is None:
                continue
            np.testing.assert_array_equal(f.u[~move], start[~move])
            self.assertEqual(f.works, works(f.u))
            self.assertTrue(f.works or not move.all())
            self.assertAlmostEqual(f.apart, np.sqrt(np.sum((f.r / f.weight) ** 2) / (m - n)))
            if f.converged:
                off[seed] = f.cost - estimate.cost(smooth(f.u) * f.weight) + np.sum(np.log(f.weight))
        self.assertNotIn(884, off)                                   # moved so far from the points that its cost is 41 too low
        off = np.array(list(off.values()))
        self.assertGreater(len(off), 230)
        self.assertLess(abs(np.median(off)), 0.3)
        self.assertLess(np.mean(off < -10), 0.02)          # a place that does not fit must not look as if it did


    def test_an_answer_that_was_moved_is_judged_where_it_is(self):
        """The records want 0.56, but the model works from 0.6 only and is 3.5 times the noise off there."""
        t, rng = np.linspace(0, 1, 80), np.random.default_rng([27003, 0])
        waves, phase, jumps = rng.normal(size=(4, 8)) * 1e5, rng.normal(size=(4, 8)), rng.normal(size=(4, 8, 80)) * 1.5

        class Model:
            starts_from_measurements = False

            def run(self, p, s):
                if p["a"] < 0.6:
                    raise ForwardError("only from 0.6")
                i = int(s.id)
                return {"y": (t, 100 * (p["a"] - 0.56) + np.sin(waves[i] * p["a"] + phase[i]) @ jumps[i])}
        doc = run(Model(), [segment(i, 1, y=(t, np.zeros(80))) for i in range(4)], [identify.Unknown("a", 0.8, 0, 1, False)], seed=0, precision=0.4)
        self.assertGreaterEqual(doc["parameters"][0]["value"], 0.6)
        self.assertFalse(doc["accepted"])
        self.assertIn("고르게 한 뒤에도", doc["rejected_because"][0])
        self.assertTrue(any("계산이 되는 값을 냈습니다" in w for w in doc["warnings"]))


if __name__ == "__main__":
    unittest.main()
