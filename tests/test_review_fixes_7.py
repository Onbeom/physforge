"""Codex review 21: identification must not be sure of what a few records, old answers or a wrong clock tell it."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.stats import t as student

from physforge.core import estimate, identify
from physforge.core.case import CaseError
from physforge.core.measurement import load_measurements

PROGRAM = '''import csv, json, sys
from pathlib import Path
START, STOP, GAIN, ORDER, SAY = 0.0, 1.0, 1.0, 1, True
print(json.dumps({"ready": True}), flush=True)
for line in sys.stdin:
    q = json.loads(line)
    if q.get("op") == "describe":
        print(json.dumps({"id": q["id"], "ok": True, "parameters": [{"path": p, "value": 0.0} for p in "ab"]}), flush=True)
        continue
    p, series = q["parameters"], {}
    for s in q["segments"]:
        f = Path(q["out_dir"]) / "out.csv"
        t = [START + (STOP - START) * i / 100 for i in range(101)][::ORDER]
        with f.open("w") as fh:
            csv.writer(fh).writerows([["t", "y", "z"]] + [[x, GAIN * p["a"] + p.get("b", 0) * x, p.get("b", 0)] for x in t])
        if SAY:
            series[s] = str(f)
    print(json.dumps({"id": q["id"], "ok": True, "series": series}), flush=True)
'''
WAVE = 0.01 * np.sin(np.arange(101) * 2)


class Small(unittest.TestCase):
    """A model y = a + b t, z = b that is known by heart."""
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.d = Path(d.name)

    def case(self, ys, sigma=0.1, uses=None, columns=None, change=(), names=None, **more):
        for i, y in enumerate(ys):
            f = self.d / f"r{i}"
            f.mkdir(exist_ok=True)
            np.savetxt(f / "data.csv", np.c_[np.linspace(0, 1, len(y)), y, np.full(len(y), 2.0)], delimiter=",", header="t,y,z", comments="")
            cols = {"y": {"quantity": "y", **({} if sigma is None else {"sigma": sigma})}, **(columns or {})}
            (f / "measurement.json").write_text(json.dumps({"format": "physforge.measurement", "name": f"r{i}", "series": [{"file": "data.csv", "columns": cols}],
                                                            "segments": [{"name": f"s{i}", "t0": 0, "t1": 1, "use": uses[i] if uses else "fit"}]}))
        text = PROGRAM
        for a, b in change:
            self.assertIn(a, text)
            text = text.replace(a, b)
        (self.d / "program.py").write_text(text)
        spec = {"format": "physforge.identify", "measurements": [f"r{i}/measurement.json" for i in range(len(ys))],
                "forward": {"type": "external", "command": [sys.executable, "program.py"]},
                "unknowns": [{"path": "a", "min": 0, "max": 2}], **more, "method": {"global": "none", "jobs": 2, **more.get("method", {})}}
        path = self.d / "id.json"
        path.write_text(json.dumps(spec))
        return path

    def run_it(self, *args, **kw):
        doc = identify.run(self.case(*args, **kw), self.d / "out")
        return doc, {p["path"]: p for p in doc["parameters"]}


class FewRecords(Small):
    def test_the_interval_contains_the_truth_as_often_as_it_says(self):
        """Records that are each wrong as a whole (a drifting zero), by more than their samples scatter."""
        rng = np.random.default_rng(2101)
        for n in (2, 3, 4):
            hit, trials, m = 0, 400, 50
            for _ in range(trials):
                r = -(0.1 * np.repeat(rng.normal(size=n), m) + 0.005 * rng.normal(size=n * m)) / 0.1
                J = np.full((n * m, 1), 10.0)
                off = float(np.mean(r)) / 10                    # what the fit makes of it: a - truth
                know = estimate.knowledge(J, r - np.mean(r), np.repeat(np.arange(n), m), np.zeros(1), np.full(1, 0.2))
                hit += abs(off) <= know.half[0] * 0.2
            self.assertGreater(hit / trials, 0.92, n)
            self.assertLess(hit / trials, 0.985, n)

    def test_records_that_disagree_widen_the_interval(self):
        rng = np.random.default_rng(222)
        for n in (2, 3):
            ys = [1 + 0.1 * rng.normal() + 0.005 * rng.normal(size=300) for _ in range(n)]
            doc, p = self.run_it(ys)
            low, high = p["a"]["ci95"]                         # the t interval of the mean of n records
            self.assertAlmostEqual((high - low) / 2, student.ppf(0.975, n - 1) * np.std([y.mean() for y in ys], ddof=1) / np.sqrt(n), delta=0.03 * (high - low))

    def test_two_records_of_many_segments_count_as_two(self):
        names = np.repeat(np.arange(8), 25)
        J, r = np.full((200, 1), 10.0), np.repeat([1.0, -1.0], 100)
        one = estimate.knowledge(J, r, names, np.zeros(1), np.ones(1))
        two = estimate.knowledge(J, r, [names, names // 4], np.zeros(1), np.ones(1))
        self.assertGreater(two.half[0], 3 * one.half[0])


class LeftOutMeansLeftOut(Small):
    def test_the_held_out_record_does_not_set_the_noise_of_the_others(self):
        seen = []
        for other in (WAVE, 50 * WAVE):
            path = self.case([1 + WAVE, 1 + other, 1 + other], None, ["fit", "holdout", "holdout"])
            segments, _, _ = load_measurements([self.d / f"r{i}" / "measurement.json" for i in range(3)])
            seen.append([c.sigma for s in segments if s.use == "fit" for c in s.outputs])
            doc = identify.run(path, self.d / "out")
            seen[-1].append(doc["parameters"][0]["value"])
            seen[-1] += doc["parameters"][0]["ci95"]
        self.assertEqual(*seen)

    def test_noise_of_a_silent_fit_record_is_not_taken_from_the_held_out_one(self):
        with self.assertRaisesRegex(CaseError, "sigma"):
            self.run_it([np.ones(101), np.ones(101), 1 + WAVE], None, ["fit", "fit", "holdout"])


class OldAnswers(Small):
    def stop_and_change(self, a, b, **kw):
        path = self.case([np.ones(101)] * 4, 0.01, **kw)
        events = []
        with self.assertRaises(identify.Stopped):
            identify.run(path, self.d / "out", on_progress=events.append, should_stop=lambda: any(e.get("stage") == "check" for e in events))
        for f in self.d.glob("*.*"):
            text = f.read_text()
            if a in text:
                f.write_text(text.replace(a, b))
        doc = identify.run(path, self.d / "out", resume=True)
        return doc

    def test_a_changed_program_is_asked_again(self):
        doc = self.stop_and_change("1.0, 1.0, 1, True", "1.0, 2.0, 1, True")
        self.assertAlmostEqual(doc["parameters"][0]["value"], 0.5, 4)
        self.assertTrue(any("처음부터" in w for w in doc["warnings"]))

    def test_a_changed_file_that_is_named_is_noticed(self):
        (self.d / "gain.txt").write_text("gain=1.0")
        read = (("GAIN, ORDER, SAY = 0.0, 1.0, 1.0,", "GAIN, ORDER, SAY = 0.0, 1.0, float(Path('gain.txt').read_text()[5:]),"),)
        doc = self.stop_and_change("gain=1.0", "gain=2.0", change=read,
                                   forward={"type": "external", "command": [sys.executable, "program.py"], "files": ["*.txt"]})
        self.assertAlmostEqual(doc["parameters"][0]["value"], 0.5, 4)

    def test_a_changed_file_that_is_not_named_is_noticed_at_the_initial_values(self):
        (self.d / "gain.txt").write_text("gain=1.0")
        read = (("GAIN, ORDER, SAY = 0.0, 1.0, 1.0,", "GAIN, ORDER, SAY = 0.0, 1.0, float(Path('gain.txt').read_text()[5:]),"),)
        doc = self.stop_and_change("gain=1.0", "gain=2.0", change=read, unknowns=[{"path": "a", "min": 0, "max": 2, "initial": 0.7}])
        self.assertAlmostEqual(doc["parameters"][0]["value"], 0.5, 4)
        self.assertTrue(any("처음부터" in w for w in doc["warnings"]))

    def test_an_unchanged_program_is_not_asked_again(self):
        doc = self.stop_and_change("nothing like this", "")
        self.assertAlmostEqual(doc["parameters"][0]["value"], 1.0, 4)
        self.assertFalse(any("처음부터" in w for w in doc["warnings"]))


class OtherClocks(Small):
    def test_answers_for_another_time_are_not_stretched(self):
        for change, why in ((("START, STOP, GAIN, ORDER, SAY = 0.0, 1.0", "START, STOP, GAIN, ORDER, SAY = 2.0, 3.0"), "덮지 못합니다"),
                            (("START, STOP, GAIN, ORDER, SAY = 0.0, 1.0", "START, STOP, GAIN, ORDER, SAY = 0.0, 0.7"), "덮지 못합니다"),
                            (("1.0, 1.0, 1, True", "1.0, 1.0, -1, True"), "거꾸로")):
            with self.assertRaisesRegex(CaseError, why):
                self.run_it([np.linspace(0, 1, 101)] * 2, 0.2, change=(change,))

    def test_the_last_step_may_be_missing(self):
        doc, p = self.run_it([np.ones(101)] * 2, change=(("START, STOP, GAIN, ORDER, SAY = 0.0, 1.0", "START, STOP, GAIN, ORDER, SAY = 0.0, 0.991"),))
        self.assertTrue(doc["accepted"], doc["rejected_because"])

    def test_a_segment_without_an_answer_is_named(self):
        with self.assertRaisesRegex(CaseError, "s0"):
            self.run_it([np.ones(101)] * 2, change=(("1, True", "1, False"),))


class Limits(Small):
    def test_a_value_outside_of_the_range_is_not_given_as_the_limit(self):
        doc, p = self.run_it([np.full(300, 1.03)] * 4, 0.02, unknowns=[{"path": "a", "min": 0, "max": 1}])
        self.assertFalse(doc["accepted"])
        self.assertFalse(p["a"]["apply"])
        self.assertTrue(any("범위 밖" in w for w in doc["rejected_because"]), doc["rejected_because"])

    def test_a_value_at_its_natural_limit_is_accepted(self):
        rng = np.random.default_rng(3)
        for k in range(4):                                       # half of them would like to be a little below 0
            doc, p = self.run_it([0.02 * rng.normal(size=300) for _ in range(4)], 0.02, unknowns=[{"path": "a", "min": 0, "max": 1, "initial": 0.5}])
            self.assertTrue(doc["accepted"], doc["rejected_because"])
            self.assertLess(p["a"]["value"], 0.01)

    def test_a_model_that_still_does_not_fit_is_said(self):
        """b is found; a and the zero of the sensor only together, so they stay and the model is still wrong there."""
        doc, p = self.run_it([1 + 2 * np.linspace(0, 1, 101)] * 4, 0.01, columns={"z": {"quantity": "z", "sigma": 0.01}},
                             unknowns=[{"path": "a", "min": 0, "max": 2}, {"path": "sensor.y.offset", "min": -1, "max": 1}, {"path": "b", "min": 0, "max": 3}])
        self.assertTrue(p["b"]["apply"])
        self.assertAlmostEqual(p["b"]["value"], 2, 3)
        self.assertFalse(p["a"]["apply"])
        self.assertGreater(doc["error"]["fit"]["after"], 10)
        self.assertTrue(any("아직 맞지 않습니다" in w for w in doc["warnings"]), doc["warnings"])


class ShakyModels(unittest.TestCase):
    def test_a_model_with_noise_of_its_own_is_measured_with_a_longer_step(self):
        """Contacts that switch: 0.02 sigma of scatter hides a slope over 0.002 of the range, not over 0.05."""
        def evaluate(us):
            return [5 * u[0] * np.ones(400) + 0.02 * np.random.default_rng(abs(hash(float(u[0]))) % 2 ** 32).normal(size=400) for u in us]
        u = np.array([0.4])
        J, doubt = estimate.checked_jacobian(evaluate, u, evaluate([u])[0], np.ones(1, bool), 0.002, np.inf)
        self.assertLess(np.linalg.norm(doubt), 0.3 * np.linalg.norm(J))
        self.assertAlmostEqual(float(np.mean(J)), 5, delta=0.5)

    def test_a_quiet_value_next_to_a_shaky_one_keeps_its_slope(self):
        def evaluate(us):
            noise = [np.random.default_rng(abs(hash(float(u[0]))) % 2 ** 32).normal(size=300) for u in us]
            return [np.concatenate([5 * u[0] + 0.02 * e, 7 * u[1] * np.ones(300)]) for u, e in zip(us, noise)]
        u = np.array([0.4, 0.6])
        for step in (0.002, 0.0005, 0.0001):
            J, doubt = estimate.checked_jacobian(evaluate, u, evaluate([u])[0], np.ones(2, bool), step, np.inf)
            self.assertTrue(np.isfinite(J).all() and np.isfinite(doubt).all(), step)
            np.testing.assert_allclose(J[300:, 1], 7, rtol=1e-6)
            self.assertAlmostEqual(float(np.mean(J[:300, 0])), 5, delta=0.5)

    def test_a_smooth_model_costs_nothing_more(self):
        asked = []

        def evaluate(us):
            asked.extend(us)
            return [np.array([np.sin(u[0]), u[0] ** 2]) for u in us]
        u = np.array([0.4])
        J, doubt = estimate.checked_jacobian(evaluate, u, evaluate([u])[0], np.ones(1, bool), 0.002, np.inf)
        self.assertEqual(len(asked), 7)
        np.testing.assert_allclose(J[:, 0], [np.cos(0.4), 0.8], rtol=1e-5)


if __name__ == "__main__":
    unittest.main()
