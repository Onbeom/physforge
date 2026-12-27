"""Identification: values are found again from made-up records, and nothing is claimed that the records do not say."""
import copy
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "data"))
import fake_robot  # noqa: E402
from physforge.core import estimate, identify  # noqa: E402
from physforge.core.case import CaseError  # noqa: E402
from physforge.core.measurement import centre, load_measurements, noise_level  # noqa: E402
from physforge.core.registry import get_module  # noqa: E402
from physforge.physics.motion.model import available  # noqa: E402
from physforge.physics.motion.module import template_cases  # noqa: E402

TRUE = {"wheel.radius": 0.0345, "wheel.track": 0.305, "motor.tau": 0.16, "motor.gain": 0.93}
UNKNOWNS = [{"path": "wheel.radius", "min": 0.025, "max": 0.045}, {"path": "wheel.track", "min": 0.1, "max": 0.45},
            {"path": "motor.tau", "min": 0.01, "max": 1}, {"path": "motor.gain", "min": 0.5, "max": 2}]
IDLE = {"path": "idle.friction", "min": 1e-4, "max": 1}
SIGMA = {"ql": 2e-3, "qr": 2e-3, "s": 1e-3, "yaw": 2e-3}


def record(folder, name, moves, use="fit", slip=0.0, rng=None, true=TRUE, spike=False, weak=1.0):
    """One made-up record of the fake robot: moves = [("rot" | "str" | "arc", wheel speed)]."""
    folder = Path(folder) / name
    folder.mkdir(parents=True)
    segments, command, seen, t0 = [], [], [], 0.0
    for i, (kind, w) in enumerate(moves):
        t = t0 + np.arange(0, 5, 0.02)
        on = w * ((t - t0 > 0.5) & (t - t0 < 4))
        left, right = {"rot": (-on, on), "str": (on, on), "arc": (on / 2, on)}[kind]
        r = fake_robot.simulate({**fake_robot.DEFAULT, **true}, t, left, right, slip, weak)
        rows = np.column_stack([t, *(r[k] for k in SIGMA)])[::4]
        rows[:, 1] += 1.7                                   # wheel angles start anywhere
        rows[:, 1:] = np.nan if use == "candidate" else rows[:, 1:] + rng.standard_normal(rows[:, 1:].shape) * list(SIGMA.values())
        if spike:
            rows[7::20, 4] += 1.0
        command.append(np.column_stack([t, left, right]))
        seen.append(rows)
        segments.append({"name": f"{kind}_{i}", "t0": t0, "t1": float(t[-1]), "use": use, "description": f"{kind} 를 {w} 로"})
        t0 += 6
    for file, rows, head in (("cmd.csv", command, "t,left,right"), ("obs.csv", seen, "t,ql,qr,s,yaw")):
        np.savetxt(folder / file, np.vstack(rows), delimiter=",", header=head, comments="", fmt="%.9g")
    doc = {"format": "physforge.measurement", "format_version": "1.0", "name": name, "segments": segments, "series": [
        {"file": "cmd.csv", "role": "input", "columns": {k: {"quantity": "wheel_speed_command"} for k in ("left", "right")}},
        {"file": "obs.csv", "columns": {k: {"quantity": k, "sigma": s, "offset": "free"} for k, s in SIGMA.items()}}]}
    (folder / "measurement.json").write_text(json.dumps(doc))


class Base(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.d = Path(d.name)
        self.rng = np.random.default_rng(5)

    def records(self, moves, n=4, **kw):
        for i in range(n):
            record(self.d, f"r{i}", [(k, w + i) for k, w in moves], rng=self.rng, **kw)

    def spec(self, unknowns, mode=None, **more):
        method = {"global": "none", "jobs": 4, **more.pop("method", {})}
        doc = {"format": "physforge.identify", "format_version": "1.0", "measurements": ["*/measurement.json"], "unknowns": unknowns, "method": method,
               "forward": {"type": "external", "command": [sys.executable, str(HERE / "data" / "fake_robot.py"), *([mode] if mode else [])]}, **more}
        path = self.d / "id.json"
        path.write_text(json.dumps(doc))
        return path

    def run_it(self, unknowns, mode=None, **more):
        doc = identify.run(self.spec(unknowns, mode, **more), self.d / "out")
        self.assertEqual(doc, json.loads((self.d / "out" / "parameters.json").read_text(encoding="utf-8")))
        return doc, {p["path"]: p for p in doc["parameters"]}

    def assertFound(self, p, true, places=0.01):
        self.assertEqual(p["verdict"], "determined", p)
        self.assertAlmostEqual(p["value"] / true, 1, delta=places, msg=p["path"])


class FindingValues(Base):
    def test_all_values_are_found_and_the_idle_one_is_left_alone(self):
        self.records([("rot", 5), ("str", 4)])
        record(self.d, "h", [("arc", 6)], use="holdout", rng=self.rng)
        doc, p = self.run_it(UNKNOWNS + [IDLE], method={"global": "cma", "evaluations": 60})
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        for k, v in TRUE.items():
            self.assertFound(p[k], v, 0.003)
            self.assertTrue(p[k]["apply"])
            self.assertLess(p[k]["ci95"][1] - p[k]["ci95"][0], 0.02 * v)
        idle = p["idle.friction"]
        self.assertEqual((idle["verdict"], idle["reason"], idle["value"], idle["apply"]), ("undetermined", "no_effect", 0.001, False))
        e = doc["error"]
        self.assertGreater(e["holdout"]["before"], 5)
        self.assertLess(max(e["fit"]["after"], e["holdout"]["after"], e["cross_validation"]["after"]), 1.1)

    def test_turning_only_gives_a_group_and_asks_for_a_straight_run(self):
        self.records([("rot", 5), ("rot", 4)])
        record(self.d, "plan", [("rot", 6), ("str", 5)], use="candidate")
        doc, p = self.run_it(UNKNOWNS)
        for k in ("wheel.radius", "wheel.track"):
            self.assertEqual((p[k]["verdict"], p[k]["apply"]), ("group", False))
        self.assertEqual(doc["groups"][0]["members"], ["wheel.radius", "wheel.track"])
        self.assertAlmostEqual(p["wheel.radius"]["value"] / p["wheel.track"]["value"] / (0.0345 / 0.305), 1, delta=0.002)
        self.assertFound(p["motor.tau"], 0.16)
        best = doc["next_experiments"][0]
        self.assertEqual((best["experiment"], best["description"]), ("str_1", "str 를 5 로"))
        self.assertEqual(best["determines"], ["wheel.radius", "wheel.track"])

    def test_a_measured_size_opens_the_group(self):
        self.records([("rot", 5), ("rot", 4)])
        known = [UNKNOWNS[0], {**UNKNOWNS[1], "prior": {"value": 0.305, "sigma": 0.001}}]
        doc, p = self.run_it(known + UNKNOWNS[2:])
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertFound(p["wheel.radius"], 0.0345)
        self.assertEqual(p["wheel.track"]["reason"], "prior")

    def test_missing_physics_is_not_blamed_on_a_known_size(self):
        self.records([("rot", 5), ("str", 4)], slip=0.08, true={**TRUE, "wheel.track": 0.288})
        doc, p = self.run_it([UNKNOWNS[0], {**UNKNOWNS[1], "prior": {"value": 0.288, "sigma": 0.001}}, *UNKNOWNS[2:]])
        self.assertTrue(doc["error"]["cross_validation"]["after"] < 1.1)      # left-out records do improve ...
        self.assertFalse(doc["accepted"])                                     # ... and still it is wrong
        self.assertIn("wheel.track", doc["rejected_because"][0])
        self.assertFalse(any(q["apply"] for q in doc["parameters"]))

    def test_a_model_that_cannot_do_it_is_not_accepted(self):
        self.records([("rot", 5), ("str", 4)], slip=0.3)
        doc, _ = self.run_it([UNKNOWNS[0], UNKNOWNS[2]])
        self.assertFalse(doc["accepted"])
        self.assertTrue(any("남은 오차" in x for x in doc["rejected_because"]), doc["rejected_because"])
        self.assertTrue(any("규칙적인 오차" in w and "yaw" in w for w in doc["warnings"]), doc["warnings"])

    def test_one_segment_cannot_be_checked(self):
        record(self.d, "r", [("arc", 5)], rng=self.rng)
        doc, _ = self.run_it(UNKNOWNS[:1])
        self.assertFalse(doc["accepted"])
        self.assertTrue(any("확인할 기록이 없습니다" in x for x in doc["rejected_because"]))

    def test_records_that_disagree_do_not_determine_a_value(self):
        for i, r in enumerate((0.029, 0.040, 0.031, 0.043, 0.027)):
            record(self.d, f"r{i}", [("str", 5)], rng=self.rng, true={**TRUE, "wheel.radius": r})
        doc, p = self.run_it([{**UNKNOWNS[0], "precision": 0.002}, UNKNOWNS[2]])
        self.assertEqual((p["wheel.radius"]["verdict"], p["wheel.radius"]["reason"]), ("undetermined", "varies"))
        self.assertFalse(doc["accepted"])

    def test_spikes_do_not_move_the_result(self):
        self.records([("rot", 5), ("str", 4)], spike=True)
        _, p = self.run_it(UNKNOWNS)
        self.assertFound(p["wheel.track"], 0.305, 0.005)

    # The wheels of a real robot turned less than commanded, and only while turning on the spot. Fitted from the command
    # to the body in one go, that went into the distance between the wheels.
    BODY = {"name": "몸", "unknowns": UNKNOWNS[:2], "columns": {"q?": {"role": "input"}}}
    WHEELS = {"name": "바퀴", "unknowns": UNKNOWNS[2:], "columns": {"s": {"use": False}, "yaw": {"use": False}}}

    def test_measured_wheel_angles_as_input_keep_the_wheels_faults_out_of_the_body(self):
        self.records([("rot", 5), ("str", 4)], weak=0.9)
        doc, p = self.run_it(UNKNOWNS)
        self.assertGreater(abs(p["wheel.track"]["value"] / 0.305 - 1) if doc["accepted"] else 1, 0.02)       # wrong, or not accepted
        doc, p = self.run_it(self.BODY["unknowns"], columns=self.BODY["columns"])
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertEqual([c["column"] for c in doc["columns"]], ["s", "yaw"])
        self.assertFound(p["wheel.radius"], 0.0345, 0.003)
        self.assertFound(p["wheel.track"], 0.305, 0.003)

    def test_stages(self):
        self.records([("rot", 5), ("str", 4)])
        doc, p = self.run_it([], stages=[self.WHEELS, self.BODY])
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        for k, v in TRUE.items():
            self.assertFound(p[k], v, 0.005)
            self.assertTrue(p[k]["apply"])
        self.assertEqual([(s["name"], s["accepted"]) for s in doc["stages"]], [("바퀴", True), ("몸", True)])
        self.assertEqual({q["path"]: q["stage"] for q in doc["parameters"]}["wheel.track"], "몸")
        self.assertLess(doc["error"]["fit"]["after"], 1.1)
        rows = (self.d / "out" / "comparison.csv").read_text(encoding="utf-8").splitlines()
        self.assertTrue(rows[0].endswith(",stage") and {r.split(",")[-1] for r in rows[1:]} == {"바퀴", "몸"})
        self.assertFalse(list((self.d / "out").glob("*/work/store")))

    def test_a_stage_that_fails_does_not_spoil_the_next(self):
        self.records([("rot", 5), ("str", 4)], weak=0.8)
        doc, p = self.run_it([], stages=[self.WHEELS, self.BODY])
        self.assertEqual([s["accepted"] for s in doc["stages"]], [False, True])
        self.assertTrue(doc["accepted"])
        self.assertTrue(all(x.startswith("[바퀴] ") for x in doc["rejected_because"]) and doc["rejected_because"])
        self.assertEqual([p[k]["apply"] for k in ("motor.tau", "motor.gain", "wheel.radius", "wheel.track")], [False, False, True, True])
        self.assertIn("채택되지 않아", doc["warnings"][0])

    def test_stages_hold_what_was_found_and_can_be_resumed(self):
        self.records([("rot", 5), ("str", 4)])
        path = self.spec([], stages=[self.WHEELS, {"name": "몸", "unknowns": UNKNOWNS[:2]}])           # the second from the command, too
        seen = []

        def stop():
            return len(seen) > 0 and seen[-1]["message"].startswith("단계 2")
        with self.assertRaises(identify.Stopped):
            identify.run(path, self.d / "out", on_progress=lambda e: seen.append(e) if e["event"] == "stage" and e["stage"] == "part" else None, should_stop=stop)
        doc = identify.run(path, self.d / "out", resume=True)
        self.assertFalse([w for w in doc["warnings"] if "[바퀴]" in w and "처음부터" in w])
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertFound({q["path"]: q for q in doc["parameters"]}["wheel.track"], 0.305, 0.005)
        self.assertEqual([s["model_jitter"] for s in doc["stages"]], [None, None])          # a smooth model

    def test_wrong_stages_and_roles_are_named(self):
        self.records([("rot", 5)], n=2)
        for more, word in (({"stages": [self.BODY, {**self.BODY, "name": "b"}]}, "한 단계에서만"), ({"stages": [self.BODY, self.BODY]}, "이름이 같은"),
                           ({"stages": [self.WHEELS, {"name": "b", "unknowns": [{"path": "nope"}]}]}, "단계 'b': .*nope"), ({"columns": {"q?": {"role": "both"}}}, "role"), ({"columns": {"*": {"role": "input"}}}, "비교할 측정값이 없습니다"),
                           ({"columns": {"yaw": {"role": "input"}}}, "바깥 계산기")):
            with self.assertRaisesRegex(CaseError, word):
                self.run_it(UNKNOWNS[:1] if "stages" not in more else [], **more)
        self.assertFalse((self.d / "out" / "1_바퀴").exists())          # nothing was calculated before it was said
        d = identify.describe(self.spec(UNKNOWNS, columns={"q?": {"role": "input"}, "s": {"use": False}}))
        self.assertEqual({c["column"]: c["role"] for c in d["columns"]}, {"left": "input", "right": "input", "ql": "input", "qr": "input", "yaw": "output"})
        with self.assertRaisesRegex(CaseError, "factor"):
            self.run_it([{**UNKNOWNS[0], "also": [{"path": "wheel.track", "scale": -1}]}])

    def test_sensor_errors_are_found_and_kept_out_of_the_model(self):
        self.records([("rot", 5), ("str", 4)])
        for f in self.d.glob("r*/obs.csv"):
            rows = np.genfromtxt(f, delimiter=",", skip_header=1)
            rows[:, 1] = np.interp(rows[:, 0] - 0.05, rows[:, 0], rows[:, 1])  # the left wheel's sensor is late ...
            rows[:, 3] *= 1.1                                                  # ... and the distance is 10 % too long
            np.savetxt(f, rows, delimiter=",", header="t,ql,qr,s,yaw", comments="", fmt="%.9g")
        doc, p = self.run_it([*UNKNOWNS[1:], {"path": "sensor.s.scale", "min": 0.8, "max": 1.3},
                              {"path": "sensor.ql.delay", "min": -0.2, "max": 0.2, "precision": 0.01}], set={"wheel.radius": 0.0345})
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertFound(p["sensor.s.scale"], 1.1)
        self.assertAlmostEqual(p["sensor.ql.delay"]["value"], 0.05, delta=0.002)
        self.assertFound(p["motor.tau"], 0.16)
        self.assertFalse(p["sensor.s.scale"]["apply"])

    def test_tied_values_follow(self):
        self.records([("rot", 5), ("str", 4)])
        _, p = self.run_it([{**UNKNOWNS[0], "also": [{"path": "idle.friction", "factor": -2}]}, *UNKNOWNS[1:]])
        self.assertAlmostEqual(p["idle.friction"]["value"], -2 * p["wheel.radius"]["value"])
        self.assertEqual(p["idle.friction"]["tied_to"], "wheel.radius")
        self.assertLess(*p["idle.friction"]["ci95"])


class OutsidePrograms(Base):
    def test_a_program_that_crashes_or_refuses_is_worked_around(self):
        self.records([("rot", 5), ("str", 4)], n=2)
        doc, p = self.run_it(UNKNOWNS, "fragile", method={"global": "cma", "evaluations": 40})
        self.assertFound(p["wheel.track"], 0.305)
        self.assertTrue(any("계산이 안 된" in w for w in doc["warnings"]))

    def test_stopping_and_resuming_gives_the_same_result(self):
        self.records([("rot", 5), ("str", 4)])
        path = self.spec(UNKNOWNS, method={"global": "cma", "evaluations": 60})
        full = identify.run(path, self.d / "full")
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        p = subprocess.Popen([sys.executable, str(HERE.parent / "main.py"), "identify", str(path), "-o", str(self.d / "part"), "--progress", "jsonl"],
                             stdout=subprocess.PIPE, text=True, env=env)
        for line in p.stdout:
            if json.loads(line)["event"] == "progress":
                p.send_signal(signal.SIGTERM)
                break
        rest = p.stdout.read()
        p.stdout.close()
        self.assertEqual(p.wait(), 1, rest)
        self.assertEqual(json.loads(rest.splitlines()[-1])["event"], "stopped")
        self.assertFalse((self.d / "part" / "parameters.json").exists())
        points = []
        again = identify.run(path, self.d / "part", resume=True, on_progress=points.append)
        for k in ("parameters", "error", "warnings", "accepted", "calculated_points"):
            self.assertEqual(again[k], full[k], k)
        self.assertFalse((self.d / "part" / "work" / "store").exists())

    def test_a_simulator_that_jumps(self):
        self.records([("rot", 5), ("str", 4)])
        path = self.spec(UNKNOWNS, "jumpy")
        doc = identify.run(path, self.d / "full")
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertGreater(doc["model_jitter"], 0.5)
        self.assertTrue(any("들쭉날쭉" in w for w in doc["warnings"]))
        for p in doc["parameters"]:
            self.assertFound(p, TRUE[p["path"]], 0.02)
            self.assertTrue(p["ci95"][0] <= TRUE[p["path"]] <= p["ci95"][1], p)
        seen = []                                            # stopped in the middle of the cloud, and resumed
        with self.assertRaises(identify.Stopped):
            identify.run(path, self.d / "part", on_progress=seen.append, should_stop=lambda: sum("들쭉날쭉" in e.get("message", "") for e in seen) and len(seen) % 7 == 6)
        again = identify.run(path, self.d / "part", resume=True)
        for k in ("parameters", "error", "warnings", "accepted", "calculated_points", "model_jitter"):
            self.assertEqual(again[k], doc[k], k)

    def test_stop_request_from_a_window(self):
        self.records([("rot", 5), ("str", 4)], n=2)
        until = time.monotonic() + 1.0
        with self.assertRaises(identify.Stopped):
            identify.run(self.spec(UNKNOWNS, "slow", method={"global": "cma", "evaluations": 5000}), self.d / "out", should_stop=lambda: time.monotonic() > until)
        self.assertLess(time.monotonic(), until + 5)

    def test_wrong_input_is_named(self):
        self.records([("rot", 5)], n=2)
        ok = UNKNOWNS[:1]
        for change, word in (({"unknowns": [{"path": "wheel.radios"}]}, "wheel.radios"), ({"unknowns": []}, "unknowns"), ({"measurements": ["x*.json"]}, "x*.json"),
                             ({"unknowns": [{"path": "wheel.radius", "min": 1, "max": 2}]}, "처음 값"), ({"method": {"foldz": 1}}, "foldz"),
                             ({"segments": ["nothing"]}, "nothing"), ({"unknowns": ok + ok}, "두 번"), ({"set": {"a.b": 1}}, "a.b"),
                             ({"forward": {"type": "external", "command": ["no_such_program"]}}, "no_such_program"), ({"forward": {}}, "forward.type"),
                             ({"forward": {"type": "external", "command": [sys.executable, "-c", "print(1)"]}}, "JSON")):
            path = self.spec(ok)
            path.write_text(json.dumps({**json.loads(path.read_text()), **change}))
            with self.assertRaises(CaseError) as e:
                identify.run(path, self.d / "out")
            self.assertIn(word, str(e.exception), change)


class Measurements(Base):
    def test_noise_is_estimated_when_it_is_not_given(self):
        t = np.linspace(0, 10, 500)
        self.assertAlmostEqual(noise_level(np.sin(t) + 0.02 * self.rng.standard_normal(500)) / 0.02, 1, delta=0.15)
        self.records([("arc", 5)], n=1)
        f = self.d / "r0" / "measurement.json"
        doc = json.loads(f.read_text())
        del doc["series"][1]["columns"]["yaw"]["sigma"]
        f.write_text(json.dumps(doc))
        segments, notes, _ = load_measurements([f])
        self.assertIn("yaw", notes[0])
        self.assertAlmostEqual(next(c for c in segments[0].outputs if c.key == "yaw").sigma / 2e-3, 1, delta=0.5)

    def test_same_names_in_two_records(self):
        self.records([("rot", 5)], n=2)
        s, _, _ = load_measurements(sorted(self.d.glob("*/measurement.json")))
        self.assertEqual([x.id for x in s], ["r0/rot_0", "r1/rot_0"])
        s, _, _ = load_measurements(sorted(self.d.glob("*/measurement.json")), only=["rot_*"], holdout=["r1/*"])
        self.assertEqual([x.use for x in s], ["fit", "holdout"])


class Numerics(unittest.TestCase):
    def test_global_search_leaves_a_local_minimum(self):
        def f(x):                                                             # Rastrigin: 1 of about 8000 minima is right
            z = (x - 0.3) * 20
            return 10 * len(z) + np.sum(z * z - 10 * np.cos(2 * np.pi * z))
        found = 0
        for seed in range(6):
            for _, best, _u in estimate.cma_es(lambda X: [f(x) for x in X], np.full(3, 0.8), 0.3, 20000, np.random.default_rng(seed), population=60):
                pass
            found += best < 1e-3
        self.assertGreaterEqual(found, 3)

    def test_the_middle_ignores_spikes_on_one_side(self):
        d = np.random.default_rng(1).standard_normal(200)
        self.assertAlmostEqual(centre(d, 1e6), d.mean(), places=6)
        c = centre(d, 3.0)
        bad = d.copy()
        bad[::10] += 500
        self.assertLess(abs(centre(bad, 3.0) - c), 0.45)                      # 10 % spikes: the mean moves by 50
        for scale in (1e-3, 1.0, np.inf):
            self.assertTrue(np.isfinite(centre(bad * 1e6, scale)))
        self.assertEqual(centre(np.full(5, 2.5), 3.0), 2.5)
        at = centre(bad, 3.0)
        for h in (1e-3, 1e-5, 1e-7):                                          # slopes are taken through it
            self.assertAlmostEqual(centre(bad + h, 3.0) - at, h, delta=1e-11)

    def test_loss_slope_and_far_outliers(self):
        r = np.array([-1e9, -5.0, -1e-9, 0.0, 1e-3, 1.0, 40.0])
        h = 1e-6 * np.maximum(np.abs(r), 1e-3)
        slope = (estimate.soften(r + h, 3.0) - estimate.soften(r - h, 3.0)) / (2 * h)
        np.testing.assert_allclose(estimate.soft_slope(r, 3.0), slope, rtol=1e-5)
        np.testing.assert_array_equal(estimate.soften(r, np.inf), r)

    def test_intervals_have_the_promised_width(self):
        """A straight line with known noise: 95 % of the intervals contain the truth."""
        rng, x = np.random.default_rng(0), np.linspace(0, 1, 40)
        A = np.column_stack([np.ones(40), x]) / 0.1
        hit = 0
        for _ in range(400):
            r = rng.standard_normal(40)
            u = np.linalg.lstsq(A, r, rcond=None)[0]
            k = estimate.knowledge(A, A @ u - r, np.zeros(40), np.zeros(2), np.full(2, 0.25))
            hit += np.sum(np.abs(u) <= k.half * 0.25)
        self.assertTrue(0.93 < hit / 800 < 0.985, hit / 800)


@unittest.skipUnless(available(), "mujoco not installed")
class WithTheMotionModule(Base):
    def swings(self, starts, seconds, shift=0.0):
        """Records of a swinging pendulum with other friction and damping than the template."""
        M = get_module("motion")
        base = copy.deepcopy(template_cases()["pendulum"][1])
        for i, start in enumerate(starts):
            true = copy.deepcopy(base)
            true["joint"]["hinge"], true["duration"], true["initial"]["joint"]["hinge"] = {"damping": 0.004, "frictionloss": 0.012}, seconds, start
            h = M.solve(true)
            f = self.d / f"swing{i}"
            f.mkdir()
            q = M.columns(true, h)["q.hinge"][0][::10] + 0.002 * self.rng.standard_normal(len(h.t[::10])) + shift
            np.savetxt(f / "q.csv", np.column_stack([h.t[::10], q]), delimiter=",", header="t,q", comments="")
            (f / "measurement.json").write_text(json.dumps({"format": "physforge.measurement", "format_version": "1.0", "name": f.name, "series": [
                {"file": "q.csv", "columns": {"q": {"quantity": "joint_position", "target": "hinge", "unit": "rad", "sigma": 0.002}}}],
                "segments": [{"name": "s", "t0": 0.0, "t1": seconds}]}))
        return base

    unknowns = [{"path": "joint.hinge.damping", "min": 1e-4, "max": 0.1}, {"path": "joint.hinge.frictionloss", "min": 0.0, "max": 0.05, "precision": 0.002},
                {"path": "body.arm.mass", "min": 0.1, "max": 1.0}]

    def test_a_swinging_pendulum_tells_friction_and_damping_but_not_mass(self):
        base = self.swings((1.2, 0.8, 0.5, 1.0), 6.0)
        doc, p = self.run_it(self.unknowns, forward={"type": "builtin", "case": base})
        self.assertEqual({v["verdict"] for v in p.values()}, {"group"})       # a swing only knows ratios to the mass
        self.assertEqual(len(doc["groups"][0]["members"]), 3)
        self.assertAlmostEqual(p["joint.hinge.damping"]["value"] / p["body.arm.mass"]["value"], 0.01, delta=0.001)
        doc, p = self.run_it(self.unknowns[:2], forward={"type": "builtin", "case": base})
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        self.assertFound(p["joint.hinge.damping"], 0.004, 0.05)
        self.assertFound(p["joint.hinge.frictionloss"], 0.012, 0.05)

    def test_the_zero_of_an_encoder_does_not_disturb_the_start(self):
        """The model starts from the measured angle, which contains the sensor's own error."""
        base = self.swings((1.0, 0.7, -0.6), 3.0, shift=0.08)
        base["joint"]["hinge"] = {"damping": 0.004, "frictionloss": 0.012}
        doc, p = self.run_it([{"path": "sensor.q.offset", "min": -0.3, "max": 0.3, "precision": 0.01}], forward={"type": "builtin", "case": base})
        self.assertEqual(p["sensor.q.offset"]["verdict"], "determined")
        self.assertAlmostEqual(p["sensor.q.offset"]["value"], 0.08, delta=0.002)
        self.assertLess(doc["error"]["fit"]["all_found"], 1.2)


if __name__ == "__main__":
    unittest.main()
