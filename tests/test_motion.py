"""Multibody motion against problems with a known answer, and identification with the motion module."""
import copy
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.special import ellipk

from physforge.core import identify
from physforge.core.case import CaseError, load_case, save_case
from physforge.core.measurement import Column, Segment
from physforge.core.registry import get_module
from physforge.physics.motion.model import available

HAS = available()
if HAS:
    from physforge.physics.motion.model import Model
    from physforge.physics.motion.module import template_cases

G = 9.81


def case_of(name="pendulum", **change):
    c = copy.deepcopy(template_cases()[name][1])
    for k, v in change.items():
        c[k] = {**c[k], **v} if isinstance(v, dict) and isinstance(c.get(k), dict) else v
    return c


def solve(case):
    M = get_module("motion")
    problems = [i.message for i in M.validate(case) if i.level == "error"]
    assert not problems, problems
    h = M.solve(case)
    assert h.converged, h.message
    return {k: v for k, (v, _) in M.columns(case, h).items()}


def crossings(t, y):
    """Times at which y goes up through zero."""
    k = np.flatnonzero((y[:-1] < 0) & (y[1:] >= 0))
    return t[k] - y[k] * (t[k + 1] - t[k]) / (y[k + 1] - y[k])


def block(angle_deg, mu, speed=0.0, extra=""):
    """A flat block on a plane; the tilt is put into the direction of gravity."""
    a = np.radians(angle_deg)
    return {"physics": "motion", "name": "block", "duration": 1.0,
            "model": {"mjcf": '<mujoco><option cone="elliptic" impratio="10"/><worldbody><body name="block" pos="0 0 0.05"><freejoint/>'
                              '<geom type="box" size="0.1 0.1 0.05" mass="2"/></body></worldbody></mujoco>',
                      "floor": True, "gravity": [G * np.sin(a), 0, -G * np.cos(a)], "timestep": 0.001, "settle": 0.0},
            "geom": {"world": {"friction": mu}, "block": {"friction": mu}}}


@unittest.skipUnless(HAS, "mujoco not installed")
class KnownAnswers(unittest.TestCase):
    def test_large_pendulum_period_and_energy(self):
        c = case_of(joint={"hinge": {"damping": 0.0, "frictionloss": 0.0}}, initial={"joint": {"hinge": 2.0}, "velocity": {}},
                    model={"timestep": 0.001, "integrator": "rk4"})
        r = solve(c)
        inertia = 0.0085 + 0.4 * 0.25 ** 2
        period = 4 * np.sqrt(inertia / (0.4 * G * 0.25)) * ellipk(np.sin(1.0) ** 2)
        self.assertAlmostEqual(np.mean(np.diff(crossings(r["t"], r["q.hinge"]))) / period, 1, delta=1e-5)
        e = r["energy.potential"] + r["energy.kinetic"]
        self.assertLess(np.ptp(e), 1e-7)

    def test_viscous_and_dry_friction_have_their_own_decay(self):
        inertia, k = 0.0085 + 0.4 * 0.25 ** 2, 0.4 * G * 0.25
        start = {"joint": {"hinge": 0.05}, "velocity": {}}
        r = solve(case_of(joint={"hinge": {"damping": 0.004, "frictionloss": 0.0}}, initial=start, model={"timestep": 0.0005}))
        q = r["q.hinge"]
        peak = np.flatnonzero((q[1:-1] > q[:-2]) & (q[1:-1] >= q[2:])) + 1
        rate = np.polyfit(r["t"][peak], np.log(q[peak]), 1)[0]
        self.assertAlmostEqual(rate / (-0.004 / (2 * inertia)), 1, delta=0.01)       # exponential
        r = solve(case_of(joint={"hinge": {"damping": 0.0, "frictionloss": 0.002}}, initial=start, model={"timestep": 0.0005}))
        q = r["q.hinge"]
        peak = np.flatnonzero((q[1:-1] > q[:-2]) & (q[1:-1] >= q[2:])) + 1
        drop = -np.diff(q[np.append(0, peak)])[:4]
        np.testing.assert_allclose(drop, 4 * 0.002 / k, rtol=0.03)                    # the same loss every swing

    def test_block_on_a_slope(self):
        for angle, mu in ((30, 0.2), (20, 0.1)):
            r = solve(block(angle, mu))
            a = np.radians(angle)
            fit = np.polyfit(r["t"], r["x"], 2)
            self.assertAlmostEqual(2 * fit[0] / (G * (np.sin(a) - mu * np.cos(a))), 1, delta=0.01)
        self.assertLess(abs(solve(block(20, 0.5))["x"][-1]), 0.005)                   # tan 20 = 0.36 < 0.5: it stays

    def test_wheels_roll_without_slip(self):
        c = case_of("rover", input=[{"quantity": "body_velocity_command", "axis": "x", "type": "table", "times": [0, 0.5, 4], "values": [0, 0.2, 0]}],
                    duration=5.0)
        r = solve(c)
        self.assertAlmostEqual(r["x"][-1] / (0.033 * r["q.wheel_left_joint"][-1]), 1, delta=0.01)
        c["input"][0]["axis"], c["input"][0]["values"] = "yaw", [0, 0.8, 0]
        r = solve(c)
        turn = 0.033 * (r["q.wheel_right_joint"][-1] - r["q.wheel_left_joint"][-1]) / 0.288
        self.assertAlmostEqual((r["yaw"][-1] - r["yaw"][0]) / turn, 1, delta=0.05)

    def test_position_motor_sags_by_weight_over_stiffness(self):
        c = case_of(actuator={"m": {"type": "position", "joint": "hinge", "kp": 12.0, "kv": 1.0}},
                    input=[{"quantity": "joint_position_command", "target": "hinge", "value": 1.2}],
                    joint={"hinge": {"damping": 0.05, "frictionloss": 0.0}}, initial={"joint": {"hinge": 1.2}, "velocity": {}})
        q = solve(c)["q.hinge"][-1]
        self.assertAlmostEqual(12.0 * (1.2 - q), 0.4 * G * 0.25 * np.sin(q), delta=1e-6)

    def test_drag_gives_the_terminal_speed(self):
        c = {"physics": "motion", "name": "drop", "duration": 4.0, "model": {"timestep": 0.001, "settle": 0.0, "mjcf":
             '<mujoco><worldbody><body name="ball"><freejoint/><geom size="0.05" mass="0.1"/></body></worldbody></mujoco>'},
             "drag": [{"body": "ball", "axis": [0, 0, 1], "speed": [2.0, 4.0], "force": [0.08, 0.32]}]}     # F = 0.02 v^2
        z = solve(c)["z"]
        v = np.sqrt(0.1 * G / 0.02)
        t = np.arange(len(z)) * 0.001
        np.testing.assert_allclose(z, -v ** 2 / G * np.log(np.cosh(G * t / v)), atol=0.01)

    def test_smaller_steps_converge(self):
        ends = [solve(case_of(duration=1.0, model={"timestep": h}))["q.hinge"][-1] for h in (0.004, 0.002, 0.001, 0.0005)]
        d = np.abs(np.diff(ends))
        self.assertTrue(np.all(d[1:] < 0.7 * d[:-1]), d)


@unittest.skipUnless(HAS, "mujoco not installed")
class Models(unittest.TestCase):
    def test_changed_values_equal_a_model_written_with_them(self):
        import mujoco
        xml = template_cases()["rover"][1]["model"]["mjcf"]
        changed = xml.replace('damping="0.01" armature="0.002"/>\n      <geom type="cylinder" euler="90 0 0" size="0.033 0.009" mass="0.03" friction="1"',
                              'damping="0.03" armature="0.004"/>\n      <geom type="cylinder" euler="90 0 0" size="0.035 0.009" mass="0.03" friction="0.7"')
        self.assertNotEqual(xml, changed)
        c = case_of("rover", geom={w: {"radius": 0.035, "friction": 0.7} for w in ("wheel_left", "wheel_right")},
                    joint={w: {"damping": 0.03, "armature": 0.004} for w in ("wheel_left_joint", "wheel_right_joint")}, actuator={}, input=[])
        c["model"]["floor"], c["geom"] = False, {k: v for k, v in c["geom"].items() if k != "world"}
        a, b = Model(c).m, mujoco.MjModel.from_xml_string(changed)
        # (the wheel's inertia is not a consequence of its radius here: the case changes only what it names)
        for f in ("geom_size", "geom_rbound", "geom_aabb", "geom_friction", "dof_damping", "dof_armature"):
            np.testing.assert_allclose(getattr(a, f), getattr(b, f), atol=1e-12, err_msg=f)

    def test_urdf_with_a_fixed_link_a_mesh_and_a_free_base(self):
        with tempfile.TemporaryDirectory() as d:
            pack = Path(d) / "robot_description"
            (pack / "meshes").mkdir(parents=True)
            (pack / "urdf").mkdir()
            tetra = [((0, 0, 0), (0, .1, 0), (.1, 0, 0)), ((0, 0, 0), (.1, 0, 0), (0, 0, .1)), ((0, 0, 0), (0, 0, .1), (0, .1, 0)), ((.1, 0, 0), (0, .1, 0), (0, 0, .1))]
            data = np.zeros(4, dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            data["v"] = tetra
            (pack / "meshes" / "a.stl").write_bytes(b"\0" * 80 + np.uint32(4).tobytes() + data.tobytes())
            inertial = '<inertial><origin xyz="0 0 0"/><mass value="{}"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial>'
            (pack / "urdf" / "r.urdf").write_text(f"""<robot name="r">
              <link name="base">{inertial.format(1)}<visual><geometry><mesh filename="package://nowhere/x.dae"/></geometry></visual>
                <collision><geometry><mesh filename="package://robot_description/meshes/a.stl"/></geometry></collision></link>
              <link name="plate">{inertial.format(0.5)}</link><link name="arm">{inertial.format(0.2)}</link>
              <joint name="fix" type="fixed"><parent link="base"/><child link="plate"/><origin xyz="0 0 0.1"/></joint>
              <joint name="turn" type="revolute"><parent link="plate"/><child link="arm"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>""")
            c = {"physics": "motion", "model": {"file": "robot_description/urdf/r.urdf", "free": True}, "body": {"plate": {"mass": 0.7}}, "duration": 0.1}
            save_case(c, Path(d) / "c.json")
            m = Model(load_case(Path(d) / "c.json"))
            self.assertEqual(sorted(m.bodies), ["arm", "base", "plate", "world"])
            self.assertAlmostEqual(float(m.m.body_mass.sum()), 1.9)
            self.assertEqual((m.m.nv, m.value("body.plate.mass")), (7, 0.7))
            solve(load_case(Path(d) / "c.json"))

    def test_a_measured_joint_moves_the_rest_as_it_did(self):
        """Wheel angles of a drive, given back at 13 Hz: the body goes the same way, whatever the motors would do."""
        M, c = get_module("motion"), case_of("rover")
        h = M.solve(c)
        q = {f"wheel_{k}_joint": M.columns(c, h)[f"q.wheel_{k}_joint"][0] for k in ("left", "right")}
        t = h.t[::39]
        s = Segment("a", "a", "r", "fit", 0.0, float(t[-1]), {}, [
            *(Column(k, *what, t, h.pose[::39, i], 1e-3) for k, what, i in (("x", ("body_position", {"axis": "x"}), 0), ("yaw", ("body_yaw", {}), 3))),
            Column("w", "joint_velocity", {"target": "wheel_left_joint"}, t, 0 * t, 1e-3)], "",
            [Column(k, "joint_position", {"target": k}, t, v[::39] + 5.0) for k, v in q.items()])
        got = M.observe(c, s)
        self.assertNotIn("w", got)                          # it follows the record: nothing to compare
        self.assertLess(np.max(np.abs(np.interp(t, *got["x"]) - h.pose[::39, 0])), 0.003)       # of 0.68 m
        self.assertLess(np.max(np.abs(np.interp(t, *got["yaw"]) - h.pose[::39, 3])), 0.004)     # of 2.66 rad
        other = case_of("rover", joint={"wheel_left_joint": {"damping": 1.0, "frictionloss": 0.5}})
        other["actuator"]["left"]["kv"] = 0.01
        np.testing.assert_allclose(M.observe(other, s)["yaw"][1], got["yaw"][1], atol=1e-5)
        arm = case_of("double_pendulum", initial={"joint": {"shoulder": 0.8, "elbow": 0.3}, "velocity": {}})          # a measured arm joint swings the free one
        h = M.solve(arm)
        k = h.t[::10] <= 2.0
        e = Column("e", "joint_position", {"target": "elbow"}, h.t[::10][k], h.q[::10, 1][k], 1e-3)
        s = Segment("a", "a", "r", "fit", 0.0, 2.0, {}, [e], "", [Column("s", "joint_position", {"target": "shoulder"}, h.t[::10], h.q[::10, 0])])
        np.testing.assert_allclose(np.interp(e.t, *M.observe(arm, s)["e"]), e.v, atol=0.01)

    def test_measured_wheels_give_radius_and_track_of_a_robot_that_ignores_its_commands(self):
        """The wheels turn 10 % less than commanded while turning, which the model does not know: solved from the
        measured wheel angles to the body, radius and distance of the wheels still come out right."""
        M, rng = get_module("motion"), np.random.default_rng(1)
        with tempfile.TemporaryDirectory() as d:
            for n, (v, w) in enumerate(((0.1, 0), (0.2, 0), (0, 0.5), (0, 1.0))):
                c = case_of("rover", duration=4.0, model={"timestep": 0.004}, geom={k: {"radius": 0.032} for k in ("wheel_left", "wheel_right")})
                c["input"] = [{"quantity": "body_velocity_command", "axis": a, "type": "table", "times": [0.0, 0.5, 3.5], "values": [0.0, x, 0.0]}
                              for a, x in (("x", v), ("yaw", 0.9 * w))]
                h = M.solve(c)
                q = [M.columns(c, h)[f"q.wheel_{k}_joint"][0] for k in ("left", "right")]
                sigma = (1.5e-3, 1.5e-3, 1e-3, 1e-3, 2e-3)
                rows = np.column_stack([*q, h.pose[:, 0], h.pose[:, 1], h.pose[:, 3]])[::12]
                np.savetxt(Path(d) / f"o{n}.csv", np.column_stack([h.t[::12], rows + sigma * rng.standard_normal(rows.shape)]), delimiter=",", header="t,ql,qr,x,y,yaw", comments="")
                np.savetxt(Path(d) / f"c{n}.csv", [[0, 0, 0], [0.5, v, w], [3.5, 0, 0]], delimiter=",", header="t,v,w", comments="")
                column = [("ql", "joint_position", {"target": "wheel_left_joint"}), ("qr", "joint_position", {"target": "wheel_right_joint"}),
                          ("x", "body_position", {"axis": "x"}), ("y", "body_position", {"axis": "y"}), ("yaw", "body_yaw", {})]
                (Path(d) / f"m{n}.json").write_text(json.dumps({"format": "physforge.measurement", "format_version": "1.0", "name": f"r{n}", "series": [
                    {"file": f"c{n}.csv", "role": "input", "columns": {k: {"quantity": "body_velocity_command", "axis": a} for k, a in (("v", "x"), ("w", "yaw"))}},
                    {"file": f"o{n}.csv", "columns": {k: {"quantity": what, "sigma": s, "offset": "free", **more} for (k, what, more), s in zip(column, sigma)}}],
                    "segments": [{"name": "s", "t0": 0.2, "t1": 3.9}]}))
            (Path(d) / "id.json").write_text(json.dumps({"format": "physforge.identify", "format_version": "1.0", "measurements": ["m*.json"], "method": {"global": "none"},
                "forward": {"type": "builtin", "case": case_of("rover", model={"timestep": 0.004, "preroll": 0.2})}, "columns": {"q?": {"role": "input"}}, "unknowns": [
                    {"path": "geom.wheel_left.radius", "also": ["geom.wheel_right.radius"], "min": 0.02, "max": 0.05},
                    {"path": "body.wheel_left.pos_y", "also": [{"path": "body.wheel_right.pos_y", "factor": -1}], "initial": 0.15, "min": 0.1, "max": 0.2}]}))
            doc = identify.run(Path(d) / "id.json", Path(d) / "out")
        self.assertTrue(doc["accepted"], doc["rejected_because"])
        p = {x["path"]: x for x in doc["parameters"]}
        self.assertAlmostEqual(p["geom.wheel_left.radius"]["value"], 0.032, delta=0.0001)
        self.assertAlmostEqual(p["body.wheel_right.pos_y"]["value"], -0.144, delta=0.0006)

    def test_the_start_of_a_quick_movement_is_found(self):
        """A parabola does not fit the first samples of a quick swing; the start must still come out."""
        M, c = get_module("motion"), case_of("pendulum", initial={"joint": {"hinge": 1.7}, "velocity": {}}, duration=2.0)
        h, rng = M.solve(c), np.random.default_rng(4)
        for every in (10, 40):
            t = h.t[::every]
            seen = Column("q", "joint_position", {"target": "hinge"}, t, h.q[::every, 0] + 1e-3 * rng.standard_normal(len(t)), 1e-3)
            t, y = M.observe(c, Segment("a", "a", "r", "fit", 0.0, 2.0, {}, [seen]))["q"]
            self.assertLess(np.max(np.abs(y - h.q[:, 0])), 0.003, every)

    def test_wrong_input_is_named(self):
        M = get_module("motion")
        for change, word in (({"joint": {"nope": {"damping": 1}}}, "nope"), ({"joint": {"hinge": {"damping": -1}}}, "0 이상"),
                             ({"model": {"mjcf": "<mujoco><oops/></mujoco>"}}, "모형을"), ({"duration": 0}, "0보다 큰"),
                             ({"input": [{"quantity": "joint_position_command", "target": "hinge"}]}, "모터가 없습니다"),
                             ({"drag": [{"body": "x"}]}, "drag.body"), ({"actuator": {"m": {"type": "position", "joint": "hinge"}}}, "kp")):
            found = [i.message for i in M.validate(case_of(**change)) if i.level == "error"]
            self.assertTrue(found and word in found[0], (change, found))


if __name__ == "__main__":
    unittest.main()
