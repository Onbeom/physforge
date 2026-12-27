"""Multibody motion: rigid bodies, joints, motors, contact and friction (engine: MuJoCo).

The case names every value the way robot simulators do (joint.<name>.damping ...), so the same
identification file can run on this module or on another MuJoCo-based simulator. docs/MOTION.md.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from ...core.case import CaseError, safe_name, save_case
from ...core.measurement import Column, Segment
from ...core.registry import Issue, PhysicsModule, register
from . import simulate
from .model import Model, available

WAVES = ("constant", "sine", "triangle", "table")

PENDULUM = """<mujoco><worldbody>
  <body name="arm" pos="0 0 1"><joint name="hinge" type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 -0.25" mass="0.4" diaginertia="0.0085 0.0085 0.0002"/></body>
</worldbody></mujoco>"""

DOUBLE = """<mujoco><worldbody>
  <body name="upper" pos="0 0 1"><joint name="shoulder" type="hinge" axis="0 1 0"/>
    <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.015" mass="0.3" contype="0" conaffinity="0"/>
    <body name="lower" pos="0 0 -0.3"><joint name="elbow" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.25" size="0.012" mass="0.2" contype="0" conaffinity="0"/></body></body>
</worldbody></mujoco>"""

ROVER = """<mujoco><option cone="elliptic"/><worldbody>
  <body name="chassis" pos="0 0 0.033"><freejoint/>
    <inertial pos="-0.03 0 0.02" mass="1.6" diaginertia="0.012 0.012 0.02"/>
    <geom name="chassis" type="box" pos="-0.06 0 0.05" size="0.12 0.12 0.03" mass="0"/>
    <body name="wheel_left" pos="0 0.144 0"><joint name="wheel_left_joint" axis="0 1 0" damping="0.01" armature="0.002"/>
      <geom type="cylinder" euler="90 0 0" size="0.033 0.009" mass="0.03" friction="1"/></body>
    <body name="wheel_right" pos="0 -0.144 0"><joint name="wheel_right_joint" axis="0 1 0" damping="0.01" armature="0.002"/>
      <geom type="cylinder" euler="90 0 0" size="0.033 0.009" mass="0.03" friction="1"/></body>
    <body name="caster" pos="-0.177 0 -0.028"><geom type="sphere" size="0.005" mass="0.005" friction="0.05"/></body>
  </body></worldbody></mujoco>"""


def _case(name, description, model, **sections) -> dict:
    return {"physics": "motion", "name": name, "description": description,
            "model": {"gravity": [0.0, 0.0, -9.81], "timestep": 0.002, "integrator": "implicitfast", **model},
            "joint": {}, "body": {}, "geom": {}, "actuator": {}, "input": [], "initial": {"joint": {}, "velocity": {}},
            "duration": 5.0, "output": {"period": 0.01}, **sections}


def template_cases() -> dict:
    return {
        "pendulum": ("진자 (감쇠와 마찰)", _case(
            "pendulum", "막대 하나가 흔들리다 멈춥니다. 축의 점성 감쇠와 마른 마찰이 멈추는 모양을 정합니다.", {"mjcf": PENDULUM},
            joint={"hinge": {"damping": 0.01, "frictionloss": 0.005}}, initial={"joint": {"hinge": 1.0}, "velocity": {}}, duration=10.0)),
        "double_pendulum": ("이중 진자", _case(
            "double_pendulum", "막대 둘이 이어진 진자. 마찰이 없어 에너지가 그대로여야 합니다.", {"mjcf": DOUBLE, "timestep": 0.001, "integrator": "rk4"},
            initial={"joint": {"shoulder": 1.5, "elbow": 0.5}, "velocity": {}})),
        "rover": ("두 바퀴 차 (직진 · 회전)", _case(
            "rover", "바퀴 두 개와 받침 하나로 달리는 차. 앞으로 가다가 제자리에서 돕니다.", {"mjcf": ROVER, "floor": True},
            geom={"world": {"friction": 0.3}},
            actuator={"left": {"type": "velocity", "joint": "wheel_left_joint", "kv": 0.5, "force": 1.0},
                      "right": {"type": "velocity", "joint": "wheel_right_joint", "kv": 0.5, "force": 1.0}},
            drive={"left": "left", "right": "right", "radius": 0.033, "track": 0.288},
            input=[{"quantity": "body_velocity_command", "axis": "x", "type": "table", "times": [0.0, 0.5, 4.0], "values": [0.0, 0.2, 0.0]},
                   {"quantity": "body_velocity_command", "axis": "yaw", "type": "table", "times": [0.0, 4.5, 8.0], "values": [0.0, 0.8, 0.0]}],
            duration=9.0)),
        "arm": ("위치 제어 팔", _case(
            "arm", "모터가 두 관절을 정해진 각도로 움직입니다. 무게 때문에 목표보다 처집니다.", {"mjcf": DOUBLE},
            joint={"shoulder": {"damping": 0.05, "frictionloss": 0.02, "armature": 0.01}, "elbow": {"damping": 0.05, "frictionloss": 0.02, "armature": 0.01}},
            actuator={"shoulder": {"type": "position", "joint": "shoulder", "kp": 20.0, "kv": 0.5, "force": 4.0},
                      "elbow": {"type": "position", "joint": "elbow", "kp": 20.0, "kv": 0.5, "force": 4.0}},
            input=[{"quantity": "joint_position_command", "target": "shoulder", "type": "sine", "offset": 0.5, "amplitude": 0.4, "frequency": 0.3},
                   {"quantity": "joint_position_command", "target": "elbow", "type": "table", "times": [0.0, 1.0, 3.0], "values": [0.0, 0.8, 0.2]}])),
    }


def wave(spec: dict, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Times and values of one input of a case."""
    kind = spec.get("type", "constant")
    if kind == "table":
        times, values = np.asarray(spec.get("times", []), float), np.asarray(spec.get("values", []), float)
        if len(times) == 0 or times.shape != values.shape or np.any(np.diff(times) < 0):
            raise CaseError("input: times 와 values 는 개수가 같고 시각은 커지는 순서여야 합니다")
        return times, values
    if kind == "constant":
        return np.array([t[0]]), np.array([float(spec.get("value", 0.0))])
    if kind not in WAVES:
        raise CaseError(f"input.type: {', '.join(WAVES)} 중 하나여야 합니다 ({kind})")
    phase = float(spec.get("frequency", 1.0)) * (t - float(spec.get("start", 0.0)))
    shape = np.sin(2 * np.pi * phase) if kind == "sine" else 1 - 4 * np.abs((phase + 0.25) % 1.0 - 0.5)
    return t, np.where(t >= float(spec.get("start", 0.0)), float(spec.get("offset", 0.0)) + float(spec.get("amplitude", 1.0)) * shape,
                       float(spec.get("offset", 0.0)))


class MotionModule(PhysicsModule):
    key = "motion"
    title = "운동 (Motion)"
    title_en = "Multibody motion"
    available = available()
    summary = "강체·관절·모터·마찰·접촉의 시간 변화" if available else "강체 다물체 동역학 (MuJoCo 를 설치하면 사용)"
    starts_from_measurements = True
    sections = {"geometry": ["model"], "mesh": ["body", "geom", "joint"],
                "setup": ["actuator", "current", "command", "drive", "drag", "input", "initial"], "solve": ["duration"], "results": ["output"]}
    stage_labels = {"geometry": "모형", "mesh": "몸체 · 관절", "setup": "모터 · 명령"}
    planned = "사용하려면 이 파이썬에 mujoco 3.3.0 을 설치하세요 (pip install mujoco==3.3.0)."

    # --- case -----------------------------------------------------------
    def default_case(self) -> dict:
        return template_cases()["pendulum"][1]

    def templates(self) -> dict:
        return template_cases()

    def residual_names(self, case):
        return ["time", "energy"]

    def progress(self, case, done):
        return min(done * float((case.get("model") or {}).get("timestep", 0.002)) / max(float(case.get("duration", 5.0)), 1e-9), 1.0)

    def validate(self, case) -> list[Issue]:
        out = []

        def number(value, stage, what, field, low=0.0, strict=True):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or (value <= low if strict else value < low):
                out.append(Issue(stage, "error", f"{what}: {'0보다 큰' if strict else '0 이상인'} 숫자여야 합니다", field))
                return False
            return True
        model = case.get("model") or {}
        step = number(model.get("timestep", 0.002), "mesh", "걸음 크기", "model.timestep")
        number(case.get("duration", 5.0), "solve", "계산할 시간", "duration")
        g = model.get("gravity", [0, 0, -9.81])
        if not (isinstance(g, (list, tuple)) and len(g) == 3 and all(isinstance(x, (int, float)) and np.isfinite(x) for x in g)):
            out.append(Issue("setup", "error", "중력은 숫자 3개여야 합니다", "model.gravity"))
        if model.get("integrator", "implicitfast") not in ("euler", "rk4", "implicit", "implicitfast"):
            out.append(Issue("solve", "error", "적분 방법은 euler, rk4, implicit, implicitfast 중 하나입니다", "model.integrator"))
        if out:
            return out
        try:
            m = Model(case)
            t = np.arange(2) * m.m.opt.timestep
            simulate.commands(case, m, t, self._inputs(case, t))
            for x in case.get("drag") or []:
                simulate.Drag(x, m)
            for part in ("joint", "velocity"):
                for name in (case.get("initial") or {}).get(part) or {}:
                    if name not in m.joints:
                        raise CaseError(f"initial.{part}.{name}: 모형에 없는 관절입니다")
        except CaseError as e:
            return [Issue("setup", "error", str(e))]
        if step and model.get("timestep", 0.002) > 0.005:
            out.append(Issue("mesh", "warning", "걸음이 5 ms 보다 크면 접촉과 빠른 관절의 계산이 부정확해집니다", "model.timestep"))
        if not (m.m.nv > 0):
            out.append(Issue("geometry", "error", "움직이는 관절이 없습니다"))
        return out

    @staticmethod
    def _inputs(case, t) -> list:
        return [(x.get("quantity", "actuator_command"), x.get("target", ""), x.get("axis", ""), *wave(x, t)) for x in case.get("input") or []]

    # --- pipeline --------------------------------------------------------
    def build_mesh(self, case):
        return Model(case)

    def solve(self, case, mesh=None, monitor=None, should_stop=None):
        model = mesh if isinstance(mesh, Model) and mesh.case == case else Model(case)
        dt = model.m.opt.timestep
        t = dt * np.arange(int(round(float(case.get("duration", 5.0)) / dt)) + 1)
        u = simulate.commands(case, model, t, self._inputs(case, t))
        start = case.get("initial") or {}
        settle = float((case.get("model") or {}).get("settle", 5.0)) if model.root() is not None else 0.0
        h = simulate.run(model, t, u, start.get("joint"), start.get("velocity"), settle, monitor, should_stop)
        h.model = model
        return h

    def columns(self, case, h) -> dict:
        """Every history of a result: name -> (values, unit)."""
        model, m = h.model, h.model.m
        out = {"t": (h.t, "s")}
        for name, j in model.joints.items():
            if m.jnt_type[j] in (2, 3):
                slide = m.jnt_type[j] == 2
                out[f"q.{name}"] = (h.q[:, m.jnt_qposadr[j]], "m" if slide else "rad")
                out[f"dq.{name}"] = (h.v[:, m.jnt_dofadr[j]], "m/s" if slide else "rad/s")
        for name, a in model.motors.items():
            out[f"force.{name}"] = (h.force[:, a], "N*m")
        if model.root() is not None:
            for i, k in enumerate(("x", "y", "z", "yaw")):
                out[k] = (h.pose[:, i], "rad" if k == "yaw" else "m")
        out["energy.potential"], out["energy.kinetic"] = (h.energy[:, 0], "J"), (h.energy[:, 1], "J")
        return out

    def summarize(self, case, h) -> dict:
        cols = self.columns(case, h)
        out = {"physics": "motion", "duration": float(h.t[-1]), "steps": h.iterations, "message": h.message,
               "final": {k: float(v[-1]) for k, (v, _) in cols.items() if k != "t" and len(v)},
               "max_abs": {k: float(np.max(np.abs(v))) for k, (v, _) in cols.items() if k.startswith(("dq.", "force."))}}
        return out

    def export(self, case, h, out_dir, formats=("json", "csv"), name=None) -> list:
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        base = safe_name(name or case.get("name") or "motion")
        cols = self.columns(case, h)
        every = max(1, round(float((case.get("output") or {}).get("period", 0.01)) / h.model.m.opt.timestep))
        pick = np.arange(0, len(h.t), every)
        files = [save_case(case, out / f"{base}.case.json")]
        if "json" in formats:
            p = out / f"{base}.result.json"
            p.write_text(json.dumps({"format": "physforge.motion_result", "format_version": "1.0", "name": base,
                                     "summary": self.summarize(case, h), "units": {k: u for k, (_, u) in cols.items()},
                                     "values": {k: {"value": v, "unit": u} for k, (v, u) in h.model.values.items()},
                                     "series": {k: [float(f"{x:.9g}") for x in v[pick]] for k, (v, _) in cols.items()}},
                                    ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
            files.append(p)
        if "csv" in formats:
            p = out / f"{base}.series.csv"
            with p.open("w", encoding="utf-8", newline="") as fh:
                w = csv.writer(fh, lineterminator="\n")
                w.writerow(cols)
                w.writerows([f"{x:.9g}" for x in row] for row in np.column_stack([v[pick] for v, _ in cols.values()]))
            files.append(p)
        return files

    # --- identification --------------------------------------------------
    def parameters(self, case) -> dict:
        return dict(Model(case).values)

    def observe(self, case, segment) -> dict:
        return simulate.observe(case, segment)

    def experiments(self, case, segments) -> list:
        """Movements worth recording next: each motor slowly (friction, weight), quickly (inertia, gains) and in
        steps (gains, force limit); a vehicle straight, turning and both."""
        model = Model(case)
        first = segments[0]
        period = min((float(np.median(np.diff(c.t))) for s in segments for c in s.outputs if c.t is not None and len(c.t) > 2), default=0.02)
        t = np.arange(0.0, 8.0 + period / 2, period)
        columns = {c.key: c for s in segments for c in s.outputs if c.t is not None}
        fine = np.arange(-1.0, 8.0, 0.01)
        old = [(c.quantity, c.spec.get("target", ""), c) for c in first.inputs if c.quantity != "joint_position"]

        def make(name, text, moves):
            inputs = [Column(k, q, {"target": a, "axis": x}, tt, v) for k, (q, a, x, tt, v) in enumerate(moves)]
            moved = {(q, a) for q, a, *_ in moves}
            for q, a, c in old:                     # the others hold the value they had
                if (q, a) not in moved and len(c.v) and q != "body_velocity_command":
                    k = max(int(np.searchsorted(c.t, first.t0, side="right")) - 1, 0)
                    inputs.append(Column(f"hold{len(inputs)}", q, c.spec, np.array([-1.0]), c.v[k: k + 1]))
            return Segment(name, name, "다음 실험", "candidate", 0.0, float(t[-1]), dict(first.set),
                           [Column(k, c.quantity, c.spec, t, np.empty(0), c.sigma) for k, c in columns.items()], text, inputs)
        out = []
        if (case.get("drive") or {}).get("left"):
            speeds = {ax: max([float(np.nanmax(np.abs(c.v))) for s in segments for c in s.inputs
                               if c.quantity == "body_velocity_command" and c.spec.get("axis") == ax and len(c.v)] + [d]) for ax, d in (("x", 0.1), ("yaw", 0.5))}
            on = ((fine > 0.5) & (fine < 6.5)).astype(float)
            for name, text, v, w in (("직진", "곧게 앞으로 갔다가 멈추기", 1, 0), ("회전", "제자리에서 돌고 멈추기", 0, 1), ("호", "돌면서 앞으로 가기", 1, 0.7),
                                     ("빠른 왕복", "앞뒤로 빠르게 되풀이", 2, 0)):
                wave_ = np.sign(np.sin(2 * np.pi * fine)) if v == 2 else 1.0
                out.append(make(name, text, [("body_velocity_command", "", "x", fine, min(v, 1) * speeds["x"] * on * wave_),
                                             ("body_velocity_command", "", "yaw", fine, w * speeds["yaw"] * on)]))
        m = model.m
        for name, a in model.motors.items():
            if name in ((case.get("drive") or {}).get("left"), (case.get("drive") or {}).get("right")):
                continue
            joint = model._name("JOINT", m.actuator_trnid[a, 0])
            seen = [c.v for s in segments for c in s.inputs if len(c.v) and (c.spec.get("target") in (joint, name))]
            seen = seen or [c.v for s in segments for c in s.outputs if len(c.v) and c.quantity == "joint_position" and c.spec.get("target") == joint]
            low, high = (min(float(np.nanmin(v)) for v in seen), max(float(np.nanmax(v)) for v in seen)) if seen else (-0.5, 0.5)
            middle, half = (low + high) / 2, max((high - low) / 2, 0.1)
            moves = {"느린 왕복": 1 - 4 * np.abs((fine / 8 + 0.25) % 1 - 0.5), "빠른 왕복": 0.3 * np.sin(4 * np.pi * fine),
                     "계단": np.sign(np.sin(np.pi * fine / 2))}
            for kind, shape in moves.items():
                out.append(make(f"{joint} {kind}", f"{joint} 를 {middle - half * np.max(np.abs(shape)):.2f} ~ {middle + half * np.max(np.abs(shape)):.2f} 사이에서 {kind}",
                                [("actuator_command", name, "", fine, middle + half * shape)]))
        return out


register(MotionModule())
