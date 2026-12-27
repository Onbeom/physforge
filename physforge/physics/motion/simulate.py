"""Running a model: commands in, histories out; and repeating what was done in a measurement."""
from __future__ import annotations

import copy
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.signal import lfilter

from ...core.case import CaseError
from ...core.measurement import _read_csv, centre
from .model import Model

BODY = ("body_position", "body_yaw", "body_velocity", "body_angular_velocity")
JOINT = ("joint_position", "joint_velocity", "joint_torque", "motor_current")
START_SPAN = 0.15         # s of a record from which its starting value and speed are read
START_STEPS = 12          # most corrections of that start (2 or 3 are usual)
COMMANDS = ("joint_position_command", "joint_velocity_command", "joint_torque_command", "actuator_command", "body_velocity_command")
HELD = 1e4                # inertia given to a joint that follows a record, times the largest one of the model


@dataclass
class History:
    t: np.ndarray
    q: np.ndarray                       # joint coordinates (nq)
    v: np.ndarray                       # joint velocities (nv)
    force: np.ndarray                   # motor torques (nu)
    pose: np.ndarray                    # x, y, z, unwrapped yaw of the free body (or zeros)
    energy: np.ndarray                  # potential, kinetic
    converged: bool = True
    diverged: bool = False
    stopped: bool = False
    message: str = ""
    warnings: list = field(default_factory=list)

    @property
    def iterations(self) -> int:
        return len(self.t) - 1


def _yaw(q):
    """Heading of a quaternion w, x, y, z."""
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wheel_speeds(case: dict, model: Model, forward, turn) -> dict:
    """Motor commands of a two-wheeled base for a forward speed (m/s) and a turning speed (rad/s)."""
    d = case.get("drive") or {}
    if not d.get("left") or not d.get("right"):
        raise CaseError("body_velocity_command 를 쓰려면 drive.left · drive.right 에 바퀴 모터 이름을 적어 주세요")
    r, b = d.get("radius"), d.get("track")
    if not r or not b:
        raise CaseError("drive.radius · drive.track: 제어기가 쓰는 바퀴 반지름과 간격(m)을 적어 주세요")
    return {d["left"]: (forward - turn * b / 2) / r, d["right"]: (forward + turn * b / 2) / r}


def commands(case: dict, model: Model, t: np.ndarray, inputs: list) -> np.ndarray:
    """Motor set-points at every time step. inputs: [(quantity, target, axis, times, values)].

    A command stays until the next one (a robot works that way), arrives command.delay later, and goes
    through the motor's own first-order lag.
    """
    delay = model.value("command.delay")
    out = np.zeros((len(t), model.m.nu))
    body = {"x": np.zeros(len(t)), "yaw": np.zeros(len(t))}
    driven = False
    for quantity, target, axis, times, values in inputs:
        ok = np.isfinite(values)
        times, values = np.asarray(times)[ok], np.asarray(values)[ok]
        i = np.searchsorted(times, t - delay + 1e-9, side="right") - 1
        u = np.where(i >= 0, values[np.maximum(i, 0)] if len(values) else 0.0, 0.0)
        if quantity == "body_velocity_command":
            if axis not in body:
                raise CaseError(f"body_velocity_command 의 axis 는 x 또는 yaw 입니다 ({axis})")
            body[axis], driven = u, True
            continue
        name = target if quantity == "actuator_command" else model.motor_of(target)
        if name not in model.motors:
            raise CaseError(f"명령을 받을 모터가 없습니다: {target}")
        need = {"joint_position_command": "position", "joint_velocity_command": "velocity", "joint_torque_command": "motor"}.get(quantity)
        if need and model.kind[name] != need:
            raise CaseError(f"{target}: 명령은 {quantity} 인데 모터 종류는 {model.kind[name]} 입니다")
        if need == "position" and len(times) and times[0] > t[0]:
            u = np.where(t - delay < times[0], np.nan, u)        # hold where it stands until the first command
        out[:, model.motors[name]] = u
    if driven:
        for name, u in wheel_speeds(case, model, body["x"], body["yaw"]).items():
            out[:, model.motors[name]] = u
    return out


def followed(model: Model, inputs: list, t: np.ndarray) -> dict:
    """Joints that move as they were measured (quantity joint_position among the inputs): joint -> (angle, speed)
    at every time step, a smooth curve through the samples that does not overshoot them."""
    out = {}
    for quantity, target, _, times, values in inputs:
        if quantity != "joint_position":
            continue
        if target not in model.joints or model.m.jnt_type[model.joints[target]] not in (2, 3):
            raise CaseError(f"잰 각도를 넣을 관절이 모형에 없습니다: {target}")
        ok = np.isfinite(values)
        times, first = np.unique(np.asarray(times)[ok], return_index=True)
        values = np.asarray(values)[ok][first]
        if not len(times):
            raise ArithmeticError(f"{target}: 모형에 넣을 각도 기록이 비어 있습니다")
        if len(times) == 1:
            out[target] = np.full(len(t), values[0]), np.zeros(len(t))
            continue
        f = PchipInterpolator(times, values)
        out[target] = f(np.clip(t, times[0], times[-1])), np.where((t >= times[0]) & (t <= times[-1]), f(t, 1), 0.0)
    return out


def _lag(model: Model, u: np.ndarray) -> np.ndarray:
    dt = model.m.opt.timestep
    for name, a in model.motors.items():
        tau = model.value(f"actuator.{name}.lag")
        if tau > 0:
            k = 1 - np.exp(-dt / tau)
            u[:, a] = lfilter([k], [1, k - 1], u[:, a], zi=[(1 - k) * u[0, a]])[0]
    return u


class Drag:
    """Air or water resistance of a body from a speed-force table (for example CFD results at several speeds).

    The force acts at the centre of mass against the velocity component along `axis` (fixed in the body).
    Between and beyond the points of the table force / speed^2 is interpolated, held constant outside.
    """

    def __init__(self, spec: dict, model: Model):
        self.body = model.bodies.get(spec.get("body", ""))
        if self.body is None:
            raise CaseError(f"drag.body: 모형에 없는 몸체입니다: {spec.get('body')}")
        axis = np.asarray(spec.get("axis", [1, 0, 0]), float)
        if axis.shape != (3,) or not np.linalg.norm(axis) > 0:
            raise CaseError("drag.axis 는 0이 아닌 벡터 3개 값이어야 합니다")
        self.axis = axis / np.linalg.norm(axis)
        if spec.get("file"):
            table = _read_csv(Path(spec["file"]))
            if "speed" not in table or "force" not in table:
                raise CaseError(f"drag.file: 'speed' 와 'force' 열이 있어야 합니다: {spec['file']}")
            spec = {**spec, "speed": table["speed"], "force": table["force"]}
        s, f = np.asarray(spec.get("speed", []), float), np.asarray(spec.get("force", []), float)
        if len(s) == 0 or s.shape != f.shape or not np.all(s > 0) or np.any(np.diff(s) <= 0) or not np.all(np.isfinite(f)):
            raise CaseError("drag.speed · drag.force: 0보다 큰 속도(커지는 순서)와 그때의 힘을 같은 개수로 적어 주세요")
        self.s, self.k = s, f / s ** 2
        self.wind = np.asarray(spec.get("wind", [0, 0, 0]), float)

    def apply(self, m, d):
        R = d.xmat[self.body].reshape(3, 3)
        c = d.cvel[self.body]                       # angular, linear at the subtree centre of the root body
        at = d.xipos[self.body] - d.subtree_com[m.body_rootid[self.body]]
        v = c[3:] + np.cross(c[:3], at) - self.wind
        n = R @ self.axis
        s = float(v @ n)
        d.xfrc_applied[self.body, :3] += -np.interp(abs(s), self.s, self.k) * s * abs(s) * n


def run(model: Model, t: np.ndarray, u: np.ndarray, q0: dict | None = None, v0: dict | None = None,
        settle: float = 0.0, monitor=None, should_stop=None, follow: dict | None = None) -> History:
    """Step the model through the times t (one model time step apart) with motor commands u.

    follow: joint -> (angle, speed) at the times t: these joints move exactly so, whatever acts on them.
    """
    mj, m, follow = model.mujoco, model.m, follow or {}
    # A joint that follows a record is set to it at every step. In between it gets the acceleration of the record and
    # so much inertia of its own that contacts and motors cannot change its speed: they push the rest of the model.
    if follow:
        led = np.array([m.jnt_qposadr[model.joints[n]] for n in follow]), np.array([m.jnt_dofadr[model.joints[n]] for n in follow])
        angle, speed = (np.array([x[k] for x in follow.values()]) for k in (0, 1))
        inertia = HELD * float(m.dof_M0.max())
        push = inertia * np.diff(speed, axis=1, append=speed[:, -1:]) / m.opt.timestep
        m = copy.copy(m)                            # the caller's model stays as it is
        m.dof_armature[led[1]] += inertia
    d = mj.MjData(m)
    root = model.root()
    for name, value in (q0 or {}).items():
        j = model.joints[name]
        d.qpos[m.jnt_qposadr[j]] = value
    for name, value in (v0 or {}).items():
        d.qvel[m.jnt_dofadr[model.joints[name]]] = value
    if follow:
        d.qpos[led[0]] = angle[:, 0]
    for name, a in model.motors.items():            # NaN: no command yet, stay where it is
        hold = np.isnan(u[:, a])
        if hold.any():
            u[hold, a] = d.qpos[m.jnt_qposadr[m.actuator_trnid[a, 0]]] if model.kind[name] == "position" else 0.0
    u = _lag(model, u)
    drags = [Drag(x, model) for x in model.case.get("drag") or []]
    mj.mj_forward(m, d)
    m.opt.enableflags |= int(mj.mjtEnableBit.mjENBL_ENERGY)
    bad = [int(w) for w in (mj.mjtWarning.mjWARN_BADQPOS, mj.mjtWarning.mjWARN_BADQVEL, mj.mjtWarning.mjWARN_BADQACC)]
    if settle > 0:                                  # let a vehicle come to rest on its wheels first
        still = 0.0
        d.ctrl[:] = np.where([model.kind[n] == "position" for n in model.motors], u[0], 0.0)
        for _ in range(int(settle / m.opt.timestep)):
            mj.mj_step(m, d)
            still = still + m.opt.timestep if np.max(np.abs(d.qvel)) < 0.01 else 0.0
            if still >= 0.2:
                break
        d.time = 0.0
    n = len(t)
    h = History(t, np.empty((n, m.nq)), np.empty((n, m.nv)), np.empty((n, m.nu)), np.zeros((n, 4)), np.empty((n, 2)))
    a = m.jnt_qposadr[root] if root is not None else 0
    last, turn = None, 0.0
    whole = m.opt.integrator == mj.mjtIntegrator.mjINT_RK4      # it needs its own sub-steps
    for i in range(n):
        if follow:
            d.qpos[led[0]], d.qvel[led[1]], d.qfrc_applied[led[1]] = angle[:, i], speed[:, i], push[:, i]
        mj.mj_forward(m, d) if whole else mj.mj_step1(m, d)     # positions and velocities of this moment
        d.ctrl[:] = u[i]
        if drags:
            d.xfrc_applied[:] = 0
            for x in drags:
                x.apply(m, d)
        h.q[i], h.v[i] = d.qpos, d.qvel
        if root is not None:
            yaw = _yaw(d.qpos[a + 3: a + 7])
            if last is not None:
                turn += (yaw - last + np.pi) % (2 * np.pi) - np.pi
            else:
                turn = yaw
            last = yaw
            h.pose[i] = (*d.qpos[a: a + 3], turn)
        h.energy[i] = d.energy
        mj.mj_step(m, d) if whole else mj.mj_step2(m, d)
        h.force[i] = d.actuator_force               # what the motors gave during this step
        if any(d.warning[w].number for w in bad):
            for name in ("t", "q", "v", "force", "pose", "energy"):
                setattr(h, name, getattr(h, name)[:max(i, 1)])
            h.converged, h.diverged, h.message = False, True, f"{t[i]:.3g}초에 계산이 발산했습니다 (걸음 크기를 줄이거나 값을 확인하세요)"
            break
        if monitor and (i % 250 == 0 or i == n - 1):
            monitor(i + 1, {"energy": float(d.energy.sum()), "time": float(t[i])})
            if should_stop and should_stop():
                for name in ("t", "q", "v", "force", "pose", "energy"):
                    setattr(h, name, getattr(h, name)[:i + 1])
                h.converged, h.stopped = False, True
                break
    return h


def _start(c, t0: float, span: float = START_SPAN):
    """Value and slope of a recorded column at t0 and their standard deviations, from a parabola through its
    first samples (one sample alone says nothing about the slope). Where a parabola does not fit them within the
    noise, because the movement is quick, the deviations grow as much as the misfit."""
    k = c.t <= t0 + span
    k[: min(5, len(k))] = True
    t, v = c.t[k] - t0, c.v[k]
    order = min(2, len(t) - 1)
    A = np.vander(t, order + 1, increasing=True)
    p, spread = np.linalg.lstsq(A, v, rcond=None)[0], c.sigma * np.sqrt(np.diag(np.linalg.pinv(A.T @ A)))
    if len(t) > order + 1:
        spread = spread * max(1.0, float(np.sqrt(np.sum((A @ p - v) ** 2) / (len(t) - order - 1))) / c.sigma)
    return (float(p[0]), float(spread[0]), float(p[1]), float(spread[1])) if order else (float(p[0]), float(spread[0]), 0.0, 0.0)


def observe(case: dict, segment) -> dict:
    """The columns of a measured segment as this model would give them (docs/MOTION.md, "measurements")."""
    model = Model(case)
    m, dt = model.m, model.m.opt.timestep
    opt = case.get("model") or {}
    root = model.root()
    inputs = [(c.quantity, c.spec.get("target", ""), c.spec.get("axis", ""), c.t, c.v) for c in segment.inputs]
    for c in segment.inputs:
        if c.quantity not in COMMANDS and c.quantity != "joint_position":
            raise CaseError(f"{segment.id}: 모형에 넣을 수 없는 것입니다: {c.quantity} ({', '.join(COMMANDS)}, joint_position)")
    if not np.isfinite(segment.t0):
        raise CaseError(f"{segment.id}: 운동 계산에는 시간이 있는 구간(t0, t1)이 필요합니다")
    # A vehicle needs its history (the wheels are already turning at t0); an arm or a pendulum starts from
    # its measured state, which is more certain than anything calculated from before.
    lead = float(opt.get("preroll", 1.0)) if root is not None else 0.0
    n = int(np.ceil((segment.t1 - segment.t0 + lead) / dt - 1e-9))
    t = segment.t0 - lead + dt * np.arange(n + 1)
    if segment.use == "candidate":                  # not recorded yet: the motors have to move the joints
        inputs = [x for x in inputs if x[0] != "joint_position"]
    follow = followed(model, inputs, t)
    q0, v0 = dict((case.get("initial") or {}).get("joint") or {}), dict((case.get("initial") or {}).get("velocity") or {})
    unsure = []                                     # (where, joint, standard deviation) of the measured start
    for c in segment.outputs:
        j = c.spec.get("target", "")
        if c.quantity in ("joint_position", "joint_velocity") and j not in model.joints:
            raise CaseError(f"{c.key}: 모형에 없는 관절입니다: {j}")
        if not len(c.v) or j in follow or root is not None and c.offset_free:
            continue
        if c.quantity == "joint_position":
            q0[j], sq, slope, sv = _start(c, segment.t0)
            unsure.append((q0, j, sq))
            if j not in v0:
                v0[j] = 0.0 if root is not None else slope
                unsure.append((v0, j, sv))
    for c in segment.outputs:
        if c.quantity == "joint_velocity" and len(c.v) and root is None and c.spec["target"] not in follow:
            j = c.spec["target"]
            v0[j], s, _, _ = _start(c, segment.t0)
            unsure = [x for x in unsure if not (x[0] is v0 and x[1] == j)] + [(v0, j, s)]
    u = commands(case, model, t, [x for x in inputs if x[0] != "joint_position"])
    settle = float(opt.get("settle", 5.0)) if root is not None else 0.0

    def calculate():
        h = run(model, t, u.copy(), q0, v0, settle=settle, follow=follow)
        if h.diverged:
            raise ArithmeticError(h.message)
        return _columns(model, h, t, segment, follow)
    out = calculate()
    unsure = [x for x in unsure if x[2] > 0]
    if root is not None or not unsure or opt.get("start", "fit") != "fit":
        return out
    # A slope read from a few noisy samples is far less certain than one sample is, and an undamped joint never
    # forgets it. So the start is adjusted within its own uncertainty to fit the whole segment: Gauss-Newton with
    # slopes that are kept as long as they lead downhill, on a soft-L1 cost so that spikes do not steer it.
    seen = [c for c in segment.outputs if len(c.v) and c.key in out]

    def errors(o):
        r = [(np.interp(c.t, *o[c.key]) - c.v) / c.sigma for c in seen]
        return np.concatenate([x - centre(x, 3.0) if c.offset_free else x for c, x in zip(seen, r)])

    def start(x):                                   # x: standard deviations away from what was read
        for (where, j, s), v, d in zip(unsure, read, x):
            where[j] = v + d * s

    def cost(r, x):
        return float(18 * np.sum(np.sqrt(1 + (r / 3) ** 2) - 1) + x @ x)
    read, x = [where[j] for where, j, _ in unsure], np.zeros(len(unsure))
    r, J, part = errors(out), None, 1.0
    for _ in range(START_STEPS):
        fresh = J is None
        if fresh:
            J = np.empty((len(r), len(x)))
            for i in range(len(x)):
                start(x + 0.1 * np.eye(len(x))[i])
                J[:, i] = (errors(calculate()) - r) / 0.1
        w = (1 + (r / 3) ** 2) ** -0.25
        step = np.linalg.lstsq(np.vstack([J * w[:, None], np.eye(len(x))]), -np.append(r * w, x), rcond=None)[0]
        start(x + part * step)
        new = calculate()
        r_new = errors(new)
        before, after = cost(r, x), cost(r_new, x + part * step)
        if after < before:
            x, r, out, part = x + part * step, r_new, new, min(1.0, 2 * part)
            if before - after < 1e-3 * before or np.max(np.abs(step)) < 1e-2:
                break
            if after > 0.5 * before:
                J = None
        elif fresh or part < 1:
            if np.max(np.abs(part * step)) < 1e-2:
                break
            part /= 4
        else:
            J = None
    return out


def _columns(model: Model, h: History, t, segment, follow=()) -> dict:
    """What the sensors of a segment would have recorded of a history: column -> (times, values). Joints that
    follow the record have nothing to compare."""
    m, root = model.m, model.root()
    first = int(np.searchsorted(t, segment.t0 - 1e-9))
    pose = h.pose - h.pose[first]
    turn = 0.0
    if root is not None:                            # the frame of the measurement: same mean heading in the segment
        for c in segment.outputs:
            if c.quantity == "body_yaw" and len(c.v):
                turn = centre(c.v - np.interp(c.t, t, pose[:, 3]), 3 * c.sigma)
        angle = turn - h.pose[first, 3]             # a pose in the calculation's frame -> in the measured one
    out = {}
    for c in segment.outputs:
        q, target, axis = c.quantity, c.spec.get("target", ""), c.spec.get("axis", "")
        if q in JOINT and target in model.joints and target not in follow:
            j = model.joints[target]
            if q == "joint_position":
                y = h.q[:, m.jnt_qposadr[j]]
            elif q == "joint_velocity":
                y = h.v[:, m.jnt_dofadr[j]]
            else:
                name = model.motor_of(target)
                if name is None:
                    continue
                y = h.force[:, model.motors[name]] * (model.value(f"current.{target}.per_torque") if q == "motor_current" else 1.0)
        elif q in BODY and root is not None:
            if q == "body_yaw":
                y = pose[:, 3] + turn
            elif q == "body_position":
                cs, sn = np.cos(angle), np.sin(angle)
                y = {"x": cs * pose[:, 0] - sn * pose[:, 1], "y": sn * pose[:, 0] + cs * pose[:, 1], "z": h.pose[:, 2]}.get(axis)
                if y is not None and axis != "z" and len(c.v):
                    y = y + centre(c.v - np.interp(c.t, t, y), 3 * c.sigma)
            else:
                k = m.jnt_dofadr[root]
                yaw = h.pose[:, 3]
                vx, vy = h.v[:, k], h.v[:, k + 1]
                y = ({"x": np.cos(yaw) * vx + np.sin(yaw) * vy, "y": -np.sin(yaw) * vx + np.cos(yaw) * vy, "z": h.v[:, k + 2], "yaw": h.v[:, k + 5]}
                     if q == "body_velocity" else {"x": h.v[:, k + 3], "y": h.v[:, k + 4], "z": h.v[:, k + 5]}).get(axis)
            if y is None:
                raise CaseError(f"{c.key}: axis 를 확인하세요 ({axis!r})")
        else:
            continue                                # PhysForge reports it as a column the model cannot calculate
        out[c.key] = (t[first:], y[first:])
    return out
