"""The mechanical model: URDF or MJCF plus the values of the case, as a compiled MuJoCo model.

Values are named as in the case file: joint.<joint>.damping, body.<body>.mass, geom.<body>.friction (the
first shape of that body; "world" is the floor), actuator.<motor>.kp ... All SI. The meaning of friction,
damping and gains is MuJoCo's (3.3), the engine that robot simulators using these values run.
"""
from __future__ import annotations

import copy
import functools
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from ...core.case import CaseError

UNIT = {"damping": "N*m*s/rad", "frictionloss": "N*m", "armature": "kg*m^2", "stiffness": "N*m/rad"}
SLIDE_UNIT = {"damping": "N*s/m", "frictionloss": "N", "armature": "kg", "stiffness": "N/m"}


def _mujoco():
    try:
        import mujoco
    except ImportError as e:
        raise CaseError("운동 계산에는 MuJoCo 가 필요합니다: pip install mujoco==3.3.0") from e
    return mujoco


def available() -> bool:
    try:
        import mujoco  # noqa: F401
        return True
    except ImportError:
        return False


def _resolve_meshes(root: ET.Element, folder: Path) -> None:
    """package://name/... and relative mesh paths of a URDF become absolute paths."""
    for mesh in root.iter("mesh"):
        name = mesh.get("filename", "")
        if name.startswith("package://"):
            package, _, rest = name[len("package://"):].partition("/")
            for base in (folder, *folder.parents):
                if base.name == package and (base / rest).is_file():
                    mesh.set("filename", str(base / rest))
                    break
                if (base / package / rest).is_file():
                    mesh.set("filename", str(base / package / rest))
                    break
            else:
                raise CaseError(f"URDF 의 메시 파일을 찾지 못했습니다: {name} (URDF 위쪽 폴더에 '{package}' 폴더가 있어야 합니다)")
        elif name:
            mesh.set("filename", str((folder / name.removeprefix("file://")).resolve()))


def _spec(model: dict):
    """An uncompiled MuJoCo model from the case's "model" section."""
    mujoco = _mujoco()
    try:
        if model.get("mjcf"):
            return mujoco.MjSpec.from_string(model["mjcf"])
        if not model.get("file"):
            raise CaseError("model.file 에 URDF 또는 MJCF 파일을 적어 주세요")
        path = Path(model["file"])
        if not path.is_file():
            raise CaseError(f"모형 파일이 없습니다: {path}")
        root = ET.fromstring(path.read_bytes())
        if root.tag != "robot":
            return mujoco.MjSpec.from_file(str(path))
        for visual in [(link, v) for link in root.iter("link") for v in link.findall("visual")]:
            visual[0].remove(visual[1])                    # drawings only; often in formats MuJoCo cannot read
        _resolve_meshes(root, path.resolve().parent)
        for old in root.findall("mujoco"):
            root.remove(old)
        extra = ET.SubElement(root, "mujoco")              # keep every link: its mass and position are values
        ET.SubElement(extra, "compiler", fusestatic="false", strippath="false", discardvisual="true", balanceinertia="true")
        return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    except ET.ParseError as e:
        raise CaseError(f"모형 파일의 XML 형식 오류: {e}") from e
    except ValueError as e:
        raise CaseError(f"모형을 읽지 못했습니다: {e}") from e


@functools.lru_cache(maxsize=8)
def _compiled(structure: str):
    mujoco = _mujoco()
    d = json.loads(structure)
    model = d["model"]
    spec = _spec(model)
    if model.get("free"):
        roots = spec.worldbody.bodies if hasattr(spec.worldbody, "bodies") else []
        if not roots:
            raise CaseError("model.free: 바닥에서 떼어 놓을 몸체가 없습니다")
        body = roots[0]
        if not any(j.type == mujoco.mjtJoint.mjJNT_FREE for j in body.joints):
            body.add_freejoint()
        body.pos = np.array(body.pos) + [0, 0, float(model.get("height", 0.0))]
    if model.get("floor"):
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 1])
    for name, a in d["actuator"].items():
        kind = a.get("type", "position")
        act = next((x for x in spec.actuators if x.name == name), None)
        if act is not None:
            continue                                        # it is in the model file: only its values are set
        if kind not in ("position", "velocity", "motor"):
            raise CaseError(f"actuator.{name}.type: position, velocity, motor 중 하나여야 합니다 ({kind})")
        act = spec.add_actuator(name=name, target=a.get("joint", name), trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.gaintype, act.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE if kind != "motor" else mujoco.mjtBias.mjBIAS_NONE
        act.gainprm[0] = 1.0
        if kind == "position":
            act.biasprm[1] = -1.0
        elif kind == "velocity":
            act.biasprm[2] = -1.0
    try:
        return spec.compile()
    except ValueError as e:
        raise CaseError(f"모형을 만들지 못했습니다: {e}") from e


class Model:
    """A compiled model with the values of one case; `values` lists everything that can be changed."""

    def __init__(self, case: dict):
        self.mujoco = _mujoco()
        self.case = case
        motors = case.get("actuator") or {}
        structure = {"model": {k: v for k, v in (case.get("model") or {}).items() if k in ("file", "mjcf", "free", "floor", "height")},
                     "actuator": {k: {q: a[q] for q in ("type", "joint") if q in a} for k, a in motors.items()}}
        if structure["model"].get("file"):
            p = Path(structure["model"]["file"])
            structure["stamp"] = p.stat().st_mtime_ns if p.is_file() else 0
        self.base = _compiled(json.dumps(structure, sort_keys=True))
        m = self.m = copy.copy(self.base)
        self.joints = {self._name("JOINT", i): i for i in range(m.njnt)}
        self.bodies = {self._name("BODY", i): i for i in range(m.nbody)}
        self.motors = {self._name("ACTUATOR", i): i for i in range(m.nu)}
        opt = case.get("model") or {}
        m.opt.gravity[:] = opt.get("gravity", m.opt.gravity)
        m.opt.timestep = float(opt.get("timestep", 0.002))
        names = {"euler": 0, "rk4": 1, "implicit": 2, "implicitfast": 3}
        if opt.get("integrator"):
            m.opt.integrator = names[opt["integrator"]]
        self.values: dict = {}
        self._apply(case)
        self.mujoco.mj_setConst(m, self.mujoco.MjData(m))

    def _name(self, kind, i) -> str:
        return self.mujoco.mj_id2name(self.m, getattr(self.mujoco.mjtObj, f"mjOBJ_{kind}"), i) or f"{kind.lower()}{i}"

    def _value(self, section, name, key, now, unit, put):
        """Register a value; put(v) writes it into the model when the case gives another one."""
        given = ((self.case.get(section) or {}).get(name) or {}).get(key)
        self.values[f"{section}.{name}.{key}"] = (float(now if given is None else given), unit)
        if given is None:
            return
        if isinstance(given, bool) or not isinstance(given, (int, float)) or not np.isfinite(given):
            raise CaseError(f"{section}.{name}.{key}: 유한한 숫자여야 합니다 ({given!r})")
        if given < 0 and key not in ("com_x", "com_y", "com_z", "pos_x", "pos_y", "pos_z"):
            raise CaseError(f"{section}.{name}.{key}: 0 이상이어야 합니다 ({given!r})")
        put(float(given))

    def _apply(self, case):
        m, mj = self.m, self.mujoco
        known = {"joint": self.joints, "body": self.bodies, "geom": self.bodies, "actuator": self.motors, "current": self.joints}
        for section, names in known.items():
            for name in case.get(section) or {}:
                if name not in names:
                    raise CaseError(f"{section}.{name}: 모형에 없는 이름입니다 (있는 이름: {', '.join(list(names)[:12])})")

        def setter(array, *index):
            def put(v):
                array[index] = v
            return put
        for name, j in self.joints.items():
            if m.jnt_type[j] not in (mj.mjtJoint.mjJNT_HINGE, mj.mjtJoint.mjJNT_SLIDE):
                continue
            d, units = m.jnt_dofadr[j], UNIT if m.jnt_type[j] == mj.mjtJoint.mjJNT_HINGE else SLIDE_UNIT
            for key, array in (("damping", m.dof_damping), ("frictionloss", m.dof_frictionloss), ("armature", m.dof_armature)):
                self._value("joint", name, key, array[d], units[key], setter(array, d))
            self._value("joint", name, "stiffness", m.jnt_stiffness[j], units["stiffness"], setter(m.jnt_stiffness, j))
        for name, b in self.bodies.items():
            if b:
                def mass(v, b=b):
                    if not v > 0:
                        raise CaseError(f"body.{name}.mass: 0보다 커야 합니다")
                    if not m.body_mass[b] > 0:
                        raise CaseError(f"body.{name}.mass: 모형에 질량과 관성이 없는 몸체입니다")
                    m.body_inertia[b] *= v / m.body_mass[b]
                    m.body_mass[b] = v
                self._value("body", name, "mass", m.body_mass[b], "kg", mass)
                for i, axis in enumerate("xyz"):
                    self._value("body", name, f"com_{axis}", m.body_ipos[b, i], "m", setter(m.body_ipos, b, i))
                    self._value("body", name, f"pos_{axis}", m.body_pos[b, i], "m", setter(m.body_pos, b, i))
            if m.body_geomnum[b]:
                g = m.body_geomadr[b]
                self._value("geom", name, "friction", m.geom_friction[g, 0], "", setter(m.geom_friction, g, 0))
                self._value("geom", name, "torsional", m.geom_friction[g, 1], "m", setter(m.geom_friction, g, 1))
                self._value("geom", name, "rolling", m.geom_friction[g, 2], "m", setter(m.geom_friction, g, 2))
                self._value("geom", name, "contact_time", m.geom_solref[g, 0], "s", setter(m.geom_solref, g, 0))
                if m.geom_type[g] in (mj.mjtGeom.mjGEOM_SPHERE, mj.mjtGeom.mjGEOM_CYLINDER, mj.mjtGeom.mjGEOM_CAPSULE):
                    def radius(v, g=g):
                        kind, half = m.geom_type[g], m.geom_size[g, 1]
                        m.geom_size[g, 0] = v
                        m.geom_rbound[g] = v if kind == mj.mjtGeom.mjGEOM_SPHERE else np.hypot(v, half) if kind == mj.mjtGeom.mjGEOM_CYLINDER else v + half
                        box = {mj.mjtGeom.mjGEOM_SPHERE: (v, v, v), mj.mjtGeom.mjGEOM_CYLINDER: (v, v, half)}.get(kind, (v, v, v + half))
                        m.geom_aabb[g, 3:] = box
                    self._value("geom", name, "radius", m.geom_size[g, 0], "m", radius)
        self.kind = {}
        for name, a in self.motors.items():
            affine = m.actuator_biastype[a] == mj.mjtBias.mjBIAS_AFFINE
            kind = self.kind[name] = "position" if affine and m.actuator_biasprm[a, 1] else "velocity" if affine and m.actuator_biasprm[a, 2] else "motor"
            new = name in (case.get("actuator") or {}) and "type" in case["actuator"][name]
            slide = m.actuator_trntype[a] == mj.mjtTrn.mjTRN_JOINT and m.jnt_type[m.actuator_trnid[a, 0]] == mj.mjtJoint.mjJNT_SLIDE
            effort = "N" if slide else "N*m"
            if kind == "position":
                def kp(v, a=a):
                    m.actuator_gainprm[a, 0], m.actuator_biasprm[a, 1] = v, -v
                self._value("actuator", name, "kp", m.actuator_gainprm[a, 0], effort + ("/m" if slide else "/rad"), kp)
                self._value("actuator", name, "kv", -m.actuator_biasprm[a, 2], effort + ("*s/m" if slide else "*s/rad"),
                            lambda v, a=a: setter(m.actuator_biasprm, a, 2)(-v))
            elif kind == "velocity":
                def kv(v, a=a):
                    m.actuator_gainprm[a, 0], m.actuator_biasprm[a, 2] = v, -v
                self._value("actuator", name, "kv", m.actuator_gainprm[a, 0], effort + ("*s/m" if slide else "*s/rad"), kv)
            limited = bool(m.actuator_forcelimited[a])

            def force(v, a=a):
                m.actuator_forcelimited[a] = 1
                m.actuator_forcerange[a] = (-v, v)
            if limited or ((case.get("actuator") or {}).get(name) or {}).get("force") is not None:
                self._value("actuator", name, "force", m.actuator_forcerange[a, 1], effort, force)
            self._value("actuator", name, "lag", 0.0, "s", lambda v: None)
            if new and kind != "motor" and (case["actuator"][name].get("kp" if kind == "position" else "kv") is None):
                raise CaseError(f"actuator.{name}: {'kp' if kind == 'position' else 'kv'} 를 적어 주세요")
            if m.actuator_trntype[a] == mj.mjtTrn.mjTRN_JOINT:
                self._value("current", self._name("JOINT", m.actuator_trnid[a, 0]), "per_torque", 1.0, f"A/({effort})", lambda v: None)
        delay = (case.get("command") or {}).get("delay", 0.0)
        self.values["command.delay"] = (float(delay), "s")

    # --- lookups ---------------------------------------------------------------------------------------
    def value(self, path) -> float:
        return self.values[path][0]

    def motor_of(self, joint: str):
        m = self.m
        for name, a in self.motors.items():
            if m.actuator_trntype[a] == self.mujoco.mjtTrn.mjTRN_JOINT and m.actuator_trnid[a, 0] == self.joints.get(joint):
                return name
        return None

    def root(self):
        """The free body (a vehicle), or None for something fixed to the world."""
        for j in range(self.m.njnt):
            if self.m.jnt_type[j] == self.mujoco.mjtJoint.mjJNT_FREE:
                return j
        return None
