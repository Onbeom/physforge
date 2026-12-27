"""Project model: several analysis systems, each a chain of stages, with links.

A *system* is one analysis (e.g. a CFD case) made of the stages
geometry -> mesh -> setup -> solve -> results. A stage of one system can be
*linked* to the same stage of another system, which then uses that data
(e.g. two flow analyses sharing one geometry and mesh). Linking a stage also
links every stage before it, because later stages depend on earlier ones.

Stage status is derived, never stored: hashes of the effective inputs are
compared with the inputs that produced the stored mesh/result.
"""
from __future__ import annotations

import copy
import hashlib
import json
import string

from .case import deep_merge
from .registry import STAGE_KEYS, Issue, get_module

PROJECT_FORMAT = "physforge.project"
PROJECT_FORMAT_VERSION = "1.0"

STAGE_LABELS = {"geometry": "형상", "mesh": "격자", "setup": "조건 설정", "solve": "계산", "results": "결과"}
LINKABLE = ("geometry", "mesh", "setup", "solve")

NEEDS_INPUT = "needs_input"
READY = "ready"
DONE = "done"
OUTDATED = "outdated"
RUNNING = "running"
FAILED = "failed"
WARNING = "warning"

STATUS_LABELS = {
    NEEDS_INPUT: "입력 필요",
    READY: "실행 대기",
    DONE: "완료",
    OUTDATED: "다시 계산 필요",
    RUNNING: "계산 중",
    FAILED: "실패",
    WARNING: "확인 권장",
}


def stage_label(physics: str, stage: str) -> str:
    return get_module(physics).stage_labels.get(stage, STAGE_LABELS.get(stage, stage))


def stage_of(physics: str, section: str) -> str | None:
    """The stage a section of the case belongs to."""
    return next((st for st, secs in get_module(physics).sections.items() if section in secs), None)


def _hash(obj) -> str:
    return hashlib.sha1(json.dumps(obj, sort_keys=True, default=str).encode("utf-8")).hexdigest()[:16]


class System:
    def __init__(self, sid: str, physics: str, case: dict, title: str = ""):
        self.id = sid
        self.physics = physics
        self.case = case
        self.title = title or case.get("name", sid)
        self.links: dict[str, str] = {}     # stage -> source system id
        self.mesh = None
        self.mesh_hash = None
        self.result = None
        self.result_hash = None
        self.running = False
        self.progress = 0.0
        self.error = ""
        self.export_dir = ""
        self.pos = (0, 0)
        self.result_file = ""   # saved result (relative to the project file) for re-opening

    def to_json(self) -> dict:
        d = {"id": self.id, "physics": self.physics, "title": self.title, "case": self.case,
             "links": self.links, "position": list(self.pos), "export_dir": self.export_dir}
        if self.result_file:
            d["result_file"] = self.result_file
            d["result_hash"] = self.result_hash
        return d


class Project:
    def __init__(self, name: str = "새 프로젝트"):
        self.name = name
        self.systems: list[System] = []
        self.path = None

    # ------------------------------------------------------------------
    def _next_id(self) -> str:
        used = {s.id for s in self.systems}
        for c in string.ascii_uppercase:
            if c not in used:
                return c
        i = 1
        while f"S{i}" in used:
            i += 1
        return f"S{i}"

    def get(self, sid: str) -> System:
        for s in self.systems:
            if s.id == sid:
                return s
        raise KeyError(sid)

    def add_system(self, physics: str = "cfd", case: dict | None = None, title: str = "") -> System:
        mod = get_module(physics)
        case = copy.deepcopy(case) if case is not None else mod.default_case()
        case.setdefault("physics", physics)
        s = System(self._next_id(), physics, case, title)
        s.pos = (0, len(self.systems))
        self.systems.append(s)
        return s

    def duplicate(self, sid: str) -> System:
        src = self.get(sid)
        s = self.add_system(src.physics, self.effective_case(src), src.title + " (복사)")
        return s

    def remove_system(self, sid: str):
        target = self.get(sid)
        # systems that depend on this one get their own copy of the data
        for s in self.systems:
            for stage, srcid in list(s.links.items()):
                if srcid == sid:
                    self._materialize(s, stage)
                    del s.links[stage]
        self.systems.remove(target)

    # ------------------------------------------------------------------
    def effective_case(self, s: System, _seen=None) -> dict:
        _seen = set() if _seen is None else _seen
        if s.id in _seen:
            raise ValueError("연결이 순환합니다")
        _seen.add(s.id)
        case = copy.deepcopy(s.case)
        for stage, srcid in s.links.items():
            src_case = self.effective_case(self.get(srcid), set(_seen))
            for sec in get_module(s.physics).sections[stage]:
                if sec in src_case:
                    case[sec] = copy.deepcopy(src_case[sec])
        return case

    def _materialize(self, s: System, stage: str):
        eff = self.effective_case(s)
        for sec in get_module(s.physics).sections[stage]:
            if sec in eff:
                s.case[sec] = copy.deepcopy(eff[sec])

    def can_link(self, target_id: str, stage: str, source_id: str) -> tuple[bool, str]:
        if stage not in LINKABLE:
            return False, f"'{STAGE_LABELS.get(stage, stage)}' 단계는 연결할 수 없습니다."
        if target_id == source_id:
            return False, "같은 시스템끼리는 연결할 수 없습니다."
        t, src = self.get(target_id), self.get(source_id)
        if t.physics != src.physics:
            return False, "다른 종류의 해석 사이에서는 연결할 수 없습니다. (유체의 힘은 구조의 하중 '유체 결과'로 가져옵니다)"
        # cycle check: source must not depend on target
        frontier, seen = [source_id], set()
        while frontier:
            cur = frontier.pop()
            if cur == target_id:
                return False, "서로 연결하면 순환이 생깁니다."
            if cur in seen:
                continue
            seen.add(cur)
            frontier.extend(self.get(cur).links.values())
        return True, ""

    def link(self, target_id: str, stage: str, source_id: str) -> list[str]:
        ok, why = self.can_link(target_id, stage, source_id)
        if not ok:
            raise ValueError(why)
        t = self.get(target_id)
        linked = []
        for st in STAGE_KEYS[: STAGE_KEYS.index(stage) + 1]:
            if st in LINKABLE:
                t.links[st] = source_id
                linked.append(st)
        return linked

    def unlink(self, target_id: str, stage: str):
        """Remove the link of a stage and of all later stages; keep their data as own copies."""
        t = self.get(target_id)
        for st in STAGE_KEYS[STAGE_KEYS.index(stage):]:
            if st in t.links:
                self._materialize(t, st)
                del t.links[st]

    def update_case(self, s: System, patch: dict):
        """Apply a partial case update to the system that owns each section."""
        for sec, val in patch.items():
            owner = s
            for stage, secs in get_module(s.physics).sections.items():
                if sec in secs and stage in s.links:
                    owner = self.get(s.links[stage])
                    while stage in owner.links:
                        owner = self.get(owner.links[stage])
            if isinstance(val, dict) and isinstance(owner.case.get(sec), dict):
                owner.case[sec] = deep_merge(owner.case[sec], val)
            else:
                owner.case[sec] = copy.deepcopy(val)

    def section_owner(self, s: System, stage: str) -> System:
        owner = s
        while stage in owner.links:
            owner = self.get(owner.links[stage])
        return owner

    # ------------------------------------------------------------------
    def stage_hash(self, s: System, stage: str) -> str:
        eff = self.effective_case(s)
        upto = STAGE_KEYS[: STAGE_KEYS.index(stage) + 1]
        secs = [sec for st in upto for sec in get_module(s.physics).sections[st]]
        return _hash({sec: eff.get(sec) for sec in secs})

    def issues(self, s: System) -> list[Issue]:
        return get_module(s.physics).validate(self.effective_case(s))

    def statuses(self, s: System) -> dict:
        iss = self.issues(s)
        err = {st: any(i.level == "error" and i.stage == st for i in iss) for st in STAGE_KEYS}
        warn = {st: any(i.level == "warning" and i.stage == st for i in iss) for st in STAGE_KEYS}
        out = {}
        blocked = False
        for st in ("geometry", "mesh", "setup"):
            if blocked or err[st]:
                out[st] = NEEDS_INPUT
                blocked = True
            elif st == "mesh":
                h = self.stage_hash(s, "mesh")
                if s.mesh is not None and s.mesh_hash == h:
                    out[st] = WARNING if warn[st] else DONE
                elif s.mesh is not None:
                    out[st] = OUTDATED
                else:
                    out[st] = READY
            else:
                out[st] = WARNING if warn[st] else DONE
        if s.running:
            out["solve"] = RUNNING
            out["results"] = OUTDATED if s.result is not None else NEEDS_INPUT
            return out
        if blocked or err["solve"]:
            out["solve"] = NEEDS_INPUT
            out["results"] = NEEDS_INPUT if s.result is None else OUTDATED
            return out
        h = self.stage_hash(s, "solve")
        if s.result is not None and s.result_hash == h:
            r = s.result
            if getattr(r, "diverged", False):
                out["solve"] = FAILED
            elif not getattr(r, "converged", True):
                out["solve"] = WARNING
            else:
                out["solve"] = DONE
            out["results"] = DONE if out["solve"] != FAILED else WARNING
        elif s.result is not None:
            out["solve"] = OUTDATED
            out["results"] = OUTDATED
        else:
            out["solve"] = FAILED if s.error else READY
            out["results"] = NEEDS_INPUT
        return out

    # ------------------------------------------------------------------
    def build_mesh(self, s: System):
        case = self.effective_case(s)
        s.mesh = get_module(s.physics).build_mesh(case)
        s.mesh_hash = self.stage_hash(s, "mesh")
        return s.mesh

    def solve(self, s: System, monitor=None, should_stop=None):
        mod = get_module(s.physics)
        case = self.effective_case(s)
        h = self.stage_hash(s, "solve")
        s.running = True
        s.error = ""
        try:
            if s.mesh is None or s.mesh_hash != self.stage_hash(s, "mesh"):
                self.build_mesh(s)
            res = mod.solve(case, s.mesh, monitor=monitor, should_stop=should_stop)
            s.result = res
            s.result_hash = h
            return res
        except Exception as e:  # reported to the user
            s.error = str(e)
            raise
        finally:
            s.running = False

    # ------------------------------------------------------------------
    def to_json(self) -> dict:
        return {"format": PROJECT_FORMAT, "format_version": PROJECT_FORMAT_VERSION, "name": self.name,
                "systems": [s.to_json() for s in self.systems]}

    @classmethod
    def from_json(cls, data: dict) -> "Project":
        if data.get("format") != PROJECT_FORMAT:
            raise ValueError("프로젝트 파일이 아닙니다")
        p = cls(data.get("name", "프로젝트"))
        for sd in data.get("systems", []):
            s = System(sd["id"], sd.get("physics", "cfd"), sd["case"], sd.get("title", ""))
            s.links = dict(sd.get("links", {}))
            s.pos = tuple(sd.get("position", (0, len(p.systems))))
            s.export_dir = sd.get("export_dir", "")
            s.result_file = sd.get("result_file", "")
            s.result_hash = sd.get("result_hash")
            p.systems.append(s)
        return p
