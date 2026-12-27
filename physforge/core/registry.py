"""Physics-module registry.

Every physics discipline (fluids, structural mechanics, multibody motion) plugs in by subclassing :class:`PhysicsModule` and registering
itself. The workflow, CLI, batch runner and GUI only talk to this interface,
so adding a discipline does not touch them.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from .case import CaseError

STAGE_KEYS = ("geometry", "mesh", "setup", "solve", "results")


@dataclass
class Issue:
    stage: str            # one of STAGE_KEYS
    level: str            # "error" | "warning" | "info"
    message: str          # Korean, shown to the user
    field: str = ""       # case path, e.g. "mesh.cells"


class PhysicsModule:
    key = "base"
    title = "base"
    title_en = "base"
    available = False
    summary = ""
    planned = ""
    starts_from_measurements = False      # observe() reads the measured state at the start of a segment
    # stage -> the sections of the case that belong to it (a result is outdated when one of them changes)
    sections = {"geometry": ["geometry"], "mesh": ["mesh"], "setup": ["material", "model", "boundaries", "initial"],
                "solve": ["solver"], "results": ["output"]}
    stage_labels: dict = {}               # names of the stages where they differ from the usual ones

    # --- case -----------------------------------------------------------
    def default_case(self) -> dict:
        raise NotImplementedError

    def templates(self) -> dict:
        """name -> (label, case dict)"""
        return {}

    def validate(self, case: dict) -> list[Issue]:
        return []

    # --- pipeline --------------------------------------------------------
    def build_mesh(self, case: dict):
        raise NotImplementedError

    def solve(self, case: dict, mesh=None, monitor: Callable | None = None,
              should_stop: Callable | None = None):
        raise NotImplementedError

    def export(self, case: dict, result, out_dir, formats=("json", "csv")) -> list:
        raise NotImplementedError

    def summarize(self, case: dict, result) -> dict:
        return {}

    def residual_names(self, case: dict) -> list[str]:
        return []

    def progress(self, case: dict, done: int) -> float:
        """0 ... 1 from the first argument of the monitor."""
        return done / max(1, int((case.get("solver") or {}).get("max_iterations", 1)))

    # --- identification (core/identify.py) -------------------------------
    def parameters(self, case: dict) -> dict:
        """Values worth identifying: case path -> (value now, unit). Any other number in the case works too."""
        return {}

    def observe(self, case: dict, segment) -> dict:
        """What the measurements of this segment would be: column key -> (times or None, values)."""
        raise CaseError(f"'{self.title}' 모듈은 아직 역계산을 할 수 없습니다")

    def identify_method(self, case: dict) -> dict:
        """Defaults of the identification method that suit this module."""
        return {}

    def experiments(self, case: dict, segments: list) -> list:
        """Candidate experiments (segments without results) to choose the next measurement from."""
        return []


_REGISTRY: dict[str, PhysicsModule] = {}


def register(module: PhysicsModule) -> PhysicsModule:
    _REGISTRY[module.key] = module
    return module


def get_module(key: str) -> PhysicsModule:
    _ensure_loaded()
    if key not in _REGISTRY:
        raise KeyError(f"알 수 없는 물리 모듈 '{key}'")
    mod = _REGISTRY[key]
    if not mod.available:
        raise KeyError(f"'{mod.title}' 모듈을 쓸 수 없습니다" + (f": {mod.planned}" if mod.planned else ""))
    return mod


def all_modules() -> list[PhysicsModule]:
    _ensure_loaded()
    return list(_REGISTRY.values())


def _ensure_loaded():
    # import side effects register the built-in modules (somebody may have imported only one of them before)
    from ..physics.cfd import module as _cfd  # noqa: F401
    from ..physics.mechanical import module as _mech  # noqa: F401
    from ..physics.motion import module as _motion  # noqa: F401
