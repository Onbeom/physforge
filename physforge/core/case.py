"""Case files: one JSON document describing a complete simulation set-up.

Every case carries ``format`` / ``format_version`` and a ``physics`` key that
selects the physics module (``cfd``, ``mechanical`` or ``motion``). All quantities are SI.
"""
from __future__ import annotations

import copy
import json
import re
from pathlib import Path

CASE_FORMAT = "physforge.case"
CASE_FORMAT_VERSION = "1.0"


class CaseError(ValueError):
    pass


def deep_merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (override or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


_TOKEN = re.compile(r"([^.\[\]]+)|\[(\d+)\]")


def _tokens(path: str):
    toks = []
    for name, idx in _TOKEN.findall(path):
        toks.append(int(idx) if idx != "" else name)
    if not toks:
        raise CaseError(f"empty path '{path}'")
    return toks


def get_path(case: dict, path: str, default=None):
    cur = case
    try:
        for t in _tokens(path):
            cur = cur[t]
    except (KeyError, IndexError, TypeError):
        return default
    return cur


def set_path(case: dict, path: str, value) -> None:
    """Set e.g. ``boundaries.ymax.velocity[0]`` or ``material.viscosity``."""
    toks = _tokens(path)
    cur = case
    for i, t in enumerate(toks[:-1]):
        nxt = toks[i + 1]
        if isinstance(t, int):
            while len(cur) <= t:
                cur.append({} if not isinstance(nxt, int) else [])
            cur = cur[t]
        else:
            if t not in cur or cur[t] is None:
                cur[t] = [] if isinstance(nxt, int) else {}
            cur = cur[t]
    last = toks[-1]
    if isinstance(last, int):
        while len(cur) <= last:
            cur.append(0.0)
    cur[last] = value


def stamp(case: dict) -> dict:
    case = dict(case)
    case["format"] = CASE_FORMAT
    case["format_version"] = CASE_FORMAT_VERSION
    case.setdefault("physics", "cfd")
    return case


def load_case(path, defaults: dict | None = None) -> dict:
    p = Path(path)
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError as e:
        raise CaseError(f"{p.name}: JSON 형식 오류 (줄 {e.lineno}): {e.msg}") from e
    if not isinstance(data, dict):
        raise CaseError(f"{p.name}: 최상위는 JSON 객체여야 합니다")
    fmt = data.get("format", CASE_FORMAT)
    if fmt != CASE_FORMAT:
        raise CaseError(f"{p.name}: 조건 파일이 아닙니다 (format={fmt})")
    ver = str(data.get("format_version", CASE_FORMAT_VERSION))
    if ver.split(".")[0] != CASE_FORMAT_VERSION.split(".")[0]:
        raise CaseError(f"{p.name}: 지원하지 않는 형식 버전 {ver}")
    if defaults:
        data = deep_merge(defaults, data)
    _absolute_shape_paths(data, p.parent)
    return stamp(data)


def _absolute_shape_paths(case: dict, base: Path):
    """CAD/mesh files referenced by a case are found relative to the case file."""
    for sh in (case.get("geometry", {}) or {}).get("obstacles", []) or []:
        if isinstance(sh, dict) and sh.get("type") == "file" and sh.get("path"):
            _absolute(sh, "path", base)
    for section, key in (("model", "file"), ("geometry", "path")):
        _absolute(case.get(section), key, base)
    for key in ("drag", "loads"):
        items = case.get(key) or []
        for item in items.values() if isinstance(items, dict) else items if isinstance(items, list) else []:
            _absolute(item, "file", base)


def _absolute(entry, key: str, base: Path):
    if isinstance(entry, dict) and isinstance(entry.get(key), str) and entry[key] and not Path(entry[key]).is_absolute():
        entry[key] = str((base / entry[key]).resolve())


def save_case(case: dict, path) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(stamp(case), indent=2, ensure_ascii=False), encoding="utf-8", newline="\n")
    return p


def safe_name(name: str) -> str:
    s = re.sub(r"[^0-9A-Za-z가-힣._-]+", "_", str(name)).strip("._")
    return s or "case"


def result_name(name, case: dict) -> str:
    """The name a result is saved under (before safe_name): given name, else the case's own, else "case"."""
    return str(name or case.get("name") or "case")


def free_name(name: str, taken) -> str:
    """name, or name_2, name_3 ... so that its output files differ from those of the taken names.

    Compares the real file names (after safe_name); case is ignored because Windows ignores it.
    """
    used = {safe_name(t).casefold() for t in taken}
    out, k = name, 2
    while safe_name(out).casefold() in used:
        out = f"{name}_{k}"
        k += 1
    return out
