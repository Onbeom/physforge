"""Measurement files (format "physforge.measurement"): what a real system or a test did.

One JSON file plus CSV files. A *segment* is one experiment: either a time window of the recorded
series, or a steady experiment whose results are single numbers ("values") under given conditions
("set"). docs/IDENTIFY_FORMAT.md describes every key.
"""
from __future__ import annotations

import csv
import hashlib
import json
from dataclasses import dataclass, field
from fnmatch import fnmatchcase
from pathlib import Path

import numpy as np

from .case import CaseError

MEASUREMENT_FORMAT = "physforge.measurement"
USES = ("fit", "holdout", "candidate", "ignore")


@dataclass
class Column:
    """One recorded quantity. v is empty for a column of a candidate (not recorded yet)."""
    key: str
    quantity: str
    spec: dict                          # the column's entry in the file (target, axis, position, unit ...)
    t: np.ndarray | None                # None: single numbers without a time (a steady experiment)
    v: np.ndarray
    sigma: float | None = None
    sigma_estimated: bool = False
    compared: slice = slice(None)       # samples a calculation is compared with: not those a delay may move out of it

    @property
    def times(self) -> np.ndarray:
        return self.t[self.compared]

    @property
    def values(self) -> np.ndarray:
        return self.v[self.compared]

    @property
    def unit(self) -> str:
        return str(self.spec.get("unit", ""))

    @property
    def offset_free(self) -> bool:
        """The zero of the quantity means nothing in a segment (wheel angle, position on the floor)."""
        return self.spec.get("offset") == "free"


@dataclass
class Segment:
    """One experiment, ready to be compared with a calculation (and small enough to send to a worker)."""
    id: str                             # name, or record/name where names repeat
    name: str
    record: str
    use: str
    t0: float
    t1: float
    set: dict = field(default_factory=dict)
    outputs: list = field(default_factory=list)
    description: str = ""
    inputs: list = field(default_factory=list)       # whole record: what was commanded before t0 matters too

    @property
    def size(self) -> int:
        return sum(len(c.values) for c in self.outputs)


def _number(v, what) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v):
        raise CaseError(f"{what}: 유한한 숫자가 아닙니다 ({v!r})")
    return float(v)


def _sigma(spec: dict, what) -> float | None:
    if spec.get("sigma") is None:
        return None
    s = _number(spec["sigma"], f"{what} 의 sigma")
    if s <= 0:
        raise CaseError(f"{what} 의 sigma(잡음 크기)는 0보다 커야 합니다")
    return s


def _read_csv(path: Path) -> dict:
    try:
        with path.open(encoding="utf-8-sig", newline="") as fh:
            names = [n.strip() for n in next(csv.reader(fh), [])]
            data = np.genfromtxt(fh, delimiter=",", ndmin=2, filling_values=np.nan)
    except OSError as e:
        raise CaseError(f"읽지 못했습니다: {path} ({e.strerror})") from e
    except ValueError as e:
        raise CaseError(f"{path.name}: CSV 형식 오류: {e}") from e
    if data.size == 0:
        data = np.empty((0, len(names)))
    if data.shape[1] != len(names):
        raise CaseError(f"{path.name}: 제목은 {len(names)}열인데 값은 {data.shape[1]}열입니다")
    return dict(zip(names, data.T))


def override(overrides: dict | None, key: str) -> dict:
    """What the identification file says about a column: later patterns win."""
    return {k: v for q, spec in (overrides or {}).items() if fnmatchcase(key, q) for k, v in spec.items()}


def _read_record(path: Path, overrides: dict | None = None) -> list[Segment]:
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except OSError as e:
        raise CaseError(f"읽지 못했습니다: {path} ({e.strerror})") from e
    except json.JSONDecodeError as e:
        raise CaseError(f"{path.name}: JSON 형식 오류 (줄 {e.lineno}): {e.msg}") from e
    if not isinstance(doc, dict) or doc.get("format") != MEASUREMENT_FORMAT:
        raise CaseError(f"{path}: 측정 파일이 아닙니다 (format 이 {MEASUREMENT_FORMAT} 이어야 합니다)")
    if str(doc.get("format_version", "1.0")).split(".")[0] != "1":
        raise CaseError(f"{path}: 지원하지 않는 형식 버전 {doc.get('format_version')}")
    record = str(doc.get("name") or path.parent.name)
    inputs, outputs = [], []
    for series in doc.get("series") or []:
        file = path.parent / str(series.get("file", ""))
        data = _read_csv(file)
        time = str(series.get("time", "t"))
        if time not in data:
            raise CaseError(f"{file}: 시각 열 '{time}' 이 없습니다")
        t = data[time]
        for key, spec in (series.get("columns") or {}).items():
            if key not in data:
                raise CaseError(f"{file}: 열 '{key}' 이 없습니다")
            keep = np.isfinite(t)
            if np.any(np.diff(t[keep]) < 0):
                raise CaseError(f"{file}: 시각이 거꾸로 갑니다")
            c = Column(key, str(spec.get("quantity", "")), dict(spec), t[keep], data[key][keep], _sigma(spec, f"{record}/{key}"))
            role = override(overrides, key).get("role", series.get("role", "output"))
            if role not in ("input", "output"):
                raise CaseError(f"{key}: role 은 input(모형에 넣기) 또는 output(비교하기)이어야 합니다 ({role})")
            (inputs if role == "input" else outputs).append(c)
    if len({c.key for c in outputs}) != len(outputs):
        raise CaseError(f"{path}: 같은 이름의 출력 열이 둘 이상입니다")
    segments = []
    for s in doc.get("segments") or []:
        name, use = str(s.get("name", "")), str(s.get("use", "fit"))
        what = f"{record}/{name}"
        if not name:
            raise CaseError(f"{path}: 이름이 없는 구간이 있습니다")
        if use not in USES:
            raise CaseError(f"{what}: use 는 {', '.join(USES)} 중 하나여야 합니다 ({use})")
        if use == "ignore":
            continue
        seg = Segment(name, name, record, use, np.nan, np.nan, dict(s.get("set") or {}),
                      description=str(s.get("description", "")))
        for i, v in enumerate(s.get("values") or []):
            q = str(v.get("quantity", ""))
            key = str(v.get("key") or ".".join(str(x) for x in (q, v.get("target"), v.get("axis")) if x))
            if any(c.key == key for c in seg.outputs):
                key = f"{key}#{i + 1}"
            sigma = _sigma(v, f"{what}/{key}")
            if sigma is None:
                raise CaseError(f"{what}/{key}: 값 하나짜리 측정에는 sigma(잡음 크기)가 필요합니다")
            value = np.empty(0) if use == "candidate" else np.array([_number(v.get("value"), f"{what}/{key}")])
            seg.outputs.append(Column(key, q, dict(v), None, value, sigma))
        if outputs and "t0" in s:
            seg.t0, seg.t1 = _number(s["t0"], f"{what} 의 t0"), _number(s.get("t1"), f"{what} 의 t1")
            if not seg.t1 > seg.t0:
                raise CaseError(f"{what}: t1 은 t0 보다 커야 합니다")
            seg.inputs = inputs
            for c in outputs:
                m = (c.t >= seg.t0) & (c.t <= seg.t1)
                if use == "candidate":
                    seg.outputs.append(Column(c.key, c.quantity, c.spec, c.t[m], np.empty(0), c.sigma))
                    continue
                m &= np.isfinite(c.v)
                if m.any():
                    seg.outputs.append(Column(c.key, c.quantity, c.spec, c.t[m], c.v[m], c.sigma))
        if not seg.outputs:
            raise CaseError(f"{what}: 이 구간에는 비교할 측정값이 없습니다")
        segments.append(seg)
    return segments


def centre(d: np.ndarray, scale: float) -> float:
    """The middle of d under the soft-L1 loss: the mean for d well inside `scale`, unmoved by spikes outside it."""
    if not len(d):
        return 0.0
    if not np.isfinite(scale):
        return float(np.mean(d))
    low, high = float(np.min(d)), float(np.max(d))
    c = float(np.median(d))
    for _ in range(100):                                  # Newton's method, kept inside a shrinking bracket
        z = 1.0 + ((d - c) / scale) ** 2
        pull = float(np.sum((d - c) / np.sqrt(z)))
        step = pull / float(np.sum(z ** -1.5))
        if abs(step) <= max(1e-12 * scale, 1e-15 * abs(c)):   # before the bracket: at the answer c is its edge
            break
        low, high = (c, high) if pull > 0 else (low, c)
        c = c + step if low < c + step < high else 0.5 * (low + high)
    return c


def noise_level(v: np.ndarray) -> float:
    """Noise of evenly sampled data from its second differences (they remove a smooth signal)."""
    if len(v) < 8:
        return 0.0
    d = np.abs(np.diff(v, 2))
    return float(1.4826 * np.median(d) / np.sqrt(6.0)) or float(np.sqrt(np.mean(d ** 2) / 6.0))


def _matches(segment: Segment, patterns) -> bool:
    return any(fnmatchcase(n, p) for p in patterns for n in (segment.name, f"{segment.record}/{segment.name}"))


def load_measurements(paths, overrides: dict | None = None, only=None, holdout=None) -> tuple[list[Segment], list[str], str]:
    """All segments, notes for the user, and a hash of everything that was read.

    overrides: {column pattern: {"use": false}, {"sigma": ...} or {"role": "input"} ...}, applied on top of the files;
    only, holdout: patterns of segment names ("rot_*" or "record/rot_*") to use, and to keep for the check.
    """
    segments, digest = [], hashlib.sha256()
    records = {}
    for p in paths:
        found = _read_record(Path(p), overrides)
        doc = Path(p).read_bytes()
        digest.update(doc)
        for series in json.loads(doc).get("series") or []:
            digest.update((Path(p).parent / str(series["file"])).read_bytes())
        for s in found:
            if records.setdefault(s.record, p) != p:
                raise CaseError(f"기록 이름이 겹칩니다: {s.record} ({records[s.record]}, {p})")
        segments += found
    if not segments:
        raise CaseError("측정 파일에 구간이 없습니다")
    for what, patterns in (("segments", only), ("holdout", holdout)):
        for q in patterns or []:
            if not any(_matches(s, [q]) for s in segments):
                raise CaseError(f"{what}: 맞는 구간이 없습니다: {q}")
    if only:
        segments = [s for s in segments if _matches(s, only)]
    for s in segments:
        if holdout and s.use == "fit" and _matches(s, holdout):
            s.use = "holdout"
    names = [s.name for s in segments]
    for s in segments:
        if names.count(s.name) > 1:
            s.id = f"{s.record}/{s.name}"
    if len({s.id for s in segments}) != len(segments):
        raise CaseError("한 기록 안에 이름이 같은 구간이 있습니다")
    overrides = overrides or {}
    keys = {c.key for s in segments for c in s.outputs}
    given = {c.key for s in segments for c in s.inputs}
    for q in overrides:
        if not any(fnmatchcase(k, q) for k in keys | given):
            raise CaseError(f"columns: 측정 파일에 없는 열입니다: {q}")
    change = {k: override(overrides, k) for k in keys | given}
    digest.update(json.dumps(overrides, sort_keys=True).encode())
    for s in segments:
        s.inputs = [c for c in s.inputs if change[c.key].get("use", True)]
        s.outputs = [c for c in s.outputs if change[c.key].get("use", True)]
        for c in s.outputs:
            c.spec = {**c.spec, **change[c.key]}
            c.sigma = _sigma(c.spec, c.key)
    notes = []
    for key in sorted(keys):
        cols = [c for s in segments for c in s.outputs if c.key == key and c.sigma is None]
        if not cols:
            continue
        # what is kept for the check has no say in how much the others count
        fitted = [c for s in segments if s.use == "fit" for c in s.outputs if c.key == key and c.sigma is None]
        levels = [x for x in (noise_level(c.v) for c in fitted or cols) if x > 0]
        if not levels:
            raise CaseError(f"{key}: sigma(잡음 크기)가 없고 기록에서 어림할 수도 없습니다. 측정 파일에 적어 주세요")
        level = float(np.median(levels))
        for c in cols:
            c.sigma, c.sigma_estimated = level, True
        notes.append(f"{key}: 잡음 크기가 적혀 있지 않아 기록에서 어림했습니다 ({level:.3g} {cols[0].unit})")
    segments = [s for s in segments if s.outputs]
    if not segments:
        raise CaseError("비교할 측정 열이 없습니다 (모두 안 쓰거나 모형에 넣기로 되어 있습니다)")
    return segments, notes, digest.hexdigest()
