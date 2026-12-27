"""Identification: find the values of a model that make it do what was measured.

run(file) reads a "physforge.identify" file and writes "physforge.parameters". It says for every value
whether the measurements determine it, checks the result with data that were left out, and does not accept
a result it cannot vouch for. docs/IDENTIFY_FORMAT.md describes the files and the rules.
"""
from __future__ import annotations

import csv
import glob
import hashlib
import io
import json
import os
import shutil
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from .. import __version__
from . import estimate
from .case import CaseError, safe_name
from .estimate import PULL, soften
from .forward import ForwardClosed, ForwardError, open_forward
from .measurement import override, centre, load_measurements

IDENTIFY_FORMAT = "physforge.identify"
PARAMETERS_FORMAT = "physforge.parameters"

METHOD = {
    "global": "cma",          # "cma" or "none" (a smooth model near its solution needs no global search)
    "evaluations": 0,         # points of the global search; 0: 150 per unknown
    "starts": 3,              # independent global searches (the first from the initial values)
    "seed": 1,
    "loss_scale": 3.0,        # residuals beyond this many sigma count less (soft L1); null: plain least squares
    "local_iterations": 30,
    "step": 0.002,            # finite-difference step, fraction of the search range
    "folds": 5,               # parts for the repeated left-out check
    "precision": 0.2,         # "determined": 95 % half width within this fraction of the value
    "misfit_limit": 3.0,      # accepted only if the remaining error is within this many times the noise
    "prior_limit": 3.0,       # accepted only within this many sigma of prior knowledge
    "apply_groups": False,    # also apply values that are only determined together
    "jobs": 0,                # calculations at once; 0: up to 8
}


END_GAP = 0.05         # a calculation may miss this fraction of a segment at its ends, and at most one of its own steps
BEYOND = 1.5           # half widths by which the records may ask for more than a limit allows (3 standard deviations)


class Stopped(Exception):
    """The user stopped the calculation; it can be resumed."""


@dataclass
class Unknown:
    path: str
    initial: float
    lo: float
    hi: float
    log: bool
    unit: str = ""
    also: list = field(default_factory=list)      # (path, factor): moves together with this value
    prior: tuple | None = None                    # (value, sigma) known beforehand
    precision: float = 0.0                        # wanted 95 % half width
    column: str = ""                              # sensor values: the measured column they belong to
    kind: str = ""                                # offset | scale | delay

    def x(self, u: float) -> float:
        if u <= 0 or u >= 1:                      # the limits themselves, without rounding
            return self.lo if u <= 0 else self.hi
        return float(self.lo * (self.hi / self.lo) ** u if self.log else self.lo + (self.hi - self.lo) * u)

    def u(self, x: float) -> float:
        return float(np.log(x / self.lo) / np.log(self.hi / self.lo) if self.log else (x - self.lo) / (self.hi - self.lo))

    def slope(self, u: float) -> float:
        """dx/du"""
        return self.x(u) * np.log(self.hi / self.lo) if self.log else self.hi - self.lo


def _reach(t, segment) -> tuple:
    """First and last calculated time, a little further than calculated: the last step may be missing, but no more
    than END_GAP of the segment."""
    if not len(t) or not np.all(np.isfinite(t)) or np.any(np.diff(t) < 0):
        raise ForwardError("계산한 시각이 비었거나 거꾸로 갑니다")
    steps = np.diff(np.unique(t))
    near = 1e-6 + min(float(np.median(steps)) if len(steps) else 0.0, END_GAP * (segment.t1 - segment.t0))
    return float(t[0]) - near, float(t[-1]) + near


def _check_times(t, c, segment, delays) -> None:
    """The calculation must reach over the times that are read from it, c.times - delay, for the smallest and the
    largest delay it is used with: the ends would be stretched silently."""
    first, last = _reach(t, segment)
    if len(c.times) and (first > c.times[0] - delays[1] or last < c.times[-1] - delays[0]):
        raise ForwardError(f"{c.key}: 계산한 시각 {t[0]:g} ~ {t[-1]:g} s 가 비교할 시각 {c.times[0] - delays[1]:g} ~ "
                           f"{c.times[-1] - delays[0]:g} s 를 덮지 못합니다")


def _overlap(t, c, segment, delays) -> slice:
    """The samples of a column whose time is calculated whichever delay is tried: the same ones for every delay, so that
    the errors of two delays can be compared. Only a delay may take samples away: with one of them (or with none)
    the calculation must reach over the whole column."""
    first, last = _reach(t, segment)
    least, most = c.t[-1] - last, c.t[0] - first               # with a delay between these all samples are calculated
    if least > most or not (least <= 0 <= most or least <= delays[1] and delays[0] <= most):
        raise ForwardError(f"{c.key}: 계산한 시각 {t[0]:g} ~ {t[-1]:g} s 가 잰 시각 {c.t[0]:g} ~ {c.t[-1]:g} s 를 덮지 못합니다")
    k = np.flatnonzero((c.t - delays[1] >= first) & (c.t - delays[0] <= last))
    if not len(k):
        raise ForwardError(f"{c.key}: 찾을 지연의 범위 {delays[0]:g} ~ {delays[1]:g} s 가 구간의 길이에 비해 넓어 비교할 측정값이 "
                           "남지 않습니다. 범위를 좁히거나 더 긴 구간을 써 주세요")
    return slice(int(k[0]), int(k[-1]) + 1)


def _num(v, what) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not np.isfinite(v):
        raise CaseError(f"{what}: 유한한 숫자여야 합니다 ({v!r})")
    return float(v)


def read_unknown(spec: dict, forward, columns: set, precision: float) -> Unknown:
    path = str(spec.get("path", ""))
    known, column, kind = None, "", ""
    if path.startswith("sensor."):
        column, _, kind = path[7:].rpartition(".")
        if column not in columns or kind not in ("offset", "scale", "delay"):
            raise CaseError(f"unknowns: {path}: sensor.<측정 열>.offset · scale · delay 중 하나여야 합니다")
        known = (1.0 if kind == "scale" else 0.0, {"delay": "s", "scale": ""}.get(kind, ""))
    else:
        known = forward.value(path)
        if known is None:
            near = [p for p in forward.describe() if p.split(".")[-1] == path.split(".")[-1]][:5]
            raise CaseError(f"unknowns: 모형에 없는 값입니다: {path}" + (f" (비슷한 것: {', '.join(near)})" if near else ""))
    initial = _num(spec.get("initial", known[0]), f"{path} 의 initial")
    lo, hi = spec.get("min"), spec.get("max")
    if (lo is None or hi is None) and not initial > 0:
        raise CaseError(f"{path}: 처음 값이 0 이하이면 min 과 max 를 적어 주세요")
    lo = initial / 10 if lo is None else _num(lo, f"{path} 의 min")
    hi = initial * 10 if hi is None else _num(hi, f"{path} 의 max")
    if not lo < hi or not lo <= initial <= hi:
        raise CaseError(f"{path}: min < max 이고 처음 값이 그 사이여야 합니다 ({lo:g} ~ {initial:g} ~ {hi:g})")
    scale = spec.get("scale", "log" if lo > 0 and hi / lo >= 10 else "linear")
    if scale not in ("log", "linear") or (scale == "log" and lo <= 0):
        raise CaseError(f"{path}: scale 은 linear 또는 log 이고, log 는 min 이 0보다 커야 합니다")
    also = []
    for a in spec.get("also") or []:
        if not isinstance(a, str) and set(a) - {"path", "factor"}:
            raise CaseError(f"{path} 의 also: 모르는 항목입니다: {', '.join(sorted(set(a) - {'path', 'factor'}))} (path 와 factor 만 적습니다)")
        p, f = (a, 1.0) if isinstance(a, str) else (str(a.get("path", "")), _num(a.get("factor", 1.0), f"{path} 의 also"))
        if forward.value(p) is None:
            raise CaseError(f"unknowns: also: 모형에 없는 값입니다: {p}")
        also.append((p, f))
    prior = spec.get("prior")
    if prior is not None:
        prior = (_num(prior.get("value"), f"{path} 의 prior.value"), _num(prior.get("sigma"), f"{path} 의 prior.sigma"))
        if prior[1] <= 0:
            raise CaseError(f"{path}: prior.sigma 는 0보다 커야 합니다")
    want = spec.get("precision")
    want = 0.0 if want is None else _num(want, f"{path} 의 precision")
    return Unknown(path, initial, lo, hi, scale == "log", str(spec.get("unit", known[1])), also, prior,
                   want, column, kind)


class _Store:
    """Results of the model on disk. A stopped calculation repeats its steps from here within moments."""

    def __init__(self, folder: Path, fingerprint: str, resume: bool):
        folder.mkdir(parents=True, exist_ok=True)
        self._index, self._data = folder / "index.jsonl", folder / "data.bin"
        self._fingerprint = fingerprint
        self._at: dict = {}
        self.why: dict = {}                       # segment -> why the model gave no result there
        self.resumed = False
        if resume and self._index.exists() and self._data.exists():
            lines = self._index.read_text(encoding="utf-8").splitlines()
            size = self._data.stat().st_size
            if lines and json.loads(lines[0]).get("fingerprint") == fingerprint:
                self.resumed = True
                for line in lines[1:]:
                    try:
                        key, start, n, *why = json.loads(line)
                    except ValueError:            # the last line of a killed process
                        continue
                    if n < 0 or start + n <= size:
                        self._at[key] = (start, n)
                        self.why.update({w[0]: w[1] for w in why})
        self._open()

    def _open(self):
        if not self.resumed:                      # new files: another calculation in this folder keeps its own
            for f in (self._index, self._data):
                try:
                    f.unlink(missing_ok=True)
                except PermissionError as e:      # (Windows)
                    raise CaseError(f"다른 계산이 이 결과 폴더를 쓰고 있습니다: {f.parent}") from e
        self._i = self._index.open("a", encoding="utf-8")
        self._d = self._data.open("ab")
        self._r = self._data.open("rb")
        if self.resumed:
            self._i.write("\n")
        else:
            self._i.write(json.dumps({"fingerprint": self._fingerprint}) + "\n")

    def forget(self):
        """Start again without anything from before."""
        self.close()
        self._at, self.why, self.resumed = {}, {}, False
        self._open()

    def __contains__(self, key):
        return key in self._at

    def __len__(self):
        return len(self._at)

    def get(self, key):
        start, n = self._at[key]
        if n < 0:
            return None
        self._r.seek(start)
        with np.load(io.BytesIO(self._r.read(n))) as z:
            return [z[f"c{i}"] for i in range(len(z.files))]

    def put(self, key, arrays, why=None):
        """arrays: None if there is no result; why: (segment, reason) then."""
        start, n = 0, -1
        if arrays is not None:
            buf = io.BytesIO()
            np.savez(buf, **{f"c{i}": a for i, a in enumerate(arrays)})
            n = self._d.write(buf.getbuffer())
            self._d.flush()
            start = self._d.tell() - n            # where it went, even if another calculation is writing here, too
        self._i.write(json.dumps([key, start, n, *([why] if why else [])], ensure_ascii=False) + "\n")
        self._i.flush()
        self._at[key] = (start, n)
        if why:
            self.why[why[0]] = why[1]

    def close(self):
        for f in (self._i, self._d, self._r):
            f.close()


def widened(C, moves) -> np.ndarray:
    """What to add to the covariance C so that every one of the moves is within sqrt(2) standard deviations: the
    interval then reaches to between the last place that fits and the next one, twice as far."""
    out = np.zeros_like(C)
    for d in sorted(moves, key=lambda d: -float(d @ d)):
        q = d @ np.linalg.solve(C + out, d)
        if q > 2:
            out += np.outer(d, d) * (0.5 - 1 / q)
    return out


class Problem:
    """The unknowns, the measurements and the model, as residual functions of scaled unknowns."""

    def __init__(self, unknowns, fixed, segments, forward, store, jobs, loss_scale, report, should_stop):
        self.unknowns, self.fixed, self.segments, self.forward = unknowns, fixed, segments, forward
        self.store, self.loss_scale = store, loss_scale
        self.report, self.should_stop = report, should_stop
        self.u0 = np.array([x.u(x.initial) for x in unknowns])
        self.delayed = {x.column: (x.lo, x.hi) for x in unknowns if x.kind == "delay"}
        self._asked: set = set()
        self._pool = ThreadPoolExecutor(jobs)

    @property
    def points(self) -> int:
        """Different sets of values that were calculated; the same number after a resume."""
        return len(self._asked)

    # --- the model ---------------------------------------------------------------------------------------
    def values(self, u) -> np.ndarray:
        return np.array([x.x(v) for x, v in zip(self.unknowns, u)])

    def model_parameters(self, u) -> dict:
        out = dict(self.fixed)
        for x, v in zip(self.unknowns, u):
            if not x.kind:
                value = x.initial if v == x.u(x.initial) else x.x(v)
                out[x.path] = value
                out.update({p: value * f for p, f in x.also})
        return out

    def _calculate(self, parameters, segment, sensor):
        """(arrays or None, why not)"""
        try:
            return self.sampled(segment, self.forward.run(parameters, self.corrected(segment, sensor) if sensor else segment), sensor), None
        except ForwardError as e:
            return None, (segment.id, str(e))

    def sampled(self, segment, got, sensor=None):
        """Model values of every column of the segment at the measured times (or as calculated, if a delay is
        looked for); None if some are missing. sensor: if this was calculated for one delay only."""
        out = []
        for c in segment.outputs:
            if c.key not in got:
                raise CaseError(f"{segment.id}: 계산 결과에 '{c.key}' 열이 없습니다")
            t, v = got[c.key]
            v = np.atleast_1d(np.asarray(v, float))
            if c.t is None:
                out.append(v[:1])
                continue
            t = np.atleast_1d(np.asarray(t, float))
            delay = (sensor or {}).get(c.key, {}).get("delay")
            _check_times(t, c, segment, (delay, delay) if delay is not None else self.delayed.get(c.key, (0.0, 0.0)))
            if c.key in self.delayed:
                out.append(np.array([t, v]))
            else:
                ok = np.isfinite(v)
                out.append(np.interp(c.times, t[ok], v[ok]) if ok.all() else np.full(len(c.times), np.nan))
        return out if all(np.all(np.isfinite(a)) for a in out) else None

    @staticmethod
    def key(parameters, segment, sensor=None) -> str:
        return hashlib.sha256(f"{json.dumps([parameters, sensor] if sensor else parameters, sort_keys=True)}|{segment.id}".encode()).hexdigest()[:24]

    def corrected(self, segment, sensor):
        """The segment as it was before the sensors changed it, for a model that starts from the measured state."""
        def fix(c):
            k = sensor.get(c.key)
            return c if not k or c.t is None else replace(c, t=c.t - k.get("delay", 0.0), v=(c.v - k.get("offset", 0.0)) / k.get("scale", 1.0))
        return replace(segment, outputs=[fix(c) for c in segment.outputs])

    def predict(self, us, segments) -> list:
        """[u][segment] -> list of arrays (per column) or None. New calculations run in parallel."""
        keys, todo = [], {}
        for u in us:
            parameters = self.model_parameters(u)
            sensor = self._sensor(u) if self.forward.starts_from_measurements else {}
            row = []
            for s in segments:
                key = self.key(parameters, s, sensor)
                row.append(key)
                if key not in self.store and key not in todo:
                    todo[key] = (parameters, s, sensor)
            keys.append(row)
            self._asked.add(json.dumps([parameters, sensor], sort_keys=True))
        futures = {self._pool.submit(self._calculate, *job): key for key, job in todo.items()}
        try:
            for f, key in futures.items():
                while True:
                    if self.should_stop and self.should_stop():
                        raise Stopped()
                    try:
                        result = f.result(timeout=0.2)
                        break
                    except TimeoutError:
                        if f.done():
                            raise
                self.store.put(key, *result)
        except ForwardClosed as e:
            raise Stopped() from e
        finally:
            for f in futures:
                f.cancel()
        return [[self.store.get(k) for k in row] for row in keys]

    def close(self):
        self._pool.shutdown(wait=True, cancel_futures=True)

    # --- residuals ---------------------------------------------------------------------------------------
    def _sensor(self, u) -> dict:
        out: dict = {}
        for x, v in zip(self.unknowns, u):
            if x.kind:
                out.setdefault(x.column, {})[x.kind] = x.x(v)
        return out

    def shown(self, u, segment, arrays, middles=None, moved=None) -> list:
        """What the sensors would have shown: model values with sensor offset, scale and delay. Columns whose
        starting point means nothing are moved onto the measured ones (noted in `moved`), or by `middles`."""
        out, sensor = [], self._sensor(u)
        for c, a in zip(segment.outputs, arrays):
            k = sensor.get(c.key, {})
            if c.key in self.delayed:
                a = np.interp(c.times - k.get("delay", 0.0), a[0], a[1])
            a = k.get("scale", 1.0) * a + k.get("offset", 0.0)
            if c.offset_free and c.t is not None:
                move = middles[c.key] if middles else centre(c.values - a, self.loss_scale * c.sigma) if len(c.values) else -np.mean(a)
                if moved is not None:
                    moved[c.key] = move
                a = a + move
            out.append(a)
        return out

    def errors(self, us, segments, middles=None) -> list:
        """Plain residuals (calculated - measured) / sigma; None where the model gave nothing."""
        out = []
        for u, row in zip(us, self.predict(us, segments)):
            if any(a is None for a in row):
                out.append(None)
                continue
            out.append(np.concatenate([(a - c.values) / c.sigma for s, arrays in zip(segments, row)
                                       for c, a in zip(s.outputs, self.shown(u, s, arrays, middles and middles[s.id]))]))
        return out

    def middles(self, u, segments) -> dict:
        out: dict = {s.id: {} for s in segments}
        for s, arrays in zip(segments, self.predict([u], segments)[0]):
            if arrays is not None:
                self.shown(u, s, arrays, moved=out[s.id])
        return out

    def residuals(self, segments):
        """The residuals for core.estimate, and the loss scale of every one: the measurements, then prior
        knowledge and the weak pull to u0 (never softened)."""
        r = _Residuals(self, segments)
        return r, np.append(np.full(r.size, self.loss_scale), np.full(len(r.prior) + len(self.u0), np.inf))


class _Residuals:
    """evaluate(list of u) of core.estimate for some segments."""

    def __init__(self, problem, segments):
        self.p, self.segments = problem, segments
        self.prior = [(i, x) for i, x in enumerate(problem.unknowns) if x.prior]
        self.floating, self.size = [], 0                    # rows of the columns with a free starting point
        for s in segments:
            for c in s.outputs:
                if c.offset_free and c.t is not None:
                    self.floating.append(slice(self.size, self.size + len(c.values)))
                self.size += len(c.values)

    def __call__(self, us, middles=None) -> list:
        out = []
        for u, r in zip(us, self.p.errors(us, self.segments, middles)):
            if r is not None:
                known = [(x.x(u[i]) - x.prior[0]) / x.prior[1] for i, x in self.prior]
                r = np.concatenate([r, known, PULL * (u - self.p.u0)])
            out.append(r)
        return out

    def near(self, u):
        """The same with the free starting points held as they are at u: linear in the model's values."""
        middles = self.p.middles(u, self.segments)
        return lambda us: self(us, middles)

    def project(self, J, weight):
        """Take out of the slopes what the free starting points would follow (they are unknowns, too)."""
        for rows in self.floating:
            w = weight[rows]
            if len(w):
                J[rows] -= np.outer(w, w @ J[rows] / (w @ w))
        return J


def _same(a, b) -> bool:
    """The same answer of a model, but for rounding."""
    if a is None or b is None:
        return a is b
    return len(a) == len(b) and all(x.shape == y.shape and np.allclose(x, y, rtol=1e-6, atol=1e-9 * max(1e-300, np.max(np.abs(x), initial=0.0)))
                                    for x, y in zip(a, b))


def _rms(r) -> float:
    return float(np.sqrt(np.mean(np.square(r)))) if len(r) else 0.0


class _Identification:
    """The steps from measurements to a result that says what it is worth."""

    def __init__(self, problem: Problem, method: dict, warnings: list, forward):
        self.p, self.method, self.warnings, self.forward = problem, method, warnings, forward
        self.n = len(problem.unknowns)
        self.fit = [s for s in problem.segments if s.use == "fit"]
        self.holdout = [s for s in problem.segments if s.use == "holdout"]
        self.candidates = [s for s in problem.segments if s.use == "candidate"]
        if not self.fit:
            raise CaseError('맞추기에 쓸 구간(use: "fit")이 없습니다')
        self.best = np.inf
        self.rejected: list[str] = []

    # --- helpers -----------------------------------------------------------------------------------------
    def stage(self, name, text):
        self.p.report({"event": "stage", "stage": name, "message": text})

    def progress(self, stage, value, u, fraction=None):
        self.best = min(self.best, value)
        self.p.report({"event": "progress", "stage": stage, "points": self.p.points, "error": self.scaled(self.best),
                       "fraction": fraction, "parameters": {x.path: float(v) for x, v in zip(self.p.unknowns, self.p.values(u))}})

    def scaled(self, value) -> float | None:
        size = sum(s.size for s in self.fit)
        return round(float(np.sqrt(2 * value / size)), 6) if np.isfinite(value) else None

    def error(self, u, segments) -> float:
        r = self.p.errors([u], segments)[0]
        return np.inf if r is None else _rms(soften(r, self.p.loss_scale))

    def groups(self, segments) -> dict:
        """The parts that are left out together: whole records if there are at least three, else segments."""
        records = {s.record for s in segments}
        out: dict = {}
        for s in segments:
            out.setdefault(s.record if len(records) >= 3 else s.id, []).append(s)
        return out

    def local(self, u, free, segments, stage=None, reuse=0.0):
        on_step = (lambda k, c, x: self.progress(stage, c, x)) if stage else None
        evaluate, scale = self.p.residuals(segments)
        return estimate.least_squares(evaluate, u, free, self.method["step"], int(self.method["local_iterations"]),
                                      on_step=on_step, scale=scale, reuse=reuse)

    def settle(self, u, free, segments, like=None, stage=None, spread=None):
        """The answer of a model that jumps, from a cloud of points; like: a Fit whose points can be used again."""
        evaluate, scale = self.p.residuals(segments)
        lengths = [len(c.values) for s in segments for c in s.outputs]
        lengths += [1] * (len(scale) - sum(lengths))
        def on_round(k, f):
            self.progress(stage, estimate.cost(f.r), f.u)
        return estimate.settle(evaluate, u, self.works, free, scale, evaluate.size, np.repeat(np.arange(len(lengths)), lengths),
                               int(self.method["seed"]), like and list(like.bank), like.spread if like else spread,
                               confirm=segments is self.fit and stage is not None, on_round=on_round if stage else None)

    def again(self, fit, u, free, segments, stage=None, reuse=0.0):
        """Fitted from u in the way fit was."""
        f = self.local(u, free, segments, stage, reuse) if fit.extra is None else self.settle(u, free, segments, fit, stage)
        return f if f and f.works else None

    def fill_u(self, u, use) -> np.ndarray:
        return np.where(use, u, self.p.u0)

    # --- the whole ---------------------------------------------------------------------------------------
    def run(self) -> dict:
        p = self.p
        self.stage("start", "처음 값으로 계산합니다")
        self.drop_what_the_model_cannot_do()
        before = self.columns_error(p.u0, self.fit)
        self.stage("effect", "값마다 결과에 영향이 있는지 봅니다")
        works = self.works = self.effect()
        fit = self.search(works)
        verdict, know, fit = self.judge(fit, works)
        self.stage("check", "떼어 둔 기록으로 확인합니다")
        folds = self.refits(fit, works)
        if len(folds) >= 4:
            verdict, know = self.verdicts(fit, works, folds)
        use = np.array([v["verdict"] == "determined" or (v["verdict"] == "group" and bool(self.method["apply_groups"])) for v in verdict])
        applied = self.fill_u(fit.u, use)
        errors = {"unit": "측정 잡음의 배수", "fit": {"before": self.error(p.u0, self.fit), "after": self.error(applied, self.fit),
                                            "all_found": self.error(fit.u, self.fit)}}
        cross = self.cross_check(folds, use)
        hold = self.left_out(self.holdout, lambda g: applied) if self.holdout else None
        if hold:
            errors["holdout"] = hold
        if cross:
            errors["cross_validation"] = cross
        self.decide(fit, know, use, hold, cross, verdict, errors["fit"])
        self.stage("next", "다음에 무엇을 재면 좋을지 고릅니다")
        following = self.next_experiments(fit, verdict, know)
        self.write_comparison(applied)
        if p.store.why:
            first = min(p.store.why.items())
            self.warnings.append(f"계산이 안 된 값 조합이 있어 건너뛰었습니다 (예: {first[0]}: {first[1]})")
        return {"status": "converged" if fit.converged else "not_converged",
                "accepted": not self.rejected, "rejected_because": self.rejected,
                "error": _clean(errors), "model_jitter": None if fit.extra is None else float(f"{fit.jitter:.3g}"), "columns": self.columns_table(before, self.columns_error(applied, self.fit)),
                "parameters": self.table(fit.u, verdict, know, use), "groups": self.group_table(verdict),
                "warnings": self.warnings, "next_experiments": following,
                "method": self.method, "calculated_points": p.points,
                "segments": {"fit": len(self.fit), "holdout": len(self.holdout), "candidate": len(self.candidates)}}

    # --- steps -------------------------------------------------------------------------------------------
    def drop_what_the_model_cannot_do(self):
        """Columns and segments the model has no answer for are left out, and the user is told."""
        p = self.p
        parameters = p.model_parameters(p.u0)
        used = self.fit + self.holdout + self.candidates
        futures = {s.id: p._pool.submit(p.forward.run, parameters, s) for s in used}
        got, bad = {}, {}
        for s in used:
            while True:
                if p.should_stop and p.should_stop():
                    raise Stopped()
                try:
                    got[s.id] = futures[s.id].result(timeout=0.2)
                    break
                except TimeoutError:
                    if futures[s.id].done():
                        raise
                except ForwardError as e:
                    bad[s.id] = str(e)
                    break
        missing, now = set(), {}
        for s in used:
            if s.id in bad:
                continue
            keep = []
            for c in s.outputs:
                t, v = got[s.id].get(c.key, (None, []))
                v = np.atleast_1d(np.asarray(v, float))
                if len(v) and np.isfinite(v).any():
                    keep.append(c)
                else:
                    missing.add(c.key)
            s.outputs = keep
            if keep:
                try:
                    for c in keep:
                        if c.key in p.delayed and c.t is not None:
                            c.compared = _overlap(np.atleast_1d(np.asarray(got[s.id][c.key][0], float)), c, s, p.delayed[c.key])
                    now[p.key(parameters, s)] = p.sampled(s, got[s.id])
                except ForwardError as e:
                    bad[s.id] = str(e)
        if all(s.id in bad for s in self.fit):
            raise CaseError(f"처음 값으로 계산이 되지 않습니다: {next(iter(bad.values()))}")
        for k, why in bad.items():
            self.warnings.append(f"구간 {k} 은 처음 값으로 계산이 되지 않아 뺐습니다: {why}")
        # not every file a model depends on is known: if it answers differently now, the old answers are of no use
        if any(k in p.store and not _same(p.store.get(k), v) for k, v in now.items()):
            p.store.forget()
            self.warnings.append("모형이 전과 다른 결과를 내어 처음부터 계산했습니다")
        for k, v in now.items():
            if k not in p.store:
                p.store.put(k, v)
        for key in sorted(p.delayed):
            seen = [c for s in used if s.id not in bad for c in s.outputs if c.key == key and c.t is not None]
            total, compared = sum(len(c.t) for c in seen), sum(len(c.times) for c in seen)
            if compared < total:
                self.warnings.append(f"{key}: 지연을 찾는 동안 계산한 시각 밖으로 나갈 수 있는 구간 양 끝의 측정값은 비교에서 뺐습니다 "
                                     f"({total}개 중 {total - compared}개)")
        if missing:
            self.warnings.append("모형이 계산하지 못하는 열은 비교에서 뺐습니다: " + ", ".join(sorted(missing)))
        for name in ("fit", "holdout", "candidates"):
            setattr(self, name, [s for s in getattr(self, name) if s.id not in bad and s.outputs])
        if not self.fit:
            raise CaseError("모형이 계산할 수 있는 측정 열이 없습니다: " + ", ".join(sorted(missing)))
        size, n = sum(s.size for s in self.fit), self.n
        if size <= n:
            self.warnings.append(f"맞추기에 쓰는 측정값이 {size}개라 찾을 값 {n}개를 정하기에 모자랍니다")

    def effect(self) -> np.ndarray:
        """Which unknowns change the results at all, anywhere in their range."""
        p, points = self.p, [self.p.u0]
        for j in range(self.n):
            for end in (0.0, 1.0):
                points.append(np.where(np.arange(self.n) == j, end, p.u0))
        r = p.errors(points, self.fit)
        if r[0] is None:
            raise CaseError("처음 값으로 계산이 되지 않습니다")
        works = np.ones(self.n, bool)
        for j in range(self.n):
            ends = r[1 + 2 * j: 3 + 2 * j]
            works[j] = any(e is None or np.linalg.norm(e - r[0]) > 1.0 for e in ends)
        return works

    def search(self, works) -> estimate.Fit:
        p, m = self.p, self.method
        free = works.copy()
        starts = [p.u0]
        if m["global"] == "cma" and free.any():
            i = np.flatnonzero(free)
            budget = int(m["evaluations"]) or 150 * len(i)
            self.stage("global", f"전체 찾기: 최대 {budget}번 계산합니다")
            rng = np.random.default_rng(int(m["seed"]))
            (residuals, scale), used, k = p.residuals(self.fit), 0, 0

            def evaluate(points):
                full = []
                for x in points:
                    u = p.u0.copy()
                    u[i] = x
                    full.append(u)
                return [np.inf if r is None else estimate.cost(soften(r, scale)) for r in residuals(full)]

            while used < budget:
                start = p.u0[i] if k == 0 else rng.uniform(0.1, 0.9, len(i))
                share = max(budget // max(int(m["starts"]), 1), 1) if k < int(m["starts"]) else budget - used
                for spent, value, x in estimate.cma_es(evaluate, start, 0.25, min(share, budget - used), rng):
                    u = p.u0.copy()
                    u[i] = x
                    self.progress("global", value, u, min(1.0, (used + spent) / budget))
                used += spent
                k += 1
                if np.isfinite(value) and all(np.max(np.abs(u - s)) > 0.01 for s in starts):
                    starts.append(u)
        elif m["global"] not in ("cma", "none"):
            raise CaseError('method.global 은 "cma" 또는 "none" 이어야 합니다')
        self.stage("local", "찾은 곳들에서 정밀하게 맞춥니다")
        fits = [f for f in (self.local(u, free, self.fit, "local") for u in starts) if f]
        if not fits:
            raise CaseError("값을 바꾸면 계산이 되지 않습니다")
        self.solutions = sorted(fits, key=lambda f: f.cost)
        evaluate, scale = p.residuals(self.fit)
        if estimate.unsteady(evaluate, self.solutions[0], works, m["step"], scale, evaluate.size):
            self.settle_down(works)
        return self.solutions[0]

    def settle_down(self, works):
        """The model jumps: the lowest of accidental hollows are no answers. The smooth part of the model is fitted instead."""
        self.stage("local", "모형의 계산이 들쭉날쭉합니다. 답 둘레 여러 곳의 계산을 함께 써서 다시 맞춥니다")
        first, *others = self.solutions
        best = self.settle(first.u, works, self.fit, stage="local")
        if best is None:
            first.converged = False
            self.warnings.append("답 둘레에서 계산이 되지 않는 곳이 많아 값을 확인하지 못했습니다")
            return
        if first.cost < best.cost - estimate.HOLLOW:         # too good for an accident, but there may be many such places
            self.warnings.append("답 둘레에 훨씬 더 잘 맞는 좁은 자리가 있습니다. 그런 자리가 여럿일 수 있어 그 값을 쓰지 않고 둘레 전체에서 찾은 값과 구간을 냅니다. "
                                 "값이 대략 어디인지 안다면 min · max 를 그 둘레로 좁혀 다시 해 보세요")
        self.solutions = [best]
        for f in others:                                     # they may have stopped on the way, in a hollow
            if self.elsewhere(f.u, self.solutions[0], works):
                self.another(f.u, works)
        for turn in range(4):
            best = self.solutions[0]
            places, better = self.look_around(best, works, stop=turn < 3)
            if better is None:
                break
            self.another(better, works)
            if self.solutions[0] is best:                    # not an answer of its own: only a place that fits
                places, _ = self.look_around(best, works, stop=False)
                break
        places += [f.u - best.u for f in self.solutions[1:]]  # they fit as well: the truth may be there, or between them
        self.beside = widened(self.uncertainty(best, np.arange(self.n)), places)
        if places:
            self.warnings.append("답 둘레 밖에도 기록과 비슷하게 맞는 곳이 있습니다. 튀는 계산 때문에 어느 쪽인지 가릴 수 없어, 그곳까지 구간에 넣었습니다")

    def another(self, u, works):
        """Settles from u, too. Solutions that fit much worse than the best one are dropped."""
        best = self.solutions[0]
        i = np.flatnonzero(works)
        near = np.max(np.abs(u - best.u)) / 3
        f = self.settle(u, works, self.fit, stage="local", spread=np.eye(len(i)) * max(near, 1e-6) ** 2)
        if not f:
            return
        if not self.elsewhere(f.u, best, works):
            if f.cost < best.cost - self.alike(best):
                self.solutions[0] = f                        # the same place, seen better
        else:
            both = sorted([*self.solutions, f], key=lambda f: f.cost)
            self.solutions = [s for s in both if s.cost <= both[0].cost + self.alike(both[0])]

    def elsewhere(self, u, fit, works) -> bool:
        """Is u outside of the interval and of the cloud of fit?"""
        i = np.flatnonzero(works)
        width = np.sqrt(np.diag(self.uncertainty(fit, i)) + np.diag(estimate.capped(fit.spread, estimate.CLOUD)))
        return bool(np.any(np.abs(u - fit.u)[i] > 2 * width))

    def alike(self, fit) -> float:
        """Places of a model that jumps whose costs differ by less fit equally well."""
        size = sum(s.size for s in self.fit)
        return 2 * max(np.sum(fit.r[:size] ** 2) / size, 1.0) + 2 * np.sqrt(2 * np.sum(1 - fit.weight[:size] ** 2))

    def uncertainty(self, fit, i) -> np.ndarray:
        return estimate.covariance(fit.J[:, i], fit.r, sum(s.size for s in self.fit)) + fit.extra.sum(axis=0)[np.ix_(i, i)]

    def look_around(self, best, works, stop: bool) -> tuple:
        """Moves from the answer to places beyond its interval that fit as well; stop: only until one fits better, (moves, that place).

        Slow jumps look like slopes from close by, and a floor beside a wall like the end of the wall. So every value is
        moved out of its interval, to both sides, farther and farther until the model has changed by at least what the
        slopes say of the edge of the interval. The others follow as the slopes say. Where the model does not do what
        they say, and the others might make up for it, they are fitted to that value: that shows what is left."""
        i, size = np.flatnonzero(works), sum(s.size for s in self.fit)
        C, J = self.uncertainty(best, i), best.J[:, i]
        H, s2 = estimate.information(J, best.r, size)                # what is not known is not used to make up for anything
        going, places = [], []
        for j, c in zip(i, C):
            sd = np.sqrt(c[i == j][0])
            going += [(j, sign * c / sd, estimate.AROUND, None) for sign in (1, -1)]
        while going:
            looks = []
            for j, way, k, last in going:
                there, x = best.u.copy(), i == j
                step = k * way if last is None else 2 * last        # on in the direction in which it fitted
                room = np.where(step > 0, 1 - best.u[i], best.u[i])[x][0] / abs(step[x][0])
                if k * room >= estimate.AROUND / 2:                  # else the end of the range is within the interval
                    there[i] = np.clip(there[i] + min(room, 1) * step, 0, 1)
                    looks.append((j, way, k, room, there))
            off = self.off_the_slopes(best, i, [u for *_, u in looks], H, s2)
            going = []
            for (j, way, k, room, there), (far, strange) in zip(looks, off):
                fits = False
                if strange > (1 - estimate.CHANGED) * min(far, 2 * estimate.AROUND):
                    x = np.arange(self.n) == j
                    f = self.settle(there, works & ~x, self.fit, spread=best.spread)
                    if f:
                        better = f.cost < best.cost - self.alike(best)
                        if better and stop:
                            return places, f.u
                        d = (f.u - best.u)[i]
                        seen = np.linalg.solve(H, J.T @ (f.r * best.weight / f.weight - best.r))[x[i]][0] / d[x[i]][0]
                        fits = better or seen < estimate.CHANGED * min(1, 2 * estimate.AROUND / k) and f.cost < best.cost + self.alike(best)
                        if fits:
                            places.append(f.u - best.u)
                if room > 1 and (fits or k == estimate.AROUND):      # there may be a floor behind a jump
                    going.append((j, way, 2 * k, d if fits else None))
        return places, None

    def off_the_slopes(self, best, i, points, H, s2) -> list:
        """Of every point: how far it is, and how far off it seems to be by what the slopes do not explain, in standard deviations."""
        evaluate, scale = self.p.residuals(self.fit)
        J, out = best.J[:, i], []

        def off(us):
            return [None if r is None else soften(r * best.weight, scale) - best.r - J @ (u - best.u)[i] for u, r in zip(us, evaluate(us))]

        def length(a):
            return float(np.sqrt(a @ H @ a / s2))
        for u, e in zip(points, off(points)):
            far = length((u - best.u)[i])
            out.append((far, 0.0 if e is None else length(np.linalg.solve(H, J.T @ e))))
        again = [n for n, (far, strange) in enumerate(out) if strange > (1 - estimate.CHANGED) * min(far, 2 * estimate.AROUND)]
        more = off([best.u + f * (points[n] - best.u) for n in again for f in estimate.NEARBY])
        for q, n in enumerate(again):                                # one point may have jumped there
            es = [e for e in more[q * len(estimate.NEARBY):(q + 1) * len(estimate.NEARBY)] if e is not None]
            if es:
                out[n] = out[n][0], length(np.linalg.solve(H, J.T @ np.mean(es, axis=0)))
        return out

    def judge(self, fit, works):
        """Verdicts; what the data do not determine goes back to its initial value and the rest is fitted again."""
        self.check_slopes(fit, works)
        verdict, know = self.verdicts(fit, works)
        loose = np.array([v["verdict"] == "undetermined" for v in verdict])
        if not np.any(loose & works & (fit.u != self.p.u0)):
            return verdict, know, fit
        again = self.again(fit, np.where(loose, self.p.u0, fit.u), works & ~loose, self.fit, "local")
        limit = (4 + 2 * loose.sum()) * max(know.misfit ** 2, 1.0) / 2
        if again is None or again.cost > fit.cost + limit:
            for v, x, k in zip(verdict, self.p.unknowns, loose):
                if k and v["reason"] != "no_effect":
                    self.warnings.append(f"{x.path}: 기록은 처음 값과 맞지 않지만, 새 값을 정할 만큼 뚜렷하지도 않습니다")
            return verdict, know, fit
        self.check_slopes(again, works)                    # with the frozen ones too: are they still undetermined here?
        second, know = self.verdicts(again, works)
        order = ("determined", "group", "undetermined")
        return [max(a, b, key=lambda v: order.index(v["verdict"])) for a, b in zip(verdict, second)], know, again

    def check_slopes(self, fit, works):
        if fit.extra is not None:                          # slopes over the whole cloud, already without what jumps could explain
            return
        evaluate, scale = self.p.residuals(self.fit)
        fit.J, fit.doubt = estimate.checked_jacobian(evaluate, fit.u, evaluate([fit.u])[0], works, self.method["step"], scale)

    def verdicts(self, fit, works, refits=None):
        p, n, u, J, r = self.p, self.n, fit.u, fit.J, fit.r
        size = sum(s.size for s in self.fit)
        names = {s.id: g for g, members in self.groups(self.fit).items() for s in members}
        divisions = [[names[s.id] for s in self.fit]]
        if len({s.record for s in self.fit}) == 2:       # the segments of one record can all be wrong together
            divisions.append([s.record for s in self.fit])
        groups = [np.repeat(d, [s.size for s in self.fit]) for d in divisions]
        slope = np.array([x.slope(v) for x, v in zip(p.unknowns, u)])
        wanted = np.array([self.precision(x, v) for x, v in zip(p.unknowns, p.values(u))]) / slope
        wanted = np.minimum(wanted, 0.25)             # the data must at least halve the search range
        prior = np.array([s / x.prior[1] if x.prior else 0.0 for x, s in zip(p.unknowns, slope)])
        if refits:
            part = {s.id: i for i, (gone, _) in enumerate(refits) for s in gone}
            refits = np.repeat([part.get(s.id, -1) for s in self.fit], [s.size for s in self.fit]), {i: f.u for i, (_, f) in enumerate(refits)}
        lengths = [len(c.values) for s in self.fit for c in s.outputs]
        kinds = {"doubt": fit.doubt[:size], "columns": np.repeat(np.arange(len(lengths)), lengths), "extra": None if fit.extra is None else fit.extra + [np.zeros((n, n)), self.beside]}
        know = estimate.knowledge(J[:size], r[:size], groups, prior, wanted, refits, **kinds)
        data = estimate.knowledge(J[:size], r[:size], groups, 0 * prior, wanted, refits, **kinds) if prior.any() else know
        know.wanted = wanted
        # unknowns that can trade against each other: those one loose combination moves by more than is wanted
        partner = list(range(n))
        loose = (know.half > 1) & (know.alone <= 1)

        def root(i):
            while partner[i] != i:
                i = partner[i]
            return i
        for d in know.directions:
            members = np.flatnonzero((np.abs(d) > 1) & loose)
            for j in members[1:]:
                partner[root(j)] = root(members[0])
        out = []
        for j in range(n):
            others = [k for k in range(n) if k != j and root(k) == root(j)]
            v = {"verdict": "determined", "reason": "", "group": root(j) if others else None}
            if not works[j]:
                v.update(verdict="undetermined", reason="no_effect")
            elif know.half[j] > 1 and others:
                v.update(verdict="group", reason="correlated")
            elif know.half[j] > 1:
                v.update(verdict="undetermined", reason="varies" if know.varies[j] else "weak")
            elif data.half[j] > 1:
                v["reason"] = "prior"
            out.append(v)
        for f in getattr(self, "solutions", [])[1:]:  # another set of values that fits as well
            if 2 * (f.cost - self.solutions[0].cost) < 4 * max(know.misfit ** 2, 1.0):
                for j in np.flatnonzero(np.abs(f.u - self.solutions[0].u) > np.maximum(wanted, 2 * know.half * wanted)):
                    if out[j]["verdict"] == "determined":
                        out[j].update(verdict="undetermined", reason="several_solutions")
        self.leans = {j: g[0] for j, g in know.leans_on.items() if out[j]["verdict"] == "determined"}
        return out, know

    def precision(self, x: Unknown, value) -> float:
        if x.precision > 0:
            return x.precision
        return max(self.method["precision"] * abs(value), 0.1 * (x.hi - x.lo) if x.lo <= 0 else 0.0)

    def refits(self, fit, works) -> list:
        """The fit repeated with one part of the records left out at a time: [(left-out segments, Fit)]."""
        groups = list(self.groups(self.fit).values())
        k = min(int(self.method["folds"]), len(groups))
        if k < 2:
            return []
        rng = np.random.default_rng(int(self.method["seed"]))
        parts: list = [[] for _ in range(k)]
        for g in sorted((groups[i] for i in rng.permutation(len(groups))), key=lambda g: -sum(s.size for s in g)):
            min(parts, key=lambda q: sum(s.size for s in q)).extend(g)
        free = works & (fit.u != self.p.u0)
        out = []
        for i, part in enumerate(parts):
            gone = {s.id for s in part}
            f = self.again(fit, fit.u, free, [s for s in self.fit if s.id not in gone], reuse=0.02)   # the slopes hardly change
            self.p.report({"event": "progress", "stage": "check", "points": self.p.points, "fraction": (i + 1) / k})
            if f:
                out.append((part, f))
        return out

    def left_out(self, segments, values) -> dict:
        """Error before and after in data that were not used, part by part; values(group) -> u."""
        rows, a, b = [], [], []
        for name, g in self.groups(segments).items():
            r0, r1 = self.p.errors([self.p.u0], g)[0], self.p.errors([values(name)], g)[0]
            if r0 is None or r1 is None:
                rows.append({"name": name, "before": None, "after": None})
                b.append(np.array([np.inf]))
                continue
            r0, r1 = soften(r0, self.p.loss_scale), soften(r1, self.p.loss_scale)
            rows.append({"name": name, "before": _rms(r0), "after": _rms(r1)})
            a.append(r0)
            b.append(r1)
        better = sum(x["after"] is not None and x["after"] < x["before"] for x in rows)
        return {"before": _rms(np.concatenate(a)) if a else None, "after": _rms(np.concatenate(b)), "improved": better, "of": len(rows), "parts": rows}

    def cross_check(self, folds, use) -> dict | None:
        if not folds:
            return None
        values = {name: self.fill_u(f.u, use) for part, f in folds for name in self.groups_of(part)}
        return self.left_out([s for part, _ in folds for s in part], lambda g: values[g])

    def groups_of(self, part) -> set:
        ids = {s.id for s in part}
        return {g for g, members in self.groups(self.fit).items() if any(s.id in ids for s in members)}

    def beyond_the_limits(self, fit, know, verdict) -> np.ndarray:
        """Unknowns that only a limit holds back: one more step without it leads well out of the range."""
        free = np.array([v["verdict"] != "undetermined" for v in verdict])
        held = free & ((fit.u <= 0) | (fit.u >= 1))
        if held.any():
            i = np.flatnonzero(free)
            J = fit.J[:, i]
            step = np.zeros(self.n)
            step[i] = -np.linalg.solve(J.T @ J + np.eye(len(i)) / estimate.RANGE_SD ** 2, J.T @ fit.r)
            held &= np.where(fit.u <= 0, -step, step) > BEYOND * know.half * know.wanted
        return held

    def decide(self, fit, know, use, hold, cross, verdict, error):
        no, warn, m = self.rejected, self.warnings, self.method
        if fit.extra is not None:
            if fit.jitter * np.sqrt(sum(s.size for s in self.fit)) > estimate.SMALL:
                warn.append(f"모형의 계산이 들쭉날쭉합니다: 값을 조금 바꿔도 결과가 측정 잡음의 {fit.jitter:.2g}배쯤 튑니다. 한 점이 아니라 답 둘레 "
                            f"{len(fit.bank)}곳의 계산을 함께 써서 값을 찾았고, 튀는 만큼 구간을 넓혔습니다")
            if fit.moved:
                warn.append("찾은 답에서는 모형이 계산되지 않아, 그 가까이에서 계산이 되는 값을 냈습니다")
            if not fit.converged:
                no.append("모형의 계산이 들쭉날쭉해 답이 한 곳에 머물지 않습니다. 계산을 더 촘촘히 하거나(시간 간격, 접촉 설정) 더 크게 움직인 기록을 써 주세요")
            if know.misfit <= m["misfit_limit"] < fit.apart:
                no.append(f"튀는 것을 고르게 한 뒤에도 남은 오차가 측정 잡음의 {fit.apart:.1f}배입니다 (한도 {m['misfit_limit']:g}배). 값과 구간을 믿을 수 없습니다")
        elif not fit.converged:
            no.append(f"정밀 맞추기가 {fit.iterations}번 안에 끝나지 않았습니다 (method.local_iterations 를 늘리세요)")
        if not use.any():
            no.append("기록만으로 정해지는 값이 없습니다")
        if know.misfit > m["misfit_limit"]:
            no.append(f"맞춘 뒤에도 남은 오차가 측정 잡음의 {know.misfit:.1f}배입니다 (한도 {m['misfit_limit']:g}배): 모형에 없는 물리가 있거나 "
                      "sigma 를 너무 작게 적었습니다. 값과 구간을 믿을 수 없습니다")
        elif know.misfit > 1.5:
            warn.append(f"맞춘 뒤에도 남은 오차가 측정 잡음의 {know.misfit:.1f}배입니다. 그만큼 구간을 넓혀 적었습니다")
        for x, v in zip(self.p.unknowns, self.p.values(fit.u)):
            if x.prior and abs(v - x.prior[0]) > m["prior_limit"] * x.prior[1]:
                no.append(f"{x.path}: 기록은 {v:.4g} 을 가리키지만 미리 아는 값은 {x.prior[0]:g} ± {x.prior[1]:g} 입니다. "
                          "모형에 빠진 물리를 이 값이 떠안은 것으로 보입니다")
        if error["all_found"] <= m["misfit_limit"] < error["after"]:
            warn.append(f"적용할 값만 넣은 모형은 아직 맞지 않습니다: 남은 오차가 잡음의 {error['after']:.1f}배입니다 (찾은 값을 모두 넣으면 "
                        f"{error['all_found']:.1f}배). 정해지지 않은 값이 처음 값 그대로이기 때문입니다")
        beyond = self.beyond_the_limits(fit, know, verdict)
        for u, x, out in zip(fit.u, self.p.unknowns, beyond):
            if out:
                no.append(f"{x.path}: 기록은 찾을 범위 밖의 값을 가리킵니다 ({'아래' if u < 0.5 else '위'} 한계 {x.x(round(u)):g}). "
                          "범위를 넓혀 다시 찾아 주세요. 넓힐 수 없는 한계라면 모형에 빠진 물리가 있습니다")
            elif u <= 0.005 or u >= 0.995:
                warn.append(f"{x.path}: 찾은 값이 {'아래' if u < 0.5 else '위'} 한계({x.x(round(u)):g})에 붙었습니다. 한계가 좁거나 모형에 빠진 것이 있습니다")
        for j, g in self.leans.items():
            warn.append(f"{self.p.unknowns[j].path}: 기록 '{g}' 하나에만 기대어 정해졌습니다. 비슷한 기록이 하나 더 있으면 확인됩니다")
        checks = [("확인용 기록", hold), ("돌아가며 떼어 둔 기록", cross)]
        if not any(c for _, c in checks):
            no.append("떼어 두고 확인할 기록이 없습니다 (구간이 둘 이상 필요합니다)")
        for what, c in checks:
            if not c or not use.any():
                continue
            if not (c["before"] is not None and c["after"] < c["before"]):
                no.append(f"{what}에서 오차가 줄지 않았습니다 ({c['before'] or 0:.3g} → {c['after']:.3g})")
            elif 3 * c["improved"] < 2 * c["of"]:
                no.append(f"{what} {c['of']}개 중 {c['improved']}개에서만 나아졌습니다 (3분의 2 이상이어야 합니다)")
        self.look_for_patterns(fit.u)

    def look_for_patterns(self, u):
        """Neighbouring errors with the same sign are not noise: something is missing in the model."""
        rows: dict = {}
        for s, arrays in zip(self.fit, self.p.predict([u], self.fit)[0]):
            if arrays is None:
                continue
            for c, a in zip(s.outputs, self.p.shown(u, s, arrays)):
                r = (a - c.values) / c.sigma
                if len(r) > 10 and _rms(r) > 1.5:
                    rows.setdefault(c.key, []).append(float(np.sum(r[1:] * r[:-1]) / np.sum(r * r)))
        found = [k for k, v in rows.items() if np.median(v) > 0.5]
        if found:
            self.warnings.append("규칙적인 오차가 남아 있습니다 (모형에 없는 물리): " + ", ".join(sorted(found)))

    # --- next measurement --------------------------------------------------------------------------------
    def next_experiments(self, fit, verdict, know) -> list:
        """Candidate experiments, ordered by how much they would narrow the values that are not determined."""
        open_ = [j for j, v in enumerate(verdict) if v["verdict"] != "determined"]
        if not open_:
            return []
        p = self.p
        candidates = self.candidates + ([] if self.candidates or not hasattr(self.forward, "module") else
                                        self.forward.module.experiments(self.forward.case, self.fit))
        out = []
        prior = np.array([x.slope(v) / x.prior[1] if x.prior else 0.0 for x, v in zip(p.unknowns, fit.u)])
        size = sum(s.size for s in self.fit)

        def known_with(J, doubt):                 # expected knowledge with one more experiment as good as these
            m = size + len(J)
            return estimate.knowledge(np.vstack([fit.J[:size], J]), np.zeros(m), np.zeros(m), prior, know.wanted, misfit=know.misfit,
                                      doubt=np.vstack([fit.doubt[:size], doubt]), extra=fit.extra)
        now = known_with(*np.zeros((2, 0, self.n)))
        for s in candidates:
            slopes = self.sensitivity(fit.u, s)
            if slopes is None:
                continue
            both = known_with(*slopes)
            solved = [p.unknowns[j].path for j in open_ if both.half[j] <= 1 and verdict[j]["reason"] in ("no_effect", "weak", "correlated")]
            gain = float(np.sum(np.log(np.maximum(now.half[open_], 1) / np.maximum(both.half[open_], 1))))
            if gain > 0.1:
                out.append({"experiment": s.name, "description": s.description or s.name, "determines": solved,
                            "narrows": {p.unknowns[j].path: round(float(now.half[j] / both.half[j]), 2)
                                        for j in open_ if now.half[j] > 1.2 * both.half[j]}, "gain": round(gain, 3)})
        out.sort(key=lambda e: -e["gain"])
        solved = {q for e in out for q in e["determines"]}
        rest = [j for j in open_ if p.unknowns[j].path not in solved]
        if rest:
            why = {"no_effect": "이 값이 결과를 바꾸는 움직임(조건)을 재 주세요", "correlated": "묶인 값들이 서로 다르게 작용하는 움직임(조건)을 재 주세요",
                   "weak": "같은 실험을 더 크게, 더 오래, 더 정확히 재 주세요", "varies": "같은 조건을 여러 번 되풀이해 재 주세요",
                   "several_solutions": "두 답이 서로 다른 결과를 내는 조건을 재 주세요"}
            for j in rest:
                out.append({"experiment": None, "description": f"{p.unknowns[j].path}: {why[verdict[j]['reason']]}", "determines": [], "narrows": {}, "gain": None})
        return out

    def sensitivity(self, u, s):
        """Slopes of a planned experiment and their possible error, or None if it cannot be calculated."""
        def evaluate(us):
            return [None if a[0] is None else np.concatenate([v / c.sigma for c, v in zip(s.outputs, self.p.shown(x, s, a[0]))])
                    for x, a in zip(us, self.p.predict(us, [s]))]
        now = evaluate([u])[0]
        return None if now is None else estimate.checked_jacobian(evaluate, u, now, np.ones(self.n, bool), self.method["step"], np.inf)

    # --- results -----------------------------------------------------------------------------------------
    def table(self, u, verdict, know, use) -> list:
        text = {"determined": "", "group": "다른 값과 묶음으로만 정해집니다", "undetermined": "정해지지 않아 처음 값을 그대로 둡니다"}
        why = {"no_effect": "이 기록에서는 값을 바꿔도 결과가 달라지지 않습니다", "weak": "영향이 측정 잡음에 묻힙니다",
               "varies": "기록마다 다른 값을 가리킵니다", "several_solutions": "똑같이 잘 맞는 다른 값이 있습니다",
               "prior": "기록이 아니라 미리 아는 값(prior)으로 정해졌습니다", "correlated": "", "": ""}
        rows = []
        for j, (x, v) in enumerate(zip(self.p.unknowns, verdict)):
            half = know.half[j] * know.wanted[j]
            ends = sorted((x.x(np.clip(u[j] - half, 0, 1)), x.x(np.clip(u[j] + half, 0, 1))))
            found = x.x(u[j])
            keep = v["verdict"] == "undetermined"
            row = {"path": x.path, "initial": x.initial, "value": x.initial if keep else found, "unit": x.unit,
                   "ci95": None if keep and v["reason"] == "no_effect" else [float(e) for e in ends], "verdict": v["verdict"], "reason": v["reason"],
                   "apply": bool(use[j]) and not x.kind and not self.rejected, "note": " ".join(t for t in (text[v["verdict"]], why[v["reason"]]) if t)}
            if x.kind:
                row["note"] = (row["note"] + " 센서의 값이라 모형에는 넣지 않습니다").strip()
            rows.append(row)
            for p, f in x.also:
                rows.append({**row, "path": p, "initial": x.initial * f, "value": row["value"] * f,
                             "ci95": row["ci95"] and sorted(float(c * f) for c in ends), "tied_to": x.path})
        return rows

    def group_table(self, verdict) -> list:
        sets: dict = {}
        for j, v in enumerate(verdict):
            if v["verdict"] == "group":
                sets.setdefault(v["group"], []).append(self.p.unknowns[j].path)
        return [{"members": m, "note": "이 값들은 함께 바꾸면 결과가 같아 하나씩은 정할 수 없습니다: " + ", ".join(m)} for m in sets.values()]

    def columns_error(self, u, segments) -> dict:
        """RMS error per measured column in its own unit."""
        out: dict = {}
        for s, arrays in zip(segments, self.p.predict([u], segments)[0]):
            if arrays is None:
                continue
            for c, a in zip(s.outputs, self.p.shown(u, s, arrays)):
                out.setdefault((c.key, c.unit), []).append(a - c.values)
        return {k: _rms(np.concatenate(v)) for k, v in out.items()}

    @staticmethod
    def columns_table(before, after) -> list:
        return [{"column": k, "unit": unit, "before": before[k, unit], "after": after.get((k, unit))} for k, unit in before]

    def write_comparison(self, u):
        """Measured and calculated values side by side, for plots."""
        used = self.fit + self.holdout
        rows = self.p.predict([self.p.u0, u], used)
        with (Path(self.p.folder) / "comparison.csv").open("w", encoding="utf-8", newline="") as fh:
            w = csv.writer(fh, lineterminator="\n")
            w.writerow(["segment", "use", "column", "unit", "t", "measured", "before", "after"])
            for s, a, b in zip(used, *rows):
                if a is None or b is None:
                    continue
                for c, x, y in zip(s.outputs, self.p.shown(self.p.u0, s, a), self.p.shown(u, s, b)):
                    for i in range(len(c.values)):
                        w.writerow([s.id, s.use, c.key, c.unit, "" if c.t is None else repr(float(c.times[i])),
                                    *(f"{z:.9g}" for z in (c.values[i], x[i], y[i]))])


def _clean(doc):
    """JSON has no infinity."""
    if isinstance(doc, dict):
        return {k: _clean(v) for k, v in doc.items()}
    if isinstance(doc, list):
        return [_clean(v) for v in doc]
    return None if isinstance(doc, float) and not np.isfinite(doc) else doc


def load_spec(path) -> tuple[dict, Path]:
    p = Path(path)
    try:
        spec = json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError as e:
        raise CaseError(f"{p.name}: JSON 형식 오류 (줄 {e.lineno}): {e.msg}") from e
    if not isinstance(spec, dict) or spec.get("format") != IDENTIFY_FORMAT:
        raise CaseError(f"{p.name}: 역계산 파일이 아닙니다 (format 이 {IDENTIFY_FORMAT} 이어야 합니다)")
    if str(spec.get("format_version", "1.0")).split(".")[0] != "1":
        raise CaseError(f"{p.name}: 지원하지 않는 형식 버전 {spec.get('format_version')}")
    return spec, p.resolve().parent


def _measurement_files(spec: dict, folder: Path) -> list[Path]:
    files = []
    for m in spec.get("measurements") or []:
        found = sorted(glob.glob(str(folder / m), recursive=True)) if any(c in m for c in "*?[") else [str(folder / m)]
        if not found:
            raise CaseError(f"measurements: 맞는 파일이 없습니다: {m}")
        files += [Path(f) for f in found if Path(f) not in files]
    if not files:
        raise CaseError("measurements: 측정 파일을 하나 이상 적어 주세요")
    return files


def describe(path, jobs: int = 1) -> dict:
    """The values that can be identified and the segments, without calculating anything."""
    return describe_spec(*load_spec(path), jobs)


def describe_spec(spec: dict, folder=Path("."), jobs: int = 1) -> dict:
    """The same for a specification that is not (yet) a file; it may still lack its measurements."""
    stages = [name for name, _ in _stages(spec)]
    files = _measurement_files(spec, folder) if spec.get("measurements") else []
    segments, notes, _ = load_measurements(files, spec.get("columns"), spec.get("segments"), spec.get("holdout")) if files else ([], [], "")
    columns = {c.key: {"column": c.key, "quantity": c.quantity, "role": role} for role in ("input", "output") for s in segments for c in getattr(s, role + "s")}
    with tempfile.TemporaryDirectory() as work:
        forward = open_forward(spec.get("forward"), folder, jobs, files, Path(work), _given(spec, segments))
        try:
            return {"stages": stages, "columns": list(columns.values()),
                    "parameters": [{"path": p, "value": v, "unit": unit} for p, (v, unit) in forward.describe().items()],
                    "segments": [{"id": s.id, "record": s.record, "use": s.use, "columns": [c.key for c in s.outputs]}
                                 for s in segments],
                    "unsupported_columns": forward.unsupported, "notes": notes}
        finally:
            forward.close()


def _given(spec: dict, segments) -> list:
    """Measured columns that the specification hands to the model."""
    keys = dict.fromkeys(c.key for s in segments for c in s.inputs)
    return [k for k in keys if override(spec.get("columns"), k).get("role") == "input"]


def _stages(spec: dict) -> list:
    """[(name, specification)] of the stages: what is written outside of them holds for all, and what a stage says
    itself comes on top. Empty if there are none."""
    out, paths = [], []
    for i, s in enumerate(spec.get("stages") or []):
        if not isinstance(s, dict):
            raise CaseError("stages: 단계마다 {\"name\", \"unknowns\", \"columns\", …} 를 적어 주세요")
        name = str(s.get("name") or i + 1)
        if name in [n for n, _ in out]:
            raise CaseError(f"stages: 이름이 같은 단계가 있습니다: {name}")
        one = {**{k: v for k, v in spec.items() if k != "stages"}, **s}
        for k in ("columns", "method"):
            one[k] = {**(spec.get(k) or {}), **(s.get(k) or {})}
        for x in one.get("unknowns") or []:
            paths += [str(x.get("path")), *(a if isinstance(a, str) else str(a.get("path")) for a in x.get("also") or [])]
        out.append((name, one))
    twice = sorted({p for p in paths if paths.count(p) > 1 and not p.startswith("sensor.")})
    if out and twice:
        raise CaseError("stages: 한 값은 한 단계에서만 찾습니다: " + ", ".join(twice))
    return out


def run(path, out_dir, resume: bool = False, jobs: int = 0, on_progress=None, should_stop=None) -> dict:
    """Identify; returns the "physforge.parameters" document, which is also written to out_dir.

    on_progress(dict): {"event": "stage" | "progress" | "done", ...}. Raises Stopped if should_stop() says so
    or the user interrupts; what was calculated stays in out_dir for resume=True.
    """
    started = time.perf_counter()
    report = on_progress or (lambda e: None)
    spec, folder = load_spec(path)
    name, out = str(spec.get("name") or Path(path).stem), Path(out_dir)
    stages = _stages(spec)
    try:
        if stages:
            doc = _run_stages(spec, stages, folder, out, resume, jobs, report, should_stop)
        else:
            doc = _run(spec, folder, out, resume, jobs, report, should_stop)
    except KeyboardInterrupt as e:                  # before or between the calculations
        raise Stopped("멈췄습니다") from e
    doc = {"format": PARAMETERS_FORMAT, "format_version": "1.0", "name": name, "program": f"PhysForge {__version__}",
           **doc, "seconds": round(time.perf_counter() - started, 1)}
    _write_json(out / "parameters.json", doc)
    for folder in (out, *(out / s["folder"] for s in doc.get("stages") or [])):
        shutil.rmtree(folder / "work" / "store", ignore_errors=True)      # only needed to resume
    report({"event": "done", "accepted": doc["accepted"], "status": doc["status"], "file": str(out / "parameters.json")})
    return doc


def _run_stages(spec, stages, folder, out, resume, jobs, report, should_stop) -> dict:
    """One identification after the other, each with its own unknowns and columns; what one has determined is
    held in the next. Every stage is judged on its own records, so one that fails does not spoil the others."""
    held, docs, warnings = {}, [], []
    for name, one in stages:                        # a mistake in the last stage is said now, not after the others
        with tempfile.TemporaryDirectory() as work:
            try:
                _prepare(one, folder, 1, Path(work))[0].close()
            except (ValueError, OSError) as e:
                raise CaseError(f"단계 '{name}': {e}") from e
    if resume and not any((out / f"{i + 1}_{safe_name(name)}" / "work" / "store").is_dir() for i, (name, _) in enumerate(stages)):
        warnings.append("이어 할 계산이 없어 처음부터 계산했습니다")
    for i, (name, one) in enumerate(stages):
        def tell(e, name=name):
            report({**e, "part": name})
        tell({"event": "stage", "stage": "part", "message": f"단계 {i + 1}/{len(stages)}: {name}"})
        one["set"] = {**(spec.get("set") or {}), **held, **(spec["stages"][i].get("set") or {})}
        where = f"{i + 1}_{safe_name(name)}"
        doc = {"name": name, "folder": where, **_run(one, folder, out / where, resume and (out / where / "work" / "store").is_dir(), jobs, tell, should_stop)}
        _write_json(out / where / "parameters.json", {"format": PARAMETERS_FORMAT, "format_version": "1.0", "program": f"PhysForge {__version__}", **doc})
        docs.append(doc)
        held.update({p["path"]: p["value"] for p in doc["parameters"] if p["apply"]})
        if not doc["accepted"] and i + 1 < len(stages):
            warnings.append(f"단계 '{name}' 의 값이 채택되지 않아, 뒤 단계는 그 값을 처음 값으로 두고 계산했습니다")

    def all_of(key):
        return [f"[{d['name']}] {x}" if isinstance(x, str) else {**x, "stage": d["name"]} for d in docs for x in d[key]]
    lines = []
    for d in docs:
        rows = (out / d["folder"] / "comparison.csv").read_text(encoding="utf-8").splitlines()
        lines += ([rows[0] + ",stage"] if not lines else []) + [f"{r},{safe_name(d['name'])}" for r in rows[1:]]
    (out / "comparison.csv").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return {"status": "converged" if all(d["status"] == "converged" for d in docs) else "not_converged",
            "accepted": any(d["accepted"] for d in docs), "rejected_because": all_of("rejected_because"),
            "error": _joined([d["error"] for d in docs], [d["name"] for d in docs]), "columns": all_of("columns"), "parameters": all_of("parameters"),
            "groups": all_of("groups"), "warnings": warnings + all_of("warnings"), "next_experiments": all_of("next_experiments"),
            "stages": [{k: d[k] for k in ("name", "folder", "status", "accepted", "error", "model_jitter", "segments", "method")} for d in docs],
            "calculated_points": sum(d["calculated_points"] for d in docs)}


def _joined(errors, names) -> dict:
    """The errors of the stages in one: the root of the mean of their squares."""
    def mean(values):
        return None if any(v is None for v in values) else _rms(values)
    out = {"unit": errors[0]["unit"], "fit": {k: mean([e["fit"][k] for e in errors]) for k in errors[0]["fit"]}}
    for k in ("holdout", "cross_validation"):
        found = [(e[k], n) for e, n in zip(errors, names) if e.get(k)]
        if found:
            out[k] = {**{x: mean([e[x] for e, _ in found]) for x in ("before", "after")}, **{x: sum(e[x] for e, _ in found) for x in ("improved", "of")},
                      "parts": [{**p, "stage": n} for e, n in found for p in e["parts"]]}
    return out


def _prepare(spec: dict, folder: Path, jobs: int, work: Path):
    """Everything that can be wrong in a specification is found here, before anything is calculated."""
    unknown_keys = set(spec.get("method") or {}) - set(METHOD)
    if unknown_keys:
        raise CaseError(f"method: 모르는 항목입니다: {', '.join(sorted(unknown_keys))}")
    files = _measurement_files(spec, folder)
    segments, notes, digest = load_measurements(files, spec.get("columns"), spec.get("segments"), spec.get("holdout"))
    forward = open_forward(spec.get("forward"), folder, jobs, files, work, _given(spec, segments))
    try:
        own = forward.module.identify_method(forward.case) if hasattr(forward, "module") else {}
        method = {**METHOD, **own, **(spec.get("method") or {})}
        columns = {c.key for s in segments for c in s.outputs}
        unknowns = [read_unknown(x, forward, columns, method["precision"]) for x in spec.get("unknowns") or []]
        if not unknowns:
            raise CaseError("unknowns: 찾을 값을 하나 이상 적어 주세요")
        paths = [p for x in unknowns for p in (x.path, *(a for a, _ in x.also))]
        if len(set(paths)) != len(paths):
            raise CaseError("unknowns: 같은 값이 두 번 나옵니다: " + ", ".join(sorted({p for p in paths if paths.count(p) > 1})))
        fixed = {}
        for p, v in (spec.get("set") or {}).items():
            if forward.value(p) is None:
                raise CaseError(f"set: 모형에 없는 값입니다: {p}")
            fixed[p] = _num(v, f"set: {p}")
    except BaseException:
        forward.close()
        raise
    return forward, segments, notes, digest, method, unknowns, fixed


def _run(spec: dict, folder: Path, out: Path, resume: bool, jobs: int, report, should_stop) -> dict:
    done = False
    work = out / "work"
    work.mkdir(parents=True, exist_ok=True)
    jobs = jobs or int((spec.get("method") or {}).get("jobs") or 0) or min(8, os.cpu_count() or 1)
    forward, segments, warnings, digest, method, unknowns, fixed = _prepare(spec, folder, jobs, work)
    store = problem = None
    try:
        fingerprint = hashlib.sha256(json.dumps([__version__, forward.identity, digest, sorted((x.column, x.lo, x.hi) for x in unknowns if x.kind == "delay"), spec.get("columns")]).encode()).hexdigest()
        store = _Store(work / "store", fingerprint, resume)
        if resume and not store.resumed:
            warnings.append("이어 할 계산이 없거나 기록·모형이 바뀌어 처음부터 계산했습니다")
        scale = method["loss_scale"]
        problem = Problem(unknowns, fixed, segments, forward, store, jobs, np.inf if scale is None else _num(scale, "method.loss_scale"),
                          report, should_stop)
        problem.folder = out
        forward.check(problem.model_parameters(problem.u0), segments)
        doc = _Identification(problem, method, warnings, forward).run()
        done = True
    except (KeyboardInterrupt, Stopped) as e:
        raise Stopped(f"멈췄습니다. 그때까지의 계산 {0 if store is None else len(store)}개가 남아 있어 이어 할 수 있습니다: {out}") from e
    finally:
        forward.close(now=not done)
        if problem:
            problem.close()
        if store is not None:                       # (an empty one counts as false)
            store.close()
    return doc


def _write_json(path: Path, doc: dict):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(doc, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8", newline="\n")
    tmp.replace(path)
