"""Run many cases in one go.

A batch file (format "physforge.batch") can list case files, define named
variants of a base case, and/or sweep parameters (all combinations):

{
  "format": "physforge.batch", "format_version": "1.0",
  "base_case": "cavity.json",                       # path (relative to the batch file) or inline dict
  "cases":  [{"name": "Re400", "set": {"material.viscosity": 0.0025}}],
  "sweep":  {"boundaries.ymax.velocity[0]": [0.5, 1.0, 2.0]},
  "case_files": ["other_case.json"],
  "output_dir": "batch_results", "jobs": 2
}
"""
from __future__ import annotations

import copy
import csv
import itertools
import json
import time
import traceback
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from .case import CaseError, deep_merge, free_name, load_case, result_name, safe_name, set_path, stamp
from .registry import get_module

BATCH_FORMAT = "physforge.batch"


def _fmt_value(v) -> str:
    if isinstance(v, float):
        return f"{v:g}"
    return str(v)


def expand_batch(spec: dict, base_dir: Path | None = None) -> list[tuple[str, dict]]:
    base_dir = Path(base_dir or ".")
    if spec.get("format", BATCH_FORMAT) != BATCH_FORMAT:
        raise CaseError("배치 파일이 아닙니다 (format)")
    out: list[tuple[str, dict]] = []
    base = spec.get("base_case")
    if isinstance(base, str):
        base = load_case(base_dir / base)
    elif isinstance(base, dict):
        base = stamp(copy.deepcopy(base))
    for f in spec.get("case_files", []) or []:
        c = load_case(base_dir / f)
        out.append((c.get("name") or Path(f).stem, c))
    for item in spec.get("cases", []) or []:
        if base is None:
            raise CaseError("'cases'를 쓰려면 base_case가 필요합니다")
        c = copy.deepcopy(base)
        if "case" in item:
            c = deep_merge(c, item["case"])
        for path, val in (item.get("set") or {}).items():
            set_path(c, path, val)
        name = item.get("name") or f"{base.get('name', 'case')}_{len(out) + 1}"
        c["name"] = name
        out.append((name, c))
    sweep = spec.get("sweep") or {}
    if sweep:
        if base is None:
            raise CaseError("'sweep'을 쓰려면 base_case가 필요합니다")
        keys = list(sweep.keys())
        for combo in itertools.product(*[sweep[k] for k in keys]):
            c = copy.deepcopy(base)
            parts = []
            for k, v in zip(keys, combo):
                set_path(c, k, v)
                short = k.split(".")[-1].replace("[", "").replace("]", "")
                parts.append(f"{short}={_fmt_value(v)}")
            name = safe_name(f"{base.get('name', 'case')}_" + "_".join(parts))
            c["name"] = name
            out.append((name, c))
    if not out and base is not None:
        out.append((base.get("name", "case"), base))
    return separate_names(out)


def separate_names(cases: list[tuple[str, dict]]) -> list[tuple[str, dict]]:
    """Rename cases whose results would be written to the same files."""
    out: list[tuple[str, dict]] = []
    for name, case in cases:
        free = free_name(result_name(name, case), (n for n, _ in out))
        out.append((free, case if free == name else dict(case, name=free)))
    return out


def run_one(name: str, case: dict, out_dir: str, formats=("json", "csv"), progress=None, should_stop=None) -> dict:
    t0 = time.perf_counter()
    rec = {"name": name, "status": "failed", "iterations": 0, "converged": False, "elapsed_s": 0.0,
           "files": [], "message": ""}
    try:
        mod = get_module(case.get("physics", "cfd"))
        errors = [i for i in mod.validate(case) if i.level == "error"]
        if errors:
            rec["message"] = "; ".join(i.message for i in errors)
            return rec
        res = mod.solve(case, monitor=progress, should_stop=should_stop)
        files = mod.export(case, res, out_dir, formats=formats, name=name)
        summ = mod.summarize(case, res)
        rec.update({
            "status": "converged" if res.converged else ("diverged" if res.diverged else
                                                          ("stopped" if res.stopped else "not_converged")),
            "iterations": res.iterations, "converged": bool(res.converged),
            "files": [str(f) for f in files], "summary": summ,
        })
    except Exception as e:  # keep going with the other cases
        rec["message"] = f"{type(e).__name__}: {e}"
        rec["traceback"] = traceback.format_exc()
    rec["elapsed_s"] = round(time.perf_counter() - t0, 3)
    return rec


def _run_one_star(args):
    return run_one(*args)


def run_batch(cases: list[tuple[str, dict]], out_dir, jobs: int = 1, formats=("json", "csv"),
              on_done=None, on_progress=None, should_stop=None) -> list[dict]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cases = separate_names(cases)
    results = []
    if jobs <= 1:
        for idx, (name, case) in enumerate(cases):
            if should_stop and should_stop():
                break
            prog = (lambda it, rec, _i=idx, _n=name: on_progress(_i, _n, it, rec)) if on_progress else None
            r = run_one(name, case, str(out), formats, prog, should_stop)
            results.append(r)
            if on_done:
                on_done(idx, r)
    else:
        with ProcessPoolExecutor(max_workers=jobs) as ex:
            futs = {ex.submit(_run_one_star, (n, c, str(out), formats)): i for i, (n, c) in enumerate(cases)}
            tmp = {}
            for f in as_completed(futs):
                i = futs[f]
                r = f.result()
                tmp[i] = r
                if on_done:
                    on_done(i, r)
            results = [tmp[i] for i in sorted(tmp)]
    write_summary(results, out)
    return results


def write_summary(results: list[dict], out: Path):
    (out / "batch_summary.json").write_text(json.dumps(
        {"format": "physforge.batch_summary", "format_version": "1.0", "runs": results},
        indent=2, ensure_ascii=False, default=str), encoding="utf-8", newline="\n")
    with (out / "batch_summary.csv").open("w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh, lineterminator="\n")
        rest = [_other_numbers(r.get("summary") or {}) for r in results]
        names = list(dict.fromkeys(k for one in rest for k in one))
        w.writerow(["name", "status", "iterations", "elapsed_s", "max_speed", "pressure_drop", "message", *names])
        for r, one in zip(results, rest):
            s = r.get("summary") or {}
            w.writerow([r["name"], r["status"], r["iterations"], r["elapsed_s"], s.get("max_speed", ""), s.get("pressure_drop", ""),
                        r.get("message") or s.get("message") or "", *(one.get(k, "") for k in names)])


def _other_numbers(s: dict) -> dict:
    """The columns that only a structure or a motion has."""
    out = {k: s[k] for k in ("max_displacement", "max_von_mises") if k in s}
    out.update({f"frequency_{i + 1}": f for i, f in enumerate(s.get("frequencies") or [])})
    out.update({f"final.{k}": v for k, v in (s.get("final") or {}).items()})
    return out
