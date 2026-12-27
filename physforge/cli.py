"""Command-line interface: the engine runs here without any GUI.

  python main.py run CASE.json [-o OUT] [--formats json,csv]
  python main.py batch FILE [FILE ...] [-o OUT] [-j JOBS]
  python main.py validate CASE.json
  python main.py new TEMPLATE [-o CASE.json]
  python main.py templates
  python main.py modules
  python main.py identify FILE.json [-o OUT] [--resume] [--describe] [--progress text|jsonl]
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from pathlib import Path

from . import APP_NAME, __version__
from .core.batch import BATCH_FORMAT, expand_batch, run_batch
from .core.case import CaseError, load_case, save_case
from .core.registry import all_modules, get_module

COMMANDS = ("run", "batch", "validate", "new", "templates", "modules", "identify", "cfx-import", "cfx-results", "cfx-export")


def _utf8():
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass


def _formats(s: str):
    f = tuple(x.strip().lower() for x in s.split(",") if x.strip())
    bad = [x for x in f if x not in ("json", "csv", "vtu")]
    if bad:
        raise SystemExit(f"지원하지 않는 형식: {', '.join(bad)} (json, csv, 구조는 vtu 도 가능)")
    return f


def cmd_run(a) -> int:
    case = load_case(a.case)
    if a.max_iter:
        case.setdefault("solver", {})["max_iterations"] = a.max_iter
    mod = get_module(case.get("physics", "cfd"))
    issues = mod.validate(case)
    for i in issues:
        print(f"[{i.level}] ({i.stage}) {i.message}")
    if any(i.level == "error" for i in issues):
        return 2
    names = mod.residual_names(case)
    t0 = time.perf_counter()

    def monitor(it, rec):
        if a.quiet:
            return
        if "step" in rec:
            print(f"{rec['step']} 계산 중", flush=True)
        elif it == 1 or it % a.every == 0:
            print(f"{it:6d}  " + "  ".join(f"{n}={rec.get(n, 0):.3e}" for n in names), flush=True)

    res = mod.solve(case, monitor=monitor)
    state = ("수렴" if case.get("physics", "cfd") == "cfd" else "끝") if res.converged else ("발산" if res.diverged else "미수렴(최대 반복 도달)")
    print(f"{state}: {res.iterations}회 반복, {time.perf_counter() - t0:.1f}초")
    out = Path(a.output or (Path(a.case).parent / "results"))
    files = mod.export(case, res, out, **({"formats": _formats(a.formats)} if a.formats else {}))
    for f in files:
        print(f"저장: {f}")
    summ = mod.summarize(case, res)
    print(json.dumps({k: summ[k] for k in ("max_speed", "pressure_drop", "mass_flow", "message", "messages", "max_displacement", "max_von_mises", "frequencies", "final")
                      if summ.get(k) not in (None, "", [])}, ensure_ascii=False, indent=1))
    return 0 if res.converged else 1


def cmd_batch(a) -> int:
    cases = []
    out_dir = a.output
    jobs = a.jobs
    for f in a.files:
        p = Path(f)
        data = json.loads(p.read_text(encoding="utf-8"))
        if data.get("format") == BATCH_FORMAT:
            cases += expand_batch(data, p.parent)
            out_dir = out_dir or (str(p.parent / data["output_dir"]) if data.get("output_dir") else None)
            jobs = jobs or int(data.get("jobs", 1))
        else:
            c = load_case(p)
            cases.append((c.get("name") or p.stem, c))
    out_dir = out_dir or "batch_results"
    jobs = jobs or 1
    print(f"{len(cases)}개 조건을 계산합니다 (동시 {jobs}개) → {out_dir}")

    def done(i, r):
        print(f"[{i + 1}/{len(cases)}] {r['name']}: {r['status']} ({r['iterations']}회, {r['elapsed_s']}초) {r.get('message', '')}",
              flush=True)

    results = run_batch(cases, out_dir, jobs=jobs, formats=_formats(a.formats), on_done=done)
    ok = sum(1 for r in results if r["status"] == "converged")
    print(f"완료: {ok}/{len(results)} 수렴. 요약: {Path(out_dir) / 'batch_summary.csv'}")
    return 0 if ok == len(results) else 1


def cmd_validate(a) -> int:
    case = load_case(a.case)
    issues = get_module(case.get("physics", "cfd")).validate(case)
    if not issues:
        print("문제 없음")
    for i in issues:
        print(f"[{i.level}] ({i.stage}) {i.message}")
    return 2 if any(i.level == "error" for i in issues) else 0


def cmd_new(a) -> int:
    mod = get_module(a.physics)
    t = mod.templates()
    if a.template not in t:
        print("템플릿: " + ", ".join(t))
        return 2
    path = Path(a.output or f"{a.template}.json")
    save_case(t[a.template][1], path)
    print(f"저장: {path}")
    return 0


def cmd_templates(a) -> int:
    for m in all_modules():
        if not m.available:
            continue
        for k, (label, case) in m.templates().items():
            print(f"{m.key:6s} {k:20s} {label}")
    return 0


def cmd_identify(a) -> int:
    """0: accepted, 1: not finished, 2: wrong input, 3: finished but not accepted."""
    from .core import identify
    if a.describe:
        print(json.dumps(identify.describe(a.file), indent=1, ensure_ascii=False))
        return 0
    out = Path(a.output or Path(a.file).parent / "identify_results")
    last = [0.0]

    def show(e):
        if a.progress == "jsonl":
            print(json.dumps(e, ensure_ascii=False), flush=True)
        elif e["event"] == "stage":
            print(e["message"], flush=True)
        elif e["event"] == "progress" and e.get("error") is not None and time.monotonic() - last[0] > 1:
            last[0] = time.monotonic()
            part = f"{100 * e['fraction']:.0f}%  " if e.get("fraction") is not None else ""
            print(f"  {e['part'] + ': ' if 'part' in e else ''}{part}계산 {e['points']}번, 남은 오차 {e['error']:.4g} (잡음의 배수)", flush=True)

    # Ctrl+C, and SIGTERM from a service or a window, leave a resumable state. A shell or program that
    # starts us in the background may have had SIGINT ignored, so it is set here explicitly.
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.default_int_handler)
    try:
        doc = identify.run(a.file, out, resume=a.resume, jobs=a.jobs, on_progress=show)
    except identify.Stopped as e:
        show({"event": "stopped", "message": str(e)}) if a.progress == "jsonl" else print(e, file=sys.stderr)
        return 1
    if a.progress == "text":
        word = {"determined": "정해짐", "group": "묶음으로만", "undetermined": "안 정해짐"}
        for p in doc["parameters"]:
            ci = f"[{p['ci95'][0]:.4g}, {p['ci95'][1]:.4g}]" if p["ci95"] else ""
            print(f"{'[' + p['stage'] + '] ' if 'stage' in p else ''}{p['path']}: {p['initial']:.5g} → {p['value']:.5g} {p['unit']} {ci} {word[p['verdict']]} {p['note']}")
        for w in doc["warnings"]:
            print("주의: " + w)
        for n in doc["next_experiments"]:
            print("다음 측정: " + n["description"] + (f" → {', '.join(n['determines'])} 이(가) 정해짐" if n["determines"] else ""))
        for s in doc.get("stages") or []:
            print(f"단계 {s['name']}: " + ("채택" if s["accepted"] else "채택 안 함"))
        if doc["accepted"]:
            print("채택: 떼어 둔 기록에서도 나아졌습니다" + (" (채택된 단계의 값만)" if doc["rejected_because"] else ""))
        if doc["rejected_because"]:
            print("채택 안 함: " + " / ".join(doc["rejected_because"]))
        print(f"저장: {out / 'parameters.json'}")
    return 0 if doc["accepted"] else 1 if doc["status"] != "converged" else 3


def cmd_modules(a) -> int:
    for m in all_modules():
        state = "사용 가능" if m.available else "설치 필요"
        print(f"{m.key:11s} {m.title:18s} [{state}] {m.summary}")
    return 0


def cmd_cfx_import(a) -> int:
    from .interop import cfx
    case, notes = cfx.ccl_to_case(cfx.parse_ccl(cfx.ccl_text_from_file(a.file)), name=Path(a.file).stem)
    out = Path(a.output or Path(a.file).with_suffix(".json"))
    save_case(case, out)
    for n in notes:
        print("- " + n)
    print(f"저장: {out}")
    return 0


def cmd_cfx_results(a) -> int:
    from .interop import cfx
    cells = [int(v) for v in a.cells.split(",")] if a.cells else None
    case, res, notes = cfx.import_results(a.file, cells=cells)
    for n in notes:
        print("- " + n)
    for f in get_module("cfd").export(case, res, a.output):
        print(f"저장: {f}")
    return 0


def cmd_cfx_export(a) -> int:
    from .interop import cfx
    case = load_case(a.case)
    out = Path(a.output or Path(a.case).with_suffix(".ccl"))
    out.write_text(cfx.case_to_ccl(case), encoding="utf-8")
    print(f"저장: {out}")
    return 0


def build_parser():
    p = argparse.ArgumentParser(prog="physforge", description=f"{APP_NAME} {__version__} 계산 엔진 (GUI 없이 실행)")
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="조건 파일 하나를 계산하고 결과를 내보냅니다")
    r.add_argument("case")
    r.add_argument("-o", "--output", help="결과 폴더 (기본: 조건 파일 옆 results)")
    r.add_argument("--formats", help="json,csv (구조는 vtu 도). 빼면 조건 파일의 output.formats")
    r.add_argument("--max-iter", type=int, default=0)
    r.add_argument("--every", type=int, default=50, help="잔차 출력 간격")
    r.add_argument("-q", "--quiet", action="store_true")
    r.set_defaults(func=cmd_run)
    b = sub.add_parser("batch", help="여러 조건(조건 파일들 또는 배치 파일)을 한 번에 계산합니다")
    b.add_argument("files", nargs="+")
    b.add_argument("-o", "--output")
    b.add_argument("-j", "--jobs", type=int, default=0)
    b.add_argument("--formats", default="json,csv")
    b.set_defaults(func=cmd_batch)
    v = sub.add_parser("validate", help="조건 파일을 검사합니다")
    v.add_argument("case")
    v.set_defaults(func=cmd_validate)
    n = sub.add_parser("new", help="예제 조건 파일을 만듭니다")
    n.add_argument("template")
    n.add_argument("-o", "--output")
    n.add_argument("--physics", default="cfd")
    n.set_defaults(func=cmd_new)
    sub.add_parser("templates", help="예제 목록").set_defaults(func=cmd_templates)
    sub.add_parser("modules", help="물리 모듈 목록").set_defaults(func=cmd_modules)
    d = sub.add_parser("identify", help="측정과 맞도록 모형의 값을 찾습니다 (역계산)")
    d.add_argument("file", help="physforge.identify 파일")
    d.add_argument("-o", "--output", help="결과 폴더 (기본: 파일 옆 identify_results)")
    d.add_argument("-j", "--jobs", type=int, default=0, help="동시에 계산할 수")
    d.add_argument("--resume", action="store_true", help="멈춘 계산을 이어서 합니다")
    d.add_argument("--describe", action="store_true", help="계산하지 않고 찾을 수 있는 값과 구간만 보여 줍니다 (JSON)")
    d.add_argument("--progress", choices=("text", "jsonl"), default="text")
    d.set_defaults(func=cmd_identify)
    ci = sub.add_parser("cfx-import", help="CFX 설정(.out .ccl .def .res)을 조건 파일로 바꿉니다")
    ci.add_argument("file")
    ci.add_argument("-o", "--output", help="조건 파일 (기본: 같은 이름 .json)")
    ci.set_defaults(func=cmd_cfx_import)
    cr = sub.add_parser("cfx-results", help="CFX 결과(.res)를 PhysForge 결과 형식(JSON/CSV)으로 바꿉니다")
    cr.add_argument("file")
    cr.add_argument("-o", "--output", default="cfx_results")
    cr.add_argument("--cells", help="격자 셀 수, 예: 400,280")
    cr.set_defaults(func=cmd_cfx_results)
    ce = sub.add_parser("cfx-export", help="조건 파일을 CFX-Pre 용 CCL 로 내보냅니다")
    ce.add_argument("case")
    ce.add_argument("-o", "--output")
    ce.set_defaults(func=cmd_cfx_export)
    return p


def main(argv=None) -> int:
    _utf8()
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except (CaseError, KeyError, ValueError, FileNotFoundError, OSError) as e:
        print(f"오류: {e}", file=sys.stderr)
        return 2
