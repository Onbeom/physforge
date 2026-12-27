"""The model whose values are being identified: a PhysForge case, or another program.

A friction, a damping or a motor gain only has a meaning together with the equations of one engine, so
the values must be found with the engine that will use them. Both kinds answer the same call:
run(parameters, segment) -> {column key: (times or None, values)}.
"""
from __future__ import annotations

import copy
import glob
import hashlib
import json
import multiprocessing
import os
import queue
import shutil
import signal
import subprocess
import tempfile
import threading
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from pathlib import Path

import numpy as np

from .case import CaseError, get_path, load_case, set_path, stamp
from .measurement import Segment, _read_csv
from .registry import get_module


class ForwardError(RuntimeError):
    """No result for these values (the calculation diverged, the engine refused them ...)."""


class ForwardClosed(RuntimeError):
    """The calculation was stopped."""


def contents(paths) -> dict:
    """path -> hash of what is in the file, to notice that it was changed."""
    out = {}
    for p in sorted({str(p) for p in paths}):
        with open(p, "rb") as fh:
            out[p] = hashlib.file_digest(fh, "sha256").hexdigest()
    return out


def _named_files(doc) -> list:
    """The files a case refers to (a robot, a shape, a table)."""
    if isinstance(doc, dict):
        doc = list(doc.values())
    if isinstance(doc, list):
        return [p for x in doc for p in _named_files(x)]
    return [doc] if isinstance(doc, str) and len(doc) < 1000 and os.path.isfile(doc) else []


THREADS = ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS")


class BuiltinForward:
    """A case of one of PhysForge's own modules; any number in the case can be a parameter."""

    def __init__(self, spec: dict, folder: Path, jobs: int):
        case = spec.get("case")
        self.case = load_case(folder / case) if isinstance(case, str) else stamp(copy.deepcopy(case or {}))
        self.module = get_module(self.case["physics"])
        self.jobs = jobs
        self.unsupported: list[str] = []
        self.starts_from_measurements = self.module.starts_from_measurements
        self.identity = json.dumps([self.case, contents(_named_files(self.case))], sort_keys=True, ensure_ascii=False)
        self._known = self.module.parameters(self.case)
        self._pool = None
        self._closed = False
        self._set: list[str] = []
        self._lock = threading.Lock()

    def describe(self) -> dict:
        """path -> (value, unit) of what the module suggests as unknowns."""
        return self._known

    def value(self, path: str):
        """(value, unit) of a parameter now, or None if there is no such number."""
        v = get_path(self.case, path)
        known = self._known.get(path)
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return float(v), known[1] if known else ""
        return known

    def check(self, parameters: dict, segments: list[Segment]) -> None:
        for s in segments:
            for i in self.module.validate(self._case(parameters, s)):
                if i.level == "error":
                    raise CaseError(f"{s.id}: {i.message}")

    def _case(self, parameters: dict, segment: Segment) -> dict:
        case = copy.deepcopy(self.case)
        for path, v in {**segment.set, **parameters}.items():
            set_path(case, path, v)
        return case

    def run(self, parameters: dict, segment: Segment) -> dict:
        case = self._case(parameters, segment)
        for last in (False, True):
            pool = self._workers()
            try:
                return pool.submit(_observe, self.case["physics"], case, segment).result()
            except BrokenProcessPool as e:         # a worker died (this calculation or its neighbour)
                with self._lock:
                    if self._pool is pool:
                        self._pool = None
                if self._closed:
                    raise ForwardClosed("멈췄습니다") from e
                if last:
                    raise ForwardError("계산 프로세스가 죽었습니다") from e

    def _workers(self) -> ProcessPoolExecutor:
        with self._lock:
            if self._pool is None:
                # calculations side by side share the processor; otherwise each starts a thread per core
                for name in THREADS:
                    if name not in os.environ:
                        os.environ[name] = str(max(1, (os.cpu_count() or 1) // self.jobs // 2))
                        self._set.append(name)
                # spawn: this process has threads. Ctrl+C is for the main process, which then stops the workers
                self._pool = ProcessPoolExecutor(self.jobs, multiprocessing.get_context("spawn"),
                                                 signal.signal, (signal.SIGINT, signal.SIG_IGN))
            return self._pool

    def close(self, now: bool = False) -> None:
        self._closed = True
        if self._pool is not None:
            workers = list((getattr(self._pool, "_processes", None) or {}).values()) if now else []
            self._pool.shutdown(wait=not now, cancel_futures=True)
            for w in workers:
                w.terminate()
        while self._set:
            os.environ.pop(self._set.pop(), None)


def _observe(physics: str, case: dict, segment: Segment) -> dict:
    try:
        return get_module(physics).observe(case, segment)
    except CaseError:
        raise
    except (ArithmeticError, np.linalg.LinAlgError, RuntimeError) as e:
        raise ForwardError(str(e)) from e


class ExternalForward:
    """Another program, kept running; one JSON document per line on its standard input and output.

    It is started as: command... --measurement FILE [--measurement FILE ...] [--input COLUMN ...]
    (--input: a measured column that is to be given to the model instead of being compared)
    """
    starts_from_measurements = False          # it reads the files itself

    def __init__(self, spec: dict, folder: Path, jobs: int, measurements, work: Path, given=()):
        folder = (folder / str(spec["cwd"])).resolve() if spec.get("cwd") else folder
        command = spec.get("command")
        if isinstance(command, str):
            command = [command]
        if not command or not all(isinstance(c, str) for c in command):
            raise CaseError("forward.command: 실행할 프로그램과 인자를 문자열 목록으로 적어 주세요")
        local = folder / command[0]
        program = str(local.resolve()) if local.is_file() else shutil.which(command[0])
        if program is None:
            raise CaseError(f"forward.command: 프로그램을 찾지 못했습니다: {command[0]}")
        self._args = [program, *command[1:]]
        own = [program, *(p for p in (folder / c for c in command[1:]) if p.is_file())]     # a script, a settings file
        for q in [spec["files"]] if isinstance(spec.get("files"), str) else spec.get("files") or []:
            found = [p for p in glob.glob(str(folder / str(q)), recursive=True) if os.path.isfile(p)]
            if not found:
                raise CaseError(f"forward.files: 맞는 파일이 없습니다: {q}")
            own += found
        for m in measurements:
            self._args += ["--measurement", str(m)]
        for c in given:
            self._args += ["--input", c]
        self.identity = json.dumps([self._args, contents(own)])
        self.jobs = jobs
        self._cwd = str(folder)
        self._timeout = float(spec.get("timeout", 300.0))
        self._work = work
        self._idle: queue.Queue = queue.Queue()
        self._all: list = []
        self._lock = threading.Lock()
        self._closed = False
        self._log = (work / "forward.log").open("ab")
        self._known = {}
        self._started = 1
        try:
            first = self._start()
            answer = first.ask({"op": "describe"}, self._timeout)
            for p in answer.get("parameters") or []:
                self._known[str(p["path"])] = (float(p["value"]), str(p.get("unit", "")))
        except (_WorkerDied, TimeoutError) as e:
            self.close(now=True)
            raise CaseError(f"바깥 계산기가 describe 에 답하지 못했습니다: {e}") from e
        except (CaseError, KeyError, TypeError, ValueError) as e:
            self.close(now=True)
            raise e if isinstance(e, CaseError) else CaseError(f"바깥 계산기의 describe 답을 읽지 못했습니다: {e!r}") from e
        self._idle.put(first)
        self.unsupported = [str(c) for c in first.hello.get("unsupported_columns") or []]

    def _start(self) -> "_Worker":
        w = _Worker(self._args, self._cwd, self._log)
        with self._lock:
            self._all.append(w)
        w.greet(self._timeout)
        return w

    def describe(self) -> dict:
        return self._known

    def value(self, path: str):
        return self._known.get(path)

    def check(self, parameters: dict, segments: list[Segment]) -> None:
        for s in segments:
            if s.set:
                raise CaseError(f"{s.id}: 구간마다 조건을 바꾸는 set 은 내장 계산에서만 됩니다")

    def run(self, parameters: dict, segment: Segment) -> dict:
        with self._lock:
            grow = self._idle.empty() and self._started < self.jobs
            self._started += grow
        worker = self._start() if grow else self._idle.get()
        try:
            if self._closed:
                raise ForwardClosed("멈췄습니다")
            with tempfile.TemporaryDirectory(dir=self._work) as out:
                answer = worker.ask({"parameters": parameters, "segments": [segment.id], "out_dir": out}, self._timeout)
                if not answer.get("ok"):
                    raise ForwardError(str(answer.get("error", "까닭을 알리지 않음")))
                file = (answer.get("series") or {}).get(segment.id)
                if not file:
                    raise ForwardError(f"바깥 계산기의 답에 구간 {segment.id} 의 결과가 없습니다")
                data = _read_csv(Path(self._cwd) / str(file))
            t = data.pop("t", None)
            if t is None:
                raise CaseError("바깥 계산기의 결과 CSV 에 시각 열 't' 가 없습니다")
            return {k: (t, v) for k, v in data.items()}
        except (_WorkerDied, TimeoutError) as e:
            worker.kill()
            if self._closed:
                raise ForwardClosed("멈췄습니다") from e
            worker = self._start()             # these values broke it: the next ones get a fresh process
            raise ForwardError(str(e)) from e
        finally:
            self._idle.put(worker)

    def close(self, now: bool = False) -> None:
        self._closed = True
        with self._lock:
            workers = list(self._all)
        for w in workers:
            w.kill() if now else w.stop()
        self._log.close()


class _WorkerDied(RuntimeError):
    pass


class _Worker:
    def __init__(self, args, cwd, log):
        # its own process group: Ctrl+C reaches PhysForge, which then stops the workers in order
        group = ({"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == "nt"
                 else {"start_new_session": True})
        try:
            self._p = subprocess.Popen(args, cwd=cwd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                       encoding="utf-8", **group)
        except OSError as e:
            raise CaseError(f"바깥 계산기를 실행하지 못했습니다: {args[0]} ({e.strerror})") from e
        self._lines: queue.Queue = queue.Queue()
        self._n = 0
        self.hello: dict = {}
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for line in self._p.stdout:
            self._lines.put(line)
        self._lines.put(None)

    def _line(self, timeout) -> dict:
        try:
            line = self._lines.get(timeout=timeout)
        except queue.Empty:
            raise TimeoutError(f"바깥 계산기가 {timeout:g}초 동안 답하지 않았습니다") from None
        if line is None:
            raise _WorkerDied(f"바깥 계산기가 꺼졌습니다 (종료 코드 {self._p.wait()})")
        try:
            doc = json.loads(line)
        except json.JSONDecodeError:
            doc = None
        if not isinstance(doc, dict):
            raise CaseError(f"바깥 계산기가 JSON 이 아닌 줄을 냈습니다: {line[:200]!r}")
        return doc

    def greet(self, timeout):
        try:
            self.hello = self._line(timeout)
        except (_WorkerDied, TimeoutError) as e:
            self.kill()
            raise CaseError(f"바깥 계산기가 시작하지 못했습니다: {e}. 자세한 말은 forward.log 에 있습니다") from e
        if not self.hello.get("ready"):
            raise CaseError(f"바깥 계산기가 준비되지 않았습니다: {self.hello}")

    def ask(self, request: dict, timeout) -> dict:
        self._n += 1
        try:
            self._p.stdin.write(json.dumps({"id": self._n, **request}, ensure_ascii=False) + "\n")
            self._p.stdin.flush()
        except (OSError, ValueError) as e:
            raise _WorkerDied(f"바깥 계산기가 꺼졌습니다 ({e})") from e
        answer = self._line(timeout)
        if answer.get("id") != self._n:
            raise CaseError(f"바깥 계산기가 다른 요청의 답을 냈습니다 (요청 {self._n}, 답 {answer.get('id')})")
        return answer

    def stop(self):
        try:
            self._p.stdin.close()
            self._p.wait(5)
        except (OSError, subprocess.TimeoutExpired):
            pass
        self.kill()

    def kill(self):
        self._p.kill()                          # nothing happens if it has ended by itself
        self._p.wait()
        self._reader.join(5)                    # it ends with the program's output
        for pipe in (self._p.stdin, self._p.stdout):
            try:
                pipe.close()
            except OSError:
                pass                            # an unsent request of a program that has died


def open_forward(spec: dict, folder: Path, jobs: int, measurements, work: Path, given=()):
    """given: names of measured columns that the model takes as they are."""
    kind = (spec or {}).get("type")
    if kind == "builtin":
        return BuiltinForward(spec, folder, jobs)
    if kind == "external":
        return ExternalForward(spec, folder, jobs, measurements, work, given)
    raise CaseError('forward.type 은 "builtin"(PhysForge 조건 파일) 또는 "external"(바깥 계산기)이어야 합니다')
