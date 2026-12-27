"""srf_forward 를 부르는 가장 작은 쪽 (시험과 예제용). PhysForge 의 바깥 계산기 연결부가 생기면 그것을 쓴다."""
import json
import subprocess
from pathlib import Path

import numpy as np


class Forward:
    def __init__(self, program, measurements, *extra):
        args = [str(program)]
        for m in measurements:
            args += ["--measurement", str(m)]
        self.p = subprocess.Popen(args + list(extra), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.hello = json.loads(self.p.stdout.readline() or '{"ready": false}')
        self.n = 0

    def ask(self, **request):
        self.n += 1
        self.p.stdin.write(json.dumps({"id": self.n, **request}, ensure_ascii=False) + "\n")
        self.p.stdin.flush()
        answer = json.loads(self.p.stdout.readline())
        assert answer["id"] == self.n
        return answer

    def run(self, parameters, segments, out_dir):
        answer = self.ask(parameters=parameters, segments=segments, out_dir=str(out_dir))
        if not answer["ok"]:
            raise RuntimeError(answer["error"])
        return {name: read_csv(path) for name, path in answer["series"].items()}

    def close(self):
        self.p.stdin.close()
        return self.p.wait(10)


def read_csv(path):
    with open(path, encoding="utf-8") as f:
        names = f.readline().strip().split(",")
        data = np.genfromtxt(f, delimiter=",", ndmin=2)
    return {n: data[:, i] for i, n in enumerate(names)}


def write_measurement(folder, name, series, segments):
    """series = [(파일 이름, 역할 또는 None, {열: 배열}, {열: 설명})], segments = [(이름, t0, t1, use)]"""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    out = {"format": "physforge.measurement", "format_version": "1.0", "name": name, "series": [],
           "segments": [{"name": n, "t0": float(a), "t1": float(b), "use": u} for n, a, b, u in segments]}
    for file, role, data, columns in series:
        np.savetxt(folder / file, np.column_stack(list(data.values())), delimiter=",", header=",".join(data), comments="", fmt="%.17g")
        out["series"].append({"file": file, "time": "t", **({"role": role} if role else {}), "columns": columns})
    path = folder / "measurement.json"
    path.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return path
