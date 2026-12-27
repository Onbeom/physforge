"""시험용 가짜 PhysForge: 명령줄 · 진행 알림 · 결과 파일의 모양만 진짜와 같다 (진짜와의 연결은 사람이 화면에서 본다)

  이름이 slow 로 시작하는 설정은 멈추라고 할 때까지 돌고, 이어 하면 (--resume) 끝난다
  deaf 는 출력을 닫고 버틴다, orphan 은 자식을 남기고 끝난다. broken 은 까닭을 표준 오류에 남기고 2, rejected 는 채택하지 않고 3, stubborn 은 멈추라는 말을 듣지 않는다
"""
import json
import os
import signal
import sys
import time

if "--help" in sys.argv:
    print("PhysForge entry point.\n\nPhysForge 9.8.7 계산 엔진")
    sys.exit(0)

path, folder = sys.argv[2], sys.argv[sys.argv.index("-o") + 1]
spec = json.load(open(path))
kind = spec["name"]
say = lambda **event: print(json.dumps(event, ensure_ascii=False), flush=True)
json.dump({"argv": sys.argv[1:], "pythonpath": os.environ.get("PYTHONPATH"), "group": os.getpgrp() == os.getpid(),
           "open": sorted(int(n) for n in os.listdir("/proc/self/fd"))}, open(folder + "/seen.json", "w"))

if kind == "deaf":  # 출력을 닫고, 멈추라는 말도 안 듣는다
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.SIG_IGN)
    os.close(1)
    while True:
        time.sleep(0.05)
if kind == "orphan" and os.fork() == 0:  # 제 자식이 출력을 쥔 채 남는다
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    open(folder + "/orphan", "w").write(str(os.getpid()))
    while True:
        time.sleep(0.05)

stop = []
for s in (signal.SIGINT, signal.SIGTERM):
    signal.signal(s, lambda *_: stop.append(1))
say(event="stage", stage="fit", message="맞추는 중", part="몸")
if kind == "broken":
    print("앞의 말\n오류: 기록의 열이 없다: wheel_left_joint\n", file=sys.stderr)
    sys.exit(2)
for i in range(4):
    say(event="progress", stage="fit", points=10 * (i + 1), error=8.0 / (i + 1), fraction=(i + 1) / 4, part="몸" if i < 2 else "모터")
while kind == "stubborn" or (kind == "slow" and "--resume" not in sys.argv):
    if stop and kind == "slow":
        say(event="stopped", message="멈췄다")
        sys.exit(1)
    time.sleep(0.02)

accepted = kind != "rejected"
value = float(spec.get("result", 0.6))
json.dump({"format": "physforge.parameters", "format_version": "1.0", "name": kind, "status": "done", "accepted": accepted,
           "rejected_because": [] if accepted else ["확인용 기록에서 나아지지 않았다"], "groups": [], "warnings": [], "next_experiments": [],
           "parameters": [{"path": "geom.a.friction", "initial": 1.0, "value": value, "unit": "", "ci95": [value - 0.05, value + 0.05], "verdict": "determined", "apply": accepted},
                          {"path": "geom.a.radius", "initial": 1.0, "value": 2.0, "unit": "m", "ci95": None, "verdict": "undetermined", "apply": False}]},
          open(folder + "/parameters.json", "w"), ensure_ascii=False)
with open(folder + "/comparison.csv", "w") as f:
    f.write("segment,use,column,unit,t,measured,before,after,stage\n")
    for segment, use in (("run1/a", "fit"), ("run2/b", "holdout")):
        for column, unit in (("x", "m"), ("q", "rad")):
            for stage in (("몸", "모터") if column == "q" else ("몸",)):
                for t in range(3):
                    f.write(f"{segment},{use},{column},{unit},{t * 0.1},{t},{'nan' if t == 1 else t + 1},{t + (0.5 if stage == '모터' else 0.25)},{stage}\n")
say(event="done", accepted=accepted, status="done", file=folder + "/parameters.json")
sys.exit(0 if accepted else 3)
