"""srf_forward 시험 — 잰 바퀴 각을 입력으로 받기 · 구간마다 다른 지연: python3 test_driven.py <srf_forward 실행 파일>"""
import sys

import numpy as np

from made_robot import ARM, COMMAND, T0, WHEEL, Forward, blank, check, cmd, command, finish, names, read_csv, segments, tmp, write_measurement

program, rng = sys.argv[1], np.random.default_rng(3)

# 잰 바퀴 각을 입력으로: 움직일 때마다 다른 지연 · 다른 모터 이득으로 돈 '실물' 도 바퀴가 그대로 따라 돌고, 몸은 지연 · 이득과 상관없이 같다
late, odd_motor = {"rot": .05, "str": .18, "back": .02, "arc": .33}, {"actuator.wheel_left.kv": .7, "actuator.wheel_right.kv": .7}
slow = cmd.copy()
slow[1:9, 0] += np.repeat(list(late.values()), 2)
f = Forward(program, [write_measurement(tmp / "slow", "slow", [("command.csv", "input", {"t": slow[:, 0], "v": slow[:, 1], "w": slow[:, 2]}, COMMAND), ("joints.csv", None, blank, {**WHEEL, **ARM})], [("all", T0 + .5, T0 + 30.5, "fit")])])
moved = f.run(odd_motor, ["all"], tmp / "moved")["all"]
f.close()
k = np.arange(T0 + .55, T0 + 30.4, 1 / 12.9)
pick = {"t": k, **{c: np.interp(k, moved["t"], moved[c]) + rng.normal(0, d["sigma"], len(k)) for c, d in {**WHEEL, **ARM}.items()}}
def differ(sim, column):  # 구간마다 바퀴 각의 가장 큰 차이 (시작점은 뜻이 없으니 평균을 뺀다)
    out = []
    for n, t0, t1, _ in segments:
        at = (k > t0) & (k < t1)
        e = np.interp(k[at], sim[n]["t"], sim[n][column]) - np.interp(k[at], moved["t"], moved[column])
        out.append(np.abs(e - e.mean()).max())
    return max(out)
current = {"i.left": {"quantity": "motor_current", "target": "wheel_left_joint", "unit": "A", "sigma": .01}}
fourth = write_measurement(tmp / "late", "late", [command, ("joints.csv", None, {**pick, "i.left": k * 0}, {**WHEEL, **ARM, **current})], segments)
f = Forward(program, [fourth], "--input", "q.left", "--input", "late/q.right")
x, y = (f.run(p, names, tmp / "driven") for p in ({}, {"actuator.wheel_left.kv": .5, "command.delay": .3, "actuator.wheel_right.lag": .1}))
f.run({"world.floor.friction": .1}, names[:2], tmp / "other")  # 사이에 다른 값을 물어도
one = {n: f.run({}, [n], tmp / "one")[n] for n in names[::-1]}
gap = max(np.abs(one[n][c] - x[n][c]).max() for n in names for c in ("q.left", "x", "y", "yaw"))
check(gap == 0, f"구간을 거꾸로 하나씩 물어도 한꺼번에 물은 것과 똑같다 (차이 {gap:.0e})")
follow = max(differ(x, c) for c in ("q.left", "q.right"))
check(follow < .01, f"잰 바퀴 각을 그대로 따라 돈다 (가장 큰 차이 {follow * 1e3:.1f} mrad)")
check(all(np.array_equal(x[n]["yaw"], y[n]["yaw"]) for n in names), "그때 몸은 명령 지연 · 모터 이득과 상관없다")
body = differ(x, "yaw")
check(body < .006, f"그 바퀴로 몸이 도는 각이 실물과 같다 (차이 {np.degrees(body):.2f}도)")
steady = lambda n, a, b: float(np.median(x[n]["i.left"][(x[n]["t"] > T0 + a) & (x[n]["t"] < T0 + b)]))
print(f"   왼 바퀴 전류: 회전 {steady('rot', 3, 6):+.3f} A · 직진 {steady('str', 10, 13):+.3f} A · 후진 {steady('back', 17, 19):+.3f} A")
check(steady("rot", 3, 6) < -.01 and steady("str", 10, 13) > .005 and steady("back", 17, 19) < -.005, "바퀴 전류는 도는 쪽으로 드는 힘")
f.close()
spare = write_measurement(tmp / "spare", "spare", [command, ("joints.csv", None, pick, {**WHEEL, **ARM})], [(*s[:3], "ignore") for s in segments])
f = Forward(program, [fourth, spare])
same = f.ask(parameters={}, segments=names[:1], out_dir=str(tmp / "spare_out"))
f.close()
check(same["ok"], "안 쓰는 (ignore) 구간의 이름은 겹쳐도 된다")
few = np.array([T0 + 2.0, T0 + 2.5, T0 + 3.0, T0 + 4.0])  # 잰 바퀴 각이 모자란 구간을 명령대로 돌려 놓고 잰 대로 돌린 척하지 않는다
sparse = write_measurement(tmp / "sparse", "sparse", [("command.csv", "input", {"t": few[:1], "v": [0.0], "w": [0.0]}, COMMAND), ("joints.csv", None, {"t": few, "q.left": few - T0, "q.right": few - T0}, WHEEL)],
                           [("three", T0 + 1.9, T0 + 3.5, "fit"), ("four", T0 + 2.0, T0 + 4.0, "fit"), ("later", T0 + 6, T0 + 7, "candidate")])
f = Forward(program, [sparse], "--input", "q.left", "--input", "q.right")
short, enough, later = (f.ask(parameters={}, segments=[n], out_dir=str(tmp / "sparse_out")) for n in ("three", "four", "later"))
turned = read_csv(enough["series"]["four"])["q.left"] if enough["ok"] else [0, 0]
f.close()
check(not short["ok"] and "바퀴 각" in short["error"] and abs(np.ptp(turned) - 2) < .05 and later["ok"], f"표본이 모자라면 오류, 끝 표본까지 넷이면 잰 대로 ({np.ptp(turned):.3f} rad)")
for bad in (["--input", "x"], ["--input", "q.left"], ["--input", "nope"]):
    f = Forward(program, [fourth], *bad)
    check(not f.hello["ready"] and f.p.wait(10) == 2, f"못 받는 입력은 켜지 않고 끝낸다: {bad[1]}")
f = Forward(program, [fourth], "--free-delay")
answer = f.ask(parameters=odd_motor, segments=names, out_dir=str(tmp / "free"))
f.close()
print("   구간마다 되찾은 지연", {n: round(d, 3) for n, d in answer["delays"].items()}, "참", late)
check(all(abs(answer["delays"][n] - d) < .004 for n, d in late.items()), "구간마다 다른 지연을 되찾는다")
free = {n: read_csv(p) for n, p in answer["series"].items()}
check(differ(free, "q.left") < .01, f"지연을 맞추면 바퀴 각도 맞는다 (가장 큰 차이 {differ(free, 'q.left') * 1e3:.1f} mrad)")
finish()
