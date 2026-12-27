"""srf_forward 시험: python3 test_forward.py <srf_forward 실행 파일> <test_parameters 실행 파일>
1) 약속대로 답하는지  2) 물리가 말이 되는지  3) 답을 아는 '실물' (값을 틀어 놓은 시뮬) 에서 값을 되찾고 떼어 둔 구간이 나아지는지  4) 결과 파일을 시뮬에 넣기"""
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from made_robot import ARM, CURRENT, T0, WHEEL, Forward, check, command, finish, first, names, pose, segments, t, tmp, write_measurement

program = sys.argv[1]

f = Forward(program, [first])
check(f.hello["ready"] and [s["name"] for s in f.hello["segments"]] == names and f.hello["unsupported_columns"] == ["first/strange"], "인사: 구간 목록과 못 만드는 열")
table = {p["path"]: p["value"] for p in f.ask(op="describe")["parameters"]}
check(table["joint.wheel_left_joint.damping"] == 0.05 and "command.delay" in table and len(table) > 50, f"찾을 수 있는 값 목록 ({len(table)}개)")
check(not f.ask(parameters={"joint.nope.damping": 1}, segments=["rot"], out_dir=str(tmp / "e"))["ok"], "모르는 값은 오류로 답하고 계속 산다")
check(not f.ask(parameters={}, segments=["nope"], out_dir=str(tmp / "e"))["ok"], "모르는 구간은 오류")
a, b = (f.run({}, names, tmp / d) for d in ("a", "b"))
check(all(np.array_equal(a[n][k], b[n][k]) for n in names for k in a[n]), "같은 값이면 결과가 똑같다")
changed = f.run({"geom.wheel_left_link.radius": .03, "world.floor.friction": .1, "command.delay": .2, "actuator.wheel_left.lag": .1}, names, tmp / "c")
b = f.run({}, names, tmp / "b")
check(all(np.array_equal(a[n][k], b[n][k]) for n in names for k in a[n]) and not np.array_equal(a["rot"]["yaw"], changed["rot"]["yaw"]), "앞 요청의 값이 남지 않는다")
r, s = a["rot"], a["str"]
check(abs(r["t"][0] - segments[0][1]) < 1e-6 and abs(r["t"][-1] - segments[0][2]) < 0.011 and list(r)[1:] == [*WHEEL, *ARM], "시각과 열 이름이 측정 파일과 같다")
wheel, body = np.ptp(r["q.right"] - r["q.left"]) * .033 / .288, np.ptp(r["yaw"])
check(0.93 < wheel / 1.5 < 1.0 and 0.9 < body / wheel < 1.0, f"제자리 회전: 바퀴 {np.degrees(wheel):.1f}도, 몸 {np.degrees(body):.1f}도")
check(0.93 < (s["x"][-1] - s["x"][0]) / 0.5 < 1.0 and np.ptp(s["y"]) < 0.02 and np.ptp(s["yaw"]) < 0.05, f"직진 0.5 m: {s['x'][-1] - s['x'][0]:.3f} m (구간 첫 방향 기준)")
check(max(abs(r["q.joint2"] - pose[1])) < 0.1, "팔이 실측 자세에서 시작한다")
goal = ("goal.csv", "input", {"t": np.array([T0]), **{f"goal.joint{i + 1}": np.array([pose[i]]) for i in range(4)}}, {f"goal.joint{i}": {"quantity": "joint_position_command", "target": f"joint{i}", "unit": "rad"} for i in range(1, 5)})
empty = {"t": t, **{k: np.full(len(t), np.nan) for k in [*WHEEL, *ARM]}}
c = Forward(program, [write_measurement(tmp / "candidate", "candidate", [command, goal, ("joints.csv", None, empty, {**WHEEL, **ARM})], [(n, t0, t1, "candidate") for n, t0, t1, _ in segments])])
planned = c.run({}, ["rot"], tmp / "p")["rot"]
check(c.close() == 0 and list(planned) == list(r) and all(np.isfinite(v).all() for v in planned.values()) and abs(np.ptp(planned["yaw"]) - np.ptp(r["yaw"])) < .01 and max(abs(planned["q.joint2"] - pose[1])) < .1, "아직 안 잰 후보 실험도 같은 움직임을 낸다")
late = f.run({"command.delay": 0.2}, ["rot"], tmp / "c")["rot"]
rise = lambda q: q["t"][np.argmax(np.abs(q["dq.left"]) > 0.5)]
check(abs(rise(late) - rise(r) - 0.2) < 0.015, "명령 지연")
check(f.close() == 0, "입력이 끝나면 정상 종료")

# 답을 아는 '실물': 값을 틀어 놓은 시뮬 + 잡음, 12.9 Hz
rng = np.random.default_rng(3)
truth = {"geom.wheel_left_link.radius": .0324, "geom.wheel_right_link.radius": .0324, "body.wheel_left_link.pos_y": .1485, "body.wheel_right_link.pos_y": -.1485,
         "actuator.wheel_left.kv": 1.2, "actuator.wheel_right.kv": 1.2}
f = Forward(program, [first])
if not all(p in table for p in truth):
    print("실패 값 이름:", [p for p in truth if p not in table])
    sys.exit(1)
real = []
for n, sim in f.run(truth, names, tmp / "truth").items():
    k = np.arange(sim["t"][0] + .02, sim["t"][-1], 1 / 12.9)
    real.append({"t": k, **{c: np.interp(k, sim["t"], sim[c]) + rng.normal(0, d["sigma"], len(k)) for c, d in {**WHEEL, **ARM}.items()}})
f.close()
gap = [n for n in range(len(real) - 1) if real[n]["t"][-1] >= real[n + 1]["t"][0]]
for n in gap:  # 구간이 맞닿으면 겹친 표본을 뺀다
    keep = real[n]["t"] < real[n + 1]["t"][0]
    real[n] = {c: v[keep] for c, v in real[n].items()}
second = write_measurement(tmp / "real", "real", [command, ("joints.csv", None, {c: np.concatenate([q[c] for q in real]) for c in real[0]}, {**WHEEL, **ARM})], segments)
workers = [Forward(program, [second]) for _ in range(4)]  # 여러 개를 띄워 동시에 계산한다


def parameters(u):
    return {"geom.wheel_left_link.radius": u[0], "geom.wheel_right_link.radius": u[0], "body.wheel_left_link.pos_y": u[1] / 2, "body.wheel_right_link.pos_y": -u[1] / 2,
            "actuator.wheel_left.kv": u[2], "actuator.wheel_right.kv": u[2]}


def residual(u, which):
    worker = workers.pop()
    sim, out = worker.run(parameters(u), which, tmp / f"fit_{id(worker)}"), []
    workers.append(worker)
    for n in which:
        m = real[names.index(n)]
        out += [(np.interp(m["t"], sim[n]["t"], sim[n][c]) - m[c]) / d["sigma"] for c, d in WHEEL.items()]
    return np.concatenate(out)


rms = lambda e: float(np.sqrt(np.mean(e ** 2)))
scale, start, fit = np.array([.001, .01, .5]), np.array([.033, .288, 2.0]), ["rot", "str", "back"]
before = rms(residual(start, fit)), rms(residual(start, ["arc"]))
# 접촉 때문에 오차 면이 잘게 거칠다 → 미분 간격을 넓게 시작해 줄인다. 시험용 대역이다 (진짜 역계산은 PhysForge 몫)
z = np.zeros(3)
with ThreadPoolExecutor(len(workers)) as pool:
    at_points = lambda points: list(pool.map(lambda q: residual(start + q * scale, fit), points))
    for step in (.4, .2, .1, .1, .05, .05):
        e, *side = at_points([z, *(z + step * d for d in np.eye(3)), *(z - step * d for d in np.eye(3))])
        J = np.column_stack([(side[i] - side[i + 3]) / (2 * step) for i in range(3)])
        move = np.linalg.lstsq(J, -e, rcond=None)[0]
        tries = [np.clip(z + k * move, -3.5, 4) for k in (1, .5, .25)]
        z = min([(rms(e), 0, z)] + [(rms(r), i + 1, q) for i, (r, q) in enumerate(zip(at_points(tries), tries))])[2]
u = start + z * scale
after = rms(residual(u, fit)), rms(residual(u, ["arc"]))
print(f"   반지름 {u[0]:.5f} (참 .0324), 간격 {u[1]:.4f} (참 .2970), 모터 이득 {u[2]:.3f} (참 1.2)")
print(f"   참값에서의 오차 {rms(residual(np.array([.0324, .297, 1.2]), fit)):.2f}")
print(f"   맞춘 구간 오차 {before[0]:.1f} → {after[0]:.2f}, 떼어 둔 구간 {before[1]:.1f} → {after[1]:.2f} (잡음 = 1)")
true = np.array([.0324, .297, 1.2])  # 접촉이 거칠어 이 대역으로는 끝까지 못 좁힌다 → 처음 틀린 양의 1/4 아래면 된다
check((np.abs(u - true) < np.abs(start - true) / 4).all(), "세 값이 모두 참값 쪽으로 (남은 차이가 처음의 1/4 아래)")
check(after[0] < 1.1 and after[1] < 1.2, "떼어 둔 구간도 잡음 크기까지 준다")
[w.close() for w in workers]
result = tmp / "parameters.json"
result.write_text(json.dumps({"format": "physforge.parameters", "format_version": "1.0", "accepted": True, "parameters": [
    {"path": p, "initial": table[p], "value": float(v), "verdict": "determined", "apply": True} for p, v in parameters(u).items()]}, ensure_ascii=False), encoding="utf-8")
applied = subprocess.run([sys.argv[2], str(result)], capture_output=True, text=True).stdout
print("   " + applied.strip().replace("\n", "\n   "))
check(applied.startswith("넣음 6개") and "알림" not in applied, "찾은 값을 결과 파일로 시뮬에 넣는다")

# 모르는 축의 명령을 앞으로 가라는 말로 듣지 않는다. 직선 관절의 힘 (N) 을 토크 · 전류라고 하지 않는다. 거꾸로 된 구간은 시작할 때 알린다
side = {"v": {"quantity": "body_velocity_command", "axis": "y", "unit": "m/s"}}
still = {"t": np.arange(T0, T0 + 5, .1), "q": np.zeros(50), "i": np.zeros(50)}
odd = {"q": {"quantity": "joint_position", "target": "wheel_left_joint", "unit": "rad", "sigma": .01}, "i": {"quantity": "motor_current", "target": "gripper_left_joint", "unit": "A", "sigma": .01}}
odd_file = lambda name, t0, t1: write_measurement(tmp / name, name, [("command.csv", "input", {"t": [T0 + 1], "v": [.1]}, side), ("joints.csv", None, still, odd)], [("s", t0, t1, "fit")])
f = Forward(program, [odd_file("side", T0 + 2, T0 + 4)])
out = f.run({}, ["s"], tmp / "side_out")["s"]
check(set(f.hello["unsupported_columns"]) == {"side/v", "side/i"} and "i" not in out and np.ptp(out["q"]) < .02, "모르는 축 · 직선 관절의 전류는 안 된다고 알리고 쓰지 않는다")
f.close()
wrong = subprocess.run([program, "--measurement", str(odd_file("reversed", T0 + 4, T0 + 2))], capture_output=True, text=True, stdin=subprocess.DEVNULL)
check(wrong.returncode == 2 and "시각" in wrong.stderr, "처음과 끝이 바뀐 구간은 입력 오류")
wrong = subprocess.run([program, "--measurement", str(odd_file("endless", T0 + 1, 1e20))], capture_output=True, text=True, stdin=subprocess.DEVNULL)
check(wrong.returncode == 2 and "시각" in wrong.stderr, "끝없이 긴 구간도 입력 오류 (죽지 않는다)")
for preroll in ("0", "0.0024", "1"):  # 걸음 하나보다 짧은 구간: 양 끝을 감싸는 줄이 둘은 있어야 사이값을 읽는다
    f = Forward(program, [odd_file("short", T0 + 2, T0 + 2.0001)], "--preroll", preroll)
    r = f.run({}, ["s"], tmp / "short_out")["s"]
    check(len(r["t"]) >= 2 and r["t"][0] <= T0 + 2 + 1e-6 and r["t"][-1] >= T0 + 2.0001 - 1e-6 and np.isfinite(r["q"]).all(), f"아주 짧은 구간 (preroll {preroll}): {len(r['t'])}줄")
    f.close()

# 팔: 관절 명령을 따라가는 구간 + 모터 전류
move = np.arange(T0, T0 + 9, .02)
goal = np.where(move < T0 + 3, -.9, np.where(move < T0 + 6, -.4, -.9))
at = np.arange(T0, T0 + 9, 1 / 12.9)
arm = {"t": at, **{f"q.joint{i + 1}": np.full(len(at), pose[i]) for i in range(4)}, "i.joint2": at * 0}
third = write_measurement(tmp / "arm", "arm", [("arm_command.csv", "input", {"t": move, "goal.joint2": goal}, {"goal.joint2": {"quantity": "joint_position_command", "target": "joint2", "unit": "rad"}}),
                                               ("joints.csv", None, arm, {**ARM, **CURRENT})], [("lift", T0 + 2, T0 + 8.5, "fit")])
f = Forward(program, [third])
x, y = (f.run(p, ["lift"], tmp / "arm_out")["lift"] for p in ({}, {"joint.joint2.frictionloss": .3, "current.joint2.per_torque": .8}))
mid = np.searchsorted(x["t"], T0 + 5.9)
check(abs(x["q.joint2"][mid] + .4) < .1 and abs(x["q.joint2"][-1] + .9) < .1, "팔이 명령을 따라간다")
check(np.isfinite(x["i.joint2"]).all() and max(abs(x["i.joint2"] - y["i.joint2"])) > .02, "모터 전류가 나오고 쿨롱 마찰에 따라 바뀐다")
f.close()
finish()
