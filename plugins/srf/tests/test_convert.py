"""기록 변환 시험 (ROS 없이): 답을 아는 방 · 바퀴 · 팔 명령으로 만든 기록을 바꿔 본다"""
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "convert"))
import error_stats  # noqa: E402
import recording  # noqa: E402
import ros2_bag  # noqa: E402
import scan_match  # noqa: E402
from forward_client import read_csv  # noqa: E402

failed, rng = 0, np.random.default_rng(1)


def check(ok, what):
    global failed
    print("통과" if ok else "실패", what)
    failed += not ok


# 네모 방 + 기둥 둘. 로봇은 (x, y, yaw), 라이다는 차체 앞뒤로 mount
WALLS = [(-1.5, -1.2, 2.3, -1.2), (2.3, -1.2, 2.3, 1.7), (2.3, 1.7, -1.5, 1.7), (-1.5, 1.7, -1.5, -1.2), (0.9, 0.6, 1.2, 0.6), (0.9, 0.6, 0.9, 0.95), (-0.8, -0.7, -0.6, -0.9)]
MOUNT, STEP = -0.024, 2 * np.pi / 400


def scan(pose, walls=WALLS):
    x, y, yaw = pose
    x, y, a = x + MOUNT * np.cos(yaw), y + MOUNT * np.sin(yaw), yaw + STEP * np.arange(400)
    d, best = np.c_[np.cos(a), np.sin(a)], np.full(400, np.inf)
    for x0, y0, x1, y1 in walls:
        ex, ey = x1 - x0, y1 - y0
        cross = d[:, 0] * ey - d[:, 1] * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            r = ((x0 - x) * ey - (y0 - y) * ex) / cross
            s = ((x0 - x) * d[:, 1] - (y0 - y) * d[:, 0]) / cross
        best = np.where((r > 0) & (s >= 0) & (s <= 1) & (r < best), r, best)
    return (best + rng.normal(0, .008, 400)).astype(np.float32)


# 라이다 겹치기: 여러 자리 · 회전에서 치우침과 흩어짐
error = []
for _ in range(60):
    first = np.array([*rng.uniform(-.4, .4, 2), rng.uniform(-3, 3)])
    turn, ahead = rng.uniform(-2.8, 2.8), rng.uniform(-.3, .5)
    move = np.array([ahead, rng.uniform(-.1, .1), turn])
    second = np.r_[first[:2] + scan_match.rotation(first[2]) @ move[:2], first[2] + turn]
    clouds = [scan_match.points(np.array([scan(p) for _ in range(12)]), 0.0, STEP) for p in (first, second)]
    found, overlap, _, loose = scan_match.match(*clouds, (move[0] * 1.06, 0, turn * 1.06))
    assert loose[0] < .003 and loose[1] < .003, loose
    error.append([*(scan_match.to_base(found, MOUNT) - move), (scan_match.to_base(found, MOUNT) - move)[2] * np.sign(turn)])
error = np.array(error)
worst, bias, spread = np.abs(error).max(0), error.mean(0), error.std(0)
print(f"   60자리: 가장 큰 차이 {worst[0] * 1e3:.1f} · {worst[1] * 1e3:.1f} mm · {np.degrees(worst[2]):.2f}도, 도는 쪽 치우침 {np.degrees(bias[3]):+.3f}도, 흩어짐 {np.degrees(spread[2]):.3f}도")
check(worst[:2].max() < .005 and worst[2] < np.radians(.3) and abs(bias[3]) < np.radians(.05), "라이다로 잰 움직임이 참과 같다")


# 나란한 벽 둘뿐인 통로: 겹침은 좋아도 앞뒤로 얼마나 갔는지는 정해지지 않는다
a = STEP * np.arange(400)
with np.errstate(divide="ignore"):
    r = .8 / np.abs(np.sin(a))
hall = scan_match.points(np.array([np.where(r < 5, r + rng.normal(0, .004, 400), np.nan) for _ in range(12)]), 0.0, STEP)
_, overlap, _, loose = scan_match.match(hall, hall, (.3, 0, 0))
check(overlap > .7 and loose[0] > .01 and loose[1] < .003, f"통로에서는 겹침 {overlap:.0%} 라도 움직임을 못 정한다고 알린다 ({loose[0] * 1e3:.0f} mm)")

# 같은 모양이 0.6 m 마다 되풀이되는 통로: 한 칸 어긋나도 비슷하게 겹친다 → 맞는 답이거나, 그만큼 모른다고 알린다
teeth = [w for x in np.arange(-10.2, 10.2, .6) for s in (-1, 1) for w in ((x, s, x + .3, s), (x + .3, s, x + .3, 1.4 * s), (x + .3, 1.4 * s, x + .6, 1.4 * s), (x + .6, 1.4 * s, x + .6, s))]
row = lambda x: scan_match.points(np.array([scan((x - MOUNT, 0, 0), teeth) for _ in range(12)]), 0.0, STEP)
start, tells = row(0.0), []
for true, guess in ((.2, .2), (.2, .8), (.2, 1.4), (.45, .2), (.45, .8)):
    found, overlap, _, loose = scan_match.match(start, row(true), (guess, 0, 0))
    tells.append((abs(found[0] - true) < .005 and overlap > .7) or loose[0] > .3)
check(all(tells), f"되풀이되는 벽에서 한 칸 어긋난 답을 정밀하다고 하지 않는다 {tells}")

# 멈춤 가르기: 천천히 도는 바퀴 (50 Hz 에서 한 표본에 0.003 rad) 는 멈춘 것이 아니다. 엔코더 한 칸의 떨림은 멈춘 것이다
s = np.arange(0, 20, .02)
tick = rng.integers(0, 2, len(s)) * .001534
check(not ros2_bag.stops(s, .15 * s, -.15 * s, .6)[1] and ros2_bag.stops(s, tick, tick[::-1], .6)[1] == [(0, len(s) - 1)], "천천히 도는 것과 엔코더 떨림을 가른다")

s = np.arange(0, 40, .02)
for speed in (.02, .15):  # 앞뒤로 10초씩 정말 서 있었다: 그때는 남고 가운데만 움직인 것이다
    moving, still = ros2_bag.stops(s, speed * np.clip(s - 10, 0, 20) + tick.repeat(2), speed * np.clip(s - 10, 0, 20), .6)
    ends = [(s[a], s[b]) for a, b in still]
    check(len(ends) == 2 and abs(ends[0][1] - 10) < .8 and ends[0][0] == 0 and abs(ends[1][0] - 30) < .8 and moving[(s > 11) & (s < 29)].any() and not moving[(s < 9) | (s > 31)].any(), f"{speed} rad/s 로 돈 앞뒤의 멈춤을 남긴다 {np.round(ends, 2).tolist()}")

# 팔 목표가 바뀐 때: 처음 받은 목표, 일부 관절만 온 줄 (빈 칸)
nan = np.nan
goals = np.array([[1, .1, nan, nan, nan], [1.02, .1, nan, nan, nan], [2, nan, .3, nan, nan], [2.02, nan, .3, nan, nan], [5, .1, .3, nan, nan], [6, .2, nan, nan, nan]])
check(recording.goal_spans(goals) == [(1, 2), (6, 6)] and recording.goal_spans(goals[:1]) == [(1, 1)] and recording.goal_spans(goals[:2], [.12, 0, 0, 0]) == [], "일부 관절만 온 팔 목표, 이미 서 있는 자세")

# 하드웨어 통계: 늘 가린 각과 가끔 빈 칸을 나누고, 기록의 차례와 상관없다
def standing(period, empty):
    k = np.arange(0, 20, period)
    beams = np.where(rng.random((200, 360)) < .02, np.nan, 1.5 + rng.normal(0, .004, (200, 360))).astype(np.float32)
    beams[:, 100:140] = np.nan
    beams[:, empty] = np.nan
    return {"names": list(ros2_bag.WHEELS), "joints": np.column_stack([k, k, *np.zeros((6, len(k)))]), "command": np.empty((0, 4)), "scan": list(zip(np.arange(200) * .1, beams)), "scan_meta": (0.0, np.radians(1))}
one, two = standing(.02, slice(200, 230)), standing(.1, slice(300, 310))
stats = error_stats.summarize([one, two])
check(stats["lidar"]["blocked"] == [[100, 139]] and abs(stats["lidar"]["dropout"] - .02) < .004 and stats["board"] == error_stats.summarize([two, one])["board"], f"가린 각 {stats['lidar']['blocked']} · 빈 비율 {stats['lidar']['dropout']}")

blind = standing(.02, slice(0, 360))
stats = error_stats.summarize([blind])
check(stats["lidar"] == {} and "lidar_error" in stats["source"], "한 점도 못 잰 라이다는 고장이라고 알린다")
half = standing(.02, slice(0, 0))
half["scan"] = [(when, np.where((np.arange(360) < 90) | (k % 3 > 0), np.nan, 1.5).astype(np.float32)) for k, (when, _) in enumerate(half["scan"])]
check(error_stats.summarize([half])["lidar"].get("blocked") == [[0, 89]], "거리 흩어짐을 못 재도 가린 각은 적는다")

# 끊김의 잦기: 끊기지 않고 돈 시간에 견준 값이다 (시뮬도 그렇게 넣는다 → 되풀이해도 그대로)
def stalling(per_minute, length, seconds=60000):
    begin = np.cumsum(rng.exponential(60 / per_minute, 40000) + length) - length
    k = np.arange(0, seconds, .1)
    k = k[~np.any([(k > b) & (k < b + length) for b in begin[begin < seconds]], axis=0)]
    return {"names": list(ros2_bag.WHEELS), "joints": np.column_stack([k, k, *np.zeros((6, len(k)))]), "command": np.empty((0, 4)), "scan": [], "scan_meta": (0.0, .1)}
rate = error_stats.summarize([stalling(12, 5, 6000)])["board"]["stalls_per_minute"]
check(abs(rate - 12) < 1.2, f"끊김 1분에 {rate}번 (넣은 것 12번, 한 번에 5초)")

# 기록: 2 s 멈춤 → 회전 → 멈춤 → 직진 → 멈춤, 그다음 팔 명령. 받은 시계는 보낸 시계보다 0.57 s 늦다
T0, LATE, R, B = 1797147188.0, 0.57, .0325, .297  # 몸은 이 반지름 · 간격으로 움직인다
t = np.arange(0, 24, 1 / 12.9)
wl, wr = np.interp(t, [2, 6, 9, 13], [0, -6, -6, 8]), np.interp(t, [2, 6, 9, 13], [0, 6, 6, 20])
yaw, dist = R * (wr - wl) / B, R * np.interp(t, [9, 13], [0, 14])
turn = R * 12 / B
pose_at = lambda s: (np.interp(s, t, dist) * np.cos(turn), np.interp(s, t, dist) * np.sin(turn), np.interp(s, t, yaw))
names = ["wheel_left_joint", "wheel_right_joint", "joint1", "joint2", "joint3", "joint4"]
joints = np.zeros((len(t), 2 + 18))
joints[:, 0], joints[:, 1] = T0 + t + LATE + rng.uniform(0, .004, len(t)), T0 + t
joints[:, 2], joints[:, 3], joints[:, 5] = wl, wr, -.9
joints[:, 8] = 1.5 * .033              # 드라이버가 낸 바퀴 속도 (m/s)
joints[:, 11] = 1 / .229               # 팔 속도 (모터 단위 빠짐)
joints[:, 14:16], joints[:, 17] = np.nan, -269.0
joints[50, 19] = 6838                  # 통신 오류로 튄 전류
scan_t = np.arange(0, 24, .1)
bag = {"joints": joints, "names": names, "command": np.array([[T0 + 2, T0 + 2.6, 0, .3], [T0 + 6, T0 + 6.6, 0, 0], [np.nan, T0 + 9 + LATE, .1, 0], [T0 + 13, T0 + 13.6, 0, 0]]),
       "scan": [(T0 + s, scan(pose_at(s))) for s in scan_t], "scan_meta": (0.0, STEP), "lidar_x": MOUNT,
       "arm": [(T0 + 17 + LATE, ["joint2", "joint1"], [(1.5, [-.4, .2])]), (T0 + 21 + LATE, ["joint1", "joint2", "joint3", "joint4"], [(1.0, [.2, -.9, 0, 0])])]}
path, count, skipped = ros2_bag.convert(bag, "made", tempfile.mkdtemp(prefix="srf_convert_"))
m = json.loads(path.read_text(encoding="utf-8"))
check(count == {"rot": 1, "str": 1, "arm": 2} and not skipped, f"구간 나누기 {count} {skipped}")
j, c, a, l = (read_csv(path.parent / f) for f in ("joints.csv", "command.csv", "arm_command.csv", "lidar.csv"))
check(abs(j["dq.wheel_left_joint"][5] - 1.5) < 1e-6 and abs(j["dq.joint2"][5] - 1) < 1e-6 and abs(j["i.joint2"][5] + .269) < 1e-6, "단위 rad/s · A")
check(np.isnan(j["i.joint4"][50]) and "i.wheel_left_joint" not in j, "튄 전류는 빈 칸, 없는 전류는 열이 없다")
check(np.allclose(c["t"], [2, 6, 9, 13], atol=.01), "시계 차이를 뺀 명령 시각")
goal = lambda s, k: np.interp(s, a["t"], a[f"goal.{k}"])
check(abs(goal(17.75, "joint2") + .65) < .01 and abs(goal(20, "joint2") + .4) < 1e-6 and abs(goal(20, "joint1") - .2) < 1e-6 and abs(goal(23, "joint2") + .9) < 1e-6, "팔 명령을 이어 간다 (가운데 · 끝)")
moves = {s["name"]: [v for k, v in enumerate(np.c_[l["x"], l["y"], l["yaw"]]) if s["t0"] + .01 < l["t"][k] < s["t1"] - .01] for s in m["segments"]}
check(all(len(moves[k]) == 2 for k in ("rot_01", "str_01")), "구간마다 라이다 줄이 둘, 경계에서 떨어져 있다")
check(abs(moves["rot_01"][1][2] - turn) < .003 and np.hypot(*moves["rot_01"][1][:2]) < .006 and abs(moves["str_01"][1][0] - R * 14) < .006, "몸이 움직인 양: 회전 · 직진")
print("  ", {k: np.round(v, 4).tolist() for k, v in moves.items() if v}, "참:", np.round([turn, R * 14], 4))
free = {k for x in m["series"] for k, c in x["columns"].items() if c.get("offset") == "free"}
check(free == {"q.wheel_left_joint", "q.wheel_right_joint", "x", "y", "yaw"}, "시작점이 뜻 없는 열 표시")
s = m["segments"]
check(all(p["t1"] < q["t0"] for p, q in zip(s, s[1:])), "구간이 겹치지 않는다")
print("실패 있음" if failed else "모두 통과")
sys.exit(bool(failed))
