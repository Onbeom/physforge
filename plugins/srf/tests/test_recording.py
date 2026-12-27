"""기록 장치 시험: python3 test_recording.py <srf_rehearse 실행 파일>
실험 계획 → 늦고 끊기는 시뮬 로봇 → 기록 → 측정 파일 · 하드웨어 오차 통계. 넣은 것이 그대로 나오는지 본다"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "convert"))
import error_stats  # noqa: E402
import experiments  # noqa: E402
import recording  # noqa: E402
import ros2_bag  # noqa: E402

failed, tmp = 0, Path(tempfile.mkdtemp(prefix="srf_recording_"))


def check(ok, what):
    global failed
    print("통과" if ok else "실패", what, flush=True)
    failed += not ok


DELAY = [.045, .060, .073, .085, .095, .115, .150]
errors = {"format": "physforge_srf.hardware_errors", "seed": 4, "board": {"command_delay": DELAY, "stalls_per_minute": 3, "stall_length": [.35, .4, .9], "current_sigma": .003, "gyro_bias": .004, "gyro_sigma": .002},
          "lidar": {"range_sigma": [[.5, .001], [1.5, .002], [2.5, .004]], "dropout": .005}}
(tmp / "errors.json").write_text(json.dumps(errors), encoding="utf-8")
plan, planned, _ = experiments.write(tmp / "plan", still=30)
folders = [tmp / f"run{k}" for k in (1, 2, 3)]
jobs = [subprocess.Popen([sys.argv[1], "--plan", str(plan), "--errors", str(tmp / "errors.json"), "--seed", str(k + 1), "-o", str(f)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) for k, f in enumerate(folders)]
check(all(j.wait() == 0 for j in jobs), "계획을 끝까지 돈다 (넘어지지 않는다)")
again = subprocess.run([sys.argv[1], "--plan", str(plan), "-o", str(folders[0])], capture_output=True, text=True)
check(again.returncode == 2 and "이미 기록이 있다" in again.stderr, "있는 기록은 덮어쓰지 않는다")

bags = [recording.read_recording(f) for f in folders]
done = [ros2_bag.convert(b, f.name, tmp / "measurements") for b, f in zip(bags, folders)]
print("  ", [(c, s) for _, c, s in done])
check(all(sum(c.values()) + sum(s.values()) == len(planned) for _, c, s in done) and all(c.get("back", 0) >= 1 for _, c, _ in done) and set().union(*(s for _, _, s in done)) <= {"기록이 0.3초 넘게 끊김", "팔 구간의 기록이 모자람"}, "움직임을 모두 찾고, 끊긴 것만 뺀다")

worst, ratio = np.zeros(2), []
for (path, _, _), folder in zip(done, folders):
    names, rows = recording.table(folder / "truth.csv")
    truth = dict(zip(names, rows.T))
    truth["yaw"] = np.unwrap(truth["yaw"])
    m = json.loads(path.read_text(encoding="utf-8"))
    origin, lidar = m["source"]["t_origin_unix"], recording.table(path.parent / "lidar.csv")[1]
    for s in m["segments"]:
        r = lidar[(lidar[:, 0] > s["t0"]) & (lidar[:, 0] < s["t1"])]
        if len(r) == 2:
            x, y, yaw = (np.interp(r[:, 0] + origin, truth["t"], truth[k]) for k in ("x", "y", "yaw"))
            dx, dy, c, q = x[1] - x[0], y[1] - y[0], np.cos(yaw[0]), np.sin(yaw[0])
            turn = r[1, 3] - (yaw[1] - yaw[0])
            worst = np.maximum(worst, [np.hypot(r[1, 1] - (c * dx + q * dy), r[1, 2] - (-q * dx + c * dy)), abs(np.angle(np.exp(1j * turn)))])
    joints = dict(zip(*[(t := recording.table(path.parent / "joints.csv"))[0], t[1].T]))
    k = np.isfinite(joints["i.wheel_left_joint"])
    ratio += list(joints["i.wheel_left_joint"][k] - 2.3 / 3 * np.array([truth["torque.wheel_left_joint"][np.abs(truth["t"] - origin - x) < .15].mean() for x in joints["t"][k]]))
check(worst[0] < .003 and worst[1] < np.radians(.15), f"라이다로 잰 몸의 움직임 (가장 큰 차이 {worst[0] * 1e3:.1f} mm · {np.degrees(worst[1]):.2f}도)")
check(len(ratio) > 100 and np.std(ratio) < .01, f"바퀴 전류 {len(ratio)}줄이 참 모터 힘과 맞는다 (차이 {np.std(ratio):.4f} A)")

found = error_stats.summarize(bags)
board, source = found["board"], found["source"]
print("  ", json.dumps({**source, **{k: board[k] for k in ("stalls_per_minute", "gyro_bias", "gyro_sigma")}, **found["lidar"]}, ensure_ascii=False))
total = source["delay"]["median"] + source["delay"]["wheel_lag"]
check(source["delay"]["motions"] > 40 and .0 < total - .085 < .04 and abs(source["delay"]["sigma"] - np.std(np.interp(np.linspace(0, 1, 999), np.linspace(0, 1, 7), DELAY))) < .008,
      f"지연의 흩어짐을 되찾는다 (중앙 {total:.3f}초 = 넣은 0.085 + 명령 주기 · 모터가 따라오는 시간)")
check(1.2 < np.mean(board["stalls_per_minute"]) < 5 and .3 < min(board["stall_length"]) and .8 < max(board["stall_length"]) < 1.1, "끊김의 잦기와 길이")
check(abs(np.mean(board["gyro_bias"]) - .004) < 5e-4 and abs(board["gyro_sigma"] - .002) < 2e-4, "자이로 치우침 · 흩어짐")
sigma = dict(map(tuple, found["lidar"]["range_sigma"]))
check(all(abs(v - np.interp(r, [.5, 1.5, 2.5], [.001, .002, .004])) < .001 for r, v in sigma.items()) and abs(found["lidar"]["dropout"] - .005) < .002, "라이다 흩어짐 · 빈 비율")
(tmp / "found.json").write_text(json.dumps(found), encoding="utf-8")
check(subprocess.run([sys.argv[1], "--plan", str(plan), "--errors", str(tmp / "found.json"), "-o", str(tmp / "again")], capture_output=True).returncode == 0, "찾은 통계를 그대로 시뮬에 넣는다")
print("실패 있음" if failed else "모두 통과")
sys.exit(bool(failed))
