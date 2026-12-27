#!/usr/bin/env python3
"""바퀴 · 접촉 값을 정하는 데 필요한 움직임들을 아직 안 잰 실험 (candidate) 으로 적는다.
  python3 experiments.py -o plan/        → plan/measurement.json + command.csv · arm_command.csv · joints.csv · lidar.csv (잴 값은 빈 칸)
쓰는 법
  1) PhysForge identify 의 측정 파일에 함께 넣으면 next_experiments 가 어느 움직임이 무엇을 정하는지 차례로 알려 준다
  2) srf_rehearse --plan plan/measurement.json 으로 시뮬에서 먼저 해 본다
무엇이 왜 들어 있나
  천천히 · 빠르게    바퀴가 덜 도는 몫 (감쇠 · 마찰) 과 미끄러지는 몫은 속도에 따라 다르게 커진다
  급출발 · 급정지    바퀴가 바닥을 미는 힘이 가장 커지는 때: 바닥 마찰은 여기서만 드러난다
  팔 접음 · 뻗음     캐스터와 바퀴에 실리는 무게가 바뀐다: 둘의 마찰을 가른다
  가만히 1분         센서의 흩어짐 · 치우침, 끊김이 얼마나 잦은지
한 움직임마다 앞뒤로 2.5초 멈춘다 (멈춘 자리에서 찍은 라이다로 몸이 실제로 움직인 양을 잰다). 필요한 자리: 앞뒤 약 1.3 m, 옆 약 1 m. 팔을 앞으로 뻗으면 바닥에서 약 16 cm 높이로 나간다"""
import argparse
import json
from pathlib import Path

import numpy as np

REST, RATE = 2.5, 50.0
FOLDED, STRETCHED = (0.0, -0.9, 1.0, 0.2), (0.0, 1.2, -0.6, -0.4)  # joint1 ~ 4 (rad)
ARM = ("joint1", "joint2", "joint3", "joint4")
# 이름, [(초, 앞 m/s, 도는 빠르기 rad/s) ...], 설명. 갔다가 돌아오게 짝지어 자리를 적게 쓴다
MOVES = [
    ("rot_slow_left", [(4.0, 0, .4)], "천천히 왼쪽으로 92도"),
    ("rot_slow_right", [(4.0, 0, -.4)], "천천히 오른쪽으로 92도"),
    ("rot_fast_left", [(2.2, 0, 1.6)], "빠르게 왼쪽으로 200도"),
    ("rot_fast_right", [(2.2, 0, -1.6)], "빠르게 오른쪽으로 200도"),
    ("str_slow", [(5.0, .08, 0)], "천천히 앞으로 0.4 m"),
    ("str_back", [(5.0, -.08, 0)], "천천히 뒤로 0.4 m"),
    ("str_fast", [(4.0, .25, 0)], "빠르게 앞으로 1.0 m"),
    ("str_fast_back", [(4.0, -.25, 0)], "빠르게 뒤로 1.0 m"),
    ("arc_left", [(3.0, .2, .8)], "호를 그리며 왼쪽 앞으로"),
    ("arc_back", [(3.0, -.2, -.8)], "같은 호로 돌아온다"),
    ("jerk", [(.5, .25, 0), (.5, -.25, 0)] * 4, "0.5초마다 앞뒤로 뒤집기: 급출발 · 급정지"),
    ("shake", [(.5, 0, 1.6), (.5, 0, -1.6)] * 4, "0.5초마다 좌우로 뒤집기"),
]


def plan(still=60.0):
    """시간표 → (명령 줄, 팔 명령 줄, 구간)"""
    command, arm, segments, t = [[0.0, 0.0, 0.0]], [[0.0, *FOLDED]], [], 1.0
    if still:
        segments.append({"name": "still", "t0": t, "t1": t + still, "use": "candidate", "description": "가만히 서 있기"})
        t += still
    for pose, label, words in ((FOLDED, "fold", "팔을 접고"), (STRETCHED, "reach", "팔을 앞으로 뻗고")):
        if arm[-1][1:] != list(pose):  # 4초에 걸쳐 옮긴다
            t += 1.0
            start = np.array(arm[-1][1:])
            for s in np.arange(1, 4 * RATE + 1) / (4 * RATE):
                arm.append([t + 4 * s, *(start + (np.array(pose) - start) * (3 * s * s - 2 * s ** 3))])
            t += 5.0
        for name, parts, what in MOVES:
            t += REST
            begin = t
            for seconds, v, w in parts:
                command.append([t, v, w])
                t += seconds
            command.append([t, 0.0, 0.0])
            segments.append({"name": f"{label}_{name}", "t0": round(begin - .3, 4), "t1": round(t + .7, 4), "use": "candidate", "description": f"{words} {what}"})
        t += REST
    return np.array(command), np.array(arm), segments, t


def write(out, still=60.0, rate=50.0):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    command, arm, segments, end = plan(still)
    t = np.arange(0, end, 1 / rate)
    wheels, sigma = ("wheel_left_joint", "wheel_right_joint"), {"q": .0015, "dq": .024, "i": .003}
    joints = {"t": t}
    kind = {"q": ("joint_position", "rad"), "dq": ("joint_velocity", "rad/s"), "i": ("motor_current", "A")}
    columns = {}
    for w in wheels:
        for k, (quantity, unit) in kind.items():
            joints[f"{k}.{w}"], columns[f"{k}.{w}"] = np.full(len(t), np.nan), {"quantity": quantity, "target": w, "unit": unit, "sigma": sigma[k]}
        columns[f"q.{w}"]["offset"] = "free"
    ends = np.array(sorted(x for s in segments for x in (s["t0"] + .05, s["t1"] - .05)))
    free = {"unit": "m", "sigma": .005, "offset": "free"}
    series = [("command.csv", "input", dict(zip("tvw", command.T)), {"v": {"quantity": "body_velocity_command", "axis": "x", "unit": "m/s"}, "w": {"quantity": "body_velocity_command", "axis": "yaw", "unit": "rad/s"}}),
              ("arm_command.csv", "input", {"t": arm[:, 0], **{f"goal.{j}": arm[:, i + 1] for i, j in enumerate(ARM)}}, {f"goal.{j}": {"quantity": "joint_position_command", "target": j, "unit": "rad"} for j in ARM}),
              ("joints.csv", None, joints, columns),
              ("lidar.csv", None, {"t": ends, **{k: np.full(len(ends), np.nan) for k in ("x", "y", "yaw")}},
               {"x": {"quantity": "body_position", "axis": "x", **free}, "y": {"quantity": "body_position", "axis": "y", **free}, "yaw": {"quantity": "body_yaw", "unit": "rad", "sigma": .005, "offset": "free"}})]
    described = {"format": "physforge.measurement", "format_version": "1.0", "name": out.resolve().name, "source": {"kind": "plan"}, "series": [], "segments": segments}
    for file, role, values, named in series:
        rows = np.column_stack(list(values.values()))
        with open(out / file, "w", encoding="utf-8") as f:
            f.write(",".join(values) + "\n")
            f.writelines(",".join("" if np.isnan(v) else f"{v:.9g}" for v in row) + "\n" for row in rows)
        described["series"].append({"file": file, "time": "t", **({"role": role} if role else {}), "columns": named})
    (out / "measurement.json").write_text(json.dumps(described, ensure_ascii=False, indent=1), encoding="utf-8")
    return out / "measurement.json", segments, end


def main():
    parser = argparse.ArgumentParser(description="바퀴 · 접촉 값을 정하는 실험 계획")
    parser.add_argument("-o", "--out", required=True)
    parser.add_argument("--still", type=float, default=60.0, help="처음에 가만히 있을 시간 (초, 0 이면 뺀다)")
    args = parser.parse_args()
    path, segments, end = write(args.out, args.still)
    print(f"{path}: 구간 {len(segments)}개, 모두 {end:.0f}초")


if __name__ == "__main__":
    main()
