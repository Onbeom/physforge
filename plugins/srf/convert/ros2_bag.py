#!/usr/bin/env python3
"""ROS 2 기록 (mcap) → physforge.measurement. 기록은 읽기만 한다.
  source /opt/ros/<배포판>/setup.bash
  python3 ros2_bag.py <기록 폴더> [...] -o <결과 폴더> [--use holdout]
기록마다 결과 폴더 안에 폴더 하나: measurement.json + joints.csv · command.csv · arm_command.csv · lidar.csv

구간 (segments) 은 스스로 나눈다: 바퀴가 멈춘 때 → 움직임 → 멈춘 때 = rot_ (제자리 회전) · str_ (직진) · mix_ · back_ (왕복), 팔 명령을 따라가는 때 = arm_
몸이 실제로 움직인 양은 두 멈춘 때의 라이다를 겹쳐 잰다 (lidar.csv, 구간마다 두 줄: 처음 · 끝 — 반올림에 빠지지 않게 구간 안쪽 0.05초에 둔다)
단위는 여기서 SI 로 맞춘다 — 아래 UNITS 는 turtlebot3_manipulation_hardware (ROS 2) 드라이버가 쓰는 단위다
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scan_match  # noqa: E402

UNITS = {"wheel_velocity": 1 / 0.033,   # 드라이버가 반지름 0.033 을 곱해 m/s 로 낸다 → rad/s
         "arm_velocity": 0.229,         # 모터 단위 0.229 rpm 이 빠져 있다 → rad/s
         "arm_effort": 0.001}           # mA → A
WHEELS, ARM = ("wheel_left_joint", "wheel_right_joint"), ("joint1", "joint2", "joint3", "joint4")
NOMINAL_RADIUS, NOMINAL_SEPARATION = 0.033, 0.288  # 구간 종류와 라이다 어림값에만 쓴다 (결과에 들어가지 않는다)
# 잡음 크기: 관절 = 엔코더 한 칸 (2π/4096), 속도 = 한 칸 0.024 rad/s 의 절반쯤, 전류 = 2.69 mA 한 칸. 라이다는 main 의 --lidar-sigma
SIGMA = {"position": 0.0015, "velocity": 0.012, "current": 0.003, "wheel_current": 0.005}


def steady_current(t, speed, current, half=0.15, settle=0.35, bend=3.0):
    """바퀴 전류: 속도가 일정한 때만, 앞뒤 half 초의 평균을 그 폭마다 한 줄씩 (나머지는 빈 칸). srf_forward 도 같은 폭으로 평균해 견준다.
    급히 바뀌는 순간은 수 ms 라 이 간격의 기록으로는 견줄 수 없다 — 그때의 마찰은 몸이 움직인 양으로 본다"""
    out, last = np.full(len(t), np.nan), -np.inf
    if not np.isfinite(current).any():
        return out
    changing = t[np.abs(np.gradient(speed, t)) > bend]
    for k in np.flatnonzero(np.abs(speed) > 0.3):
        near = np.searchsorted(changing, t[k] - settle)
        window = (t >= t[k] - half) & (t <= t[k] + half)
        if t[k] - last >= 2 * half and (near == len(changing) or changing[near] > t[k] + settle) and np.isfinite(current[window]).sum() >= 3:
            out[k], last = np.nanmean(current[window]), t[k]
    return out


def read_bag(folder):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(folder), storage_id="mcap"), ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = ["/joint_states", "/cmd_vel", "/scan", "/tf_static", "/arm_controller/joint_trajectory"]
    reader.set_filter(StorageFilter(topics=[t for t in topics if t in types]))
    out = {"joints": [], "command": [], "scan": [], "arm": [], "lidar_x": 0.0, "scan_meta": None, "names": None}
    stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
    while reader.has_next():
        topic, data, received = reader.read_next()
        m = deserialize_message(data, get_message(types[topic]))
        received *= 1e-9
        if topic == "/joint_states":
            out["names"] = out["names"] or list(m.name)
            if list(m.name) == out["names"]:
                full = lambda a: list(a) if len(a) == len(m.name) else [np.nan] * len(m.name)
                out["joints"].append([received, stamp(m.header), *full(m.position), *full(m.velocity), *full(m.effort)])
        elif topic == "/cmd_vel":
            twist = getattr(m, "twist", m)
            out["command"].append([stamp(m.header) if hasattr(m, "header") else np.nan, received, twist.linear.x, twist.angular.z])
        elif topic == "/scan":
            out["scan_meta"] = out["scan_meta"] or (m.angle_min, m.angle_increment)
            out["scan"].append((stamp(m.header), np.array(m.ranges, np.float32)))
        elif topic == "/tf_static":
            for t in m.transforms:
                if t.child_frame_id == "base_scan":
                    out["lidar_x"] = t.transform.translation.x
        else:
            out["arm"].append((received, list(m.joint_names), [(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, list(p.positions)) for p in m.points]))
    out["joints"], out["command"] = np.array(out["joints"]), np.array(out["command"])
    return out


def arm_commands(bag, first_goal, shift, rate=50.0):
    """궤적 명령 → 50 Hz 목표. joint_trajectory_controller 처럼 지금 목표에서 3차식으로 잇는다 (양 끝 속도 0)
    shortcut: 점에 적힌 속도는 0 으로 본다. 움직이는 중에 다음 점으로 이어지는 궤적이 나오면 속도까지 쓴다"""
    rows, spans, goal = [], [], np.array(first_goal, float)
    for i, (received, names, points) in enumerate(bag["arm"]):
        t0, until = received - shift, bag["arm"][i + 1][0] - shift if i + 1 < len(bag["arm"]) else np.inf
        begin, start = 0.0, goal
        for end, positions in points:
            target = start.copy()
            for name, q in zip(names, positions):
                if name in ARM:
                    target[ARM.index(name)] = q
            for t in np.arange(begin, end + 0.5 / rate, 1 / rate):
                if t0 + t >= until:  # 새 명령이 덮었다
                    break
                s = np.clip((t - begin) / max(end - begin, 1e-9), 0, 1)
                goal = start + (target - start) * (3 * s * s - 2 * s ** 3)
                rows.append([t0 + t, *goal])
            begin, start = end, target
        if points:
            spans.append((t0, min(t0 + points[-1][0], until)))
    rows = np.array(rows) if rows else np.empty((0, 5))
    return rows[np.argsort(rows[:, 0], kind="stable")] if len(rows) else rows, spans


CREEP = 0.012  # 멈춘 동안 이보다 많이 쌓이면 (rad) 천천히 도는 것이다


def pieces(left, right):
    """앞에서부터 바퀴가 CREEP 안에 머무는 만큼씩 자른다: 멈춘 때는 길게, 천천히 도는 때는 잘게 나뉜다. 그 가운데 정말 선 토막 [처음, 끝 다음]"""
    a = 0
    while a < len(left):
        b, low, high = a, np.array([left[a], right[a]]), np.array([left[a], right[a]])
        while b < len(left):
            now = left[b], right[b]
            low, high = np.minimum(low, now), np.maximum(high, now)
            if (high - low).max() > CREEP:
                break
            b += 1
        third = max((b - a) // 3, 1)  # 천천히 도는 토막은 앞과 뒤가 다르다. 선 토막은 가장자리에 도는 몫이 조금 묻어도 같다
        if all(abs(np.median(q[a:a + third]) - np.median(q[b - third:b])) < CREEP / 3 for q in (left, right)):
            yield a, b
        a = b


def stops(t, left, right, least):
    """바퀴 각 → 표본마다 움직이나 · 멈춘 때 [처음, 끝] 자리들 (least 초 넘게).
    이웃 표본의 차이만 보면 천천히 도는 것 (50 Hz 에서 0.2 rad/s 아래) 을 멈춤으로 안다 → 멈춘 동안 쌓인 움직임도 보고, 많으면 그 안에서 선 때만 다시 가른다"""
    moving = np.r_[False, (np.abs(np.diff(left)) > 0.004) | (np.abs(np.diff(right)) > 0.004)]
    edges, still = np.flatnonzero(np.diff(np.r_[True, moving, True].astype(int))), []
    for a, b in zip(edges[::2], edges[1::2]):
        k = np.arange(a, b)[(t[a:b] >= t[a] + 0.2) & (t[a:b] <= t[b - 1] - 0.2)]  # 멈추면서 가라앉는 몫은 뺀다
        found = [(a, b)]
        if len(k) and max(np.ptp(left[k]), np.ptp(right[k])) > CREEP:
            found = [(a + i, a + j) for i, j in pieces(left[a:b], right[a:b]) if t[a + j - 1] - t[a + i] > 0.2]
            moving[a:b] = True
            for i, j in found:
                moving[i:j] = False
        still += [(i, j - 1) for i, j in found if t[j - 1] - t[i] > least]
    return moving, still


def convert(bag, name, out, use="fit", lidar_sigma=(0.005, 0.005), min_overlap=0.7):
    """read_bag 의 결과 → 측정 파일 (recording.py 도 이 모양으로 넘긴다: "units" · "goals" 는 그쪽만 쓴다). 돌려주는 것: 파일 자리, 종류마다 구간 수, 뺀 까닭마다 수"""
    if len(bag["joints"]) < 10:
        raise ValueError("joint_states 가 없다")
    n, names, joints, units = len(bag["names"]), bag["names"], bag["joints"], {"wheel_effort": 1.0, **bag.get("units", UNITS)}
    joints = joints[np.r_[True, np.diff(np.maximum.accumulate(joints[:, 1])) > 0]]  # 시각이 거꾸로 간 줄은 버린다
    shift, origin = float(np.median(joints[:, 0] - joints[:, 1])), joints[0, 1]     # 받은 시각 − 보낸 시각 (기록한 PC 와 로봇의 시계 차이)
    t = joints[:, 1] - origin
    column = lambda joint, block: joints[:, 2 + n * block + names.index(joint)]
    left, right = (column(w, 0) for w in WHEELS)
    data, described = {"t": t}, {}

    def add(key, values, quantity, target, unit, sigma):
        if np.isfinite(values).any():
            data[key], described[key] = values, {"quantity": quantity, "target": target, "unit": unit, "sigma": sigma}

    for joint in (*WHEELS, *ARM):
        if joint not in names:
            continue
        wheel = joint in WHEELS
        add(f"q.{joint}", column(joint, 0), "joint_position", joint, "rad", SIGMA["position"])
        if wheel and f"q.{joint}" in described:
            described[f"q.{joint}"]["offset"] = "free"  # 켠 뒤로 쌓인 각이라 시작점이 뜻 없다
        add(f"dq.{joint}", column(joint, 1) * units["wheel_velocity" if wheel else "arm_velocity"], "joint_velocity", joint, "rad/s", SIGMA["velocity"])
        current = column(joint, 2) * units["wheel_effort" if wheel else "arm_effort"]
        current = np.where(np.abs(current) < 3.2, current, np.nan)
        add(f"i.{joint}", steady_current(t, column(joint, 1) * units["wheel_velocity"], current) if wheel else current, "motor_current", joint, "A", SIGMA["wheel_current" if wheel else "current"])  # 3.2 A = XM430 전류 레지스터의 끝. 넘는 값은 통신 오류
    series = [("joints.csv", None, data, described)]

    command = bag["command"]
    if len(command):
        when = np.where(np.isfinite(command[:, 0]) & (command[:, 0] > 1), command[:, 0], command[:, 1] - shift) - origin
        order = np.argsort(when, kind="stable")
        series.append(("command.csv", "input", {"t": when[order], "v": command[order, 2], "w": command[order, 3]},
                       {"v": {"quantity": "body_velocity_command", "axis": "x", "unit": "m/s"}, "w": {"quantity": "body_velocity_command", "axis": "yaw", "unit": "rad/s"}}))
    goals, spans = bag["goals"] if "goals" in bag else arm_commands(bag, [np.interp(bag["arm"][0][0] - shift, joints[:, 1], column(j, 0)) for j in ARM] if bag["arm"] and set(ARM) <= set(names) else [0] * 4, shift)
    if len(goals):
        series.append(("arm_command.csv", "input", {"t": goals[:, 0] - origin, **{f"goal.{j}": goals[:, i + 1] for i, j in enumerate(ARM)}},
                       {f"goal.{j}": {"quantity": "joint_position_command", "target": j, "unit": "rad"} for j in ARM}))

    # 멈춘 때 (0.6 초 넘게) 와 그 사이 움직임
    moving, still = stops(t, left, right, 0.6)
    scan_t = np.array([s[0] for s in bag["scan"]]) - origin
    scans = lambda a, b: [bag["scan"][k][1] for k in np.flatnonzero((scan_t >= a) & (scan_t <= b))]
    segments, lidar, skipped, count = [], [], {}, {}
    busy = lambda a, b: any(s - origin < b and e - origin + 0.5 > a for s, e in spans)

    def cloud(a, b):
        found = scans(a, b)
        size = min((len(s) for s in found), default=0)
        return scan_match.points(np.array([s[:size] for s in found]), *bag["scan_meta"]) if len(found) >= 3 else np.empty((0, 2))

    def skip(why):
        skipped[why] = skipped.get(why, 0) + 1

    for (a0, a1), (b0, b1) in zip(still, still[1:]):
        dl, dr = left[b0] - left[a1], right[b0] - right[a1]
        turn, travel = NOMINAL_RADIUS * (dr - dl) / NOMINAL_SEPARATION, NOMINAL_RADIUS * (dl + dr) / 2
        swing = NOMINAL_RADIUS * max(np.ptp(left[a1:b0 + 1]), np.ptp(right[a1:b0 + 1]))  # 왕복이면 끝만 보아서는 안 움직인 것 같다
        back = abs(turn) < np.radians(25) and abs(travel) < 0.08
        if back and swing < 0.08:
            skip("너무 짧은 움직임")
        elif np.max(np.diff(t[a1:b0 + 1])) > 0.3:
            skip("기록이 0.3초 넘게 끊김")
        elif busy(t[a1], t[b0]):
            skip("팔이 함께 움직임")
        elif t[b0] - t[a1] > 40:
            skip("40초 넘는 움직임")
        else:
            before, after = cloud(max(t[a0], t[a1] - 1.5), t[a1] - 0.05), cloud(t[b0] + 0.25, min(t[b1], t[b0] + 1.8))
            if min(len(before), len(after)) < 120:
                skip("멈춘 동안 라이다가 모자람")
                continue
            motion, overlap, rms, loose = scan_match.match(before, after, (travel * np.sinc(turn / 2 / np.pi) * np.cos(turn / 2), travel * np.sinc(turn / 2 / np.pi) * np.sin(turn / 2), turn))
            if overlap < min_overlap:
                skip(f"라이다가 {min_overlap:.0%} 넘게 겹치지 않음")
                continue
            if loose[0] > lidar_sigma[0] or loose[1] > lidar_sigma[1]:  # 벽이 나란하기만 한 곳: 바퀴로 어림한 값이 라이다로 잰 값인 척 남는다
                skip("둘레 벽 모양으로는 움직임이 정해지지 않음")
                continue
            kind = "back" if back else "rot" if abs(travel) < 0.02 else "str" if abs(turn) < np.radians(5) else "mix"
            count[kind] = count.get(kind, 0) + 1
            t0, t1 = max(t[a0], t[a1] - 0.25), min(t[b1], t[b0] + 0.25)  # 멈춘 때가 0.6초를 넘으므로 이웃 구간과 겹치지 않는다
            lidar += [[t0 + 0.05, 0, 0, 0], [t1 - 0.05, *scan_match.to_base(motion, bag["lidar_x"])]]
            segments.append({"name": f"{kind}_{count[kind]:02d}", "t0": t0, "t1": t1, "use": use, "lidar_overlap": round(float(overlap), 3), "lidar_rms": round(rms, 4)})
    for s, e in spans:
        a, b = s - origin - 0.3, e - origin + 1.0
        inside = (t >= a) & (t <= b)
        if inside.sum() < 10 or np.max(np.diff(t[inside])) > 0.3 or a < t[0]:
            skip("팔 구간의 기록이 모자람")
        elif moving[inside].any():
            skip("팔 구간에 바퀴가 움직임")
        else:
            count["arm"] = count.get("arm", 0) + 1
            segments.append({"name": f"arm_{count['arm']:02d}", "t0": a, "t1": b, "use": use})
    if lidar:
        lidar = np.array(sorted(lidar))
        position = {"quantity": "body_position", "unit": "m", "sigma": lidar_sigma[0], "offset": "free"}
        series.append(("lidar.csv", None, dict(zip(("t", "x", "y", "yaw"), lidar.T)),
                       {"x": {**position, "axis": "x"}, "y": {**position, "axis": "y"}, "yaw": {"quantity": "body_yaw", "unit": "rad", "sigma": lidar_sigma[1], "offset": "free"}}))
    segments.sort(key=lambda s: s["t0"])
    for s in segments:
        s["t0"], s["t1"] = round(float(s["t0"]), 4), round(float(s["t1"]), 4)

    target = Path(out) / name
    target.mkdir(parents=True, exist_ok=True)
    described = {"format": "physforge.measurement", "format_version": "1.0", "name": name, "source": {"kind": bag.get("kind", "ros2_bag"), "t_origin_unix": origin, "lidar_mount_x": bag["lidar_x"]}, "series": [], "segments": segments}
    for file, role, values, columns in series:
        np.savetxt(target / file, np.column_stack(list(values.values())), delimiter=",", header=",".join(values), comments="", fmt="%.9g")  # t 는 기록 시작부터라 9자리로 충분하다
        described["series"].append({"file": file, "time": "t", **({"role": role} if role else {}), "columns": columns})
    (target / "measurement.json").write_text(json.dumps(described, ensure_ascii=False, indent=1), encoding="utf-8")
    return target / "measurement.json", count, skipped


def summary(count, skipped):
    names = {"rot": "제자리 회전", "str": "직진", "mix": "섞임", "back": "왕복", "arm": "팔"}
    text = f"움직임 {sum(count.values())}개" + (f" ({' · '.join(f'{names.get(k, k)} {n}' for k, n in count.items())})" if count else "")
    return text + (f", 뺀 것 {sum(skipped.values())}개 ({' · '.join(f'{why} {n}' for why, n in skipped.items())})" if skipped else "")


def main():
    parser = argparse.ArgumentParser(description="ROS 2 기록 → physforge.measurement")
    parser.add_argument("bags", nargs="+")
    parser.add_argument("-o", "--out", required=True)
    parser.add_argument("--use", choices=("fit", "holdout"), default="fit", help="이 기록들을 맞추기에 쓸지 확인용으로 떼어 둘지")
    parser.add_argument("--lidar-sigma", nargs=2, type=float, default=(0.005, 0.005), metavar=("M", "RAD"), help="라이다로 잰 움직임의 잡음 (m, rad)")
    args = parser.parse_args()
    bad = 0
    for bag in args.bags:
        try:
            path, count, skipped = convert(read_bag(bag), Path(bag).resolve().name, args.out, args.use, args.lidar_sigma)
            print(f"{path}: {summary(count, skipped)}", flush=True)
        except Exception as e:  # 기록 하나가 깨져도 나머지는 바꾼다
            bad += 1
            print(f"{bag}: 못 바꿈 — {type(e).__name__}: {e}", file=sys.stderr, flush=True)
    return 2 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
