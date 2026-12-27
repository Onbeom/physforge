#!/usr/bin/env python3
"""기록 장치 (recorder.hpp) 가 적은 폴더 → physforge.measurement. ROS 가 필요 없다.
  python3 recording.py <기록 폴더> [...] -o <결과 폴더> [--use holdout] [--lidar-x -0.024]
구간 나누기 · 라이다 겹치기는 ros2_bag.py 와 같다. 다른 점: 명령과 상태가 한 시계로 적혀 있고, 바퀴 전류가 있다."""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import minimum_filter1d

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ros2_bag  # noqa: E402

SI = {"wheel_velocity": 1.0, "arm_velocity": 1.0, "arm_effort": 1.0, "wheel_effort": 1.0}


def table(path):
    with open(path, encoding="utf-8") as f:
        names = f.readline().strip().split(",")
    return names, np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)


def board_time(received, uptime):
    """보드가 찍은 시각 (ms) 을 받은 쪽 시계로 옮긴다: 가장 빨리 도착한 것에 맞춘다 (둘레 약 10초마다) → 도착이 늦고 빠른 흔들림이 빠진다"""
    if not np.isfinite(uptime).all() or (np.diff(uptime) <= 0).any() or abs(np.ptp(uptime) * 1e-3 / np.ptp(received) - 1) > .01:
        return received  # 보드를 껐다 켰거나, 보드의 시계가 아니다
    return uptime * 1e-3 + minimum_filter1d(received - uptime * 1e-3, 501)


def goal_spans(rows, standing=None, quiet=1.0):
    """팔 목표가 바뀌는 때 (처음 받은 목표는 그때 서 있던 자세 standing 과 0.05 rad 넘게 다르면 바뀐 것이다) [처음, 끝] 들. quiet 초 넘게 그대로면 나눈다"""
    goal, change = np.full(rows.shape[1] - 1, np.nan), []
    for k, row in enumerate(rows[:, 1:]):  # 관절마다 마지막으로 받은 목표. 일부 관절만 온 줄 (빈 칸) 은 그 관절을 그대로 둔다
        given = np.isfinite(row)
        before, close = np.where(np.isfinite(goal), goal, np.nan if standing is None else standing), np.where(np.isfinite(goal), 1e-6, .05)
        if (given & ~(np.abs(row - before) <= close)).any():
            change.append(k)
        goal[given] = row[given]
    if not change:
        return []
    t = rows[change, 0]
    cut = np.flatnonzero(np.diff(t) > quiet)
    return list(zip(t[np.r_[0, cut + 1]], t[np.r_[cut, len(t) - 1]]))


def read_recording(folder, lidar_x=-0.024):
    folder = Path(folder)
    names, state = table(folder / "state.csv")
    joints = [*ros2_bag.WHEELS, *ros2_bag.ARM]
    t = board_time(state[:, 0], state[:, 1])
    bag = {"kind": "srf_recording", "names": joints, "units": SI, "lidar_x": lidar_x, "arm": [], "scan": [], "scan_meta": None, "command": np.empty((0, 4)),
           "joints": np.column_stack([t, t, *(state[:, names.index(f"{q}.{j}")] for q in ("q", "dq", "i") for j in joints)]), "goals": (np.empty((0, 5)), [])}
    if (folder / "command.csv").exists():
        c = table(folder / "command.csv")[1]
        bag["command"] = np.column_stack([c[:, 0], c[:, 0], c[:, 1], c[:, 2]])
    if (folder / "arm_command.csv").exists():
        g = table(folder / "arm_command.csv")[1][:, :5]
        bag["goals"] = g, goal_spans(g, [np.interp(g[0, 0], t, state[:, names.index(f"q.{j}")]) for j in ros2_bag.ARM])
    if (folder / "imu.csv").exists():
        bag["imu"] = table(folder / "imu.csv")[1]
    if (folder / "scan.csv").exists():
        scans = table(folder / "scan.csv")[1]
        bag["scan_meta"] = tuple(scans[0, 1:3])
        bag["scan"] = [(s[0], s[3:].astype(np.float32)) for s in scans]
    return bag


def main():
    parser = argparse.ArgumentParser(description="SRF 기록 장치의 폴더 → physforge.measurement")
    parser.add_argument("folders", nargs="+")
    parser.add_argument("-o", "--out", required=True)
    parser.add_argument("--use", choices=("fit", "holdout"), default="fit", help="이 기록들을 맞추기에 쓸지 확인용으로 떼어 둘지")
    parser.add_argument("--lidar-x", type=float, default=-0.024, help="라이다가 차체 원점에서 앞뒤로 떨어진 거리 (m). 팔 달린 터틀봇 -0.024 · 팔 없는 것 -0.064")
    parser.add_argument("--lidar-sigma", nargs=2, type=float, default=(0.005, 0.005), metavar=("M", "RAD"), help="라이다로 잰 움직임의 잡음 (m, rad)")
    args = parser.parse_args()
    for folder in args.folders:
        path, count, skipped = ros2_bag.convert(read_recording(folder, args.lidar_x), Path(folder).resolve().name, args.out, args.use, args.lidar_sigma)
        print(f"{path}: {ros2_bag.summary(count, skipped)}", flush=True)


if __name__ == "__main__":
    main()
