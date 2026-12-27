"""srf_forward 시험들이 함께 쓰는 것: 열 설명, 주행 명령 (회전 · 직진 · 후진 · 호), 빈 기록 하나"""
import sys
import tempfile
from pathlib import Path

import numpy as np

from forward_client import Forward, read_csv, write_measurement  # noqa: F401

failed = 0


def check(ok, what):
    global failed
    print("통과" if ok else "실패", what, flush=True)
    failed += not ok


def finish():
    print("실패 있음" if failed else "모두 통과")
    sys.exit(bool(failed))


WHEEL = {"q.left": {"quantity": "joint_position", "target": "wheel_left_joint", "unit": "rad", "sigma": 0.0015},
         "q.right": {"quantity": "joint_position", "target": "wheel_right_joint", "unit": "rad", "sigma": 0.0015},
         "dq.left": {"quantity": "joint_velocity", "target": "wheel_left_joint", "unit": "rad/s", "sigma": 0.01},
         "x": {"quantity": "body_position", "axis": "x", "unit": "m", "sigma": 0.003},
         "y": {"quantity": "body_position", "axis": "y", "unit": "m", "sigma": 0.003},
         "yaw": {"quantity": "body_yaw", "unit": "rad", "sigma": 0.004}}
ARM = {f"q.joint{i}": {"quantity": "joint_position", "target": f"joint{i}", "unit": "rad", "sigma": 0.0015} for i in range(1, 5)}
CURRENT = {"i.joint2": {"quantity": "motor_current", "target": "joint2", "unit": "A", "sigma": 0.01}}
COMMAND = {"v": {"quantity": "body_velocity_command", "axis": "x", "unit": "m/s"}, "w": {"quantity": "body_velocity_command", "axis": "yaw", "unit": "rad/s"}}
tmp = Path(tempfile.mkdtemp(prefix="srf_forward_"))

# 주행 명령: 회전 · 직진 · 뒤로 돌기 (떼어 둘 구간). 시각은 실물처럼 큰 수로
T0 = 1797147188.0
cmd = np.array([[0, 0, 0], [2, 0, .3], [7, 0, 0], [9, .1, 0], [14, 0, 0], [16, -.08, 0], [20, 0, 0], [22, .06, -.25], [28, 0, 0], [31, 0, 0]], float)
cmd[:, 0] += T0
segments = [("rot", T0 + 1.5, T0 + 8.5, "fit"), ("str", T0 + 8.5, T0 + 15.5, "fit"), ("back", T0 + 15.5, T0 + 21, "fit"), ("arc", T0 + 21.5, T0 + 30, "holdout")]
command = ("command.csv", "input", {"t": cmd[:, 0], "v": cmd[:, 1], "w": cmd[:, 2]}, COMMAND)
pose = np.array([0.3, -0.9, 1.0, 0.2])
t = np.arange(T0, T0 + 31, 1 / 12.9)
blank = {"t": t, **{k: np.zeros(len(t)) for k in WHEEL}, **{f"q.joint{i + 1}": np.full(len(t), pose[i]) for i in range(4)}}
odd = {"strange": {"quantity": "temperature", "unit": "K"}}
first = write_measurement(tmp / "first", "first", [command, ("joints.csv", None, {**blank, "strange": t * 0}, {**WHEEL, **ARM, **odd})], segments)
names = [s[0] for s in segments]
