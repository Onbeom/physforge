#!/usr/bin/env python3
"""기록 → 하드웨어의 늦음 · 오차 설정 (hardware_errors.json). 흩어짐을 정규분포로 바꾸지 않고 잰 분위수 그대로 적는다.
  python3 error_stats.py <기록 폴더> [...] -o errors.json          (ROS 2 기록이면 먼저 source /opt/ros/<배포판>/setup.bash)
재는 것
  지연      움직임 하나마다 명령 → 바퀴 각이 몇 초 늦었나. 서서히 따라오는 몫 (시정수) 은 모두에 하나로 두고 따로 적는다
  끊김      상태가 --gap 초 넘게 안 온 것: 기록마다 (끊기지 않고 돈) 1분에 몇 번, 한 번에 얼마나
  라이다    멈춘 동안 같은 각의 흩어짐 (거리마다) · 절반 넘게 보이는 각의 빈 비율 · 늘 가린 각 (멈춘 자리가 적으면 트인 곳과 구별하지 못한다: source 의 lidar_places)
  자이로    멈춘 동안의 치우침 · 흩어짐 (기록 장치의 imu.csv 가 있을 때만)
명령과 상태의 시각이 한 시계여야 한다 (로봇이 찍은 시각). 받은 시각밖에 없는 명령은 지연에서 뺀다."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

sys.path.insert(0, str(Path(__file__).resolve().parent))
import recording  # noqa: E402
import ros2_bag  # noqa: E402

STEP, HOLD = 0.005, 0.6                    # 계산 간격 (s), 명령이 이만큼 안 오면 멈춘 것으로 본다
LAGS = (0.0, 0.02, 0.035, 0.05, 0.07, 0.1)  # 시정수 후보 (s)
DELAYS = np.arange(-0.05, 0.6, STEP)
BANDS = (0.12, 0.3, 0.6, 1.0, 1.5, 2.5, 4.0)


def quantiles(values, count=21):
    return [round(float(v), 4) for v in np.quantile(values, np.linspace(0, 1, count))]


def motions(bag):
    """명령이 0 → 움직임 → 0 인 때마다: 계산 시각들, 바퀴 속도 명령 (왼 · 오), 잰 시각들, 잰 각 (왼 · 오)"""
    c = bag["command"]
    c = c[np.isfinite(c[:, 0]) & (c[:, 0] > 1)] if len(c) else c
    if len(c) < 20:
        return []
    c = c[np.argsort(c[:, 0], kind="stable")]
    t, ct, r, b = bag["joints"][:, 1], c[:, 0], ros2_bag.NOMINAL_RADIUS, ros2_bag.NOMINAL_SEPARATION
    wheels = [bag["joints"][:, 2 + bag["names"].index(w)] for w in ros2_bag.WHEELS]
    speed = [(c[:, 2] + s * c[:, 3] * b / 2) / r for s in (-1, 1)]
    moving = (np.abs(speed[0]) > .05) | (np.abs(speed[1]) > .05)
    edges, out = np.flatnonzero(np.diff(np.r_[False, moving, False].astype(int))), []
    for a, e in zip(edges[::2], edges[1::2]):
        t0, t1 = ct[a] - .4, ct[min(e, len(ct) - 1)] + .8
        s = (t > t0) & (t < t1)
        if a == 0 or not 1.6 < t1 - t0 < 12 or s.sum() < 12 or np.diff(t[s]).max() > .17 or moving[(ct > t0 - .4) & (ct < ct[a] - 1e-6)].any():
            continue
        grid = np.arange(t0 - .8, t1, STEP)
        k = np.searchsorted(ct, grid, "right") - 1
        given = [np.where((k >= 0) & (grid - ct[np.maximum(k, 0)] < HOLD), u[np.maximum(k, 0)], 0.0) for u in speed]
        out.append((grid, given, t[s], [w[s] for w in wheels]))
    return out


def delay(motion, lag):
    """가장 잘 맞는 지연 (두 바퀴 함께) 과 남은 오차. 바퀴가 명령보다 덜 도는 비율과 시작점은 자유"""
    grid, given, t, measured = motion
    total, scale = np.zeros(len(DELAYS)), []
    for u, y in zip(given, measured):
        if np.ptp(np.cumsum(u)) * STEP < 1.5:
            continue
        x = np.cumsum(lfilter([1 - np.exp(-STEP / lag)], [1, -np.exp(-STEP / lag)], u) if lag else u) * STEP
        m = np.array([np.interp(t - d, grid, x) for d in DELAYS])
        m, y = m - m.mean(1, keepdims=True), y - y.mean()
        k = (m @ y) / (m * m).sum(1)
        total += ((y - k[:, None] * m) ** 2).mean(1)
        scale.append(k)
    if not scale:
        return None
    i = int(np.argmin(total))
    k = np.array([s[i] for s in scale])
    if not 0 < i < len(DELAYS) - 1 or (k < .6).any() or (k > 1.3).any():
        return None
    a, b, c = total[i - 1:i + 2]
    return DELAYS[i] + STEP * .5 * (a - c) / (a - 2 * b + c), float(np.sqrt(total[i] / len(scale)))


def still(bag, least=4.0):
    """바퀴가 멈춘 때 [처음, 끝] 들"""
    t, left, right = bag["joints"][:, 1], *(bag["joints"][:, 2 + bag["names"].index(w)] for w in ros2_bag.WHEELS)
    return [(t[a] + .3, t[b] - .3) for a, b in ros2_bag.stops(t, left, right, least)[1]]


def lidar(bag):
    """멈춘 각도마다 [거리, 흩어짐, 빈 비율] (거리가 뛰는 모서리는 뺀다), 멈춘 자리마다 각도 1도의 보인 비율"""
    when, out, seen = np.array([s[0] for s in bag["scan"]]), [], []
    for a, b in still(bag):
        found = [bag["scan"][k][1] for k in np.flatnonzero((when > a) & (when < b))[:200]]
        if len(found) < 30:
            continue
        size = min(map(len, found))
        s = np.array([f[:size] for f in found], float)
        good = np.isfinite(s) & (s > .12) & (s < 12)
        degree = np.degrees(bag["scan_meta"][0] + bag["scan_meta"][1] * np.arange(size)) % 360
        order = np.argsort(degree)
        seen.append(np.interp(np.arange(360), degree[order], good.mean(0)[order], period=360))
        keep = good.mean(0) > .5
        x = np.where(good, s, np.nan)[:, keep]
        middle, sigma = np.nanmedian(x, 0), 1.4826 * np.nanmedian(np.abs(np.diff(x, axis=0)), 0) / np.sqrt(2)
        jump = np.maximum(np.abs(middle - np.roll(middle, 1)), np.abs(middle - np.roll(middle, -1)))
        flat = np.isfinite(sigma) & (jump < .05 + .03 * middle)
        out.append(np.column_stack([middle, sigma, 1 - good.mean(0)[keep]])[flat])
    return np.concatenate(out) if out else np.empty((0, 3)), seen


def sectors(hidden):
    """가린 각 (1도마다 참 · 거짓) → [부터, 까지] 도. 0도를 걸치면 둘로 나눈다"""
    edges = np.flatnonzero(np.diff(np.r_[False, hidden, False].astype(int)))
    return [[int(a), int(b - 1)] for a, b in zip(edges[::2], edges[1::2])]


def summarize(bags, gap=0.3):
    """기록들 → (설정, 근거)"""
    board, light, found = {}, {}, {"records": len(bags)}
    moves = [m for b in bags for m in motions(b)]
    if moves:
        table = {lag: [delay(m, lag) for m in moves] for lag in LAGS}
        error = {lag: np.median([r[1] for r in rows if r]) for lag, rows in table.items() if any(rows)}
        if error:
            lag = min(error, key=error.get)
            late = np.array([r[0] for r in table[lag] if r])
            board["command_delay"] = [max(0.0, v) for v in quantiles(late)]
            found["delay"] = {"motions": len(late), "median": round(float(np.median(late)), 4), "sigma": round(float(late.std()), 4), "wheel_lag": lag, "left_over_rad": round(float(error[lag]), 4)}
    rate, length, seconds, cuts = [], [], 0.0, []
    for b in bags:
        t = b["joints"][:, 1]
        cut = np.diff(t)
        rate.append(60 * (cut > gap).sum() / (t[-1] - t[0] - cut[cut > gap].sum()))  # 끊기지 않고 돈 시간으로 나눈다: 시뮬이 끊김이 끝난 뒤부터 다음을 센다
        length += list(cut[cut > gap])
        seconds += t[-1] - t[0]
        cuts.append(cut[cut > 0])
    board["feedback_period"] = round(float(np.median(np.concatenate(cuts))), 4)
    found["seconds"], found["stalls"] = round(seconds), len(length)
    if length:
        board["stalls_per_minute"], board["stall_length"] = quantiles(rate, min(len(rate), 21)) if len(rate) > 1 else round(rate[0], 3), quantiles(length, min(max(len(length), 2), 21))
    measured = [lidar(b) for b in bags if b["scan"]]
    points, seen = [p for p, _ in measured if len(p)], [s for _, many in measured for s in many]
    if points:
        p = np.concatenate(points)
        rows = [[round(float(np.median(p[m, 0])), 2), round(float(np.median(p[m, 1])), 5)] for lo, hi in zip(BANDS, BANDS[1:]) if (m := (p[:, 0] >= lo) & (p[:, 0] < hi)).sum() > 50]
        light = {"range_sigma": rows, "dropout": round(float(p[:, 2].mean()), 4)}
        found["lidar_directions"] = len(p)
    if seen:
        # 멈춘 자리 열에 아홉에서 비어 있는 각 = 몸에 가린 것. 나머지 빈 각은 멀거나 안 비치는 곳이라 dropout 에 넣지 않고 비율만 적는다
        hidden = (np.array(seen) < .1).mean(0) >= .9
        found["lidar_places"] = len(seen)
        if hidden.all():  # 앞이 안 보이는 라이다를 시뮬에 넣지 않는다: 고장이거나 안 이어진 것이다
            light, found["lidar_error"] = {}, "멈춘 자리 열에 아홉에서 한 점도 못 쟀다. 라이다가 돌고 이어졌는지 본다"
        else:
            if hidden.any():
                light["blocked"] = sectors(hidden)
            found["lidar_mostly_empty"] = round(float((np.array(seen)[:, ~hidden] <= .5).mean()), 4)
    gyro = [(b["imu"][(b["imu"][:, 0] > a) & (b["imu"][:, 0] < e), 3]) for b in bags if len(b.get("imu", ())) for a, e in still(b, 8.0)]
    gyro = [g for g in gyro if len(g) > 100]
    if gyro:
        board["gyro_bias"] = quantiles([g.mean() for g in gyro], min(len(gyro), 21)) if len(gyro) > 1 else float(gyro[0].mean())
        board["gyro_sigma"] = round(float(np.median([g.std() for g in gyro])), 6)
        found["gyro_still"] = len(gyro)
    return {"format": "physforge_srf.hardware_errors", "seed": 1, "source": found, "board": board, "lidar": light}


def main():
    parser = argparse.ArgumentParser(description="기록 → 하드웨어의 늦음 · 오차 설정")
    parser.add_argument("folders", nargs="+")
    parser.add_argument("-o", "--out", required=True)
    parser.add_argument("--gap", type=float, default=0.3, help="상태가 이 초보다 오래 안 오면 끊긴 것으로 센다")
    args = parser.parse_args()
    bags = [recording.read_recording(f) if (Path(f) / "state.csv").exists() else ros2_bag.read_bag(f) for f in args.folders]
    errors = summarize([b for b in bags if len(b["joints"]) > 100], args.gap)
    Path(args.out).write_text(json.dumps(errors, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(errors, ensure_ascii=False, indent=1))
    if "lidar_error" in errors["source"]:
        print(f"주의: {errors['source']['lidar_error']}. 라이다 오차는 적지 않았다", file=sys.stderr)


if __name__ == "__main__":
    main()
