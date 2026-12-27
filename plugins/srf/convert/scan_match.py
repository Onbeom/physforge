"""라이다 두 묶음 사이의 움직임 (멈춘 자리 두 곳에서 찍은 점들을 겹친다). 바퀴와 따로 잰 '몸이 실제로 움직인 양' 이 된다."""
import numpy as np
from scipy.spatial import cKDTree

REACH = 0.8   # 바퀴로 어림한 자리에서 이만큼 (m) 떨어진 곳까지 다른 답이 없는지 본다
RIVAL = 0.1   # 다른 자리에서도 겹치는 비율이 이만큼 안쪽으로 따라오면 어느 쪽인지 모르는 것이다
POINT = 0.01  # 점 하나가 벽에서 벗어나는 정도 (m): 라이다 잡음 3 ~ 5 mm + 벽이 반듯하지 않은 몫 (어림한 값)


def points(ranges, angle_min, angle_step, near=0.16, far=6.0):
    """scan 여러 장 → 각도마다 중앙값으로 점 하나. 절반 넘게 비는 각도와 로봇 몸 (near 안쪽) 은 뺀다"""
    r = np.where(np.isfinite(ranges) & (ranges > near) & (ranges < far), ranges, np.nan)
    ok = np.isfinite(r).mean(0) > 0.6
    if not ok.any():
        return np.empty((0, 2))
    r, a = np.nanmedian(r[:, ok], 0), angle_min + angle_step * np.flatnonzero(ok)
    return np.c_[r * np.cos(a), r * np.sin(a)]


def rotation(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def directions(cloud, tree):
    """점마다 벽의 수직 방향 (둘레 점들이 한 줄로 놓인 곳만). 모서리 · 외톨이 점은 0"""
    out = np.zeros_like(cloud)
    for i, near in enumerate(tree.query_ball_point(cloud, 0.12)):
        if len(near) >= 4:
            q = cloud[near] - cloud[near].mean(0)
            value, vector = np.linalg.eigh(q.T @ q)
            if value[0] < 0.1 * value[1]:
                out[i] = vector[:, 0]
    return out


def starts(after, tree, guess, turns, most=12):
    """겹쳐 볼 만한 처음 자리들: guess 에서 REACH 안을 8 cm · 4도로 훑어, 많이 겹치는 것부터 서로 떨어진 것만"""
    side, few = np.arange(-REACH, REACH + 0.01, 0.08), after[::max(1, len(after) // 90)]
    shift = np.array([(x, y) for x in side for y in side if np.hypot(x, y) <= REACH]) + guess[:2]
    turns = turns[::2]
    moved = np.array([few @ rotation(a).T for a in turns])[:, None] + shift[:, None]            # 회전 × 자리 × 점
    score = np.exp(-(tree.query(moved.reshape(-1, 2), distance_upper_bound=0.3)[0].reshape(moved.shape[:3]) / 0.06) ** 2).mean(2)
    out = []
    for k in np.argsort(-score, axis=None)[:4000]:
        i, j = np.unravel_index(k, score.shape)
        if all(np.hypot(*(shift[j] - x)) > 0.15 or abs(turns[i] - a) > np.radians(9) for a, x in out):
            out.append((turns[i], shift[j]))
            if len(out) == most:
                break
    return out


def slide(after, before, tree, a, x, tolerance):
    """처음 자리에서 점과 점을 겹쳐 간다 → (겹친 비율, 회전, 자리)"""
    for i in range(25):
        moved = after @ rotation(a).T + x
        d, k = tree.query(moved)
        near = d < max(tolerance, 0.25 * 0.8 ** i)
        if near.sum() < 60:
            break
        p, q = moved[near], before[k[near]]
        cp, cq = p.mean(0), q.mean(0)
        h = (p - cp).T @ (q - cq)
        da, old = np.arctan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1]), x
        a, x = a + da, rotation(da) @ (x - cp) + cq
        if i > 10 and abs(da) < 1e-6 and np.abs(x - old).max() < 1e-6:
            break
    return (tree.query(after @ rotation(a).T + x)[0] < tolerance).mean(), a, x


def settle(after, before, tree, normal, a, x, tolerance):
    """점을 벽 (선) 에 맞춘다 → match 가 돌려주는 것"""
    loose, wall = (np.inf, np.inf), normal.any(1)
    for _ in range(30):
        moved = after @ rotation(a).T + x
        d, k = tree.query(moved)
        n, e = normal[k], np.einsum("ij,ij->i", before[k] - moved, normal[k])
        w = wall[k] & (d < 0.12) & (np.abs(e) < tolerance)
        if w.sum() < 60:
            break
        spin = np.c_[-(moved - x)[:, 1], (moved - x)[:, 0]]
        j = np.c_[n, np.einsum("ij,ij->i", n, spin)][w]
        info = j.T @ j
        if np.linalg.cond(info) < 1e9:
            inverse = np.linalg.inv(info)
            loose = float(POINT * np.sqrt(np.linalg.eigvalsh(inverse[:2, :2])[-1])), float(POINT * np.sqrt(inverse[2, 2]))
        else:
            loose = np.inf, np.inf
        step = np.linalg.lstsq(j, e[w], rcond=None)[0]
        x, a = x + step[:2], a + step[2]
        if np.abs(step).max() < 1e-7:
            break
    moved = after @ rotation(a).T + x
    d, k = tree.query(moved)
    e = np.where(wall[k], np.abs(np.einsum("ij,ij->i", before[k] - moved, normal[k])), d)
    fit = (d < 0.12) & (e < tolerance)
    return np.array([x[0], x[1], a]), float(fit.mean()), float(np.sqrt((e[fit] ** 2).mean())) if fit.any() else np.inf, loose


def match(before, after, guess, tolerance=0.03, spread=24.0):
    """after 를 before 좌표로 옮기는 (x, y, yaw). guess = 바퀴로 어림한 값, 둘레 ±spread 도를 2도 간격으로 다 해 보고 떨어진 자리 (REACH) 도 훑는다.
    먼저 점과 점을 겹쳐 자리를 찾고, 마지막은 점을 벽 (선) 에 맞춘다 — 점끼리만 겹치면 라이다 점 간격 (몇 cm) 에 붙어 회전이 0.5도쯤 틀린다.
    돌려주는 것: 움직임, 맞은 점의 비율 (tolerance 안), 벽까지 거리 RMS, 벽 모양이 정해 주는 정밀도 (가장 약한 방향의 m, rad).
    나란한 벽 둘뿐인 통로처럼 어느 방향으로 밀어도 똑같이 겹치면 겹침과 RMS 는 좋은데 정밀도가 크게 나온다: 그 방향은 guess 가 그대로 남은 것이다.
    같은 모양이 되풀이되어 떨어진 자리에서도 비슷하게 겹치면 그 떨어진 거리가 정밀도다"""
    tree, turns = cKDTree(before), guess[2] + np.radians(np.arange(-spread, spread + 0.1, 2.0))
    tried = [slide(after, before, tree, a, np.array(guess[:2], float), tolerance) for a in turns] + [slide(after, before, tree, *s, tolerance) for s in starts(after, tree, guess, turns)]
    top, a, x = max(tried, key=lambda one: one[0])
    if np.hypot(*(x - guess[:2])) > 0.15:  # 어림한 곳에서 멀리 갔으면 그 둘레도 훑는다
        tried += [slide(after, before, tree, *s, tolerance) for s in starts(after, tree, x, turns)]
        top, a, x = max(tried, key=lambda one: one[0])
    normal = directions(before, tree)
    motion, overlap, rms, loose = settle(after, before, tree, normal, a, x, tolerance)
    done, far = [motion], lambda p, q: (np.hypot(*(p[:2] - q[:2])), abs(p[2] - q[2]))
    for _, q, p in (one for one in tried if one[0] > top - 2 * RIVAL):
        if any(d < 0.04 and turn < np.radians(1) for d, turn in (far(np.r_[p, q], one) for one in done)):
            continue
        other, score, *_ = settle(after, before, tree, normal, q, p, tolerance)  # 점끼리 겹치다 걸린 것은 벽에 맞추면 제자리로 온다
        done += [np.r_[p, q], other]
        d, turn = far(other, motion)
        if score > overlap - RIVAL and (d > 0.1 or turn > np.radians(3)):
            loose = max(loose[0], float(d)), max(loose[1], float(turn))
    return motion, overlap, rms, loose


def to_base(motion, mount_x):
    """라이다의 움직임 → 차체 원점의 움직임 (라이다가 차체 앞뒤로 mount_x 에 달림, 방향은 같음)"""
    x, y, a = motion
    return np.array([x + mount_x * (1.0 - np.cos(a)), y - mount_x * np.sin(a), a])
