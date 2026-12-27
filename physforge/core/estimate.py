"""Numerics of the inverse problem: global search, bounded least squares, and what the data can tell.

Everything here works in scaled coordinates u (0 = lower limit, 1 = upper limit of each unknown) and on
functions evaluate(list of u) -> list of residual vectors (None where the model gave no result), so that
the caller can calculate many points at once.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import partial

import numpy as np
from scipy.optimize import brentq, lsq_linear
from scipy.stats import t as student

# A weak pull towards the initial values. It only decides where the data say nothing: over the whole range
# of an unknown it adds 0.03^2 = 0.001 to a sum of squares in which 1 is one standard deviation.
PULL = 0.03
STEPS = (1, 3, 9)        # checked_jacobian: multiples of the finite-difference step that are compared
SHAKY = 0.3              # checked_jacobian: slopes less sure than this are also measured over longer steps ...
LONGEST = 0.1            # ... up to this fraction of the search range
DOUBT = 2.0              # knowledge: the possible error of the slopes is itself an estimate
MOST = 1e4               # multiplier: beyond this nothing is known
RANGE_SD = 0.5           # knowledge: the search range as weak knowledge, a standard deviation in units of the range
LOOK = 3.0               # unsteady: ratio of the distances at which a model is looked at
SMALL = 0.15             # ... in a smooth model what is left over is below this many standard deviations of the noise
CURVED = 0.2             # ... plus this part of the curvature seen at the next distance
BESIDE = 0.3             # ... plus this part of what a distance does, beyond one standard deviation
FAR = 3.0                # ... looked at until the model has changed by this many times the error that is left
WRONG = 0.3              # ... and slopes over different steps differ by less than this part of one standard deviation's effect
CLOUD = 0.1              # settle: widest cloud of points (standard deviation / range)
SHARE = 0.1              # ... never so narrow that jumps make up more than this share of the information of the slopes
SHRINK = 0.25            # ... smallest ratio of its variance from one round to the next
STILL = 0.3              # ... an answer that moves by less than this part of its standard deviation has settled
AROUND = 4.0             # looking around: first distance from the answer, in standard deviations; then twice as far each time
CHANGED = 0.7            # ... the model has to change by this part of what the slopes say, at both of the first two distances
NEARBY = (0.7, 0.8, 0.9, 1.1)   # ... if not, the mean of points at these parts of the distance counts instead
HOLLOW = 20.0            # jumps cannot make a hollow deeper than ln(places tried) below the smooth model, in minus log likelihood
ROUNDS = 14              # settle: ... most rounds; those in which the cloud still shrinks to less than half count half


def soften(r: np.ndarray, scale) -> np.ndarray:
    """Residuals whose squares are the soft-L1 loss: r near 0, sqrt(2 scale |r|) for outliers.

    scale: one number or one per residual; infinite leaves r as it is.
    """
    z = r / scale
    # sqrt(2 (sqrt(1 + z^2) - 1)) = |z| sqrt(2 / (sqrt(1 + z^2) + 1)), the form without cancellation
    return r * np.sqrt(2.0 / (np.sqrt(1.0 + z * z) + 1.0))


def soft_slope(r: np.ndarray, scale) -> np.ndarray:
    """d soften(r) / d r. Derivatives are taken of the plain residuals and multiplied by this: over a
    difference step a residual can move by several sigma, and the loss would bend equal effects differently."""
    q = np.sqrt(1.0 + (r / scale) ** 2)
    return np.sqrt((q + 1.0) / 2.0) / q


def cost(r) -> float:
    return np.inf if r is None or not np.all(np.isfinite(r)) else 0.5 * float(r @ r)


# --- global search ----------------------------------------------------------------------------------------
def cma_es(evaluate, start: np.ndarray, spread: float, budget: int, rng, population: int = 0, tol: float = 1e-4):
    """One run of CMA-ES in the unit box (Hansen, The CMA Evolution Strategy: A Tutorial, arXiv:1604.00772).

    evaluate(list of u) -> list of costs. Points outside the box are moved onto it and pay for the distance.
    Yields (evaluations, best cost, best u) after every generation.
    """
    n = len(start)
    lam = population or 4 + int(3 * np.log(n))
    mu = lam // 2
    w = np.log(lam / 2 + 0.5) - np.log(np.arange(1, mu + 1))
    w /= w.sum()
    mueff = 1.0 / np.sum(w ** 2)
    cc = (4 + mueff / n) / (n + 4 + 2 * mueff / n)
    cs = (mueff + 2) / (n + mueff + 5)
    c1 = 2 / ((n + 1.3) ** 2 + mueff)
    cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((n + 2) ** 2 + mueff))
    damps = 1 + 2 * max(0.0, np.sqrt((mueff - 1) / (n + 1)) - 1) + cs
    chi_n = np.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
    m, sigma, C = start.astype(float).copy(), spread, np.eye(n)
    pc, ps = np.zeros(n), np.zeros(n)
    best, best_u, used, gen = np.inf, m.copy(), 0, 0
    while used < budget:
        gen += 1
        d2, B = np.linalg.eigh(C)
        d = np.sqrt(np.maximum(d2, 1e-20))
        y = (rng.standard_normal((lam, n)) * d) @ B.T
        x = m + sigma * y
        inside = np.clip(x, 0.0, 1.0)
        f = np.array(evaluate(list(inside)), float)
        used += lam
        i = int(np.argmin(f))
        if f[i] < best:
            best, best_u = float(f[i]), inside[i].copy()
        yield used, best, best_u
        good = f[np.isfinite(f)]
        level = np.ptp(good) if len(good) > 1 else 1.0
        order = np.argsort(f + max(level, 1e-12) * np.sum(((x - inside) / 0.1) ** 2, axis=1), kind="stable")
        if not len(good):
            sigma = min(2 * sigma, 0.5)      # nothing could be calculated here: look further away
            continue
        yw = w @ y[order[:mu]]
        m = m + sigma * yw
        ps = (1 - cs) * ps + np.sqrt(cs * (2 - cs) * mueff) * (B @ ((B.T @ yw) / d))
        hs = np.linalg.norm(ps) / np.sqrt(1 - (1 - cs) ** (2 * gen)) < (1.4 + 2 / (n + 1)) * chi_n
        pc = (1 - cc) * pc + hs * np.sqrt(cc * (2 - cc) * mueff) * yw
        ys = y[order[:mu]]
        C = ((1 - c1 - cmu) * C + c1 * (np.outer(pc, pc) + (not hs) * cc * (2 - cc) * C) + cmu * (ys.T * w) @ ys)
        C = 0.5 * (C + C.T)
        sigma *= np.exp(min(1.0, (cs / damps) * (np.linalg.norm(ps) / chi_n - 1)))
        if sigma * d.max() < tol or (len(good) == lam and np.ptp(f) < 1e-9 * max(1.0, abs(best))):
            return


# --- bounded least squares --------------------------------------------------------------------------------
@dataclass
class Fit:
    """r and J after the loss (soften); the first rows are the measurements."""
    u: np.ndarray
    r: np.ndarray
    J: np.ndarray
    cost: float
    converged: bool
    iterations: int
    doubt: np.ndarray | None = None      # possible error of J, once it has been checked
    # only if the model jumps and the answer is that of a cloud of points (settle)
    extra: np.ndarray | None = None      # two covariances of u from the jumps (knowledge)
    jitter: float = 0.0                  # their size / noise
    apart: float = 0.0                   # remaining error / noise, without allowing for the jumps
    spread: np.ndarray | None = None     # covariance of the cloud
    bank: list | None = None             # all points tried
    works: bool = True                   # the model can be calculated here
    moved: bool = False                  # ... but not at the answer itself; this is close to it
    weight: np.ndarray | None = None     # of every residual: noise / (noise and jumps together)


def jacobian(evaluate, u: np.ndarray, r: np.ndarray, free: np.ndarray, step: float) -> np.ndarray:
    """Central differences (one-sided at a limit). A step of the same size for all: the model has its own noise."""
    points, plan = [], []
    for j in np.flatnonzero(free):
        for side in (1, -1):
            x = u.copy()
            x[j] = np.clip(u[j] + side * step, 0.0, 1.0)
            if x[j] != u[j]:
                plan.append((j, x[j]))
                points.append(x)
    J = np.zeros((len(r), len(u)))
    found: dict = {}
    for (j, x), rx in zip(plan, evaluate(points)):
        if rx is not None and np.all(np.isfinite(rx)):
            found.setdefault(j, []).append((x, rx))
    for j, side in found.items():
        (x1, r1), (x0, r0) = side if len(side) == 2 else (side[0], (u[j], r))
        J[:, j] = (r1 - r0) / (x1 - x0)
    return J


def slopes(evaluate, u, plain, free, step, scale) -> np.ndarray:
    """d soften(residuals) / d u. An evaluate with nuisance unknowns of its own gives `near(u)`, the residuals
    with those held, and `project(J, weights)`, which takes out what they would follow."""
    near, project = getattr(evaluate, "near", None), getattr(evaluate, "project", None)
    w = soft_slope(plain, scale)
    J = jacobian(near(u) if near else evaluate, u, plain, free, step) * w[:, None]
    return project(J, w) if project else J


def checked_jacobian(evaluate, u, plain, free, step, scale):
    """The slopes for judging a result, and how much they can be wrong: (J, doubt).

    A calculation has its own small noise (time steps, contacts that switch, iterations that stop), which a
    difference over a short step turns into slopes that are not there. The same slopes over three times the
    step differ by that noise, or by the curvature of the model; neither is information. Steps of 1, 3 and 9
    are tried and each unknown keeps the neighbours that agree best; if even those differ much, the noise is
    larger than usual and still longer steps are tried.
    """
    J = [slopes(evaluate, u, plain, free, k * step, scale) for k in STEPS]
    k = STEPS[-1]
    while True:
        gaps = np.array([np.linalg.norm(a - b, axis=0) for a, b in zip(J, J[1:])])
        gaps[np.isnan(gaps)] = np.inf                       # not measured over the longer steps
        best = np.argmin(gaps, axis=0)
        i = np.arange(len(u))
        chosen = np.array(J)[best, :, i].T
        doubt = chosen - np.array(J)[best + 1, :, i].T
        shaky = free & (gaps[best, i] > SHAKY * np.linalg.norm(chosen, axis=0))
        k *= 3
        if not shaky.any() or k * step > LONGEST:
            return chosen, doubt
        J.append(np.where(shaky, slopes(evaluate, u, plain, shaky, k * step, scale), np.nan))


def least_squares(evaluate, u0: np.ndarray, free: np.ndarray, step: float, iterations: int = 30,
                  xtol: float = 1e-5, ftol: float = 1e-7, on_step=None, scale: np.ndarray | float = np.inf,
                  reuse: float = 0.0) -> Fit | None:
    """Levenberg-Marquardt in the unit box; three damping values are tried at once.

    evaluate gives plain residuals; scale: loss scale of every residual (infinite: least squares);
    reuse: the slopes are kept while u stays this close to where they were calculated.
    """
    def soft(x):
        return None if x is None else soften(x, scale)

    u = u0.copy()
    plain = evaluate([u])[0]
    r = soft(plain)
    if not np.isfinite(cost(r)):
        return None
    damping, converged, k = 1e-2, False, 0
    J, at = slopes(evaluate, u, plain, free, step, scale), u
    for k in range(1, iterations + 1):
        g, H = J.T @ r, J.T @ J
        # an unknown at a limit stays there while the residuals push it outwards
        move = free & ~((u <= 0) & (g > 0)) & ~((u >= 1) & (g < 0))
        i = np.flatnonzero(move)
        if not len(i) or np.max(np.abs(g[i])) == 0:
            converged = True
            break
        Hi, size = H[np.ix_(i, i)], np.maximum(np.diag(H)[i], 1e-12 * max(H.max(), 1e-300))
        trial, lams = [], damping * np.array([1e-2, 1.0, 1e2])
        for lam in lams:
            x = u.copy()
            x[i] = np.clip(x[i] - np.linalg.solve(Hi + lam * np.diag(size), g[i]), 0.0, 1.0)
            trial.append(x)
        results = evaluate(trial)
        costs = [cost(soft(x)) for x in results]
        b, old = int(np.argmin(costs)), cost(r)
        if not costs[b] < old:
            if damping > 1e6 or max(np.max(np.abs(x - u)) for x in trial) < xtol:
                converged = True
                break
            damping *= 1e5
            continue
        moved = np.max(np.abs(trial[b] - u))
        u, plain, damping = trial[b], results[b], float(np.clip(lams[b], 1e-9, 1e9))
        r = soft(plain)
        if np.max(np.abs(u - at)) > reuse:
            J, at = slopes(evaluate, u, plain, free, step, scale), u
        if on_step:
            on_step(k, costs[b], u)
        if moved < xtol or old - costs[b] < ftol * max(old, 1e-300):
            converged = True
            break
    return Fit(u, r, J, cost(r), converged, k)


# --- models that jump ---------------------------------------------------------------------------------------
# Contacts that switch, adaptive steps and iterations that stop early make a calculation jump by a little when an
# unknown moves by a little. With many samples even jumps far below the noise give the sum of squares accidental
# hollows; least squares ends in one of them, and the slopes measured there say it is sharp. Such a model is
# replaced by the best smooth one through a cloud of points as wide as the answer is uncertain (statistical
# linearisation: Chada, Chen, Sanz-Alonso, arXiv:2010.13299; regression in place of differences: Cartis, Fiala,
# Marteau, Roberts, arXiv:1804.00154; a width that does not fall below what the jumps allow: Larson, Menickelly,
# Shi, arXiv:2401.10121).
def information(J: np.ndarray, r: np.ndarray, size: int) -> tuple:
    """J^T J with the search range as weak knowledge, and (remaining error / noise)^2, at least 1."""
    s2 = max(1.0, float(np.sum(r[:size] ** 2)) / max(size - J.shape[1], 1))
    return J.T @ J + np.eye(J.shape[1]) * s2 / RANGE_SD ** 2, s2


def covariance(J: np.ndarray, r: np.ndarray, size: int) -> np.ndarray:
    H, s2 = information(J, r, size)
    return np.linalg.inv(H) * s2


def unsteady(evaluate, fit: Fit, look: np.ndarray, step: float, scale, size: int) -> bool:
    """Does the model jump on the scale of the uncertainty of the answer?

    First the slopes over steps of 1, 3 and 9 (those of checked_jacobian): what differs between them grows with the
    step in a smooth model, and falls if it comes from jumps. Slopes that are not there make the answer look sharp.
    Then pairs of points on both sides of the answer, along the direction in which the slopes over different steps
    differ most beside the uncertainty: from far away to one standard deviation, each distance a third of the one before.
    In a smooth model what the mean of a pair differs by falls at least with the square of the distance, and what their
    difference has beyond a slope with its cube; jumps do not get smaller. What is small beside what the distance
    really does does not matter: the answer cannot be there. Within one standard deviation it has to do what the slopes say.
    Farther than where the model has changed by a multiple of the error that is left (jumps are in both) nothing is
    asked: a vibration is smooth and yet wraps around far from the answer.
    The middle of the pairs is a little inside of the range, and they reach as far as the model can be calculated."""
    i = np.flatnonzero(look)
    if not len(i):
        return False
    u, plain = fit.u[i], evaluate([fit.u])[0]
    if plain is None:
        return True
    step = min(step, 2 * LONGEST / STEPS[-1])
    J1, J3, J9 = (slopes(evaluate, fit.u, plain, look, k * step, scale)[:size, i] for k in STEPS)
    L = np.linalg.cholesky(covariance(J1, fit.r, size))
    if np.linalg.norm((J3 - J1) @ L, 2) > WRONG + np.linalg.norm((J9 - J3) @ L, 2) / 3:      # curvature: 1/9, or 1/3 at a limit
        return True
    v = L @ np.linalg.svd((J9 - J1) @ L, full_matrices=False)[2][0]     # where the slopes differ most
    middle = np.clip(u, CLOUD / 5, 1 - CLOUD / 5)
    room = np.minimum(middle, 1 - middle)
    v = np.clip(v * CLOUD / np.max(np.abs(v)), -room, room)
    far = np.linalg.norm(np.linalg.solve(L, v))
    levels = int(np.clip(np.ceil(np.log(far) / np.log(LOOK)), 3, 9))
    away = far / LOOK ** np.arange(levels, -1, -1)          # in standard deviations of the answer
    v /= far
    points = np.repeat(fit.u[None], 2 * len(away) + 1, axis=0)
    points[:, i] = middle
    points[1:, i] += np.outer(np.repeat(away, 2) * np.tile([1, -1], len(away)), v)
    got = evaluate(list(points))
    bad = [k for k, x in enumerate(got) if x is None or not np.all(np.isfinite(x))]
    if bad:
        away = away[:(bad[0] - 1) // 2]
        if bad[0] == 0 or len(away) < 3:
            return True                                     # cannot be seen
    R = np.array(got[:2 * len(away) + 1])[:, :size]
    g = soft_slope(R[0], np.broadcast_to(scale, len(got[0]))[:size])
    pairs = ((R[1:] - R[0]) * g).reshape(len(away), 2, size)
    effect = np.linalg.norm(pairs, axis=2).min(axis=1)
    limit = FAR * np.sqrt(size * information(J1, fit.r, size)[1])
    last = next((a for a in range(1, len(effect)) if effect[a] > limit), len(effect))
    even, odd = pairs.mean(axis=1), (pairs[:, 0] - pairs[:, 1]) / 2
    if np.array_equal(middle, u):
        told = J1 @ v                                       # by one standard deviation, if the slopes are true
        off = np.linalg.norm(odd / away[:, None] - told, axis=1) - WRONG * max(np.linalg.norm(told), 1) - SMALL / away
        if np.any(off[away <= 1] > 0):
            return True
    for part, k in ((even, LOOK ** 2), (odd[:-1] - odd[1:] / LOOK, LOOK ** 3)):
        for a in range(min(last, len(part) - 1)):
            most = part[a + 1] / k                           # what falls faster (exponentials) is smooth as well
            left = np.linalg.norm(part[a] - np.clip(part[a], np.minimum(most, 0), np.maximum(most, 0)))
            if left > SMALL + CURVED * np.linalg.norm(most) + BESIDE * max(effect[a] - 1, 0):
                return True
    return False


def certain(B: np.ndarray, N: np.ndarray) -> np.ndarray:
    """M such that B M has only the information the jumps did not make: 0 <= (B M)^T (B M) <= B^T B.
    N: what they add to B^T B on average; twice that is taken away (DOUBT), as it is an estimate itself."""
    e, V = np.linalg.eigh(B.T @ B)
    k = e > 1e-12 * max(e[-1], 1e-300)
    V, d = V[:, k], np.sqrt(e[k])
    w, Q = np.linalg.eigh((V / d).T @ N @ (V / d))
    return (V / d) @ (Q * np.sqrt(np.clip(1 - DOUBT * w, 0, 1))) @ Q.T @ (V * d).T


def capped(C: np.ndarray, most: float) -> np.ndarray:
    """The covariance C, in no direction wider than most: information is added."""
    S = np.linalg.inv(np.linalg.inv(C) + np.eye(len(C)) / most ** 2)
    return (S + S.T) / 2


def cloud(rng, u: np.ndarray, S: np.ndarray, pairs: int) -> np.ndarray:
    """Pairs of points on both sides of u with covariance S, folded back into the unit box. At a limit the
    middle moves inwards: folded pairs would lie on each other."""
    n, L, sd = len(u), np.linalg.cholesky(S), np.sqrt(np.diag(S))
    mid = np.clip(u, sd, 1 - sd)
    Z = np.vstack([np.linalg.qr(rng.normal(size=(n, n)))[0] for _ in range(-(-pairs // n))])[:pairs] * np.sqrt(n)
    Z *= np.sqrt(np.linspace(0.5, 1.5, pairs))[rng.permutation(pairs), None]        # different distances show the curvature
    x = np.abs(np.vstack([mid + Z @ L.T, mid - Z @ L.T]))
    return np.clip(np.where(x > 1, 2 - x, x), 0.0, 1.0)


def regression(U: np.ndarray, R: np.ndarray) -> tuple | None:
    """R = c + B x + (squares), x = U - middle: middle, the rows that make c and B out of R, c, B, what is left,
    degrees of freedom. Without the squares if there are few points; None if there are too few."""
    n, K = U.shape[1], len(np.unique(U.round(12), axis=0))
    mid, sd = U.mean(axis=0), np.maximum(U.std(axis=0), 1e-12)
    x = (U - mid) / sd
    for X in (np.c_[np.ones(len(U)), x, x ** 2], np.c_[np.ones(len(U)), x]):
        w = np.linalg.svd(X / np.maximum(np.linalg.norm(X, axis=0), 1e-300), compute_uv=False)
        if K > X.shape[1] + 1 and w[-1] > 1e-3 * w[0]:
            P = np.linalg.pinv(X)
            W = P @ R
            return mid, P[0], P[1:n + 1] / sd[:, None], W[0], (W[1:n + 1] / sd[:, None]).T, R - X @ W, K - X.shape[1]
    return None


def settle(evaluate, u: np.ndarray, look: np.ndarray, move: np.ndarray, scale, size: int, blocks: np.ndarray, seed: int = 0,
           bank: list | None = None, spread: np.ndarray | None = None, confirm: bool = True, on_round=None) -> Fit | None:
    """Least squares on the smooth part of a model that jumps: Gauss-Newton with c and B of a regression.

    look: unknowns the cloud extends over; move: those that are fitted; size: number of measurements;
    blocks: a number per residual, the same where the jumps are of the same size; bank, spread: points and cloud to
    begin with; confirm: the answer has settled only if new points agree. r and J of the Fit are those of the
    smooth model with every residual in units of noise and jumps together; its cost is minus the log likelihood.
    What is not fitted stays exactly where it is; if the model cannot be calculated at the answer or, with that held,
    close to it, works is False. None if too little can be calculated around u."""
    rng, i = np.random.default_rng(seed), np.flatnonzero(look)
    n, u, bank = len(i), u.copy(), [] if bank is None else bank
    K, go = 4 * n + 4, np.flatnonzero(move[i])
    C = np.eye(n) if spread is None else spread
    more, fails, f, done, here = False, 0, None, None, None
    turn, spent = 0, 0.0
    while spent < ROUNDS:
        turn, spent = turn + 1, spent + 1
        S = capped(C, CLOUD)
        L, sd = np.linalg.cholesky(S), np.sqrt(np.diag(S))
        middle = np.clip(u[i], sd, 1 - sd)

        def around():
            if not bank:
                return []
            b = np.array(bank)
            far = np.sum(np.linalg.solve(L, (b[:, i] - middle).T) ** 2, axis=0)
            return np.flatnonzero((far < 2 * n + 4) & np.all(np.delete(b - u, i, axis=1) == 0, axis=1))
        near, fresh = around(), False
        if len(near) < K or more:
            points = np.repeat(u[None], K, axis=0)
            points[:, i] = cloud(rng, u[i], S, K // 2)
            bank.extend(points)
            near, fresh = around(), True
        got = evaluate([bank[k] for k in near])
        good = [k for k, x in enumerate(got) if x is not None and np.all(np.isfinite(x))]
        found = regression(np.array([bank[near[k]][i] for k in good]), np.array([got[k] for k in good])) if len(good) > n + 2 else None
        if found is None:                                   # back to where the model can be calculated
            fails, more = fails + 1, True
            if fails > 5:
                break
            if len(good) < 0.5 * len(near):
                C = C / 4
                if here is not None:
                    u[i[go]] = (u[i[go]] + here[go]) / 2
            continue
        mid, p0, p1, c, B, left, dof = found
        s2 = np.sum(left ** 2, axis=0) / dof                # variance of the jumps, one for each block
        s2 = (np.bincount(blocks, s2) / np.maximum(np.bincount(blocks), 1))[blocks]
        s2[size:] = 0                                       # prior knowledge does not jump
        w = 1 / np.sqrt(1 + s2)
        r, g = soften(c * w, scale), soft_slope(c * w, scale) * w
        B = B * g[:, None]
        if hasattr(evaluate, "project"):
            B = evaluate.project(B, g)
        M = certain(B, p1 @ p1.T * np.sum(g ** 2 * s2))
        A = B @ M
        H, m2 = information(A, r, size)
        Ci = np.linalg.inv(H)
        step = u[i] - mid                                   # from the middle; what is not fitted stays
        if len(go):
            step[go] = 0
            weak = np.eye(len(go)) * np.sqrt(m2) / RANGE_SD
            step[go] = lsq_linear(np.vstack([A[:, go], weak]), -np.r_[r + A @ step, weak @ (mid - u[i])[go]],
                                  (-mid[go] - 1e-12, 1 - mid[go] + 1e-12)).x
        step += mid - u[i]
        step *= min(1.0, 2 / max(np.sqrt(step @ np.linalg.solve(S, step)), 1e-300))        # not far beyond the cloud
        # what every single point has done to the answer, through c and through B: errors that belong together stay so
        e = left * g
        push = (p0[:, None] * (e @ A) + p1.T @ M * (e @ (r + A @ (u[i] + step - mid)))[:, None]) @ Ci
        extra = push.T @ push * len(e) / dof
        # what was measured may have jumped as well, and where samples jump together that is more than r and J count
        a = e @ A @ Ci
        q, Q = np.linalg.eigh(a.T @ a / dof - Ci @ (A.T * (g ** 2 * s2)) @ A @ Ci)
        together = (Q * np.maximum(q, 0)) @ Q.T
        shake, width = np.sqrt(np.diag(extra)), np.sqrt(np.diag(Ci) * m2 + np.diag(extra))
        still = not len(go) or np.max(np.abs(step) / np.maximum(np.hypot(STILL * width, 2 * shake), 1e-300)) < 1
        # the next cloud: as wide as the answer is uncertain, but not so narrow that the jumps outweigh the slopes
        want = capped(Ci * max(m2, np.sum(g ** 2 * s2) / (SHARE * K)), CLOUD)
        ratio, Q = np.linalg.eigh(np.linalg.solve(L, np.linalg.solve(L, want).T))
        spent -= 0.5 * (ratio[0] < 0.5)
        here, old, was = mid, C, u[i]
        C = L @ (Q * np.clip(ratio, SHRINK, 1 / SHRINK)) @ Q.T @ L.T
        u = u.copy()
        u[i] = np.clip(u[i] + step, 0.0, 1.0)
        at = partial(reading, i=i, mid=mid, r=r, A=A, p0=p0, p1=M.T @ p1, g=g, s2=s2, size=size, extra=extra, together=together,
                     sided=(middle != was) | (len(good) < len(near)), spread=old, bank=bank, iterations=turn,
                     settled=still and ratio[0] >= 0.5 and ratio[-1] <= 4 and (fresh or not confirm))
        f = at(u)
        if on_round:
            on_round(turn, f)
        if f.converged:
            done = f, at
            if not confirm or np.max(shake / width) < 0.7:   # otherwise more points still help
                break
        more = still or not fresh                           # the same points again would give the same answer
    if f is None:
        return None
    if not f.converged and done:
        f, at = done
    place = within_reach(evaluate, f.u, i[go], bank)
    if place is None:
        f.works = False
    elif place is not f.u:
        f = at(place)
        f.moved = True
    return f


def reading(u: np.ndarray, i, mid, r, A, p0, p1, g, s2, size, extra, together, sided, settled, **rest) -> Fit:
    """The smooth model r + A (u - mid) that settle has found, read at u. All that depends on u is worked out here, so that
    an answer that has been moved is judged by what it is there. p0, p1: how the jumps get into r and A; g, s2: slope
    of the loss and variance of the jumps for every residual; sided: the points lie to one side of u. Slow jumps then draw
    the answer towards the middle of the points by an unknown part of the way, so all of it is added to the covariance."""
    d, w = u[i] - mid, 1 / np.sqrt(1 + s2)
    last = r + A @ d
    own = float(np.sum((p0 + d @ p1) ** 2))                  # part of the variance of a jump that is left in last, and so in its cost
    J, whole, aside = np.zeros((len(r), len(u))), np.zeros((2, len(u), len(u))), np.where(sided, d, 0)
    J[:, i], whole[0][np.ix_(i, i)], whole[1][np.ix_(i, i)] = A, extra + np.outer(aside, aside), together
    return Fit(u, last, J, cost(last) + 0.5 * float(np.sum(np.log1p(s2)) - own * np.sum(g ** 2 * s2)),
               bool(settled and own <= 1),                   # else a single calculation would say more about this place
               doubt=np.zeros_like(J), extra=whole, jitter=float(np.sqrt(np.mean(s2[:size]))),
               apart=float(np.sqrt(np.sum((last / w)[:size] ** 2) / max(size - len(i), 1))), weight=w, **rest)


def within_reach(evaluate, u: np.ndarray, go: np.ndarray, places: list) -> np.ndarray | None:
    """u, or if the model cannot be calculated there, where it can be on the way to the closest of places. Only the
    unknowns go move; None if nothing can be calculated there."""
    def works(us):
        return [r is not None and np.all(np.isfinite(r)) for r in evaluate(us)]
    if works([u])[0]:
        return u
    if not len(go):
        return None
    P = np.repeat(u[None], len(places), axis=0)
    P[:, go] = np.array(places)[:, go]
    P = np.unique(P, axis=0)
    P = P[np.argsort(np.linalg.norm((P - u)[:, go] / np.maximum(np.ptp(P[:, go], axis=0), 1e-12), axis=1))]
    size = 4 * len(u) + 4
    a = next((x for k in range(0, len(P), size) for x, ok in zip(P[k:k + size], works(P[k:k + size])) if ok), None)
    if a is None:
        return None
    b = u
    for _ in range(6):
        a, b = ((a + b) / 2, b) if works([(a + b) / 2])[0] else (a, (a + b) / 2)
    return a


# --- what the data can tell --------------------------------------------------------------------------------
@dataclass
class Knowledge:
    """Everything per unknown, widths in units of the wanted precision (1 = just precise enough)."""
    misfit: float                       # remaining error / noise
    half: np.ndarray                    # 95 % half width
    alone: np.ndarray                   # the same if all other unknowns were known
    correlation: np.ndarray
    directions: list                    # combinations known less precisely than wanted: their 95 % half axes
    leans_on: dict                      # unknown -> the one group of data that determines it
    varies: np.ndarray                  # differences between the groups set the width


def multiplier(answer: np.ndarray, moves: np.ndarray) -> float:
    """c with |error| < c sqrt(jackknife variance) in 95 % of cases.

    The errors z of the groups are independent and normal. answer: what they do to the value (error = answer z);
    moves: what they do to the shifts seen when one group is left out (one row per group). Both are linear, so
    P(error^2 > c^2 variance) is that of one quadratic form in z with one positive eigenvalue; Craig's formula for
    erfc makes it a single integral. Groups that all tell equally much give Student's t with (groups - 1) degrees
    of freedom. With few groups for many unknowns, or groups that tell different things, less can be seen from
    how they differ, and c is larger."""
    g = len(moves)
    Y = np.vstack([answer, (moves - moves.mean(axis=0)) * np.sqrt((g - 1) / g)])
    size = np.linalg.norm(Y[0])
    if size == 0:
        return 0.0
    w, V = np.linalg.eigh(Y @ Y.T / size ** 2)
    root = V * np.sqrt(np.maximum(w, 0))
    sin2 = np.sin((np.arange(200) + 0.5) * np.pi / 400) ** 2

    def outside(c):
        e = np.linalg.eigvalsh((root.T * np.append(1.0, np.full(g, -c * c))) @ root)
        if e[-1] <= 0:
            return 0.0
        return float(np.mean(np.exp(-0.5 * np.sum(np.log1p(np.maximum(-e[:-1], 0.0)[:, None] / (e[-1] * sin2)), axis=0))))
    return brentq(lambda c: outside(c) - 0.05, 0.0, MOST, xtol=1e-3) if outside(MOST) < 0.05 else MOST


def jackknife(shifts: np.ndarray, C: np.ndarray, back: list, info: list, ways: list, rows: list, alone: np.ndarray) -> np.ndarray:
    """95 % half widths from the shifts of the answer when one group of data is left out (one row for each group in rows).

    C: covariance of the answer; back[k], info[k]: covariance without group k, information of group k.
    ways: how the data may be wrong, each as one matrix per group (what independent unit errors do to J^T r of
    that group). The widest is used: which one is true is not known.
    alone: unknowns that one group is needed for. That group cannot be compared with others; the shifts are taken
    as if all groups told equally much, and the user is told what the value leans on."""
    g, n = shifts.shape
    spread = np.sqrt((g - 1) / g * np.sum((shifts - shifts.mean(axis=0)) ** 2, axis=0))
    c = np.where(alone, student.ppf(0.975, g - 1), 0.0)
    for way in ways:
        ends = np.cumsum([0] + [w.shape[1] for w in way])
        answer = C @ np.hstack(way)                                              # unknowns x errors
        moves = []
        for k in rows:
            move = -back[k] @ (info[k] @ answer)
            move[:, ends[k]:ends[k + 1]] += back[k] @ way[k]
            moves.append(move)
        moves = np.array(moves)                                                  # groups x unknowns x errors
        for j in np.flatnonzero(~alone):
            c[j] = max(c[j], multiplier(answer[j], moves[:, j]))
    return c * spread


def ways_to_be_wrong(A: np.ndarray, division: np.ndarray, names: np.ndarray, columns: np.ndarray | None) -> list:
    """For jackknife: every sample by itself; every column of a record as a whole; every record with values of its own."""
    alone, shifted, own = [], [], []
    size = np.linalg.norm(A, axis=0)
    for name in names:
        k = division == name
        G = A[k].T @ A[k]
        w, V = np.linalg.eigh(G)
        alone.append(V * np.sqrt(np.maximum(w, 0)))
        c = np.zeros(k.sum(), int) if columns is None else columns[k]
        shifted.append(np.stack([A[k][c == q].sum(axis=0) / np.sqrt(np.sum(c == q)) for q in np.unique(c)], axis=1))
        own.append(G / np.where(size > 0, size, 1.0))
    return [alone, shifted, own]


def knowledge(J: np.ndarray, r: np.ndarray, groups: np.ndarray, prior: np.ndarray, precision: np.ndarray,
              refits: tuple | None = None, misfit: float | None = None, doubt: np.ndarray | None = None,
              columns: np.ndarray | None = None, extra: np.ndarray | None = None) -> Knowledge:
    """J, r: measurements only (in units of the noise); prior: 1/sigma of prior knowledge in u (0: none);
    precision: wanted half width in u; groups: which record or segment every residual belongs to, or a list
    of such divisions, the first of which decides what an unknown leans on;
    refits: if that was done, (which part every residual belongs to, {part: u found without it});
    columns: a number per residual, the same for all samples of one recorded quantity in one segment;
    doubt: possible error of J (checked_jacobian): what it could explain is not counted as information;
    extra: two covariances of u from a model that jumps (settle): what is on top of what the measurements leave
    open, and what is on top of independent noise. Differences between the groups may show the second, not the first.

    The search range itself is weak knowledge (a standard deviation of half the range, so that an unknown
    without any data gets a 95 % interval as wide as the range)."""
    n = J.shape[1]
    m = len(r)
    ssr = float(r @ r)
    misfit = float(np.sqrt(ssr / max(m - n, 1))) if misfit is None else misfit
    s2 = max(misfit ** 2, 1.0)
    T = precision
    A = (J * T) / np.sqrt(s2)
    H = A.T @ A
    if doubt is not None:
        D = (doubt * T) / np.sqrt(s2)
        e, Q = np.linalg.eigh(H - DOUBT * D.T @ D)
        H = (Q * np.maximum(e, 0.0)) @ Q.T
    H += np.diag((prior * T) ** 2 + (T / RANGE_SD) ** 2)
    w, V = np.linalg.eigh(H)
    C = (V / w) @ V.T
    q = student.ppf(0.975, max(m - n, 1))
    sd = np.sqrt(np.diag(C))
    X, Y = np.zeros((2, n, n)) if extra is None else extra / np.outer(T, T)
    half = q * np.sqrt(np.diag(C + Y))
    shake = q * np.sqrt(np.diag(X))
    alone = np.hypot(q / np.sqrt(np.diag(H)), shake)
    whole = C + X + Y
    correlation = whole / np.sqrt(np.outer(np.diag(whole), np.diag(whole)))
    axes, Q = (1 / w, V) if extra is None else np.linalg.eigh(whole)
    directions = [Q[:, i] * q * np.sqrt(axes[i]) for i in range(n) if q * np.sqrt(axes[i]) > 1]
    # Real errors are not independent noise: neighbouring samples and whole records are wrong together.
    # Leaving out one group at a time (a jackknife, one Gauss-Newton step each) measures that directly.
    leans, varies = {}, np.zeros(n, bool)
    divisions = list(groups) if isinstance(groups, list) else [groups]
    if refits is not None and len(refits[1]) >= 4:
        divisions.append(refits[0])
    for d, division in enumerate(divisions):
        names = np.unique(division)
        shifts, back, info, needed = [], [], [], np.zeros(n, bool)
        for name in names:
            k = division == name
            info.append(A[k].T @ A[k])
            Hk = H - info[-1]
            wk, Vk = np.linalg.eigh(0.5 * (Hk + Hk.T))
            wk = np.maximum(wk, 1e-12 * w[-1])
            without = q * np.sqrt(np.einsum("ij,j,ij->i", Vk, 1 / wk, Vk))
            for j in np.flatnonzero((q * sd <= 1) & (without > 1)):
                needed[j] = True
                if d == 0:
                    leans.setdefault(int(j), []).append(name)
            known = np.where(q / np.sqrt(wk) <= 1, 1 / wk, 0.0)      # what the rest cannot tell cannot be compared
            back.append((Vk * known) @ Vk.T)
            shifts.append(back[-1] @ (A[k].T @ (r[k] / np.sqrt(s2))))
        rows = list(range(len(names)))
        if refits is not None and division is refits[0]:              # really fitted without them: no longer linear
            rows = [i for i in rows if names[i] in refits[1]]
            shifts = [refits[1][names[i]] / T for i in rows]
        if len(rows) < 2:
            continue
        wide = jackknife(np.array(shifts), C, back, info, ways_to_be_wrong(A, division, names, columns), rows, needed)
        varies |= (half <= 1) & (wide > 1)
        half = np.maximum(half, wide)
    return Knowledge(misfit, np.hypot(half, shake), alone, correlation, directions, leans, varies)
