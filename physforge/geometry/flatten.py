"""Curves to polylines with a guaranteed distance bound (used for DXF drawings).

Every curve is turned into (rational) Bezier pieces: B-splines through their blossoms (de Boor),
paths from ezdxf directly. A piece is halved (de Casteljau) until all its control points lie
within ``tol`` of the chord between its end points. With positive weights a rational Bezier lies
inside the convex hull of its control points, so the curve then lies within ``tol`` of that chord,
and every point of the chord within ``tol`` of the curve: the polyline is within ``tol`` of the
curve both ways. ``tol`` is a fraction of the curve's own size (a lower bound taken from the points
found), so it does not depend on where the curve sits or how it is weighted.

Numbers are kept so that no step loses the curve:
* a piece is (points, log-weights, origin): points are Euclidean and relative to the origin (a
  control point taken from the input), weights are logarithms, so any positive weight works
  without overflow, underflow or a floor;
* every combination of two control points is a convex combination, done with weights relative to
  the larger one;
* pieces are put in standard form (weights w_i c^i with w_0 = w_n), which keeps the curve and its
  control points but spreads the parameter evenly;
* a piece still not flat after MAX_DEPTH halvings is an error, never accepted.
"""
from __future__ import annotations

import numpy as np

CURVE_REL_TOL = 2e-5           # largest distance polyline <-> curve, as a fraction of the curve's size
MAX_POINTS = 1_000_000         # per curve; more means the drawing is unusable as a solid outline
MAX_DEPTH = 52                 # halvings of one piece: parameters stay exact dyadic fractions
GAP_REL = 1e-9                 # two points of one curve coincide when closer than this x its size
_EPS = np.finfo(float).eps


class FlattenError(ValueError):
    pass


def dist(a, b) -> float:
    """Distance of two points without squaring (no overflow or underflow at any finite size)."""
    d = np.asarray(a, float)[..., :2] - np.asarray(b, float)[..., :2]
    return float(np.hypot(d[..., 0], d[..., 1]))


def _size(P) -> float:
    P = np.asarray(P, float).reshape(-1, 2)
    return dist(P.max(0), P.min(0)) if len(P) else 0.0


def _mix(Ea, La, Eb, Lb, a=0.5):
    """(1-a) * A + a * B of two weighted points (Euclidean E, log-weight L), elementwise."""
    with np.errstate(divide="ignore"):
        la = La + np.log1p(-a) if np.ndim(a) or a != 1.0 else np.full_like(La, -np.inf)
        lb = Lb + np.log(a)
    m = np.maximum(la, lb)
    wa = np.exp(la - m)
    wb = np.exp(lb - m)
    s = wa + wb
    return (wa[..., None] * Ea + wb[..., None] * Eb) / s[..., None], m + np.log(s)


def _standard(L: np.ndarray) -> np.ndarray:
    """Log-weights of pieces (m, n+1) in standard form (w_0 = w_n), largest 0."""
    n = L.shape[1] - 1
    if n > 0:
        L = L + np.arange(n + 1)[None, :] * ((L[:, :1] - L[:, -1:]) / n)
    return L - L.max(axis=1, keepdims=True)


def _halves(E, L):
    """de Casteljau split at the parameter midpoint of a batch of pieces."""
    n = E.shape[1]
    El, Er = np.empty_like(E), np.empty_like(E)
    Ll, Lr = np.empty_like(L), np.empty_like(L)
    ce, cl = E, L
    for r in range(n):
        El[:, r], Ll[:, r] = ce[:, 0], cl[:, 0]
        Er[:, n - 1 - r], Lr[:, n - 1 - r] = ce[:, -1], cl[:, -1]
        if r < n - 1:
            ce, cl = _mix(ce[:, :-1], cl[:, :-1], ce[:, 1:], cl[:, 1:])
    return (El, Ll), (Er, Lr)


def _chord_deviation(P: np.ndarray) -> np.ndarray:
    """Largest distance of the inner control points from the chord, per piece (P: (m, n, 2))."""
    if P.shape[1] <= 2:
        return np.zeros(len(P))
    A, B = P[:, :1], P[:, -1:]
    d = B - A
    L2 = (d * d).sum(-1)
    inner = P[:, 1:-1]
    s = np.where(L2 > 0, ((inner - A) * d).sum(-1) / np.where(L2 > 0, L2, 1.0), 0.0)
    q = A + np.clip(s, 0.0, 1.0)[..., None] * d
    return np.linalg.norm(inner - q, axis=-1).max(1)


def _flatten_group(E, L, first, tol, budget):
    """(piece indices, end parameters, end points) of the flat sub-pieces of equal-length pieces;
    sorting by (index, parameter) orders the points along the curve. Parameters are dyadic
    fractions, exact for up to MAX_DEPTH halvings."""
    keys, params, ends = [], [], []
    L = _standard(L)
    lo = np.zeros(len(E))
    width = np.ones(len(E))
    idx = np.asarray(first, dtype=np.int64)
    for depth in range(MAX_DEPTH + 1):
        if len(E) == 0:
            break
        done = _chord_deviation(E) <= tol
        if done.any():
            keys.append(idx[done])
            params.append(lo[done] + width[done])
            ends.append(E[done, -1])
            budget[0] -= int(done.sum())
            if budget[0] < 0:
                raise FlattenError(f"곡선 하나가 점 {MAX_POINTS:,}개를 넘습니다 (도면이 너무 복잡하거나 잘못됨)")
        rest = ~done
        if not rest.any():
            break
        if depth == MAX_DEPTH:
            raise FlattenError("곡선을 정해진 정확도로 나눌 수 없습니다 (가중치나 매듭이 극단적임). "
                               "원래 프로그램에서 폴리선으로 내보내 보세요")
        if 2 * int(rest.sum()) > MAX_POINTS:
            raise FlattenError(f"곡선 하나가 점 {MAX_POINTS:,}개를 넘습니다 (도면이 너무 복잡하거나 잘못됨)")
        (El, Ll), (Er, Lr) = _halves(E[rest], L[rest])
        w2 = width[rest] * 0.5
        E = np.concatenate([El, Er])
        L = _standard(np.concatenate([Ll, Lr]))
        lo = np.concatenate([lo[rest], lo[rest] + w2])
        width = np.concatenate([w2, w2])
        idx = np.concatenate([idx[rest], idx[rest]])
    return keys, params, ends


def _flatten_run(run, tol, budget):
    groups = {}
    for i, (E, L) in enumerate(run):
        groups.setdefault(len(E), []).append(i)
    keys, params, ends = [], [], []
    for _n, members in groups.items():
        kk, pp, ee = _flatten_group(np.stack([run[i][0] for i in members]),
                                    np.stack([run[i][1] for i in members]), np.asarray(members), tol, budget)
        keys += kk
        params += pp
        ends += ee
    order = np.lexsort((np.concatenate(params), np.concatenate(keys)))
    return np.vstack([run[0][0][:1], np.concatenate(ends)[order]])


def end_germ(E, L, scale: float = 1.0):
    """(direction angle, signed curvature) where a Bezier piece starts, from its control points.

    The angle is that of the first leg P1 - P0 (in (-pi, pi], the direction -x always as -pi);
    the curvature is ((n-1)/n) (w0 w2 / w1^2) ((P1-P0) x (P2-P1)) / |P1-P0|^3 (Farin), + to the
    left, in units of 1/length after dividing by ``scale``. None if the piece is a single point."""
    E = np.asarray(E, float)
    n = len(E) - 1
    j = next((i for i in range(1, n + 1) if dist(E[i], E[0]) > 0.0), None)
    if j is None:
        return None
    d = E[j] - E[0]
    theta = float(np.arctan2(d[1], d[0]))
    if theta >= np.pi - 1e-12:
        theta -= 2.0 * np.pi
    kappa = 0.0
    if n >= 2 and j == 1:
        unit = float(np.ldexp(1.0, int(np.frexp(float(np.hypot(d[0], d[1])))[1])))   # exact rescale: a ~ 1
        dd, e = d / unit, (E[2] - E[1]) / unit
        a = float(np.hypot(dd[0], dd[1]))
        cross = float(dd[0] * e[1] - dd[1] * e[0])
        lw = float(L[0] + L[2] - 2.0 * L[1])
        with np.errstate(over="ignore", invalid="ignore"):
            kappa = ((n - 1) / n) * float(np.exp(min(max(lw, -700.0), 700.0))) * cross / a ** 3 / unit / scale
        if not np.isfinite(kappa):
            kappa = float(np.copysign(np.inf, cross)) if cross != 0.0 else 0.0
    return theta, kappa


def flatten_parts(pieces, rel_tol: float = CURVE_REL_TOL, breaks=()) -> list:
    """Like flatten_pieces, with the germs (see end_germ) where each part starts and ends:
    [{"poly", "org", "start", "end"}]; the end germ is that of the part walked backwards."""
    pieces = [(np.asarray(E, float), np.asarray(L, float), np.asarray(o, float)) for E, L, o in pieces]
    if not pieces:
        return []
    cut = sorted({int(b) for b in breaks if 0 < int(b) < len(pieces)})
    runs = [pieces[a:b] for a, b in zip([0] + cut, cut + [len(pieces)])]
    budget = [MAX_POINTS]
    out = []
    for run in runs:
        org = run[0][2]
        start = run[0][0][0]           # work relative to the run's first curve point
        local = [(E + (o - org) - start, L) for E, L, o in run]
        hull = np.concatenate([E for E, _ in local])
        if not np.all(np.isfinite(hull)):
            raise FlattenError("곡선 좌표가 숫자가 아닙니다 (너무 크거나 잘못됨)")
        ext = float(np.abs(hull).max())
        if ext == 0.0:                 # the whole part is one point
            out.append({"poly": np.zeros((1, 2)) + start, "org": org, "start": None, "end": None})
            continue
        scale = float(np.ldexp(1.0, int(np.frexp(ext)[1]) - 1))   # 2^e <= ext, exact and finite
        local = [(E / scale, L) for E, L in local]
        tol = max(rel_tol * _size(hull / scale), 1e-300)
        for _ in range(16):
            trial = [budget[0]]
            poly = _flatten_run(local, tol, trial)
            # the points lie on the curve, so their extent is a lower bound of its size
            want = max(rel_tol * _size(poly), 64.0 * _EPS * float(np.abs(poly).max()), 1e-300)
            if tol <= want * (1.0 + 1e-9):
                break
            tol = want
        else:
            raise FlattenError("곡선의 크기를 정하지 못했습니다 (가중치가 극단적임)")
        budget[0] = trial[0] - 1
        if budget[0] < 0:
            raise FlattenError(f"곡선 하나가 점 {MAX_POINTS:,}개를 넘습니다 (도면이 너무 복잡하거나 잘못됨)")
        E0, L0 = local[0]
        E1, L1 = local[-1]
        out.append({"poly": poly * scale + start, "org": org,
                    "start": end_germ(E0, L0, scale), "end": end_germ(E1[::-1], L1[::-1], scale)})
    return out


def flatten_pieces(pieces, rel_tol: float = CURVE_REL_TOL, breaks=()) -> list:
    """[(polyline relative to origin, origin)] of consecutive Bezier pieces (E, L, origin).

    The pieces form one continuous curve except before the piece indices in ``breaks`` (for a
    B-spline: knots of multiplicity degree+1, where the curve really is broken); each part becomes
    its own polyline, within rel_tol x its own size of the curve, both ways. Each part is worked
    out relative to its first curve point and scaled by a power of two (exact) so that its numbers
    are near 1 whatever the drawing's units."""
    return [(d["poly"], d["org"]) for d in flatten_parts(pieces, rel_tol, breaks)]


def bspline_beziers(t, c, w, k):
    """(pieces, breaks): Bezier pieces [(E (k+1, 2), L (k+1,), origin (2,))] of a B-spline on
    [t_k, t_n], and the indices of the pieces that start at an inner knot of multiplicity >= k+1
    (the curve is broken there; at lower multiplicity it is continuous).

    Control point j of the piece on span [a, b] is the blossom f(a,..,a, b,..,b) (j b's), found by
    de Boor's algorithm with a different parameter on every level; a span only uses its own k+1
    control points and knots t[s-k+1 .. s+k], every step is a convex combination, and the span is
    worked out relative to its most heavily weighted control point (its origin)."""
    t = np.asarray(t, float)
    c = np.asarray(c, float)[:, :2]
    lw = np.log(np.asarray(w, float))
    n = len(c)
    s = np.arange(k, n)
    s = s[t[s + 1] > t[s]]
    if len(s) == 0:
        return [], []
    a, b = t[s], t[s + 1]
    mult = np.searchsorted(t, a, side="right") - np.searchsorted(t, a, side="left")
    breaks = [int(i) for i in np.flatnonzero(mult >= k + 1) if i > 0]
    ix = s[:, None] + np.arange(-k, 1)[None, :]
    # origin of a span: its most heavily weighted control point (taken from the input as it is), so
    # the points that shape the curve are subtracted from a point of their own size
    org = c[ix[np.arange(len(s)), np.argmax(lw[ix], axis=1)]]
    E0 = c[ix] - org[:, None, :]
    L0 = lw[ix]
    Eout = np.empty((len(s), k + 1, 2))
    Lout = np.empty((len(s), k + 1))
    for j in range(k + 1):
        args = [a] * (k - j) + [b] * j
        E, L = E0.copy(), L0.copy()
        for r in range(1, k + 1):
            ii = s[:, None] + np.arange(-k + r, 1)[None, :]      # i = s-k+r .. s
            ti = t[ii]
            alpha = np.clip((args[r - 1][:, None] - ti) / (t[ii + k + 1 - r] - ti), 0.0, 1.0)
            E[:, r:], L[:, r:] = _mix(E[:, r - 1:-1], L[:, r - 1:-1], E[:, r:], L[:, r:], alpha)
        Eout[:, j], Lout[:, j] = E[:, k], L[:, k]
    return [(Eout[i], Lout[i], org[i]) for i in range(len(s))], breaks


def flatten_bspline(t, c, w, k, rel_tol: float = CURVE_REL_TOL) -> list:
    """[(polyline relative to origin, origin)] of a B-spline (one entry per connected part)."""
    pieces, breaks = bspline_beziers(t, c, w, k)
    return flatten_pieces(pieces, rel_tol, breaks)


def flatten_bspline_parts(t, c, w, k, rel_tol: float = CURVE_REL_TOL) -> list:
    """flatten_parts of a B-spline."""
    pieces, breaks = bspline_beziers(t, c, w, k)
    return flatten_parts(pieces, rel_tol, breaks)


def path_pieces(pth) -> list:
    """Bezier pieces (weights 1, origin 0) of an ezdxf path; one list per sub-path."""
    from ezdxf.path import Command
    subs = list(pth.sub_paths()) if pth.has_sub_paths else [pth]
    out = []
    zero = np.zeros(2)
    for sp in subs:
        cur = np.array([sp.start.x, sp.start.y])
        pieces = []
        for cmd in sp.commands():
            end = np.array([cmd.end.x, cmd.end.y])
            if cmd.type == Command.LINE_TO:
                pts = [cur, end]
            elif cmd.type == Command.CURVE3_TO:
                pts = [cur, np.array([cmd.ctrl.x, cmd.ctrl.y]), end]
            elif cmd.type == Command.CURVE4_TO:
                pts = [cur, np.array([cmd.ctrl1.x, cmd.ctrl1.y]), np.array([cmd.ctrl2.x, cmd.ctrl2.y]), end]
            else:
                cur = end
                continue
            pieces.append((np.asarray(pts), np.zeros(len(pts)), zero))
            cur = end
        out.append(pieces)
    return out


def same_point(a, b, size: float) -> bool:
    """Two points of one curve (local coordinates) coincide: closer than GAP_REL of its size."""
    return dist(a, b) <= GAP_REL * size
