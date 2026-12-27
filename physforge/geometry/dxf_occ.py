"""DXF outlines through OpenCASCADE (OCP): the exact curves meet in the geometry kernel.

The DXF curves arrive as exact Bezier pieces (lines, rational quadratic arcs, B-spline spans; see
cadio). Pieces that can touch each other are put in one cluster; every cluster is moved to its own
centre and scaled by a power of two to about FRAME_SIZE (OCCT's tolerances are absolute, 1e-7), and
OCCT's General Fuse (BOPAlgo_Builder) cuts all edges where they cross, touch or overlap and merges
overlapping copies, on the exact curves. The fused edges form a plane graph with exact shared
vertices; bridges are removed (topology only). A connected group whose vertices all join exactly
two edges is a simple loop and is followed edge to edge; any other group is handed to OCCT's face
splitter (BRepAlgoAPI_Splitter on a rectangle around it), and the holes of the face around the group
are its outer boundary - OCCT decides how the edges meet at every vertex on the exact curves, so
tangency of any order is the kernel's business. The splitter can lose outlines where features come
close to the kernel's own limit; the outline must cover every edge it was made from (_lacking), and
where it does not, small tangles are gathered into points (_gathered). Only the boundary edges become polylines (flatten).

``outlines`` returns None when OCP is missing (cadio then uses its own graph method for the whole
drawing); a cluster the kernel cannot handle goes through that graph method on its own. Closed parts
far below a cluster's resolution (MIN_PART_REL) that touch nothing else are worked out separately;
whether they touch is measured on the exact curves (_meet), not on polylines. ``merge_tiny`` merges
the finished outlines far smaller than the largest one with the face they lie in.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import flatten

OCC_FUZZY_REL = 1e-9          # points closer than this x (cluster size) are the same point
FRAME_SIZE = 1024.0           # clusters are scaled to about this size before the kernel sees them
NEAR_REL = 1e-4               # parts closer than this x their size go into one cluster
MAX_WEIGHT_RATIO_LOG = 27.6   # pieces are halved until their weights are within 1e12 of each other
OCC_MAX_DEGREE = 25           # Geom_BezierCurve's limit
MAX_TURN = 0.5 * np.pi        # pieces are halved until their control polygon turns by at most this
MIN_PART_REL = 1e-8           # tiny closed shapes below this x their cluster's size are worked out on their own
TINY_REL = 1e-7               # what is smaller than this x the outline is one point of it (see merge_tiny)
GATHER_STEPS = (0.0, 1.0, 10.0, 100.0)   # features up to these x TINY_REL are gathered, until the faces come out right
GATHER_RUNS = 60              # at most this many tries to find which of the gathered spots had to be
PLATE_SLOPE = 0.1             # two lines from one spot that part by less than this x their length may be a thin plate
MAX_DIRECTIONS = 8            # line directions (hatching) used to tell separate parts apart quickly


class Lost(Exception):
    """No try found an outline that covers all edges. ``loops``: the one that lacks least, ``length``
    and ``place`` of what it lacks, ``lack(loops)``: the same two for any other outlines."""

    def __init__(self, loops, length, place, lack):
        super().__init__("boundary lost")
        self.loops, self.length, self.place, self.lack = loops, length, place, lack


class Unusable(Exception):
    """The kernel path cannot handle this input: use the plain graph method instead."""


@dataclass
class Outline:
    """One closed outline: its polyline (absolute) and the curves it was made from, as Bezier pieces
    (E, log-weights) in the frame x = E * scale + centre."""
    points: np.ndarray
    pieces: list
    centre: np.ndarray
    scale: float = 1.0
    slack: float = 0.0                   # how far the pieces may be from the drawn curves (0: exact)
    boxes: tuple = field(default=None, repr=False)

    def piece_boxes(self):
        """(lower, upper) corners of the pieces' control points, which hold the curves."""
        if self.boxes is None:
            self.boxes = (np.array([E.min(0) for E, _ in self.pieces]), np.array([E.max(0) for E, _ in self.pieces]))
        return self.boxes


def available() -> bool:
    try:
        import OCP.BOPAlgo  # noqa: F401
        return True
    except ImportError:
        return False


# ----------------------------------------------------------------------------- helpers
def _size(P) -> float:
    P = np.asarray(P, float).reshape(-1, 2)
    return flatten.dist(P.max(0), P.min(0)) if len(P) else 0.0


def _split_at(E, L, t):
    """de Casteljau split of one piece (E (n+1, 2), log-weights L) at parameter t: (left, right)."""
    n = len(E)
    El, Er = np.empty_like(E), np.empty_like(E)
    Ll, Lr = np.empty_like(L), np.empty_like(L)
    ce, cl = E[None], L[None]
    for r in range(n):
        El[r], Ll[r] = ce[0, 0], cl[0, 0]
        Er[n - 1 - r], Lr[n - 1 - r] = ce[0, -1], cl[0, -1]
        if r < n - 1:
            ce, cl = flatten._mix(ce[:, :-1], cl[:, :-1], ce[:, 1:], cl[:, 1:], t)
    return (El, Ll), (Er, Lr)


def _restrict(E, L, f, l):
    """The piece on its parameter range [f, l] (0 <= f < l <= 1)."""
    if f > 0.0:
        _, (E, L) = _split_at(E, L, f)
        l = (l - f) / (1.0 - f)
    if l < 1.0:
        (E, L), _ = _split_at(E, L, l)
    return E, L


def _turning(E) -> float:
    """Total absolute turning of a control polygon (a bound for its curve's, which therefore cannot
    cross itself when this is below pi)."""
    d = np.diff(E, axis=0)
    d = d[np.hypot(d[:, 0], d[:, 1]) > 0.0]
    if len(d) < 2:
        return 0.0
    a = np.arctan2(d[:, 1], d[:, 0])
    t = np.diff(a)
    t = (t + np.pi) % (2.0 * np.pi) - np.pi
    return float(np.abs(t).sum())


def _balanced(E, L, depth=0):
    """Pieces with weights within 1e12 of each other and control polygons turning by at most
    MAX_TURN (so no piece crosses itself: the kernel only cuts where different edges meet);
    standard form, halved where needed."""
    L = flatten._standard(L[None])[0]
    if len(E) <= 2 or (float(L.min()) >= -MAX_WEIGHT_RATIO_LOG and _turning(E) <= MAX_TURN):
        return [(E, L)]
    if depth > 60:
        raise Unusable("weights")
    (El, Ll), (Er, Lr) = flatten._halves(E[None], L[None])
    return _balanced(El[0], Ll[0], depth + 1) + _balanced(Er[0], Lr[0], depth + 1)


def _seg_dist(P, Q) -> float:
    """Smallest distance between two polylines (both in one frame): 0 if they cross."""
    best = np.inf
    A, B = P[:-1], P[1:]
    C, D = Q[:-1], Q[1:]
    for i in range(0, len(A), 256):
        a, b = A[i:i + 256, None], B[i:i + 256, None]
        c, d = C[None], D[None]

        def cross(o, p, q):
            return (p[..., 0] - o[..., 0]) * (q[..., 1] - o[..., 1]) - (p[..., 1] - o[..., 1]) * (q[..., 0] - o[..., 0])

        d1, d2 = cross(a, b, c), cross(a, b, d)
        d3, d4 = cross(c, d, a), cross(c, d, b)
        if np.any((d1 * d2 < 0) & (d3 * d4 < 0)):     # a proper crossing (touching: distances below)
            return 0.0

        def pt_seg(p, s0, s1):
            v = s1 - s0
            L2 = (v * v).sum(-1)
            t = np.clip(np.where(L2 > 0, ((p - s0) * v).sum(-1) / np.where(L2 > 0, L2, 1.0), 0.0), 0.0, 1.0)
            x = s0 + t[..., None] * v - p
            return np.hypot(x[..., 0], x[..., 1])

        m = min(pt_seg(a, c, d).min(), pt_seg(b, c, d).min(), pt_seg(c, a, b).min(), pt_seg(d, a, b).min())
        best = min(best, float(m))
    return best


def _line_directions(S0, S1):
    """Up to MAX_DIRECTIONS unit normals of the most common directions of the segments S0[k]S1[k]
    (by total length in 1 degree bins; each direction is that of the longest segment of its bin, so
    the lines of one hatching have no width at all along their normal)."""
    d = S1 - S0
    L = np.hypot(d[:, 0], d[:, 1])
    ok = np.isfinite(L) & (L > 0.0)
    if int(ok.sum()) < 16:
        return []
    d, L = d[ok], L[ok]
    unit = float(L.max())
    d, L = d / unit, L / unit
    bins = np.floor(np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 180.0).astype(int) % 180
    total = np.bincount(bins, weights=L, minlength=180)
    out = []
    for b in np.argsort(-total, kind="stable")[:MAX_DIRECTIONS]:
        if not total[b] > 0.0:
            break
        members = np.flatnonzero(bins == b)
        k = members[int(np.argmax(L[members]))]
        out.append(np.array([-d[k, 1], d[k, 0]]) / L[k])
    return out


def _seg_seg_many(a, b, C, D) -> np.ndarray:
    """Distances from segment ab to the segments C[k]D[k] (0 where they cross), worked out relative
    to a with one power-of-two scale."""
    ref = a
    ext = max(float(np.abs(b - ref).max()), float(np.abs(C - ref).max()), float(np.abs(D - ref).max()))
    unit = float(np.ldexp(1.0, int(np.frexp(ext)[1]))) if 0.0 < ext < np.inf else 1.0
    a, b = (a - ref) / unit, (b - ref) / unit
    C, D = (C - ref) / unit, (D - ref) / unit

    def cross(o, p, q):
        return (p[..., 0] - o[..., 0]) * (q[..., 1] - o[..., 1]) - (p[..., 1] - o[..., 1]) * (q[..., 0] - o[..., 0])

    def pt_seg(P, s0, s1):
        v = s1 - s0
        L2 = (v * v).sum(-1)
        t = np.clip(np.where(L2 > 0, ((P - s0) * v).sum(-1) / np.where(L2 > 0, L2, 1.0), 0.0), 0.0, 1.0)
        x = s0 + t[..., None] * v - P
        return np.hypot(x[..., 0], x[..., 1])

    A, B = np.broadcast_to(a, C.shape), np.broadcast_to(b, C.shape)
    crossing = (cross(A, B, C) * cross(A, B, D) < 0) & (cross(C, D, A) * cross(C, D, B) < 0)
    d = np.minimum(np.minimum(pt_seg(A, C, D), pt_seg(B, C, D)), np.minimum(pt_seg(C, A, B), pt_seg(D, A, B)))
    return np.where(crossing, 0.0, d) * unit


# ----------------------------------------------------------------------------- clusters
def _clusters(parts, polys):
    """Groups of part indices that may touch (same entity, or polylines within NEAR_REL).

    Two parts are measured only when their (margin-widened) extents overlap along every one of a few
    axes: x, y and the normals of the most common line directions (_line_directions). Along its
    normal a line has no width, so the lines of a hatching are told apart without measuring them,
    whatever their angle and however many hatchings are mixed. The axis with the fewest overlaps
    gives the order in which the parts are gone through; parts already in one group are not compared
    again."""
    n = len(parts)
    label = np.arange(n)                     # group of every part
    members = {i: [i] for i in range(n)}

    def join(i, j):
        a, b = int(label[i]), int(label[j])
        if a == b:
            return
        if len(members[a]) < len(members[b]):
            a, b = b, a
        moved = members.pop(b)
        label[moved] = a
        members[a] += moved

    first = {}
    for i, (_, ent) in enumerate(parts):
        if ent in first:
            join(i, first[ent])
        else:
            first[ent] = i
    lo = np.array([p.min(0) for p in polys])
    hi = np.array([p.max(0) for p in polys])
    size = np.array([_size(p) for p in polys])
    mag = np.maximum(np.abs(lo).max(1), np.abs(hi).max(1))
    margin = NEAR_REL * size + 8.0 * np.spacing(mag)
    straight = np.array([len(p) == 2 for p in polys])
    S0 = np.array([p[0] for p in polys])
    S1 = np.array([p[-1] for p in polys])

    def widened(low, high, extra):
        low, high = low - extra, high + extra
        return np.where(np.isfinite(low), low, -np.inf), np.where(np.isfinite(high), high, np.inf)

    axes = [widened(lo[:, 0], hi[:, 0], margin), widened(lo[:, 1], hi[:, 1], margin)]
    normals = _line_directions(S0[straight], S1[straight]) if straight.any() else []
    if normals:
        count = np.array([len(p) for p in polys])
        at = np.concatenate([[0], np.cumsum(count)[:-1]])
        P = np.concatenate(polys)
        with np.errstate(over="ignore", invalid="ignore"):
            for nx, ny in normals:
                h = P[:, 0] * nx + P[:, 1] * ny
                axes.append(widened(np.minimum.reduceat(h, at), np.maximum.reduceat(h, at),
                                    margin + 8.0 * np.spacing(mag)))      # rounding of the products

    def close(i, j):
        m = max(margin[i], margin[j])
        ref = polys[i][0]
        Pi, Pj = polys[i] - ref, polys[j] - ref
        ext = max(float(np.abs(Pi).max()), float(np.abs(Pj).max()))
        unit = float(np.ldexp(1.0, int(np.frexp(ext)[1]))) if 0.0 < ext < np.inf else 1.0
        return _seg_dist(Pi / unit, Pj / unit) * unit <= m           # one power-of-two scale: no overflow

    best = None
    for k, (alo, ahi) in enumerate(axes):
        order = np.argsort(alo, kind="stable")
        stop = np.searchsorted(alo[order], ahi[order], side="right")
        overlaps = int((stop - np.arange(n) - 1).sum())
        if best is None or overlaps < best[0]:
            best = (overlaps, k, order, stop)
    _, first_axis, order, stop = best
    others = [ax for k, ax in enumerate(axes) if k != first_axis]
    for r, i in enumerate(order):
        cand = order[r + 1:stop[r]]
        for alo, ahi in others:
            if not len(cand):
                break
            cand = cand[(alo[cand] <= ahi[i]) & (ahi[cand] >= alo[i])]
        cand = cand[label[cand] != label[i]]
        if not len(cand):
            continue
        if straight[i]:
            two = cand[straight[cand]]
            if len(two):                      # segment against many segments at once
                d = _seg_seg_many(S0[i], S1[i], S0[two], S1[two])
                for g in np.unique(label[two[d <= np.maximum(margin[i], margin[two])]]):
                    join(i, members[int(g)][0])
            cand = cand[~straight[cand]]
        for j in cand:
            if label[i] != label[j] and close(i, j):
                join(i, j)
    groups = {}
    for i in range(n):
        groups.setdefault(int(label[i]), []).append(i)
    return list(groups.values())


# ----------------------------------------------------------------------------- the kernel
def _edge_poly(e, flatten_, adaptor, line_t, bezier_t, BRep_Tool, TopExp):
    """(polyline from the edge's first to its last vertex, first vertex, last vertex, exact piece) of
    one kernel edge, or None for an edge without a usable curve. Bezier edges: the piece restricted
    to the edge's parameter range, flattened with the guaranteed method. The exact piece lies on the
    drawn curve itself (the kernel may place a shared vertex up to its fuzzy value beside it)."""
    if BRep_Tool.Degenerated_s(e):
        return None
    try:
        ad = adaptor(e)
    except Exception:                    # an edge the kernel left without a curve (shrunk to a point)
        return None
    f, l = ad.FirstParameter(), ad.LastParameter()
    v1, v2 = TopExp.FirstVertex_s(e), TopExp.LastVertex_s(e)
    if v1.IsNull() or v2.IsNull():
        raise Unusable("vertex")
    p1, p2 = BRep_Tool.Pnt_s(v1), BRep_Tool.Pnt_s(v2)
    A, B = np.array([p1.X(), p1.Y()]), np.array([p2.X(), p2.Y()])
    kind = ad.GetType()
    if kind == line_t:
        if not flatten_.dist(A, B) > 0.0:
            return None
        a, b = ad.Value(f), ad.Value(l)
        return np.stack([A, B]), v1, v2, (np.array([[a.X(), a.Y()], [b.X(), b.Y()]]), np.zeros(2))
    if kind == bezier_t:
        bz = ad.Bezier()
        n = bz.NbPoles()
        E = np.array([[bz.Pole(m).X(), bz.Pole(m).Y()] for m in range(1, n + 1)])
        W = np.array([bz.Weight(m) for m in range(1, n + 1)])
        if not (0.0 <= f < l <= 1.0):
            raise Unusable("range")
        E, Lw = _restrict(E, np.log(W), f, l)
        got = flatten_.flatten_parts([(E - E[0], Lw, E[0])])
        if not got:
            return None
        poly = got[0]["poly"] + got[0]["org"]
        poly[0], poly[-1] = A, B                           # the kernel's shared vertices
        return poly, v1, v2, (E, Lw)
    raise Unusable("curve type")


def _fuse_cluster(cluster, parts, polys):
    """Outer boundaries (Outline) of one cluster, through OCCT General Fuse and face splitting."""
    from OCP.BOPAlgo import BOPAlgo_Builder
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Splitter
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace
    from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
    from OCP.Bnd import Bnd_Box
    from OCP.Geom import Geom_BezierCurve
    from OCP.GeomAbs import GeomAbs_BezierCurve, GeomAbs_Line
    from OCP.TColgp import TColgp_Array1OfPnt
    from OCP.TColStd import TColStd_Array1OfReal
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_VERTEX, TopAbs_WIRE
    from OCP.TopExp import TopExp, TopExp_Explorer
    from OCP.TopTools import TopTools_IndexedMapOfShape, TopTools_ListOfShape
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pln, gp_Pnt
    from .cadio import _bridges, _groups

    P = np.concatenate([polys[i] for i in cluster])
    lo, hi = P.min(0), P.max(0)
    ext = float(np.abs(hi - lo).max())
    if not ext > 0.0 or not np.isfinite(ext):
        return []
    c = 0.5 * (lo + hi)
    s = float(np.ldexp(1.0, int(np.frexp(ext)[1]) - 10))          # ext / s in [512, 1024)
    mag = float(max(np.abs(lo).max(), np.abs(hi).max()))
    fuzzy = OCC_FUZZY_REL * FRAME_SIZE + 2.0 * float(np.spacing(mag)) / s

    def make_edge(Eb, Lb):
        if len(Eb) == 2:
            mk = BRepBuilderAPI_MakeEdge(gp_Pnt(Eb[0, 0], Eb[0, 1], 0.0), gp_Pnt(Eb[1, 0], Eb[1, 1], 0.0))
        else:
            if len(Eb) - 1 > OCC_MAX_DEGREE:
                raise Unusable("degree")
            poles = TColgp_Array1OfPnt(1, len(Eb))
            wts = TColStd_Array1OfReal(1, len(Eb))
            w = np.exp(Lb - Lb.max())
            for k, (x, y) in enumerate(Eb):
                poles.SetValue(k + 1, gp_Pnt(float(x), float(y), 0.0))
                wts.SetValue(k + 1, float(w[k]))
            mk = BRepBuilderAPI_MakeEdge(Geom_BezierCurve(poles, wts))
        if not mk.IsDone():
            raise Unusable("edge")
        return mk.Edge()

    builder = BOPAlgo_Builder()
    count = 0
    for i in cluster:
        for E, L, o in parts[i][0]:
            F = (E + (o - c)) / s
            if not np.all(np.isfinite(F)):
                raise Unusable("coordinates")
            for Eb, Lb in ([(F, L)] if len(F) == 2 else _balanced(F, L)):
                if not (flatten.dist(Eb[0], Eb[1]) if len(Eb) == 2 else _size(Eb)) > 0.0:
                    continue
                builder.AddArgument(make_edge(Eb, Lb))
                count += 1
    if count < 2:                        # one open curve piece cannot close (closed ones are halved)
        return []
    builder.SetFuzzyValue(fuzzy)
    builder.SetRunParallel(False)
    builder.Perform()
    if builder.HasErrors():
        raise Unusable("fuse")
    res = builder.Shape()
    emap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(res, TopAbs_EDGE, emap)
    vmap = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(res, TopAbs_VERTEX, vmap)

    def poly_of(e):
        return _edge_poly(e, flatten, BRepAdaptor_Curve, GeomAbs_Line, GeomAbs_BezierCurve, BRep_Tool, TopExp)

    same, at = _one_point(vmap, [TopoDS.Edge_s(emap.FindKey(k)) for k in range(1, emap.Extent() + 1)], fuzzy)
    edges, polys_k, ends, exact = {}, {}, {}, {}
    for k in range(1, emap.Extent() + 1):
        e = TopoDS.Edge_s(emap.FindKey(k))
        got = poly_of(e)
        if got is None:
            continue
        poly, v1, v2, piece = got
        u, v = same[vmap.FindIndex(v1)], same[vmap.FindIndex(v2)]
        if u == v and len(poly) < 4:
            continue
        edges[k], polys_k[k], ends[k], exact[k] = e, poly, (u, v), piece
    keep = set(ends) - _bridges(ends)        # topology only: tails, construction lines, hole bridges

    def by_faces(some, polys):
        """[(outline, exact pieces)] of connected edges: OCCT builds the faces, and the holes of the
        face around the edges are their boundary."""
        gp = np.concatenate(polys)
        glo, ghi = gp.min(0), gp.max(0)
        pad = 0.5 * float(np.abs(ghi - glo).max()) + 1.0
        face = BRepBuilderAPI_MakeFace(gp_Pln(), glo[0] - pad, ghi[0] + pad, glo[1] - pad, ghi[1] + pad).Face()
        args, tools = TopTools_ListOfShape(), TopTools_ListOfShape()
        args.Append(face)
        for e in some:
            tools.Append(e)
        sp = BRepAlgoAPI_Splitter()
        sp.SetArguments(args)
        sp.SetTools(tools)
        sp.SetFuzzyValue(fuzzy)
        sp.SetRunParallel(False)
        sp.Build()
        if not sp.IsDone():
            raise Unusable("faces")
        outer = None
        fexp = TopExp_Explorer(sp.Shape(), TopAbs_FACE)
        while fexp.More():
            f = TopoDS.Face_s(fexp.Current())
            box = Bnd_Box()
            BRepBndLib.AddOptimal_s(f, box, False, False)     # tight box from the curves themselves
            xmin, ymin, _, xmax, ymax, _ = box.Get()
            if xmin <= glo[0] - 0.9 * pad and xmax >= ghi[0] + 0.9 * pad \
                    and ymin <= glo[1] - 0.9 * pad and ymax >= ghi[1] + 0.9 * pad:
                outer = f
                break
            fexp.Next()
        if outer is None:
            raise Unusable("outer face")
        wexp = TopExp_Explorer(outer, TopAbs_WIRE)
        found = []
        while wexp.More():
            w = TopoDS.Wire_s(wexp.Current())
            wexp.Next()
            wbox = Bnd_Box()
            BRepBndLib.AddOptimal_s(w, wbox, False, False)
            wx0, wy0, _, wx1, wy1, _ = wbox.Get()
            if wx0 <= glo[0] - 0.9 * pad and wx1 >= ghi[0] + 0.9 * pad \
                    and wy0 <= glo[1] - 0.9 * pad and wy1 >= ghi[1] + 0.9 * pad:
                continue                     # the rectangle around the group, not part of the drawing
            pts, pieces = [], []
            we = BRepTools_WireExplorer(w, outer)
            while we.More():
                e = we.Current()
                got = poly_of(e)
                if got is not None:
                    q = got[0] if we.Orientation() != TopAbs_REVERSED else got[0][::-1]
                    pts.append(q if not pts else q[1:])
                    pieces.append(got[3])
                we.Next()
            if pts:
                lp = np.concatenate(pts)
                if len(lp) >= 4 and flatten.dist(lp[0], lp[-1]) <= 1e-6 * float(np.abs(lp - lp[0]).max()):
                    lp = lp[:-1]
                if len(lp) >= 3:
                    found.append((lp, pieces))
        if not found:
            raise Unusable("no boundary")
        return found

    def slack(k, reach):
        """How far edge k may lie from the outline: what the kernel, gathering and flattening move."""
        return 10.0 * fuzzy + 3.0 * reach + (4.0 * flatten.CURVE_REL_TOL * _size(polys_k[k]) if len(exact[k][0]) > 2 else 0.0)

    def gathered(group, reach, near, moved, gone):
        """(outlines, length and place of the edges they do not cover) of a group whose tangles
        smaller than ``reach`` were gathered into points (what ``_gathered`` returned)."""
        some, polys = {k: edges[k] for k in near}, {k: polys_k[k] for k in near}
        for k in moved:
            E, L = exact[k]
            E = np.vstack([at[near[k][0]], E[1:-1], at[near[k][1]]])
            some[k], polys[k] = make_edge(E, L), np.vstack([E[0], polys[k][1:-1], E[-1]])
        out = []
        for part in _groups(set(near) - _bridges(near), near):
            if _simple(part, near):
                out.append((_walk_simple(part, near, polys), [exact[k] for k in part]))
            else:
                try:
                    out += by_faces([some[k] for k in part], [polys[k] for k in part])
                except Unusable:             # counted below as lost
                    pass
        stay = [k for k in group if k not in gone]
        length, place = _lacking([lp for lp, _ in out], [polys_k[k] for k in stay], [slack(k, reach) for k in stay])
        return [Outline(lp * s + c, pieces, c, s) for lp, pieces in out], length, place, gone

    loops, lost = [], []
    found = [(group, _size(np.concatenate([polys_k[k] for k in group]))) for group in _groups(keep, ends)]
    largest = max((size for _, size in found), default=0.0)
    for group, size in found:
        if _simple(group, ends):
            loops.append(Outline(_walk_simple(group, ends, polys_k) * s + c, [exact[k] for k in group], c, s))
        elif size < TINY_REL * largest:      # merge_tiny takes it out: its exact shape does not matter
            loops.append(Outline(np.concatenate([polys_k[k] for k in group]) * s + c, [exact[k] for k in group], c, s))
        else:
            tries, failed = {}, None         # spots gathered -> (outlines, length and place lacking, edges, spots)

            def attempt(reach, spots):
                """Do the outlines cover the group with these spots gathered into points?"""
                nonlocal failed
                key = (reach if spots else 0.0, frozenset(min(edges) for _, edges in spots))
                if key not in tries:
                    gone = set().union(*(edges for _, edges in spots)) if spots else set()
                    try:
                        what = _gathered(group, ends, polys_k, at, reach, gone) if spots else ({k: ends[k] for k in group}, [])
                        tries[key] = (*gathered(group, reach if spots else 0.0, *what, gone), spots)
                    except Exception as err:     # features near the kernel's limit
                        tries[key], failed = None, err
                return tries[key] is not None and not tries[key][1]

            done = [] if attempt(0.0, []) else None
            for step, plates in [(q, n) for q in GATHER_STEPS[1:] for n in (0, 1)] + [(q, 2) for q in GATHER_STEPS[1:]]:
                if done is not None:
                    break
                reach = step * TINY_REL * size
                spots = [x for x in _spots(group, ends, polys_k, reach) if x[0][0] <= plates]
                if attempt(reach, spots):
                    # Usually one spot of a drawing upsets the kernel. The others, thin plates and small
                    # steps among them, must not pay for it: only what turns out to be needed is gathered.
                    some = _needed(sorted(spots, key=lambda x: x[0], reverse=True), lambda s: attempt(reach, s))
                    done = some if attempt(reach, some) else spots
            results = [x for x in tries.values() if x is not None]
            if not results:
                raise failed
            if done is None:
                got, length, place, gone, spots = min(results, key=lambda x: x[1])
            else:
                got, length, place, gone, spots = tries[(reach if done else 0.0, frozenset(min(edges) for _, edges in done))]
            loops += got
            if length:
                lost.append((length, place))
            elif gone:
                x, y = polys_k[min(gone)][0] * s + c
                WARNINGS.append(f"아주 작게 꼬인 선을 점으로 모았습니다 ({len(spots)}곳, 짧은 선 {len(gone)}개, 도면 크기의 {reach / size:.0e} 배 안쪽, "
                                f"첫 번째 자리 x={x:.6g}, y={y:.6g})"
                                + (". 그 자리에 이보다 얇은 판이 있으면 선이 되었을 수 있습니다" if any(kind[0] for kind, _ in spots) else ""))
    if lost:
        wide = {k: slack(k, 0.0) + 4.0 * flatten.CURVE_REL_TOL * largest for k in keep}

        def lack(others):
            length, place = _lacking([(np.asarray(lp) - c) / s for lp in others], [polys_k[k] for k in keep],
                                     [wide[k] for k in keep])
            return length * s, None if place is None else place * s + c
        raise Lost(loops, sum(length for length, _ in lost) * s, max(lost, key=lambda x: x[0])[1] * s + c, lack)
    return loops


def _one_point(vmap, edges, fuzzy):
    """(vertex number -> the number standing for its point, positions by number). The kernel may leave
    two vertices where the drawing has one point: the ends of a very short edge that it shrank to
    nothing, or vertices closer than the fuzzy value. The outline would be cut open there."""
    from OCP.BRep import BRep_Tool
    from OCP.TopExp import TopExp
    from OCP.TopoDS import TopoDS
    from scipy.spatial import cKDTree
    n = vmap.Extent()
    at = np.full((n + 1, 2), np.inf)
    for k in range(1, n + 1):
        p = BRep_Tool.Pnt_s(TopoDS.Vertex_s(vmap.FindKey(k)))
        at[k] = p.X(), p.Y()
    pairs = [(a + 1, b + 1) for a, b in cKDTree(at[1:]).query_pairs(fuzzy)] if n else []
    for e in edges:
        if not BRep_Tool.IsGeometric_s(e):
            v1, v2 = TopExp.FirstVertex_s(e), TopExp.LastVertex_s(e)
            if not (v1.IsNull() or v2.IsNull()):
                pairs.append((vmap.FindIndex(v1), vmap.FindIndex(v2)))
    parent = list(range(n + 1))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in pairs:
        parent[find(a)] = find(b)
    return [find(k) for k in range(n + 1)], at


def _simple(group, ends) -> bool:
    """Every vertex of the group joins exactly two of its edges."""
    degree = {}
    for k in group:
        for x in ends[k]:
            degree[x] = degree.get(x, 0) + 1
    return all(d == 2 for d in degree.values())


def _lacking(loops, polys, slack):
    """(length, place) of the edges (polylines) that lie neither inside these outlines nor within
    their ``slack`` of them; (0.0, None) if the outlines cover them all.

    An edge of the fused graph crosses no other edge: with its middle inside, all of it is. Any other
    edge must be part of the outline, or lie on it all along (nine places are looked at)."""
    from scipy.spatial import cKDTree
    from .shapes import points_in_loops
    if not polys:
        return 0.0, None
    lengths = [float(np.hypot(*np.diff(p, axis=0).T).sum()) for p in polys]
    if not loops:
        return sum(lengths), polys[int(np.argmax(lengths))][0]
    slack = np.asarray(slack, float)
    at = [(len(p) - 1) // 2 for p in polys]
    mid = np.array([0.5 * (p[k] + p[k + 1]) for p, k in zip(polys, at)])
    A = np.concatenate(loops)
    B = np.concatenate([np.roll(lp, -1, axis=0) for lp in loops])
    corners = cKDTree(A)
    own = cKDTree(0.5 * (A + B)).query(mid)[0] <= slack
    for end in (0, -1):
        own &= corners.query(np.array([p[end] for p in polys]))[0] <= slack
    rest = np.nonzero(~own)[0]
    rest = rest[~points_in_loops(loops, mid[rest])] if len(rest) else rest
    total, worst, place, d = 0.0, 0.0, None, B - A
    for i in rest:
        p = polys[i]
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
        P = np.stack([np.interp(np.linspace(0.0, along[-1], 9), along, p[:, m]) for m in (0, 1)], axis=1)
        P = P[~points_in_loops(loops, P)]
        u = np.clip(((P[:, None] - A) * d).sum(2) / np.maximum((d * d).sum(1), 1e-300), 0.0, 1.0)
        away = np.hypot(*np.moveaxis(A + u[..., None] * d - P[:, None], 2, 0)).min(1)
        if np.any(away > slack[i]):
            part = lengths[i] * float(np.mean(away > slack[i]))
            total += part
            if part > worst:
                worst, place = part, P[int(np.argmax(away))]
    return total, place


def _side_by_side(polys, reach) -> bool:
    """Two of these lines, all leaving the same small spot, may be the sides of a thin plate: as far as
    the shorter one goes they part by less than PLATE_SLOPE of the way, or stay within ``reach``."""
    along = [np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))]) for p in polys]
    for i, p in enumerate(polys):
        for j in range(i):
            goes, q = min(along[i][-1], along[j][-1]), polys[j]
            a = [np.interp(goes, along[i], p[:, m]) for m in (0, 1)]
            b = [np.interp(goes, along[j], q[:, m]) for m in (0, 1)]
            if flatten.dist(np.array(a), np.array(b)) <= max(2.0 * reach, PLATE_SLOPE * goes):
                return True
    return False


def _spots(group, ends, polys_k, reach):
    """[(kind, edges)] of the small spots of a group: its edges shorter than ``reach``, where connected.

    kind = (plate, open): plate is 0 unless two longer lines leave the spot side by side, as at the end
    of a thin plate, which gathering would narrow or take away; then 1 if lines close or cross in the
    spot, 2 if they only follow each other. open is 1 if they only follow each other."""
    from .cadio import _groups
    short = {k for k in group if _size(polys_k[k]) <= reach}
    out = {}
    for k in group:
        if k not in short:
            out.setdefault(ends[k][0], []).append(polys_k[k])
            out.setdefault(ends[k][1], []).append(polys_k[k][::-1])
    spots = []
    for part in _groups(short, ends):
        points = {x for k in part for x in ends[k]}
        follow = len(part) < len(points)
        plate = _side_by_side([p for x in points for p in out.get(x, ())], reach)
        spots.append(((1 + follow if plate else 0, int(follow)), set(part)))
    return spots


def _needed(spots, works):
    """The spots, out of ``spots`` that together work, without which it does not work: halves are left
    out as long as the rest still works (QuickXplain, Junker 2004), those at the front first."""
    runs = 0

    def need(some, others, changed):
        nonlocal runs
        if changed and runs < GATHER_RUNS:
            runs += 1
            if works(others):
                return []
        if len(some) <= 1:
            return some
        front, back = some[:len(some) // 2], some[len(some) // 2:]
        front = need(front, others + back, True)
        return front + need(back, others + front, bool(front))
    return need(spots, [], False)


def _gathered(group, ends, polys_k, at, reach, tangled):
    """({edge: ends} of the group with its edges ``tangled`` gathered, edges whose ends move).

    Lines that cross or close within ``reach`` are too close to the kernel's own limit for its face
    maker, which then loses whole outlines. The vertices they join are gathered into one point where
    they lie within ``reach`` of it (never along a chain, so a curve drawn in tiny steps stays a
    curve). A gathered point is one with a long edge if there is one: long edges stay put."""
    links, firm = {}, set()
    for k in group:
        u, v = ends[k]
        if k in tangled:
            links.setdefault(u, []).append(v)
            links.setdefault(v, []).append(u)
        else:
            firm.update((u, v))
    to = {}
    for seed in sorted(links, key=lambda x: (x not in firm, x)):
        if seed in to:
            continue
        to[seed], todo = seed, [seed]
        while todo:
            for w in links[todo.pop()]:
                if w not in to and flatten.dist(at[w], at[seed]) <= reach:
                    to[w] = seed
                    todo.append(w)
    near, moved, seen = {}, [], set()
    for k in group:
        u, v = (to.get(x, x) for x in ends[k])
        if u == v and _size(polys_k[k]) <= 2.0 * reach:
            continue                         # gathered into its point
        if k in tangled:
            if (min(u, v), max(u, v)) in seen:
                continue
            seen.add((min(u, v), max(u, v)))
        near[k] = (u, v)
        if np.any(polys_k[k][0] != at[u]) or np.any(polys_k[k][-1] != at[v]):
            moved.append(k)
    return near, moved


def _walk_simple(group, ends, polys_k):
    """Points of a simple loop (every vertex on exactly two of its edges), edge after edge."""
    at = {}
    for k in group:
        for x in ends[k]:
            at.setdefault(x, []).append(k)
    k0 = group[0]
    u, v = ends[k0]
    pts, node, k, used = [polys_k[k0]], v, k0, {k0}
    while node != u or (len(group) > 1 and len(used) < len(group)):
        nxt = next((kk for kk in at[node] if kk not in used), None)
        if nxt is None:
            break
        a, b = ends[nxt]
        q = polys_k[nxt] if a == node else polys_k[nxt][::-1]
        pts.append(q[1:])
        node = b if a == node else a
        used.add(nxt)
        k = nxt
    lp = np.concatenate(pts)
    return lp[:-1] if len(lp) > 3 else lp


WARNINGS: list = []          # messages for the last outlines() call (kernel not used somewhere)


def _required() -> bool:
    """PHYSFORGE_REQUIRE_DXF_KERNEL=1 (build checks): falling back is an error, not a quiet choice."""
    import os
    return os.environ.get("PHYSFORGE_REQUIRE_DXF_KERNEL") == "1"


def outlines(parts):
    """Closed outlines (absolute) from curve parts [(pieces [(E, L, origin)], entity)], or None."""
    WARNINGS.clear()                     # also for an empty drawing: messages are about this call only
    if not parts:
        return None
    if not available():
        if _required():
            raise flatten.FlattenError("OpenCASCADE(OCP) 가 없습니다 (PHYSFORGE_REQUIRE_DXF_KERNEL)")
        WARNINGS.append("OpenCASCADE 가 없어 간단한 방법으로 윤곽을 만들었습니다: 서로 가로지르거나 맞닿은 선·곡선은 "
                        "틀릴 수 있습니다 (설치 프로그램 판에는 들어 있음)")
        return None
    polys = []
    for pieces, _ent in parts:
        got = flatten.flatten_parts(pieces)
        if not got:
            polys.append(np.array([pieces[0][0][0] + pieces[0][2]]))
            continue
        polys.append(np.concatenate([d["poly"] + d["org"] for d in got]))
    return [out.points for out in _outlines(list(range(len(parts))), parts, polys)]


def _outlines(idx, parts, polys, depth=0):
    """Outlines (Outline) of the parts idx: clusters through the kernel.

    Parts below a cluster's resolution (MIN_PART_REL x its size) are grouped among themselves. A
    group of them that closes into outlines on its own (a tiny circle, a tiny closed shape) and does
    not touch the rest is worked out separately, in its own frame. Everything that touches goes to
    the kernel together: taken out, it would leave a gap in an outline that runs through it."""
    sub_parts = [parts[i] for i in idx]
    sub_polys = [polys[i] for i in idx]
    loops = []
    for cl in _clusters(sub_parts, sub_polys):
        cluster = [idx[i] for i in cl]
        sizes = {i: _size(polys[i]) for i in cluster}
        ext = _size(np.concatenate([polys[i] for i in cluster]))
        tiny = [i for i in cluster if 0.0 < sizes[i] < MIN_PART_REL * ext]
        big = [i for i in cluster if sizes[i] >= MIN_PART_REL * ext]
        touching = []                        # (loops of a tiny group, its parts)
        if tiny and big and depth < 20:
            t_parts = [parts[i] for i in tiny]
            t_polys = [polys[i] for i in tiny]
            rest = _as_drawn(big, parts, polys)
            for tg in _clusters(t_parts, t_polys):
                members = [tiny[i] for i in tg]
                got = _outlines(members, parts, polys, depth + 1)
                if not got:
                    big += members           # open tiny pieces: the kernel merges them where they lie
                elif _meet(_as_drawn(members, parts, polys), rest):
                    touching.append((got, members))
                else:
                    loops += got
        elif tiny:
            big += tiny
        if not big:
            continue
        whole = _fused(big + [i for _, members in touching for i in members], parts, polys)
        size = max((_size(out.points) for out in whole), default=0.0)
        if touching and size < 0.01 * ext:   # a long tail sets the scale: the kernel sees no such detail
            alone = _fused(big, parts, polys)
            alone += [lp for got, _ in touching for lp in got
                      if not (any(_meet(lp, out) for out in alone) and _mostly_inside(lp, alone))]
            if max(_size(out.points) for out in alone) >= 0.5 * size:        # else: they carry its outline
                whole = alone
        loops += whole
    return loops


def _fused(big, parts, polys):
    """Outlines of these parts through the kernel, or by the plain graph method where it fails."""
    from .cadio import _chain, _parts_to_edges

    def plain():
        return [_plain_outline(lp, any(len(E) > 2 for i in big for E, _, _ in parts[i][0]))
                for lp in _chain(_parts_to_edges([parts[i] for i in big], flatten))]
    try:
        return _fuse_cluster(big, parts, polys)
    except flatten.FlattenError:
        raise
    except Exception as err:                 # Unusable, Lost, or anything the kernel throws
        if _required():
            raise flatten.FlattenError(f"OpenCASCADE 처리 실패: {err}") from err
        if not isinstance(err, Lost):
            WARNINGS.append(f"도면 일부를 OpenCASCADE 가 처리하지 못해 간단한 방법을 썼습니다 ({err}): "
                            "그 부분의 교차·접촉은 틀릴 수 있습니다")
            return plain()
        loops, (length, place) = err.loops, (err.length, err.place)
        try:
            other = plain()
            less = err.lack([out.points for out in other])
            if less[0] < length:             # the plain method lacks less of the drawn lines
                loops, (length, place) = other, less
        except Exception:                    # the kernel's outline is at hand
            pass
        where = f": x={place[0]:.6g}, y={place[1]:.6g} 근처에서 선 길이 {length:.3g} 만큼이 빠졌습니다" if length else ""
        WARNINGS.append(f"윤곽 일부를 정확히 만들지 못했습니다{where}. 그 부분을 확인하세요")
        return loops


def merge_tiny(loops):
    """(outlines without the tiny ones, message or None).

    A closed outline smaller than TINY_REL x the largest one is merged with the face it lies in: a
    tiny hole is filled, a tiny speck becomes the empty space around it. Keeping its area by moving
    the wall next to it would move the wall by about TINY_REL^2 x its size, which is less than the
    coordinates can hold, so nothing is moved and the area is only reported."""
    sizes = [_size(lp) for lp in loops]
    limit = TINY_REL * max(sizes, default=0.0)
    out = [np.asarray(lp, float) for lp, size in zip(loops, sizes) if size < limit]
    if not out:
        return loops, None
    x, y = out[0][0]
    message = (f"아주 작은 닫힌 도형 {len(out)}개를 둘러싼 면에 합쳤습니다 (가장 큰 윤곽의 {TINY_REL:g} 배보다 작음, "
               f"첫 번째 자리 x={x:.6g}, y={y:.6g}). 일부러 그린 것이면 도면의 단위와 크기를 확인하세요")
    return [lp for lp, size in zip(loops, sizes) if size >= limit], message


def _as_drawn(idx, parts, polys) -> Outline:
    """The parts as they are drawn, for _meet."""
    P = np.concatenate([polys[i] for i in idx])
    c = 0.5 * (P.min(0) + P.max(0))
    return Outline(P, [(E + (o - c), L) for i in idx for E, L, o in parts[i][0]], c)


def _plain_outline(lp, curved) -> Outline:
    """Outline of the plain graph method: only its polyline is known, which may be as far from drawn
    curves as flattening allows (straight pieces are what was drawn)."""
    q = np.asarray(lp, float)
    q = q - q[0]
    pieces = [(np.stack([a, b]), np.zeros(2)) for a, b in zip(q, np.roll(q, -1, axis=0))]
    return Outline(lp, pieces, np.asarray(lp[0], float), slack=2.0 * flatten.CURVE_REL_TOL * _size(q) if curved else 0.0)


def _meet(tiny, out) -> bool:
    """The tiny outline touches or crosses the outline ``out`` (not a removed bridge or tail).

    Measured between the exact curves: they meet when closer than 4 x the kernel's fuzzy value for
    the outline's own size plus the rounding of the coordinates, so a small hole beside a wall,
    straight or curved, stays a hole however close it is drawn and however long the lines hanging on
    the outline are. Pieces of ``out`` whose control points are out of reach are skipped at once."""
    mag = max(float(np.abs(tiny.points).max()), float(np.abs(out.points).max()), float(np.abs(out.centre).max()))
    tol = 4.0 * OCC_FUZZY_REL * _size(out.points) + 8.0 * float(np.spacing(mag)) + tiny.slack + out.slack
    tlo, thi = tiny.piece_boxes()
    lo = (tlo.min(0) * tiny.scale + (tiny.centre - out.centre) - 2.0 * tol) / out.scale
    hi = (thi.max(0) * tiny.scale + (tiny.centre - out.centre) + 2.0 * tol) / out.scale
    plo, phi = out.piece_boxes()
    near = np.flatnonzero(np.all((plo <= hi) & (phi >= lo), axis=1))
    if not len(near):
        return False
    ext = max(_size(tiny.points), tol)
    unit = float(np.ldexp(1.0, int(np.frexp(ext)[1])))            # frame: the tiny outline, about size 1
    A = [(E * (tiny.scale / unit), L) for E, L in tiny.pieces]
    B = [((out.pieces[k][0] * out.scale + (out.centre - tiny.centre)) / unit, out.pieces[k][1]) for k in near]
    return any(_curves_within(a, b, tol / unit) for a in A for b in B)


def _curves_within(a, b, tol) -> bool:
    """Two Bezier pieces (E, log-weights) come within tol of each other.

    A piece lies within its control points' distance from the chord of that chord, and the chord
    within the same distance of the piece, so chord distances bound the distance of the curves both
    ways; the piece that is less straight is halved until the answer is clear, or until both are
    straight within 1e-3 x tol (so tol itself is met to 0.1 %: it is an estimated limit)."""
    def measured(E, L):
        return E, L, float(flatten._chord_deviation(E[None])[0])

    todo = [(measured(*a), measured(*b), 0)]
    while todo:
        p, q, depth = todo.pop()
        d = _seg_dist(p[0][[0, -1]], q[0][[0, -1]])
        bend = p[2] + q[2]
        if d - bend > tol:
            continue
        if d + bend <= tol or bend <= 1e-3 * tol or depth >= 2 * flatten.MAX_DEPTH:
            if d <= tol:
                return True
            continue
        first = p[2] >= q[2]
        E, L, _ = p if first else q
        for Eh, Lh in flatten._halves(E[None], L[None]):
            h = measured(Eh[0], flatten._standard(Lh)[0])
            todo.append((h, q, depth + 1) if first else (p, h, depth + 1))
    return False


def _mostly_inside(tiny, outs) -> bool:
    from .shapes import points_in_loops
    return float(points_in_loops([out.points for out in outs], np.asarray(tiny.points, float)).mean()) > 0.5
