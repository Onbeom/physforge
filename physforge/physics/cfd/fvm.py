"""Finite-volume building blocks shared by every transported quantity.

A transported quantity phi lives on a structured array of control volumes
(CVs). For each axis we describe the CV faces between neighbouring unknowns
(interior faces) plus the two boundary faces. The assembler turns convection
and diffusion into the familiar discrete form

    aP * phiP = sum(a_nb * phi_nb) + b

following Patankar (1980). Higher-order convection uses deferred correction
on top of the implicit first-order upwind operator.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

TINY = 1e-30

# Convection schemes. Base-coefficient function A(|P|) from Patankar Table 5.2.
SCHEMES = ("upwind", "hybrid", "power_law", "second_order_upwind", "central")
DEFERRED = {"second_order_upwind", "central"}


def a_of_peclet(scheme: str, pe_abs: np.ndarray) -> np.ndarray:
    if scheme == "hybrid":
        return np.maximum(0.0, 1.0 - 0.5 * pe_abs)
    if scheme == "power_law":
        return np.maximum(0.0, (1.0 - 0.1 * pe_abs)) ** 5
    # upwind and every deferred-correction scheme use the upwind base operator
    return np.ones_like(pe_abs)


def _sl(dim, axis, s):
    idx = [slice(None)] * dim
    idx[axis] = s
    return tuple(idx)


@dataclass
class BoundaryFace:
    """One end (low/high) of an axis for the CV array.

    kind: 'value'   phi_b known at distance D-based (Dirichlet, uses D and flux)
          'none'    no face (rows at this end are fixed by the caller)
    For zero-gradient boundaries use kind='value' with D=0 and val = backflow value.
    F is the mass flux in the +axis direction through the boundary face.
    """

    kind: str = "none"
    F: np.ndarray | float = 0.0
    D: np.ndarray | float = 0.0
    val: np.ndarray | float = 0.0


@dataclass
class AxisFaces:
    pos: np.ndarray            # positions of the unknowns along this axis (m)
    face_pos: np.ndarray       # positions of interior CV faces (m-1)
    F: np.ndarray              # interior mass flux, +axis direction (axis length m-1)
    D: np.ndarray              # interior diffusion conductance (broadcastable)
    low: BoundaryFace = field(default_factory=BoundaryFace)
    high: BoundaryFace = field(default_factory=BoundaryFace)
    buried: np.ndarray | None = None  # unknowns inside an obstacle: their values are not part of the flow


class LinearSystem:
    """Coefficients of aP*phi = sum(anb*phi_nb) + b on a structured array."""

    def __init__(self, shape):
        self.shape = tuple(shape)
        self.dim = len(shape)
        self.aP = np.zeros(shape)
        self.b = np.zeros(shape)
        self.anb = {}  # (axis, +1 | -1) -> coefficient of neighbour at +1/-1
        self.fixed = np.zeros(shape, dtype=bool)
        self.fixed_val = np.zeros(shape)
        self.sum_anb = np.zeros(shape)

    # --------------------------------------------------------------
    def apply_fixed(self):
        f = self.fixed
        if not f.any():
            return
        self.aP[f] = 1.0
        self.b[f] = self.fixed_val[f]
        for key in self.anb:
            self.anb[key][f] = 0.0
        self.sum_anb[f] = 0.0

    def relax(self, alpha: float, phi_old: np.ndarray):
        """Patankar implicit under-relaxation (not applied to fixed rows)."""
        free = ~self.fixed
        aPr = self.aP / alpha
        self.b = np.where(free, self.b + (1.0 - alpha) * aPr * phi_old, self.b)
        self.aP = np.where(free, aPr, self.aP)

    def residual(self, phi: np.ndarray) -> tuple[float, float]:
        """Return (sum |r|, sum |aP*phi|) over free rows for the current system."""
        r = self.b - self.aP * phi
        for (a, s), c in self.anb.items():
            nb = np.zeros_like(phi)
            if s > 0:
                nb[_sl(self.dim, a, slice(0, -1))] = phi[_sl(self.dim, a, slice(1, None))]
            else:
                nb[_sl(self.dim, a, slice(1, None))] = phi[_sl(self.dim, a, slice(0, -1))]
            r += c * nb
        free = ~self.fixed
        return float(np.abs(r[free]).sum()), float(np.abs((self.aP * phi)[free]).sum())

    def matrix(self):
        n = int(np.prod(self.shape))
        diags = [self.aP.ravel()]
        offsets = [0]
        for (a, s), c in self.anb.items():
            if self.shape[a] < 2:  # no neighbours along a single-cell axis (and its stride would repeat)
                continue
            stride = int(np.prod(self.shape[a + 1:])) if a + 1 < self.dim else 1
            if stride >= n:
                continue
            flat = c.ravel()
            if s > 0:
                diags.append(-flat[: n - stride])
                offsets.append(stride)
            else:
                diags.append(-flat[stride:])
                offsets.append(-stride)
        return sp.diags(diags, offsets, shape=(n, n), format="csr")


def assemble(phi: np.ndarray, axes: list[AxisFaces], scheme: str,
             vol: np.ndarray | float, Sc=None, Sp=None, b_extra=None) -> LinearSystem:
    """Assemble convection-diffusion for phi on a structured CV array.

    Sc, Sp: linearised source per unit volume (S = Sc + Sp*phi, Sp <= 0).
    b_extra: already-integrated source (e.g. pressure force).
    """
    shape = phi.shape
    dim = phi.ndim
    sysm = LinearSystem(shape)
    netF = np.zeros(shape)
    bsum = np.zeros(shape)
    aPb = np.zeros(shape)

    for a, ax in enumerate(axes):
        m = shape[a]
        F = np.broadcast_to(ax.F, _shape_with(shape, a, m - 1)) if m > 1 else None
        hi = np.zeros(shape)
        lo = np.zeros(shape)
        if m > 1:
            D = np.broadcast_to(ax.D, F.shape)
            pe = np.abs(F) / np.maximum(D, TINY)
            Ad = D * a_of_peclet(scheme, pe)
            a_high = Ad + np.maximum(-F, 0.0)   # row k sees neighbour k+1
            a_low = Ad + np.maximum(F, 0.0)     # row k+1 sees neighbour k
            hi[_sl(dim, a, slice(0, m - 1))] = a_high
            lo[_sl(dim, a, slice(1, m))] = a_low
            netF[_sl(dim, a, slice(0, m - 1))] += F
            netF[_sl(dim, a, slice(1, m))] -= F
            if scheme in DEFERRED:
                bsum += _deferred_correction(phi, ax, F, a, scheme)
        sysm.anb[(a, +1)] = hi
        sysm.anb[(a, -1)] = lo
        sysm.sum_anb += hi + lo
        # boundary faces
        # (the side flag, not the row index, decides the outward direction: with a single
        #  cell along this axis both boundary faces belong to row 0)
        for is_high, end, bf in ((False, 0, ax.low), (True, m - 1, ax.high)):
            if bf.kind == "none":
                continue
            sl = _sl(dim, a, slice(end, end + 1))
            Fb = np.broadcast_to(np.asarray(bf.F, dtype=float), shape)[sl]
            Db = np.broadcast_to(np.asarray(bf.D, dtype=float), shape)[sl]
            vb = np.broadcast_to(np.asarray(bf.val, dtype=float), shape)[sl]
            Fout = Fb if is_high else -Fb
            ab = Db + np.maximum(-Fout, 0.0)
            aPb[sl] += ab
            bsum[sl] += ab * vb
            netF[sl] += Fout

    sysm.aP = sysm.sum_anb + aPb + np.maximum(netF, 0.0)
    sysm.b = bsum
    if Sc is not None:
        sysm.b = sysm.b + Sc * vol
    if Sp is not None:
        sysm.aP = sysm.aP - Sp * vol
    if b_extra is not None:
        sysm.b = sysm.b + b_extra
    return sysm


def interp_weights(xc: np.ndarray, xf_inner: np.ndarray) -> np.ndarray:
    """w for linear interpolation to inner faces: phi_f = (1-w)*phi[j-1] + w*phi[j]."""
    return (xf_inner - xc[:-1]) / (xc[1:] - xc[:-1])


def to_faces(arr: np.ndarray, axis: int, xc: np.ndarray, xf: np.ndarray) -> np.ndarray:
    """Linearly interpolate a cell array to all faces along axis (boundary faces copy the edge cell)."""
    dim = arr.ndim
    n = arr.shape[axis]
    out_shape = list(arr.shape)
    out_shape[axis] = n + 1
    out = np.empty(out_shape)
    out[_sl(dim, axis, slice(0, 1))] = arr[_sl(dim, axis, slice(0, 1))]
    out[_sl(dim, axis, slice(n, n + 1))] = arr[_sl(dim, axis, slice(n - 1, n))]
    if n > 1:
        w = interp_weights(xc, xf[1:-1])
        bsh = [1] * dim
        bsh[axis] = -1
        w = w.reshape(bsh)
        out[_sl(dim, axis, slice(1, n))] = ((1 - w) * arr[_sl(dim, axis, slice(0, n - 1))]
                                            + w * arr[_sl(dim, axis, slice(1, n))])
    return out


def cell_gradient(phi, axis, xc, xf, solid=None, lo=None, hi=None, wall=None):
    """d(phi)/dx along one axis at the cell centres.

    lo, hi: values on the two domain-boundary faces (None: one-sided difference there).
    wall:   value on obstacle surfaces, which lie on cell faces (None: one-sided difference).
    Values stored in solid cells are never used; the gradient inside solids is 0.
    """
    dim = phi.ndim
    n = phi.shape[axis]
    if solid is None or not solid.any():
        parts, x = [phi], [xc]
        if lo is not None:
            parts, x = [lo] + parts, [xf[:1]] + x
        if hi is not None:
            parts, x = parts + [hi], x + [xf[-1:]]
        if n == 1 and len(parts) == 1:
            return np.zeros(phi.shape)
        g = np.gradient(np.concatenate(parts, axis=axis), np.concatenate(x), axis=axis)
        first = 0 if lo is None else 1
        return g[_sl(dim, axis, slice(first, first + n))]
    bsh = [1] * dim
    bsh[axis] = -1
    half = np.broadcast_to((0.5 * np.diff(xf)).reshape(bsh), phi.shape)
    side = []
    for step, bval in ((-1, lo), (+1, hi)):
        value = np.zeros(phi.shape)
        dist = half.copy()  # domain face or obstacle surface: half a cell away
        known = np.zeros(phi.shape, dtype=bool)
        edge = _sl(dim, axis, slice(0, 1) if step < 0 else slice(n - 1, n))
        if bval is not None:
            value[edge] = bval
            known[edge] = True
        if n > 1:
            here = _sl(dim, axis, slice(1, n) if step < 0 else slice(0, n - 1))
            there = _sl(dim, axis, slice(0, n - 1) if step < 0 else slice(1, n))
            blocked = solid[there]
            value[here] = np.where(blocked, 0.0 if wall is None else wall, phi[there])
            dist[here] = np.where(blocked, half[here], np.diff(xc).reshape(bsh))
            known[here] = ~blocked | (wall is not None)
        side.append((value, dist, known))
    (fm, hm, km), (fp, hp, kp) = side
    both = (hm * hm * fp + (hp * hp - hm * hm) * phi - hp * hp * fm) / (hm * hp * (hm + hp))
    g = np.where(km & kp, both, np.where(kp, (fp - phi) / hp, np.where(km, (phi - fm) / hm, 0.0)))
    return np.where(solid, 0.0, g)


def _shape_with(shape, axis, length):
    s = list(shape)
    s[axis] = length
    return tuple(s)


def _deferred_correction(phi, ax: AxisFaces, F, a, scheme):
    """Explicit source -sum(F_out*(phi_HO - phi_UD)) for interior faces."""
    dim = phi.ndim
    m = phi.shape[a]
    out = np.zeros(phi.shape)
    if m < 2:
        return out
    P = ax.pos
    xf = ax.face_pos
    bsh = [1] * dim
    bsh[a] = -1
    pk = phi[_sl(dim, a, slice(0, m - 1))]
    pk1 = phi[_sl(dim, a, slice(1, m))]
    up = np.where(F > 0, pk, pk1)
    clear = np.ones(phi.shape, dtype=bool) if ax.buried is None else ~ax.buried
    if scheme == "central":
        w = ((xf - P[:-1]) / (P[1:] - P[:-1])).reshape(bsh)
        ho = pk + w * (pk1 - pk)
        corr = F * (ho - up)
    else:  # second-order upwind (linear extrapolation from the upstream side; first order next to walls)
        ho = up.copy()
        if m >= 3:
            # positive flux: needs k-1 (k = 1..m-2)
            k_lo = slice(1, m - 1)
            pm = phi[_sl(dim, a, slice(0, m - 2))]
            pc = phi[_sl(dim, a, k_lo)]
            fac = ((xf[1:] - P[1:-1]) / (P[1:-1] - P[:-2])).reshape(bsh)
            ext_pos = pc + (pc - pm) * fac
            # negative flux: needs k+2 (k = 0..m-3)
            pn = phi[_sl(dim, a, slice(1, m - 1))]
            pnn = phi[_sl(dim, a, slice(2, m))]
            fac2 = ((P[1:-1] - xf[:-1]) / (P[2:] - P[1:-1])).reshape(bsh)
            ext_neg = pn + (pn - pnn) * fac2
            Fpos = F[_sl(dim, a, slice(1, m - 1))]
            Fneg = F[_sl(dim, a, slice(0, m - 2))]
            ho_pos_part = ho[_sl(dim, a, slice(1, m - 1))]
            ho[_sl(dim, a, slice(1, m - 1))] = np.where(
                (Fpos > 0) & clear[_sl(dim, a, slice(0, m - 2))], ext_pos, ho_pos_part)
            ho_neg_part = ho[_sl(dim, a, slice(0, m - 2))]
            ho[_sl(dim, a, slice(0, m - 2))] = np.where(
                (Fneg <= 0) & clear[_sl(dim, a, slice(2, m))], ext_neg, ho_neg_part)
        corr = F * (ho - up)
    out[_sl(dim, a, slice(0, m - 1))] -= corr
    out[_sl(dim, a, slice(1, m))] += corr
    return out


# ----------------------------------------------------------------------
# Linear solvers
# ----------------------------------------------------------------------
DIRECT_LIMIT_2D = 90_000
DIRECT_LIMIT_3D = 25_000


def solve_linear(A, b, x0, dim, kind="momentum", method="auto", rtol=None):
    n = A.shape[0]
    limit = DIRECT_LIMIT_2D if dim == 2 else DIRECT_LIMIT_3D
    # Transport equations (momentum, k, omega) are diagonally dominant and only
    # need a partial solve inside the outer SIMPLE loop; the pressure
    # correction benefits from an exact solve while it is affordable.
    if method == "direct" or (method == "auto" and kind == "pressure" and n <= limit):
        return spla.spsolve(A.tocsc(), b)
    diag = A.diagonal()
    diag = np.where(np.abs(diag) > TINY, diag, 1.0)
    M = spla.LinearOperator(A.shape, matvec=lambda v: v / diag)
    # Tolerance is relative to the residual of the starting guess, so the
    # outer iteration can converge to machine precision.
    if rtol is None:
        rtol = 0.01 if kind != "pressure" else 1e-4
    maxiter = 100 if kind != "pressure" else 3000
    r0 = b - A @ x0
    nr0 = np.linalg.norm(r0)
    if nr0 <= TINY or nr0 <= 1e-14 * max(np.linalg.norm(b), TINY):
        return x0.copy()
    dx, _info = spla.bicgstab(A, r0, x0=np.zeros_like(x0), rtol=rtol, maxiter=maxiter, M=M)
    return x0 + dx
