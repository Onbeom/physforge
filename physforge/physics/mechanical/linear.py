"""Solving K u = f and K v = lambda M v for large elastic bodies.

Small systems are factorised. Large ones use conjugate gradients with a two-grid preconditioner: patches of
neighbouring nodes that move like rigid bodies form the coarse problem (smoothed aggregation, Vanek, Mandel
and Brezina 1996), which is factorised. The number of iterations hardly depends on the size of the mesh.
"""
from __future__ import annotations

import numpy as np
import scipy.linalg as la
import scipy.sparse as sp
import scipy.sparse.linalg as sl

DIRECT = 20000                                              # unknowns up to which factorising is quicker


class Unsolved(ArithmeticError):
    pass


def factor(K):
    try:
        return sl.splu(K.tocsc(), permc_spec="MMD_AT_PLUS_A", diag_pivot_thresh=0.0, options={"SymmetricMode": True})
    except RuntimeError as e:
        raise Unsolved("풀 수 없는 방정식입니다 (받침이 부족하거나 값이 0 인 물성)") from e


def rigid(x) -> np.ndarray:
    """The six rigid motions of points x: (3 n, 6), about the origin; the angles in rad."""
    n = len(x)
    B = np.zeros((n, 3, 6))
    B[:, [0, 1, 2], [0, 1, 2]] = 1
    B[:, 1, 3], B[:, 2, 3] = -x[:, 2], x[:, 1]
    B[:, 0, 4], B[:, 2, 4] = x[:, 2], -x[:, 0]
    B[:, 0, 5], B[:, 1, 5] = -x[:, 1], x[:, 0]
    return B.reshape(-1, 6)


def _aggregates(S) -> np.ndarray:
    """A patch number for every node: around seeds that have no neighbour in a patch yet, then the rest."""
    n, start, near = S.shape[0], S.indptr, S.indices
    patch, k = -np.ones(n, int), 0
    for i in range(n):
        around = near[start[i]: start[i + 1]]
        if patch[i] < 0 and np.all(patch[around] < 0):
            patch[around] = patch[i] = k
            k += 1
    first = patch.copy()
    for i in np.flatnonzero(first < 0):
        around = first[near[start[i]: start[i + 1]]]
        around = around[around >= 0]
        if len(around):
            patch[i] = around[0]
        else:
            patch[i], k = k, k + 1
    return patch


class Solver:
    """Solves with a symmetric positive definite K; `fixed` unknowns (a mask) are held at zero."""

    def __init__(self, K, x, fixed, tol=1e-10, direct=DIRECT):
        self.fixed, self.tol, self.iterations = fixed, tol, 0
        self.free = np.flatnonzero(~fixed)
        d = K.diagonal()
        if len(self.free) == 0:
            raise Unsolved("움직일 수 있는 점이 없습니다")
        if not np.all(d[self.free] > 0) or not np.all(np.isfinite(K.data)):
            raise Unsolved("강성이 0 이하이거나 유한하지 않습니다: 물성을 확인하세요")
        self.lu = self.coarse = None
        if len(self.free) <= direct:
            self.lu = factor(K[self.free][:, self.free])
            return
        hold = sp.diags((~fixed).astype(float))
        K = self.K = (hold @ K @ hold + sp.diags(np.where(fixed, 1.0, 0.0) * np.where(d > 0, d, 1.0))).tobsr((3, 3))
        n = len(x)
        row = np.repeat(np.arange(n), np.diff(K.indptr))
        size = np.sqrt(np.sum(K.data ** 2, axis=(1, 2)))
        own = row == K.indices
        diag = np.empty(n)
        diag[row[own]] = size[own]
        strong = size > 0.02 * np.sqrt(diag[row] * diag[K.indices])
        patch = _aggregates(sp.csr_matrix((size[strong], (row[strong], K.indices[strong])), shape=(n, n)))
        B = rigid((x - x.mean(0)) / np.ptp(x, axis=0).max())
        B[fixed] = 0
        B = B.reshape(n, 3, 6)
        order = np.argsort(patch, kind="stable")
        ends = np.searchsorted(patch[order], np.arange(patch.max() + 2))
        rows, cols, vals, c = [], [], [], 0
        for a, b in zip(ends[:-1], ends[1:]):               # an orthonormal basis of the rigid motions of each patch
            i = order[a:b]
            U, s, _ = np.linalg.svd(B[i].reshape(-1, 6), full_matrices=False)
            U = U[:, s > 1e-8 * max(s[0], 1e-300)] if s[0] > 0 else U[:, :0]
            dof = (3 * i[:, None] + np.arange(3)).ravel()
            rows.append(np.repeat(dof, U.shape[1]))
            cols.append(np.tile(np.arange(c, c + U.shape[1]), len(dof)))
            vals.append(U.ravel())
            c += U.shape[1]
        T = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(3 * n, c))
        self.D = sp.bsr_matrix((np.linalg.inv(K.data[own]), np.arange(n), np.arange(n + 1)), shape=K.shape)
        v = np.random.default_rng(0).standard_normal(3 * n)
        for _ in range(20):
            v = self.D @ (K @ v)
            top = float(np.linalg.norm(v))
            v /= top
        self.top = 1.1 * top                                # above the largest eigenvalue of D K
        self.P = sp.csr_matrix(T - (4 / 3 / self.top) * (self.D @ (K @ T)))
        self.R = self.P.T.tocsr()
        self.coarse = factor(self.R @ K @ self.P)

    def _smooth(self, b, x):
        """Three steps of Chebyshev iteration against the errors the coarse problem cannot see."""
        low, high = self.top / 8, self.top
        mid, half = (high + low) / 2, (high - low) / 2
        r = self.D @ (b if x is None else b - self.K @ x)
        d = r / mid
        x = d if x is None else x + d
        s, rho = mid / half, half / mid
        for _ in range(2):
            r = self.D @ (b - self.K @ x)
            new = 1 / (2 * s - rho)
            d = new * rho * d + 2 * new / half * r
            rho, x = new, x + d
        return x

    def precondition(self, b):
        x = self._smooth(b, None)
        x = x + self.P @ self.coarse.solve(np.asarray(self.R @ (b - self.K @ x)))
        return self._smooth(b, x)

    def solve(self, b):
        """b: (3 n) or (3 n, k). The values at fixed unknowns are ignored."""
        one = b.ndim == 1
        b = b[:, None] if one else b
        x = np.zeros(b.shape)
        if self.lu is not None:
            x[self.free] = self.lu.solve(b[self.free])
        else:
            r = np.where(self.fixed[:, None], 0.0, b)
            goal = self.tol * np.linalg.norm(r, axis=0)
            z = self.precondition(r)
            p, rz = z, np.sum(r * z, axis=0)
            for self.iterations in range(1, 501):
                Kp = self.K @ p
                on = np.linalg.norm(r, axis=0) > goal       # finished columns stay as they are
                a = np.where(on, rz / np.where(on, np.sum(p * Kp, axis=0), 1.0), 0.0)
                x += a * p
                r -= a * Kp
                if np.all(np.linalg.norm(r, axis=0) <= goal):
                    break
                z = self.precondition(r)
                new = np.sum(r * z, axis=0)
                p, rz = z + np.where(rz > 0, new / np.where(rz > 0, rz, 1.0), 0.0) * p, new
            else:
                raise Unsolved("연립방정식의 반복 계산이 수렴하지 않았습니다 (요소가 너무 찌그러졌거나 물성 차이가 너무 큽니다)")
        return x[:, 0] if one else x


def _lobpcg(K, M, precondition, X, count):
    """Locally optimal block preconditioned conjugate gradients (Knyazev 2001). More vectors are carried than
    are wanted, and only the wanted ones have to converge."""
    k = X.shape[1]
    basis, n = X, k
    for _ in range(300):
        for _ in range(2):                                  # M-orthonormal; combinations that are there already are dropped
            MB = M(basis)
            G = basis.T @ MB
            s = 1 / np.sqrt(np.maximum(np.diag(G), 1e-300))
            w, Q = la.eigh(G * s * s[:, None])
            keep = w > 1e-14 * w[-1]
            basis = (basis * s) @ (Q[:, keep] / np.sqrt(w[keep]))
        lam, Q = la.eigh(basis.T @ K(basis))
        new = basis @ Q[:, :k]
        P = new - X @ np.linalg.lstsq(X[:: max(1, len(X) // 4000)], new[:: max(1, len(X) // 4000)], rcond=None)[0] if n > k else None
        X = new
        MX = M(X)
        R = K(X) - MX * lam[:k]
        if np.all(np.linalg.norm(R, axis=0)[:count] <= 1e-6 * lam[:count] * np.linalg.norm(MX, axis=0)[:count]):
            return lam[:k], X
        basis = np.hstack([X, precondition(R)] + ([P] if P is not None else []))
        n = basis.shape[1]
    raise Unsolved("고유 진동수 계산이 수렴하지 않았습니다")


def modes(solver: Solver, stiffness, mass, count: int, still=None):
    """The lowest eigenpairs of K v = lambda M v.

    stiffness(V), mass(V): products for blocks of vectors that are zero at the fixed unknowns; solver: solves
    with K, or with something close to it; still: motions to leave out (the free rigid ones, columns).
    Returns lambda and M-orthonormal vectors.
    """
    free, n = solver.free, len(solver.fixed)
    if still is not None:
        still = still @ np.linalg.inv(la.cholesky(still.T @ mass(still)))
        held = mass(still)

    def full(V):
        out = np.zeros((n, V.shape[1]))
        out[free] = V
        return out

    def elastic(V):
        return V if still is None else V - still[free] @ (held[free].T @ V)

    def quick(V):
        return elastic((solver.solve if solver.lu is not None else solver.precondition)(full(V))[free])
    count = min(count, len(free) - 1 - (0 if still is None else still.shape[1]))
    if count < 1:
        raise Unsolved("찾을 고유 진동수가 없습니다")
    start = elastic(np.random.default_rng(0).standard_normal((len(free), min(count + 4, len(free)))))
    lam, V = _lobpcg(lambda V: stiffness(full(V))[free], lambda V: mass(full(V))[free], quick,
                     elastic(solver.solve(mass(full(start)))[free]), count)
    order = np.argsort(lam)[:count]
    V = V[:, order]
    return lam[order], full(V / np.sqrt(np.sum(V * mass(full(V))[free], axis=0)))
