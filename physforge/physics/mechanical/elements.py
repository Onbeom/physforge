"""Ten-node tetrahedra and six-node triangles: shape functions, integration, assembly.

Local order: corners 0-3, then the edges 01, 02, 03, 12, 13, 23 (triangle: 0-2, then 01, 02, 12).
"""
from __future__ import annotations

import numpy as np
import scipy.sparse as sp

EDGES = np.array([[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]])
TRI_EDGES = np.array([[0, 1], [0, 2], [1, 2]])
FACES = np.array([[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]])        # outward for a positive tetrahedron


def _permute(rows):
    from itertools import permutations
    pts, w = [], []
    for weight, base in rows:
        for p in sorted(set(permutations(base))):
            pts.append(p)
            w.append(weight)
    return np.array(pts), np.array(w)


_a, _b, _c = 0.31088591926330060980, 0.092735250310891226402, 0.045503704125649649492
_g = (5 - np.sqrt(5)) / 20
TET4 = _permute([(1 / 4, (_g, _g, _g, 1 - 3 * _g))])                                             # exact to degree 2
TET14 = _permute([(0.11268792571801585080, (_a, _a, _a, 1 - 3 * _a)),
                  (0.073493043116361949544, (_b, _b, _b, 1 - 3 * _b)),
                  (0.042546020777081466438, (_c, _c, 0.5 - _c, 0.5 - _c))])                      # degree 5
_d, _e = 0.445948490915964886318, 0.091576213509770743460
TRI6 = _permute([(0.223381589678011465862, (_d, _d, 1 - 2 * _d)), (0.109951743655321867471, (_e, _e, 1 - 2 * _e))])  # degree 4


def shape(L, edges):
    """Values of the quadratic shape functions at barycentric points L (points, corners)."""
    return np.hstack([L * (2 * L - 1), 4 * L[:, edges[:, 0]] * L[:, edges[:, 1]]])


def slope(L, edges):
    """Derivatives along L1..Ln (L0 = 1 - the others): (points, nodes, n)."""
    k = L.shape[1]
    d = np.zeros((len(L), k + len(edges), k))                 # with respect to every L first
    for i in range(k):
        d[:, i, i] = 4 * L[:, i] - 1
    for e, (i, j) in enumerate(edges):
        d[:, k + e, i], d[:, k + e, j] = 4 * L[:, j], 4 * L[:, i]
    return d[:, :, 1:] - d[:, :, :1]


def jacobian(X, L):
    """Gradients (e, q, node, axis) and volume weights factor det (e, q) of tetrahedra with node positions X."""
    d = slope(L, EDGES)
    J = np.einsum("eia,qib->eqab", X, d)
    det = np.linalg.det(J)
    return np.einsum("qib,eqba->eqia", d, np.linalg.inv(J)), det


class Assembly:
    """Everything about a mesh that does not depend on material values.

    The stiffness of an isotropic body is lambda * A + mu * B with A, B from `G`, so changing the material
    costs one weighted sum. Parts with different materials keep their own G and mass.
    """

    def __init__(self, x, tets, part, tri, tri_face, chunk=20000):
        self.x, self.tets, self.part, self.tri, self.tri_face = x, tets, part, tri, tri_face
        n = self.n = len(x)
        key = (tets[:, :, None].astype(np.int64) * n + tets[:, None, :]).ravel()
        unique, where = np.unique(key, return_inverse=True)
        self.indices = (unique % n).astype(np.int32)
        self.indptr = np.searchsorted(unique // n, np.arange(n + 1)).astype(np.int32)
        where = where.reshape(-1, 100)
        nnz = len(unique)
        self.parts = np.unique(part)
        self.G = {p: np.zeros((nnz, 9)) for p in self.parts}
        self.N = {p: np.zeros(nnz) for p in self.parts}       # integral of Ni Nj
        N14, N1 = shape(TET14[0], EDGES), np.empty(0)
        NN = np.einsum("qi,qj,q->qij", N14, N14, TET14[1] / 6).reshape(len(N14), 100)
        self.volume = np.empty(len(tets))
        self.centroid = np.empty((len(tets), 3))
        self.second = np.empty((len(tets), 3, 3))             # integral of x x^T
        for p in self.parts:
            e_all = np.flatnonzero(part == p)
            for s in range(0, len(e_all), chunk):
                e = e_all[s: s + chunk]
                X = x[tets[e]]
                g, det = jacobian(X, TET4[0])
                if not np.all(det > 0):
                    raise ValueError("뒤집힌 요소가 있습니다")
                w = det * TET4[1] / 6
                G = np.einsum("eqia,eqjb,eq->eijab", g, g, w, optimize=True).reshape(-1, 9)
                pos = where[e].ravel()
                for c in range(9):
                    self.G[p][:, c] += np.bincount(pos, G[:, c], nnz)
                det = jacobian(X, TET14[0])[1]
                self.N[p] += np.bincount(pos, (det @ NN).ravel(), nnz)
                w = det * TET14[1] / 6
                at = np.einsum("qi,eia->eqa", N14, X)
                self.volume[e] = w.sum(1)
                self.centroid[e] = np.einsum("eq,eqa->ea", w, at) / self.volume[e, None]
                self.second[e] = np.einsum("eq,eqa,eqb->eab", w, at, at)
        # surface
        self.TN, dT = shape(TRI6[0], TRI_EDGES), slope(TRI6[0], TRI_EDGES)
        X = x[tri]
        t = np.einsum("eia,qib->eqab", X, dT)
        self.tri_normal = np.cross(t[..., 0], t[..., 1])      # (triangle, point, xyz): direction and area
        size = np.linalg.norm(self.tri_normal, axis=2)
        self.tri_weight = size * TRI6[1] / 2
        self.tri_normal = self.tri_normal / size[..., None]
        self.tri_point = np.einsum("qi,eia->eqa", self.TN, X)

    def stiffness(self, lame):
        """lame: {part: (lambda, mu)} -> K as CSR (3 n)."""
        data = np.zeros((len(self.indices), 9))
        for p, (lam, mu) in lame.items():
            G = self.G[p]
            data += lam * G + mu * G[:, [0, 3, 6, 1, 4, 7, 2, 5, 8]]
            data[:, [0, 4, 8]] += mu * (G[:, 0] + G[:, 4] + G[:, 8])[:, None]
        return sp.bsr_matrix((data.reshape(-1, 3, 3), self.indices, self.indptr), shape=(3 * self.n,) * 2).tocsr()

    def mass(self, density):
        """density: {part: rho} -> the scalar mass matrix (n); the same for x, y and z."""
        return sp.csr_matrix((sum(rho * self.N[p] for p, rho in density.items()), self.indices, self.indptr), shape=(self.n,) * 2)

    def surface_load(self, tris, traction):
        """Nodal forces (n, 3) of tractions given at the integration points of the triangles."""
        f = np.einsum("qi,eq,eqa->eia", self.TN, self.tri_weight[tris], traction)
        out = np.zeros((self.n, 3))
        np.add.at(out, self.tri[tris].ravel(), f.reshape(-1, 3))
        return out

    def surface_mass(self, tris):
        """Integral of Ni Nj over triangles, as a sparse (n) matrix."""
        m = np.einsum("qi,qj,eq->eij", self.TN, self.TN, self.tri_weight[tris])
        t = self.tri[tris]
        return sp.csr_matrix((m.ravel(), (np.repeat(t, 6, 1).ravel(), np.tile(t, (1, 6)).ravel())), shape=(self.n,) * 2)


def quadratic(x, tets, tri):
    """Mid-edge nodes for a mesh of straight four-node tetrahedra."""
    n = len(x)
    e = np.sort(tets[:, EDGES].reshape(-1, 2), axis=1)
    key, where = np.unique(e[:, 0].astype(np.int64) * n + e[:, 1], return_inverse=True)
    mid = 0.5 * (x[key // n] + x[key % n])
    t = np.sort(tri[:, TRI_EDGES].reshape(-1, 2), axis=1)
    return (np.vstack([x, mid]), np.hstack([tets, n + where.reshape(-1, 6)]),
            np.hstack([tri, n + np.searchsorted(key, t[:, 0].astype(np.int64) * n + t[:, 1]).reshape(-1, 3)]))


def box(origin, size, cells):
    """A box cut into six tetrahedra per cell. Faces 1-6: xmin, xmax, ymin, ymax, zmin, zmax."""
    n = np.asarray(cells, int) + 1
    axes = [o + s * np.linspace(0, 1, k) for o, s, k in zip(origin, size, n)]
    x = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    i, j, k = (a.ravel() for a in np.meshgrid(*(np.arange(m - 1) for m in n), indexing="ij"))

    def node(a, b, c):
        return ((i + a) * n[1] + (j + b)) * n[2] + (k + c)
    tets = []
    for p in ((0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)):       # one along each path 000 -> 111
        at, path = [0, 0, 0], [node(0, 0, 0)]
        for a in p:
            at[a] = 1
            path.append(node(*at))
        even = p in ((0, 1, 2), (1, 2, 0), (2, 0, 1))
        tets.append(np.column_stack(path if even else [path[0], path[2], path[1], path[3]]))
    tets = np.vstack(tets)
    f = tets[:, FACES].reshape(-1, 3)
    _, first, count = np.unique(np.sort(f, axis=1), axis=0, return_index=True, return_counts=True)
    tri = f[first[count == 1]]
    face = np.zeros(len(tri), int)
    lo, hi = np.asarray(origin, float), np.asarray(origin, float) + size
    for a in range(3):
        for b, v in enumerate((lo[a], hi[a])):
            face[np.all(np.abs(x[tri][:, :, a] - v) < 1e-9 * max(size), axis=1)] = 2 * a + b + 1
    return (*quadratic(x, tets, tri), np.ones(len(tets), int), face)
