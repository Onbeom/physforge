"""Structured Cartesian grid (2D or 3D) with optional cell-size grading.

Coordinates are SI metres in a right-handed Cartesian frame. Axis 0 = x,
axis 1 = y, axis 2 = z. The grid stores face (node-line) coordinates per axis;
cell centres and widths are derived from them.
"""
from __future__ import annotations

import numpy as np

AXES = "xyz"
GRADING_TYPES = ("uniform", "one_sided", "two_sided", "wall_refined", "focus")


def _geometric_sizes(n: int, ratio: float) -> np.ndarray:
    """Cell sizes growing geometrically so that last/first == ratio (sum = 1)."""
    if n <= 1 or abs(ratio - 1.0) < 1e-12:
        return np.full(n, 1.0 / max(n, 1))
    g = ratio ** (1.0 / (n - 1))
    s = g ** np.arange(n)
    return s / s.sum()


def _two_sided_sizes(n: int, ratio: float) -> np.ndarray:
    """Symmetric geometric cell sizes with middle/end == ratio (sum = 1), for even and odd n."""
    m = (n - 1) // 2
    if m < 1 or abs(ratio - 1.0) < 1e-12:
        return np.full(n, 1.0 / max(n, 1))
    i = np.arange(n)
    s = (ratio ** (1.0 / m)) ** np.minimum(i, n - 1 - i)
    return s / s.sum()


def _ratio_for_first(sizes, n: int, first_fraction: float) -> float:
    """Ratio for which the first of the n cells made by sizes(n, ratio) is first_fraction of the length."""
    if n <= 1 or first_fraction >= 1.0 / n:
        return 1.0
    lo, hi = 1.0, 1e7
    for _ in range(200):
        mid = np.sqrt(lo * hi)
        if sizes(n, mid)[0] > first_fraction:
            lo = mid
        else:
            hi = mid
    return float(np.sqrt(lo * hi))


def _grow(m: int, g: float) -> np.ndarray:
    """m cell sizes growing by g away from a refined zone (first one = 1)."""
    return g ** np.arange(1, m + 1, dtype=float)


def _cells_to_cover(length: float, h: float, g: float) -> int:
    if length <= 0:
        return 0
    if abs(g - 1.0) < 1e-12:
        return int(np.ceil(length / h))
    return int(np.ceil(np.log(1.0 + length * (g - 1.0) / (h * g)) / np.log(g)))


def _growth_for(length: float, m: int, h: float) -> float:
    """g >= 1 with h*(g + g^2 + ... + g^m) = length (needs length >= m*h)."""
    if m * h >= length:
        return 1.0
    def total(g):
        return h * float(np.sum(g ** np.arange(1, m + 1, dtype=float)))
    lo, hi = 1.0, 2.0
    while total(hi) < length:
        hi *= 2.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if total(mid) < length:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def focus_faces(length: float, n: int, a: float, b: float, growth: float) -> np.ndarray:
    """n cells on [0, length]: uniform inside [a, b], growing outward toward both ends.

    The cell counts are chosen for the requested growth; with the counts fixed, each outer part
    gets its own growth g >= 1 so its first cell is g times the inner cell and the cells fill the
    part exactly (sizes never shrink away from the zone). A gap thinner than one inner cell is
    added to the uniform zone.
    """
    a = min(max(a, 0.0), length)
    b = min(max(b, a), length)
    g = max(float(growth), 1.0)
    if b - a <= 0 or n < 3:
        return np.linspace(0.0, length, n + 1)
    for _ in range(3):
        lo, hi = 1e-9 * length, length
        for _ in range(200):          # finest size h so that the cell counts add up to n
            h = np.sqrt(lo * hi)
            total = int(np.ceil((b - a) / h)) + _cells_to_cover(a, h, g) + _cells_to_cover(length - b, h, g)
            if total > n:
                lo = h
            else:
                hi = h
        h = hi
        changed = False
        if 0.0 < a < h:              # gap too thin for one outer cell: part of the zone
            a, changed = 0.0, True
        if 0.0 < length - b < h:
            b, changed = length, True
        if not changed:
            break
    m_l = _cells_to_cover(a, h, g)
    m_r = _cells_to_cover(length - b, h, g)
    while m_l + m_r + 1 > n and (m_l or m_r):
        if m_l >= m_r and m_l > 0:
            m_l -= 1
        elif m_r > 0:
            m_r -= 1
    if a > 0 and m_l == 0:
        m_l = 1
    if length - b > 0 and m_r == 0:
        m_r = 1
    m_in = n - m_l - m_r
    if m_in < 1:
        return np.linspace(0.0, length, n + 1)
    for _ in range(2 * n + 2):       # every outer cell must be at least as large as an inner cell
        h_in = (b - a) / m_in
        if m_l > 1 and a < m_l * h_in:
            m_l, m_in = m_l - 1, m_in + 1
        elif m_l == 1 and a < h_in:      # a single thin outer cell joins the zone
            a, m_l, m_in = 0.0, 0, m_in + 1
        elif m_r > 1 and (length - b) < m_r * h_in:
            m_r, m_in = m_r - 1, m_in + 1
        elif m_r == 1 and (length - b) < h_in:
            b, m_r, m_in = length, 0, m_in + 1
        else:
            break
    h_in = (b - a) / m_in
    parts = []
    if m_l:
        s_l = h_in * _grow(m_l, _growth_for(a, m_l, h_in))[::-1]
        parts.append(s_l / s_l.sum() * a)
    parts.append(np.full(m_in, h_in))
    if m_r:
        s_r = h_in * _grow(m_r, _growth_for(length - b, m_r, h_in))
        parts.append(s_r / s_r.sum() * (length - b))
    faces = np.concatenate([[0.0], np.cumsum(np.concatenate(parts))])
    faces[-1] = length
    return faces


def axis_faces(length: float, n: int, grading: dict | None = None, start: float = 0.0) -> np.ndarray:
    """Face coordinates (n+1 values) along one axis.

    grading types:
      uniform                      equal cells
      one_sided   ratio=r          last cell / first cell = r (r<1 shrinks toward the max end)
      two_sided   ratio=r          middle cell / end cell = r (fine at both ends, e.g. walls)
      wall_refined first_cell=h, side=min|max|both   first cell height next to the wall(s)
      focus       start, end (world m), growth=g     uniform cells inside [start, end], growing by g outside
    """
    grading = grading or {"type": "uniform"}
    kind = grading.get("type", "uniform")
    if kind == "focus":
        # world coordinates of the refined zone (e.g. around a body)
        return start + focus_faces(float(length), int(n), float(grading["start"]) - start,
                                   float(grading["end"]) - start, float(grading.get("growth", 1.1)))
    r = float(grading.get("ratio", 1.0))
    if not 0.0 < r < np.inf:
        raise ValueError("grading ratio must be a positive finite number")
    if kind == "wall_refined":
        # first cell height next to the wall(s) given in metres
        first = float(grading.get("first_cell", length / n))
        where = grading.get("side", "both")
        if first * n >= length or n < 2:
            kind = "uniform"
        else:
            kind = "two_sided" if where == "both" else "one_sided"
            r = _ratio_for_first(_two_sided_sizes if where == "both" else _geometric_sizes, n, first / length)
            if where == "max":
                r = 1.0 / r
    if kind == "one_sided":
        sizes = _geometric_sizes(n, r)
    elif kind == "two_sided":
        sizes = _two_sided_sizes(n, r)
    else:
        sizes = np.full(n, 1.0 / n)
    faces = np.concatenate([[0.0], np.cumsum(sizes)])
    faces[-1] = 1.0
    return start + faces * float(length)


class Grid:
    """Cartesian structured grid. ``n`` is the number of cells per axis."""

    def __init__(self, size, cells, grading=None, origin=None):
        self.dim = len(size)
        if self.dim not in (2, 3):
            raise ValueError("dimension must be 2 or 3")
        self.size = [float(s) for s in size]
        if any(float(c) != np.floor(float(c)) or not np.isfinite(float(c)) for c in cells):
            raise ValueError("cell counts must be whole numbers")
        self.n = tuple(int(c) for c in cells)
        if len(self.n) != self.dim:
            raise ValueError("cells must have one entry per axis")
        if min(self.n) < 1:
            raise ValueError("each axis needs at least one cell")
        self.origin = [float(o) for o in (origin or [0.0] * self.dim)]
        grading = grading or [{"type": "uniform"}] * self.dim
        self.grading = list(grading)
        self.xf = [axis_faces(self.size[a], self.n[a], self.grading[a], self.origin[a]) for a in range(self.dim)]
        self.xc = [0.5 * (f[1:] + f[:-1]) for f in self.xf]
        if not all(np.isfinite(f).all() and (np.diff(f) > 0).all() for f in self.xf):
            raise ValueError("size, origin and grading must give finite, increasing cell faces")
        self.dx = [np.diff(f) for f in self.xf]

    # ------------------------------------------------------------------
    @property
    def ncells(self) -> int:
        return int(np.prod(self.n))

    def bshape(self, arr, axis):
        """Reshape a 1-D array so it broadcasts along ``axis``."""
        s = [1] * self.dim
        s[axis] = -1
        return np.asarray(arr, dtype=float).reshape(s)

    def cell_volumes(self) -> np.ndarray:
        v = np.ones(self.n)
        for a in range(self.dim):
            v = v * self.bshape(self.dx[a], a)
        return v

    def cell_centres(self):
        return np.meshgrid(*self.xc, indexing="ij")

    def aspect_ratio_max(self) -> float:
        mins = [d.min() for d in self.dx]
        maxs = [d.max() for d in self.dx]
        return float(max(maxs) / min(mins))

    def describe(self) -> dict:
        return {
            "type": "structured_cartesian",
            "dimension": self.dim,
            "cells": list(self.n),
            "cell_count": self.ncells,
            "size": self.size,
            "origin": self.origin,
            "grading": self.grading,
            "min_cell_size": [float(d.min()) for d in self.dx],
            "max_cell_size": [float(d.max()) for d in self.dx],
        }
