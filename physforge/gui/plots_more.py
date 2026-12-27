"""Pictures of solids (shape, mesh, stress, vibration), of movements, and of measurements against calculations.
Each function draws into a PlotPanel."""
from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from ..physics.mechanical.structure import AXES, select

FACE = "#cbd5e1"
SPOT = {"supports": "#2563eb", "loads": "#dc2626", "masses": "#a16207", "interfaces": "#7c3aed"}
SPOT_NAME = {"supports": "받침", "loads": "하중", "masses": "붙은 물건", "interfaces": "부착면"}
MANY = 25000            # triangles that are still drawn with their edges


def _scene(panel, title, x):
    panel.fig.clear()
    panel._res_lines = None
    ax = panel.fig.add_subplot(111, projection="3d")
    ax.set_title(title, fontsize=10)
    lo, hi = x.min(0), x.max(0)
    pad = 0.02 * (hi - lo).max()
    for k, a in enumerate("xyz"):
        getattr(ax, f"set_{a}lim")(lo[k] - pad, hi[k] + pad)
        getattr(ax, f"set_{a}label")(f"{a} [m]")
        getattr(ax, f"{a}axis").set_major_locator(panel_locator())
    ax.set_box_aspect(np.maximum(hi - lo, 0.02 * (hi - lo).max()) + 2 * pad)
    return ax


def panel_locator():
    from matplotlib.ticker import MaxNLocator
    return MaxNLocator(4)


def _skin(ax, x, tri, colors, edges=False):
    p = Poly3DCollection(x[tri[:, :3]], facecolors=colors, edgecolors=(0, 0, 0, 0.35) if edges and len(tri) <= MANY else colors,
                         linewidths=0.25 if edges else 0.0, antialiased=edges)
    ax.add_collection3d(p)
    return p


def show_shape(panel, body, title, faces=None, edges=False, places=None):
    """The surface; faces: numbers written on it, places: sections of the case whose surfaces are coloured."""
    ax = _scene(panel, title, body.x)
    colors = np.tile(np.array([*(int(FACE[i: i + 2], 16) / 255 for i in (1, 3, 5)), 1.0]), (len(body.tri), 1))
    shown = []
    for section, items in (places or {}).items():
        for name, s in (items or {}).items():
            on = (s or {}).get("on")
            if on is None:
                continue
            try:
                tris = select(body, on, name)
            except Exception:                                   # the message list says what is wrong
                continue
            c = SPOT[section]
            colors[tris] = [*(int(c[i: i + 2], 16) / 255 for i in (1, 3, 5)), 1.0]
            at, text = body.tri_point[tris].reshape(-1, 3).mean(0), f"{SPOT_NAME[section]} {name}"
            same = next((k for k, x in enumerate(shown) if np.allclose(x[0], at)), None)
            if same is None:
                shown.append((at, text, c))
            else:                                               # two things on one surface: one text under the other
                shown[same] = (at, shown[same][1] + "\n" + text, c)
    light = 0.72 + 0.28 * np.abs(_normals(body.x, body.tri) @ np.array([0.35, -0.5, 0.79]))
    colors[:, :3] *= light[:, None]
    _skin(ax, body.x, body.tri, colors, edges)
    for at, text, c in shown:
        ax.text(*at, text, color=c, fontsize=9, ha="center", zorder=10)
    for f in (faces or [])[:60]:
        ax.text(*f["center"], str(f["face"]), color="#0f766e", fontsize=9, ha="center", zorder=10)
    panel.draw()


def _normals(x, tri):
    a, b, c = (x[tri[:, i]] for i in range(3))
    n = np.cross(b - a, c - a)
    return n / np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]


def solid_views(r) -> dict:
    """What a structure result can show: key -> label."""
    out = {}
    if r.u is not None:
        out.update({"von_mises": "응력 (von Mises)", "size": "변위 크기", **{f"u{a}": f"변위 {a}" for a in AXES}})
    if r.shapes is not None:
        out.update({f"mode{i}": f"흔들리는 모양 {i + 1} ({f:.4g} Hz)" for i, f in enumerate(r.frequencies)})
    if r.response:
        out["response"] = "진동 응답 그래프"
    return out


def show_solid(panel, r, view, times=None):
    """A structure result on the deformed shape."""
    views = solid_views(r)
    if r.body is None or not views:
        panel.message(r.message or "보여 줄 결과가 없습니다")
        return
    view = view if view in views else next(iter(views))
    if view == "response":
        _response(panel, r)
        return
    move, unit = (r.shapes[:, :, int(view[4:])], "") if view.startswith("mode") else (r.u, "m")
    a = r.von_mises / 1e6 if view == "von_mises" else move[:, AXES.index(view[1])] if view in ("ux", "uy", "uz") else np.linalg.norm(move, axis=1)
    if view == "von_mises":
        unit = "MPa"
    elif unit == "m":
        a, unit = a * 1e3, "mm"
    largest = np.linalg.norm(move, axis=1).max()
    scale = times if times is not None else 0.08 * np.ptp(r.body.x, axis=0).max() / largest if largest > 0 else 0.0
    x = r.body.x + scale * move
    ax = _scene(panel, f"{views[view]}   (변형은 {scale:.3g}배로 그림)", x)
    import matplotlib
    norm = matplotlib.colors.Normalize(float(a.min()), float(a.max()) if a.max() > a.min() else float(a.min()) + 1e-12)
    cmap = matplotlib.colormaps["coolwarm" if view in ("ux", "uy", "uz") else "viridis"]
    _skin(ax, x, r.body.tri, cmap(norm(a[r.body.tri].mean(1))))
    bar = panel.fig.colorbar(matplotlib.cm.ScalarMappable(norm, cmap), ax=ax, shrink=0.7, pad=0.1)
    bar.set_label(f"[{unit}]" if unit else "크기는 뜻이 없음 (모양만)")
    panel.draw()


def _response(panel, r):
    panel.fig.clear()
    panel._res_lines = None
    ax = panel.fig.add_subplot(111)
    top = max(np.abs(y).max() for v in r.response["values"].values() for y in v.values())
    for name, v in r.response["values"].items():
        for a, y in v.items():
            if np.abs(y).max() > 1e-3 * top:
                ax.semilogy(r.response["frequency"], np.abs(y), lw=1.4, label=f"{name} {a}")
    ax.set_xlabel("흔드는 빠르기 [Hz]")
    ax.set_ylabel("바닥의 몇 배로 흔들리나" if r.response["type"] == "base" else "흔들리는 폭 [m]")
    ax.set_title("진동 응답", fontsize=10)
    ax.grid(alpha=0.3, which="both")
    ax.legend(fontsize=8)
    panel.fig.tight_layout()
    panel.draw()


def motion_views(columns) -> dict:
    out = {}
    for key, label in (("q.", "관절 각도 · 자리"), ("dq.", "관절 속도"), ("force.", "모터 힘"), ("energy.", "에너지")):
        if any(k.startswith(key) for k in columns):
            out[key] = label
    if "x" in columns:
        out = {"path": "바닥 위 경로", "pose": "차의 자리와 방향", **out}
    return out


def show_motion(panel, columns, view, title=""):
    """Histories of a motion result: columns = name -> (values, unit)."""
    views = motion_views(columns)
    view = view if view in views else next(iter(views))
    panel.fig.clear()
    panel._res_lines = None
    if view == "path":
        ax = panel.fig.add_subplot(111)
        x, y = columns["x"][0], columns["y"][0]
        ax.plot(x, y, color="#0f766e", lw=1.6)
        ax.plot(x[:1], y[:1], "o", color="#2563eb", label="출발")
        ax.plot(x[-1:], y[-1:], "s", color="#dc2626", label="끝")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.legend(fontsize=8)
    else:
        names = ["x", "y", "yaw"] if view == "pose" else [k for k in columns if k.startswith(view)]
        units = list(dict.fromkeys(columns[k][1] for k in names))
        for i, unit in enumerate(units):
            ax = panel.fig.add_subplot(len(units), 1, i + 1)
            for k in names:
                if columns[k][1] == unit:
                    ax.plot(columns["t"][0], columns[k][0], lw=1.3, label=k.removeprefix(view))
            ax.set_ylabel(f"[{unit}]")
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, ncols=2)
        ax.set_xlabel("시간 [s]")
    panel.fig.suptitle(f"{views[view]}  {title}", fontsize=10)
    panel.fig.tight_layout()
    panel.draw()


def read_comparison(path) -> dict:
    """comparison.csv of an identification: (segment, column) -> array (n, 4) of t, measured, before, after.
    With stages, the segment is called "stage · segment"."""
    out: dict = {}
    if Path(path).is_file():
        with Path(path).open(encoding="utf-8", newline="") as fh:
            for row in csv.DictReader(fh):
                segment = f"{row['stage']} · {row['segment']}" if row.get("stage") else row["segment"]
                out.setdefault((segment, row["column"]), []).append([float(row[k]) if row[k] else np.nan for k in ("t", "measured", "before", "after")])
    return {k: np.array(v) for k, v in out.items()}


def show_comparison(panel, data, segment):
    """Measured and calculated values of one segment, or of all measurements without a time."""
    panel.fig.clear()
    panel._res_lines = None
    mine = {c: a for (s, c), a in data.items() if s == segment}
    curves = {c: a for c, a in mine.items() if np.isfinite(a[:, 0]).all()}
    if curves:
        n = len(curves)
        for i, (c, a) in enumerate(curves.items()):
            ax = panel.fig.add_subplot(n, 1, i + 1)
            ax.plot(a[:, 0], a[:, 1], ".", ms=3, color="#9ca3af", label="잰 값")
            ax.plot(a[:, 0], a[:, 2], "--", lw=1.1, color="#dc2626", label="처음 모형")
            ax.plot(a[:, 0], a[:, 3], lw=1.4, color="#0f766e", label="찾은 값으로")
            ax.set_ylabel(c, fontsize=8)
            ax.grid(alpha=0.3)
            if i == 0:
                ax.legend(fontsize=8, ncols=3)
        ax.set_xlabel("시간 [s]")
    elif mine:
        ax = panel.fig.add_subplot(111)
        a = np.array([v[0] for v in mine.values()])
        near = np.maximum(np.abs(a[:, 1]), 1e-300)
        at = np.arange(len(a))
        ax.bar(at - 0.2, 100 * (a[:, 2] - a[:, 1]) / near, 0.4, color="#fca5a5", label="처음 모형")
        ax.bar(at + 0.2, 100 * (a[:, 3] - a[:, 1]) / near, 0.4, color="#0f766e", label="찾은 값으로")
        ax.set_xticks(at, list(mine), fontsize=8, rotation=20)
        ax.set_ylabel("잰 값과의 차이 [%]")
        ax.axhline(0, color="#374151", lw=0.8)
        ax.legend(fontsize=8)
    panel.fig.suptitle(segment, fontsize=10)
    panel.draw()
