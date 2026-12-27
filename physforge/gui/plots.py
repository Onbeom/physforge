"""Matplotlib drawing area: geometry, mesh, boundary conditions, residuals, results."""
from __future__ import annotations

import tkinter as tk
from tkinter import ttk

import matplotlib

matplotlib.use("TkAgg")
import numpy as np  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from ..physics.cfd import post, reference  # noqa: E402
from ..physics.cfd.grid import AXES  # noqa: E402
from .theme import COL  # noqa: E402

BC_COLORS = {
    "velocity_inlet": "#2563eb",
    "pressure_outlet": "#dc2626",
    "wall": "#374151",
    "moving_wall": "#d97706",
    "symmetry": "#16a34a",
}
BC_NAMES = {
    "velocity_inlet": "속도 입구",
    "pressure_outlet": "압력 출구",
    "wall": "벽",
    "moving_wall": "움직이는 벽",
    "symmetry": "대칭면",
}
FIELD_LABELS = {
    "speed": ("속도 크기", "m/s"),
    "u": ("x 방향 속도 u", "m/s"),
    "v": ("y 방향 속도 v", "m/s"),
    "w": ("z 방향 속도 w", "m/s"),
    "p": ("압력 (게이지)", "Pa"),
    "vorticity": ("와도", "1/s"),
    "k": ("난류 운동에너지 k", "m²/s²"),
    "omega": ("비소산율 ω", "1/s"),
    "nu_t": ("난류 점성 ν_t", "m²/s"),
    "T": ("온도", "K"),
}
SIGNED = {"u", "v", "w", "p", "vorticity"}


def configure_fonts(_tk_family: str = ""):
    """Pick a Korean-capable font that matplotlib knows (Tk may report a localised family name)."""
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    fam = next((f for f in ("Malgun Gothic", "NanumGothic", "Noto Sans KR", "Noto Sans CJK KR", "Noto Sans CJK JP",
                            "Gulim", "AppleGothic") if f in names), "DejaVu Sans")
    matplotlib.rcParams["font.family"] = ["DejaVu Sans", fam]
    matplotlib.rcParams["axes.unicode_minus"] = False


class PlotPanel(ttk.Frame):
    def __init__(self, master, fonts):
        super().__init__(master, style="Panel.TFrame")
        self.fonts = fonts
        self.fig = Figure(figsize=(6.4, 4.2), dpi=100, facecolor="white")
        self.canvas = FigureCanvasTkAgg(self.fig, master=self)
        bar = ttk.Frame(self, style="Panel.TFrame")
        bar.pack(side="bottom", fill="x")
        self.toolbar = NavigationToolbar2Tk(self.canvas, bar, pack_toolbar=False)
        self.toolbar.update()
        self.toolbar.pack(side="left")
        self.canvas.get_tk_widget().pack(side="top", fill="both", expand=True)
        self._res_lines = None
        self.canvas.get_tk_widget().bind("<Map>", self._fit, add="+")

    def _fit(self, _event):
        """matplotlib learns the resolution of the screen when the picture is first shown, after it was sized."""
        w, dpi = self.canvas.get_tk_widget(), self.fig.dpi
        if w.winfo_width() > 1 and w.winfo_height() > 1:
            self.fig.set_size_inches(w.winfo_width() / dpi, w.winfo_height() / dpi, forward=False)
            self.canvas.draw_idle()

    def draw(self):
        self.canvas.draw_idle()

    def message(self, text):
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        ax.axis("off")
        ax.text(0.5, 0.5, text, ha="center", va="center", fontsize=11, color=COL["sub"], wrap=True)
        self._res_lines = None
        self.draw()

    # ------------------------------------------------------------------
    def _ax2d(self, case, title):
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        size = case["geometry"]["size"]
        org = case["geometry"].get("origin", [0.0, 0.0])
        mx, my = 0.06 * size[0], 0.12 * size[1]
        ax.set_xlim(org[0] - mx, org[0] + size[0] + mx)
        ax.set_ylim(org[1] - my, org[1] + size[1] + my)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        return ax, size, org

    def _obstacles2d(self, ax, case, alpha=1.0, label=True):
        """Draw every shape outline (solid grey, holes dashed white)."""
        from matplotlib.patches import Polygon
        from ..geometry.shapes import outline_2d
        for i, ob in enumerate(case["geometry"].get("obstacles", []) or []):
            try:
                loops = outline_2d(ob)
            except Exception:
                loops = None
            if not loops:
                continue
            hole = ob.get("mode", "solid") == "hole"
            for lp in loops:
                ax.add_patch(Polygon(lp, closed=True, facecolor="white" if hole else "#9ca3af",
                                     edgecolor="#374151", alpha=alpha, zorder=5, ls="--" if hole else "-"))
            if label:
                c = np.concatenate(loops).mean(axis=0)
                ax.text(c[0], c[1], ob.get("name", f"형상 {i + 1}"), ha="center", va="center", fontsize=8, zorder=6)

    def _solid_cells2d(self, ax, grid, solid, alpha=0.85):
        if solid is None or not solid.any():
            return
        X, Y = np.meshgrid(grid.xf[0], grid.xf[1], indexing="ij")
        ax.pcolormesh(X, Y, np.ma.masked_where(~solid, np.ones(solid.shape)), cmap="Greys", vmin=0, vmax=1.6,
                      alpha=alpha, zorder=4, shading="flat")

    def _shapes3d(self, ax, case):
        """3D shapes: triangles for CAD files, outline boxes for the others."""
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        from ..geometry.shapes import UNITS, Transform, bounds
        for ob in case["geometry"].get("obstacles", []) or []:
            col = "white" if ob.get("mode", "solid") == "hole" else "#9ca3af"
            try:
                if ob.get("type") == "file":
                    from ..geometry.cadio import load_geometry
                    geo = load_geometry(ob["path"])
                    if geo["kind"] == "mesh":
                        tris = geo["triangles"]
                        if len(tris) > 6000:
                            tris = tris[:: int(np.ceil(len(tris) / 6000))]
                        t = Transform(ob.get("transform"), 3).forward(
                            tris.reshape(-1, 3) * UNITS.get(ob.get("unit", "mm"), 1.0)).reshape(-1, 3, 3)
                        ax.add_collection3d(Poly3DCollection(t[:, :, [0, 2, 1]], facecolor=col, edgecolor="none",
                                                             alpha=0.8))
                        continue
                if ob.get("type", "box") == "box" and not ob.get("transform"):
                    faces = list(self._box_faces(ob["min"], ob["max"]).values())
                else:
                    lo, hi = bounds(ob, 3)
                    faces = list(self._box_faces(lo, hi).values())
                ax.add_collection3d(Poly3DCollection(faces, facecolor=col, edgecolor="#374151",
                                                     alpha=0.9 if ob.get("type", "box") == "box" else 0.35))
            except Exception:
                continue

    def _box3d(self, case, title):
        self.fig.clear()
        ax = self.fig.add_subplot(111, projection="3d")
        size = case["geometry"]["size"]
        org = case["geometry"].get("origin", [0.0, 0.0, 0.0])
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("z [m]")
        ax.set_zlabel("y [m]")
        try:
            ax.set_box_aspect((size[0], size[2], size[1]))
        except Exception:
            pass
        return ax, size, org

    @staticmethod
    def _box_faces(lo, hi):
        x0, y0, z0 = lo
        x1, y1, z1 = hi
        # plotted as (x, z, y) so y points up on screen
        P = lambda x, y, z: (x, z, y)  # noqa: E731
        return {
            "xmin": [P(x0, y0, z0), P(x0, y1, z0), P(x0, y1, z1), P(x0, y0, z1)],
            "xmax": [P(x1, y0, z0), P(x1, y1, z0), P(x1, y1, z1), P(x1, y0, z1)],
            "ymin": [P(x0, y0, z0), P(x1, y0, z0), P(x1, y0, z1), P(x0, y0, z1)],
            "ymax": [P(x0, y1, z0), P(x1, y1, z0), P(x1, y1, z1), P(x0, y1, z1)],
            "zmin": [P(x0, y0, z0), P(x1, y0, z0), P(x1, y1, z0), P(x0, y1, z0)],
            "zmax": [P(x0, y0, z1), P(x1, y0, z1), P(x1, y1, z1), P(x0, y1, z1)],
        }

    # ------------------------------------------------------------------
    def show_geometry(self, case, grid=None, solid=None):
        dim = len(case["geometry"]["size"])
        if dim == 2:
            ax, size, org = self._ax2d(case, "형상: 계산 영역 (회색 = 고체 셀)")
            ax.add_patch(Rectangle((org[0], org[1]), size[0], size[1], facecolor=COL["accent_light"],
                                   edgecolor=COL["accent"], lw=2))
            if grid is not None:
                self._solid_cells2d(ax, grid, solid, alpha=0.45)
            self._obstacles2d(ax, case, alpha=0.6)
            ax.annotate("", xy=(org[0] + size[0], org[1] - 0.06 * size[1]), xytext=(org[0], org[1] - 0.06 * size[1]),
                        arrowprops=dict(arrowstyle="<->", color=COL["sub"]))
            box = dict(fc="white", ec="none", pad=1)
            ax.text(org[0] + size[0] / 2, org[1] - 0.06 * size[1], f"{size[0]:g} m", ha="center", va="center",
                    fontsize=9, bbox=box)
            ax.text(org[0] + size[0] * 0.5, org[1] + size[1] * 0.5, f"{size[0]:g} m × {size[1]:g} m",
                    ha="center", va="center", fontsize=10, color=COL["accent"], bbox=box)
        else:
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            ax, size, org = self._box3d(case, "형상: 계산 영역 (3D)")
            lo = org
            hi = [o + s for o, s in zip(org, size)]
            faces = list(self._box_faces(lo, hi).values())
            ax.add_collection3d(Poly3DCollection(faces, facecolor=COL["accent_light"], edgecolor=COL["accent"],
                                                 alpha=0.25))
            self._shapes3d(ax, case)
            ax.set_xlim(lo[0], hi[0])
            ax.set_ylim(lo[2], hi[2])
            ax.set_zlim(lo[1], hi[1])
        self._res_lines = None
        self.draw()

    def show_mesh(self, case, grid, solid=None):
        dim = grid.dim
        if dim == 2:
            ax, size, org = self._ax2d(case, f"격자: {grid.n[0]} × {grid.n[1]} = {grid.ncells:,} 셀")
            step = [max(1, (len(f) - 1) // 160) for f in grid.xf]
            for x in grid.xf[0][::step[0]]:
                ax.plot([x, x], [grid.xf[1][0], grid.xf[1][-1]], color="#64748b", lw=0.4)
            for y in grid.xf[1][::step[1]]:
                ax.plot([grid.xf[0][0], grid.xf[0][-1]], [y, y], color="#64748b", lw=0.4)
            if solid is not None and solid.any():
                X, Y = np.meshgrid(grid.xf[0], grid.xf[1], indexing="ij")
                ax.pcolormesh(X, Y, np.ma.masked_where(~solid, np.ones(solid.shape)), cmap="Greys", vmin=0, vmax=2,
                              alpha=0.8)
            if max(step) > 1:
                ax.text(0.01, 0.99, f"(선 {max(step)}개 중 1개만 표시)", transform=ax.transAxes, va="top", fontsize=8,
                        color=COL["sub"])
        else:
            ax, size, org = self._box3d(case, f"격자: {grid.n[0]}×{grid.n[1]}×{grid.n[2]} = {grid.ncells:,} 셀")
            x0, x1 = grid.xf[0][0], grid.xf[0][-1]
            y0, y1 = grid.xf[1][0], grid.xf[1][-1]
            z0, z1 = grid.xf[2][0], grid.xf[2][-1]
            st = [max(1, (len(f) - 1) // 40) for f in grid.xf]
            kw = dict(color="#64748b", lw=0.4)
            for x in grid.xf[0][::st[0]]:
                ax.plot([x, x], [z0, z0], [y0, y1], **kw)   # back face (z min)
                ax.plot([x, x], [z0, z1], [y0, y0], **kw)   # bottom face
            for y in grid.xf[1][::st[1]]:
                ax.plot([x0, x1], [z0, z0], [y, y], **kw)
                ax.plot([x0, x0], [z0, z1], [y, y], **kw)
            for z in grid.xf[2][::st[2]]:
                ax.plot([x0, x1], [z, z], [y0, y0], **kw)
                ax.plot([x0, x0], [z, z], [y0, y1], **kw)
            ax.set_xlim(x0, x1)
            ax.set_ylim(z0, z1)
            ax.set_zlim(y0, y1)
        self._res_lines = None
        self.draw()

    def show_setup(self, case):
        dim = len(case["geometry"]["size"])
        b = case.get("boundaries", {})
        if dim == 2:
            ax, size, org = self._ax2d(case, "조건 설정: 경계조건")
            x0, y0 = org
            x1, y1 = x0 + size[0], y0 + size[1]
            sides = {"xmin": ([x0, x0], [y0, y1]), "xmax": ([x1, x1], [y0, y1]),
                     "ymin": ([x0, x1], [y0, y0]), "ymax": ([x0, x1], [y1, y1])}
            ax.add_patch(Rectangle((x0, y0), size[0], size[1], facecolor="#f8fafc", edgecolor="none"))
            used = set()
            for s, (xs, ys) in sides.items():
                t = b.get(s, {}).get("type", "wall")
                ax.plot(xs, ys, color=BC_COLORS.get(t, "k"), lw=5, solid_capstyle="butt",
                        label=BC_NAMES.get(t, t) if t not in used else None)
                used.add(t)
                bc = b.get(s, {})
                mx, my = np.mean(xs), np.mean(ys)
                txt = BC_NAMES.get(t, t)
                if t == "velocity_inlet":
                    txt += f"\n{bc.get('speed', 0):g} m/s"
                    n = 7
                    if s.startswith("x"):
                        yy = np.linspace(y0, y1, n + 2)[1:-1]
                        d = 1 if s == "xmin" else -1
                        ax.quiver(np.full(n, xs[0]), yy, np.full(n, d), np.zeros(n), color=BC_COLORS[t],
                                  scale=25, width=0.004)
                    else:
                        xx = np.linspace(x0, x1, n + 2)[1:-1]
                        d = 1 if s == "ymin" else -1
                        ax.quiver(xx, np.full(n, ys[0]), np.zeros(n), np.full(n, d), color=BC_COLORS[t],
                                  scale=25, width=0.004)
                elif t == "pressure_outlet":
                    txt += f"\n{bc.get('pressure', 0):g} Pa"
                elif t == "moving_wall":
                    v = bc.get("velocity", [0, 0])
                    txt += f"\n({v[0]:g}, {v[1]:g}) m/s"
                    ax.annotate("", xy=(mx + 0.15 * size[0] * np.sign(v[0] or 1), my),
                                xytext=(mx - 0.15 * size[0] * np.sign(v[0] or 1), my),
                                arrowprops=dict(arrowstyle="->", color=BC_COLORS[t], lw=2))
                off = {"xmin": (-0.02 * size[0], 0, "right", "center"), "xmax": (0.02 * size[0], 0, "left", "center"),
                       "ymin": (0, -0.03 * size[1], "center", "top"), "ymax": (0, 0.03 * size[1], "center", "bottom")}[s]
                ax.text(mx + off[0], my + off[1], txt, ha=off[2], va=off[3], fontsize=8,
                        color=BC_COLORS.get(t, "k"), clip_on=False)
            self._obstacles2d(ax, case)
            ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=5, fontsize=8, frameon=False)
            ax.set_xlim(x0 - 0.18 * size[0], x1 + 0.18 * size[0])
            ax.set_ylim(y0 - 0.2 * size[1], y1 + 0.2 * size[1])
        else:
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            ax, size, org = self._box3d(case, "조건 설정: 경계조건 (3D)")
            lo = org
            hi = [o + s for o, s in zip(org, size)]
            faces = self._box_faces(lo, hi)
            used = set()
            for s, pts in faces.items():
                t = b.get(s, {}).get("type", "wall")
                pc = Poly3DCollection([pts], facecolor=BC_COLORS.get(t, "k"), edgecolor="k", alpha=0.35)
                ax.add_collection3d(pc)
                if t not in used:
                    ax.plot([], [], [], color=BC_COLORS.get(t, "k"), lw=6, label=BC_NAMES.get(t, t))
                    used.add(t)
            self._shapes3d(ax, case)
            ax.set_xlim(lo[0], hi[0])
            ax.set_ylim(lo[2], hi[2])
            ax.set_zlim(lo[1], hi[1])
            ax.legend(loc="upper left", fontsize=8)
        self._res_lines = None
        self.draw()

    # ------------------------------------------------------------------
    def show_residuals(self, history, names, tol, title="잔차 그래프"):
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("반복 횟수")
        ax.set_ylabel("정규화 잔차")
        ax.set_yscale("log")
        ax.grid(True, which="both", color=COL["grid"], lw=0.6)
        colors = ["#111827", "#2563eb", "#dc2626", "#16a34a", "#9333ea", "#ea580c"]
        self._res_lines = {}
        its = [h["iteration"] for h in history]
        for i, n in enumerate(names):
            vals = [max(h.get(n, np.nan), 1e-16) for h in history]
            (ln,) = ax.plot(its, vals, lw=1.4, color=colors[i % len(colors)], label=n)
            self._res_lines[n] = ln
        if tol:
            ax.axhline(tol, color="#6b7280", ls="--", lw=1)
            ax.text(0.99, tol, f" 수렴 기준 {tol:g}", transform=ax.get_yaxis_transform(), ha="right", va="bottom",
                    fontsize=8, color="#6b7280")
        if names:
            ax.legend(fontsize=8, loc="upper right")
        if not history:
            ax.text(0.5, 0.5, "계산을 시작하면 잔차가 여기에 그려집니다", transform=ax.transAxes, ha="center",
                    color=COL["sub"])
            ax.set_ylim(1e-6, 10)
            ax.set_xlim(0, 100)
        self._res_ax = ax
        self.draw()

    def update_residuals(self, history, names):
        if not self._res_lines:
            return False
        its = [h["iteration"] for h in history]
        for n in names:
            ln = self._res_lines.get(n)
            if ln is not None:
                ln.set_data(its, [max(h.get(n, np.nan), 1e-16) for h in history])
        ax = self._res_ax
        ax.relim()
        ax.autoscale_view()
        self.draw()
        return True

    # ------------------------------------------------------------------
    def show_results(self, res, case, opts):
        mode = opts.get("mode", "contour")
        if mode == "lines" and res.grid.dim == 2:
            return self._centerlines(res, case)
        field = opts.get("field", "speed")
        fields = self.field_arrays(res)
        if field not in fields:
            field = "speed"
        grid = res.grid
        vals = fields[field]
        uc = post.cell_velocity(res)
        if grid.dim == 3:
            axis = opts.get("slice_axis", 2)
            frac = float(opts.get("slice_pos", 0.5))
            k = min(grid.n[axis] - 1, max(0, int(round(frac * (grid.n[axis] - 1)))))
            sl = [slice(None)] * 3
            sl[axis] = k
            sl = tuple(sl)
            plane = [a for a in range(3) if a != axis]
            vals2 = vals[sl]
            vel = (uc[plane[0]][sl], uc[plane[1]][sl])
            solid = res.solid[sl]
            xc = (grid.xc[plane[0]], grid.xc[plane[1]])
            xf = (grid.xf[plane[0]], grid.xf[plane[1]])
            labels = (AXES[plane[0]], AXES[plane[1]])
            title_extra = f" — 단면 {AXES[axis]} = {grid.xc[axis][k]:.4g} m"
        else:
            vals2 = vals
            vel = (uc[0], uc[1])
            solid = res.solid
            xc = (grid.xc[0], grid.xc[1])
            xf = (grid.xf[0], grid.xf[1])
            labels = ("x", "y")
            title_extra = ""
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        name, unit = FIELD_LABELS.get(field, (field, ""))
        ax.set_title(f"{name} [{unit}]{title_extra}", fontsize=10)
        ax.set_xlabel(f"{labels[0]} [m]")
        ax.set_ylabel(f"{labels[1]} [m]")
        data = np.ma.masked_where(solid, vals2) if field != "T" else np.ma.masked_invalid(vals2)  # solids have T
        if field in SIGNED:
            lim = float(np.nanmax(np.abs(data))) if data.count() else 1.0
            lim = lim or 1.0
            cmap, vmin, vmax = "RdBu_r", -lim, lim
            if field == "p":
                vmin, vmax = float(data.min()), float(data.max())
                if vmin == vmax:
                    vmax = vmin + 1e-12
                cmap = "coolwarm"
        else:
            cmap, vmin, vmax = "viridis", float(data.min()) if data.count() else 0.0, \
                float(data.max()) if data.count() else 1.0
            if vmin == vmax:
                vmax = vmin + 1e-12
        X, Y = np.meshgrid(xf[0], xf[1], indexing="ij")
        pm = ax.pcolormesh(X, Y, data, cmap=cmap, vmin=vmin, vmax=vmax, shading="flat")
        if opts.get("smooth", True) and min(vals2.shape) > 3:
            Xc, Yc = np.meshgrid(xc[0], xc[1], indexing="ij")
            levels = np.linspace(vmin, vmax, 31)
            ax.contourf(Xc, Yc, data, levels=levels, cmap=cmap, vmin=vmin, vmax=vmax, extend="both")
        cb = self.fig.colorbar(pm, ax=ax, fraction=0.046, pad=0.03)
        cb.set_label(unit)
        if opts.get("streamlines", True):
            self._streamlines(ax, xc, vel, solid)
        if opts.get("vectors", False):
            sx = max(1, len(xc[0]) // 28)
            sy = max(1, len(xc[1]) // 20)
            Xc, Yc = np.meshgrid(xc[0][::sx], xc[1][::sy], indexing="ij")
            ax.quiver(Xc, Yc, vel[0][::sx, ::sy], vel[1][::sx, ::sy], color="k", alpha=0.7, width=0.0025)
        if opts.get("show_mesh", False):
            for x in xf[0][:: max(1, len(xf[0]) // 120)]:
                ax.axvline(x, color="w", lw=0.3, alpha=0.6)
            for y in xf[1][:: max(1, len(xf[1]) // 120)]:
                ax.axhline(y, color="w", lw=0.3, alpha=0.6)
        if grid.dim == 2:
            self._obstacles2d(ax, case, label=False)
        ax.set_xlim(xf[0][0], xf[0][-1])
        ax.set_ylim(xf[1][0], xf[1][-1])
        ax.set_aspect("equal", adjustable="box")
        self._res_lines = None
        self.draw()

    @staticmethod
    def field_arrays(res) -> dict:
        uc = post.cell_velocity(res)
        f = {"speed": post.speed(res), "u": uc[0], "v": uc[1]}
        if res.grid.dim == 3:
            f["w"] = uc[2]
        f["p"] = res.p
        f["vorticity"] = post.vorticity(res)
        if res.k is not None:
            f["k"] = res.k
            f["omega"] = res.omega
            f["nu_t"] = res.mu_t / res.rho
        if getattr(res, "temperature", None) is not None:
            f["T"] = res.temperature
        return f

    def _streamlines(self, ax, xc, vel, solid):
        from scipy.interpolate import RegularGridInterpolator
        x, y = xc
        if len(x) < 2 or len(y) < 2:
            return
        nx = min(160, max(40, len(x)))
        ny = min(160, max(40, len(y)))
        xu = np.linspace(x[0], x[-1], nx)
        yu = np.linspace(y[0], y[-1], ny)
        XU, YU = np.meshgrid(xu, yu, indexing="xy")
        pts = np.stack([XU.ravel(), YU.ravel()], axis=1)
        u = RegularGridInterpolator((x, y), vel[0], bounds_error=False, fill_value=None)(pts).reshape(XU.shape)
        v = RegularGridInterpolator((x, y), vel[1], bounds_error=False, fill_value=None)(pts).reshape(XU.shape)
        if solid.any():
            s = RegularGridInterpolator((x, y), solid.astype(float), method="nearest", bounds_error=False,
                                        fill_value=0.0)(pts).reshape(XU.shape) > 0.5
            u = np.where(s, np.nan, u)
            v = np.where(s, np.nan, v)
        spd = np.sqrt(np.nan_to_num(u) ** 2 + np.nan_to_num(v) ** 2)
        if not np.isfinite(spd).any() or spd.max() <= 0:
            return
        aspect = (x[-1] - x[0]) / max(y[-1] - y[0], 1e-30)
        density = (1.4 * min(2.5, max(1.0, aspect ** 0.5)), 1.4)
        try:
            ax.streamplot(xu, yu, u, v, color="white", linewidth=0.7, density=density, arrowsize=0.7,
                          broken_streamlines=True)
        except Exception:
            pass

    def _centerlines(self, res, case):
        grid = res.grid
        self.fig.clear()
        uc = post.cell_velocity(res)
        ax1 = self.fig.add_subplot(121)
        ax2 = self.fig.add_subplot(122)
        xm = grid.origin[0] + grid.size[0] / 2
        ym = grid.origin[1] + grid.size[1] / 2
        _, u_line = post.sample_line(res, uc[0], (xm, grid.xc[1][0]), (xm, grid.xc[1][-1]), 101)
        _, v_line = post.sample_line(res, uc[1], (grid.xc[0][0], ym), (grid.xc[0][-1], ym), 101)
        ys = np.linspace(grid.xc[1][0], grid.xc[1][-1], 101)
        xs = np.linspace(grid.xc[0][0], grid.xc[0][-1], 101)
        ax1.plot(u_line, ys, color="#2563eb", lw=1.8, label="PhysForge")
        ax1.set_xlabel("u [m/s]")
        ax1.set_ylabel("y [m]")
        ax1.set_title(f"세로 중심선 x={xm:.3g} m의 u", fontsize=10)
        ax2.plot(xs, v_line, color="#dc2626", lw=1.8, label="PhysForge")
        ax2.set_xlabel("x [m]")
        ax2.set_ylabel("v [m/s]")
        ax2.set_title(f"가로 중심선 y={ym:.3g} m의 v", fontsize=10)
        re = reference.cavity_reynolds(case)
        if re:
            L = grid.size[0]
            U = float(case["boundaries"]["ymax"]["velocity"][0])
            ax1.plot(np.array(reference.GHIA_U[re]) * U, np.array(reference.GHIA_Y) * L + grid.origin[1], "ko",
                     ms=4, mfc="none", label=f"Ghia (1982) Re={re}")
            ax2.plot(np.array(reference.GHIA_X) * L + grid.origin[0], np.array(reference.GHIA_V[re]) * U, "ko",
                     ms=4, mfc="none", label=f"Ghia (1982) Re={re}")
        plates = reference.plates_case(case)
        if plates:
            H, Um = plates
            xo = grid.xc[0][-1]
            _, u_out = post.sample_line(res, uc[0], (xo, grid.xc[1][0]), (xo, grid.xc[1][-1]), 101)
            ax1.plot(u_out, ys, color="#16a34a", lw=1.4, label=f"출구 x={xo:.3g} m")
            yy = np.linspace(0, H, 101)
            ax1.plot(reference.poiseuille_profile(yy, H, Um), yy + grid.origin[1], "k--", lw=1.2,
                     label="이론해 (평행평판)")
        for ax in (ax1, ax2):
            ax.grid(True, color=COL["grid"])
            ax.legend(fontsize=8)
        self.fig.tight_layout()
        self._res_lines = None
        self.draw()


class Tooltip:
    def __init__(self, widget, text):
        self.widget, self.text, self.tip = widget, text, None
        widget.bind("<Enter>", self.show, add="+")
        widget.bind("<Leave>", self.hide, add="+")

    def show(self, _e=None):
        if self.tip or not self.text:
            return
        x = self.widget.winfo_rootx() + 16
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        tk.Label(self.tip, text=self.text, justify="left", background="#fffbe6", relief="solid", borderwidth=1,
                 wraplength=320, padx=6, pady=4).pack()

    def hide(self, _e=None):
        if self.tip:
            self.tip.destroy()
            self.tip = None
