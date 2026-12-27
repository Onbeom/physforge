"""Project canvas: each analysis system is a lane of stage blocks joined by arrows.

Click a block to open it. Drag a block onto another system's lane to share that
stage (and the stages before it) with that system.
"""
from __future__ import annotations

import tkinter as tk

from ..core import workflow as wf
from ..core.registry import STAGE_KEYS, get_module
from .theme import COL, STAGE_GLYPH, STATUS_COL, STATUS_GLYPH

BW, BH = 138, 50          # block size
GAP = 30                  # arrow gap between blocks
LEFT = 18
TOP = 12
HEAD = 22
LANE_H = HEAD + BH + 24


def _round_rect(cv, x0, y0, x1, y1, r=10, **kw):
    pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1, x1 - r, y1,
           x0 + r, y1, x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
    return cv.create_polygon(pts, smooth=True, **kw)


class ProjectCanvas(tk.Canvas):
    def __init__(self, master, app, fonts, **kw):
        super().__init__(master, bg=COL["canvas"], highlightthickness=0, **kw)
        self.app = app
        self.fonts = fonts
        self.selected = None   # (sid, stage)
        self._drag = None
        self._rubber = None
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._motion)
        self.bind("<ButtonRelease-1>", self._release)
        self.bind("<Button-3>", self._context)
        self.bind("<Configure>", lambda e: self.redraw())
        self.bind("<MouseWheel>", lambda e: self.yview_scroll(int(-e.delta / 120), "units"))

    # ------------------------------------------------------------------
    def block_xy(self, lane: int, j: int):
        x0 = LEFT + j * (BW + GAP)
        y0 = TOP + lane * LANE_H + HEAD
        return x0, y0, x0 + BW, y0 + BH

    def redraw(self):
        self.delete("all")
        proj = self.app.project
        f = self.fonts
        if not proj.systems:
            self.create_text(30, 40, anchor="w", fill=COL["sub"], font=f["title"],
                             text="왼쪽 '도구 상자'에서 해석을 더블클릭하거나 이곳으로 끌어다 놓으세요.")
            self.configure(scrollregion=(0, 0, 600, 120))
            return
        lanes = {s.id: i for i, s in enumerate(proj.systems)}
        for i, s in enumerate(proj.systems):
            self._draw_lane(i, s)
        # links: one elbow connector per target system in the right-hand gutter
        lane_r = LEFT + 5 * (BW + GAP) - GAP + 8
        k = 0
        for s in proj.systems:
            if not s.links:
                continue
            last = max(s.links, key=lambda st: STAGE_KEYS.index(st))
            src = s.links[last]
            if src not in lanes:
                continue
            gx = lane_r + 18 + 16 * k
            k += 1
            ys = TOP + lanes[src] * LANE_H + HEAD + BH / 2
            yt = TOP + lanes[s.id] * LANE_H + HEAD + BH / 2
            self.create_line(lane_r, ys, gx, ys, gx, yt, lane_r, yt, width=2, fill=COL["accent_mid"],
                             dash=(6, 3), arrow="last", arrowshape=(10, 12, 4))
            self.create_oval(lane_r - 4, ys - 4, lane_r + 4, ys + 4, fill=COL["accent_mid"], outline="")
            names = "·".join(wf.stage_label(s.physics, st) for st in STAGE_KEYS if st in s.links)
            self.create_text(gx + 6, (ys + yt) / 2, anchor="w", fill=COL["accent"], font=f["small"],
                             text=f"{src}→{s.id}\n{names}\n공유")
        w = lane_r + 18 + 16 * max(k, 1) + 90
        h = TOP + len(proj.systems) * LANE_H + 10
        self.configure(scrollregion=(0, 0, w, h))

    def _draw_lane(self, i, s):
        f = self.fonts
        proj = self.app.project
        try:
            st = proj.statuses(s)
        except Exception:  # invalid case content: show everything as needing input
            st = {k: wf.NEEDS_INPUT for k in STAGE_KEYS}
        ytop = TOP + i * LANE_H
        mod = get_module(s.physics)
        dim = f" · {len(proj.effective_case(s).get('geometry', {}).get('size', [0, 0]))}D" if s.physics == "cfd" else ""
        lane_w = LEFT + 5 * (BW + GAP) - GAP
        self.create_rectangle(LEFT - 8, ytop - 4, lane_w + 8, ytop + HEAD + BH + 8, fill=COL["panel"],
                              outline=COL["line"], tags=("lane", f"lane:{s.id}"))
        self.create_rectangle(LEFT - 8, ytop - 4, LEFT + 22, ytop + HEAD - 4, fill=COL["header"], outline="",
                              tags=("lane", f"lane:{s.id}"))
        self.create_text(LEFT + 7, ytop + HEAD / 2 - 4, text=s.id, fill=COL["header_ink"], font=f["bold"],
                         tags=("lane", f"lane:{s.id}"))
        self.create_text(LEFT + 30, ytop + HEAD / 2 - 4, anchor="w", font=f["bold"], fill=COL["ink"],
                         text=f"{s.title}", tags=("lane", f"lane:{s.id}"))
        self.create_text(lane_w - 26, ytop + HEAD / 2 - 4, anchor="e", font=f["small"], fill=COL["sub"],
                         text=mod.title + dim, tags=("lane", f"lane:{s.id}"))
        self.create_text(lane_w, ytop + HEAD / 2 - 4, anchor="e", font=f["title"], fill=COL["sub"],
                         text="⋯", tags=("menu", f"menu:{s.id}"))
        for j, stage in enumerate(STAGE_KEYS):
            x0, y0, x1, y1 = self.block_xy(i, j)
            sel = self.selected == (s.id, stage)
            linked = stage in s.links
            status = st.get(stage, wf.NEEDS_INPUT)
            tag = f"b:{s.id}:{stage}"
            fill = COL["linked"] if linked else "white"
            _round_rect(self, x0, y0, x1, y1, r=10, fill=fill,
                        outline=COL["sel"] if sel else COL["line"], width=3 if sel else 1,
                        tags=("block", tag))
            # status stripe on the left edge
            self.create_rectangle(x0 + 1, y0 + 8, x0 + 5, y1 - 8, fill=STATUS_COL[status], outline="",
                                  tags=("block", tag))
            self.create_text(x0 + 22, (y0 + y1) / 2 - 1, text=STAGE_GLYPH[stage], font=f["glyph"],
                             fill=COL["accent"], tags=("block", tag))
            self.create_text(x0 + 40, y0 + 15, anchor="w", text=wf.stage_label(s.physics, stage), font=f["bold"],
                             fill=COL["ink"], tags=("block", tag))
            label = wf.STATUS_LABELS[status]
            if status == wf.RUNNING:
                label = f"계산 중 {int(s.progress * 100)}%"
            self.create_text(x0 + 40, y0 + 34, anchor="w", text=f"{STATUS_GLYPH[status]} {label}",
                             font=f["small"], fill=STATUS_COL[status], tags=("block", tag))
            if status == wf.RUNNING:
                self.create_rectangle(x0 + 10, y1 - 6, x1 - 10, y1 - 3, fill=COL["grid"], outline="",
                                      tags=("block", tag))
                self.create_rectangle(x0 + 10, y1 - 6, x0 + 10 + (BW - 20) * max(0.02, s.progress), y1 - 3,
                                      fill=STATUS_COL[wf.RUNNING], outline="", tags=("block", tag))
            if linked:
                self.create_text(x1 - 6, y0 + 9, anchor="e", text=f"↳{s.links[stage]}", font=f["small"],
                                 fill=COL["accent"], tags=("block", tag))
            if j < len(STAGE_KEYS) - 1:
                self.create_line(x1 + 3, (y0 + y1) / 2, x1 + GAP - 3, (y0 + y1) / 2, arrow="last",
                                 fill=COL["sub"], width=2, arrowshape=(8, 10, 4))

    # ------------------------------------------------------------------
    def _hit(self, x, y):
        cx, cy = self.canvasx(x), self.canvasy(y)
        for item in reversed(self.find_overlapping(cx - 1, cy - 1, cx + 1, cy + 1)):
            for t in self.gettags(item):
                if t.startswith("b:"):
                    _, sid, stage = t.split(":")
                    return ("block", sid, stage)
                if t.startswith("menu:"):
                    return ("menu", t.split(":")[1], None)
                if t.startswith("lane:"):
                    return ("lane", t.split(":")[1], None)
        return None

    def _press(self, e):
        h = self._hit(e.x, e.y)
        self._drag = None
        if not h:
            return
        kind, sid, stage = h
        if kind == "menu":
            self.app.system_menu(sid, e.x_root, e.y_root)
            return
        if kind == "block":
            self._drag = (sid, stage, e.x, e.y, False)
            self.selected = (sid, stage)
            self.app.select(sid, stage)

    def _motion(self, e):
        if not self._drag:
            return
        sid, stage, x0, y0, moving = self._drag
        if not moving and abs(e.x - x0) + abs(e.y - y0) < 8:
            return
        self._drag = (sid, stage, x0, y0, True)
        if self._rubber:
            self.delete(self._rubber)
        self._rubber = self.create_line(self.canvasx(x0), self.canvasy(y0), self.canvasx(e.x), self.canvasy(e.y),
                                        fill=COL["accent_mid"], width=2, dash=(4, 3), arrow="last")
        h = self._hit(e.x, e.y)
        self.configure(cursor="plus" if h and h[1] != sid and h[0] in ("block", "lane") else "")

    def _release(self, e):
        if self._rubber:
            self.delete(self._rubber)
            self._rubber = None
        self.configure(cursor="")
        if not self._drag:
            return
        sid, stage, _, _, moving = self._drag
        self._drag = None
        if not moving:
            return
        h = self._hit(e.x, e.y)
        if h and h[0] in ("block", "lane") and h[1] != sid:
            self.app.link_systems(source=sid, stage=stage, target=h[1])

    def _context(self, e):
        h = self._hit(e.x, e.y)
        if not h:
            return
        kind, sid, stage = h
        if kind == "block":
            self.selected = (sid, stage)
            self.app.select(sid, stage)
            self.app.block_menu(sid, stage, e.x_root, e.y_root)
        else:
            self.app.system_menu(sid, e.x_root, e.y_root)
