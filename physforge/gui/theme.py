"""Colours, fonts and ttk styles (PhysForge's own look: light slate + teal)."""
from __future__ import annotations

import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk

from ..core import workflow as wf

COL = {
    "bg": "#e9edf1",
    "panel": "#ffffff",
    "ink": "#1f2933",
    "sub": "#5b6672",
    "line": "#cfd6dd",
    "accent": "#0f766e",
    "accent_light": "#ccfbf1",
    "accent_mid": "#14b8a6",
    "canvas": "#f6f8fa",
    "grid": "#e3e8ee",
    "sel": "#0284c7",
    "linked": "#ecfeff",
    "header": "#16323a",
    "header_ink": "#e6fffb",
    "error": "#b91c1c",
}

STATUS_COL = {
    wf.DONE: "#15803d",
    wf.WARNING: "#b45309",
    wf.OUTDATED: "#c2410c",
    wf.NEEDS_INPUT: "#6b7280",
    wf.READY: "#1d4ed8",
    wf.RUNNING: "#7c3aed",
    wf.FAILED: "#b91c1c",
}
STATUS_GLYPH = {
    wf.DONE: "✔",
    wf.WARNING: "!",
    wf.OUTDATED: "⟳",
    wf.NEEDS_INPUT: "?",
    wf.READY: "▶",
    wf.RUNNING: "⋯",
    wf.FAILED: "✖",
}
STAGE_GLYPH = {"geometry": "◧", "mesh": "▦", "setup": "⚙", "solve": "∑", "results": "◔"}

FONT_FAMILY = "Segoe UI"


def pick_family(root) -> str:
    fams = set(tkfont.families(root))
    for f in ("Malgun Gothic", "맑은 고딕", "Noto Sans KR", "NanumGothic", "Noto Sans CJK KR", "Segoe UI"):
        if f in fams:
            return f
    return "TkDefaultFont"


def setup_style(root: tk.Tk) -> dict:
    global FONT_FAMILY
    FONT_FAMILY = pick_family(root)
    fonts = {
        "base": (FONT_FAMILY, 9),
        "small": (FONT_FAMILY, 8),
        "bold": (FONT_FAMILY, 9, "bold"),
        "title": (FONT_FAMILY, 11, "bold"),
        "big": (FONT_FAMILY, 14, "bold"),
        "glyph": ("Segoe UI Symbol", 15),
        "mono": ("Consolas", 9),
    }
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
        try:
            tkfont.nametofont(name).configure(family=FONT_FAMILY, size=9)
        except tk.TclError:
            pass
    root.configure(bg=COL["bg"])
    st = ttk.Style(root)
    try:
        st.theme_use("clam")
    except tk.TclError:
        pass
    st.configure(".", background=COL["bg"], foreground=COL["ink"], font=fonts["base"])
    st.configure("TFrame", background=COL["bg"])
    st.configure("Panel.TFrame", background=COL["panel"])
    st.configure("TLabel", background=COL["bg"], foreground=COL["ink"])
    st.configure("Panel.TLabel", background=COL["panel"])
    st.configure("Sub.TLabel", background=COL["panel"], foreground=COL["sub"], font=fonts["small"])
    st.configure("Head.TLabel", background=COL["panel"], foreground=COL["accent"], font=fonts["title"])
    st.configure("Sec.TLabel", background=COL["panel"], foreground=COL["ink"], font=fonts["bold"])
    st.configure("Warn.TLabel", background=COL["panel"], foreground=STATUS_COL[wf.WARNING])
    st.configure("Err.TLabel", background=COL["panel"], foreground=COL["error"])
    st.configure("Bar.TLabel", background=COL["header"], foreground=COL["header_ink"], font=fonts["bold"])
    st.configure("Status.TLabel", background=COL["panel"], foreground=COL["sub"], font=fonts["small"])
    st.configure("TButton", padding=(8, 3))
    st.configure("Accent.TButton", background=COL["accent"], foreground="white", font=fonts["bold"])
    st.map("Accent.TButton", background=[("active", COL["accent_mid"]), ("disabled", "#9ca3af")])
    st.configure("Tool.TButton", padding=(6, 2), background=COL["panel"])
    st.configure("TCheckbutton", background=COL["panel"])
    st.configure("TRadiobutton", background=COL["panel"])
    st.configure("TEntry", fieldbackground="white")
    st.configure("Bad.TEntry", fieldbackground="#fee2e2")
    st.configure("Treeview", rowheight=20, font=fonts["base"])
    st.configure("Treeview.Heading", font=fonts["bold"])
    st.configure("TNotebook", background=COL["bg"])
    st.configure("TLabelframe", background=COL["panel"])
    st.configure("TLabelframe.Label", background=COL["panel"], foreground=COL["accent"], font=fonts["bold"])
    st.configure("Horizontal.TProgressbar", troughcolor=COL["grid"], background=COL["accent_mid"])
    return fonts
