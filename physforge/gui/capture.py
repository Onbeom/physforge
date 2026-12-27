"""Window helpers for the --screenshot option (Windows: draw while covered, no focus)."""
from __future__ import annotations

import sys


def _win():
    import ctypes
    from ctypes import wintypes as wt
    user32 = ctypes.windll.user32
    gdi32 = ctypes.windll.gdi32
    vp = ctypes.c_void_p
    user32.GetWindowDC.restype = vp
    user32.GetWindowDC.argtypes = [vp]
    user32.ReleaseDC.argtypes = [vp, vp]
    user32.GetWindowRect.argtypes = [vp, ctypes.POINTER(wt.RECT)]
    user32.PrintWindow.argtypes = [vp, vp, wt.UINT]
    user32.ShowWindow.argtypes = [vp, ctypes.c_int]
    user32.SetWindowPos.argtypes = [vp, vp, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, wt.UINT]
    gdi32.CreateCompatibleDC.restype = vp
    gdi32.CreateCompatibleDC.argtypes = [vp]
    gdi32.CreateCompatibleBitmap.restype = vp
    gdi32.CreateCompatibleBitmap.argtypes = [vp, ctypes.c_int, ctypes.c_int]
    gdi32.SelectObject.restype = vp
    gdi32.SelectObject.argtypes = [vp, vp]
    gdi32.GetDIBits.argtypes = [vp, vp, wt.UINT, wt.UINT, vp, vp, wt.UINT]
    gdi32.DeleteObject.argtypes = [vp]
    gdi32.DeleteDC.argtypes = [vp]
    return ctypes, wt, user32, gdi32


def toplevel_hwnd(root) -> int:
    return int(root.wm_frame(), 16)


def show_behind_without_focus(root):
    """Map the (withdrawn) Tk root window without activating it, at the bottom of the z-order."""
    if sys.platform != "win32":
        root.deiconify()
        return
    root.update_idletasks()
    ctypes, wt, user32, gdi32 = _win()
    hwnd = toplevel_hwnd(root)
    SW_SHOWNOACTIVATE = 4
    HWND_BOTTOM = 1
    SWP_NOSIZE, SWP_NOMOVE, SWP_NOACTIVATE = 0x0001, 0x0002, 0x0010
    user32.ShowWindow(hwnd, SW_SHOWNOACTIVATE)
    user32.SetWindowPos(hwnd, HWND_BOTTOM, 0, 0, 0, 0, SWP_NOSIZE | SWP_NOMOVE | SWP_NOACTIVATE)
    root.update()


def capture(root, path) -> bool:
    """Save a PNG of the whole window. Uses PrintWindow so covered windows still work."""
    from PIL import Image
    root.update()
    if sys.platform == "win32":
        ctypes, wt, user32, gdi32 = _win()
        hwnd = toplevel_hwnd(root)
        rect = wt.RECT()
        user32.GetWindowRect(hwnd, ctypes.byref(rect))
        w, h = rect.right - rect.left, rect.bottom - rect.top
        hdc_win = user32.GetWindowDC(hwnd)
        hdc = gdi32.CreateCompatibleDC(hdc_win)
        bmp = gdi32.CreateCompatibleBitmap(hdc_win, w, h)
        old = gdi32.SelectObject(hdc, bmp)
        user32.PrintWindow(hwnd, hdc, 2)  # PW_RENDERFULLCONTENT

        class BITMAPINFOHEADER(ctypes.Structure):
            _fields_ = [("biSize", wt.DWORD), ("biWidth", wt.LONG), ("biHeight", wt.LONG), ("biPlanes", wt.WORD),
                        ("biBitCount", wt.WORD), ("biCompression", wt.DWORD), ("biSizeImage", wt.DWORD),
                        ("biXPelsPerMeter", wt.LONG), ("biYPelsPerMeter", wt.LONG), ("biClrUsed", wt.DWORD),
                        ("biClrImportant", wt.DWORD)]

        bmi = BITMAPINFOHEADER()
        bmi.biSize = ctypes.sizeof(BITMAPINFOHEADER)
        bmi.biWidth = w
        bmi.biHeight = -h
        bmi.biPlanes = 1
        bmi.biBitCount = 32
        buf = ctypes.create_string_buffer(w * h * 4)
        gdi32.GetDIBits(hdc, bmp, 0, h, buf, ctypes.byref(bmi), 0)
        gdi32.SelectObject(hdc, old)
        gdi32.DeleteObject(bmp)
        gdi32.DeleteDC(hdc)
        user32.ReleaseDC(hwnd, hdc_win)
        img = Image.frombuffer("RGBA", (w, h), buf, "raw", "BGRA", 0, 1).convert("RGB")
        if img.getextrema() != ((0, 0), (0, 0), (0, 0)):
            img.save(path)
            return True
    try:
        from PIL import ImageGrab
        x, y = root.winfo_rootx(), root.winfo_rooty()
        img = ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height()))
        img.save(path)
        return True
    except Exception:
        return False
