# PyInstaller spec: two executables sharing one folder (dist/PhysForge), on Windows and on Linux.
#   PhysForge[.exe]     windowed desktop app
#   PhysForgeCLI[.exe]  console engine (python main.py run/batch/... equivalent)
# Build with:  python packaging/build_release.py
import os

from PyInstaller.utils.hooks import collect_dynamic_libs

ROOT = os.path.abspath(os.path.join(SPECPATH, ".."))
WINDOWS = os.name == "nt"
LOOK = {"icon": os.path.join(SPECPATH, "physforge.ico"),
        "version": os.path.join(SPECPATH, "version_info.txt")} if WINDOWS else {}

HIDDEN = [
    "physforge.physics.cfd.module",
    "physforge.physics.mechanical.module",
    "physforge.physics.motion.module",
    "physforge.physics.cfd.result_io",
    "matplotlib.backends.backend_tkagg",
    "PIL._tkinter_finder",               # pictures in the window on Linux
    "mpl_toolkits.mplot3d",
    "scipy.spatial",
    "scipy.ndimage",
    "scipy.interpolate",
    "physforge.geometry.shapes",
    "physforge.geometry.cadio",
    "physforge.geometry.flatten",
    "physforge.geometry.dxf_occ",
    "physforge.interop.cfx",
    "physforge.physics.cfd.energy",
    "physforge.physics.cfd.wallfunc",
    "ezdxf",
    "OCP",
    "mujoco",
    "pyngcore",
    "netgen.occ",
    "netgen.stl",
    "netgen.meshing",
]
EXCLUDES = ["PyQt5", "PyQt6", "PySide2", "PySide6", "IPython", "pytest", "notebook", "jedi",
            "readline",                          # line editing of a terminal: GPL, and not used
            "glfw", "OpenGL", "netgen.gui", "ngsolve", "webgui_jupyter_widgets"]   # pictures: PhysForge draws its own


def netgen_kernel():
    """(libraries, metadata) of Netgen's own OpenCASCADE, kept in a folder of their own.

    Netgen looks them up in the file list (RECORD) of the netgen-occt package. pip puts them outside
    site-packages, a place the program does not have, so the program gets a list with the new place.
    They stay separate files, which can be replaced (LGPL)."""
    import importlib.metadata as md
    import shutil
    dist = md.distribution("netgen-occt")
    libs = [f.locate() for f in dist.files if f.match("*libTK*.so*") or f.match("*.dll")]
    if not libs:
        raise SystemExit("netgen-occt: no libraries in its file list")
    info = os.path.join(ROOT, "build", f"netgen_occt-{dist.version}.dist-info")
    shutil.rmtree(info, ignore_errors=True)
    os.makedirs(info)
    with open(os.path.join(info, "METADATA"), "w", encoding="utf-8") as f:
        f.write(f"Metadata-Version: 2.1\nName: netgen-occt\nVersion: {dist.version}\n")
    with open(os.path.join(info, "RECORD"), "w", encoding="utf-8") as f:
        f.writelines(f"netgen_occt/{os.path.basename(p)},,\n" for p in libs)
    return [(str(p), "netgen_occt") for p in libs], [(info, os.path.basename(info))]


NETGEN_LIBS, NETGEN_INFO = netgen_kernel()
MUJOCO_LIBS = collect_dynamic_libs("mujoco")             # loaded by path: mujoco.dll and the plugins


def analysis(script, binaries=None):
    return Analysis(
        [os.path.join(SPECPATH, script)],
        pathex=[ROOT],
        binaries=NETGEN_LIBS + MUJOCO_LIBS + (binaries or []),
        datas=NETGEN_INFO,
        hiddenimports=HIDDEN,
        runtime_hooks=[os.path.join(SPECPATH, "rthook_mujoco.py")],
        excludes=EXCLUDES,
        noarchive=False,
    )


# libraries of the STEP/IGES reader (OpenCASCADE): keep the folder name its package looks for
import glob as _glob
import site as _site
OCP_LIBS = []
for _sp in _site.getsitepackages():
    for _d in _glob.glob(os.path.join(_sp, "cadquery_ocp*.libs")):
        OCP_LIBS += [(f, os.path.basename(_d)) for f in _glob.glob(os.path.join(_d, "*.dll" if WINDOWS else "*.so*"))]

a_gui = analysis("physforge_gui.py", OCP_LIBS)
a_cli = analysis("physforge_cli.py")

exe_gui = EXE(
    PYZ(a_gui.pure),
    a_gui.scripts,
    [],
    exclude_binaries=True,
    name="PhysForge",
    console=False,
    upx=False,
    **LOOK,
)
exe_cli = EXE(
    PYZ(a_cli.pure),
    a_cli.scripts,
    [],
    exclude_binaries=True,
    name="PhysForgeCLI",
    console=True,
    upx=False,
    **LOOK,
)
coll = COLLECT(
    exe_gui,
    exe_cli,
    a_gui.binaries + a_cli.binaries,
    a_gui.datas + a_cli.datas,
    name="PhysForge",
    upx=False,
)
