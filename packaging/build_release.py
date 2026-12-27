"""Build the release of PhysForge for the system this runs on (Windows or Linux).

  python packaging/build_release.py              # programs + portable archive + installer
  python packaging/build_release.py --no-setup   # skip the installer
  python packaging/build_release.py --checksums  # only write release/SHA256SUMS.txt again

PyInstaller makes programs only for the system it runs on, so each half is built on its own system
(.github/workflows/release.yml does both).

Steps
  1. icon (own design, drawn here) and, on Windows, the exe version resource
  2. PyInstaller (packaging/physforge.spec) -> dist/PhysForge/{PhysForge, PhysForgeCLI}[.exe]
  3. copy examples, docs, README and the license texts into dist/PhysForge
  4. smoke test the frozen programs (CLI run of a small flow, structure and motion case, STEP and DXF
     import, GUI --screenshot)
  5. portable archive (unpack anywhere, double-click PhysForge)
       Windows  release/PhysForge-<ver>-win64-portable.zip
       Linux    release/PhysForge-<ver>-linux-x86_64-portable.tar.gz
  6. installer
       Windows  Inno Setup -> release/PhysForge-<ver>-setup-win64.exe (folder can be chosen)
       Linux    dpkg-deb   -> release/PhysForge-<ver>-linux-amd64.deb (Ubuntu, Debian)
  7. release/SHA256SUMS.txt of every file of this version in release/
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from physforge import __version__  # noqa: E402

DIST = ROOT / "dist" / "PhysForge"
RELEASE = ROOT / "release"
WINDOWS = os.name == "nt"
EXE = ".exe" if WINDOWS else ""
HOME_PAGE = "https://github.com/Onbeom/physforge"
ISCC_CANDIDATES = [
    Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "Inno Setup 6" / "ISCC.exe",
    Path(r"C:\Program Files (x86)\Inno Setup 6\ISCC.exe"),
    Path(r"C:\Program Files\Inno Setup 6\ISCC.exe"),
]


def log(msg):
    print(f"[build] {msg}", flush=True)


def release_files(version=__version__):
    """The files a complete release has, on both systems."""
    return [f"PhysForge-{version}-setup-win64.exe", f"PhysForge-{version}-win64-portable.zip",
            f"PhysForge-{version}-linux-amd64.deb", f"PhysForge-{version}-linux-x86_64-portable.tar.gz"]


def make_icon(path: Path):
    """Teal diamond on a dark slate rounded square (PhysForge's own mark)."""
    from PIL import Image, ImageDraw
    big = 256
    img = Image.new("RGBA", (big, big), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([8, 8, big - 8, big - 8], radius=48, fill=(22, 50, 58, 255))
    c = big / 2
    r = 92
    d.polygon([(c, c - r), (c + r, c), (c, c + r), (c - r, c)], fill=(20, 184, 166, 255))
    r2 = 52
    d.polygon([(c, c - r2), (c + r2, c), (c, c + r2), (c - r2, c)], fill=(15, 118, 110, 255))
    d.line([(c - r, c), (c + r, c)], fill=(230, 255, 251, 255), width=6)
    if path.suffix == ".ico":
        img.save(path, sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    else:
        img.save(path)


def make_version_file(path: Path):
    parts = (__version__.split(".") + ["0", "0", "0"])[:4]
    tup = ", ".join(str(int(p)) for p in parts)
    path.write_text(f"""VSVersionInfo(
  ffi=FixedFileInfo(filevers=({tup}), prodvers=({tup}), mask=0x3f, flags=0x0, OS=0x40004,
                    fileType=0x1, subtype=0x0, date=(0, 0)),
  kids=[
    StringFileInfo([StringTable('040904B0', [
      StringStruct('CompanyName', 'PhysForge'),
      StringStruct('FileDescription', 'PhysForge simulation toolkit'),
      StringStruct('FileVersion', '{__version__}'),
      StringStruct('ProductName', 'PhysForge'),
      StringStruct('ProductVersion', '{__version__}')])]),
    VarFileInfo([VarStruct('Translation', [1033, 1200])])
  ]
)
""", encoding="utf-8")


def run(cmd, **kw):
    log(" ".join(str(c) for c in cmd))
    r = subprocess.run([str(c) for c in cmd], **kw)
    if r.returncode != 0:
        raise SystemExit(f"command failed ({r.returncode}): {cmd[0]}")
    return r


def pyinstaller():
    shutil.rmtree(ROOT / "build" / "pyinstaller", ignore_errors=True)
    shutil.rmtree(DIST, ignore_errors=True)
    run([sys.executable, "-m", "PyInstaller", "--noconfirm", "--clean",
         "--distpath", ROOT / "dist", "--workpath", ROOT / "build" / "pyinstaller",
         HERE / "physforge.spec"], cwd=ROOT)
    # the work folder holds half-built exes without their libraries; remove it so nothing
    # (a person or a tool looking for PhysForge.exe) starts one of those by mistake
    shutil.rmtree(ROOT / "build" / "pyinstaller", ignore_errors=True)
    if not WINDOWS:
        empty_picture_reader()


def _elf(*command) -> list:
    return subprocess.run([str(c) for c in command], env=dict(os.environ, LC_ALL="C"), capture_output=True, text=True,
                          check=True).stdout.splitlines()


def _needed(f: Path) -> set:
    return {line.split()[1] for line in _elf("objdump", "-p", f) if line.split()[:1] == ["NEEDED"]}


def empty_picture_reader():
    """OpenCASCADE is linked to a reader of pictures (FreeImage, for textures), which brings JBIG-KIT (GPL) along.
    PhysForge reads no pictures with it, so an empty library takes its place: every call answers 0 (no picture).
    What only the reader needed goes too."""
    programs = [f for f in DIST.rglob("*") if _is_program(f)]
    for reader in [f for f in programs if f.name.startswith("libfreeimage")]:
        gone, look = set(), [reader]
        while look:
            for name in _needed(look.pop()):
                f = reader.parent / name
                if f.exists() and f not in gone:
                    gone.add(f)
                    look.append(f)
        calls = {line.split()[-1] for f in programs if f.parent == reader.parent and f != reader
                 for line in _elf("nm", "-D", "--undefined-only", f) if line.split()[-1].startswith("FreeImage_")}
        source = "".join(f"long {name}(void) {{ return 0; }}\n" for name in sorted(calls))
        reader.unlink()
        run(["gcc", "-shared", "-fPIC", "-nostdlib", f"-Wl,-soname,{reader.name}", "-o", reader, "-x", "c", "-"],
            input=source, text=True)
        while True:                          # others of the folder may use some of them
            used = set().union(*(_needed(f) for f in DIST.rglob("*") if _is_program(f)))
            unused = [f for f in gone if f.name not in used]
            if not unused:
                break
            for f in unused:
                f.unlink()
                gone.remove(f)
    for f in DIST.rglob("*"):
        if f.is_symlink() and not f.exists():
            f.unlink()


GPL_ONLY = ("readline", "jbig", "gdbm")       # their license would hold for the whole program


def check_gpl():
    found = sorted({f.name for f in DIST.rglob("*") if any(k in f.name.lower() for k in GPL_ONLY)})
    if found:
        raise SystemExit(f"GPL libraries in the program: {found}")


NOTES = ("CLAUDE.md", "AGENTS.md")            # working notes, in any folder: neither shipped nor published


def copy_extras():
    for name in ("examples", "docs"):
        dst = DIST / name
        shutil.rmtree(dst, ignore_errors=True)
        shutil.copytree(ROOT / name, dst, ignore=shutil.ignore_patterns("handoff", *NOTES))
    for name in ("README.md", "MECHANICS.md", "LICENSE"):
        shutil.copy2(ROOT / name, DIST / name)


BUNDLED_DISTS = ["numpy", "scipy", "matplotlib", "contourpy", "cycler", "kiwisolver", "fonttools", "pyparsing",
                 "six", "packaging", "python-dateutil", "pillow", "pyinstaller", "ezdxf", "typing_extensions",
                 "cadquery-ocp-novtk", "mujoco", "absl-py", "etils", "netgen-mesher", "netgen-occt"]


# packages that come without the text of their license: the same text from another one (name, file)
SAME_LICENSE = {"cadquery-ocp-novtk": [("netgen-occt", "LICENSE_LGPL_21.txt"),     # OpenCASCADE
                                       ("mujoco", "LICENSE")]}                     # its Python part: Apache-2.0


def has_text(file) -> bool:
    return len(Path(file).read_text(encoding="utf-8", errors="replace").strip()) > 200


def collect_licenses():
    """Copy the license texts of everything bundled into dist/PhysForge/licenses (BSD/MIT notices)."""
    import importlib.metadata as md
    dst = DIST / "licenses"
    shutil.rmtree(dst, ignore_errors=True)
    dst.mkdir(parents=True)
    for name in BUNDLED_DISTS:
        try:
            dist = md.distribution(name)
        except md.PackageNotFoundError:
            continue
        out = dst / f"{name}-{dist.version}"
        out.mkdir()
        texts = 0
        for f in dist.files or []:
            sf = str(f).replace("\\", "/")
            if ".dist-info/" in sf and any(k in sf.upper() for k in ("LICENSE", "COPYING", "NOTICE", "AUTHORS")):
                src = Path(dist.locate_file(f))
                if src.is_file():
                    shutil.copy2(src, out / Path(sf).name)
                    texts += "AUTHORS" not in Path(sf).name.upper() and has_text(src)
        for other, text in SAME_LICENSE.get(name, []):
            src = next(f for f in md.files(other) if ".dist-info" in str(f) and f.name == text)
            if not has_text(src.locate()):
                raise SystemExit(f"no license text for {name}: {other} {text}")
            shutil.copy2(src.locate(), out / ("Apache-2.0.txt" if other == "mujoco" else text))
            texts += 1
        if not texts:                        # a list of authors or an empty file is not a license
            raise SystemExit(f"no license text for {name}")
    base = Path(sys.base_prefix)
    if (base / "LICENSE.txt").exists():
        shutil.copy2(base / "LICENSE.txt", dst / "python-LICENSE.txt")
    for lic in (base / "tcl").glob("*/license.terms"):
        shutil.copy2(lic, dst / f"{lic.parent.name}-license.terms")
    if not WINDOWS:                          # Python, Tcl/Tk and the X libraries come from the system's packages
        import sysconfig
        lic = Path(sysconfig.get_path("stdlib")) / "LICENSE.txt"
        if lic.exists():
            shutil.copy2(lic, dst / "python-LICENSE.txt")
        for package in sorted(bundled_system_packages()):
            shutil.copy2(Path("/usr/share/doc") / package / "copyright", dst / f"{package}-copyright")
    # libraries inside the packages above that come without a text of their own
    shutil.copytree(HERE / "licenses" / ("windows" if WINDOWS else "linux"), dst / "cadquery-ocp-novtk-libraries",
                    dirs_exist_ok=True)
    shutil.copy2(ROOT / "docs" / "THIRD_PARTY_NOTICES.md", dst / "THIRD_PARTY_NOTICES.md")


def smoke_test():
    cli = DIST / f"PhysForgeCLI{EXE}"
    gui = DIST / f"PhysForge{EXE}"
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        run([cli, "modules"], env=env, capture_output=True)
        run([cli, "new", "channel", "-o", tmp / "channel.json"], env=env, capture_output=True)
        r = subprocess.run([str(cli), "run", str(tmp / "channel.json"), "-o", str(tmp / "out"), "-q"],
                           env=env, capture_output=True, timeout=600)
        if r.returncode not in (0, 1) or not (tmp / "out" / "channel_air.result.json").exists():
            raise SystemExit("frozen CLI run failed:\n" + r.stdout.decode("utf-8", "replace")
                             + r.stderr.decode("utf-8", "replace"))
        try:   # STEP import in the frozen program (needs OpenCASCADE in the build environment)
            from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
            from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
            from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
            from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
            w = STEPControl_Writer()
            w.Transfer(BRepPrimAPI_MakeBox(20.0, 10.0, 10.0).Shape(), STEPControl_AsIs)
            w.Write(str(tmp / "box.step"))
            hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 5.0, 4.0).Shape()
            w = STEPControl_Writer()
            w.Transfer(BRepAlgoAPI_Cut(BRepPrimAPI_MakeBox(gp_Pnt(-50, -25, 0), gp_Pnt(50, 25, 2)).Shape(), hole).Shape(),
                       STEPControl_AsIs)
            w.Write(str(tmp / "plate.step"))
            case = json.loads((tmp / "channel.json").read_text(encoding="utf-8"))
            case["geometry"]["obstacles"] = [{"type": "file", "path": str(tmp / "box.step"), "unit": "mm",
                                              "section_z": 0.005, "transform": {"translate": [0.05, 0.0]}}]
            (tmp / "step_case.json").write_text(json.dumps(case), encoding="utf-8")
            r = subprocess.run([str(cli), "validate", str(tmp / "step_case.json")], env=env, capture_output=True,
                               timeout=300)
            out = (r.stdout + r.stderr).decode("utf-8", "replace")
            if r.returncode == 2 or "STEP" in out and "설치" in out:
                raise SystemExit("frozen STEP import failed: " + out)
            log("STEP import in the frozen program works")
        except ImportError:
            log("OpenCASCADE not in the build environment: STEP/IGES import not bundled")
        try:   # DXF import with curves (ezdxf + the curve flattening) in the frozen program
            import ezdxf
            doc = ezdxf.new()
            doc.modelspace().add_spline().set_closed([(40, 2, 0), (60, 2, 0), (60, 8, 0), (40, 8, 0)], degree=3)
            doc.modelspace().add_circle((80, 5), 3)
            doc.modelspace().add_arc((80, 5), 3, 0, 120)          # an overlapping copy: needs the kernel
            doc.modelspace().add_lwpolyline([(20, 2), (30, 2), (30, 6), (20, 6)], close=True)
            doc.modelspace().add_lwpolyline([(25, 4), (35, 4), (35, 8), (25, 8)], close=True)   # crossing
            doc.saveas(tmp / "part.dxf")
            case = json.loads((tmp / "channel.json").read_text(encoding="utf-8"))
            case["geometry"]["obstacles"] = [{"type": "file", "path": str(tmp / "part.dxf"), "unit": "mm"}]
            (tmp / "dxf_case.json").write_text(json.dumps(case), encoding="utf-8")
            r = subprocess.run([str(cli), "validate", str(tmp / "dxf_case.json")],
                               env=dict(env, PHYSFORGE_REQUIRE_DXF_KERNEL="1"), capture_output=True, timeout=300)
            out = (r.stdout + r.stderr).decode("utf-8", "replace")
            if r.returncode == 2 or "ezdxf" in out or "DXF:" in out or "Traceback" in out:
                raise SystemExit("frozen DXF import failed: " + out)
            log("DXF import in the frozen program works (through the OpenCASCADE kernel)")
        except ImportError:
            log("ezdxf not in the build environment: DXF import not bundled")
        # structure from a CAD shape (Netgen, in a process of its own) and motion (MuJoCo)
        for physics, template, needs_step in (("mechanical", "plate_with_hole", False), ("mechanical", "plate_with_hole", True),
                                              ("motion", "rover", False)):
            name = template + ("_step" if needs_step else "")
            case_file, out_dir = tmp / f"{name}.json", tmp / f"out_{name}"
            run([cli, "new", template, "--physics", physics, "-o", case_file], env=env, capture_output=True)
            if needs_step:
                case = json.loads(case_file.read_text(encoding="utf-8"))
                case["geometry"] = {"type": "file", "path": str(tmp / "plate.step"), "unit": "mm"}
                case_file.write_text(json.dumps(case), encoding="utf-8")
            r = subprocess.run([str(cli), "run", str(case_file), "-o", str(out_dir), "-q"], timeout=900,
                               env=dict(env, MUJOCO_GL="glfw"), capture_output=True)      # as some users have it
            if r.returncode != 0 or not list(out_dir.glob("*.result.json")):
                raise SystemExit(f"frozen {physics} run ({name}) failed ({r.returncode}):\n"
                                 + (r.stdout + r.stderr).decode("utf-8", "replace"))
        log("structure (Netgen) and motion (MuJoCo) work in the frozen program")
        shot = tmp / "shot.png"
        subprocess.run([str(gui), "--screenshot", str(shot)], timeout=600)
        if not shot.exists() or shot.stat().st_size < 20_000:
            raise SystemExit("frozen GUI did not draw its window")
        shutil.copy2(shot, ROOT / "build" / "frozen_screenshot.png")
    log("smoke test passed (CLI run + GUI screenshot)")


def portable() -> Path:
    RELEASE.mkdir(exist_ok=True)
    out = RELEASE / release_files()[1 if WINDOWS else 3]
    out.unlink(missing_ok=True)
    if WINDOWS:
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
            for f in sorted(DIST.rglob("*")):
                if f.is_file():
                    z.write(f, Path("PhysForge") / f.relative_to(DIST))
        return out

    def plain(info):                         # not the names of whoever built it
        info.uid = info.gid = 0
        info.uname = info.gname = "root"
        return info
    with tarfile.open(out, "w:gz", compresslevel=9) as z:
        z.add(DIST, "PhysForge", filter=plain)
    return out


def dist_size() -> int:
    return sum(f.stat().st_size for f in DIST.rglob("*") if f.is_file() and not f.is_symlink())


def _is_program(f: Path) -> bool:
    if not f.is_file() or f.is_symlink():
        return False
    with f.open("rb") as head:
        return head.read(4) == b"\x7fELF"


def _packages_of(files) -> set:
    """Names of the installed system packages that own these files (Debian, Ubuntu)."""
    names = set()
    for f in files:
        # the same file has two names where /lib is a link to /usr/lib; packages know one of them
        ways = {str(f), str(Path(f).resolve())}
        ways |= {w[4:] for w in ways if w.startswith("/usr/lib")} | {"/usr" + w for w in ways if w.startswith("/lib")}
        for w in sorted(ways):
            r = subprocess.run(["dpkg-query", "-S", w], env=dict(os.environ, LC_ALL="C"), capture_output=True, text=True)
            owners = [line.split(":")[0] for line in r.stdout.splitlines() if not line.startswith("diversion ")]
            if owners:
                names.add(owners[0])
                break
    return names


def bundled_system_packages() -> set:
    """System packages whose libraries PyInstaller copied into the program (for their license texts)."""
    if shutil.which("dpkg-query") is None or shutil.which("ldconfig") is None:
        return set()
    where = {}
    for line in subprocess.run(["ldconfig", "-p"], capture_output=True, text=True).stdout.splitlines():
        if "=>" in line and "x86-64" in line:
            where.setdefault(line.split()[0], line.split("=>")[1].strip())
    return _packages_of(where[f.name] for f in (DIST / "_internal").glob("*.so*") if f.name in where)


def needed_system_packages() -> set:
    """System packages whose libraries the program uses but does not carry (libc, OpenGL ...)."""
    outside, missing = set(), set()
    env = dict(os.environ, LD_LIBRARY_PATH=str(DIST / "_internal"))
    for f in sorted(DIST.rglob("*")):
        if not _is_program(f):
            continue
        for line in subprocess.run(["ldd", str(f)], env=env, capture_output=True, text=True).stdout.splitlines():
            if "=> not found" in line:
                if not list(DIST.rglob(line.split()[0])):      # else: found through the file's own search path
                    missing.add(line.split()[0])
            elif "=> /" in line:
                got = line.split("=>")[1].split(" (")[0].strip()
                if not Path(got).resolve().is_relative_to(DIST.resolve()):
                    outside.add(got)
    if missing:
        raise SystemExit(f"libraries found neither in the program nor on this system: {sorted(missing)}")
    return _packages_of(outside)


def deb() -> Path:
    """Package for Ubuntu and Debian: /opt/physforge, menu entry, physforge and physforge-cli commands."""
    if shutil.which("dpkg-deb") is None:
        raise SystemExit("dpkg-deb not found: the installer for Linux is built on Ubuntu or Debian "
                         "(--no-setup makes only the portable archive)")
    RELEASE.mkdir(exist_ok=True)
    out = RELEASE / release_files()[2]
    libc = platform.libc_ver()[1]            # built here, so nothing older is promised
    needs = sorted(needed_system_packages() - {"libc6"})
    size = dist_size() // 1024
    with tempfile.TemporaryDirectory(dir=ROOT / "build") as tmp:
        top = Path(tmp) / "physforge"
        top.mkdir(mode=0o755)

        def write(name, text):
            f = top / name
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_text(text, encoding="utf-8")
        shutil.copytree(DIST, top / "opt" / "physforge", symlinks=True)
        (top / "usr" / "bin").mkdir(parents=True)
        (top / "usr/bin/physforge").symlink_to("/opt/physforge/PhysForge")
        (top / "usr/bin/physforge-cli").symlink_to("/opt/physforge/PhysForgeCLI")
        icon = top / "usr/share/icons/hicolor/256x256/apps/physforge.png"
        icon.parent.mkdir(parents=True)
        make_icon(icon)
        write("usr/share/applications/physforge.desktop", """[Desktop Entry]
Type=Application
Name=PhysForge
Comment=Simulation toolkit (flow, structures, motion)
Comment[ko]=시뮬레이션 작업대 (유동, 구조, 운동)
Exec=/opt/physforge/PhysForge
Icon=physforge
Terminal=false
Categories=Science;Engineering;Education;
""")
        write("usr/share/doc/physforge/copyright", (ROOT / "LICENSE").read_text(encoding="utf-8")
              + "\nLicenses of the parts it comes with: /opt/physforge/licenses\n")
        write("DEBIAN/control", f"""Package: physforge
Version: {__version__}
Section: science
Priority: optional
Architecture: amd64
Installed-Size: {size}
Depends: {", ".join([f"libc6 (>= {libc})"] + needs)}
Recommends: fonts-noto-cjk | fonts-nanum
Maintainer: PhysForge <physforge@example.invalid>
Homepage: {HOME_PAGE}
Description: simulation toolkit (flow, structures, motion, identification)
 Desktop program and command line engine for flow (CFD), linear structures and
 robot motion, and for finding material values and coefficients from measurements.
""")
        for f in [top, *top.rglob("*")]:     # the same rights whatever the builder's umask is
            if not f.is_symlink():
                f.chmod(0o755 if f.is_dir() or f.stat().st_mode & 0o100 else 0o644)
        run(["dpkg-deb", "--root-owner-group", "-Zxz", "--build", top, out])
    return out


def installer() -> Path:
    iscc = next((p for p in ISCC_CANDIDATES if p.exists()), None)
    if iscc is None:
        raise SystemExit("Inno Setup (ISCC.exe) not found: install it (winget install JRSoftware.InnoSetup)")
    iss = HERE / "physforge.iss"
    raw = iss.read_bytes()
    if not raw.startswith(b"\xef\xbb\xbf"):  # Inno Setup reads UTF-8 only with a BOM
        tmp = ROOT / "build" / "physforge.iss"
        tmp.parent.mkdir(exist_ok=True)
        tmp.write_bytes(b"\xef\xbb\xbf" + raw)
        shutil.copy2(HERE / "physforge.ico", tmp.parent / "physforge.ico")
        iss = tmp
        outdir = RELEASE
    else:
        outdir = RELEASE
    run([iscc, f"/DAppVersion={__version__}", f"/O{outdir}", iss])
    return outdir / release_files()[0]


def checksums():
    """Every file of this version that is in release/, also those brought from the other system."""
    lines = []
    for f in (RELEASE / name for name in sorted(release_files())):
        if f.exists():
            lines.append(f"{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.name}")
    (RELEASE / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-setup", action="store_true")
    ap.add_argument("--skip-build", action="store_true", help="reuse dist/PhysForge")
    ap.add_argument("--skip-smoke", action="store_true")
    ap.add_argument("--checksums", action="store_true", help="only write SHA256SUMS.txt for the files in release/")
    a = ap.parse_args()
    if a.checksums:
        checksums()
        return
    (ROOT / "build").mkdir(exist_ok=True)
    if WINDOWS:
        make_icon(HERE / "physforge.ico")
        make_version_file(HERE / "version_info.txt")
    if not a.skip_build:
        pyinstaller()
    check_gpl()
    copy_extras()
    collect_licenses()
    if not a.skip_smoke:
        smoke_test()
    files = [portable()]
    log(f"portable: {files[0]}")
    if not a.no_setup:
        files.append(installer() if WINDOWS else deb())
        log(f"installer: {files[-1]}")
    checksums()
    log(f"dist size {dist_size() / 1e6:.0f} MB; release files: " + ", ".join(Path(f).name for f in files))


if __name__ == "__main__":
    main()
