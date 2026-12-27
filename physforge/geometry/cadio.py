"""Reading CAD drawings and 3D models into triangles (3D) or closed loops (2D).

Supported directly: STL (text/binary), OBJ, PLY (text/binary), OFF, 3MF, glTF/GLB,
airfoil coordinates (.dat/.txt, Selig or Lednicer), coordinate .csv.
With an optional library: DXF (ezdxf), STEP/STP, IGES/IGS, BREP (OpenCASCADE via OCP).
DWG: converted to DXF with the free ODA File Converter when it is installed.
Other formats are tied to one vendor's program; ``guidance()`` explains how to export them.
"""
from __future__ import annotations

import hashlib
import io
import json
import os
import struct
import subprocess
import tempfile
import zipfile
from pathlib import Path

import numpy as np

MESH_EXT = {".stl", ".obj", ".ply", ".off", ".3mf", ".gltf", ".glb"}
CAD_EXT = {".step", ".stp", ".iges", ".igs", ".brep", ".brp"}
DRAWING_EXT = {".dxf", ".dwg", ".dat", ".csv", ".txt"}
SUPPORTED_EXT = sorted(MESH_EXT | CAD_EXT | DRAWING_EXT)

UNSUPPORTED = {
    ".skp": "SketchUp",
    ".f3d": "Fusion 360",
    ".f3z": "Fusion 360",
    ".ipt": "Inventor",
    ".iam": "Inventor",
    ".ipw": "Inventor",
    ".idw": "Inventor (2D 도면)",
    ".sldprt": "SolidWorks",
    ".sldasm": "SolidWorks",
    ".slddrw": "SolidWorks (2D 도면)",
    ".catpart": "CATIA",
    ".catproduct": "CATIA",
    ".prt": "NX / Creo",
    ".asm": "Creo",
    ".x_t": "Parasolid",
    ".x_b": "Parasolid",
    ".sat": "ACIS",
    ".3dm": "Rhino",
    ".blend": "Blender",
    ".fbx": "Autodesk FBX",
    ".dgn": "MicroStation",
    ".scdoc": "SpaceClaim",
    ".agdb": "DesignModeler",
}


class GeometryImportError(ValueError):
    pass


def guidance(ext: str) -> str:
    ext = ext.lower()
    prog = UNSUPPORTED.get(ext)
    who = f"{prog} 전용 형식" if prog else "읽을 수 없는 형식"
    two_d = "도면" in (prog or "")
    target = "DXF(2D 도면) 또는 STEP" if two_d else "STEP(.step/.stp), STL 또는 3MF"
    return (f"'{ext}' 은(는) {who}이라 PhysForge 가 직접 읽을 수 없습니다.\n"
            f"원래 프로그램에서 {target} 으로 내보낸 뒤 그 파일을 가져오세요.\n"
            f"가져올 수 있는 형식: {', '.join(SUPPORTED_EXT)}")


def cache_dir() -> Path:
    base = os.environ.get("LOCALAPPDATA") or str(Path.home())
    p = Path(base) / "PhysForge" / "cache"
    p.mkdir(parents=True, exist_ok=True)
    return p


def resolve(path, base_dir=None) -> Path:
    p = Path(path)
    if not p.is_absolute() and base_dir:
        p = Path(base_dir) / p
    return p


_MEM: dict = {}


def load_geometry(path, base_dir=None, cache=None) -> dict:
    """{'kind': 'mesh', 'triangles': (T,3,3)} or {'kind': 'loops', 'loops': [ (N,2), ...]} in file units."""
    p = resolve(path, base_dir)
    if not p.exists():
        raise GeometryImportError(f"파일이 없습니다: {p}")
    ext = p.suffix.lower()
    if ext in UNSUPPORTED or ext not in SUPPORTED_EXT:
        raise GeometryImportError(guidance(ext))
    st = p.stat()
    key = f"{p.resolve()}|{st.st_size}|{st.st_mtime_ns}"
    if key in _MEM:
        return _MEM[key]
    geo = None
    disk = None
    if ext in CAD_EXT:   # the disk cache only saves time: any failure there just means reading the file
        try:
            disk = cache_dir() / (hashlib.sha1(key.encode("utf-8")).hexdigest() + ".npz")
            if disk.exists():
                with np.load(disk) as z:
                    geo = {"kind": "mesh", "triangles": np.array(z["triangles"])}
        except (OSError, ValueError, KeyError, EOFError, zipfile.BadZipFile):
            geo = None
    if geo is None:
        geo = _read(p, ext)
        if disk is not None:
            try:
                np.savez_compressed(disk, triangles=geo["triangles"])
            except OSError:
                pass
    if geo["kind"] == "mesh" and len(geo["triangles"]) == 0:
        raise GeometryImportError(f"{p.name}: 삼각형(면)이 하나도 없습니다")
    if geo["kind"] == "loops" and not geo["loops"]:
        raise GeometryImportError(" / ".join([f"{p.name}: 닫힌 윤곽선을 찾지 못했습니다"] + geo.get("warnings", [])))
    _MEM[key] = geo
    return geo


def _read(p: Path, ext: str) -> dict:
    if ext == ".stl":
        return _mesh(read_stl(p))
    if ext == ".obj":
        return _mesh(read_obj(p))
    if ext == ".ply":
        return _mesh(read_ply(p))
    if ext == ".off":
        return _mesh(read_off(p))
    if ext == ".3mf":
        return _mesh(read_3mf(p))
    if ext in (".gltf", ".glb"):
        return _mesh(read_gltf(p))
    if ext in CAD_EXT:
        return _mesh(read_occ(p))
    if ext == ".dxf":
        return read_dxf(p)
    if ext == ".dwg":
        return read_dxf(dwg_to_dxf(p))
    if ext in (".dat", ".txt", ".csv"):
        return {"kind": "loops", "loops": [read_coordinates(p)]}
    raise GeometryImportError(guidance(ext))


def _mesh(tris) -> dict:
    return {"kind": "mesh", "triangles": np.asarray(tris, dtype=float).reshape(-1, 3, 3)}


def _faces_to_tris(v: np.ndarray, faces) -> np.ndarray:
    out = []
    for f in faces:
        for k in range(1, len(f) - 1):  # fan triangulation of polygons
            out.append((f[0], f[k], f[k + 1]))
    if not out:
        return np.zeros((0, 3, 3))
    return v[np.asarray(out, dtype=int)]


# ----------------------------------------------------------------------------- mesh formats
def read_stl(p: Path) -> np.ndarray:
    data = p.read_bytes()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                                count=n, offset=84)
            return rec["v"].astype(float)
    text = data.decode("utf-8", "ignore")
    nums = [ln.split()[1:4] for ln in text.splitlines() if ln.strip().startswith("vertex")]
    v = np.asarray(nums, dtype=float)
    return v[: len(v) // 3 * 3].reshape(-1, 3, 3)


def read_obj(p: Path) -> np.ndarray:
    verts, faces = [], []
    for ln in p.read_text(encoding="utf-8", errors="ignore").splitlines():
        if ln.startswith("v "):
            verts.append([float(x) for x in ln.split()[1:4]])
        elif ln.startswith("f "):
            idx = []
            for tok in ln.split()[1:]:
                i = int(tok.split("/")[0])
                idx.append(i - 1 if i > 0 else len(verts) + i)
            faces.append(idx)
    return _faces_to_tris(np.asarray(verts, float), faces)


def read_off(p: Path) -> np.ndarray:
    toks = [ln.split("#")[0].split() for ln in p.read_text(encoding="utf-8", errors="ignore").splitlines()]
    toks = [t for t in toks if t]
    if toks[0][0].upper().endswith("OFF"):
        head = toks[0][1:] or toks[1]
        rest = toks[1:] if toks[0][1:] else toks[2:]
    else:
        head, rest = toks[0], toks[1:]
    nv, nf = int(head[0]), int(head[1])
    v = np.asarray([[float(x) for x in t[:3]] for t in rest[:nv]])
    faces = [[int(x) for x in t[1:1 + int(t[0])]] for t in rest[nv:nv + nf]]
    return _faces_to_tris(v, faces)


def read_ply(p: Path) -> np.ndarray:
    data = p.read_bytes()
    end = data.index(b"end_header") + len(b"end_header")
    while data[end:end + 1] in (b"\r", b"\n"):
        end += 1
    header = data[:end].decode("ascii", "ignore").splitlines()
    fmt = next(ln.split()[1] for ln in header if ln.startswith("format"))
    elems, cur = [], None
    for ln in header:
        t = ln.split()
        if t and t[0] == "element":
            cur = {"name": t[1], "count": int(t[2]), "props": []}
            elems.append(cur)
        elif t and t[0] == "property" and cur is not None:
            cur["props"].append(t[1:])
    types = {"char": "i1", "uchar": "u1", "short": "i2", "ushort": "u2", "int": "i4", "uint": "u4",
             "float": "f4", "double": "f8", "int8": "i1", "uint8": "u1", "int16": "i2", "uint16": "u2",
             "int32": "i4", "uint32": "u4", "float32": "f4", "float64": "f8"}
    verts, faces = None, []
    if fmt == "ascii":
        lines = data[end:].decode("ascii", "ignore").split("\n")
        k = 0
        for e in elems:
            rows = [lines[k + i].split() for i in range(e["count"])]
            k += e["count"]
            if e["name"] == "vertex":
                names = [pr[-1] for pr in e["props"]]
                ix = [names.index(c) for c in ("x", "y", "z")]
                verts = np.asarray([[float(r[i]) for i in ix] for r in rows])
            elif e["name"] == "face":
                faces = [[int(x) for x in r[1:1 + int(r[0])]] for r in rows]
        return _faces_to_tris(verts, faces)
    end_ch = "<" if "little" in fmt else ">"
    buf = io.BytesIO(data[end:])
    for e in elems:
        if e["name"] == "vertex":
            dt = np.dtype([(pr[-1], end_ch + types[pr[0]]) for pr in e["props"]])
            arr = np.frombuffer(buf.read(dt.itemsize * e["count"]), dtype=dt)
            verts = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(float)
        elif e["name"] == "face":
            lt = e["props"][0]
            ct, it = end_ch + types[lt[1]], end_ch + types[lt[2]]
            for _ in range(e["count"]):
                n = np.frombuffer(buf.read(np.dtype(ct).itemsize), dtype=ct)[0]
                faces.append(np.frombuffer(buf.read(np.dtype(it).itemsize * int(n)), dtype=it).tolist())
        else:
            raise GeometryImportError("PLY: vertex/face 외의 요소가 있는 이진 파일은 읽지 못합니다")
    return _faces_to_tris(verts, faces)


NS_PROD = "{http://schemas.microsoft.com/3dmanufacturing/production/2015/06}"


def _tf_3mf(text, unit) -> np.ndarray:
    """3MF transform "m00 m01 m02 m10 m11 m12 m20 m21 m22 m30 m31 m32" (row vectors: p' = p M)
    as a 4x4 row-vector matrix with the translation converted to millimetres."""
    m = np.eye(4)
    if text:
        v = [float(x) for x in text.split()]
        if len(v) != 12:
            raise GeometryImportError("3MF: 변환 행렬(transform)의 숫자가 12개가 아닙니다")
        m[:3, :3] = np.asarray(v[:9]).reshape(3, 3)
        m[3, :3] = np.asarray(v[9:]) * unit
    return m


def read_3mf(p: Path) -> np.ndarray:
    """3MF core (+ production extension paths): every build item with its object/component transforms."""
    import xml.etree.ElementTree as ET
    objects = {}     # (model part, id) -> {"mesh": tris (mm) or None, "components": [(part, id, M)]}
    builds = {}      # model part -> [(id, M)]
    with zipfile.ZipFile(p) as z:
        root_part = None
        if "_rels/.rels" in z.namelist():
            rels = ET.fromstring(z.read("_rels/.rels"))
            for r in rels:
                if r.get("Type", "").endswith("/3dmodel"):
                    root_part = "/" + r.get("Target", "").lstrip("/")
        for name in z.namelist():
            if not name.lower().endswith(".model"):
                continue
            part = "/" + name.lstrip("/")
            root = ET.fromstring(z.read(name))
            ns = root.tag.split("}")[0] + "}" if root.tag.startswith("{") else ""
            unit = UNIT_3MF.get(root.get("unit", "millimeter"), 1.0)
            for obj in root.iter(f"{ns}object"):
                entry = {"mesh": None, "components": []}
                mesh = obj.find(f"{ns}mesh")
                if mesh is not None:
                    vs = np.asarray([[float(v.get(c)) for c in ("x", "y", "z")] for v in mesh.iter(f"{ns}vertex")])
                    tr = [[int(t.get(c)) for c in ("v1", "v2", "v3")] for t in mesh.iter(f"{ns}triangle")]
                    if len(vs) and tr:
                        entry["mesh"] = vs[np.asarray(tr)] * unit   # converted to millimetres
                comps = obj.find(f"{ns}components")
                if comps is not None:
                    for c in comps.findall(f"{ns}component"):
                        target = c.get(f"{NS_PROD}path") or part
                        entry["components"].append(("/" + target.lstrip("/"), c.get("objectid"),
                                                    _tf_3mf(c.get("transform"), unit)))
                objects[(part, obj.get("id"))] = entry
            build = root.find(f"{ns}build")
            if build is not None:
                builds[part] = [(it.get("objectid"), _tf_3mf(it.get("transform"), unit), it.get(f"{NS_PROD}path"))
                                for it in build.findall(f"{ns}item")]

    out = []

    def emit(part, oid, M, depth):
        if depth > 32:
            raise GeometryImportError("3MF: 구성요소(component)가 너무 깊거나 서로를 가리킵니다")
        obj = objects.get((part, oid))
        if obj is None:
            raise GeometryImportError(f"3MF: 없는 물체 번호 {oid} 를 가리킵니다")
        if obj["mesh"] is not None:
            t = obj["mesh"]
            out.append(t @ M[:3, :3] + M[3, :3])
        for cpart, cid, C in obj["components"]:
            emit(cpart, cid, C @ M, depth + 1)

    if root_part not in builds:
        root_part = next(iter(builds), None)
    if root_part is not None:
        for oid, M, path in builds[root_part]:
            emit("/" + path.lstrip("/") if path else root_part, oid, M, 0)
    else:   # no build list (not a valid 3MF package): take every mesh as it is
        out = [o["mesh"] for o in objects.values() if o["mesh"] is not None]
    if not out:
        return np.zeros((0, 3, 3))
    return np.concatenate(out)


UNIT_3MF = {"micron": 0.001, "millimeter": 1.0, "centimeter": 10.0, "inch": 25.4, "foot": 304.8, "meter": 1000.0}


def read_gltf(p: Path) -> np.ndarray:
    data = p.read_bytes()
    if p.suffix.lower() == ".glb":
        jlen = struct.unpack("<I", data[12:16])[0]
        doc = json.loads(data[20:20 + jlen])
        bin_chunk = data[20 + jlen + 8:]
        buffers = [bin_chunk]
    else:
        doc = json.loads(data)
        buffers = []
        for b in doc.get("buffers", []):
            uri = b["uri"]
            if uri.startswith("data:"):
                import base64
                buffers.append(base64.b64decode(uri.split(",", 1)[1]))
            else:
                buffers.append((p.parent / uri).read_bytes())
    comp = {5120: "i1", 5121: "u1", 5122: "i2", 5123: "u2", 5125: "u4", 5126: "f4"}
    ncomp = {"SCALAR": 1, "VEC3": 3}

    def accessor(i):
        a = doc["accessors"][i]
        bv = doc["bufferViews"][a["bufferView"]]
        dt = np.dtype("<" + comp[a["componentType"]])
        n = ncomp[a["type"]]
        off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        stride = bv.get("byteStride", dt.itemsize * n)
        raw = buffers[bv["buffer"]]
        if stride == dt.itemsize * n:
            arr = np.frombuffer(raw, dtype=dt, count=a["count"] * n, offset=off)
        else:
            arr = np.concatenate([np.frombuffer(raw, dtype=dt, count=n, offset=off + k * stride)
                                  for k in range(a["count"])])
        return arr.reshape(a["count"], n) if n > 1 else arr

    def mesh_tris(mi):
        tris = []
        for prim in doc["meshes"][mi].get("primitives", []):
            if prim.get("mode", 4) != 4:
                continue
            v = accessor(prim["attributes"]["POSITION"]).astype(float)
            idx = accessor(prim["indices"]).astype(int) if "indices" in prim else np.arange(len(v))
            tris.append(v[idx.reshape(-1, 3)])
        return tris

    out = []
    nodes = doc.get("nodes", [])
    scenes = doc.get("scenes", [])
    if scenes:
        def walk(ni, parent, depth):
            if depth > 64:
                raise GeometryImportError("glTF: 노드가 너무 깊거나 서로를 가리킵니다")
            M = parent @ _gltf_node_matrix(nodes[ni])
            if "mesh" in nodes[ni]:
                for t in mesh_tris(nodes[ni]["mesh"]):
                    out.append(t @ M[:3, :3].T + M[:3, 3])
            for ch in nodes[ni].get("children", []):
                walk(ch, M, depth + 1)

        for ni in scenes[doc.get("scene", 0)].get("nodes", []):
            walk(ni, np.eye(4), 0)
    else:   # no scene: the meshes as they are
        for mi in range(len(doc.get("meshes", []))):
            out += mesh_tris(mi)
    out = [t * 1000.0 for t in out]   # glTF is in metres -> millimetres
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def _gltf_node_matrix(node) -> np.ndarray:
    """Local 4x4 (column vectors) of a glTF node: "matrix" (column-major) or T * R * S."""
    if "matrix" in node:
        return np.asarray(node["matrix"], dtype=float).reshape(4, 4).T
    M = np.eye(4)
    x, y, z, w = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M[:3, :3] = R * np.asarray(node.get("scale", [1.0, 1.0, 1.0]), dtype=float)[None, :]
    M[:3, 3] = node.get("translation", [0.0, 0.0, 0.0])
    return M


def read_occ(p: Path) -> np.ndarray:
    """STEP / IGES / BREP through OpenCASCADE (optional 'cadquery-ocp-novtk' package)."""
    try:
        from OCP.BRep import BRep_Builder, BRep_Tool
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.BRepTools import BRepTools
        from OCP.IGESControl import IGESControl_Reader
        from OCP.STEPControl import STEPControl_Reader
        from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS, TopoDS_Shape
        from OCP.Bnd import Bnd_Box
        from OCP.BRepBndLib import BRepBndLib
    except ImportError as e:
        raise GeometryImportError("STEP/IGES 를 읽는 구성요소(OpenCASCADE)가 설치되어 있지 않습니다. "
                                  "STL 로 내보내 가져오거나, 'pip install cadquery-ocp-novtk' 로 설치하세요.") from e
    ext = p.suffix.lower()
    if ext in (".step", ".stp"):
        r = STEPControl_Reader()
        if int(r.ReadFile(str(p))) != 1:
            raise GeometryImportError(f"{p.name}: STEP 파일을 읽지 못했습니다")
        r.TransferRoots()
        shape = r.OneShape()
    elif ext in (".iges", ".igs"):
        r = IGESControl_Reader()
        if int(r.ReadFile(str(p))) != 1:
            raise GeometryImportError(f"{p.name}: IGES 파일을 읽지 못했습니다")
        r.TransferRoots()
        shape = r.OneShape()
    else:
        shape = TopoDS_Shape()
        if not BRepTools.Read_s(shape, str(p), BRep_Builder()):
            raise GeometryImportError(f"{p.name}: BREP 파일을 읽지 못했습니다")
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    diag = float(np.sqrt((xmax - xmin) ** 2 + (ymax - ymin) ** 2 + (zmax - zmin) ** 2)) or 1.0
    BRepMesh_IncrementalMesh(shape, diag * 2e-3, False, 0.3, True)
    out = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            nodes = np.array([[tri.Node(i).Transformed(trsf).X(), tri.Node(i).Transformed(trsf).Y(),
                               tri.Node(i).Transformed(trsf).Z()] for i in range(1, tri.NbNodes() + 1)])
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                out.append(nodes[[a - 1, c - 1, b - 1] if rev else [a - 1, b - 1, c - 1]])
        exp.Next()
    return np.asarray(out, dtype=float).reshape(-1, 3, 3)   # OpenCASCADE works in millimetres


# ----------------------------------------------------------------------------- 2D drawings
def read_coordinates(p: Path) -> np.ndarray:
    """Airfoil .dat (Selig or Lednicer) or plain x,y list -> one closed loop."""
    rows = []
    for ln in p.read_text(encoding="utf-8", errors="ignore").splitlines():
        parts = ln.replace(",", " ").replace(";", " ").split()
        if len(parts) < 2:
            continue
        try:
            rows.append([float(parts[0]), float(parts[1])])
        except ValueError:
            continue
    a = np.asarray(rows, dtype=float)
    if len(a) < 3:
        raise GeometryImportError(f"{p.name}: 좌표가 3개 미만입니다")
    if a[0, 0] > 1.5 and a[0, 1] > 1.5 and float(a[0, 0]).is_integer():   # Lednicer: first row = counts
        nu, nl = int(a[0, 0]), int(a[0, 1])
        up, lo = a[1:1 + nu], a[1 + nu:1 + nu + nl]
        a = np.concatenate([up[::-1], lo[1:]])
    return a


DXF_CURVES = ("LWPOLYLINE", "POLYLINE", "ARC", "SPLINE", "ELLIPSE", "CIRCLE")
SPLINE_CLOSED, SPLINE_PERIODIC = 1, 2      # DXF SPLINE flag bits (group code 70)
# entities that only explain a drawing: leaving them out loses no outline
DXF_NOTES = ("TEXT", "MTEXT", "ATTDEF", "ATTRIB", "DIMENSION", "ARC_DIMENSION", "LARGE_RADIAL_DIMENSION", "LEADER",
             "MULTILEADER", "MLEADER", "TOLERANCE", "POINT", "VIEWPORT", "IMAGE", "WIPEOUT", "ACAD_TABLE", "RTEXT",
             "ARCTEXT", "LIGHT", "SUN", "GEODATA", "OLE2FRAME", "PDFUNDERLAY", "DWFUNDERLAY", "DGNUNDERLAY", "XLINE", "RAY")
SHOWN, OFF, FROZEN = 0, 1, 2               # what a CAD program shows of a layer
ARC_PIECE_DEG = 90                         # circles/arcs/bulges: exact rational quadratic pieces of <= 90 deg
CHAIN_REL_TOL = 1e-6                       # end points of separate lines/arcs join within this x their size


def read_dxf(p: Path) -> dict:
    """Closed outlines (or 3D faces) from a DXF drawing, in file units.

    Every curve entity becomes exact curve parts (lines, rational quadratic arcs, B-spline spans as
    Bezier pieces; polylines cut at their vertices). With OpenCASCADE (OCP) the parts meet in the
    geometry kernel (physforge/geometry/dxf_occ.py: crossings, touching and overlapping curves are
    worked out on the exact curves); without it, or if the kernel cannot handle the drawing, the
    parts become polylines within flatten.CURVE_REL_TOL of the curves and the plane graph of
    ``_chain`` is used. Either way the outline of every connected drawing is its outer boundary and
    separate outlines combine by the even-odd rule (inner ones are holes). Block references (INSERT)
    are drawn where they are placed (_DxfReader); entities that cannot be read are named in a warning.
    """
    try:
        import ezdxf
    except ImportError as e:
        raise GeometryImportError("DXF 를 읽는 구성요소(ezdxf)가 설치되어 있지 않습니다") from e
    from ezdxf import path as ezpath
    from . import dxf_occ, flatten
    doc = ezdxf.readfile(str(p))
    reader = _DxfReader(ezpath, flatten, doc)
    try:
        parts, tris = reader.collect(doc.modelspace())
        if tris:
            out = _mesh(tris)
            if reader.messages():
                out["warnings"] = reader.messages()
            return out
        loops = dxf_occ.outlines(parts) if USE_KERNEL else None
        warnings = reader.messages() + (list(dxf_occ.WARNINGS) if USE_KERNEL else [])
        if loops is None:
            loops = _chain(_parts_to_edges(parts, flatten))
    except flatten.FlattenError as err:
        raise GeometryImportError(f"DXF: {err}") from err
    loops, merged = dxf_occ.merge_tiny(loops)
    warnings += [merged] if merged else []
    out = {"kind": "loops", "loops": loops}
    if warnings:
        out["warnings"] = warnings
    return out


USE_KERNEL = True       # use OpenCASCADE for DXF outlines when it is installed


class _DxfReader:
    """Curve parts and triangles of a DXF layout, block references included.

    The parts of a block are worked out once, in the block's own coordinates, and moved to every
    place it is inserted at. Moving, scaling (also differently in x and y), turning and mirroring are
    affine, and the affine image of a rational Bezier piece is the piece of the moved control points,
    so the curves stay exact (no arc is turned into something else on the way). A reference tilted
    out of the drawing plane needs heights: the entities below it are moved in space one by one
    (ezdxf), by the product of the references' matrices worked out here (ezdxf cannot hold a sheared
    nested reference and would misplace it), and then projected."""

    def __init__(self, ezpath, flatten, doc):
        self.ezpath, self.flatten = ezpath, flatten
        self.layers = {layer.dxf.name.lower(): FROZEN if layer.is_frozen() else OFF if layer.is_off() else SHOWN
                       for layer in doc.layers}
        self.blocks = {}                 # (block name, layer it is placed on if hidden) -> (parts, triangles)
        self.open = []                   # names of the blocks being read (a block may not hold itself)
        self.unread = {}                 # entity types left out (in order of appearance)
        self.hidden = {}                 # layers whose entities were left out
        self.notes = {}                  # other messages (in order of appearance)

    def messages(self) -> list:
        out = list(self.notes)
        if self.hidden:
            out.append("꺼지거나 동결된 레이어의 개체는 읽지 않았습니다: " + ", ".join(self.hidden)
                       + " (필요하면 레이어를 켜고 다시 저장하세요)")
        if self.unread:
            hatch = " (해칭은 경계선이 따로 그려져 있으면 괜찮습니다)" if {"HATCH", "MPOLYGON"} & set(self.unread) else ""
            out.append("읽을 수 없는 종류의 개체는 형상에서 빠졌습니다: " + ", ".join(self.unread) + hatch)
        return out

    def layer(self, e, outer) -> tuple:
        """(SHOWN, "") or (OFF or FROZEN, name) of the entity's layer; layer 0 inside a block is the
        layer of the reference (outer)."""
        name = str(e.dxf.get("layer", "0"))
        if outer is not None and name == "0":
            return outer
        state = self.layers.get(name.lower(), SHOWN)
        return state, name if state != SHOWN else ""

    def shown(self, entities, outer) -> list:
        """The entities a CAD program would show. A reference on a layer that is off still shows what
        its block has on other layers; one on a frozen layer shows nothing."""
        out = []
        for e in entities:
            t = e.dxftype()
            if t in DXF_NOTES or int(e.dxf.get("invisible", 0)):    # invisible: states of a dynamic block, ...
                continue
            state, name = self.layer(e, outer)
            if state == FROZEN or state == OFF and t != "INSERT":
                self.hidden[name] = True
                continue
            out.append(e)
        return out

    def collect(self, entities, within=None, outer=None):
        """(curve parts, triangles) of the entities, in their own coordinates, or moved by the
        matrix within (4x4, row vectors) when a reference around them is tilted. outer: the layer
        the block they belong to is placed on (see layer; None: not in a block)."""
        flatten = self.flatten
        parts, tris = [], []
        entities = self.shown(entities, outer)
        if within is not None:
            entities = self.moved(entities, within)
        for e in entities:
            t = e.dxftype()
            if t == "INSERT":
                more, faces = self.insert(e, within, outer)
                parts += more
                tris += faces
            elif t == "POLYLINE" and not e.is_2d_polyline:
                self.unread["3D POLYLINE"] = True
            elif t in DXF_CURVES:
                parts += _dxf_parts(e, self.ezpath, flatten, object())
            elif t == "LINE":
                a = np.array([e.dxf.start.x, e.dxf.start.y], float)
                b = np.array([e.dxf.end.x, e.dxf.end.y], float)
                if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
                    raise GeometryImportError("DXF: 선의 좌표가 숫자가 아닙니다")
                if flatten.dist(a, b) > 0.0:
                    parts.append(([(np.stack([np.zeros(2), b - a]), np.zeros(2), a)], object()))
            elif t == "3DFACE":
                v = [e.dxf.vtx0, e.dxf.vtx1, e.dxf.vtx2, e.dxf.vtx3]
                tris.append([tuple(v[0]), tuple(v[1]), tuple(v[2])])
                if tuple(v[3]) != tuple(v[2]):
                    tris.append([tuple(v[0]), tuple(v[2]), tuple(v[3])])
            elif t == "MESH":
                vs = np.asarray([tuple(v) for v in e.vertices], float)
                tris.extend(_faces_to_tris(vs, list(e.faces)).tolist())
            else:
                self.unread[t] = True
        return parts, tris

    def moved(self, entities, M) -> list:
        """The entities moved in space by M; block references as they are (insert() moves them)."""
        from ezdxf import transform
        from ezdxf.math import Matrix44
        placed = [e for e in entities if e.dxftype() == "INSERT"]
        plain = [e for e in entities if e.dxftype() != "INSERT"]
        log, copies = transform.copies(plain, Matrix44(np.asarray(M, float).ravel().tolist()))
        for entry in log:
            self.unread[entry.entity.dxftype()] = True
        return copies + placed

    def insert(self, e, within=None, outer=None):
        """(curve parts, triangles) of one block reference, in the coordinates it is placed in (moved
        by the matrix within, see collect)."""
        name = str(e.dxf.get("name", ""))
        layer = self.layer(e, outer)     # its block's layer 0 is this layer
        block = e.block()
        if block is None:
            self.notes[f"블록 '{name}' 의 내용이 파일에 없어 그 자리가 빠졌습니다 (외부 참조이면 원래 프로그램에서 "
                       "'결합(bind)' 한 뒤 다시 저장하세요)"] = True
            return [], []
        if name in self.open:
            self.notes[f"블록 '{name}' 이 자기 자신을 품고 있어 안쪽 것은 뺐습니다"] = True
            return [], []
        if len(block) == 0 and int(block.block.dxf.get("flags", 0)) & 4:
            self.notes[f"외부 참조 '{name}' 은 이 파일에 들어 있지 않아 빠졌습니다 (원래 프로그램에서 '결합(bind)' "
                       "한 뒤 다시 저장하세요)"] = True
            return [], []
        parts, tris = [], []
        for one in (e.multi_insert() if e.mcount > 1 else [e]):
            A = np.array(list(one.matrix44()), float).reshape(4, 4)[:3, :3]        # rows: images of x, y, z
            at = np.array(tuple(one.ocs().to_wcs(one.dxf.insert)), float)
            base = np.array(tuple(block.block.dxf.base_point), float)
            if not (np.all(np.isfinite(A)) and np.all(np.isfinite(at)) and np.all(np.isfinite(base))):
                raise GeometryImportError(f"DXF: 블록 '{name}' 의 위치나 배율이 숫자가 아닙니다")
            if within is not None or float(np.abs(A[2, :2]).max()) > 1e-12 * float(np.abs(A).max()):
                M = np.eye(4)                                       # tilted: height moves x and y
                M[:3, :3], M[3, :3] = A, at - base @ A
                self.open.append(name)
                try:
                    got = self.collect(block, M if within is None else M @ within, layer)
                finally:
                    self.open.pop()
                parts += got[0]
                tris += got[1]
                continue
            if (name, layer) not in self.blocks:
                self.open.append(name)
                try:
                    self.blocks[name, layer] = self.collect(block, outer=layer)
                finally:
                    self.open.pop()
            inner, faces = self.blocks[name, layer]
            if inner and A[0, 0] * A[1, 1] - A[0, 1] * A[1, 0] == 0.0:
                self.notes[f"블록 '{name}' 은 배율이 0 이라 납작해져서 빠졌습니다"] = True
            else:
                parts += _placed(inner, A[:2, :2], base[:2], at[:2])
            if faces:
                tris += ((np.asarray(faces, float) - base) @ A + at).tolist()
        return parts, tris


def _placed(parts, A, base, at) -> list:
    """The parts moved to x' = (x - base) A + at. Written out term by term: equal points of different
    pieces give equal results to the last bit, so vertices shared inside a polyline stay shared."""
    def turn(P):
        return np.stack([P[..., 0] * A[0, 0] + P[..., 1] * A[1, 0], P[..., 0] * A[0, 1] + P[..., 1] * A[1, 1]], axis=-1)

    fresh = {}                           # every placed copy of an entity is an entity of its own
    return [([(turn(E), L, turn(o - base) + at) for E, L, o in pieces], fresh.setdefault(id(ent), object()))
            for pieces, ent in parts]


def _parts_to_edges(parts, flatten):
    """Graph edges (points relative to origin, origin, entity, start germ, end germ, drawn straight) of
    curve parts. A shallow arc may be flat enough for two points, but it was not drawn straight."""
    out = []
    for pieces, ident in parts:
        straight = all(len(E) == 2 for E, _, _ in pieces)
        for d in flatten.flatten_parts(pieces):
            if len(d["poly"]) < 2 or d["start"] is None:
                continue
            out.append((d["poly"], d["org"], ident, d["start"], d["end"], straight))
    return out


def _closes(pieces, flatten) -> bool:
    """The part's first and last curve points coincide (flatten.GAP_REL x the size of its pieces)."""
    E0, _, o0 = pieces[0]
    E1, _, o1 = pieces[-1]
    hull = np.concatenate([E + (o - o0) for E, _, o in pieces])
    return flatten.same_point(E0[0], E1[-1] + (o1 - o0), _size(hull))


def _angle(d) -> float:
    th = float(np.arctan2(d[1], d[0]))
    return th - 2.0 * np.pi if th >= np.pi - 1e-12 else th


def _size(P) -> float:
    from .flatten import dist
    P = np.asarray(P, float)
    return dist(P.max(0), P.min(0)) if len(P) else 0.0


def _entity_origin(e):
    """A point of the entity taken from the file (world x, y), or None."""
    t = e.dxftype()
    try:
        if t == "LWPOLYLINE":
            x, y = e.get_points("xy")[0]
            q = e.ocs().to_wcs((x, y, e.dxf.elevation))
        elif t == "POLYLINE":
            v = e.vertices[0].dxf.location
            q = e.ocs().to_wcs((v.x, v.y, e.dxf.elevation.z))
        elif t in ("CIRCLE", "ARC"):
            q = e.ocs().to_wcs(e.dxf.center)
        elif t == "ELLIPSE":
            q = e.dxf.center
        elif t == "SPLINE":
            q = (list(e.fit_points) or list(e.control_points))[0]
        else:
            return None
        o = np.array([q[0], q[1]], float)
        return o if np.all(np.isfinite(o)) else None
    except Exception:
        return None


def _entity_size(e) -> float:
    """Rough size of a (moved) curve entity from its own data, for choosing a scale."""
    t = e.dxftype()
    if t in ("CIRCLE", "ARC"):
        return abs(float(e.dxf.radius))
    if t == "ELLIPSE":
        m = e.dxf.major_axis
        return float(np.hypot(np.hypot(m[0], m[1]), m[2]))
    if t == "LWPOLYLINE":
        P = np.asarray([(x, y) for x, y in e.get_points("xy")], float)
    elif t == "POLYLINE":
        P = np.asarray([(v.dxf.location.x, v.dxf.location.y) for v in e.vertices], float)
    elif t == "SPLINE":
        P = np.asarray([tuple(v)[:2] for v in (list(e.fit_points) or list(e.control_points))], float)
    else:
        return 0.0
    if len(P) == 0:
        return 0.0
    return float(np.abs(P - P[0]).max())


def _comes_round(pts, flatten) -> bool:
    return len(pts) > 3 and flatten.same_point(pts[0], pts[-1], _size(pts))


def _dxf_parts(e, ezpath, flatten, ident):
    """Curve parts [(pieces [(E, log-weights, origin)], entity)] of one DXF curve entity.

    Circles, arcs, ellipses and polyline bulges are built here as rational quadratic Bezier pieces
    of at most 90 degrees, which represent them exactly (Piegl & Tiller, The NURBS Book, ch. 7), in
    coordinates relative to a point of the entity; SPLINEs with control points are evaluated as
    stored; only fit-point SPLINEs go through ezdxf's interpolation."""
    t = e.dxftype()
    if t == "SPLINE" and len(e.control_points) > int(e.dxf.degree) >= 1:
        return _spline_parts(e, flatten, ident)
    if t in ("CIRCLE", "ARC", "ELLIPSE"):
        built = _conic_pieces(e)
        if built is None:
            return []
        pieces, org = built
        return [([(E, L, org) for E, L, _ in pieces], ident)]
    if t in ("LWPOLYLINE", "POLYLINE"):
        return _polyline_parts(e, ident)
    return _fit_spline_parts(e, ezpath, flatten, ident)


def _xy(v) -> np.ndarray:
    return np.array([float(v[0]), float(v[1])])


def _conic_pieces(e):
    """(pieces relative to the centre, centre) of a CIRCLE, ARC or ELLIPSE; None if empty."""
    from ezdxf.math import OCS
    t = e.dxftype()
    zero = np.zeros(2)
    if t == "ELLIPSE":
        ext = np.asarray(tuple(e.dxf.extrusion), float)
        ext = ext / float(np.hypot(np.hypot(ext[0], ext[1]), ext[2]))
        maj = np.asarray(tuple(e.dxf.major_axis), float)
        mnr = np.cross(ext, maj) * float(e.dxf.ratio)          # |ext| = 1, ext perpendicular to maj
        M, N = maj[:2], mnr[:2]
        org = _xy(e.dxf.center)
        a0, a1 = float(e.dxf.start_param), float(e.dxf.end_param)
    else:
        ocs = OCS(e.dxf.extrusion)
        r = abs(float(e.dxf.radius))
        M = _xy(ocs.ux) * r
        N = _xy(ocs.uy) * r
        org = _xy(ocs.to_wcs(e.dxf.center))
        if t == "CIRCLE":
            a0, a1 = 0.0, 2.0 * np.pi
        else:
            a0, a1 = np.radians(float(e.dxf.start_angle)), np.radians(float(e.dxf.end_angle))
    if not (np.isfinite(a0) and np.isfinite(a1)):
        raise GeometryImportError("DXF: 원·호·타원의 값이 숫자가 아닙니다")
    full = t == "CIRCLE" or (t == "ELLIPSE" and abs(abs(a1 - a0) - 2 * np.pi) < 1e-12)
    if not full:
        a1 = a0 + (a1 - a0) % (2.0 * np.pi)
        if a1 == a0:
            return None
    else:
        a1 = a0 + 2.0 * np.pi
    if not (np.all(np.isfinite(M)) and np.all(np.isfinite(N)) and np.all(np.isfinite(org))
            and np.isfinite(a0) and np.isfinite(a1)):
        raise GeometryImportError("DXF: 원·호·타원의 값이 숫자가 아닙니다")
    if max(float(np.abs(M).max()), float(np.abs(N).max())) == 0.0:
        return None
    n = max(1, int(np.ceil((a1 - a0) / (np.pi / 2) - 1e-9)))
    h = (a1 - a0) / n / 2.0
    pieces = []
    for i in range(n):
        a = a0 + 2.0 * h * i
        b = a1 if i == n - 1 else a + 2.0 * h
        m = 0.5 * (a + b)
        P0 = M * np.cos(a) + N * np.sin(a)
        P2 = M * np.cos(b) + N * np.sin(b)
        P1 = (M * np.cos(m) + N * np.sin(m)) / np.cos(h)
        pieces.append((np.array([P0, P1, P2]), np.log([1.0, np.cos(h), 1.0]), zero))
    return pieces, org


TAN_PI_8 = 0.41421356237309503     # tan(22.5 deg): bulge of a 90 deg arc


def _bulge_pieces(A, B, b, out):
    """Rational quadratic pieces of the circular arc from A to B with DXF bulge b = tan(angle/4)
    (+ = counter-clockwise), worked out from b itself (no angle, so huge bulges keep their size)."""
    d = B - A
    L = float(np.hypot(d[0], d[1]))
    if L == 0.0:
        return
    if b == 0.0:
        out.append((np.array([A, B]), np.zeros(2)))
        return
    nl = np.array([-d[1], d[0]]) / L                       # left of the chord
    if abs(b) > TAN_PI_8:                                  # more than 90 deg: split at the arc's midpoint
        mid = 0.5 * (A + B) - nl * (0.5 * L * b)           # sagitta = (chord / 2) x bulge
        half = b / (1.0 + float(np.hypot(1.0, b)))         # tan(angle/8)
        _bulge_pieces(A, mid, half, out)
        _bulge_pieces(mid, B, half, out)
        return
    b2 = b * b
    P1 = 0.5 * (A + B) - nl * (0.5 * L * (2.0 * b / (1.0 - b2)))   # tan(angle/2) = 2b/(1-b^2)
    out.append((np.array([A, P1, B]), np.log([1.0, (1.0 - b2) / (1.0 + b2), 1.0])))  # cos(angle/2)


def _polyline_parts(e, ident):
    """Parts of a 2D LWPOLYLINE / POLYLINE, one per segment (cut at every vertex, so a segment it
    shares with other entities is the same edge of the graph), relative to its first vertex."""
    from ezdxf.math import OCS
    t = e.dxftype()
    if t == "LWPOLYLINE":
        rows = [(float(x), float(y), float(b)) for x, y, b in e.get_points("xyb")]
        elev = float(e.dxf.elevation)
        closed = bool(e.closed)
    else:
        rows = [(float(v.dxf.location.x), float(v.dxf.location.y), float(v.dxf.get("bulge", 0.0)))
                for v in e.vertices if not int(v.dxf.get("flags", 0)) & 16]   # skip spline frame points
        elev = float(e.dxf.elevation.z)
        closed = bool(e.is_closed)
    if len(rows) < 2:
        return []
    V = np.array([(x, y) for x, y, _ in rows])
    bul = [b for _, _, b in rows]
    if not np.all(np.isfinite(V)) or not np.all(np.isfinite(bul)):
        raise GeometryImportError("DXF: 폴리선 좌표나 bulge 값이 숫자가 아닙니다")
    ocs = OCS(e.dxf.extrusion)
    org = _xy(ocs.to_wcs((V[0, 0], V[0, 1], elev)))
    rot = np.stack([_xy(ocs.ux), _xy(ocs.uy)]) if ocs.transform else None   # OCS (x, y) -> world (x, y)
    loc = V - V[0]
    if rot is not None:
        loc = loc @ rot
    out = []
    count = len(rows) if closed else len(rows) - 1
    for i in range(count):
        j = (i + 1) % len(rows)
        if not (np.hypot(*(loc[j] - loc[i])) > 0.0):
            continue
        if bul[i] == 0.0:
            out.append(([(np.stack([loc[i], loc[j]]), np.zeros(2), org)], ident))
            continue
        segs = []
        # the arc is worked out in OCS (where the bulge is defined), then turned like the vertices
        _bulge_pieces(V[i] - V[0], V[j] - V[0], bul[i], segs)
        pieces = [((E @ rot if rot is not None else E).copy(), L, org) for E, L in segs]
        if pieces:                         # the ends must be the very vertices the neighbours use
            pieces[0][0][0] = loc[i]
            pieces[-1][0][-1] = loc[j]
            out.append((pieces, ident))
    return out


def _fit_spline_parts(e, ezpath, flatten, ident):
    """Parts of a SPLINE given only by fit points: ezdxf's interpolation, moved to its first fit
    point and scaled by a power of two first. Flagged closed but not coming round: closed by a line."""
    org = _entity_origin(e)
    pth = None
    scale = 1.0
    if org is not None:
        try:
            ee = e.copy()
            ee.translate(-org[0], -org[1], 0.0)
            size = _entity_size(ee)
            if size > 0.0 and np.isfinite(size):
                e2 = int(np.frexp(size)[1]) - 1
                scale = float(np.ldexp(1.0, e2))
                while e2 != 0:           # in steps of at most 2^200 (ezdxf squares direction vectors)
                    step = max(-200, min(200, e2))
                    ee.scale_uniform(float(np.ldexp(1.0, -step)))
                    e2 -= step
            pth = ezpath.make_path(ee)
        except Exception:
            pth = None
            scale = 1.0
    if pth is None:
        org = np.zeros(2)
        pth = ezpath.make_path(e)
    if len(pth) == 0:
        return []
    marked = bool(int(e.dxf.get("flags", 0)) & (SPLINE_CLOSED | SPLINE_PERIODIC))
    out = []
    for sub in flatten.path_pieces(pth):
        pieces = [(E * scale, L, org) for E, L, _ in sub]
        if not pieces:
            continue
        out.append((pieces, ident))
        if marked and len(flatten.path_pieces(pth)) == 1 and not _closes(pieces, flatten):
            a, b = pieces[-1][0][-1], pieces[0][0][0]
            if flatten.dist(a, b) > 0.0:
                out.append(([(np.stack([a, b]), np.zeros(2), org)], ident))
    return out


def _spline_parts(e, flatten, ident):
    """Parts of a SPLINE with control points.

    Evaluated exactly as stored (knots, weights, degree) on its valid range; a knot of multiplicity
    degree+1 inside it breaks the curve into separate parts. A spline flagged closed or periodic
    whose stored form does not close is taken as periodic: control points wrapped by the degree,
    uniform knots."""
    flags = int(e.dxf.get("flags", 0))
    marked = bool(flags & (SPLINE_CLOSED | SPLINE_PERIODIC))
    k = int(e.dxf.degree)
    c = np.asarray([tuple(v) for v in e.control_points], float)[:, :2]
    ws = np.asarray(list(e.weights), float) if len(e.weights) == len(c) else np.ones(len(c))
    if np.any(~np.isfinite(ws)) or np.any(ws <= 0) or not np.all(np.isfinite(c)):
        raise GeometryImportError("DXF: 스플라인 가중치가 0 이하이거나 좌표·가중치가 숫자가 아닙니다")
    knots = np.asarray(list(e.knots), float)
    size_c = _size(c - c[0])

    def runs(t, cc, ww):
        pieces, breaks = flatten.bspline_beziers(t, cc, ww, k)
        cut = sorted({b for b in breaks if 0 < b < len(pieces)})
        return [(pieces[a:b], ident) for a, b in zip([0] + cut, cut + [len(pieces)]) if pieces[a:b]]

    if (len(knots) == len(c) + k + 1 and np.all(np.isfinite(knots)) and np.all(np.diff(knots) >= 0)
            and knots[len(c)] > knots[k]):
        stored = runs(knots, c, ws)                                    # the curve as stored
        if len(stored) != 1 or not marked or _closes(stored[0][0], flatten):
            return stored

    def same(i, j):
        return all(flatten.same_point(c[a] - c[b], np.zeros(2), size_c) for a, b in zip(i, j))

    if len(c) > 2 * k and same(range(len(c) - k, len(c)), range(k)):     # already wrapped
        cw, ww = c, ws
    else:
        if same([len(c) - 1], [0]):
            c, ws = c[:-1], ws[:-1]
        cw = np.concatenate([c, c[:k]])
        ww = np.concatenate([ws, ws[:k]])
    return runs(np.arange(len(cw) + k + 1, dtype=float), cw, ww)


def _chain(segs, rel_tol=CHAIN_REL_TOL) -> list:
    """Closed outlines from open pieces (graph edges of _parts_to_edges), in any order.

    The pieces form a graph: their ends are grouped into nodes, pieces are edges. Bridges (edges
    whose removal splits the graph: construction lines, tails, a line joining an outline to a hole)
    are taken away; for every connected group that is left, the OUTER boundary of the drawing it
    makes is one outline (lines inside it - diagonals, shared edges, duplicates - only divide the
    same solid). Outlines then combine by the even-odd rule, so separate loops inside one another
    are holes. The outer boundary is found by walking the faces of the plane graph with the edges
    at every node ordered by angle.

    Ends of one entity (a polyline drawn back to its start, parts of a broken spline) meet only
    where they coincide (flatten.GAP_REL x their size). Ends of two different entities meet when
    closer than rel_tol x the larger piece, or than 4 units in the last place of their coordinates:
    each entity's ends are stored (or computed from its centre and radius) rounded where they lie.
    Distances come from differences of origins and of local points.
    """
    from .flatten import GAP_REL, dist
    items = [(np.asarray(q, float), np.asarray(o, float), ent, g0, g1, straight)
             for q, o, ent, g0, g1, straight in segs if len(q) >= 2]
    n = len(items)
    if n == 0:
        return []
    sizes = [_size(it[0]) for it in items]
    loc = [items[i // 2][0][0 if i % 2 == 0 else -1] for i in range(2 * n)]       # end points, local
    approx = np.array([loc[i] + items[i // 2][1] for i in range(2 * n)])            # for the search only

    def ulp(i):
        return float(np.spacing(float(np.abs(approx[i]).max()))) if np.all(np.isfinite(approx[i])) else np.inf

    def tol(i, j):
        a, b = i // 2, j // 2
        if items[a][2] is items[b][2]:
            return GAP_REL * max(sizes[a], sizes[b])
        return max(rel_tol * max(sizes[a], sizes[b]), 4.0 * max(ulp(i), ulp(j)))

    def gap(i, j):
        a, b = i // 2, j // 2
        return dist(loc[i] + (items[a][1] - items[b][1]), loc[j])

    parent = list(range(2 * n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    if np.all(np.isfinite(approx)):
        from scipy.spatial import cKDTree
        tree = cKDTree(approx)
        for i in range(2 * n):
            r = max(rel_tol * sizes[i // 2], 4.0 * ulp(i)) + 8.0 * ulp(i)
            for j in tree.query_ball_point(approx[i], r, p=np.inf):   # max-norm: no squares, a superset
                if j != i and find(i) != find(j) and gap(i, j) <= tol(i, j):
                    parent[find(i)] = find(j)
    else:                                # coordinates near the float limit: compare every pair
        for i in range(2 * n):
            for j in range(i + 1, 2 * n):
                if find(i) != find(j) and gap(i, j) <= tol(i, j):
                    parent[find(i)] = find(j)
    ends = {k: (find(2 * k), find(2 * k + 1)) for k in range(n)
            if not (find(2 * k) == find(2 * k + 1) and len(items[k][0]) < 4)}   # too short to close on itself
    reps = {}
    for i in range(2 * n):                 # one end point stands for its node: (local point, origin)
        reps.setdefault(find(i), (loc[i], items[i // 2][1]))
    items, ends = _split_and_merge(items, ends, reps)

    keep = set(ends) - _bridges(ends)
    loops = []
    for group in _groups(keep, ends):
        lp = _outer_boundary(group, ends, items)
        if lp is not None:
            loops.append(lp)
    return loops


def _germ_at(P_prev, P, P_next):
    """Approximate germ (angle, curvature) at an inner polyline point, going from P_prev to P_next:
    direction of the central difference, Menger curvature of the three points."""
    from .flatten import dist
    d = P_next - P_prev
    if not dist(P_next, P_prev) > 0.0:
        return None
    a, b = P - P_prev, P_next - P
    la, lb, lc = dist(P, P_prev), dist(P_next, P), dist(P_next, P_prev)
    kappa = 0.0
    if la > 0.0 and lb > 0.0:
        kappa = 2.0 * float(a[0] * b[1] - a[1] * b[0]) / (la * lb * lc)
    return _angle(d), kappa


def _split_and_merge(items, ends, reps):
    """Make the graph a proper plane drawing before its faces are walked.

    1. An edge is cut where a node of the graph lies on it (the end of another line or arc touching
       it, or the end of a shorter copy of it): within 2 x flatten.CURVE_REL_TOL x its size, the
       distance the polyline may be from its curve; a straight edge is what was drawn, so within
       CHAIN_REL_TOL x its size there (as for joining ends). The cut point is the node itself.
    2. Edges between the same two nodes that lie on each other (within 4 x CURVE_REL_TOL x their
       size) are one edge: duplicates, the same curve drawn as a polyline bulge and as an ARC, ...
       The merged edge keeps exact end directions wherever one of its copies has them.
    """
    from .flatten import CURVE_REL_TOL, dist
    nodes = list(reps)
    node_abs = np.array([reps[r][0] + reps[r][1] for r in nodes])          # for the search only
    finite = np.all(np.isfinite(node_abs), axis=1)
    tree = None
    if finite.all() and len(nodes) > 64:
        from scipy.spatial import cKDTree
        tree = cKDTree(node_abs)

    def near(P, q):
        """(segment index, parameter, distance) of the point of polyline q nearest to P (worked out
        with q and P scaled by one power of two, so no product overflows or underflows)."""
        ext = max(float(np.abs(q - q[0]).max()), float(np.abs(P - q[0]).max()))
        if not np.isfinite(ext):
            return 0, 0.0, np.inf
        unit = float(np.ldexp(1.0, int(np.frexp(ext)[1]))) if ext > 0.0 else 1.0
        q, P = (q - q[0]) / unit, (P - q[0]) / unit
        A, B = q[:-1], q[1:]
        d = B - A
        L2 = (d * d).sum(1)
        t = np.where(L2 > 0, ((P - A) * d).sum(1) / np.where(L2 > 0, L2, 1.0), 0.0)
        t = np.clip(t, 0.0, 1.0)
        X = A + t[:, None] * d
        dd = np.hypot(X[:, 0] - P[0], X[:, 1] - P[1])
        i = int(np.argmin(dd))
        return i, float(t[i]), float(dd[i]) * unit

    pieces = []                       # (points, origin, entity, germ0, germ1, exact0, exact1, u, v)
    for k, (u, v) in ends.items():
        q, o, ent, g0, g1, straight = items[k]
        size = _size(q)
        mag = float(np.abs(q).max()) + float(np.abs(o).max())
        tolk = (CHAIN_REL_TOL if straight else 2.0 * CURVE_REL_TOL) * size + 8.0 * float(np.spacing(mag))
        lo, hi = q.min(0) + o - tolk, q.max(0) + o + tolk
        if tree is not None and np.all(np.isfinite(lo)) and np.all(np.isfinite(hi)):
            mid = 0.5 * (lo + hi)                                              # the box as a max-norm ball
            near_ids = tree.query_ball_point(mid, float((0.5 * (hi - lo)).max()) * (1 + 1e-12), p=np.inf)
            cand = [i_ for i_ in near_ids if np.all(node_abs[i_] >= lo) and np.all(node_abs[i_] <= hi)]
        else:
            cand = np.flatnonzero(finite & np.all(node_abs >= lo, axis=1) & np.all(node_abs <= hi, axis=1))
        cuts = []
        for idx in cand:
            r = nodes[idx]
            if r == u or r == v:
                continue
            P = reps[r][0] + (reps[r][1] - o)                                 # the node in this frame
            i, t, dd = near(P, q)
            if not dd <= tolk or (i == 0 and t == 0.0) or (i == len(q) - 2 and t == 1.0):
                continue
            if t == 1.0:
                i, t = i + 1, 0.0
            cuts.append((i + t, i, t, r, P))
        if not cuts:
            pieces.append((q, o, ent, g0, g1, True, True, u, v))
            continue
        cuts.sort(key=lambda c_: c_[0])
        cur, node, germ, exact, j = [q[0]], u, g0, True, 1
        for _, i, t, r, P in cuts:
            upto = i + 1 if t > 0.0 else i                                     # vertices before the cut
            cur += [q[m] for m in range(j, upto)]
            prev, nxt = cur[-1], q[i + 1]
            cur.append(P)
            if len(cur) >= 2 and dist(cur[0], cur[-1]) + dist(cur[-2], cur[-1]) > 0.0:
                fwd = _germ_at(prev, P, nxt)
                back = None if fwd is None else (_angle(prev - nxt), -fwd[1])
                pieces.append((np.array(cur), o, ent, germ, back, exact, False, node, r))
                germ, exact = fwd, False
            cur, node, j = [P], r, i + 1
        cur += [q[m] for m in range(j, len(q))]
        if len(cur) >= 2:
            pieces.append((np.array(cur), o, ent, germ, g1, exact, True, node, v))

    by_pair = {}
    for idx, pc in enumerate(pieces):
        by_pair.setdefault((min(pc[7], pc[8]), max(pc[7], pc[8])), []).append(idx)
    out_items, out_ends = [], {}
    for _key, members in by_pair.items():
        reps_here = []                     # [list of fields of the kept edge]
        for m in members:
            q, o, ent, g0, g1, e0, e1, u, v = pieces[m]
            size = _size(q)
            for kept in reps_here:
                qk, ok = kept[0], kept[1]
                q_here = q + (o - ok)
                tolc = 4.0 * CURVE_REL_TOL * max(size, _size(qk)) \
                    + 8.0 * float(np.spacing(float(np.abs(qk).max()) + float(np.abs(ok).max())))
                if len(q_here) >= 2 and len(qk) >= 2 and \
                        max(near(P, qk)[2] for P in q_here) <= tolc and max(near(P, q_here)[2] for P in qk) <= tolc:
                    same_way = (u == kept[7]) if u != v else (
                        g0 is not None and kept[3] is not None and abs(g0[0] - kept[3][0]) < 0.1)
                    a0, a1, x0, x1 = (g0, g1, e0, e1) if same_way else (g1, g0, e1, e0)
                    if not kept[5] and x0:
                        kept[3], kept[5] = a0, True
                    if not kept[6] and x1:
                        kept[4], kept[6] = a1, True
                    break
            else:
                reps_here.append([q, o, ent, g0, g1, e0, e1, u, v])
        for kept in reps_here:
            out_ends[len(out_items)] = (kept[7], kept[8])
            out_items.append(tuple(kept[:5]))
    return out_items, out_ends


def _bridges(ends) -> set:
    """Edges whose removal disconnects their part of the multigraph (Tarjan, iterative)."""
    adj = {}
    for k, (u, v) in ends.items():
        adj.setdefault(u, []).append((k, v))
        adj.setdefault(v, []).append((k, u))
    disc, low, out = {}, {}, set()
    timer = 0
    for root in adj:
        if root in disc:
            continue
        disc[root] = low[root] = timer
        timer += 1
        stack = [(root, None, iter(adj[root]))]
        while stack:
            v, pe, it = stack[-1]
            for k, w in it:
                if k == pe:
                    continue
                if w not in disc:
                    disc[w] = low[w] = timer
                    timer += 1
                    stack.append((w, k, iter(adj[w])))
                    break
                low[v] = min(low[v], disc[w])
            else:
                stack.pop()
                if stack:
                    u = stack[-1][0]
                    low[u] = min(low[u], low[v])
                    if low[v] > disc[u]:
                        out.add(pe)
    return out


def _groups(keep, ends) -> list:
    """Connected groups (lists of edge indices, in input order) of the kept edges."""
    parent = {}

    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for k in keep:
        u, v = ends[k]
        parent[find(u)] = find(v)
    groups = {}
    for k in sorted(keep):
        groups.setdefault(find(ends[k][0]), []).append(k)
    return list(groups.values())


def _germ_order(x, y, angle_tol=1e-9) -> int:
    """Counter-clockwise order of two edges leaving one node: by direction; for the same direction
    (tangent curves, within angle_tol) the one curving more to the left comes later; coinciding edges
    by a tie key that is opposite at their two ends."""
    if abs(x[0] - y[0]) > angle_tol:
        return -1 if x[0] < y[0] else 1
    if abs(x[1] - y[1]) > 1e-9 * max(abs(x[1]), abs(y[1])):              # curvatures equal within rounding
        return -1 if x[1] < y[1] else 1
    return (x[2] > y[2]) - (x[2] < y[2])


def _outer_boundary(group, ends, items, angle_tol=1e-9):
    """Points (absolute) of the outer boundary of one connected group of edges, or None."""
    from functools import cmp_to_key
    org = items[group[0]][1]
    frame = {k: items[k][0] + (items[k][1] - org) for k in group}   # every edge in one frame

    def oriented(k, d):
        return frame[k] if d > 0 else frame[k][::-1]

    out = {}
    for k in group:
        u, v = ends[k]
        for d, node, g in ((1, u, items[k][3]), (-1, v, items[k][4])):
            if g is not None:
                out.setdefault(node, []).append((g[0], g[1], (k + 1) * d, k, d))
    for node in out:
        out[node].sort(key=cmp_to_key(lambda x, y: _germ_order(x, y, angle_tol)))
    pos = {(k, d): (node, i) for node, lst in out.items() for i, (_, _, _, k, d) in enumerate(lst)}
    allpts = np.concatenate([frame[k] for k in group])
    ext = float(np.abs(allpts - allpts[0]).max())
    if ext == 0.0:
        return None
    unit = float(np.ldexp(1.0, int(np.frexp(ext)[1])))     # one exact scale for every face of the group
    seen = set()
    best, best_area = None, 0.0
    for start in list(pos):
        if start in seen:
            continue
        face, h = [], start
        while h not in seen:
            seen.add(h)
            face.append(h)
            k, d = h
            twin = (k, -d)
            if twin not in pos:
                break
            node, i = pos[twin]
            lst = out[node]
            _, _, _, k2, d2 = lst[(i - 1) % len(lst)]      # next edge clockwise from where we came in
            h = (k2, d2)
        pts = np.concatenate([oriented(k, d)[:-1] for k, d in face])
        if len(pts) < 3:
            continue
        P = (pts - allpts[0]) / unit
        area = 0.5 * float(np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1)))
        if area < best_area:             # the outer face runs clockwise: the most negative area
            best, best_area = pts, area
    if best is None:
        return None
    return best + org


ODA_CANDIDATES = [
    Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "ODA",
    Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "ODA",
]


def find_oda() -> Path | None:
    for base in ODA_CANDIDATES:
        if base.is_dir():
            hits = sorted(base.glob("ODAFileConverter*/ODAFileConverter.exe"))
            if hits:
                return hits[-1]
    return None


def dwg_to_dxf(p: Path) -> Path:
    oda = find_oda()
    if oda is None:
        raise GeometryImportError("DWG 는 AutoCAD 전용 형식입니다. 무료 'ODA File Converter' 를 설치하면 자동으로 "
                                  "변환해 읽고, 아니면 AutoCAD 에서 DXF 로 저장한 뒤 가져오세요.")
    out = Path(tempfile.mkdtemp(prefix="physforge_dwg_"))
    subprocess.run([str(oda), str(p.parent), str(out), "ACAD2018", "DXF", "0", "1", p.name],
                   check=False, timeout=300, capture_output=True)
    dxf = out / (p.stem + ".dxf")
    if not dxf.exists():
        raise GeometryImportError(f"{p.name}: DWG 를 DXF 로 바꾸지 못했습니다")
    return dxf
