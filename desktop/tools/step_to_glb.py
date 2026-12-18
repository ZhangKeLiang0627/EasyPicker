#!/usr/bin/env python3
"""Convert structure/easypicker-shell-2808.step into the digital-twin GLB used by the host app.

Only mechanical parts are exported; the EasyPicker main PCB assembly (board + components +
silkscreen) is skipped, as is the 2804 motor (this product uses the 2808 motor). For the
RGB-Ring assembly only the two outer shell / diffuser solids are kept (the PCB and its
SMD parts are dropped); the 24 LEDs are represented in the host app from telemetry.
Parts are merged into five animated nodes:
  body   - housing, 2808 motor, guide rail, bearings, fasteners ...
  gripL  - left finger + carrier + MGN7 slider + rack + its screws
  gripR  - right finger + carrier + MGN7 slider + rack + its screws
  gear   - 0.8 module 18T pinion
  ring   - RGB-Ring outer shell (static; LEDs driven by telemetry frame 0x04)

Geometry stays in millimetres. The CAD frame is Z-up; glTF output is Y-up via
(x, y, z) -> (x, z, -y). Vertices are baked in assembly coordinates so every
node sits at the origin and can be driven by node.position / node.rotation:
  gripL.x = +(1 - opening) * gripTravel   gripR.x = -(1 - opening) * gripTravel
  gear.rotation.y = -(1 - opening) * gripTravel / pinionPitchRadius

Requires: pip install cadquery-ocp numpy
Usage: python desktop/tools/step_to_glb.py [step_path] [out_glb]
"""

from __future__ import annotations

import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.collections import Sequence_TDF_Label
from OCP.STEPCAFControl import STEPCAFControl_Reader

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_STEP = REPO_ROOT / "structure" / "easypicker-shell-2808.step"
DEFAULT_OUT = REPO_ROOT / "desktop" / "public" / "assets" / "easypicker.glb"

# Measured from the assembly: inner faces of the two fin-ray fingers sit at x = +/-24.1 mm
# in the fully open pose; the pinion has 0.8 module / 18 teeth -> pitch radius 7.2 mm.
GRIP_TRAVEL_MM = 24.1
PINION_PITCH_RADIUS_MM = 7.2

MESH_LINEAR_DEFLECTION_MM = 0.05
MESH_ANGULAR_DEFLECTION_RAD = 0.35

GRIP_PREFIXES = (
    "夹爪齿条",
    "夹爪MGN7滑块座",
    "鳍条夹爪配MGN7",
    "MGN7C-滑块",
    "内六角沉头螺钉M2.5×8",
)
SKIP_PREFIXES = (
    "EasyPicker-v1.1",  # main PCB assembly (EasyEDA silk + components)
    "2804",             # 2804 motor variant; this shell uses the 2808 motor
)

# The RGB-Ring STEP component is a compound of PCB (43.97 mm) + SMD parts + two large
# shell/diffuser solids (>= 45.9 mm across). Only those two solids are exported.
RGB_RING_PREFIX = "RGB-Ring"
RGB_RING_SHELL_MIN_MM = 45.0


def srgb_to_linear(c: float) -> float:
    """glTF COLOR_0 is linear; the palette below is authored in sRGB."""
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def part_color(name: str) -> tuple[float, float, float]:
    """Stylised palette keyed on Chinese part names, authored in sRGB."""
    if "鳍条夹爪" in name:
        return (0.98, 0.52, 0.14)
    if "齿条" in name or "滑块座" in name:
        return (0.86, 0.44, 0.12)
    if "齿轮" in name:
        return (0.80, 0.62, 0.24)
    if "MGN7" in name or "导轨" in name or "法兰" in name:
        return (0.58, 0.61, 0.66)
    if "螺钉" in name or "螺丝" in name:
        return (0.72, 0.74, 0.78)
    if "电机" in name or "线圈" in name or "磁" in name:
        return (0.30, 0.32, 0.36)
    if "shell" in name or name.startswith("=>"):
        return (0.20, 0.22, 0.26)
    return (0.45, 0.48, 0.52)


def read_name(label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ""


def read_bbox(shape) -> tuple[float, float, float, float, float, float] | None:
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    if box.IsVoid():
        return None
    lo, hi = box.CornerMin(), box.CornerMax()
    return (lo.X(), lo.Y(), lo.Z(), hi.X(), hi.Y(), hi.Z())


def trsf_matrix(location) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    if location.IsIdentity():
        return mat
    trsf = location.Transformation()
    for row in range(1, 4):
        for col in range(1, 5):
            mat[row - 1, col - 1] = trsf.Value(row, col)
    return mat


def mesh_part(name: str, shape) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (positions, normals, triangles) of a located shape, in CAD millimetres."""
    BRepMesh_IncrementalMesh(shape, MESH_LINEAR_DEFLECTION_MM, False, MESH_ANGULAR_DEFLECTION_RAD, True)
    points: list[np.ndarray] = []
    normals: list[np.ndarray] = []
    faces: list[np.ndarray] = []
    base = 0
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        loc = face.Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        exp.Next()
        if tri is None:
            continue
        n_nodes = tri.NbNodes()
        n_tris = tri.NbTriangles()
        if n_nodes == 0 or n_tris == 0:
            continue
        mat = trsf_matrix(loc)
        rot = mat[:3, :3]
        # Nodes
        if loc.IsIdentity():
            pts = np.array([tri.Node(i).Coord() for i in range(1, n_nodes + 1)], dtype=np.float64)
        else:
            pts = np.array([tri.Node(i).Coord() for i in range(1, n_nodes + 1)], dtype=np.float64)
            pts = pts @ rot.T + mat[:3, 3]
        # Triangles (1-based to 0-based); flip winding on reversed faces
        idx = np.empty((n_tris, 3), dtype=np.int32)
        reversed_face = face.Orientation() == TopAbs_REVERSED
        for i in range(1, n_tris + 1):
            a, b, c = tri.Triangle(i).Get()
            if reversed_face:
                idx[i - 1] = (a - 1, c - 1, b - 1)
            else:
                idx[i - 1] = (a - 1, b - 1, c - 1)
        # Smooth vertex normals from OCCT; fall back to computed face normals
        if not tri.HasNormals():
            tri.ComputeNormals()
        if tri.HasNormals():
            if loc.IsIdentity():
                nrm = np.array([tri.Normal(i).Coord() for i in range(1, n_nodes + 1)], dtype=np.float64)
            else:
                nrm = np.array([tri.Normal(i).Coord() for i in range(1, n_nodes + 1)], dtype=np.float64)
                nrm = nrm @ rot.T
        else:
            nrm = np.zeros_like(pts)
            for i in range(n_tris):
                a, b, c = idx[i]
                fn = np.cross(pts[b] - pts[a], pts[c] - pts[a])
                nrm[a] += fn
                nrm[b] += fn
                nrm[c] += fn
        length = np.linalg.norm(nrm, axis=1, keepdims=True)
        nrm = np.divide(nrm, np.where(length > 1e-12, length, 1.0))
        points.append(pts)
        normals.append(nrm)
        faces.append(idx + base)
        base += n_nodes
    if not points:
        return (np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int32))
    return (np.concatenate(points), np.concatenate(normals), np.concatenate(faces))


def mesh_rgb_ring_shell(name: str, shape) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Mesh only the large outer shell/diffuser solids of the RGB-Ring compound."""
    pos_list: list[np.ndarray] = []
    nrm_list: list[np.ndarray] = []
    tri_list: list[np.ndarray] = []
    base = 0
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solid = exp.Current()
        box = read_bbox(solid)
        if box is not None and (box[3] - box[0]) >= RGB_RING_SHELL_MIN_MM:
            pts, nrm, tris = mesh_part(name, solid)
            if len(tris) > 0:
                pos_list.append(pts)
                nrm_list.append(nrm)
                tri_list.append(tris + base)
                base += len(pts)
        exp.Next()
    if not tri_list:
        return (np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int32))
    return (np.concatenate(pos_list), np.concatenate(nrm_list), np.concatenate(tri_list))


def load_step(path: Path):
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    status = reader.ReadFile(str(path))
    if "RetDone" not in str(status):
        raise RuntimeError(f"STEP read failed: {status}")
    doc = TDocStd_Document(TCollection_ExtendedString("easypicker-twin"))
    if not reader.Transfer(doc):
        raise RuntimeError("STEP transfer failed")
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = Sequence_TDF_Label()
    shape_tool.GetFreeShapes(free)
    if free.Length() != 1:
        raise RuntimeError(f"expected a single root assembly, got {free.Length()}")
    return shape_tool, free.Value(1), doc


def main() -> int:
    step_path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_STEP
    out_path = Path(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_OUT
    started = time.time()
    shape_tool, root, _doc = load_step(step_path)
    print(f"STEP loaded in {time.time() - started:.1f}s: {step_path.name}")

    components = Sequence_TDF_Label()
    XCAFDoc_ShapeTool.GetComponents_s(root, components)

    groups: dict[str, list[tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float, float]]]] = {
        "body": [], "gripL": [], "gripR": [], "gear": [], "ring": [],
    }
    skipped: list[str] = []
    stats: list[tuple[str, int, int]] = []

    for i in range(1, components.Length() + 1):
        comp = components.Value(i)
        name = read_name(comp)
        if any(name.startswith(p) for p in SKIP_PREFIXES):
            skipped.append(name)
            continue
        shape = XCAFDoc_ShapeTool.GetShape_s(comp)
        bbox = read_bbox(shape)
        cx = (bbox[0] + bbox[3]) * 0.5 if bbox else 0.0
        if name.startswith(RGB_RING_PREFIX):
            group = "ring"
            t_part = time.time()
            pts, nrm, tris = mesh_rgb_ring_shell(name, shape)
            if len(tris) == 0:
                print(f"  ! no ring shell triangles: {name}")
                continue
            stats.append((name, len(pts), len(tris)))
            groups[group].append((pts, nrm, tris, (0.55, 0.60, 0.68)))
            print(f"  [{group:5s}] {name[:44]:44s} v={len(pts):7d} t={len(tris):7d} ({time.time() - t_part:.1f}s)")
            continue
        if "夹爪齿轮" in name:
            group = "gear"
        elif any(name.startswith(p) for p in GRIP_PREFIXES):
            group = "gripR" if cx > 0.0 else "gripL"
        else:
            group = "body"
        t_part = time.time()
        pts, nrm, tris = mesh_part(name, shape)
        if len(tris) == 0:
            print(f"  ! no triangles: {name}")
            continue
        stats.append((name, len(pts), len(tris)))
        groups[group].append((pts, nrm, tris, part_color(name)))
        print(f"  [{group:5s}] {name[:44]:44s} v={len(pts):7d} t={len(tris):7d} ({time.time() - t_part:.1f}s)")
    for name in skipped:
        print(f"  [skip ] {name}")
    total_tris = sum(t for _, _, t in stats)
    total_verts = sum(v for _, v, _ in stats)
    print(f"parts exported={len(stats)} skipped={len(skipped)} verts={total_verts} tris={total_tris}")

    # Assemble and write GLB -------------------------------------------------
    gltf: dict = {
        "asset": {"version": "2.0", "generator": "EasyPicker step_to_glb.py"},
        "scene": 0,
        "scenes": [{
            "name": "EasyPicker",
            "nodes": [],
            "extras": {
                "units": "mm",
                "upAxis": "Y",
                "gripTravelMm": GRIP_TRAVEL_MM,
                "pinionPitchRadiusMm": PINION_PITCH_RADIUS_MM,
                "source": step_path.name,
                "sourceSha256": "",
            },
        }],
        "nodes": [],
        "meshes": [],
        "materials": [{
            "name": "twin",
            "pbrMetallicRoughness": {
                "baseColorFactor": [1.0, 1.0, 1.0, 1.0],
                "metallicFactor": 0.25,
                "roughnessFactor": 0.55,
            },
        }],
        "accessors": [],
        "bufferViews": [],
        "buffers": [{"byteLength": 0}],
    }
    blob = bytearray()

    def add_view(data: bytes, target: int) -> int:
        while len(blob) % 4 != 0:
            blob.append(0)
        offset = len(blob)
        blob.extend(data)
        gltf["bufferViews"].append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
        return len(gltf["bufferViews"]) - 1

    def add_accessor(view: int, component_type: int, count: int, kind: str, minmax=None) -> int:
        acc: dict = {"bufferView": view, "componentType": component_type, "count": count, "type": kind}
        if minmax is not None:
            acc["min"], acc["max"] = minmax
        gltf["accessors"].append(acc)
        return len(gltf["accessors"]) - 1

    def to_gltf_axes(arr: np.ndarray) -> np.ndarray:
        """(x, y, z) -> (x, z, -y) and keep right-handed, Y-up."""
        out = np.empty_like(arr)
        out[:, 0] = arr[:, 0]
        out[:, 1] = arr[:, 2]
        out[:, 2] = -arr[:, 1]
        return out

    for group_name in ("body", "gripL", "gripR", "gear", "ring"):
        items = groups[group_name]
        if not items:
            continue
        pos_list, nrm_list, col_list, tri_list = [], [], [], []
        base = 0
        for pts, nrm, tris, color in items:
            pts_g = to_gltf_axes(pts)
            nrm_g = to_gltf_axes(nrm)
            pos_list.append(pts_g.astype(np.float32))
            nrm_list.append(nrm_g.astype(np.float32))
            linear = [srgb_to_linear(c) for c in color]
            col_list.append(np.broadcast_to(np.array(linear, dtype=np.float32), (len(pts), 3)).copy())
            tri_list.append((tris + base).astype(np.uint32))
            base += len(pts)
        pos = np.concatenate(pos_list)
        nrm = np.concatenate(nrm_list)
        col = np.concatenate(col_list)
        tris = np.concatenate(tri_list)

        view_pos = add_view(pos.tobytes(), 34962)
        acc_pos = add_accessor(view_pos, 5126, len(pos), "VEC3", (pos.min(axis=0).tolist(), pos.max(axis=0).tolist()))
        view_nrm = add_view(nrm.tobytes(), 34962)
        acc_nrm = add_accessor(view_nrm, 5126, len(nrm), "VEC3")
        view_col = add_view(col.tobytes(), 34962)
        acc_col = add_accessor(view_col, 5126, len(col), "VEC3")
        view_idx = add_view(tris.tobytes(), 34963)
        acc_idx = add_accessor(view_idx, 5125, int(tris.size), "SCALAR")

        gltf["meshes"].append({
            "name": group_name,
            "primitives": [{
                "attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm, "COLOR_0": acc_col},
                "indices": acc_idx,
                "material": 0,
                "mode": 4,
            }],
        })
        gltf["nodes"].append({"name": group_name, "mesh": len(gltf["meshes"]) - 1, "extras": {"role": group_name}})
        gltf["scenes"][0]["nodes"].append(len(gltf["nodes"]) - 1)

    while len(blob) % 4 != 0:
        blob.append(0)
    gltf["buffers"][0]["byteLength"] = len(blob)

    json_bytes = json.dumps(gltf, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4 != 0:
        json_bytes += b" "
    total = 12 + 8 + len(json_bytes) + 8 + len(blob)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "wb") as fh:
        fh.write(struct.pack("<4sII", b"glTF", 2, total))
        fh.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        fh.write(json_bytes)
        fh.write(struct.pack("<II", len(blob), 0x004E4942))
        fh.write(blob)
    print(f"wrote {out_path} ({out_path.stat().st_size / 1024 / 1024:.2f} MB) in {time.time() - started:.1f}s")
    print(f"nodes: {[n['name'] for n in gltf['nodes']]} tris={total_tris}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
