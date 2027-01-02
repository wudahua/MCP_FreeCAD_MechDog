"""Headless/GUI FreeCAD worker for structured native PartDesign parametric modeling.

Uses only Python stdlib plus FreeCAD / Part / Sketcher modules so it runs inside
``FreeCADCmd.exe`` (headless) or FreeCAD GUI RPC without importing ``crosscad_ir``.
Every mutating job saves, closes, and reopens the ``.FCStd`` file from disk before
measuring final geometry and evaluating optional assertions.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
from pathlib import Path
from typing import Any

import FreeCAD as App
import Part
import Sketcher

DENSITY_KG_M3 = 1000.0
MM5_TO_KG_M2 = DENSITY_KG_M3 * 1e-15  # 1e-12


def _export_shape_safe(target: Any, out_path: Path, fmt: str) -> int:
    """Export target shape to STL or STEP safely on Windows/non-ASCII/FreeCAD 26.3+.

    FreeCAD 26.3 headless ``Shape.exportStl`` silently writes nothing on non-ASCII
    paths; ``Mesh.export`` works on both ASCII and Unicode paths, and we keep an
    ASCII temp-file fallback for both STL and STEP.
    """
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists():
        try:
            out_path.unlink()
        except OSError:
            pass

    def _non_empty(p: Path) -> bool:
        try:
            return p.is_file() and p.stat().st_size > 0
        except OSError:
            return False

    if fmt == "stl":
        try:
            import Mesh

            Mesh.export([target], str(out_path))
        except Exception:
            pass
        if not _non_empty(out_path):
            with tempfile.TemporaryDirectory(prefix="fc_stl_") as td:
                tmp_stl = Path(td) / "model.stl"
                try:
                    import Mesh

                    Mesh.export([target], str(tmp_stl))
                except Exception:
                    pass
                if not _non_empty(tmp_stl):
                    target.Shape.exportStl(str(tmp_stl))
                if _non_empty(tmp_stl):
                    shutil.move(str(tmp_stl), str(out_path))
        if not _non_empty(out_path):
            raise RuntimeError(f"STL_EXPORT_FAILED: FreeCAD did not write non-empty STL file to {out_path}")
        return int(out_path.stat().st_size)

    is_ascii = str(out_path).isascii()
    if is_ascii:
        target.Shape.exportStep(str(out_path))
    if not _non_empty(out_path):
        with tempfile.TemporaryDirectory(prefix="fc_step_") as td:
            tmp_step = Path(td) / "model.step"
            target.Shape.exportStep(str(tmp_step))
            if _non_empty(tmp_step):
                shutil.move(str(tmp_step), str(out_path))
    if not _non_empty(out_path):
        raise RuntimeError(f"STEP_EXPORT_FAILED: FreeCAD did not write non-empty STEP file to {out_path}")
    return int(out_path.stat().st_size)


PLANE_MAP = {
    "xy": "XY_Plane",
    "xy_plane": "XY_Plane",
    "front": "XY_Plane",
    "xz": "XZ_Plane",
    "xz_plane": "XZ_Plane",
    "top": "XZ_Plane",
    "yz": "YZ_Plane",
    "yz_plane": "YZ_Plane",
    "right": "YZ_Plane",
}

AXIS_MAP = {
    "x": "X_Axis",
    "x_axis": "X_Axis",
    "y": "Y_Axis",
    "y_axis": "Y_Axis",
    "z": "Z_Axis",
    "z_axis": "Z_Axis",
}


def _find_planar_face(shape: Part.Shape, near_mm: list[float], tol_mm: float = 2.0) -> str:
    vtx = Part.Vertex(App.Vector(float(near_mm[0]), float(near_mm[1]), float(near_mm[2])))
    best_name = None
    best_dist = float("inf")
    for idx, face in enumerate(shape.Faces, 1):
        if "plane" not in type(face.Surface).__name__.lower():
            continue
        d = vtx.distToShape(face)[0]
        if d < best_dist:
            best_dist = d
            best_name = f"Face{idx}"
    if best_name is None or best_dist > tol_mm:
        raise ValueError(f"No planar face within {tol_mm} mm of {near_mm} (best={best_dist:.4f} mm)")
    return best_name


def _find_faces(shape: Part.Shape, near_points_mm: list[list[float]], tol_mm: float = 2.0) -> list[str]:
    names: list[str] = []
    for near in near_points_mm:
        vtx = Part.Vertex(App.Vector(float(near[0]), float(near[1]), float(near[2])))
        best_name = None
        best_dist = float("inf")
        for idx, face in enumerate(shape.Faces, 1):
            d = vtx.distToShape(face)[0]
            if d < best_dist:
                best_dist = d
                best_name = f"Face{idx}"
        if best_name is None or best_dist > tol_mm:
            raise ValueError(f"No face within {tol_mm} mm of {near} (best={best_dist:.4f} mm)")
        if best_name not in names:
            names.append(best_name)
    return names


def _edge_kind(edge: Part.Edge) -> str:
    t = type(edge.Curve).__name__.lower()
    if "line" in t:
        return "line"
    if "circle" in t:
        return "circle"
    return t


def _find_edges(
    shape: Part.Shape,
    near_points_mm: list[list[float]],
    edge_kind: str | None = None,
    tol_mm: float = 2.0,
) -> list[str]:
    want = edge_kind.lower() if edge_kind else None
    names: list[str] = []
    for near in near_points_mm:
        vtx = Part.Vertex(App.Vector(float(near[0]), float(near[1]), float(near[2])))
        best_name = None
        best_dist = float("inf")
        for idx, edge in enumerate(shape.Edges, 1):
            ek = _edge_kind(edge)
            if want:
                if want in ("arc", "circle") and ek != "circle":
                    continue
                if want == "line" and ek != "line":
                    continue
            d = vtx.distToShape(edge)[0]
            if d < best_dist:
                best_dist = d
                best_name = f"Edge{idx}"
        if best_name is None or best_dist > tol_mm:
            raise ValueError(f"No edge within {tol_mm} mm of {near} (best={best_dist:.4f} mm)")
        if best_name not in names:
            names.append(best_name)
    return names


def _get_origin_feature(doc: Any, body: Any, name: str) -> Any:
    for obj in body.Origin.OriginFeatures:
        if obj.Name.startswith(name) or obj.Role == name:
            return obj
    obj = doc.getObject(name)
    if obj is not None:
        return obj
    raise ValueError(f"Origin feature {name!r} not found in body {body.Name!r}")


def _tip_feature(body: Any) -> Any:
    tip = getattr(body, "Tip", None)
    if tip is None:
        raise ValueError(f"Body {body.Name!r} has no solid tip feature yet")
    return tip


def _ordered_spine_edges(spine_obj: Any) -> list[str]:
    """Return connected edge names ordered along a sketch or helix spine."""
    shape = spine_obj.Shape
    edges = list(shape.Edges)
    if len(edges) <= 1:
        return [f"Edge{i}" for i in range(1, len(edges) + 1)]
    groups = Part.sortEdges(edges)
    ordered = max(groups, key=len) if groups else edges
    names: list[str] = []
    used: set[int] = set()
    for oe in ordered:
        best_i = None
        best_d = float("inf")
        omid = oe.valueAt(0.5 * (oe.FirstParameter + oe.LastParameter))
        ovtx = Part.Vertex(omid)
        for idx, se in enumerate(edges, 1):
            if idx in used:
                continue
            d = ovtx.distToShape(se)[0]
            if d < best_d:
                best_d = d
                best_i = idx
        if best_i is not None:
            used.add(best_i)
            names.append(f"Edge{best_i}")
    return names if names else [f"Edge{i}" for i in range(1, len(edges) + 1)]


def _face_type_census(shape: Part.Shape) -> dict[str, int]:
    census: dict[str, int] = {
        "Plane": 0,
        "Cylinder": 0,
        "Cone": 0,
        "Sphere": 0,
        "Torus": 0,
        "BSplineSurface": 0,
        "other": 0,
    }
    for face in getattr(shape, "Faces", []):
        sname = type(face.Surface).__name__.lower()
        if "plane" in sname:
            census["Plane"] += 1
        elif "cylinder" in sname:
            census["Cylinder"] += 1
        elif "cone" in sname:
            census["Cone"] += 1
        elif "sphere" in sname:
            census["Sphere"] += 1
        elif "torus" in sname:
            census["Torus"] += 1
        elif "bspline" in sname:
            census["BSplineSurface"] += 1
        else:
            census["other"] += 1
    return census


def _face_type_area_mm2(shape: Part.Shape) -> dict[str, float]:
    areas: dict[str, float] = {
        "Plane": 0.0,
        "Cylinder": 0.0,
        "Cone": 0.0,
        "Sphere": 0.0,
        "Torus": 0.0,
        "BSplineSurface": 0.0,
        "other": 0.0,
    }
    for face in getattr(shape, "Faces", []):
        sname = type(face.Surface).__name__.lower()
        fa = float(face.Area)
        if "plane" in sname:
            areas["Plane"] += fa
        elif "cylinder" in sname:
            areas["Cylinder"] += fa
        elif "cone" in sname:
            areas["Cone"] += fa
        elif "sphere" in sname:
            areas["Sphere"] += fa
        elif "torus" in sname:
            areas["Torus"] += fa
        elif "bspline" in sname:
            areas["BSplineSurface"] += fa
        else:
            areas["other"] += fa
    return areas


def _shape_center_of_mass_mm(shape: Part.Shape) -> list[float] | None:
    solids = list(getattr(shape, "Solids", []))
    if not solids:
        return None
    if len(solids) == 1:
        com = solids[0].CenterOfMass
        return [float(com.x), float(com.y), float(com.z)]
    total_vol = sum(float(s.Volume) for s in solids)
    if total_vol <= 0.0:
        return None
    wx = sum(float(s.Volume) * float(s.CenterOfMass.x) for s in solids) / total_vol
    wy = sum(float(s.Volume) * float(s.CenterOfMass.y) for s in solids) / total_vol
    wz = sum(float(s.Volume) * float(s.CenterOfMass.z) for s in solids) / total_vol
    return [wx, wy, wz]


def _shape_inertia_com_kg_m2(
    shape: Part.Shape, solids: list[Part.Shape], com_mm: list[float] | None
) -> dict[str, Any]:
    """Compute unit-density (1000 kg/m³) physics inertia tensor about COM for single or multi-solid shapes."""
    if len(solids) == 1:
        m = solids[0].MatrixOfInertia
        return {
            "Ixx": float(m.A11) * MM5_TO_KG_M2,
            "Iyy": float(m.A22) * MM5_TO_KG_M2,
            "Izz": float(m.A33) * MM5_TO_KG_M2,
            "Ixy": float(m.A12) * MM5_TO_KG_M2,
            "Ixz": float(m.A13) * MM5_TO_KG_M2,
            "Iyz": float(m.A23) * MM5_TO_KG_M2,
            "inertia_product_sign": "physics",
        }
    if len(solids) > 1 and com_mm is not None:
        ixx = iyy = izz = ixy = ixz = iyz = 0.0
        for s in solids:
            vol_mm3 = float(s.Volume)
            if vol_mm3 <= 0.0:
                continue
            mass = vol_mm3 * 1e-6  # 1000 kg/m³ * 1e-9 m³/mm³
            sm = s.MatrixOfInertia
            sc = s.CenterOfMass
            rx = (float(sc.x) - com_mm[0]) * 1e-3
            ry = (float(sc.y) - com_mm[1]) * 1e-3
            rz = (float(sc.z) - com_mm[2]) * 1e-3
            ixx += float(sm.A11) * MM5_TO_KG_M2 + mass * (ry * ry + rz * rz)
            iyy += float(sm.A22) * MM5_TO_KG_M2 + mass * (rx * rx + rz * rz)
            izz += float(sm.A33) * MM5_TO_KG_M2 + mass * (rx * rx + ry * ry)
            ixy += float(sm.A12) * MM5_TO_KG_M2 - mass * (rx * ry)
            ixz += float(sm.A13) * MM5_TO_KG_M2 - mass * (rx * rz)
            iyz += float(sm.A23) * MM5_TO_KG_M2 - mass * (ry * rz)
        return {
            "Ixx": ixx,
            "Iyy": iyy,
            "Izz": izz,
            "Ixy": ixy,
            "Ixz": ixz,
            "Iyz": iyz,
            "inertia_product_sign": "physics",
        }
    if hasattr(shape, "MatrixOfInertia"):
        m = shape.MatrixOfInertia
        return {
            "Ixx": float(m.A11) * MM5_TO_KG_M2,
            "Iyy": float(m.A22) * MM5_TO_KG_M2,
            "Izz": float(m.A33) * MM5_TO_KG_M2,
            "Ixy": float(m.A12) * MM5_TO_KG_M2,
            "Ixz": float(m.A13) * MM5_TO_KG_M2,
            "Iyz": float(m.A23) * MM5_TO_KG_M2,
            "inertia_product_sign": "physics",
        }
    return {
        "Ixx": 0.0,
        "Iyy": 0.0,
        "Izz": 0.0,
        "Ixy": 0.0,
        "Ixz": 0.0,
        "Iyz": 0.0,
        "inertia_product_sign": "physics",
    }


def _diagnose_fillet_edges(shape: Part.Shape, edge_names: list[str], radius_mm: float) -> dict[str, Any]:
    """Estimate adjacent face span and G1 tangent chain length for fillet failure diagnostics."""
    adj_spans: list[float] = []
    chain_count = 0
    edge_map = {f"Edge{i}": e for i, e in enumerate(shape.Edges, 1)}
    selected = [edge_map[n] for n in edge_names if n in edge_map]
    for edge in selected:
        # Compute shortest face extent among faces sharing this edge
        eh = edge.hashCode()
        for face in shape.Faces:
            if any(fe.hashCode() == eh for fe in face.Edges):
                bb = face.BoundBox
                spans = [s for s in (bb.XLength, bb.YLength, bb.ZLength) if s > 1e-6]
                if spans:
                    adj_spans.append(min(spans))
        # Estimate tangent neighbors (G1 continuity check at endpoints)
        chain_count += 1
        for param in (edge.FirstParameter, edge.LastParameter):
            pt = edge.valueAt(param)
            try:
                t_e = edge.tangentAt(param)
            except Exception:
                continue
            for other in shape.Edges:
                if other.hashCode() == eh:
                    continue
                for oparam in (other.FirstParameter, other.LastParameter):
                    if other.valueAt(oparam).distanceToPoint(pt) < 1e-4:
                        try:
                            t_o = other.tangentAt(oparam)
                            if abs(t_e.dot(t_o)) > 0.985:
                                chain_count += 1
                        except Exception:
                            pass
    min_span = min(adj_spans) if adj_spans else None
    is_critical = min_span is not None and (
        abs(radius_mm - min_span) <= max(0.05, 0.02 * min_span)
        or abs(2.0 * radius_mm - min_span) <= max(0.05, 0.02 * min_span)
        or radius_mm > min_span
    )
    likely = "CRITICAL_RADIUS_BOUNDARY" if is_critical else "TANGENT_CHAIN_OR_KERNEL_LIMIT"
    suggested = round(max(0.001, radius_mm - 1e-3), 4) if is_critical else (
        round(min_span * 0.45, 4) if min_span else round(radius_mm * 0.5, 4)
    )
    return {
        "requested_radius_mm": radius_mm,
        "edges": edge_names,
        "min_adjacent_span_mm": min_span,
        "estimated_tangent_chain_edges": chain_count,
        "likely_cause": likely,
        "suggested_radius_mm": suggested,
    }


def _target_measure_object(doc: Any, name: str | None) -> Any:
    if name:
        obj = doc.getObject(name)
        if obj is None:
            raise ValueError(f"Object {name!r} not found")
        return obj
    bodies = [o for o in doc.Objects if o.TypeId == "PartDesign::Body"]
    if bodies:
        return bodies[-1]
    res_name = doc.Meta.get("crosscad_result_object")
    if res_name and doc.getObject(res_name) is not None:
        return doc.getObject(res_name)
    shaped = []
    for o in doc.Objects:
        try:
            shp = getattr(o, "Shape", None)
            if shp is not None and not shp.isNull():
                shaped.append(o)
        except Exception:
            continue
    if shaped:
        return shaped[-1]
    raise ValueError("No PartDesign::Body or solid shape object exists in document")


def _body_by_name(doc: Any, body_name: str | None) -> Any:
    if body_name:
        obj = doc.getObject(body_name)
        if obj is None or obj.TypeId != "PartDesign::Body":
            raise ValueError(f"PartDesign::Body {body_name!r} not found")
        return obj
    bodies = [o for o in doc.Objects if o.TypeId == "PartDesign::Body"]
    if not bodies:
        raise ValueError("No PartDesign::Body exists in document")
    return bodies[-1]


def _add_sketch_geometry(sk: Any, sk_id: str, primitives: list[dict[str, Any]]) -> None:
    geo_offset = len(sk.Geometry)
    for prim in primitives:
        raw_kind = prim.get("kind") or prim.get("type")
        if not raw_kind:
            raise ValueError("Sketch primitive missing required 'kind' (or 'type') field")
        kind = str(raw_kind).lower()
        construction = bool(prim.get("construction", False))
        base_idx = len(sk.Geometry)

        if kind == "rectangle":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            w = float(prim["width"])
            h = float(prim["height"])
            hw, hh = w * 0.5, h * 0.5
            pts = [
                App.Vector(cx - hw, cy - hh, 0),
                App.Vector(cx + hw, cy - hh, 0),
                App.Vector(cx + hw, cy + hh, 0),
                App.Vector(cx - hw, cy + hh, 0),
            ]
            for i in range(4):
                sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), construction)
            for i in range(4):
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx + i, 2, base_idx + (i + 1) % 4, 1))
            sk.addConstraint(Sketcher.Constraint("Horizontal", base_idx + 0))
            sk.addConstraint(Sketcher.Constraint("Vertical", base_idx + 1))
            sk.addConstraint(Sketcher.Constraint("Horizontal", base_idx + 2))
            sk.addConstraint(Sketcher.Constraint("Vertical", base_idx + 3))
            cw = sk.addConstraint(Sketcher.Constraint("DistanceX", base_idx + 0, 1, base_idx + 0, 2, w))
            ch = sk.addConstraint(Sketcher.Constraint("DistanceY", base_idx + 1, 1, base_idx + 1, 2, h))
            if base_idx == geo_offset:
                sk.renameConstraint(cw, f"{sk_id}__width")
                sk.renameConstraint(ch, f"{sk_id}__height")
            if abs(cx) < 1e-6 and abs(cy) < 1e-6:
                sk.addConstraint(Sketcher.Constraint("Symmetric", base_idx + 0, 1, base_idx + 2, 1, -1, 1))
            else:
                sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, base_idx + 0, 1, cx - hw))
                sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, base_idx + 0, 1, cy - hh))

        elif kind == "circle":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            diam = float(prim["diameter"]) if "diameter" in prim else float(prim["radius"]) * 2.0
            sk.addGeometry(Part.Circle(App.Vector(cx, cy, 0), App.Vector(0, 0, 1), diam * 0.5), construction)
            if abs(cx) < 1e-6 and abs(cy) < 1e-6:
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx, 3, -1, 1))
            else:
                sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, base_idx, 3, cx))
                sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, base_idx, 3, cy))
            cd = sk.addConstraint(Sketcher.Constraint("Diameter", base_idx, diam))
            if base_idx == geo_offset:
                sk.renameConstraint(cd, f"{sk_id}__diameter")

        elif kind == "line":
            p1 = App.Vector(float(prim["x1"]), float(prim["y1"]), 0)
            p2 = App.Vector(float(prim["x2"]), float(prim["y2"]), 0)
            sk.addGeometry(Part.LineSegment(p1, p2), construction)

        elif kind == "polyline":
            raw_pts = prim["points"]
            closed = bool(prim.get("closed", True))
            n = len(raw_pts)
            seg_count = n if closed else n - 1
            for i in range(seg_count):
                a = raw_pts[i]
                b = raw_pts[(i + 1) % n]
                sk.addGeometry(
                    Part.LineSegment(App.Vector(float(a[0]), float(a[1]), 0), App.Vector(float(b[0]), float(b[1]), 0)),
                    construction,
                )
            for i in range(seg_count - 1):
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx + i, 2, base_idx + i + 1, 1))
            if closed and seg_count >= 2:
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx + seg_count - 1, 2, base_idx, 1))

        elif kind == "arc_3point":
            p1 = App.Vector(float(prim["x1"]), float(prim["y1"]), 0)
            pm = App.Vector(float(prim["xm"]), float(prim["ym"]), 0)
            p2 = App.Vector(float(prim["x2"]), float(prim["y2"]), 0)
            arc = Part.Arc(p1, pm, p2)
            sk.addGeometry(arc, construction)
            if prim.get("driving_radius"):
                cr = sk.addConstraint(Sketcher.Constraint("Radius", base_idx, arc.Radius))
                sk.renameConstraint(cr, f"{sk_id}__arc_radius")

        elif kind == "slot":
            x1, y1 = float(prim["x1"]), float(prim["y1"])
            x2, y2 = float(prim["x2"]), float(prim["y2"])
            r = float(prim["width"]) * 0.5
            dx, dy = x2 - x1, y2 - y1
            ln = math.hypot(dx, dy)
            if ln <= 1e-6:
                raise ValueError("Slot endpoints must be distinct")
            ux, uy = dx / ln, dy / ln
            nx, ny = -uy, ux
            a1 = App.Vector(x1 + nx * r, y1 + ny * r, 0)
            a2 = App.Vector(x2 + nx * r, y2 + ny * r, 0)
            am2 = App.Vector(x2 + ux * r, y2 + uy * r, 0)
            b2 = App.Vector(x2 - nx * r, y2 - ny * r, 0)
            b1 = App.Vector(x1 - nx * r, y1 - ny * r, 0)
            am1 = App.Vector(x1 - ux * r, y1 - uy * r, 0)
            sk.addGeometry(Part.LineSegment(a1, a2), construction)
            sk.addGeometry(Part.Arc(a2, am2, b2), construction)
            sk.addGeometry(Part.LineSegment(b2, b1), construction)
            sk.addGeometry(Part.Arc(b1, am1, a1), construction)
            for i in range(4):
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx + i, 2, base_idx + (i + 1) % 4, 1))

        elif kind == "polygon":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            rad = float(prim["radius"])
            sides = int(prim["sides"])
            if sides < 3:
                raise ValueError("Polygon sides must be >= 3")
            pts = [
                App.Vector(
                    cx + rad * math.cos(2.0 * math.pi * i / sides),
                    cy + rad * math.sin(2.0 * math.pi * i / sides),
                    0,
                )
                for i in range(sides)
            ]
            for i in range(sides):
                sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % sides]), construction)
            for i in range(sides):
                sk.addConstraint(Sketcher.Constraint("Coincident", base_idx + i, 2, base_idx + (i + 1) % sides, 1))

        elif kind == "arc":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            rad = float(prim["radius"])
            a1 = math.radians(float(prim["start_angle_deg"]))
            a2 = math.radians(float(prim["end_angle_deg"]))
            sk.addGeometry(
                Part.ArcOfCircle(Part.Circle(App.Vector(cx, cy, 0), App.Vector(0, 0, 1), rad), a1, a2),
                construction,
            )

        elif kind == "bspline":
            raw_pts = prim["points"]
            closed = bool(prim.get("closed", False))
            pts = [App.Vector(float(p[0]), float(p[1]), 0.0) for p in raw_pts]
            if len(pts) < 2:
                raise ValueError("bspline requires at least 2 points")
            curve = Part.BSplineCurve()
            curve.interpolate(pts, PeriodicFlag=closed)
            sk.addGeometry(curve, construction)

        else:
            raise ValueError(f"Unsupported sketch primitive kind: {kind!r}")


def apply_step(doc: Any, step: dict[str, Any]) -> dict[str, Any]:
    """Execute one structured parametric modeling step on ``doc``."""
    op = str(step["op"]).lower()

    if op == "create_body":
        name = str(step.get("name", "Body"))
        body = doc.addObject("PartDesign::Body", name)
        doc.recompute()
        meta = dict(doc.Meta)
        meta["crosscad_result_object"] = body.Name
        meta["crosscad_parametric_mode"] = "partdesign"
        doc.Meta = meta
        return {"op": op, "created": body.Name}

    if op == "create_sketch":
        body = _body_by_name(doc, step.get("body"))
        name = str(step.get("name", "Sketch"))
        sk = body.newObject("Sketcher::SketchObject", name)
        face_near = step.get("face_near_mm")
        if face_near is not None:
            tip = _tip_feature(body)
            face_name = _find_planar_face(tip.Shape, face_near)
            sk.AttachmentSupport = [(tip, face_name)]
            sk.MapMode = "FlatFace"
        else:
            plane_key = str(step.get("plane", "XY_Plane")).lower()
            origin_name = PLANE_MAP.get(plane_key)
            if not origin_name:
                raise ValueError(f"Unsupported plane: {step.get('plane')!r}")
            pl_feat = _get_origin_feature(doc, body, origin_name)
            sk.AttachmentSupport = [(pl_feat, "")]
            sk.MapMode = "FlatFace"
            offset_mm = float(step.get("offset_mm", 0.0) or 0.0)
            if abs(offset_mm) > 1e-9:
                sk.AttachmentOffset = App.Placement(App.Vector(0, 0, offset_mm), App.Rotation())
        _add_sketch_geometry(sk, sk.Name, step.get("primitives") or [])
        doc.recompute()
        return {"op": op, "created": sk.Name, "body": body.Name}

    if op == "pad":
        body = _body_by_name(doc, step.get("body"))
        sk = doc.getObject(str(step["sketch"]))
        if sk is None:
            raise ValueError(f"Sketch {step['sketch']!r} not found")
        pad = body.newObject("PartDesign::Pad", str(step.get("name", "Pad")))
        pad.Profile = sk
        mode = str(step.get("mode", "length")).lower()
        if mode == "up_to_next":
            pad.Type = "UpToFirst"
        else:
            pad.Type = "Length"
            pad.Length = float(step["length_mm"])
        pad.Midplane = bool(step.get("symmetric", False))
        pad.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": pad.Name, "body": body.Name}

    if op == "pocket":
        body = _body_by_name(doc, step.get("body"))
        sk = doc.getObject(str(step["sketch"]))
        if sk is None:
            raise ValueError(f"Sketch {step['sketch']!r} not found")
        pkt = body.newObject("PartDesign::Pocket", str(step.get("name", "Pocket")))
        pkt.Profile = sk
        mode = str(step.get("mode", "length")).lower()
        if mode == "through_all":
            pkt.Type = "ThroughAll"
        elif mode == "up_to_next":
            pkt.Type = "UpToFirst"
        else:
            pkt.Type = "Length"
            pkt.Length = float(step["length_mm"])
        pkt.Midplane = bool(step.get("symmetric", False))
        pkt.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": pkt.Name, "body": body.Name}

    if op in ("revolve", "groove"):
        body = _body_by_name(doc, step.get("body"))
        sk = doc.getObject(str(step["sketch"]))
        if sk is None:
            raise ValueError(f"Sketch {step['sketch']!r} not found")
        is_cut = (op == "groove") or bool(step.get("cut", False))
        ftype = "PartDesign::Groove" if is_cut else "PartDesign::Revolution"
        default_name = "Groove" if is_cut else "Revolution"
        rev = body.newObject(ftype, str(step.get("name", default_name)))
        rev.Profile = sk
        axis = str(step.get("axis", "V")).lower()
        if axis in ("v", "v_axis"):
            rev.ReferenceAxis = (sk, ["V_Axis"])
        elif axis in ("h", "h_axis"):
            rev.ReferenceAxis = (sk, ["H_Axis"])
        elif axis.startswith("construction"):
            idx = int(axis.replace("construction", "") or "1") - 1
            c_edges = [f"Edge{i + 1}" for i, g in enumerate(sk.Geometry) if sk.getConstruction(i)]
            rev.ReferenceAxis = (sk, [c_edges[idx]])
        else:
            ax_name = AXIS_MAP.get(axis, "Z_Axis")
            rev.ReferenceAxis = (_get_origin_feature(doc, body, ax_name), [""])
        angle_deg = float(step.get("angle_deg", 360.0))
        if 359.999 <= abs(angle_deg) <= 360.001:
            angle_deg = math.copysign(360.0, angle_deg)
        rev.Angle = angle_deg
        rev.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": rev.Name, "cut": is_cut, "angle_deg": angle_deg, "body": body.Name}

    if op == "hole":
        body = _body_by_name(doc, step.get("body"))
        sk = doc.getObject(str(step["sketch"]))
        if sk is None:
            raise ValueError(f"Sketch {step['sketch']!r} not found")
        hole = body.newObject("PartDesign::Hole", str(step.get("name", "Hole")))
        hole.Profile = sk
        hole.Diameter = float(step["diameter_mm"])
        through = bool(step.get("through", True))
        if through:
            hole.DepthType = "ThroughAll"
        else:
            hole.DepthType = "Dimension"
            hole.Depth = float(step["depth_mm"])
        if step.get("counterbore_diameter_mm"):
            hole.HoleCutType = "Counterbore"
            hole.HoleCutDiameter = float(step["counterbore_diameter_mm"])
            hole.HoleCutDepth = float(step["counterbore_depth_mm"])
        elif step.get("countersink_diameter_mm"):
            hole.HoleCutType = "Countersink"
            hole.HoleCutDiameter = float(step["countersink_diameter_mm"])
            hole.HoleCutCountersinkAngle = float(step.get("countersink_angle_deg", 90.0))
        else:
            hole.HoleCutType = "None"
        hole.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": hole.Name, "body": body.Name}

    if op == "fillet":
        body = _body_by_name(doc, step.get("body"))
        tip = _tip_feature(body)
        edges = _find_edges(tip.Shape, step["edge_near_mm"], edge_kind=step.get("edge_kind"))
        req_r = float(step["radius_mm"])
        allow_backoff = bool(step.get("allow_critical_radius_backoff", False))
        fil = body.newObject("PartDesign::Fillet", str(step.get("name", "Fillet")))
        fil.Base = (tip, edges)
        fil.Radius = req_r
        doc.recompute()

        def _fil_ok(obj: Any) -> bool:
            if "Invalid" in getattr(obj, "State", []) or "Error" in getattr(obj, "State", []):
                return False
            sh = getattr(obj, "Shape", None)
            return sh is not None and not sh.isNull() and bool(sh.Solids) and float(sh.Volume) > 0.0

        eff_r = req_r
        backoff_applied = False
        diag: dict[str, Any] | None = None
        if not _fil_ok(fil):
            diag = _diagnose_fillet_edges(tip.Shape, edges, req_r)
            if allow_backoff:
                fil_name = fil.Name
                for cand in (req_r - 1e-4, req_r - 1e-3, req_r * 0.999):
                    if cand <= 0.0:
                        continue
                    doc.removeObject(fil.Name)
                    body.Tip = tip
                    fil = body.newObject("PartDesign::Fillet", fil_name)
                    fil.Base = (tip, edges)
                    fil.Radius = cand
                    doc.recompute()
                    if _fil_ok(fil):
                        eff_r = cand
                        backoff_applied = True
                        break
        out: dict[str, Any] = {
            "op": op,
            "created": fil.Name,
            "edges": edges,
            "requested_radius_mm": req_r,
            "effective_radius_mm": eff_r,
            "backoff_applied": backoff_applied,
            "body": body.Name,
        }
        if diag is not None:
            out["fillet_diagnostics"] = diag
        return out

    if op == "chamfer":
        body = _body_by_name(doc, step.get("body"))
        tip = _tip_feature(body)
        edges = _find_edges(tip.Shape, step["edge_near_mm"], edge_kind=step.get("edge_kind"))
        ch = body.newObject("PartDesign::Chamfer", str(step.get("name", "Chamfer")))
        ch.Base = (tip, edges)
        ch.Size = float(step["size_mm"])
        if step.get("size2_mm") is not None:
            ch.ChamferType = "Two distances"
            ch.Size2 = float(step["size2_mm"])
        else:
            ch.ChamferType = "Equal distance"
        doc.recompute()
        return {"op": op, "created": ch.Name, "edges": edges, "body": body.Name}

    if op == "pipe":
        body = _body_by_name(doc, step.get("body"))
        prof = doc.getObject(str(step["profile_sketch"]))
        spine = doc.getObject(str(step["spine_sketch"]))
        if prof is None or spine is None:
            raise ValueError("pipe requires existing profile_sketch and spine_sketch")
        pipe = body.newObject("PartDesign::AdditivePipe", str(step.get("name", "AdditivePipe")))
        pipe.Profile = prof
        pipe.Spine = (spine, _ordered_spine_edges(spine))
        if bool(step.get("frenet", False)):
            pipe.Mode = "Frenet"
        body.Tip = pipe
        doc.recompute()
        return {"op": op, "created": pipe.Name, "body": body.Name}

    if op == "helix":
        helix = doc.addObject("Part::Helix", str(step.get("name", "Helix")))
        helix.Pitch = float(step["pitch_mm"])
        helix.Height = float(step["height_mm"])
        helix.Radius = float(step["radius_mm"])
        if bool(step.get("left_handed", False)):
            helix.LocalCoord = 1
        start_deg = float(step.get("start_angle_deg", 0.0) or 0.0)
        orig = [float(x) for x in (step.get("origin_mm") or [0.0, 0.0, 0.0])]
        rot = App.Rotation(App.Vector(0, 0, 1), start_deg) if abs(start_deg) > 1e-9 else App.Rotation()
        ax = step.get("axis")
        if isinstance(ax, list) and len(ax) == 3:
            av = App.Vector(float(ax[0]), float(ax[1]), float(ax[2]))
            if av.Length > 1e-9:
                av.normalize()
                rot = App.Rotation(App.Vector(0, 0, 1), av).multiply(rot)
        helix.Placement = App.Placement(App.Vector(*orig), rot)
        doc.recompute()
        return {"op": op, "created": helix.Name}

    if op == "sweep":
        prof = doc.getObject(str(step["profile_sketch"]))
        spine_name = str(step.get("spine") or step.get("spine_sketch") or "")
        spine = doc.getObject(spine_name)
        if prof is None or spine is None:
            raise ValueError(f"sweep requires existing profile_sketch and spine (got {step.get('profile_sketch')!r}, {spine_name!r})")
        name = str(step.get("name", "Sweep"))
        solid_flag = bool(step.get("solid", True))
        frenet_flag = bool(step.get("frenet", True))
        ordered_edges = _ordered_spine_edges(spine)
        prof_wires = list(prof.Shape.Wires)
        if solid_flag and len(prof_wires) > 1:
            ranked = sorted(prof_wires, key=lambda w: abs(Part.Face(w).Area), reverse=True)
            pw = Part.Wire([spine.Shape.Edges[int(e[4:]) - 1] for e in ordered_edges])
            outer_sh = pw.makePipeShell([ranked[0]], True, frenet_flag)
            for iw in ranked[1:]:
                outer_sh = outer_sh.cut(pw.makePipeShell([iw], True, frenet_flag))
            sw = doc.addObject("Part::Feature", name)
            sw.Shape = outer_sh
        else:
            sw = doc.addObject("Part::Sweep", name)
            sw.Sections = [prof]
            sw.Spine = (spine, ordered_edges)
            sw.Solid = solid_flag
            sw.Frenet = frenet_flag
        doc.recompute()
        meta = dict(doc.Meta)
        bool_op = str(step.get("boolean_op", "none")).lower()
        target_name = step.get("target_object") or meta.get("crosscad_result_object")
        if bool_op in ("fuse", "cut") and target_name and doc.getObject(target_name) is not None:
            base_obj = doc.getObject(target_name)
            bobj = doc.addObject("Part::Fuse" if bool_op == "fuse" else "Part::Cut", f"{name}_{bool_op}")
            bobj.Base = base_obj
            bobj.Tool = sw
            doc.recompute()
            meta["crosscad_result_object"] = bobj.Name
            doc.Meta = meta
            return {"op": op, "created": bobj.Name, "sweep_object": sw.Name, "spine_edges": ordered_edges}
        meta["crosscad_result_object"] = sw.Name
        doc.Meta = meta
        return {"op": op, "created": sw.Name, "spine_edges": ordered_edges}

    if op == "mirror":
        mode = str(step.get("mode", "body")).lower()
        plane_key = str(step.get("plane", "XY_Plane")).lower()
        origin_name = PLANE_MAP.get(plane_key, "XY_Plane")
        if mode == "solid":
            src_name = str(step.get("target_object") or doc.Meta.get("crosscad_result_object") or "")
            src_obj = doc.getObject(src_name) if src_name else None
            if src_obj is None:
                raise ValueError("mirror mode='solid' requires an existing solid target_object")
            normals = {"XY_Plane": (0, 0, 1), "XZ_Plane": (0, 1, 0), "YZ_Plane": (1, 0, 0)}
            n = normals[origin_name]
            mir = doc.addObject("Part::Mirroring", str(step.get("name", "Mirror")))
            mir.Source = src_obj
            mir.Normal = n
            mir.Base = tuple(float(x) for x in (step.get("base_mm") or [0.0, 0.0, 0.0]))
            doc.recompute()
            if bool(step.get("merge", True)):
                fuse = doc.addObject("Part::Fuse", f"{mir.Name}_merged")
                fuse.Base = src_obj
                fuse.Tool = mir
                doc.recompute()
                meta = dict(doc.Meta)
                meta["crosscad_result_object"] = fuse.Name
                doc.Meta = meta
                return {"op": op, "created": fuse.Name, "mirror_object": mir.Name}
            meta = dict(doc.Meta)
            meta["crosscad_result_object"] = mir.Name
            doc.Meta = meta
            return {"op": op, "created": mir.Name}
        body = _body_by_name(doc, step.get("body"))
        feats = [doc.getObject(str(fn)) for fn in step["features"]]
        mir = body.newObject("PartDesign::Mirrored", str(step.get("name", "Mirrored")))
        mir.Originals = feats
        mir.MirrorPlane = (_get_origin_feature(doc, body, origin_name), [""])
        body.Tip = mir
        doc.recompute()
        return {"op": op, "created": mir.Name, "body": body.Name, "body_tip": body.Tip.Name if body.Tip else None}

    if op == "thickness":
        body = _body_by_name(doc, step.get("body"))
        tip = _tip_feature(body)
        faces = _find_faces(tip.Shape, step["remove_face_near_mm"])
        thk = body.newObject("PartDesign::Thickness", str(step.get("name", "Thickness")))
        thk.Base = (tip, faces)
        thk.Value = float(step["thickness_mm"])
        thk.Reversed = bool(step.get("inward", True))
        thk.Mode = "Skin"
        thk.Join = "Intersection"
        doc.recompute()
        return {"op": op, "created": thk.Name, "removed_faces": faces, "body": body.Name}

    if op == "polar_pattern":
        body = _body_by_name(doc, step.get("body"))
        feats = [doc.getObject(str(fn)) for fn in step["features"]]
        ax_name = AXIS_MAP.get(str(step.get("axis", "Z")).lower(), "Z_Axis")
        pp = body.newObject("PartDesign::PolarPattern", str(step.get("name", "PolarPattern")))
        pp.Originals = feats
        pp.Axis = (_get_origin_feature(doc, body, ax_name), [""])
        pp.Angle = float(step.get("angle_deg", 360.0))
        pp.Occurrences = int(step["count"])
        body.Tip = pp
        doc.recompute()
        return {"op": op, "created": pp.Name, "body": body.Name, "body_tip": body.Tip.Name if body.Tip else None}

    if op == "linear_pattern":
        body = _body_by_name(doc, step.get("body"))
        feats = [doc.getObject(str(fn)) for fn in step["features"]]
        ax_name = AXIS_MAP.get(str(step.get("direction", "X")).lower(), "X_Axis")
        lp = body.newObject("PartDesign::LinearPattern", str(step.get("name", "LinearPattern")))
        lp.Originals = feats
        lp.Direction = (_get_origin_feature(doc, body, ax_name), [""])
        lp.Length = float(step["length_mm"])
        lp.Occurrences = int(step["count"])
        body.Tip = lp
        doc.recompute()
        return {"op": op, "created": lp.Name, "body": body.Name, "body_tip": body.Tip.Name if body.Tip else None}

    if op in ("export_step", "export_stl"):
        target = _target_measure_object(doc, step.get("body"))
        out_path = Path(str(step["output_path"])).resolve()
        fmt = "step" if op == "export_step" else "stl"
        size_bytes = _export_shape_safe(target, out_path, fmt)
        return {"op": op, "exported_path": str(out_path), "size_bytes": size_bytes}

    raise ValueError(f"Unsupported parametric modeling op: {op!r}")


def _measure_body_dict(doc: Any, body: Any, expect: dict[str, Any] | None = None) -> dict[str, Any]:
    shape = body.Shape
    errored_objs = [
        o for o in doc.Objects
        if "Invalid" in getattr(o, "State", []) or "Error" in getattr(o, "State", [])
    ]
    errored = [o.Name for o in errored_objs]
    errored_details = {
        o.Name: (
            o.getStatusString()
            if hasattr(o, "getStatusString")
            else str(getattr(o, "State", []))
        )
        for o in errored_objs
    }
    solids = list(shape.Solids) if (shape is not None and not shape.isNull()) else []
    if shape is None or shape.isNull() or not solids:
        return {
            "body_name": body.Name,
            "volume_mm3": 0.0,
            "area_mm2": 0.0,
            "center_of_mass_mm": None,
            "tight_bbox_mm": None,
            "inertia_com_kg_m2": None,
            "topology": {"solids": 0, "faces": 0, "edges": 0, "vertices": 0},
            "is_valid": True,
            "errored_objects": errored,
            "errored_details": errored_details,
            "feature_tree": [{"name": f.Name, "type": f.TypeId} for f in getattr(body, "Group", [])],
            "assertions_passed": not expect,
            "assertion_failures": ["body has no solid geometry yet"] if expect else [],
        }
    solid = solids[0] if len(solids) == 1 else shape
    vol_mm3 = float(sum(float(s.Volume) for s in solids)) if len(solids) > 1 else float(solid.Volume)
    area_mm2 = float(solid.Area)
    com_list = _shape_center_of_mass_mm(shape)
    bb = shape.optimalBoundingBox()
    inertia_com = _shape_inertia_com_kg_m2(shape, solids, com_list)
    face_census = _face_type_census(shape)
    face_areas = _face_type_area_mm2(shape)
    tip_obj = getattr(body, "Tip", None)
    tip_name = tip_obj.Name if tip_obj is not None else None

    tree: list[dict[str, Any]] = []
    for feat in getattr(body, "Group", []):
        entry: dict[str, Any] = {
            "name": feat.Name,
            "type": feat.TypeId,
            "is_tip": feat.Name == tip_name,
        }
        bf = getattr(feat, "BaseFeature", None)
        if bf is not None:
            entry["base_feature"] = bf.Name
        if feat.TypeId == "Sketcher::SketchObject":
            named = [
                {"name": c.Name, "type": c.Type, "value_mm": float(feat.getDatum(c.Name).Value)}
                for c in feat.Constraints
                if c.Name and c.Type in ("Distance", "DistanceX", "DistanceY", "Radius", "Diameter")
            ]
            if named:
                entry["constraints"] = named
        elif feat.TypeId in ("PartDesign::Pad", "PartDesign::Pocket"):
            entry["length_mm"] = float(feat.Length.Value)
        elif feat.TypeId == "PartDesign::Fillet":
            entry["radius_mm"] = float(feat.Radius.Value)
        elif feat.TypeId == "PartDesign::Chamfer":
            entry["size_mm"] = float(feat.Size.Value)
        tree.append(entry)

    metrics = {
        "body_name": body.Name,
        "body_tip": tip_name,
        "volume_mm3": vol_mm3,
        "volume_m3": vol_mm3 * 1e-9,
        "area_mm2": area_mm2,
        "area_m2": area_mm2 * 1e-6,
        "center_of_mass_mm": com_list,
        "center_of_mass_m": [float(c) * 1e-3 for c in com_list] if com_list is not None else None,
        "tight_bbox_mm": {
            "min": [float(bb.XMin), float(bb.YMin), float(bb.ZMin)],
            "max": [float(bb.XMax), float(bb.YMax), float(bb.ZMax)],
            "dx": float(bb.XLength),
            "dy": float(bb.YLength),
            "dz": float(bb.ZLength),
        },
        "inertia_com_kg_m2": inertia_com,
        "topology": {
            "solids": len(solids),
            "faces": len(shape.Faces),
            "edges": len(shape.Edges),
            "vertices": len(shape.Vertexes),
        },
        "topology_note": "OCCT seam edges/vertices on periodic cylinders/spheres may differ from SolidWorks/Creo counts.",
        "face_type_census": face_census,
        "face_type_census_lower": {k.lower(): v for k, v in face_census.items()},
        "face_type_area_mm2": face_areas,
        "is_valid": bool(shape.isValid()),
        "errored_objects": errored,
        "errored_details": errored_details,
        "feature_tree": tree,
    }

    failures: list[str] = []
    if expect:
        rel_tol = float(expect.get("rel_tol", 1e-3))
        abs_tol_mm = float(expect.get("abs_tol_mm", 0.05))
        if "volume_mm3" in expect:
            ev = float(expect["volume_mm3"])
            if abs(vol_mm3 - ev) / max(abs(ev), 1e-9) > rel_tol:
                failures.append(f"volume_mm3={vol_mm3:.4f} != expected {ev:.4f} (rel_tol={rel_tol})")
        if "area_mm2" in expect:
            ea = float(expect["area_mm2"])
            if abs(area_mm2 - ea) / max(abs(ea), 1e-9) > rel_tol:
                failures.append(f"area_mm2={area_mm2:.4f} != expected {ea:.4f} (rel_tol={rel_tol})")
        if "faces" in expect and len(shape.Faces) != int(expect["faces"]):
            failures.append(f"faces={len(shape.Faces)} != expected {expect['faces']}")
        if "solids" in expect and len(solids) != int(expect["solids"]):
            failures.append(f"solids={len(solids)} != expected {expect['solids']}")
        for axis_key, bb_key in (("bbox_dx_mm", "dx"), ("bbox_dy_mm", "dy"), ("bbox_dz_mm", "dz")):
            if axis_key in expect:
                eb = float(expect[axis_key])
                ab = metrics["tight_bbox_mm"][bb_key]
                if abs(ab - eb) > abs_tol_mm:
                    failures.append(f"{axis_key}={ab:.4f} != expected {eb:.4f} (abs_tol={abs_tol_mm})")
    metrics["assertions_passed"] = len(failures) == 0
    metrics["assertion_failures"] = failures
    return metrics


def _rotation_from_spec(spec: dict[str, Any]) -> App.Rotation:
    if isinstance(spec.get("rotation_rows"), list) and len(spec["rotation_rows"]) == 3:
        r = spec["rotation_rows"]
        mat = App.Matrix(
            float(r[0][0]), float(r[0][1]), float(r[0][2]), 0.0,
            float(r[1][0]), float(r[1][1]), float(r[1][2]), 0.0,
            float(r[2][0]), float(r[2][1]), float(r[2][2]), 0.0,
            0.0, 0.0, 0.0, 1.0,
        )
        return App.Rotation(mat)
    rx, ry, rz = [float(x) for x in spec.get("rotation_deg", [0.0, 0.0, 0.0])]
    return App.Rotation(rz, ry, rx)


def _save_doc_no_bak(doc: Any, out_fcstd: str) -> None:
    """Save ``doc`` to ``out_fcstd`` via a sibling temp file to prevent ``.FCBak`` leftovers."""
    target = Path(out_fcstd)
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target.with_name(f"{target.stem}.__tmp__{target.suffix}")
    try:
        if tmp_path.exists():
            tmp_path.unlink()
        doc.saveAs(str(tmp_path))
    except Exception:
        try:
            if tmp_path.exists():
                tmp_path.unlink()
        except OSError:
            pass
        raise
    try:
        App.closeDocument(doc.Name)
    except Exception:
        pass
    try:
        os.replace(str(tmp_path), str(target))
    except Exception:
        try:
            if tmp_path.exists():
                tmp_path.unlink()
        except OSError:
            pass
        raise


def _placement_from_spec(spec: dict[str, Any], default_t13_units: str = "mm") -> App.Placement:
    t4 = spec.get("transform_4x4")
    if isinstance(t4, list):
        if len(t4) == 4 and all(isinstance(row, list) and len(row) == 4 for row in t4):
            flat = [float(v) for row in t4 for v in row]
        elif len(t4) == 16:
            flat = [float(v) for v in t4]
        else:
            raise ValueError(f"Unsupported transform_4x4 shape (expected 16 floats or 4x4 matrix): {t4!r}")
        units = str(spec.get("transform_units") or spec.get("transform_13_units") or default_t13_units).strip().lower()
        if units not in ("mm", "m"):
            raise ValueError(f"Unsupported transform_units: {units!r} (expected 'mm' or 'm')")
        pos_scale = 1000.0 if units == "m" else 1.0
        mat = App.Matrix(
            flat[0], flat[1], flat[2], flat[3] * pos_scale,
            flat[4], flat[5], flat[6], flat[7] * pos_scale,
            flat[8], flat[9], flat[10], flat[11] * pos_scale,
            0.0, 0.0, 0.0, 1.0,
        )
        return App.Placement(mat)
    t13 = spec.get("transform_13")
    if isinstance(t13, list) and len(t13) == 13:
        r = [float(x) for x in t13[:9]]
        units = str(spec.get("transform_13_units") or default_t13_units).strip().lower()
        if units not in ("mm", "m"):
            raise ValueError(f"Unsupported transform_13_units: {units!r} (expected 'mm' or 'm')")
        pos_scale = 1000.0 if units == "m" else 1.0
        tx, ty, tz = float(t13[9]) * pos_scale, float(t13[10]) * pos_scale, float(t13[11]) * pos_scale
        scale = float(t13[12])
        if str(spec.get("rotation_order", "row_major")) == "column_major":
            r00, r10, r20, r01, r11, r21, r02, r12, r22 = r
        else:
            r00, r01, r02, r10, r11, r12, r20, r21, r22 = r
        mat = App.Matrix(
            r00 * scale, r01 * scale, r02 * scale, tx,
            r10 * scale, r11 * scale, r12 * scale, ty,
            r20 * scale, r21 * scale, r22 * scale, tz,
            0.0, 0.0, 0.0, 1.0,
        )
        return App.Placement(mat)
    tx, ty, tz = [float(x) for x in spec.get("translation_mm", [0.0, 0.0, 0.0])]
    rot = _rotation_from_spec(spec)
    return App.Placement(App.Vector(tx, ty, tz), rot)


def run_modeling_job(job_path: str) -> None:
    job = json.loads(Path(job_path).read_text(encoding="utf-8"))
    action = str(job["action"])
    out_result = Path(job["out_result"])
    out_result.parent.mkdir(parents=True, exist_ok=True)

    if action == "measure":
        fcstd = str(job["fcstd_path"])
        doc = App.openDocument(fcstd)
        try:
            target = _target_measure_object(doc, job.get("body"))
            payload = {
                "ok": True,
                "verify_mode": "final_reload",
                "fcstd_path": fcstd,
                "metrics": _measure_body_dict(doc, target, job.get("expect")),
                "freecad_version": ".".join(App.Version()[:3]),
                "occt_version": Part.OCC_VERSION,
            }
            payload["ok"] = bool(payload["metrics"]["assertions_passed"]) and not payload["metrics"]["errored_objects"]
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        finally:
            App.closeDocument(doc.Name)
        return

    if action == "assemble":
        out_fcstd = str(job["out_fcstd"])
        Path(out_fcstd).parent.mkdir(parents=True, exist_ok=True)
        mates = job.get("mates") or []
        t13_units = str(job.get("transform_13_units") or "mm").strip().lower()
        if t13_units not in ("mm", "m"):
            raise ValueError(f"Unsupported transform_13_units: {t13_units!r} (expected 'mm' or 'm')")
        check_clashes = bool(job.get("check_clashes", True))
        wrap_in_part = bool(job.get("wrap_in_part", False))
        assembly_name = str(job.get("assembly_name") or "Assembly")
        asm_doc = App.newDocument(assembly_name)
        part_group = asm_doc.addObject("App::Part", assembly_name) if wrap_in_part else None
        placed_names: list[str] = []
        shape_cache: dict[tuple[str, str | None], Part.Shape] = {}
        closed = False
        try:
            for item in job["parts"]:
                src_path = str(item["fcstd_path"])
                src_key = (src_path, item.get("body"))
                base_shape = shape_cache.get(src_key)
                if base_shape is None:
                    src_doc = App.openDocument(src_path)
                    try:
                        src_name = item.get("body") or src_doc.Meta.get("crosscad_result_object")
                        src_obj = src_doc.getObject(src_name) if src_name else None
                        if src_obj is None:
                            bodies = [o for o in src_doc.Objects if o.TypeId == "PartDesign::Body"]
                            src_obj = bodies[0] if bodies else src_doc.Objects[0]
                        base_shape = src_obj.Shape.copy()
                        shape_cache[src_key] = base_shape
                    finally:
                        App.closeDocument(src_doc.Name)
                shape = base_shape.copy()
                shape.Placement = _placement_from_spec(item, default_t13_units=t13_units)
                obj = asm_doc.addObject("Part::Feature", str(item["name"]))
                obj.Shape = shape
                if part_group is not None:
                    part_group.addObject(obj)
                placed_names.append(obj.Name)
            meta = dict(asm_doc.Meta)
            meta["crosscad_mates"] = json.dumps(mates, ensure_ascii=False)
            meta["crosscad_components"] = json.dumps(placed_names)
            meta["crosscad_mates_mode"] = "metadata_only"
            if part_group is not None:
                meta["crosscad_result_object"] = part_group.Name
            asm_doc.Meta = meta
            asm_doc.recompute()
            _save_doc_no_bak(asm_doc, out_fcstd)
            closed = True
        finally:
            if not closed:
                App.closeDocument(asm_doc.Name)

        reloaded = App.openDocument(out_fcstd)
        try:
            objs = [reloaded.getObject(n) for n in placed_names]
            placements: list[dict[str, Any]] = []
            for obj in objs:
                pl = obj.Shape.Placement
                mat = pl.toMatrix()
                base = pl.Base
                placements.append({
                    "name": obj.Name,
                    "translation_mm": [float(base.x), float(base.y), float(base.z)],
                    "rotation_rows": [
                        [float(mat.A11), float(mat.A12), float(mat.A13)],
                        [float(mat.A21), float(mat.A22), float(mat.A23)],
                        [float(mat.A31), float(mat.A32), float(mat.A33)],
                    ],
                    "transform_13_mm": [
                        float(mat.A11), float(mat.A12), float(mat.A13),
                        float(mat.A21), float(mat.A22), float(mat.A23),
                        float(mat.A31), float(mat.A32), float(mat.A33),
                        float(base.x), float(base.y), float(base.z),
                        1.0,
                    ],
                })
            total_vol = sum(float(o.Shape.Volume) for o in objs)
            total_area = sum(float(o.Shape.Area) for o in objs)
            compound = Part.makeCompound([o.Shape for o in objs])
            bb = compound.optimalBoundingBox()
            com_mm = _shape_center_of_mass_mm(compound)
            census = _face_type_census(compound)
            clashes: list[dict[str, Any]] = []
            clash_tol = float(job.get("clash_tol_mm3", 1e-3))
            if check_clashes:
                obj_bbs = [o.Shape.BoundBox for o in objs]
                for i in range(len(objs)):
                    for j in range(i + 1, len(objs)):
                        if not obj_bbs[i].intersect(obj_bbs[j]):
                            continue
                        inter = objs[i].Shape.common(objs[j].Shape)
                        ov = float(inter.Volume) if not inter.isNull() else 0.0
                        if ov > clash_tol:
                            clashes.append({
                                "part_a": objs[i].Name,
                                "part_b": objs[j].Name,
                                "overlap_volume_mm3": ov,
                            })
            stored_mates = json.loads(reloaded.Meta.get("crosscad_mates", "[]"))
            payload = {
                "ok": True,
                "verify_mode": "final_reload",
                "fcstd_path": out_fcstd,
                "assembly_name": assembly_name,
                "wrapped_in_part": wrap_in_part,
                "part_count": len(objs),
                "unique_source_count": len(shape_cache),
                "mate_count": len(stored_mates),
                "mates_mode": "metadata_only",
                "mates_note": "Mates are stored as document metadata only; FreeCAD assembly solver constraints are not solved. Pass absolute placements (transform_13 or row-major transform_4x4 in mm or m via transform_13_units).",
                "transform_13_units": t13_units,
                "placements": placements,
                "total_volume_mm3": total_vol,
                "total_volume_m3": total_vol * 1e-9,
                "total_area_mm2": total_area,
                "total_area_m2": total_area * 1e-6,
                "center_of_mass_mm": com_mm,
                "center_of_mass_m": [float(c) * 1e-3 for c in com_mm] if com_mm is not None else None,
                "tight_bbox_mm": {
                    "min": [float(bb.XMin), float(bb.YMin), float(bb.ZMin)],
                    "max": [float(bb.XMax), float(bb.YMax), float(bb.ZMax)],
                    "dx": float(bb.XLength),
                    "dy": float(bb.YLength),
                    "dz": float(bb.ZLength),
                },
                "tight_bbox_m": {
                    "min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
                    "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3],
                },
                "face_type_census": census,
                "face_type_census_lower": {k.lower(): v for k, v in census.items()},
                "clashes_checked": check_clashes,
                "clashes": clashes,
                "clash_free": len(clashes) == 0 if check_clashes else None,
                "freecad_version": ".".join(App.Version()[:3]),
                "occt_version": Part.OCC_VERSION,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        finally:
            App.closeDocument(reloaded.Name)
        return

    # action == "run_steps"
    in_fcstd = job.get("fcstd_path")
    out_fcstd = str(job["out_fcstd"])
    Path(out_fcstd).parent.mkdir(parents=True, exist_ok=True)
    if in_fcstd and Path(in_fcstd).is_file():
        doc = App.openDocument(str(in_fcstd))
    else:
        doc = App.newDocument("ParametricPart")

    step_results: list[dict[str, Any]] = []
    closed = False
    try:
        for step in job["steps"]:
            step_results.append(apply_step(doc, step))
        doc.recompute()
        errored_objs = [
            o for o in doc.Objects
            if "Invalid" in getattr(o, "State", []) or "Error" in getattr(o, "State", [])
        ]
        errored = [o.Name for o in errored_objs]
        if errored:
            errored_details = {
                o.Name: (
                    o.getStatusString()
                    if hasattr(o, "getStatusString")
                    else str(getattr(o, "State", []))
                )
                for o in errored_objs
            }
            fillet_diags = {
                sr["created"]: sr["fillet_diagnostics"]
                for sr in step_results
                if sr.get("fillet_diagnostics") and sr.get("created") in errored
            }
            payload = {
                "ok": False,
                "error": f"Feature regeneration failed on objects: {errored}",
                "errored_objects": errored,
                "errored_details": errored_details,
                "freecad_version": ".".join(App.Version()[:3]),
                "steps": step_results,
            }
            if fillet_diags:
                payload["fillet_diagnostics"] = fillet_diags
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return
        _save_doc_no_bak(doc, out_fcstd)
        closed = True
    finally:
        if not closed:
            App.closeDocument(doc.Name)

    # Mandatory final_reload verification from saved .FCStd
    reloaded = App.openDocument(out_fcstd)
    try:
        target = _target_measure_object(reloaded, job.get("body"))
        metrics = _measure_body_dict(reloaded, target, job.get("expect"))
        payload = {
            "ok": bool(metrics["assertions_passed"]) and bool(metrics["is_valid"]) and not metrics["errored_objects"],
            "verify_mode": "final_reload",
            "fcstd_path": out_fcstd,
            "steps": step_results,
            "metrics": metrics,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    finally:
        App.closeDocument(reloaded.Name)
