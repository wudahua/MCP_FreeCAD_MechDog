"""Headless/GUI FreeCAD worker for structured native PartDesign parametric modeling.

Uses only Python stdlib plus FreeCAD / Part / Sketcher modules so it runs inside
``FreeCADCmd.exe`` (headless) or FreeCAD GUI RPC without importing ``crosscad_ir``.
Every mutating job saves, closes, and reopens the ``.FCStd`` file from disk before
measuring final geometry and evaluating optional assertions.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import FreeCAD as App
import Part
import Sketcher

DENSITY_KG_M3 = 1000.0
MM5_TO_KG_M2 = DENSITY_KG_M3 * 1e-15  # 1e-12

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
        kind = str(prim["kind"]).lower()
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
        else:
            pkt.Type = "Length"
            pkt.Length = float(step["length_mm"])
        pkt.Midplane = bool(step.get("symmetric", False))
        pkt.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": pkt.Name, "body": body.Name}

    if op == "revolve":
        body = _body_by_name(doc, step.get("body"))
        sk = doc.getObject(str(step["sketch"]))
        if sk is None:
            raise ValueError(f"Sketch {step['sketch']!r} not found")
        rev = body.newObject("PartDesign::Revolution", str(step.get("name", "Revolution")))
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
        rev.Angle = float(step.get("angle_deg", 360.0))
        rev.Reversed = bool(step.get("reversed", False))
        doc.recompute()
        return {"op": op, "created": rev.Name, "body": body.Name}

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
        fil = body.newObject("PartDesign::Fillet", str(step.get("name", "Fillet")))
        fil.Base = (tip, edges)
        fil.Radius = float(step["radius_mm"])
        doc.recompute()
        return {"op": op, "created": fil.Name, "edges": edges, "body": body.Name}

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
        spine_edges = [f"Edge{i}" for i in range(1, len(spine.Shape.Edges) + 1)]
        pipe.Spine = (spine, spine_edges)
        if bool(step.get("frenet", False)):
            pipe.Mode = "Frenet"
        doc.recompute()
        return {"op": op, "created": pipe.Name, "body": body.Name}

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
        doc.recompute()
        return {"op": op, "created": pp.Name, "body": body.Name}

    if op == "linear_pattern":
        body = _body_by_name(doc, step.get("body"))
        feats = [doc.getObject(str(fn)) for fn in step["features"]]
        ax_name = AXIS_MAP.get(str(step.get("direction", "X")).lower(), "X_Axis")
        lp = body.newObject("PartDesign::LinearPattern", str(step.get("name", "LinearPattern")))
        lp.Originals = feats
        lp.Direction = (_get_origin_feature(doc, body, ax_name), [""])
        lp.Length = float(step["length_mm"])
        lp.Occurrences = int(step["count"])
        doc.recompute()
        return {"op": op, "created": lp.Name, "body": body.Name}

    if op in ("export_step", "export_stl"):
        body = _body_by_name(doc, step.get("body"))
        out_path = Path(str(step["output_path"])).resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        if op == "export_step":
            body.Shape.exportStep(str(out_path))
        else:
            body.Shape.exportStl(str(out_path))
        return {"op": op, "exported_path": str(out_path), "size_bytes": out_path.stat().st_size}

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
    vol_mm3 = float(solid.Volume)
    area_mm2 = float(solid.Area)
    com = solid.CenterOfMass
    bb = shape.optimalBoundingBox()
    m = solid.MatrixOfInertia

    tree: list[dict[str, Any]] = []
    for feat in getattr(body, "Group", []):
        entry: dict[str, Any] = {"name": feat.Name, "type": feat.TypeId}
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
        "volume_mm3": vol_mm3,
        "area_mm2": area_mm2,
        "center_of_mass_mm": [float(com.x), float(com.y), float(com.z)],
        "tight_bbox_mm": {
            "min": [float(bb.XMin), float(bb.YMin), float(bb.ZMin)],
            "max": [float(bb.XMax), float(bb.YMax), float(bb.ZMax)],
            "dx": float(bb.XLength),
            "dy": float(bb.YLength),
            "dz": float(bb.ZLength),
        },
        "inertia_com_kg_m2": {
            "Ixx": float(m.A11) * MM5_TO_KG_M2,
            "Iyy": float(m.A22) * MM5_TO_KG_M2,
            "Izz": float(m.A33) * MM5_TO_KG_M2,
            "Ixy": float(m.A12) * MM5_TO_KG_M2,
            "Ixz": float(m.A13) * MM5_TO_KG_M2,
            "Iyz": float(m.A23) * MM5_TO_KG_M2,
            "inertia_product_sign": "physics",
        },
        "topology": {
            "solids": len(solids),
            "faces": len(shape.Faces),
            "edges": len(shape.Edges),
            "vertices": len(shape.Vertexes),
        },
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


def run_modeling_job(job_path: str) -> None:
    job = json.loads(Path(job_path).read_text(encoding="utf-8"))
    action = str(job["action"])
    out_result = Path(job["out_result"])
    out_result.parent.mkdir(parents=True, exist_ok=True)

    if action == "measure":
        fcstd = str(job["fcstd_path"])
        doc = App.openDocument(fcstd)
        try:
            body = _body_by_name(doc, job.get("body"))
            payload = {
                "ok": True,
                "verify_mode": "final_reload",
                "fcstd_path": fcstd,
                "metrics": _measure_body_dict(doc, body, job.get("expect")),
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
        asm_doc = App.newDocument("Assembly")
        placed_names: list[str] = []
        try:
            for item in job["parts"]:
                src_doc = App.openDocument(str(item["fcstd_path"]))
                try:
                    src_name = item.get("body") or src_doc.Meta.get("crosscad_result_object")
                    src_obj = src_doc.getObject(src_name) if src_name else None
                    if src_obj is None:
                        bodies = [o for o in src_doc.Objects if o.TypeId == "PartDesign::Body"]
                        src_obj = bodies[0] if bodies else src_doc.Objects[0]
                    shape = src_obj.Shape.copy()
                finally:
                    App.closeDocument(src_doc.Name)
                tx, ty, tz = [float(x) for x in item.get("translation_mm", [0.0, 0.0, 0.0])]
                rot = _rotation_from_spec(item)
                shape.Placement = App.Placement(App.Vector(tx, ty, tz), rot)
                obj = asm_doc.addObject("Part::Feature", str(item["name"]))
                obj.Shape = shape
                placed_names.append(obj.Name)
            asm_doc.recompute()
            asm_doc.saveAs(out_fcstd)
        finally:
            App.closeDocument(asm_doc.Name)

        reloaded = App.openDocument(out_fcstd)
        try:
            objs = [reloaded.getObject(n) for n in placed_names]
            total_vol = sum(float(o.Shape.Volume) for o in objs)
            total_area = sum(float(o.Shape.Area) for o in objs)
            clashes: list[dict[str, Any]] = []
            clash_tol = float(job.get("clash_tol_mm3", 1e-3))
            for i in range(len(objs)):
                for j in range(i + 1, len(objs)):
                    inter = objs[i].Shape.common(objs[j].Shape)
                    ov = float(inter.Volume) if not inter.isNull() else 0.0
                    if ov > clash_tol:
                        clashes.append({
                            "part_a": objs[i].Name,
                            "part_b": objs[j].Name,
                            "overlap_volume_mm3": ov,
                        })
            payload = {
                "ok": True,
                "verify_mode": "final_reload",
                "fcstd_path": out_fcstd,
                "part_count": len(objs),
                "total_volume_mm3": total_vol,
                "total_area_mm2": total_area,
                "clashes": clashes,
                "clash_free": len(clashes) == 0,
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
            payload = {
                "ok": False,
                "error": f"Feature regeneration failed on objects: {errored}",
                "errored_objects": errored,
                "errored_details": errored_details,
                "freecad_version": ".".join(App.Version()[:3]),
                "steps": step_results,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return
        doc.saveAs(out_fcstd)
    finally:
        App.closeDocument(doc.Name)

    # Mandatory final_reload verification from saved .FCStd
    reloaded = App.openDocument(out_fcstd)
    try:
        body = _body_by_name(reloaded, job.get("body"))
        metrics = _measure_body_dict(reloaded, body, job.get("expect"))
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
