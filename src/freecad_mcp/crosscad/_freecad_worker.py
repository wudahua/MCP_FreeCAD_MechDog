"""Headless FreeCAD worker that compiles CrossCAD-IR to native .FCStd and measures final_reload.

Executed strictly inside ``FreeCADCmd.exe``. Uses only Python stdlib plus
FreeCAD / Part / Sketcher modules (no dependency on host ``crosscad_ir``).
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path
from typing import Any

import FreeCAD as App
import Part

DENSITY_KG_M3 = 1000.0
MM5_TO_KG_M2 = DENSITY_KG_M3 * 1e-15  # 1e-12
M_TO_MM = 1000.0

DATUM_NORMALS: dict[str, tuple[float, float, float]] = {
    "front": (0.0, 0.0, 1.0),
    "top": (0.0, 1.0, 0.0),
    "right": (1.0, 0.0, 0.0),
}

DATUM_FRAMES: dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]] = {
    "front": ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    "top": ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
    "right": ((0.0, 0.0, -1.0), (0.0, 1.0, 0.0)),
}


def _v_add(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_scale(a: tuple[float, float, float], s: float) -> tuple[float, float, float]:
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(
    a: tuple[float, float, float], b: tuple[float, float, float]
) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_norm(a: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    if n <= 1e-15:
        return (0.0, 0.0, 1.0)
    return (a[0] / n, a[1] / n, a[2] / n)


def _to_vec(p: tuple[float, float, float]) -> App.Vector:
    return App.Vector(p[0], p[1], p[2])


def _sketch_frame(node: dict[str, Any]) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    frame = node.get("frame")
    if not isinstance(frame, dict):
        ref = node.get("ref")
        frame = ref.get("frame") if isinstance(ref, dict) else None
    if isinstance(frame, dict):
        ox, oy, oz = frame.get("origin", [0.0, 0.0, 0.0])
        origin = (float(ox) * M_TO_MM, float(oy) * M_TO_MM, float(oz) * M_TO_MM)
        xdir = _v_norm(tuple(float(c) for c in frame.get("xdir", [1.0, 0.0, 0.0])))
        ydir = _v_norm(tuple(float(c) for c in frame.get("ydir", [0.0, 1.0, 0.0])))
    else:
        ref = node.get("ref") or {}
        datum = str(ref.get("datum", "front"))
        offset = float(ref.get("offset", 0.0) or 0.0) * M_TO_MM
        nd = DATUM_NORMALS.get(datum, (0.0, 0.0, 1.0))
        origin = _v_scale(nd, offset)
        xdir, ydir = DATUM_FRAMES.get(datum, ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
    normal = _v_norm(_v_cross(xdir, ydir))
    return origin, xdir, ydir, normal


def _local_to_world_mm(
    x_m: float,
    y_m: float,
    origin_mm: tuple[float, float, float],
    xdir: tuple[float, float, float],
    ydir: tuple[float, float, float],
) -> App.Vector:
    return _to_vec(
        _v_add(
            origin_mm,
            _v_add(_v_scale(xdir, float(x_m) * M_TO_MM), _v_scale(ydir, float(y_m) * M_TO_MM)),
        )
    )


def _resolve_extrude_dir(
    node: dict[str, Any],
    sketch_node: dict[str, Any],
    basis: str,
) -> tuple[float, float, float]:
    _, _, _, n_f = _sketch_frame(sketch_node)
    chosen = n_f
    if basis == "canonical_datum":
        ref = sketch_node.get("ref")
        datum = ref.get("datum") if isinstance(ref, dict) else None
        if isinstance(datum, str) and datum in DATUM_NORMALS:
            n_d = DATUM_NORMALS[datum]
            dot_val = _v_dot(n_f, n_d)
            offset_val = ref.get("offset", 0.0) if isinstance(ref, dict) else 0.0
            offset = float(offset_val) if isinstance(offset_val, (int, float)) else 0.0
            if offset * dot_val > 1e-12:
                chosen = n_f
            else:
                chosen = n_d
    sign = -1.0 if bool(node.get("reversed", False)) else 1.0
    return _v_scale(chosen, sign)


def _build_sketch_wires(
    sketch_node: dict[str, Any],
) -> tuple[list[Part.Wire], tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]:
    frame = _sketch_frame(sketch_node)
    origin_mm, xdir, ydir, normal = frame
    profile = sketch_node.get("profile") or []
    closed_wires: list[Part.Wire] = []
    open_edges: list[Part.Edge] = []

    for prim in profile:
        if not isinstance(prim, dict):
            continue
        if prim.get("construction"):
            continue
        kind = str(prim.get("kind") or "")
        if kind == "rectangle":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            hw = float(prim["width"]) * 0.5
            hh = float(prim["height"]) * 0.5
            pts = [
                _local_to_world_mm(cx - hw, cy - hh, origin_mm, xdir, ydir),
                _local_to_world_mm(cx + hw, cy - hh, origin_mm, xdir, ydir),
                _local_to_world_mm(cx + hw, cy + hh, origin_mm, xdir, ydir),
                _local_to_world_mm(cx - hw, cy + hh, origin_mm, xdir, ydir),
            ]
            pts.append(pts[0])
            closed_wires.append(Part.makePolygon(pts))
        elif kind == "circle":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            if "radius" in prim:
                r_mm = float(prim["radius"]) * M_TO_MM
            else:
                r_mm = float(prim["diameter"]) * 0.5 * M_TO_MM
            center = _local_to_world_mm(cx, cy, origin_mm, xdir, ydir)
            edge = Part.makeCircle(r_mm, center, _to_vec(normal))
            closed_wires.append(Part.Wire([edge]))
        elif kind == "line":
            p1 = _local_to_world_mm(float(prim["x1"]), float(prim["y1"]), origin_mm, xdir, ydir)
            p2 = _local_to_world_mm(float(prim["x2"]), float(prim["y2"]), origin_mm, xdir, ydir)
            if p1.distanceToPoint(p2) > 1e-6:
                open_edges.append(Part.makeLine(p1, p2))
        elif kind == "arc_3point":
            p1 = _local_to_world_mm(float(prim["x1"]), float(prim["y1"]), origin_mm, xdir, ydir)
            pm = _local_to_world_mm(float(prim["xm"]), float(prim["ym"]), origin_mm, xdir, ydir)
            p2 = _local_to_world_mm(float(prim["x2"]), float(prim["y2"]), origin_mm, xdir, ydir)
            open_edges.append(Part.Arc(p1, pm, p2).toShape())
        elif kind == "arc":
            if all(k in prim for k in ("x1", "y1", "xm", "ym", "x2", "y2")):
                p1 = _local_to_world_mm(float(prim["x1"]), float(prim["y1"]), origin_mm, xdir, ydir)
                pm = _local_to_world_mm(float(prim["xm"]), float(prim["ym"]), origin_mm, xdir, ydir)
                p2 = _local_to_world_mm(float(prim["x2"]), float(prim["y2"]), origin_mm, xdir, ydir)
                open_edges.append(Part.Arc(p1, pm, p2).toShape())
            else:
                cx = float(prim.get("cx", 0.0))
                cy = float(prim.get("cy", 0.0))
                r = float(prim["radius"])
                a1 = float(prim["start_angle"])
                a2 = float(prim["end_angle"])
                am = 0.5 * (a1 + a2)
                p1 = _local_to_world_mm(cx + r * math.cos(a1), cy + r * math.sin(a1), origin_mm, xdir, ydir)
                pm = _local_to_world_mm(cx + r * math.cos(am), cy + r * math.sin(am), origin_mm, xdir, ydir)
                p2 = _local_to_world_mm(cx + r * math.cos(a2), cy + r * math.sin(a2), origin_mm, xdir, ydir)
                open_edges.append(Part.Arc(p1, pm, p2).toShape())
        elif kind == "spline":
            raw_pts = prim.get("points") or prim.get("through_points") or []
            if raw_pts and isinstance(raw_pts[0], (int, float)):
                # Flat [x0, y0, x1, y1, ...] format (e.g., catia_assoc_curved_visor_v14)
                pairs = [(raw_pts[i], raw_pts[i + 1]) for i in range(0, len(raw_pts) - 1, 2)]
            else:
                pairs = [(p[0], p[1]) for p in raw_pts]
            pts = [
                _local_to_world_mm(float(p[0]), float(p[1]), origin_mm, xdir, ydir)
                for p in pairs
            ]
            bs = Part.BSplineCurve()
            closed = bool(prim.get("closed", False))
            bs.interpolate(pts, PeriodicFlag=closed)
            edge = bs.toShape()
            if closed:
                closed_wires.append(Part.Wire([edge]))
            else:
                open_edges.append(edge)
        elif kind == "ellipse":
            cx = float(prim.get("cx", 0.0))
            cy = float(prim.get("cy", 0.0))
            x1 = float(prim["x1"])
            y1 = float(prim["y1"])
            x2 = float(prim["x2"])
            y2 = float(prim["y2"])
            c_vec = _local_to_world_mm(cx, cy, origin_mm, xdir, ydir)
            p1_vec = _local_to_world_mm(x1, y1, origin_mm, xdir, ydir)
            p2_vec = _local_to_world_mm(x2, y2, origin_mm, xdir, ydir)
            v1 = p1_vec.sub(c_vec)
            v2 = p2_vec.sub(c_vec)
            r1, r2 = v1.Length, v2.Length
            if r1 >= r2:
                major_r, minor_r = r1, r2
                maj_dir = v1
            else:
                major_r, minor_r = r2, r1
                maj_dir = v2
            maj_dir.normalize()
            ell = Part.Ellipse(c_vec, major_r, minor_r)
            # Orient ellipse plane normal and major axis
            z_ax = _to_vec(normal)
            y_ax = z_ax.cross(maj_dir)
            y_ax.normalize()
            rot = App.Rotation(maj_dir, y_ax, z_ax, "ZXY")
            ell_edge = ell.toShape()
            ell_edge.Placement = App.Placement(App.Vector(0, 0, 0), App.Rotation())
            # Build ellipse directly in local XY then place in world frame
            local_ell = Part.Ellipse(App.Vector(0, 0, 0), major_r, minor_r)
            local_edge = local_ell.toShape()
            local_edge.Placement = App.Placement(c_vec, rot)
            closed_wires.append(Part.Wire([local_edge]))
        else:
            raise ValueError(f"Unsupported sketch primitive kind: {kind!r}")

    if open_edges:
        for group in Part.sortEdges(open_edges):
            closed_wires.append(Part.Wire(group))
    return closed_wires, frame


def _face_from_wires(wires: list[Part.Wire]) -> Part.Face:
    if not wires:
        raise ValueError("Cannot create face from empty wire list")
    if len(wires) == 1:
        return Part.Face(wires[0])
    # Sort descending by enclosed area (outer boundary first)
    ranked = sorted(wires, key=lambda w: abs(Part.Face(w).Area), reverse=True)
    outer = Part.Face(ranked[0])
    holes = ranked[1:]
    if not holes:
        return outer
    return Part.Face([ranked[0], *holes])


def _shape_span(shape: Part.Shape | None) -> float:
    if shape is None or shape.isNull():
        return 100.0
    bb = shape.BoundBox
    return max(bb.XLength, bb.YLength, bb.ZLength, 10.0)


def _edge_kind(edge: Part.Edge) -> str:
    curve_type = type(edge.Curve).__name__.lower()
    if "line" in curve_type:
        return "line"
    if "circle" in curve_type:
        return "circle"
    return curve_type


def _match_edges(solid: Part.Shape, anchors: list[dict[str, Any]]) -> list[Part.Edge]:
    matched: list[Part.Edge] = []
    for anchor in anchors:
        near = anchor.get("near")
        if not isinstance(near, list) or len(near) != 3:
            raise ValueError(f"Invalid edge anchor near: {near!r}")
        pt = App.Vector(float(near[0]) * M_TO_MM, float(near[1]) * M_TO_MM, float(near[2]) * M_TO_MM)
        vtx = Part.Vertex(pt)
        want_kind = str(anchor.get("kind") or "").lower()
        want_radius = float(anchor["radius"]) * M_TO_MM if isinstance(anchor.get("radius"), (int, float)) else None
        want_dir = anchor.get("dir") if isinstance(anchor.get("dir"), list) and len(anchor["dir"]) == 3 else None

        best_edge: Part.Edge | None = None
        best_dist = float("inf")
        for edge in solid.Edges:
            ek = _edge_kind(edge)
            if want_kind:
                if want_kind in ("arc", "circle"):
                    if ek != "circle":
                        continue
                elif want_kind == "line" and ek != "line":
                    continue
            if want_radius is not None and ek == "circle":
                if abs(edge.Curve.Radius - want_radius) > 0.5:
                    continue
            if want_dir is not None and ek == "line":
                ed = edge.Curve.Direction
                wd = _v_norm((float(want_dir[0]), float(want_dir[1]), float(want_dir[2])))
                if abs(_v_dot((ed.x, ed.y, ed.z), wd)) < 0.95:
                    continue
            dist = vtx.distToShape(edge)[0]
            if dist < best_dist:
                best_dist = dist
                best_edge = edge

        if best_edge is None or best_dist > 2.0:
            raise ValueError(f"Edge anchor failed to match within 2.0 mm (best_dist={best_dist:.4f}): {anchor}")
        matched.append(best_edge)
    return matched


def _verify_cylindrical_face_anchor(solid: Part.Shape, anchor: dict[str, Any]) -> bool:
    near = anchor.get("near")
    if not isinstance(near, list) or len(near) != 3:
        return False
    pt = App.Vector(float(near[0]) * M_TO_MM, float(near[1]) * M_TO_MM, float(near[2]) * M_TO_MM)
    vtx = Part.Vertex(pt)
    want_r = float(anchor["radius"]) * M_TO_MM if isinstance(anchor.get("radius"), (int, float)) else None
    for face in solid.Faces:
        if "cylinder" not in type(face.Surface).__name__.lower():
            continue
        if want_r is not None and abs(face.Surface.Radius - want_r) > 0.5:
            continue
        if vtx.distToShape(face)[0] <= 2.0:
            return True
    return False


def _match_faces(solid: Part.Shape, anchors: list[dict[str, Any]]) -> list[tuple[int, Part.Face]]:
    matched: list[tuple[int, Part.Face]] = []
    for anchor in anchors:
        near = anchor.get("near")
        if not isinstance(near, list) or len(near) != 3:
            raise ValueError(f"Invalid face anchor near: {near!r}")
        pt = App.Vector(float(near[0]) * M_TO_MM, float(near[1]) * M_TO_MM, float(near[2]) * M_TO_MM)
        vtx = Part.Vertex(pt)
        want_dir = anchor.get("dir") if isinstance(anchor.get("dir"), list) and len(anchor["dir"]) == 3 else None
        best: tuple[int, Part.Face] | None = None
        best_dist = float("inf")
        for idx, face in enumerate(solid.Faces, 1):
            if want_dir is not None and "plane" in type(face.Surface).__name__.lower():
                fn = face.normalAt(0.5 * (face.ParameterRange[0] + face.ParameterRange[1]), 0.5 * (face.ParameterRange[2] + face.ParameterRange[3]))
                wd = _v_norm((float(want_dir[0]), float(want_dir[1]), float(want_dir[2])))
                if abs(_v_dot((fn.x, fn.y, fn.z), wd)) < 0.95:
                    continue
            dist = vtx.distToShape(face)[0]
            if dist < best_dist:
                best_dist = dist
                best = (idx, face)
        if best is None or best_dist > 2.0:
            raise ValueError(f"Face anchor failed to match within 2.0 mm (best_dist={best_dist:.4f}): {anchor}")
        matched.append(best)
    return matched


def _apply_var_fillet(solid: Part.Shape, node: dict[str, Any]) -> Part.Shape:
    matched_edges = _match_edges(solid, node.get("edges") or [])
    tmp = App.newDocument("_VarFilletTmp")
    try:
        base = tmp.addObject("Part::Feature", "Base")
        base.Shape = solid
        tmp.recompute()
        edge_specs: list[tuple[int, float, float]] = []
        for me in matched_edges:
            edge_idx = None
            target_edge = None
            for idx, e in enumerate(base.Shape.Edges, 1):
                if e.isSame(me) or (
                    abs(e.Length - me.Length) < 1e-4
                    and e.CenterOfMass.distanceToPoint(me.CenterOfMass) < 1e-3
                ):
                    edge_idx = idx
                    target_edge = e
                    break
            if edge_idx is None or target_edge is None:
                raise ValueError("Could not map matched edge to Part::Fillet index")
            p_first = target_edge.valueAt(target_edge.FirstParameter)
            p_last = target_edge.valueAt(target_edge.LastParameter)
            if "control_points" in node:
                cps = node["control_points"]
                if all(isinstance(cp.get("point"), list) for cp in cps):
                    def _nearest_r(pt_vec: App.Vector) -> float:
                        best_r = float(cps[0]["radius"]) * M_TO_MM
                        best_d = float("inf")
                        for cp in cps:
                            cp_v = App.Vector(
                                float(cp["point"][0]) * M_TO_MM,
                                float(cp["point"][1]) * M_TO_MM,
                                float(cp["point"][2]) * M_TO_MM,
                            )
                            d = pt_vec.distanceToPoint(cp_v)
                            if d < best_d:
                                best_d = d
                                best_r = float(cp["radius"]) * M_TO_MM
                        return best_r
                    r_first = _nearest_r(p_first)
                    r_last = _nearest_r(p_last)
                else:
                    ordered = sorted(cps, key=lambda cp: float(cp["ratio"]))
                    r_lo = float(ordered[0]["radius"]) * M_TO_MM
                    r_hi = float(ordered[-1]["radius"]) * M_TO_MM
                    k_first = (round(p_first.x, 6), round(p_first.y, 6), round(p_first.z, 6))
                    k_last = (round(p_last.x, 6), round(p_last.y, 6), round(p_last.z, 6))
                    if k_first <= k_last:
                        r_first, r_last = r_lo, r_hi
                    else:
                        r_first, r_last = r_hi, r_lo
            else:
                r_lo = float(node["start_radius"]) * M_TO_MM
                r_hi = float(node["end_radius"]) * M_TO_MM
                k_first = (round(p_first.x, 6), round(p_first.y, 6), round(p_first.z, 6))
                k_last = (round(p_last.x, 6), round(p_last.y, 6), round(p_last.z, 6))
                if k_first <= k_last:
                    r_first, r_last = r_lo, r_hi
                else:
                    r_first, r_last = r_hi, r_lo
            edge_specs.append((edge_idx, r_first, r_last))
        fil = tmp.addObject("Part::Fillet", "VarFil")
        fil.Base = base
        fil.Edges = edge_specs
        tmp.recompute()
        return _solid_clean(fil.Shape.copy())
    finally:
        App.closeDocument(tmp.Name)


def _apply_draft(solid: Part.Shape, node: dict[str, Any]) -> Part.Shape:
    neutral_spec = node["neutral_plane"]
    pull = _v_norm(tuple(float(c) for c in node["pull_direction"]))
    angle_deg = math.degrees(float(node["angle"]))
    matched_faces = _match_faces(solid, node.get("faces") or [])
    tmp = App.newDocument("_DraftTmp")
    try:
        base_feat = tmp.addObject("Part::Feature", "BaseShape")
        base_feat.Shape = solid
        tmp.recompute()
        # Find neutral planar face matching datum or face anchor
        if "datum" in neutral_spec:
            dname = str(neutral_spec["datum"])
            offset_mm = float(neutral_spec.get("offset", 0.0) or 0.0) * M_TO_MM
            nd = DATUM_NORMALS[dname]
            target_pt = _v_scale(nd, offset_mm)
            neutral_idx = None
            neutral_normal = nd
            for idx, f in enumerate(base_feat.Shape.Faces, 1):
                if "plane" not in type(f.Surface).__name__.lower():
                    continue
                fn = f.normalAt(0.5 * (f.ParameterRange[0] + f.ParameterRange[1]), 0.5 * (f.ParameterRange[2] + f.ParameterRange[3]))
                if abs(_v_dot((fn.x, fn.y, fn.z), nd)) > 0.99:
                    d_plane = abs(_v_dot((f.CenterOfMass.x - target_pt[0], f.CenterOfMass.y - target_pt[1], f.CenterOfMass.z - target_pt[2]), nd))
                    if d_plane < 1e-3:
                        neutral_idx = idx
                        neutral_normal = (fn.x, fn.y, fn.z)
                        break
            if neutral_idx is None:
                raise ValueError(f"Draft neutral datum plane not coplanar with any face: {neutral_spec}")
            ref_plane_normal = nd
        else:
            nf = _match_faces(base_feat.Shape, [neutral_spec])[0]
            neutral_idx = nf[0]
            f = nf[1]
            fn = f.normalAt(0.5 * (f.ParameterRange[0] + f.ParameterRange[1]), 0.5 * (f.ParameterRange[2] + f.ParameterRange[3]))
            ref_plane_normal = (fn.x, fn.y, fn.z)

        body = tmp.addObject("PartDesign::Body", "DraftBody")
        body.BaseFeature = base_feat
        tmp.recompute()
        dr = body.newObject("PartDesign::Draft", "DraftOp")
        dr.Base = (base_feat, [f"Face{idx}" for idx, _ in matched_faces])
        dr.NeutralPlane = (base_feat, [f"Face{neutral_idx}"])
        dr.Angle = angle_deg
        # Determine direction: moving along +pull away from neutral plane tapers inward
        dr.Reversed = _v_dot(pull, ref_plane_normal) < 0.0
        tmp.recompute()
        if dr.Shape.isNull() or dr.Shape.Volume <= 0:
            raise ValueError("PartDesign::Draft produced empty shape")
        # Sanity check: inward taper reduces volume near +pull side
        return _solid_clean(dr.Shape.copy())
    finally:
        App.closeDocument(tmp.Name)


def _rotation_axis_from_spec(axis_spec: dict[str, Any]) -> tuple[App.Vector, App.Vector]:
    datums = axis_spec.get("datums")
    if isinstance(datums, list) and len(datums) == 2:
        pair = frozenset(str(d) for d in datums)
        if pair == frozenset({"top", "right"}):
            return App.Vector(0, 0, 0), App.Vector(0, 0, 1)
        if pair == frozenset({"front", "right"}):
            return App.Vector(0, 0, 0), App.Vector(0, 1, 0)
        if pair == frozenset({"front", "top"}):
            return App.Vector(0, 0, 0), App.Vector(1, 0, 0)
    pt = axis_spec.get("point", [0.0, 0.0, 0.0])
    dv = axis_spec.get("dir", [0.0, 0.0, 1.0])
    return (
        App.Vector(float(pt[0]) * M_TO_MM, float(pt[1]) * M_TO_MM, float(pt[2]) * M_TO_MM),
        _to_vec(_v_norm((float(dv[0]), float(dv[1]), float(dv[2])))),
    )


def _hole_points_and_axis(node: dict[str, Any]) -> tuple[list[App.Vector], tuple[float, float, float]]:
    if isinstance(node.get("points"), list) and node["points"]:
        pts = [
            App.Vector(float(p[0]) * M_TO_MM, float(p[1]) * M_TO_MM, float(p[2]) * M_TO_MM)
            for p in node["points"]
        ]
        raw_axis = node.get("axis", [0.0, 0.0, -1.0])
        axis = _v_norm((float(raw_axis[0]), float(raw_axis[1]), float(raw_axis[2])))
        return pts, axis
    if isinstance(node.get("point"), list) and len(node["point"]) == 3:
        p = node["point"]
        pts = [App.Vector(float(p[0]) * M_TO_MM, float(p[1]) * M_TO_MM, float(p[2]) * M_TO_MM)]
        raw_axis = node.get("axis", [0.0, 0.0, -1.0])
        axis = _v_norm((float(raw_axis[0]), float(raw_axis[1]), float(raw_axis[2])))
        return pts, axis
    on = node.get("on") or {}
    datum = str(on.get("datum", "front"))
    offset_mm = float(on.get("offset", 0.0) or 0.0) * M_TO_MM
    cx, cy = node.get("center", [0.0, 0.0])
    nd = DATUM_NORMALS.get(datum, (0.0, 0.0, 1.0))
    xdir, ydir = DATUM_FRAMES.get(datum, ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
    origin_mm = _v_scale(nd, offset_mm)
    pt = _local_to_world_mm(float(cx), float(cy), origin_mm, xdir, ydir)
    axis = _v_scale(nd, -1.0)
    return [pt], axis


def _solid_clean(shape: Part.Shape) -> Part.Shape:
    if hasattr(shape, "Solids") and shape.Solids:
        if len(shape.Solids) == 1:
            return shape.Solids[0]
    return shape


def _compile_part_shape(graph: dict[str, Any]) -> tuple[Part.Shape, list[dict[str, Any]]]:
    basis = str(graph.get("extrude_direction_basis", "sketch_frame"))
    nodes = graph.get("nodes") or []
    nodes_by_id: dict[str, dict[str, Any]] = {}
    sketches: dict[str, tuple[list[Part.Wire], Any]] = {}
    surfaces: dict[str, tuple[Part.Face, tuple[float, float, float]]] = {}
    bodies: dict[str, Part.Shape] = {}
    feature_tools: dict[str, tuple[str, list[Part.Shape]]] = {}
    metadata_notes: list[dict[str, Any]] = []
    active_solid: Part.Shape | None = None

    for node in nodes:
        if not isinstance(node, dict):
            continue
        nid = str(node.get("id", ""))
        ntype = str(node.get("type", ""))
        nodes_by_id[nid] = node

        if ntype == "sketch":
            sketches[nid] = _build_sketch_wires(node)

        elif ntype == "box":
            w_mm = float(node["width"]) * M_TO_MM
            d_mm = float(node["depth"]) * M_TO_MM
            h_mm = float(node["height"]) * M_TO_MM
            ref = node.get("ref") or {}
            datum = str(ref.get("datum", "front"))
            offset_mm = float(ref.get("offset", 0.0) or 0.0) * M_TO_MM
            nd = DATUM_NORMALS.get(datum, (0.0, 0.0, 1.0))
            xdir, ydir = DATUM_FRAMES.get(datum, ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
            origin = _v_scale(nd, offset_mm)
            hw, hd = w_mm * 0.5, d_mm * 0.5
            pts = [
                _to_vec(_v_add(origin, _v_add(_v_scale(xdir, -hw), _v_scale(ydir, -hd)))),
                _to_vec(_v_add(origin, _v_add(_v_scale(xdir, hw), _v_scale(ydir, -hd)))),
                _to_vec(_v_add(origin, _v_add(_v_scale(xdir, hw), _v_scale(ydir, hd)))),
                _to_vec(_v_add(origin, _v_add(_v_scale(xdir, -hw), _v_scale(ydir, hd)))),
            ]
            pts.append(pts[0])
            face = Part.Face(Part.makePolygon(pts))
            tool = _solid_clean(face.extrude(_to_vec(_v_scale(nd, h_mm))))
            bodies[nid] = tool
            if active_solid is None or bool(node.get("merge_result", True)) is False:
                active_solid = tool
            else:
                active_solid = _solid_clean(active_solid.fuse(tool))

        elif ntype == "extrude":
            sk_id = str(node["sketch"])
            wires, _ = sketches[sk_id]
            face = _face_from_wires(wires)
            direction = _resolve_extrude_dir(node, nodes_by_id[sk_id], basis)
            op = str(node.get("operation", "boss"))
            end_cond = str(node.get("end") or node.get("end_condition") or "blind")

            if end_cond == "mid_plane":
                depth_mm = float(node["depth"]) * M_TO_MM
                shifted = face.copy()
                shifted.translate(_to_vec(_v_scale(direction, -0.5 * depth_mm)))
                tool = _solid_clean(shifted.extrude(_to_vec(_v_scale(direction, depth_mm))))
            elif end_cond == "through_all":
                span = _shape_span(active_solid) * 4.0
                shifted = face.copy()
                shifted.translate(_to_vec(_v_scale(direction, -0.5)))
                tool = _solid_clean(shifted.extrude(_to_vec(_v_scale(direction, span + 1.0))))
            else:
                depth_mm = float(node["depth"]) * M_TO_MM
                if op == "cut":
                    shifted = face.copy()
                    shifted.translate(_to_vec(_v_scale(direction, -0.1)))
                    tool = _solid_clean(shifted.extrude(_to_vec(_v_scale(direction, depth_mm + 0.1))))
                else:
                    tool = _solid_clean(face.extrude(_to_vec(_v_scale(direction, depth_mm))))

            if op == "boss":
                merge = bool(node.get("merge_result", True))
                bodies[nid] = tool
                feature_tools[nid] = ("boss", [tool])
                if active_solid is None or not merge:
                    if active_solid is None:
                        active_solid = tool
                else:
                    active_solid = _solid_clean(active_solid.fuse(tool))
            else:
                if active_solid is None:
                    raise ValueError(f"extrude cut {nid!r} has no active solid")
                feature_tools[nid] = ("cut", [tool])
                active_solid = _solid_clean(active_solid.cut(tool))
                bodies[nid] = active_solid

        elif ntype == "revolve":
            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            origin_mm, xdir, ydir, _ = frame
            face = _face_from_wires(wires)
            axis_spec = node["axis"]
            p1 = _local_to_world_mm(float(axis_spec["x1"]), float(axis_spec["y1"]), origin_mm, xdir, ydir)
            p2 = _local_to_world_mm(float(axis_spec["x2"]), float(axis_spec["y2"]), origin_mm, xdir, ydir)
            axis_dir = p2.sub(p1)
            axis_dir.normalize()
            angle_deg = math.degrees(float(node.get("angle", 2.0 * math.pi)))
            tool = _solid_clean(face.revolve(p1, axis_dir, angle_deg))
            op = str(node.get("operation", "boss"))
            feature_tools[nid] = (op, [tool])
            if op == "boss":
                bodies[nid] = tool
                if active_solid is None or bool(node.get("merge_result", True)) is False:
                    if active_solid is None:
                        active_solid = tool
                else:
                    active_solid = _solid_clean(active_solid.fuse(tool))
            else:
                if active_solid is None:
                    raise ValueError(f"revolve cut {nid!r} has no active solid")
                active_solid = _solid_clean(active_solid.cut(tool))
                bodies[nid] = active_solid

        elif ntype == "hole":
            if active_solid is None:
                raise ValueError(f"hole {nid!r} has no active solid")
            r_mm = float(node["diameter"]) * 0.5 * M_TO_MM
            through = bool(node.get("through", False))
            pts, axis = _hole_points_and_axis(node)
            tools: list[Part.Shape] = []
            span = _shape_span(active_solid) * 4.0
            for pt in pts:
                if through:
                    base = pt.add(_to_vec(_v_scale(axis, -span * 0.5)))
                    height = span
                else:
                    depth_mm = float(node["depth"]) * M_TO_MM
                    base = pt.add(_to_vec(_v_scale(axis, -0.1)))
                    height = depth_mm + 0.1
                cyl = Part.makeCylinder(r_mm, height, base, _to_vec(axis))
                tools.append(cyl)
                active_solid = _solid_clean(active_solid.cut(cyl))
            feature_tools[nid] = ("cut", tools)
            bodies[nid] = active_solid
            if isinstance(node.get("thread"), dict):
                metadata_notes.append({"node_id": nid, "kind": "hole_thread", "thread": node["thread"]})

        elif ntype == "circular_pattern":
            if active_solid is None:
                raise ValueError(f"circular_pattern {nid!r} has no active solid")
            feat_id = str(node.get("feature") or "")
            if feat_id not in feature_tools:
                raise ValueError(f"circular_pattern {nid!r} references unknown feature {feat_id!r}")
            op, seed_tools = feature_tools[feat_id]
            count = int(node["count"])
            angle_deg = float(node.get("angle_deg", 360.0))
            step_deg = 360.0 / count if abs(angle_deg - 360.0) < 1e-6 else angle_deg / max(count - 1, 1)
            ax_pt, ax_dir = _rotation_axis_from_spec(node.get("axis") or {})
            for k in range(1, count):
                ang = k * step_deg
                for st in seed_tools:
                    inst = st.copy()
                    inst.rotate(ax_pt, ax_dir, ang)
                    if op == "cut":
                        active_solid = _solid_clean(active_solid.cut(inst))
                    else:
                        active_solid = _solid_clean(active_solid.fuse(inst))
            bodies[nid] = active_solid

        elif ntype == "fillet":
            if active_solid is None:
                raise ValueError(f"fillet {nid!r} has no active solid")
            edges = _match_edges(active_solid, node.get("edges") or [])
            r_mm = float(node["radius"]) * M_TO_MM
            active_solid = _solid_clean(active_solid.makeFillet(r_mm, edges))
            bodies[nid] = active_solid

        elif ntype == "chamfer":
            if active_solid is None:
                raise ValueError(f"chamfer {nid!r} has no active solid")
            edges = _match_edges(active_solid, node.get("edges") or [])
            d1_mm = float(node["distance"]) * M_TO_MM
            if isinstance(node.get("distance2"), (int, float)):
                d2_mm = float(node["distance2"]) * M_TO_MM
            elif isinstance(node.get("angle"), (int, float)):
                d2_mm = d1_mm * math.tan(float(node["angle"]))
            else:
                d2_mm = d1_mm
            active_solid = _solid_clean(active_solid.makeChamfer(d1_mm, d2_mm, edges))
            bodies[nid] = active_solid

        elif ntype == "surface_planar":
            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            _, _, _, normal = frame
            face = _face_from_wires(wires)
            surfaces[nid] = (face, normal)

        elif ntype == "surface_cut":
            if active_solid is None:
                raise ValueError(f"surface_cut {nid!r} has no active solid")
            sf_id = str(node["surface"])
            face, normal = surfaces[sf_id]
            side = str(node.get("side", "positive"))
            cut_dir = normal if side == "positive" else _v_scale(normal, -1.0)
            span = _shape_span(active_solid) * 4.0
            tool = _solid_clean(face.extrude(_to_vec(_v_scale(cut_dir, span))))
            active_solid = _solid_clean(active_solid.cut(tool))
            bodies[nid] = active_solid

        elif ntype == "surface_sweep":
            sk_id = str(node["sketch"])
            path_id = str(node["path"])
            prof_wires, _ = sketches[sk_id]
            path_wires, _ = sketches[path_id]
            shell = path_wires[0].makePipeShell(prof_wires, False, True)
            surfaces[nid] = (shell, (0.0, 0.0, 1.0))

        elif ntype == "trim_surface":
            from BOPTools import SplitAPI

            src_id = str((node.get("surface_bodies") or [""])[0])
            tool_id = str(node["trim_tool"])
            surf, surf_norm = surfaces[src_id]
            tool_surf, _ = surfaces[tool_id]
            sliced = SplitAPI.slice(surf, [tool_surf], "Standard", 1e-4)
            faces = list(sliced.Faces)
            if not faces:
                raise ValueError(f"trim_surface {nid!r} produced no split faces")
            pick_pts = [
                App.Vector(float(p[0]) * M_TO_MM, float(p[1]) * M_TO_MM, float(p[2]) * M_TO_MM)
                for p in (node.get("pick_points") or [])
            ]
            mode = str(node.get("keep_or_remove", "keep" if node.get("keep", True) else "remove"))
            picked_indices: set[int] = set()
            for pp in pick_pts:
                vtx = Part.Vertex(pp)
                best_i = min(range(len(faces)), key=lambda i: vtx.distToShape(faces[i])[0])
                picked_indices.add(best_i)
            kept = (
                [faces[i] for i in range(len(faces)) if i in picked_indices]
                if mode == "keep"
                else [faces[i] for i in range(len(faces)) if i not in picked_indices]
            )
            if not kept:
                raise ValueError(f"trim_surface {nid!r} kept zero faces")
            result_surf = kept[0] if len(kept) == 1 else Part.makeShell(kept)
            surfaces[nid] = (result_surf, surf_norm)

        elif ntype == "thicken":
            sf_id = str(node["surface"])
            face, _ = surfaces[sf_id]
            t_mm = float(node["thickness"]) * M_TO_MM
            side = str(node.get("side", "side1"))
            if side == "both":
                # D6: side="both" => T each side, total 2T
                s_neg = face.makeOffsetShape(-t_mm, 1e-4, fill=False)
                tool = _solid_clean(s_neg.makeOffsetShape(2.0 * t_mm, 1e-4, fill=True))
            elif side == "side2":
                tool = _solid_clean(face.makeOffsetShape(-t_mm, 1e-4, fill=True))
            else:
                tool = _solid_clean(face.makeOffsetShape(t_mm, 1e-4, fill=True))
            bodies[nid] = tool
            if active_solid is None:
                active_solid = tool

        elif ntype == "var_fillet":
            if active_solid is None:
                raise ValueError(f"var_fillet {nid!r} has no active solid")
            active_solid = _apply_var_fillet(active_solid, node)
            bodies[nid] = active_solid

        elif ntype == "loft":
            prof_ids = [str(pid) for pid in (node.get("profiles") or [])]
            wires = [sketches[pid][0][0] for pid in prof_ids]
            tool = _solid_clean(Part.makeLoft(wires, True, False))
            bodies[nid] = tool
            feature_tools[nid] = ("boss", [tool])
            if active_solid is None or bool(node.get("merge_result", True)) is False:
                if active_solid is None:
                    active_solid = tool
            else:
                active_solid = _solid_clean(active_solid.fuse(tool))

        elif ntype == "shell":
            if active_solid is None:
                raise ValueError(f"shell {nid!r} has no active solid")
            t_mm = float(node["thickness"]) * M_TO_MM
            rem = [f for _, f in _match_faces(active_solid, node.get("remove_faces") or [])]
            active_solid = _solid_clean(active_solid.makeThickness(rem, -t_mm, 1e-3))
            bodies[nid] = active_solid

        elif ntype == "draft":
            if active_solid is None:
                raise ValueError(f"draft {nid!r} has no active solid")
            active_solid = _apply_draft(active_solid, node)
            bodies[nid] = active_solid

        elif ntype == "rib":
            if active_solid is None:
                raise ValueError(f"rib {nid!r} has no active solid")
            sk_id = str(node["sketch"])
            sk_node = nodes_by_id[sk_id]
            wires, frame = sketches[sk_id]
            origin_mm, xdir, ydir, normal = frame
            t_mm = float(node["thickness"]) * M_TO_MM
            direction_mode = str(node.get("direction", "normal_to_sketch"))
            thickness_side = str(node.get("thickness_side", "both"))
            if node.get("symmetric"):
                thickness_side = "both"
            bb = active_solid.BoundBox
            span = _shape_span(active_solid) * 2.0

            if direction_mode == "normal_to_sketch":
                # Offset each line edge in-plane laterally by t_mm
                edge = wires[0].Edges[0]
                p0 = edge.valueAt(edge.FirstParameter)
                p1 = edge.valueAt(edge.LastParameter)
                ev = p1.sub(p0)
                ev.normalize()
                nvec = _to_vec(normal)
                lat = nvec.cross(ev)
                lat.normalize()
                if thickness_side == "both":
                    off_pos, off_neg = 0.5 * t_mm, -0.5 * t_mm
                else:
                    tdir = node.get("thickness_direction")
                    if isinstance(tdir, list) and len(tdir) == 3:
                        tv = _to_vec(_v_norm((float(tdir[0]), float(tdir[1]), float(tdir[2]))))
                        if tv.dot(lat) < 0:
                            lat = lat * -1.0
                    elif thickness_side == "side2":
                        lat = lat * -1.0
                    off_pos, off_neg = t_mm, 0.0
                c0 = p0.add(lat * off_neg)
                c1 = p1.add(lat * off_neg)
                c2 = p1.add(lat * off_pos)
                c3 = p0.add(lat * off_pos)
                strip = Part.Face(Part.makePolygon([c0, c1, c2, c3, c0]))
                rib_tool = _solid_clean(strip.extrude(_to_vec(_v_scale(normal, -span))))
                # Clip cleanly to inside the active solid's interior cavity using bounding box envelope
                # First find bottom floor Z (along normal) by keeping only material below sketch plane inside envelope
                rib_box = active_solid.BoundBox
                env = Part.makeBox(
                    rib_box.XLength,
                    rib_box.YLength,
                    rib_box.ZLength,
                    App.Vector(rib_box.XMin, rib_box.YMin, rib_box.ZMin),
                )
                rib_tool = _solid_clean(rib_tool.common(env))
            else:
                mdir = _v_norm(tuple(float(c) for c in node["material_direction"]))
                edge = wires[0].Edges[0]
                p0 = edge.valueAt(edge.FirstParameter)
                p1 = edge.valueAt(edge.LastParameter)
                if thickness_side == "both":
                    s0 = -0.5 * t_mm
                    thk = t_mm
                elif thickness_side == "side2":
                    s0 = -t_mm
                    thk = t_mm
                else:
                    s0 = 0.0
                    thk = t_mm
                base_edge = Part.makeLine(p0, p1)
                face = base_edge.extrude(_to_vec(_v_scale(mdir, span)))
                face.translate(_to_vec(_v_scale(normal, s0)))
                rib_tool = _solid_clean(face.extrude(_to_vec(_v_scale(normal, thk))))
                rib_box = active_solid.BoundBox
                env = Part.makeBox(
                    rib_box.XLength,
                    rib_box.YLength,
                    rib_box.ZLength,
                    App.Vector(rib_box.XMin, rib_box.YMin, rib_box.ZMin),
                )
                rib_tool = _solid_clean(rib_tool.common(env))

            active_solid = _solid_clean(active_solid.fuse(rib_tool))
            bodies[nid] = active_solid

        elif ntype == "mirror_body":
            plane_spec = node["plane"]
            dname = str(plane_spec.get("datum", "front"))
            offset_mm = float(plane_spec.get("offset", 0.0) or 0.0) * M_TO_MM
            nd = DATUM_NORMALS[dname]
            origin_v = _to_vec(_v_scale(nd, offset_mm))
            normal_v = _to_vec(nd)
            merge = bool(node.get("merge_solids", node.get("merge", False)))
            mirrored_list: list[Part.Shape] = []
            for bid in node.get("bodies") or []:
                src_body = bodies[str(bid)]
                m_body = _solid_clean(src_body.mirror(origin_v, normal_v))
                if merge:
                    active_solid = _solid_clean(src_body.fuse(m_body))
                else:
                    mirrored_list.append(m_body)
            if not merge and mirrored_list:
                active_solid = mirrored_list[0]
            bodies[nid] = active_solid

        elif ntype == "combine":
            main_id = str(node["main_body"])
            main = bodies[main_id]
            ctype = str(node.get("combine_type", "add"))
            for tid in node.get("tool_bodies") or []:
                tool = bodies[str(tid)]
                if ctype == "add":
                    main = _solid_clean(main.fuse(tool))
                elif ctype == "subtract":
                    main = _solid_clean(main.cut(tool))
                elif ctype == "common":
                    main = _solid_clean(main.common(tool))
            bodies[nid] = main
            active_solid = main

        elif ntype == "cosmetic_thread":
            if active_solid is None:
                raise ValueError(f"cosmetic_thread {nid!r} has no active solid")
            anchor = node.get("face") or {}
            if not _verify_cylindrical_face_anchor(active_solid, anchor):
                raise ValueError(f"cosmetic_thread {nid!r} cylinder anchor not found: {anchor}")
            metadata_notes.append({"node_id": nid, "kind": "cosmetic_thread", "designation": node.get("designation")})

        else:
            raise ValueError(f"Unsupported node type in L3 worker: {ntype!r} (id={nid!r})")

    if active_solid is None:
        raise ValueError("Part IR produced no solid geometry")
    return active_solid, metadata_notes


def _matrix_from_transform(transform: list[float], rotation_order: str = "row_major") -> App.Matrix:
    r = [float(x) for x in transform[:9]]
    tx, ty, tz = float(transform[9]) * M_TO_MM, float(transform[10]) * M_TO_MM, float(transform[11]) * M_TO_MM
    scale = float(transform[12])
    if rotation_order == "column_major":
        r00, r10, r20, r01, r11, r21, r02, r12, r22 = r
    else:
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = r
    return App.Matrix(
        r00 * scale, r01 * scale, r02 * scale, tx,
        r10 * scale, r11 * scale, r12 * scale, ty,
        r20 * scale, r21 * scale, r22 * scale, tz,
        0.0, 0.0, 0.0, 1.0,
    )


def _collect_assembly_leaves(
    graph: dict[str, Any],
    pkg_root: Path,
    parent_matrix: App.Matrix,
    prefix: str,
    leaves: list[tuple[str, Part.Shape]],
    notes: list[dict[str, Any]],
) -> None:
    for node in graph.get("nodes") or []:
        if not isinstance(node, dict):
            continue
        ntype = str(node.get("type", ""))
        nid = str(node.get("id", ""))
        if ntype == "component":
            mat = _matrix_from_transform(node["transform"], str(node.get("rotation_order", "row_major")))
            world_mat = parent_matrix.multiply(mat)
            label = f"{prefix}{nid}" if not prefix else f"{prefix}__{nid}"
            sub_graph = node.get("subassembly_graph")
            if isinstance(sub_graph, dict):
                _collect_assembly_leaves(sub_graph, pkg_root, world_mat, label, leaves, notes)
                continue
            source = node.get("source") or {}
            rel_path = source.get("path")
            if not rel_path:
                raise ValueError(f"component {nid!r} missing source.path")
            child_path = pkg_root / rel_path
            child_graph = json.loads(child_path.read_text(encoding="utf-8-sig"))
            if child_graph.get("document_type") == "assembly" or any(
                isinstance(n, dict) and n.get("type") == "component"
                for n in child_graph.get("nodes", [])
            ):
                _collect_assembly_leaves(child_graph, pkg_root, world_mat, label, leaves, notes)
            else:
                shape, part_notes = _compile_part_shape(child_graph)
                placed = shape.copy().transformGeometry(world_mat) if abs(world_mat.determinant() - 1.0) > 1e-6 else shape.copy()
                if abs(world_mat.determinant() - 1.0) <= 1e-6:
                    placed.Placement = App.Placement(world_mat)
                leaves.append((label, _solid_clean(placed)))
                notes.extend(part_notes)
        elif ntype == "mate":
            notes.append({"node_id": nid, "kind": "mate", "mate_type": node.get("mate_type")})


def _measure_solid_si(shape: Part.Shape) -> dict[str, Any]:
    solid = _solid_clean(shape)
    vol_mm3 = float(solid.Volume)
    area_mm2 = float(solid.Area)
    com = solid.CenterOfMass
    bb = shape.optimalBoundingBox()
    m = solid.MatrixOfInertia
    return {
        "volume_m3": vol_mm3 * 1e-9,
        "surface_area_m2": area_mm2 * 1e-6,
        "center_of_mass_m": [float(com.x) * 1e-3, float(com.y) * 1e-3, float(com.z) * 1e-3],
        "tight_bbox_m": {
            "min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
            "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3],
        },
        "bbox_is_conservative": False,
        "inertia_com_kg_m2": {
            "Ixx": float(m.A11) * MM5_TO_KG_M2,
            "Iyy": float(m.A22) * MM5_TO_KG_M2,
            "Izz": float(m.A33) * MM5_TO_KG_M2,
            "Ixy": float(m.A12) * MM5_TO_KG_M2,
            "Ixz": float(m.A13) * MM5_TO_KG_M2,
            "Iyz": float(m.A23) * MM5_TO_KG_M2,
            "inertia_product_sign": "physics",
        },
    }


def _combine_si(components: list[dict[str, Any]]) -> dict[str, Any]:
    total_vol = sum(c["volume_m3"] for c in components)
    total_area = sum(c["surface_area_m2"] for c in components)
    wcom = [0.0, 0.0, 0.0]
    bmin = [float("inf")] * 3
    bmax = [float("-inf")] * 3
    for c in components:
        for i in range(3):
            wcom[i] += c["volume_m3"] * c["center_of_mass_m"][i]
            bmin[i] = min(bmin[i], c["tight_bbox_m"]["min"][i])
            bmax[i] = max(bmax[i], c["tight_bbox_m"]["max"][i])
    com = [x / total_vol for x in wcom]
    ixx = iyy = izz = ixy = ixz = iyz = 0.0
    for c in components:
        mass = c["volume_m3"] * DENSITY_KG_M3
        ic = c["inertia_com_kg_m2"]
        rx = c["center_of_mass_m"][0] - com[0]
        ry = c["center_of_mass_m"][1] - com[1]
        rz = c["center_of_mass_m"][2] - com[2]
        ixx += ic["Ixx"] + mass * (ry * ry + rz * rz)
        iyy += ic["Iyy"] + mass * (rx * rx + rz * rz)
        izz += ic["Izz"] + mass * (rx * rx + ry * ry)
        ixy += ic["Ixy"] - mass * (rx * ry)
        ixz += ic["Ixz"] - mass * (rx * rz)
        iyz += ic["Iyz"] - mass * (ry * rz)
    return {
        "units": "meters",
        "density_kg_m3": DENSITY_KG_M3,
        "volume_m3": total_vol,
        "surface_area_m2": total_area,
        "center_of_mass_m": com,
        "tight_bbox_m": {"min": bmin, "max": bmax},
        "bbox_is_conservative": False,
        "inertia_com_kg_m2": {
            "Ixx": ixx,
            "Iyy": iyy,
            "Izz": izz,
            "Ixy": ixy,
            "Ixz": ixz,
            "Iyz": iyz,
            "inertia_product_sign": "physics",
        },
    }


def run_job(job_path: str) -> None:
    job = json.loads(Path(job_path).read_text(encoding="utf-8"))
    graph = job["graph"]
    out_fcstd = str(job["out_fcstd"])
    out_result = Path(job["out_result"])
    pkg_root = Path(job["package_root"]) if job.get("package_root") else Path.cwd()
    Path(out_fcstd).parent.mkdir(parents=True, exist_ok=True)
    out_result.parent.mkdir(parents=True, exist_ok=True)

    is_asm = graph.get("document_type") == "assembly" or any(
        isinstance(n, dict) and n.get("type") == "component"
        for n in graph.get("nodes", [])
    )

    doc = App.newDocument("CrossCADBuild")
    try:
        metadata_notes: list[dict[str, Any]] = []
        object_names: list[str] = []
        if is_asm:
            leaves: list[tuple[str, Part.Shape]] = []
            _collect_assembly_leaves(graph, pkg_root, App.Matrix(), "", leaves, metadata_notes)
            for label, shape in leaves:
                obj = doc.addObject("Part::Feature", label)
                obj.Shape = shape
                object_names.append(obj.Name)
        else:
            shape, metadata_notes = _compile_part_shape(graph)
            obj = doc.addObject("Part::Feature", "Result")
            obj.Shape = shape
            object_names.append(obj.Name)

        doc.recompute()
        doc.saveAs(out_fcstd)
    finally:
        App.closeDocument(doc.Name)

    # Mandatory final_reload from saved .FCStd file on disk
    reloaded = App.openDocument(out_fcstd)
    try:
        component_baselines: list[dict[str, Any]] = []
        for name in object_names:
            obj = reloaded.getObject(name)
            if obj is None or obj.Shape is None or obj.Shape.isNull():
                raise RuntimeError(f"final_reload missing solid object {name!r}")
            component_baselines.append(_measure_solid_si(obj.Shape))
        if len(component_baselines) == 1:
            baseline = {
                "units": "meters",
                "density_kg_m3": DENSITY_KG_M3,
                **component_baselines[0],
            }
        else:
            baseline = _combine_si(component_baselines)
        payload = {
            "ok": True,
            "verify_mode": "final_reload",
            "document_type": "assembly" if is_asm else "part",
            "fcstd_path": out_fcstd,
            "component_count": len(component_baselines),
            "baseline": baseline,
            "metadata_notes": metadata_notes,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    finally:
        App.closeDocument(reloaded.Name)


if __name__ == "__main__":
    _job_file = os.environ.get("CROSSCAD_JOB_FILE")
    if not _job_file and len(sys.argv) > 1:
        _job_file = sys.argv[-1]
    if not _job_file:
        raise SystemExit("CROSSCAD_JOB_FILE is required")
    run_job(_job_file)
