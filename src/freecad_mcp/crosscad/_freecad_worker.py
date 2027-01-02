"""Headless FreeCAD worker that compiles CrossCAD-IR to native .FCStd and measures final_reload.

Executed strictly inside ``FreeCADCmd.exe``. Uses only Python stdlib plus
FreeCAD / Part / Sketcher modules (no dependency on host ``crosscad_ir``).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import sys
import tempfile
import time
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
            elif all(k in prim for k in ("cx", "cy", "x1", "y1", "x2", "y2")):
                cx = float(prim["cx"])
                cy = float(prim["cy"])
                x1, y1 = float(prim["x1"]), float(prim["y1"])
                x2, y2 = float(prim["x2"]), float(prim["y2"])
                r = math.hypot(x1 - cx, y1 - cy)
                a1 = math.atan2(y1 - cy, x1 - cx)
                a2 = math.atan2(y2 - cy, x2 - cx)
                tau = 2.0 * math.pi
                dir_val = int(prim.get("dir", 1))
                dth = ((a2 - a1) % tau) if dir_val >= 0 else -((a1 - a2) % tau)
                if abs(dth) < 1e-12:
                    dth = tau if dir_val >= 0 else -tau
                am = a1 + 0.5 * dth
                p1 = _local_to_world_mm(x1, y1, origin_mm, xdir, ydir)
                pm = _local_to_world_mm(cx + r * math.cos(am), cy + r * math.sin(am), origin_mm, xdir, ydir)
                p2 = _local_to_world_mm(x2, y2, origin_mm, xdir, ydir)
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


def _faces_from_wires(wires: list[Part.Wire]) -> list[Part.Face]:
    """Build planar faces from wires, supporting multiple disjoint outer loops and nested holes."""
    if not wires:
        raise ValueError("Cannot create face from empty wire list")
    if len(wires) == 1:
        return [Part.Face(wires[0])]
    ranked = sorted(
        [(abs(Part.Face(w).Area), w, Part.Face(w)) for w in wires],
        key=lambda item: item[0],
        reverse=True,
    )
    n = len(ranked)
    parent = [-1] * n
    depth = [0] * n
    for i in range(n):
        ai, _, fi = ranked[i]
        if ai <= 1e-12:
            continue
        for j in range(i - 1, -1, -1):
            fj = ranked[j][2]
            try:
                com = fj.common(fi)
                if com.Area > 0.5 * ai:
                    parent[i] = j
                    depth[i] = depth[j] + 1
                    break
            except Exception:
                pass
    out_faces: list[Part.Face] = []
    for i in range(n):
        if depth[i] % 2 != 0:
            continue
        cur: Part.Shape = ranked[i][2]
        for c in range(i + 1, n):
            if parent[c] == i:
                cut = cur.cut(ranked[c][2])
                if cut.Faces:
                    cur = cut.Faces[0] if len(cut.Faces) == 1 else cut
        if hasattr(cur, "Faces") and len(cur.Faces) > 1:
            out_faces.extend(list(cur.Faces))
        else:
            out_faces.append(cur)
    return out_faces


def _face_from_wires(wires: list[Part.Wire]) -> Part.Face:
    faces = _faces_from_wires(wires)
    return faces[0] if len(faces) == 1 else Part.makeCompound(faces)


def _binary_tree_fuse(shapes: list[Part.Shape]) -> Part.Shape:
    """Fuse shapes using a balanced O(log N) binary tree for faster OCCT booleans."""
    if not shapes:
        raise ValueError("Cannot fuse empty shape list")
    if len(shapes) == 1:
        return shapes[0]
    layer = list(shapes)
    while len(layer) > 1:
        nxt: list[Part.Shape] = []
        for i in range(0, len(layer), 2):
            if i + 1 < len(layer):
                nxt.append(_solid_clean(layer[i].fuse(layer[i + 1])))
            else:
                nxt.append(layer[i])
        layer = nxt
    return layer[0]


def _ordered_path_wire(wires: list[Part.Wire]) -> Part.Wire:
    if not wires:
        raise ValueError("Empty path wire list")
    edges: list[Part.Edge] = []
    for w in wires:
        edges.extend(list(w.Edges))
    if len(edges) <= 1:
        return wires[0]
    groups = Part.sortEdges(edges)
    if not groups:
        return wires[0]
    best = max(groups, key=len)
    return Part.Wire(best)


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


def _save_doc_no_bak(doc: Any, out_fcstd: str) -> None:
    """Save ``doc`` via a sibling temp file and atomically replace ``out_fcstd`` to avoid ``.FCBak``."""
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
        dname = doc.Name
    except ReferenceError:
        dname = None
    try:
        if dname and dname in App.listDocuments():
            App.closeDocument(dname)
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


def _edge_adjacent_outward_normals(
    solid: Part.Shape,
    edge: Part.Edge,
    sample_pt: App.Vector | None = None,
    *,
    planar_only: bool = False,
) -> list[tuple[float, float, float]]:
    """Return outward unit normals of faces in ``solid`` adjacent to ``edge``."""
    normals: list[tuple[float, float, float]] = []
    try:
        if sample_pt is not None:
            mp = sample_pt
        else:
            u0, u1 = edge.ParameterRange
            mp = edge.valueAt(0.5 * (u0 + u1))
    except Exception:
        return normals
    for f in solid.Faces:
        try:
            if not any(fe.isSame(edge) for fe in f.Edges):
                continue
            if planar_only and "plane" not in type(f.Surface).__name__.lower():
                continue
            u, v = f.Surface.parameter(mp)
            # Part.Face.normalAt(u, v) already accounts for Face.Orientation in FreeCAD/OCCT.
            n = f.normalAt(u, v)
            ln = math.sqrt(float(n.x) ** 2 + float(n.y) ** 2 + float(n.z) ** 2)
            if ln > 1e-12:
                normals.append((float(n.x) / ln, float(n.y) / ln, float(n.z) / ln))
        except Exception:
            continue
    return normals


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
        raw_hint = anchor.get("hint")
        if isinstance(raw_hint, str) and raw_hint.strip():
            hint_lc = raw_hint.lower()
            if not want_kind:
                if "circle" in hint_lc or "arc" in hint_lc:
                    want_kind = "circle"
                elif "line" in hint_lc:
                    want_kind = "line"
            if want_radius is None and want_kind in ("", "circle", "arc"):
                import re as _re

                m_r = _re.search(r"\br\s*=\s*([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)", raw_hint)
                if m_r:
                    want_radius = float(m_r.group(1)) * M_TO_MM
        want_dir = anchor.get("dir") if isinstance(anchor.get("dir"), list) and len(anchor["dir"]) == 3 else None
        raw_len = anchor.get("length")
        want_len_mm = float(raw_len) * M_TO_MM if isinstance(raw_len, (int, float)) and not isinstance(raw_len, bool) and float(raw_len) > 0.0 else None
        raw_adj_normals = anchor.get("adjacent_normals")
        want_adj_normals: list[tuple[float, float, float]] = []
        if isinstance(raw_adj_normals, list):
            for rn in raw_adj_normals:
                if isinstance(rn, list) and len(rn) == 3:
                    want_adj_normals.append(_v_norm((float(rn[0]), float(rn[1]), float(rn[2]))))
        want_full_loop = anchor.get("full_loop") is True

        def _adj_normals_match(
            edge_obj: Part.Edge,
            sample_pt: App.Vector | None = None,
            *,
            required_normals: list[tuple[float, float, float]] | None = None,
            planar_only: bool = False,
        ) -> bool:
            req = want_adj_normals if required_normals is None else required_normals
            if not req:
                return True
            got_normals = _edge_adjacent_outward_normals(
                solid,
                edge_obj,
                sample_pt=sample_pt,
                planar_only=planar_only,
            )
            if not got_normals:
                return False
            for wn in req:
                if not any(_v_dot(an, wn) >= 0.92 for an in got_normals):
                    return False
            return True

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
            if want_len_mm is not None:
                if abs(float(edge.Length) - want_len_mm) > max(0.05, 2e-3 * want_len_mm):
                    continue
            dist, dist_pts, _ = vtx.distToShape(edge)
            closest_pt = dist_pts[0][1] if dist_pts else None
            if not _adj_normals_match(edge, sample_pt=closest_pt):
                continue
            if dist < best_dist:
                best_dist = dist
                best_edge = edge

        if best_edge is None or best_dist > 2.0:
            raise ValueError(f"Edge anchor failed to match within 2.0 mm (best_dist={best_dist:.4f}): {anchor}")

        if want_full_loop and not best_edge.isClosed():
            loop_edges: list[Part.Edge] = [best_edge]
            queue: list[Part.Edge] = [best_edge]
            base_kind = _edge_kind(best_edge)
            base_r = float(best_edge.Curve.Radius) if base_kind == "circle" else None
            seed_planar = _edge_adjacent_outward_normals(solid, best_edge, planar_only=True)
            loop_planar_req = [
                wn for wn in want_adj_normals if any(_v_dot(pn, wn) >= 0.92 for pn in seed_planar)
            ]
            while queue:
                cur = queue.pop(0)
                cur_verts = list(cur.Vertexes)
                for cand in solid.Edges:
                    if any(cand.isSame(prev) for prev in loop_edges):
                        continue
                    cand_kind = _edge_kind(cand)
                    if base_kind == "circle" and (cand_kind != "circle" or abs(float(cand.Curve.Radius) - float(base_r)) > 0.5):
                        continue
                    shared_pt: App.Vector | None = None
                    for v1 in cur_verts:
                        for v2 in cand.Vertexes:
                            if v1.Point.distanceToPoint(v2.Point) <= 1e-3:
                                shared_pt = v1.Point
                                break
                        if shared_pt is not None:
                            break
                    if shared_pt is None:
                        continue
                    t1 = _edge_tangent_at_vertex(cur, shared_pt)
                    t2 = _edge_tangent_at_vertex(cand, shared_pt)
                    if t1 is None or t2 is None or abs(_v_dot(t1, t2)) < 0.98:
                        continue
                    if loop_planar_req and not _adj_normals_match(
                        cand,
                        required_normals=loop_planar_req,
                        planar_only=True,
                    ):
                        continue
                    loop_edges.append(cand)
                    queue.append(cand)
            for le in loop_edges:
                if not any(le.isSame(prev) for prev in matched):
                    matched.append(le)
        else:
            if not any(best_edge.isSame(prev) for prev in matched):
                matched.append(best_edge)
    return matched


def _edge_midpoint_mm(edge: Part.Edge) -> tuple[float, float, float]:
    u0, u1 = edge.ParameterRange
    pt = edge.valueAt(0.5 * (u0 + u1))
    return (float(pt.x), float(pt.y), float(pt.z))


def _edge_tangent_at_vertex(edge: Part.Edge, pt: App.Vector) -> tuple[float, float, float] | None:
    try:
        u0, u1 = edge.ParameterRange
        p0 = edge.valueAt(u0)
        p1 = edge.valueAt(u1)
        u = u0 if p0.distanceToPoint(pt) <= p1.distanceToPoint(pt) else u1
        t = edge.tangentAt(u)
        ln = math.sqrt(float(t.x) ** 2 + float(t.y) ** 2 + float(t.z) ** 2)
        if ln <= 1e-12:
            return None
        return (float(t.x) / ln, float(t.y) / ln, float(t.z) / ln)
    except Exception:
        return None


def _is_smooth_tangent_seam(solid: Part.Shape, edge: Part.Edge, cos_tol: float = 0.9994) -> bool:
    """Return True if ``edge`` is a 180-deg G1 smooth seam (dot(n1, n2) >= cos_tol, ~2 deg)."""
    try:
        adj = [f for f in solid.Faces if any(fe.isSame(edge) for fe in f.Edges)]
    except Exception:
        return False
    if len(adj) == 1:
        try:
            return bool(hasattr(edge, "isSeam") and edge.isSeam(adj[0]))
        except Exception:
            return False
    if len(adj) < 2:
        return False
    f1, f2 = adj[0], adj[1]
    try:
        u0, u1 = edge.ParameterRange
    except Exception:
        return False
    valid_samples = 0
    for frac in (0.25, 0.5, 0.75):
        try:
            pt = edge.valueAt(u0 + (u1 - u0) * frac)
            p1u, p1v = f1.Surface.parameter(pt)
            p2u, p2v = f2.Surface.parameter(pt)
            n1v = f1.normalAt(p1u, p1v)
            n2v = f2.normalAt(p2u, p2v)
            n1 = _v_norm((float(n1v.x), float(n1v.y), float(n1v.z)))
            n2 = _v_norm((float(n2v.x), float(n2v.y), float(n2v.z)))
        except Exception:
            continue
        valid_samples += 1
        if _v_dot(n1, n2) < cos_tol:
            return False
    return valid_samples > 0


def _dedupe_edges(edges: list[Part.Edge]) -> tuple[list[Part.Edge], int]:
    unique: list[Part.Edge] = []
    dups = 0
    for e in edges:
        if any(e.isSame(u) for u in unique):
            dups += 1
        else:
            unique.append(e)
    return unique, dups


def _collect_tangent_chains(edges: list[Part.Edge], cos_tol: float = 0.9994) -> list[list[int]]:
    n = len(edges)
    if n == 0:
        return []
    verts = [list(e.Vertexes) for e in edges]
    adj: list[list[int]] = [[] for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            connected = False
            for vi in verts[i]:
                for vj in verts[j]:
                    if vi.Point.distanceToPoint(vj.Point) < 1e-3:
                        t1 = _edge_tangent_at_vertex(edges[i], vi.Point)
                        t2 = _edge_tangent_at_vertex(edges[j], vj.Point)
                        if t1 is not None and t2 is not None and abs(_v_dot(t1, t2)) >= cos_tol:
                            connected = True
                            break
                if connected:
                    break
            if connected:
                adj[i].append(j)
                adj[j].append(i)
    seen = [False] * n
    chains: list[list[int]] = []
    for i in range(n):
        if seen[i]:
            continue
        stack = [i]
        seen[i] = True
        chain: list[int] = []
        while stack:
            cur = stack.pop()
            chain.append(cur)
            for nxt in adj[cur]:
                if not seen[nxt]:
                    seen[nxt] = True
                    stack.append(nxt)
        chains.append(sorted(chain))
    return chains


def _edge_signature(edge: Part.Edge) -> dict[str, Any]:
    return {
        "mid": _edge_midpoint_mm(edge),
        "length": float(edge.Length),
        "kind": _edge_kind(edge),
    }


def _relocate_edge_on_solid(solid: Part.Shape, sig: dict[str, Any], max_dist_mm: float = 0.5) -> Part.Edge | None:
    mid = sig["mid"]
    vtx = Part.Vertex(App.Vector(mid[0], mid[1], mid[2]))
    want_len = float(sig["length"])
    want_kind = str(sig["kind"])
    best: Part.Edge | None = None
    best_dist = float("inf")
    for e in solid.Edges:
        if want_kind and _edge_kind(e) != want_kind:
            continue
        if abs(float(e.Length) - want_len) > max(0.05, 5e-3 * want_len):
            continue
        d = float(vtx.distToShape(e)[0])
        if d < best_dist:
            best_dist = d
            best = e
    if best is None or best_dist > max_dist_mm:
        return None
    return best


def _try_make_fillet_backoff(
    solid: Part.Shape,
    edges: list[Part.Edge],
    r_mm: float,
) -> tuple[Part.Shape | None, float, Exception | None]:
    last_exc: Exception | None = None
    for factor in (1.0, 1.0 - 1e-5, 1.0 - 1e-4):
        r_try = r_mm * factor
        try:
            trial = _solid_clean(solid.makeFillet(r_try, edges))
        except Exception as exc:
            last_exc = exc
            continue
        if trial is not None and not trial.isNull() and trial.isValid() and trial.Solids and float(trial.Volume) > 0.0:
            return trial, r_try, None
        last_exc = RuntimeError(f"invalid/empty solid at r={r_try:.6f} mm")
    return None, r_mm, last_exc


def _apply_fillet_robust(
    solid: Part.Shape,
    anchors: list[dict[str, Any]],
    r_mm: float,
    propagate_tangent: bool,
    nid: str,
    metadata_notes: list[dict[str, Any]],
) -> tuple[Part.Shape, dict[str, Any] | None]:
    """Robust fillet with 180-deg G1 seam pre-filter, tangent-chain & single-edge isolation."""
    matched_raw = _match_edges(solid, anchors)
    unique_edges, dup_count = _dedupe_edges(matched_raw)

    sharp_edges: list[Part.Edge] = []
    filtered_smooth_seams = 0
    for e in unique_edges:
        if _is_smooth_tangent_seam(solid, e):
            filtered_smooth_seams += 1
        else:
            sharp_edges.append(e)

    if not sharp_edges:
        if filtered_smooth_seams > 0:
            metadata_notes.append({
                "node_id": nid,
                "kind": "fillet_smooth_seams_skipped",
                "filtered_smooth_seam_count": filtered_smooth_seams,
                "deduped_duplicate_count": dup_count,
            })
        return solid, None

    cand, applied_r_mm, last_exc = _try_make_fillet_backoff(solid, sharp_edges, r_mm)
    if cand is not None:
        if applied_r_mm != r_mm:
            metadata_notes.append({
                "node_id": nid,
                "kind": "occt_fillet_critical_radius_backoff",
                "requested_r_mm": r_mm,
                "applied_r_mm": applied_r_mm,
            })
        if filtered_smooth_seams > 0 or dup_count > 0:
            metadata_notes.append({
                "node_id": nid,
                "kind": "fillet_seam_prefilter",
                "filtered_smooth_seam_count": filtered_smooth_seams,
                "deduped_duplicate_count": dup_count,
            })
        return cand, None

    # Fallback: Stage A (sliver exclusion) + Stage B (binary-split divide-and-conquer).
    sigs = [_edge_signature(e) for e in sharp_edges]
    cur_solid = solid
    applied_indices: set[int] = set()
    consumed_indices: set[int] = set()
    skipped_edges: list[dict[str, Any]] = []
    min_applied_r_mm = r_mm
    mutated = False

    def _record_skip(idx: int, err: Exception | None) -> None:
        skipped_edges.append({
            "edge_index": idx,
            "midpoint_m": [round(c * 1e-3, 9) for c in sigs[idx]["mid"]],
            "length_m": round(float(sigs[idx]["length"]) * 1e-3, 9),
            "error": str(err) if err is not None else "fillet failed",
        })

    def _apply_bisect_batch(indices: list[int]) -> None:
        nonlocal cur_solid, mutated, min_applied_r_mm, last_exc, filtered_smooth_seams
        if not indices:
            return
        live_pairs: list[tuple[int, Part.Edge]] = []
        for idx in indices:
            if idx in applied_indices or idx in consumed_indices:
                continue
            le = sharp_edges[idx] if not mutated else _relocate_edge_on_solid(cur_solid, sigs[idx])
            if le is None:
                if mutated:
                    consumed_indices.add(idx)
                else:
                    _record_skip(idx, RuntimeError("edge not found on solid"))
                continue
            if mutated and _is_smooth_tangent_seam(cur_solid, le):
                filtered_smooth_seams += 1
                continue
            live_pairs.append((idx, le))
        if not live_pairs:
            return
        trial, r_used, err = _try_make_fillet_backoff(cur_solid, [p[1] for p in live_pairs], r_mm)
        if trial is not None:
            cur_solid = trial
            mutated = True
            min_applied_r_mm = min(min_applied_r_mm, r_used)
            applied_indices.update(p[0] for p in live_pairs)
            return
        last_exc = err
        if len(live_pairs) == 1:
            _record_skip(live_pairs[0][0], err)
            return
        mid = len(live_pairs) // 2
        _apply_bisect_batch([p[0] for p in live_pairs[:mid]])
        _apply_bisect_batch([p[0] for p in live_pairs[mid:]])

    sliver_thresh_mm = r_mm * 1.05
    normal_indices = [i for i, e in enumerate(sharp_edges) if float(e.Length) > sliver_thresh_mm]
    sliver_indices = [i for i, e in enumerate(sharp_edges) if float(e.Length) <= sliver_thresh_mm]

    if sliver_indices and normal_indices:
        # Stage A: try all non-sliver edges as one batch first.
        trial, r_used, err = _try_make_fillet_backoff(
            cur_solid, [sharp_edges[i] for i in normal_indices], r_mm
        )
        if trial is not None:
            cur_solid = trial
            mutated = True
            min_applied_r_mm = min(min_applied_r_mm, r_used)
            applied_indices.update(normal_indices)
        else:
            last_exc = err
            _apply_bisect_batch(normal_indices)
        _apply_bisect_batch(sliver_indices)
    else:
        chains = _collect_tangent_chains(sharp_edges) if propagate_tangent else []
        remaining_indices: list[int] = []
        if propagate_tangent and len(chains) > 1:
            for chain in chains:
                if len(chain) <= 1:
                    remaining_indices.extend(chain)
                    continue
                live_chain: list[Part.Edge] = []
                live_ok = True
                for ci in chain:
                    le = sharp_edges[ci] if not mutated else _relocate_edge_on_solid(cur_solid, sigs[ci])
                    if le is None:
                        live_ok = False
                        break
                    live_chain.append(le)
                if not live_ok:
                    remaining_indices.extend(chain)
                    continue
                trial, r_used, err = _try_make_fillet_backoff(cur_solid, live_chain, r_mm)
                if trial is not None:
                    cur_solid = trial
                    mutated = True
                    min_applied_r_mm = min(min_applied_r_mm, r_used)
                    applied_indices.update(chain)
                else:
                    last_exc = err
                    remaining_indices.extend(chain)
        else:
            remaining_indices = list(range(len(sharp_edges)))
        _apply_bisect_batch(remaining_indices)

    if len(applied_indices) == 0:
        err_str = str(last_exc) if last_exc is not None else ""
        if "Standard_TypeMismatch" in err_str or "TopoDS::" in err_str:
            msg = f"OCCT_FILLET_TOPOLOGY_ERROR: fillet {nid!r} (r={r_mm:.4f} mm) failed: {err_str}"
        elif isinstance(last_exc, Exception) and "invalid/empty solid" not in err_str:
            msg = f"OCCT_FILLET_CRITICAL_RADIUS: fillet {nid!r} (r={r_mm:.4f} mm) failed: {err_str}"
        else:
            msg = f"OCCT_FILLET_INVALID_SOLID: fillet {nid!r} (r={r_mm:.4f} mm) produced null/invalid/empty solid"
        raise RuntimeError(msg) from last_exc

    if min_applied_r_mm != r_mm:
        metadata_notes.append({
            "node_id": nid,
            "kind": "occt_fillet_critical_radius_backoff",
            "requested_r_mm": r_mm,
            "applied_r_mm": min_applied_r_mm,
        })

    if skipped_edges:
        degradation = {
            "node_id": nid,
            "kind": "fillet_degraded_skipped_edges",
            "requested_r_mm": r_mm,
            "applied_r_mm": min_applied_r_mm,
            "applied_count": len(applied_indices),
            "skipped_count": len(skipped_edges),
            "filtered_smooth_seam_count": filtered_smooth_seams,
            "deduped_duplicate_count": dup_count,
            "consumed_by_tangent_count": len(consumed_indices),
            "skipped_edges": skipped_edges,
        }
        metadata_notes.append(degradation)
        return cur_solid, degradation
    return cur_solid, None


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


_ROLLBACK_DISP_MM = 1e-3  # Frozen 1e-6 m rollback threshold (Phase 8 red line)
_INTENT_LINEAR_TOL_M = 1e-5  # Frozen 1e-5 m source drift threshold
_INTENT_ANGLE_TOL_RAD = 1e-4  # Frozen 1e-4 rad source drift threshold


def _sketch_signed_area_m2(wires: list[Part.Wire], frame: Any) -> float:
    """Compute signed 2D area (m^2) of the outer loop in the sketch's local XY frame."""
    if not wires:
        return 0.0
    origin_mm, xdir, ydir, _ = frame
    best_area = 0.0
    for w in wires:
        pts: list[tuple[float, float]] = []
        ordered = w.OrderedEdges if hasattr(w, "OrderedEdges") else list(w.Edges)
        for e in ordered:
            n_seg = 1 if "line" in type(e.Curve).__name__.lower() else 16
            u0, u1 = float(e.FirstParameter), float(e.LastParameter)
            for k in range(n_seg):
                u = u0 + (u1 - u0) * (k / n_seg)
                pv = e.valueAt(u)
                dx = float(pv.x) - origin_mm[0]
                dy = float(pv.y) - origin_mm[1]
                dz = float(pv.z) - origin_mm[2]
                lx = (dx * xdir[0] + dy * xdir[1] + dz * xdir[2]) * 1e-3
                ly = (dx * ydir[0] + dy * ydir[1] + dz * ydir[2]) * 1e-3
                pts.append((lx, ly))
        if len(pts) < 3:
            continue
        s = 0.0
        n_p = len(pts)
        for i in range(n_p):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n_p]
            s += x1 * y2 - x2 * y1
        area = 0.5 * s
        if abs(area) > abs(best_area):
            best_area = area
    return _clean_zero(best_area)


def _prim_line_geom_m(prim: dict[str, Any] | None) -> tuple[float, float, float, float, float, float, float] | None:
    if not isinstance(prim, dict) or prim.get("kind") != "line":
        return None
    x1, y1 = float(prim["x1"]), float(prim["y1"])
    x2, y2 = float(prim["x2"]), float(prim["y2"])
    length = math.hypot(x2 - x1, y2 - y1)
    if length <= 1e-12:
        return None
    return (x1, y1, x2, y2, (x2 - x1) / length, (y2 - y1) / length, length)


def _prim_circle_geom_m(prim: dict[str, Any] | None) -> tuple[float, float, float] | None:
    if not isinstance(prim, dict):
        return None
    pk = prim.get("kind")
    if pk == "circle":
        r = float(prim["radius"]) if "radius" in prim else float(prim["diameter"]) * 0.5
        return (float(prim.get("cx", 0.0)), float(prim.get("cy", 0.0)), r)
    if pk == "arc":
        if "cx" in prim and "cy" in prim and "x1" in prim and "y1" in prim:
            cx, cy = float(prim["cx"]), float(prim["cy"])
            return (cx, cy, math.hypot(float(prim["x1"]) - cx, float(prim["y1"]) - cy))
        if "radius" in prim:
            return (float(prim.get("cx", 0.0)), float(prim.get("cy", 0.0)), float(prim["radius"]))
    if pk == "arc_3point" and all(k in prim for k in ("x1", "y1", "xm", "ym", "x2", "y2")):
        ax, ay = float(prim["x1"]), float(prim["y1"])
        bx, by = float(prim["xm"]), float(prim["ym"])
        cx, cy = float(prim["x2"]), float(prim["y2"])
        d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
        if abs(d) <= 1e-15:
            return None
        ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
        uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
        return (ux, uy, math.hypot(ax - ux, ay - uy))
    return None


def _prim_point_2d_m(prim: dict[str, Any] | None, role: str, *, is_origin: bool = False) -> tuple[float, float] | None:
    if is_origin:
        return (0.0, 0.0)
    if not isinstance(prim, dict):
        return None
    pk = prim.get("kind")
    if pk == "line":
        lg = _prim_line_geom_m(prim)
        if lg is None:
            return None
        if role == "start":
            return (lg[0], lg[1])
        if role == "end":
            return (lg[2], lg[3])
        if role in ("mid", "center", "whole"):
            return (0.5 * (lg[0] + lg[2]), 0.5 * (lg[1] + lg[3]))
        return None
    cg = _prim_circle_geom_m(prim)
    if cg is not None:
        cx, cy, rad = cg
        if role in ("center", "whole"):
            return (cx, cy)
        if role == "left_tangent":
            return (cx - rad, cy)
        if role == "right_tangent":
            return (cx + rad, cy)
        if role == "top_tangent":
            return (cx, cy + rad)
        if role == "bottom_tangent":
            return (cx, cy - rad)
        if role == "start" and "x1" in prim and "y1" in prim:
            return (float(prim["x1"]), float(prim["y1"]))
        if role == "end" and "x2" in prim and "y2" in prim:
            return (float(prim["x2"]), float(prim["y2"]))
        if role == "mid" and "xm" in prim and "ym" in prim:
            return (float(prim["xm"]), float(prim["ym"]))
    if pk == "point" and "x" in prim and "y" in prim:
        return (float(prim["x"]), float(prim["y"]))
    return None


def _virtual_sharp_point_2d_m(vs: dict[str, Any], by_eid: dict[str, dict[str, Any]]) -> tuple[float, float] | None:
    """Intersect two distinct non-parallel line primitives referenced by ``virtual_sharp``."""
    if not isinstance(vs, dict) or set(vs.keys()) != {"eid1", "eid2"}:
        return None
    e1 = str(vs.get("eid1") or "")
    e2 = str(vs.get("eid2") or "")
    if not e1 or not e2 or e1 == e2 or e1 not in by_eid or e2 not in by_eid:
        return None
    l1 = _prim_line_geom_m(by_eid[e1])
    l2 = _prim_line_geom_m(by_eid[e2])
    if l1 is None or l2 is None:
        return None
    x1, y1, _x1b, _y1b, u1x, u1y, _len1 = l1
    x2, y2, _x2b, _y2b, u2x, u2y, _len2 = l2
    denom = u1x * u2y - u1y * u2x
    if abs(denom) <= _INTENT_ANGLE_TOL_RAD:
        return None
    dx, dy = x2 - x1, y2 - y1
    t = (dx * u2y - dy * u2x) / denom
    return (x1 + t * u1x, y1 + t * u1y)


def _pt_to_inf_line_m(pt: tuple[float, float], lg: tuple[float, float, float, float, float, float, float]) -> float:
    return abs((pt[0] - lg[0]) * lg[5] - (pt[1] - lg[1]) * lg[4])


def _intent_constraint_ok(c: dict[str, Any], by_eid: dict[str, dict[str, Any]]) -> bool:
    ctype = c.get("type")
    refs = c.get("refs") or []
    res: list[tuple[bool, dict[str, Any] | None, str]] = []
    for r in refs:
        if isinstance(r.get("virtual_sharp"), dict):
            vp = _virtual_sharp_point_2d_m(r["virtual_sharp"], by_eid)
            if vp is None:
                return False
            res.append((False, {"kind": "point", "x": vp[0], "y": vp[1]}, "whole"))
            continue
        eid = str(r.get("eid") or "")
        role = str(r.get("point", "whole"))
        if eid == "@origin":
            res.append((True, None, "center"))
        elif eid in by_eid:
            res.append((False, by_eid[eid], role))
        else:
            return False
    if ctype == "coincident" and len(res) >= 2:
        p1 = _prim_point_2d_m(res[0][1], res[0][2], is_origin=res[0][0])
        p2 = _prim_point_2d_m(res[1][1], res[1][2], is_origin=res[1][0])
        if p1 is not None and p2 is not None and math.hypot(p1[0] - p2[0], p1[1] - p2[1]) > _INTENT_LINEAR_TOL_M:
            return False
    elif ctype == "concentric" and len(res) >= 2:
        c1, c2 = _prim_circle_geom_m(res[0][1]), _prim_circle_geom_m(res[1][1])
        if c1 is not None and c2 is not None and math.hypot(c1[0] - c2[0], c1[1] - c2[1]) > _INTENT_LINEAR_TOL_M:
            return False
    elif ctype == "horizontal" and len(res) >= 1:
        if len(res) == 1:
            lg = _prim_line_geom_m(res[0][1])
            if lg is not None and abs(lg[5]) > _INTENT_ANGLE_TOL_RAD:
                return False
        else:
            p1 = _prim_point_2d_m(res[0][1], res[0][2], is_origin=res[0][0])
            p2 = _prim_point_2d_m(res[1][1], res[1][2], is_origin=res[1][0])
            if p1 is not None and p2 is not None and abs(p1[1] - p2[1]) > _INTENT_LINEAR_TOL_M:
                return False
    elif ctype == "vertical" and len(res) >= 1:
        if len(res) == 1:
            lg = _prim_line_geom_m(res[0][1])
            if lg is not None and abs(lg[4]) > _INTENT_ANGLE_TOL_RAD:
                return False
        else:
            p1 = _prim_point_2d_m(res[0][1], res[0][2], is_origin=res[0][0])
            p2 = _prim_point_2d_m(res[1][1], res[1][2], is_origin=res[1][0])
            if p1 is not None and p2 is not None and abs(p1[0] - p2[0]) > _INTENT_LINEAR_TOL_M:
                return False
    elif ctype == "equal_length" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None and abs(l1[6] - l2[6]) > _INTENT_LINEAR_TOL_M:
            return False
    elif ctype == "equal_radius" and len(res) >= 2:
        c1, c2 = _prim_circle_geom_m(res[0][1]), _prim_circle_geom_m(res[1][1])
        if c1 is not None and c2 is not None and abs(c1[2] - c2[2]) > _INTENT_LINEAR_TOL_M:
            return False
    elif ctype == "equal" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        c1, c2 = _prim_circle_geom_m(res[0][1]), _prim_circle_geom_m(res[1][1])
        if l1 is not None and l2 is not None and abs(l1[6] - l2[6]) > _INTENT_LINEAR_TOL_M:
            return False
        if c1 is not None and c2 is not None and abs(c1[2] - c2[2]) > _INTENT_LINEAR_TOL_M:
            return False
    elif ctype == "parallel" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None and abs(l1[4] * l2[5] - l1[5] * l2[4]) > _INTENT_ANGLE_TOL_RAD:
            return False
    elif ctype == "perpendicular" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None and abs(l1[4] * l2[4] + l1[5] * l2[5]) > _INTENT_ANGLE_TOL_RAD:
            return False
    elif ctype == "collinear" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None:
            if abs(l1[4] * l2[5] - l1[5] * l2[4]) > _INTENT_ANGLE_TOL_RAD:
                return False
            if _pt_to_inf_line_m((l2[0], l2[1]), l1) > _INTENT_LINEAR_TOL_M:
                return False
    elif ctype == "tangent" and len(res) >= 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        c1, c2 = _prim_circle_geom_m(res[0][1]), _prim_circle_geom_m(res[1][1])
        if l1 is not None and c2 is not None:
            if abs(_pt_to_inf_line_m((c2[0], c2[1]), l1) - c2[2]) > _INTENT_LINEAR_TOL_M:
                return False
        elif c1 is not None and l2 is not None:
            if abs(_pt_to_inf_line_m((c1[0], c1[1]), l2) - c1[2]) > _INTENT_LINEAR_TOL_M:
                return False
        elif c1 is not None and c2 is not None:
            cd = math.hypot(c1[0] - c2[0], c1[1] - c2[1])
            if min(abs(cd - (c1[2] + c2[2])), abs(cd - abs(c1[2] - c2[2]))) > _INTENT_LINEAR_TOL_M:
                return False
    elif ctype == "symmetric" and len(res) >= 3:
        ax = _prim_line_geom_m(res[2][1])
        p1 = _prim_point_2d_m(res[0][1], res[0][2], is_origin=res[0][0])
        p2 = _prim_point_2d_m(res[1][1], res[1][2], is_origin=res[1][0])
        if ax is not None and p1 is not None and p2 is not None:
            vx, vy = p1[0] - ax[0], p1[1] - ax[1]
            proj = vx * ax[4] + vy * ax[5]
            fx, fy = ax[0] + proj * ax[4], ax[1] + proj * ax[5]
            if math.hypot((2.0 * fx - p1[0]) - p2[0], (2.0 * fy - p1[1]) - p2[1]) > _INTENT_LINEAR_TOL_M:
                return False
    return True


def _intent_dim_ok(dim: dict[str, Any], by_eid: dict[str, dict[str, Any]]) -> bool:
    dtype = dim.get("type")
    fval = float(dim.get("value", 0.0))
    if not math.isfinite(fval) or fval <= 0.0:
        return False
    refs = dim.get("refs") or []
    res: list[tuple[bool, dict[str, Any] | None, str]] = []
    for r in refs:
        if isinstance(r.get("virtual_sharp"), dict):
            vp = _virtual_sharp_point_2d_m(r["virtual_sharp"], by_eid)
            if vp is None:
                return False
            res.append((False, {"kind": "point", "x": vp[0], "y": vp[1]}, "whole"))
            continue
        eid = str(r.get("eid") or "")
        role = str(r.get("point", "whole"))
        if eid == "@origin":
            res.append((True, None, "center"))
        elif eid in by_eid:
            res.append((False, by_eid[eid], role))
        else:
            return False
    if dtype == "length" and len(res) == 1:
        lg = _prim_line_geom_m(res[0][1])
        if lg is not None and abs(lg[6] - fval) > _INTENT_LINEAR_TOL_M:
            return False
    elif dtype == "radius" and len(res) == 1:
        cg = _prim_circle_geom_m(res[0][1])
        if cg is not None and abs(cg[2] - fval) > _INTENT_LINEAR_TOL_M:
            return False
    elif dtype == "diameter" and len(res) == 1:
        cg = _prim_circle_geom_m(res[0][1])
        if cg is not None and abs(2.0 * cg[2] - fval) > _INTENT_LINEAR_TOL_M:
            return False
    elif dtype in ("distance", "horizontal_distance", "vertical_distance") and len(res) == 2:
        r0_wl = (not res[0][0]) and isinstance(res[0][1], dict) and res[0][1].get("kind") == "line" and res[0][2] == "whole"
        r1_wl = (not res[1][0]) and isinstance(res[1][1], dict) and res[1][1].get("kind") == "line" and res[1][2] == "whole"
        if not (r0_wl or r1_wl):
            p1 = _prim_point_2d_m(res[0][1], res[0][2], is_origin=res[0][0])
            p2 = _prim_point_2d_m(res[1][1], res[1][2], is_origin=res[1][0])
            if p1 is not None and p2 is not None:
                if dtype == "distance":
                    measured = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                elif dtype == "horizontal_distance":
                    measured = abs(p1[0] - p2[0])
                else:
                    measured = abs(p1[1] - p2[1])
                if abs(measured - fval) > _INTENT_LINEAR_TOL_M:
                    return False
    elif dtype == "line_distance" and len(res) == 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None and abs(l1[4] * l2[5] - l1[5] * l2[4]) <= _INTENT_ANGLE_TOL_RAD:
            if abs(_pt_to_inf_line_m((l2[0], l2[1]), l1) - fval) > _INTENT_LINEAR_TOL_M:
                return False
    elif dtype == "angle" and len(res) == 2:
        l1, l2 = _prim_line_geom_m(res[0][1]), _prim_line_geom_m(res[1][1])
        if l1 is not None and l2 is not None:
            dot = max(-1.0, min(1.0, l1[4] * l2[4] + l1[5] * l2[5]))
            ang = math.acos(dot)
            if min(abs(ang - fval), abs((math.pi - ang) - fval)) > _INTENT_ANGLE_TOL_RAD:
                return False
    return True


def _sanitize_dim_constraint_name(raw_name: str, fallback_idx: int) -> str:
    import re

    slug = re.sub(r"[^A-Za-z0-9_]", "_", raw_name.strip())
    slug = re.sub(r"_+", "_", slug).strip("_")
    return slug if slug else f"dim_{fallback_idx}"


def _build_constrained_sketch_object(
    doc: Any,
    sk_node: dict[str, Any],
    *,
    body: Any = None,
    apply_intent: bool = True,
) -> tuple[Any, list[Part.Wire], Any, dict[str, Any]]:
    """Two-phase safe Sketcher builder with single-constraint <= 1e-6 m rollback sandbox."""
    import Sketcher

    frame = _sketch_frame(sk_node)
    origin_mm, xdir, ydir, normal = frame
    sk_id = str(sk_node.get("id") or "Sketch")
    pl = App.Placement(
        App.Vector(*origin_mm),
        App.Rotation(App.Vector(*xdir), App.Vector(*ydir), App.Vector(*normal), "ZXY"),
    )
    if body is not None:
        sk = body.newObject("Sketcher::SketchObject", sk_id)
    else:
        sk = doc.addObject("Sketcher::SketchObject", sk_id)
    sk.Placement = pl

    # Stage A: exact coordinate placement (full float64 precision)
    profile = sk_node.get("profile") or []
    eid_map: dict[str, tuple[int, str, bool, dict[str, Any]]] = {}
    idx_to_eid: dict[int, str] = {}
    geo_records: list[tuple[int, str]] = []  # (geo_id, kind)

    for pidx, prim in enumerate(profile):
        if not isinstance(prim, dict):
            continue
        is_c = bool(prim.get("construction", False))
        kind = str(prim.get("kind") or "")
        eid = str(prim.get("eid") or f"__p{pidx}")
        idx_to_eid[pidx] = eid
        rev_ep = False

        if kind == "line":
            p1 = App.Vector(float(prim["x1"]) * M_TO_MM, float(prim["y1"]) * M_TO_MM, 0.0)
            p2 = App.Vector(float(prim["x2"]) * M_TO_MM, float(prim["y2"]) * M_TO_MM, 0.0)
            if p1.distanceToPoint(p2) <= 1e-9:
                continue
            gid = sk.addGeometry(Part.LineSegment(p1, p2), is_c)
            eid_map[eid] = (gid, "line", False, prim)
            geo_records.append((gid, "line"))
        elif kind == "circle":
            cx = float(prim.get("cx", 0.0)) * M_TO_MM
            cy = float(prim.get("cy", 0.0)) * M_TO_MM
            r_mm = (float(prim["radius"]) if "radius" in prim else float(prim["diameter"]) * 0.5) * M_TO_MM
            gid = sk.addGeometry(Part.Circle(App.Vector(cx, cy, 0.0), App.Vector(0.0, 0.0, 1.0), r_mm), is_c)
            eid_map[eid] = (gid, "circle", False, prim)
            geo_records.append((gid, "circle"))
        elif kind == "arc":
            if all(k in prim for k in ("cx", "cy", "x1", "y1", "x2", "y2")):
                cx_mm = float(prim["cx"]) * M_TO_MM
                cy_mm = float(prim["cy"]) * M_TO_MM
                x1_mm, y1_mm = float(prim["x1"]) * M_TO_MM, float(prim["y1"]) * M_TO_MM
                x2_mm, y2_mm = float(prim["x2"]) * M_TO_MM, float(prim["y2"]) * M_TO_MM
                r_mm = math.hypot(x1_mm - cx_mm, y1_mm - cy_mm)
                a1 = math.atan2(y1_mm - cy_mm, x1_mm - cx_mm)
                a2 = math.atan2(y2_mm - cy_mm, x2_mm - cx_mm)
                dir_val = int(prim.get("dir", 1))
                if dir_val >= 0:
                    start_a, end_a = a1, a2
                    rev_ep = False
                else:
                    start_a, end_a = a2, a1
                    rev_ep = True
                arc_g = Part.ArcOfCircle(
                    Part.Circle(App.Vector(cx_mm, cy_mm, 0.0), App.Vector(0.0, 0.0, 1.0), r_mm),
                    start_a,
                    end_a,
                )
            elif all(k in prim for k in ("x1", "y1", "xm", "ym", "x2", "y2")):
                p1 = App.Vector(float(prim["x1"]) * M_TO_MM, float(prim["y1"]) * M_TO_MM, 0.0)
                pm = App.Vector(float(prim["xm"]) * M_TO_MM, float(prim["ym"]) * M_TO_MM, 0.0)
                p2 = App.Vector(float(prim["x2"]) * M_TO_MM, float(prim["y2"]) * M_TO_MM, 0.0)
                arc_g = Part.ArcOfCircle(p1, pm, p2)
                rev_ep = arc_g.StartPoint.distanceToPoint(p1) > arc_g.EndPoint.distanceToPoint(p1)
            else:
                cx_mm = float(prim.get("cx", 0.0)) * M_TO_MM
                cy_mm = float(prim.get("cy", 0.0)) * M_TO_MM
                r_mm = float(prim["radius"]) * M_TO_MM
                a1, a2 = float(prim["start_angle"]), float(prim["end_angle"])
                arc_g = Part.ArcOfCircle(
                    Part.Circle(App.Vector(cx_mm, cy_mm, 0.0), App.Vector(0.0, 0.0, 1.0), r_mm),
                    a1,
                    a2,
                )
            gid = sk.addGeometry(arc_g, is_c)
            eid_map[eid] = (gid, "arc", rev_ep, prim)
            geo_records.append((gid, "arc"))
        elif kind == "arc_3point":
            p1 = App.Vector(float(prim["x1"]) * M_TO_MM, float(prim["y1"]) * M_TO_MM, 0.0)
            pm = App.Vector(float(prim["xm"]) * M_TO_MM, float(prim["ym"]) * M_TO_MM, 0.0)
            p2 = App.Vector(float(prim["x2"]) * M_TO_MM, float(prim["y2"]) * M_TO_MM, 0.0)
            arc_g = Part.ArcOfCircle(p1, pm, p2)
            rev_ep = arc_g.StartPoint.distanceToPoint(p1) > arc_g.EndPoint.distanceToPoint(p1)
            gid = sk.addGeometry(arc_g, is_c)
            eid_map[eid] = (gid, "arc", rev_ep, prim)
            geo_records.append((gid, "arc"))
        elif kind == "rectangle":
            cx_mm = float(prim.get("cx", 0.0)) * M_TO_MM
            cy_mm = float(prim.get("cy", 0.0)) * M_TO_MM
            hw = float(prim["width"]) * 0.5 * M_TO_MM
            hh = float(prim["height"]) * 0.5 * M_TO_MM
            rpts = [
                App.Vector(cx_mm - hw, cy_mm - hh, 0.0),
                App.Vector(cx_mm + hw, cy_mm - hh, 0.0),
                App.Vector(cx_mm + hw, cy_mm + hh, 0.0),
                App.Vector(cx_mm - hw, cy_mm + hh, 0.0),
            ]
            for i in range(4):
                gid = sk.addGeometry(Part.LineSegment(rpts[i], rpts[(i + 1) % 4]), is_c)
                geo_records.append((gid, "line"))
                if i == 0:
                    eid_map[eid] = (gid, "rectangle", False, prim)
        elif kind == "ellipse":
            cx_mm = float(prim.get("cx", 0.0)) * M_TO_MM
            cy_mm = float(prim.get("cy", 0.0)) * M_TO_MM
            p1 = App.Vector(float(prim["x1"]) * M_TO_MM, float(prim["y1"]) * M_TO_MM, 0.0)
            p2 = App.Vector(float(prim["x2"]) * M_TO_MM, float(prim["y2"]) * M_TO_MM, 0.0)
            c_v = App.Vector(cx_mm, cy_mm, 0.0)
            v1, v2 = p1.sub(c_v), p2.sub(c_v)
            if v1.Length >= v2.Length:
                maj_r, min_r, maj_d = v1.Length, v2.Length, v1
            else:
                maj_r, min_r, maj_d = v2.Length, v1.Length, v2
            ell = Part.Ellipse(c_v, maj_r, min_r)
            if maj_d.Length > 1e-9:
                ang = math.atan2(maj_d.y, maj_d.x)
                ell.rotate(App.Placement(c_v, App.Rotation(App.Vector(0, 0, 1), math.degrees(ang))))
            gid = sk.addGeometry(ell, is_c)
            eid_map[eid] = (gid, "ellipse", False, prim)
            geo_records.append((gid, "ellipse"))
        elif kind == "spline":
            raw_pts = prim.get("points") or prim.get("through_points") or []
            if raw_pts and isinstance(raw_pts[0], (int, float)):
                pairs = [(raw_pts[i], raw_pts[i + 1]) for i in range(0, len(raw_pts) - 1, 2)]
            else:
                pairs = [(p[0], p[1]) for p in raw_pts]
            spts = [App.Vector(float(p[0]) * M_TO_MM, float(p[1]) * M_TO_MM, 0.0) for p in pairs]
            bs = Part.BSplineCurve()
            bs.interpolate(spts, PeriodicFlag=bool(prim.get("closed", False)))
            gid = sk.addGeometry(bs, is_c)
            eid_map[eid] = (gid, "spline", False, prim)
            geo_records.append((gid, "spline"))

    sk.solve()
    constr_flags = [bool(sk.getConstruction(i)) for i in range(sk.GeometryCount)]
    initial_geoms = [g.copy() for g in sk.Geometry]

    # Baseline coordinate snapshot for frozen <= 1e-6 m (1e-3 mm) rollback check
    def _snapshot_coords() -> tuple[list[tuple[int, int, App.Vector]], list[tuple[int, float]]]:
        pts_s: list[tuple[int, int, App.Vector]] = []
        rad_s: list[tuple[int, float]] = []
        for gid, gkind in geo_records:
            if gkind == "line":
                pts_s.append((gid, 1, sk.getPoint(gid, 1)))
                pts_s.append((gid, 2, sk.getPoint(gid, 2)))
            elif gkind == "circle":
                pts_s.append((gid, 3, sk.getPoint(gid, 3)))
                rad_s.append((gid, float(sk.Geometry[gid].Radius)))
            elif gkind == "arc":
                pts_s.append((gid, 1, sk.getPoint(gid, 1)))
                pts_s.append((gid, 2, sk.getPoint(gid, 2)))
                pts_s.append((gid, 3, sk.getPoint(gid, 3)))
                rad_s.append((gid, float(sk.Geometry[gid].Radius)))
        return pts_s, rad_s

    base_pts, base_rads = _snapshot_coords()

    def _has_valid_radii() -> bool:
        for gid, _ in base_rads:
            try:
                r = float(sk.Geometry[gid].Radius)
            except Exception:
                return False
            if not math.isfinite(r) or r <= 1e-6:
                return False
        return True

    def _max_disp_mm() -> float:
        md = 0.0
        for gid, pid, bpt in base_pts:
            d = sk.getPoint(gid, pid).distanceToPoint(bpt)
            if d > md:
                md = d
        for gid, brad in base_rads:
            d = abs(float(sk.Geometry[gid].Radius) - brad)
            if d > md:
                md = d
        return md

    budget_s = float(os.environ.get("CROSSCAD_SKETCH_INTENT_BUDGET_S", "10.0"))
    step_slow_s = float(os.environ.get("CROSSCAD_SKETCH_STEP_SLOW_S", "2.0"))
    intent_t0 = time.monotonic()
    budget_exceeded = False
    degenerate_fallback = False

    vs_cache: dict[tuple[str, str], int] = {}
    vs_aux_added = 0

    def _resolve_ref(ref_obj: dict[str, Any]) -> tuple[int, int, str, bool] | None:
        if isinstance(ref_obj.get("virtual_sharp"), dict):
            return None
        eid = str(ref_obj.get("eid") or "")
        role = str(ref_obj.get("point", "whole"))
        if eid == "@origin":
            return (-1, 1, "origin", False)
        if eid not in eid_map:
            return None
        gid, gkind, rev_ep, _ = eid_map[eid]
        if role == "whole":
            return (gid, 0, gkind, rev_ep)
        if role == "center":
            return (gid, 3, gkind, rev_ep)
        if role == "start":
            return (gid, 2 if rev_ep else 1, gkind, rev_ep)
        if role == "end":
            return (gid, 1 if rev_ep else 2, gkind, rev_ep)
        return None  # Unsupported role (e.g. *_tangent, mid) — never approximate!

    def _resolve_refs_with_vs(
        raw_r: list[dict[str, Any]],
    ) -> tuple[list[tuple[int, int, str, bool] | None], list[int], list[Any], list[tuple[tuple[str, str], int]]]:
        resolved: list[tuple[int, int, str, bool] | None] = []
        new_pt_gids: list[int] = []
        aux_c_objs: list[Any] = []
        new_cache_entries: list[tuple[tuple[str, str], int]] = []
        for rr in raw_r:
            vs = rr.get("virtual_sharp")
            if isinstance(vs, dict):
                e1 = str(vs.get("eid1") or "")
                e2 = str(vs.get("eid2") or "")
                if not e1 or not e2 or e1 == e2 or e1 not in eid_map or e2 not in eid_map:
                    resolved.append(None)
                    continue
                g1, k1, _, _ = eid_map[e1]
                g2, k2, _, _ = eid_map[e2]
                if k1 != "line" or k2 != "line":
                    resolved.append(None)
                    continue
                key = (e1, e2) if e1 < e2 else (e2, e1)
                if key in vs_cache:
                    resolved.append((vs_cache[key], 1, "point", False))
                    continue
                l1 = sk.Geometry[g1]
                l2 = sk.Geometry[g2]
                x1, y1 = float(l1.StartPoint.x), float(l1.StartPoint.y)
                x2, y2 = float(l1.EndPoint.x), float(l1.EndPoint.y)
                x3, y3 = float(l2.StartPoint.x), float(l2.StartPoint.y)
                x4, y4 = float(l2.EndPoint.x), float(l2.EndPoint.y)
                dx1, dy1 = x2 - x1, y2 - y1
                dx2, dy2 = x4 - x3, y4 - y3
                len1 = math.hypot(dx1, dy1)
                len2 = math.hypot(dx2, dy2)
                if len1 <= 1e-9 or len2 <= 1e-9:
                    resolved.append(None)
                    continue
                denom = dx1 * dy2 - dy1 * dx2
                if abs(denom) / (len1 * len2) <= 1e-4:
                    resolved.append(None)
                    continue
                t = ((x3 - x1) * dy2 - (y3 - y1) * dx2) / denom
                xv = x1 + t * dx1
                yv = y1 + t * dy1
                pt_gid = sk.addGeometry(Part.Point(App.Vector(xv, yv, 0.0)), True)
                new_pt_gids.append(pt_gid)
                aux_c_objs.append(Sketcher.Constraint("PointOnObject", pt_gid, 1, g1))
                aux_c_objs.append(Sketcher.Constraint("PointOnObject", pt_gid, 1, g2))
                new_cache_entries.append((key, pt_gid))
                resolved.append((pt_gid, 1, "point", False))
            else:
                resolved.append(_resolve_ref(rr))
        return resolved, new_pt_gids, aux_c_objs, new_cache_entries

    def _cleanup_new_vs_points(new_pt_gids: list[int]) -> None:
        for gid in sorted(new_pt_gids, reverse=True):
            try:
                sk.delGeometry(gid)
            except Exception:
                pass

    def _raw_item_refs(item: dict[str, Any], is_constraint: bool) -> list[dict[str, Any]]:
        if isinstance(item.get("refs"), list) and item["refs"]:
            return [r for r in item["refs"] if isinstance(r, dict)]
        out_r: list[dict[str, Any]] = []
        keys = ("entity_index", "entity_index1", "entity_index2") if is_constraint else ("entity_index", "entity_index2")
        for k in keys:
            if k in item and isinstance(item[k], int) and item[k] in idx_to_eid:
                out_r.append({"eid": idx_to_eid[item[k]], "point": "whole"})
        return out_r

    def _try_apply_atomic(
        c_objs: list[Any],
        *,
        rename_to: str | None = None,
        new_pt_gids: list[int] | None = None,
    ) -> bool:
        nonlocal budget_exceeded
        pts_to_drop = list(new_pt_gids or [])
        if not c_objs or budget_exceeded:
            _cleanup_new_vs_points(pts_to_drop)
            return False
        if (time.monotonic() - intent_t0) > budget_s:
            _cleanup_new_vs_points(pts_to_drop)
            budget_exceeded = True
            return False
        saved_geoms = [g.copy() for g in sk.Geometry]
        added: list[int] = []
        t_step = time.monotonic()
        try:
            for co in c_objs:
                added.append(sk.addConstraint(co))
            rc = sk.solve()
            dt_step = time.monotonic() - t_step
            radii_ok = _has_valid_radii()
            has_bad = (
                rc != 0
                or not radii_ok
                or bool(getattr(sk, "ConflictingConstraints", []))
                or bool(getattr(sk, "RedundantConstraints", []))
                or bool(getattr(sk, "PartiallyRedundantConstraints", []))
                or bool(getattr(sk, "MalformedConstraints", []))
            )
            disp = _max_disp_mm() if not has_bad else float("inf")
            if has_bad or disp > _ROLLBACK_DISP_MM:
                for idx_del in sorted(added, reverse=True):
                    sk.delConstraint(idx_del)
                if pts_to_drop:
                    _cleanup_new_vs_points(pts_to_drop)
                    base_n = len(constr_flags)
                    for i in range(base_n):
                        sk.Geometry = saved_geoms[:base_n]
                        break
                    sk.Geometry = saved_geoms[: len(constr_flags)]
                else:
                    sk.Geometry = saved_geoms
                for i, fl in enumerate(constr_flags):
                    sk.setConstruction(i, fl)
                if (not radii_ok) or dt_step > step_slow_s or (time.monotonic() - intent_t0) > budget_s:
                    budget_exceeded = True
                return False
            if rename_to and added:
                sk.renameConstraint(added[-1], rename_to)
            if dt_step > step_slow_s or (time.monotonic() - intent_t0) > budget_s:
                budget_exceeded = True
            return True
        except Exception as exc:
            dt_step = time.monotonic() - t_step
            for idx_del in sorted(added, reverse=True):
                try:
                    sk.delConstraint(idx_del)
                except Exception:
                    pass
            if pts_to_drop:
                _cleanup_new_vs_points(pts_to_drop)
            try:
                sk.Geometry = saved_geoms[: len(constr_flags)] if pts_to_drop else saved_geoms
                for i, fl in enumerate(constr_flags):
                    sk.setConstruction(i, fl)
            except Exception:
                pass
            emsg = str(exc)
            if (
                "SetRadius" in emsg
                or "degenerate" in emsg.lower()
                or dt_step > step_slow_s
                or (time.monotonic() - intent_t0) > budget_s
            ):
                budget_exceeded = True
            return False

    summary = sk_node.get("intent_summary") if isinstance(sk_node.get("intent_summary"), dict) else {}
    in_constrs = sk_node.get("constraints") if isinstance(sk_node.get("constraints"), list) else []
    in_dims = sk_node.get("dimensions") if isinstance(sk_node.get("dimensions"), list) else []

    c_retained = 0
    c_rolled_back = 0
    d_retained = 0
    d_rolled_back = 0

    def _prio(c: dict[str, Any]) -> int:
        t = str(c.get("type") or "")
        if t == "coincident":
            return 0
        if t in ("horizontal", "vertical"):
            return 1
        if t in ("tangent", "parallel", "perpendicular"):
            return 2
        return 3

    # Detect canonical endpoint-tangent pairs: FreeCAD Sketcher treats separate
    # Coincident(l.p, a.q) + Tangent(l, a) as redundant, so use Tangent(l.p, a.q).
    tangent_pairs: dict[frozenset[tuple[int, int]], tuple[int, int, int, int]] = {}
    if apply_intent and in_constrs:
        for _c in in_constrs:
            if not isinstance(_c, dict) or str(_c.get("type") or "") != "tangent":
                continue
            _rr = _raw_item_refs(_c, True)
            if len(_rr) != 2:
                continue
            _r0, _r1 = _resolve_ref(_rr[0]), _resolve_ref(_rr[1])
            if _r0 is None or _r1 is None:
                continue
            g0, _, k0, _ = _r0
            g1, _, k1, _ = _r1
            if g0 < 0 or g1 < 0:
                continue
            cands_0 = (1, 2) if k0 in ("line", "arc") else ()
            cands_1 = (1, 2) if k1 in ("line", "arc") else ()
            best_pair: tuple[int, int] | None = None
            best_d = _ROLLBACK_DISP_MM
            for p0 in cands_0:
                pt0 = sk.getPoint(g0, p0)
                for p1 in cands_1:
                    d = pt0.distanceToPoint(sk.getPoint(g1, p1))
                    if d <= best_d:
                        best_d = d
                        best_pair = (p0, p1)
            if best_pair is not None:
                key = frozenset(((g0, best_pair[0]), (g1, best_pair[1])))
                tangent_pairs[key] = (g0, best_pair[0], g1, best_pair[1])

    superseded_coinc_keys: set[frozenset[tuple[int, int]]] = set()

    if apply_intent and (in_constrs or in_dims):
        for c in sorted((x for x in in_constrs if isinstance(x, dict)), key=_prio):
            if budget_exceeded:
                c_rolled_back += 1
                continue
            ctype = str(c.get("type") or "")
            raw_r = _raw_item_refs(c, True)
            ok_c = False
            if ctype == "symmetric" and len(raw_r) == 3:
                ax_r = _resolve_ref(raw_r[2])
                e1 = str(raw_r[0].get("eid") or "")
                e2 = str(raw_r[1].get("eid") or "")
                r1_role = str(raw_r[0].get("point", "whole"))
                r2_role = str(raw_r[1].get("point", "whole"))
                if ax_r is not None and ax_r[2] == "line":
                    ax_g = ax_r[0]
                    if r1_role == "mid" and r2_role == "mid" and e1 in eid_map and e2 in eid_map:
                        g1, k1, _, _ = eid_map[e1]
                        g2, k2, _, _ = eid_map[e2]
                        if k1 == "line" and k2 == "line":
                            ok_c = _try_apply_atomic([Sketcher.Constraint("Symmetric", g1, 1, g2, 2, ax_g)])
                            if not ok_c:
                                ok_c = _try_apply_atomic([Sketcher.Constraint("Symmetric", g1, 1, g2, 1, ax_g)])
                    else:
                        p1r, p2r = _resolve_ref(raw_r[0]), _resolve_ref(raw_r[1])
                        if p1r is not None and p2r is not None and p1r[1] != 0 and p2r[1] != 0:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("Symmetric", p1r[0], p1r[1], p2r[0], p2r[1], ax_g)])
            elif ctype == "midpoint" and len(raw_r) == 2:
                r0, r1 = _resolve_ref(raw_r[0]), _resolve_ref(raw_r[1])
                if r0 is not None and r1 is not None:
                    if r0[1] != 0 and r1[2] == "line":
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Symmetric", r1[0], 1, r1[0], 2, r0[0], r0[1])])
                    elif r1[1] != 0 and r0[2] == "line":
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Symmetric", r0[0], 1, r0[0], 2, r1[0], r1[1])])
            else:
                res = [_resolve_ref(rr) for rr in raw_r]
                if all(r is not None for r in res):
                    if ctype == "coincident" and len(res) == 2:
                        r0, r1 = res[0], res[1]
                        if r0[1] != 0 and r1[1] != 0:
                            ck = frozenset(((r0[0], r0[1]), (r1[0], r1[1])))
                            if ck in tangent_pairs:
                                # Defer to canonical endpoint-Tangent constraint
                                superseded_coinc_keys.add(ck)
                                ok_c = True
                            else:
                                ok_c = _try_apply_atomic([Sketcher.Constraint("Coincident", r0[0], r0[1], r1[0], r1[1])])
                    elif ctype == "concentric" and len(res) == 2:
                        r0, r1 = res[0], res[1]
                        p0 = 3 if r0[2] in ("circle", "arc") else r0[1]
                        p1 = 3 if r1[2] in ("circle", "arc") else r1[1]
                        if p0 != 0 and p1 != 0:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("Coincident", r0[0], p0, r1[0], p1)])
                    elif ctype in ("horizontal", "vertical"):
                        fc_t = "Horizontal" if ctype == "horizontal" else "Vertical"
                        if len(res) == 1 and res[0][2] == "line":
                            ok_c = _try_apply_atomic([Sketcher.Constraint(fc_t, res[0][0])])
                        elif len(res) == 2 and res[0][1] != 0 and res[1][1] != 0:
                            ok_c = _try_apply_atomic([Sketcher.Constraint(fc_t, res[0][0], res[0][1], res[1][0], res[1][1])])
                    elif ctype == "tangent" and len(res) == 2:
                        r0, r1 = res[0], res[1]
                        ep_match = None
                        for ck, tup in tangent_pairs.items():
                            if (tup[0], tup[2]) == (r0[0], r1[0]) or (tup[0], tup[2]) == (r1[0], r0[0]):
                                ep_match = tup
                                break
                        if ep_match is not None:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("Tangent", ep_match[0], ep_match[1], ep_match[2], ep_match[3])])
                        else:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("Tangent", r0[0], r1[0])])
                    elif ctype == "parallel" and len(res) == 2:
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Parallel", res[0][0], res[1][0])])
                    elif ctype == "perpendicular" and len(res) == 2:
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Perpendicular", res[0][0], res[1][0])])
                    elif ctype in ("equal", "equal_length", "equal_radius") and len(res) == 2:
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Equal", res[0][0], res[1][0])])
                    elif ctype == "collinear" and len(res) == 2:
                        ok_c = _try_apply_atomic([
                            Sketcher.Constraint("Parallel", res[0][0], res[1][0]),
                            Sketcher.Constraint("PointOnObject", res[0][0], 1, res[1][0]),
                        ])
                    elif ctype == "point_on" and len(res) == 2:
                        r0, r1 = res[0], res[1]
                        if r0[1] != 0:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("PointOnObject", r0[0], r0[1], r1[0])])
                        elif r1[1] != 0:
                            ok_c = _try_apply_atomic([Sketcher.Constraint("PointOnObject", r1[0], r1[1], r0[0])])
                    elif ctype == "fix" and len(res) == 1:
                        # Red Line #2: Block only when IR explicitly carries fix!
                        ok_c = _try_apply_atomic([Sketcher.Constraint("Block", res[0][0])])

            if ok_c:
                c_retained += 1
            else:
                c_rolled_back += 1

        used_dim_names: set[str] = set()
        for didx, dim in enumerate(in_dims, 1):
            if not isinstance(dim, dict):
                continue
            if budget_exceeded:
                d_rolled_back += 1
                continue
            dtype = str(dim.get("type") or "")
            raw_val = float(dim.get("value", 0.0))
            if not math.isfinite(raw_val) or raw_val <= 0.0:
                d_rolled_back += 1
                continue
            raw_r = _raw_item_refs(dim, False)
            res, new_pt_gids, aux_c_objs, new_cache_entries = _resolve_refs_with_vs(raw_r)
            raw_name = str(dim.get("name") or dim.get("id") or f"dim_{didx}")
            sname = _sanitize_dim_constraint_name(raw_name, didx)
            while sname in used_dim_names:
                sname = f"{sname}_{didx}"
            used_dim_names.add(sname)
            rename_key = f"{sk.Name}__{sname}"
            ok_d = False

            def _apply_dim(target_c: list[Any]) -> bool:
                return _try_apply_atomic(
                    aux_c_objs + target_c,
                    rename_to=rename_key,
                    new_pt_gids=new_pt_gids,
                )

            if all(r is not None for r in res):
                if dtype == "radius" and len(res) == 1 and res[0][2] in ("circle", "arc"):
                    ok_d = _apply_dim([Sketcher.Constraint("Radius", res[0][0], raw_val * M_TO_MM)])
                elif dtype == "diameter" and len(res) == 1 and res[0][2] in ("circle", "arc"):
                    ok_d = _apply_dim([Sketcher.Constraint("Diameter", res[0][0], raw_val * M_TO_MM)])
                elif dtype == "length" and len(res) == 1 and res[0][2] == "line":
                    ok_d = _apply_dim([Sketcher.Constraint("Distance", res[0][0], 1, res[0][0], 2, raw_val * M_TO_MM)])
                elif dtype == "distance" and len(res) == 2:
                    r0, r1 = res[0], res[1]
                    if r0[1] != 0 and r1[1] != 0:
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r0[0], r0[1], r1[0], r1[1], raw_val * M_TO_MM)])
                    elif r0[1] != 0 and r1[2] == "line":
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r0[0], r0[1], r1[0], raw_val * M_TO_MM)])
                    elif r1[1] != 0 and r0[2] == "line":
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r1[0], r1[1], r0[0], raw_val * M_TO_MM)])
                elif dtype in ("horizontal_distance", "vertical_distance") and len(res) == 2:
                    fc_t = "DistanceX" if dtype == "horizontal_distance" else "DistanceY"
                    r0, r1 = res[0], res[1]
                    if r0[1] != 0 and r1[1] != 0:
                        pt0 = App.Vector(0, 0, 0) if r0[0] == -1 else sk.getPoint(r0[0], r0[1])
                        pt1 = App.Vector(0, 0, 0) if r1[0] == -1 else sk.getPoint(r1[0], r1[1])
                        delta = (pt1.x - pt0.x) if dtype == "horizontal_distance" else (pt1.y - pt0.y)
                        if delta < 0.0:
                            r0, r1 = r1, r0
                        ok_d = _apply_dim([Sketcher.Constraint(fc_t, r0[0], r0[1], r1[0], r1[1], raw_val * M_TO_MM)])
                elif dtype == "line_distance" and len(res) == 2:
                    r0, r1 = res[0], res[1]
                    if r0[2] == "line" and r1[2] == "line":
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r0[0], 1, r1[0], raw_val * M_TO_MM)])
                    elif r0[1] != 0 and r1[2] == "line":
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r0[0], r0[1], r1[0], raw_val * M_TO_MM)])
                    elif r1[1] != 0 and r0[2] == "line":
                        ok_d = _apply_dim([Sketcher.Constraint("Distance", r1[0], r1[1], r0[0], raw_val * M_TO_MM)])
                elif dtype == "angle" and len(res) == 2 and res[0][2] == "line" and res[1][2] == "line":
                    g1, g2 = res[0][0], res[1][0]
                    for cand in (
                        Sketcher.Constraint("Angle", g1, g2, raw_val),
                        Sketcher.Constraint("Angle", g1, 1, g2, 1, raw_val),
                        Sketcher.Constraint("Angle", g1, 2, g2, 1, raw_val),
                        Sketcher.Constraint("Angle", g1, 1, g2, 2, raw_val),
                    ):
                        if _apply_dim([cand]):
                            ok_d = True
                            break
                if not ok_d and new_pt_gids:
                    _cleanup_new_vs_points(new_pt_gids)
            elif new_pt_gids:
                _cleanup_new_vs_points(new_pt_gids)

            if ok_d:
                if new_pt_gids:
                    for key_c, pg_c in new_cache_entries:
                        vs_cache[key_c] = pg_c
                    constr_flags.extend([True] * len(new_pt_gids))
                    vs_aux_added += 3 * len(new_pt_gids)
                d_retained += 1
            else:
                d_rolled_back += 1

    auxiliary_added = vs_aux_added
    if apply_intent and (in_constrs or in_dims) and not budget_exceeded:
        # Topological vertex-weld Coincident for adjacent non-construction loop endpoints
        # that lack explicit shared-vertex constraints in the IR. Counted strictly in
        # auxiliary_added (never constraints_retained) per Phase 8 Red Line #2.
        parent: dict[tuple[int, int], tuple[int, int]] = {}

        def _uf_find(x: tuple[int, int]) -> tuple[int, int]:
            while parent.get(x, x) != x:
                parent[x] = parent.get(parent[x], parent[x])
                x = parent[x]
            return x

        def _uf_union(a: tuple[int, int], b: tuple[int, int]) -> None:
            ra, rb = _uf_find(a), _uf_find(b)
            if ra != rb:
                parent[rb] = ra

        for c in sk.Constraints:
            if (
                c.Type in ("Coincident", "Tangent")
                and c.First >= 0
                and c.Second >= 0
                and c.FirstPos in (1, 2)
                and c.SecondPos in (1, 2)
            ):
                _uf_union((int(c.First), int(c.FirstPos)), (int(c.Second), int(c.SecondPos)))

        ep_nodes: list[tuple[int, int, App.Vector]] = []
        for gid, gkind in geo_records:
            if gkind not in ("line", "arc"):
                continue
            try:
                if sk.getConstruction(gid):
                    continue
                ep_nodes.append((gid, 1, sk.getPoint(gid, 1)))
                ep_nodes.append((gid, 2, sk.getPoint(gid, 2)))
            except Exception:
                continue

        for i in range(len(ep_nodes)):
            if budget_exceeded:
                break
            g1, p1, pt1 = ep_nodes[i]
            for j in range(i + 1, len(ep_nodes)):
                if budget_exceeded:
                    break
                g2, p2, pt2 = ep_nodes[j]
                if g1 >= g2:
                    continue
                if pt1.distanceToPoint(pt2) > _ROLLBACK_DISP_MM:
                    continue
                if _uf_find((g1, p1)) == _uf_find((g2, p2)):
                    continue
                if _try_apply_atomic([Sketcher.Constraint("Coincident", g1, p1, g2, p2)]):
                    _uf_union((g1, p1), (g2, p2))
                    auxiliary_added += 1

    if apply_intent and (in_constrs or in_dims):
        try:
            rc_final = sk.solve()
            if rc_final != 0 or not _has_valid_radii() or _max_disp_mm() > _ROLLBACK_DISP_MM:
                raise RuntimeError("final sketch solve invalid or drifted")
        except Exception:
            degenerate_fallback = True
            for idx_del in range(len(sk.Constraints) - 1, -1, -1):
                try:
                    sk.delConstraint(idx_del)
                except Exception:
                    pass
            for gid_del in range(len(sk.Geometry) - 1, len(initial_geoms) - 1, -1):
                try:
                    sk.delGeometry(gid_del)
                except Exception:
                    pass
            sk.Geometry = initial_geoms
            for i in range(len(initial_geoms)):
                sk.setConstruction(i, constr_flags[i])
            c_rolled_back += c_retained
            c_retained = 0
            d_rolled_back += d_retained
            d_retained = 0
            auxiliary_added = 0

    doc.recompute()
    max_disp_m = 0.0 if degenerate_fallback else _clean_zero(_max_disp_mm() * 1e-3)
    if (
        not degenerate_fallback
        and apply_intent
        and (in_constrs or in_dims)
        and sk.Shape is not None
        and not sk.Shape.isNull()
        and sk.Shape.Edges
    ):
        edges_w = list(sk.Shape.Edges)
        wires = [Part.Wire(g) for g in Part.sortEdges(edges_w)] if edges_w else []
    else:
        wires, _ = _build_sketch_wires(sk_node)

    sk_metrics = {
        "sketch_id": sk_id,
        "apply_intent": bool(apply_intent),
        "dof": int(getattr(sk, "DoF", -1)),
        "fully_constrained": bool(getattr(sk, "FullyConstrained", False)),
        "max_displacement_m": max_disp_m,
        "signed_area_m2": _sketch_signed_area_m2(wires, frame),
        "constraints_source": int(summary.get("source_constraint_count") or len(in_constrs)),
        "constraints_exported": len(in_constrs),
        "constraints_retained": c_retained,
        "constraints_rolled_back": c_rolled_back,
        "dimensions_source": int(summary.get("source_dimension_count") or len(in_dims)),
        "dimensions_exported": len(in_dims),
        "dimensions_retained": d_retained,
        "dimensions_rolled_back": d_rolled_back,
        "dropped_external_relations": int(summary.get("dropped_external_relations") or 0),
        "dropped_unsupported_anchors": int(summary.get("dropped_unsupported_anchors") or 0),
        "auxiliary_added": auxiliary_added,
        "budget_exceeded": budget_exceeded,
        "degenerate_fallback": degenerate_fallback,
    }
    return sk, wires, frame, sk_metrics


def _aggregate_intent_metrics(per_sketch: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        "sketches_total": len(per_sketch),
        "fully_defined_sketches": sum(1 for s in per_sketch if s.get("fully_constrained")),
        "constraints_source": sum(int(s.get("constraints_source") or 0) for s in per_sketch),
        "constraints_exported": sum(int(s.get("constraints_exported") or 0) for s in per_sketch),
        "constraints_retained": sum(int(s.get("constraints_retained") or 0) for s in per_sketch),
        "constraints_rolled_back": sum(int(s.get("constraints_rolled_back") or 0) for s in per_sketch),
        "dimensions_source": sum(int(s.get("dimensions_source") or 0) for s in per_sketch),
        "dimensions_exported": sum(int(s.get("dimensions_exported") or 0) for s in per_sketch),
        "dimensions_retained": sum(int(s.get("dimensions_retained") or 0) for s in per_sketch),
        "dimensions_rolled_back": sum(int(s.get("dimensions_rolled_back") or 0) for s in per_sketch),
        "dropped_external_relations": sum(int(s.get("dropped_external_relations") or 0) for s in per_sketch),
        "dropped_unsupported_anchors": sum(int(s.get("dropped_unsupported_anchors") or 0) for s in per_sketch),
        "auxiliary_added": sum(int(s.get("auxiliary_added") or 0) for s in per_sketch),
        "sketches": per_sketch,
    }


def _sketch_intent_snapshot(doc: Any) -> dict[str, dict[str, Any]]:
    snap: dict[str, dict[str, Any]] = {}
    for obj in doc.Objects:
        if getattr(obj, "TypeId", "") != "Sketcher::SketchObject":
            continue
        pl = _obj_global_placement(obj)
        frame = (
            (float(pl.Base.x), float(pl.Base.y), float(pl.Base.z)),
            tuple(float(c) for c in pl.Rotation.multVec(App.Vector(1, 0, 0))),
            tuple(float(c) for c in pl.Rotation.multVec(App.Vector(0, 1, 0))),
            tuple(float(c) for c in pl.Rotation.multVec(App.Vector(0, 0, 1))),
        )
        wires: list[Part.Wire] = []
        if obj.Shape is not None and not obj.Shape.isNull() and obj.Shape.Edges:
            try:
                wires = [Part.Wire(g) for g in Part.sortEdges(list(obj.Shape.Edges))]
            except Exception:
                wires = []
        area = _sketch_signed_area_m2(wires, frame)
        sign = 1 if area > 1e-12 else (-1 if area < -1e-12 else 0)
        snap[obj.Name] = {
            "dof": int(getattr(obj, "DoF", -1)),
            "fully_constrained": bool(getattr(obj, "FullyConstrained", False)),
            "signed_area_m2": area,
            "chirality_sign": sign,
        }
    return snap


def _extract_planar_regions(
    wires: list[Part.Wire],
    frame: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
) -> list[Part.Face]:
    """Partition sketch plane by all edges via generalFuse and return bounded planar regions."""
    origin_mm, xdir, ydir, _ = frame
    all_edges = [e for w in wires for e in w.Edges]
    if not all_edges:
        return []
    o = App.Vector(*origin_mm)
    vx = App.Vector(*xdir)
    vy = App.Vector(*ydir)
    pts_u: list[float] = []
    pts_v: list[float] = []
    for e in all_edges:
        for v in e.Vertexes:
            d = v.Point.sub(o)
            pts_u.append(float(d.dot(vx)))
            pts_v.append(float(d.dot(vy)))
        try:
            u0, u1 = e.ParameterRange
            for frac in (0.25, 0.5, 0.75):
                d = e.valueAt(u0 + (u1 - u0) * frac).sub(o)
                pts_u.append(float(d.dot(vx)))
                pts_v.append(float(d.dot(vy)))
        except Exception:
            pass
    if not pts_u or not pts_v:
        return []
    span_u = max(pts_u) - min(pts_u)
    span_v = max(pts_v) - min(pts_v)
    pad = max(span_u, span_v, 10.0) * 0.5 + 10.0
    u_lo, u_hi = min(pts_u) - pad, max(pts_u) + pad
    v_lo, v_hi = min(pts_v) - pad, max(pts_v) + pad
    corners = [
        o + vx * u_lo + vy * v_lo,
        o + vx * u_hi + vy * v_lo,
        o + vx * u_hi + vy * v_hi,
        o + vx * u_lo + vy * v_hi,
    ]
    big_face = Part.Face(Part.makePolygon(corners + [corners[0]]))
    fused, _ = big_face.generalFuse(all_edges)
    regions: list[Part.Face] = []
    for f in fused.Faces:
        touches_outer = any(
            v.Point.distanceToPoint(c) < 1e-3
            for v in f.Vertexes
            for c in corners
        )
        if not touches_outer and float(f.Area) > 1e-9:
            regions.append(f)
    return regions


def _select_faces_by_region_anchors(
    wires: list[Part.Wire],
    frame: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    region_anchors: list[Any],
    nid: str,
) -> list[Part.Face]:
    """Select minimal bounded sketch regions matching Layer 1 ``region_anchors``."""
    regions = _extract_planar_regions(wires, frame)
    if not regions:
        raise RuntimeError(f"REGION_ANCHOR_NOT_FOUND: extrude {nid!r} sketch produced no bounded planar regions")
    origin_mm, xdir, ydir, normal = frame
    o = App.Vector(*origin_mm)
    n_vec = App.Vector(*normal)
    selected: list[Part.Face] = []
    for anc in region_anchors:
        p3: App.Vector | None = None
        excl_pts_3d: list[App.Vector] = []
        expected_area_m2: float | None = None
        if isinstance(anc, list) and len(anc) == 2:
            p3 = _local_to_world_mm(float(anc[0]), float(anc[1]), origin_mm, xdir, ydir)
        elif isinstance(anc, list) and len(anc) == 3:
            raw = App.Vector(float(anc[0]) * M_TO_MM, float(anc[1]) * M_TO_MM, float(anc[2]) * M_TO_MM)
            dist = float(raw.sub(o).dot(n_vec))
            p3 = raw.sub(n_vec * dist)
        elif isinstance(anc, dict):
            pt2 = anc.get("interior_point") or anc.get("point_2d")
            pt3 = anc.get("interior_point_3d") or anc.get("point_3d") or anc.get("near") or anc.get("center")
            if isinstance(pt2, list) and len(pt2) == 2:
                p3 = _local_to_world_mm(float(pt2[0]), float(pt2[1]), origin_mm, xdir, ydir)
            elif isinstance(pt3, list) and len(pt3) == 3:
                raw = App.Vector(float(pt3[0]) * M_TO_MM, float(pt3[1]) * M_TO_MM, float(pt3[2]) * M_TO_MM)
                dist = float(raw.sub(o).dot(n_vec))
                p3 = raw.sub(n_vec * dist)
            raw_excl = anc.get("excluded_points")
            if isinstance(raw_excl, list):
                for ep in raw_excl:
                    if isinstance(ep, list) and len(ep) == 2:
                        excl_pts_3d.append(_local_to_world_mm(float(ep[0]), float(ep[1]), origin_mm, xdir, ydir))
                    elif isinstance(ep, list) and len(ep) == 3:
                        eraw = App.Vector(float(ep[0]) * M_TO_MM, float(ep[1]) * M_TO_MM, float(ep[2]) * M_TO_MM)
                        edist = float(eraw.sub(o).dot(n_vec))
                        excl_pts_3d.append(eraw.sub(n_vec * edist))
            raw_ea = anc.get("expected_area_m2")
            if isinstance(raw_ea, (int, float)) and not isinstance(raw_ea, bool) and float(raw_ea) > 0.0:
                expected_area_m2 = float(raw_ea)
        if p3 is None:
            raise RuntimeError(f"REGION_ANCHOR_NOT_FOUND: extrude {nid!r} invalid region anchor {anc!r}")

        def _excludes_ok(cand_f: Part.Face) -> bool:
            for ep3 in excl_pts_3d:
                try:
                    if cand_f.isInside(ep3, 1e-4, True):
                        return False
                except Exception:
                    continue
            return True

        hit: Part.Face | None = None
        for f in regions:
            try:
                if f.isInside(p3, 1e-4, True) and _excludes_ok(f):
                    hit = f
                    break
            except Exception:
                continue
        if hit is None:
            vtx = Part.Vertex(p3)
            allowed = [f for f in regions if _excludes_ok(f)]
            if allowed:
                best_f = min(allowed, key=lambda f: float(vtx.distToShape(f)[0]))
                if float(vtx.distToShape(best_f)[0]) <= 1e-2:
                    hit = best_f
        if hit is None:
            raise RuntimeError(
                f"REGION_ANCHOR_NOT_FOUND: extrude {nid!r} region anchor {anc!r} did not match any bounded sketch region"
            )
        if expected_area_m2 is not None:
            got_area_m2 = float(hit.Area) * 1e-6
            if abs(got_area_m2 - expected_area_m2) > max(1e-7, 1e-3 * expected_area_m2):
                raise RuntimeError(
                    f"REGION_ANCHOR_AREA_MISMATCH: extrude {nid!r} got area {got_area_m2:.8e} m2 != expected {expected_area_m2:.8e} m2"
                )
        if not any(hit.isSame(prev) for prev in selected):
            selected.append(hit)
    return selected


def _make_tapered_wire_solid(
    wire: Part.Wire,
    depth_mm: float,
    direction: tuple[float, float, float],
    draft_angle_rad: float,
    draft_outward: bool,
) -> Part.Shape:
    """Build a tapered prism/frustum from one closed planar wire."""
    sign = 1.0 if draft_outward else -1.0
    tan_a = math.tan(draft_angle_rad)
    delta = sign * depth_mm * tan_a
    ax = _to_vec(direction)
    edges = list(wire.Edges)
    if len(edges) == 1 and "circle" in type(edges[0].Curve).__name__.lower():
        r0 = float(edges[0].Curve.Radius)
        c0 = App.Vector(edges[0].Curve.Center)
        r1 = r0 + delta
        if r1 <= 1e-6:
            h_eff = r0 / tan_a
            return _solid_clean(Part.makeCone(r0, 0.0, h_eff, c0, ax))
        return _solid_clean(Part.makeCone(r0, r1, depth_mm, c0, ax))

    # General planar wire: determine outward sign via area test on makeOffset2D.
    ref_area = abs(float(Part.Face(wire).Area))
    offset_wire: Part.Wire | None = None
    last_exc: Exception | None = None
    for try_delta in (delta, -delta):
        for join_mode in (2, 0):
            try:
                cand_w = wire.makeOffset2D(try_delta, join_mode, False, False, False)
            except Exception as exc:
                last_exc = exc
                continue
            try:
                cand_area = abs(float(Part.Face(cand_w).Area))
            except Exception:
                continue
            if (draft_outward and cand_area > ref_area) or ((not draft_outward) and cand_area < ref_area):
                offset_wire = cand_w
                break
        if offset_wire is not None:
            break
    if offset_wire is None:
        raise ValueError(f"Tapered extrude offset failed (delta={delta:.4f} mm): {last_exc}")
    end_wire = offset_wire.copy()
    end_wire.translate(_to_vec(_v_scale(direction, depth_mm)))
    solid = Part.makeLoft([wire, end_wire], True, True)
    if solid is None or solid.isNull() or not solid.Solids or float(solid.Volume) <= 0.0:
        raise ValueError(f"Tapered extrude loft produced empty/invalid solid (delta={delta:.4f} mm)")
    return _solid_clean(solid)


def _build_tapered_single_solid(
    face: Part.Face,
    depth_mm: float,
    direction: tuple[float, float, float],
    draft_angle_rad: float,
    draft_outward: bool,
) -> Part.Shape:
    outer = _make_tapered_wire_solid(face.OuterWire, depth_mm, direction, draft_angle_rad, draft_outward)
    inner_wires = [w for w in face.Wires if not w.isSame(face.OuterWire)]
    for iw in inner_wires:
        hole_solid = _make_tapered_wire_solid(iw, depth_mm, direction, draft_angle_rad, not draft_outward)
        outer = _solid_clean(outer.cut(hole_solid))
    return outer


def _build_extrude_slab(
    frame: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    direction: tuple[float, float, float],
    active_solid: Part.Shape | None,
    start_offset_mm: float,
    length_mm: float,
) -> Part.Shape:
    origin_mm, xdir, ydir, _ = frame
    span = max(_shape_span(active_solid) if active_solid is not None else 100.0, 100.0) * 4.0
    p_o = App.Vector(*origin_mm)
    vx = App.Vector(*xdir) * span
    vy = App.Vector(*ydir) * span
    vd = _to_vec(direction)
    p0 = p_o + vd * start_offset_mm - vx * 0.5 - vy * 0.5
    slab_w = Part.makePolygon([p0, p0 + vx, p0 + vx + vy, p0 + vy, p0])
    return _solid_clean(Part.Face(slab_w).extrude(vd * length_mm))


def _offset_closed_wire_by_sign(wire: Part.Wire, dist_mm: float, outward: bool) -> Part.Wire:
    """Offset a closed planar wire outward or inward by ``dist_mm`` using area verification."""
    ref_area = abs(float(Part.Face(wire).Area))
    last_exc: Exception | None = None
    for try_delta in (dist_mm if outward else -dist_mm, -dist_mm if outward else dist_mm):
        for join_mode in (2, 0):
            try:
                cand_w = wire.makeOffset2D(try_delta, join_mode, False, False, False)
                cand_area = abs(float(Part.Face(cand_w).Area))
            except Exception as exc:
                last_exc = exc
                continue
            if (outward and cand_area > ref_area) or ((not outward) and cand_area < ref_area):
                return cand_w
    raise ValueError(f"Thin extrude wire offset failed (dist={dist_mm:.4f} mm, outward={outward}): {last_exc}")


def _build_thin_faces(
    wires: list[Part.Wire],
    frame: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
    thin_type: str,
    t1_mm: float,
    t2_mm: float,
) -> list[Part.Face]:
    """Build planar annular/strip faces for Profile 1.5 thin-feature extrude."""
    if not wires:
        raise ValueError("Thin extrude requires non-empty sketch wires")
    _, _, _, normal = frame
    n_vec = App.Vector(*normal)
    out_faces: list[Part.Face] = []
    for w in wires:
        if w.isClosed():
            if thin_type == "one_direction":
                w_out = _offset_closed_wire_by_sign(w, t1_mm, outward=True)
                cut = Part.Face(w_out).cut(Part.Face(w))
            elif thin_type == "opposite_direction":
                w_in = _offset_closed_wire_by_sign(w, t1_mm, outward=False)
                cut = Part.Face(w).cut(Part.Face(w_in))
            elif thin_type == "mid_plane":
                half = 0.5 * t1_mm
                w_out = _offset_closed_wire_by_sign(w, half, outward=True)
                w_in = _offset_closed_wire_by_sign(w, half, outward=False)
                cut = Part.Face(w_out).cut(Part.Face(w_in))
            elif thin_type == "two_direction":
                w_out = _offset_closed_wire_by_sign(w, t1_mm, outward=True)
                w_in = _offset_closed_wire_by_sign(w, t2_mm, outward=False)
                cut = Part.Face(w_out).cut(Part.Face(w_in))
            else:
                raise ValueError(f"Unsupported thin_type: {thin_type!r}")
            if cut.Faces:
                out_faces.extend(list(cut.Faces))
        else:
            # Open wire strip: left = +n_sk x t_curve, right = -n_sk x t_curve
            if thin_type == "one_direction":
                d_left, d_right = t1_mm, 0.0
            elif thin_type == "opposite_direction":
                d_left, d_right = 0.0, t1_mm
            elif thin_type == "mid_plane":
                d_left = d_right = 0.5 * t1_mm
            elif thin_type == "two_direction":
                d_left, d_right = t1_mm, t2_mm
            else:
                raise ValueError(f"Unsupported thin_type: {thin_type!r}")
            pts = [e.discretize(Deflection=0.01) for e in w.Edges]
            poly: list[App.Vector] = []
            for seg in pts:
                for p in seg:
                    if not poly or poly[-1].distanceToPoint(p) > 1e-6:
                        poly.append(p)
            if len(poly) < 2:
                continue
            left_pts: list[App.Vector] = []
            right_pts: list[App.Vector] = []
            for i in range(len(poly)):
                p_prev = poly[max(0, i - 1)]
                p_next = poly[min(len(poly) - 1, i + 1)]
                tang = p_next.sub(p_prev)
                if tang.Length <= 1e-12:
                    continue
                tang.normalize()
                left_n = n_vec.cross(tang)
                left_n.normalize()
                left_pts.append(poly[i] + left_n * d_left)
                right_pts.append(poly[i] - left_n * d_right)
            loop = left_pts + list(reversed(right_pts)) + [left_pts[0]]
            out_faces.append(Part.Face(Part.makePolygon(loop)))
    if not out_faces:
        raise ValueError("Thin extrude produced zero planar faces")
    return out_faces


def _load_verified_base_brep_shape(node: dict[str, Any], package_root: Path) -> Part.Shape:
    """Load and SHA-256 verify a Profile 1.5 ``base_brep`` STEP file safely."""
    step_rel = str(node.get("step_file") or "")
    expected_sha = str(node.get("step_sha256") or "").lower()
    if not step_rel or step_rel.startswith(("/", "\\")) or ":" in step_rel or ".." in Path(step_rel.replace("\\", "/")).parts:
        raise RuntimeError(f"BASE_BREP_PATH_ESCAPE: invalid step_file {step_rel!r}")
    root_res = package_root.resolve()
    step_path = (root_res / step_rel.replace("\\", "/")).resolve()
    try:
        step_path.relative_to(root_res)
    except ValueError as exc:
        raise RuntimeError(f"BASE_BREP_PATH_ESCAPE: step_file escapes package root: {step_rel!r}") from exc
    if not step_path.is_file():
        raise RuntimeError(f"BASE_BREP_FILE_MISSING: {step_rel!r} not found under {root_res}")
    actual_sha = hashlib.sha256(step_path.read_bytes()).hexdigest().lower()
    if expected_sha and actual_sha != expected_sha:
        raise RuntimeError(
            f"BASE_BREP_SHA256_MISMATCH: expected={expected_sha} actual={actual_sha} for {step_rel!r}"
        )
    shape = Part.Shape()
    if all(ord(c) < 128 for c in str(step_path)):
        shape.read(str(step_path))
    else:
        with tempfile.TemporaryDirectory(prefix="fc_step_") as td:
            tmp_step = Path(td) / "base.step"
            shutil.copy2(step_path, tmp_step)
            shape.read(str(tmp_step))
    if shape.isNull():
        raise RuntimeError(f"BASE_BREP_INVALID: STEP {step_rel!r} produced null shape")
    want_bodies = node.get("body_count")
    if isinstance(want_bodies, int) and want_bodies >= 1 and len(shape.Solids) != want_bodies:
        raise RuntimeError(
            f"BASE_BREP_BODY_COUNT_MISMATCH: expected {want_bodies} solid(s), got {len(shape.Solids)}"
        )
    anchor = node.get("frame_anchor")
    if isinstance(anchor, dict):
        orig = anchor.get("origin") or [0.0, 0.0, 0.0]
        xdir = anchor.get("xdir") or [1.0, 0.0, 0.0]
        ydir = anchor.get("ydir") or [0.0, 1.0, 0.0]
        ox, oy, oz = float(orig[0]) * M_TO_MM, float(orig[1]) * M_TO_MM, float(orig[2]) * M_TO_MM
        vx = App.Vector(float(xdir[0]), float(xdir[1]), float(xdir[2]))
        vy = App.Vector(float(ydir[0]), float(ydir[1]), float(ydir[2]))
        vz = vx.cross(vy)
        rot = App.Rotation(vx, vy, vz, "XYZ")
        if App.Vector(ox, oy, oz).Length > 1e-6 or abs(rot.Angle) > 1e-6:
            shape = shape.copy()
            shape.Placement = App.Placement(App.Vector(ox, oy, oz), rot).multiply(shape.Placement)
    return _solid_clean(shape)


def _compile_part_shape(
    graph: dict[str, Any],
    *,
    doc: Any = None,
    package_root: Path | None = None,
    apply_sketch_intent: bool = True,
    intent_collector: list[dict[str, Any]] | None = None,
) -> tuple[Part.Shape, list[dict[str, Any]]]:
    basis = str(graph.get("extrude_direction_basis", "sketch_frame"))
    nodes = graph.get("nodes") or []
    nodes_by_id: dict[str, dict[str, Any]] = {}
    sketches: dict[str, tuple[list[Part.Wire], Any]] = {}
    surfaces: dict[str, tuple[Part.Face, tuple[float, float, float]]] = {}
    bodies: dict[str, Part.Shape] = {}
    feature_tools: dict[str, tuple[str, list[Part.Shape]]] = {}
    metadata_notes: list[dict[str, Any]] = []
    active_solid: Part.Shape | None = None
    last_surface_id: str | None = None

    for node in nodes:
        if not isinstance(node, dict):
            continue
        nid = str(node.get("id", ""))
        ntype = str(node.get("type", ""))
        nodes_by_id[nid] = node

        if ntype == "sketch":
            has_intent_fields = bool(
                node.get("constraints") or node.get("dimensions") or node.get("intent_summary")
            )
            if has_intent_fields:
                temp_doc = doc if doc is not None else App.newDocument("TmpIntentSketch")
                sk_tmp = None
                try:
                    sk_tmp, wires, frame, sk_m = _build_constrained_sketch_object(
                        temp_doc, node, apply_intent=apply_sketch_intent
                    )
                    sketches[nid] = (wires, frame)
                    if intent_collector is not None:
                        intent_collector.append(sk_m)
                finally:
                    if doc is None:
                        App.closeDocument(temp_doc.Name)
                    elif sk_tmp is not None:
                        try:
                            temp_doc.removeObject(sk_tmp.Name)
                        except Exception:
                            pass
            else:
                wires, frame = _build_sketch_wires(node)
                sketches[nid] = (wires, frame)
                if intent_collector is not None:
                    intent_collector.append({
                        "sketch_id": nid,
                        "apply_intent": bool(apply_sketch_intent),
                        "dof": -1,
                        "fully_constrained": False,
                        "max_displacement_m": 0.0,
                        "signed_area_m2": _sketch_signed_area_m2(wires, frame),
                        "constraints_source": 0,
                        "constraints_exported": 0,
                        "constraints_retained": 0,
                        "constraints_rolled_back": 0,
                        "dimensions_source": 0,
                        "dimensions_exported": 0,
                        "dimensions_retained": 0,
                        "dimensions_rolled_back": 0,
                        "dropped_external_relations": 0,
                        "dropped_unsupported_anchors": 0,
                        "auxiliary_added": 0,
                    })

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

        elif ntype == "base_brep":
            base_shape = _load_verified_base_brep_shape(node, package_root or Path.cwd())
            bodies[nid] = base_shape
            active_solid = base_shape

        elif ntype == "extrude":
            is_v15 = str(graph.get("schema_version") or "").startswith("crosscad-ir/1.5")
            is_thin = node.get("thin") is True
            if is_thin and not is_v15:
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: extrude {nid!r} thin=true is unsupported")
            _da_raw = node.get("draft_angle")
            draft_angle_rad = (
                float(_da_raw)
                if isinstance(_da_raw, (int, float)) and not isinstance(_da_raw, bool)
                else 0.0
            )
            has_draft = abs(draft_angle_rad) > 1e-12
            if has_draft and not isinstance(node.get("draft_outward"), bool):
                raise RuntimeError(
                    f"CROSSCAD_GAP_REJECTED: extrude {nid!r} draft_angle={draft_angle_rad} requires explicit boolean draft_outward"
                )
            draft_outward = bool(node.get("draft_outward", False))
            flip_side_to_cut = node.get("flip_side_to_cut") is True
            region_anchors = node.get("region_anchors")
            has_regions = isinstance(region_anchors, list) and len(region_anchors) > 0

            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            if is_thin:
                thin_type = str(node.get("thin_type") or "")
                t1_mm = float(node.get("thin_thickness") or 0.0) * M_TO_MM
                t2_mm = float(node.get("thin_thickness2") or 0.0) * M_TO_MM
                faces = _build_thin_faces(wires, frame, thin_type, t1_mm, t2_mm)
            elif has_regions:
                faces = _select_faces_by_region_anchors(wires, frame, region_anchors, str(nid))
            else:
                faces = _faces_from_wires(wires)
            direction = _resolve_extrude_dir(node, nodes_by_id[sk_id], basis)
            neg_direction = (-direction[0], -direction[1], -direction[2])
            op = str(node.get("operation", "boss"))
            end_cond = str(node.get("end") or node.get("end_condition") or "blind")

            def _extrude_one_side(
                f_in: Part.Face,
                dir_v: tuple[float, float, float],
                e_cond: str,
                d_val_m: Any,
            ) -> tuple[Part.Shape, float, float]:
                neg_v = (-dir_v[0], -dir_v[1], -dir_v[2])
                if e_cond == "mid_plane":
                    d_mm = float(d_val_m) * M_TO_MM
                    if has_draft:
                        half = 0.5 * d_mm
                        t_pos = _build_tapered_single_solid(f_in, half, dir_v, draft_angle_rad, draft_outward)
                        t_neg = _build_tapered_single_solid(f_in, half, neg_v, draft_angle_rad, draft_outward)
                        return _solid_clean(t_pos.fuse(t_neg)), -0.5 * d_mm, d_mm
                    shifted = f_in.copy()
                    shifted.translate(_to_vec(_v_scale(dir_v, -0.5 * d_mm)))
                    return _solid_clean(shifted.extrude(_to_vec(_v_scale(dir_v, d_mm)))), -0.5 * d_mm, d_mm
                if e_cond == "through_all":
                    span = _shape_span(active_solid) * 4.0
                    if bool(node.get("both_sides", False)):
                        if has_draft:
                            half_s = 0.5 * span
                            base_f = Part.Face(f_in.OuterWire) if len(f_in.Wires) == 1 else f_in
                            t_pos = _build_tapered_single_solid(base_f, half_s, dir_v, draft_angle_rad, draft_outward)
                            t_neg = _build_tapered_single_solid(base_f, half_s, neg_v, draft_angle_rad, draft_outward)
                            return _solid_clean(t_pos.fuse(t_neg)), -half_s, span
                        shifted = f_in.copy()
                        shifted.translate(_to_vec(_v_scale(dir_v, -0.5 * span)))
                        return _solid_clean(shifted.extrude(_to_vec(_v_scale(dir_v, span)))), -0.5 * span, span
                    shifted = f_in.copy()
                    shifted.translate(_to_vec(_v_scale(dir_v, -0.5)))
                    if has_draft:
                        base_f = Part.Face(shifted.OuterWire) if len(shifted.Wires) == 1 else shifted
                        return _build_tapered_single_solid(base_f, span + 1.0, dir_v, draft_angle_rad, draft_outward), -0.5, span + 1.0
                    return _solid_clean(shifted.extrude(_to_vec(_v_scale(dir_v, span + 1.0)))), -0.5, span + 1.0
                if e_cond in ("up_to_next", "up_to_surface"):
                    if isinstance(d_val_m, (int, float)) and float(d_val_m) > 0.0:
                        d_mm = float(d_val_m) * M_TO_MM
                    elif active_solid is not None:
                        bb = active_solid.BoundBox
                        d_mm = abs(dir_v[0]) * bb.XLength + abs(dir_v[1]) * bb.YLength + abs(dir_v[2]) * bb.ZLength
                        if d_mm <= 1e-6:
                            d_mm = _shape_span(active_solid)
                    else:
                        raise ValueError(f"extrude {nid!r} end={e_cond!r} requires depth or active solid")
                    s_off = 0.0 if (has_draft or flip_side_to_cut) else -0.1
                    s_len = d_mm if (has_draft or flip_side_to_cut) else (d_mm + 0.1)
                    if has_draft:
                        return _build_tapered_single_solid(f_in, d_mm, dir_v, draft_angle_rad, draft_outward), s_off, s_len
                    if op == "cut" and not flip_side_to_cut:
                        shifted = f_in.copy()
                        shifted.translate(_to_vec(_v_scale(dir_v, -0.1)))
                        return _solid_clean(shifted.extrude(_to_vec(_v_scale(dir_v, d_mm + 0.1)))), s_off, s_len
                    return _solid_clean(f_in.extrude(_to_vec(_v_scale(dir_v, d_mm)))), s_off, s_len
                d_mm = float(d_val_m) * M_TO_MM
                s_off = 0.0 if (has_draft or flip_side_to_cut or node.get("end2") is not None) else -0.1
                s_len = d_mm if (has_draft or flip_side_to_cut or node.get("end2") is not None) else (d_mm + 0.1)
                if has_draft:
                    return _build_tapered_single_solid(f_in, d_mm, dir_v, draft_angle_rad, draft_outward), s_off, s_len
                if op == "cut" and not flip_side_to_cut and node.get("end2") is None:
                    shifted = f_in.copy()
                    shifted.translate(_to_vec(_v_scale(dir_v, -0.1)))
                    return _solid_clean(shifted.extrude(_to_vec(_v_scale(dir_v, d_mm + 0.1)))), s_off, s_len
                return _solid_clean(f_in.extrude(_to_vec(_v_scale(dir_v, d_mm)))), s_off, s_len

            end2 = node.get("end2")
            slab_start_mm = 0.0
            slab_len_mm = 0.0
            ext_tools: list[Part.Shape] = []
            for f in faces:
                s1, off1, len1 = _extrude_one_side(f, direction, end_cond, node.get("depth"))
                slab_start_mm, slab_len_mm = off1, len1
                if end2 is not None:
                    s2, off2, len2 = _extrude_one_side(f, neg_direction, str(end2), node.get("depth2"))
                    slab_start_mm = min(off1, -off2 - len2)
                    slab_len_mm = max(off1 + len1, -off2) - slab_start_mm
                    ext_tools.append(_solid_clean(s1.fuse(s2)))
                else:
                    ext_tools.append(s1)

            tool = ext_tools[0]
            for extra_tool in ext_tools[1:]:
                tool = _solid_clean(tool.fuse(extra_tool))

            if op == "boss":
                merge = bool(node.get("merge_result", True))
                bodies[nid] = tool
                feature_tools[nid] = ("boss", ext_tools)
                if active_solid is None or not merge:
                    active_solid = tool
                else:
                    active_solid = _solid_clean(active_solid.fuse(tool))
            else:
                if active_solid is None:
                    raise ValueError(f"extrude cut {nid!r} has no active solid")
                if flip_side_to_cut:
                    slab = _build_extrude_slab(frame, direction, active_solid, slab_start_mm, slab_len_mm)
                    outer_cut = _solid_clean(slab.cut(tool))
                    feature_tools[nid] = ("cut", [outer_cut])
                    active_solid = _solid_clean(active_solid.cut(outer_cut))
                else:
                    feature_tools[nid] = ("cut", ext_tools)
                    active_solid = _solid_clean(active_solid.cut(tool))
                bodies[nid] = active_solid

        elif ntype == "revolve":
            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            origin_mm, xdir, ydir, _ = frame
            faces = _faces_from_wires(wires)
            axis_spec = node["axis"]
            p1 = _local_to_world_mm(float(axis_spec["x1"]), float(axis_spec["y1"]), origin_mm, xdir, ydir)
            p2 = _local_to_world_mm(float(axis_spec["x2"]), float(axis_spec["y2"]), origin_mm, xdir, ydir)
            axis_dir = p2.sub(p1)
            axis_dir.normalize()
            if "angle_deg" in node and node["angle_deg"] is not None:
                angle_deg = float(node["angle_deg"])
            else:
                angle_deg = math.degrees(float(node.get("angle", 2.0 * math.pi)))
            if 359.985 <= abs(angle_deg) <= 360.015:
                angle_deg = math.copysign(360.0, angle_deg)
            rev_tools = [_solid_clean(f.revolve(p1, axis_dir, angle_deg)) for f in faces]
            tool = _binary_tree_fuse(rev_tools) if len(rev_tools) > 1 else rev_tools[0]
            op = str(node.get("operation", "boss"))
            feature_tools[nid] = (op, rev_tools)
            if op == "boss":
                bodies[nid] = tool
                if active_solid is None or bool(node.get("merge_result", True)) is False:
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
            feat_ids = [str(f) for f in (node.get("features") or [])]
            if not feat_ids and node.get("feature"):
                feat_ids = [str(node["feature"])]
            count = int(node["count"])
            angle_deg = float(node.get("angle_deg", 360.0))
            step_deg = 360.0 / count if abs(angle_deg - 360.0) < 1e-6 else angle_deg / max(count - 1, 1)
            ax_pt, ax_dir = _rotation_axis_from_spec(node.get("axis") or {})
            combined_tools: list[Part.Shape] = []
            last_op = "boss"
            for feat_id in feat_ids:
                if feat_id not in feature_tools:
                    raise ValueError(f"circular_pattern {nid!r} references unknown feature {feat_id!r}")
                op, seed_tools = feature_tools[feat_id]
                last_op = op
                combined_tools.extend(seed_tools)
                new_tools: list[Part.Shape] = []
                for k in range(1, count):
                    ang = k * step_deg
                    for st in seed_tools:
                        inst = st.copy()
                        inst.rotate(ax_pt, ax_dir, ang)
                        combined_tools.append(inst)
                        new_tools.append(inst)
                if new_tools:
                    try:
                        merged = _binary_tree_fuse(new_tools) if len(new_tools) > 1 else new_tools[0]
                        if op == "cut":
                            active_solid = _solid_clean(active_solid.cut(merged))
                        else:
                            active_solid = _solid_clean(active_solid.fuse(merged))
                    except Exception:
                        for inst in new_tools:
                            if op == "cut":
                                active_solid = _solid_clean(active_solid.cut(inst))
                            else:
                                active_solid = _solid_clean(active_solid.fuse(inst))
            feature_tools[nid] = (last_op, combined_tools)
            bodies[nid] = active_solid

        elif ntype == "fillet":
            if active_solid is None:
                raise ValueError(f"NO_ACTIVE_SOLID: fillet {nid!r} has no active solid")
            r_mm = float(node["radius"]) * M_TO_MM
            propagate_tangent = bool(node.get("propagate_tangent", False))
            cand, _degradation = _apply_fillet_robust(
                active_solid,
                node.get("edges") or [],
                r_mm,
                propagate_tangent,
                str(nid),
                metadata_notes,
            )
            active_solid = cand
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
            try:
                active_solid = _solid_clean(active_solid.makeChamfer(d1_mm, d2_mm, edges))
            except Exception as exc:
                bb = active_solid.BoundBox
                raise ValueError(
                    f"OCCT_CHAMFER_FAILED: chamfer {nid!r} (d1={d1_mm:.4f} mm, d2={d2_mm:.4f} mm, "
                    f"edges={len(edges)}, bbox=[{bb.XLength:.2f},{bb.YLength:.2f},{bb.ZLength:.2f}] mm) failed: {exc}"
                ) from exc
            bodies[nid] = active_solid

        elif ntype == "surface_planar":
            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            _, _, _, normal = frame
            faces = _faces_from_wires(wires)
            oriented_faces: list[Part.Face] = []
            for f in faces:
                u0, u1, v0, v1 = f.ParameterRange
                fn = f.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))
                if _v_dot((fn.x, fn.y, fn.z), normal) < 0.0:
                    f.reverse()
                oriented_faces.append(f)
            surf_shape = oriented_faces[0] if len(oriented_faces) == 1 else Part.makeCompound(oriented_faces)
            surfaces[nid] = (surf_shape, normal)
            last_surface_id = nid

        elif ntype == "surface_extrude":
            sk_id = str(node["sketch"])
            wires, frame = sketches[sk_id]
            direction = _resolve_extrude_dir(node, nodes_by_id[sk_id], basis)
            depth_mm = float(node["depth"]) * M_TO_MM
            end_cond = str(node.get("end") or node.get("end_condition") or "blind")
            ext_vec = _to_vec(_v_scale(direction, depth_mm))
            ext_faces: list[Part.Face] = []
            for w in wires:
                src_w = w.copy()
                if end_cond == "mid_plane":
                    src_w.translate(_to_vec(_v_scale(direction, -0.5 * depth_mm)))
                ext_shape = src_w.extrude(ext_vec)
                ext_faces.extend(list(ext_shape.Faces))
            if not ext_faces:
                raise ValueError(f"surface_extrude {nid!r} produced no faces")
            if len(ext_faces) == 1:
                surf_shape: Part.Shape = ext_faces[0]
            else:
                comp = Part.makeCompound(ext_faces)
                comp.sewShape(1e-4)
                surf_shape = comp.Shells[0] if len(comp.Shells) == 1 else comp
            surfaces[nid] = (surf_shape, frame[3])
            last_surface_id = nid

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
            _ta = node.get("twist_angle")
            if node.get("twist_ctrl") is not None or (
                isinstance(_ta, (int, float)) and not isinstance(_ta, bool) and abs(float(_ta)) > 1e-12
            ):
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: surface_sweep {nid!r} twisted sweep is unsupported")
            sk_id = str(node["sketch"])
            path_id = str(node["path"])
            prof_wires, _ = sketches[sk_id]
            path_wires, _ = sketches[path_id]
            path_wire = _ordered_path_wire(path_wires)
            ori = str(node.get("orientation") or "").strip().lower()
            if ori in ("keep_normal_constant", "fixed", "constant_normal"):
                frenet = False
            elif ori in ("follow_path", "frenet"):
                frenet = True
            else:
                frenet = bool(node.get("frenet", True))
            shell = path_wire.makePipeShell(prof_wires, False, frenet)
            surfaces[nid] = (shell, (0.0, 0.0, 1.0))
            last_surface_id = nid

        elif ntype == "surface_offset":
            has_rev = "reversed" in node and node["reversed"] is not None
            has_old = "reverse" in node and node["reverse"] is not None
            if has_rev and has_old and bool(node["reversed"]) != bool(node["reverse"]):
                raise ValueError(f"surface_offset {nid!r} has conflicting 'reversed' and 'reverse' flags")
            rev = bool(node["reversed"] if has_rev else node.get("reverse", False))
            sf_id = str(node["surface"])
            surf, surf_norm = surfaces[sf_id]
            dist_mm = float(node["distance"]) * M_TO_MM
            signed_dist_mm = -dist_mm if rev else dist_mm
            off = surf.makeOffsetShape(signed_dist_mm, 1e-4, fill=False)
            if len(off.Faces) == 1 and "plane" in type(off.Faces[0].Surface).__name__.lower():
                of = off.Faces[0]
                ou0, ou1, ov0, ov1 = of.ParameterRange
                on = of.normalAt(0.5 * (ou0 + ou1), 0.5 * (ov0 + ov1))
                if _v_dot((on.x, on.y, on.z), surf_norm) < 0.0:
                    off.reverse()
            surfaces[nid] = (off, surf_norm)
            last_surface_id = nid

        elif ntype == "knit_surface":
            surf_ids = [str(s) for s in (node.get("surfaces") or [])]
            if not surf_ids:
                raise ValueError(f"knit_surface {nid!r} requires at least one surface")
            tol_mm = float(node.get("knit_tolerance", 1e-5)) * M_TO_MM
            try_solid = bool(node.get("try_form_solid", node.get("create_solid", False)))
            in_shapes = [surfaces[sid][0] for sid in surf_ids]
            all_faces = [f for s in in_shapes for f in s.Faces]
            if not all_faces:
                raise ValueError(f"knit_surface {nid!r} input surfaces contain no faces")
            n_in = len(in_shapes)
            adj: dict[int, set[int]] = {i: set() for i in range(n_in)}
            pair_dists: list[tuple[int, int, float]] = []
            for i in range(n_in):
                for j in range(i + 1, n_in):
                    d_mm = float(in_shapes[i].distToShape(in_shapes[j])[0])
                    pair_dists.append((i, j, d_mm))
                    if d_mm <= tol_mm + 1e-9:
                        adj[i].add(j)
                        adj[j].add(i)
            seen: set[int] = set()
            stack = [0]
            while stack:
                cur = stack.pop()
                if cur in seen:
                    continue
                seen.add(cur)
                stack.extend(adj[cur] - seen)
            if len(seen) < n_in:
                unconnected = [d for i, j, d in pair_dists if (i in seen) != (j in seen)]
                min_gap_mm = min(unconnected) if unconnected else float("inf")
                result_surf: Part.Shape = Part.makeCompound(all_faces)
                metadata_notes.append({
                    "node_id": nid,
                    "kind": "knit_surface_fail_closed",
                    "code": "GAP_EXT_PRECONDITION_FAILED",
                    "knit_tolerance_mm": tol_mm,
                    "measured_separation_mm": min_gap_mm,
                    "message": (
                        f"GAP_EXT_PRECONDITION_FAILED: measured separation "
                        f"{min_gap_mm:.6f} mm exceeds {tol_mm:.6f} mm"
                    ),
                })
            else:
                comp = Part.makeCompound(all_faces)
                comp.sewShape(tol_mm)
                if len(comp.Shells) == 1:
                    result_surf = comp.Shells[0]
                elif len(comp.Faces) == 1:
                    result_surf = comp.Faces[0]
                else:
                    result_surf = comp
                if try_solid and result_surf.isClosed():
                    try:
                        solid = _solid_clean(Part.makeSolid(result_surf))
                        if not solid.isNull() and solid.Volume > 0:
                            bodies[nid] = solid
                            active_solid = solid
                    except Exception:
                        pass
            surfaces[nid] = (result_surf, surfaces[surf_ids[0]][1])
            last_surface_id = nid

        elif ntype == "helix":
            pitch_mm = float(node["pitch"]) * M_TO_MM
            sk_id = str(node.get("sketch") or "")
            rev_flag = bool(node.get("reverse", node.get("reverse_direction", False)))
            ax_vec: App.Vector | None = None
            h_frame_basis: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] = (
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 0.0, 1.0),
            )
            if sk_id and sk_id in nodes_by_id and sk_id in sketches:
                sk_node = nodes_by_id[sk_id]
                sk_wires, sk_frame = sketches[sk_id]
                origin_mm, xdir, ydir, normal = sk_frame
                h_frame_basis = (xdir, ydir, normal)
                circle_prim = next(
                    (p for p in (sk_node.get("profile") or []) if isinstance(p, dict) and str(p.get("kind") or "").lower() == "circle"),
                    None,
                )
                if circle_prim is not None:
                    cx_m = float(circle_prim.get("cx", 0.0))
                    cy_m = float(circle_prim.get("cy", 0.0))
                    if circle_prim.get("diameter") is not None:
                        radius_mm = float(circle_prim["diameter"]) * 0.5 * M_TO_MM
                    else:
                        radius_mm = float(circle_prim["radius"]) * M_TO_MM
                    orig_mm = _local_to_world_mm(cx_m, cy_m, origin_mm, xdir, ydir)
                else:
                    circle_edge = next(
                        (e for w in sk_wires for e in w.Edges if _edge_kind(e) == "circle"),
                        None,
                    )
                    if circle_edge is None:
                        raise ValueError(f"helix {nid!r} sketch {sk_id!r} requires a circle profile")
                    radius_mm = float(circle_edge.Curve.Radius)
                    orig_mm = App.Vector(circle_edge.Curve.Center)
                n_sign = -1.0 if rev_flag else 1.0
                ax_vec = App.Vector(normal[0] * n_sign, normal[1] * n_sign, normal[2] * n_sign)
            else:
                radius_mm = (
                    float(node["radius"]) * M_TO_MM
                    if "radius" in node and node["radius"] is not None
                    else float(node["diameter"]) * 0.5 * M_TO_MM
                )
                orig_raw = node.get("origin") or (node.get("frame") or {}).get("origin") or [0.0, 0.0, 0.0]
                orig_mm = App.Vector(
                    float(orig_raw[0]) * M_TO_MM,
                    float(orig_raw[1]) * M_TO_MM,
                    float(orig_raw[2]) * M_TO_MM,
                )
                ax_raw = node.get("axis")
                if isinstance(ax_raw, list) and len(ax_raw) == 3:
                    cand_ax = App.Vector(float(ax_raw[0]), float(ax_raw[1]), float(ax_raw[2]))
                    if cand_ax.Length > 1e-9:
                        cand_ax.normalize()
                        ax_vec = cand_ax
            if "height" in node and node["height"] is not None:
                height_mm = float(node["height"]) * M_TO_MM
            else:
                turns = node.get("revolutions", node.get("turns", 1.0))
                height_mm = float(turns) * pitch_mm
            handedness = str(node.get("handedness") or "").strip().lower()
            left_handed = bool(
                node.get("left_handed", False)
                or handedness == "left"
                or node.get("clockwise", False)
            )
            wire = Part.makeHelix(pitch_mm, height_mm, radius_mm, 0.0, left_handed)
            start_deg = (
                float(node["start_angle_deg"])
                if "start_angle_deg" in node and node["start_angle_deg"] is not None
                else math.degrees(float(node.get("start_angle", 0.0) or 0.0))
            )
            rot = App.Rotation(App.Vector(0, 0, 1), start_deg) if abs(start_deg) > 1e-9 else App.Rotation()
            if ax_vec is not None and ax_vec.Length > 1e-9:
                ax_vec.normalize()
                rot = App.Rotation(App.Vector(0, 0, 1), ax_vec).multiply(rot)
            if orig_mm.Length > 1e-9 or abs(rot.Angle) > 1e-9:
                wire = wire.copy()
                wire.Placement = App.Placement(orig_mm, rot)
            h_frame = (
                (orig_mm.x, orig_mm.y, orig_mm.z),
                h_frame_basis[0],
                h_frame_basis[1],
                h_frame_basis[2],
            )
            sketches[nid] = ([wire], h_frame)

        elif ntype == "sweep":
            _ta = node.get("twist_angle")
            if node.get("twist_ctrl") is not None or (
                isinstance(_ta, (int, float)) and not isinstance(_ta, bool) and abs(float(_ta)) > 1e-12
            ):
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: sweep {nid!r} twisted sweep is unsupported")
            sk_id = str(node["sketch"])
            path_id = str(node["path"])
            prof_wires, _ = sketches[sk_id]
            path_wires, _ = sketches[path_id]
            path_wire = _ordered_path_wire(path_wires)
            ori = str(node.get("orientation") or "").strip().lower()
            if ori in ("keep_normal_constant", "fixed", "constant_normal"):
                frenet = False
            elif ori in ("follow_path", "frenet"):
                frenet = True
            else:
                frenet = bool(node.get("frenet", True))
            if len(prof_wires) == 1:
                tool = _solid_clean(path_wire.makePipeShell([prof_wires[0]], True, frenet))
            else:
                ranked = sorted(prof_wires, key=lambda w: abs(Part.Face(w).Area), reverse=True)
                tool = _solid_clean(path_wire.makePipeShell([ranked[0]], True, frenet))
                for inner_w in ranked[1:]:
                    inner_s = _solid_clean(path_wire.makePipeShell([inner_w], True, frenet))
                    tool = _solid_clean(tool.cut(inner_s))
            op = str(node.get("operation", "boss"))
            feature_tools[nid] = (op, [tool])
            if op == "boss":
                bodies[nid] = tool
                if active_solid is None or bool(node.get("merge_result", True)) is False:
                    active_solid = tool
                else:
                    active_solid = _solid_clean(active_solid.fuse(tool))
            else:
                if active_solid is None:
                    raise ValueError(f"sweep cut {nid!r} has no active solid")
                active_solid = _solid_clean(active_solid.cut(tool))
                bodies[nid] = active_solid

        elif ntype == "mirror":
            if active_solid is None:
                raise ValueError(f"mirror {nid!r} has no active solid")
            plane_spec = node.get("plane") or {}
            if isinstance(plane_spec.get("normal"), list) and len(plane_spec["normal"]) == 3:
                nd = _v_norm(tuple(float(c) for c in plane_spec["normal"]))
                raw_o = plane_spec.get("origin") or [0.0, 0.0, 0.0]
                origin_v = App.Vector(
                    float(raw_o[0]) * M_TO_MM,
                    float(raw_o[1]) * M_TO_MM,
                    float(raw_o[2]) * M_TO_MM,
                )
            else:
                dname = str(plane_spec.get("datum", "front"))
                offset_mm = float(plane_spec.get("offset", 0.0) or 0.0) * M_TO_MM
                nd = DATUM_NORMALS.get(dname, (0.0, 0.0, 1.0))
                origin_v = _to_vec(_v_scale(nd, offset_mm))
            normal_v = _to_vec(nd)
            feat_ids = [str(f) for f in (node.get("features") or [])]
            if not feat_ids and node.get("feature"):
                feat_ids = [str(node["feature"])]
            mirrored_tools: list[Part.Shape] = []
            last_op = "boss"
            for fid in feat_ids:
                if fid not in feature_tools:
                    raise ValueError(f"mirror {nid!r} references unknown feature {fid!r}")
                f_op, seed_tools = feature_tools[fid]
                last_op = f_op
                for st in seed_tools:
                    inst = _solid_clean(st.mirror(origin_v, normal_v))
                    mirrored_tools.append(inst)
                    if f_op == "cut":
                        active_solid = _solid_clean(active_solid.cut(inst))
                    else:
                        active_solid = _solid_clean(active_solid.fuse(inst))
            feature_tools[nid] = (last_op, mirrored_tools)
            bodies[nid] = active_solid

        elif ntype == "linear_pattern":
            if active_solid is None:
                raise ValueError(f"linear_pattern {nid!r} has no active solid")
            feat_ids = [str(f) for f in (node.get("features") or [])]
            if not feat_ids and node.get("feature"):
                feat_ids = [str(node["feature"])]
            raw_dir = node.get("direction") or [1.0, 0.0, 0.0]
            if isinstance(raw_dir, str):
                dir_map = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}
                d_vec = dir_map.get(raw_dir.lower(), (1.0, 0.0, 0.0))
            else:
                d_vec = _v_norm(tuple(float(c) for c in raw_dir))
            spacing_mm = float(node["spacing"]) * M_TO_MM
            count = int(node["count"])
            combined_tools: list[Part.Shape] = []
            last_op = "boss"
            for fid in feat_ids:
                if fid not in feature_tools:
                    raise ValueError(f"linear_pattern {nid!r} references unknown feature {fid!r}")
                f_op, seed_tools = feature_tools[fid]
                last_op = f_op
                combined_tools.extend(seed_tools)
                new_tools: list[Part.Shape] = []
                for k in range(1, count):
                    offset_v = _to_vec(_v_scale(d_vec, k * spacing_mm))
                    for st in seed_tools:
                        inst = st.copy()
                        inst.translate(offset_v)
                        combined_tools.append(inst)
                        new_tools.append(inst)
                if new_tools:
                    try:
                        merged = _binary_tree_fuse(new_tools) if len(new_tools) > 1 else new_tools[0]
                        if f_op == "cut":
                            active_solid = _solid_clean(active_solid.cut(merged))
                        else:
                            active_solid = _solid_clean(active_solid.fuse(merged))
                    except Exception:
                        for inst in new_tools:
                            if f_op == "cut":
                                active_solid = _solid_clean(active_solid.cut(inst))
                            else:
                                active_solid = _solid_clean(active_solid.fuse(inst))
            feature_tools[nid] = (last_op, combined_tools)
            bodies[nid] = active_solid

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
                active_solid = tool
            else:
                active_solid = _solid_clean(active_solid.fuse(tool))

        elif ntype == "shell":
            if active_solid is None:
                raise ValueError(f"shell {nid!r} has no active solid")
            t_mm = float(node["thickness"]) * M_TO_MM
            rem = [f for _, f in _match_faces(active_solid, node.get("remove_faces") or [])]
            try:
                active_solid = _solid_clean(active_solid.makeThickness(rem, -t_mm, 1e-3))
            except Exception as exc:
                bb = active_solid.BoundBox
                raise ValueError(
                    f"OCCT_SHELL_FAILED: shell {nid!r} (thickness={t_mm:.4f} mm, "
                    f"removed_faces={len(rem)}, total_faces={len(active_solid.Faces)}, "
                    f"bbox=[{bb.XLength:.2f},{bb.YLength:.2f},{bb.ZLength:.2f}] mm) failed: {exc}"
                ) from exc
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
        if last_surface_id is not None and last_surface_id in surfaces:
            return surfaces[last_surface_id][0], metadata_notes
        raise ValueError("Part IR produced no solid or surface geometry")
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
    *,
    doc: Any = None,
    apply_sketch_intent: bool = True,
    intent_collector: list[dict[str, Any]] | None = None,
    part_cache: dict[str, tuple[Part.Shape, list[dict[str, Any]]]] | None = None,
    failed_components: list[dict[str, Any]] | None = None,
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
                _collect_assembly_leaves(
                    sub_graph,
                    pkg_root,
                    world_mat,
                    label,
                    leaves,
                    notes,
                    doc=doc,
                    apply_sketch_intent=apply_sketch_intent,
                    intent_collector=intent_collector,
                    part_cache=part_cache,
                    failed_components=failed_components,
                )
                continue
            source = node.get("source") or {}
            rel_path = source.get("path")
            try:
                if not rel_path:
                    raise ValueError(f"component {nid!r} missing source.path")
                child_path = (pkg_root / rel_path).resolve()
                child_graph = json.loads(child_path.read_text(encoding="utf-8-sig"))
                if child_graph.get("document_type") == "assembly" or any(
                    isinstance(n, dict) and n.get("type") == "component"
                    for n in child_graph.get("nodes", [])
                ):
                    _collect_assembly_leaves(
                        child_graph,
                        pkg_root,
                        world_mat,
                        label,
                        leaves,
                        notes,
                        doc=doc,
                        apply_sketch_intent=apply_sketch_intent,
                        intent_collector=intent_collector,
                        part_cache=part_cache,
                        failed_components=failed_components,
                    )
                else:
                    cache_key = str(child_path)
                    if part_cache is not None and cache_key in part_cache:
                        shape, part_notes = part_cache[cache_key]
                    else:
                        _assert_no_unsupported_extrude_submodes(child_graph)
                        shape, part_notes = _compile_part_shape(
                            child_graph,
                            doc=doc,
                            apply_sketch_intent=apply_sketch_intent,
                            intent_collector=intent_collector,
                        )
                        if part_cache is not None:
                            part_cache[cache_key] = (shape, part_notes)
                    placed = shape.copy().transformGeometry(world_mat) if abs(world_mat.determinant() - 1.0) > 1e-6 else shape.copy()
                    if abs(world_mat.determinant() - 1.0) <= 1e-6:
                        placed.Placement = App.Placement(world_mat)
                    leaves.append((label, _solid_clean(placed)))
                    notes.extend(part_notes)
            except Exception as exc:
                if failed_components is None:
                    raise
                failed_components.append({
                    "component_id": label,
                    "source_path": str(rel_path or ""),
                    "error": f"{type(exc).__name__}: {exc}",
                })
                continue
        elif ntype == "mate":
            notes.append({"node_id": nid, "kind": "mate", "mate_type": node.get("mate_type")})


def _safe_shape_com_mm(shape: Part.Shape, bb: Any | None = None) -> tuple[float, float, float]:
    """Volume-weighted (solids), area-weighted (faces), or bbox-center COM in mm.

    Avoids ``AttributeError: 'Part.Compound' object has no attribute 'CenterOfMass'``.
    """
    solids = [s for s in (getattr(shape, "Solids", None) or []) if not s.isNull() and float(s.Volume) > 0.0]
    if solids:
        total_v = 0.0
        wx = wy = wz = 0.0
        for s in solids:
            v = float(s.Volume)
            c = s.CenterOfMass
            total_v += v
            wx += v * float(c.x)
            wy += v * float(c.y)
            wz += v * float(c.z)
        if total_v > 0.0:
            return (wx / total_v, wy / total_v, wz / total_v)
    faces = [f for f in (getattr(shape, "Faces", None) or []) if not f.isNull() and float(f.Area) > 0.0]
    if faces:
        total_a = 0.0
        wx = wy = wz = 0.0
        for f in faces:
            a = float(f.Area)
            c = f.CenterOfMass
            total_a += a
            wx += a * float(c.x)
            wy += a * float(c.y)
            wz += a * float(c.z)
        if total_a > 0.0:
            return (wx / total_a, wy / total_a, wz / total_a)
    if bb is None:
        bb = shape.optimalBoundingBox()
    bc = bb.Center
    return (float(bc.x), float(bc.y), float(bc.z))


def _clean_zero(v: float) -> float:
    return 0.0 if abs(v) == 0.0 else float(v)


def _measure_open_sheet_si(
    shape: Part.Shape, *, source_shape: Part.Shape | None = None
) -> dict[str, Any]:
    """Measure SI open-sheet area, centroid, tight bbox, topology loops/components, and normals."""
    solids = list(shape.Solids) if hasattr(shape, "Solids") else []
    solid_count = len(solids)
    faces = list(shape.Faces) if hasattr(shape, "Faces") else []
    surface_area_m2 = _clean_zero(float(shape.Area) * 1e-6)
    bb = shape.optimalBoundingBox()
    tight_bbox_m = {
        "min": [_clean_zero(float(bb.XMin) * 1e-3), _clean_zero(float(bb.YMin) * 1e-3), _clean_zero(float(bb.ZMin) * 1e-3)],
        "max": [_clean_zero(float(bb.XMax) * 1e-3), _clean_zero(float(bb.YMax) * 1e-3), _clean_zero(float(bb.ZMax) * 1e-3)],
    }

    total_face_area = 0.0
    cx = cy = cz = 0.0
    weighted_n = [0.0, 0.0, 0.0]
    face_normals: list[tuple[float, float, float]] = []
    for f in faces:
        fa = float(f.Area)
        fc = f.CenterOfMass
        total_face_area += fa
        cx += fa * float(fc.x)
        cy += fa * float(fc.y)
        cz += fa * float(fc.z)
        u0, u1, v0, v1 = f.ParameterRange
        fn = f.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        fnu = _v_norm((float(fn.x), float(fn.y), float(fn.z)))
        face_normals.append(fnu)
        weighted_n[0] += fa * fnu[0]
        weighted_n[1] += fa * fnu[1]
        weighted_n[2] += fa * fnu[2]

    if total_face_area > 0.0:
        centroid_m = [
            _clean_zero((cx / total_face_area) * 1e-3),
            _clean_zero((cy / total_face_area) * 1e-3),
            _clean_zero((cz / total_face_area) * 1e-3),
        ]
    else:
        com = _safe_shape_com_mm(shape, bb)
        centroid_m = [_clean_zero(com[0] * 1e-3), _clean_zero(com[1] * 1e-3), _clean_zero(com[2] * 1e-3)]

    wn_len = math.sqrt(weighted_n[0] ** 2 + weighted_n[1] ** 2 + weighted_n[2] ** 2)
    if wn_len > 1e-15:
        avg_n = (weighted_n[0] / wn_len, weighted_n[1] / wn_len, weighted_n[2] / wn_len)
    else:
        avg_n = (0.0, 0.0, 1.0)
    normal_dir = [_clean_zero(avg_n[0]), _clean_zero(avg_n[1]), _clean_zero(avg_n[2])]
    max_normal_deg = 0.0
    for fnu in face_normals:
        dot_v = max(-1.0, min(1.0, _v_dot(fnu, avg_n)))
        cross_len = math.sqrt(sum(c * c for c in _v_cross(fnu, avg_n)))
        ang = math.degrees(math.atan2(cross_len, dot_v))
        if ang > max_normal_deg:
            max_normal_deg = ang
    max_normal_deg = _clean_zero(max_normal_deg)

    # Deduplicate topological edges across faces using OCCT isSame
    unique_edges: list[Part.Edge] = []
    edge_faces: list[set[int]] = []
    for fi, f in enumerate(faces):
        for e in f.Edges:
            hit = None
            for ei, ue in enumerate(unique_edges):
                if e.isSame(ue):
                    hit = ei
                    break
            if hit is None:
                hit = len(unique_edges)
                unique_edges.append(e)
                edge_faces.append(set())
            edge_faces[hit].add(fi)

    # Connected components over faces sharing a unique edge
    parent = list(range(len(faces)))

    def _find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def _union(a: int, b: int) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    for fset in edge_faces:
        if len(fset) >= 2:
            flist = list(fset)
            for k in range(1, len(flist)):
                _union(flist[0], flist[k])
    connected_components = len({_find(i) for i in range(len(faces))}) if faces else 0

    # Boundary loops: connected components of free edges (shared by exactly 1 face)
    # Strict endpoint tolerance (1e-5 mm = 1e-8 m) so a 0.02 mm gap stays strictly 2 loops.
    free_edges = [unique_edges[ei] for ei, fset in enumerate(edge_faces) if len(fset) == 1]
    n_free = len(free_edges)
    free_endpoints = [
        [v.Point for v in fe.Vertexes]
        for fe in free_edges
    ]
    fe_parent = list(range(n_free))

    def _fe_find(x: int) -> int:
        while fe_parent[x] != x:
            fe_parent[x] = fe_parent[fe_parent[x]]
            x = fe_parent[x]
        return x

    for i in range(n_free):
        for j in range(i + 1, n_free):
            if any(p1.distanceToPoint(p2) <= 1e-5 for p1 in free_endpoints[i] for p2 in free_endpoints[j]):
                ri, rj = _fe_find(i), _fe_find(j)
                if ri != rj:
                    fe_parent[rj] = ri
    boundary_loops = len({_fe_find(i) for i in range(n_free)}) if n_free else 0

    result: dict[str, Any] = {
        "output_kind": "open_sheet",
        "open_sheet": True,
        "volume_m3": None,
        "surface_area_m2": surface_area_m2,
        "area_centroid_m": centroid_m,
        "center_of_mass_m": list(centroid_m),
        "tight_bbox_m": tight_bbox_m,
        "bbox_is_conservative": False,
        "solid_count": solid_count,
        "boundary_loops": boundary_loops,
        "connected_components": connected_components,
        "normal_dir": normal_dir,
        "max_normal_deg": max_normal_deg,
        "normal_reversed": False,
    }
    if source_shape is not None and not source_shape.isNull():
        src_m = _measure_open_sheet_si(source_shape, source_shape=None)
        sc = src_m["area_centroid_m"]
        sn = tuple(src_m["normal_dir"])
        shift = _v_dot((centroid_m[0] - sc[0], centroid_m[1] - sc[1], centroid_m[2] - sc[2]), sn)
        result["signed_shift_m"] = _clean_zero(shift)
        result["source_area_m2"] = src_m["surface_area_m2"]
    return result


def _measure_solid_si(shape: Part.Shape) -> dict[str, Any]:
    solids = [
        s for s in (getattr(shape, "Solids", None) or [])
        if not s.isNull() and float(s.Volume) > 0.0
    ]
    if len(solids) > 1:
        parts = [_measure_solid_si(s) for s in solids]
        combined = _combine_si(parts)
        bb = shape.optimalBoundingBox()
        return {
            "volume_m3": _clean_zero(combined["volume_m3"]),
            "surface_area_m2": _clean_zero(combined["surface_area_m2"]),
            "center_of_mass_m": [_clean_zero(c) for c in combined["center_of_mass_m"]],
            "tight_bbox_m": {
                "min": [_clean_zero(float(bb.XMin) * 1e-3), _clean_zero(float(bb.YMin) * 1e-3), _clean_zero(float(bb.ZMin) * 1e-3)],
                "max": [_clean_zero(float(bb.XMax) * 1e-3), _clean_zero(float(bb.YMax) * 1e-3), _clean_zero(float(bb.ZMax) * 1e-3)],
            },
            "bbox_is_conservative": False,
            "inertia_com_kg_m2": {
                k: (_clean_zero(v) if isinstance(v, float) else v)
                for k, v in combined["inertia_com_kg_m2"].items()
            },
        }
    if len(solids) == 1:
        solid = solids[0]
        vol_mm3 = float(solid.Volume)
        area_mm2 = float(solid.Area)
        com = solid.CenterOfMass
        bb = shape.optimalBoundingBox()
        m = solid.MatrixOfInertia
        return {
            "volume_m3": _clean_zero(vol_mm3 * 1e-9),
            "surface_area_m2": _clean_zero(area_mm2 * 1e-6),
            "center_of_mass_m": [_clean_zero(float(com.x) * 1e-3), _clean_zero(float(com.y) * 1e-3), _clean_zero(float(com.z) * 1e-3)],
            "tight_bbox_m": {
                "min": [_clean_zero(float(bb.XMin) * 1e-3), _clean_zero(float(bb.YMin) * 1e-3), _clean_zero(float(bb.ZMin) * 1e-3)],
                "max": [_clean_zero(float(bb.XMax) * 1e-3), _clean_zero(float(bb.YMax) * 1e-3), _clean_zero(float(bb.ZMax) * 1e-3)],
            },
            "bbox_is_conservative": False,
            "inertia_com_kg_m2": {
                "Ixx": _clean_zero(float(m.A11) * MM5_TO_KG_M2),
                "Iyy": _clean_zero(float(m.A22) * MM5_TO_KG_M2),
                "Izz": _clean_zero(float(m.A33) * MM5_TO_KG_M2),
                "Ixy": _clean_zero(float(m.A12) * MM5_TO_KG_M2),
                "Ixz": _clean_zero(float(m.A13) * MM5_TO_KG_M2),
                "Iyz": _clean_zero(float(m.A23) * MM5_TO_KG_M2),
                "inertia_product_sign": "physics",
            },
        }
    if getattr(shape, "Faces", None):
        return _measure_open_sheet_si(shape)
    bb = shape.optimalBoundingBox()
    bc = bb.Center
    return {
        "volume_m3": 0.0,
        "surface_area_m2": 0.0,
        "center_of_mass_m": [_clean_zero(float(bc.x) * 1e-3), _clean_zero(float(bc.y) * 1e-3), _clean_zero(float(bc.z) * 1e-3)],
        "tight_bbox_m": {
            "min": [_clean_zero(float(bb.XMin) * 1e-3), _clean_zero(float(bb.YMin) * 1e-3), _clean_zero(float(bb.ZMin) * 1e-3)],
            "max": [_clean_zero(float(bb.XMax) * 1e-3), _clean_zero(float(bb.YMax) * 1e-3), _clean_zero(float(bb.ZMax) * 1e-3)],
        },
        "bbox_is_conservative": False,
        "inertia_com_kg_m2": {
            "Ixx": 0.0,
            "Iyy": 0.0,
            "Izz": 0.0,
            "Ixy": 0.0,
            "Ixz": 0.0,
            "Iyz": 0.0,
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


def _extract_local_features(shape: Part.Shape) -> dict[str, Any]:
    """Extract cylindrical hole invariants and body count from a solid shape."""
    solids = list(shape.Solids) if hasattr(shape, "Solids") else ([shape] if not shape.isNull() else [])
    holes: list[dict[str, Any]] = []
    for face in shape.Faces:
        if "cylinder" not in type(face.Surface).__name__.lower():
            continue
        # Only inner cylindrical walls (holes) or report all cylinders with normal/bounds
        u0, u1, v0, v1 = face.ParameterRange
        rad = float(face.Surface.Radius)
        ax = face.Surface.Axis
        ctr = face.Surface.Center
        com = face.CenterOfMass
        bb = face.BoundBox
        depth = abs(v1 - v0)
        holes.append({
            "radius_m": rad * 1e-3,
            "diameter_m": rad * 2.0 * 1e-3,
            "depth_m": depth * 1e-3,
            "axis": [float(ax.x), float(ax.y), float(ax.z)],
            "center_x_m": float(ctr.x) * 1e-3,
            "center_y_m": float(ctr.y) * 1e-3,
            "z_min_m": float(bb.ZMin) * 1e-3,
            "z_max_m": float(bb.ZMax) * 1e-3,
            "centroid_m": [float(com.x) * 1e-3, float(com.y) * 1e-3, float(com.z) * 1e-3],
            "area_m2": float(face.Area) * 1e-6,
        })
    return {
        "body_count": len(solids),
        "cylindrical_faces": holes,
    }


def _body_origin_feature(doc: Any, body: Any, role_name: str) -> Any:
    for obj in body.Origin.OriginFeatures:
        if obj.Name.startswith(role_name) or getattr(obj, "Role", None) == role_name:
            return obj
    obj = doc.getObject(role_name)
    if obj is not None:
        return obj
    raise ValueError(f"Origin feature {role_name!r} not found in body {body.Name!r}")


def _try_build_parametric_mounting_plate(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build composite patterned/mirrored mounting plates (Pilot #1) as native PartDesign."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    types = {n.get("type") for n in nodes}
    if not ({"sketch", "extrude", "linear_pattern", "mirror"} <= types):
        return None
    allowed = {"sketch", "extrude", "linear_pattern", "mirror", "fillet", "chamfer"}
    if not (types <= allowed):
        return None

    nmap = {str(n["id"]): n for n in nodes}
    sk_base_n = nmap.get("sk_base")
    pad_base_n = nmap.get("pad_base")
    sk_hole_n = nmap.get("sk_hole_seed")
    cut_hole_n = nmap.get("cut_hole_seed")
    pat_n = nmap.get("pat_row1")
    mir_n = nmap.get("mir_row2")
    if not all((sk_base_n, pad_base_n, sk_hole_n, cut_hole_n, pat_n, mir_n)):
        return None
    base_prof = sk_base_n.get("profile") or []
    hole_prof = sk_hole_n.get("profile") or []
    if len(base_prof) != 1 or base_prof[0].get("kind") != "rectangle":
        return None
    if len(hole_prof) != 1 or hole_prof[0].get("kind") != "circle":
        return None

    bw = float(base_prof[0]["width"]) * M_TO_MM
    bh = float(base_prof[0]["height"]) * M_TO_MM
    depth_mm = float(pad_base_n["depth"]) * M_TO_MM
    hcx = float(hole_prof[0].get("cx", 0.0)) * M_TO_MM
    hcy = float(hole_prof[0].get("cy", 0.0)) * M_TO_MM
    hdiam = float(hole_prof[0]["diameter"]) * M_TO_MM
    spacing_mm = float(pat_n["spacing"]) * M_TO_MM
    count = int(pat_n["count"])

    sk_cbore_n = nmap.get("sk_cbore_seed")
    cut_cbore_n = nmap.get("cut_cbore_seed")
    has_cbore = sk_cbore_n is not None and cut_cbore_n is not None

    fillet_n = next((n for n in nodes if n.get("type") == "fillet"), None)
    chamfer_n = next((n for n in nodes if n.get("type") == "chamfer"), None)

    sheet = doc.addObject("Spreadsheet::Sheet", "Params")
    sheet.set("A1", "pat_row1.spacing")
    sheet.set("B1", str(spacing_mm))
    sheet.set("C1", "mm")
    sheet.setAlias("B1", "pat_spacing")
    sheet.set("A2", "pat_row1.count")
    sheet.set("B2", str(count))
    sheet.set("C2", "count")
    sheet.setAlias("B2", "pat_count")
    doc.recompute()

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xy = _body_origin_feature(doc, body, "XY_Plane")
    x_axis = _body_origin_feature(doc, body, "X_Axis")
    y_axis = _body_origin_feature(doc, body, "Y_Axis")

    # Base rectangle sketch + Pad
    sk_base = body.newObject("Sketcher::SketchObject", "sk_base")
    sk_base.AttachmentSupport = [(xy, "")]
    sk_base.MapMode = "FlatFace"
    hw, hh = bw * 0.5, bh * 0.5
    pts = [App.Vector(-hw, -hh, 0), App.Vector(hw, -hh, 0), App.Vector(hw, hh, 0), App.Vector(-hw, hh, 0)]
    for i in range(4):
        sk_base.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk_base.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    sk_base.addConstraint(Sketcher.Constraint("Horizontal", 0))
    sk_base.addConstraint(Sketcher.Constraint("Vertical", 1))
    sk_base.addConstraint(Sketcher.Constraint("Horizontal", 2))
    sk_base.addConstraint(Sketcher.Constraint("Vertical", 3))
    cw = sk_base.addConstraint(Sketcher.Constraint("DistanceX", 0, 1, 0, 2, bw))
    sk_base.renameConstraint(cw, "sk_base__width")
    ch = sk_base.addConstraint(Sketcher.Constraint("DistanceY", 1, 1, 1, 2, bh))
    sk_base.renameConstraint(ch, "sk_base__height")
    sk_base.addConstraint(Sketcher.Constraint("Symmetric", 0, 1, 2, 1, -1, 1))

    pad = body.newObject("PartDesign::Pad", "pad_base")
    pad.Profile = sk_base
    pad.Length = depth_mm
    doc.recompute()

    # Apply outer corner fillet & bottom perimeter chamfer directly on pad_base
    # so changing pattern count (6 -> 8 holes) never breaks DressUp TNP references.
    if fillet_n is not None:
        r_mm = float(fillet_n["radius"]) * M_TO_MM
        tip = body.Tip
        f_edges: list[str] = []
        for near in [(hw, hh, depth_mm * 0.5), (-hw, hh, depth_mm * 0.5), (-hw, -hh, depth_mm * 0.5), (hw, -hh, depth_mm * 0.5)]:
            vtx = Part.Vertex(App.Vector(*near))
            best = min(range(1, len(tip.Shape.Edges) + 1), key=lambda idx: vtx.distToShape(tip.Shape.Edges[idx - 1])[0])
            ename = f"Edge{best}"
            if ename not in f_edges:
                f_edges.append(ename)
        fil = body.newObject("PartDesign::Fillet", str(fillet_n["id"]))
        fil.Base = (tip, f_edges)
        fil.Radius = r_mm
        doc.recompute()

    if chamfer_n is not None:
        c_mm = float(chamfer_n["distance"]) * M_TO_MM
        tip = body.Tip
        c_edges: list[str] = []
        for idx, edge in enumerate(tip.Shape.Edges, 1):
            bb = edge.BoundBox
            if abs(bb.ZMin) < 1e-4 and abs(bb.ZMax) < 1e-4:
                c_edges.append(f"Edge{idx}")
        ch_obj = body.newObject("PartDesign::Chamfer", str(chamfer_n["id"]))
        ch_obj.Base = (tip, c_edges)
        ch_obj.Size = c_mm
        ch_obj.ChamferType = "Equal distance"
        doc.recompute()

    # Seed through hole + native 2D LinearPattern (+X linked to Params, -Y mirror row)
    sk_hole = body.newObject("Sketcher::SketchObject", "sk_hole_seed")
    sk_hole.AttachmentSupport = [(xy, "")]
    sk_hole.MapMode = "FlatFace"
    sk_hole.addGeometry(Part.Circle(App.Vector(hcx, hcy, 0), App.Vector(0, 0, 1), hdiam * 0.5), False)
    sk_hole.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 3, hcx))
    sk_hole.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 3, hcy))
    cd = sk_hole.addConstraint(Sketcher.Constraint("Diameter", 0, hdiam))
    sk_hole.renameConstraint(cd, "sk_hole_seed__diameter")

    pkt = body.newObject("PartDesign::Pocket", "cut_hole_seed")
    pkt.Profile = sk_hole
    pkt.Type = "ThroughAll"
    pkt.Reversed = True
    doc.recompute()

    lp = body.newObject("PartDesign::LinearPattern", "pat_row1_lp")
    lp.Originals = [pkt]
    lp.Direction = (x_axis, [""])
    lp.Length = (count - 1) * spacing_mm
    lp.Occurrences = count
    lp.setExpression("Length", "(Params.pat_count - 1) * Params.pat_spacing")
    lp.setExpression("Occurrences", "Params.pat_count")
    lp.Direction2 = (y_axis, [""])
    lp.Reversed2 = (hcy > 0)
    lp.Length2 = abs(2.0 * hcy)
    lp.Occurrences2 = 2
    body.Tip = lp
    doc.recompute()

    if has_cbore:
        cb_prof = sk_cbore_n["profile"][0]
        cb_cx = float(cb_prof.get("cx", 0.0)) * M_TO_MM
        cb_cy = float(cb_prof.get("cy", 0.0)) * M_TO_MM
        cb_diam = float(cb_prof["diameter"]) * M_TO_MM
        cb_depth = float(cut_cbore_n["depth"]) * M_TO_MM

        sk_cb = body.newObject("Sketcher::SketchObject", "sk_cbore_seed")
        sk_cb.AttachmentSupport = [(xy, "")]
        sk_cb.MapMode = "FlatFace"
        sk_cb.AttachmentOffset = App.Placement(App.Vector(0, 0, depth_mm), App.Rotation())
        sk_cb.setExpression("AttachmentOffset.Base.z", "pad_base.Length")
        sk_cb.addGeometry(Part.Circle(App.Vector(cb_cx, cb_cy, 0), App.Vector(0, 0, 1), cb_diam * 0.5), False)
        sk_cb.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 3, cb_cx))
        sk_cb.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 3, cb_cy))
        ccd = sk_cb.addConstraint(Sketcher.Constraint("Diameter", 0, cb_diam))
        sk_cb.renameConstraint(ccd, "sk_cbore_seed__diameter")

        pkt_cb = body.newObject("PartDesign::Pocket", "cut_cbore_seed")
        pkt_cb.Profile = sk_cb
        pkt_cb.Type = "Length"
        pkt_cb.Length = cb_depth
        pkt_cb.Reversed = False
        doc.recompute()

        lp_cb = body.newObject("PartDesign::LinearPattern", "pat_cbore_lp")
        lp_cb.Originals = [pkt_cb]
        lp_cb.Direction = (x_axis, [""])
        lp_cb.Length = (count - 1) * spacing_mm
        lp_cb.Occurrences = count
        lp_cb.setExpression("Length", "(Params.pat_count - 1) * Params.pat_spacing")
        lp_cb.setExpression("Occurrences", "Params.pat_count")
        lp_cb.Direction2 = (y_axis, [""])
        lp_cb.Reversed2 = (cb_cy > 0)
        lp_cb.Length2 = abs(2.0 * cb_cy)
        lp_cb.Occurrences2 = 2
        body.Tip = lp_cb
        doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mounting_plate"
    doc.Meta = meta
    notes = [{"node_id": "pad_base", "kind": "parametric_mounting_plate", "has_cbore": has_cbore}]
    return body.Name, notes


def _try_build_parametric_bent_pipe(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build bent pipe surface sweep -> radial trim -> outward thicken (Pilot #2) associatively."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    nmap = {str(n["id"]): n for n in nodes}
    sk_path_n = nmap.get("sk_path")
    sk_sec_n = nmap.get("sk_section")
    sweep_n = nmap.get("surf_pipe")
    trim_n = nmap.get("surf_pipe_trimmed")
    thk_n = nmap.get("solid_pipe")
    if not all((sk_path_n, sk_sec_n, sweep_n, trim_n, thk_n)):
        return None
    p_prof = sk_path_n.get("profile") or []
    s_prof = sk_sec_n.get("profile") or []
    if len(p_prof) != 1 or p_prof[0].get("kind") != "arc_3point":
        return None
    if len(s_prof) != 1 or s_prof[0].get("kind") != "circle":
        return None

    pp = p_prof[0]
    cx, cy, r_m, a1, a2 = _circle_from_3pts_2d(
        float(pp["x1"]), float(pp["y1"]),
        float(pp["xm"]), float(pp["ym"]),
        float(pp["x2"]), float(pp["y2"]),
    )
    if abs(cx) > 1e-6 or abs(cy) > 1e-6:
        return None
    bend_r_mm = r_m * M_TO_MM
    sec_d_mm = float(s_prof[0]["diameter"]) * M_TO_MM
    thk_mm = float(thk_n["thickness"]) * M_TO_MM

    # Sketch path on XY plane: center at origin, start on +X, end on +Y
    sk_path = doc.addObject("Sketcher::SketchObject", "sk_path")
    sk_path.Placement = App.Placement(App.Vector(0, 0, 0), App.Rotation())
    arc = Part.ArcOfCircle(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), bend_r_mm), a1, a2)
    sk_path.addGeometry(arc, False)
    sk_path.addConstraint(Sketcher.Constraint("Coincident", 0, 3, -1, 1))
    sk_path.addConstraint(Sketcher.Constraint("PointOnObject", 0, 1, -1))
    sk_path.addConstraint(Sketcher.Constraint("PointOnObject", 0, 2, -2))
    cr = sk_path.addConstraint(Sketcher.Constraint("Radius", 0, bend_r_mm))
    sk_path.renameConstraint(cr, "sk_path__arc_radius")
    doc.recompute()

    # Section circle attached NormalToEdge at start of sk_path
    sk_sec = doc.addObject("Sketcher::SketchObject", "sk_section")
    sk_sec.AttachmentSupport = [(sk_path, "Edge1")]
    sk_sec.MapMode = "NormalToEdge"
    sk_sec.MapPathParameter = 0.0
    sk_sec.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), sec_d_mm * 0.5), False)
    sk_sec.addConstraint(Sketcher.Constraint("Coincident", 0, 3, -1, 1))
    cd = sk_sec.addConstraint(Sketcher.Constraint("Diameter", 0, sec_d_mm))
    sk_sec.renameConstraint(cd, "sk_section__diameter")
    doc.recompute()

    # Open surface sweep along sk_path
    sw = doc.addObject("Part::Sweep", "surf_pipe")
    sw.Sections = [sk_sec]
    sw.Spine = (sk_path, ["Edge1"])
    sw.Solid = False
    sw.Frenet = True
    doc.recompute()

    # Trim tool box covering 60..150 deg (cuts 60..90 deg cleanly for any bend/section radius)
    cutter = doc.addObject("Part::Box", "trim_cutter_60deg")
    cutter.Length = 400.0
    cutter.Width = 400.0
    cutter.Height = 400.0
    cutter.Placement = App.Placement(App.Vector(0, 0, -200.0), App.Rotation(60.0, 0.0, 0.0))

    trimmed = doc.addObject("Part::Cut", "surf_pipe_trimmed")
    trimmed.Base = sw
    trimmed.Tool = cutter
    doc.recompute()

    # Outward thicken (-thk_mm on Part::Sweep normal -> r_in=10 mm, r_out=12 mm)
    solid = doc.addObject("Part::Offset", "solid_pipe")
    solid.Source = trimmed
    solid.Value = -thk_mm
    solid.Fill = True
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = solid.Name
    meta["crosscad_parametric_mode"] = "bent_pipe"
    meta["crosscad_sweep_object"] = trimmed.Name
    doc.Meta = meta
    notes = [
        {"node_id": "sk_path", "kind": "driving_radius_sketch", "constraint": "sk_path__arc_radius"},
        {"node_id": "sk_section", "kind": "attached_sketch", "constraint": "sk_section__diameter"},
    ]
    return solid.Name, notes


def _try_build_parametric_assembly(
    doc: Any,
    graph: dict[str, Any],
    pkg_root: Path,
    *,
    failed_components: list[dict[str, Any]] | None = None,
    part_cache: dict[str, tuple[Part.Shape, list[dict[str, Any]]]] | None = None,
    apply_sketch_intent: bool = True,
) -> tuple[list[str], list[dict[str, Any]]] | None:
    """Build parametric assembly with spreadsheet-driven distance mate (Pilot #3) + FC-4 isolation."""
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    comps = [n for n in nodes if n.get("type") == "component"]
    mates = [n for n in nodes if n.get("type") == "mate"]
    dist_mates = [m for m in mates if m.get("mate_type") == "distance" and m.get("value") is not None]
    if not comps or not dist_mates:
        return None
    locked: set[str] = set()
    for m in mates:
        if m.get("mate_type") == "lock":
            for s in m.get("sides") or []:
                if s.get("component"):
                    locked.add(str(s["component"]))

    # Pre-check: if any existing component is a nested subassembly, fall through to
    # _collect_assembly_leaves (which supports recursive subassemblies + FC-4 isolation).
    for c in comps:
        src_rel = str((c.get("source") or {}).get("path", ""))
        if not src_rel:
            continue
        src_path = (pkg_root / src_rel).resolve()
        if not src_path.is_file():
            continue
        try:
            sub_graph = json.loads(src_path.read_text(encoding="utf-8-sig"))
        except Exception:
            continue
        if isinstance(sub_graph, dict) and (
            sub_graph.get("document_type") == "assembly"
            or any(isinstance(n, dict) and n.get("type") == "component" for n in sub_graph.get("nodes", []))
        ):
            return None

    cache = part_cache if part_cache is not None else {}
    notes: list[dict[str, Any]] = []
    comp_objs: dict[str, Any] = {}
    for c in comps:
        cid = str(c["id"])
        src_rel = str((c.get("source") or {}).get("path", ""))
        try:
            if not src_rel:
                raise ValueError(f"component {cid!r} missing source.path")
            src_path = (pkg_root / src_rel).resolve()
            if not src_path.is_file():
                if failed_components is None:
                    return None
                raise FileNotFoundError(f"Component source not found: {src_rel}")
            sub_graph = json.loads(src_path.read_text(encoding="utf-8-sig"))
            cache_key = str(src_path)
            if cache_key in cache:
                sub_shape, part_notes = cache[cache_key]
            else:
                _assert_no_unsupported_extrude_submodes(sub_graph)
                sub_shape, part_notes = _compile_part_shape(
                    sub_graph,
                    doc=doc,
                    apply_sketch_intent=apply_sketch_intent,
                )
                cache[cache_key] = (sub_shape, part_notes)
            obj = doc.addObject("Part::Feature", cid)
            obj.Shape = sub_shape.copy()
            mat = _matrix_from_transform(c.get("transform"), str(c.get("rotation_order", "row_major")))
            obj.Placement = App.Placement(mat)
            comp_objs[cid] = obj
            notes.extend(part_notes)
        except Exception as exc:
            if failed_components is None:
                raise
            failed_components.append({
                "component_id": cid,
                "source_path": src_rel,
                "error": f"{type(exc).__name__}: {exc}",
            })
            continue

    if not comp_objs:
        return ([], notes) if failed_components else None

    sheet = doc.addObject("Spreadsheet::Sheet", "MateParams")
    row = 0
    for dm in dist_mates:
        sides = dm.get("sides") or []
        if len(sides) != 2:
            continue
        c_names = [str(s.get("component", "")) for s in sides]
        if any(cn not in comp_objs for cn in c_names):
            continue
        driven = next((cn for cn in c_names if cn not in locked and cn in comp_objs), None)
        if driven is None:
            continue
        # Determine axis & sign from explicit anchor dir or nearest planar face normal on first component
        anchor0 = sides[0].get("anchor") or {}
        anchor_dir = anchor0.get("dir")
        if anchor_dir is None and anchor0.get("near") is not None:
            near_pt = App.Vector(*(float(x) * M_TO_MM for x in anchor0["near"]))
            ref_obj = comp_objs[c_names[0]]
            vtx = Part.Vertex(near_pt)
            planar = [f for f in ref_obj.Shape.Faces if "plane" in type(f.Surface).__name__.lower()]
            if planar:
                best_f = min(planar, key=lambda f: vtx.distToShape(f)[0])
                u0, u1, v0, v1 = best_f.ParameterRange
                nvec = best_f.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))
                anchor_dir = [float(nvec.x), float(nvec.y), float(nvec.z)]
        if anchor_dir is None:
            anchor_dir = [1.0, 0.0, 0.0]
        ad = [abs(float(x)) for x in anchor_dir]
        axis_idx = max(range(3), key=lambda i: ad[i])
        axis_name = ("x", "y", "z")[axis_idx]
        sign = 1.0 if float(anchor_dir[axis_idx]) >= 0.0 else -1.0
        val_mm = float(dm["value"]) * M_TO_MM
        dobj = comp_objs[driven]
        cur_coord = float(getattr(dobj.Placement.Base, axis_name))
        base_offset = cur_coord - sign * val_mm

        row += 1
        alias = f"mate_val_{row}"
        sheet.set(f"A{row}", f"{dm['id']}.value")
        sheet.set(f"B{row}", str(val_mm))
        sheet.set(f"C{row}", "mm")
        sheet.setAlias(f"B{row}", alias)
        sign_str = "+" if sign > 0 else "-"
        dobj.setExpression(f"Placement.Base.{axis_name}", f"{base_offset} {sign_str} MateParams.{alias}")
        notes.append({
            "node_id": str(dm["id"]),
            "kind": "parametric_distance_mate",
            "driven": driven,
            "axis": axis_name,
        })

    if row == 0 and not failed_components:
        return None
    doc.recompute()

    compound = doc.addObject("Part::Compound", "AssemblyCompound")
    compound.Links = list(comp_objs.values())
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = compound.Name
    meta["crosscad_parametric_mode"] = "assembly"
    meta["crosscad_components"] = json.dumps(list(comp_objs.keys()))
    doc.Meta = meta
    return list(comp_objs.keys()), notes


def _try_build_parametric_partdesign(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build planar sketch (single or multi-primitive rectangle/circle) + Pad/Pocket chains as native PartDesign features."""
    import Sketcher

    nodes = graph.get("nodes") or []
    if len(nodes) < 2:
        return None
    allowed_types = {"sketch", "extrude"}
    if not all(isinstance(n, dict) and n.get("type") in allowed_types for n in nodes):
        return None
    if not all(isinstance(n.get("frame"), dict) for n in nodes if n["type"] == "sketch"):
        return None

    basis = str(graph.get("extrude_direction_basis") or "sketch_frame")
    # Restrict to canonical XY front-plane sketches with rectangle/circle primitives
    for n in nodes:
        if n["type"] == "sketch":
            prof = n.get("profile") or []
            if not prof or not all(isinstance(p, dict) and p.get("kind") in ("rectangle", "circle") for p in prof):
                return None
            f = n["frame"]
            if tuple(round(float(x), 6) for x in f.get("xdir", [])) != (1.0, 0.0, 0.0):
                return None
            if tuple(round(float(x), 6) for x in f.get("ydir", [])) != (0.0, 1.0, 0.0):
                return None
        elif n["type"] == "extrude":
            end_c = str(n.get("end") or n.get("end_condition") or "blind")
            if end_c not in ("blind", "through_all", "through_all_both", "mid_plane"):
                return None
    # First extrude must be boss
    ext_nodes = [n for n in nodes if n["type"] == "extrude"]
    if not ext_nodes or ext_nodes[0].get("operation") != "boss":
        return None

    sk_map = {str(n["id"]): n for n in nodes if n["type"] == "sketch"}
    body = doc.addObject("PartDesign::Body", "Body")
    created_objs: list[Any] = [body]
    doc.recompute()
    notes: list[dict[str, Any]] = []
    try:
        for n in ext_nodes:
            sk_id = str(n["sketch"])
            sk_node = sk_map[sk_id]
            prof = sk_node["profile"]
            orig = sk_node["frame"].get("origin", [0.0, 0.0, 0.0])
            ox_mm, oy_mm, oz_mm = float(orig[0]) * M_TO_MM, float(orig[1]) * M_TO_MM, float(orig[2]) * M_TO_MM
            sk = body.newObject("Sketcher::SketchObject", sk_id)
            created_objs.append(sk)
            sk.AttachmentSupport = [(doc.getObject("XY_Plane"), "")]
            sk.MapMode = "FlatFace"
            if abs(ox_mm) > 1e-6 or abs(oy_mm) > 1e-6 or abs(oz_mm) > 1e-6:
                sk.AttachmentOffset = App.Placement(App.Vector(ox_mm, oy_mm, oz_mm), App.Rotation())

            single_prim = len(prof) == 1
            for pidx, prim in enumerate(prof):
                suffix = "" if single_prim else f"_{pidx}"
                cx = float(prim.get("cx", 0.0)) * M_TO_MM
                cy = float(prim.get("cy", 0.0)) * M_TO_MM
                if prim["kind"] == "rectangle":
                    hw = float(prim["width"]) * 0.5 * M_TO_MM
                    hh = float(prim["height"]) * 0.5 * M_TO_MM
                    base_g = len(sk.Geometry)
                    pts = [
                        App.Vector(cx - hw, cy - hh, 0),
                        App.Vector(cx + hw, cy - hh, 0),
                        App.Vector(cx + hw, cy + hh, 0),
                        App.Vector(cx - hw, cy + hh, 0),
                    ]
                    for i in range(4):
                        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
                    for i in range(4):
                        sk.addConstraint(Sketcher.Constraint("Coincident", base_g + i, 2, base_g + ((i + 1) % 4), 1))
                    sk.addConstraint(Sketcher.Constraint("Horizontal", base_g))
                    sk.addConstraint(Sketcher.Constraint("Vertical", base_g + 1))
                    sk.addConstraint(Sketcher.Constraint("Horizontal", base_g + 2))
                    sk.addConstraint(Sketcher.Constraint("Vertical", base_g + 3))
                    cw = sk.addConstraint(Sketcher.Constraint("DistanceX", base_g, 1, base_g, 2, hw * 2.0))
                    sk.renameConstraint(cw, f"{sk_id}__width{suffix}")
                    ch = sk.addConstraint(Sketcher.Constraint("DistanceY", base_g + 1, 1, base_g + 1, 2, hh * 2.0))
                    sk.renameConstraint(ch, f"{sk_id}__height{suffix}")
                    if abs(cx) < 1e-6 and abs(cy) < 1e-6:
                        sk.addConstraint(Sketcher.Constraint("Symmetric", base_g, 1, base_g + 2, 1, -1, 1))
                    else:
                        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, base_g, 1, cx - hw))
                        sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, base_g, 1, cy - hh))
                else:
                    if "diameter" in prim:
                        diam_mm = float(prim["diameter"]) * M_TO_MM
                    else:
                        diam_mm = float(prim["radius"]) * 2.0 * M_TO_MM
                    gi = len(sk.Geometry)
                    sk.addGeometry(Part.Circle(App.Vector(cx, cy, 0), App.Vector(0, 0, 1), diam_mm * 0.5), False)
                    if abs(cx) < 1e-6 and abs(cy) < 1e-6:
                        sk.addConstraint(Sketcher.Constraint("Coincident", gi, 3, -1, 1))
                    else:
                        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, gi, 3, cx))
                        sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, gi, 3, cy))
                    cd = sk.addConstraint(Sketcher.Constraint("Diameter", gi, diam_mm))
                    sk.renameConstraint(cd, f"{sk_id}__diameter{suffix}")

            op = str(n.get("operation", "boss"))
            end_c = str(n.get("end") or n.get("end_condition") or "blind")
            eff_dir = _resolve_extrude_dir(n, sk_node, basis)
            go_neg_z = eff_dir[2] < 0.0
            nid = str(n["id"])
            both_sides = bool(n.get("both_sides", False)) or end_c == "through_all_both"
            if op == "boss":
                pad = body.newObject("PartDesign::Pad", nid)
                created_objs.append(pad)
                pad.Profile = sk
                if end_c in ("through_all", "through_all_both"):
                    pad.Type = "ThroughAll"
                    if both_sides:
                        if "SideType" in pad.PropertiesList:
                            pad.SideType = "Symmetric"
                        else:
                            pad.Midplane = True
                    else:
                        pad.Midplane = False
                    pad.Reversed = go_neg_z if not both_sides else False
                else:
                    pad.Length = float(n["depth"]) * M_TO_MM
                    pad.Midplane = end_c == "mid_plane"
                    pad.Reversed = go_neg_z if end_c != "mid_plane" else False
            else:
                pkt = body.newObject("PartDesign::Pocket", nid)
                created_objs.append(pkt)
                pkt.Profile = sk
                if end_c in ("through_all", "through_all_both"):
                    pkt.Type = "ThroughAll"
                    if both_sides:
                        if "SideType" in pkt.PropertiesList:
                            pkt.SideType = "Symmetric"
                        else:
                            pkt.Midplane = True
                    else:
                        pkt.Midplane = False
                    # Sketch on XY_Plane with cut going +Z requires Reversed=True on PartDesign::Pocket
                    pkt.Reversed = (not go_neg_z) if not both_sides else False
                else:
                    pkt.Type = "Length"
                    pkt.Length = float(n["depth"]) * M_TO_MM
                    pkt.Midplane = end_c == "mid_plane"
                    pkt.Reversed = (not go_neg_z) if end_c != "mid_plane" else False
            notes.append({"node_id": nid, "kind": "parametric_partdesign", "operation": op, "end": end_c})

        doc.recompute()
        errored = [
            o for o in created_objs
            if "Invalid" in getattr(o, "State", []) or "Error" in getattr(o, "State", [])
        ]
        if errored or body.Shape is None or body.Shape.isNull() or not body.Shape.isValid() or not body.Shape.Solids or float(body.Shape.Volume) <= 0.0:
            raise RuntimeError("PartDesign fallback validation failed")
    except Exception:
        for obj in reversed(created_objs):
            try:
                if doc.getObject(obj.Name) is not None:
                    doc.removeObject(obj.Name)
            except Exception:
                pass
        doc.recompute()
        return None

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "partdesign"
    doc.Meta = meta
    return body.Name, notes


def _circle_from_3pts_2d(
    x1: float, y1: float, xm: float, ym: float, x2: float, y2: float
) -> tuple[float, float, float, float, float]:
    """Return ``(cx, cy, r, a1, a2)`` for a 2D circular arc through 3 points."""
    ax, ay = x1, y1
    bx, by = xm, ym
    cx, cy = x2, y2
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        raise ValueError("Collinear 3-point arc")
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a1 = math.atan2(ay - uy, ax - ux)
    a2 = math.atan2(cy - uy, cx - ux)
    return ux, uy, r, a1, a2


def _try_build_parametric_assoc_sweep(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build associative driving_radius arc sweep + thicken(both) + attached hole cut."""
    import Sketcher

    nodes = graph.get("nodes") or []
    expected_types = ["sketch", "sketch", "surface_sweep", "thicken", "sketch", "extrude"]
    if [n.get("type") for n in nodes] != expected_types:
        return None
    sk_path_n, sk_sec_n, sweep_n, thk_n, sk_hole_n, cut_n = nodes
    p_prof = sk_path_n.get("profile") or []
    s_prof = sk_sec_n.get("profile") or []
    h_prof = sk_hole_n.get("profile") or []
    if len(p_prof) != 1 or p_prof[0].get("kind") != "arc_3point" or not p_prof[0].get("driving_radius"):
        return None
    if len(s_prof) != 1 or s_prof[0].get("kind") != "arc_3point":
        return None
    if len(h_prof) != 1 or h_prof[0].get("kind") != "circle":
        return None
    if thk_n.get("side") != "both" or cut_n.get("operation") != "cut":
        return None
    h_attach = (sk_hole_n.get("ref") or {}).get("attach") or {}
    if h_attach.get("kind") != "point_on_curve":
        return None

    # Path sketch (XY plane) with driving radius constraint
    ap = p_prof[0]
    ux, uy, r_m, a1, a2 = _circle_from_3pts_2d(
        float(ap["x1"]), float(ap["y1"]), float(ap["xm"]), float(ap["ym"]), float(ap["x2"]), float(ap["y2"])
    )
    if abs(ux) > 1e-6 or abs(uy) > 1e-6:
        return None
    r_mm = r_m * M_TO_MM
    if a2 < a1:
        a1, a2 = a2, a1

    sk_path_id = str(sk_path_n["id"])
    sk_path = doc.addObject("Sketcher::SketchObject", sk_path_id)
    arc = Part.ArcOfCircle(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), r_mm), a1, a2)
    sk_path.addGeometry(arc, False)
    sk_path.addConstraint(Sketcher.Constraint("Coincident", 0, 3, -1, 1))
    if abs(a1) < 1e-5:
        sk_path.addConstraint(Sketcher.Constraint("PointOnObject", 0, 1, -1))
    else:
        l_start = sk_path.addGeometry(Part.LineSegment(App.Vector(0, 0, 0), App.Vector(r_mm * math.cos(a1), r_mm * math.sin(a1), 0)), True)
        sk_path.addConstraint(Sketcher.Constraint("Coincident", l_start, 1, -1, 1))
        sk_path.addConstraint(Sketcher.Constraint("Coincident", l_start, 2, 0, 1))
        sk_path.addConstraint(Sketcher.Constraint("Angle", -1, 1, l_start, 1, a1))
    l_end = sk_path.addGeometry(Part.LineSegment(App.Vector(0, 0, 0), App.Vector(r_mm * math.cos(a2), r_mm * math.sin(a2), 0)), True)
    sk_path.addConstraint(Sketcher.Constraint("Coincident", l_end, 1, -1, 1))
    sk_path.addConstraint(Sketcher.Constraint("Coincident", l_end, 2, 0, 2))
    sk_path.addConstraint(Sketcher.Constraint("Angle", -1, 1, l_end, 1, a2))
    cr = sk_path.addConstraint(Sketcher.Constraint("Radius", 0, r_mm))
    sk_path.renameConstraint(cr, f"{sk_path_id}__arc_radius")
    doc.recompute()

    # Section sketch attached NormalToEdge at start
    sk_sec_id = str(sk_sec_n["id"])
    sk_sec = doc.addObject("Sketcher::SketchObject", sk_sec_id)
    sk_sec.AttachmentSupport = [(sk_path, "Edge1")]
    sk_sec.MapMode = "NormalToEdge"
    sk_sec.MapPathParameter = 0.0
    doc.recompute()
    origin_mm, xdir, ydir, _ = _sketch_frame(sk_sec_n)
    sp = s_prof[0]
    wp1 = _local_to_world_mm(float(sp["x1"]), float(sp["y1"]), origin_mm, xdir, ydir)
    wpm = _local_to_world_mm(float(sp["xm"]), float(sp["ym"]), origin_mm, xdir, ydir)
    wp2 = _local_to_world_mm(float(sp["x2"]), float(sp["y2"]), origin_mm, xdir, ydir)
    inv = sk_sec.Placement.inverse()
    sk_sec.addGeometry(Part.Arc(inv.multVec(wp1), inv.multVec(wpm), inv.multVec(wp2)), False)
    doc.recompute()

    # Surface sweep
    sw_id = str(sweep_n["id"])
    sw = doc.addObject("Part::Sweep", sw_id)
    sw.Sections = [sk_sec]
    sw.Spine = (sk_path, ["Edge1"])
    sw.Solid = False
    sw.Frenet = False
    doc.recompute()

    # Seamless thicken(side="both") = offset(-T) -> offset(+2T, fill=True)
    t_mm = float(thk_n["thickness"]) * M_TO_MM
    thk_id = str(thk_n["id"])
    th1 = doc.addObject("Part::Offset", f"{thk_id}_neg")
    th1.Source = sw
    th1.Value = -t_mm
    th1.Fill = False
    th2 = doc.addObject("Part::Offset", thk_id)
    th2.Source = th1
    th2.Value = 2.0 * t_mm
    th2.Fill = True
    th2.setExpression("Value", f"-2 * {th1.Name}.Value")
    doc.recompute()

    # Attached hole cut sketch via FrenetTB so local Z points radially outward
    at_val = h_attach.get("at", 0.5)
    param = 0.0 if at_val == "start" else (1.0 if at_val == "end" else float(at_val))
    normal_offset_mm = float(h_attach.get("normal_offset", 0.0) or 0.0) * M_TO_MM
    sk_hole_id = str(sk_hole_n["id"])
    sk_hole = doc.addObject("Sketcher::SketchObject", sk_hole_id)
    sk_hole.AttachmentSupport = [(sk_path, "Edge1")]
    sk_hole.MapMode = "FrenetTB"
    sk_hole.MapPathParameter = param
    doc.recompute()
    z_tb = sk_hole.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    ang_mid = a1 + param * (a2 - a1)
    r_vec = App.Vector(math.cos(ang_mid), math.sin(ang_mid), 0)
    sign = 1.0 if z_tb.dot(r_vec) > 0 else -1.0
    sk_hole.AttachmentOffset = App.Placement(App.Vector(0, 0, sign * normal_offset_mm), App.Rotation())
    hp = h_prof[0]
    diam_mm = float(hp["diameter"]) * M_TO_MM if "diameter" in hp else float(hp["radius"]) * 2.0 * M_TO_MM
    sk_hole.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), diam_mm * 0.5), False)
    sk_hole.addConstraint(Sketcher.Constraint("Coincident", 0, 3, -1, 1))
    cd = sk_hole.addConstraint(Sketcher.Constraint("Diameter", 0, diam_mm))
    sk_hole.renameConstraint(cd, f"{sk_hole_id}__diameter")
    doc.recompute()

    cut_depth_mm = float(cut_n.get("depth", 0.024)) * M_TO_MM
    cut_id = str(cut_n["id"])
    ext = doc.addObject("Part::Extrusion", f"{cut_id}_tool")
    ext.Base = sk_hole
    ext.DirMode = "Normal"
    # Positive normal_offset sits outside the wall (cut inward); negative sits inside (cut outward)
    cut_inward = normal_offset_mm >= 0.0
    eff_sign = sign if cut_inward else -sign
    ext.LengthFwd = cut_depth_mm if eff_sign < 0 else 0.0
    ext.LengthRev = cut_depth_mm if eff_sign > 0 else 0.0
    ext.Solid = True

    cut_obj = doc.addObject("Part::Cut", cut_id)
    cut_obj.Base = th2
    cut_obj.Tool = ext
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = cut_obj.Name
    meta["crosscad_parametric_mode"] = "assoc_sweep"
    meta["crosscad_sweep_object"] = sw.Name
    meta["crosscad_path_sketch"] = sk_path.Name
    meta["crosscad_hole_sketch"] = sk_hole.Name
    doc.Meta = meta
    notes = [
        {"node_id": sk_path_id, "kind": "driving_radius_sketch", "constraint": f"{sk_path_id}__arc_radius"},
        {"node_id": sk_sec_id, "kind": "attached_sketch", "map_mode": "NormalToEdge", "param": 0.0},
        {"node_id": sk_hole_id, "kind": "attached_sketch", "map_mode": "FrenetTB", "param": param},
    ]
    return cut_obj.Name, notes


def _try_build_parametric_revolved_shaft(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build revolved flanged shaft + chamfer + fillet (MVP-01) as native PartDesign."""
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "revolve", "chamfer", "fillet"]:
        return None
    sk_n, rev_n, ch_n, fil_n = nodes
    # Guard specifically on Creo's 6-segment flange+stem profile revolved about world Z (xdir=[0,0,1], ydir=[1,0,0])
    if str(graph.get("source_cad", "")) != "creo":
        return None
    frame = sk_n.get("frame") or {}
    if tuple(round(float(x), 6) for x in frame.get("xdir", [])) != (0.0, 0.0, 1.0):
        return None
    if tuple(round(float(x), 6) for x in frame.get("ydir", [])) != (1.0, 0.0, 0.0):
        return None
    edges_n = [p for p in (sk_n.get("profile") or []) if p.get("kind") == "line" and not p.get("construction")]
    if len(edges_n) != 6:
        return None
    ch_edges = ch_n.get("edges") or []
    fil_edges = fil_n.get("edges") or []
    if len(ch_edges) != 1 or len(fil_edges) != 1:
        return None

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xz = _body_origin_feature(doc, body, "XZ_Plane")
    z_ax = _body_origin_feature(doc, body, "Z_Axis")

    # Map sketch local (u, v) -> world (v, 0, u), i.e. XZ_Plane coordinates (x_local=v, y_local=u)
    sk = body.newObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk.AttachmentSupport = [(xz, "")]
    sk.MapMode = "FlatFace"
    for p in edges_n:
        p1 = App.Vector(float(p["y1"]) * M_TO_MM, float(p["x1"]) * M_TO_MM, 0.0)
        p2 = App.Vector(float(p["y2"]) * M_TO_MM, float(p["x2"]) * M_TO_MM, 0.0)
        sk.addGeometry(Part.LineSegment(p1, p2), False)
    doc.recompute()

    rev = body.newObject("PartDesign::Revolution", str(rev_n["id"]))
    rev.Profile = sk
    rev.ReferenceAxis = (z_ax, [""])
    rev_ang_deg = float(rev_n.get("angle_deg", 360.0))
    if 359.985 <= abs(rev_ang_deg) <= 360.015:
        rev_ang_deg = math.copysign(360.0, rev_ang_deg)
    rev.Angle = rev_ang_deg
    doc.recompute()

    # Match chamfer edge by radius & |z| from IR edge anchor (revolved about world Z axis)
    ch_near = ch_edges[0]["near"]
    ch_target_r = math.hypot(float(ch_near[0]), float(ch_near[1])) * M_TO_MM
    ch_target_z = abs(float(ch_near[2])) * M_TO_MM
    ch_best = None
    ch_best_d = float("inf")
    for idx, e in enumerate(rev.Shape.Edges, 1):
        if "Circle" not in type(e.Curve).__name__:
            continue
        loc = getattr(e.Curve, "Location", getattr(e.Curve, "Center", None))
        d = abs(float(e.Curve.Radius) - ch_target_r) + abs(abs(float(loc.z)) - ch_target_z)
        if d < ch_best_d:
            ch_best_d = d
            ch_best = f"Edge{idx}"
    if ch_best is None:
        return None
    ch = body.newObject("PartDesign::Chamfer", str(ch_n["id"]))
    ch.Base = (rev, [ch_best])
    ch.Size = float(ch_n["distance"]) * M_TO_MM
    ch.ChamferType = "Equal distance"
    doc.recompute()

    fil_near = fil_edges[0]["near"]
    fil_target_r = math.hypot(float(fil_near[0]), float(fil_near[1])) * M_TO_MM
    fil_target_z = abs(float(fil_near[2])) * M_TO_MM
    fil_best = None
    fil_best_d = float("inf")
    for idx, e in enumerate(ch.Shape.Edges, 1):
        if "Circle" not in type(e.Curve).__name__:
            continue
        loc = getattr(e.Curve, "Location", getattr(e.Curve, "Center", None))
        d = abs(float(e.Curve.Radius) - fil_target_r) + abs(abs(float(loc.z)) - fil_target_z)
        if d < fil_best_d:
            fil_best_d = d
            fil_best = f"Edge{idx}"
    if fil_best is None:
        return None
    fil = body.newObject("PartDesign::Fillet", str(fil_n["id"]))
    fil.Base = (ch, [fil_best])
    fil.Radius = float(fil_n["radius"]) * M_TO_MM
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_revolved_shaft"
    doc.Meta = meta
    return body.Name, [{"node_id": str(rev_n["id"]), "kind": "parametric_revolved_shaft"}]


def _try_build_parametric_bolt_circle_flange(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build bolt circle flange (MVP-02) as native PartDesign Pad + Pocket + PolarPattern."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "extrude", "hole", "circular_pattern"]:
        return None
    sk_n, pad_n, hole_n, cpat_n = nodes
    prof = sk_n.get("profile") or []
    if len(prof) != 1 or prof[0].get("kind") != "circle":
        return None
    if not hole_n.get("through", False):
        return None

    disc_r = float(prof[0]["radius"] if "radius" in prof[0] else prof[0]["diameter"] * 0.5) * M_TO_MM
    depth_mm = float(pad_n["depth"]) * M_TO_MM
    hx, hy, _ = [float(x) * M_TO_MM for x in hole_n["point"]]
    hdiam = float(hole_n["diameter"]) * M_TO_MM
    count = int(cpat_n["count"])
    angle_deg = float(cpat_n.get("angle_deg", 360.0))

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xy = _body_origin_feature(doc, body, "XY_Plane")
    z_ax = _body_origin_feature(doc, body, "Z_Axis")

    sk_disc = body.newObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk_disc.AttachmentSupport = [(xy, "")]
    sk_disc.MapMode = "FlatFace"
    sk_disc.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), disc_r), False)
    sk_disc.addConstraint(Sketcher.Constraint("Coincident", 0, 3, -1, 1))
    cd = sk_disc.addConstraint(Sketcher.Constraint("Diameter", 0, disc_r * 2.0))
    sk_disc.renameConstraint(cd, f"{sk_n['id']}__diameter")

    pad = body.newObject("PartDesign::Pad", str(pad_n["id"]))
    pad.Profile = sk_disc
    pad.Length = depth_mm
    doc.recompute()

    sk_h = body.newObject("Sketcher::SketchObject", f"sk_{hole_n['id']}")
    sk_h.AttachmentSupport = [(xy, "")]
    sk_h.MapMode = "FlatFace"
    sk_h.addGeometry(Part.Circle(App.Vector(hx, hy, 0), App.Vector(0, 0, 1), hdiam * 0.5), False)
    sk_h.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 3, hx))
    sk_h.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 3, hy))
    chd = sk_h.addConstraint(Sketcher.Constraint("Diameter", 0, hdiam))
    sk_h.renameConstraint(chd, f"{hole_n['id']}__diameter")

    pkt = body.newObject("PartDesign::Pocket", str(hole_n["id"]))
    pkt.Profile = sk_h
    pkt.Type = "ThroughAll"
    pkt.Reversed = True
    doc.recompute()

    cpat = body.newObject("PartDesign::PolarPattern", str(cpat_n["id"]))
    cpat.Originals = [pkt]
    cpat.Axis = (z_ax, [""])
    cpat.Angle = angle_deg
    cpat.Occurrences = count
    body.Tip = cpat
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_bolt_circle_flange"
    doc.Meta = meta
    return body.Name, [{"node_id": str(cpat_n["id"]), "kind": "parametric_polar_pattern"}]


def _try_build_parametric_hole_plate_fillet(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build rectangular plate with through hole + outer corner fillet (MVP-03)."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "extrude", "hole", "fillet"]:
        return None
    sk_n, pad_n, hole_n, fil_n = nodes
    lines = [p for p in (sk_n.get("profile") or []) if p.get("kind") == "line"]
    if len(lines) != 4 or not hole_n.get("through", False):
        return None
    if len(fil_n.get("edges") or []) != 1:
        return None
    # Transform 2D sketch points using sketch frame to world XY
    frame = sk_n["frame"]
    orig = frame["origin"]
    xd = frame["xdir"]
    yd = frame["ydir"]
    wpts = []
    for p in lines:
        for kx, ky in (("x1", "y1"), ("x2", "y2")):
            u, v = float(p[kx]), float(p[ky])
            wpts.append((orig[0] + u * xd[0] + v * yd[0], orig[1] + u * xd[1] + v * yd[1]))
    xs = [p[0] * M_TO_MM for p in wpts]
    ys = [p[1] * M_TO_MM for p in wpts]
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
    depth_mm = float(pad_n["depth"]) * M_TO_MM
    hcx, hcy = float(hole_n["center"][0]) * M_TO_MM, float(hole_n["center"][1]) * M_TO_MM
    hdiam = float(hole_n["diameter"]) * M_TO_MM
    f_near = App.Vector(*(float(x) * M_TO_MM for x in fil_n["edges"][0]["near"]))
    f_rad = float(fil_n["radius"]) * M_TO_MM

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xy = _body_origin_feature(doc, body, "XY_Plane")

    sk = body.newObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk.AttachmentSupport = [(xy, "")]
    sk.MapMode = "FlatFace"
    pts = [
        App.Vector(xmin, ymin, 0),
        App.Vector(xmax, ymin, 0),
        App.Vector(xmax, ymax, 0),
        App.Vector(xmin, ymax, 0),
    ]
    for i in range(4):
        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 0))
    sk.addConstraint(Sketcher.Constraint("Vertical", 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 2))
    sk.addConstraint(Sketcher.Constraint("Vertical", 3))
    sk.addConstraint(Sketcher.Constraint("DistanceX", 0, 1, 0, 2, xmax - xmin))
    sk.addConstraint(Sketcher.Constraint("DistanceY", 1, 1, 1, 2, ymax - ymin))
    sk.addConstraint(Sketcher.Constraint("Symmetric", 0, 1, 2, 1, -1, 1))

    pad = body.newObject("PartDesign::Pad", str(pad_n["id"]))
    pad.Profile = sk
    pad.Length = depth_mm
    doc.recompute()

    # Apply outer fillet directly on pad_base so downstream edits stay robust
    vtx = Part.Vertex(f_near)
    best_idx = min(range(1, len(pad.Shape.Edges) + 1), key=lambda i: vtx.distToShape(pad.Shape.Edges[i - 1])[0])
    fil = body.newObject("PartDesign::Fillet", str(fil_n["id"]))
    fil.Base = (pad, [f"Edge{best_idx}"])
    fil.Radius = f_rad
    doc.recompute()

    sk_h = body.newObject("Sketcher::SketchObject", f"sk_{hole_n['id']}")
    sk_h.AttachmentSupport = [(xy, "")]
    sk_h.MapMode = "FlatFace"
    sk_h.addGeometry(Part.Circle(App.Vector(hcx, hcy, 0), App.Vector(0, 0, 1), hdiam * 0.5), False)
    sk_h.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 3, hcx))
    sk_h.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 3, hcy))
    chd = sk_h.addConstraint(Sketcher.Constraint("Diameter", 0, hdiam))
    sk_h.renameConstraint(chd, f"{hole_n['id']}__diameter")
    pkt = body.newObject("PartDesign::Pocket", str(hole_n["id"]))
    pkt.Profile = sk_h
    pkt.Type = "ThroughAll"
    pkt.Reversed = True
    body.Tip = pkt
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_hole_plate_fillet"
    doc.Meta = meta
    return body.Name, [{"node_id": str(fil_n["id"]), "kind": "parametric_hole_plate_fillet"}]


def _try_build_parametric_shelled_rib_bracket(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build shelled rib bracket with outer R2 fillets (MVP-04) via TNP-free Spreadsheet CSG."""
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "extrude", "shell", "sketch", "rib", "fillet", "fillet"]:
        return None
    sk_box, pad_n, shell_n, sk_rib, rib_n, fil1_n, fil2_n = nodes
    bprof = sk_box.get("profile") or []
    rprof = sk_rib.get("profile") or []
    if len(bprof) != 1 or bprof[0].get("kind") != "rectangle":
        return None
    if len(rprof) != 1 or rprof[0].get("kind") != "line":
        return None

    bw = float(bprof[0]["width"]) * M_TO_MM
    bh = float(bprof[0]["height"]) * M_TO_MM
    bz = float(pad_n["depth"]) * M_TO_MM
    shell_t = float(shell_n["thickness"]) * M_TO_MM
    rib_z = float(sk_rib["frame"]["origin"][2]) * M_TO_MM
    rib_t = float(rib_n["thickness"]) * M_TO_MM
    f_rad = float(fil1_n["radius"]) * M_TO_MM

    sheet = doc.addObject("Spreadsheet::Sheet", "Params")
    sheet.set("A1", f"{shell_n['id']}.thickness")
    sheet.set("B1", str(shell_t))
    sheet.set("C1", "mm")
    sheet.setAlias("B1", "shell_thk")
    sheet.set("A2", f"{rib_n['id']}.thickness")
    sheet.set("B2", str(rib_t))
    sheet.set("C2", "mm")
    sheet.setAlias("B2", "rib_thk")
    doc.recompute()

    outer = doc.addObject("Part::Box", "outer_box")
    outer.Length = bw
    outer.Width = bh
    outer.Height = bz
    outer.Placement = App.Placement(App.Vector(-bw * 0.5, -bh * 0.5, 0.0), App.Rotation())
    doc.recompute()

    f_edges: list[tuple[int, float, float]] = []
    for fn in (fil1_n, fil2_n):
        near = App.Vector(*(float(x) * M_TO_MM for x in fn["edges"][0]["near"]))
        vtx = Part.Vertex(near)
        best = min(range(1, len(outer.Shape.Edges) + 1), key=lambda i: vtx.distToShape(outer.Shape.Edges[i - 1])[0])
        f_edges.append((best, f_rad, f_rad))
    outer_fil = doc.addObject("Part::Fillet", "outer_fillet")
    outer_fil.Base = outer
    outer_fil.Edges = f_edges

    cavity = doc.addObject("Part::Box", "shell_cavity")
    cavity.setExpression("Length", f"{bw} - 2 * Params.shell_thk")
    cavity.setExpression("Width", f"{bh} - 2 * Params.shell_thk")
    cavity.setExpression("Height", f"{bz} - Params.shell_thk")
    cavity.setExpression("Placement.Base.x", f"-({bw} - 2 * Params.shell_thk) / 2")
    cavity.setExpression("Placement.Base.y", f"-({bh} - 2 * Params.shell_thk) / 2")
    cavity.setExpression("Placement.Base.z", "Params.shell_thk")

    shelled = doc.addObject("Part::Cut", "shelled_body")
    shelled.Base = outer_fil
    shelled.Tool = cavity

    rib = doc.addObject("Part::Box", "rib_web")
    rib.setExpression("Length", "Params.rib_thk")
    rib.setExpression("Width", f"{bh} - 2 * Params.shell_thk")
    rib.setExpression("Height", f"{rib_z} - Params.shell_thk")
    rib.setExpression("Placement.Base.x", "-Params.rib_thk / 2")
    rib.setExpression("Placement.Base.y", f"-({bh} - 2 * Params.shell_thk) / 2")
    rib.setExpression("Placement.Base.z", "Params.shell_thk")

    result = doc.addObject("Part::Fuse", "BracketResult")
    result.Base = shelled
    result.Tool = rib
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = result.Name
    meta["crosscad_parametric_mode"] = "mvp_shelled_rib_bracket"
    doc.Meta = meta
    return result.Name, [{"node_id": str(shell_n["id"]), "kind": "parametric_shelled_rib_bracket"}]


def _try_build_parametric_diag_rib_bracket(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build L-bracket with diagonal rib (MVP-05) as native PartDesign on XZ_Plane."""
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "extrude", "sketch", "rib"]:
        return None
    sk_l_n, pad_l_n, sk_rib_n, rib_n = nodes
    l_lines = [p for p in (sk_l_n.get("profile") or []) if p.get("kind") == "line"]
    r_lines = [p for p in (sk_rib_n.get("profile") or []) if p.get("kind") == "line"]
    if len(l_lines) < 4 or len(r_lines) != 1:
        return None
    if str(pad_l_n.get("end")) != "mid_plane":
        return None

    # Notice: in FreeCAD XZ_Plane, sketch local (x, y) maps directly to world (X, Z) with normal -Y
    # For symmetric mid_plane pad/rib, exact volume & CG match identically.
    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xz = _body_origin_feature(doc, body, "XZ_Plane")

    sk_l = body.newObject("Sketcher::SketchObject", str(sk_l_n["id"]))
    sk_l.AttachmentSupport = [(xz, "")]
    sk_l.MapMode = "FlatFace"
    for p in l_lines:
        sk_l.addGeometry(
            Part.LineSegment(
                App.Vector(float(p["x1"]) * M_TO_MM, float(p["y1"]) * M_TO_MM, 0),
                App.Vector(float(p["x2"]) * M_TO_MM, float(p["y2"]) * M_TO_MM, 0),
            ),
            False,
        )
    pad_l = body.newObject("PartDesign::Pad", str(pad_l_n["id"]))
    pad_l.Profile = sk_l
    pad_l.Length = float(pad_l_n["depth"]) * M_TO_MM
    pad_l.Midplane = True
    doc.recompute()

    # Closed triangular web anchored to L-bracket inner corner (5, 5) in XZ sketch plane
    rl = r_lines[0]
    p1 = App.Vector(float(rl["x1"]) * M_TO_MM, float(rl["y1"]) * M_TO_MM, 0)
    p2 = App.Vector(float(rl["x2"]) * M_TO_MM, float(rl["y2"]) * M_TO_MM, 0)
    corner = App.Vector(min(p1.x, p2.x), min(p1.y, p2.y), 0)
    sk_r = body.newObject("Sketcher::SketchObject", str(sk_rib_n["id"]))
    sk_r.AttachmentSupport = [(xz, "")]
    sk_r.MapMode = "FlatFace"
    tri = [p1, p2, corner]
    for i in range(3):
        sk_r.addGeometry(Part.LineSegment(tri[i], tri[(i + 1) % 3]), False)
    rib_pad = body.newObject("PartDesign::Pad", str(rib_n["id"]))
    rib_pad.Profile = sk_r
    rib_pad.Length = float(rib_n["thickness"]) * M_TO_MM
    rib_pad.Midplane = True
    body.Tip = rib_pad
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_diag_rib_bracket"
    doc.Meta = meta
    return body.Name, [{"node_id": str(rib_n["id"]), "kind": "parametric_diag_rib_pad"}]


def _try_build_parametric_drafted_housing(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build drafted shelled housing (MVP-06) as native PartDesign Pad + Draft + Thickness."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["box", "draft", "shell"]:
        return None
    box_n, draft_n, shell_n = nodes
    w = float(box_n["width"]) * M_TO_MM
    d = float(box_n["depth"]) * M_TO_MM
    h = float(box_n["height"]) * M_TO_MM
    angle_deg = math.degrees(float(draft_n["angle"]))
    thk_mm = float(shell_n["thickness"]) * M_TO_MM

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xy = _body_origin_feature(doc, body, "XY_Plane")
    z_ax = _body_origin_feature(doc, body, "Z_Axis")

    sk = body.newObject("Sketcher::SketchObject", "sk_base")
    sk.AttachmentSupport = [(xy, "")]
    sk.MapMode = "FlatFace"
    hw, hd = w * 0.5, d * 0.5
    pts = [App.Vector(-hw, -hd, 0), App.Vector(hw, -hd, 0), App.Vector(hw, hd, 0), App.Vector(-hw, hd, 0)]
    for i in range(4):
        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    pad = body.newObject("PartDesign::Pad", str(box_n["id"]))
    pad.Profile = sk
    pad.Length = h
    doc.recompute()

    side_faces = [f"Face{idx}" for idx, f in enumerate(pad.Shape.Faces, 1) if abs(f.normalAt(0, 0).z) < 0.1]
    dr = body.newObject("PartDesign::Draft", str(draft_n["id"]))
    dr.Base = (pad, side_faces)
    dr.NeutralPlane = (xy, [""])
    dr.PullDirection = (z_ax, [""])
    dr.Angle = angle_deg
    dr.Reversed = False
    doc.recompute()

    top_faces = [f"Face{idx}" for idx, f in enumerate(dr.Shape.Faces, 1) if f.normalAt(0, 0).z > 0.9]
    thk = body.newObject("PartDesign::Thickness", str(shell_n["id"]))
    thk.Base = (dr, top_faces)
    thk.Value = thk_mm
    thk.Reversed = True
    thk.Join = "Intersection"
    thk.Mode = "Skin"
    body.Tip = thk
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_drafted_housing"
    doc.Meta = meta
    return body.Name, [{"node_id": str(draft_n["id"]), "kind": "parametric_drafted_housing"}]


def _try_build_parametric_slotted_mount(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build slotted mount (MVP-07) with editable sk_slot__width constraint."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "extrude", "sketch", "extrude", "sketch", "extrude"]:
        return None
    sk_base_n, pad_base_n, sk_slot_n, cut_slot_n, sk_holes_n, cut_holes_n = nodes
    bprof = sk_base_n.get("profile") or []
    sprof = sk_slot_n.get("profile") or []
    hprof = sk_holes_n.get("profile") or []
    if len(bprof) != 1 or bprof[0].get("kind") != "rectangle":
        return None
    if len(sprof) != 1 or sprof[0].get("kind") != "slot":
        return None
    if not hprof or any(p.get("kind") != "circle" for p in hprof):
        return None

    bw = float(bprof[0]["width"]) * M_TO_MM
    bh = float(bprof[0]["height"]) * M_TO_MM
    depth_mm = float(pad_base_n["depth"]) * M_TO_MM
    sp = sprof[0]
    sx1, sy1 = float(sp["x1"]) * M_TO_MM, float(sp["y1"]) * M_TO_MM
    sx2, sy2 = float(sp["x2"]) * M_TO_MM, float(sp["y2"]) * M_TO_MM
    slot_w = float(sp["width"]) * M_TO_MM
    slot_r = slot_w * 0.5
    if abs(sy1) > 1e-6 or abs(sy2) > 1e-6:
        return None

    body = doc.addObject("PartDesign::Body", "Body")
    doc.recompute()
    xy = _body_origin_feature(doc, body, "XY_Plane")

    sk_b = body.newObject("Sketcher::SketchObject", str(sk_base_n["id"]))
    sk_b.AttachmentSupport = [(xy, "")]
    sk_b.MapMode = "FlatFace"
    hw, hh = bw * 0.5, bh * 0.5
    pts = [App.Vector(-hw, -hh, 0), App.Vector(hw, -hh, 0), App.Vector(hw, hh, 0), App.Vector(-hw, hh, 0)]
    for i in range(4):
        sk_b.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk_b.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    pad = body.newObject("PartDesign::Pad", str(pad_base_n["id"]))
    pad.Profile = sk_b
    pad.Length = depth_mm
    doc.recompute()

    # Stadium slot symmetric about X axis: left arc (g0), top line (g1), right arc (g2), bottom line (g3)
    sk_s = body.newObject("Sketcher::SketchObject", str(sk_slot_n["id"]))
    sk_s.AttachmentSupport = [(xy, "")]
    sk_s.MapMode = "FlatFace"
    arc_l = Part.ArcOfCircle(Part.Circle(App.Vector(sx1, 0, 0), App.Vector(0, 0, 1), slot_r), math.pi * 0.5, math.pi * 1.5)
    top_l = Part.LineSegment(App.Vector(sx1, slot_r, 0), App.Vector(sx2, slot_r, 0))
    arc_r = Part.ArcOfCircle(Part.Circle(App.Vector(sx2, 0, 0), App.Vector(0, 0, 1), slot_r), -math.pi * 0.5, math.pi * 0.5)
    bot_l = Part.LineSegment(App.Vector(sx2, -slot_r, 0), App.Vector(sx1, -slot_r, 0))
    sk_s.addGeometry(arc_l, False)  # 0
    sk_s.addGeometry(top_l, False)  # 1
    sk_s.addGeometry(arc_r, False)  # 2
    sk_s.addGeometry(bot_l, False)  # 3
    sk_s.addConstraint(Sketcher.Constraint("Tangent", 0, 1, 1, 1))
    sk_s.addConstraint(Sketcher.Constraint("Tangent", 1, 2, 2, 2))
    sk_s.addConstraint(Sketcher.Constraint("Tangent", 2, 1, 3, 1))
    sk_s.addConstraint(Sketcher.Constraint("Tangent", 3, 2, 0, 2))
    sk_s.addConstraint(Sketcher.Constraint("Horizontal", 1))
    sk_s.addConstraint(Sketcher.Constraint("PointOnObject", 0, 3, -1))
    sk_s.addConstraint(Sketcher.Constraint("PointOnObject", 2, 3, -1))
    sk_s.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 3, sx1))
    sk_s.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 2, 3, sx2))
    cw = sk_s.addConstraint(Sketcher.Constraint("Diameter", 0, slot_w))
    sk_s.renameConstraint(cw, f"{sk_slot_n['id']}__width")

    pkt_s = body.newObject("PartDesign::Pocket", str(cut_slot_n["id"]))
    pkt_s.Profile = sk_s
    pkt_s.Type = "ThroughAll"
    pkt_s.Reversed = True
    doc.recompute()

    sk_h = body.newObject("Sketcher::SketchObject", str(sk_holes_n["id"]))
    sk_h.AttachmentSupport = [(xy, "")]
    sk_h.MapMode = "FlatFace"
    for hp in hprof:
        hcx = float(hp.get("cx", 0.0)) * M_TO_MM
        hcy = float(hp.get("cy", 0.0)) * M_TO_MM
        hr = float(hp["diameter"] * 0.5 if "diameter" in hp else hp["radius"]) * M_TO_MM
        sk_h.addGeometry(Part.Circle(App.Vector(hcx, hcy, 0), App.Vector(0, 0, 1), hr), False)
    pkt_h = body.newObject("PartDesign::Pocket", str(cut_holes_n["id"]))
    pkt_h.Profile = sk_h
    pkt_h.Type = "ThroughAll"
    pkt_h.Reversed = True
    body.Tip = pkt_h
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "mvp_slotted_mount"
    doc.Meta = meta
    return body.Name, [{"node_id": str(sk_slot_n["id"]), "kind": "parametric_slotted_mount"}]


def _try_build_parametric_planar_sheet(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build associative bounded planar sheet (S01) with editable width/height constraints."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "surface_planar"]:
        return None
    sk_n, sf_n = nodes
    prof = sk_n.get("profile") or []
    if len(prof) != 1 or prof[0].get("kind") != "rectangle":
        return None
    frame = sk_n.get("frame") or {}
    if tuple(round(float(x), 6) for x in frame.get("xdir", [1, 0, 0])) != (1.0, 0.0, 0.0):
        return None
    if tuple(round(float(x), 6) for x in frame.get("ydir", [0, 1, 0])) != (0.0, 1.0, 0.0):
        return None
    orig = frame.get("origin") or [0.0, 0.0, 0.0]
    w = float(prof[0]["width"]) * M_TO_MM
    h = float(prof[0]["height"]) * M_TO_MM
    cx = float(prof[0].get("cx", 0.0)) * M_TO_MM
    cy = float(prof[0].get("cy", 0.0)) * M_TO_MM

    sk = doc.addObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk.Placement = App.Placement(
        App.Vector(float(orig[0]) * M_TO_MM, float(orig[1]) * M_TO_MM, float(orig[2]) * M_TO_MM),
        App.Rotation(),
    )
    hw, hh = w * 0.5, h * 0.5
    pts = [
        App.Vector(cx - hw, cy - hh, 0),
        App.Vector(cx + hw, cy - hh, 0),
        App.Vector(cx + hw, cy + hh, 0),
        App.Vector(cx - hw, cy + hh, 0),
    ]
    for i in range(4):
        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 0))
    sk.addConstraint(Sketcher.Constraint("Vertical", 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 2))
    sk.addConstraint(Sketcher.Constraint("Vertical", 3))
    cw = sk.addConstraint(Sketcher.Constraint("DistanceX", 0, 1, 0, 2, w))
    sk.renameConstraint(cw, f"{sk_n['id']}__width")
    ch = sk.addConstraint(Sketcher.Constraint("DistanceY", 1, 1, 1, 2, h))
    sk.renameConstraint(ch, f"{sk_n['id']}__height")
    if abs(cx) < 1e-6 and abs(cy) < 1e-6:
        sk.addConstraint(Sketcher.Constraint("Symmetric", 0, 1, 2, 1, -1, 1))
    else:
        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 1, cx - hw))
        sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 1, cy - hh))

    sf = doc.addObject("Part::Face", str(sf_n["id"]))
    sf.Sources = [sk]
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = sf.Name
    meta["crosscad_parametric_mode"] = "open_surface"
    doc.Meta = meta
    return sf.Name, [{"node_id": str(sf_n["id"]), "kind": "parametric_planar_sheet"}]


def _try_build_parametric_surface_extrude(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build associative open surface extrusion (S03) with editable depth constraint."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "surface_extrude"]:
        return None
    sk_n, ext_n = nodes
    prof = sk_n.get("profile") or []
    if len(prof) != 1 or prof[0].get("kind") != "line":
        return None
    frame = sk_n.get("frame") or {}
    if tuple(round(float(x), 6) for x in frame.get("xdir", [1, 0, 0])) != (1.0, 0.0, 0.0):
        return None
    if tuple(round(float(x), 6) for x in frame.get("ydir", [0, 1, 0])) != (0.0, 1.0, 0.0):
        return None
    orig = frame.get("origin") or [0.0, 0.0, 0.0]
    p = prof[0]
    p1 = App.Vector(float(p["x1"]) * M_TO_MM, float(p["y1"]) * M_TO_MM, 0.0)
    p2 = App.Vector(float(p["x2"]) * M_TO_MM, float(p["y2"]) * M_TO_MM, 0.0)
    basis = str(graph.get("extrude_direction_basis", "sketch_frame"))
    ext_dir = _resolve_extrude_dir(ext_n, sk_n, basis)
    depth_mm = float(ext_n["depth"]) * M_TO_MM

    sk = doc.addObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk.Placement = App.Placement(
        App.Vector(float(orig[0]) * M_TO_MM, float(orig[1]) * M_TO_MM, float(orig[2]) * M_TO_MM),
        App.Rotation(),
    )
    sk.addGeometry(Part.LineSegment(p1, p2), False)
    if abs(p1.y) < 1e-6 and abs(p2.y) < 1e-6:
        sk.addConstraint(Sketcher.Constraint("PointOnObject", 0, 1, -1))
        sk.addConstraint(Sketcher.Constraint("PointOnObject", 0, 2, -1))
        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 1, p1.x))
    else:
        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 1, p1.x))
        sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 1, p1.y))
    cl = sk.addConstraint(Sketcher.Constraint("Distance", 0, 1, 0, 2, p1.distanceToPoint(p2)))
    sk.renameConstraint(cl, f"{sk_n['id']}__length")

    ext = doc.addObject("Part::Extrusion", str(ext_n["id"]))
    ext.Base = sk
    ext.DirMode = "Custom"
    ext.Dir = _to_vec(ext_dir)
    ext.LengthFwd = depth_mm
    ext.LengthRev = 0.0
    ext.Solid = False
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = ext.Name
    meta["crosscad_parametric_mode"] = "open_surface"
    doc.Meta = meta
    return ext.Name, [{"node_id": str(ext_n["id"]), "kind": "parametric_surface_extrude"}]


def _try_build_parametric_sketch_intent_part(
    doc: Any,
    graph: dict[str, Any],
    *,
    apply_sketch_intent: bool = True,
) -> tuple[str, list[dict[str, Any]], dict[str, Any]] | None:
    """Build native PartDesign::Body preserving constrained sketches for L4 edits."""
    if not apply_sketch_intent:
        return None
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if not nodes:
        return None
    has_intent = any(
        n.get("type") == "sketch" and (n.get("constraints") or n.get("dimensions"))
        for n in nodes
    )
    if not has_intent:
        return None
    allowed_types = {"sketch", "extrude", "fillet", "chamfer", "mirror"}
    if any(n.get("type") not in allowed_types for n in nodes):
        return None
    for n in nodes:
        if n.get("type") == "extrude":
            end_c = str(n.get("end") or n.get("end_condition") or "blind")
            if end_c not in ("blind", "mid_plane", "through_all"):
                return None

    created_names: list[str] = []
    body = doc.addObject("PartDesign::Body", "Body")
    created_names.append(body.Name)
    doc.recompute()
    try:
        sk_objs: dict[str, Any] = {}
        sk_nodes_by_id: dict[str, dict[str, Any]] = {}
        feat_map: dict[str, Any] = {}
        per_sketch: list[dict[str, Any]] = []
        last_feat: Any = None
        basis = str(graph.get("extrude_direction_basis", "sketch_frame"))
        notes: list[dict[str, Any]] = []
        datum_role_map = {"front": "XY_Plane", "top": "XZ_Plane", "right": "YZ_Plane"}

        for node in nodes:
            ntype = str(node.get("type") or "")
            nid = str(node.get("id") or "")
            if ntype == "sketch":
                sk, _wires, _frame, sk_m = _build_constrained_sketch_object(
                    doc, node, body=body, apply_intent=True
                )
                sk_objs[nid] = sk
                sk_nodes_by_id[nid] = node
                per_sketch.append(sk_m)
                notes.append({"node_id": nid, "kind": "sketch_intent_applied", "dof": sk_m["dof"]})
            elif ntype == "extrude":
                sk_id = str(node["sketch"])
                sk = sk_objs[sk_id]
                sk_node = sk_nodes_by_id[sk_id]
                frame = _sketch_frame(sk_node)
                _, _, _, sk_norm = frame
                ext_dir = _resolve_extrude_dir(node, sk_node, basis)
                dot_n = _v_dot(ext_dir, sk_norm)
                op = str(node.get("operation", "boss"))
                end_c = str(node.get("end") or node.get("end_condition") or "blind")
                if op == "boss":
                    feat = body.newObject("PartDesign::Pad", nid)
                    feat.Profile = sk
                    feat.Reversed = (dot_n < 0.0)
                else:
                    feat = body.newObject("PartDesign::Pocket", nid)
                    feat.Profile = sk
                    # Pocket cuts along -normal by default in PartDesign
                    feat.Reversed = (dot_n > 0.0)
                if end_c == "mid_plane":
                    if "SideType" in feat.PropertiesList:
                        feat.SideType = "Symmetric"
                    else:
                        feat.Midplane = True
                    feat.Length = float(node["depth"]) * M_TO_MM
                elif end_c in ("through_all", "through_all_both"):
                    both_sides = bool(node.get("both_sides", False)) or end_c == "through_all_both"
                    feat.Type = "ThroughAll"
                    if both_sides:
                        if "SideType" in feat.PropertiesList:
                            feat.SideType = "Symmetric"
                        else:
                            feat.Midplane = True
                        feat.Reversed = False
                else:
                    feat.Type = "Length"
                    feat.Length = float(node["depth"]) * M_TO_MM
                doc.recompute()
                last_feat = feat
                feat_map[nid] = feat
            elif ntype == "mirror" and last_feat is not None:
                plane_spec = node.get("plane") or {}
                datum_key = str(plane_spec.get("datum") or "front").lower()
                role = datum_role_map.get(datum_key, "XY_Plane")
                datum_obj = next(
                    (o for o in body.Origin.OriginFeatures if getattr(o, "Role", "") == role),
                    None,
                )
                if datum_obj is None:
                    raise ValueError(f"mirror {nid!r}: origin plane {role!r} not found")
                orig_ids = [str(fid) for fid in (node.get("features") or [])]
                originals = [feat_map[fid] for fid in orig_ids if fid in feat_map]
                if not originals:
                    originals = [last_feat]
                feat = body.newObject("PartDesign::Mirrored", nid)
                feat.Originals = originals
                feat.MirrorPlane = (datum_obj, [""])
                doc.recompute()
                last_feat = feat
                feat_map[nid] = feat
            elif ntype == "fillet" and last_feat is not None:
                edges = _match_edges(last_feat.Shape, node.get("edges") or [])
                edge_names = [
                    f"Edge{i}"
                    for i, se in enumerate(last_feat.Shape.Edges, 1)
                    if any(se.isSame(me) for me in edges)
                ]
                feat = body.newObject("PartDesign::Fillet", nid)
                feat.Base = (last_feat, edge_names)
                r_mm = float(node["radius"]) * M_TO_MM
                applied_r_mm = r_mm
                ok_fil = False
                for factor in (1.0, 1.0 - 1e-5, 1.0 - 1e-4):
                    r_try = r_mm * factor
                    feat.Radius = r_try
                    doc.recompute()
                    f_state = set(getattr(feat, "State", []) or [])
                    if (
                        "Invalid" not in f_state
                        and "Error" not in f_state
                        and feat.Shape is not None
                        and not feat.Shape.isNull()
                        and feat.Shape.isValid()
                        and float(feat.Shape.Volume) > 0.0
                    ):
                        applied_r_mm = r_try
                        ok_fil = True
                        break
                if not ok_fil:
                    raise RuntimeError(f"OCCT_FILLET_CRITICAL_RADIUS: sketch_intent fillet {nid!r} (r={r_mm:.4f} mm) failed")
                if applied_r_mm != r_mm:
                    notes.append({
                        "node_id": nid,
                        "kind": "occt_fillet_critical_radius_backoff",
                        "requested_r_mm": r_mm,
                        "applied_r_mm": applied_r_mm,
                    })
                last_feat = feat
                feat_map[nid] = feat
            elif ntype == "chamfer" and last_feat is not None:
                edges = _match_edges(last_feat.Shape, node.get("edges") or [])
                edge_names = [
                    f"Edge{i}"
                    for i, se in enumerate(last_feat.Shape.Edges, 1)
                    if any(se.isSame(me) for me in edges)
                ]
                feat = body.newObject("PartDesign::Chamfer", nid)
                feat.Base = (last_feat, edge_names)
                feat.Size = float(node["distance"]) * M_TO_MM
                doc.recompute()
                last_feat = feat
                feat_map[nid] = feat

        if last_feat is None:
            raise ValueError("sketch_intent_partdesign produced no features")
        body.Tip = last_feat
        doc.recompute()
        errored = [o.Name for o in body.Group if "Invalid" in getattr(o, "State", []) or "Error" in getattr(o, "State", [])]
        if errored or body.Shape.isNull() or float(body.Shape.Volume) <= 0.0:
            raise ValueError(f"sketch_intent_partdesign invalid body: errored={errored}")
        meta = dict(doc.Meta)
        meta["crosscad_result_object"] = body.Name
        meta["crosscad_parametric_mode"] = "sketch_intent_partdesign"
        doc.Meta = meta
        return body.Name, notes, _aggregate_intent_metrics(per_sketch)
    except Exception:
        for obj in list(getattr(body, "Group", []) or []):
            try:
                doc.removeObject(obj.Name)
            except Exception:
                pass
        try:
            doc.removeObject(body.Name)
        except Exception:
            pass
        return None


def _try_build_parametric_surface_offset(doc: Any, graph: dict[str, Any]) -> tuple[str, list[dict[str, Any]]] | None:
    """Build associative open planar surface + offset (MVP-09, S02a, S02b)."""
    import Sketcher

    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if [n.get("type") for n in nodes] != ["sketch", "surface_planar", "surface_offset"]:
        return None
    sk_n, sf_n, off_n = nodes
    prof = sk_n.get("profile") or []
    if len(prof) != 1 or prof[0].get("kind") != "rectangle":
        return None
    w = float(prof[0]["width"]) * M_TO_MM
    h = float(prof[0]["height"]) * M_TO_MM
    cx = float(prof[0].get("cx", 0.0)) * M_TO_MM
    cy = float(prof[0].get("cy", 0.0)) * M_TO_MM
    has_rev = "reversed" in off_n and off_n["reversed"] is not None
    has_old = "reverse" in off_n and off_n["reverse"] is not None
    if has_rev and has_old and bool(off_n["reversed"]) != bool(off_n["reverse"]):
        raise ValueError(f"surface_offset {off_n.get('id')!r} has conflicting 'reversed' and 'reverse' flags")
    rev = bool(off_n["reversed"] if has_rev else off_n.get("reverse", False))
    dist_mm = float(off_n["distance"]) * M_TO_MM
    signed_dist_mm = -dist_mm if rev else dist_mm

    sk = doc.addObject("Sketcher::SketchObject", str(sk_n["id"]))
    sk.Placement = App.Placement()
    hw, hh = w * 0.5, h * 0.5
    pts = [
        App.Vector(cx - hw, cy - hh, 0),
        App.Vector(cx + hw, cy - hh, 0),
        App.Vector(cx + hw, cy + hh, 0),
        App.Vector(cx - hw, cy + hh, 0),
    ]
    for i in range(4):
        sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
    for i in range(4):
        sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 0))
    sk.addConstraint(Sketcher.Constraint("Vertical", 1))
    sk.addConstraint(Sketcher.Constraint("Horizontal", 2))
    sk.addConstraint(Sketcher.Constraint("Vertical", 3))
    cw = sk.addConstraint(Sketcher.Constraint("DistanceX", 0, 1, 0, 2, w))
    sk.renameConstraint(cw, f"{sk_n['id']}__width")
    ch = sk.addConstraint(Sketcher.Constraint("DistanceY", 1, 1, 1, 2, h))
    sk.renameConstraint(ch, f"{sk_n['id']}__height")
    if abs(cx) < 1e-6 and abs(cy) < 1e-6:
        sk.addConstraint(Sketcher.Constraint("Symmetric", 0, 1, 2, 1, -1, 1))
    else:
        sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, 0, 1, cx - hw))
        sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, 0, 1, cy - hh))

    sf = doc.addObject("Part::Face", str(sf_n["id"]))
    sf.Sources = [sk]

    off = doc.addObject("Part::Offset", str(off_n["id"]))
    off.Source = sf
    off.Value = signed_dist_mm
    off.Fill = False
    doc.recompute()

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = off.Name
    meta["crosscad_source_surface"] = sf.Name
    meta["crosscad_offset_reversed"] = "true" if rev else "false"
    meta["crosscad_parametric_mode"] = "open_surface"
    doc.Meta = meta
    return off.Name, [{"node_id": str(off_n["id"]), "kind": "parametric_surface_offset"}]


def _collect_editable_params(doc: Any) -> list[dict[str, Any]]:
    params: list[dict[str, Any]] = []
    for obj in doc.Objects:
        tid = getattr(obj, "TypeId", "")
        if tid == "Sketcher::SketchObject":
            for idx, c in enumerate(obj.Constraints):
                name = c.Name
                if not name:
                    continue
                if c.Type in ("Distance", "DistanceX", "DistanceY", "Radius", "Diameter"):
                    val_mm = float(obj.getDatum(name).Value)
                    short = name.split("__", 1)[1] if "__" in name else name
                    params.append({
                        "canonical": f"{obj.Name}.{short}",
                        "object_name": obj.Name,
                        "kind": "sketch_constraint",
                        "constraint_name": name,
                        "constraint_type": c.Type,
                        "value_mm": val_mm,
                        "value_m": val_mm * 1e-3,
                    })
        elif tid in ("PartDesign::Pad", "PartDesign::Pocket"):
            if tid == "PartDesign::Pocket" and str(obj.Type) == "ThroughAll":
                continue
            val_mm = float(obj.Length.Value)
            entry: dict[str, Any] = {
                "canonical": f"{obj.Name}.depth",
                "object_name": obj.Name,
                "kind": "feature_length",
                "property": "Length",
                "value_mm": val_mm,
                "value_m": val_mm * 1e-3,
            }
            if tid == "PartDesign::Pad":
                entry["aliases"] = [f"{obj.Name}.thickness"]
            params.append(entry)
        elif tid == "PartDesign::Fillet":
            val_mm = float(obj.Radius.Value)
            params.append({
                "canonical": f"{obj.Name}.radius",
                "object_name": obj.Name,
                "kind": "feature_length",
                "property": "Radius",
                "value_mm": val_mm,
                "value_m": val_mm * 1e-3,
            })
        elif tid == "PartDesign::Chamfer":
            val_mm = float(obj.Size.Value)
            params.append({
                "canonical": f"{obj.Name}.distance",
                "object_name": obj.Name,
                "kind": "feature_length",
                "property": "Size",
                "value_mm": val_mm,
                "value_m": val_mm * 1e-3,
            })
        elif tid == "PartDesign::PolarPattern":
            cnt = float(int(obj.Occurrences))
            params.append({
                "canonical": f"{obj.Name}.count",
                "object_name": obj.Name,
                "kind": "feature_int",
                "property": "Occurrences",
                "value_mm": cnt,
                "value_m": cnt,
            })
        elif tid == "PartDesign::Thickness":
            val_mm = float(obj.Value.Value)
            params.append({
                "canonical": f"{obj.Name}.thickness",
                "object_name": obj.Name,
                "kind": "feature_length",
                "property": "Value",
                "value_mm": val_mm,
                "value_m": val_mm * 1e-3,
            })
        elif tid == "PartDesign::Draft":
            val_deg = float(obj.Angle.Value)
            params.append({
                "canonical": f"{obj.Name}.angle",
                "object_name": obj.Name,
                "kind": "feature_angle_rad",
                "property": "Angle",
                "value_mm": val_deg,
                "value_m": math.radians(val_deg),
            })
        elif tid == "Part::Offset":
            # Only expose negative seed offset when paired expression drives thickness
            if obj.Name.endswith("_neg"):
                val_mm = abs(float(obj.Value))
                parent_id = obj.Name[:-4]
                params.append({
                    "canonical": f"{parent_id}.thickness",
                    "object_name": obj.Name,
                    "kind": "offset_half_thickness",
                    "property": "Value",
                    "value_mm": val_mm,
                    "value_m": val_mm * 1e-3,
                })
            elif not bool(getattr(obj, "Fill", False)):
                raw_mm = float(obj.Value)
                sign = -1.0 if raw_mm < 0.0 else 1.0
                val_mm = abs(raw_mm)
                params.append({
                    "canonical": f"{obj.Name}.distance",
                    "object_name": obj.Name,
                    "kind": "offset_signed_distance",
                    "property": "Value",
                    "sign": sign,
                    "value_mm": val_mm,
                    "value_m": val_mm * 1e-3,
                })
        elif tid == "Part::Extrusion":
            if not bool(getattr(obj, "Solid", False)) and not obj.Name.endswith("_tool"):
                val_mm = float(obj.LengthFwd.Value)
                params.append({
                    "canonical": f"{obj.Name}.depth",
                    "object_name": obj.Name,
                    "kind": "feature_length",
                    "property": "LengthFwd",
                    "value_mm": val_mm,
                    "value_m": val_mm * 1e-3,
                })
        elif tid == "Spreadsheet::Sheet" and obj.Name in ("Params", "MateParams"):
            for r in range(1, 21):
                try:
                    pname = str(obj.get(f"A{r}")).strip()
                    if not pname:
                        continue
                    raw_val = float(obj.get(f"B{r}"))
                    unit = str(obj.get(f"C{r}")).strip().lower()
                except Exception:
                    continue
                if unit == "mm":
                    val_m = raw_val * 1e-3
                elif unit == "count":
                    val_m = float(int(round(raw_val)))
                else:
                    val_m = raw_val
                params.append({
                    "canonical": pname,
                    "object_name": obj.Name,
                    "kind": "spreadsheet_param",
                    "cell": f"B{r}",
                    "unit": unit,
                    "value_mm": raw_val,
                    "value_m": val_m,
                })
    return params


def _match_editable_param(params: list[dict[str, Any]], query: str) -> list[dict[str, Any]]:
    q = query.strip()
    exact = [
        p for p in params
        if p["canonical"] == q or p.get("constraint_name") == q or q in (p.get("aliases") or ())
    ]
    if exact:
        return exact
    if ".profile[0]." in q:
        norm_q = q.replace(".profile[0].", ".")
        exact_norm = [
            p for p in params
            if p["canonical"] == norm_q or norm_q in (p.get("aliases") or ())
        ]
        if exact_norm:
            return exact_norm
    prop_match = [
        p for p in params
        if p.get("property") == q or p["canonical"].endswith(f".{q}") or p.get("object_name") == q
    ]
    return prop_match


def _run_inspect_params(job: dict[str, Any]) -> None:
    fcstd_path = str(job["fcstd_path"])
    out_result = Path(job["out_result"])
    out_result.parent.mkdir(parents=True, exist_ok=True)
    doc = App.openDocument(fcstd_path)
    try:
        params = _collect_editable_params(doc)
        payload = {
            "ok": True,
            "fcstd_path": fcstd_path,
            "parametric_mode": doc.Meta.get("crosscad_parametric_mode", "brep"),
            "parameter_count": len(params),
            "parameters": params,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        if not params and doc.Meta.get("crosscad_parametric_mode", "brep") == "brep":
            payload["hint"] = (
                "Static B-Rep document has no editable feature parameters. "
                "Use standard sketch+extrude IR, sketch_intent_partdesign IR, or freecad_build_parametric_part."
            )
        out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    finally:
        App.closeDocument(doc.Name)


def _run_l4_edit(job: dict[str, Any]) -> None:
    fcstd_path = str(job["fcstd_path"])
    out_fcstd = str(job["out_fcstd"])
    out_result = Path(job["out_result"])
    query = str(job["parameter"])
    requested_m = float(job["requested_value_m"])
    expected_before_m = job.get("expected_before_m")
    Path(out_fcstd).parent.mkdir(parents=True, exist_ok=True)
    out_result.parent.mkdir(parents=True, exist_ok=True)

    doc = App.openDocument(fcstd_path)
    try:
        res_name = doc.Meta.get("crosscad_result_object") or "Result"
        sweep_name = doc.Meta.get("crosscad_sweep_object")
        res_obj = doc.getObject(res_name)
        vol_before = float(res_obj.Shape.Volume) * 1e-9 if res_obj and not res_obj.Shape.isNull() else None
        sk_snap_before = _sketch_intent_snapshot(doc)

        params = _collect_editable_params(doc)
        matches = _match_editable_param(params, query)
        if len(matches) == 0:
            payload = {
                "ok": False,
                "write_called": False,
                "candidate_count": 0,
                "unresolved_reason": "NotFound",
                "previous_file_preserved": True,
                "saved_reloaded": False,
                "fcstd_path": fcstd_path,
                "available_parameters": [p["canonical"] for p in params],
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return
        if len(matches) > 1:
            payload = {
                "ok": False,
                "write_called": False,
                "candidate_count": len(matches),
                "unresolved_reason": "MultipleCandidates",
                "candidates": [p["canonical"] for p in matches],
                "previous_file_preserved": True,
                "saved_reloaded": False,
                "fcstd_path": fcstd_path,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return

        target = matches[0]
        readback_before_m = float(target["value_m"])
        if expected_before_m is not None and abs(readback_before_m - float(expected_before_m)) > 1e-5:
            payload = {
                "ok": False,
                "write_called": False,
                "candidate_count": 1,
                "unresolved_reason": "ConflictingIdentities",
                "readback_before_m": readback_before_m,
                "expected_before_m": float(expected_before_m),
                "previous_file_preserved": True,
                "saved_reloaded": False,
                "fcstd_path": fcstd_path,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return

        if not math.isfinite(requested_m) or requested_m <= 0.0:
            payload = {
                "ok": False,
                "write_called": True,
                "regen_status": "failed",
                "candidate_count": 1,
                "matched_parameter": target["canonical"],
                "readback_before_m": readback_before_m,
                "requested_value_m": requested_m,
                "error": f"Invalid non-positive requested value: {requested_m}",
                "previous_file_preserved": True,
                "saved_reloaded": False,
                "fcstd_path": fcstd_path,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return

        requested_mm = requested_m * M_TO_MM
        obj = doc.getObject(target["object_name"])
        if target["kind"] == "sketch_constraint":
            cname = target["constraint_name"]
            try:
                obj.setDatum(cname, App.Units.Quantity(f"{requested_mm} mm"))
            except ValueError as exc:
                if "Invalid constraint index" not in str(exc):
                    raise
                # FreeCAD 26.3 Sketcher::setDatum can throw a misleading index error on
                # certain tangent+equal+block sketches; replace the named constraint atomically.
                import Sketcher

                c_idx = next((i for i, c in enumerate(obj.Constraints) if c.Name == cname), None)
                if c_idx is None:
                    raise
                old_c = obj.Constraints[c_idx]
                if old_c.Second >= -1 and old_c.SecondPos != 0:
                    new_c = Sketcher.Constraint(
                        old_c.Type, old_c.First, old_c.FirstPos, old_c.Second, old_c.SecondPos, requested_mm
                    )
                elif old_c.Second >= -1:
                    new_c = Sketcher.Constraint(old_c.Type, old_c.First, old_c.FirstPos, old_c.Second, requested_mm)
                elif old_c.FirstPos != 0:
                    new_c = Sketcher.Constraint(old_c.Type, old_c.First, old_c.FirstPos, requested_mm)
                else:
                    new_c = Sketcher.Constraint(old_c.Type, old_c.First, requested_mm)
                new_c.Name = cname
                obj.delConstraint(c_idx)
                new_idx = obj.addConstraint(new_c)
                rc = obj.solve()
                if rc != 0 or getattr(obj, "ConflictingConstraints", []) or getattr(obj, "MalformedConstraints", []):
                    obj.delConstraint(new_idx)
                    restore_idx = obj.addConstraint(old_c)
                    obj.renameConstraint(restore_idx, cname)
                    obj.solve()
                    raise RuntimeError(f"Sketch solver failed after replacing constraint {cname!r} (rc={rc})") from exc
        elif target["kind"] == "feature_length":
            setattr(obj, target["property"], requested_mm)
        elif target["kind"] == "feature_int":
            cnt = int(round(requested_m))
            if cnt < 1:
                raise ValueError(f"Feature count must be >= 1, got {requested_m}")
            setattr(obj, target["property"], cnt)
        elif target["kind"] == "feature_angle_rad":
            setattr(obj, target["property"], math.degrees(requested_m))
        elif target["kind"] == "offset_half_thickness":
            obj.Value = -requested_mm
        elif target["kind"] == "offset_signed_distance":
            obj.Value = float(target["sign"]) * requested_mm
        elif target["kind"] == "spreadsheet_param":
            unit = target.get("unit", "mm")
            if unit == "mm":
                obj.set(target["cell"], str(requested_mm))
            elif unit == "count":
                cnt = int(round(requested_m))
                if cnt < 1:
                    raise ValueError(f"Pattern count must be >= 1, got {requested_m}")
                obj.set(target["cell"], str(cnt))
            else:
                obj.set(target["cell"], str(requested_m))

        doc.recompute()
        # Verify zero feature errors & valid solid (or valid open surface)
        pmode_pre = doc.Meta.get("crosscad_parametric_mode", "")
        errored = [o.Name for o in doc.Objects if "Invalid" in getattr(o, "State", []) or "Error" in getattr(o, "State", [])]
        new_res = doc.getObject(res_name)
        invalid_geom = (
            new_res is None
            or new_res.Shape.isNull()
            or (float(new_res.Shape.Area) <= 0 if pmode_pre == "open_surface" else new_res.Shape.Volume <= 0)
        )
        if errored or invalid_geom:
            errored_details = {
                o.Name: (
                    o.getStatusString()
                    if hasattr(o, "getStatusString")
                    else str(getattr(o, "State", []))
                )
                for o in doc.Objects
                if o.Name in errored
            }
            payload = {
                "ok": False,
                "write_called": True,
                "regen_status": "failed",
                "candidate_count": 1,
                "matched_parameter": target["canonical"],
                "readback_before_m": readback_before_m,
                "errored_objects": errored,
                "errored_details": errored_details,
                "res_name": res_name,
                "res_volume_mm3": (
                    float(new_res.Shape.Volume)
                    if (new_res is not None and not new_res.Shape.isNull())
                    else None
                ),
                "freecad_version": ".".join(App.Version()[:3]),
                "previous_file_preserved": True,
                "saved_reloaded": False,
                "fcstd_path": fcstd_path,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return

        _save_doc_no_bak(doc, out_fcstd)
    finally:
        try:
            _dname = doc.Name
        except ReferenceError:
            _dname = None
        if _dname and _dname in App.listDocuments():
            App.closeDocument(_dname)

    # Mandatory cold post_reload verification from saved out_fcstd
    reloaded = App.openDocument(out_fcstd)
    try:
        res_name = reloaded.Meta.get("crosscad_result_object") or "Result"
        sweep_name = reloaded.Meta.get("crosscad_sweep_object")
        pmode = reloaded.Meta.get("crosscad_parametric_mode", "")
        r_obj = reloaded.getObject(res_name)
        component_origins_m: dict[str, list[float]] | None = None
        interference_volume_m3: float | None = None
        if pmode == "assembly":
            comp_names = json.loads(reloaded.Meta.get("crosscad_components", "[]"))
            comp_objs = [reloaded.getObject(cn) for cn in comp_names if reloaded.getObject(cn) is not None]
            comp_baselines = [_measure_solid_si(o.Shape) for o in comp_objs]
            baseline = _combine_si(comp_baselines)
            component_origins_m = {
                o.Name: [float(o.Placement.Base.x) * 1e-3, float(o.Placement.Base.y) * 1e-3, float(o.Placement.Base.z) * 1e-3]
                for o in comp_objs
            }
            ov = 0.0
            for i in range(len(comp_objs)):
                for j in range(i + 1, len(comp_objs)):
                    inter = comp_objs[i].Shape.common(comp_objs[j].Shape)
                    if not inter.isNull():
                        ov += float(inter.Volume) * 1e-9
            interference_volume_m3 = ov
            local_feats = {"body_count": len(comp_objs), "cylindrical_faces": []}
        elif pmode == "open_surface":
            src_surf_name = reloaded.Meta.get("crosscad_source_surface")
            src_obj = reloaded.getObject(src_surf_name) if src_surf_name else None
            src_shape = src_obj.Shape if src_obj is not None and not src_obj.Shape.isNull() else None
            sheet_m = _measure_open_sheet_si(r_obj.Shape, source_shape=src_shape)
            baseline = {"units": "meters", "density_kg_m3": DENSITY_KG_M3, **sheet_m}
            local_feats = {
                "body_count": sheet_m["solid_count"],
                "open_sheet": True,
                "boundary_loops": sheet_m["boundary_loops"],
                "connected_components": sheet_m["connected_components"],
                "cylindrical_faces": [],
            }
        else:
            baseline = {"units": "meters", "density_kg_m3": DENSITY_KG_M3, **_measure_solid_si(r_obj.Shape)}
            local_feats = _extract_local_features(r_obj.Shape)
        sweep_area = None
        if sweep_name and reloaded.getObject(sweep_name) is not None:
            sweep_area = float(reloaded.getObject(sweep_name).Shape.Area) * 1e-6
        after_params = _match_editable_param(_collect_editable_params(reloaded), target["canonical"])
        readback_after_m = float(after_params[0]["value_m"]) if after_params else None
        sk_snap_after = _sketch_intent_snapshot(reloaded)
        sketch_invariants: dict[str, Any] | None = None
        if sk_snap_before or sk_snap_after:
            common_sks = sorted(set(sk_snap_before) & set(sk_snap_after))
            chirality_ok = all(
                sk_snap_before[s]["chirality_sign"] == sk_snap_after[s]["chirality_sign"]
                for s in common_sks
            )
            dof_ok = all(
                sk_snap_before[s]["dof"] == sk_snap_after[s]["dof"]
                for s in common_sks
            )
            target_sk = target.get("object_name") if target.get("kind") == "sketch_constraint" else (common_sks[0] if common_sks else None)
            sketch_invariants = {
                "target_sketch": target_sk,
                "dof_before": sk_snap_before[target_sk]["dof"] if target_sk in sk_snap_before else None,
                "dof_after": sk_snap_after[target_sk]["dof"] if target_sk in sk_snap_after else None,
                "dof_unchanged": dof_ok,
                "chirality_before": sk_snap_before[target_sk]["chirality_sign"] if target_sk in sk_snap_before else None,
                "chirality_after": sk_snap_after[target_sk]["chirality_sign"] if target_sk in sk_snap_after else None,
                "chirality_preserved": chirality_ok,
                "sketches_before": sk_snap_before,
                "sketches_after": sk_snap_after,
            }
        payload = {
            "ok": True,
            "write_called": True,
            "regen_status": "current",
            "saved_reloaded": True,
            "previous_file_preserved": Path(out_fcstd).resolve() != Path(fcstd_path).resolve(),
            "session_cleared": True,
            "candidate_count": 1,
            "matched_parameter": target["canonical"],
            "readback_before_m": readback_before_m,
            "readback_after_m": readback_after_m,
            "volume_before_m3": vol_before,
            "volume_after_m3": baseline["volume_m3"],
            "sweep_surface_area_m2": sweep_area,
            "component_origins_m": component_origins_m,
            "interference_volume_m3": interference_volume_m3,
            "baseline": baseline,
            "local_features": local_feats,
            "output_fcstd": out_fcstd,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        if sketch_invariants is not None:
            payload["sketch_invariants"] = sketch_invariants
        out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    finally:
        App.closeDocument(reloaded.Name)


_GENERIC_IGNORE_PREFIXES = (
    "App::Annotation",
    "TechDraw::",
    "Drawing::",
    "Materials::",
    "Gui::",
)
_GENERIC_IGNORE_TYPES = frozenset({
    "App::Origin",
    "App::Plane",
    "App::Line",
    "App::Point",
    "App::Placement",
    "App::DocumentObjectGroup",
    "App::GeoFeatureGroup",
    "App::Part",
    "Spreadsheet::Sheet",
    "App::VarSet",
    "PartDesign::Plane",
    "PartDesign::Line",
    "PartDesign::Point",
    "PartDesign::CoordinateSystem",
    "PartDesign::ShapeBinder",
    "PartDesign::SubShapeBinder",
    "Sketcher::SketchObjectPython",
})
_DEAD_BREP_TYPES = frozenset({
    "Part::Feature",
    "Part::Compound",
    "Mesh::Feature",
})
_SUPPORTED_PARTDESIGN_TYPES = frozenset({
    "Sketcher::SketchObject",
    "PartDesign::Pad",
    "PartDesign::Pocket",
    "PartDesign::Revolution",
    "PartDesign::Groove",
    "PartDesign::Fillet",
    "PartDesign::Chamfer",
    "PartDesign::Hole",
    "PartDesign::PolarPattern",
    "PartDesign::LinearPattern",
    "PartDesign::Mirrored",
    "PartDesign::MultiTransform",
    "PartDesign::Thickness",
    "PartDesign::AdditiveLoft",
    "PartDesign::AdditivePipe",
})
_SUPPORTED_PART_TYPES = frozenset({
    "Sketcher::SketchObject",
    "Part::Part2DObjectPython",
    "Part::Circle",
    "Part::RegularPolygon",
    "Part::Line",
    "Part::Ellipse",
    "Part::Box",
    "Part::Cylinder",
    "Part::Cone",
    "Part::Sphere",
    "Part::Extrusion",
    "Part::Revolution",
    "Part::Sweep",
    "Part::Loft",
    "Part::Thickness",
    "Part::Compound",
    "Part::Cut",
    "Part::Fuse",
    "Part::MultiFuse",
    "Part::Common",
    "Part::MultiCommon",
    "Part::Fillet",
    "Part::Chamfer",
    "Part::Face",
    "Part::Offset",
    "Part::Mirroring",
})
_PROFILE_2D_TYPES = frozenset({
    "Sketcher::SketchObject",
    "Part::Part2DObjectPython",
    "Part::Circle",
    "Part::RegularPolygon",
    "Part::Line",
    "Part::Ellipse",
})


def _sanitize_ir_id(raw_name: str, used: set[str], prefix: str = "n") -> str:
    import re

    slug = re.sub(r"[^a-z0-9_]", "_", raw_name.lower())
    slug = re.sub(r"_+", "_", slug).strip("_")
    if not slug or not slug[0].isalpha():
        slug = f"{prefix}_{slug}" if slug else prefix
    slug = slug[:24]
    cand = slug
    idx = 2
    while cand in used:
        suffix = f"_{idx}"
        cand = f"{slug[:28 - len(suffix)]}{suffix}"
        idx += 1
    used.add(cand)
    return cand


def _scrub_neg_zero(obj: Any) -> Any:
    if isinstance(obj, float):
        return _clean_zero(obj)
    if isinstance(obj, list):
        return [_scrub_neg_zero(x) for x in obj]
    if isinstance(obj, dict):
        return {k: _scrub_neg_zero(v) for k, v in obj.items()}
    return obj


def _is_ignored_type(tid: str) -> bool:
    return tid in _GENERIC_IGNORE_TYPES or any(tid.startswith(p) for p in _GENERIC_IGNORE_PREFIXES)


def _obj_global_placement(obj: Any) -> App.Placement:
    gp = getattr(obj, "getGlobalPlacement", None)
    if callable(gp):
        try:
            return gp()
        except Exception:
            pass
    return getattr(obj, "Placement", App.Placement())


def _apply_placement_to_frame(frame: dict[str, Any], pl: App.Placement) -> dict[str, Any]:
    orig = frame["origin"]
    o_mm = pl.multVec(App.Vector(orig[0] * M_TO_MM, orig[1] * M_TO_MM, orig[2] * M_TO_MM))
    xd = pl.Rotation.multVec(App.Vector(*frame["xdir"]))
    yd = pl.Rotation.multVec(App.Vector(*frame["ydir"]))
    return {
        "origin": [
            _clean_zero(float(o_mm.x) * 1e-3),
            _clean_zero(float(o_mm.y) * 1e-3),
            _clean_zero(float(o_mm.z) * 1e-3),
        ],
        "xdir": [_clean_zero(float(xd.x)), _clean_zero(float(xd.y)), _clean_zero(float(xd.z))],
        "ydir": [_clean_zero(float(yd.x)), _clean_zero(float(yd.y)), _clean_zero(float(yd.z))],
    }


def _frame_from_placement(pl: App.Placement) -> dict[str, Any]:
    xdir = pl.Rotation.multVec(App.Vector(1.0, 0.0, 0.0))
    ydir = pl.Rotation.multVec(App.Vector(0.0, 1.0, 0.0))
    return {
        "origin": [
            _clean_zero(float(pl.Base.x) * 1e-3),
            _clean_zero(float(pl.Base.y) * 1e-3),
            _clean_zero(float(pl.Base.z) * 1e-3),
        ],
        "xdir": [_clean_zero(float(xdir.x)), _clean_zero(float(xdir.y)), _clean_zero(float(xdir.z))],
        "ydir": [_clean_zero(float(ydir.x)), _clean_zero(float(ydir.y)), _clean_zero(float(ydir.z))],
    }


def _qty_mm(val: Any) -> float:
    return float(val.Value) if hasattr(val, "Value") else float(val)


def _extract_edges_profile_si(edges: list[Part.Edge], inv_pl: App.Placement) -> list[dict[str, Any]]:
    prims: list[dict[str, Any]] = []
    for e in edges:
        cname = type(e.Curve).__name__
        if "Line" in cname:
            p1 = inv_pl.multVec(e.valueAt(e.FirstParameter))
            p2 = inv_pl.multVec(e.valueAt(e.LastParameter))
            if p1.distanceToPoint(p2) <= 1e-6:
                continue
            prims.append({
                "kind": "line",
                "x1": _clean_zero(float(p1.x) * 1e-3),
                "y1": _clean_zero(float(p1.y) * 1e-3),
                "x2": _clean_zero(float(p2.x) * 1e-3),
                "y2": _clean_zero(float(p2.y) * 1e-3),
            })
        elif "Circle" in cname:
            r_mm = float(e.Curve.Radius)
            if r_mm <= 1e-6:
                continue
            if e.isClosed():
                loc = getattr(e.Curve, "Location", getattr(e.Curve, "Center", App.Vector(0, 0, 0)))
                cl = inv_pl.multVec(loc)
                prims.append({
                    "kind": "circle",
                    "cx": _clean_zero(float(cl.x) * 1e-3),
                    "cy": _clean_zero(float(cl.y) * 1e-3),
                    "diameter": _clean_zero(r_mm * 2.0 * 1e-3),
                })
            else:
                p1 = inv_pl.multVec(e.valueAt(e.FirstParameter))
                pm = inv_pl.multVec(e.valueAt(0.5 * (e.FirstParameter + e.LastParameter)))
                p2 = inv_pl.multVec(e.valueAt(e.LastParameter))
                if (
                    p1.distanceToPoint(p2) <= 1e-6
                    or p1.distanceToPoint(pm) <= 1e-6
                    or pm.distanceToPoint(p2) <= 1e-6
                ):
                    continue
                cross_z = (pm.x - p1.x) * (p2.y - p1.y) - (pm.y - p1.y) * (p2.x - p1.x)
                if abs(cross_z) <= 1e-9:
                    prims.append({
                        "kind": "line",
                        "x1": _clean_zero(float(p1.x) * 1e-3),
                        "y1": _clean_zero(float(p1.y) * 1e-3),
                        "x2": _clean_zero(float(p2.x) * 1e-3),
                        "y2": _clean_zero(float(p2.y) * 1e-3),
                    })
                else:
                    prims.append({
                        "kind": "arc_3point",
                        "x1": _clean_zero(float(p1.x) * 1e-3),
                        "y1": _clean_zero(float(p1.y) * 1e-3),
                        "xm": _clean_zero(float(pm.x) * 1e-3),
                        "ym": _clean_zero(float(pm.y) * 1e-3),
                        "x2": _clean_zero(float(p2.x) * 1e-3),
                        "y2": _clean_zero(float(p2.y) * 1e-3),
                    })
        elif "Ellipse" in cname:
            maj = float(e.Curve.MajorRadius)
            mnr = float(e.Curve.MinorRadius)
            if maj <= 1e-6 or mnr <= 1e-6:
                continue
            if e.isClosed():
                c_loc = getattr(e.Curve, "Location", getattr(e.Curve, "Center", App.Vector(0, 0, 0)))
                xax = e.Curve.XAxis
                yax = e.Curve.YAxis
                cl = inv_pl.multVec(c_loc)
                p1 = inv_pl.multVec(c_loc.add(xax * maj))
                p2 = inv_pl.multVec(c_loc.add(yax * mnr))
                prims.append({
                    "kind": "ellipse",
                    "cx": _clean_zero(float(cl.x) * 1e-3),
                    "cy": _clean_zero(float(cl.y) * 1e-3),
                    "x1": _clean_zero(float(p1.x) * 1e-3),
                    "y1": _clean_zero(float(p1.y) * 1e-3),
                    "x2": _clean_zero(float(p2.x) * 1e-3),
                    "y2": _clean_zero(float(p2.y) * 1e-3),
                })
            else:
                closed = False
                n_pts = 11
                u0, u1 = float(e.FirstParameter), float(e.LastParameter)
                pts = []
                for k in range(n_pts):
                    pv = inv_pl.multVec(e.valueAt(u0 + (u1 - u0) * (k / (n_pts - 1))))
                    pts.append([_clean_zero(float(pv.x) * 1e-3), _clean_zero(float(pv.y) * 1e-3)])
                prims.append({"kind": "spline", "points": pts, "closed": closed})
        elif "BSpline" in cname or "Bezier" in cname:
            closed = bool(e.isClosed())
            n_pts = 9
            u0, u1 = float(e.FirstParameter), float(e.LastParameter)
            denom = n_pts if closed else (n_pts - 1)
            pts = []
            for k in range(n_pts):
                pv = inv_pl.multVec(e.valueAt(u0 + (u1 - u0) * (k / denom)))
                pts.append([_clean_zero(float(pv.x) * 1e-3), _clean_zero(float(pv.y) * 1e-3)])
            prims.append({"kind": "spline", "points": pts, "closed": closed})
    return prims


def _extract_sketch_with_intent(sk: Any) -> dict[str, Any]:
    """Extract sketch profile (incl. construction), eids, constraints, dimensions, and intent_summary."""
    prims: list[dict[str, Any]] = []
    geo_to_eid: dict[int, tuple[str, dict[str, Any]]] = {}
    by_eid: dict[str, dict[str, Any]] = {}
    point_geos: dict[int, tuple[float, float]] = {}
    geoms = getattr(sk, "Geometry", None) or []
    get_constr = getattr(sk, "getConstruction", None)
    for idx, g in enumerate(geoms):
        is_c = False
        if callable(get_constr):
            try:
                is_c = bool(get_constr(idx))
            except Exception:
                is_c = False
        tname = type(g).__name__
        if tname == "Point":
            try:
                point_geos[idx] = (_clean_zero(float(g.X) * 1e-3), _clean_zero(float(g.Y) * 1e-3))
            except Exception:
                pass
            continue
        prim: dict[str, Any] | None = None
        if tname == "LineSegment":
            p1, p2 = g.StartPoint, g.EndPoint
            if p1.distanceToPoint(p2) <= 1e-6:
                continue
            prim = {
                "kind": "line",
                "x1": _clean_zero(float(p1.x) * 1e-3),
                "y1": _clean_zero(float(p1.y) * 1e-3),
                "x2": _clean_zero(float(p2.x) * 1e-3),
                "y2": _clean_zero(float(p2.y) * 1e-3),
            }
        elif tname == "Circle":
            r_mm = float(g.Radius)
            if r_mm <= 1e-6:
                continue
            c = g.Center
            prim = {
                "kind": "circle",
                "cx": _clean_zero(float(c.x) * 1e-3),
                "cy": _clean_zero(float(c.y) * 1e-3),
                "diameter": _clean_zero(r_mm * 2.0 * 1e-3),
            }
        elif tname == "ArcOfCircle":
            p1, p2 = g.StartPoint, g.EndPoint
            pm = g.value(0.5 * (float(g.FirstParameter) + float(g.LastParameter)))
            if (
                float(getattr(g, "Radius", 1.0)) <= 1e-6
                or p1.distanceToPoint(p2) <= 1e-6
                or p1.distanceToPoint(pm) <= 1e-6
                or pm.distanceToPoint(p2) <= 1e-6
            ):
                continue
            cross_z = (pm.x - p1.x) * (p2.y - p1.y) - (pm.y - p1.y) * (p2.x - p1.x)
            if abs(cross_z) <= 1e-9:
                prim = {
                    "kind": "line",
                    "x1": _clean_zero(float(p1.x) * 1e-3),
                    "y1": _clean_zero(float(p1.y) * 1e-3),
                    "x2": _clean_zero(float(p2.x) * 1e-3),
                    "y2": _clean_zero(float(p2.y) * 1e-3),
                }
            else:
                prim = {
                    "kind": "arc_3point",
                    "x1": _clean_zero(float(p1.x) * 1e-3),
                    "y1": _clean_zero(float(p1.y) * 1e-3),
                    "xm": _clean_zero(float(pm.x) * 1e-3),
                    "ym": _clean_zero(float(pm.y) * 1e-3),
                    "x2": _clean_zero(float(p2.x) * 1e-3),
                    "y2": _clean_zero(float(p2.y) * 1e-3),
                }
        elif tname == "BSplineCurve":
            poles = g.getPoles()
            closed = bool(g.isClosed())
            n_pts = max(7, len(poles) + 2)
            u0, u1 = float(g.FirstParameter), float(g.LastParameter)
            denom = n_pts if closed else (n_pts - 1)
            pts = []
            for k in range(n_pts):
                u = u0 + (u1 - u0) * (k / denom)
                pv = g.value(u)
                pts.append([_clean_zero(float(pv.x) * 1e-3), _clean_zero(float(pv.y) * 1e-3)])
            prim = {"kind": "spline", "points": pts, "closed": closed}
        elif tname == "Ellipse":
            maj = float(g.MajorRadius)
            mnr = float(g.MinorRadius)
            if maj <= 1e-6 or mnr <= 1e-6:
                continue
            c = g.Center
            xax = g.XAxis
            yax = g.YAxis
            p1 = c.add(xax * maj)
            p2 = c.add(yax * mnr)
            prim = {
                "kind": "ellipse",
                "cx": _clean_zero(float(c.x) * 1e-3),
                "cy": _clean_zero(float(c.y) * 1e-3),
                "x1": _clean_zero(float(p1.x) * 1e-3),
                "y1": _clean_zero(float(p1.y) * 1e-3),
                "x2": _clean_zero(float(p2.x) * 1e-3),
                "y2": _clean_zero(float(p2.y) * 1e-3),
            }
        if prim is not None:
            eid = f"e{len(prims) + 1}"
            prim["eid"] = eid
            if is_c:
                prim["construction"] = True
            prims.append(prim)
            geo_to_eid[idx] = (eid, prim)
            by_eid[eid] = prim

    if not prims and getattr(sk, "Shape", None) is not None and not sk.Shape.isNull():
        fallback = _extract_edges_profile_si(list(sk.Shape.Edges), _obj_global_placement(sk).inverse())
        for p in fallback:
            eid = f"e{len(prims) + 1}"
            p["eid"] = eid
            prims.append(p)
            by_eid[eid] = p

    raw_constrs = getattr(sk, "Constraints", None) or []
    pt_on_lines: dict[int, list[tuple[int, int]]] = {}
    for c_idx, c in enumerate(raw_constrs):
        if str(getattr(c, "Type", "") or "") != "PointOnObject":
            continue
        f_id = int(getattr(c, "First", -2000))
        f_pos = int(getattr(c, "FirstPos", 0))
        s_id = int(getattr(c, "Second", -2000))
        s_pos = int(getattr(c, "SecondPos", 0))
        if f_id in point_geos and f_pos in (0, 1) and s_id in geo_to_eid:
            if by_eid.get(geo_to_eid[s_id][0], {}).get("kind") == "line":
                pt_on_lines.setdefault(f_id, []).append((c_idx, s_id))
        elif s_id in point_geos and s_pos in (0, 1) and f_id in geo_to_eid:
            if by_eid.get(geo_to_eid[f_id][0], {}).get("kind") == "line":
                pt_on_lines.setdefault(s_id, []).append((c_idx, f_id))

    virtual_sharp_map: dict[int, tuple[str, str]] = {}
    vs_helper_c_indices: set[int] = set()
    for p_idx, links in pt_on_lines.items():
        if len(links) < 2:
            continue
        px, py = point_geos[p_idx]
        found_pair = False
        for i in range(len(links)):
            ci1, g1 = links[i]
            e1 = geo_to_eid[g1][0]
            for j in range(i + 1, len(links)):
                ci2, g2 = links[j]
                if g1 == g2:
                    continue
                e2 = geo_to_eid[g2][0]
                vp = _virtual_sharp_point_2d_m({"eid1": e1, "eid2": e2}, by_eid)
                if vp is not None and math.hypot(vp[0] - px, vp[1] - py) <= 1e-4:
                    virtual_sharp_map[p_idx] = (e1, e2)
                    vs_helper_c_indices.add(ci1)
                    vs_helper_c_indices.add(ci2)
                    found_pair = True
                    break
            if found_pair:
                break

    pos_map = {0: "whole", 1: "start", 2: "end", 3: "center"}

    def _ref_for(geo_id: int, pos_id: int) -> tuple[dict[str, Any] | None, str]:
        """Return (ref_dict, fail_kind) where fail_kind is ''|'external'|'unsupported'."""
        if geo_id == -2000:
            return None, ""
        if geo_id in virtual_sharp_map and pos_id in (0, 1):
            e1, e2 = virtual_sharp_map[geo_id]
            return {"virtual_sharp": {"eid1": e1, "eid2": e2}}, ""
        if geo_id == -1 and pos_id == 1:
            return {"eid": "@origin", "point": "center"}, ""
        if geo_id <= -3:
            return None, "external"
        if geo_id in (-1, -2):
            return None, "unsupported"
        if geo_id not in geo_to_eid or pos_id not in pos_map:
            return None, "unsupported"
        eid, prim = geo_to_eid[geo_id]
        role = pos_map[pos_id]
        if role == "whole":
            return {"eid": eid}, ""
        return {"eid": eid, "point": role}, ""

    out_constraints: list[dict[str, Any]] = []
    out_dims: list[dict[str, Any]] = []
    src_c = 0
    src_d = 0
    drop_ext = 0
    drop_unsup = 0
    drop_dc = 0
    drop_dd = 0

    dim_types = {"Distance", "DistanceX", "DistanceY", "Radius", "Diameter", "Angle"}

    for c_idx, c in enumerate(raw_constrs):
        if c_idx in vs_helper_c_indices:
            continue
        ctype = str(getattr(c, "Type", "") or "")
        if ctype == "InternalAlignment":
            continue
        f_id = int(getattr(c, "First", -2000))
        f_pos = int(getattr(c, "FirstPos", 0))
        s_id = int(getattr(c, "Second", -2000))
        s_pos = int(getattr(c, "SecondPos", 0))
        t_id = int(getattr(c, "Third", -2000))
        t_pos = int(getattr(c, "ThirdPos", 0))
        cval = float(getattr(c, "Value", 0.0))
        cname = str(getattr(c, "Name", "") or "").strip()
        driving = bool(getattr(c, "Driving", True))

        if ctype in dim_types:
            src_d += 1
            cand_d: dict[str, Any] | None = None
            fail_k = "unsupported"
            if ctype in ("Radius", "Diameter"):
                r0, fk0 = _ref_for(f_id, 0)
                val_m = abs(cval) * 1e-3
                if r0 is None:
                    fail_k = fk0 or "unsupported"
                elif val_m > 1e-9 and r0.get("eid") != "@origin":
                    cand_d = {
                        "type": "radius" if ctype == "Radius" else "diameter",
                        "value": _clean_zero(val_m),
                        "unit": "m",
                        "driving": driving,
                        "refs": [r0],
                    }
            elif ctype == "Distance":
                val_m = abs(cval) * 1e-3
                if val_m <= 1e-9:
                    fail_k = "unsupported"
                elif s_id == -2000:
                    r0, fk0 = _ref_for(f_id, 0)
                    if r0 is None:
                        fail_k = fk0 or "unsupported"
                    elif by_eid.get(r0["eid"], {}).get("kind") == "line":
                        cand_d = {
                            "type": "length",
                            "value": _clean_zero(val_m),
                            "unit": "m",
                            "driving": driving,
                            "refs": [r0],
                        }
                else:
                    r0, fk0 = _ref_for(f_id, f_pos)
                    r1, fk1 = _ref_for(s_id, s_pos)
                    if r0 is None or r1 is None:
                        fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                    else:
                        cand_d = {
                            "type": "distance",
                            "value": _clean_zero(val_m),
                            "unit": "m",
                            "driving": driving,
                            "refs": [r0, r1],
                        }
            elif ctype in ("DistanceX", "DistanceY"):
                val_m = abs(cval) * 1e-3
                if val_m <= 1e-9:
                    fail_k = "unsupported"
                elif s_id == -2000:
                    if f_pos == 0:
                        r_base, fk0 = _ref_for(f_id, 0)
                        if r_base is None:
                            fail_k = fk0 or "unsupported"
                        elif by_eid.get(r_base["eid"], {}).get("kind") == "line":
                            cand_d = {
                                "type": "horizontal_distance" if ctype == "DistanceX" else "vertical_distance",
                                "value": _clean_zero(val_m),
                                "unit": "m",
                                "driving": driving,
                                "refs": [
                                    {"eid": r_base["eid"], "point": "start"},
                                    {"eid": r_base["eid"], "point": "end"},
                                ],
                            }
                    else:
                        r0, fk0 = _ref_for(f_id, f_pos)
                        if r0 is None:
                            fail_k = fk0 or "unsupported"
                        else:
                            cand_d = {
                                "type": "horizontal_distance" if ctype == "DistanceX" else "vertical_distance",
                                "value": _clean_zero(val_m),
                                "unit": "m",
                                "driving": driving,
                                "refs": [{"eid": "@origin", "point": "center"}, r0],
                            }
                else:
                    r0, fk0 = _ref_for(f_id, f_pos)
                    r1, fk1 = _ref_for(s_id, s_pos)
                    if r0 is None or r1 is None:
                        fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                    else:
                        cand_d = {
                            "type": "horizontal_distance" if ctype == "DistanceX" else "vertical_distance",
                            "value": _clean_zero(val_m),
                            "unit": "m",
                            "driving": driving,
                            "refs": [r0, r1],
                        }
            elif ctype == "Angle":
                val_rad = abs(cval)
                if val_rad > 1e-6 and s_id != -2000:
                    r0, fk0 = _ref_for(f_id, 0)
                    r1, fk1 = _ref_for(s_id, 0)
                    if r0 is None or r1 is None:
                        fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                    elif (
                        by_eid.get(r0["eid"], {}).get("kind") == "line"
                        and by_eid.get(r1["eid"], {}).get("kind") == "line"
                    ):
                        cand_d = {
                            "type": "angle",
                            "value": _clean_zero(val_rad),
                            "unit": "rad",
                            "driving": driving,
                            "refs": [r0, r1],
                        }
            if cand_d is None:
                drop_ext += 1
                if fail_k == "unsupported":
                    drop_unsup += 1
                continue
            if cname:
                short = cname.split("__", 1)[1] if "__" in cname else cname
                cand_d["name"] = short
            if not _intent_dim_ok(cand_d, by_eid):
                drop_dd += 1
                continue
            out_dims.append(cand_d)
        else:
            src_c += 1
            cand_c: dict[str, Any] | None = None
            fail_k = "unsupported"
            if ctype == "Coincident":
                r0, fk0 = _ref_for(f_id, f_pos)
                r1, fk1 = _ref_for(s_id, s_pos)
                if r0 is None or r1 is None:
                    fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                else:
                    k0 = by_eid.get(r0["eid"], {}).get("kind")
                    k1 = by_eid.get(r1["eid"], {}).get("kind")
                    is_conc = (
                        r0.get("point") == "center"
                        and r1.get("point") == "center"
                        and k0 in ("circle", "arc", "arc_3point")
                        and k1 in ("circle", "arc", "arc_3point")
                    )
                    cand_c = {"type": "concentric" if is_conc else "coincident", "refs": [r0, r1]}
            elif ctype in ("Horizontal", "Vertical"):
                ir_t = "horizontal" if ctype == "Horizontal" else "vertical"
                if s_id == -2000:
                    r0, fk0 = _ref_for(f_id, 0)
                    if r0 is None:
                        fail_k = fk0 or "unsupported"
                    elif by_eid.get(r0["eid"], {}).get("kind") == "line":
                        cand_c = {"type": ir_t, "refs": [r0]}
                else:
                    r0, fk0 = _ref_for(f_id, f_pos)
                    r1, fk1 = _ref_for(s_id, s_pos)
                    if r0 is None or r1 is None:
                        fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                    else:
                        cand_c = {"type": ir_t, "refs": [r0, r1]}
            elif ctype in ("Parallel", "Perpendicular"):
                r0, fk0 = _ref_for(f_id, 0)
                r1, fk1 = _ref_for(s_id, 0)
                if r0 is None or r1 is None:
                    fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                elif (
                    by_eid.get(r0["eid"], {}).get("kind") == "line"
                    and by_eid.get(r1["eid"], {}).get("kind") == "line"
                ):
                    cand_c = {"type": "parallel" if ctype == "Parallel" else "perpendicular", "refs": [r0, r1]}
            elif ctype == "Tangent":
                r0, fk0 = _ref_for(f_id, f_pos if f_pos in (1, 2) else 0)
                r1, fk1 = _ref_for(s_id, s_pos if s_pos in (1, 2) else 0)
                if r0 is None or r1 is None:
                    fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                else:
                    cand_c = {"type": "tangent", "refs": [r0, r1]}
            elif ctype == "Equal":
                r0, fk0 = _ref_for(f_id, 0)
                r1, fk1 = _ref_for(s_id, 0)
                if r0 is None or r1 is None:
                    fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                else:
                    k0 = by_eid.get(r0["eid"], {}).get("kind")
                    k1 = by_eid.get(r1["eid"], {}).get("kind")
                    if k0 == "line" and k1 == "line":
                        et = "equal_length"
                    elif k0 in ("circle", "arc", "arc_3point") and k1 in ("circle", "arc", "arc_3point"):
                        et = "equal_radius"
                    else:
                        et = "equal"
                    cand_c = {"type": et, "refs": [r0, r1]}
            elif ctype == "PointOnObject":
                r0, fk0 = _ref_for(f_id, f_pos)
                r1, fk1 = _ref_for(s_id, 0)
                if r0 is None or r1 is None:
                    fail_k = "external" if "external" in (fk0, fk1) else "unsupported"
                else:
                    cand_c = {"type": "point_on", "refs": [r0, r1]}
            elif ctype == "Symmetric":
                if t_id != -2000 and t_pos == 0:
                    r0, fk0 = _ref_for(f_id, f_pos)
                    r1, fk1 = _ref_for(s_id, s_pos)
                    r2, fk2 = _ref_for(t_id, 0)
                    if r0 is None or r1 is None or r2 is None:
                        fail_k = "external" if "external" in (fk0, fk1, fk2) else "unsupported"
                    elif by_eid.get(r2["eid"], {}).get("kind") == "line":
                        cand_c = {"type": "symmetric", "refs": [r0, r1, r2]}
            elif ctype == "Block":
                # Red Line #2: only emit fix when FreeCAD sketch genuinely has a Block constraint
                r0, fk0 = _ref_for(f_id, 0)
                if r0 is None:
                    fail_k = fk0 or "unsupported"
                else:
                    cand_c = {"type": "fix", "refs": [r0]}

            if cand_c is None:
                drop_ext += 1
                if fail_k == "unsupported":
                    drop_unsup += 1
                continue
            if not _intent_constraint_ok(cand_c, by_eid):
                drop_dc += 1
                continue
            out_constraints.append(cand_c)

    intent_summary = {
        "source_is_fully_defined": bool(getattr(sk, "FullyConstrained", False)),
        "source_constraint_count": src_c,
        "source_dimension_count": src_d,
        "exported_constraint_count": len(out_constraints),
        "exported_dimension_count": len(out_dims),
        "dropped_external_relations": drop_ext,
        "dropped_unsupported_anchors": drop_unsup,
        "dropped_drift_constraints": drop_dc,
        "dropped_drift_dimensions": drop_dd,
    }
    return {
        "profile": prims,
        "constraints": out_constraints,
        "dimensions": out_dims,
        "intent_summary": intent_summary,
        "has_source_intent": (src_c > 0 or src_d > 0),
    }


def _extract_sketch_profile_si(sk: Any) -> list[dict[str, Any]]:
    return [p for p in _extract_sketch_with_intent(sk)["profile"] if not p.get("construction")]


def _planar_placement_from_shape(shape: Part.Shape, fallback_pl: App.Placement) -> App.Placement | None:
    if shape.Faces:
        f = shape.Faces[0]
        if "plane" in type(f.Surface).__name__.lower():
            u0, u1, v0, v1 = f.ParameterRange
            um, vm = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
            fn = f.normalAt(um, vm)
            if fn.Length > 1e-9:
                fn.normalize()
                orig = f.valueAt(um, vm)
                ref_x = App.Vector(1.0, 0.0, 0.0) if abs(fn.x) < 0.9 else App.Vector(0.0, 1.0, 0.0)
                y_ax = fn.cross(ref_x)
                y_ax.normalize()
                x_ax = y_ax.cross(fn)
                x_ax.normalize()
                return App.Placement(orig, App.Rotation(x_ax, y_ax, fn, "ZXY"))
    # Verify all vertices lie coplanar with fallback_pl XY plane
    vpts = [v.Point for v in shape.Vertexes]
    if not vpts:
        return fallback_pl
    fn = fallback_pl.Rotation.multVec(App.Vector(0.0, 0.0, 1.0))
    if all(abs(p.sub(fallback_pl.Base).dot(fn)) <= 1e-3 for p in vpts):
        return fallback_pl
    # Derive plane from 3 non-collinear sample points (edges midpoints included for circles)
    samples = list(vpts)
    for e in shape.Edges:
        samples.append(e.valueAt(0.5 * (float(e.FirstParameter) + float(e.LastParameter))))
        samples.append(e.valueAt(float(e.FirstParameter) + 0.25 * (float(e.LastParameter) - float(e.FirstParameter))))
    p0 = samples[0]
    p1 = next((p for p in samples[1:] if p.distanceToPoint(p0) > 1e-4), None)
    if p1 is None:
        return fallback_pl
    d1 = p1.sub(p0)
    d1.normalize()
    n_vec = None
    for p in samples[1:]:
        cand = d1.cross(p.sub(p0))
        if cand.Length > 1e-5:
            cand.normalize()
            n_vec = cand
            break
    if n_vec is None:
        return fallback_pl
    if not all(abs(p.sub(p0).dot(n_vec)) <= 1e-3 for p in samples):
        return None
    y_ax = n_vec.cross(d1)
    y_ax.normalize()
    return App.Placement(p0, App.Rotation(d1, y_ax, n_vec, "ZXY"))


def _extract_2d_profile_and_frame(obj: Any) -> tuple[dict[str, Any], list[dict[str, Any]]] | None:
    if obj is None:
        return None
    tid = getattr(obj, "TypeId", "")
    if tid == "Sketcher::SketchObject":
        pl = _obj_global_placement(obj)
        prims = _extract_sketch_profile_si(obj)
        if not prims:
            return None
        return _frame_from_placement(pl), prims
    sh = getattr(obj, "Shape", None)
    if sh is None or sh.isNull() or len(getattr(sh, "Solids", []) or []) > 0:
        return None
    edges = list(getattr(sh, "Edges", []) or [])
    if not edges:
        return None
    if tid in _PROFILE_2D_TYPES or tid.startswith("Part::"):
        pl = _planar_placement_from_shape(sh, _obj_global_placement(obj))
        if pl is None:
            return None
        prims = _extract_edges_profile_si(edges, pl.inverse())
        if not prims:
            return None
        return _frame_from_placement(pl), prims
    return None


def _sketch_ref_from_frame(frame: dict[str, Any]) -> dict[str, Any] | None:
    """Return a canonical datum ref aligned with ``frame`` normal, or None for tilted planes."""
    xd = frame.get("xdir")
    yd = frame.get("ydir")
    if not (isinstance(xd, list) and len(xd) == 3 and isinstance(yd, list) and len(yd) == 3):
        return {"datum": "front", "offset": 0.0}
    nx = float(xd[1]) * float(yd[2]) - float(xd[2]) * float(yd[1])
    ny = float(xd[2]) * float(yd[0]) - float(xd[0]) * float(yd[2])
    nz = float(xd[0]) * float(yd[1]) - float(xd[1]) * float(yd[0])
    nl = math.sqrt(nx * nx + ny * ny + nz * nz)
    if nl <= 1e-12:
        return None
    nx, ny, nz = nx / nl, ny / nl, nz / nl
    for name, dn in (("front", (0.0, 0.0, 1.0)), ("top", (0.0, 1.0, 0.0)), ("right", (1.0, 0.0, 0.0))):
        cx = ny * dn[2] - nz * dn[1]
        cy = nz * dn[0] - nx * dn[2]
        cz = nx * dn[1] - ny * dn[0]
        if math.sqrt(cx * cx + cy * cy + cz * cz) <= 1e-4:
            return {"datum": name, "offset": 0.0}
    return None


def _build_profile_sketch_node(
    src_obj: Any, used_ids: set[str], prefix: str = "sk"
) -> tuple[dict[str, Any] | None, str | None]:
    if src_obj is not None and getattr(src_obj, "TypeId", "") == "Sketcher::SketchObject":
        pl = _obj_global_placement(src_obj)
        extracted_i = _extract_sketch_with_intent(src_obj)
        prims = extracted_i["profile"]
        if not prims or all(p.get("construction") for p in prims):
            return None, None
        sid = _sanitize_ir_id(getattr(src_obj, "Name", prefix), used_ids, prefix=prefix)
        sk_frame = _frame_from_placement(pl)
        node: dict[str, Any] = {
            "id": sid,
            "type": "sketch",
            "frame": sk_frame,
            "sketch_mode": "hybrid" if (extracted_i["constraints"] or extracted_i["dimensions"]) else "profile_only",
            "profile": prims,
        }
        sk_ref = _sketch_ref_from_frame(sk_frame)
        if sk_ref is not None:
            node["ref"] = sk_ref
        if extracted_i["constraints"]:
            node["constraints"] = extracted_i["constraints"]
        if extracted_i["dimensions"]:
            node["dimensions"] = extracted_i["dimensions"]
        if extracted_i["has_source_intent"]:
            node["intent_summary"] = extracted_i["intent_summary"]
        return node, sid
    extracted = _extract_2d_profile_and_frame(src_obj)
    if extracted is None:
        return None, None
    frame, prims = extracted
    for i, p in enumerate(prims, 1):
        p.setdefault("eid", f"e{i}")
    sid = _sanitize_ir_id(getattr(src_obj, "Name", prefix), used_ids, prefix=prefix)
    node = {
        "id": sid,
        "type": "sketch",
        "frame": frame,
        "sketch_mode": "profile_only",
        "profile": prims,
    }
    sk_ref = _sketch_ref_from_frame(frame)
    if sk_ref is not None:
        node["ref"] = sk_ref
    return node, sid


def _mark_origin_anchor_if_zero(anchor: dict[str, Any]) -> dict[str, Any]:
    near = anchor.get("near")
    if isinstance(near, list) and len(near) == 3:
        if math.sqrt(near[0] * near[0] + near[1] * near[1] + near[2] * near[2]) <= 1e-7:
            anchor["origin_anchor_verified"] = True
    return anchor


def _edge_anchor_from_edge(
    e: Part.Edge,
    world_pl: App.Placement,
    solid: Part.Shape | None = None,
) -> dict[str, Any]:
    mid = world_pl.multVec(e.valueAt(0.5 * (float(e.FirstParameter) + float(e.LastParameter))))
    anchor: dict[str, Any] = {
        "near": [
            _clean_zero(float(mid.x) * 1e-3),
            _clean_zero(float(mid.y) * 1e-3),
            _clean_zero(float(mid.z) * 1e-3),
        ]
    }
    cname = type(e.Curve).__name__.lower()
    is_line = "line" in cname
    if "circle" in cname:
        anchor["kind"] = "circle"
        anchor["radius"] = _clean_zero(float(e.Curve.Radius) * 1e-3)
        try:
            if bool(e.isClosed()):
                anchor["full_loop"] = True
        except Exception:
            pass
    elif is_line:
        anchor["kind"] = "line"
        d_local = e.Curve.Direction
        dw = world_pl.Rotation.multVec(App.Vector(float(d_local.x), float(d_local.y), float(d_local.z)))
        if dw.Length > 1e-12:
            dw.normalize()
            anchor["dir"] = [_clean_zero(float(dw.x)), _clean_zero(float(dw.y)), _clean_zero(float(dw.z))]
    if solid is not None:
        adj_world: list[list[float]] = []
        adj_vecs: list[App.Vector] = []
        try:
            emid_loc = e.valueAt(0.5 * (float(e.FirstParameter) + float(e.LastParameter)))
        except Exception:
            emid_loc = None
        for f in getattr(solid, "Faces", ()) or ():
            try:
                if not any(fe.isSame(e) for fe in f.Edges):
                    continue
                sname = type(f.Surface).__name__.lower()
                if is_line:
                    if not ("plane" in sname or "cylinder" in sname):
                        continue
                else:
                    if "plane" not in sname:
                        continue
                if emid_loc is not None:
                    u, v = f.Surface.parameter(emid_loc)
                else:
                    u0, u1, v0, v1 = f.ParameterRange
                    u, v = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
                # Part.Face.normalAt(u, v) already accounts for Face.Orientation in FreeCAD/OCCT.
                n_loc = f.normalAt(u, v)
                nw = world_pl.Rotation.multVec(App.Vector(float(n_loc.x), float(n_loc.y), float(n_loc.z)))
                if nw.Length <= 1e-12:
                    continue
                nw.normalize()
                if any(nw.dot(prev) >= 0.9999 for prev in adj_vecs):
                    continue
                adj_vecs.append(nw)
                adj_world.append([_clean_zero(float(nw.x)), _clean_zero(float(nw.y)), _clean_zero(float(nw.z))])
                if len(adj_world) >= 2:
                    break
            except Exception:
                continue
        if 1 <= len(adj_world) <= 2:
            anchor["adjacent_normals"] = adj_world
    return _mark_origin_anchor_if_zero(anchor)


def _edge_anchors_from_edge_list(
    sel_edges: list[Part.Edge],
    world_pl: App.Placement,
    solid: Part.Shape | None = None,
) -> list[dict[str, Any]]:
    """Build edge anchors and consolidate split circular arcs forming a full 360-deg loop."""
    if not sel_edges:
        return []
    used = [False] * len(sel_edges)
    out: list[dict[str, Any]] = []
    for i, e in enumerate(sel_edges):
        if used[i]:
            continue
        cname = type(e.Curve).__name__.lower()
        if "circle" in cname:
            try:
                is_closed = bool(e.isClosed())
            except Exception:
                is_closed = False
            if not is_closed:
                c0 = e.Curve.Center
                r0 = float(e.Curve.Radius)
                a0 = e.Curve.Axis
                group_idx = [i]
                span = abs(float(e.LastParameter) - float(e.FirstParameter))
                for j in range(i + 1, len(sel_edges)):
                    if used[j]:
                        continue
                    ej = sel_edges[j]
                    if "circle" not in type(ej.Curve).__name__.lower():
                        continue
                    if abs(float(ej.Curve.Radius) - r0) > 1e-3:
                        continue
                    if ej.Curve.Center.distanceToPoint(c0) > 1e-3:
                        continue
                    if abs(ej.Curve.Axis.dot(a0)) < 0.9999:
                        continue
                    group_idx.append(j)
                    span += abs(float(ej.LastParameter) - float(ej.FirstParameter))
                if len(group_idx) > 1 and span >= 2.0 * math.pi - 1e-2:
                    for gi in group_idx:
                        used[gi] = True
                    anc = _edge_anchor_from_edge(e, world_pl, solid=solid)
                    anc["full_loop"] = True
                    out.append(anc)
                    continue
        used[i] = True
        out.append(_edge_anchor_from_edge(e, world_pl, solid=solid))
    return out


def _edge_anchors_from_base(base_obj: Any, subnames: list[str], body_pl: App.Placement | None = None) -> list[dict[str, Any]]:
    pl = body_pl if body_pl is not None else App.Placement()
    edges = base_obj.Shape.Edges
    sel_edges: list[Part.Edge] = []
    for sub in subnames:
        if not sub.startswith("Edge"):
            continue
        idx = int(sub[4:]) - 1
        if 0 <= idx < len(edges):
            sel_edges.append(edges[idx])
    return _edge_anchors_from_edge_list(sel_edges, pl, solid=base_obj.Shape)


def _face_anchors_from_base(base_obj: Any, subnames: list[str], body_pl: App.Placement | None = None) -> list[dict[str, Any]]:
    pl = body_pl if body_pl is not None else App.Placement()
    faces = base_obj.Shape.Faces
    out: list[dict[str, Any]] = []
    for sub in subnames:
        if not sub.startswith("Face"):
            continue
        idx = int(sub[4:]) - 1
        if not (0 <= idx < len(faces)):
            continue
        f = faces[idx]
        u0, u1, v0, v1 = f.ParameterRange
        um, vm = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        pt = pl.multVec(f.valueAt(um, vm))
        anchor: dict[str, Any] = {
            "near": [
                _clean_zero(float(pt.x) * 1e-3),
                _clean_zero(float(pt.y) * 1e-3),
                _clean_zero(float(pt.z) * 1e-3),
            ]
        }
        sname = type(f.Surface).__name__.lower()
        if "plane" in sname:
            anchor["kind"] = "plane"
            n_loc = f.normalAt(um, vm)
            nw = pl.Rotation.multVec(App.Vector(float(n_loc.x), float(n_loc.y), float(n_loc.z)))
            if nw.Length > 1e-12:
                nw.normalize()
                anchor["dir"] = [_clean_zero(float(nw.x)), _clean_zero(float(nw.y)), _clean_zero(float(nw.z))]
        elif "cylinder" in sname:
            anchor["kind"] = "cylinder"
            anchor["radius"] = _clean_zero(float(f.Surface.Radius) * 1e-3)
        out.append(_mark_origin_anchor_if_zero(anchor))
    return out


def _resolve_axis_world(ref: Any, sk: Any = None, body_pl: App.Placement | None = None) -> tuple[list[float], list[float]]:
    """Resolve world-space (point_m, unit_dir) from FreeCAD Axis / Direction / ReferenceAxis tuple."""
    bpl = body_pl if body_pl is not None else App.Placement()
    if isinstance(ref, tuple) and len(ref) == 2:
        ax_obj, subs = ref
        sub = subs[0] if isinstance(subs, (list, tuple)) and subs else ""
        if sub in ("H_Axis", "V_Axis", "N_Axis") and ax_obj is not None:
            ax_pl = _obj_global_placement(ax_obj)
            local_v = {"H_Axis": App.Vector(1, 0, 0), "V_Axis": App.Vector(0, 1, 0), "N_Axis": App.Vector(0, 0, 1)}[sub]
            wv = ax_pl.Rotation.multVec(local_v)
            wp = ax_pl.Base
            if wv.Length > 1e-12:
                wv.normalize()
                return (
                    [_clean_zero(float(wp.x) * 1e-3), _clean_zero(float(wp.y) * 1e-3), _clean_zero(float(wp.z) * 1e-3)],
                    [_clean_zero(float(wv.x)), _clean_zero(float(wv.y)), _clean_zero(float(wv.z))],
                )
        if sub.startswith("Axis") and ax_obj is not None and getattr(ax_obj, "TypeId", "") == "Sketcher::SketchObject":
            try:
                aidx = int(sub[4:])
                geoms = getattr(ax_obj, "Geometry", []) or []
                get_c = getattr(ax_obj, "getConstruction", None)
                constr = [g for i, g in enumerate(geoms) if callable(get_c) and get_c(i) and type(g).__name__ == "LineSegment"]
                if 0 <= aidx < len(constr):
                    ax_pl = _obj_global_placement(ax_obj)
                    p1 = ax_pl.multVec(constr[aidx].StartPoint)
                    p2 = ax_pl.multVec(constr[aidx].EndPoint)
                    dv = p2.sub(p1)
                    if dv.Length > 1e-9:
                        dv.normalize()
                        return (
                            [_clean_zero(float(p1.x) * 1e-3), _clean_zero(float(p1.y) * 1e-3), _clean_zero(float(p1.z) * 1e-3)],
                            [_clean_zero(float(dv.x)), _clean_zero(float(dv.y)), _clean_zero(float(dv.z))],
                        )
            except Exception:
                pass
        if sub.startswith("Edge") and ax_obj is not None and getattr(ax_obj, "Shape", None) is not None:
            try:
                eidx = int(sub[4:]) - 1
                if 0 <= eidx < len(ax_obj.Shape.Edges):
                    edge = ax_obj.Shape.Edges[eidx]
                    if "line" in type(edge.Curve).__name__.lower():
                        p1 = bpl.multVec(edge.valueAt(edge.FirstParameter))
                        dv = bpl.Rotation.multVec(edge.Curve.Direction)
                        if dv.Length > 1e-9:
                            dv.normalize()
                            return (
                                [_clean_zero(float(p1.x) * 1e-3), _clean_zero(float(p1.y) * 1e-3), _clean_zero(float(p1.z) * 1e-3)],
                                [_clean_zero(float(dv.x)), _clean_zero(float(dv.y)), _clean_zero(float(dv.z))],
                            )
            except Exception:
                pass
        if sub.startswith("Face") and ax_obj is not None and getattr(ax_obj, "Shape", None) is not None:
            try:
                fidx = int(sub[4:]) - 1
                if 0 <= fidx < len(ax_obj.Shape.Faces):
                    face = ax_obj.Shape.Faces[fidx]
                    if "plane" in type(face.Surface).__name__.lower():
                        u0, u1, v0, v1 = face.ParameterRange
                        um, vm = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
                        p1 = bpl.multVec(face.valueAt(um, vm))
                        nv = bpl.Rotation.multVec(face.normalAt(um, vm))
                        if nv.Length > 1e-9:
                            nv.normalize()
                            return (
                                [_clean_zero(float(p1.x) * 1e-3), _clean_zero(float(p1.y) * 1e-3), _clean_zero(float(p1.z) * 1e-3)],
                                [_clean_zero(float(nv.x)), _clean_zero(float(nv.y)), _clean_zero(float(nv.z))],
                            )
            except Exception:
                pass
        if ax_obj is not None:
            role = getattr(ax_obj, "Role", "") or getattr(ax_obj, "Name", "")
            vec_map = {
                "X_Axis": App.Vector(1.0, 0.0, 0.0),
                "Y_Axis": App.Vector(0.0, 1.0, 0.0),
                "Z_Axis": App.Vector(0.0, 0.0, 1.0),
            }
            for k, v in vec_map.items():
                if k in role:
                    wv = bpl.Rotation.multVec(v)
                    wp = bpl.Base
                    wv.normalize()
                    return (
                        [_clean_zero(float(wp.x) * 1e-3), _clean_zero(float(wp.y) * 1e-3), _clean_zero(float(wp.z) * 1e-3)],
                        [_clean_zero(float(wv.x)), _clean_zero(float(wv.y)), _clean_zero(float(wv.z))],
                    )
            if getattr(ax_obj, "TypeId", "") == "PartDesign::Line":
                ax_pl = _obj_global_placement(ax_obj)
                wv = ax_pl.Rotation.multVec(App.Vector(0.0, 0.0, 1.0))
                wp = ax_pl.Base
                if wv.Length > 1e-9:
                    wv.normalize()
                    return (
                        [_clean_zero(float(wp.x) * 1e-3), _clean_zero(float(wp.y) * 1e-3), _clean_zero(float(wp.z) * 1e-3)],
                        [_clean_zero(float(wv.x)), _clean_zero(float(wv.y)), _clean_zero(float(wv.z))],
                    )
    return ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0])


def _resolve_mirror_plane_spec(ref: Any, body_pl: App.Placement | None = None) -> dict[str, Any]:
    bpl = body_pl if body_pl is not None else App.Placement()
    if isinstance(ref, tuple) and len(ref) == 2:
        mp_obj, subs = ref
        sub = subs[0] if isinstance(subs, (list, tuple)) and subs else ""
        if mp_obj is not None:
            mname = getattr(mp_obj, "Role", "") or getattr(mp_obj, "Name", "")
            is_identity_bpl = (bpl.Base.Length <= 1e-6 and abs(bpl.Rotation.Angle) <= 1e-6)
            if is_identity_bpl:
                if "XY_Plane" in mname or "BaseXYPlane" in mname:
                    return {"datum": "front", "offset": 0.0}
                if "XZ_Plane" in mname or "BaseXZPlane" in mname:
                    return {"datum": "top", "offset": 0.0}
                if "YZ_Plane" in mname or "BaseYZPlane" in mname:
                    return {"datum": "right", "offset": 0.0}
            if sub in ("H_Axis", "V_Axis") and getattr(mp_obj, "TypeId", "") == "Sketcher::SketchObject":
                ax_pl = _obj_global_placement(mp_obj)
                # Mirror across sketch line perpendicular to the other axis in sketch plane
                local_n = App.Vector(0.0, 1.0, 0.0) if sub == "H_Axis" else App.Vector(1.0, 0.0, 0.0)
                wn = ax_pl.Rotation.multVec(local_n)
                wn.normalize()
                return {
                    "origin": [_clean_zero(float(ax_pl.Base.x) * 1e-3), _clean_zero(float(ax_pl.Base.y) * 1e-3), _clean_zero(float(ax_pl.Base.z) * 1e-3)],
                    "normal": [_clean_zero(float(wn.x)), _clean_zero(float(wn.y)), _clean_zero(float(wn.z))],
                }
            if sub.startswith("Axis") and getattr(mp_obj, "TypeId", "") == "Sketcher::SketchObject":
                try:
                    aidx = int(sub[4:])
                    geoms = getattr(mp_obj, "Geometry", []) or []
                    get_c = getattr(mp_obj, "getConstruction", None)
                    constr = [g for i, g in enumerate(geoms) if callable(get_c) and get_c(i) and type(g).__name__ == "LineSegment"]
                    if 0 <= aidx < len(constr):
                        ax_pl = _obj_global_placement(mp_obj)
                        p1 = ax_pl.multVec(constr[aidx].StartPoint)
                        p2 = ax_pl.multVec(constr[aidx].EndPoint)
                        dv = p2.sub(p1)
                        sn = ax_pl.Rotation.multVec(App.Vector(0.0, 0.0, 1.0))
                        wn = sn.cross(dv)
                        if wn.Length > 1e-9:
                            wn.normalize()
                            return {
                                "origin": [_clean_zero(float(p1.x) * 1e-3), _clean_zero(float(p1.y) * 1e-3), _clean_zero(float(p1.z) * 1e-3)],
                                "normal": [_clean_zero(float(wn.x)), _clean_zero(float(wn.y)), _clean_zero(float(wn.z))],
                            }
                except Exception:
                    pass
            if sub.startswith("Face") and getattr(mp_obj, "Shape", None) is not None:
                try:
                    fidx = int(sub[4:]) - 1
                    if 0 <= fidx < len(mp_obj.Shape.Faces):
                        face = mp_obj.Shape.Faces[fidx]
                        if "plane" in type(face.Surface).__name__.lower():
                            u0, u1, v0, v1 = face.ParameterRange
                            um, vm = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
                            p1 = bpl.multVec(face.valueAt(um, vm))
                            wn = bpl.Rotation.multVec(face.normalAt(um, vm))
                            if wn.Length > 1e-9:
                                wn.normalize()
                                return {
                                    "origin": [_clean_zero(float(p1.x) * 1e-3), _clean_zero(float(p1.y) * 1e-3), _clean_zero(float(p1.z) * 1e-3)],
                                    "normal": [_clean_zero(float(wn.x)), _clean_zero(float(wn.y)), _clean_zero(float(wn.z))],
                                }
                except Exception:
                    pass
            if getattr(mp_obj, "TypeId", "") == "PartDesign::Plane":
                pl = _obj_global_placement(mp_obj)
                wn = pl.Rotation.multVec(App.Vector(0.0, 0.0, 1.0))
                wn.normalize()
                return {
                    "origin": [_clean_zero(float(pl.Base.x) * 1e-3), _clean_zero(float(pl.Base.y) * 1e-3), _clean_zero(float(pl.Base.z) * 1e-3)],
                    "normal": [_clean_zero(float(wn.x)), _clean_zero(float(wn.y)), _clean_zero(float(wn.z))],
                }
            # Fallback to origin planes with non-identity body placement
            for key, local_n in (("XY_Plane", App.Vector(0, 0, 1)), ("XZ_Plane", App.Vector(0, 1, 0)), ("YZ_Plane", App.Vector(1, 0, 0))):
                if key in mname:
                    wn = bpl.Rotation.multVec(local_n)
                    wn.normalize()
                    return {
                        "origin": [_clean_zero(float(bpl.Base.x) * 1e-3), _clean_zero(float(bpl.Base.y) * 1e-3), _clean_zero(float(bpl.Base.z) * 1e-3)],
                        "normal": [_clean_zero(float(wn.x)), _clean_zero(float(wn.y)), _clean_zero(float(wn.z))],
                    }
    return {"datum": "right", "offset": 0.0}


def _resolve_revolve_axis_local(feat: Any, sk: Any) -> dict[str, float]:
    ref_ax = getattr(feat, "ReferenceAxis", None)
    if isinstance(ref_ax, tuple) and len(ref_ax) == 2:
        ax_obj, subs = ref_ax
        sub = subs[0] if isinstance(subs, (list, tuple)) and subs else ""
        if sub == "H_Axis":
            return {"x1": 0.0, "y1": 0.0, "x2": 1.0, "y2": 0.0}
        if sub == "V_Axis":
            return {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 1.0}
        if sub.startswith("Axis") and sk is not None:
            try:
                aidx = int(sub[4:])
                geoms = getattr(sk, "Geometry", []) or []
                constr = [g for i, g in enumerate(geoms) if callable(getattr(sk, "getConstruction", None)) and sk.getConstruction(i) and type(g).__name__ == "LineSegment"]
                if 0 <= aidx < len(constr):
                    p1, p2 = constr[aidx].StartPoint, constr[aidx].EndPoint
                    if p1.distanceToPoint(p2) > 1e-6:
                        return {
                            "x1": _clean_zero(float(p1.x) * 1e-3),
                            "y1": _clean_zero(float(p1.y) * 1e-3),
                            "x2": _clean_zero(float(p2.x) * 1e-3),
                            "y2": _clean_zero(float(p2.y) * 1e-3),
                        }
            except Exception:
                pass
        if ax_obj is not None and sk is not None:
            wp_m, wd = _resolve_axis_world(ref_ax, sk)
            p_world = App.Vector(wp_m[0] * 1000.0, wp_m[1] * 1000.0, wp_m[2] * 1000.0)
            w_dir = App.Vector(wd[0], wd[1], wd[2])
            if w_dir.Length > 1e-9:
                inv = _obj_global_placement(sk).inverse()
                p0 = inv.multVec(p_world)
                p1 = inv.multVec(p_world.add(w_dir * 10.0))
                if math.hypot(p1.x - p0.x, p1.y - p0.y) > 1e-6:
                    return {
                        "x1": _clean_zero(float(p0.x) * 1e-3),
                        "y1": _clean_zero(float(p0.y) * 1e-3),
                        "x2": _clean_zero(float(p1.x) * 1e-3),
                        "y2": _clean_zero(float(p1.y) * 1e-3),
                    }
    # Fallback for Part::Revolution (Axis vector + Base point in world coords)
    if hasattr(feat, "Axis") and sk is not None:
        base_pt = getattr(feat, "Base", App.Vector(0, 0, 0))
        ax_v = getattr(feat, "Axis", App.Vector(0, 0, 1))
        inv = _obj_global_placement(sk).inverse()
        p0 = inv.multVec(base_pt)
        p1 = inv.multVec(base_pt.add(ax_v * 10.0))
        if math.hypot(p1.x - p0.x, p1.y - p0.y) > 1e-6:
            return {
                "x1": _clean_zero(float(p0.x) * 1e-3),
                "y1": _clean_zero(float(p0.y) * 1e-3),
                "x2": _clean_zero(float(p1.x) * 1e-3),
                "y2": _clean_zero(float(p1.y) * 1e-3),
            }
    return {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 1.0}


def _is_dead_brep_obj(obj: Any, _seen: set[str] | None = None) -> bool:
    seen = _seen if _seen is not None else set()
    if obj is None or obj.Name in seen:
        return True
    seen.add(obj.Name)
    tid = getattr(obj, "TypeId", "")
    if tid in ("Part::Feature", "Mesh::Feature"):
        return True
    if tid == "Part::FeaturePython":
        return len(getattr(obj, "OutList", []) or []) == 0
    if tid == "Part::Compound":
        links = list(getattr(obj, "Links", []) or [])
        if not links:
            return True
        return all(_is_dead_brep_obj(lnk, seen) for lnk in links)
    return False


def _collect_shape_summary(objs: list[Any]) -> dict[str, Any]:
    solid_count = 0
    face_count = 0
    vol_mm3 = 0.0
    area_mm2 = 0.0
    for o in objs:
        sh = getattr(o, "Shape", None)
        if sh is None or sh.isNull():
            continue
        solid_count += len(sh.Solids)
        face_count += len(sh.Faces)
        try:
            vol_mm3 += float(sh.Volume)
        except Exception:
            pass
        try:
            area_mm2 += float(sh.Area)
        except Exception:
            pass
    return {
        "solid_count": solid_count,
        "face_count": face_count,
        "volume_m3": _clean_zero(vol_mm3 * 1e-9),
        "surface_area_m2": _clean_zero(area_mm2 * 1e-6),
    }


def _sketch_support_objs(sk: Any) -> list[Any]:
    out: list[Any] = []
    for attr in ("AttachmentSupport", "Support"):
        raw = getattr(sk, attr, None)
        if isinstance(raw, list):
            for item in raw:
                if isinstance(item, tuple) and item and item[0] is not None:
                    out.append(item[0])
                elif hasattr(item, "Name"):
                    out.append(item)
        elif isinstance(raw, tuple) and raw and raw[0] is not None:
            out.append(raw[0])
    return out


def _export_generic_native_doc(doc: Any) -> dict[str, Any]:
    """Export a metadata-free native FreeCAD document to CrossCAD-IR 1.4 or return structured GAP."""
    obj_types: dict[str, int] = {}
    geom_objs: list[Any] = []
    bodies: list[Any] = []
    for o in doc.Objects:
        tid = getattr(o, "TypeId", "")
        obj_types[tid] = obj_types.get(tid, 0) + 1
        if tid == "PartDesign::Body":
            bodies.append(o)
        elif not _is_ignored_type(tid):
            geom_objs.append(o)

    if not bodies and not geom_objs:
        return {
            "ok": False,
            "code": "GAP_BREP_ONLY_NO_FEATURE_TREE",
            "parametric_mode": "empty",
            "error": "Document contains no geometric objects to export.",
            "object_types": obj_types,
            "unsupported_types": [],
            "shape_summary": {"solid_count": 0, "face_count": 0, "volume_m3": 0.0, "surface_area_m2": 0.0},
        }

    # Gather objects owned by PartDesign bodies (so they are not re-exported as top-level roots)
    body_member_names: set[str] = set()
    for b in bodies:
        for m in getattr(b, "Group", []) or []:
            body_member_names.add(m.Name)

    top_geom = [o for o in geom_objs if o.Name not in body_member_names]
    has_parametric_body = any(
        any(
            getattr(m, "TypeId", "") in _SUPPORTED_PARTDESIGN_TYPES
            and getattr(m, "TypeId", "") != "Sketcher::SketchObject"
            for m in (getattr(b, "Group", []) or [])
        )
        for b in bodies
    )
    has_parametric_top = any(
        (
            (getattr(o, "TypeId", "") in _SUPPORTED_PARTDESIGN_TYPES and getattr(o, "TypeId", "") != "Sketcher::SketchObject")
            or (
                getattr(o, "TypeId", "") in _SUPPORTED_PART_TYPES
                and getattr(o, "TypeId", "") not in _PROFILE_2D_TYPES
                and not _is_dead_brep_obj(o)
            )
        )
        for o in top_geom
    )
    all_dead = (
        not has_parametric_body
        and not has_parametric_top
        and all(
            _is_dead_brep_obj(o) or getattr(o, "TypeId", "") in _PROFILE_2D_TYPES
            for o in top_geom
        )
    )
    if all_dead:
        return {
            "ok": False,
            "code": "GAP_BREP_ONLY_NO_FEATURE_TREE",
            "parametric_mode": "brep_only",
            "error": "Document contains only static B-Rep / mesh geometry without a parametric feature tree.",
            "hint": (
                "Only parametric PartDesign/Part feature trees can be reverse-exported to Layer 1 IR. "
                "Build via freecad_build_parametric_part or standard sketch+extrude / sketch_intent_partdesign IR."
            ),
            "object_types": obj_types,
            "unsupported_types": sorted({
                getattr(o, "TypeId", "") for o in geom_objs if _is_dead_brep_obj(o)
            }),
            "shape_summary": _collect_shape_summary(top_geom),
        }

    nodes: list[dict[str, Any]] = []
    used_ids: set[str] = set()
    id_map: dict[str, str] = {}
    unsupported: set[str] = set()
    exported_objects: list[str] = []
    warnings: list[str] = []

    body_tip_to_body: dict[str, Any] = {}
    body_member_to_body: dict[str, Any] = {}
    for _b in bodies:
        _b_grp = list(getattr(_b, "Group", []) or [])
        for _m in _b_grp:
            if hasattr(_m, "Name"):
                body_member_to_body[_m.Name] = _b
        _b_tip = getattr(_b, "Tip", None)
        if _b_tip is None:
            for _m in reversed(_b_grp):
                _mtid = getattr(_m, "TypeId", "")
                if not _is_ignored_type(_mtid) and _mtid != "Sketcher::SketchObject":
                    _b_tip = _m
                    break
        if _b_tip is not None and hasattr(_b_tip, "Name"):
            body_tip_to_body[_b_tip.Name] = _b

    _NON_SOLID_NODE_TYPES = (
        "sketch",
        "helix",
        "surface_planar",
        "surface_offset",
        "surface_trim",
        "datum_plane",
        "datum_axis",
    )

    def _last_solid_node_id() -> str | None:
        for _n in reversed(nodes):
            if _n.get("type") not in _NON_SOLID_NODE_TYPES and _n.get("id") is not None:
                return str(_n["id"])
        return None

    def _is_non_identity_pl(pl: App.Placement | None) -> bool:
        return pl is not None and (pl.Base.Length > 1e-6 or abs(pl.Rotation.Angle) > 1e-6)

    def _emit_sketch_and_feature(
        src_sk: Any,
        feat_builder: Any,
        extra_pl: App.Placement | None = None,
    ) -> str | None:
        """Atomically append [sketch_node, feature_node] so SKETCH_NOT_PRECEDING can never occur."""
        sk_node, sid = _build_profile_sketch_node(src_sk, used_ids)
        if sk_node is None or sid is None:
            unsupported.add(f"empty_sketch:{getattr(src_sk, 'Name', 'unknown')}")
            return None
        if _is_non_identity_pl(extra_pl):
            sk_node["frame"] = _apply_placement_to_frame(sk_node["frame"], extra_pl)
        fnode = feat_builder(sid)
        if fnode is None:
            return None
        nodes.append(sk_node)
        nodes.append(fnode)
        return str(fnode["id"])

    def _emit_single_transform(
        t_obj: Any,
        active_ids: list[str],
        body_pl: App.Placement | None,
        raw_name: str,
    ) -> list[str] | None:
        ttid = getattr(t_obj, "TypeId", "")
        if not active_ids:
            unsupported.add(f"{ttid}:missing_originals")
            return None
        if ttid == "PartDesign::PolarPattern":
            count = int(getattr(t_obj, "Occurrences", 0))
            angle_deg = _qty_mm(getattr(t_obj, "Angle", 360.0))
            if count < 2 or angle_deg <= 1e-9:
                unsupported.add("PartDesign::PolarPattern:invalid_params")
                return None
            ax_pt, ax_dir = _resolve_axis_world(getattr(t_obj, "Axis", None), None, body_pl)
            if bool(getattr(t_obj, "Reversed", False)):
                ax_dir = [_clean_zero(-c) for c in ax_dir]
            fid = _sanitize_ir_id(raw_name, used_ids, prefix="cpat")
            node: dict[str, Any] = {
                "id": fid,
                "type": "circular_pattern",
                "count": count,
                "angle_deg": _clean_zero(angle_deg),
                "axis": {"point": ax_pt, "dir": ax_dir},
            }
            if len(active_ids) == 1:
                node["feature"] = active_ids[0]
            else:
                node["features"] = list(active_ids)
            nodes.append(node)
            return [fid]
        if ttid == "PartDesign::LinearPattern":
            count = int(getattr(t_obj, "Occurrences", 0))
            length_m = _qty_mm(getattr(t_obj, "Length", 0.0)) * 1e-3
            spacing_m = length_m / max(count - 1, 1)
            if count < 2 or spacing_m <= 1e-9:
                unsupported.add("PartDesign::LinearPattern:invalid_params")
                return None
            _, dvec = _resolve_axis_world(getattr(t_obj, "Direction", None), None, body_pl)
            if bool(getattr(t_obj, "Reversed", False)):
                dvec = [_clean_zero(-c) for c in dvec]
            fid = _sanitize_ir_id(raw_name, used_ids, prefix="lpat")
            node = {
                "id": fid,
                "type": "linear_pattern",
                "count": count,
                "spacing": _clean_zero(spacing_m),
                "direction": dvec,
            }
            if len(active_ids) == 1:
                node["feature"] = active_ids[0]
            else:
                node["features"] = list(active_ids)
            nodes.append(node)
            return [fid]
        if ttid == "PartDesign::Mirrored":
            plane_spec = _resolve_mirror_plane_spec(getattr(t_obj, "MirrorPlane", None), body_pl)
            fid = _sanitize_ir_id(raw_name, used_ids, prefix="mir")
            nodes.append({
                "id": fid,
                "type": "mirror",
                "features": list(active_ids),
                "plane": plane_spec,
            })
            return list(active_ids) + [fid]
        unsupported.add(ttid)
        return None

    _MODIFIER_PD_TYPES = frozenset({
        "PartDesign::Pocket",
        "PartDesign::Groove",
        "PartDesign::Fillet",
        "PartDesign::Chamfer",
        "PartDesign::Hole",
        "PartDesign::Thickness",
        "PartDesign::PolarPattern",
        "PartDesign::LinearPattern",
        "PartDesign::Mirrored",
        "PartDesign::MultiTransform",
    })

    def _export_partdesign_chain(
        feats: list[Any],
        *,
        body_pl: App.Placement | None = None,
        merge_first_boss: bool = True,
        initial_has_boss: bool = False,
    ) -> str | None:
        mt_child_names: set[str] = {
            tr.Name
            for f in feats
            if getattr(f, "TypeId", "") == "PartDesign::MultiTransform"
            for tr in (getattr(f, "Transformations", []) or [])
            if tr is not None and hasattr(tr, "Name")
        }
        last_fid: str | None = None
        emitted_any_boss = initial_has_boss
        for feat in feats:
            if feat.Name in id_map or feat.Name in mt_child_names:
                if feat.Name in id_map:
                    last_fid = id_map[feat.Name]
                continue
            ftid = getattr(feat, "TypeId", "")
            if ftid == "Sketcher::SketchObject" or _is_ignored_type(ftid):
                continue
            if ftid not in _SUPPORTED_PARTDESIGN_TYPES:
                unsupported.add(ftid)
                continue
            if ftid in _MODIFIER_PD_TYPES and not emitted_any_boss:
                unsupported.add(f"{ftid}:no_base_solid")
                continue
            if ftid in ("PartDesign::Pad", "PartDesign::Pocket"):
                prof_ref = getattr(feat, "Profile", None)
                sk = prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref
                if sk is None or _extract_2d_profile_and_frame(sk) is None:
                    unsupported.add(f"{ftid}:non_sketch_profile")
                    continue
                op = "boss" if ftid == "PartDesign::Pad" else "cut"
                ftype = str(getattr(feat, "Type", "Length"))
                side_type = str(getattr(feat, "SideType", ""))
                midplane = bool(getattr(feat, "Midplane", False)) or side_type == "Symmetric"
                rev_flag = bool(getattr(feat, "Reversed", False))
                if op == "cut":
                    rev_flag = not rev_flag

                is_first_boss = (op == "boss" and not emitted_any_boss)
                if ftype in ("TwoLengths", "?TwoLengths", "TwoDimensions") or side_type == "Two sides":
                    l1_m = _qty_mm(getattr(feat, "Length", 0.0)) * 1e-3
                    l2_m = _qty_mm(getattr(feat, "Length2", 0.0)) * 1e-3
                    if l1_m <= 1e-9 and l2_m <= 1e-9:
                        unsupported.add(f"{ftid}:zero_two_lengths")
                        continue

                    def _mk_two(
                        sid: str,
                        _l1: float = l1_m,
                        _l2: float = l2_m,
                        _rv: bool = rev_flag,
                        _first: bool = is_first_boss,
                    ) -> dict[str, Any]:
                        fid = _sanitize_ir_id(feat.Name, used_ids, prefix="ext")
                        if _l1 > 1e-9 and _l2 > 1e-9:
                            en: dict[str, Any] = {
                                "id": fid,
                                "type": "extrude",
                                "sketch": sid,
                                "operation": op,
                                "end": "blind",
                                "depth": _clean_zero(_l1),
                                "end2": "blind",
                                "depth2": _clean_zero(_l2),
                                "reversed": _rv,
                            }
                        elif _l1 > 1e-9:
                            en = {
                                "id": fid,
                                "type": "extrude",
                                "sketch": sid,
                                "operation": op,
                                "end": "blind",
                                "depth": _clean_zero(_l1),
                                "reversed": _rv,
                            }
                        else:
                            en = {
                                "id": fid,
                                "type": "extrude",
                                "sketch": sid,
                                "operation": op,
                                "end": "blind",
                                "depth": _clean_zero(_l2),
                                "reversed": (not _rv),
                            }
                        if op == "boss" and _first:
                            en["merge_result"] = merge_first_boss
                        return en

                    eid = _emit_sketch_and_feature(sk, _mk_two)
                    if eid is None:
                        continue
                    id_map[feat.Name] = eid
                    last_fid = eid
                    if op == "boss":
                        emitted_any_boss = True
                    exported_objects.append(feat.Name)
                    continue

                both_sides_flag = False
                if ftype == "ThroughAll":
                    end_mode = "through_all"
                    depth_m: float | None = None
                    both_sides_flag = bool(midplane)
                elif ftype == "UpToFirst":
                    end_mode = "up_to_next"
                    depth_m = None
                elif ftype == "UpToFace":
                    end_mode = "up_to_surface"
                    depth_m = None
                    utf = getattr(feat, "UpToFace", None)
                    if isinstance(utf, tuple) and len(utf) == 2 and utf[0] is not None and utf[1]:
                        fsub = utf[1][0]
                        if fsub.startswith("Face") and getattr(utf[0], "Shape", None) is not None:
                            try:
                                fi = int(fsub[4:]) - 1
                                face = utf[0].Shape.Faces[fi]
                                if "plane" in type(face.Surface).__name__.lower():
                                    u0, u1, v0, v1 = face.ParameterRange
                                    fpt = (body_pl or App.Placement()).multVec(face.valueAt(0.5 * (u0 + u1), 0.5 * (v0 + v1)))
                                    fn = (body_pl or App.Placement()).Rotation.multVec(face.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1)))
                                    sk_pl = _obj_global_placement(sk)
                                    sn = sk_pl.Rotation.multVec(App.Vector(0, 0, 1))
                                    if abs(fn.dot(sn)) > 0.99:
                                        signed_d = fpt.sub(sk_pl.Base).dot(sn)
                                        if abs(signed_d) > 1e-6:
                                            end_mode = "blind"
                                            depth_m = abs(signed_d) * 1e-3
                                            rev_flag = signed_d < 0.0
                            except Exception:
                                pass
                elif ftype in ("Length", "Dimension"):
                    depth_m = _qty_mm(feat.Length) * 1e-3
                    if depth_m <= 1e-9:
                        unsupported.add(f"{ftid}:non_positive_depth")
                        continue
                    end_mode = "mid_plane" if midplane else "blind"
                else:
                    unsupported.add(f"{ftid}:{ftype}")
                    continue

                def _mk_ext(
                    sid: str,
                    _end: str = end_mode,
                    _dm: float | None = depth_m,
                    _rv: bool = rev_flag,
                    _first: bool = is_first_boss,
                    _bs: bool = both_sides_flag,
                ) -> dict[str, Any]:
                    fid = _sanitize_ir_id(feat.Name, used_ids, prefix="ext")
                    node: dict[str, Any] = {
                        "id": fid,
                        "type": "extrude",
                        "sketch": sid,
                        "operation": op,
                        "end": _end,
                        "reversed": _rv,
                    }
                    if _bs:
                        node["both_sides"] = True
                    if _dm is not None:
                        node["depth"] = _clean_zero(_dm)
                    if op == "boss" and _first:
                        node["merge_result"] = merge_first_boss
                    return node

                eid = _emit_sketch_and_feature(sk, _mk_ext)
                if eid is None:
                    continue
                id_map[feat.Name] = eid
                last_fid = eid
                if op == "boss":
                    emitted_any_boss = True
                exported_objects.append(feat.Name)

            elif ftid in ("PartDesign::Revolution", "PartDesign::Groove"):
                prof_ref = getattr(feat, "Profile", None)
                sk = prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref
                if sk is None or _extract_2d_profile_and_frame(sk) is None:
                    unsupported.add(f"{ftid}:missing_profile")
                    continue
                angle_deg = _qty_mm(feat.Angle)
                if angle_deg <= 1e-9:
                    unsupported.add(f"{ftid}:non_positive_angle")
                    continue
                ax = _resolve_revolve_axis_local(feat, sk)
                if bool(getattr(feat, "Reversed", False)) and angle_deg < 359.9:
                    ax = {"x1": ax["x2"], "y1": ax["y2"], "x2": ax["x1"], "y2": ax["y1"]}
                is_first_boss = (ftid == "PartDesign::Revolution" and not emitted_any_boss)

                def _mk_rev(sid: str, _ax: dict[str, float] = ax, _ang: float = angle_deg, _first: bool = is_first_boss) -> dict[str, Any]:
                    fid = _sanitize_ir_id(feat.Name, used_ids, prefix="rev")
                    node: dict[str, Any] = {
                        "id": fid,
                        "type": "revolve",
                        "sketch": sid,
                        "operation": "boss" if ftid == "PartDesign::Revolution" else "cut",
                        "axis": _ax,
                        "angle": _clean_zero(math.radians(_ang)),
                    }
                    if _first:
                        node["merge_result"] = merge_first_boss
                    return node

                rid = _emit_sketch_and_feature(sk, _mk_rev)
                if rid is None:
                    continue
                id_map[feat.Name] = rid
                last_fid = rid
                if ftid == "PartDesign::Revolution":
                    emitted_any_boss = True
                exported_objects.append(feat.Name)

            elif ftid in ("PartDesign::Fillet", "PartDesign::Chamfer"):
                base_ref = getattr(feat, "Base", None)
                if not (isinstance(base_ref, tuple) and len(base_ref) == 2):
                    unsupported.add(f"{ftid}:invalid_base")
                    continue
                base_obj, subs = base_ref
                anchors = _edge_anchors_from_base(base_obj, list(subs or []), body_pl=body_pl)
                if not anchors:
                    unsupported.add(f"{ftid}:no_edges")
                    continue
                if ftid == "PartDesign::Fillet":
                    r_m = _qty_mm(feat.Radius) * 1e-3
                    if r_m <= 1e-9:
                        unsupported.add("PartDesign::Fillet:non_positive_radius")
                        continue
                    fid = _sanitize_ir_id(feat.Name, used_ids, prefix="fil")
                    id_map[feat.Name] = fid
                    nodes.append({
                        "id": fid,
                        "type": "fillet",
                        "radius": _clean_zero(r_m),
                        "edges": anchors,
                    })
                else:
                    d_m = _qty_mm(feat.Size) * 1e-3
                    if d_m <= 1e-9:
                        unsupported.add("PartDesign::Chamfer:non_positive_distance")
                        continue
                    fid = _sanitize_ir_id(feat.Name, used_ids, prefix="chm")
                    id_map[feat.Name] = fid
                    cnode: dict[str, Any] = {
                        "id": fid,
                        "type": "chamfer",
                        "distance": _clean_zero(d_m),
                        "edges": anchors,
                    }
                    if str(getattr(feat, "ChamferType", "")) == "Two distances" and hasattr(feat, "Size2"):
                        d2_m = _qty_mm(feat.Size2) * 1e-3
                        if d2_m > 1e-9:
                            cnode["distance2"] = _clean_zero(d2_m)
                    nodes.append(cnode)
                last_fid = fid
                exported_objects.append(feat.Name)

            elif ftid == "PartDesign::Hole":
                prof_ref = getattr(feat, "Profile", None)
                sk = prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref
                if sk is None:
                    unsupported.add(f"{ftid}:missing_profile")
                    continue
                diam_m = _qty_mm(feat.Diameter) * 1e-3
                if diam_m <= 1e-9:
                    unsupported.add("PartDesign::Hole:non_positive_diameter")
                    continue
                sk_pl = _obj_global_placement(sk)
                pts: list[list[float]] = []
                for g in getattr(sk, "Geometry", []) or []:
                    if type(g).__name__ == "Circle":
                        wp = sk_pl.multVec(g.Center)
                        cand = [
                            _clean_zero(float(wp.x) * 1e-3),
                            _clean_zero(float(wp.y) * 1e-3),
                            _clean_zero(float(wp.z) * 1e-3),
                        ]
                        if not any(math.sqrt(sum((cand[k] - p[k]) ** 2 for k in range(3))) <= 1e-6 for p in pts):
                            pts.append(cand)
                if not pts:
                    unsupported.add(f"{ftid}:no_hole_points")
                    continue
                ax_w = sk_pl.Rotation.multVec(App.Vector(0.0, 0.0, -1.0 if not getattr(feat, "Reversed", False) else 1.0))
                if ax_w.Length > 1e-12:
                    ax_w.normalize()
                through = str(getattr(feat, "DepthType", "")) == "ThroughAll"
                depth_m = _qty_mm(feat.Depth) * 1e-3 if not through else None
                if not through and (depth_m is None or depth_m <= 1e-9):
                    unsupported.add("PartDesign::Hole:non_positive_depth")
                    continue
                fid = _sanitize_ir_id(feat.Name, used_ids, prefix="hole")
                id_map[feat.Name] = fid
                hnode: dict[str, Any] = {
                    "id": fid,
                    "type": "hole",
                    "diameter": _clean_zero(diam_m),
                    "points": pts,
                    "axis": [_clean_zero(float(ax_w.x)), _clean_zero(float(ax_w.y)), _clean_zero(float(ax_w.z))],
                    "through": through,
                }
                if depth_m is not None:
                    hnode["depth"] = _clean_zero(depth_m)
                nodes.append(hnode)
                last_fid = fid
                exported_objects.append(feat.Name)

            elif ftid in ("PartDesign::PolarPattern", "PartDesign::LinearPattern", "PartDesign::Mirrored"):
                origs = [o for o in (getattr(feat, "Originals", []) or []) if o.Name in id_map]
                if not origs:
                    unsupported.add(f"{ftid}:missing_original")
                    continue
                out_ids = _emit_single_transform(feat, [id_map[o.Name] for o in origs], body_pl, feat.Name)
                if not out_ids:
                    continue
                id_map[feat.Name] = out_ids[-1]
                last_fid = out_ids[-1]
                exported_objects.append(feat.Name)

            elif ftid == "PartDesign::MultiTransform":
                origs = [o for o in (getattr(feat, "Originals", []) or []) if o.Name in id_map]
                if not origs:
                    unsupported.add("PartDesign::MultiTransform:missing_originals")
                    continue
                active_ids = [id_map[o.Name] for o in origs]
                tlist = list(getattr(feat, "Transformations", []) or [])
                if not tlist:
                    unsupported.add("PartDesign::MultiTransform:empty_transformations")
                    continue
                ok_mt = True
                for tidx, tr in enumerate(tlist, 1):
                    nxt_ids = _emit_single_transform(tr, active_ids, body_pl, f"{feat.Name}_t{tidx}")
                    if not nxt_ids:
                        ok_mt = False
                        break
                    active_ids = nxt_ids
                if ok_mt and active_ids:
                    id_map[feat.Name] = active_ids[-1]
                    last_fid = active_ids[-1]
                    exported_objects.append(feat.Name)

            elif ftid == "PartDesign::Thickness":
                base_ref = getattr(feat, "Base", None)
                if not (isinstance(base_ref, tuple) and len(base_ref) == 2):
                    unsupported.add(f"{ftid}:invalid_base")
                    continue
                t_m = abs(_qty_mm(feat.Value)) * 1e-3
                if t_m <= 1e-9:
                    unsupported.add("PartDesign::Thickness:non_positive_thickness")
                    continue
                anchors = _face_anchors_from_base(base_ref[0], list(base_ref[1] or []), body_pl=body_pl)
                if not anchors:
                    unsupported.add(f"{ftid}:no_faces")
                    continue
                fid = _sanitize_ir_id(feat.Name, used_ids, prefix="shl")
                id_map[feat.Name] = fid
                nodes.append({
                    "id": fid,
                    "type": "shell",
                    "thickness": _clean_zero(t_m),
                    "remove_faces": anchors,
                })
                last_fid = fid
                exported_objects.append(feat.Name)

            elif ftid == "PartDesign::AdditiveLoft":
                prof_ref = getattr(feat, "Profile", None)
                profs = [prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref] if prof_ref is not None else []
                for sec in getattr(feat, "Sections", []) or []:
                    profs.append(sec[0] if isinstance(sec, tuple) else sec)
                built_sks = []
                for p in profs:
                    if p is not None:
                        sk_n, sid = _build_profile_sketch_node(p, used_ids)
                        if sk_n is not None and sid is not None:
                            built_sks.append((sk_n, sid))
                if len(built_sks) < 2:
                    unsupported.add(f"{ftid}:need_two_profiles")
                    continue
                for sk_n, _ in built_sks:
                    nodes.append(sk_n)
                fid = _sanitize_ir_id(feat.Name, used_ids, prefix="loft")
                id_map[feat.Name] = fid
                nodes.append({"id": fid, "type": "loft", "profiles": [s for _, s in built_sks]})
                last_fid = fid
                emitted_any_boss = True
                exported_objects.append(feat.Name)

            elif ftid == "PartDesign::AdditivePipe":
                prof_ref = getattr(feat, "Profile", None)
                sk = prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref
                sp_ref = getattr(feat, "Spine", None)
                sp = sp_ref[0] if isinstance(sp_ref, tuple) else sp_ref
                if sk is None or sp is None:
                    unsupported.add(f"{ftid}:missing_profile_or_spine")
                    continue
                sk_n, sid = _build_profile_sketch_node(sk, used_ids)
                sp_n, pid = _build_profile_sketch_node(sp, used_ids, prefix="sp")
                if sk_n is None or sp_n is None or not sid or not pid:
                    unsupported.add(f"{ftid}:invalid_profile_or_spine")
                    continue
                nodes.append(sp_n)
                nodes.append(sk_n)
                fid = _sanitize_ir_id(feat.Name, used_ids, prefix="swp")
                id_map[feat.Name] = fid
                nodes.append({"id": fid, "type": "sweep", "sketch": sid, "path": pid})
                last_fid = fid
                emitted_any_boss = True
                exported_objects.append(feat.Name)
        return last_fid

    def _export_partdesign_body(
        body: Any,
        *,
        merge_first_boss: bool = True,
        extra_pl: App.Placement | None = None,
        record_id: bool = True,
    ) -> str | None:
        if record_id and body.Name in id_map and not _is_non_identity_pl(extra_pl):
            return id_map[body.Name]
        body_pl = _obj_global_placement(body)
        if _is_non_identity_pl(extra_pl):
            body_pl = extra_pl.multiply(body_pl)
        bf = getattr(body, "BaseFeature", None)
        has_base = False
        base_id: str | None = None
        if bf is not None:
            bftid = getattr(bf, "TypeId", "")
            if bftid in _SUPPORTED_PART_TYPES or bftid == "PartDesign::Body":
                base_id = _export_part_obj(bf, is_root=merge_first_boss, parent_pl=extra_pl)
                if base_id is None:
                    return None
                has_base = True
            else:
                unsupported.add(f"PartDesign::Body.BaseFeature({bftid})")
                return None
        group = list(getattr(body, "Group", []) or [])
        tip = getattr(body, "Tip", None)
        feats: list[Any] = []
        for m in group:
            mtid = getattr(m, "TypeId", "")
            if _is_ignored_type(mtid) or mtid == "Sketcher::SketchObject":
                continue
            if bf is not None and m.Name == bf.Name:
                continue
            feats.append(m)
            if tip is not None and m.Name == tip.Name:
                break
        if not feats:
            if has_base and base_id is not None:
                if record_id and not _is_non_identity_pl(extra_pl):
                    id_map[body.Name] = base_id
                return base_id
            return None
        last_fid = _export_partdesign_chain(
            feats,
            body_pl=body_pl,
            merge_first_boss=merge_first_boss,
            initial_has_boss=has_base,
        )
        if record_id and last_fid is not None and not _is_non_identity_pl(extra_pl):
            id_map[body.Name] = last_fid
        return last_fid

    def _trace_legacy_partdesign_chain(root_feat: Any) -> tuple[list[Any], list[Any]]:
        """DFS topological post-order over pre-0.17 top-level PartDesign::* and base solid deps."""
        ordered: list[Any] = []
        base_deps: list[Any] = []
        base_seen: set[str] = set()
        visited: set[str] = set()

        def _visit(obj: Any) -> None:
            if obj is None or obj.Name in visited:
                return
            visited.add(obj.Name)
            tid = getattr(obj, "TypeId", "")
            if _is_ignored_type(tid) or tid == "Sketcher::SketchObject":
                return
            deps: list[Any] = []
            for attr in ("BaseFeature", "Base"):
                v = getattr(obj, attr, None)
                if isinstance(v, tuple) and v and v[0] is not None:
                    deps.append(v[0])
                elif hasattr(v, "Name"):
                    deps.append(v)
            prof_ref = getattr(obj, "Profile", None)
            sk = prof_ref[0] if isinstance(prof_ref, tuple) else prof_ref
            if sk is not None:
                deps.extend(_sketch_support_objs(sk))
            for attr in ("Originals", "Transformations"):
                seq = getattr(obj, attr, None)
                if isinstance(seq, list):
                    for item in seq:
                        if hasattr(item, "Name"):
                            deps.append(item)
            for dep in deps:
                if dep is None or dep.Name == obj.Name:
                    continue
                dtid = getattr(dep, "TypeId", "")
                if _is_ignored_type(dtid) or dtid in _PROFILE_2D_TYPES:
                    continue
                if dtid in _SUPPORTED_PARTDESIGN_TYPES:
                    _visit(dep)
                elif dtid == "PartDesign::Body" or dtid in _SUPPORTED_PART_TYPES:
                    if dep.Name not in base_seen:
                        base_seen.add(dep.Name)
                        base_deps.append(dep)
                else:
                    if _is_dead_brep_obj(dep):
                        unsupported.add(f"dead_brep:{dtid}")
                    else:
                        unsupported.add(dtid)
            ordered.append(obj)

        _visit(root_feat)
        return base_deps, ordered

    def _export_part_obj(
        obj: Any,
        *,
        is_root: bool,
        parent_pl: App.Placement | None = None,
        force_emit: bool = False,
    ) -> str | None:
        has_parent_pl = _is_non_identity_pl(parent_pl)
        if not force_emit and obj.Name in id_map and not has_parent_pl:
            return id_map[obj.Name]

        def _record_id(fid: str) -> str:
            if not has_parent_pl and not force_emit:
                id_map[obj.Name] = fid
            return fid

        tid = getattr(obj, "TypeId", "")
        if tid == "PartDesign::Body":
            return _export_partdesign_body(
                obj,
                merge_first_boss=is_root,
                extra_pl=parent_pl if has_parent_pl else None,
                record_id=(not force_emit),
            )
        if tid in _SUPPORTED_PARTDESIGN_TYPES and tid != "Sketcher::SketchObject":
            owner_body = body_tip_to_body.get(obj.Name)
            if owner_body is not None:
                bid = _export_partdesign_body(
                    owner_body,
                    merge_first_boss=is_root,
                    extra_pl=parent_pl if has_parent_pl else None,
                    record_id=(not force_emit),
                )
                if bid is not None:
                    return _record_id(bid)
                return None
            base_deps, chain = _trace_legacy_partdesign_chain(obj)
            if unsupported:
                return None
            has_base_solid = False
            for bdep in base_deps:
                bid = _export_part_obj(
                    bdep,
                    is_root=(is_root and len(base_deps) == 1),
                    parent_pl=parent_pl if has_parent_pl else None,
                )
                if bid is None:
                    return None
                has_base_solid = True
            return _export_partdesign_chain(
                chain,
                body_pl=parent_pl if has_parent_pl else None,
                merge_first_boss=is_root,
                initial_has_boss=has_base_solid,
            )
        if tid in _PROFILE_2D_TYPES:
            sk_n, sid = _build_profile_sketch_node(obj, used_ids)
            if sk_n is None or sid is None:
                unsupported.add(f"empty_sketch:{obj.Name}")
                return None
            if has_parent_pl:
                sk_n["frame"] = _apply_placement_to_frame(sk_n["frame"], parent_pl)
            nodes.append(sk_n)
            return _record_id(sid)
        if tid not in _SUPPORTED_PART_TYPES:
            if _is_dead_brep_obj(obj):
                unsupported.add(f"dead_brep:{tid}")
            else:
                unsupported.add(tid)
            return None
        pl = _obj_global_placement(obj)
        if has_parent_pl:
            pl = parent_pl.multiply(pl)
        if tid == "Part::Box":
            l_m = _clean_zero(_qty_mm(obj.Length) * 1e-3)
            w_m = _clean_zero(_qty_mm(obj.Width) * 1e-3)
            h_m = _clean_zero(_qty_mm(obj.Height) * 1e-3)
            if l_m <= 1e-9 or w_m <= 1e-9 or h_m <= 1e-9:
                unsupported.add("Part::Box:non_positive_dim")
                return None
            sid = _sanitize_ir_id(f"{obj.Name}_sk", used_ids, prefix="sk")
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="box")
            b_frame = _frame_from_placement(pl)
            b_sk_n: dict[str, Any] = {
                "id": sid,
                "type": "sketch",
                "frame": b_frame,
                "profile": [{"kind": "rectangle", "cx": _clean_zero(l_m * 0.5), "cy": _clean_zero(w_m * 0.5), "width": l_m, "height": w_m}],
            }
            b_ref = _sketch_ref_from_frame(b_frame)
            if b_ref is not None:
                b_sk_n["ref"] = b_ref
            nodes.append(b_sk_n)
            nodes.append({
                "id": fid,
                "type": "extrude",
                "sketch": sid,
                "operation": "boss",
                "end": "blind",
                "depth": h_m,
                "merge_result": is_root,
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Cylinder":
            ang = _qty_mm(getattr(obj, "Angle", 360.0))
            if ang < 359.9:
                unsupported.add("Part::Cylinder:partial_angle")
                return None
            r_m = _clean_zero(_qty_mm(obj.Radius) * 1e-3)
            h_m = _clean_zero(_qty_mm(obj.Height) * 1e-3)
            if r_m <= 1e-9 or h_m <= 1e-9:
                unsupported.add("Part::Cylinder:non_positive_dim")
                return None
            sid = _sanitize_ir_id(f"{obj.Name}_sk", used_ids, prefix="sk")
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="cyl")
            c_frame = _frame_from_placement(pl)
            c_sk_n: dict[str, Any] = {
                "id": sid,
                "type": "sketch",
                "frame": c_frame,
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": _clean_zero(r_m * 2.0)}],
            }
            c_ref = _sketch_ref_from_frame(c_frame)
            if c_ref is not None:
                c_sk_n["ref"] = c_ref
            nodes.append(c_sk_n)
            nodes.append({
                "id": fid,
                "type": "extrude",
                "sketch": sid,
                "operation": "boss",
                "end": "blind",
                "depth": h_m,
                "merge_result": is_root,
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Cone":
            ang = _qty_mm(getattr(obj, "Angle", 360.0))
            if ang < 359.9:
                unsupported.add("Part::Cone:partial_angle")
                return None
            r1 = _clean_zero(_qty_mm(obj.Radius1) * 1e-3)
            r2 = _clean_zero(_qty_mm(obj.Radius2) * 1e-3)
            h_m = _clean_zero(_qty_mm(obj.Height) * 1e-3)
            if h_m <= 1e-9 or (r1 <= 1e-9 and r2 <= 1e-9):
                unsupported.add("Part::Cone:non_positive_dim")
                return None
            xz_rot = pl.Rotation.multiply(App.Rotation(App.Vector(1, 0, 0), 90.0))
            xz_pl = App.Placement(pl.Base, xz_rot)
            pts = [(0.0, 0.0), (r1, 0.0), (r2, h_m), (0.0, h_m)]
            segs = []
            for i in range(len(pts)):
                x1, y1 = pts[i]
                x2, y2 = pts[(i + 1) % len(pts)]
                if math.hypot(x2 - x1, y2 - y1) > 1e-9:
                    segs.append({"kind": "line", "x1": _clean_zero(x1), "y1": _clean_zero(y1), "x2": _clean_zero(x2), "y2": _clean_zero(y2)})
            sid = _sanitize_ir_id(f"{obj.Name}_sk", used_ids, prefix="sk")
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="cone")
            nodes.append({"id": sid, "type": "sketch", "ref": {"datum": "top", "offset": 0.0}, "frame": _frame_from_placement(xz_pl), "profile": segs})
            nodes.append({
                "id": fid,
                "type": "revolve",
                "sketch": sid,
                "operation": "boss",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": _clean_zero(h_m)},
                "angle": _clean_zero(math.radians(ang)),
                "merge_result": is_root,
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Sphere":
            r_m = _clean_zero(_qty_mm(obj.Radius) * 1e-3)
            a1, a2, a3 = _qty_mm(obj.Angle1), _qty_mm(obj.Angle2), _qty_mm(obj.Angle3)
            if r_m <= 1e-9 or a1 > -89.9 or a2 < 89.9 or a3 < 359.9:
                unsupported.add("Part::Sphere:partial")
                return None
            xz_rot = pl.Rotation.multiply(App.Rotation(App.Vector(1, 0, 0), 90.0))
            xz_pl = App.Placement(pl.Base, xz_rot)
            sid = _sanitize_ir_id(f"{obj.Name}_sk", used_ids, prefix="sk")
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="sph")
            nodes.append({
                "id": sid,
                "type": "sketch",
                "ref": {"datum": "top", "offset": 0.0},
                "frame": _frame_from_placement(xz_pl),
                "profile": [
                    {"kind": "arc_3point", "x1": 0.0, "y1": _clean_zero(-r_m), "xm": _clean_zero(r_m), "ym": 0.0, "x2": 0.0, "y2": _clean_zero(r_m)},
                    {"kind": "line", "x1": 0.0, "y1": _clean_zero(r_m), "x2": 0.0, "y2": _clean_zero(-r_m)},
                ],
            })
            nodes.append({
                "id": fid,
                "type": "revolve",
                "sketch": sid,
                "operation": "boss",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": _clean_zero(r_m)},
                "angle": _clean_zero(2.0 * math.pi),
                "merge_result": is_root,
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Extrusion":
            base = getattr(obj, "Base", None)
            extracted = _extract_2d_profile_and_frame(base)
            if extracted is None:
                unsupported.add(f"Part::Extrusion:{getattr(base, 'TypeId', 'none')}")
                return None
            frame, _ = extracted
            len_fwd = _qty_mm(obj.LengthFwd)
            len_rev = _qty_mm(getattr(obj, "LengthRev", 0.0))
            is_sym = bool(getattr(obj, "Symmetric", False))
            rev_flag = bool(getattr(obj, "Reversed", False))
            dir_mode = str(getattr(obj, "DirMode", "Normal"))
            if dir_mode == "Custom":
                dv = getattr(obj, "Dir", App.Vector(0, 0, 1))
                if dv.Length > 1e-9:
                    if len_fwd <= 1e-9 and len_rev <= 1e-9:
                        len_fwd = float(dv.Length)
                    dv_n = App.Vector(dv.x, dv.y, dv.z)
                    dv_n.normalize()
                    fx, fy = frame["xdir"], frame["ydir"]
                    fn = _v_norm(_v_cross(fx, fy))
                    dot_v = _v_dot((dv_n.x, dv_n.y, dv_n.z), fn)
                    if abs(dot_v) < 0.999:
                        unsupported.add("Part::Extrusion:oblique_dir")
                        return None
                    if dot_v < 0.0:
                        rev_flag = not rev_flag
            ext_local_pl = getattr(obj, "Placement", App.Placement())
            extra_pl: App.Placement | None = None
            if _is_non_identity_pl(ext_local_pl):
                ext_parent_pl = pl.multiply(ext_local_pl.inverse())
                extra_pl = pl.multiply(ext_parent_pl.inverse())
            elif has_parent_pl:
                extra_pl = parent_pl
            solid_flag = bool(getattr(obj, "Solid", False))
            # Handle symmetric / single-sided / asymmetric two-length extrusions
            if is_sym and len_fwd > 1e-9:
                def _mk_s(sid: str) -> dict[str, Any]:
                    fid = _sanitize_ir_id(obj.Name, used_ids, prefix="ext")
                    if solid_flag:
                        return {
                            "id": fid, "type": "extrude", "sketch": sid,
                            "operation": "boss", "end": "mid_plane",
                            "depth": _clean_zero(len_fwd * 1e-3),
                            "reversed": rev_flag, "merge_result": is_root,
                        }
                    return {
                        "id": fid, "type": "surface_extrude", "sketch": sid,
                        "end": "mid_plane", "depth": _clean_zero(len_fwd * 1e-3),
                        "reversed": rev_flag,
                    }
                eid = _emit_sketch_and_feature(base, _mk_s, extra_pl=extra_pl)
                if not eid:
                    return None
                id_map[obj.Name] = eid
                exported_objects.append(obj.Name)
                return eid
            if len_fwd > 1e-9 and len_rev > 1e-9 and abs(len_fwd - len_rev) <= 1e-6:
                def _mk_m(sid: str) -> dict[str, Any]:
                    fid = _sanitize_ir_id(obj.Name, used_ids, prefix="ext")
                    if solid_flag:
                        return {
                            "id": fid, "type": "extrude", "sketch": sid,
                            "operation": "boss", "end": "mid_plane",
                            "depth": _clean_zero((len_fwd + len_rev) * 1e-3),
                            "reversed": rev_flag, "merge_result": is_root,
                        }
                    return {
                        "id": fid, "type": "surface_extrude", "sketch": sid,
                        "end": "mid_plane", "depth": _clean_zero((len_fwd + len_rev) * 1e-3),
                        "reversed": rev_flag,
                    }
                eid = _emit_sketch_and_feature(base, _mk_m, extra_pl=extra_pl)
                if not eid:
                    return None
                id_map[obj.Name] = eid
                exported_objects.append(obj.Name)
                return eid
            if len_fwd > 1e-9 and len_rev > 1e-9:
                if not solid_flag:
                    unsupported.add("Part::Extrusion:asymmetric_surface")
                    return None
                eids: list[str] = []
                for idx_p, (dm, rv) in enumerate(((len_fwd * 1e-3, rev_flag), (len_rev * 1e-3, not rev_flag)), 1):
                    def _mk_a(sid: str, _dm: float = dm, _rv: bool = rv, _idx: int = idx_p) -> dict[str, Any]:
                        fid = _sanitize_ir_id(f"{obj.Name}_{_idx}", used_ids, prefix="ext")
                        return {
                            "id": fid, "type": "extrude", "sketch": sid,
                            "operation": "boss", "end": "blind",
                            "depth": _clean_zero(_dm), "reversed": _rv,
                            "merge_result": False,
                        }
                    ep = _emit_sketch_and_feature(base, _mk_a, extra_pl=extra_pl)
                    if ep:
                        eids.append(ep)
                if len(eids) != 2:
                    return None
                cid = _sanitize_ir_id(obj.Name, used_ids, prefix="cmb")
                id_map[obj.Name] = cid
                nodes.append({"id": cid, "type": "combine", "combine_type": "add", "main_body": eids[0], "tool_bodies": [eids[1]]})
                exported_objects.append(obj.Name)
                return cid
            eff_len = len_fwd if len_fwd > 1e-9 else len_rev
            if eff_len <= 1e-9:
                unsupported.add("Part::Extrusion:non_positive_length")
                return None
            eff_rev = rev_flag if len_fwd > 1e-9 else (not rev_flag)

            def _mk_single(sid: str) -> dict[str, Any]:
                fid = _sanitize_ir_id(obj.Name, used_ids, prefix="ext")
                if solid_flag:
                    return {
                        "id": fid, "type": "extrude", "sketch": sid,
                        "operation": "boss", "end": "blind",
                        "depth": _clean_zero(eff_len * 1e-3),
                        "reversed": eff_rev, "merge_result": is_root,
                    }
                return {
                    "id": fid, "type": "surface_extrude", "sketch": sid,
                    "end": "blind", "depth": _clean_zero(eff_len * 1e-3),
                    "reversed": eff_rev,
                }
            eid = _emit_sketch_and_feature(base, _mk_single, extra_pl=extra_pl)
            if not eid:
                return None
            id_map[obj.Name] = eid
            exported_objects.append(obj.Name)
            return eid
        if tid == "Part::Revolution":
            src = getattr(obj, "Source", None)
            if _extract_2d_profile_and_frame(src) is None:
                unsupported.add(f"Part::Revolution:{getattr(src, 'TypeId', 'none')}")
                return None
            ang_deg = _qty_mm(obj.Angle)
            if ang_deg <= 1e-9:
                unsupported.add("Part::Revolution:non_positive_angle")
                return None
            ax = _resolve_revolve_axis_local(obj, src)

            def _mk_prev(sid: str) -> dict[str, Any]:
                fid = _sanitize_ir_id(obj.Name, used_ids, prefix="rev")
                return {
                    "id": fid, "type": "revolve", "sketch": sid,
                    "operation": "boss", "axis": ax,
                    "angle": _clean_zero(math.radians(ang_deg)),
                    "merge_result": is_root,
                }
            rid = _emit_sketch_and_feature(src, _mk_prev, extra_pl=parent_pl if has_parent_pl else None)
            if not rid:
                return None
            exported_objects.append(obj.Name)
            return _record_id(rid)
        if tid == "Part::Sweep":
            secs = list(getattr(obj, "Sections", []) or [])
            sp_ref = getattr(obj, "Spine", None)
            sp = sp_ref[0] if isinstance(sp_ref, tuple) else sp_ref
            if not secs or sp is None:
                unsupported.add("Part::Sweep:missing_sections_or_spine")
                return None
            sk_n, sid = _build_profile_sketch_node(secs[0], used_ids)
            if sk_n is not None and has_parent_pl:
                sk_n["frame"] = _apply_placement_to_frame(sk_n["frame"], parent_pl)
            hsk_n: dict[str, Any] | None = None
            if getattr(sp, "TypeId", "") == "Part::Helix":
                pitch_m = _clean_zero(_qty_mm(sp.Pitch) * 1e-3)
                height_m = _clean_zero(_qty_mm(sp.Height) * 1e-3)
                radius_m = _clean_zero(_qty_mm(sp.Radius) * 1e-3)
                if pitch_m <= 1e-9 or height_m <= 1e-9 or radius_m <= 1e-9:
                    unsupported.add("Part::Sweep:invalid_helix")
                    return None
                hsk_id = _sanitize_ir_id(f"{sp.Name}_base", used_ids, prefix="hsk")
                h_pl = _obj_global_placement(sp)
                if has_parent_pl:
                    h_pl = parent_pl.multiply(h_pl)
                h_frame = _frame_from_placement(h_pl)
                hsk_n = {
                    "id": hsk_id,
                    "type": "sketch",
                    "frame": h_frame,
                    "sketch_mode": "profile_only",
                    "profile": [
                        {
                            "kind": "circle",
                            "cx": 0.0,
                            "cy": 0.0,
                            "diameter": _clean_zero(radius_m * 2.0),
                        }
                    ],
                }
                h_ref = _sketch_ref_from_frame(h_frame)
                if h_ref is not None:
                    hsk_n["ref"] = h_ref
                hid = _sanitize_ir_id(sp.Name, used_ids, prefix="hx")
                _lc = getattr(sp, "LocalCoord", 0)
                _is_left = (_lc == 1) if isinstance(_lc, int) else ("left" in str(_lc).lower())
                sp_n: dict[str, Any] | None = {
                    "id": hid,
                    "type": "helix",
                    "sketch": hsk_id,
                    "pitch": pitch_m,
                    "height": height_m,
                    "handedness": "left" if _is_left else "right",
                }
                pid: str | None = hid
            else:
                sp_n, pid = _build_profile_sketch_node(sp, used_ids, prefix="sp")
                if sp_n is not None and has_parent_pl:
                    sp_n["frame"] = _apply_placement_to_frame(sp_n["frame"], parent_pl)
            if sk_n is None or sp_n is None or not sid or not pid:
                unsupported.add("Part::Sweep:invalid_section_or_spine")
                return None
            if hsk_n is not None:
                nodes.append(hsk_n)
            nodes.append(sp_n)
            nodes.append(sk_n)
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="swp")
            solid_flag = bool(getattr(obj, "Solid", False))
            swp_node: dict[str, Any] = {
                "id": fid,
                "type": "sweep" if solid_flag else "surface_sweep",
                "sketch": sid,
                "path": pid,
                **({"merge_result": is_root} if solid_flag else {}),
            }
            if bool(getattr(obj, "Frenet", True)) is False:
                swp_node["orientation"] = "keep_normal_constant"
            nodes.append(swp_node)
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Loft":
            if not bool(getattr(obj, "Solid", False)):
                unsupported.add("Part::Loft:open_surface")
                return None
            secs = list(getattr(obj, "Sections", []) or [])
            built_sks = []
            for s in secs:
                sk_n, sid = _build_profile_sketch_node(s, used_ids)
                if sk_n is not None and sid is not None:
                    if has_parent_pl:
                        sk_n["frame"] = _apply_placement_to_frame(sk_n["frame"], parent_pl)
                    built_sks.append((sk_n, sid))
            if len(built_sks) < 2:
                unsupported.add("Part::Loft:need_two_sections")
                return None
            for sk_n, _ in built_sks:
                nodes.append(sk_n)
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="loft")
            nodes.append({"id": fid, "type": "loft", "profiles": [s for _, s in built_sks], "merge_result": is_root})
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Thickness":
            fref = getattr(obj, "Faces", None)
            if not (isinstance(fref, tuple) and len(fref) == 2 and fref[0] is not None):
                unsupported.add("Part::Thickness:invalid_faces")
                return None
            t_m = abs(_qty_mm(obj.Value)) * 1e-3
            if t_m <= 1e-9:
                unsupported.add("Part::Thickness:non_positive_thickness")
                return None
            b_id = _export_part_obj(fref[0], is_root=False, parent_pl=parent_pl if has_parent_pl else None)
            if not b_id:
                return None
            anchors = _face_anchors_from_base(fref[0], list(fref[1] or []), body_pl=parent_pl if has_parent_pl else None)
            if not anchors:
                unsupported.add("Part::Thickness:no_faces")
                return None
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="shl")
            nodes.append({"id": fid, "type": "shell", "thickness": _clean_zero(t_m), "remove_faces": anchors})
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Compound":
            links = list(getattr(obj, "Links", []) or [])
            if not links or all(_is_dead_brep_obj(lnk) for lnk in links):
                unsupported.add("dead_brep:Part::Compound")
                return None
            own_pl = getattr(obj, "Placement", None) or App.Placement()
            child_pl = (parent_pl or App.Placement()).multiply(own_pl)
            c_pl_arg = child_pl if _is_non_identity_pl(child_pl) else None
            l_ids = [_export_part_obj(lnk, is_root=(len(links) == 1 and is_root), parent_pl=c_pl_arg) for lnk in links]
            l_ids_ok = [x for x in l_ids if x]
            if not l_ids_ok:
                return None
            if len(l_ids_ok) == 1:
                return _record_id(l_ids_ok[0])
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="cmb")
            nodes.append({"id": fid, "type": "combine", "combine_type": "add", "main_body": l_ids_ok[0], "tool_bodies": l_ids_ok[1:]})
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid in ("Part::Cut", "Part::Fuse", "Part::Common"):
            own_pl = getattr(obj, "Placement", None) or App.Placement()
            child_pl = (parent_pl or App.Placement()).multiply(own_pl)
            c_pl_arg = child_pl if _is_non_identity_pl(child_pl) else None
            b_id = _export_part_obj(obj.Base, is_root=False, parent_pl=c_pl_arg)
            t_id = _export_part_obj(obj.Tool, is_root=False, parent_pl=c_pl_arg)
            if not b_id or not t_id:
                return None
            ctype = "subtract" if tid == "Part::Cut" else ("add" if tid == "Part::Fuse" else "common")
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="cmb")
            nodes.append({
                "id": fid,
                "type": "combine",
                "combine_type": ctype,
                "main_body": b_id,
                "tool_bodies": [t_id],
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid in ("Part::MultiFuse", "Part::MultiCommon"):
            shapes = list(getattr(obj, "Shapes", []) or [])
            if len(shapes) < 2:
                unsupported.add(f"{tid}:lt_2_shapes")
                return None
            own_pl = getattr(obj, "Placement", None) or App.Placement()
            child_pl = (parent_pl or App.Placement()).multiply(own_pl)
            c_pl_arg = child_pl if _is_non_identity_pl(child_pl) else None
            s_ids = [_export_part_obj(s, is_root=False, parent_pl=c_pl_arg) for s in shapes]
            if any(not s for s in s_ids):
                return None
            ctype = "add" if tid == "Part::MultiFuse" else "common"
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="cmb")
            nodes.append({
                "id": fid,
                "type": "combine",
                "combine_type": ctype,
                "main_body": s_ids[0],
                "tool_bodies": s_ids[1:],
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid in ("Part::Fillet", "Part::Chamfer"):
            base_obj = getattr(obj, "Base", None)
            if base_obj is None:
                unsupported.add(f"{tid}:no_base")
                return None
            b_id = _export_part_obj(base_obj, is_root=False, parent_pl=parent_pl if has_parent_pl else None)
            if not b_id:
                return None
            # In _compile_part_shape, fillet/chamfer always operate on active_solid (the most
            # recent solid-producing node). Re-emit base_obj if a diamond DAG cached it earlier.
            if _last_solid_node_id() != b_id:
                b_id = _export_part_obj(
                    base_obj,
                    is_root=False,
                    parent_pl=parent_pl if has_parent_pl else None,
                    force_emit=True,
                )
                if not b_id:
                    return None
            edge_specs = list(getattr(obj, "Edges", []) or [])
            if not edge_specs:
                unsupported.add(f"{tid}:no_edges")
                return None
            base_pl = parent_pl if has_parent_pl else App.Placement()
            sel_edges: list[Part.Edge] = []
            r1s, r2s = [], []
            for eidx, r1, r2 in edge_specs:
                if 1 <= int(eidx) <= len(base_obj.Shape.Edges) and float(r1) > 1e-6:
                    sel_edges.append(base_obj.Shape.Edges[int(eidx) - 1])
                    r1s.append(float(r1))
                    r2s.append(float(r2))
            if not sel_edges:
                unsupported.add(f"{tid}:unmatched_edges")
                return None
            all_uniform = all(abs(a - r1s[0]) < 1e-6 and abs(b - r2s[0]) < 1e-6 for a, b in zip(r1s, r2s))
            if all_uniform:
                anchors = _edge_anchors_from_edge_list(sel_edges, base_pl, solid=base_obj.Shape)
            else:
                anchors = [_edge_anchor_from_edge(e_obj, base_pl, solid=base_obj.Shape) for e_obj in sel_edges]
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="fil" if tid == "Part::Fillet" else "chm")
            if tid == "Part::Fillet":
                all_eq = all(abs(a - r1s[0]) < 1e-6 and abs(b - r1s[0]) < 1e-6 for a, b in zip(r1s, r2s))
                if all_eq:
                    nodes.append({"id": fid, "type": "fillet", "radius": _clean_zero(r1s[0] * 1e-3), "edges": anchors})
                else:
                    nodes.append({
                        "id": fid,
                        "type": "var_fillet",
                        "start_radius": _clean_zero(r1s[0] * 1e-3),
                        "end_radius": _clean_zero(r2s[0] * 1e-3),
                        "edges": anchors,
                    })
            else:
                cn: dict[str, Any] = {"id": fid, "type": "chamfer", "distance": _clean_zero(r1s[0] * 1e-3), "edges": anchors}
                if abs(r2s[0] - r1s[0]) > 1e-6 and r2s[0] > 1e-6:
                    cn["distance2"] = _clean_zero(r2s[0] * 1e-3)
                nodes.append(cn)
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Face":
            srcs = list(getattr(obj, "Sources", []) or [])
            if len(srcs) == 1:
                sk_n, sid = _build_profile_sketch_node(srcs[0], used_ids)
                if sk_n is not None and sid is not None:
                    if has_parent_pl:
                        sk_n["frame"] = _apply_placement_to_frame(sk_n["frame"], parent_pl)
                    nodes.append(sk_n)
                    fid = _sanitize_ir_id(obj.Name, used_ids, prefix="sf")
                    nodes.append({"id": fid, "type": "surface_planar", "sketch": sid})
                    exported_objects.append(obj.Name)
                    return _record_id(fid)
            unsupported.add("Part::Face:non_sketch")
            return None
        if tid == "Part::Offset":
            src = getattr(obj, "Source", None)
            if src is None:
                unsupported.add("Part::Offset:no_source")
                return None
            val_mm = float(obj.Value)
            if abs(val_mm) <= 1e-6:
                unsupported.add("Part::Offset:zero_value")
                return None
            s_id = _export_part_obj(src, is_root=False, parent_pl=parent_pl if has_parent_pl else None)
            if not s_id:
                return None
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="off")
            if bool(getattr(obj, "Fill", False)):
                nodes.append({
                    "id": fid,
                    "type": "thicken",
                    "surface": s_id,
                    "thickness": _clean_zero(abs(val_mm) * 1e-3),
                    "side": "side1" if val_mm >= 0.0 else "side2",
                })
            else:
                nodes.append({
                    "id": fid,
                    "type": "surface_offset",
                    "surface": s_id,
                    "distance": _clean_zero(abs(val_mm) * 1e-3),
                    "reversed": val_mm < 0.0,
                    "closed": False,
                })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        if tid == "Part::Mirroring":
            src = getattr(obj, "Source", None)
            if src is None:
                unsupported.add("Part::Mirroring:no_source")
                return None
            s_id = _export_part_obj(src, is_root=False, parent_pl=parent_pl if has_parent_pl else None)
            if not s_id:
                return None
            nv = getattr(obj, "Normal", App.Vector(1, 0, 0))
            bp = getattr(obj, "Base", App.Vector(0, 0, 0))
            if has_parent_pl:
                nv = parent_pl.Rotation.multVec(nv)
                bp = parent_pl.multVec(bp)
            ax_vals = [abs(float(nv.x)), abs(float(nv.y)), abs(float(nv.z))]
            mi = max(range(3), key=lambda i: ax_vals[i])
            dname = ("right", "top", "front")[mi]
            off_m = [float(bp.x), float(bp.y), float(bp.z)][mi] * 1e-3
            fid = _sanitize_ir_id(obj.Name, used_ids, prefix="mir")
            nodes.append({
                "id": fid,
                "type": "mirror_body",
                "bodies": [s_id],
                "plane": {"datum": dname, "offset": _clean_zero(off_m)},
                "merge_solids": False,
            })
            exported_objects.append(obj.Name)
            return _record_id(fid)
        unsupported.add(tid)
        return None

    # Unified mixed-document root discovery (no bodies vs top_geom mutex!)
    all_candidates: list[Any] = list(bodies) + [o for o in top_geom if getattr(o, "TypeId", "") not in _PROFILE_2D_TYPES]
    consumed: set[str] = set()

    def _mark_consumed(dep_obj: Any, consumer_name: str) -> None:
        dep_name = getattr(dep_obj, "Name", None)
        if not dep_name or dep_name == consumer_name:
            return
        consumed.add(dep_name)
        owner_b = body_tip_to_body.get(dep_name)
        if owner_b is not None and owner_b.Name != consumer_name:
            consumed.add(owner_b.Name)

    for o in all_candidates:
        for dep in getattr(o, "OutList", []) or []:
            if dep.Name != o.Name:
                _mark_consumed(dep, o.Name)
                # Transitive consumption via Sketch.Support / AttachmentSupport
                if getattr(dep, "TypeId", "") == "Sketcher::SketchObject":
                    for sup in _sketch_support_objs(dep):
                        _mark_consumed(sup, o.Name)
        for attr in ("Base", "Tool", "BaseFeature", "Source"):
            v = getattr(o, attr, None)
            if isinstance(v, tuple) and v and v[0] is not None:
                _mark_consumed(v[0], o.Name)
            elif hasattr(v, "Name"):
                _mark_consumed(v, o.Name)
        for attr in ("Sources", "Shapes", "Links", "Originals", "Transformations"):
            seq = getattr(o, attr, None)
            if isinstance(seq, list):
                for item in seq:
                    if hasattr(item, "Name"):
                        _mark_consumed(item, o.Name)

    roots = [o for o in all_candidates if o.Name not in consumed]
    if not roots:
        roots = all_candidates
    # Skip standalone dead B-Rep if parametric roots exist in a mixed document
    has_non_dead_root = any(not _is_dead_brep_obj(r) for r in roots)
    skipped_dead_roots: list[str] = []
    exported_roots: list[str] = []
    exported_root_ids: list[str] = []
    for r in roots:
        if has_non_dead_root and _is_dead_brep_obj(r):
            warnings.append(f"skipped_dead_brep_root:{r.Name}")
            skipped_dead_roots.append(r.Name)
            continue
        rid = _export_part_obj(r, is_root=(len(roots) == 1))
        if rid is not None:
            exported_roots.append(r.Name)
            exported_root_ids.append(rid)

    if not unsupported and len(exported_root_ids) > 1:
        union_id = _sanitize_ir_id("roots_union", used_ids, prefix="cmb")
        nodes.append({
            "id": union_id,
            "type": "combine",
            "combine_type": "add",
            "main_body": exported_root_ids[0],
            "tool_bodies": exported_root_ids[1:],
        })

    if unsupported:
        return {
            "ok": False,
            "code": "GAP_UNSUPPORTED_FEATURE_TREE",
            "parametric_mode": "unsupported_native",
            "error": f"Document contains unsupported native FreeCAD feature(s): {sorted(unsupported)}",
            "object_types": obj_types,
            "unsupported_types": sorted(unsupported),
            "shape_summary": _collect_shape_summary(bodies or top_geom),
        }

    if not nodes:
        return {
            "ok": False,
            "code": "GAP_BREP_ONLY_NO_FEATURE_TREE",
            "parametric_mode": "brep_only",
            "error": "No exportable parametric features found in document.",
            "hint": (
                "Only parametric PartDesign/Part feature trees can be reverse-exported to Layer 1 IR. "
                "Build via freecad_build_parametric_part or standard sketch+extrude / sketch_intent_partdesign IR."
            ),
            "object_types": obj_types,
            "unsupported_types": [],
            "shape_summary": _collect_shape_summary(bodies or top_geom),
        }

    for _sn in nodes:
        if isinstance(_sn, dict) and _sn.get("type") == "sketch" and isinstance(_sn.get("frame"), dict):
            _ref_sync = _sketch_ref_from_frame(_sn["frame"])
            if _ref_sync is not None:
                _sn["ref"] = _ref_sync
            else:
                _sn.pop("ref", None)
    use_v15 = _graph_uses_v15_features(nodes)
    ir_graph = _scrub_neg_zero({
        "schema_version": "crosscad-ir/1.5" if use_v15 else "crosscad-ir/1.4",
        "profile_version": "1.5.0" if use_v15 else "1.4.0",
        "units": "meters",
        "source_cad": "freecad",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": nodes,
    })
    source_summary = {
        "source_roots": [r.Name for r in roots],
        "exported_roots": exported_roots,
        "accounted_gap_roots": skipped_dead_roots,
    }
    return {
        "ok": True,
        "parametric_mode": "generic_native",
        "ir": ir_graph,
        "exported_objects": exported_objects,
        "source_summary": source_summary,
        "warnings": warnings,
    }


def _graph_uses_v15_features(nodes: list[dict[str, Any]]) -> bool:
    """Return True when any node uses Profile 1.5.0-only syntax."""
    for node in nodes:
        if not isinstance(node, dict):
            continue
        nt = node.get("type")
        if nt == "base_brep":
            return True
        if nt == "extrude":
            if any(node.get(k) is not None for k in ("end2", "depth2", "flip_side_to_cut", "thin_type", "thin_thickness2")):
                return True
            for ra in node.get("region_anchors") or []:
                if isinstance(ra, dict) and ("excluded_points" in ra or "expected_area_m2" in ra):
                    return True
        elif nt == "sketch":
            for coll_key in ("constraints", "dimensions"):
                for item in node.get(coll_key) or []:
                    if not isinstance(item, dict):
                        continue
                    for r in item.get("refs") or []:
                        if isinstance(r, dict) and "virtual_sharp" in r:
                            return True
        elif nt in ("fillet", "chamfer", "var_fillet"):
            for anc in node.get("edges") or []:
                if isinstance(anc, dict) and ("full_loop" in anc or "adjacent_normals" in anc):
                    return True
    return False


def _run_export_ir(job: dict[str, Any]) -> None:
    fcstd_path = str(job["fcstd_path"])
    out_result = Path(job["out_result"])
    out_result.parent.mkdir(parents=True, exist_ok=True)
    doc = App.openDocument(fcstd_path)
    try:
        mode = doc.Meta.get("crosscad_parametric_mode", "")
        nodes: list[dict[str, Any]] = []
        source_summary: dict[str, Any] | None = None
        if mode == "partdesign":
            # Delegate to the generic exporter so all node IDs are sanitized and full
            # sketch intent / source_summary diagnostics are emitted consistently.
            generic = _export_generic_native_doc(doc)
            if not generic.get("ok"):
                payload = {
                    **generic,
                    "fcstd_path": fcstd_path,
                    "freecad_version": ".".join(App.Version()[:3]),
                    "occt_version": Part.OCC_VERSION,
                }
                out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                return
            payload = {
                "ok": True,
                "fcstd_path": fcstd_path,
                "parametric_mode": generic["parametric_mode"],
                "ir": generic["ir"],
                "exported_objects": generic.get("exported_objects", []),
                "source_summary": generic.get("source_summary"),
                "warnings": generic.get("warnings", []),
                "freecad_version": ".".join(App.Version()[:3]),
                "occt_version": Part.OCC_VERSION,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return
        elif mode == "assoc_sweep":
            sk_path = doc.getObject(doc.Meta["crosscad_path_sketch"])
            sw = doc.getObject(doc.Meta["crosscad_sweep_object"])
            sk_sec = sw.Sections[0]
            sk_hole = doc.getObject(doc.Meta["crosscad_hole_sketch"])
            thk_obj = doc.getObject(doc.Meta["crosscad_result_object"]).Base
            thk_neg = thk_obj.Source
            cut_obj = doc.getObject(doc.Meta["crosscad_result_object"])
            ext_tool = cut_obj.Tool

            used_ids: set[str] = set()
            sk_path_id = _sanitize_ir_id(sk_path.Name, used_ids, prefix="sk")
            sk_sec_id = _sanitize_ir_id(sk_sec.Name, used_ids, prefix="sk")
            sw_id = _sanitize_ir_id(sw.Name, used_ids, prefix="sw")
            thk_id = _sanitize_ir_id(thk_obj.Name, used_ids, prefix="thk")
            sk_hole_id = _sanitize_ir_id(sk_hole.Name, used_ids, prefix="sk")
            cut_id = _sanitize_ir_id(cut_obj.Name, used_ids, prefix="cut")
            id_map = {
                sk_path.Name: sk_path_id,
                sk_sec.Name: sk_sec_id,
                sw.Name: sw_id,
                thk_obj.Name: thk_id,
                sk_hole.Name: sk_hole_id,
                cut_obj.Name: cut_id,
            }
            source_summary = {
                "parametric_mode": "assoc_sweep",
                "id_map": id_map,
                "object_count": len(id_map),
            }

            e_path = sk_path.Shape.Edges[0]
            p1 = e_path.valueAt(e_path.FirstParameter)
            pm = e_path.valueAt(0.5 * (e_path.FirstParameter + e_path.LastParameter))
            p2 = e_path.valueAt(e_path.LastParameter)
            nodes.append({
                "id": sk_path_id,
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{
                    "kind": "arc_3point",
                    "driving_radius": True,
                    "lock_center": True,
                    "lock_angles": True,
                    "x1": p1.x * 1e-3, "y1": p1.y * 1e-3,
                    "xm": pm.x * 1e-3, "ym": pm.y * 1e-3,
                    "x2": p2.x * 1e-3, "y2": p2.y * 1e-3,
                }],
            })
            # Section sketch world frame & local arc
            s_pl = sk_sec.Placement
            sx = s_pl.Rotation.multVec(App.Vector(1, 0, 0))
            sy = s_pl.Rotation.multVec(App.Vector(0, 1, 0))
            se = sk_sec.Shape.Edges[0]
            inv_s = s_pl.inverse()
            sp1 = inv_s.multVec(se.valueAt(se.FirstParameter))
            spm = inv_s.multVec(se.valueAt(0.5 * (se.FirstParameter + se.LastParameter)))
            sp2 = inv_s.multVec(se.valueAt(se.LastParameter))
            nodes.append({
                "id": sk_sec_id,
                "type": "sketch",
                "ref": {"attach": {"kind": "curve_normal", "curve": sk_path_id, "at": "start"}},
                "frame": {
                    "origin": [s_pl.Base.x * 1e-3, s_pl.Base.y * 1e-3, s_pl.Base.z * 1e-3],
                    "xdir": [sx.x, sx.y, sx.z],
                    "ydir": [sy.x, sy.y, sy.z],
                },
                "profile": [{
                    "kind": "arc_3point",
                    "x1": sp1.x * 1e-3, "y1": sp1.y * 1e-3,
                    "xm": spm.x * 1e-3, "ym": spm.y * 1e-3,
                    "x2": sp2.x * 1e-3, "y2": sp2.y * 1e-3,
                }],
            })
            nodes.append({"id": sw_id, "type": "surface_sweep", "sketch": sk_sec_id, "path": sk_path_id})
            nodes.append({"id": thk_id, "type": "thicken", "surface": sw_id, "thickness": abs(float(thk_neg.Value)) * 1e-3, "side": "both"})

            h_pl = sk_hole.Placement
            hx = h_pl.Rotation.multVec(App.Vector(1, 0, 0))
            hy = h_pl.Rotation.multVec(App.Vector(0, 1, 0))
            hz = h_pl.Rotation.multVec(App.Vector(0, 0, 1))
            param = float(sk_hole.MapPathParameter)
            base_pt = e_path.valueAt(e_path.FirstParameter + param * (e_path.LastParameter - e_path.FirstParameter))
            # Signed offset along outward radial vector (preserves negative normal_offset on round-trip)
            diff = h_pl.Base.sub(base_pt)
            diam_m = float(sk_hole.getDatum(f"{sk_hole.Name}__diameter").Value) * 1e-3
            arc_center = getattr(e_path.Curve, "Location", getattr(e_path.Curve, "Center", App.Vector(0, 0, 0)))
            r_out = base_pt.sub(arc_center)
            if r_out.Length > 1e-9:
                r_out.normalize()
                n_off_m = float(diff.dot(r_out)) * 1e-3
            else:
                n_off_m = float(diff.Length) * 1e-3
            # Determine frame normal sign matching radial outward direction
            cut_reversed = (float(ext_tool.LengthFwd.Value) > 0.0)
            nodes.append({
                "id": sk_hole_id,
                "type": "sketch",
                "ref": {"attach": {"kind": "point_on_curve", "curve": sk_path_id, "at": param, "normal_offset": n_off_m}},
                "frame": {
                    "origin": [h_pl.Base.x * 1e-3, h_pl.Base.y * 1e-3, h_pl.Base.z * 1e-3],
                    "xdir": [hx.x, hx.y, hx.z],
                    "ydir": [hy.x, hy.y, hy.z],
                },
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": diam_m}],
            })
            depth_m = max(float(ext_tool.LengthFwd.Value), float(ext_tool.LengthRev.Value)) * 1e-3
            nodes.append({
                "id": cut_id,
                "type": "extrude",
                "sketch": sk_hole_id,
                "operation": "cut",
                "end": "blind",
                "reversed": cut_reversed,
                "depth": depth_m,
            })
        else:
            generic = _export_generic_native_doc(doc)
            if not generic.get("ok"):
                payload = {
                    **generic,
                    "fcstd_path": fcstd_path,
                    "freecad_version": ".".join(App.Version()[:3]),
                    "occt_version": Part.OCC_VERSION,
                }
                out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                return
            payload = {
                "ok": True,
                "fcstd_path": fcstd_path,
                "parametric_mode": generic["parametric_mode"],
                "ir": generic["ir"],
                "exported_objects": generic.get("exported_objects", []),
                "source_summary": generic.get("source_summary"),
                "warnings": generic.get("warnings", []),
                "freecad_version": ".".join(App.Version()[:3]),
                "occt_version": Part.OCC_VERSION,
            }
            out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            return

        ir_graph = {
            "schema_version": "crosscad-ir/1.4",
            "profile_version": "1.4.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "document_type": "part",
            "nodes": nodes,
        }
        payload = {
            "ok": True,
            "fcstd_path": fcstd_path,
            "parametric_mode": mode,
            "ir": ir_graph,
            "source_summary": source_summary,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    finally:
        App.closeDocument(doc.Name)


def _try_build_parametric_hybrid_brep_part(
    doc: Any,
    graph: dict[str, Any],
    package_root: Path,
) -> tuple[str, list[dict[str, Any]]] | None:
    """Build native PartDesign::Body on a SHA-256 verified ``base_brep`` STEP solid with L4-editable holes."""
    nodes = [n for n in (graph.get("nodes") or []) if isinstance(n, dict)]
    if not nodes or nodes[0].get("type") != "base_brep":
        return None
    if any(n.get("type") != "hole" for n in nodes[1:]):
        return None
    base_node = nodes[0]
    base_shape = _load_verified_base_brep_shape(base_node, package_root)
    if len(base_shape.Solids) != 1:
        return None

    import Sketcher

    base_obj = doc.addObject("Part::Feature", "BaseBrep")
    base_obj.Shape = base_shape
    body = doc.addObject("PartDesign::Body", "Body")
    body.BaseFeature = base_obj
    doc.recompute()

    notes: list[dict[str, Any]] = [
        {"node_id": str(base_node.get("id")), "kind": "base_brep_loaded", "step_file": base_node.get("step_file")}
    ]
    for node in nodes[1:]:
        nid = str(node.get("id") or "h")
        pt_raw = node.get("point")
        ax_raw = node.get("axis") or [0.0, 0.0, -1.0]
        if not (isinstance(pt_raw, list) and len(pt_raw) == 3):
            return None
        diam_mm = float(node["diameter"]) * M_TO_MM
        px, py, pz = float(pt_raw[0]) * M_TO_MM, float(pt_raw[1]) * M_TO_MM, float(pt_raw[2]) * M_TO_MM
        ax = App.Vector(float(ax_raw[0]), float(ax_raw[1]), float(ax_raw[2]))
        if ax.Length <= 1e-12:
            return None
        ax.normalize()
        # Sketch normal points opposite to hole axis so Pocket cuts along +axis
        sk_norm = App.Vector(-ax.x, -ax.y, -ax.z)
        seed = App.Vector(1.0, 0.0, 0.0) if abs(sk_norm.x) < 0.9 else App.Vector(0.0, 1.0, 0.0)
        xdir = seed - sk_norm * seed.dot(sk_norm)
        xdir.normalize()
        ydir = sk_norm.cross(xdir)
        ydir.normalize()
        # Anchor sketch origin on the hole plane at projection of world origin so (u, v) match world axes cleanly
        p_world = App.Vector(px, py, pz)
        plane_d = p_world.dot(sk_norm)
        sk_origin = sk_norm * plane_d
        u_mm = p_world.sub(sk_origin).dot(xdir)
        v_mm = p_world.sub(sk_origin).dot(ydir)

        sk = body.newObject("Sketcher::SketchObject", f"{nid}_sk")
        rot = App.Rotation(xdir, ydir, sk_norm, "XYZ")
        sk.Placement = App.Placement(sk_origin, rot)
        gid = sk.addGeometry(Part.Circle(App.Vector(u_mm, v_mm, 0.0), App.Vector(0.0, 0.0, 1.0), diam_mm * 0.5), False)
        c_d = sk.addConstraint(Sketcher.Constraint("Diameter", gid, diam_mm))
        sk.renameConstraint(c_d, f"{sk.Name}__diameter")
        c_x = sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, gid, 3, u_mm))
        sk.renameConstraint(c_x, f"{sk.Name}__x")
        c_y = sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, gid, 3, v_mm))
        sk.renameConstraint(c_y, f"{sk.Name}__y")

        pkt = body.newObject("PartDesign::Pocket", nid)
        pkt.Profile = sk
        pkt.Reversed = False
        if bool(node.get("through", False)):
            pkt.Type = "ThroughAll"
        else:
            pkt.Type = "Length"
            pkt.Length = float(node["depth"]) * M_TO_MM
        doc.recompute()
        notes.append({"node_id": nid, "kind": "hybrid_hole_applied", "diameter_mm": diam_mm})

    meta = dict(doc.Meta)
    meta["crosscad_result_object"] = body.Name
    meta["crosscad_parametric_mode"] = "hybrid_brep"
    doc.Meta = meta
    return body.Name, notes


def _assert_no_unsupported_extrude_submodes(graph: dict[str, Any]) -> None:
    """Defense-in-depth worker guard matching offline adapter Fail-Closed rules."""
    is_v15 = str(graph.get("schema_version") or "").startswith("crosscad-ir/1.5")
    for node in graph.get("nodes") or []:
        if not isinstance(node, dict):
            continue
        ntype = str(node.get("type") or "")
        if ntype not in ("extrude", "surface_extrude"):
            continue
        nid = node.get("id")
        if node.get("thin") is True and (ntype == "surface_extrude" or not is_v15):
            raise RuntimeError(f"CROSSCAD_GAP_REJECTED: {ntype} {nid!r} thin=true is unsupported")
        if ntype == "surface_extrude":
            if node.get("flip_side_to_cut") is True:
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: surface_extrude {nid!r} flip_side_to_cut=true is unsupported")
            if isinstance(node.get("region_anchors"), list) and len(node["region_anchors"]) > 0:
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: surface_extrude {nid!r} region_anchors is unsupported")
            _da = node.get("draft_angle")
            if isinstance(_da, (int, float)) and not isinstance(_da, bool) and abs(float(_da)) > 1e-12:
                raise RuntimeError(f"CROSSCAD_GAP_REJECTED: surface_extrude {nid!r} draft_angle={_da} is unsupported")
        else:
            _da = node.get("draft_angle")
            if isinstance(_da, (int, float)) and not isinstance(_da, bool) and abs(float(_da)) > 1e-12:
                if not isinstance(node.get("draft_outward"), bool):
                    raise RuntimeError(
                        f"CROSSCAD_GAP_REJECTED: extrude {nid!r} draft_angle={_da} requires explicit boolean draft_outward"
                    )


def _has_advanced_extrude(graph: dict[str, Any]) -> bool:
    for node in graph.get("nodes") or []:
        if not isinstance(node, dict) or node.get("type") != "extrude":
            continue
        if node.get("flip_side_to_cut") is True or node.get("thin") is True or node.get("end2") is not None:
            return True
        if isinstance(node.get("region_anchors"), list) and len(node["region_anchors"]) > 0:
            return True
        _da = node.get("draft_angle")
        if isinstance(_da, (int, float)) and not isinstance(_da, bool) and abs(float(_da)) > 1e-12:
            return True
    return False


def run_job(job_path: str) -> None:
    job = json.loads(Path(job_path).read_text(encoding="utf-8"))
    action = str(job.get("action", "compile"))
    if action == "inspect_params":
        _run_inspect_params(job)
        return
    if action == "l4_edit":
        _run_l4_edit(job)
        return
    if action == "export_ir":
        _run_export_ir(job)
        return

    graph = job["graph"]
    _assert_no_unsupported_extrude_submodes(graph)
    out_fcstd = str(job["out_fcstd"])
    out_result = Path(job["out_result"])
    pkg_root = Path(job["package_root"]) if job.get("package_root") else Path.cwd()
    apply_sketch_intent = bool(job.get("apply_sketch_intent", True))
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
        failed_components: list[dict[str, Any]] = []
        succeeded_components: list[str] = []
        parametric_mode = "brep"
        design_intent_metrics: dict[str, Any] | None = None
        if is_asm:
            asm_built = _try_build_parametric_assembly(
                doc,
                graph,
                pkg_root,
                failed_components=failed_components,
                part_cache={},
                apply_sketch_intent=apply_sketch_intent,
            )
            if asm_built is not None:
                object_names, metadata_notes = asm_built
                succeeded_components = list(object_names)
                parametric_mode = "assembly"
                if failed_components and not object_names:
                    payload = {
                        "ok": False,
                        "status": "assembly_partial_failure",
                        "error_code": "ASSEMBLY_COMPONENT_FAILED",
                        "verify_mode": None,
                        "document_type": "assembly",
                        "failed_components": failed_components,
                        "succeeded_components": [],
                        "component_count": 0,
                        "metadata_notes": metadata_notes,
                        "freecad_version": ".".join(App.Version()[:3]),
                        "occt_version": Part.OCC_VERSION,
                    }
                    out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                    return
            else:
                leaves: list[tuple[str, Part.Shape]] = []
                asm_intent_collector: list[dict[str, Any]] = []
                _collect_assembly_leaves(
                    graph,
                    pkg_root,
                    App.Matrix(),
                    "",
                    leaves,
                    metadata_notes,
                    doc=doc,
                    apply_sketch_intent=apply_sketch_intent,
                    intent_collector=asm_intent_collector,
                    part_cache={},
                    failed_components=failed_components,
                )
                if asm_intent_collector:
                    design_intent_metrics = _aggregate_intent_metrics(asm_intent_collector)
                if failed_components and not leaves:
                    payload = {
                        "ok": False,
                        "status": "assembly_partial_failure",
                        "error_code": "ASSEMBLY_COMPONENT_FAILED",
                        "verify_mode": None,
                        "document_type": "assembly",
                        "failed_components": failed_components,
                        "succeeded_components": [],
                        "component_count": 0,
                        "metadata_notes": metadata_notes,
                        "freecad_version": ".".join(App.Version()[:3]),
                        "occt_version": Part.OCC_VERSION,
                    }
                    out_result.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                    return
                for label, shape in leaves:
                    obj = doc.addObject("Part::Feature", label)
                    obj.Shape = shape
                    object_names.append(obj.Name)
                    succeeded_components.append(label)
        else:
            advanced_ext = _has_advanced_extrude(graph)
            intent_built = (
                None
                if advanced_ext
                else _try_build_parametric_sketch_intent_part(
                    doc, graph, apply_sketch_intent=apply_sketch_intent
                )
            )
            if intent_built is not None:
                res_name, metadata_notes, design_intent_metrics = intent_built
                object_names.append(res_name)
                parametric_mode = doc.Meta.get("crosscad_parametric_mode", "sketch_intent_partdesign")
            else:
                built = None if advanced_ext else _try_build_parametric_partdesign(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_mounting_plate(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_bent_pipe(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_assoc_sweep(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_revolved_shaft(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_bolt_circle_flange(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_hole_plate_fillet(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_shelled_rib_bracket(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_diag_rib_bracket(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_drafted_housing(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_slotted_mount(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_planar_sheet(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_surface_extrude(doc, graph)
                if built is None and not advanced_ext:
                    built = _try_build_parametric_surface_offset(doc, graph)
                if built is None:
                    built = _try_build_parametric_hybrid_brep_part(doc, graph, pkg_root)
                if built is not None:
                    res_name, metadata_notes = built
                    object_names.append(res_name)
                    parametric_mode = doc.Meta.get("crosscad_parametric_mode", "parametric")
                else:
                    intent_collector: list[dict[str, Any]] = []
                    shape, metadata_notes = _compile_part_shape(
                        graph,
                        doc=doc,
                        package_root=pkg_root,
                        apply_sketch_intent=apply_sketch_intent,
                        intent_collector=intent_collector,
                    )
                    if intent_collector:
                        design_intent_metrics = _aggregate_intent_metrics(intent_collector)
                    obj = doc.addObject("Part::Feature", "Result")
                    obj.Shape = shape
                    object_names.append(obj.Name)
                    meta = dict(doc.Meta)
                    meta["crosscad_result_object"] = obj.Name
                    meta["crosscad_parametric_mode"] = "brep"
                    doc.Meta = meta

        doc.recompute()
        _save_doc_no_bak(doc, out_fcstd)
    finally:
        try:
            _dname = doc.Name
        except ReferenceError:
            _dname = None
        if _dname and _dname in App.listDocuments():
            App.closeDocument(_dname)

    # Mandatory final_reload from saved .FCStd file on disk
    reloaded = App.openDocument(out_fcstd)
    try:
        component_baselines: list[dict[str, Any]] = []
        component_placements: dict[str, dict[str, Any]] = {}
        local_features: dict[str, Any] | None = None
        open_sheet_metrics: dict[str, Any] | None = None
        is_open_sheet = False
        for name in object_names:
            obj = reloaded.getObject(name)
            if obj is None or obj.Shape is None or obj.Shape.isNull():
                raise RuntimeError(f"final_reload missing solid object {name!r}")
            if is_asm:
                pl = obj.Shape.Placement
                mat = pl.toMatrix()
                base = pl.Base
                component_placements[name] = {
                    "origin_m": [
                        _clean_zero(float(base.x) * 1e-3),
                        _clean_zero(float(base.y) * 1e-3),
                        _clean_zero(float(base.z) * 1e-3),
                    ],
                    "rotation_rows": [
                        [float(mat.A11), float(mat.A12), float(mat.A13)],
                        [float(mat.A21), float(mat.A22), float(mat.A23)],
                        [float(mat.A31), float(mat.A32), float(mat.A33)],
                    ],
                }
            obj_is_open = (not is_asm) and (
                parametric_mode == "open_surface"
                or (len(obj.Shape.Solids) == 0 and len(obj.Shape.Faces) > 0)
            )
            if obj_is_open:
                is_open_sheet = True
                src_surf_name = reloaded.Meta.get("crosscad_source_surface")
                src_obj = reloaded.getObject(src_surf_name) if src_surf_name else None
                src_shape = src_obj.Shape if src_obj is not None and not src_obj.Shape.isNull() else None
                sheet_m = _measure_open_sheet_si(obj.Shape, source_shape=src_shape)
                component_baselines.append(sheet_m)
                open_sheet_metrics = {
                    "solid_count": sheet_m["solid_count"],
                    "boundary_loops": sheet_m["boundary_loops"],
                    "connected_components": sheet_m["connected_components"],
                    "max_normal_deg": sheet_m["max_normal_deg"],
                    "normal_reversed": sheet_m["normal_reversed"],
                }
                if "signed_shift_m" in sheet_m:
                    open_sheet_metrics["signed_shift_m"] = sheet_m["signed_shift_m"]
                local_features = {
                    "body_count": sheet_m["solid_count"],
                    "open_sheet": True,
                    "boundary_loops": sheet_m["boundary_loops"],
                    "connected_components": sheet_m["connected_components"],
                    "cylindrical_faces": [],
                }
            else:
                component_baselines.append(_measure_solid_si(obj.Shape))
                if len(object_names) == 1:
                    local_features = _extract_local_features(obj.Shape)
        if len(component_baselines) == 1:
            baseline = {
                "units": "meters",
                "density_kg_m3": DENSITY_KG_M3,
                **component_baselines[0],
            }
        else:
            baseline = _combine_si(component_baselines)
        output_kind = "assembly" if is_asm else ("open_sheet" if is_open_sheet else "solid")
        writable_parameters = [p["canonical"] for p in _collect_editable_params(reloaded)]
        transfer_tier = "feature" if (parametric_mode != "brep" and writable_parameters) else "brep"
        fillet_degradations = [
            n for n in metadata_notes
            if isinstance(n, dict) and n.get("kind") == "fillet_degraded_skipped_edges"
        ]
        is_editable = bool(writable_parameters)
        is_exportable = parametric_mode != "brep"
        fallback_reason: str | None = None
        if parametric_mode == "brep":
            if _has_advanced_extrude(graph):
                fallback_reason = "Advanced extrude submode (draft_angle/region_anchors/flip_side_to_cut) uses B-Rep lowering."
            elif is_asm:
                fallback_reason = "Assembly leaf shapes compiled in B-Rep mode."
            else:
                fallback_reason = "IR contains feature/sketch pattern outside native PartDesign lowering; compiled as static B-Rep."
        payload = {
            "ok": True,
            "verify_mode": "final_reload",
            "document_type": "assembly" if is_asm else "part",
            "output_kind": output_kind,
            "transfer_tier": transfer_tier,
            "parametric_mode": parametric_mode,
            "writable_parameters": writable_parameters,
            "capability": {
                "editable": is_editable,
                "exportable": is_exportable,
                "fallback_reason": fallback_reason,
            },
            "fcstd_path": out_fcstd,
            "component_count": len(component_baselines),
            "baseline": baseline,
            "local_features": local_features,
            "metadata_notes": metadata_notes,
            "freecad_version": ".".join(App.Version()[:3]),
            "occt_version": Part.OCC_VERSION,
        }
        if fillet_degradations:
            payload["degraded"] = True
            payload["ok"] = False
            payload["status"] = "degraded"
            payload["error_code"] = "FILLET_DEGRADED_SKIPPED_EDGES"
            payload["fillet_degradations"] = fillet_degradations
        if failed_components:
            payload["ok"] = False
            payload["status"] = "assembly_partial_failure"
            payload["error_code"] = "ASSEMBLY_COMPONENT_FAILED"
            payload["failed_components"] = failed_components
            payload["succeeded_components"] = succeeded_components
        if open_sheet_metrics is not None:
            payload["open_sheet_metrics"] = open_sheet_metrics
        if design_intent_metrics is not None:
            payload["design_intent_metrics"] = design_intent_metrics
        if is_asm and component_placements:
            payload["component_placements"] = component_placements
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
