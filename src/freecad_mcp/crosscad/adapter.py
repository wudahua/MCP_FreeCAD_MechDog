#!/usr/bin/env python3
"""Offline CrossCAD-IR L1/L2 black-box conformance adapter for FreeCAD (MIT).

Hard rule: this module MUST NEVER import FreeCAD/Part/PartDesign/Sketcher or
launch FreeCADCmd. Every result JSON carries ``"native_called": false``.

CLI usage:
    python -m freecad_mcp.crosscad.adapter --level L1|L2 --in ir.json --out result.json
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import crosscad_ir as cx

from ..version import __version__
from .capabilities import (
    L3_IMPLEMENTED_PART_NODES,
    L3_UNIMPLEMENTED_PART_NODES,
    SHEET_METAL_NODES,
    SUPPORTED_ASSEMBLY_NODES,
    SUPPORTED_NODES,
    SUPPORTED_PART_NODES,
)

ADAPTER_NAME = "MCP_FreeCAD_MechDog"
PROFILES_SUPPORTED: tuple[str, ...] = ("1.5", "1.4", "1.3", "1.2", "1.1", "1.0")
CONFORMANCE_LEVEL = "L4"

DATUM_NORMALS: dict[str, tuple[float, float, float]] = {
    "front": (0.0, 0.0, 1.0),
    "top": (0.0, 1.0, 0.0),
    "right": (1.0, 0.0, 0.0),
}

_TRIVIAL_CONTINUITIES: frozenset[str] = frozenset({"", "none", "g0", "free"})
_ADVISORY_WARNING_CODES: frozenset[str] = frozenset({
    "CROSSCAD_OFFSET_FACE_FLIPPED_FRAME_KEPT",
    "CROSSCAD_FLIPPED_FRAME_REVERSED_ALIGNED",
    "OVERLAPPING_CONTOURS_EVEN_ODD_ADVISORY",
    "ARC_MAJOR_SWEEP",
})


def _build_warning_details(
    rep_warnings: list[Any],
    adapter_warnings: list[str],
) -> list[dict[str, Any]]:
    details: list[dict[str, Any]] = []
    seen_codes: set[str] = set()
    for w in rep_warnings:
        if isinstance(w, dict):
            code = str(w.get("code") or "")
            if not code:
                continue
            seen_codes.add(code)
            advisory = code in _ADVISORY_WARNING_CODES
            entry: dict[str, Any] = {
                "code": code,
                "severity": "info" if advisory else "warning",
                "handled": advisory,
                "message": str(w.get("message") or ""),
            }
            if w.get("path") is not None:
                entry["path"] = w.get("path")
            if w.get("node_id") is not None:
                entry["node_id"] = w.get("node_id")
            if code == "UNCALIBRATED_EXTRUDE_SUBMODE":
                entry["calibrated_kernels"] = ["freecad"]
                entry["guidance"] = (
                    "CrossCAD-IR L0 warns because not all 4 CAD kernels calibrate this submode yet; "
                    "FreeCAD L3 supports draft_angle+draft_outward and Layer 1 region_anchors in B-Rep mode. "
                    "L0/L2 errors still fail closed."
                )
            details.append(entry)
    for code in adapter_warnings:
        if code in seen_codes:
            continue
        seen_codes.add(code)
        advisory = code in _ADVISORY_WARNING_CODES
        details.append({
            "code": code,
            "severity": "info" if advisory else "warning",
            "handled": advisory,
            "message": "",
        })
    return details


def _cross(
    a: list[float] | tuple[float, float, float],
    b: list[float] | tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        float(a[1]) * float(b[2]) - float(a[2]) * float(b[1]),
        float(a[2]) * float(b[0]) - float(a[0]) * float(b[2]),
        float(a[0]) * float(b[1]) - float(a[1]) * float(b[0]),
    )


def _dot(
    a: list[float] | tuple[float, float, float],
    b: list[float] | tuple[float, float, float],
) -> float:
    return float(a[0]) * float(b[0]) + float(a[1]) * float(b[1]) + float(a[2]) * float(b[2])


def _normalize(v: tuple[float, float, float]) -> tuple[float, float, float]:
    norm = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if norm <= 1e-15:
        return (0.0, 0.0, 1.0)
    return (v[0] / norm, v[1] / norm, v[2] / norm)


def _m_to_mm(value: float | int) -> float:
    return float(value) * 1000.0


def _sketch_frame(sketch_node: dict[str, Any] | None) -> dict[str, Any] | None:
    if not isinstance(sketch_node, dict):
        return None
    frame = sketch_node.get("frame")
    if isinstance(frame, dict):
        return frame
    ref = sketch_node.get("ref")
    if isinstance(ref, dict) and isinstance(ref.get("frame"), dict):
        return ref["frame"]
    return None


def resolve_extrude_direction(
    node: dict[str, Any],
    sketch_node: dict[str, Any] | None,
    basis: str,
) -> tuple[list[float], list[str]]:
    """Resolve BR-03 extrusion direction vector and any diagnostic warning codes."""
    warnings: list[str] = []
    reversed_flag = bool(node.get("reversed", False))

    frame = _sketch_frame(sketch_node)
    if frame and isinstance(frame.get("xdir"), list) and isinstance(frame.get("ydir"), list):
        n_f = _normalize(_cross(frame["xdir"], frame["ydir"]))
    else:
        n_f = (0.0, 0.0, 1.0)

    chosen = n_f
    if basis == "canonical_datum" and isinstance(sketch_node, dict):
        ref = sketch_node.get("ref")
        datum = ref.get("datum") if isinstance(ref, dict) else None
        if isinstance(datum, str) and datum in DATUM_NORMALS:
            n_d = DATUM_NORMALS[datum]
            dot_val = _dot(n_f, n_d)
            offset_val = ref.get("offset", 0.0) if isinstance(ref, dict) else 0.0
            offset = float(offset_val) if isinstance(offset_val, (int, float)) else 0.0
            if offset * dot_val > 1e-12:
                chosen = n_f
                warnings.append("CROSSCAD_OFFSET_FACE_FLIPPED_FRAME_KEPT")
            else:
                chosen = n_d
                if dot_val < -1e-6 and reversed_flag:
                    warnings.append("CROSSCAD_FLIPPED_FRAME_REVERSED_ALIGNED")

    sign = -1.0 if reversed_flag else 1.0
    direction = [round(chosen[0] * sign, 12), round(chosen[1] * sign, 12), round(chosen[2] * sign, 12)]
    return direction, warnings


def _sketch_has_axis(sketch_node: dict[str, Any] | None) -> bool:
    if not isinstance(sketch_node, dict):
        return False
    profile = sketch_node.get("profile")
    if not isinstance(profile, list):
        return False
    for prim in profile:
        if not isinstance(prim, dict):
            continue
        if prim.get("construction") and prim.get("kind") in ("line", "centerline"):
            return True
        if prim.get("kind") == "centerline":
            return True
    return False


def _plan_sketch(node: dict[str, Any]) -> dict[str, Any]:
    step: dict[str, Any] = {
        "node_id": node.get("id"),
        "type": "sketch",
        "backend": "Sketcher::SketchObject",
    }
    ref = node.get("ref")
    if isinstance(ref, dict) and isinstance(ref.get("attach"), dict):
        attach = ref["attach"]
        kind = attach.get("kind")
        at = attach.get("at")
        path_param = 0.0 if at == "start" else (1.0 if at == "end" else at)
        step["attachment"] = {
            "support": attach.get("curve"),
            "kind": kind,
            "map_mode": "NormalToEdge" if kind == "curve_normal" else "ObjectXY",
            "map_path_parameter": path_param,
            "normal_offset_mm": _m_to_mm(attach["normal_offset"])
            if isinstance(attach.get("normal_offset"), (int, float))
            else 0.0,
        }
    driving_radii: list[dict[str, Any]] = []
    profile = node.get("profile")
    if isinstance(profile, list):
        for pidx, prim in enumerate(profile):
            if not isinstance(prim, dict):
                continue
            if prim.get("kind") in ("arc", "arc_3point") and prim.get("driving_radius"):
                driving_radii.append({
                    "primitive_index": pidx,
                    "kind": prim.get("kind"),
                    "constraint_name": f"{node.get('id')}_r{pidx}",
                    "lock_center": bool(prim.get("lock_center", True)),
                    "lock_angles": bool(prim.get("lock_angles", True)),
                })
    if driving_radii:
        step["driving_radius_constraints"] = driving_radii
    if "sketch_mode" in node:
        step["sketch_mode"] = node.get("sketch_mode")
    if isinstance(node.get("constraints"), list):
        step["constraints_count"] = len(node["constraints"])
    if isinstance(node.get("dimensions"), list):
        step["dimensions_count"] = len(node["dimensions"])
    if isinstance(node.get("intent_summary"), dict):
        step["has_intent_summary"] = True
    return step


def _check_extrude_submodes(
    node: dict[str, Any],
    path: str,
    nid: Any,
    ntype: str,
    *,
    is_v15: bool = False,
) -> list[dict[str, Any]]:
    """Fail-closed guard for uncalibrated/unsupported extrude submodes (Phase 8.5 + v0.6.4 + Profile 1.5)."""
    gaps: list[dict[str, Any]] = []
    if node.get("flip_side_to_cut") is True:
        if ntype == "surface_extrude" or not is_v15:
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": f"{path}.flip_side_to_cut",
                "node_id": nid,
                "message": f"{ntype} flip_side_to_cut=true is not yet calibrated in Layer 1 Core/Ext; failing closed.",
            })
        elif node.get("operation") != "cut":
            gaps.append({
                "code": "GAP_EXT_PRECONDITION_FAILED",
                "path": f"{path}.flip_side_to_cut",
                "node_id": nid,
                "message": "extrude flip_side_to_cut=true requires operation='cut'.",
            })
    if node.get("thin") is True:
        if ntype == "surface_extrude" or not is_v15:
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": f"{path}.thin",
                "node_id": nid,
                "message": f"{ntype} thin=true (thin-feature extrude) is not supported by FreeCAD L3; failing closed.",
            })
        else:
            tt = str(node.get("thin_type") or "")
            t1 = node.get("thin_thickness")
            t2 = node.get("thin_thickness2")
            if tt not in ("one_direction", "opposite_direction", "mid_plane", "two_direction"):
                gaps.append({
                    "code": "GAP_EXT_PRECONDITION_FAILED",
                    "path": f"{path}.thin_type",
                    "node_id": nid,
                    "message": f"extrude thin=true requires explicit thin_type (got {tt!r}).",
                })
            elif not (isinstance(t1, (int, float)) and not isinstance(t1, bool) and float(t1) > 0.0):
                gaps.append({
                    "code": "GAP_EXT_PRECONDITION_FAILED",
                    "path": f"{path}.thin_thickness",
                    "node_id": nid,
                    "message": "extrude thin=true requires positive thin_thickness.",
                })
            elif tt == "two_direction" and not (
                isinstance(t2, (int, float)) and not isinstance(t2, bool) and float(t2) > 0.0
            ):
                gaps.append({
                    "code": "GAP_EXT_PRECONDITION_FAILED",
                    "path": f"{path}.thin_thickness2",
                    "node_id": nid,
                    "message": "extrude thin_type='two_direction' requires positive thin_thickness2.",
                })
    region_anchors = node.get("region_anchors")
    if isinstance(region_anchors, list) and len(region_anchors) > 0:
        if ntype == "surface_extrude":
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": f"{path}.region_anchors",
                "node_id": nid,
                "message": "surface_extrude region_anchors is not supported by FreeCAD L3; failing closed.",
            })
    draft_angle = node.get("draft_angle")
    if (
        isinstance(draft_angle, (int, float))
        and not isinstance(draft_angle, bool)
        and abs(float(draft_angle)) > 1e-12
    ):
        if ntype == "surface_extrude":
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": f"{path}.draft_angle",
                "node_id": nid,
                "message": f"surface_extrude non-zero draft_angle={draft_angle} is not supported by FreeCAD L3; failing closed.",
            })
        elif not isinstance(node.get("draft_outward"), bool):
            gaps.append({
                "code": "GAP_EXT_PRECONDITION_FAILED",
                "path": f"{path}.draft_outward",
                "node_id": nid,
                "message": f"extrude non-zero draft_angle={draft_angle} requires explicit boolean 'draft_outward'.",
            })
    return gaps


def _plan_node(
    idx: int,
    node: dict[str, Any],
    nodes_by_id: dict[str, dict[str, Any]],
    basis: str,
    *,
    is_v15: bool = False,
) -> tuple[dict[str, Any] | None, list[dict[str, Any]], list[str]]:
    """Return ``(plan_step, gaps, warnings)`` for a single CrossCAD-IR node."""
    ntype = str(node.get("type") or "")
    nid = node.get("id")
    path = f"$.nodes[{idx}]"
    gaps: list[dict[str, Any]] = []
    warnings: list[str] = []

    if ntype in SHEET_METAL_NODES or ntype.startswith("sheet_metal"):
        gaps.append({
            "code": "GAP_NO_SHEET_METAL_GEOMETRY",
            "path": path,
            "node_id": nid,
            "message": f"FreeCAD core (Part/PartDesign) has no built-in SheetMetal geometry for {ntype!r}.",
        })
        return None, gaps, warnings

    if ntype in L3_UNIMPLEMENTED_PART_NODES:
        if ntype == "curve_pattern" and (
            node.get("alignment") is not None or node.get("offset_curve") is not None
        ):
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": path,
                "node_id": nid,
                "message": "curve_pattern alignment/offset_curve (RFC-004 P1-2b Ext) is not supported by FreeCAD L3; failing closed.",
            })
            return None, gaps, warnings
        if ntype == "surface_revolve":
            axis = node.get("axis")
            sketch_node = nodes_by_id.get(str(node.get("sketch") or ""))
            if not isinstance(axis, dict) and not _sketch_has_axis(sketch_node):
                gaps.append({
                    "code": "GAP_EXT_PRECONDITION_FAILED",
                    "path": path,
                    "node_id": nid,
                    "message": "surface_revolve requires an explicit 'axis' or centerline in the referenced sketch.",
                })
                return None, gaps, warnings
        gaps.append({
            "code": "GAP_EXT_PRECONDITION_FAILED",
            "path": path,
            "node_id": nid,
            "message": f"Node type {ntype!r} is not yet implemented in the FreeCAD L3 worker (shared capability table).",
        })
        return None, gaps, warnings

    if ntype not in SUPPORTED_NODES:
        gaps.append({
            "code": "GAP_UNSUPPORTED_NODE_V1",
            "path": path,
            "node_id": nid,
            "message": f"Node type {ntype!r} is outside the FreeCAD L2 supported subset.",
        })
        return None, gaps, warnings

    if ntype == "sketch":
        profile = node.get("profile")
        if isinstance(profile, list):
            for pidx, prim in enumerate(profile):
                if not isinstance(prim, dict):
                    gaps.append({
                        "code": "UNSUPPORTED_PROFILE_PRIMITIVE",
                        "path": f"{path}.profile[{pidx}]",
                        "node_id": nid,
                        "message": f"Sketch profile primitive at index {pidx} must be an object.",
                    })
                    continue
                kind = str(prim.get("kind") or "").lower()
                missing: list[str] = []
                if kind == "line":
                    missing = [k for k in ("x1", "y1", "x2", "y2") if not isinstance(prim.get(k), (int, float))]
                elif kind == "circle":
                    if not all(isinstance(prim.get(k), (int, float)) for k in ("cx", "cy")):
                        missing.extend([k for k in ("cx", "cy") if not isinstance(prim.get(k), (int, float))])
                    if not isinstance(prim.get("diameter"), (int, float)) and not isinstance(prim.get("radius"), (int, float)):
                        missing.append("diameter|radius")
                elif kind == "rectangle":
                    has_center = all(isinstance(prim.get(k), (int, float)) for k in ("cx", "cy", "width", "height"))
                    has_corners = all(isinstance(prim.get(k), (int, float)) for k in ("x1", "y1", "x2", "y2"))
                    if not (has_center or has_corners):
                        missing.append("cx,cy,width,height|x1,y1,x2,y2")
                elif kind == "arc_3point":
                    missing = [k for k in ("x1", "y1", "xm", "ym", "x2", "y2") if not isinstance(prim.get(k), (int, float))]
                elif kind == "arc":
                    has_endpoints = all(isinstance(prim.get(k), (int, float)) for k in ("cx", "cy", "x1", "y1", "x2", "y2"))
                    has_angles = all(isinstance(prim.get(k), (int, float)) for k in ("cx", "cy", "radius", "start_angle", "end_angle"))
                    has_3pt = all(isinstance(prim.get(k), (int, float)) for k in ("x1", "y1", "xm", "ym", "x2", "y2"))
                    if not (has_endpoints or has_angles or has_3pt):
                        missing.append("cx,cy,x1,y1,x2,y2|cx,cy,radius,start_angle,end_angle|x1,y1,xm,ym,x2,y2")
                elif kind and kind not in ("centerline", "polyline", "spline", "bspline", "ellipse", "slot"):
                    gaps.append({
                        "code": "UNSUPPORTED_PROFILE_PRIMITIVE",
                        "path": f"{path}.profile[{pidx}]",
                        "node_id": nid,
                        "message": f"Unsupported sketch profile primitive kind {kind!r}.",
                    })
                    continue
                if missing:
                    gaps.append({
                        "code": "UNSUPPORTED_PROFILE_PRIMITIVE",
                        "path": f"{path}.profile[{pidx}]",
                        "node_id": nid,
                        "message": f"Sketch primitive {kind!r} missing required numeric fields: {', '.join(missing)}.",
                    })
        if gaps:
            return None, gaps, warnings
        sk_ref = node.get("ref")
        sk_frame = _sketch_frame(node)
        if (
            isinstance(sk_ref, dict)
            and isinstance(sk_ref.get("datum"), str)
            and sk_ref["datum"] in DATUM_NORMALS
            and isinstance(sk_frame, dict)
            and isinstance(sk_frame.get("xdir"), list)
            and len(sk_frame["xdir"]) == 3
            and isinstance(sk_frame.get("ydir"), list)
            and len(sk_frame["ydir"]) == 3
        ):
            n_f = _normalize(_cross(sk_frame["xdir"], sk_frame["ydir"]))
            n_d = DATUM_NORMALS[sk_ref["datum"]]
            cv = _cross(n_f, n_d)
            sin_tilt = math.sqrt(cv[0] * cv[0] + cv[1] * cv[1] + cv[2] * cv[2])
            if sin_tilt > 1e-4:
                gaps.append({
                    "code": "GAP_SKETCH_DATUM_FRAME_MISMATCH",
                    "path": f"{path}.ref.datum",
                    "node_id": nid,
                    "message": (
                        f"Sketch {nid!r} ref.datum={sk_ref['datum']!r} normal disagrees with frame normal "
                        f"(|cross|={sin_tilt:.4f} > 1e-4); remove conflicting ref.datum or align frame."
                    ),
                })
                return None, gaps, warnings
        return _plan_sketch(node), gaps, warnings

    if ntype == "extrude":
        sub_gaps = _check_extrude_submodes(node, path, nid, ntype, is_v15=is_v15)
        if sub_gaps:
            return None, sub_gaps, warnings
        sketch_node = nodes_by_id.get(str(node.get("sketch") or ""))
        direction, dir_warnings = resolve_extrude_direction(node, sketch_node, basis)
        warnings.extend(dir_warnings)
        op = node.get("operation")
        step: dict[str, Any] = {
            "node_id": nid,
            "type": ntype,
            "backend": "PartDesign::Pad" if op == "boss" else "PartDesign::Pocket",
            "operation": op,
            "direction": direction,
            "end": node.get("end", "blind"),
            "merge_result": bool(node.get("merge_result", True)),
        }
        if isinstance(node.get("depth"), (int, float)):
            step["depth_mm"] = _m_to_mm(node["depth"])
        if node.get("end2") is not None:
            step["end2"] = node.get("end2")
        if isinstance(node.get("depth2"), (int, float)):
            step["depth2_mm"] = _m_to_mm(node["depth2"])
        if node.get("thin") is True:
            step["thin"] = True
            step["thin_type"] = node.get("thin_type")
            if isinstance(node.get("thin_thickness"), (int, float)):
                step["thin_thickness_mm"] = _m_to_mm(node["thin_thickness"])
            if isinstance(node.get("thin_thickness2"), (int, float)):
                step["thin_thickness2_mm"] = _m_to_mm(node["thin_thickness2"])
        if node.get("flip_side_to_cut") is True:
            step["flip_side_to_cut"] = True
        draft_angle = node.get("draft_angle")
        if (
            isinstance(draft_angle, (int, float))
            and not isinstance(draft_angle, bool)
            and abs(float(draft_angle)) > 1e-12
        ):
            step["draft_angle_deg"] = round(math.degrees(float(draft_angle)), 6)
            step["draft_outward"] = bool(node.get("draft_outward", False))
        region_anchors = node.get("region_anchors")
        if isinstance(region_anchors, list) and len(region_anchors) > 0:
            step["region_anchors_count"] = len(region_anchors)
        return step, gaps, warnings

    if ntype == "box":
        ref = node.get("ref")
        datum = ref.get("datum", "front") if isinstance(ref, dict) else "front"
        offset = float(ref.get("offset", 0.0) or 0.0) if isinstance(ref, dict) else 0.0
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "PartDesign::Pad",
            "datum": datum,
            "offset_mm": _m_to_mm(offset),
            "width_mm": _m_to_mm(node["width"]),
            "depth_mm": _m_to_mm(node["depth"]),
            "height_mm": _m_to_mm(node["height"]),
        }, gaps, warnings

    if ntype == "hole":
        step = {
            "node_id": nid,
            "type": ntype,
            "backend": "PartDesign::Hole",
            "diameter_mm": _m_to_mm(node["diameter"]),
            "through": bool(node.get("through", False)),
        }
        if isinstance(node.get("depth"), (int, float)):
            step["depth_mm"] = _m_to_mm(node["depth"])
        if isinstance(node.get("points"), list):
            step["point_count"] = len(node["points"])
        if isinstance(node.get("thread"), dict):
            step["thread_metadata"] = {
                "designation": node["thread"].get("designation"),
                "volume_neutral": True,
                "area_neutral": True,
            }
        return step, gaps, warnings

    if ntype == "cosmetic_thread":
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Metadata::CosmeticThread",
            "placement": node.get("placement"),
            "designation": node.get("designation"),
            "volume_neutral": True,
            "area_neutral": True,
        }, gaps, warnings

    if ntype == "thicken":
        raw_side = node.get("side")
        if raw_side is None:
            warnings.append("THICKEN_SIDE_OMITTED")
            side = "side1"
        else:
            side = str(raw_side)
        thickness_mm = _m_to_mm(node["thickness"])
        total_mm = thickness_mm * 2.0 if side == "both" else thickness_mm
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Offset3D",
            "side": side,
            "thickness_mm": thickness_mm,
            "total_thickness_mm": total_mm,
        }, gaps, warnings

    if ntype == "surface_offset":
        has_rev = "reversed" in node and node["reversed"] is not None
        has_old = "reverse" in node and node["reverse"] is not None
        if has_rev and has_old and bool(node["reversed"]) != bool(node["reverse"]):
            gaps.append({
                "code": "GAP_EXT_PRECONDITION_FAILED",
                "path": path,
                "node_id": nid,
                "message": "surface_offset has conflicting 'reversed' and legacy 'reverse' flags.",
            })
            return None, gaps, warnings
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Offset",
            "reversed": bool(node["reversed"] if has_rev else node.get("reverse", False)),
            "distance_mm": _m_to_mm(node["distance"]),
        }, gaps, warnings

    if ntype in ("loft", "surface_loft", "surface_fill"):
        for ckey in ("start_continuity", "end_continuity", "continuity", "boundary_continuities"):
            val = node.get(ckey)
            items = val if isinstance(val, list) else ([val] if val is not None else [])
            for item in items:
                norm_c = str(item).strip().lower()
                if norm_c not in _TRIVIAL_CONTINUITIES:
                    gaps.append({
                        "code": "GAP_EXT_PRECONDITION_FAILED",
                        "path": path,
                        "node_id": nid,
                        "message": f"{ntype} continuity {ckey}={item!r} is not yet calibrated in FreeCAD L3; failing closed.",
                    })
                    return None, gaps, warnings

    if ntype == "circular_pattern":
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "PartDesign::PolarPattern",
            "count": node.get("count"),
            "angle_deg": float(node.get("angle_deg", 360.0)),
        }, gaps, warnings

    if ntype in ("sweep", "surface_sweep"):
        _ta = node.get("twist_angle")
        if node.get("twist_ctrl") is not None or (
            isinstance(_ta, (int, float)) and not isinstance(_ta, bool) and abs(float(_ta)) > 1e-12
        ):
            gaps.append({
                "code": "GAP_UNSUPPORTED_SUBMODE",
                "path": path,
                "node_id": nid,
                "message": f"{ntype} twisted sweep (RFC-004 P1-1 Ext) is not supported by FreeCAD L3; failing closed.",
            })
            return None, gaps, warnings

    if ntype == "base_brep":
        return {
            "node_id": nid,
            "type": "base_brep",
            "backend": "PartDesign::Body.BaseFeature",
            "step_file": node.get("step_file"),
            "transfer_tier": "hybrid_brep",
        }, gaps, warnings

    if ntype == "surface_extrude":
        sub_gaps = _check_extrude_submodes(node, path, nid, ntype, is_v15=is_v15)
        if sub_gaps:
            return None, sub_gaps, warnings
        sketch_node = nodes_by_id.get(str(node.get("sketch") or ""))
        direction, dir_warnings = resolve_extrude_direction(node, sketch_node, basis)
        warnings.extend(dir_warnings)
        step = {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Extrusion",
            "direction": direction,
            "end": node.get("end", "blind"),
        }
        if isinstance(node.get("depth"), (int, float)):
            step["depth_mm"] = _m_to_mm(node["depth"])
        draft_angle = node.get("draft_angle")
        if (
            isinstance(draft_angle, (int, float))
            and not isinstance(draft_angle, bool)
            and abs(float(draft_angle)) > 1e-12
        ):
            step["draft_angle_deg"] = round(math.degrees(float(draft_angle)), 6)
            step["draft_outward"] = bool(node.get("draft_outward", False))
        region_anchors = node.get("region_anchors")
        if isinstance(region_anchors, list) and len(region_anchors) > 0:
            step["region_anchors_count"] = len(region_anchors)
        return step, gaps, warnings

    if ntype == "knit_surface":
        tol_m = float(node.get("knit_tolerance", 1e-5))
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Shell",
            "surfaces": list(node.get("surfaces") or []),
            "knit_tolerance_mm": _m_to_mm(tol_m),
            "try_form_solid": bool(node.get("try_form_solid", node.get("create_solid", False))),
        }, gaps, warnings

    if ntype == "surface_cut":
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Cut",
            "side": node.get("side", "positive"),
        }, gaps, warnings

    if ntype == "var_fillet":
        edges = node.get("edges") or []
        return {
            "node_id": nid,
            "type": ntype,
            "backend": "Part::Fillet",
            "edge_count": len(edges),
            "mode": "control_points" if "control_points" in node else "linear",
        }, gaps, warnings

    backend_map = {
        "revolve": "PartDesign::Revolution",
        "fillet": "PartDesign::Fillet",
        "chamfer": "PartDesign::Chamfer",
        "shell": "PartDesign::Thickness",
        "mirror": "PartDesign::Mirrored",
        "linear_pattern": "PartDesign::LinearPattern",
        "loft": "PartDesign::AdditiveLoft",
        "sweep": "PartDesign::AdditivePipe",
        "rib": "PartDesign::Pad",
        "curve_pattern": "Draft::PathArray",
        "sketch_3d": "Part::Wire",
        "helix": "Part::Helix",
        "surface_extrude": "Part::Extrusion",
        "surface_loft": "Part::Loft",
        "surface_planar": "Part::Face",
        "knit_surface": "Part::Shell",
        "trim_surface": "Part::Cut",
        "mirror_body": "Part::Mirroring",
        "combine": "Part::Boolean",
        "move_copy_body": "Part::Feature",
        "surface_sweep": "Part::Sweep",
        "surface_offset": "Part::Offset",
        "surface_fill": "Part::FilledFace",
        "draft": "PartDesign::Draft",
        "component": "Assembly::Component",
        "mate": "Assembly::Joint",
    }
    return {
        "node_id": nid,
        "type": ntype,
        "backend": backend_map.get(ntype, "FreeCAD::Feature"),
    }, gaps, warnings


def evaluate(graph: Any, *, level: str) -> dict[str, Any]:
    """Validate (L1) or validate and plan FreeCAD lowering (L2) completely offline."""
    lv = level.upper()
    if lv not in ("L1", "L2"):
        raise ValueError(f"Unsupported conformance level: {level!r}")

    rep = cx.validate(graph)
    codes = [str(e.get("code")) for e in rep.errors]
    gaps = list(rep.gaps)
    warnings = [str(w.get("code")) for w in rep.warnings]
    accepted = len(rep.errors) == 0

    base: dict[str, Any] = {
        "adapter": f"{ADAPTER_NAME} {__version__}",
        "cad": "freecad",
        "crosscad_ir": cx.__version__,
        "level": lv,
        "accepted": accepted,
        "compiled": False,
        "codes": codes,
        "gaps": gaps,
        "warnings": warnings,
        "warning_details": _build_warning_details(rep.warnings, warnings),
        "native_called": False,
    }
    if lv == "L1" or not accepted:
        return base

    # Phase 8.5 fail-closed: promote UNDECLARED_VENDOR_FIELD warnings to blocking L2 gaps.
    seen_gap_keys: set[tuple[str | None, str | None]] = {
        (g.get("code"), g.get("path")) for g in gaps if isinstance(g, dict)
    }
    for w in rep.warnings:
        if isinstance(w, dict) and w.get("code") == "UNDECLARED_VENDOR_FIELD":
            key = (w.get("code"), w.get("path"))
            if key not in seen_gap_keys:
                gaps.append(dict(w))
                seen_gap_keys.add(key)

    nodes = graph.get("nodes") if isinstance(graph, dict) else None
    basis = str(graph.get("extrude_direction_basis", "sketch_frame")) if isinstance(graph, dict) else "sketch_frame"
    is_v15 = isinstance(graph, dict) and str(graph.get("schema_version") or "").startswith("crosscad-ir/1.5")
    plan_steps: list[dict[str, Any]] = []
    if isinstance(nodes, list):
        nodes_by_id = {
            str(n["id"]): n
            for n in nodes
            if isinstance(n, dict) and n.get("id") is not None
        }
        for idx, node in enumerate(nodes):
            if not isinstance(node, dict):
                continue
            step, node_gaps, node_warnings = _plan_node(idx, node, nodes_by_id, basis, is_v15=is_v15)
            if step is not None:
                plan_steps.append(step)
            for g in node_gaps:
                key = (g.get("code"), g.get("path")) if isinstance(g, dict) else (None, None)
                if key not in seen_gap_keys:
                    gaps.append(g)
                    seen_gap_keys.add(key)
            warnings.extend(node_warnings)

    base["gaps"] = gaps
    base["warnings"] = warnings
    base["warning_details"] = _build_warning_details(rep.warnings, warnings)
    base["plan_steps"] = plan_steps
    base["compiled"] = accepted and len(gaps) == 0
    return base


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Offline CrossCAD-IR L1/L2 black-box adapter for MCP_FreeCAD_MechDog",
    )
    parser.add_argument("--level", required=True, choices=["L1", "L2"])
    parser.add_argument("--in", dest="in_path", required=True, type=Path)
    parser.add_argument("--out", dest="out_path", required=True, type=Path)
    args = parser.parse_args(argv)

    graph = json.loads(args.in_path.read_text(encoding="utf-8-sig"))
    result = evaluate(graph, level=args.level)
    args.out_path.parent.mkdir(parents=True, exist_ok=True)
    args.out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
