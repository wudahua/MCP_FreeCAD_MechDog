"""Native FreeCAD 26.3 / 1.1.4 regression tests for RFC-004 Profile 1.5.0 Stage 3."""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.l4_edit import inspect_editable_parameters, l4_edit_parameter
from freecad_mcp.headless import run_headless


def _freecadcmd() -> list[str]:
    raw = os.environ.get("FREECAD_TEST_COMMAND")
    if not raw:
        pytest.skip("FREECAD_TEST_COMMAND not set")
    return json.loads(raw)


def _export_box_step(path: Path, cmd: list[str], lx: float = 40.0, ly: float = 20.0, lz: float = 10.0) -> str:
    script = f"""
import FreeCAD, Part
box = Part.makeBox({lx}, {ly}, {lz})
box.exportStep({str(path)!r})
print("OK_STEP")
"""
    run = run_headless(script, 60.0, cmd)
    assert run.get("success") and path.is_file(), run
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_v15_p0_1a_draft_outer_cut_and_four_quadrant(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    # 1. Exact L0 fixture (v_ext=+Z above box top z=10 -> box unchanged 4000 mm3)
    g_as_is = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "b1", "type": "box", "ref": {"datum": "front", "offset": 0.0}, "width": 0.02, "depth": 0.02, "height": 0.01},
            {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.01], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.016}]},
            {"id": "cut1", "type": "extrude", "sketch": "sk1", "operation": "cut", "end": "blind", "depth": 0.004,
             "draft_angle": math.radians(30.0), "draft_outward": True, "flip_side_to_cut": True},
        ],
    }
    r1 = compile_ir_graph(g_as_is, tmp_path / "p01a_asis.FCStd", freecadcmd=cmd)
    assert r1["ok"] is True, r1
    assert abs(r1["baseline"]["volume_m3"] * 1e9 - 4000.0) < 1e-3

    # 2. Downward outer tapered cut (reversed=true -> real frustum kept on box top!)
    g_rev = json.loads(json.dumps(g_as_is))
    g_rev["nodes"][2]["reversed"] = True
    r2 = compile_ir_graph(g_rev, tmp_path / "p01a_rev.FCStd", freecadcmd=cmd)
    assert r2["ok"] is True, r2
    r0 = 8.0
    h = 4.0
    r_bot = r0 + h * math.tan(math.radians(30.0))
    v_frustum = math.pi * h / 3.0 * (r0 * r0 + r0 * r_bot + r_bot * r_bot)
    # Clamped by 20x20 box? r_bot = 8 + 2.3094 = 10.3094 > 10.0, so verify strictly < 4000 and > box_below + inner cylinder
    v_got = r2["baseline"]["volume_m3"] * 1e9
    assert 20.0 * 20.0 * 6.0 + math.pi * r0 * r0 * h < v_got < 4000.0
    assert v_got <= 20.0 * 20.0 * 6.0 + v_frustum + 1e-3


def test_v15_p0_1b_two_sided_thin_exact(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    g = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.04, "height": 0.02}]},
            {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.015,
             "end2": "blind", "depth2": 0.005, "thin": True, "thin_type": "two_direction",
             "thin_thickness": 0.003, "thin_thickness2": 0.002},
        ],
    }
    res = compile_ir_graph(g, tmp_path / "p01b.FCStd", freecadcmd=cmd)
    assert res["ok"] is True, res
    # Outer = (40+6)*(20+6) = 46*26 = 1196; Inner = (40-4)*(20-4) = 36*16 = 576; Area = 620 mm2; H = 15+5 = 20 mm -> 12400 mm3
    exp_m3 = 12400.0 * 1e-9
    assert abs(res["baseline"]["volume_m3"] - exp_m3) / exp_m3 < 1e-6
    assert abs(res["baseline"]["tight_bbox_m"]["min"][2] - (-0.005)) < 1e-6
    assert abs(res["baseline"]["tight_bbox_m"]["max"][2] - 0.015) < 1e-6


def test_v15_p0_2_region_anchors_2d_and_area_guard(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    area_ring = math.pi * (0.02**2 - 0.01**2)
    g = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [
                 {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.04},
                 {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02},
             ]},
            {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.01,
             "region_anchors": [{"interior_point": [0.015, 0.0], "excluded_points": [[0.0, 0.0]], "expected_area_m2": area_ring}]},
        ],
    }
    res = compile_ir_graph(g, tmp_path / "p02.FCStd", freecadcmd=cmd)
    assert res["ok"] is True, res
    exp_m3 = area_ring * 0.01
    assert abs(res["baseline"]["volume_m3"] - exp_m3) / exp_m3 < 1e-6

    # Negative check: mismatched expected_area_m2 must fail closed
    g_bad = json.loads(json.dumps(g))
    g_bad["nodes"][1]["region_anchors"][0]["expected_area_m2"] = area_ring * 0.5
    r_bad = compile_ir_graph(g_bad, tmp_path / "p02_bad.FCStd", freecadcmd=cmd)
    assert r_bad["ok"] is False


def test_v15_p0_3_virtual_sharp_l3_and_l4_edit(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    g = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "sketch_mode": "hybrid",
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [
                    {"eid": "e1", "kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.03, "y2": 0.0},
                    {"eid": "e2", "kind": "line", "x1": 0.03, "y1": 0.0, "x2": 0.04, "y2": 0.01},
                    {"eid": "e3", "kind": "line", "x1": 0.04, "y1": 0.01, "x2": 0.04, "y2": 0.03},
                    {"eid": "e4", "kind": "line", "x1": 0.04, "y1": 0.03, "x2": 0.0, "y2": 0.03},
                    {"eid": "e5", "type": "line", "kind": "line", "x1": 0.0, "y1": 0.03, "x2": 0.0, "y2": 0.0},
                ],
                "constraints": [
                    {"type": "horizontal", "refs": [{"eid": "e1", "point": "whole"}]},
                    {"type": "vertical", "refs": [{"eid": "e3", "point": "whole"}]},
                ],
                "dimensions": [
                    {
                        "type": "horizontal_distance",
                        "value": 0.04,
                        "unit": "m",
                        "driving": True,
                        "refs": [{"eid": "@origin", "point": "center"}, {"virtual_sharp": {"eid1": "e1", "eid2": "e3"}}],
                    }
                ],
                "intent_summary": {
                    "source_constraint_count": 2,
                    "source_dimension_count": 1,
                    "exported_constraint_count": 2,
                    "exported_dimension_count": 1,
                    "dropped_external_relations": 0,
                    "dropped_drift_constraints": 0,
                    "dropped_drift_dimensions": 0,
                    "dropped_unsupported_anchors": 0,
                    "auxiliary_added": 3,
                },
            },
            {"id": "e1_pad", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.008},
        ],
    }
    # Strip non-schema helper key "type" from e5
    g["nodes"][0]["profile"][4].pop("type", None)
    fcstd = tmp_path / "p03.FCStd"
    res = compile_ir_graph(g, fcstd, freecadcmd=cmd)
    assert res["ok"] is True, res
    # Area = 40*30 - 0.5*10*10 = 1150 mm2; volume = 1150 * 8 = 9200 mm3
    assert abs(res["baseline"]["volume_m3"] * 1e9 - 9200.0) < 1e-3
    di = res["design_intent_metrics"]
    assert di["constraints_retained"] == 2
    assert di["dimensions_retained"] == 1
    assert di["auxiliary_added"] >= 3

    params = inspect_editable_parameters(fcstd, freecadcmd=cmd)
    assert params["ok"] is True, params
    assert any(p["canonical"] == "sk1.dim_1" for p in params["parameters"]), params

    edited = tmp_path / "p03_edited.FCStd"
    edit = l4_edit_parameter(fcstd, "sk1.dim_1", 0.045, expected_before_m=0.04, output_fcstd=edited, freecadcmd=cmd)
    assert edit["ok"] is True, edit
    assert edit["saved_reloaded"] is True
    assert abs(edit["readback_after_m"] - 0.045) < 1e-6


def test_v15_p0_4_fillet_full_loop_edge_anchor(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    g = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02}]},
            {"id": "cyl1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.03},
            {"id": "fil1", "type": "fillet", "radius": 0.002,
             "edges": [{"kind": "circle", "near": [0.01, 0.0, 0.03], "radius": 0.01, "full_loop": True,
                        "adjacent_normals": [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]}]},
        ],
    }
    res = compile_ir_graph(g, tmp_path / "p04.FCStd", freecadcmd=cmd)
    assert res["ok"] is True, res
    # Analytical volume of R=10, H=30 cylinder with top edge fillet r=2:
    # Removed torus corner volume = 2*pi * [ r^2 * (R - r) + (1 - pi/4)*r^2 * ... ] -> exact Pappus:
    # Removed cross-section = r^2 - pi*r^2/4 = r^2*(1 - pi/4)
    # Centroid of removed corner from top-outer corner (R, H):
    #   dx = r - (r*(10-3*pi) ... ) easier via exact integral: R_c = R - r + r*(4/(3*pi)) -> Wait: corner centroid from arc center (R-r, H-r):
    #   int_square x dA = r^2 * (R - r/2); int_qcircle x dA = (pi*r^2/4) * (R - r + 4r/(3*pi))
    R, H, r = 10.0, 30.0, 2.0
    v_cyl = math.pi * R * R * H
    v_removed = 2.0 * math.pi * (r * r * (R - 0.5 * r) - (math.pi * r * r / 4.0) * (R - r + 4.0 * r / (3.0 * math.pi)))
    exp_mm3 = v_cyl - v_removed
    assert abs(res["baseline"]["volume_m3"] * 1e9 - exp_mm3) / exp_mm3 < 1e-6


def test_v15_p1_3_hybrid_base_brep_l3_l4_and_sha_guard(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    pkg = tmp_path / "hybrid_pkg"
    base_dir = pkg / "base"
    base_dir.mkdir(parents=True)
    step_sha = _export_box_step(base_dir / "part.step", cmd, lx=40.0, ly=20.0, lz=10.0)
    g = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "transfer_tier": "hybrid_brep",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "base1", "type": "base_brep", "step_file": "base/part.step", "step_sha256": step_sha,
             "step_units": "millimeters", "body_count": 1,
             "frame_anchor": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]}},
            {"id": "h1", "type": "hole", "point": [0.02, 0.01, 0.01], "axis": [0.0, 0.0, -1.0], "diameter": 0.006, "through": True},
        ],
    }
    fcstd = tmp_path / "p13.FCStd"
    res = compile_ir_graph(g, fcstd, package_root=pkg, freecadcmd=cmd)
    assert res["ok"] is True, res
    assert res["parametric_mode"] == "hybrid_brep"
    exp_mm3 = 40.0 * 20.0 * 10.0 - math.pi * 3.0**2 * 10.0
    assert abs(res["baseline"]["volume_m3"] * 1e9 - exp_mm3) / exp_mm3 < 1e-6

    # L4 edit hole diameter 0.006 -> 0.008 m
    edited = tmp_path / "p13_edited.FCStd"
    edit = l4_edit_parameter(fcstd, "h1_sk.diameter", 0.008, expected_before_m=0.006, output_fcstd=edited, freecadcmd=cmd)
    assert edit["ok"] is True, edit
    assert edit["saved_reloaded"] is True
    assert abs(edit["readback_after_m"] - 0.008) < 1e-6
    exp_after_mm3 = 40.0 * 20.0 * 10.0 - math.pi * 4.0**2 * 10.0
    got_after_m3 = edit["baseline"]["volume_m3"] if "baseline" in edit else edit["metrics"]["volume_m3"]
    assert abs(got_after_m3 * 1e9 - exp_after_mm3) / exp_after_mm3 < 1e-6

    # Negative check: tampered SHA-256 must fail closed
    g_bad = json.loads(json.dumps(g))
    g_bad["nodes"][0]["step_sha256"] = "0" * 64
    r_bad = compile_ir_graph(g_bad, tmp_path / "p13_bad.FCStd", package_root=pkg, freecadcmd=cmd)
    assert r_bad["ok"] is False


def _build_native_fcstd_for_v15(fc_path: Path, cmd: list[str], body_code: str) -> dict[str, Any]:
    script = f"""
import FreeCAD as App, Part, Sketcher, json, math
doc = App.newDocument("V15Exp")
{body_code}
doc.recompute()
doc.saveAs({str(fc_path)!r})
shp = target_obj.Shape
if getattr(shp, "Solids", None):
    shp = shp.Solids[0]
bb = shp.optimalBoundingBox()
com = shp.CenterOfMass
print("BASE_JSON:" + json.dumps({{
    "units": "meters",
    "density_kg_m3": 1000.0,
    "volume_m3": float(shp.Volume) * 1e-9,
    "surface_area_m2": float(shp.Area) * 1e-6,
    "center_of_mass_m": [float(com.x) * 1e-3, float(com.y) * 1e-3, float(com.z) * 1e-3],
    "tight_bbox_m": {{"min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
                     "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3]}},
}}))
"""
    run = run_headless(script, 60.0, cmd)
    assert run.get("success") and fc_path.is_file(), run
    line = next(ln for ln in (run.get("output") or "").splitlines() if ln.startswith("BASE_JSON:"))
    return json.loads(line.split("BASE_JSON:", 1)[1])


def test_v15_export_roundtrip_virtual_sharp(tmp_path: Path) -> None:
    import crosscad_ir as cx
    from freecad_mcp.crosscad.exporter import export_fcstd_to_ir

    cmd = _freecadcmd()
    fc_path = tmp_path / "exp_vs.FCStd"
    expected = _build_native_fcstd_for_v15(
        fc_path,
        cmd,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
sk.addGeometry(Part.LineSegment(App.Vector(0, 0, 0), App.Vector(30, 0, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(30, 0, 0), App.Vector(40, 10, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(40, 10, 0), App.Vector(40, 30, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(40, 30, 0), App.Vector(0, 30, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(0, 30, 0), App.Vector(0, 0, 0)), False)
for i in range(5):
    sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 5, 1))
sk.addConstraint(Sketcher.Constraint("Horizontal", 0))
sk.addConstraint(Sketcher.Constraint("Vertical", 2))
sk.addConstraint(Sketcher.Constraint("Horizontal", 3))
sk.addConstraint(Sketcher.Constraint("Vertical", 4))
pt_idx = sk.addGeometry(Part.Point(App.Vector(40, 0, 0)), True)
sk.addConstraint(Sketcher.Constraint("PointOnObject", pt_idx, 1, 0))
sk.addConstraint(Sketcher.Constraint("PointOnObject", pt_idx, 1, 2))
sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, pt_idx, 1, 40.0))
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 8.0
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    assert exp["ir"]["schema_version"] == "crosscad-ir/1.5"
    sk_n = next(n for n in exp["ir"]["nodes"] if n["type"] == "sketch")
    assert any(
        isinstance(r, dict) and "virtual_sharp" in r
        for d in sk_n.get("dimensions", [])
        for r in d.get("refs", [])
    ), sk_n
    assert sk_n["intent_summary"]["dropped_unsupported_anchors"] == 0, sk_n["intent_summary"]
    rt = compile_ir_graph(exp["ir"], tmp_path / "exp_vs_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    cmp_res = cx.baseline.compare(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_v15_export_roundtrip_fillet_full_loop_and_adjacent_normals(tmp_path: Path) -> None:
    import crosscad_ir as cx
    from freecad_mcp.crosscad.exporter import export_fcstd_to_ir

    cmd = _freecadcmd()
    fc_path = tmp_path / "exp_loop_fil.FCStd"
    expected = _build_native_fcstd_for_v15(
        fc_path,
        cmd,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
sk.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 15.0), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 20.0
doc.recompute()
top_edges = [f"Edge{i}" for i, e in enumerate(pad.Shape.Edges, 1) if "circle" in type(e.Curve).__name__.lower() and abs(e.CenterOfMass.z - 20.0) < 0.1]
assert top_edges
fil = body.newObject("PartDesign::Fillet", "Fillet")
fil.Base = (pad, top_edges)
fil.Radius = 2.0
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    assert exp["ir"]["schema_version"] == "crosscad-ir/1.5"
    fil_n = next(n for n in exp["ir"]["nodes"] if n["type"] == "fillet")
    anc = fil_n["edges"][0]
    assert anc.get("full_loop") is True, anc
    assert anc.get("adjacent_normals") == [[0.0, 0.0, 1.0]], anc
    rt = compile_ir_graph(exp["ir"], tmp_path / "exp_loop_fil_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    cmp_res = cx.baseline.compare(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_v15_export_roundtrip_two_sided_pad(tmp_path: Path) -> None:
    import crosscad_ir as cx
    from freecad_mcp.crosscad.exporter import export_fcstd_to_ir

    cmd = _freecadcmd()
    fc_path = tmp_path / "exp_twosided.FCStd"
    expected = _build_native_fcstd_for_v15(
        fc_path,
        cmd,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
sk.addGeometry(Part.LineSegment(App.Vector(-20, -10, 0), App.Vector(20, -10, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(20, -10, 0), App.Vector(20, 10, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(20, 10, 0), App.Vector(-20, 10, 0)), False)
sk.addGeometry(Part.LineSegment(App.Vector(-20, 10, 0), App.Vector(-20, -10, 0)), False)
for i in range(4):
    sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
if hasattr(pad, "SideType") and "Two sides" in pad.getEnumerationsOfProperty("SideType"):
    pad.SideType = "Two sides"
else:
    pad.Type = "TwoLengths"
pad.Length = 15.0
pad.Length2 = 5.0
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    assert exp["ir"]["schema_version"] == "crosscad-ir/1.5"
    exts = [n for n in exp["ir"]["nodes"] if n["type"] == "extrude"]
    assert len(exts) == 1, exts
    assert abs(exts[0]["depth"] - 0.015) < 1e-9, exts[0]
    assert exts[0].get("end2") == "blind", exts[0]
    assert abs(exts[0]["depth2"] - 0.005) < 1e-9, exts[0]
    rt = compile_ir_graph(exp["ir"], tmp_path / "exp_twosided_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    cmp_res = cx.baseline.compare(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res
