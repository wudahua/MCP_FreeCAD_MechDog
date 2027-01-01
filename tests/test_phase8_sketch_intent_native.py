"""Native FreeCAD tests for Phase 8 Step 8.3 sketch design intent interop & rollback sandbox."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any

import pytest

from freecad_mcp.crosscad.baseline import compare_against_baseline
from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.crosscad.l4_edit import l4_edit_parameter
from freecad_mcp.headless import run_headless

ENV_CMD = os.environ.get("FREECAD_TEST_COMMAND")
if ENV_CMD:
    COMMAND: list[str] = json.loads(ENV_CMD)
else:
    pytest.skip("FREECAD_TEST_COMMAND not set", allow_module_level=True)


def _link_arm_ir(
    *,
    pitch_m: float = 0.12,
    pin_dia_m: float = 0.012,
    outer_r_m: float = 0.015,
    depth_m: float = 0.008,
    extra_constraints: list[dict[str, Any]] | None = None,
    extra_dimensions: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    constrs: list[dict[str, Any]] = [
        {"type": "coincident", "refs": [{"eid": "c_left", "point": "center"}, {"eid": "@origin", "point": "center"}]},
        {"type": "concentric", "refs": [{"eid": "c_left", "point": "center"}, {"eid": "a_left", "point": "center"}]},
        {"type": "concentric", "refs": [{"eid": "c_right", "point": "center"}, {"eid": "a_right", "point": "center"}]},
        {"type": "coincident", "refs": [{"eid": "axis_mid", "point": "start"}, {"eid": "c_left", "point": "center"}]},
        {"type": "coincident", "refs": [{"eid": "axis_mid", "point": "end"}, {"eid": "c_right", "point": "center"}]},
        {"type": "horizontal", "refs": [{"eid": "axis_mid"}]},
        {"type": "coincident", "refs": [{"eid": "l_top", "point": "start"}, {"eid": "a_left", "point": "start"}]},
        {"type": "coincident", "refs": [{"eid": "l_top", "point": "end"}, {"eid": "a_right", "point": "end"}]},
        {"type": "coincident", "refs": [{"eid": "l_bot", "point": "start"}, {"eid": "a_right", "point": "start"}]},
        {"type": "coincident", "refs": [{"eid": "l_bot", "point": "end"}, {"eid": "a_left", "point": "end"}]},
        {"type": "tangent", "refs": [{"eid": "l_top"}, {"eid": "a_left"}]},
        {"type": "tangent", "refs": [{"eid": "l_top"}, {"eid": "a_right"}]},
        {"type": "tangent", "refs": [{"eid": "l_bot"}, {"eid": "a_right"}]},
        {"type": "tangent", "refs": [{"eid": "l_bot"}, {"eid": "a_left"}]},
        {"type": "equal_radius", "refs": [{"eid": "a_left"}, {"eid": "a_right"}]},
        {"type": "equal_radius", "refs": [{"eid": "c_left"}, {"eid": "c_right"}]},
        {"type": "symmetric", "refs": [{"eid": "l_top", "point": "mid"}, {"eid": "l_bot", "point": "mid"}, {"eid": "axis_mid"}]},
    ]
    dims: list[dict[str, Any]] = [
        {
            "name": "D_hole_pitch",
            "type": "horizontal_distance",
            "value": pitch_m,
            "unit": "m",
            "driving": True,
            "refs": [{"eid": "c_left", "point": "center"}, {"eid": "c_right", "point": "center"}],
        },
        {
            "name": "D_pin_dia",
            "type": "diameter",
            "value": pin_dia_m,
            "unit": "m",
            "driving": True,
            "refs": [{"eid": "c_left"}],
        },
        {
            "name": "D_outer_r",
            "type": "radius",
            "value": outer_r_m,
            "unit": "m",
            "driving": True,
            "refs": [{"eid": "a_left"}],
        },
    ]
    if extra_constraints:
        constrs.extend(extra_constraints)
    if extra_dimensions:
        dims.extend(extra_dimensions)
    return {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "source_cad": "solidworks",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {
                "id": "sk_arm_outer",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {
                    "origin": [0.0, 0.0, 0.0],
                    "xdir": [1.0, 0.0, 0.0],
                    "ydir": [0.0, 1.0, 0.0],
                },
                "sketch_mode": "hybrid",
                "profile": [
                    {"eid": "c_left", "kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": pin_dia_m},
                    {"eid": "c_right", "kind": "circle", "cx": pitch_m, "cy": 0.0, "diameter": pin_dia_m},
                    {
                        "eid": "a_left",
                        "kind": "arc",
                        "cx": 0.0,
                        "cy": 0.0,
                        "x1": 0.0,
                        "y1": outer_r_m,
                        "x2": 0.0,
                        "y2": -outer_r_m,
                        "dir": 1,
                    },
                    {
                        "eid": "a_right",
                        "kind": "arc",
                        "cx": pitch_m,
                        "cy": 0.0,
                        "x1": pitch_m,
                        "y1": -outer_r_m,
                        "x2": pitch_m,
                        "y2": outer_r_m,
                        "dir": 1,
                    },
                    {"eid": "l_top", "kind": "line", "x1": 0.0, "y1": outer_r_m, "x2": pitch_m, "y2": outer_r_m},
                    {"eid": "l_bot", "kind": "line", "x1": pitch_m, "y1": -outer_r_m, "x2": 0.0, "y2": -outer_r_m},
                    {
                        "eid": "axis_mid",
                        "kind": "line",
                        "x1": 0.0,
                        "y1": 0.0,
                        "x2": pitch_m,
                        "y2": 0.0,
                        "construction": True,
                    },
                ],
                "constraints": constrs,
                "dimensions": dims,
                "intent_summary": {
                    "source_is_fully_defined": True,
                    "source_constraint_count": len(constrs),
                    "source_dimension_count": len(dims),
                    "exported_constraint_count": len(constrs),
                    "exported_dimension_count": len(dims),
                    "dropped_external_relations": 0,
                    "dropped_drift_constraints": 0,
                    "dropped_drift_dimensions": 0,
                },
            },
            {
                "id": "pad_arm",
                "type": "extrude",
                "sketch": "sk_arm_outer",
                "operation": "boss",
                "end": "blind",
                "depth": depth_m,
            },
        ],
    }


def test_phase8_link_arm_l3_design_intent_metrics_and_strip_parity(tmp_path: Path) -> None:
    """8Bar_Elevator link arm builds with constraints, matches apply_sketch_intent=False, and reports metrics."""
    ir = _link_arm_ir(pitch_m=0.12, pin_dia_m=0.012, outer_r_m=0.015, depth_m=0.008)
    rt_fast = compile_ir_graph(
        ir, tmp_path / "arm_fast.FCStd", freecadcmd=COMMAND, apply_sketch_intent=False
    )
    assert rt_fast["ok"], rt_fast

    rt_intent = compile_ir_graph(
        ir, tmp_path / "arm_intent.FCStd", freecadcmd=COMMAND, apply_sketch_intent=True
    )
    assert rt_intent["ok"], rt_intent
    assert compare_against_baseline(rt_fast["baseline"], rt_intent["baseline"])["verdict"] == "PASS_CORE_STRICT"

    metrics = rt_intent["design_intent_metrics"]
    assert metrics["sketches_total"] == 1
    assert metrics["fully_defined_sketches"] == 1, metrics
    assert metrics["dimensions_retained"] == 3
    assert metrics["dimensions_exported"] == 3
    assert metrics["dimensions_rolled_back"] == 0
    assert metrics["constraints_retained"] >= 15, metrics
    assert metrics["auxiliary_added"] == 0
    sk_m = metrics["sketches"][0]
    assert sk_m["dof"] == 0
    assert sk_m["max_displacement_m"] <= 1e-6


def test_phase8_link_arm_l4_edit_chirality_and_dof_invariance(tmp_path: Path) -> None:
    """Step 8.4: editing D_hole_pitch 0.12 -> 0.15 m keeps tangency, chirality sign, and DoF unchanged."""
    fc_in = tmp_path / "arm_l4_in.FCStd"
    fc_out = tmp_path / "arm_l4_out.FCStd"
    ir = _link_arm_ir(pitch_m=0.12, pin_dia_m=0.012, outer_r_m=0.015, depth_m=0.008)
    rt = compile_ir_graph(ir, fc_in, freecadcmd=COMMAND, apply_sketch_intent=True)
    assert rt["ok"], rt
    assert rt["parametric_mode"] == "sketch_intent_partdesign", rt

    edited = l4_edit_parameter(
        fc_in,
        "sk_arm_outer.D_hole_pitch",
        0.15,
        expected_before_m=0.12,
        output_fcstd=fc_out,
        freecadcmd=COMMAND,
    )
    assert edited["ok"], edited
    assert edited["saved_reloaded"] is True
    assert abs(edited["readback_after_m"] - 0.15) < 1e-6

    inv = edited["sketch_invariants"]
    assert inv["chirality_preserved"] is True, inv
    assert inv["dof_before"] == 0 and inv["dof_after"] == 0, inv
    assert inv["dof_unchanged"] is True, inv

    # Analytic volume for 150 mm pitch, R=15 mm outer, d=12 mm (r=6 mm) holes, t=8 mm
    expected_vol_m3 = (
        math.pi * (0.015 ** 2) + 0.15 * 0.030 - 2.0 * math.pi * (0.006 ** 2)
    ) * 0.008
    assert abs(edited["volume_after_m3"] - expected_vol_m3) / expected_vol_m3 < 1e-4


def test_phase8_single_constraint_rollback_sandbox(tmp_path: Path) -> None:
    """Conflicting / >1e-6 m drifting constraint or dim rolls back individually without corrupting geometry."""
    ir_clean = _link_arm_ir(pitch_m=0.12, pin_dia_m=0.012, outer_r_m=0.015, depth_m=0.008)
    rt_clean = compile_ir_graph(ir_clean, tmp_path / "clean.FCStd", freecadcmd=COMMAND, apply_sketch_intent=False)
    assert rt_clean["ok"], rt_clean

    # 1. L2-valid graph with redundant constraints -> Planegcs sandbox rolls them back
    ir_red = _link_arm_ir(
        pitch_m=0.12,
        pin_dia_m=0.012,
        outer_r_m=0.015,
        depth_m=0.008,
        extra_constraints=[
            {"type": "horizontal", "refs": [{"eid": "axis_mid"}]},
            {"type": "equal_radius", "refs": [{"eid": "a_left"}, {"eid": "a_right"}]},
        ],
    )
    rt_red = compile_ir_graph(ir_red, tmp_path / "red_rolled_back.FCStd", freecadcmd=COMMAND, apply_sketch_intent=True)
    assert rt_red["ok"], rt_red
    assert compare_against_baseline(rt_clean["baseline"], rt_red["baseline"])["verdict"] == "PASS_CORE_STRICT"
    m_red = rt_red["design_intent_metrics"]
    assert m_red["constraints_rolled_back"] >= 2, m_red
    assert m_red["dimensions_retained"] == 3, m_red
    assert m_red["auxiliary_added"] == 0, m_red

    # 2. Direct worker call bypassing L0 with conflicting constraint + >1e-6 m drifting dimension
    ir_bad = _link_arm_ir(
        pitch_m=0.12,
        pin_dia_m=0.012,
        outer_r_m=0.015,
        depth_m=0.008,
        extra_constraints=[
            {"type": "vertical", "refs": [{"eid": "l_top"}]},
        ],
        extra_dimensions=[
            {
                "name": "D_bad_pitch",
                "type": "horizontal_distance",
                "value": 0.145,
                "unit": "m",
                "driving": True,
                "refs": [{"eid": "c_left", "point": "center"}, {"eid": "c_right", "point": "center"}],
            }
        ],
    )
    worker = Path(__file__).resolve().parents[1] / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"
    job_p = tmp_path / "bad_job.json"
    res_p = tmp_path / "bad_res.json"
    out_fc = tmp_path / "bad_rolled_back.FCStd"
    job_p.write_text(
        json.dumps({"graph": ir_bad, "out_fcstd": str(out_fc), "out_result": str(res_p), "apply_sketch_intent": True}),
        encoding="utf-8",
    )
    run = run_headless(f"import runpy; ns = runpy.run_path({str(worker)!r}); ns['run_job']({str(job_p)!r})", 120.0, COMMAND)
    assert run.get("success") and res_p.is_file(), run
    rt_bad = json.loads(res_p.read_text(encoding="utf-8"))
    assert rt_bad["ok"], rt_bad
    assert compare_against_baseline(rt_clean["baseline"], rt_bad["baseline"])["verdict"] == "PASS_CORE_STRICT"

    metrics = rt_bad["design_intent_metrics"]
    assert metrics["constraints_rolled_back"] >= 1, metrics
    assert metrics["dimensions_rolled_back"] >= 1, metrics
    assert metrics["constraints_retained"] >= 15, metrics
    assert metrics["dimensions_retained"] == 3, metrics
    assert metrics["auxiliary_added"] == 0, metrics


def test_phase8_native_export_constraints_and_strict_verify_export(tmp_path: Path) -> None:
    """Native Sketcher constraints export with eid/intent_summary, pass strict verify_export, and round-trip."""
    fc_path = tmp_path / "native_intent_plate.FCStd"
    meta_path = fc_path.with_suffix(".meta.json")
    snippet = f"""
import json
import FreeCAD as App, Part, Sketcher

doc = App.newDocument("IntentPlate")
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "PlateSk")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(-20, -10, 0), App.Vector(20, -10, 0), App.Vector(20, 10, 0), App.Vector(-20, 10, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
# Construction centerline for symmetric constraint
g_cl = sk.addGeometry(Part.LineSegment(App.Vector(-25, 0, 0), App.Vector(25, 0, 0)), True)
g_hole = sk.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 4.0), False)
for i in range(4):
    sk.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
sk.addConstraint(Sketcher.Constraint("Horizontal", 0))
sk.addConstraint(Sketcher.Constraint("Vertical", 1))
sk.addConstraint(Sketcher.Constraint("Horizontal", 2))
sk.addConstraint(Sketcher.Constraint("Vertical", 3))
sk.addConstraint(Sketcher.Constraint("Symmetric", 0, 1, 3, 1, g_cl))
sk.addConstraint(Sketcher.Constraint("Coincident", g_hole, 3, -1, 1))
# Reference X axis (GeoId=-1, PosId=0) -> unsupported axis anchor, must be dropped & disclosed
sk.addConstraint(Sketcher.Constraint("PointOnObject", g_cl, 1, -1))
cw = sk.addConstraint(Sketcher.Constraint("DistanceX", 0, 1, 0, 2, 40.0))
sk.renameConstraint(cw, "PlateSk__width")
ch = sk.addConstraint(Sketcher.Constraint("DistanceY", 1, 1, 1, 2, 20.0))
sk.renameConstraint(ch, "PlateSk__height")
cd = sk.addConstraint(Sketcher.Constraint("Diameter", g_hole, 8.0))
sk.renameConstraint(cd, "PlateSk__hole_d")
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 10.0
body.Tip = pad
doc.recompute()
doc.saveAs({str(fc_path)!r})
sh = body.Shape
bb = sh.optimalBoundingBox()
c = sh.Solids[0].CenterOfMass
meta = {{
    "volume_m3": float(sh.Volume) * 1e-9,
    "surface_area_m2": float(sh.Area) * 1e-6,
    "center_of_mass_m": [float(c.x) * 1e-3, float(c.y) * 1e-3, float(c.z) * 1e-3],
    "tight_bbox_m": {{
        "min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
        "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3],
    }},
    "bbox_is_conservative": False,
    "density_kg_m3": 1000.0,
}}
with open({str(meta_path)!r}, "w", encoding="utf-8") as f:
    json.dump(meta, f)
App.closeDocument(doc.Name)
"""
    run = run_headless(snippet, 60.0, COMMAND)
    assert run.get("success") and meta_path.is_file(), run
    expected = json.loads(meta_path.read_text(encoding="utf-8"))

    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["export_verify"]["ok"] is True
    assert exp["export_verify"]["intent_audit"]["silent_drop_sketch_ids"] == []

    sk_nodes = [n for n in exp["ir"]["nodes"] if n["type"] == "sketch"]
    assert len(sk_nodes) == 1
    skn = sk_nodes[0]
    assert skn["sketch_mode"] == "hybrid"
    assert all("eid" in p for p in skn["profile"])
    assert any(p.get("construction") for p in skn["profile"])
    assert not any(c.get("type") == "fix" for c in skn.get("constraints", []))
    summ = skn["intent_summary"]
    assert summ["exported_dimension_count"] == 3
    assert summ["dropped_external_relations"] >= 1
    assert summ["dropped_unsupported_anchors"] >= 1

    # Round-trip the exported constrained IR back into FreeCAD
    rt = compile_ir_graph(exp["ir"], tmp_path / "native_intent_plate_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    assert compare_against_baseline(expected, rt["baseline"])["verdict"] == "PASS_CORE_STRICT"


def test_v062_line_distance_vertex_weld_auxiliary_and_l4_edit(tmp_path: Path) -> None:
    """v0.6.2: point-to-line line_distance, vertex-weld auxiliary_added, and L4 edit closure."""
    ir = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {
                "id": "n1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "sketch_mode": "hybrid",
                "profile": [
                    {"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.04, "y2": 0.0, "eid": "e1"},
                    {"kind": "line", "x1": 0.04, "y1": 0.0, "x2": 0.04, "y2": 0.02, "eid": "e2"},
                    {"kind": "line", "x1": 0.04, "y1": 0.02, "x2": 0.0, "y2": 0.02, "eid": "e3"},
                    {"kind": "line", "x1": 0.0, "y1": 0.02, "x2": 0.0, "y2": 0.0, "eid": "e4"},
                    {"kind": "circle", "cx": 0.02, "cy": 0.01, "diameter": 0.006, "eid": "e5"},
                ],
                "constraints": [
                    {"type": "horizontal", "refs": [{"eid": "e1", "point": "whole"}]},
                    {"type": "vertical", "refs": [{"eid": "e2", "point": "whole"}]},
                    {"type": "horizontal", "refs": [{"eid": "e3", "point": "whole"}]},
                    {"type": "vertical", "refs": [{"eid": "e4", "point": "whole"}]},
                    {"type": "fix", "refs": [{"eid": "e1", "point": "start"}]},
                ],
                "dimensions": [
                    {
                        "type": "length",
                        "value": 0.04,
                        "unit": "m",
                        "refs": [{"eid": "e1", "point": "whole"}],
                        "driving": True,
                        "name": "D_len",
                    },
                    {
                        "type": "line_distance",
                        "value": 0.01,
                        "unit": "m",
                        "refs": [{"eid": "e5", "point": "center"}, {"eid": "e1", "point": "whole"}],
                        "driving": True,
                        "name": "D_hole_y",
                    },
                ],
                "intent_summary": {
                    "source_is_fully_defined": False,
                    "source_constraint_count": 5,
                    "source_dimension_count": 2,
                    "exported_constraint_count": 5,
                    "exported_dimension_count": 2,
                    "dropped_external_relations": 0,
                    "dropped_drift_constraints": 0,
                    "dropped_drift_dimensions": 0,
                },
            },
            {"id": "n2", "type": "extrude", "sketch": "n1", "operation": "boss", "end": "blind", "depth": 0.01},
        ],
    }
    fc_in = tmp_path / "weld_in.FCStd"
    fc_out = tmp_path / "weld_out.FCStd"
    rt = compile_ir_graph(ir, fc_in, freecadcmd=COMMAND, apply_sketch_intent=True)
    assert rt["ok"], rt
    assert rt["parametric_mode"] == "sketch_intent_partdesign"
    dim = rt["design_intent_metrics"]
    assert dim["dimensions_retained"] == 2 and dim["dimensions_rolled_back"] == 0, dim
    assert dim["auxiliary_added"] >= 3, dim
    assert dim["constraints_retained"] <= dim["constraints_exported"], dim

    ed = l4_edit_parameter(
        fc_in, "n1.D_len", 0.05, expected_before_m=0.04, output_fcstd=fc_out, freecadcmd=COMMAND
    )
    assert ed["ok"] and ed["saved_reloaded"] is True, ed
    assert math.isclose(ed["volume_after_m3"] - ed["volume_before_m3"], 0.01 * 0.02 * 0.01, rel_tol=1e-5)


def test_v062_mirror_in_sketch_intent_partdesign_and_boundary_fillet(tmp_path: Path) -> None:
    """v0.6.2: PartDesign::Mirrored in sketch_intent_partdesign and L4 edit regeneration."""
    ir = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {
                "id": "n1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "sketch_mode": "hybrid",
                "profile": [
                    {"kind": "line", "x1": -0.02, "y1": -0.01, "x2": 0.02, "y2": -0.01, "eid": "e1"},
                    {"kind": "line", "x1": 0.02, "y1": -0.01, "x2": 0.02, "y2": 0.01, "eid": "e2"},
                    {"kind": "line", "x1": 0.02, "y1": 0.01, "x2": -0.02, "y2": 0.01, "eid": "e3"},
                    {"kind": "line", "x1": -0.02, "y1": 0.01, "x2": -0.02, "y2": -0.01, "eid": "e4"},
                ],
                "constraints": [
                    {"type": "coincident", "refs": [{"eid": "e1", "point": "end"}, {"eid": "e2", "point": "start"}]},
                    {"type": "coincident", "refs": [{"eid": "e2", "point": "end"}, {"eid": "e3", "point": "start"}]},
                    {"type": "coincident", "refs": [{"eid": "e3", "point": "end"}, {"eid": "e4", "point": "start"}]},
                    {"type": "coincident", "refs": [{"eid": "e4", "point": "end"}, {"eid": "e1", "point": "start"}]},
                    {"type": "horizontal", "refs": [{"eid": "e1", "point": "whole"}]},
                    {"type": "vertical", "refs": [{"eid": "e2", "point": "whole"}]},
                    {"type": "horizontal", "refs": [{"eid": "e3", "point": "whole"}]},
                    {"type": "vertical", "refs": [{"eid": "e4", "point": "whole"}]},
                    {"type": "fix", "refs": [{"eid": "e1", "point": "start"}]},
                ],
                "dimensions": [
                    {
                        "type": "length",
                        "value": 0.04,
                        "unit": "m",
                        "refs": [{"eid": "e1", "point": "whole"}],
                        "driving": True,
                        "name": "D_width",
                    },
                    {
                        "type": "length",
                        "value": 0.02,
                        "unit": "m",
                        "refs": [{"eid": "e2", "point": "whole"}],
                        "driving": True,
                        "name": "D_height",
                    },
                ],
            },
            {"id": "n2", "type": "extrude", "sketch": "n1", "operation": "boss", "end": "mid_plane", "depth": 0.008},
            {
                "id": "n3",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.004},
                "frame": {"origin": [0.0, 0.0, 0.004], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "sketch_mode": "hybrid",
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.006, "eid": "c1"}],
                "constraints": [{"type": "fix", "refs": [{"eid": "c1", "point": "center"}]}],
                "dimensions": [
                    {
                        "type": "diameter",
                        "value": 0.006,
                        "unit": "m",
                        "refs": [{"eid": "c1", "point": "whole"}],
                        "driving": True,
                        "name": "D_pocket",
                    },
                ],
            },
            {"id": "n4", "type": "extrude", "sketch": "n3", "operation": "cut", "end": "blind", "depth": 0.001, "reversed": True},
            {"id": "n5", "type": "mirror", "plane": {"datum": "front"}, "features": ["n4"]},
        ],
    }
    fc_in = tmp_path / "mir_in.FCStd"
    fc_out = tmp_path / "mir_out.FCStd"
    rt = compile_ir_graph(ir, fc_in, freecadcmd=COMMAND, apply_sketch_intent=True)
    assert rt["ok"], rt
    assert rt["parametric_mode"] == "sketch_intent_partdesign"
    expected_v0 = 0.04 * 0.02 * 0.008 - 2.0 * math.pi * (0.003 ** 2) * 0.001
    assert math.isclose(rt["baseline"]["volume_m3"], expected_v0, rel_tol=1e-5)

    ed = l4_edit_parameter(
        fc_in, "n1.D_width", 0.05, expected_before_m=0.04, output_fcstd=fc_out, freecadcmd=COMMAND
    )
    assert ed["ok"] and ed["saved_reloaded"] is True, ed
    expected_v1 = 0.05 * 0.02 * 0.008 - 2.0 * math.pi * (0.003 ** 2) * 0.001
    assert math.isclose(ed["volume_after_m3"], expected_v1, rel_tol=1e-5)

    # Boundary fillet on a thin flange (micro-backoff tolerated & disclosed if needed)
    fil_ir = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {"id": "b1", "type": "box", "width": 0.02, "depth": 0.01, "height": 0.004},
            {
                "id": "f1",
                "type": "fillet",
                "radius": 0.002,
                "edges": [{"near": [0.01, 0.0, 0.004], "kind": "line", "length": 0.01}],
            },
        ],
    }
    fil_res = compile_ir_graph(fil_ir, tmp_path / "bfil.FCStd", freecadcmd=COMMAND)
    assert fil_res["ok"], fil_res
