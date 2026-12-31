"""Native FreeCAD tests for metadata-free generic .FCStd -> CrossCAD-IR 1.4 export."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.baseline import compare_against_baseline
from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.headless import run_headless

ENV_CMD = os.environ.get("FREECAD_TEST_COMMAND")
if ENV_CMD:
    COMMAND: list[str] = json.loads(ENV_CMD)
else:
    pytest.skip("FREECAD_TEST_COMMAND not set", allow_module_level=True)


def _build_native_fcstd(fcstd_path: Path, body_code: str) -> dict:
    """Create a metadata-free native .FCStd in FreeCADCmd and return its measured SI baseline."""
    out_meta = fcstd_path.with_suffix(".meta.json")
    snippet = f"""
import json
import FreeCAD as App
import Part
import Sketcher

doc = App.newDocument("NativeTest")
{body_code}
doc.recompute()
doc.saveAs({str(fcstd_path)!r})
res_obj = target_obj
sh = res_obj.Shape
bb = sh.optimalBoundingBox()
meta = {{
    "volume_m3": float(sh.Volume) * 1e-9 if len(sh.Solids) > 0 else None,
    "surface_area_m2": float(sh.Area) * 1e-6,
    "tight_bbox_m": {{
        "min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
        "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3],
    }},
    "bbox_is_conservative": False,
}}
if len(sh.Solids) > 0:
    c = sh.Solids[0].CenterOfMass
    meta["center_of_mass_m"] = [float(c.x) * 1e-3, float(c.y) * 1e-3, float(c.z) * 1e-3]
    meta["density_kg_m3"] = 1000.0
else:
    fa_sum = sum(float(f.Area) for f in sh.Faces)
    cx = sum(float(f.Area) * float(f.CenterOfMass.x) for f in sh.Faces) / fa_sum
    cy = sum(float(f.Area) * float(f.CenterOfMass.y) for f in sh.Faces) / fa_sum
    cz = sum(float(f.Area) * float(f.CenterOfMass.z) for f in sh.Faces) / fa_sum
    meta["area_centroid_m"] = [cx * 1e-3, cy * 1e-3, cz * 1e-3]
    meta["solid_count"] = 0
with open({str(out_meta)!r}, "w", encoding="utf-8") as f:
    json.dump(meta, f)
App.closeDocument(doc.Name)
"""
    run = run_headless(snippet, 60.0, COMMAND)
    assert run.get("success") and out_meta.is_file(), run
    return json.loads(out_meta.read_text(encoding="utf-8"))


def test_generic_export_partdesign_pad_pocket_fillet_chamfer_roundtrip(tmp_path: Path) -> None:
    fc_path = tmp_path / "native_pd.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]

sk1 = body.newObject("Sketcher::SketchObject", "Sketch")
sk1.AttachmentSupport = [(xy, "")]
sk1.MapMode = "FlatFace"
pts = [App.Vector(-25, -15, 0), App.Vector(25, -15, 0), App.Vector(25, 15, 0), App.Vector(-25, 15, 0)]
for i in range(4):
    sk1.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk1
pad.Length = 12.0
doc.recompute()

sk2 = body.newObject("Sketcher::SketchObject", "Sketch001")
sk2.AttachmentSupport = [(xy, "")]
sk2.MapMode = "FlatFace"
sk2.addGeometry(Part.Circle(App.Vector(-8, 0, 0), App.Vector(0, 0, 1), 5.0), False)
pkt_t = body.newObject("PartDesign::Pocket", "Pocket")
pkt_t.Profile = sk2
pkt_t.Type = "ThroughAll"
pkt_t.Reversed = True
doc.recompute()

sk3 = body.newObject("Sketcher::SketchObject", "Sketch002")
sk3.AttachmentSupport = [(xy, "")]
sk3.MapMode = "FlatFace"
sk3.AttachmentOffset = App.Placement(App.Vector(0, 0, 12.0), App.Rotation())
sk3.addGeometry(Part.Circle(App.Vector(10, 0, 0), App.Vector(0, 0, 1), 4.0), False)
pkt_b = body.newObject("PartDesign::Pocket", "Pocket001")
pkt_b.Profile = sk3
pkt_b.Type = "Length"
pkt_b.Length = 5.0
pkt_b.Reversed = False
doc.recompute()

# Pick one vertical outer edge at (25, 15, 6) for Fillet and one at (-25, -15, 6) for Chamfer
v_fil = Part.Vertex(App.Vector(25, 15, 6))
e_fil = min(range(1, len(pkt_b.Shape.Edges) + 1), key=lambda i: v_fil.distToShape(pkt_b.Shape.Edges[i - 1])[0])
fil = body.newObject("PartDesign::Fillet", "Fillet")
fil.Base = (pkt_b, [f"Edge{e_fil}"])
fil.Radius = 3.0
doc.recompute()

v_chm = Part.Vertex(App.Vector(-25, -15, 6))
e_chm = min(range(1, len(fil.Shape.Edges) + 1), key=lambda i: v_chm.distToShape(fil.Shape.Edges[i - 1])[0])
chm = body.newObject("PartDesign::Chamfer", "Chamfer")
chm.Base = (fil, [f"Edge{e_chm}"])
chm.Size = 2.0
doc.recompute()
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    assert exp["ir"]["schema_version"] == "crosscad-ir/1.4"
    rt = compile_ir_graph(exp["ir"], tmp_path / "native_pd_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_partdesign_revolve_and_polar_pattern_roundtrip(tmp_path: Path) -> None:
    fc_path = tmp_path / "native_rev_pat.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xz = [o for o in body.Origin.OriginFeatures if o.Role == "XZ_Plane"][0]
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
z_ax = [o for o in body.Origin.OriginFeatures if o.Role == "Z_Axis"][0]

sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xz, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(5, 0, 0), App.Vector(25, 0, 0), App.Vector(25, 10, 0), App.Vector(5, 10, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
rev = body.newObject("PartDesign::Revolution", "Revolution")
rev.Profile = sk
rev.ReferenceAxis = (z_ax, [""])
rev.Angle = 360.0
doc.recompute()

sk_h = body.newObject("Sketcher::SketchObject", "Sketch001")
sk_h.AttachmentSupport = [(xy, "")]
sk_h.MapMode = "FlatFace"
sk_h.addGeometry(Part.Circle(App.Vector(15, 0, 0), App.Vector(0, 0, 1), 3.0), False)
pkt = body.newObject("PartDesign::Pocket", "Pocket")
pkt.Profile = sk_h
pkt.Type = "ThroughAll"
pkt.Reversed = True
doc.recompute()

pat = body.newObject("PartDesign::PolarPattern", "PolarPattern")
pat.Originals = [pkt]
pat.Axis = (z_ax, [""])
pat.Angle = 360.0
pat.Occurrences = 4
body.Tip = pat
doc.recompute()
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "native_rev_pat_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_part_csg_tree_roundtrip(tmp_path: Path) -> None:
    fc_path = tmp_path / "native_csg.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
b = doc.addObject("Part::Box", "BaseBox")
b.Length = 40.0
b.Width = 20.0
b.Height = 10.0
b.Placement = App.Placement(App.Vector(5, 3, 0), App.Rotation())

boss = doc.addObject("Part::Cylinder", "BossCyl")
boss.Radius = 6.0
boss.Height = 18.0
boss.Placement = App.Placement(App.Vector(25, 13, 0), App.Rotation())

fused = doc.addObject("Part::Fuse", "Fused")
fused.Base = b
fused.Tool = boss

hole = doc.addObject("Part::Cylinder", "HoleCyl")
hole.Radius = 3.0
hole.Height = 25.0
hole.Placement = App.Placement(App.Vector(25, 13, -2), App.Rotation())

cut = doc.addObject("Part::Cut", "CutResult")
cut.Base = fused
cut.Tool = hole
doc.recompute()

v_edge = Part.Vertex(App.Vector(5, 3, 5))
e_idx = min(range(1, len(cut.Shape.Edges) + 1), key=lambda i: v_edge.distToShape(cut.Shape.Edges[i - 1])[0])
fil = doc.addObject("Part::Fillet", "EdgeFillet")
fil.Base = cut
fil.Edges = [(e_idx, 2.0, 2.0)]
doc.recompute()
target_obj = fil
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "native_csg_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_open_sheet_extrusion_roundtrip(tmp_path: Path) -> None:
    fc_path = tmp_path / "native_sheet_ext.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
sk = doc.addObject("Sketcher::SketchObject", "OpenLine")
sk.addGeometry(Part.LineSegment(App.Vector(-20, 0, 0), App.Vector(20, 0, 0)), False)
ext = doc.addObject("Part::Extrusion", "SheetExt")
ext.Base = sk
ext.DirMode = "Custom"
ext.Dir = App.Vector(0, 0, 1)
ext.LengthFwd = 20.0
ext.LengthRev = 0.0
ext.Solid = False
doc.recompute()
target_obj = ext
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "native_sheet_ext_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    assert rt["output_kind"] == "open_sheet"
    cmp_res = compare_against_baseline(expected, rt["baseline"], output_kind="open_sheet")
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_dead_brep_returns_structured_gap(tmp_path: Path) -> None:
    fc_path = tmp_path / "dead_brep.FCStd"
    _build_native_fcstd(
        fc_path,
        """
feat = doc.addObject("Part::Feature", "ImportedSolid")
feat.Shape = Part.makeBox(20.0, 10.0, 5.0)
target_obj = feat
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"] is False
    assert exp["code"] == "GAP_BREP_ONLY_NO_FEATURE_TREE"
    assert exp["parametric_mode"] == "brep_only"
    assert exp["object_types"].get("Part::Feature") == 1
    assert exp["shape_summary"]["solid_count"] == 1


def test_generic_export_unsupported_feature_fails_closed(tmp_path: Path) -> None:
    fc_path = tmp_path / "unsupported.FCStd"
    _build_native_fcstd(
        fc_path,
        """
el = doc.addObject("Part::Ellipsoid", "MyEllipsoid")
el.Radius1 = 5.0
el.Radius2 = 8.0
el.Radius3 = 10.0
target_obj = el
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"] is False
    assert exp["code"] == "GAP_UNSUPPORTED_FEATURE_TREE"
    assert "Part::Ellipsoid" in exp["unsupported_types"]
