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
    assert exp["ir"]["schema_version"] in ("crosscad-ir/1.4", "crosscad-ir/1.5")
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


def test_generic_export_legacy_no_body_partdesign_chain_roundtrip(tmp_path: Path) -> None:
    """Pre-0.17 top-level PartDesign chain without PartDesign::Body exports and round-trips."""
    fc_path = tmp_path / "legacy_no_body.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
sk1 = doc.addObject("Sketcher::SketchObject", "Sketch")
pts = [App.Vector(-20, -12, 0), App.Vector(20, -12, 0), App.Vector(20, 12, 0), App.Vector(-20, 12, 0)]
for i in range(4):
    sk1.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
pad = doc.addObject("PartDesign::Pad", "Pad")
pad.Profile = sk1
pad.Length = 10.0
doc.recompute()

top_idx = max(range(1, len(pad.Shape.Faces) + 1), key=lambda i: pad.Shape.Faces[i - 1].CenterOfMass.z)
sk2 = doc.addObject("Sketcher::SketchObject", "Sketch001")
sk2.AttachmentSupport = [(pad, f"Face{top_idx}")]
sk2.MapMode = "FlatFace"
sk2.addGeometry(Part.Circle(App.Vector(5, 0, 0), App.Vector(0, 0, 1), 4.0), False)
pkt = doc.addObject("PartDesign::Pocket", "Pocket")
pkt.BaseFeature = pad
pkt.Profile = sk2
pkt.Type = "Length"
pkt.Length = 4.0
doc.recompute()

v_fil = Part.Vertex(App.Vector(20, 12, 5))
e_fil = min(range(1, len(pkt.Shape.Edges) + 1), key=lambda i: v_fil.distToShape(pkt.Shape.Edges[i - 1])[0])
fil = doc.addObject("PartDesign::Fillet", "Fillet")
fil.BaseFeature = pkt
fil.Base = (pkt, [f"Edge{e_fil}"])
fil.Radius = 2.0
doc.recompute()
target_obj = fil
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "legacy_no_body_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_mixed_body_and_part_boolean_roundtrip(tmp_path: Path) -> None:
    """Mixed PartDesign::Body + top-level Part::Box boolean (Cut + Fuse) has no mutex drop."""
    fc_path = tmp_path / "mixed_body_part.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(0, 0, 0), App.Vector(40, 0, 0), App.Vector(40, 20, 0), App.Vector(0, 20, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 12.0
body.Tip = pad
doc.recompute()

cut_box = doc.addObject("Part::Box", "CutBox")
cut_box.Length = 10.0
cut_box.Width = 8.0
cut_box.Height = 20.0
cut_box.Placement = App.Placement(App.Vector(15, 6, -4), App.Rotation())

cut = doc.addObject("Part::Cut", "CutResult")
cut.Base = body
cut.Tool = cut_box

boss_box = doc.addObject("Part::Box", "BossBox")
boss_box.Length = 10.0
boss_box.Width = 20.0
boss_box.Height = 6.0
boss_box.Placement = App.Placement(App.Vector(40, 0, 0), App.Rotation())

fused = doc.addObject("Part::Fuse", "FusedResult")
fused.Base = cut
fused.Tool = boss_box
doc.recompute()
target_obj = fused
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "mixed_body_part_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_shared_sketch_and_two_lengths_pad_roundtrip(tmp_path: Path) -> None:
    """Two features sharing a sketch and TwoLengths Pad emit zero SKETCH_NOT_PRECEDING."""
    fc_path = tmp_path / "shared_sk_twolens.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "SharedSketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(-15, -10, 0), App.Vector(15, -10, 0), App.Vector(15, 10, 0), App.Vector(-15, 10, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)

pad = body.newObject("PartDesign::Pad", "PadTwo")
pad.Profile = sk
if "SideType" in pad.PropertiesList:
    pad.SideType = "Two sides"
else:
    pad.Type = "TwoLengths"
pad.Length = 12.0
pad.Length2 = 6.0
doc.recompute()

sk_hole = body.newObject("Sketcher::SketchObject", "HoleSketch")
sk_hole.AttachmentSupport = [(xy, "")]
sk_hole.MapMode = "FlatFace"
sk_hole.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 3.0), False)
pkt1 = body.newObject("PartDesign::Pocket", "PocketUp")
pkt1.Profile = sk_hole
pkt1.Type = "Length"
pkt1.Length = 12.0
pkt1.Reversed = True
doc.recompute()

pkt2 = body.newObject("PartDesign::Pocket", "PocketDown")
pkt2.Profile = sk_hole
pkt2.Type = "Length"
pkt2.Length = 4.0
pkt2.Reversed = False
body.Tip = pkt2
doc.recompute()
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    err_codes = [e.get("code") for e in exp["validation"].get("errors", [])]
    assert "SKETCH_NOT_PRECEDING" not in err_codes
    rt = compile_ir_graph(exp["ir"], tmp_path / "shared_sk_twolens_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_origin_anchor_fillet_no_fake_zero(tmp_path: Path) -> None:
    """Fillet on an edge whose midpoint is [0, 0, 0] sets origin_anchor_verified=True."""
    fc_path = tmp_path / "origin_fillet.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(0, 0, 0), App.Vector(30, 0, 0), App.Vector(30, 20, 0), App.Vector(0, 20, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 10.0
pad.Midplane = True
doc.recompute()

v_fil = Part.Vertex(App.Vector(0, 0, 0))
e_fil = min(range(1, len(pad.Shape.Edges) + 1), key=lambda i: v_fil.distToShape(pad.Shape.Edges[i - 1])[0])
fil = body.newObject("PartDesign::Fillet", "OriginFillet")
fil.Base = (pad, [f"Edge{e_fil}"])
fil.Radius = 3.0
body.Tip = fil
doc.recompute()
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    err_codes = [e.get("code") for e in exp["validation"].get("errors", [])]
    assert "FAKE_ZERO_ANCHOR" not in err_codes
    fil_nodes = [n for n in exp["ir"]["nodes"] if n["type"] == "fillet"]
    assert len(fil_nodes) == 1
    assert fil_nodes[0]["edges"][0].get("origin_anchor_verified") is True
    rt = compile_ir_graph(exp["ir"], tmp_path / "origin_fillet_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_multitransform_roundtrip(tmp_path: Path) -> None:
    """PartDesign MultiTransform (LinearPattern + Mirrored) exports and round-trips."""
    fc_path = tmp_path / "multitransform.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
xz = [o for o in body.Origin.OriginFeatures if o.Role == "XZ_Plane"][0]
x_ax = [o for o in body.Origin.OriginFeatures if o.Role == "X_Axis"][0]

sk = body.newObject("Sketcher::SketchObject", "BaseSk")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
pts = [App.Vector(-30, -20, 0), App.Vector(30, -20, 0), App.Vector(30, 20, 0), App.Vector(-30, 20, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 10.0
doc.recompute()

sk_h = body.newObject("Sketcher::SketchObject", "HoleSk")
sk_h.AttachmentSupport = [(xy, "")]
sk_h.MapMode = "FlatFace"
sk_h.addGeometry(Part.Circle(App.Vector(-15, 10, 0), App.Vector(0, 0, 1), 3.0), False)
pkt = body.newObject("PartDesign::Pocket", "Pocket")
pkt.Profile = sk_h
pkt.Type = "ThroughAll"
pkt.Reversed = True
doc.recompute()

lp = body.newObject("PartDesign::LinearPattern", "LinearPattern")
lp.Direction = (x_ax, [""])
lp.Length = 30.0
lp.Occurrences = 3

mir = body.newObject("PartDesign::Mirrored", "Mirrored")
mir.MirrorPlane = (xz, [""])

mt = body.newObject("PartDesign::MultiTransform", "MultiTransform")
mt.Originals = [pkt]
mt.Transformations = [lp, mir]
body.Tip = mt
doc.recompute()
target_obj = body
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    rt = compile_ir_graph(exp["ir"], tmp_path / "multitransform_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_draft_2d_and_part_loft_thickness_compound_roundtrip(tmp_path: Path) -> None:
    """2D Part profiles + Extrusion(Reversed), Loft, Thickness, and Compound of boxes round-trip."""
    # Case A: Part::RegularPolygon + Part::Circle -> Part::Extrusion(Reversed=True)
    fc_ext = tmp_path / "draft_2d_ext.FCStd"
    exp_ext_meta = _build_native_fcstd(
        fc_ext,
        """
poly = doc.addObject("Part::RegularPolygon", "Hex")
poly.Polygon = 6
poly.Circumradius = 12.0
ext = doc.addObject("Part::Extrusion", "HexExt")
ext.Base = poly
ext.DirMode = "Normal"
ext.LengthFwd = 8.0
ext.Reversed = True
ext.Solid = True
doc.recompute()
target_obj = ext
""",
    )
    exp_ext = export_fcstd_to_ir(fc_ext, freecadcmd=COMMAND)
    assert exp_ext["ok"], exp_ext
    rt_ext = compile_ir_graph(exp_ext["ir"], tmp_path / "draft_2d_ext_rt.FCStd", freecadcmd=COMMAND)
    assert rt_ext["ok"], rt_ext
    assert compare_against_baseline(exp_ext_meta, rt_ext["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # Case B: Part::Loft (Solid=True) from two Part::Circle sections
    fc_loft = tmp_path / "part_loft.FCStd"
    exp_loft_meta = _build_native_fcstd(
        fc_loft,
        """
c1 = doc.addObject("Part::Circle", "BotCircle")
c1.Radius = 15.0
c2 = doc.addObject("Part::Circle", "TopCircle")
c2.Radius = 8.0
c2.Placement = App.Placement(App.Vector(0, 0, 20), App.Rotation())
loft = doc.addObject("Part::Loft", "ConeLoft")
loft.Sections = [c1, c2]
loft.Solid = True
loft.Ruled = True
doc.recompute()
target_obj = loft
""",
    )
    exp_loft = export_fcstd_to_ir(fc_loft, freecadcmd=COMMAND)
    assert exp_loft["ok"], exp_loft
    rt_loft = compile_ir_graph(exp_loft["ir"], tmp_path / "part_loft_rt.FCStd", freecadcmd=COMMAND)
    assert rt_loft["ok"], rt_loft
    assert compare_against_baseline(exp_loft_meta, rt_loft["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # Case C: Part::Thickness (inward shell of a Box with top face removed)
    fc_thk = tmp_path / "part_thickness.FCStd"
    exp_thk_meta = _build_native_fcstd(
        fc_thk,
        """
box = doc.addObject("Part::Box", "ShellBox")
box.Length = 30.0
box.Width = 20.0
box.Height = 15.0
doc.recompute()
top_idx = max(range(1, len(box.Shape.Faces) + 1), key=lambda i: box.Shape.Faces[i - 1].CenterOfMass.z)
thk = doc.addObject("Part::Thickness", "BoxShell")
thk.Faces = (box, [f"Face{top_idx}"])
thk.Value = -2.0
thk.Join = 2
doc.recompute()
target_obj = thk
""",
    )
    exp_thk = export_fcstd_to_ir(fc_thk, freecadcmd=COMMAND)
    assert exp_thk["ok"], exp_thk
    rt_thk = compile_ir_graph(exp_thk["ir"], tmp_path / "part_thickness_rt.FCStd", freecadcmd=COMMAND)
    assert rt_thk["ok"], rt_thk
    assert compare_against_baseline(exp_thk_meta, rt_thk["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # Case D: Part::Compound of two disjoint parametric boxes
    fc_cmp = tmp_path / "part_compound.FCStd"
    exp_cmp_meta = _build_native_fcstd(
        fc_cmp,
        """
b1 = doc.addObject("Part::Box", "BoxA")
b1.Length = 10.0
b1.Width = 10.0
b1.Height = 10.0
b2 = doc.addObject("Part::Box", "BoxB")
b2.Length = 10.0
b2.Width = 10.0
b2.Height = 10.0
b2.Placement = App.Placement(App.Vector(40, 0, 0), App.Rotation())
cmp_obj = doc.addObject("Part::Compound", "BoxesCompound")
cmp_obj.Links = [b1, b2]
doc.recompute()
target_obj = cmp_obj
""",
    )
    exp_cmp = export_fcstd_to_ir(fc_cmp, freecadcmd=COMMAND)
    assert exp_cmp["ok"], exp_cmp
    rt_cmp = compile_ir_graph(exp_cmp["ir"], tmp_path / "part_compound_rt.FCStd", freecadcmd=COMMAND)
    assert rt_cmp["ok"], rt_cmp
    # Note: _build_native_fcstd uses Solids[0].CenterOfMass; compute exact multi-solid COM here
    expected_cmp = dict(exp_cmp_meta)
    expected_cmp["center_of_mass_m"] = [0.025, 0.005, 0.005]
    assert compare_against_baseline(expected_cmp, rt_cmp["baseline"])["verdict"] == "PASS_CORE_STRICT"


def test_exporter_l0_invalid_structured_code_and_featurepython_dead_brep(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """L0 validation failures emit L0_EXPORT_INVALID:<CODE> and FeaturePython(OutList=[]) is dead B-Rep."""
    import freecad_mcp.crosscad.exporter as exporter_mod

    # 1) Mock worker output with invalid IR (missing required fields / bad schema)
    dummy_fc = tmp_path / "dummy.FCStd"
    dummy_fc.write_bytes(b"stub")

    def _fake_run_headless(snippet: str, timeout: float, cmd: list[str]) -> dict:
        import re

        m = re.search(r"run_job['\"]?\]\(['\"]([^'\"]+)['\"]\)|run_job\(['\"]([^'\"]+)['\"]\)", snippet)
        assert m, snippet
        job_p = Path((m.group(1) or m.group(2)).replace("\\\\", "\\"))
        job = json.loads(job_p.read_text(encoding="utf-8"))
        res_p = Path(job["out_result"])
        bad_graph = {
            "schema_version": "crosscad-ir/1.4",
            "profile_version": "1.4.0",
            "units": "meters",
            "source_cad": "freecad",
            "extrude_direction_basis": "sketch_frame",
            "document_type": "part",
            "nodes": [
                {"id": "ext1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.01},
                {
                    "id": "sk1",
                    "type": "sketch",
                    "ref": {"datum": "front", "offset": 0.0},
                    "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                    "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.02, "height": 0.01}],
                },
            ],
        }
        res_p.write_text(
            json.dumps({"ok": True, "parametric_mode": "generic_native", "ir": bad_graph}),
            encoding="utf-8",
        )
        return {"success": True, "returncode": 0, "output": ""}

    monkeypatch.setattr(exporter_mod, "run_headless", _fake_run_headless)
    out_ir = tmp_path / "should_not_exist.json"
    bad_res = export_fcstd_to_ir(dummy_fc, out_ir=out_ir, freecadcmd=COMMAND)
    assert bad_res["ok"] is False
    assert bad_res["code"].startswith("L0_EXPORT_INVALID:"), bad_res
    assert bad_res["out_ir"] is None
    assert not out_ir.exists()

    # 2) Procedural Part::FeaturePython with OutList == [] -> GAP_BREP_ONLY_NO_FEATURE_TREE
    monkeypatch.undo()
    fp_path = tmp_path / "dead_featpy.FCStd"
    _build_native_fcstd(
        fp_path,
        """
fp = doc.addObject("Part::FeaturePython", "ProceduralBolt")
fp.Shape = Part.makeBox(12.0, 12.0, 8.0)
target_obj = fp
""",
    )
    fp_res = export_fcstd_to_ir(fp_path, freecadcmd=COMMAND)
    assert fp_res["ok"] is False
    assert fp_res["code"] == "GAP_BREP_ONLY_NO_FEATURE_TREE", fp_res
    assert fp_res["parametric_mode"] == "brep_only"
    assert fp_res["shape_summary"]["solid_count"] == 1


def test_generic_export_legacy_extrusion_dir_length_and_placement_roundtrip(tmp_path: Path) -> None:
    """0.16 Part::Extrusion with LengthFwd/LengthRev=0 falls back to Dir.Length and keeps Placement."""
    # Sub-case A: Positive Dir=(0, 0, 50) square bar (EN/DIN 0.16 profile pattern)
    fc_pos = tmp_path / "ext_dir_pos.FCStd"
    meta_pos = _build_native_fcstd(
        fc_pos,
        """
sk = doc.addObject("Sketcher::SketchObject", "BarSketch")
pts = [App.Vector(-20, -20, 0), App.Vector(20, -20, 0), App.Vector(20, 20, 0), App.Vector(-20, 20, 0)]
for i in range(4):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
ext = doc.addObject("Part::Extrusion", "SquareBar")
ext.Base = sk
ext.DirMode = "Custom"
ext.Dir = App.Vector(0, 0, 50)
ext.LengthFwd = 0.0
ext.LengthRev = 0.0
ext.Solid = True
doc.recompute()
target_obj = ext
""",
    )
    exp_pos = export_fcstd_to_ir(fc_pos, freecadcmd=COMMAND)
    assert exp_pos["ok"], exp_pos
    rt_pos = compile_ir_graph(exp_pos["ir"], tmp_path / "ext_dir_pos_rt.FCStd", freecadcmd=COMMAND)
    assert rt_pos["ok"], rt_pos
    assert compare_against_baseline(meta_pos, rt_pos["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # Sub-case B: Negative Dir + Symmetric=True + non-identity Placement on Extrusion
    fc_neg = tmp_path / "ext_dir_neg_sym_placed.FCStd"
    meta_neg = _build_native_fcstd(
        fc_neg,
        """
sk1 = doc.addObject("Sketcher::SketchObject", "NegSk")
pts1 = [App.Vector(0, 0, 0), App.Vector(20, 0, 0), App.Vector(20, 10, 0), App.Vector(0, 10, 0)]
for i in range(4):
    sk1.addGeometry(Part.LineSegment(pts1[i], pts1[(i + 1) % 4]), False)
ext1 = doc.addObject("Part::Extrusion", "NegExt")
ext1.Base = sk1
ext1.DirMode = "Custom"
ext1.Dir = App.Vector(0, 0, -30)
ext1.LengthFwd = 0.0
ext1.LengthRev = 0.0
ext1.Solid = True

sk2 = doc.addObject("Sketcher::SketchObject", "SymSk")
pts2 = [App.Vector(0, 0, 0), App.Vector(20, 0, 0), App.Vector(20, 10, 0), App.Vector(0, 10, 0)]
for i in range(4):
    sk2.addGeometry(Part.LineSegment(pts2[i], pts2[(i + 1) % 4]), False)
ext2 = doc.addObject("Part::Extrusion", "SymPlacedExt")
ext2.Base = sk2
ext2.DirMode = "Custom"
ext2.Dir = App.Vector(0, 0, 40)
ext2.LengthFwd = 0.0
ext2.LengthRev = 0.0
ext2.Symmetric = True
ext2.Solid = True
ext2.Placement = App.Placement(App.Vector(100, 0, 0), App.Rotation(App.Vector(1, 0, 0), 90))

fused = doc.addObject("Part::Fuse", "TwoBars")
fused.Base = ext1
fused.Tool = ext2
doc.recompute()
target_obj = fused
""",
    )
    exp_neg = export_fcstd_to_ir(fc_neg, freecadcmd=COMMAND)
    assert exp_neg["ok"], exp_neg
    rt_neg = compile_ir_graph(exp_neg["ir"], tmp_path / "ext_dir_neg_sym_placed_rt.FCStd", freecadcmd=COMMAND)
    assert rt_neg["ok"], rt_neg
    # Disjoint fused compound: compute exact weighted COM of ext1 (vol=6000, c=(10,5,-15)) and ext2 (vol=8000, c=(110,0,5))
    expected_neg = dict(meta_neg)
    expected_neg["center_of_mass_m"] = [
        (6000.0 * 10.0 + 8000.0 * 110.0) / 14000.0 * 1e-3,
        (6000.0 * 5.0 + 8000.0 * 0.0) / 14000.0 * 1e-3,
        (6000.0 * -15.0 + 8000.0 * 5.0) / 14000.0 * 1e-3,
    ]
    assert compare_against_baseline(expected_neg, rt_neg["baseline"])["verdict"] == "PASS_CORE_STRICT"


def test_generic_export_legacy_part_revolution_to_pocket_chamfer_roundtrip(tmp_path: Path) -> None:
    """ISO 4762 pattern: Part::Revolution -> Sketch(AttachmentSupport=rev) -> Pocket -> Chamfer."""
    fc_path = tmp_path / "iso4762_pattern.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
sk = doc.addObject("Sketcher::SketchObject", "HeadSk")
sk.Placement = App.Placement(App.Vector(0, 0, 0), App.Rotation(App.Vector(1, 0, 0), 90))
pts = [
    App.Vector(0, 0, 0), App.Vector(3, 0, 0), App.Vector(3, 20, 0),
    App.Vector(5, 20, 0), App.Vector(5, 26, 0), App.Vector(0, 26, 0),
]
for i in range(len(pts)):
    sk.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % len(pts)]), False)
rev = doc.addObject("Part::Revolution", "Revolve")
rev.Source = sk
rev.Axis = App.Vector(0, 0, 1)
rev.Base = App.Vector(0, 0, 0)
rev.Angle = 360.0
rev.Solid = True
doc.recompute()

top_idx = max(range(1, len(rev.Shape.Faces) + 1), key=lambda i: rev.Shape.Faces[i - 1].CenterOfMass.z)
sk_hex = doc.addObject("Sketcher::SketchObject", "SocketSk")
sk_hex.AttachmentSupport = [(rev, f"Face{top_idx}")]
sk_hex.MapMode = "FlatFace"
sk_hex.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 2.0), False)
pkt = doc.addObject("PartDesign::Pocket", "Pocket")
pkt.BaseFeature = rev
pkt.Profile = sk_hex
pkt.Type = "Length"
pkt.Length = 3.5
doc.recompute()

# Pick outer top circular edge at radius 5, z=26 for Chamfer (BaseFeature set for FreeCAD 1.1.4)
e_chm = max(
    range(1, len(pkt.Shape.Edges) + 1),
    key=lambda i: (round(pkt.Shape.Edges[i - 1].CenterOfMass.z, 3), pkt.Shape.Edges[i - 1].Length),
)
chm = doc.addObject("PartDesign::Chamfer", "Chamfer")
chm.BaseFeature = pkt
chm.Base = (pkt, [f"Edge{e_chm}"])
chm.Size = 0.5
doc.recompute()
target_obj = chm
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "iso4762_pattern_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res

    # Also verify _sketch_support_objs traces Part::Revolution even when pkt.BaseFeature is None (0.16 files)
    fc_nobf = tmp_path / "iso4762_no_bf.FCStd"
    run_nobf = run_headless(
        f"""
import FreeCAD as App, Part
doc = App.openDocument({str(fc_path)!r})
doc.getObject("Pocket").BaseFeature = None
doc.saveAs({str(fc_nobf)!r})
App.closeDocument(doc.Name)
""",
        60.0,
        COMMAND,
    )
    assert run_nobf.get("success") and fc_nobf.is_file(), run_nobf
    exp_nobf = export_fcstd_to_ir(fc_nobf, freecadcmd=COMMAND)
    assert exp_nobf["ok"], exp_nobf
    assert [n["type"] for n in exp_nobf["ir"]["nodes"] if n["type"] != "sketch"] == [
        "revolve",
        "extrude",
        "chamfer",
    ], exp_nobf["ir"]["nodes"]


def test_generic_export_multifuse_with_nested_legacy_partdesign_roundtrip(tmp_path: Path) -> None:
    """MultiFuse combining Part::Box + (Part::Revolution -> Pocket) followed by Pocket + LinearPattern."""
    fc_path = tmp_path / "led_holder_pattern.FCStd"
    expected = _build_native_fcstd(
        fc_path,
        """
base_box = doc.addObject("Part::Box", "BaseBox")
base_box.Length = 40.0
base_box.Width = 16.0
base_box.Height = 10.0

sk_r = doc.addObject("Sketcher::SketchObject", "BossSk")
sk_r.Placement = App.Placement(App.Vector(8, 8, 10), App.Rotation(App.Vector(1, 0, 0), 90))
pts = [App.Vector(0, 0, 0), App.Vector(5, 0, 0), App.Vector(5, 8, 0), App.Vector(0, 8, 0)]
for i in range(4):
    sk_r.addGeometry(Part.LineSegment(pts[i], pts[(i + 1) % 4]), False)
rev = doc.addObject("Part::Revolution", "BossRev")
rev.Source = sk_r
rev.Axis = App.Vector(0, 0, 1)
rev.Base = App.Vector(8, 8, 10)
rev.Angle = 360.0
rev.Solid = True
doc.recompute()

top_r = max(range(1, len(rev.Shape.Faces) + 1), key=lambda i: rev.Shape.Faces[i - 1].CenterOfMass.z)
sk_rp = doc.addObject("Sketcher::SketchObject", "BossPocketSk")
sk_rp.AttachmentSupport = [(rev, f"Face{top_r}")]
sk_rp.MapMode = "FlatFace"
sk_rp.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 2.0), False)
pkt_boss = doc.addObject("PartDesign::Pocket", "BossPocket")
pkt_boss.BaseFeature = rev
pkt_boss.Profile = sk_rp
pkt_boss.Type = "Length"
pkt_boss.Length = 5.0
doc.recompute()

mf = doc.addObject("Part::MultiFuse", "Fusion002")
mf.Shapes = [base_box, pkt_boss]
doc.recompute()

top_mf = max(
    [i for i in range(1, len(mf.Shape.Faces) + 1) if abs(mf.Shape.Faces[i - 1].CenterOfMass.z - 10.0) < 0.1],
    key=lambda i: mf.Shape.Faces[i - 1].Area,
)
sk_p = doc.addObject("Sketcher::SketchObject", "RowPocketSk")
sk_p.AttachmentSupport = [(mf, f"Face{top_mf}")]
sk_p.MapMode = "FlatFace"
sk_p.addGeometry(Part.Circle(App.Vector(18, 8, 0), App.Vector(0, 0, 1), 2.0), False)
pkt_row = doc.addObject("PartDesign::Pocket", "RowPocket")
pkt_row.BaseFeature = mf
pkt_row.Profile = sk_p
pkt_row.Type = "Length"
pkt_row.Length = 6.0
doc.recompute()

lp = doc.addObject("PartDesign::LinearPattern", "LinearPattern001")
lp.BaseFeature = pkt_row
lp.Originals = [pkt_row]
lp.Direction = (sk_p, ["H_Axis"])
lp.Length = 14.0
lp.Occurrences = 3
doc.recompute()
target_obj = lp
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert exp["parametric_mode"] == "generic_native"
    rt = compile_ir_graph(exp["ir"], tmp_path / "led_holder_pattern_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    cmp_res = compare_against_baseline(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_generic_export_legacy_partdesign_unsupported_base_fails_closed(tmp_path: Path) -> None:
    """Legacy PartDesign modifier referencing unsupported base or orphan fails closed with GAP."""
    fc_path = tmp_path / "unsupported_base_pd.FCStd"
    snippet = f"""
import FreeCAD as App
doc = App.newDocument("UnsupportedBase")
el = doc.addObject("Part::Ellipsoid", "MyEllipsoid")
el.Radius1 = 5.0
el.Radius2 = 8.0
el.Radius3 = 10.0
fil = doc.addObject("PartDesign::Fillet", "OrphanFillet")
fil.BaseFeature = el
fil.Base = (el, ["Edge1"])
fil.Radius = 1.0
doc.saveAs({str(fc_path)!r})
App.closeDocument(doc.Name)
"""
    run = run_headless(snippet, 60.0, COMMAND)
    assert run.get("success") and fc_path.is_file(), run
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"] is False
    assert exp["code"] == "GAP_UNSUPPORTED_FEATURE_TREE", exp
    assert "Part::Ellipsoid" in exp["unsupported_types"], exp

    # Orphan modifier with no base solid at all -> GAP_UNSUPPORTED_FEATURE_TREE (never orphan cut IR)
    fc_orphan = tmp_path / "orphan_pocket.FCStd"
    snippet_o = f"""
import FreeCAD as App, Part
doc = App.newDocument("OrphanMod")
sk = doc.addObject("Sketcher::SketchObject", "OrphanSk")
sk.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 3.0), False)
pkt = doc.addObject("PartDesign::Pocket", "OrphanPocket")
pkt.Profile = sk
pkt.Type = "Length"
pkt.Length = 4.0
doc.saveAs({str(fc_orphan)!r})
App.closeDocument(doc.Name)
"""
    run_o = run_headless(snippet_o, 60.0, COMMAND)
    assert run_o.get("success") and fc_orphan.is_file(), run_o
    exp_o = export_fcstd_to_ir(fc_orphan, freecadcmd=COMMAND)
    assert exp_o["ok"] is False
    assert exp_o["code"] == "GAP_UNSUPPORTED_FEATURE_TREE", exp_o
    assert "PartDesign::Pocket:no_base_solid" in exp_o["unsupported_types"], exp_o
