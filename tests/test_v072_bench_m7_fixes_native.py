"""Native FreeCAD regression tests for BENCH-M7 fixes in v0.7.2."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.headless import run_headless


def _freecadcmd() -> list[str]:
    raw = os.environ.get("FREECAD_TEST_COMMAND")
    if not raw:
        pytest.skip("FREECAD_TEST_COMMAND not set")
    return json.loads(raw)


def _build_fcstd(fc_path: Path, cmd: list[str], body_code: str) -> dict[str, Any]:
    script = f"""
import FreeCAD as App, Part, Sketcher, json
doc = App.newDocument("V072BenchM7")
{body_code}
doc.recompute()
doc.saveAs({str(fc_path)!r})
shp = target_obj.Shape
solids = shp.Solids if getattr(shp, "Solids", None) else [shp]
vol = sum(float(s.Volume) for s in solids)
area = sum(float(s.Area) for s in solids)
cx_mm = sum(float(s.CenterOfMass.x) * float(s.Volume) for s in solids) / vol
cy_mm = sum(float(s.CenterOfMass.y) * float(s.Volume) for s in solids) / vol
cz_mm = sum(float(s.CenterOfMass.z) * float(s.Volume) for s in solids) / vol
s0 = solids[0] if len(solids) == 1 else Part.makeCompound(solids)
bb = s0.optimalBoundingBox()
print("BASE_JSON:" + json.dumps({{
    "units": "meters",
    "density_kg_m3": 1000.0,
    "volume_m3": vol * 1e-9,
    "surface_area_m2": area * 1e-6,
    "center_of_mass_m": [cx_mm * 1e-3, cy_mm * 1e-3, cz_mm * 1e-3],
    "tight_bbox_m": {{"min": [float(bb.XMin) * 1e-3, float(bb.YMin) * 1e-3, float(bb.ZMin) * 1e-3],
                     "max": [float(bb.XMax) * 1e-3, float(bb.YMax) * 1e-3, float(bb.ZMax) * 1e-3]}},
}}))
"""
    run = run_headless(script, 60.0, cmd)
    assert run.get("success") and fc_path.is_file(), run
    line = next(ln for ln in (run.get("output") or "").splitlines() if ln.startswith("BASE_JSON:"))
    return json.loads(line.split("BASE_JSON:", 1)[1])


def test_v072_reversed_face_normal_chamfer_roundtrip(tmp_path: Path) -> None:
    """Outward adjacent_normals must not be double-flipped on Orientation=='Reversed' faces."""
    import crosscad_ir as cx

    cmd = _freecadcmd()
    # 1. PartDesign::Body cylinder with chamfer on z=0 bottom rim
    fc_pd = tmp_path / "rev_pd.FCStd"
    exp_pd = _build_fcstd(
        fc_pd,
        cmd,
        """
body = doc.addObject("PartDesign::Body", "Body")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk = body.newObject("Sketcher::SketchObject", "Sketch")
sk.AttachmentSupport = [(xy, "")]
sk.MapMode = "FlatFace"
sk.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 10.0), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 20.0
doc.recompute()
bot_edges = [
    f"Edge{i}"
    for i, e in enumerate(pad.Shape.Edges, 1)
    if "circle" in type(e.Curve).__name__.lower() and abs(e.CenterOfMass.z - 0.0) < 0.05
]
assert bot_edges
ch = body.newObject("PartDesign::Chamfer", "Chamfer")
ch.Base = (pad, bot_edges)
ch.Size = 1.5
target_obj = body
""",
    )
    e_pd = export_fcstd_to_ir(fc_pd, freecadcmd=cmd)
    assert e_pd["ok"] is True, e_pd
    ir_pd = e_pd["ir"]
    assert cx.validate(ir_pd, profile="1.5").ok is True
    ch_node = next(n for n in ir_pd["nodes"] if n["type"] == "chamfer")
    adj = ch_node["edges"][0].get("adjacent_normals")
    assert adj == [[0.0, 0.0, -1.0]], ch_node
    rt_pd = compile_ir_graph(ir_pd, tmp_path / "rev_pd_rt.FCStd", freecadcmd=cmd)
    assert rt_pd["ok"] is True, rt_pd
    assert cx.baseline.compare(exp_pd, rt_pd["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # 2. Part::Cut + Part::Chamfer on reversed bottom rim (with orientation check)
    fc_part = tmp_path / "rev_part.FCStd"
    exp_part = _build_fcstd(
        fc_part,
        cmd,
        """
outer = doc.addObject("Part::Cylinder", "Outer")
outer.Radius = 12.0
outer.Height = 16.0
inner = doc.addObject("Part::Cylinder", "Inner")
inner.Radius = 5.0
inner.Height = 20.0
inner.Placement.Base = App.Vector(0, 0, -2.0)
cut = doc.addObject("Part::Cut", "Cut")
cut.Base = outer
cut.Tool = inner
doc.recompute()
rev_bot_face = [
    f for f in cut.Shape.Faces
    if "plane" in type(f.Surface).__name__.lower() and abs(f.CenterOfMass.z) < 0.05
]
assert rev_bot_face and abs(rev_bot_face[0].normalAt(0, 0).z + 1.0) < 1e-6
bot_edge_idxs = [
    (i, 1.0, 1.0)
    for i, e in enumerate(cut.Shape.Edges, 1)
    if "circle" in type(e.Curve).__name__.lower()
    and abs(e.CenterOfMass.z) < 0.05
    and abs(float(e.Curve.Radius) - 12.0) < 0.05
]
assert bot_edge_idxs
ch = doc.addObject("Part::Chamfer", "Chamfer")
ch.Base = cut
ch.Edges = bot_edge_idxs
target_obj = ch
""",
    )
    e_part = export_fcstd_to_ir(fc_part, freecadcmd=cmd)
    assert e_part["ok"] is True, e_part
    ir_part = e_part["ir"]
    assert cx.validate(ir_part, profile="1.5").ok is True
    ch_part = next(n for n in ir_part["nodes"] if n["type"] == "chamfer")
    assert ch_part["edges"][0].get("adjacent_normals") == [[0.0, 0.0, -1.0]], ch_part
    rt_part = compile_ir_graph(ir_part, tmp_path / "rev_part_rt.FCStd", freecadcmd=cmd)
    assert rt_part["ok"] is True, rt_part
    assert cx.baseline.compare(exp_part, rt_part["baseline"])["verdict"] == "PASS_CORE_STRICT"


def test_v072_external_part_chamfer_on_body_tip_multi_branch_roundtrip(tmp_path: Path) -> None:
    """fc_225-style doc: Body.Tip consumed by external Part::Chamfer, fused with a shank."""
    import crosscad_ir as cx

    cmd = _freecadcmd()
    fc_path = tmp_path / "body_tip_chamfer.FCStd"
    expected = _build_fcstd(
        fc_path,
        cmd,
        """
body = doc.addObject("PartDesign::Body", "BodyHead")
xy = [o for o in body.Origin.OriginFeatures if o.Role == "XY_Plane"][0]
sk1 = body.newObject("Sketcher::SketchObject", "SketchHead")
sk1.AttachmentSupport = [(xy, "")]
sk1.MapMode = "FlatFace"
sk1.AttachmentOffset = App.Placement(App.Vector(0, 0, 12.0), App.Rotation())
sk1.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 6.0), False)
pad = body.newObject("PartDesign::Pad", "PadHead")
pad.Profile = sk1
pad.Length = 4.0
doc.recompute()

sk2 = body.newObject("Sketcher::SketchObject", "SketchSlot")
sk2.AttachmentSupport = [(xy, "")]
sk2.MapMode = "FlatFace"
sk2.AttachmentOffset = App.Placement(App.Vector(0, 0, 16.0), App.Rotation())
sk2.addGeometry(Part.LineSegment(App.Vector(-1, -4, 0), App.Vector(1, -4, 0)), False)
sk2.addGeometry(Part.LineSegment(App.Vector(1, -4, 0), App.Vector(1, 4, 0)), False)
sk2.addGeometry(Part.LineSegment(App.Vector(1, 4, 0), App.Vector(-1, 4, 0)), False)
sk2.addGeometry(Part.LineSegment(App.Vector(-1, 4, 0), App.Vector(-1, -4, 0)), False)
for i in range(4):
    sk2.addConstraint(Sketcher.Constraint("Coincident", i, 2, (i + 1) % 4, 1))
pkt = body.newObject("PartDesign::Pocket", "PocketSlot")
pkt.Profile = sk2
pkt.Length = 1.5
doc.recompute()
assert body.Tip.Name == pkt.Name

ch_edges = [
    (i, 0.5, 0.5)
    for i, e in enumerate(pkt.Shape.Edges, 1)
    if "circle" in type(e.Curve).__name__.lower()
    and abs(float(e.Curve.Radius) - 6.0) < 0.05
    and (abs(e.CenterOfMass.z - 12.0) < 0.05 or abs(e.CenterOfMass.z - 16.0) < 0.05)
]
assert len(ch_edges) >= 2
ch = doc.addObject("Part::Chamfer", "ChamferHead")
ch.Base = pkt
ch.Edges = ch_edges

shank = doc.addObject("Part::Cylinder", "Shank")
shank.Radius = 2.5
shank.Height = 12.5

fuse = doc.addObject("Part::MultiFuse", "ScrewUnion")
fuse.Shapes = [shank, ch]
target_obj = fuse
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    ir = exp["ir"]
    assert cx.validate(ir, profile="1.5").ok is True
    nodes = ir["nodes"]
    assert not any(n.get("id") == "roots_union" for n in nodes), nodes
    ch_idx = next(i for i, n in enumerate(nodes) if n["type"] == "chamfer")
    assert nodes[ch_idx - 1]["type"] == "extrude" and "pocket" in nodes[ch_idx - 1]["id"], nodes
    bot_anchors = [
        a for a in nodes[ch_idx]["edges"] if abs(float(a["near"][2]) - 0.012) < 1e-4
    ]
    assert bot_anchors and bot_anchors[0].get("adjacent_normals") == [[0.0, 0.0, -1.0]], bot_anchors

    rt = compile_ir_graph(ir, tmp_path / "body_tip_chamfer_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    cmp_res = cx.baseline.compare(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_v072_diamond_dag_part_chamfer_targets_own_base(tmp_path: Path) -> None:
    """Diamond DAG: Part::Chamfer must re-emit cached Base so active_solid matches Base."""
    import crosscad_ir as cx

    cmd = _freecadcmd()
    fc_path = tmp_path / "diamond_chamfer.FCStd"
    expected = _build_fcstd(
        fc_path,
        cmd,
        """
b1 = doc.addObject("Part::Box", "BoxBase")
b1.Length = 20.0
b1.Width = 10.0
b1.Height = 8.0
c1 = doc.addObject("Part::Cylinder", "CylSibling")
c1.Radius = 3.0
c1.Height = 14.0
c1.Placement.Base = App.Vector(30.0, 5.0, 0.0)
doc.recompute()
top_line_edges = [
    (i, 1.0, 1.0)
    for i, e in enumerate(b1.Shape.Edges, 1)
    if "line" in type(e.Curve).__name__.lower()
    and abs(e.CenterOfMass.z - 8.0) < 0.05
    and abs(e.CenterOfMass.y - 0.0) < 0.05
]
assert len(top_line_edges) == 1
ch1 = doc.addObject("Part::Chamfer", "ChamferBox")
ch1.Base = b1
ch1.Edges = top_line_edges
fuse = doc.addObject("Part::MultiFuse", "FuseAll")
fuse.Shapes = [b1, c1, ch1]
target_obj = fuse
""",
    )
    exp = export_fcstd_to_ir(fc_path, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    ir = exp["ir"]
    assert cx.validate(ir, profile="1.5").ok is True
    nodes = ir["nodes"]
    ch_idx = next(i for i, n in enumerate(nodes) if n["type"] == "chamfer")
    prev = nodes[ch_idx - 1]
    assert prev["type"] == "extrude" and prev["id"].startswith("boxbase"), nodes
    rt = compile_ir_graph(ir, tmp_path / "diamond_chamfer_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    cmp_res = cx.baseline.compare(expected, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res
