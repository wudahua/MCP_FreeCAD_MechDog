"""Native FreeCAD regression tests for v0.6.8 (BENCH-M6.1 precision sprint).

All fixtures are 100% synthetic MIT clean-room geometry built inside pytest
``tmp_path``; no external FreeCAD-library files are bundled.
"""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path
from typing import Any

import crosscad_ir as cx
import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.headless import run_headless


def _freecadcmd() -> list[str]:
    raw = os.environ.get("FREECAD_TEST_COMMAND")
    if not raw:
        pytest.skip("FREECAD_TEST_COMMAND not set")
    return json.loads(raw)


def _run_fc(script: str, cmd: list[str], timeout: float = 90.0) -> dict[str, Any]:
    run = run_headless(script, timeout, cmd)
    assert run.get("success"), run
    for line in (run.get("output") or "").splitlines():
        if line.startswith("META="):
            return json.loads(line[5:])
    raise AssertionError(f"Missing META= line in output:\n{run.get('output')}")


def test_v068_multi_disjoint_loop_extrude_and_revolve_groove(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    # Two disjoint rectangles in XY extruded upward -> exact sum of volumes
    ir_ext = {
        "schema_version": "crosscad-ir/1.4",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [
                    {"kind": "rectangle", "cx": -0.02, "cy": 0.0, "width": 0.01, "height": 0.01},
                    {"kind": "rectangle", "cx": 0.02, "cy": 0.0, "width": 0.01, "height": 0.02},
                ],
            },
            {
                "id": "pad1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "end": "blind",
                "depth": 0.01,
                "reversed": False,
                "merge_result": True,
            },
        ],
    }
    res_ext = compile_ir_graph(ir_ext, tmp_path / "disjoint_ext.FCStd", freecadcmd=cmd, timeout=90.0)
    assert res_ext["ok"] is True, res_ext
    exp_ext_m3 = (0.01 * 0.01 + 0.01 * 0.02) * 0.01
    got_ext_m3 = res_ext["baseline"]["volume_m3"]
    assert abs(got_ext_m3 - exp_ext_m3) / exp_ext_m3 < 1e-6

    # Cylinder revolved around Z minus 2 disjoint groove rectangles in XZ plane
    ir_rev = {
        "schema_version": "crosscad-ir/1.4",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_cyl",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02}],
            },
            {
                "id": "pad_cyl",
                "type": "extrude",
                "sketch": "sk_cyl",
                "operation": "boss",
                "end": "blind",
                "depth": 0.03,
                "reversed": False,
                "merge_result": True,
            },
            {
                "id": "sk_gr",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
                "profile": [
                    {"kind": "rectangle", "cx": 0.009, "cy": 0.008, "width": 0.004, "height": 0.002},
                    {"kind": "rectangle", "cx": 0.009, "cy": 0.022, "width": 0.004, "height": 0.002},
                ],
            },
            {
                "id": "gr1",
                "type": "revolve",
                "sketch": "sk_gr",
                "operation": "cut",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.03},
                "angle": 2.0 * math.pi,
            },
        ],
    }
    res_rev = compile_ir_graph(ir_rev, tmp_path / "disjoint_groove.FCStd", freecadcmd=cmd, timeout=90.0)
    assert res_rev["ok"] is True, res_rev
    cyl_v = math.pi * (0.01**2) * 0.03
    ring_cut_v = math.pi * (0.01**2 - 0.007**2) * 0.002
    exp_rev_m3 = cyl_v - 2.0 * ring_cut_v
    got_rev_m3 = res_rev["baseline"]["volume_m3"]
    assert abs(got_rev_m3 - exp_rev_m3) / exp_rev_m3 < 1e-6


def test_v068_symmetric_through_all_pocket_roundtrip(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    src = tmp_path / "sym_through_all.FCStd"
    script = f"""
import json, FreeCAD, Part
doc = FreeCAD.newDocument("SymTA")
body = doc.addObject("PartDesign::Body", "Body")
sk = body.newObject("Sketcher::SketchObject", "Sketch")
for a, b in [((-10,-10),(10,-10)), ((10,-10),(10,10)), ((10,10),(-10,10)), ((-10,10),(-10,-10))]:
    sk.addGeometry(Part.LineSegment(FreeCAD.Vector(a[0],a[1],0), FreeCAD.Vector(b[0],b[1],0)), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 20.0
pad.Midplane = True
if hasattr(pad, "SideType"):
    pad.SideType = "Symmetric"
doc.recompute()

sk2 = body.newObject("Sketcher::SketchObject", "Sketch001")
sk2.addGeometry(Part.Circle(FreeCAD.Vector(0,0,0), FreeCAD.Vector(0,0,1), 4.0), False)
pkt = body.newObject("PartDesign::Pocket", "Pocket")
pkt.Profile = sk2
pkt.Type = "ThroughAll"
pkt.Midplane = True
if hasattr(pkt, "SideType"):
    pkt.SideType = "Symmetric"
doc.recompute()
doc.saveAs({str(src)!r})
print("META=" + json.dumps({{"vol_mm3": float(body.Shape.Volume)}}))
"""
    meta = _run_fc(script, cmd)
    exp_v_m3 = (20.0 * 20.0 * 20.0 - math.pi * 4.0**2 * 20.0) * 1e-9
    assert abs(meta["vol_mm3"] * 1e-9 - exp_v_m3) / exp_v_m3 < 1e-6

    exp = export_fcstd_to_ir(src, freecadcmd=cmd, timeout=90.0)
    assert exp["ok"] is True, exp
    pkt_nodes = [n for n in exp["ir"]["nodes"] if n["type"] == "extrude" and n.get("operation") == "cut"]
    assert len(pkt_nodes) == 1
    assert pkt_nodes[0]["end"] == "through_all"
    assert pkt_nodes[0].get("both_sides") is True

    ve = cx.verify_export(exp["ir"], profile="1.4", strict_intent=True, strict_fields=True)
    assert ve["ok"] is True, ve

    comp = compile_ir_graph(exp["ir"], tmp_path / "sym_rebuilt.FCStd", freecadcmd=cmd, timeout=90.0)
    assert comp["ok"] is True, comp
    got_v_m3 = comp["baseline"]["volume_m3"]
    assert abs(got_v_m3 - exp_v_m3) / exp_v_m3 < 1e-6


def test_v068_circular_pattern_binary_tree_fast_and_exact(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    src = tmp_path / "sprocket_synth.FCStd"
    script = f"""
import json, math, FreeCAD, Part
doc = FreeCAD.newDocument("SprocketSynth")
body = doc.addObject("PartDesign::Body", "Body")
sk = body.newObject("Sketcher::SketchObject", "Sketch")
# One pie/tooth block at x in [-2, 2], y in [0, 15]
for a, b in [((-2,0),(2,0)), ((2,0),(2,15)), ((2,15),(-2,15)), ((-2,15),(-2,0))]:
    sk.addGeometry(Part.LineSegment(FreeCAD.Vector(a[0],a[1],0), FreeCAD.Vector(b[0],b[1],0)), False)
pad = body.newObject("PartDesign::Pad", "Pad")
pad.Profile = sk
pad.Length = 3.0
doc.recompute()

pp = body.newObject("PartDesign::PolarPattern", "PolarPattern")
pp.Originals = [pad]
pp.Axis = (sk, ["N_Axis"])
pp.Occurrences = 24
pp.Angle = 360.0
doc.recompute()

# Two-disjoint-loop chamfer groove around outer tip (XZ plane)
sk_g = body.newObject("Sketcher::SketchObject", "Sketch001")
sk_g.Placement = FreeCAD.Placement(FreeCAD.Vector(0, 0, 0), FreeCAD.Rotation(FreeCAD.Vector(1, 0, 0), 90.0))
for r_box in [((13.0, 0.2), (16.0, 0.9)), ((13.0, 2.1), (16.0, 2.8))]:
    (x1, y1), (x2, y2) = r_box
    for a, b in [((x1,y1),(x2,y1)), ((x2,y1),(x2,y2)), ((x2,y2),(x1,y2)), ((x1,y2),(x1,y1))]:
        sk_g.addGeometry(Part.LineSegment(FreeCAD.Vector(a[0],a[1],0), FreeCAD.Vector(b[0],b[1],0)), False)
gr = body.newObject("PartDesign::Groove", "Groove")
gr.Profile = sk_g
gr.ReferenceAxis = (sk_g, ["V_Axis"])
gr.Angle = 360.0
doc.recompute()
assert "Up-to-date" in gr.State and gr.Shape.Volume > 100.0
doc.saveAs({str(src)!r})
print("META=" + json.dumps({{"vol_mm3": float(body.Shape.Volume)}}))
"""
    meta = _run_fc(script, cmd)
    orig_v_m3 = meta["vol_mm3"] * 1e-9

    exp = export_fcstd_to_ir(src, freecadcmd=cmd, timeout=90.0)
    assert exp["ok"] is True, exp
    t0 = time.perf_counter()
    comp = compile_ir_graph(exp["ir"], tmp_path / "sprocket_rebuilt.FCStd", freecadcmd=cmd, timeout=90.0)
    dt = time.perf_counter() - t0
    assert comp["ok"] is True, comp
    got_v_m3 = comp["baseline"]["volume_m3"]
    assert abs(got_v_m3 - orig_v_m3) / orig_v_m3 < 1e-6
    assert dt < 20.0, f"binary-tree circular_pattern took too long: {dt:.2f}s"


def test_v068_helix_right_handed_and_sweep_frenet_false_roundtrip(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    src = tmp_path / "washer_helix.FCStd"
    script = f"""
import json, FreeCAD, Part
doc = FreeCAD.newDocument("WasherHelix")
hx = doc.addObject("Part::Helix", "Helix")
hx.Pitch = 4.0
hx.Height = 4.0
hx.Radius = 15.0
hx.LocalCoord = 0  # Right-handed
sk = doc.addObject("Sketcher::SketchObject", "Sketch")
sk.Placement = FreeCAD.Placement(FreeCAD.Vector(0, 0, 0), FreeCAD.Rotation(FreeCAD.Vector(1, 0, 0), 90.0))
for a, b in [((10.0, 0.0), (15.0, 0.0)), ((15.0, 0.0), (15.0, 3.0)), ((15.0, 3.0), (10.0, 3.0)), ((10.0, 3.0), (10.0, 0.0))]:
    sk.addGeometry(Part.LineSegment(FreeCAD.Vector(a[0],a[1],0), FreeCAD.Vector(b[0],b[1],0)), False)
sw = doc.addObject("Part::Sweep", "Sweep")
sw.Sections = [sk]
sw.Spine = (hx, ["Edge1"])
sw.Solid = True
sw.Frenet = False
doc.recompute()
doc.saveAs({str(src)!r})
print("META=" + json.dumps({{"vol_mm3": float(sw.Shape.Volume), "local_coord": str(hx.LocalCoord), "frenet": bool(sw.Frenet)}}))
"""
    meta = _run_fc(script, cmd)
    assert "right" in meta["local_coord"].lower()
    assert meta["frenet"] is False
    orig_v_m3 = meta["vol_mm3"] * 1e-9

    exp = export_fcstd_to_ir(src, freecadcmd=cmd, timeout=90.0)
    assert exp["ok"] is True, exp
    hx_nodes = [n for n in exp["ir"]["nodes"] if n["type"] == "helix"]
    sw_nodes = [n for n in exp["ir"]["nodes"] if n["type"] == "sweep"]
    assert hx_nodes and hx_nodes[0]["handedness"] == "right"
    assert sw_nodes and sw_nodes[0].get("orientation") == "keep_normal_constant"

    ve = cx.verify_export(exp["ir"], profile="1.4", strict_intent=True, strict_fields=True)
    assert ve["ok"] is True, ve

    comp = compile_ir_graph(exp["ir"], tmp_path / "washer_rebuilt.FCStd", freecadcmd=cmd, timeout=90.0)
    assert comp["ok"] is True, comp
    got_v_m3 = comp["baseline"]["volume_m3"]
    assert abs(got_v_m3 - orig_v_m3) / orig_v_m3 < 1e-5


def test_v068_multi_root_and_boolean_placement_roundtrip(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    src = tmp_path / "multi_root_pl.FCStd"
    script = f"""
import json, FreeCAD, Part
doc = FreeCAD.newDocument("MultiRootPl")
b1 = doc.addObject("Part::Box", "BoxA")
b1.Length = 10.0; b1.Width = 10.0; b1.Height = 5.0
b2 = doc.addObject("Part::Box", "BoxB")
b2.Length = 4.0; b2.Width = 4.0; b2.Height = 5.0
b2.Placement = FreeCAD.Placement(FreeCAD.Vector(10.0, 0.0, 0.0), FreeCAD.Rotation())
fuse = doc.addObject("Part::MultiFuse", "Fusion")
fuse.Shapes = [b1, b2]
fuse.Placement = FreeCAD.Placement(FreeCAD.Vector(0.0, 0.0, 20.0), FreeCAD.Rotation())

# Independent second parametric root (non-overlapping)
b3 = doc.addObject("Part::Box", "BoxC")
b3.Length = 6.0; b3.Width = 6.0; b3.Height = 6.0
b3.Placement = FreeCAD.Placement(FreeCAD.Vector(30.0, 0.0, 0.0), FreeCAD.Rotation())
doc.recompute()
doc.saveAs({str(src)!r})
print("META=" + json.dumps({{"vol_mm3": float(fuse.Shape.Volume + b3.Shape.Volume), "fuse_zmin": float(fuse.Shape.BoundBox.ZMin)}}))
"""
    meta = _run_fc(script, cmd)
    assert abs(meta["fuse_zmin"] - 20.0) < 1e-6
    orig_v_m3 = meta["vol_mm3"] * 1e-9

    exp = export_fcstd_to_ir(src, freecadcmd=cmd, timeout=90.0)
    assert exp["ok"] is True, exp
    comp = compile_ir_graph(exp["ir"], tmp_path / "multi_root_rebuilt.FCStd", freecadcmd=cmd, timeout=90.0)
    assert comp["ok"] is True, comp
    got_v_m3 = comp["baseline"]["volume_m3"]
    assert abs(got_v_m3 - orig_v_m3) / orig_v_m3 < 1e-6
    # Verify the translated MultiFuse actually sits at Z=[20, 25], NOT Z=[0, 5]
    assert abs(comp["baseline"]["tight_bbox_m"]["max"][2] - 0.025) < 1e-5
