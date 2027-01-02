"""Native FreeCAD regression tests for MCP_FreeCAD_MechDog v0.7.1 feedback fixes."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import crosscad_ir as cx
import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.headless import run_headless
from freecad_mcp.tools.parametric import assemble_parts, measure_body


def _freecadcmd() -> list[str]:
    raw = os.environ.get("FREECAD_TEST_COMMAND")
    if not raw:
        pytest.skip("FREECAD_TEST_COMMAND not set")
    return json.loads(raw)


def test_v071_partdesign_both_sides_through_all_and_roundtrip(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_box",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.05, "height": 0.04}],
            },
            {
                "id": "pad_box",
                "type": "extrude",
                "sketch": "sk_box",
                "operation": "boss",
                "end": "mid_plane",
                "depth": 0.03,
            },
            {
                "id": "sk_hole",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.008}],
            },
            {
                "id": "cut_hole",
                "type": "extrude",
                "sketch": "sk_hole",
                "operation": "cut",
                "end": "through_all",
                "both_sides": True,
            },
        ],
    }
    fcstd = tmp_path / "both_sides_pd.FCStd"
    res = compile_ir_graph(graph, fcstd, freecadcmd=cmd)
    assert res["ok"] is True, res
    assert res["parametric_mode"] == "partdesign", res
    exp_mm3 = 50.0 * 40.0 * 30.0 - math.pi * (4.0**2) * 30.0
    got_mm3 = res["baseline"]["volume_m3"] * 1e9
    assert abs(got_mm3 - exp_mm3) / exp_mm3 < 1e-5, (got_mm3, exp_mm3)

    exp = export_fcstd_to_ir(fcstd, freecadcmd=cmd)
    assert exp["ok"] is True, exp
    rt = compile_ir_graph(exp["ir"], tmp_path / "both_sides_rt.FCStd", freecadcmd=cmd)
    assert rt["ok"] is True, rt
    rt_mm3 = rt["baseline"]["volume_m3"] * 1e9
    assert abs(rt_mm3 - exp_mm3) / exp_mm3 < 1e-5, (rt_mm3, exp_mm3)


def test_v071_revolve_near_360_snaps_without_seam_sliver(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_prof",
                "type": "sketch",
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
                "profile": [
                    {"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.01, "y2": 0.0},
                    {"kind": "line", "x1": 0.01, "y1": 0.0, "x2": 0.01, "y2": 0.02},
                    {"kind": "line", "x1": 0.01, "y1": 0.02, "x2": 0.0, "y2": 0.02},
                    {"kind": "line", "x1": 0.0, "y1": 0.02, "x2": 0.0, "y2": 0.0},
                ],
            },
            {
                "id": "rev1",
                "type": "revolve",
                "sketch": "sk_prof",
                "operation": "boss",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.02},
                "angle": math.radians(359.999982),
            },
        ],
    }
    fcstd = tmp_path / "rev_360.FCStd"
    res = compile_ir_graph(graph, fcstd, freecadcmd=cmd)
    assert res["ok"] is True, res
    exp_vol_m3 = math.pi * (0.01**2) * 0.02
    exp_area_m2 = 2.0 * math.pi * (0.01**2) + 2.0 * math.pi * 0.01 * 0.02
    assert abs(res["baseline"]["volume_m3"] - exp_vol_m3) / exp_vol_m3 < 1e-6
    assert abs(res["baseline"]["surface_area_m2"] - exp_area_m2) / exp_area_m2 < 1e-6

    m = measure_body(fcstd, freecadcmd=cmd)
    assert m["ok"] is True, m
    assert m["metrics"]["topology"]["faces"] == 3, m["metrics"]["topology"]


def test_v071_fillet_hint_disambiguates_cylinder_seam(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    base_graph = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.03}],
            },
            {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.02},
            {
                "id": "f1",
                "type": "fillet",
                "radius": 0.002,
                "edges": [{"near": [-0.015, 0.0, 0.02], "kind": "circle", "radius": 0.015, "full_loop": True}],
            },
        ],
    }
    ref = compile_ir_graph(base_graph, tmp_path / "fil_ref.FCStd", freecadcmd=cmd)
    assert ref["ok"] is True, ref

    hint_graph = json.loads(json.dumps(base_graph))
    hint_graph["nodes"][2]["edges"] = [{"near": [-0.015, 0.0, 0.02], "hint": "circle edge r=0.015"}]
    got = compile_ir_graph(hint_graph, tmp_path / "fil_hint.FCStd", freecadcmd=cmd)
    assert got["ok"] is True, got
    cmp_res = cx.baseline.compare(ref["baseline"], got["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_v071_measure_body_fingerprint_and_assemble_4x4_wrapped(tmp_path: Path) -> None:
    cmd = _freecadcmd()
    box_fc = tmp_path / "unit_box.FCStd"
    comp_fc = tmp_path / "two_solids.FCStd"
    script = f"""
import FreeCAD as App, Part
d1 = App.newDocument("UnitBox")
o1 = d1.addObject("Part::Feature", "Box")
o1.Shape = Part.makeBox(10.0, 20.0, 30.0)
d1.recompute()
d1.saveAs({str(box_fc)!r})
App.closeDocument(d1.Name)

d2 = App.newDocument("TwoSolids")
o2 = d2.addObject("Part::Feature", "Pair")
b1 = Part.makeBox(10.0, 10.0, 10.0, App.Vector(0, 0, 0))
b2 = Part.makeBox(10.0, 10.0, 10.0, App.Vector(20, 0, 0))
o2.Shape = Part.makeCompound([b1, b2])
d2.recompute()
d2.saveAs({str(comp_fc)!r})
App.closeDocument(d2.Name)
"""
    run = run_headless(script, 60.0, cmd)
    assert run.get("success") and box_fc.is_file() and comp_fc.is_file(), run

    m_comp = measure_body(comp_fc, freecadcmd=cmd)
    assert m_comp["ok"] is True, m_comp
    mm = m_comp["metrics"]
    assert abs(mm["volume_m3"] - 2.0e-6) < 1e-12
    assert abs(mm["area_m2"] - 1.2e-3) < 1e-9
    assert abs(mm["center_of_mass_m"][0] - 0.015) < 1e-9
    assert abs(mm["face_type_area_mm2"]["Plane"] - 1200.0) < 1e-6

    asm_fc = tmp_path / "asm_4x4.FCStd"
    asm = assemble_parts(
        asm_fc,
        [
            {
                "name": "box_1",
                "fcstd_path": str(box_fc),
                "transform_4x4": [
                    1, 0, 0, 0.0,
                    0, 1, 0, 0.0,
                    0, 0, 1, 0.0,
                    0, 0, 0, 1.0,
                ],
            },
            {
                "name": "box_2",
                "fcstd_path": str(box_fc),
                "transform_4x4": [
                    [1, 0, 0, 0.05],
                    [0, 1, 0, 0.0],
                    [0, 0, 1, 0.0],
                    [0, 0, 0, 1.0],
                ],
            },
        ],
        transform_13_units="m",
        check_clashes=True,
        wrap_in_part=True,
        assembly_name="TestAsm",
        freecadcmd=cmd,
    )
    assert asm["ok"] is True, asm
    assert asm["wrapped_in_part"] is True
    assert asm["unique_source_count"] == 1
    assert asm["part_count"] == 2
    assert asm["clash_free"] is True
    assert abs(asm["total_volume_m3"] - 1.2e-5) < 1e-12
    assert abs(asm["center_of_mass_m"][0] - 0.03) < 1e-9
    assert abs(asm["tight_bbox_m"]["max"][0] - 0.06) < 1e-9
