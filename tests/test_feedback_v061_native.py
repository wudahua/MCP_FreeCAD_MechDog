"""Native FreeCAD regression tests for MCP_FreeCAD_MechDog v0.6.1 feedback fixes."""

from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path

import crosscad_ir as cx
import pytest

from freecad_mcp.crosscad.baseline import compare_against_baseline
from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.tools.parametric import assemble_parts, build_parametric_part, measure_body

COMMAND = json.loads(os.environ.get("FREECAD_TEST_COMMAND", "null"))
pytestmark = pytest.mark.skipif(COMMAND is None, reason="set FREECAD_TEST_COMMAND to a JSON argv")

_ID_RE = re.compile(r"^[a-z][a-z0-9_]*$")


def _box_graph(width: float = 0.04, depth: float = 0.03, height: float = 0.01) -> dict:
    return {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {"id": "b1", "type": "box", "width": width, "depth": depth, "height": height},
        ],
    }


def test_r2_1_partdesign_uppercase_export_sanitizes_ids_and_validates(tmp_path: Path) -> None:
    fc_path = tmp_path / "UpperPlate.FCStd"
    built = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {
                "op": "create_sketch",
                "name": "BaseSketch",
                "body": "Body",
                "plane": "XY_Plane",
                "primitives": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 60.0, "height": 40.0}],
            },
            {"op": "pad", "name": "BasePad", "body": "Body", "sketch": "BaseSketch", "length_mm": 10.0},
            {
                "op": "create_sketch",
                "name": "HoleSketch",
                "body": "Body",
                "plane": "XY_Plane",
                "offset_mm": 10.0,
                "primitives": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 12.0}],
            },
            {"op": "pocket", "name": "HolePocket", "body": "Body", "sketch": "HoleSketch", "mode": "through_all"},
        ],
        body="Body",
        freecadcmd=COMMAND,
    )
    assert built["ok"], built
    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"], exp
    assert isinstance(exp.get("source_summary"), dict)
    ir = exp["ir"]
    for node in ir["nodes"]:
        assert _ID_RE.match(node["id"]), f"Unsanitized node ID: {node['id']!r}"
    validation = cx.validate(ir, profile="1.4")
    assert validation.ok, validation

    rt = compile_ir_graph(ir, tmp_path / "UpperPlate_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"], rt
    m = built["metrics"]
    expected_si = {
        "units": "meters",
        "density_kg_m3": 1000.0,
        "volume_m3": m["volume_mm3"] * 1e-9,
        "surface_area_m2": m["area_mm2"] * 1e-6,
        "center_of_mass_m": [c * 1e-3 for c in m["center_of_mass_mm"]],
        "tight_bbox_m": {
            "min": [c * 1e-3 for c in m["tight_bbox_mm"]["min"]],
            "max": [c * 1e-3 for c in m["tight_bbox_mm"]["max"]],
        },
        "inertia_com_kg_m2": m["inertia_com_kg_m2"],
    }
    cmp_res = compare_against_baseline(expected_si, rt["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", cmp_res


def test_fc02_fc04_assembly_transform_13_units_and_mates_metadata(tmp_path: Path) -> None:
    p1 = tmp_path / "P1.FCStd"
    p2 = tmp_path / "P2.FCStd"
    assert compile_ir_graph(_box_graph(0.02, 0.02, 0.01), p1, freecadcmd=COMMAND)["ok"]
    assert compile_ir_graph(_box_graph(0.02, 0.02, 0.01), p2, freecadcmd=COMMAND)["ok"]

    asm_path = tmp_path / "AsmMeters.FCStd"
    res = assemble_parts(
        asm_path,
        [
            {
                "name": "BlockA",
                "fcstd_path": str(p1),
                "transform_13": [1, 0, 0, 0, 1, 0, 0, 0, 1, 0.05, 0.0, 0.0, 1.0],
            },
            {
                "name": "BlockB",
                "fcstd_path": str(p2),
                "transform_13": [1, 0, 0, 0, 1, 0, 0, 0, 1, 0.0, 100.0, 0.0, 1.0],
                "transform_13_units": "mm",
            },
        ],
        mates=[{"type": "coincident", "parts": ["BlockA", "BlockB"]}],
        transform_13_units="m",
        freecadcmd=COMMAND,
    )
    assert res["ok"], res
    assert res["clash_free"] is True
    assert res["mates_mode"] == "metadata_only"
    assert res["transform_13_units"] == "m"
    assert "metadata only" in res["mates_note"]
    assert "plane" in res["face_type_census_lower"]
    by_name = {p["name"]: p for p in res["placements"]}
    assert math.isclose(by_name["BlockA"]["translation_mm"][0], 50.0, abs_tol=1e-6)
    assert math.isclose(by_name["BlockB"]["translation_mm"][1], 100.0, abs_tol=1e-6)


def test_fc03_fc06_fillet_critical_radius_and_edge_length_anchor(tmp_path: Path) -> None:
    crit_graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {"id": "b1", "type": "box", "width": 0.01, "depth": 0.01, "height": 0.01},
            {
                "id": "f1",
                "type": "fillet",
                "radius": 0.05,
                "edges": [{"near": [0.005, 0.005, 0.0], "kind": "line", "length": 0.01}],
            },
        ],
    }
    crit_res = compile_ir_graph(crit_graph, tmp_path / "crit.FCStd", freecadcmd=COMMAND)
    assert crit_res["ok"] is False
    assert crit_res["error_code"] in ("OCCT_FILLET_CRITICAL_RADIUS", "OCCT_FILLET_INVALID_SOLID"), crit_res

    bad_len_graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {"id": "b1", "type": "box", "width": 0.04, "depth": 0.02, "height": 0.01},
            {
                "id": "f1",
                "type": "fillet",
                "radius": 0.002,
                "edges": [{"near": [0.02, 0.01, 0.0], "kind": "line", "length": 0.017}],
            },
        ],
    }
    bad_len_res = compile_ir_graph(bad_len_graph, tmp_path / "bad_len.FCStd", freecadcmd=COMMAND)
    assert bad_len_res["ok"] is False
    assert bad_len_res["error_code"] == "EDGE_ANCHOR_NOT_FOUND", bad_len_res

    ok_len_graph = json.loads(json.dumps(bad_len_graph))
    ok_len_graph["nodes"][1]["edges"][0]["length"] = 0.01
    ok_len_res = compile_ir_graph(ok_len_graph, tmp_path / "ok_len.FCStd", freecadcmd=COMMAND)
    assert ok_len_res["ok"] is True, ok_len_res


def test_fc07_fc09_measure_baseline_flatten_and_no_fcbak(tmp_path: Path) -> None:
    fc_path = tmp_path / "BlockNoBak.FCStd"
    c1 = compile_ir_graph(_box_graph(0.04, 0.03, 0.01), fc_path, freecadcmd=COMMAND)
    assert c1["ok"], c1
    # Overwrite the same path twice to verify zero .FCBak / .__tmp__ leftovers
    c2 = compile_ir_graph(_box_graph(0.04, 0.03, 0.01), fc_path, freecadcmd=COMMAND)
    assert c2["ok"], c2
    assert not list(tmp_path.glob("*.FCBak"))
    assert not list(tmp_path.glob("*__tmp__*"))

    nested_baseline = tmp_path / "sw_layer1_baseline.json"
    nested_baseline.write_text(
        json.dumps({"units": "meters", "mass_properties": c2["baseline"]}),
        encoding="utf-8",
    )
    meas = measure_body(fc_path, baseline_path=nested_baseline, freecadcmd=COMMAND)
    assert meas["ok"], meas
    assert "plane" in meas["metrics"]["face_type_census_lower"]
    assert meas["baseline_comparison"]["verdict"] == "PASS_CORE_STRICT", meas["baseline_comparison"]

    # Overwrite via build_parametric_part too
    bp1 = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk", "body": "Body", "primitives": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 20, "height": 20}]},
            {"op": "pad", "name": "Pad", "body": "Body", "sketch": "Sk", "length_mm": 5},
        ],
        body="Body",
        freecadcmd=COMMAND,
    )
    assert bp1["ok"], bp1
    assert not list(tmp_path.glob("*.FCBak"))
    assert not list(tmp_path.glob("*__tmp__*"))
