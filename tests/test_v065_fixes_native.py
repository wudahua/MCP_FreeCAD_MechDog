"""Native FreeCAD integration tests for v0.6.5 fixes:
- P0: STL & STEP export on non-ASCII Chinese Windows paths (FreeCAD 26.3 headless fix)
- P1: Generic concentric-circle ring IR lowers to editable/exportable PartDesign::Body
- P2/P3: Pad.depth deduplicates Pad.thickness via aliases while keeping L4 edit compatible
- Capability disclosure on B-Rep fallback (draft_angle)

Opt-in via ``FREECAD_TEST_COMMAND`` (JSON argv array pointing to FreeCADCmd).
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.crosscad.l4_edit import inspect_editable_parameters, l4_edit_parameter
from freecad_mcp.tools import build_parametric_part, export_model

RAW_CMD = os.environ.get("FREECAD_TEST_COMMAND")
COMMAND = json.loads(RAW_CMD) if RAW_CMD else None

pytestmark = pytest.mark.skipif(not COMMAND, reason="FREECAD_TEST_COMMAND not set")


def test_stl_and_step_export_unicode_path(tmp_path: Path) -> None:
    fc_path = tmp_path / "建模盒体.FCStd"
    built = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk1", "primitives": [{"type": "rectangle", "width": 40.0, "height": 30.0}]},
            {"op": "pad", "sketch": "Sk1", "length_mm": 15.0, "name": "Pad"},
        ],
        freecadcmd=COMMAND,
    )
    assert built["ok"] is True, built

    cn_dir = tmp_path / "中文导出 目录"
    stl_out = cn_dir / "模型_导出.stl"
    step_out = cn_dir / "模型_导出.step"

    r_stl = export_model(fc_path, stl_out, fmt="stl", freecadcmd=COMMAND)
    assert r_stl["ok"] is True, r_stl
    assert stl_out.is_file() and stl_out.stat().st_size > 0

    r_step = export_model(fc_path, step_out, fmt="step", freecadcmd=COMMAND)
    assert r_step["ok"] is True, r_step
    assert step_out.is_file() and step_out.stat().st_size > 0


def test_generic_concentric_ring_lowers_to_partdesign_l4_and_export(tmp_path: Path) -> None:
    ring_ir = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0157},
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0127},
                ],
            },
            {
                "id": "ext1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "depth": 0.1,
                "end": "blind",
            },
        ],
    }
    fc_path = tmp_path / "ring.FCStd"
    compiled = compile_ir_graph(ring_ir, fc_path, freecadcmd=COMMAND)
    assert compiled["ok"] is True, compiled
    assert compiled["parametric_mode"] == "partdesign"
    assert compiled["transfer_tier"] == "feature"
    assert compiled["capability"]["editable"] is True
    assert compiled["capability"]["exportable"] is True

    exp_v = math.pi * ((0.0157 / 2.0) ** 2 - (0.0127 / 2.0) ** 2) * 0.1
    assert math.isclose(compiled["baseline"]["volume_m3"], exp_v, rel_tol=1e-5)

    insp = inspect_editable_parameters(fc_path, freecadcmd=COMMAND)
    assert insp["ok"] is True and insp["parameter_count"] >= 3

    edited = l4_edit_parameter(
        fc_path, "ext1.depth", 0.05, output_fcstd=tmp_path / "ring_50.FCStd", freecadcmd=COMMAND
    )
    assert edited["ok"] is True, edited
    assert math.isclose(edited["volume_after_m3"], exp_v * 0.5, rel_tol=1e-5)

    exported = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exported["ok"] is True, exported


def test_pad_depth_deduplicates_thickness_alias_and_draft_reports_capability(tmp_path: Path) -> None:
    fc_path = tmp_path / "box.FCStd"
    built = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk1", "primitives": [{"type": "rectangle", "width": 80.0, "height": 60.0}]},
            {"op": "pad", "sketch": "Sk1", "length_mm": 20.0, "name": "Pad"},
        ],
        freecadcmd=COMMAND,
    )
    assert built["ok"] is True, built

    insp = inspect_editable_parameters(fc_path, freecadcmd=COMMAND)
    canonicals = [p["canonical"] for p in insp["parameters"]]
    assert "Pad.depth" in canonicals
    assert "Pad.thickness" not in canonicals
    pad_entry = next(p for p in insp["parameters"] if p["canonical"] == "Pad.depth")
    assert "Pad.thickness" in pad_entry["aliases"]

    # Legacy alias Pad.thickness still works in L4 edit
    edited = l4_edit_parameter(
        fc_path, "Pad.thickness", 0.03, output_fcstd=tmp_path / "box_30.FCStd", freecadcmd=COMMAND
    )
    assert edited["ok"] is True, edited
    assert math.isclose(edited["volume_after_m3"], 0.08 * 0.06 * 0.03, rel_tol=1e-5)

    # Draft extrude falls back to B-Rep with explicit capability disclosure
    draft_ir = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02}],
            },
            {
                "id": "ext1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "depth": 0.02,
                "end": "blind",
                "draft_angle": math.radians(10.0),
                "draft_outward": False,
            },
        ],
    }
    res_d = compile_ir_graph(draft_ir, tmp_path / "cone.FCStd", freecadcmd=COMMAND)
    assert res_d["ok"] is True, res_d
    assert res_d["parametric_mode"] == "brep"
    assert res_d["capability"]["editable"] is False
    assert res_d["capability"]["exportable"] is False
    assert res_d["capability"]["fallback_reason"]
