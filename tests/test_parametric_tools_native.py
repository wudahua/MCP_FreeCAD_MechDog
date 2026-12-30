"""End-to-end native FreeCAD tests for structured PartDesign parametric tools."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.l4_edit import inspect_editable_parameters, l4_edit_parameter
from freecad_mcp.tools import (
    assemble_parts,
    build_parametric_part,
    create_body,
    create_sketch,
    fillet_chamfer,
    hole,
    measure_body,
    pad,
    pocket,
    sweep_or_shell,
)

COMMAND = json.loads(os.environ.get("FREECAD_TEST_COMMAND", "null"))
pytestmark = pytest.mark.skipif(COMMAND is None, reason="set FREECAD_TEST_COMMAND to a JSON argv")


def test_incremental_partdesign_modeling_and_l4_edit(tmp_path: Path) -> None:
    fc = tmp_path / "plate.FCStd"
    assert create_body(fc, "Body", freecadcmd=COMMAND)["ok"]
    assert create_sketch(
        fc,
        "SkBase",
        [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 80, "height": 60}],
        plane="XY_Plane",
        freecadcmd=COMMAND,
    )["ok"]
    r_pad = pad(fc, "SkBase", 20.0, name="PadBase", expect={"volume_mm3": 96000.0}, freecadcmd=COMMAND)
    assert r_pad["ok"], json.dumps(r_pad, ensure_ascii=False)

    # Attach hole sketch to datum XY_Plane (TNP-immune across FreeCAD 1.1.x and 26.x)
    assert create_sketch(
        fc,
        "SkHole",
        [{"kind": "circle", "cx": 0, "cy": 0, "diameter": 10}],
        plane="XY_Plane",
        freecadcmd=COMMAND,
    )["ok"]
    expected_base_area = 4800.0 - 25.0 * math.pi
    r_pkt = pocket(
        fc,
        "SkHole",
        mode="through_all",
        reversed=True,
        name="PktHole",
        expect={"volume_mm3": expected_base_area * 20.0},
        freecadcmd=COMMAND,
    )
    assert r_pkt["ok"], json.dumps(r_pkt, ensure_ascii=False)

    # Seamlessly L4-editable by CrossCAD-IR cold-start tool!
    info = inspect_editable_parameters(fc, freecadcmd=COMMAND)
    assert info["ok"], json.dumps(info, ensure_ascii=False)
    names = [p["canonical"] for p in info["parameters"]]
    assert "PadBase.depth" in names and "SkBase.width" in names
    fc_30 = tmp_path / "plate_30.FCStd"
    edited = l4_edit_parameter(
        fc,
        "PadBase.depth",
        0.030,
        expected_before_m=0.020,
        output_fcstd=fc_30,
        freecadcmd=COMMAND,
    )
    assert edited["ok"] and edited["saved_reloaded"], json.dumps(edited, ensure_ascii=False)
    assert math.isclose(
        edited["volume_after_m3"] - edited["volume_before_m3"],
        expected_base_area * 10.0 * 1e-9,
        rel_tol=1e-5,
    )

    # Apply outer-corner fillet on the L4-edited body and verify geometry
    expected_fil_area = expected_base_area - (9.0 - 9.0 * math.pi / 4.0)
    r_fil = fillet_chamfer(
        fc_30,
        "fillet",
        [[40, 30, 15]],
        3.0,
        name="FilCorner",
        expect={"volume_mm3": expected_fil_area * 30.0},
        freecadcmd=COMMAND,
    )
    assert r_fil["ok"], json.dumps(r_fil, ensure_ascii=False)
    m = measure_body(fc_30, freecadcmd=COMMAND)
    assert m["ok"] and m["metrics"]["is_valid"] and m["metrics"]["topology"]["solids"] == 1, json.dumps(m, ensure_ascii=False)

    # FreeCAD 1.1.4 fails TNP remapping ("Invalid edge link: ;#11:2;...") when editing
    # PadBase.Length underneath an existing PartDesign::Fillet, while FreeCAD >= 26 resolves
    # the edge link cleanly. Keep _run_l4_edit strict and verify filleted L4 edit on >= 26.
    major = int(str(edited.get("freecad_version", "0")).split(".")[0])
    if major >= 26:
        edited2 = l4_edit_parameter(
            fc_30,
            "PadBase.depth",
            0.035,
            expected_before_m=0.030,
            output_fcstd=tmp_path / "plate_35.FCStd",
            freecadcmd=COMMAND,
        )
        assert edited2["ok"] and edited2["saved_reloaded"], json.dumps(edited2, ensure_ascii=False)
        assert math.isclose(
            edited2["volume_after_m3"] - edited2["volume_before_m3"],
            expected_fil_area * 5.0 * 1e-9,
            rel_tol=1e-5,
        )


def test_build_revolved_flanged_shaft_with_expect_and_export(tmp_path: Path) -> None:
    fc = tmp_path / "shaft.FCStd"
    step_out = tmp_path / "shaft.step"
    stl_out = tmp_path / "shaft.stl"
    expected_vol = math.pi * (25.0 ** 2 * 12.0 + 12.0 ** 2 * 33.0)
    res = build_parametric_part(
        fc,
        [
            {"op": "create_body", "name": "ShaftBody"},
            {
                "op": "create_sketch",
                "name": "SkProf",
                "plane": "XZ_Plane",
                "primitives": [
                    {
                        "kind": "polyline",
                        "closed": True,
                        "points": [[0, 0], [25, 0], [25, 12], [12, 12], [12, 45], [0, 45]],
                    }
                ],
            },
            {"op": "revolve", "name": "RevShaft", "sketch": "SkProf", "axis": "V", "angle_deg": 360.0},
            {"op": "export_step", "output_path": str(step_out)},
            {"op": "export_stl", "output_path": str(stl_out)},
        ],
        expect={"volume_mm3": expected_vol, "solids": 1},
        freecadcmd=COMMAND,
    )
    assert res["ok"], json.dumps(res, ensure_ascii=False)
    assert step_out.is_file() and step_out.stat().st_size > 100
    assert stl_out.is_file() and stl_out.stat().st_size > 100

    # Assertion mismatch fails cleanly
    bad = measure_body(fc, expect={"volume_mm3": 123.0}, freecadcmd=COMMAND)
    assert bad["ok"] is False
    assert bad["metrics"]["assertions_passed"] is False


def test_counterbore_hole_thickness_shell_and_pipe(tmp_path: Path) -> None:
    # Counterbore hole
    fc_h = tmp_path / "cbore.FCStd"
    expected_cb = 50.0 * 50.0 * 20.0 - math.pi * (4.0 ** 2 * 15.0 + 7.0 ** 2 * 5.0)
    rh = build_parametric_part(
        fc_h,
        [
            {"op": "create_body"},
            {"op": "create_sketch", "name": "SkB", "primitives": [{"kind": "rectangle", "width": 50, "height": 50}]},
            {"op": "pad", "sketch": "SkB", "length_mm": 20},
            {"op": "create_sketch", "name": "SkH", "face_near_mm": [0, 0, 20], "primitives": [{"kind": "circle", "diameter": 8}]},
            {
                "op": "hole", "sketch": "SkH", "diameter_mm": 8, "through": True,
                "counterbore_diameter_mm": 14, "counterbore_depth_mm": 5, "reversed": False,
            },
        ],
        expect={"volume_mm3": expected_cb},
        freecadcmd=COMMAND,
    )
    assert rh["ok"], json.dumps(rh, ensure_ascii=False)

    # Shell thickness
    fc_s = tmp_path / "shell.FCStd"
    rs = build_parametric_part(
        fc_s,
        [
            {"op": "create_body"},
            {"op": "create_sketch", "name": "SkS", "primitives": [{"kind": "rectangle", "width": 50, "height": 50}]},
            {"op": "pad", "sketch": "SkS", "length_mm": 20},
            {"op": "thickness", "remove_face_near_mm": [[0, 0, 20]], "thickness_mm": 3.0, "inward": True},
        ],
        expect={"volume_mm3": 50 * 50 * 20 - 44 * 44 * 17},
        freecadcmd=COMMAND,
    )
    assert rs["ok"], json.dumps(rs, ensure_ascii=False)

    # AdditivePipe sweep
    fc_p = tmp_path / "pipe.FCStd"
    rp = build_parametric_part(
        fc_p,
        [
            {"op": "create_body"},
            {"op": "create_sketch", "name": "Spine", "plane": "XY_Plane", "primitives": [{"kind": "line", "x1": 0, "y1": 0, "x2": 40, "y2": 0}]},
            {"op": "create_sketch", "name": "Prof", "plane": "YZ_Plane", "primitives": [{"kind": "circle", "diameter": 10}]},
            {"op": "pipe", "profile_sketch": "Prof", "spine_sketch": "Spine"},
        ],
        expect={"volume_mm3": math.pi * 25.0 * 40.0},
        freecadcmd=COMMAND,
    )
    assert rp["ok"], json.dumps(rp, ensure_ascii=False)


def test_assemble_parts_and_clash_detection(tmp_path: Path) -> None:
    cube_fc = tmp_path / "cube.FCStd"
    r_cube = build_parametric_part(
        cube_fc,
        [
            {"op": "create_body", "name": "CubeBody"},
            {"op": "create_sketch", "name": "SkC", "primitives": [{"kind": "rectangle", "width": 20, "height": 20}]},
            {"op": "pad", "sketch": "SkC", "length_mm": 20},
        ],
        expect={"volume_mm3": 8000.0},
        freecadcmd=COMMAND,
    )
    assert r_cube["ok"], json.dumps(r_cube, ensure_ascii=False)

    # Disjoint cubes: 30 mm apart -> zero clash
    ok_asm = assemble_parts(
        tmp_path / "asm_ok.FCStd",
        [
            {"name": "C1", "fcstd_path": str(cube_fc), "translation_mm": [0, 0, 0]},
            {"name": "C2", "fcstd_path": str(cube_fc), "translation_mm": [30, 0, 0]},
        ],
        freecadcmd=COMMAND,
    )
    assert ok_asm["ok"] and ok_asm["clash_free"] is True
    assert math.isclose(ok_asm["total_volume_mm3"], 16000.0, rel_tol=1e-6)

    # Overlapping cubes: 15 mm apart -> 5 x 20 x 20 = 2,000 mm3 clash
    clash_asm = assemble_parts(
        tmp_path / "asm_clash.FCStd",
        [
            {"name": "C1", "fcstd_path": str(cube_fc), "translation_mm": [0, 0, 0]},
            {"name": "C2", "fcstd_path": str(cube_fc), "translation_mm": [15, 0, 0]},
        ],
        freecadcmd=COMMAND,
    )
    assert clash_asm["ok"] and clash_asm["clash_free"] is False
    assert len(clash_asm["clashes"]) == 1
    assert math.isclose(clash_asm["clashes"][0]["overlap_volume_mm3"], 2000.0, rel_tol=1e-5)
