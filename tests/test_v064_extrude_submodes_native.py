"""Native FreeCAD integration tests for v0.6.4: draft extrude, flip_side_to_cut,
2D/3D region_anchors, FC-4 parametric assembly isolation, and FC-3 bisect fillet.

Opt-in via ``FREECAD_TEST_COMMAND`` (JSON argv array pointing to FreeCADCmd).
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Any

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.headless import run_headless

RAW_CMD = os.environ.get("FREECAD_TEST_COMMAND")
COMMAND = json.loads(RAW_CMD) if RAW_CMD else None
WORKER_PATH = Path(__file__).resolve().parents[1] / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"

pytestmark = pytest.mark.skipif(not COMMAND, reason="FREECAD_TEST_COMMAND not set")


def _run_worker_direct(graph: dict[str, Any], out_fcstd: Path, out_res: Path, pkg_root: Path | None = None) -> dict[str, Any]:
    job_path = out_res.with_suffix(".job.json")
    job_path.write_text(
        json.dumps({
            "graph": graph,
            "out_fcstd": str(out_fcstd),
            "out_result": str(out_res),
            "package_root": str(pkg_root or out_res.parent),
            "apply_sketch_intent": False,
        }),
        encoding="utf-8",
    )
    snippet = f"import runpy; ns = runpy.run_path({str(WORKER_PATH)!r}); ns['run_job']({str(job_path)!r})"
    run = run_headless(snippet, 120.0, COMMAND)
    assert run["success"], run
    return json.loads(out_res.read_text(encoding="utf-8"))


def test_extrude_draft_circle_and_rect_analytical(tmp_path: Path) -> None:
    # Circle frustum: r0=10mm, h=20mm, draft=10 deg outward & inward
    ang = math.radians(10.0)
    r0, h = 0.010, 0.020
    for outward in (True, False):
        r1 = r0 + (h * math.tan(ang) if outward else -h * math.tan(ang))
        expected_v = math.pi * h / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1)
        g = {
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
                    "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": r0 * 2.0}],
                },
                {
                    "id": "ext1",
                    "type": "extrude",
                    "sketch": "sk1",
                    "operation": "boss",
                    "depth": h,
                    "end": "blind",
                    "draft_angle": ang,
                    "draft_outward": outward,
                },
            ],
        }
        res = compile_ir_graph(g, tmp_path / f"cyl_{outward}.FCStd", freecadcmd=COMMAND)
        assert res["ok"] is True, res
        assert math.isclose(res["baseline"]["volume_m3"], expected_v, rel_tol=1e-5)

    # Rectangle frustum: 40x30mm, h=15mm, draft=8 deg outward & inward
    w0, l0, hr, ar = 0.040, 0.030, 0.015, math.radians(8.0)
    for outward in (True, False):
        d = hr * math.tan(ar) * (1.0 if outward else -1.0)
        a0 = w0 * l0
        a1 = (w0 + 2.0 * d) * (l0 + 2.0 * d)
        expected_vr = hr / 3.0 * (a0 + a1 + math.sqrt(a0 * a1))
        g_rect = {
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
                    "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": w0, "height": l0}],
                },
                {
                    "id": "ext1",
                    "type": "extrude",
                    "sketch": "sk1",
                    "operation": "boss",
                    "depth": hr,
                    "end": "blind",
                    "draft_angle": ar,
                    "draft_outward": outward,
                },
            ],
        }
        res_r = compile_ir_graph(g_rect, tmp_path / f"rect_{outward}.FCStd", freecadcmd=COMMAND)
        assert res_r["ok"] is True, res_r
        assert math.isclose(res_r["baseline"]["volume_m3"], expected_vr, rel_tol=1e-4)


def test_extrude_region_anchors_selection_and_miss(tmp_path: Path) -> None:
    # Two adjacent non-overlapping rectangles sharing an edge: select ONLY left one (20x20x10 = 4000 mm3)
    g = {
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
                    {"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.04, "y2": 0.0},
                    {"kind": "line", "x1": 0.04, "y1": 0.0, "x2": 0.04, "y2": 0.02},
                    {"kind": "line", "x1": 0.04, "y1": 0.02, "x2": 0.0, "y2": 0.02},
                    {"kind": "line", "x1": 0.0, "y1": 0.02, "x2": 0.0, "y2": 0.0},
                    {"kind": "line", "x1": 0.02, "y1": 0.0, "x2": 0.02, "y2": 0.02},
                ],
            },
            {
                "id": "ext1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "depth": 0.01,
                "end": "blind",
                "region_anchors": [{"interior_point": [0.01, 0.01]}],
            },
        ],
    }
    res = compile_ir_graph(g, tmp_path / "region_left.FCStd", freecadcmd=COMMAND)
    assert res["ok"] is True, res
    assert math.isclose(res["baseline"]["volume_m3"], 0.02 * 0.02 * 0.01, rel_tol=1e-5)

    # Off-plane 3D anchor projects onto right region (z=0.05 off sketch plane z=0)
    g["nodes"][1]["region_anchors"] = [{"point_3d": [0.03, 0.01, 0.05]}]
    res_3d = compile_ir_graph(g, tmp_path / "region_right.FCStd", freecadcmd=COMMAND)
    assert res_3d["ok"] is True, res_3d
    assert math.isclose(res_3d["baseline"]["volume_m3"], 0.02 * 0.02 * 0.01, rel_tol=1e-5)

    # Unmatched anchor must fail closed with REGION_ANCHOR_NOT_FOUND
    g["nodes"][1]["region_anchors"] = [{"interior_point": [0.20, 0.20]}]
    res_miss = compile_ir_graph(g, tmp_path / "region_miss.FCStd", freecadcmd=COMMAND)
    assert res_miss["ok"] is False
    assert res_miss["error_code"] == "REGION_ANCHOR_NOT_FOUND"


def test_worker_flip_side_to_cut_hex_nut_exact(tmp_path: Path) -> None:
    # Hex nut with dual 60-deg chamfered outer cuts (matching gripper nut baseline 28.5281 mm3)
    hex_r = 0.002598076
    hx = 0.00225
    hy = 0.001299038
    hex_profile = [
        {"kind": "line", "x1": 0.0, "y1": -hex_r, "x2": hx, "y2": -hy},
        {"kind": "line", "x1": hx, "y1": -hy, "x2": hx, "y2": hy},
        {"kind": "line", "x1": hx, "y1": hy, "x2": 0.0, "y2": hex_r},
        {"kind": "line", "x1": 0.0, "y1": hex_r, "x2": -hx, "y2": hy},
        {"kind": "line", "x1": -hx, "y1": hy, "x2": -hx, "y2": -hy},
        {"kind": "line", "x1": -hx, "y1": -hy, "x2": 0.0, "y2": -hex_r},
        {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.002},
    ]
    g = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "canonical_datum",
        "nodes": [
            {"id": "n1", "type": "sketch", "ref": {"datum": "top", "offset": 0.0}, "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 0, -1]}, "profile": hex_profile},
            {"id": "n2", "type": "extrude", "sketch": "n1", "operation": "boss", "end": "blind", "depth": 0.002, "reversed": False},
            {"id": "n3", "type": "sketch", "ref": {"datum": "top", "offset": 0.0}, "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 0, -1]}, "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0045}]},
            {"id": "n4", "type": "extrude", "sketch": "n3", "operation": "cut", "end": "blind", "depth": 0.002, "reversed": False, "flip_side_to_cut": True, "draft_angle": 1.047197551, "draft_outward": True},
            {"id": "n5", "type": "sketch", "ref": {"datum": "top", "offset": 0.002}, "frame": {"origin": [0, 0.002, 0], "xdir": [1, 0, 0], "ydir": [0, 0, -1]}, "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0045}]},
            {"id": "n6", "type": "extrude", "sketch": "n5", "operation": "cut", "end": "blind", "depth": 0.002, "reversed": True, "flip_side_to_cut": True, "draft_angle": 1.047197551, "draft_outward": True},
            {"id": "n7", "type": "chamfer", "chamfer_type": "distance_angle", "distance": 0.0001, "angle": 0.785398163, "edges": [{"near": [0.0, 0.002, -0.001]}, {"near": [0.0, 0.0, -0.001]}]},
        ],
    }
    res = _run_worker_direct(g, tmp_path / "nut.FCStd", tmp_path / "nut.res.json")
    assert res["ok"] is True, res
    vol_mm3 = res["baseline"]["volume_m3"] * 1e9
    area_mm2 = res["baseline"]["surface_area_m2"] * 1e6
    assert math.isclose(vol_mm3, 28.5281, rel_tol=1e-4)
    assert math.isclose(area_mm2, 70.1801, rel_tol=1e-4)


def test_fc4_parametric_assembly_with_distance_mate_isolation(tmp_path: Path) -> None:
    box = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "ref": {"datum": "front", "offset": 0.0}, "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]}, "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.02, "height": 0.02}]},
            {"id": "ext1", "type": "extrude", "sketch": "sk1", "operation": "boss", "depth": 0.01, "end": "blind"},
        ],
    }
    (tmp_path / "box.ir.json").write_text(json.dumps(box), encoding="utf-8")
    asm = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "assembly",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "c1", "type": "component", "source": {"path": "box.ir.json"}, "transform": [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]},
            {"id": "c2", "type": "component", "source": {"path": "box.ir.json"}, "transform": [1, 0, 0, 0, 1, 0, 0, 0, 1, 0.05, 0, 0, 1]},
            {"id": "bad", "type": "component", "source": {"path": "missing.ir.json"}, "transform": [1, 0, 0, 0, 1, 0, 0, 0, 1, 0.1, 0, 0, 1]},
            {
                "id": "m1",
                "type": "mate",
                "mate_type": "distance",
                "value": 0.03,
                "sides": [
                    {"component": "c1", "anchor": {"kind": "plane", "near": [0.01, 0.0, 0.005], "dir": [1, 0, 0]}},
                    {"component": "c2", "anchor": {"kind": "plane", "near": [0.04, 0.0, 0.005], "dir": [-1, 0, 0]}},
                ],
            },
            {
                "id": "m_bad",
                "type": "mate",
                "mate_type": "distance",
                "value": 0.01,
                "sides": [
                    {"component": "c1", "anchor": {"kind": "plane", "near": [0.01, 0.0, 0.005], "dir": [1, 0, 0]}},
                    {"component": "bad", "anchor": {"kind": "plane", "near": [0.09, 0.0, 0.005], "dir": [-1, 0, 0]}},
                ],
            },
        ],
    }
    res = compile_ir_graph(asm, tmp_path / "param_asm_partial.FCStd", package_root=tmp_path, freecadcmd=COMMAND)
    assert res["ok"] is False
    assert res["status"] == "assembly_partial_failure"
    assert res["error_code"] == "ASSEMBLY_COMPONENT_FAILED"
    assert res["parametric_mode"] == "assembly"
    assert res["succeeded_components"] == ["c1", "c2"]
    assert len(res["failed_components"]) == 1
    assert res["failed_components"][0]["component_id"] == "bad"


def test_fc3_bisect_fillet_recovers_all_valid_edges(tmp_path: Path) -> None:
    # Tall block (20x20x20) + thin 1mm lip (10x20x1); r=3mm on 4 valid tall edges + 1 impossible thin lip edge
    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "ref": {"datum": "front", "offset": 0.0}, "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]}, "profile": [{"kind": "rectangle", "cx": 0.01, "cy": 0.01, "width": 0.02, "height": 0.02}]},
            {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "depth": 0.02, "end": "blind"},
            {"id": "sk2", "type": "sketch", "ref": {"datum": "front", "offset": 0.0}, "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]}, "profile": [{"kind": "rectangle", "cx": 0.025, "cy": 0.01, "width": 0.01, "height": 0.02}]},
            {"id": "e2", "type": "extrude", "sketch": "sk2", "operation": "boss", "depth": 0.001, "end": "blind"},
            {
                "id": "f1",
                "type": "fillet",
                "radius": 0.003,
                "edges": [
                    {"near": [0.0, 0.0, 0.01]},
                    {"near": [0.0, 0.02, 0.01]},
                    {"near": [0.02, 0.0, 0.01]},
                    {"near": [0.02, 0.02, 0.01]},
                    {"near": [0.03, 0.01, 0.001]},
                ],
            },
        ],
    }
    res = compile_ir_graph(graph, tmp_path / "bisect.FCStd", freecadcmd=COMMAND, apply_sketch_intent=False)
    assert res["ok"] is False
    assert res["degraded"] is True
    assert res["error_code"] == "FILLET_DEGRADED_SKIPPED_EDGES"
    deg = res["fillet_degradations"][0]
    assert deg["applied_count"] == 4
    assert deg["skipped_count"] == 1
