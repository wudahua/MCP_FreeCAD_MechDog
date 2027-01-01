"""Native FreeCAD integration tests for Phase 8.5 (FC-1..FC-9 & 180-deg G1 seams).

Opt-in via ``FREECAD_TEST_COMMAND`` (JSON argv array pointing to FreeCADCmd).
"""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_file, compile_ir_graph
from freecad_mcp.headless import run_headless

RAW_CMD = os.environ.get("FREECAD_TEST_COMMAND")
COMMAND = json.loads(RAW_CMD) if RAW_CMD else None
WORKER_PATH = Path(__file__).resolve().parents[1] / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"

pytestmark = pytest.mark.skipif(not COMMAND, reason="FREECAD_TEST_COMMAND not set")


def _box_ir(w: float = 0.04, h: float = 0.03, d: float = 0.02) -> dict:
    return {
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
                "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": w, "height": h}],
            },
            {
                "id": "ext1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "depth": d,
                "end": "blind",
            },
        ],
    }


def test_safe_shape_com_on_compound_and_smooth_seam() -> None:
    snippet = f"""
import json, runpy
import FreeCAD as App, Part
ns = runpy.run_path({str(WORKER_PATH)!r})
safe_com = ns["_safe_shape_com_mm"]
is_seam = ns["_is_smooth_tangent_seam"]

# Part.Compound has no CenterOfMass attribute directly in OCCT/FreeCAD.
b1 = Part.makeBox(10.0, 10.0, 10.0, App.Vector(0, 0, 0))
b2 = Part.makeBox(10.0, 10.0, 10.0, App.Vector(20, 0, 0))
comp = Part.makeCompound([b1, b2])
com_solid = safe_com(comp)

f1 = Part.makePlane(10.0, 10.0, App.Vector(0, 0, 0))
f2 = Part.makePlane(10.0, 10.0, App.Vector(20, 0, 0))
fcomp = Part.makeCompound([f1, f2])
com_face = safe_com(fcomp)

# Cylinder seam edge is G1 smooth; box edge is sharp 90 deg.
cyl = Part.makeCylinder(10.0, 20.0)
seam_flags = [is_seam(cyl, e) for e in cyl.Edges]
box_seam_flags = [is_seam(b1, e) for e in b1.Edges]

print("RESULT=" + json.dumps({{
    "com_solid": list(com_solid),
    "com_face": list(com_face),
    "cyl_has_seam": any(seam_flags),
    "box_any_seam": any(box_seam_flags),
}}))
"""
    res = run_headless(snippet, 60.0, COMMAND)
    assert res["success"], res
    line = [ln for ln in res["output"].splitlines() if ln.startswith("RESULT=")][-1]
    data = json.loads(line[len("RESULT="):])
    assert abs(data["com_solid"][0] - 15.0) < 1e-6
    assert abs(data["com_face"][0] - 15.0) < 1e-6
    assert data["cyl_has_seam"] is True
    assert data["box_any_seam"] is False


def test_fillet_degraded_partial_skip_and_duplicate_dedupe(tmp_path: Path) -> None:
    # Stepped L-shape: tall thick block (20x20x20) + thin 1mm lip (20x10x1).
    # Filleting one thick edge (r=3mm) + one thin lip edge (r=3mm) must fail-closed as degraded!
    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_base",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": 0.01, "cy": 0.01, "width": 0.02, "height": 0.02}],
            },
            {
                "id": "ext_base",
                "type": "extrude",
                "sketch": "sk_base",
                "operation": "boss",
                "depth": 0.02,
                "end": "blind",
            },
            {
                "id": "sk_lip",
                "type": "sketch",
                "ref": {"datum": "front"},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": 0.025, "cy": 0.01, "width": 0.01, "height": 0.02}],
            },
            {
                "id": "ext_lip",
                "type": "extrude",
                "sketch": "sk_lip",
                "operation": "boss",
                "depth": 0.001,
                "end": "blind",
            },
            {
                "id": "fil_partial",
                "type": "fillet",
                "radius": 0.003,
                "edges": [
                    {"near": [0.0, 0.0, 0.01]},      # thick corner edge -> succeeds
                    {"near": [0.0, 0.0, 0.01]},      # duplicate anchor -> deduped
                    {"near": [0.03, 0.01, 0.001]},   # thin 1mm lip edge -> fails r=3mm
                ],
            },
        ],
    }
    res = compile_ir_graph(graph, tmp_path / "partial_fillet.FCStd", freecadcmd=COMMAND, apply_sketch_intent=False)
    assert res["ok"] is False
    assert res.get("degraded") is True
    assert res.get("status") == "degraded"
    assert res.get("error_code") == "FILLET_DEGRADED_SKIPPED_EDGES"
    degs = res.get("fillet_degradations") or []
    assert len(degs) == 1
    assert degs[0]["applied_count"] >= 1
    assert degs[0]["skipped_count"] >= 1
    assert degs[0]["deduped_duplicate_count"] >= 1


def test_assembly_partial_and_total_failure_isolation(tmp_path: Path) -> None:
    good_part = tmp_path / "good_box.ir.json"
    good_part.write_text(json.dumps(_box_ir()), encoding="utf-8")

    partial_asm = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "assembly",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "good",
                "type": "component",
                "source": {"path": "good_box.ir.json"},
                "transform": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            },
            {
                "id": "missing",
                "type": "component",
                "source": {"path": "does_not_exist.ir.json"},
                "transform": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0, 0.0, 1.0],
            },
        ],
    }
    res_partial = compile_ir_graph(partial_asm, tmp_path / "partial_asm.FCStd", package_root=tmp_path, freecadcmd=COMMAND)
    assert res_partial["ok"] is False
    assert res_partial["status"] == "assembly_partial_failure"
    assert res_partial["error_code"] == "ASSEMBLY_COMPONENT_FAILED"
    assert res_partial["succeeded_components"] == ["good"]
    assert len(res_partial["failed_components"]) == 1
    assert res_partial["failed_components"][0]["component_id"] == "missing"

    total_fail_asm = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "assembly",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "missing_only",
                "type": "component",
                "source": {"path": "nope.ir.json"},
                "transform": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            },
        ],
    }
    res_total = compile_ir_graph(total_fail_asm, tmp_path / "total_fail.FCStd", package_root=tmp_path, freecadcmd=COMMAND)
    assert res_total["ok"] is False
    assert res_total["status"] == "assembly_partial_failure"
    assert res_total["error_code"] == "ASSEMBLY_COMPONENT_FAILED"
    assert res_total["succeeded_components"] == []
    assert len(res_total["failed_components"]) == 1


def test_compile_ir_file_auto_baseline_fail_closed(tmp_path: Path) -> None:
    ir_path = tmp_path / "block.ir.json"
    ir_path.write_text(json.dumps(_box_ir(0.04, 0.03, 0.02)), encoding="utf-8")

    ok_res = compile_ir_file(ir_path, tmp_path / "block.FCStd", freecadcmd=COMMAND)
    assert ok_res["ok"] is True

    bl_path = tmp_path / "block.baseline.json"
    bl_path.write_text(json.dumps(ok_res["baseline"]), encoding="utf-8")

    # Matching sibling baseline -> PASS_CORE_STRICT
    pass_res = compile_ir_file(ir_path, tmp_path / "block_pass.FCStd", freecadcmd=COMMAND)
    assert pass_res["ok"] is True
    assert pass_res["baseline_verdict"] == "PASS_CORE_STRICT"

    # Tampered sibling baseline -> FAIL & ok=False
    bad = dict(ok_res["baseline"], volume_m3=ok_res["baseline"]["volume_m3"] * 1.5)
    bl_path.write_text(json.dumps(bad), encoding="utf-8")
    fail_res = compile_ir_file(ir_path, tmp_path / "block_fail.FCStd", freecadcmd=COMMAND)
    assert fail_res["ok"] is False
    assert fail_res["status"] == "baseline_failed"
    assert fail_res["error_code"] == "BASELINE_MISMATCH"


def test_worker_defensive_extrude_guard_blocks_bypass(tmp_path: Path) -> None:
    graph = _box_ir()
    graph["nodes"][1]["thin"] = True
    job_path = tmp_path / "job.json"
    res_path = tmp_path / "res.json"
    job_path.write_text(
        json.dumps({
            "graph": graph,
            "out_fcstd": str(tmp_path / "bypass.FCStd"),
            "out_result": str(res_path),
            "apply_sketch_intent": False,
        }),
        encoding="utf-8",
    )
    snippet = f"import runpy; ns = runpy.run_path({str(WORKER_PATH)!r}); ns['run_job']({str(job_path)!r})"
    run = run_headless(snippet, 60.0, COMMAND)
    assert not run["success"]
    assert "CROSSCAD_GAP_REJECTED" in (run.get("output", "") + str(run.get("error", "")))
