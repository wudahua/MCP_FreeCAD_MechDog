"""Native FreeCAD regression tests for v0.6.6 (BENCH-M6 items):
1. Canonical Layer 1 ``Part::Helix`` + ``Part::Sweep`` reverse export (no undeclared
   ``radius`` / ``left_handed`` fields; passes ``verify_export(..., strict_fields=True)``
   and round-trips through ``compile_ir_graph``).
2. Dense sketch DogLeg solver soft time budget & degenerate-radius rollback guard
   (prevents 45s hangs / ``gp_Circ::SetRadius()`` crashes, preserving exact profile).

Opt-in via ``FREECAD_TEST_COMMAND`` (JSON argv array pointing to FreeCADCmd).
"""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.headless import run_headless

RAW_CMD = os.environ.get("FREECAD_TEST_COMMAND")
COMMAND = json.loads(RAW_CMD) if RAW_CMD else None

pytestmark = pytest.mark.skipif(not COMMAND, reason="FREECAD_TEST_COMMAND not set")


def test_helix_sweep_canonical_export_strict_fields_and_roundtrip(tmp_path: Path) -> None:
    fc_path = tmp_path / "helix_spring.FCStd"
    snippet = f"""
import FreeCAD as App, Part, Sketcher
doc = App.newDocument("HelixSpring")
hx = doc.addObject("Part::Helix", "HelixPath")
hx.Pitch = 4.0
hx.Height = 16.0
hx.Radius = 6.0
hx.LocalCoord = 1
hx.Placement = App.Placement(App.Vector(2.0, 3.0, 1.0), App.Rotation())

sk = doc.addObject("Sketcher::SketchObject", "WireProfile")
sk.Placement = App.Placement(App.Vector(8.0, 3.0, 1.0), App.Rotation(App.Vector(1, 0, 0), 90.0))
sk.addGeometry(Part.Circle(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 0.8), False)

sw = doc.addObject("Part::Sweep", "SpringSweep")
sw.Sections = [sk]
sw.Spine = (hx, [])
sw.Solid = True
sw.Frenet = True
doc.recompute()
assert sw.Shape.Volume > 0.0, "Sweep solid volume must be positive"
print("VOL_M3=" + repr(float(sw.Shape.Volume) * 1e-9))
doc.saveAs({str(fc_path)!r})
App.closeDocument(doc.Name)
"""
    run = run_headless(snippet, 60.0, COMMAND)
    assert run["success"], run
    vol_line = [ln for ln in run["output"].splitlines() if ln.startswith("VOL_M3=")][-1]
    orig_vol_m3 = float(vol_line.split("=", 1)[1])

    exp = export_fcstd_to_ir(fc_path, freecadcmd=COMMAND)
    assert exp["ok"] is True, exp
    assert exp["export_verify"]["ok"] is True, exp["export_verify"]

    nodes = exp["ir"]["nodes"]
    hx_idx = next(i for i, n in enumerate(nodes) if n.get("type") == "helix")
    hx_node = nodes[hx_idx]
    assert "radius" not in hx_node
    assert "left_handed" not in hx_node
    assert hx_node["handedness"] == "left"
    assert hx_idx > 0
    base_sk = nodes[hx_idx - 1]
    assert base_sk["type"] == "sketch"
    assert hx_node["sketch"] == base_sk["id"]
    assert math.isclose(base_sk["profile"][0]["diameter"], 0.012, rel_tol=1e-6)
    assert math.isclose(base_sk["frame"]["origin"][0], 0.002, abs_tol=1e-7)

    # Full round-trip compile with v0.6.6 compiler
    rt = compile_ir_graph(exp["ir"], tmp_path / "helix_rt.FCStd", freecadcmd=COMMAND)
    assert rt["ok"] is True, rt
    assert math.isclose(rt["baseline"]["volume_m3"], orig_vol_m3, rel_tol=1e-2)


def test_dense_sketch_degenerate_constraint_and_soft_budget_guard(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # Build a 24-circle plate sketch inside a 100x60 rectangle with conflicting/zero-like radii
    # and enforce a tight soft time budget to verify fast clean fallback without OCCT crash.
    monkeypatch.setenv("CROSSCAD_SKETCH_INTENT_BUDGET_S", "0.02")
    monkeypatch.setenv("CROSSCAD_SKETCH_STEP_SLOW_S", "0.01")

    profile = [
        {"eid": "l0", "kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.1, "y2": 0.0},
        {"eid": "l1", "kind": "line", "x1": 0.1, "y1": 0.0, "x2": 0.1, "y2": 0.06},
        {"eid": "l2", "kind": "line", "x1": 0.1, "y1": 0.06, "x2": 0.0, "y2": 0.06},
        {"eid": "l3", "kind": "line", "x1": 0.0, "y1": 0.06, "x2": 0.0, "y2": 0.0},
    ]
    constraints = [
        {"type": "horizontal", "refs": [{"eid": "l0", "point": "whole"}]},
        {"type": "vertical", "refs": [{"eid": "l1", "point": "whole"}]},
        {"type": "horizontal", "refs": [{"eid": "l2", "point": "whole"}]},
        {"type": "vertical", "refs": [{"eid": "l3", "point": "whole"}]},
    ]
    dimensions = [
        {"type": "length", "refs": [{"eid": "l0", "point": "whole"}], "value": 0.1},
        {"type": "length", "refs": [{"eid": "l1", "point": "whole"}], "value": 0.06},
    ]
    hole_area = 0.0
    for r_idx in range(4):
        for c_idx in range(6):
            eid = f"c_{r_idx}_{c_idx}"
            cx = 0.012 + c_idx * 0.015
            cy = 0.012 + r_idx * 0.012
            diam = 0.005
            profile.append({"eid": eid, "kind": "circle", "cx": cx, "cy": cy, "diameter": diam})
            hole_area += math.pi * (diam * 0.5) ** 2
            # Valid diameter dimension for L0 acceptance
            dimensions.append({"type": "diameter", "refs": [{"eid": eid, "point": "whole"}], "value": diam})

    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "document_type": "part",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_dense",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "sketch_mode": "hybrid",
                "profile": profile,
                "constraints": constraints,
                "dimensions": dimensions,
            },
            {
                "id": "pad_dense",
                "type": "extrude",
                "sketch": "sk_dense",
                "operation": "boss",
                "depth": 0.01,
                "end": "blind",
            },
        ],
    }

    t0 = time.monotonic()
    res = compile_ir_graph(graph, tmp_path / "dense_plate.FCStd", freecadcmd=COMMAND, apply_sketch_intent=True)
    elapsed = time.monotonic() - t0

    assert res["ok"] is True, res
    assert elapsed < 20.0, f"dense sketch took too long: {elapsed:.2f}s"
    expected_v = (0.1 * 0.06 - hole_area) * 0.01
    assert math.isclose(res["baseline"]["volume_m3"], expected_v, rel_tol=1e-4)

    # Direct worker test with a conflicting near-zero radius dimension (bypassing L0)
    # ensures DogLeg SetRadius / displacement guard rolls back cleanly without crashing.
    bad_graph = json.loads(json.dumps(graph))
    bad_graph["nodes"][0]["dimensions"].append(
        {"type": "radius", "refs": [{"eid": "c_0_0", "point": "whole"}], "value": 1e-6}
    )
    worker_path = Path(__file__).resolve().parents[1] / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"
    job_path = tmp_path / "bad_dense.job.json"
    res_path = tmp_path / "bad_dense.res.json"
    job_path.write_text(
        json.dumps({
            "graph": bad_graph,
            "out_fcstd": str(tmp_path / "bad_dense.FCStd"),
            "out_result": str(res_path),
            "apply_sketch_intent": True,
        }),
        encoding="utf-8",
    )
    run = run_headless(
        f"import runpy; ns = runpy.run_path({str(worker_path)!r}); ns['run_job']({str(job_path)!r})",
        30.0,
        COMMAND,
    )
    assert run["success"], run
    bad_res = json.loads(res_path.read_text(encoding="utf-8"))
    assert bad_res["ok"] is True, bad_res
    assert math.isclose(bad_res["baseline"]["volume_m3"], expected_v, rel_tol=1e-4)
    sk_m = bad_res["design_intent_metrics"]["sketches"][0]
    assert sk_m["dimensions_rolled_back"] >= 1
