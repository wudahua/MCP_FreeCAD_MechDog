"""Pure-Python offline tests for structured parametric modeling tools."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from freecad_mcp import server
from freecad_mcp.tools import build_parametric_part, validate_steps

EXPECTED_PARAMETRIC_TOOLS = frozenset({
    "freecad_create_body",
    "freecad_create_sketch",
    "freecad_pad",
    "freecad_pocket",
    "freecad_revolve",
    "freecad_hole",
    "freecad_fillet_chamfer",
    "freecad_sweep_or_shell",
    "freecad_mirror",
    "freecad_helix",
    "freecad_export_model",
    "freecad_measure_body",
    "freecad_build_parametric_part",
    "freecad_assemble_parts",
})


def test_parametric_module_does_not_import_freecad() -> None:
    forbidden = ("FreeCAD", "Part", "PartDesign", "Sketcher", "FreeCADGui")
    check = (
        "import sys; import freecad_mcp.tools; "
        f"loaded = [m for m in {forbidden!r} if m in sys.modules]; "
        "assert not loaded, loaded"
    )
    proc = subprocess.run([sys.executable, "-c", check], capture_output=True, text=True, check=False, timeout=30)
    assert proc.returncode == 0, proc.stderr or proc.stdout


def test_all_parametric_tools_registered_and_restricted() -> None:
    assert EXPECTED_PARAMETRIC_TOOLS <= set(server._registered_tool_functions)
    assert EXPECTED_PARAMETRIC_TOOLS <= server.RESTRICTED_TOOLS


def test_dry_run_validates_without_calling_freecad(tmp_path: Path) -> None:
    res = build_parametric_part(
        tmp_path / "demo.FCStd",
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk1", "primitives": [{"kind": "rectangle", "width": 80, "height": 60}]},
            {"op": "pad", "sketch": "Sk1", "length_mm": 20},
        ],
        dry_run=True,
    )
    assert res["ok"] is True
    assert res["dry_run"] is True
    assert res["native_called"] is False
    assert res["step_count"] == 3


def test_validate_steps_rejects_bad_inputs_offline(tmp_path: Path) -> None:
    assert validate_steps([]) != []
    bad = build_parametric_part(
        tmp_path / "bad.FCStd",
        [
            {"op": "unknown_magic_op"},
            {"op": "pad", "sketch": "Sk1", "length_mm": -5},
            {"op": "hole", "sketch": "Sk2", "diameter_mm": 0},
        ],
    )
    assert bad["ok"] is False
    assert bad["native_called"] is False
    assert len(bad["errors"]) == 3


def test_new_ops_validation_and_type_alias_offline(tmp_path: Path) -> None:
    res = build_parametric_part(
        tmp_path / "adv.FCStd",
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk1", "primitives": [{"type": "circle", "diameter": 10}, {"kind": "bspline", "points": [[0, 0], [5, 2], [10, 0]]}, {"kind": "arc", "radius": 5, "start_angle_deg": 0, "end_angle_deg": 90}]},
            {"op": "pad", "sketch": "Sk1", "mode": "up_to_next"},
            {"op": "pocket", "sketch": "Sk1", "mode": "up_to_next"},
            {"op": "groove", "sketch": "Sk1", "angle_deg": 360},
            {"op": "helix", "pitch_mm": 5, "height_mm": 20, "radius_mm": 8},
            {"op": "sweep", "profile_sketch": "Sk1", "spine": "Helix"},
            {"op": "mirror", "features": ["Pad"], "plane": "YZ_Plane"},
        ],
        dry_run=True,
    )
    assert res["ok"] is True
    assert res["step_count"] == 8

    bad = validate_steps([
        {"op": "create_sketch", "primitives": [{"diameter": 10}]},
        {"op": "helix", "pitch_mm": 0, "height_mm": 10, "radius_mm": 5},
        {"op": "sweep", "profile_sketch": "Sk1"},
        {"op": "mirror", "mode": "body"},
    ])
    assert len(bad) == 4


def test_classify_kernel_crash_and_ir_json_dict(monkeypatch, tmp_path: Path) -> None:
    from freecad_mcp.headless import classify_kernel_crash

    assert classify_kernel_crash(0, "all good") is None
    av = classify_kernel_crash(-1073741819, "")
    assert av is not None and av["error_class"] == "OCCT_KERNEL_CRASH"
    av_txt = classify_kernel_crash(1, "Fatal: Access violation reading 0x0")
    assert av_txt is not None and av_txt["crashed"] is True
    segv = classify_kernel_crash(-11, "")
    assert segv is not None and segv["error_class"] == "OCCT_KERNEL_CRASH"

    captured: dict = {}

    def _fake_compile_graph(graph, out_fcstd, **kwargs):
        captured["graph"] = graph
        return {"ok": True, "native_called": False, "graph_keys": sorted(graph.keys())}

    import freecad_mcp.crosscad.compiler as comp
    monkeypatch.setattr(comp, "compile_ir_graph", _fake_compile_graph)
    monkeypatch.setattr(server, "_detect_server_freecadcmd", lambda: ["fake"])
    resp = server.freecad_execute_ir(
        None,
        ir_json={"schema_version": "crosscad-ir/1.3", "units": "meters", "nodes": []},
        output_fcstd=str(tmp_path / "out.FCStd"),
    )
    assert captured["graph"]["schema_version"] == "crosscad-ir/1.3"
    assert '"ok": true' in resp[0].text
