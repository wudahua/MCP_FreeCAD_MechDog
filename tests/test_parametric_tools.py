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
