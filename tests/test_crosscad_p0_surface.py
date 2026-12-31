"""Offline tests for v2.0 §7.5 FreeCAD P0 surface alignment patches."""

from __future__ import annotations

import ast
import json
import subprocess
import sys
from pathlib import Path

from freecad_mcp.crosscad.adapter import evaluate
from freecad_mcp.crosscad.capabilities import (
    L3_IMPLEMENTED_PART_NODES,
    L3_UNIMPLEMENTED_PART_NODES,
    SUPPORTED_PART_NODES,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
WORKER_PATH = REPO_ROOT / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"
CONFORMANCE_ROOT = REPO_ROOT / ".crosscad_cache" / "CrossCAD-IR-1.4.0"


def _extract_worker_node_types() -> set[str]:
    """Parse ``_compile_part_shape`` in ``_freecad_worker.py`` for handled ``ntype == '...'`` branches."""
    tree = ast.parse(WORKER_PATH.read_text(encoding="utf-8"))
    found: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_compile_part_shape":
            for sub in ast.walk(node):
                if (
                    isinstance(sub, ast.Compare)
                    and isinstance(sub.left, ast.Name)
                    and sub.left.id == "ntype"
                    and len(sub.ops) == 1
                    and isinstance(sub.ops[0], ast.Eq)
                    and len(sub.comparators) == 1
                    and isinstance(sub.comparators[0], ast.Constant)
                    and isinstance(sub.comparators[0].value, str)
                ):
                    found.add(sub.comparators[0].value)
    return found


def test_capabilities_single_source_matches_worker_exact() -> None:
    worker_nodes = _extract_worker_node_types()
    assert worker_nodes == set(L3_IMPLEMENTED_PART_NODES), (
        f"Drift detected: worker_only={sorted(worker_nodes - L3_IMPLEMENTED_PART_NODES)}, "
        f"table_only={sorted(L3_IMPLEMENTED_PART_NODES - worker_nodes)}"
    )
    assert SUPPORTED_PART_NODES == L3_IMPLEMENTED_PART_NODES
    assert not (L3_IMPLEMENTED_PART_NODES & L3_UNIMPLEMENTED_PART_NODES)


def test_adapter_reports_gap_for_unimplemented_surface_nodes() -> None:
    sk = {
        "id": "sk1",
        "type": "sketch",
        "ref": {"datum": "front", "offset": 0.0},
        "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
        "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.04, "height": 0.02}],
    }
    sk2 = {
        "id": "sk2",
        "type": "sketch",
        "ref": {"datum": "front", "offset": 0.03},
        "frame": {"origin": [0, 0, 0.03], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
        "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.02, "height": 0.01}],
    }
    sf1 = {"id": "sf1", "type": "surface_planar", "sketch": "sk1"}
    sf2 = {"id": "sf2", "type": "surface_planar", "sketch": "sk2"}
    cases = [
        ("surface_loft", [sk, sk2, {"id": "sl1", "type": "surface_loft", "profiles": ["sk1", "sk2"]}]),
        ("surface_fill", [sk, {"id": "sf1", "type": "surface_fill", "boundary": ["sk1"]}]),
        ("surface_revolve", [sk, {"id": "sr1", "type": "surface_revolve", "sketch": "sk1", "angle": 6.283185307179586, "axis": {"x1": 0, "y1": 0, "x2": 0, "y2": 1}}]),
    ]
    for ntype, nodes in cases:
        graph = {
            "schema_version": "crosscad-ir/1.3",
            "profile_version": "1.3.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": nodes,
        }
        res = evaluate(graph, level="L2")
        assert res["native_called"] is False
        gap_codes = {g["code"] for g in res["gaps"]}
        assert "GAP_EXT_PRECONDITION_FAILED" in gap_codes, f"{ntype}: {res}"


def test_adapter_pr110_surface_guardrails() -> None:
    # 1. surface_offset conflicting reversed vs legacy reverse -> GAP fail-closed
    g_conflict = {
        "schema_version": "crosscad-ir/1.2",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
                "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.04, "height": 0.02}],
            },
            {"id": "sf1", "type": "surface_planar", "sketch": "sk1"},
            {"id": "off1", "type": "surface_offset", "surface": "sf1", "distance": 0.005, "reversed": True, "reverse": False},
        ],
    }
    res_c = evaluate(g_conflict, level="L2")
    assert res_c["compiled"] is False
    assert "GAP_EXT_PRECONDITION_FAILED" in {g["code"] for g in res_c["gaps"]} or "CROSSCAD_PROFILE_INVALID" in res_c["codes"]

    # 2. thicken omitted side -> warning THICKEN_SIDE_OMITTED
    g_thk = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
                "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.04, "height": 0.02}],
            },
            {"id": "sf1", "type": "surface_planar", "sketch": "sk1"},
            {"id": "thk1", "type": "thicken", "surface": "sf1", "thickness": 0.002},
        ],
    }
    res_t = evaluate(g_thk, level="L2")
    assert "THICKEN_SIDE_OMITTED" in res_t["warnings"]

    # 3. loft non-trivial continuity (g2) -> GAP_EXT_PRECONDITION_FAILED fail-closed
    g_loft = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0, 0, 0], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
                "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.04, "height": 0.02}],
            },
            {
                "id": "sk2",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.03},
                "frame": {"origin": [0, 0, 0.03], "xdir": [1, 0, 0], "ydir": [0, 1, 0]},
                "profile": [{"kind": "rectangle", "cx": 0, "cy": 0, "width": 0.02, "height": 0.01}],
            },
            {"id": "loft1", "type": "loft", "profiles": ["sk1", "sk2"], "start_continuity": "g2"},
        ],
    }
    res_l = evaluate(g_loft, level="L2")
    assert "GAP_EXT_PRECONDITION_FAILED" in {g["code"] for g in res_l["gaps"]} or "CROSSCAD_PROFILE_INVALID" in res_l["codes"]


def test_adapter_open_sheet_pilot_6_cases_l1_l2() -> None:
    cases_dir = (
        REPO_ROOT
        / ".crosscad_cache"
        / "CrossCAD-IR-main"
        / "trials"
        / "surface_open_sheet_pilot"
        / "cases"
    )
    if not cases_dir.is_dir():
        return
    slugs = [
        "s01_planar_sheet",
        "s02a_offset_pos5",
        "s02b_offset_neg5",
        "s03_open_extrude_sheet",
        "s06a_knit_two_sheets_zero_gap",
        "s06b_knit_gap_0p02_fail_closed",
    ]
    for slug in slugs:
        ir_doc = json.loads((cases_dir / f"{slug}.ir.json").read_text(encoding="utf-8"))
        for lv in ("L1", "L2"):
            r = evaluate(ir_doc, level=lv)
            assert r["native_called"] is False
            assert r["accepted"] is True, f"{slug} {lv}: {r}"
        r2 = evaluate(ir_doc, level="L2")
        assert r2["compiled"] is True, f"{slug}: {r2}"
        assert r2["gaps"] == [], f"{slug}: {r2}"


def test_adapter_never_imports_freecad_and_conformance_58() -> None:
    forbidden = ("FreeCAD", "Part", "PartDesign", "Sketcher", "FreeCADGui")
    check = (
        "import sys; import freecad_mcp.crosscad.adapter; "
        f"loaded = [m for m in {forbidden!r} if m in sys.modules]; "
        "assert not loaded, loaded"
    )
    proc = subprocess.run([sys.executable, "-c", check], capture_output=True, text=True, check=False, timeout=30)
    assert proc.returncode == 0, proc.stderr or proc.stdout

    if not (CONFORMANCE_ROOT / "conformance" / "manifest.json").is_file():
        return
    manifest = json.loads((CONFORMANCE_ROOT / "conformance" / "manifest.json").read_text(encoding="utf-8"))
    assert len(manifest["fixtures"]) == 58
    for entry in manifest["fixtures"]:
        doc = json.loads((CONFORMANCE_ROOT / entry["path"]).read_text(encoding="utf-8"))
        for lv in ("L1", "L2"):
            r = evaluate(doc, level=lv)
            assert r["native_called"] is False
            exp_l0 = str((entry.get("expect") or {}).get("L0", "valid"))
            if exp_l0 == "valid":
                assert r["accepted"] is True, f"{entry['id']} {lv}: {r}"
            else:
                assert r["accepted"] is False, f"{entry['id']} {lv}: {r}"
