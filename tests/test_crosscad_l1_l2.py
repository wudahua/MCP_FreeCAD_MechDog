"""Offline CrossCAD-IR L1/L2 adapter tests and 58/58 fixture sweep."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from freecad_mcp.crosscad import adapter

CACHE_IR_ROOT = Path(__file__).resolve().parents[1] / ".crosscad_cache" / "CrossCAD-IR-1.4.0"
MANIFEST_PATH = CACHE_IR_ROOT / "conformance" / "manifest.json"


def test_adapter_does_not_import_freecad() -> None:
    forbidden = ("FreeCAD", "Part", "PartDesign", "Sketcher", "FreeCADGui")
    check = (
        "import sys; "
        "import freecad_mcp.crosscad.adapter; "
        f"loaded = [m for m in {forbidden!r} if m in sys.modules]; "
        "assert not loaded, f'Offline adapter imported FreeCAD modules: {loaded}'"
    )
    proc = subprocess.run(
        [sys.executable, "-c", check],
        capture_output=True,
        text=True,
        check=False,
        timeout=30,
    )
    assert proc.returncode == 0, proc.stderr or proc.stdout


def test_cli_contract_and_offline_flag(tmp_path: Path) -> None:
    ir_path = tmp_path / "plate.json"
    out_path = tmp_path / "out.json"
    ir_path.write_text(
        json.dumps({
            "schema_version": "crosscad-ir/1.4",
            "profile_version": "1.4.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {
                    "id": "b1",
                    "type": "box",
                    "width": 0.04,
                    "depth": 0.03,
                    "height": 0.01,
                }
            ],
        }),
        encoding="utf-8",
    )
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "freecad_mcp.crosscad.adapter",
            "--level",
            "L2",
            "--in",
            str(ir_path),
            "--out",
            str(out_path),
        ],
        capture_output=True,
        text=True,
        check=False,
        timeout=30,
    )
    assert proc.returncode == 0, proc.stderr
    result = json.loads(out_path.read_text(encoding="utf-8"))
    assert result["cad"] == "freecad"
    assert result["level"] == "L2"
    assert result["accepted"] is True
    assert result["compiled"] is True
    assert result["native_called"] is False
    assert result["plan_steps"][0]["datum"] == "front"
    assert result["plan_steps"][0]["width_mm"] == 40.0


def test_br03_f6_and_n4_diagnostics() -> None:
    # F6: canonical_datum outer offset with offset * dot(n_f, n_d) > 0 keeps n_f
    sk_f6 = {
        "id": "back_sk",
        "type": "sketch",
        "ref": {"datum": "front", "offset": -0.01},
        "frame": {"origin": [0.0, 0.0, -0.01], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, -1.0, 0.0]},
    }
    ext_f6 = {"id": "back_boss", "type": "extrude", "sketch": "back_sk", "operation": "boss", "reversed": True}
    direction_f6, warnings_f6 = adapter.resolve_extrude_direction(ext_f6, sk_f6, "canonical_datum")
    assert direction_f6 == [0.0, 0.0, 1.0]
    assert "CROSSCAD_OFFSET_FACE_FLIPPED_FRAME_KEPT" in warnings_f6

    # N4: canonical_datum flipped frame with offset=0 and reversed=True aligns with -n_d
    sk_n4 = {
        "id": "sk1",
        "type": "sketch",
        "ref": {"datum": "front"},
        "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, -1.0, 0.0]},
    }
    ext_n4 = {"id": "pad1", "type": "extrude", "sketch": "sk1", "operation": "boss", "reversed": True}
    direction_n4, warnings_n4 = adapter.resolve_extrude_direction(ext_n4, sk_n4, "canonical_datum")
    assert direction_n4 == [0.0, 0.0, -1.0]
    assert "CROSSCAD_FLIPPED_FRAME_REVERSED_ALIGNED" in warnings_n4


def test_thicken_both_doubles_thickness() -> None:
    graph = {
        "schema_version": "crosscad-ir/1.2",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.02, "height": 0.02}],
            },
            {"id": "sf1", "type": "surface_planar", "sketch": "sk1"},
            {"id": "th1", "type": "thicken", "surface": "sf1", "thickness": 0.002, "side": "both"},
        ],
    }
    res = adapter.evaluate(graph, level="L2")
    assert res["accepted"] is True
    assert res["compiled"] is True
    th_step = res["plan_steps"][2]
    assert th_step["thickness_mm"] == 2.0
    assert th_step["total_thickness_mm"] == 4.0


def test_surface_revolve_with_axis_reports_l3_unimplemented_gap() -> None:
    """Shared capability table: surface_revolve is not yet in the FreeCAD L3 worker."""
    graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "line", "x1": 0.02, "y1": 0.0, "x2": 0.02, "y2": 0.04}],
            },
            {
                "id": "rev1",
                "type": "surface_revolve",
                "sketch": "sk1",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.04},
            },
        ],
    }
    res = adapter.evaluate(graph, level="L2")
    assert res["accepted"] is True
    assert res["compiled"] is False
    assert {g["code"] for g in res["gaps"]} == {"GAP_EXT_PRECONDITION_FAILED"}
    assert "not yet implemented" in res["gaps"][0]["message"]


@pytest.mark.skipif(not MANIFEST_PATH.is_file(), reason="CrossCAD-IR v1.4.0 cache not present")
def test_crosscad_58_fixtures_l1_and_l2() -> None:
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    fixtures = manifest["fixtures"]
    assert len(fixtures) == 58

    valid_count = 0
    invalid_count = 0
    gap_map: dict[str, set[str]] = {}

    for item in fixtures:
        fid = item["id"]
        fpath = CACHE_IR_ROOT / item["path"]
        graph = json.loads(fpath.read_text(encoding="utf-8-sig"))
        l0_expect = item["expect"]["L0"]

        r1 = adapter.evaluate(graph, level="L1")
        r2 = adapter.evaluate(graph, level="L2")
        assert r1["native_called"] is False
        assert r2["native_called"] is False

        if l0_expect == "valid":
            valid_count += 1
            assert r1["accepted"] is True, f"{fid} L1 rejected: {r1['codes']}"
            assert r2["accepted"] is True, f"{fid} L2 rejected: {r2['codes']}"
            if fid == "v13_sheet_metal_edge_flange":
                codes = {g["code"] for g in r2["gaps"]}
                assert r2["compiled"] is False
                assert "GAP_NO_SHEET_METAL_GEOMETRY" in codes
                gap_map[fid] = codes
            elif fid == "core_surface_1_1_revolve":
                codes = {g["code"] for g in r2["gaps"]}
                assert r2["compiled"] is False
                assert "GAP_EXT_PRECONDITION_FAILED" in codes
                gap_map[fid] = codes
            else:
                assert r2["compiled"] is True, f"{fid} L2 unexpected gaps: {r2['gaps']}"
        else:
            invalid_count += 1
            assert r1["accepted"] is False, f"{fid} L1 unexpectedly accepted"
            assert r2["accepted"] is False, f"{fid} L2 unexpectedly accepted"
            assert r2["compiled"] is False

    assert valid_count == 25
    assert invalid_count == 33
    assert set(gap_map) == {"v13_sheet_metal_edge_flange", "core_surface_1_1_revolve"}
