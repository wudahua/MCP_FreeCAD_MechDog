"""Offline L0-L2 conformance tests for RFC-004 Profile 1.5.0 Stage 3 (zero FreeCAD imports)."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import crosscad_ir as cx
import pytest

from freecad_mcp.crosscad import adapter, capabilities


def _v15_base_nodes() -> dict[str, dict[str, Any]]:
    return {
        "draft_outer_cut": {
            "schema_version": "crosscad-ir/1.5",
            "profile_version": "1.5.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {"id": "b1", "type": "box", "ref": {"datum": "front", "offset": 0.0}, "width": 0.02, "depth": 0.02, "height": 0.01},
                {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.01], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                 "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.016}]},
                {"id": "cut1", "type": "extrude", "sketch": "sk1", "operation": "cut", "end": "blind", "depth": 0.004,
                 "reversed": True, "draft_angle": 0.5235987755982988, "draft_outward": True, "flip_side_to_cut": True},
            ],
        },
        "two_sided_thin": {
            "schema_version": "crosscad-ir/1.5",
            "profile_version": "1.5.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                 "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.04, "height": 0.02}]},
                {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.015,
                 "end2": "blind", "depth2": 0.005, "thin": True, "thin_type": "two_direction",
                 "thin_thickness": 0.003, "thin_thickness2": 0.002},
            ],
        },
        "region_anchors_2d": {
            "schema_version": "crosscad-ir/1.5",
            "profile_version": "1.5.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                 "profile": [
                     {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.04},
                     {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02},
                 ]},
                {"id": "e1", "type": "extrude", "sketch": "sk1", "operation": "boss", "end": "blind", "depth": 0.01,
                 "region_anchors": [{"interior_point": [0.015, 0.0], "excluded_points": [[0.0, 0.0]], "expected_area_m2": 0.0009424777960769379}]},
            ],
        },
        "hybrid_base_brep": {
            "schema_version": "crosscad-ir/1.5",
            "profile_version": "1.5.0",
            "transfer_tier": "hybrid_brep",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {"id": "base1", "type": "base_brep", "step_file": "base/part.step", "step_sha256": "a" * 64,
                 "step_units": "millimeters", "body_count": 1,
                 "frame_anchor": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]}},
                {"id": "h1", "type": "hole", "point": [0.01, 0.01, 0.02], "axis": [0.0, 0.0, -1.0], "diameter": 0.006, "through": True},
            ],
        },
    }


def test_profile_15_supported_and_base_brep_in_capabilities() -> None:
    assert "1.5" in adapter.PROFILES_SUPPORTED
    assert "base_brep" in capabilities.L3_IMPLEMENTED_PART_NODES
    assert "1.5" in cx.profiles.PROFILES_SUPPORTED


@pytest.mark.parametrize("name", ["draft_outer_cut", "two_sided_thin", "region_anchors_2d", "hybrid_base_brep"])
def test_v15_p0_and_p13_compile_offline_l1_l2(name: str) -> None:
    graph = _v15_base_nodes()[name]
    r1 = adapter.evaluate(graph, level="L1")
    assert r1["native_called"] is False
    assert r1["accepted"] is True, r1

    r2 = adapter.evaluate(graph, level="L2")
    assert r2["native_called"] is False
    assert r2["accepted"] is True, r2
    assert r2["compiled"] is True, r2
    assert r2["gaps"] == []


def test_v15_p11_twist_sweep_and_p12b_curve_pattern_fail_closed() -> None:
    twisted_sweep = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "sk1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.01, "height": 0.004}]},
            {"id": "path1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
             "profile": [{"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.04}]},
            {"id": "sw1", "type": "sweep", "sketch": "sk1", "path": "path1",
             "twist_ctrl": "constant_twist_along_path", "twist_angle": 1.5707963267948966},
        ],
    }
    r_sw = adapter.evaluate(twisted_sweep, level="L2")
    assert r_sw["native_called"] is False
    assert r_sw["compiled"] is False
    assert any(g.get("code") == "GAP_UNSUPPORTED_SUBMODE" for g in r_sw["gaps"]), r_sw

    cp_graph = {
        "schema_version": "crosscad-ir/1.5",
        "profile_version": "1.5.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "b1", "type": "box", "ref": {"datum": "front", "offset": 0.0}, "width": 0.01, "depth": 0.01, "height": 0.01},
            {"id": "c1", "type": "sketch", "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
             "profile": [{"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.05, "y2": 0.0}]},
            {"id": "cp1", "type": "curve_pattern", "curve": "c1", "feature": "b1", "count": 4, "alignment": "tangent_to_curve"},
        ],
    }
    r_cp = adapter.evaluate(cp_graph, level="L2")
    assert r_cp["native_called"] is False
    assert r_cp["compiled"] is False
    assert any(g.get("code") == "GAP_UNSUPPORTED_SUBMODE" for g in r_cp["gaps"]), r_cp


def test_v15_70_of_70_conformance_manifest_if_available() -> None:
    env_repo = os.environ.get("CROSSCAD_IR_REPO")
    cand = (
        Path(env_repo)
        if env_repo
        else (Path(__file__).resolve().parents[1] / ".crosscad_cache" / "CrossCAD-IR-main")
    )
    mf_path = cand / "conformance" / "manifest.json"
    if not mf_path.is_file():
        pytest.skip("CrossCAD-IR Stage 3 fixture checkout not present")
    mf = json.loads(mf_path.read_text(encoding="utf-8"))
    cases = mf if isinstance(mf, list) else (mf.get("fixtures") or mf.get("cases"))
    assert len(cases) == 70
    for c in cases:
        g = json.loads((cand / c["path"]).read_text(encoding="utf-8"))
        r1 = adapter.evaluate(g, level="L1")
        r2 = adapter.evaluate(g, level="L2")
        assert r1["native_called"] is False and r2["native_called"] is False
        l0_exp = str(c["expect"]["L0"])
        if l0_exp == "valid":
            assert r1["accepted"] is True, f"{c['id']} L1 unexpected reject: {r1['codes']}"
        else:
            assert r1["accepted"] is False, f"{c['id']} L1 unexpected accept"
        e1 = (c["expect"].get("L1") or {}).get("freecad")
        if e1 is not None:
            assert r1["accepted"] == (e1 == "accept"), f"{c['id']} L1 mismatch"
        e2 = (c["expect"].get("L2") or {}).get("freecad")
        if e2 is not None:
            if e2 == "compiled":
                assert r2["accepted"] and r2["compiled"], f"{c['id']} L2 expected compiled: {r2['gaps']}"
            elif e2 == "reject":
                assert not r2["accepted"], f"{c['id']} L2 expected reject"
            else:
                assert r2["accepted"] and not r2["compiled"], f"{c['id']} L2 expected gap"
