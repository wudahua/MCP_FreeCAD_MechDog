"""Offline tests for Phase 8 Step 8.3 sketch design intent & verify_export (zero FreeCAD imports)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import crosscad_ir as cx
import pytest

import freecad_mcp.crosscad.exporter as exporter_mod
from freecad_mcp.crosscad.adapter import evaluate


def _link_arm_ir(
    *,
    pitch_m: float = 0.12,
    pin_dia_m: float = 0.012,
    outer_r_m: float = 0.015,
    dim_pitch_override: float | None = None,
    intent_summary: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "source_cad": "solidworks",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {
                "id": "sk_arm_outer",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {
                    "origin": [0.0, 0.0, 0.0],
                    "xdir": [1.0, 0.0, 0.0],
                    "ydir": [0.0, 1.0, 0.0],
                },
                "sketch_mode": "hybrid",
                "profile": [
                    {"eid": "c_left", "kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": pin_dia_m},
                    {"eid": "c_right", "kind": "circle", "cx": pitch_m, "cy": 0.0, "diameter": pin_dia_m},
                    {
                        "eid": "a_left",
                        "kind": "arc",
                        "cx": 0.0,
                        "cy": 0.0,
                        "x1": 0.0,
                        "y1": outer_r_m,
                        "x2": 0.0,
                        "y2": -outer_r_m,
                        "dir": 1,
                    },
                    {
                        "eid": "a_right",
                        "kind": "arc",
                        "cx": pitch_m,
                        "cy": 0.0,
                        "x1": pitch_m,
                        "y1": -outer_r_m,
                        "x2": pitch_m,
                        "y2": outer_r_m,
                        "dir": 1,
                    },
                    {"eid": "l_top", "kind": "line", "x1": 0.0, "y1": outer_r_m, "x2": pitch_m, "y2": outer_r_m},
                    {"eid": "l_bot", "kind": "line", "x1": pitch_m, "y1": -outer_r_m, "x2": 0.0, "y2": -outer_r_m},
                    {
                        "eid": "axis_mid",
                        "kind": "line",
                        "x1": 0.0,
                        "y1": 0.0,
                        "x2": pitch_m,
                        "y2": 0.0,
                        "construction": True,
                    },
                ],
                "constraints": [
                    {"type": "coincident", "refs": [{"eid": "c_left", "point": "center"}, {"eid": "@origin", "point": "center"}]},
                    {"type": "concentric", "refs": [{"eid": "c_left", "point": "center"}, {"eid": "a_left", "point": "center"}]},
                    {"type": "concentric", "refs": [{"eid": "c_right", "point": "center"}, {"eid": "a_right", "point": "center"}]},
                    {"type": "coincident", "refs": [{"eid": "axis_mid", "point": "start"}, {"eid": "c_left", "point": "center"}]},
                    {"type": "coincident", "refs": [{"eid": "axis_mid", "point": "end"}, {"eid": "c_right", "point": "center"}]},
                    {"type": "horizontal", "refs": [{"eid": "axis_mid"}]},
                    {"type": "coincident", "refs": [{"eid": "l_top", "point": "start"}, {"eid": "a_left", "point": "start"}]},
                    {"type": "coincident", "refs": [{"eid": "l_top", "point": "end"}, {"eid": "a_right", "point": "end"}]},
                    {"type": "coincident", "refs": [{"eid": "l_bot", "point": "start"}, {"eid": "a_right", "point": "start"}]},
                    {"type": "coincident", "refs": [{"eid": "l_bot", "point": "end"}, {"eid": "a_left", "point": "end"}]},
                    {"type": "tangent", "refs": [{"eid": "l_top"}, {"eid": "a_left"}]},
                    {"type": "tangent", "refs": [{"eid": "l_top"}, {"eid": "a_right"}]},
                    {"type": "tangent", "refs": [{"eid": "l_bot"}, {"eid": "a_right"}]},
                    {"type": "tangent", "refs": [{"eid": "l_bot"}, {"eid": "a_left"}]},
                    {"type": "equal_radius", "refs": [{"eid": "a_left"}, {"eid": "a_right"}]},
                    {"type": "equal_radius", "refs": [{"eid": "c_left"}, {"eid": "c_right"}]},
                    {"type": "symmetric", "refs": [{"eid": "l_top", "point": "mid"}, {"eid": "l_bot", "point": "mid"}, {"eid": "axis_mid"}]},
                ],
                "dimensions": [
                    {
                        "name": "D_hole_pitch",
                        "type": "horizontal_distance",
                        "value": dim_pitch_override if dim_pitch_override is not None else pitch_m,
                        "unit": "m",
                        "driving": True,
                        "refs": [{"eid": "c_left", "point": "center"}, {"eid": "c_right", "point": "center"}],
                    },
                    {
                        "name": "D_pin_dia",
                        "type": "diameter",
                        "value": pin_dia_m,
                        "unit": "m",
                        "driving": True,
                        "refs": [{"eid": "c_left"}],
                    },
                    {
                        "name": "D_outer_r",
                        "type": "radius",
                        "value": outer_r_m,
                        "unit": "m",
                        "driving": True,
                        "refs": [{"eid": "a_left"}],
                    },
                ],
                "intent_summary": intent_summary
                if intent_summary is not None
                else {
                    "source_is_fully_defined": True,
                    "source_constraint_count": 17,
                    "source_dimension_count": 3,
                    "exported_constraint_count": 17,
                    "exported_dimension_count": 3,
                    "dropped_external_relations": 0,
                    "dropped_drift_constraints": 0,
                    "dropped_drift_dimensions": 0,
                },
            },
            {
                "id": "pad_arm",
                "type": "extrude",
                "sketch": "sk_arm_outer",
                "operation": "boss",
                "end": "blind",
                "depth": 0.008,
            },
        ],
    }


def _mock_worker_response(
    monkeypatch: pytest.MonkeyPatch,
    payload: dict[str, Any],
) -> None:
    def _fake_run_headless(snippet: str, timeout: float, cmd: list[str]) -> dict[str, Any]:
        import re

        del timeout, cmd
        m = re.search(r"run_job['\"]?\]\(['\"]([^'\"]+)['\"]\)|run_job\(['\"]([^'\"]+)['\"]\)", snippet)
        assert m, snippet
        job_p = Path((m.group(1) or m.group(2)).replace("\\\\", "\\"))
        job = json.loads(job_p.read_text(encoding="utf-8"))
        Path(job["out_result"]).write_text(json.dumps(payload), encoding="utf-8")
        return {"success": True, "returncode": 0, "output": ""}

    monkeypatch.setattr(exporter_mod, "run_headless", _fake_run_headless)


def test_crosscad_ir_v145_locked_and_adapter_accepts_link_arm() -> None:
    assert cx.__version__ == "1.5.0"
    assert hasattr(cx, "verify_export")

    graph = _link_arm_ir()
    l1 = evaluate(graph, level="L1")
    assert l1["native_called"] is False
    assert l1["accepted"] is True
    assert l1["crosscad_ir"] == "1.5.0"

    l2 = evaluate(graph, level="L2")
    assert l2["native_called"] is False
    assert l2["accepted"] is True
    assert l2["compiled"] is True
    sk_step = l2["plan_steps"][0]
    assert sk_step["sketch_mode"] == "hybrid"
    assert sk_step["constraints_count"] == 17
    assert sk_step["dimensions_count"] == 3
    assert sk_step["has_intent_summary"] is True


def test_adapter_flags_sketch_intent_drift_and_unexported() -> None:
    drifted = _link_arm_ir(dim_pitch_override=0.125)
    res_d = evaluate(drifted, level="L1")
    assert res_d["accepted"] is False
    assert "SKETCH_INTENT_DRIFT" in res_d["codes"]

    silent = _link_arm_ir(
        intent_summary={
            "source_is_fully_defined": True,
            "source_constraint_count": 17,
            "source_dimension_count": 5,
            "exported_constraint_count": 17,
            "exported_dimension_count": 3,
            "dropped_external_relations": 0,
            "dropped_drift_constraints": 0,
            "dropped_drift_dimensions": 0,
        }
    )
    res_s = evaluate(silent, level="L1")
    assert res_s["accepted"] is True
    assert "SKETCH_INTENT_UNEXPORTED" in res_s["warnings"]


def test_exporter_full_verify_export_blocks_silent_intent_loss_and_root_gap(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    dummy_fc = tmp_path / "dummy.FCStd"
    dummy_fc.write_bytes(b"stub")
    out_ir = tmp_path / "should_not_exist.json"

    # 1. Silent intent drop -> EXPORT_SILENT_INTENT_LOSS
    silent_ir = _link_arm_ir(
        intent_summary={
            "source_is_fully_defined": True,
            "source_constraint_count": 17,
            "source_dimension_count": 5,
            "exported_constraint_count": 17,
            "exported_dimension_count": 3,
            "dropped_external_relations": 0,
            "dropped_drift_constraints": 0,
            "dropped_drift_dimensions": 0,
        }
    )
    _mock_worker_response(
        monkeypatch,
        {
            "ok": True,
            "parametric_mode": "generic_native",
            "ir": silent_ir,
            "source_summary": {"source_roots": ["Body"], "exported_roots": ["Body"], "accounted_gap_roots": []},
        },
    )
    r_silent = exporter_mod.export_fcstd_to_ir(dummy_fc, out_ir=out_ir, freecadcmd=["stub"])
    assert r_silent["ok"] is False
    assert r_silent["code"] == "EXPORT_SILENT_INTENT_LOSS", r_silent
    assert r_silent["export_verify"]["ok"] is False
    assert not out_ir.exists()

    # 2. Unaccounted source root -> EXPORT_INCOMPLETE_ROOT_COVERAGE
    _mock_worker_response(
        monkeypatch,
        {
            "ok": True,
            "parametric_mode": "generic_native",
            "ir": _link_arm_ir(),
            "source_summary": {
                "source_roots": ["Body", "ExtraPart"],
                "exported_roots": ["Body"],
                "accounted_gap_roots": [],
            },
        },
    )
    r_root = exporter_mod.export_fcstd_to_ir(dummy_fc, out_ir=out_ir, freecadcmd=["stub"])
    assert r_root["ok"] is False
    assert r_root["code"] == "EXPORT_INCOMPLETE_ROOT_COVERAGE", r_root
    assert not out_ir.exists()

    # 3. Valid graph + full coverage -> ok=True and export_verify attached
    _mock_worker_response(
        monkeypatch,
        {
            "ok": True,
            "parametric_mode": "generic_native",
            "ir": _link_arm_ir(),
            "source_summary": {"source_roots": ["Body"], "exported_roots": ["Body"], "accounted_gap_roots": []},
        },
    )
    r_ok = exporter_mod.export_fcstd_to_ir(dummy_fc, out_ir=out_ir, freecadcmd=["stub"])
    assert r_ok["ok"] is True, r_ok
    assert r_ok["export_verify"]["ok"] is True
    assert r_ok["export_verify"]["intent_audit"]["silent_drop_sketch_ids"] == []
    assert out_ir.is_file()
