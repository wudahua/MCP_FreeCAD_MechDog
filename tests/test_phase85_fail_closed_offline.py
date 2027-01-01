"""Offline unit tests for Phase 8.5 fail-closed rules, @v1.4.5 guards & tool UX."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any
from unittest.mock import MagicMock, patch

import crosscad_ir as cx
import pytest

from freecad_mcp import server
from freecad_mcp.crosscad import adapter, compiler, exporter
from freecad_mcp.version import PROTOCOL_VERSION, __version__


def _base_box_extrude_ir(**extrude_extra: Any) -> dict[str, Any]:
    extrude: dict[str, Any] = {
        "id": "ext1",
        "type": "extrude",
        "sketch": "sk1",
        "operation": "boss",
        "depth": 0.02,
        "end": "blind",
    }
    extrude.update(extrude_extra)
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
                "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.04, "height": 0.03}],
            },
            extrude,
        ],
    }


def _base_surface_extrude_ir(**extrude_extra: Any) -> dict[str, Any]:
    extrude: dict[str, Any] = {
        "id": "sext1",
        "type": "surface_extrude",
        "sketch": "sk1",
        "depth": 0.02,
        "end": "blind",
    }
    extrude.update(extrude_extra)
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
                "profile": [{"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.04, "y2": 0.0}],
            },
            extrude,
        ],
    }


def test_crosscad_ir_v145_installed() -> None:
    parts = tuple(int(p) for p in cx.__version__.split(".")[:3])
    assert parts >= (1, 4, 5), f"expected crosscad-ir>=1.4.5, got {cx.__version__}"


def test_adapter_l2_promotes_undeclared_vendor_field() -> None:
    graph = _base_box_extrude_ir(sw_magic_flag=True)
    l1 = adapter.evaluate(graph, level="L1")
    assert l1["native_called"] is False
    assert "UNDECLARED_VENDOR_FIELD" in l1["warnings"]

    l2 = adapter.evaluate(graph, level="L2")
    assert l2["native_called"] is False
    assert l2["compiled"] is False
    assert any(g.get("code") == "UNDECLARED_VENDOR_FIELD" for g in l2["gaps"])


@pytest.mark.parametrize(
    "extra",
    [
        {"flip_side_to_cut": True},
        {"region_anchors": [[0.01, 0.01]]},
        {"draft_angle": 0.05, "draft_outward": False},
        {"thin": True, "thin_thickness": 0.002},
    ],
)
def test_adapter_l2_blocks_uncalibrated_extrude_submodes(extra: dict[str, Any]) -> None:
    res = adapter.evaluate(_base_box_extrude_ir(**extra), level="L2")
    assert res["native_called"] is False
    assert res["compiled"] is False
    assert any(g.get("code") == "GAP_UNSUPPORTED_SUBMODE" for g in res["gaps"]), res

    sres = adapter.evaluate(_base_surface_extrude_ir(**extra), level="L2")
    assert sres["native_called"] is False
    assert sres["compiled"] is False
    assert (not sres["accepted"]) or any(g.get("code") == "GAP_UNSUPPORTED_SUBMODE" for g in sres["gaps"]), sres


def test_adapter_l2_allows_zero_or_empty_extrude_submodes() -> None:
    graph = _base_box_extrude_ir(
        flip_side_to_cut=False,
        region_anchors=[],
        draft_angle=0.0,
        thin=False,
    )
    res = adapter.evaluate(graph, level="L2")
    assert res["native_called"] is False
    assert res["accepted"] is True
    assert res["compiled"] is True


def test_compiler_rejects_l2_gap_without_calling_native(tmp_path: Path) -> None:
    graph = _base_box_extrude_ir(thin=True, thin_thickness=0.002)
    with patch("freecad_mcp.crosscad.compiler.run_headless") as mock_run:
        res = compiler.compile_ir_graph(graph, tmp_path / "out.FCStd")
        mock_run.assert_not_called()
    assert res["ok"] is False
    assert res["status"] == "rejected"
    assert res["error_code"] == "CROSSCAD_GAP_REJECTED"
    assert res["native_called"] is False


def test_compiler_blocks_ok_true_on_degraded_fillet() -> None:
    raw = {"ok": True, "degraded": True, "fillet_degradations": [{"skipped_count": 1}]}
    out = compiler._apply_fail_closed_post_checks(
        raw, baseline_file=None, tier="core_strict", approximated=False
    )
    assert out["ok"] is False
    assert out["status"] == "degraded"
    assert out["error_code"] == "FILLET_DEGRADED_SKIPPED_EDGES"


def test_compiler_baseline_mismatch_and_unknown_block_ok(tmp_path: Path) -> None:
    bl_path = tmp_path / "part.baseline.json"
    expected = {
        "units": "meters",
        "density_kg_m3": 1000.0,
        "volume_m3": 1.0e-5,
        "surface_area_m2": 3.0e-3,
        "center_of_mass_m": [0.0, 0.0, 0.01],
        "tight_bbox_m": {"min": [-0.02, -0.015, 0.0], "max": [0.02, 0.015, 0.02]},
    }
    bl_path.write_text(json.dumps(expected), encoding="utf-8")

    # PASS
    ok_res = compiler._apply_fail_closed_post_checks(
        {"ok": True, "output_kind": "solid", "baseline": dict(expected)},
        baseline_file=bl_path,
        tier="core_strict",
        approximated=False,
    )
    assert ok_res["ok"] is True
    assert ok_res["baseline_verdict"] == "PASS_CORE_STRICT"

    # FAIL
    bad_actual = dict(expected, volume_m3=2.0e-5)
    fail_res = compiler._apply_fail_closed_post_checks(
        {"ok": True, "output_kind": "solid", "baseline": bad_actual},
        baseline_file=bl_path,
        tier="core_strict",
        approximated=False,
    )
    assert fail_res["ok"] is False
    assert fail_res["status"] == "baseline_failed"
    assert fail_res["error_code"] == "BASELINE_MISMATCH"

    # UNKNOWN (missing required metric)
    incomplete = {"units": "meters", "volume_m3": 1.0e-5}
    unk_res = compiler._apply_fail_closed_post_checks(
        {"ok": True, "output_kind": "solid", "baseline": incomplete},
        baseline_file=bl_path,
        tier="core_strict",
        approximated=False,
    )
    assert unk_res["ok"] is False
    assert unk_res["status"] == "unverified"
    assert unk_res["error_code"] == "BASELINE_UNVERIFIED"


def test_discover_sibling_baseline(tmp_path: Path) -> None:
    ir = tmp_path / "demo_part.ir.json"
    ir.write_text("{}", encoding="utf-8")
    assert compiler._discover_sibling_baseline(ir) is None
    bl = tmp_path / "demo_part.baseline.json"
    bl.write_text("{}", encoding="utf-8")
    assert compiler._discover_sibling_baseline(ir) == bl


def test_exporter_enforces_strict_fields(tmp_path: Path) -> None:
    fcstd = tmp_path / "dummy.FCStd"
    fcstd.write_bytes(b"dummy")
    bad_graph = _base_box_extrude_ir(undeclared_vendor_xyz=123)

    def fake_run_headless(snippet: str, timeout: float, cmd: list[str]) -> dict[str, Any]:
        # Extract result path from snippet indirectly by finding temp dir job.json
        import re

        m = re.search(r"run_job'\]\(([^)]+)\)", snippet)
        assert m is not None
        job_path = Path(eval(m.group(1)))
        job = json.loads(job_path.read_text(encoding="utf-8"))
        Path(job["out_result"]).write_text(
            json.dumps({
                "ok": True,
                "parametric_mode": "sketch_intent_partdesign",
                "ir": bad_graph,
                "source_summary": {
                    "source_roots": ["ext1"],
                    "exported_roots": ["ext1"],
                    "accounted_gap_roots": [],
                },
            }),
            encoding="utf-8",
        )
        return {"success": True, "returncode": 0, "output": ""}

    with patch("freecad_mcp.crosscad.exporter.run_headless", side_effect=fake_run_headless), patch(
        "freecad_mcp.crosscad.exporter._resolve_freecadcmd", return_value=["FreeCADCmd"]
    ):
        res = exporter.export_fcstd_to_ir(fcstd)
    assert res["ok"] is False
    assert res["code"] == "EXPORT_UNDECLARED_VENDOR_FIELD"


def test_server_info_reports_protocol_and_addon_alignment() -> None:
    fake_conn = MagicMock()
    fake_conn.get_rpc_status.return_value = {"addon_version": __version__, "protocol_version": PROTOCOL_VERSION}
    old_conn = server.state.freecad_connection
    try:
        server.state.freecad_connection = fake_conn
        reply = server.freecad_server_info(MagicMock())
    finally:
        server.state.freecad_connection = old_conn
    data = json.loads(reply[0].text)
    assert data["protocol_version"] == PROTOCOL_VERSION
    assert data["bundled_addon_version"] == __version__
    assert data["connected_addon_version"] == __version__
    assert data["addon_version_match"] is True
    assert "sketch_intent_partdesign" in data["parametric_lowering_modes"]


def test_execute_ir_invalid_input_messages() -> None:
    missing = server.freecad_execute_ir(MagicMock())
    assert (getattr(missing, "isError", None) is True) or (getattr(missing, "is_error", None) is True)
    missing_data = json.loads(missing.content[0].text)
    assert missing_data["code"] == "IR_INVALID_INPUT"
    assert "Missing" in missing_data["message"]

    both = server.freecad_execute_ir(MagicMock(), ir_json="{}", ir_file="a.ir.json")
    assert (getattr(both, "isError", None) is True) or (getattr(both, "is_error", None) is True)
    both_data = json.loads(both.content[0].text)
    assert both_data["code"] == "IR_INVALID_INPUT"
    assert "Conflicting" in both_data["message"]
