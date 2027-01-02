"""Offline regression tests for MCP_FreeCAD_MechDog v0.6.1 feedback fixes."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from freecad_mcp.crosscad import adapter, compiler
from freecad_mcp.operations.core import get_rpc_status_operation
from freecad_mcp.tools.parametric import assemble_parts
from freecad_mcp.version import (
    PROTOCOL_VERSION,
    __version__,
    addon_package_version_mismatch,
    addon_version_warning,
)


def _sketch_graph(profile: list[dict[str, Any]]) -> dict[str, Any]:
    return {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "document_type": "part",
        "nodes": [
            {
                "id": "sk_1",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": profile,
            }
        ],
    }


def test_addon_package_version_mismatch_is_separate_from_protocol_warning() -> None:
    same_proto_old_pkg = {
        "success": True,
        "addon_version": "0.1.24",
        "protocol_version": PROTOCOL_VERSION,
    }
    assert addon_version_warning(same_proto_old_pkg) is None
    notice = addon_package_version_mismatch(same_proto_old_pkg)
    assert notice is not None and "0.1.24" in notice and __version__ in notice

    aligned = {
        "success": True,
        "addon_version": __version__,
        "protocol_version": PROTOCOL_VERSION,
    }
    assert addon_package_version_mismatch(aligned) is None
    assert addon_package_version_mismatch(None) is None
    assert addon_package_version_mismatch({"addon_version": "unknown"}) is None


def test_get_rpc_status_operation_reports_package_version_fields() -> None:
    class _FakeFC:
        def get_rpc_status(self) -> dict[str, Any]:
            return {
                "success": True,
                "addon_version": "0.1.24",
                "protocol_version": PROTOCOL_VERSION,
            }

    resp = get_rpc_status_operation(_FakeFC())  # type: ignore[arg-type]
    payload = json.loads(resp[0].text)
    assert payload["protocol_version_check"] == "ok"
    assert payload["version_check"] == "package_version_mismatch"
    assert payload["server_version"] == __version__
    assert payload["addon_version_match"] is False
    assert "0.1.24" in payload["package_version_notice"]


def test_adapter_preflights_sketch_primitive_required_fields() -> None:
    bad_cases = [
        [{"kind": "line", "x1": 0.0, "y1": 0.0}],
        [{"kind": "circle", "cx": 0.0, "cy": 0.0}],
        [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.1}],
        [{"kind": "arc_3point", "x1": 0.0, "y1": 0.0, "x2": 0.1, "y2": 0.0}],
        [{"kind": "arc", "cx": 0.0, "cy": 0.0}],
        [{"kind": "hyperbola", "a": 1.0}],
    ]
    for profile in bad_cases:
        res = adapter.evaluate(_sketch_graph(profile), level="L2")
        assert res["compiled"] is False, profile
        assert any(g["code"] == "UNSUPPORTED_PROFILE_PRIMITIVE" for g in res["gaps"]), res

    good_arcs = [
        {"kind": "arc", "cx": 0.0, "cy": 0.0, "x1": 0.01, "y1": 0.0, "x2": 0.0, "y2": 0.01, "dir": "ccw"},
        {"kind": "arc", "cx": 0.0, "cy": 0.0, "radius": 0.01, "start_angle": 0.0, "end_angle": 1.57},
        {"kind": "arc", "x1": 0.01, "y1": 0.0, "xm": 0.0, "ym": 0.01, "x2": -0.01, "y2": 0.0},
        {"kind": "arc_3point", "x1": 0.01, "y1": 0.0, "xm": 0.0, "ym": 0.01, "x2": -0.01, "y2": 0.0},
    ]
    for prim in good_arcs:
        res = adapter.evaluate(_sketch_graph([prim]), level="L2")
        assert not any(g["code"] == "UNSUPPORTED_PROFILE_PRIMITIVE" for g in res["gaps"]), (prim, res)


def test_compiler_extracts_structured_worker_error_codes() -> None:
    assert compiler._extract_worker_error_code("OCCT_FILLET_CRITICAL_RADIUS: boom", "") == "OCCT_FILLET_CRITICAL_RADIUS"
    assert compiler._extract_worker_error_code("OCCT_FILLET_INVALID_SOLID: empty", "") == "OCCT_FILLET_INVALID_SOLID"
    assert compiler._extract_worker_error_code("Edge anchor failed to match within 2.0 mm", "") == "EDGE_ANCHOR_NOT_FOUND"
    assert compiler._extract_worker_error_code("fillet 'f1' has no active solid", "") == "NO_ACTIVE_SOLID"
    assert compiler._extract_worker_error_code("Unsupported sketch profile primitive 'foo'", "") == "UNSUPPORTED_SKETCH_PRIMITIVE"
    assert compiler._extract_worker_error_code("something else", "") == "WORKER_EXECUTION_FAILED"


def test_assemble_parts_rejects_invalid_transform_13_units(tmp_path: Path) -> None:
    res = assemble_parts(
        tmp_path / "asm.FCStd",
        [{"name": "P1", "fcstd_path": str(tmp_path / "p1.FCStd")}],
        transform_13_units="cm",
    )
    assert res["ok"] is False
    assert res["native_called"] is False
    assert "transform_13_units" in res["error"]
