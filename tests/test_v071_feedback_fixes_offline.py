"""Offline tests for MCP_FreeCAD_MechDog v0.7.1 feedback fixes (zero FreeCAD imports)."""

from __future__ import annotations

import json
from typing import Any
from unittest.mock import MagicMock

from freecad_mcp import server
from freecad_mcp.crosscad import adapter
from freecad_mcp.operations.core import get_rpc_status_operation
from freecad_mcp.version import PROTOCOL_VERSION, __version__


def test_version_check_distinguishes_package_mismatch_from_protocol_ok() -> None:
    class _MismatchFC:
        def get_rpc_status(self) -> dict[str, Any]:
            return {
                "success": True,
                "addon_version": "0.1.35",
                "protocol_version": PROTOCOL_VERSION,
            }

    class _MatchFC:
        def get_rpc_status(self) -> dict[str, Any]:
            return {
                "success": True,
                "addon_version": __version__,
                "protocol_version": PROTOCOL_VERSION,
            }

    resp_bad = get_rpc_status_operation(_MismatchFC())  # type: ignore[arg-type]
    p_bad = json.loads(resp_bad[0].text)
    assert p_bad["protocol_version_check"] == "ok"
    assert p_bad["version_check"] == "package_version_mismatch"
    assert p_bad["addon_version_match"] is False
    assert "0.1.35" in p_bad["package_version_notice"]

    resp_ok = get_rpc_status_operation(_MatchFC())  # type: ignore[arg-type]
    p_ok = json.loads(resp_ok[0].text)
    assert p_ok["protocol_version_check"] == "ok"
    assert p_ok["version_check"] == "ok"
    assert p_ok["addon_version_match"] is True


def test_server_info_reports_v15_extrude_submode_matrix_and_through_all_semantics() -> None:
    ctx = MagicMock()
    resp = server.freecad_server_info(ctx)
    payload = json.loads(resp[0].text)
    sub = payload["extrude_submode_support"]
    assert sub["both_sides_through_all"] == "supported_partdesign"
    assert sub["flip_side_to_cut"] == "supported_brep_v15"
    assert sub["thin"] == "supported_brep_v15"
    assert sub["end2_depth2"] == "supported_brep_v15"
    assert "both_sides" in sub["through_all_semantics"]
    assert "hybrid_brep" in payload["parametric_lowering_modes"]


def test_adapter_fails_closed_on_v14_sketch_datum_frame_mismatch() -> None:
    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_bad",
                "type": "sketch",
                "ref": {"datum": "top", "offset": 0.02},
                "frame": {
                    "origin": [0.0, 0.0, 0.02],
                    "xdir": [1.0, 0.0, 0.0],
                    "ydir": [0.0, 0.0, 1.0],
                },
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.008}],
            },
            {
                "id": "cut1",
                "type": "extrude",
                "sketch": "sk_bad",
                "operation": "cut",
                "end": "through_all",
            },
        ],
    }
    # top datum normal is (0, 1, 0), whereas frame normal is (1,0,0)x(0,0,1) = (0,-1,0) -> aligned!
    # Use a genuinely conflicting plane: top datum (0,1,0) vs front frame (0,0,1).
    graph["nodes"][0]["frame"]["ydir"] = [0.0, 1.0, 0.0]
    res = adapter.evaluate(graph, level="L2")
    assert res["native_called"] is False
    assert res["compiled"] is False
    assert any(g.get("code") == "GAP_SKETCH_DATUM_FRAME_MISMATCH" for g in res["gaps"]), res
