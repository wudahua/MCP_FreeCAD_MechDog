"""Offline tests for v0.6.5 fixes: Pad alias dedupe, warning guidance, server_info probe, package mismatch notice."""

from __future__ import annotations

import json
import sys
import types
from pathlib import Path
from typing import Any
from unittest.mock import MagicMock, patch

from freecad_mcp import server
from freecad_mcp.crosscad import adapter
from freecad_mcp.server_state import ServerState
from freecad_mcp.version import PROTOCOL_VERSION, __version__

WORKER_PATH = Path(__file__).resolve().parents[1] / "src" / "freecad_mcp" / "crosscad" / "_freecad_worker.py"


def _load_worker_pure_match() -> Any:
    """Import ``_match_editable_param`` without needing FreeCAD binaries."""
    import ast

    source = WORKER_PATH.read_text(encoding="utf-8")
    tree = ast.parse(source)
    fn_node = next(
        n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_match_editable_param"
    )
    mod = ast.Module(body=[fn_node], type_ignores=[])
    ns: dict[str, Any] = {"Any": Any}
    exec(compile(mod, str(WORKER_PATH), "exec"), ns)
    return ns["_match_editable_param"]


def test_pad_alias_matching_supports_thickness_without_duplicate() -> None:
    match_fn = _load_worker_pure_match()
    params = [
        {
            "canonical": "Pad.depth",
            "object_name": "Pad",
            "kind": "feature_length",
            "property": "Length",
            "aliases": ["Pad.thickness"],
            "value_mm": 20.0,
            "value_m": 0.02,
        }
    ]
    assert len(match_fn(params, "Pad.depth")) == 1
    assert len(match_fn(params, "Pad.thickness")) == 1
    assert match_fn(params, "Pad.thickness")[0]["canonical"] == "Pad.depth"


def test_adapter_warning_details_includes_calibrated_kernels_and_guidance() -> None:
    graph = {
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
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.02}],
            },
            {
                "id": "ext1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "depth": 0.02,
                "end": "blind",
                "draft_angle": 0.1,
                "draft_outward": False,
            },
        ],
    }
    res = adapter.evaluate(graph, level="L2")
    details = [d for d in res["warning_details"] if d["code"] == "UNCALIBRATED_EXTRUDE_SUBMODE"]
    assert len(details) == 1
    assert details[0]["calibrated_kernels"] == ["freecad"]
    assert "guidance" in details[0] and "FreeCAD L3" in details[0]["guidance"]


def test_server_info_reports_extrude_submode_matrix_and_probes_addon() -> None:
    # 1. Cached connection
    fake_conn = MagicMock()
    fake_conn.get_rpc_status.return_value = {"addon_version": __version__, "protocol_version": PROTOCOL_VERSION}
    old_conn = server.state.freecad_connection
    try:
        server.state.freecad_connection = fake_conn
        data = json.loads(server.freecad_server_info(MagicMock())[0].text)
    finally:
        server.state.freecad_connection = old_conn
    assert data["addon_probe_status"] == "cached"
    assert data["connected_addon_version"] == __version__
    assert data["addon_version_match"] is True
    assert data["extrude_submode_support"]["standard_sketch_extrude"] == "supported_partdesign"
    assert data["extrude_submode_support"]["draft_angle_with_draft_outward"] == "supported_brep"
    assert data["extrude_submode_support"]["region_anchors_layer1"] == "supported_brep"

    # 2. Cold start probe connects cleanly
    fake_probe = MagicMock()
    fake_probe.get_rpc_status.return_value = {"addon_version": "0.1.35", "protocol_version": PROTOCOL_VERSION}
    old_conn = server.state.freecad_connection
    try:
        server.state.freecad_connection = None
        with patch("freecad_mcp.server.FreeCADConnection", return_value=fake_probe):
            data_cold = json.loads(server.freecad_server_info(MagicMock())[0].text)
    finally:
        server.state.freecad_connection = old_conn
    assert data_cold["addon_probe_status"] == "connected"
    assert data_cold["connected_addon_version"] == "0.1.35"
    assert data_cold["addon_version_match"] is False
    fake_probe.disconnect.assert_called_once()

    # 3. Cold start probe unreachable
    bad_probe = MagicMock()
    bad_probe.get_rpc_status.side_effect = ConnectionRefusedError("no listener")
    old_conn = server.state.freecad_connection
    try:
        server.state.freecad_connection = None
        with patch("freecad_mcp.server.FreeCADConnection", return_value=bad_probe):
            data_off = json.loads(server.freecad_server_info(MagicMock())[0].text)
    finally:
        server.state.freecad_connection = old_conn
    assert data_off["addon_probe_status"] == "unreachable"
    assert data_off["connected_addon_version"] is None
    assert data_off["addon_version_match"] is None
    bad_probe.disconnect.assert_called_once()


def test_check_freecad_connection_surfaces_package_version_mismatch() -> None:
    st = ServerState()
    fake_conn = MagicMock()
    fake_conn.ping.return_value = True
    fake_conn.check_addon_version.return_value = None
    fake_conn.package_version_notice = "FreeCAD addon package version (0.1.35) differs from MCP server package version (0.6.5)."
    st.freecad_connection = fake_conn

    server._check_freecad_connection(st)
    assert st.version_notice is not None
    assert "0.1.35" in st.version_notice
