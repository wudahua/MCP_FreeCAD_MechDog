"""Tests for the freecad_server_info MCP metadata tool."""

from __future__ import annotations

import json
from types import SimpleNamespace

from freecad_mcp import server
from freecad_mcp.server_state import ServerState


def test_freecad_server_info_reports_crosscad_metadata(monkeypatch) -> None:
    monkeypatch.setattr(server, "state", ServerState(restricted_mode=False))
    reply = server.freecad_server_info(SimpleNamespace())
    assert len(reply) == 1
    payload = json.loads(reply[0].text)
    assert payload["server"] == "MCP_FreeCAD_MechDog"
    assert payload["license"] == "MIT"
    assert payload["cad_backend"] == "freecad"
    assert payload["geometry_kernel"] == "OpenCASCADE"
    assert payload["profiles_supported"] == ["1.5", "1.4", "1.3", "1.2", "1.1", "1.0"]
    assert payload["conformance_level"] == "L4"
    assert payload["package_version"]
    assert payload["crosscad_ir_version"] != "not_installed"
    assert payload["restricted_mode"] is False


def test_freecad_server_info_allowed_in_restricted_mode(monkeypatch) -> None:
    assert "freecad_server_info" not in server.RESTRICTED_TOOLS
    monkeypatch.setattr(server, "state", ServerState(restricted_mode=True))
    reply = server.freecad_server_info(SimpleNamespace())
    payload = json.loads(reply[0].text)
    assert payload["restricted_mode"] is True
    assert payload["cad_backend"] == "freecad"


def test_stdio_handshake_uses_mechdog_server_name() -> None:
    import asyncio
    import shutil
    import sysconfig

    import anyio
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client

    from freecad_mcp.version import __version__

    command = shutil.which("freecad-mcp", path=sysconfig.get_path("scripts"))
    assert command is not None, "Missing freecad-mcp console script in the test environment"
    params = StdioServerParameters(command=command, args=[], env={"FREECAD_MCP_RESTRICTED": "0"})

    async def handshake() -> tuple[dict[str, str], set[str]]:
        with anyio.fail_after(30):
            async with stdio_client(params) as (read, write):
                async with ClientSession(read, write) as session:
                    init = await session.initialize()
                    tools = {tool.name for tool in (await session.list_tools()).tools}
                    return init.model_dump(by_alias=True)["serverInfo"], tools

    server_info, tools = asyncio.run(handshake())
    assert server_info["name"] == "MCP_FreeCAD_MechDog"
    assert server_info["version"] == __version__
    assert "freecad_server_info" in tools
