"""CrossCAD-IR L0-L4 integration layer for MCP_FreeCAD_MechDog (MIT)."""

from .adapter import (
    ADAPTER_NAME,
    CONFORMANCE_LEVEL,
    PROFILES_SUPPORTED,
    evaluate,
    resolve_extrude_direction,
)

__all__ = [
    "ADAPTER_NAME",
    "CONFORMANCE_LEVEL",
    "PROFILES_SUPPORTED",
    "evaluate",
    "resolve_extrude_direction",
]
