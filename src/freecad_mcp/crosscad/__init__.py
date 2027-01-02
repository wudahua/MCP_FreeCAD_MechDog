"""CrossCAD-IR L0-L4 integration layer for MCP_FreeCAD_MechDog (MIT)."""

from .adapter import (
    ADAPTER_NAME,
    CONFORMANCE_LEVEL,
    PROFILES_SUPPORTED,
    evaluate,
    resolve_extrude_direction,
)
from .baseline import (
    DENSITY_KG_M3,
    combine_component_baselines,
    compare_against_baseline,
    matrix_of_inertia_mm5_to_kg_m2,
)
from .compiler import compile_ir_file, compile_ir_graph, replay_handoff_package
from .exporter import export_fcstd_to_ir
from .l4_edit import inspect_editable_parameters, l4_edit_parameter
from .package_gate import (
    audit_crosscad_assembly_dof,
    build_verified_part_package,
    verify_crosscad_package,
)

__all__ = [
    "ADAPTER_NAME",
    "CONFORMANCE_LEVEL",
    "DENSITY_KG_M3",
    "PROFILES_SUPPORTED",
    "audit_crosscad_assembly_dof",
    "build_verified_part_package",
    "combine_component_baselines",
    "compare_against_baseline",
    "compile_ir_file",
    "compile_ir_graph",
    "evaluate",
    "export_fcstd_to_ir",
    "inspect_editable_parameters",
    "l4_edit_parameter",
    "matrix_of_inertia_mm5_to_kg_m2",
    "replay_handoff_package",
    "resolve_extrude_direction",
    "verify_crosscad_package",
]
