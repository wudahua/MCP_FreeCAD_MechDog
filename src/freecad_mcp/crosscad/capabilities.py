"""Single shared CrossCAD-IR capability table for FreeCAD adapter (L2) and L3 worker.

Pure Python with zero FreeCAD imports. ``tests/test_crosscad_p0_surface.py`` enforces
exact parity between ``L3_IMPLEMENTED_PART_NODES`` and the handlers inside
``_freecad_worker.py`` so L2 planning and L3 execution cannot silently drift.
"""

from __future__ import annotations

SHEET_METAL_NODES: frozenset[str] = frozenset({
    "sheet_metal",
    "sketched_bend",
    "edge_flange",
})

L3_IMPLEMENTED_PART_NODES: frozenset[str] = frozenset({
    "sketch",
    "box",
    "extrude",
    "revolve",
    "hole",
    "circular_pattern",
    "linear_pattern",
    "mirror",
    "mirror_body",
    "fillet",
    "var_fillet",
    "chamfer",
    "loft",
    "sweep",
    "helix",
    "shell",
    "draft",
    "rib",
    "combine",
    "cosmetic_thread",
    "surface_planar",
    "surface_extrude",
    "surface_cut",
    "surface_sweep",
    "surface_offset",
    "knit_surface",
    "trim_surface",
    "thicken",
    "base_brep",
})

L3_UNIMPLEMENTED_PART_NODES: frozenset[str] = frozenset({
    "surface_loft",
    "surface_revolve",
    "surface_fill",
    "curve_pattern",
    "sketch_3d",
    "move_copy_body",
})

SUPPORTED_ASSEMBLY_NODES: frozenset[str] = frozenset({
    "component",
    "mate",
})

SUPPORTED_PART_NODES: frozenset[str] = L3_IMPLEMENTED_PART_NODES
SUPPORTED_NODES: frozenset[str] = L3_IMPLEMENTED_PART_NODES | SUPPORTED_ASSEMBLY_NODES
