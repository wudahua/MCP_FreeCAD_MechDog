"""Pure-Python SI baseline extraction helpers and comparator for CrossCAD-IR (MIT).

Zero FreeCAD imports. Used by the MCP host and offline unit tests.
"""

from __future__ import annotations

from typing import Any

import crosscad_ir.baseline as cx_baseline

DENSITY_KG_M3 = 1000.0
MM_TO_M = 1e-3
MM2_TO_M2 = 1e-6
MM3_TO_M3 = 1e-9
MM5_TO_KG_M2 = DENSITY_KG_M3 * 1e-15  # 1e-12


def matrix_of_inertia_mm5_to_kg_m2(mat_entries: dict[str, float]) -> dict[str, Any]:
    """Convert FreeCAD unit-density ``MatrixOfInertia`` (mm^5, physics sign) to SI kg·m².

    Verified on FreeCAD 26.3 / OCCT 8.0.2 with an asymmetric L-solid: FreeCAD's
    off-diagonal entries ``A12, A13, A23`` already follow the physics convention
    ``Ixy = -∫xy dm``.
    """
    return {
        "Ixx": float(mat_entries["A11"]) * MM5_TO_KG_M2,
        "Iyy": float(mat_entries["A22"]) * MM5_TO_KG_M2,
        "Izz": float(mat_entries["A33"]) * MM5_TO_KG_M2,
        "Ixy": float(mat_entries.get("A12", 0.0)) * MM5_TO_KG_M2,
        "Ixz": float(mat_entries.get("A13", 0.0)) * MM5_TO_KG_M2,
        "Iyz": float(mat_entries.get("A23", 0.0)) * MM5_TO_KG_M2,
        "inertia_product_sign": "physics",
    }


def _to_physics_tensor_entries(ic: dict[str, Any]) -> tuple[float, float, float, float, float, float]:
    sign_mode = str(ic.get("inertia_product_sign") or "physics").strip().lower()
    s = -1.0 if sign_mode == "solidworks_engineering" else 1.0
    return (
        float(ic["Ixx"]),
        float(ic["Iyy"]),
        float(ic["Izz"]),
        s * float(ic.get("Ixy", 0.0)),
        s * float(ic.get("Ixz", 0.0)),
        s * float(ic.get("Iyz", 0.0)),
    )


def combine_component_baselines(components: list[dict[str, Any]]) -> dict[str, Any]:
    """Aggregate solid/component SI baselines using the parallel-axis theorem.

    - ``volume_m3``: sum of component volumes.
    - ``surface_area_m2``: sum of individual component areas (matches SW/Creo/CATIA).
    - ``center_of_mass_m``: mass-weighted center of mass.
    - ``tight_bbox_m``: componentwise min/max union of tight boxes.
    - ``inertia_com_kg_m2``: combined physics tensor about the composite COM.
    """
    if not components:
        raise ValueError("Cannot combine an empty list of component baselines")

    total_vol = 0.0
    total_area = 0.0
    weighted_com = [0.0, 0.0, 0.0]
    bmin = [float("inf"), float("inf"), float("inf")]
    bmax = [float("-inf"), float("-inf"), float("-inf")]

    for comp in components:
        vol = float(comp["volume_m3"])
        area = float(comp["surface_area_m2"])
        com = [float(c) for c in comp["center_of_mass_m"]]
        total_vol += vol
        total_area += area
        for i in range(3):
            weighted_com[i] += vol * com[i]
        bb = comp.get("tight_bbox_m")
        if isinstance(bb, dict) and "min" in bb and "max" in bb:
            for i in range(3):
                bmin[i] = min(bmin[i], float(bb["min"][i]))
                bmax[i] = max(bmax[i], float(bb["max"][i]))

    if total_vol <= 0.0:
        raise ValueError("Total component volume must be positive")

    composite_com = [c / total_vol for c in weighted_com]
    result: dict[str, Any] = {
        "units": "meters",
        "density_kg_m3": DENSITY_KG_M3,
        "volume_m3": total_vol,
        "surface_area_m2": total_area,
        "center_of_mass_m": composite_com,
        "tight_bbox_m": {"min": bmin, "max": bmax},
        "bbox_is_conservative": False,
    }

    if all(isinstance(c.get("inertia_com_kg_m2"), dict) for c in components):
        ixx = iyy = izz = ixy = ixz = iyz = 0.0
        for comp in components:
            mass = float(comp["volume_m3"]) * DENSITY_KG_M3
            c_ixx, c_iyy, c_izz, c_ixy, c_ixz, c_iyz = _to_physics_tensor_entries(
                comp["inertia_com_kg_m2"]
            )
            rx = float(comp["center_of_mass_m"][0]) - composite_com[0]
            ry = float(comp["center_of_mass_m"][1]) - composite_com[1]
            rz = float(comp["center_of_mass_m"][2]) - composite_com[2]
            # Physics tensor shift: I + m * ((r·r) E - r ⊗ r)
            ixx += c_ixx + mass * (ry * ry + rz * rz)
            iyy += c_iyy + mass * (rx * rx + rz * rz)
            izz += c_izz + mass * (rx * rx + ry * ry)
            ixy += c_ixy - mass * (rx * ry)
            ixz += c_ixz - mass * (rx * rz)
            iyz += c_iyz - mass * (ry * rz)
        result["inertia_com_kg_m2"] = {
            "Ixx": ixx,
            "Iyy": iyy,
            "Izz": izz,
            "Ixy": ixy,
            "Ixz": ixz,
            "Iyz": iyz,
            "inertia_product_sign": "physics",
        }
    return result


def compare_against_baseline(
    expected: dict[str, Any],
    actual: dict[str, Any],
    *,
    tier: str = "core_strict",
    approximated: bool = False,
    output_kind: str | None = None,
) -> dict[str, Any]:
    """Compare measured SI baseline against expected baseline using CrossCAD-IR."""
    return cx_baseline.compare(
        expected,
        actual,
        tier=tier,
        approximated=approximated,
        output_kind=output_kind,
    )
