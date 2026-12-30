"""Pure-Python unit tests for CrossCAD-IR SI baseline conversion and parallel-axis aggregation."""

from __future__ import annotations

import math

from freecad_mcp.crosscad.baseline import (
    combine_component_baselines,
    compare_against_baseline,
    matrix_of_inertia_mm5_to_kg_m2,
)


def test_matrix_of_inertia_mm5_to_si_physics() -> None:
    res = matrix_of_inertia_mm5_to_kg_m2({
        "A11": 1e6,
        "A22": 2e6,
        "A33": 3e6,
        "A12": -5e5,
        "A13": 0.0,
        "A23": 2e5,
    })
    assert math.isclose(res["Ixx"], 1e-6)
    assert math.isclose(res["Iyy"], 2e-6)
    assert math.isclose(res["Izz"], 3e-6)
    assert math.isclose(res["Ixy"], -5e-7)
    assert math.isclose(res["Iyz"], 2e-7)
    assert res["inertia_product_sign"] == "physics"


def test_combine_component_baselines_parallel_axis() -> None:
    # Two identical cubes (side 0.1 m, volume 1e-3 m^3, mass 1 kg) at (-0.1, 0, 0) and (+0.1, 0, 0)
    cube_i = (1.0 / 6.0) * 1.0 * (0.1 ** 2)
    c1 = {
        "volume_m3": 1e-3,
        "surface_area_m2": 0.06,
        "center_of_mass_m": [-0.1, 0.0, 0.0],
        "tight_bbox_m": {"min": [-0.15, -0.05, -0.05], "max": [-0.05, 0.05, 0.05]},
        "inertia_com_kg_m2": {"Ixx": cube_i, "Iyy": cube_i, "Izz": cube_i, "Ixy": 0.0, "Ixz": 0.0, "Iyz": 0.0, "inertia_product_sign": "physics"},
    }
    c2 = {
        "volume_m3": 1e-3,
        "surface_area_m2": 0.06,
        "center_of_mass_m": [0.1, 0.0, 0.0],
        "tight_bbox_m": {"min": [0.05, -0.05, -0.05], "max": [0.15, 0.05, 0.05]},
        "inertia_com_kg_m2": {"Ixx": cube_i, "Iyy": cube_i, "Izz": cube_i, "Ixy": 0.0, "Ixz": 0.0, "Iyz": 0.0, "inertia_product_sign": "physics"},
    }
    combined = combine_component_baselines([c1, c2])
    assert math.isclose(combined["volume_m3"], 2e-3)
    assert math.isclose(combined["surface_area_m2"], 0.12)
    assert combined["center_of_mass_m"] == [0.0, 0.0, 0.0]
    assert combined["tight_bbox_m"] == {"min": [-0.15, -0.05, -0.05], "max": [0.15, 0.05, 0.05]}
    # Ixx unchanged (2 * cube_i); Iyy and Izz gain 2 * 1kg * (0.1m)^2 = 0.02
    assert math.isclose(combined["inertia_com_kg_m2"]["Ixx"], 2.0 * cube_i)
    assert math.isclose(combined["inertia_com_kg_m2"]["Iyy"], 2.0 * cube_i + 0.02)
    assert math.isclose(combined["inertia_com_kg_m2"]["Izz"], 2.0 * cube_i + 0.02)
    assert compare_against_baseline(combined, combined)["verdict"] == "PASS_CORE_STRICT"
