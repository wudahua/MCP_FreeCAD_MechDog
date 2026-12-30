"""Native FreeCAD L3 replay of all 26 CrossCAD-IR commercial handoff packages."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import replay_handoff_package

COMMAND = json.loads(os.environ.get("FREECAD_TEST_COMMAND", "null"))
CACHE_DIR = Path(__file__).resolve().parents[1] / ".crosscad_cache"
HANDOFF_V140 = CACHE_DIR / "CrossCAD-IR-1.4.0" / "handoff"
HANDOFF_MAIN = CACHE_DIR / "CrossCAD-IR-main" / "handoff"

WAVE1_STRICT_PACKAGES = [
    # 8 Core Parts
    "catia/catia_plate_with_hole_fillet",
    "creo/creo_plate_with_hole_fillet",
    "solidworks/sw_plate_with_hole_fillet",
    "catia/catia_stepped_flange_block",
    "catia/catia_bolt_circle_flange",
    "creo/creo_revolved_flanged_shaft",
    "solidworks/sw_revolved_flanged_shaft",
    "solidworks/sw_bolt_circle_surface_cut_flange",
    # 6/6 Pure Layer 1 Assemblies
    "catia/catia_block_pin_assembly",
    "catia/catia_nested_subasm_datum_assembly",
    "catia/catia_tangent_angle_assembly",
    "creo/creo_stepped_bushing_assembly",
    "solidworks/sw_flanged_bushing_assembly",
    "solidworks/sw_multi_mate_bracket_assembly",
]

WAVE2_STRICT_PACKAGES = [
    "catia/catia_block_with_var_fillet",
    "solidworks/sw_stepped_block_with_var_fillet",
    "catia/catia_loft_combine_adapter",
    "catia/catia_shelled_rib_bracket",
    "catia/catia_drafted_rib_housing_v13",
    "catia/catia_curved_visor_shell_v13",
]

V14_STRICT_PACKAGES = [
    "catia/catia_threaded_flanged_hub_v14",
    "solidworks/sw_threaded_manifold_plate_v14",
    "creo/creo_threaded_manifold_block_v14",
    "solidworks/sw_assoc_curved_bracket_v14",
    "creo/creo_assoc_curved_mount_v14",
]

V14_SPLINE_PACKAGES = [
    "catia/catia_assoc_curved_visor_v14",
]

pytestmark = pytest.mark.skipif(COMMAND is None, reason="set FREECAD_TEST_COMMAND to a JSON argv")


def _print_metrics(tag: str, rel_path: str, res: dict) -> None:
    cmp_res = res["compare"]
    m = cmp_res["metrics"]
    dv_mm3 = (res["compile"]["baseline"]["volume_m3"] - res["expected"]["volume_m3"]) * 1e9
    print(
        f"\n[{tag}] {rel_path}: {cmp_res['verdict']} "
        f"dv_mm3={dv_mm3:+.4f} vol={m['volume_rel']:.3e} "
        f"area={m['surface_area_rel']:.3e} bbox={m['bbox_abs_m']:.3e} "
        f"cg={m['cg_dist_m']:.3e} I_rel={m['principal_inertia_rel']}"
    )


@pytest.mark.skipif(not HANDOFF_V140.is_dir(), reason="CrossCAD-IR v1.4.0 handoff cache not present")
@pytest.mark.parametrize("rel_path", WAVE1_STRICT_PACKAGES + WAVE2_STRICT_PACKAGES)
def test_v140_handoff_pass_core_strict(rel_path: str, tmp_path: Path) -> None:
    res = replay_handoff_package(HANDOFF_V140 / rel_path, tmp_path, freecadcmd=COMMAND)
    assert res["compile"].get("ok") is True, f"{rel_path} compile failed: {res['compile']}"
    assert res["compile"]["verify_mode"] == "final_reload"
    assert Path(res["compile"]["fcstd_path"]).is_file()
    _print_metrics("L3", rel_path, res)
    assert res["compare"]["verdict"] == "PASS_CORE_STRICT", f"{rel_path} mismatch: {res['compare']}"


@pytest.mark.skipif(not HANDOFF_MAIN.is_dir(), reason="CrossCAD-IR main handoff cache not present")
@pytest.mark.parametrize("rel_path", V14_STRICT_PACKAGES)
def test_v14_native_handoff_pass_core_strict(rel_path: str, tmp_path: Path) -> None:
    res = replay_handoff_package(HANDOFF_MAIN / rel_path, tmp_path, freecadcmd=COMMAND)
    assert res["compile"].get("ok") is True, f"{rel_path} compile failed: {res['compile']}"
    assert res["compile"]["verify_mode"] == "final_reload"
    assert Path(res["compile"]["fcstd_path"]).is_file()
    _print_metrics("L3-v14", rel_path, res)
    assert res["compare"]["verdict"] == "PASS_CORE_STRICT", f"{rel_path} mismatch: {res['compare']}"


@pytest.mark.skipif(not HANDOFF_MAIN.is_dir(), reason="CrossCAD-IR main handoff cache not present")
@pytest.mark.parametrize("rel_path", V14_SPLINE_PACKAGES)
def test_v14_closed_spline_four_kernel_compare(rel_path: str, tmp_path: Path) -> None:
    res_strict = replay_handoff_package(HANDOFF_MAIN / rel_path, tmp_path, freecadcmd=COMMAND, tier="core_strict")
    assert res_strict["compile"].get("ok") is True, f"{rel_path} compile failed: {res_strict['compile']}"
    assert res_strict["compile"]["verify_mode"] == "final_reload"
    _print_metrics("L3-v14-strict", rel_path, res_strict)
    if res_strict["compare"]["verdict"] == "PASS_CORE_STRICT":
        return
    # Re-evaluate against approximated tier (matches SW Parasolid +12.26 mm3 / Creo Granite +12.27 mm3)
    from freecad_mcp.crosscad.baseline import compare_against_baseline

    cmp_approx = compare_against_baseline(
        res_strict["expected"], res_strict["compile"]["baseline"], tier="approximated", approximated=True
    )
    print(f"[L3-v14-approx] {rel_path}: {cmp_approx['verdict']} metrics={cmp_approx['metrics']}")
    assert cmp_approx["verdict"] == "PASS_APPROXIMATED", f"{rel_path} exceeded approximated tolerance: {cmp_approx}"
