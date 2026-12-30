"""Native FreeCAD L3 replay of CrossCAD-IR Wave 1 handoff packages (14 packages)."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import replay_handoff_package

COMMAND = json.loads(os.environ.get("FREECAD_TEST_COMMAND", "null"))
HANDOFF_ROOT = Path(__file__).resolve().parents[1] / ".crosscad_cache" / "CrossCAD-IR-1.4.0" / "handoff"

WAVE1_PACKAGES = [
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

pytestmark = [
    pytest.mark.skipif(COMMAND is None, reason="set FREECAD_TEST_COMMAND to a JSON argv"),
    pytest.mark.skipif(not HANDOFF_ROOT.is_dir(), reason="CrossCAD-IR v1.4.0 handoff cache not present"),
]


@pytest.mark.parametrize("rel_path", WAVE1_PACKAGES)
def test_wave1_handoff_pass_core_strict(rel_path: str, tmp_path: Path) -> None:
    pkg_dir = HANDOFF_ROOT / rel_path
    res = replay_handoff_package(pkg_dir, tmp_path, freecadcmd=COMMAND)
    assert res["compile"].get("ok") is True, f"{rel_path} compile failed: {res['compile']}"
    assert res["compile"]["verify_mode"] == "final_reload"
    assert Path(res["compile"]["fcstd_path"]).is_file()
    cmp_res = res["compare"]
    metrics = cmp_res["metrics"]
    print(
        f"\n[L3] {rel_path}: {cmp_res['verdict']} "
        f"vol={metrics['volume_rel']} area={metrics['surface_area_rel']} "
        f"bbox={metrics['bbox_abs_m']} cg={metrics['cg_dist_m']} "
        f"I_rel={metrics['principal_inertia_rel']} axis_deg={metrics['principal_axis_deg']}"
    )
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", f"{rel_path} baseline mismatch: {cmp_res}"
