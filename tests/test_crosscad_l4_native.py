"""Native FreeCAD L4 stateless editing, negative guards, and reverse IR export round-trip."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.baseline import compare_against_baseline
from freecad_mcp.crosscad.compiler import compile_ir_file, compile_ir_graph
from freecad_mcp.crosscad.exporter import export_fcstd_to_ir
from freecad_mcp.crosscad.l4_edit import inspect_editable_parameters, l4_edit_parameter

COMMAND = json.loads(os.environ.get("FREECAD_TEST_COMMAND", "null"))
CACHE_MAIN = Path(__file__).resolve().parents[1] / ".crosscad_cache" / "CrossCAD-IR-main"
PILOT00_DIR = CACHE_MAIN / "trials" / "pilot_00_ab_hole_plate"
HANDOFF_MAIN = CACHE_MAIN / "handoff"

pytestmark = [
    pytest.mark.skipif(COMMAND is None, reason="set FREECAD_TEST_COMMAND to a JSON argv"),
    pytest.mark.skipif(not CACHE_MAIN.is_dir(), reason="CrossCAD-IR main cache not present"),
]


def test_pilot00_ab_hole_plate_two_step_stateless_and_guards(tmp_path: Path) -> None:
    # Step 0: build Plate A (through) and Plate B (blind 10mm) as native PartDesign
    pa0 = tmp_path / "plate_a_10.FCStd"
    pb0 = tmp_path / "plate_b_10.FCStd"
    ra0 = compile_ir_file(PILOT00_DIR / "plate_a_through.ir.json", pa0, freecadcmd=COMMAND)
    rb0 = compile_ir_file(PILOT00_DIR / "plate_b_blind_10mm.ir.json", pb0, freecadcmd=COMMAND)
    assert ra0["ok"] and ra0["parametric_mode"] == "partdesign"
    assert rb0["ok"] and rb0["parametric_mode"] == "partdesign"
    assert math.isclose(ra0["baseline"]["volume_m3"], 4.721460183660255e-05, rel_tol=1e-7)
    assert math.isclose(rb0["baseline"]["volume_m3"], 4.721460183660255e-05, rel_tol=1e-7)

    # Step 1: in_place_l4 edit 10 -> 20 mm
    pa1 = tmp_path / "plate_a_20.FCStd"
    pb1 = tmp_path / "plate_b_20.FCStd"
    ea1 = l4_edit_parameter(pa0, "pad_base.depth", 0.020, expected_before_m=0.010, output_fcstd=pa1, freecadcmd=COMMAND)
    eb1 = l4_edit_parameter(pb0, "pad_base.depth", 0.020, expected_before_m=0.010, output_fcstd=pb1, freecadcmd=COMMAND)
    assert ea1["ok"] and ea1["saved_reloaded"] and ea1["previous_file_preserved"]
    assert eb1["ok"] and eb1["saved_reloaded"] and eb1["previous_file_preserved"]
    assert math.isclose(ea1["volume_after_m3"], 9.442920367320509e-05, rel_tol=1e-7)
    assert math.isclose(eb1["volume_after_m3"], 9.521460183660254e-05, rel_tol=1e-7)
    assert math.isclose(eb1["volume_after_m3"] - ea1["volume_after_m3"], 250.0 * math.pi * 1e-9, rel_tol=1e-6)

    # Step 2: ai_stateless_second_edit 20 -> 15 mm (SHA-256 chain closure!)
    pa2 = tmp_path / "plate_a_15.FCStd"
    pb2 = tmp_path / "plate_b_15.FCStd"
    ea2 = l4_edit_parameter(pa1, "pad_base.depth", 0.015, expected_before_m=0.020, output_fcstd=pa2, freecadcmd=COMMAND)
    eb2 = l4_edit_parameter(pb1, "pad_base.depth", 0.015, expected_before_m=0.020, output_fcstd=pb2, freecadcmd=COMMAND)
    assert ea2["initial_target_file_sha256"] == ea1["post_edit_target_file_sha256"]
    assert eb2["initial_target_file_sha256"] == eb1["post_edit_target_file_sha256"]
    assert math.isclose(ea2["volume_after_m3"], 7.082190275490382e-05, rel_tol=1e-7)
    assert math.isclose(eb2["volume_after_m3"], 7.121460183660254e-05, rel_tol=1e-7)
    assert math.isclose(eb2["volume_after_m3"] - ea2["volume_after_m3"], 125.0 * math.pi * 1e-9, rel_tol=1e-6)

    # Guard 1: MultipleCandidates (Plate B has two Length properties: pad_base & cut_hole)
    g1 = l4_edit_parameter(pb1, "Length", 0.015, output_fcstd=tmp_path / "g1.FCStd", freecadcmd=COMMAND)
    assert g1["ok"] is False and g1["write_called"] is False
    assert g1["unresolved_reason"] == "MultipleCandidates"

    # Guard 2: ConflictingIdentities (human edited 20mm vs expected 18mm)
    g2 = l4_edit_parameter(pa1, "pad_base.depth", 0.015, expected_before_m=0.018, output_fcstd=tmp_path / "g2.FCStd", freecadcmd=COMMAND)
    assert g2["ok"] is False and g2["write_called"] is False
    assert g2["unresolved_reason"] == "ConflictingIdentities"
    assert g2["previous_file_preserved"] is True

    # Guard 3: invalid 0.0 m value fails closed and preserves previous file
    g3 = l4_edit_parameter(pa1, "pad_base.depth", 0.0, expected_before_m=0.020, output_fcstd=tmp_path / "g3.FCStd", freecadcmd=COMMAND)
    assert g3["ok"] is False and g3["regen_status"] == "failed"
    assert g3["previous_file_preserved"] is True


def test_cross_cad_stateless_l4_sw_assoc_curved_bracket_70_to_80(tmp_path: Path) -> None:
    pkg = HANDOFF_MAIN / "solidworks" / "sw_assoc_curved_bracket_v14"
    expected = json.loads((pkg / "baseline.json").read_text(encoding="utf-8-sig"))
    fc0 = tmp_path / "sw_bracket_70.FCStd"
    fc1 = tmp_path / "sw_bracket_80.FCStd"

    r0 = compile_ir_file(pkg / "model.ir.json", fc0, package_root=pkg, freecadcmd=COMMAND)
    assert r0["ok"] and r0["parametric_mode"] == "assoc_sweep"
    assert compare_against_baseline(expected, r0["baseline"])["verdict"] == "PASS_CORE_STRICT"

    info = inspect_editable_parameters(fc0, freecadcmd=COMMAND)
    assert info["ok"]
    assert "sk_arc_path.arc_radius" in [p["canonical"] for p in info["parameters"]]

    e1 = l4_edit_parameter(fc0, "sk_arc_path.arc_radius", 0.080, expected_before_m=0.070, output_fcstd=fc1, freecadcmd=COMMAND)
    assert e1["ok"] and e1["candidate_count"] == 1 and e1["saved_reloaded"] and e1["previous_file_preserved"]
    assert math.isclose(e1["sweep_surface_area_m2"], 0.002111268782091698, abs_tol=1e-7)
    assert math.isclose(e1["baseline"]["tight_bbox_m"]["max"][0], 0.0855, abs_tol=5e-5)
    # Cross-kernel volume comparison: CATIA CGM 12,000.1608 mm3 / Creo Granite 12,000.1657 mm3
    vol_after_mm3 = e1["volume_after_m3"] * 1e9
    print(f"\n[L4] sw_assoc_curved_bracket_v14 70->80mm: OCCT={vol_after_mm3:.4f} mm3 (CGM=12000.1608, Granite=12000.1657)")
    assert abs(vol_after_mm3 - 12000.1608) / 12000.1608 < 1e-5
    hole_0 = [c for c in r0["local_features"]["cylindrical_faces"] if abs(c["radius_m"] - 0.006) < 1e-4][0]
    hole_1 = [c for c in e1["local_features"]["cylindrical_faces"] if abs(c["radius_m"] - 0.006) < 1e-4][0]
    r0_h = math.hypot(hole_0["centroid_m"][0], hole_0["centroid_m"][1])
    r1_h = math.hypot(hole_1["centroid_m"][0], hole_1["centroid_m"][1])
    ang1 = math.degrees(math.atan2(hole_1["centroid_m"][1], hole_1["centroid_m"][0]))
    assert math.isclose(r1_h - r0_h, 0.010, abs_tol=1e-4)
    assert math.isclose(ang1, 30.0, abs_tol=0.05)


def test_cross_cad_stateless_l4_creo_assoc_curved_mount_75_to_85(tmp_path: Path) -> None:
    pkg = HANDOFF_MAIN / "creo" / "creo_assoc_curved_mount_v14"
    expected = json.loads((pkg / "baseline.json").read_text(encoding="utf-8-sig"))
    fc0 = tmp_path / "creo_mount_75.FCStd"
    fc1 = tmp_path / "creo_mount_85.FCStd"

    r0 = compile_ir_file(pkg / "model.ir.json", fc0, package_root=pkg, freecadcmd=COMMAND)
    assert r0["ok"] and r0["parametric_mode"] == "assoc_sweep"
    assert compare_against_baseline(expected, r0["baseline"])["verdict"] == "PASS_CORE_STRICT"

    e1 = l4_edit_parameter(fc0, "sk_arc_path.arc_radius", 0.085, expected_before_m=0.075, output_fcstd=fc1, freecadcmd=COMMAND)
    assert e1["ok"] and e1["candidate_count"] == 1 and e1["saved_reloaded"] and e1["previous_file_preserved"]
    assert math.isclose(e1["sweep_surface_area_m2"], 0.002032457636328007, abs_tol=1e-7)
    assert math.isclose(e1["baseline"]["tight_bbox_m"]["max"][0], 0.0895, abs_tol=5e-5)
    # Cross-kernel volume comparison: CATIA CGM 9,775.828 mm3 / SW Parasolid 9,775.848 mm3
    vol_after_mm3 = e1["volume_after_m3"] * 1e9
    print(f"\n[L4] creo_assoc_curved_mount_v14 75->85mm: OCCT={vol_after_mm3:.4f} mm3 (CGM=9775.828, Parasolid=9775.848)")
    assert abs(vol_after_mm3 - 9775.828) / 9775.828 < 1e-5
    hole_0 = [c for c in r0["local_features"]["cylindrical_faces"] if abs(c["radius_m"] - 0.005) < 1e-4][0]
    hole_1 = [c for c in e1["local_features"]["cylindrical_faces"] if abs(c["radius_m"] - 0.005) < 1e-4][0]
    r0_h = math.hypot(hole_0["centroid_m"][0], hole_0["centroid_m"][1])
    r1_h = math.hypot(hole_1["centroid_m"][0], hole_1["centroid_m"][1])
    ang1 = math.degrees(math.atan2(hole_1["centroid_m"][1], hole_1["centroid_m"][0]))
    assert math.isclose(r1_h - r0_h, 0.010, abs_tol=1e-4)
    assert math.isclose(ang1, 30.0, abs_tol=0.05)


def test_reverse_export_ir_round_trip(tmp_path: Path) -> None:
    # 1. PartDesign plate round-trip
    p_fc = tmp_path / "plate.FCStd"
    p_ir_out = tmp_path / "plate.exported.ir.json"
    r0 = compile_ir_file(PILOT00_DIR / "plate_a_through.ir.json", p_fc, freecadcmd=COMMAND)
    exp = export_fcstd_to_ir(p_fc, out_ir=p_ir_out, freecadcmd=COMMAND)
    assert exp["ok"] is True and p_ir_out.is_file()
    r_rt = compile_ir_graph(exp["ir"], tmp_path / "plate_rt.FCStd", freecadcmd=COMMAND)
    assert r_rt["ok"] and compare_against_baseline(r0["baseline"], r_rt["baseline"])["verdict"] == "PASS_CORE_STRICT"

    # 2. Profile 1.4.0 associative curved bracket round-trip
    pkg = HANDOFF_MAIN / "solidworks" / "sw_assoc_curved_bracket_v14"
    b_fc = tmp_path / "bracket.FCStd"
    b_ir_out = tmp_path / "bracket.exported.ir.json"
    b0 = compile_ir_file(pkg / "model.ir.json", b_fc, package_root=pkg, freecadcmd=COMMAND)
    b_exp = export_fcstd_to_ir(b_fc, out_ir=b_ir_out, freecadcmd=COMMAND)
    assert b_exp["ok"] is True and b_ir_out.is_file()
    b_rt = compile_ir_graph(b_exp["ir"], tmp_path / "bracket_rt.FCStd", freecadcmd=COMMAND)
    assert b_rt["ok"] and compare_against_baseline(b0["baseline"], b_rt["baseline"])["verdict"] == "PASS_CORE_STRICT"


def test_pilot01_mounting_plate_base_and_counterbore(tmp_path: Path) -> None:
    p1_dir = CACHE_MAIN / "trials" / "pilot_01_mounting_plate"
    spec = json.loads((p1_dir / "spec.json").read_text(encoding="utf-8"))
    for variant in ("base", "counterbore"):
        fc0 = tmp_path / f"p1_{variant}_0.FCStd"
        r0 = compile_ir_file(p1_dir / f"mounting_plate_{variant}.ir.json", fc0, freecadcmd=COMMAND)
        assert r0["ok"] and r0["parametric_mode"] == "mounting_plate", r0
        exp0 = spec["edit_sequence"][0][variant]
        assert math.isclose(r0["baseline"]["volume_m3"], exp0["volume_m3"], rel_tol=1e-6)
        assert math.isclose(r0["baseline"]["surface_area_m2"], exp0["surface_area_m2"], rel_tol=1e-6)

        major = int(str(r0.get("freecad_version", "0")).split(".")[0])
        if major < 26:
            # FreeCAD 1.1.4 fails TNP remapping on DressUp features under pad_base.Length edits.
            continue

        fc_cur = fc0
        for sidx, pname, before, after in (
            (1, "pad_base.depth", 0.010, 0.020),
            (2, "pat_row1.spacing", 0.025, 0.030),
            (3, "pat_row1.count", 3.0, 4.0),
            (4, "sk_hole_seed.diameter", 0.006, 0.008),
        ):
            fc_nxt = tmp_path / f"p1_{variant}_{sidx}.FCStd"
            er = l4_edit_parameter(
                fc_cur, pname, after, expected_before_m=before, output_fcstd=fc_nxt, freecadcmd=COMMAND
            )
            assert er["ok"] and er["saved_reloaded"], json.dumps(er, ensure_ascii=False)
            exp = spec["edit_sequence"][sidx][variant]
            assert math.isclose(er["volume_after_m3"], exp["volume_m3"], rel_tol=1e-6)
            assert math.isclose(er["baseline"]["surface_area_m2"], exp["surface_area_m2"], rel_tol=1e-6)
            assert math.isclose(er["baseline"]["center_of_mass_m"][0], exp["cg_x_m"], abs_tol=1e-6)
            if variant == "counterbore":
                cb_faces = [c for c in er["local_features"]["cylindrical_faces"] if abs(c["radius_m"] - 0.006) < 1e-4]
                assert len(cb_faces) == exp["hole_count"]
                assert all(abs(c["z_min_m"] - exp["counterbore_bottom_z_m"]) < 1e-5 for c in cb_faces)
            fc_cur = fc_nxt


def test_pilot02_bent_pipe_two_step_stateless(tmp_path: Path) -> None:
    p2_dir = CACHE_MAIN / "trials" / "pilot_02_bent_pipe"
    spec = json.loads((p2_dir / "spec.json").read_text(encoding="utf-8"))
    fc0 = tmp_path / "pipe_0.FCStd"
    fc1 = tmp_path / "pipe_1.FCStd"
    fc2 = tmp_path / "pipe_2.FCStd"

    r0 = compile_ir_file(p2_dir / "bent_pipe_full.ir.json", fc0, freecadcmd=COMMAND)
    assert r0["ok"] and r0["parametric_mode"] == "bent_pipe", r0
    assert math.isclose(r0["baseline"]["volume_m3"], spec["edit_sequence"][0]["volume_m3"], rel_tol=1e-5)

    e1 = l4_edit_parameter(fc0, "sk_path.arc_radius", 0.075, expected_before_m=0.060, output_fcstd=fc1, freecadcmd=COMMAND)
    assert e1["ok"] and e1["saved_reloaded"], json.dumps(e1, ensure_ascii=False)
    assert math.isclose(e1["volume_after_m3"], spec["edit_sequence"][1]["volume_m3"], rel_tol=1e-5)

    e2 = l4_edit_parameter(fc1, "sk_section.diameter", 0.024, expected_before_m=0.020, output_fcstd=fc2, freecadcmd=COMMAND)
    assert e2["ok"] and e2["saved_reloaded"], json.dumps(e2, ensure_ascii=False)
    assert e2["initial_target_file_sha256"] == e1["post_edit_target_file_sha256"]
    assert math.isclose(e2["volume_after_m3"], spec["edit_sequence"][2]["volume_m3"], rel_tol=1e-5)


def test_pilot03_adjustable_asm_distance_mate_no_flip(tmp_path: Path) -> None:
    p3_dir = CACHE_MAIN / "trials" / "pilot_03_adjustable_asm"
    spec = json.loads((p3_dir / "spec.json").read_text(encoding="utf-8"))
    fc0 = tmp_path / "asm_0.FCStd"
    fc1 = tmp_path / "asm_1.FCStd"
    fc2 = tmp_path / "asm_2.FCStd"

    r0 = compile_ir_file(p3_dir / "assemblies" / "adjustable_slider.ir.json", fc0, package_root=p3_dir, freecadcmd=COMMAND)
    assert r0["ok"] and r0["parametric_mode"] == "assembly", r0
    assert math.isclose(r0["baseline"]["volume_m3"], spec["edit_sequence"][0]["total_volume_m3"], rel_tol=1e-6)

    e1 = l4_edit_parameter(fc0, "mate_dist_x.value", 0.025, expected_before_m=0.010, output_fcstd=fc1, freecadcmd=COMMAND)
    assert e1["ok"] and e1["saved_reloaded"], json.dumps(e1, ensure_ascii=False)
    assert math.isclose(e1["component_origins_m"]["slider_block_1"][0], 0.025, abs_tol=1e-6)
    assert math.isclose(e1["baseline"]["center_of_mass_m"][0], spec["edit_sequence"][1]["cg_m"][0], abs_tol=1e-6)
    assert e1["interference_volume_m3"] < 1e-12

    e2 = l4_edit_parameter(fc1, "mate_dist_x.value", 0.005, expected_before_m=0.025, output_fcstd=fc2, freecadcmd=COMMAND)
    assert e2["ok"] and e2["saved_reloaded"], json.dumps(e2, ensure_ascii=False)
    assert e2["initial_target_file_sha256"] == e1["post_edit_target_file_sha256"]
    assert math.isclose(e2["component_origins_m"]["slider_block_1"][0], 0.005, abs_tol=1e-6)
    assert math.isclose(e2["baseline"]["center_of_mass_m"][0], spec["edit_sequence"][2]["cg_m"][0], abs_tol=1e-6)
    assert e2["interference_volume_m3"] < 1e-12


def test_mvp10_parametric_l4_suite(tmp_path: Path) -> None:
    """Exercise all 9 non-GAP MVP-10 tasks end-to-end (compile -> L4 step1 -> stateless step2)."""
    reg_path = CACHE_MAIN / "trials" / "mvp_10_tasks" / "registry.json"
    reg = json.loads(reg_path.read_text(encoding="utf-8"))
    param_map = {
        "mvp_01_flanged_shaft": ("n3.distance", "n4.radius"),
        "mvp_02_bolt_circle_flange": ("pad_1.depth", "cpat_3.count"),
        "mvp_03_creo_hole_plate": ("n2.depth", "n4.radius"),
        "mvp_04_shelled_rib_bracket": ("shell_2.thickness", "rib_3.thickness"),
        "mvp_05_diag_rib_bracket": ("rib_diag.thickness", "pad_l.depth"),
        "mvp_06_drafted_housing": ("draft_1.angle", "shell_1.thickness"),
        "mvp_07_slotted_mount": ("pad_base.depth", "sk_slot.width"),
        "mvp_09_surface_offset_assoc": ("sf_off.distance", "sk_sf.width"),
        "mvp_10_sw_multi_mate_asm": ("mate_distance_3.value", "mate_distance_3.value"),
    }
    for task in reg["tasks"]:
        tid = task["task_id"]
        if tid == "mvp_08_sheet_metal_flange":
            continue
        p1_key, p2_key = param_map[tid]
        fx_path = CACHE_MAIN / task["fixture"]
        pkg_root = fx_path.parents[1] if tid == "mvp_10_sw_multi_mate_asm" else None
        fc0 = tmp_path / f"{tid}_0.FCStd"
        fc1 = tmp_path / f"{tid}_1.FCStd"
        fc2 = tmp_path / f"{tid}_2.FCStd"

        r0 = compile_ir_file(fx_path, fc0, package_root=pkg_root, freecadcmd=COMMAND)
        assert r0["ok"], f"{tid} compile failed: {r0}"
        major = int(str(r0.get("freecad_version", "0")).split(".")[0])
        if tid == "mvp_03_creo_hole_plate" and major < 26:
            # FreeCAD 1.1.4 DressUp TNP bug throws Invalid edge link when pad depth changes under fillet
            continue

        s1, s2 = task["steps"]
        e1 = l4_edit_parameter(fc0, p1_key, s1["requested_value"], expected_before_m=s1["expected_before"], output_fcstd=fc1, freecadcmd=COMMAND)
        assert e1["ok"] and e1["saved_reloaded"], f"{tid} s1 failed: {e1}"
        e2 = l4_edit_parameter(fc1, p2_key, s2["requested_value"], expected_before_m=s2["expected_before"], output_fcstd=fc2, freecadcmd=COMMAND)
        assert e2["ok"] and e2["saved_reloaded"], f"{tid} s2 failed: {e2}"
        assert e2["initial_target_file_sha256"] == e1["post_edit_target_file_sha256"]

        for label, res, exp in (("s1", e1, s1["expected_metrics"]), ("s2", e2, s2["expected_metrics"])):
            if "volume_m3" in exp:
                assert math.isclose(res["baseline"]["volume_m3"], exp["volume_m3"], rel_tol=1e-5), f"{tid} {label} vol: {res['baseline']['volume_m3']} vs {exp['volume_m3']}"
            if "offset_surface_area_m2" in exp:
                assert res["baseline"].get("open_sheet") is True
                assert math.isclose(res["baseline"]["surface_area_m2"], exp["offset_surface_area_m2"], rel_tol=1e-5), f"{tid} {label} area"
                assert math.isclose(res["baseline"]["tight_bbox_m"]["min"][2], exp["offset_z_m"], abs_tol=1e-6), f"{tid} {label} z"
            if "spacer_origin_z_m" in exp:
                assert math.isclose(res["component_origins_m"]["spacer_1"][2], exp["spacer_origin_z_m"], abs_tol=1e-6), f"{tid} {label} spacer z"
                assert res["interference_volume_m3"] < 1e-12
