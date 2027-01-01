"""Native FreeCAD regression tests for Mars Rover (12/31) and Nail Clipper (12/30) feedback."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

from freecad_mcp.crosscad.compiler import compile_ir_graph
from freecad_mcp.tools import (
    assemble_parts,
    build_parametric_part,
    export_model,
    fillet_chamfer,
    helix,
    measure_body,
    mirror,
    sweep_or_shell,
)

ENV_CMD = os.environ.get("FREECAD_TEST_COMMAND")
if ENV_CMD:
    COMMAND: list[str] = json.loads(ENV_CMD)
else:
    pytest.skip("FREECAD_TEST_COMMAND not set", allow_module_level=True)


def test_ir_concentric_ring_extrude_exact_area(tmp_path: Path) -> None:
    """P0-1: concentric Ø15.7 / Ø12.7 x 100 mm must subtract inner circle, never add."""
    graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_ring",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0157},
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.0127},
                ],
            },
            {
                "id": "pad_ring",
                "type": "extrude",
                "sketch": "sk_ring",
                "operation": "boss",
                "end": "blind",
                "depth": 0.1,
            },
        ],
    }
    res = compile_ir_graph(graph, tmp_path / "p01_ring.FCStd", freecadcmd=COMMAND)
    assert res["ok"], res
    exp_vol_m3 = math.pi * (0.00785 ** 2 - 0.00635 ** 2) * 0.1
    assert math.isclose(res["baseline"]["volume_m3"], exp_vol_m3, rel_tol=1e-5), res["baseline"]


def test_ir_revolve_near_360_and_new_nodes_helix_sweep_mirror_pattern(tmp_path: Path) -> None:
    """P0-2 & P2-8: near-360 revolve snap + IR helix/sweep/mirror/linear_pattern/surface_offset."""
    # 1. Near-360 revolve (359.99999999 deg)
    rev_graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_rev",
                "type": "sketch",
                "ref": {"datum": "top", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
                "profile": [{"kind": "rectangle", "cx": 0.015, "cy": 0.01, "width": 0.01, "height": 0.02}],
            },
            {
                "id": "rev_1",
                "type": "revolve",
                "sketch": "sk_rev",
                "operation": "boss",
                "axis": {"x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.02},
                "angle": math.radians(359.99999999),
            },
        ],
    }
    r_rev = compile_ir_graph(rev_graph, tmp_path / "near360.FCStd", freecadcmd=COMMAND)
    assert r_rev["ok"], r_rev
    exp_rev = math.pi * (0.02 ** 2 - 0.01 ** 2) * 0.02
    assert math.isclose(r_rev["baseline"]["volume_m3"], exp_rev, rel_tol=1e-5)

    # 2. Concentric ring sweep + linear_pattern + mirror
    sw_graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_path",
                "type": "sketch",
                "ref": {"datum": "top", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
                "profile": [
                    {"kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.0, "y2": 0.02},
                    {"kind": "line", "x1": 0.0, "y1": 0.02, "x2": 0.0, "y2": 0.04},
                ],
            },
            {
                "id": "sk_prof",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.012},
                    {"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.008},
                ],
            },
            {"id": "sw_pipe", "type": "sweep", "sketch": "sk_prof", "path": "sk_path"},
        ],
    }
    r_sw = compile_ir_graph(sw_graph, tmp_path / "ir_sweep.FCStd", freecadcmd=COMMAND)
    assert r_sw["ok"], r_sw
    exp_sw = math.pi * (0.006 ** 2 - 0.004 ** 2) * 0.04
    assert math.isclose(r_sw["baseline"]["volume_m3"], exp_sw, rel_tol=1e-4)

    # 3. Mirror + linear_pattern cut
    mp_graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {"id": "base", "type": "box", "width": 0.1, "depth": 0.06, "height": 0.01},
            {
                "id": "sk_h",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": -0.02, "cy": 0.015, "diameter": 0.006}],
            },
            {"id": "h1", "type": "extrude", "sketch": "sk_h", "operation": "cut", "end": "through_all"},
            {"id": "pat", "type": "linear_pattern", "feature": "h1", "direction": [1.0, 0.0, 0.0], "spacing": 0.02, "count": 3},
            {"id": "mir", "type": "mirror", "features": ["pat"], "plane": {"datum": "top", "offset": 0.0}},
        ],
    }
    r_mp = compile_ir_graph(mp_graph, tmp_path / "ir_mir_pat.FCStd", freecadcmd=COMMAND)
    assert r_mp["ok"], r_mp
    exp_mp = 0.1 * 0.06 * 0.01 - 6.0 * math.pi * 0.003 ** 2 * 0.01
    assert math.isclose(r_mp["baseline"]["volume_m3"], exp_mp, rel_tol=1e-5)

    # 4. Helix + circular sweep (canonical Layer 1 sketch-backed helix)
    hx_graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_hx",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.03}],
            },
            {"id": "hx1", "type": "helix", "sketch": "sk_hx", "pitch": 0.01, "height": 0.02},
            {
                "id": "sk_c",
                "type": "sketch",
                "ref": {"datum": "top", "offset": 0.0},
                "frame": {"origin": [0.015, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 0.0, 1.0]},
                "profile": [{"kind": "circle", "cx": 0.0, "cy": 0.0, "diameter": 0.004}],
            },
            {"id": "sw_hx", "type": "sweep", "sketch": "sk_c", "path": "hx1"},
        ],
    }
    r_hx = compile_ir_graph(hx_graph, tmp_path / "ir_helix_sweep.FCStd", freecadcmd=COMMAND)
    assert r_hx["ok"], r_hx
    assert r_hx["baseline"]["volume_m3"] > 0.0


def test_critical_fillet_diagnostic_and_backoff(tmp_path: Path) -> None:
    """P0-3 (Nail Clipper P05): Ø8 x 1.2 mm with R=1.2 fillet -> diagnostic or backoff."""
    fc_path = tmp_path / "disc.FCStd"
    r0 = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "SkDisc", "primitives": [{"type": "circle", "diameter": 8.0}]},
            {"op": "pad", "sketch": "SkDisc", "length_mm": 1.2, "name": "PadDisc"},
        ],
        freecadcmd=COMMAND,
    )
    assert r0["ok"], r0

    # Without backoff: returns structured CRITICAL_RADIUS_BOUNDARY diagnostic
    r_fail = fillet_chamfer(
        fc_path,
        "fillet",
        [[0.0, 4.0, 1.2]],
        1.2,
        edge_kind="circle",
        output_fcstd=tmp_path / "disc_fail.FCStd",
        allow_critical_radius_backoff=False,
        freecadcmd=COMMAND,
    )
    assert r_fail["ok"] is False
    diags = r_fail.get("fillet_diagnostics", {})
    assert diags, f"Expected fillet_diagnostics in {r_fail}"
    first_diag = next(iter(diags.values()))
    assert first_diag["likely_cause"] == "CRITICAL_RADIUS_BOUNDARY"

    # With backoff: succeeds and discloses effective_radius_mm
    r_ok = fillet_chamfer(
        fc_path,
        "fillet",
        [[0.0, 4.0, 1.2]],
        1.2,
        edge_kind="circle",
        output_fcstd=tmp_path / "disc_ok.FCStd",
        allow_critical_radius_backoff=True,
        freecadcmd=COMMAND,
    )
    assert r_ok["ok"], r_ok
    assert r_ok["steps"][0]["backoff_applied"] is True
    assert r_ok["steps"][0]["effective_radius_mm"] < 1.2


def test_body_tip_advancement_mirror_bspline_and_export(tmp_path: Path) -> None:
    """P1-4, P1-5, P1-6: type alias, bspline, arc, mirror advancing body.Tip before Pocket, export."""
    fc_path = tmp_path / "clip.FCStd"
    res = build_parametric_part(
        fc_path,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "SkBase", "primitives": [{"type": "rectangle", "cx": 0, "cy": 0, "width": 40, "height": 20}]},
            {"op": "pad", "sketch": "SkBase", "length_mm": 6, "name": "PadBase"},
            {"op": "create_sketch", "name": "SkBoss", "plane": "XY_Plane", "offset_mm": 6, "primitives": [{"type": "circle", "cx": 10, "cy": 0, "diameter": 6}]},
            {"op": "pad", "sketch": "SkBoss", "length_mm": 5, "name": "PadBoss"},
            {"op": "mirror", "features": ["PadBoss"], "plane": "YZ_Plane", "name": "MirBoss"},
            {"op": "create_sketch", "name": "SkCut", "plane": "XY_Plane", "offset_mm": 11, "primitives": [{"type": "circle", "cx": -10, "cy": 0, "diameter": 3}]},
            {"op": "pocket", "sketch": "SkCut", "mode": "through_all", "reversed": False, "name": "PktMir"},
        ],
        freecadcmd=COMMAND,
    )
    assert res["ok"], res
    assert res["metrics"]["body_tip"] == "PktMir"
    # Base 40x20x6 + 2 bosses (pi*3^2*5) - 1 through hole (pi*1.5^2*11)
    exp_vol = 40 * 20 * 6 + 2 * math.pi * 9 * 5 - math.pi * 2.25 * 11
    assert math.isclose(res["metrics"]["volume_mm3"], exp_vol, rel_tol=1e-4), res["metrics"]
    assert "face_type_census" in res["metrics"]
    assert res["metrics"]["face_type_census"]["Cylinder"] >= 3

    # Export STEP
    step_out = tmp_path / "clip.step"
    exp = export_model(fc_path, step_out, fmt="step", freecadcmd=COMMAND)
    assert exp["ok"] and step_out.is_file() and step_out.stat().st_size > 100

    # Sketch with bspline + arc primitives
    sp_res = build_parametric_part(
        tmp_path / "bspline.FCStd",
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "SkSp", "primitives": [
                {"kind": "bspline", "points": [[0, 0], [10, 5], [20, 0]], "closed": False},
                {"kind": "line", "x1": 20, "y1": 0, "x2": 0, "y2": 0},
            ]},
            {"op": "pad", "sketch": "SkSp", "length_mm": 4, "name": "PadSp"},
        ],
        freecadcmd=COMMAND,
    )
    assert sp_res["ok"] and sp_res["metrics"]["volume_mm3"] > 0.0


def test_helix_sweep_and_transform13_assembly_measure(tmp_path: Path) -> None:
    """P1-6 & P1-7: standalone helix + sweep + transform_13 assembly + Compound COM & census."""
    hx_fc = tmp_path / "hx.FCStd"
    r_hx = helix(hx_fc, 8.0, 16.0, 12.0, start_angle_deg=45.0, name="MyHelix", freecadcmd=COMMAND)
    assert r_hx["ok"], r_hx

    p_a = tmp_path / "part_a.FCStd"
    r_a = build_parametric_part(
        p_a,
        [
            {"op": "create_body", "name": "Body"},
            {"op": "create_sketch", "name": "Sk", "primitives": [{"kind": "rectangle", "width": 10, "height": 10}]},
            {"op": "pad", "sketch": "Sk", "length_mm": 10, "name": "Pad"},
        ],
        freecadcmd=COMMAND,
    )
    assert r_a["ok"], r_a

    # Assemble 2 copies with 13-value homogeneous transform + mate metadata
    asm_fc = tmp_path / "asm13.FCStd"
    t13_shifted = [1, 0, 0, 0, 1, 0, 0, 0, 1, 30, 0, 0, 1]
    t13_origin = [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]
    r_asm = assemble_parts(
        asm_fc,
        [
            {"name": "BlockA", "fcstd_path": str(p_a), "transform_13": t13_origin},
            {"name": "BlockB", "fcstd_path": str(p_a), "transform_13": t13_shifted},
        ],
        mates=[{"id": "m1", "mate_type": "distance", "value_mm": 20.0}],
        freecadcmd=COMMAND,
    )
    assert r_asm["ok"] and r_asm["clash_free"] is True, r_asm
    assert r_asm["mate_count"] == 1
    assert math.isclose(r_asm["center_of_mass_mm"][0], 15.0, abs_tol=1e-4)
    assert r_asm["face_type_census"]["Plane"] == 12
    assert math.isclose(r_asm["tight_bbox_mm"]["dx"], 40.0, abs_tol=1e-3)

    # Measure Part::Feature directly (non-Body)
    m_res = measure_body(asm_fc, body="BlockB", freecadcmd=COMMAND)
    assert m_res["ok"] and math.isclose(m_res["metrics"]["volume_mm3"], 1000.0, rel_tol=1e-4)


def test_assoc_sweep_negative_normal_offset_roundtrip(tmp_path: Path) -> None:
    """v2.0 §7.5 P0-1: negative normal_offset must preserve its sign on export round-trip."""
    from freecad_mcp.crosscad.exporter import export_fcstd_to_ir

    base_ir = Path(__file__).resolve().parents[1] / ".crosscad_cache" / "CrossCAD-IR-main" / "handoff" / "freecad" / "freecad_assoc_curved_bracket_v14" / "model.ir.json"
    if not base_ir.is_file():
        pytest.skip("CrossCAD-IR-main cache not present")
    graph = json.loads(base_ir.read_text(encoding="utf-8"))
    for node in graph["nodes"]:
        if isinstance(node, dict) and node.get("type") == "sketch":
            att = (node.get("ref") or {}).get("attach") or {}
            if att.get("kind") == "point_on_curve":
                orig_off = float(att["normal_offset"])
                assert orig_off > 0.0
                neg_off = -orig_off
                att["normal_offset"] = neg_off
                # Move sketch origin to inward radial offset (65mm - orig_off)
                ox, oy, oz = node["frame"]["origin"]
                r = math.hypot(ox, oy)
                ux, uy = ox / r, oy / r
                node["frame"]["origin"] = [ox - 2.0 * orig_off * ux, oy - 2.0 * orig_off * uy, oz]
                # Point extrude outward (opposite direction) to cut through curved bracket wall
                break
    for node in graph["nodes"]:
        if isinstance(node, dict) and node.get("type") == "extrude" and node.get("operation") == "cut":
            node["reversed"] = not bool(node.get("reversed", False))

    fc_out = tmp_path / "neg_offset.FCStd"
    res = compile_ir_graph(graph, fc_out, freecadcmd=COMMAND)
    assert res["ok"], res
    assert res["output_kind"] == "solid"
    assert res["transfer_tier"] == "feature"
    assert res["writable_parameters"]

    exp = export_fcstd_to_ir(fc_out, freecadcmd=COMMAND)
    assert exp["ok"], exp
    hole_sk = next(
        n for n in exp["ir"]["nodes"]
        if isinstance(n, dict) and ((n.get("ref") or {}).get("attach") or {}).get("kind") == "point_on_curve"
    )
    exported_off = hole_sk["ref"]["attach"]["normal_offset"]
    assert exported_off < 0.0, f"Expected negative normal_offset, got {exported_off}"
    assert math.isclose(exported_off, neg_off, abs_tol=1e-5)


def test_surface_offset_reversed_sign_and_compile_disclosure(tmp_path: Path) -> None:
    """v2.0 §7.5 P0-2 & P0-4: surface_offset reversed sign + output_kind/transfer_tier/writable_parameters."""
    def _mk_off(rev: bool) -> dict:
        return {
            "schema_version": "crosscad-ir/1.3",
            "profile_version": "1.3.0",
            "units": "meters",
            "extrude_direction_basis": "sketch_frame",
            "nodes": [
                {
                    "id": "sk_sf",
                    "type": "sketch",
                    "ref": {"datum": "front", "offset": 0.0},
                    "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                    "profile": [{"kind": "rectangle", "cx": 0.0, "cy": 0.0, "width": 0.04, "height": 0.04}],
                },
                {"id": "sf_1", "type": "surface_planar", "sketch": "sk_sf"},
                {"id": "sf_off", "type": "surface_offset", "surface": "sf_1", "distance": 0.005, "closed": False, "reversed": rev},
            ],
        }

    r_pos = compile_ir_graph(_mk_off(False), tmp_path / "off_pos.FCStd", freecadcmd=COMMAND)
    r_neg = compile_ir_graph(_mk_off(True), tmp_path / "off_neg.FCStd", freecadcmd=COMMAND)
    assert r_pos["ok"] and r_neg["ok"], (r_pos, r_neg)
    assert r_pos["output_kind"] == "open_sheet"
    assert r_pos["transfer_tier"] == "feature"
    assert "sf_off.distance" in r_pos["writable_parameters"]
    assert math.isclose(r_pos["baseline"]["tight_bbox_m"]["min"][2], 0.005, abs_tol=1e-6)
    assert math.isclose(r_neg["baseline"]["tight_bbox_m"]["min"][2], -0.005, abs_tol=1e-6)

    # Verify brep fallback honestly discloses transfer_tier="brep" and empty writable_parameters
    brep_graph = {
        "schema_version": "crosscad-ir/1.3",
        "profile_version": "1.3.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [{"id": "b1", "type": "box", "width": 0.02, "depth": 0.02, "height": 0.01}],
    }
    r_brep = compile_ir_graph(brep_graph, tmp_path / "brep_box.FCStd", freecadcmd=COMMAND)
    assert r_brep["ok"], r_brep
    assert r_brep["output_kind"] == "solid"
    assert r_brep["parametric_mode"] == "brep"
    assert r_brep["transfer_tier"] == "brep"
    assert r_brep["writable_parameters"] == []


def test_phase65_open_sheet_pilot_l3_and_l4(tmp_path: Path) -> None:
    """Phase 6.5: S01/S02a/S02b/S03/S06a/S06b open-sheet L3 reload + L4 stateless edits."""
    from freecad_mcp.crosscad.baseline import compare_against_baseline
    from freecad_mcp.crosscad.l4_edit import l4_edit_parameter

    cases_dir = (
        Path(__file__).resolve().parents[1]
        / ".crosscad_cache"
        / "CrossCAD-IR-main"
        / "trials"
        / "surface_open_sheet_pilot"
        / "cases"
    )
    if not cases_dir.is_dir():
        pytest.skip("CrossCAD-IR-main open-sheet pilot fixtures not present")

    slugs = [
        "s01_planar_sheet",
        "s02a_offset_pos5",
        "s02b_offset_neg5",
        "s03_open_extrude_sheet",
        "s06a_knit_two_sheets_zero_gap",
        "s06b_knit_gap_0p02_fail_closed",
    ]
    fcstd_paths: dict[str, Path] = {}
    for slug in slugs:
        ir_doc = json.loads((cases_dir / f"{slug}.ir.json").read_text(encoding="utf-8"))
        expected = json.loads((cases_dir / f"{slug}.baseline.json").read_text(encoding="utf-8"))
        fc_path = tmp_path / f"{slug}.FCStd"
        res = compile_ir_graph(ir_doc, fc_path, freecadcmd=COMMAND)
        assert res["ok"], f"{slug}: {res}"
        assert res["verify_mode"] == "final_reload"
        assert res["output_kind"] == "open_sheet", f"{slug}: {res}"
        assert res["open_sheet_metrics"]["solid_count"] == 0
        assert res["baseline"]["area_centroid_m"] == res["baseline"]["center_of_mass_m"]
        cmp_res = compare_against_baseline(expected, res["baseline"], output_kind="open_sheet")
        assert cmp_res["verdict"] == "PASS_CORE_STRICT", f"{slug}: {cmp_res} | actual={res['baseline']}"
        if slug == "s06b_knit_gap_0p02_fail_closed":
            codes = {n.get("code") for n in res["metadata_notes"]}
            assert "GAP_EXT_PRECONDITION_FAILED" in codes, res["metadata_notes"]
            assert res["open_sheet_metrics"]["boundary_loops"] == 2
            assert res["open_sheet_metrics"]["connected_components"] == 2
        if slug == "s06a_knit_two_sheets_zero_gap":
            assert res["open_sheet_metrics"]["boundary_loops"] == 1
            assert res["open_sheet_metrics"]["connected_components"] == 1
        fcstd_paths[slug] = fc_path

    # L4 stateless edits (6/6)
    e_s01 = l4_edit_parameter(
        fcstd_paths["s01_planar_sheet"],
        "sk_rect.profile[0].width",
        0.06,
        expected_before_m=0.04,
        output_fcstd=tmp_path / "s01_step1.FCStd",
        freecadcmd=COMMAND,
    )
    assert e_s01["ok"] and e_s01["saved_reloaded"] and e_s01["previous_file_preserved"], e_s01
    assert math.isclose(e_s01["baseline"]["surface_area_m2"], 0.0012, rel_tol=1e-6)

    for slug, exp_shift in (("s02a_offset_pos5", 0.012), ("s02b_offset_neg5", -0.012)):
        s1_fc = tmp_path / f"{slug}_step1.FCStd"
        e1 = l4_edit_parameter(
            fcstd_paths[slug],
            "sf_off.distance",
            0.012,
            expected_before_m=0.005,
            output_fcstd=s1_fc,
            freecadcmd=COMMAND,
        )
        assert e1["ok"] and e1["saved_reloaded"] and e1["previous_file_preserved"], (slug, e1)
        assert math.isclose(e1["baseline"]["signed_shift_m"], exp_shift, abs_tol=1e-6), (slug, e1["baseline"])

        e2 = l4_edit_parameter(
            s1_fc,
            "sk_rect.profile[0].width",
            0.06,
            expected_before_m=0.04,
            output_fcstd=tmp_path / f"{slug}_step2.FCStd",
            freecadcmd=COMMAND,
        )
        assert e2["ok"] and e2["saved_reloaded"] and e2["previous_file_preserved"], (slug, e2)
        assert math.isclose(e2["baseline"]["surface_area_m2"], 0.0012, rel_tol=1e-6), (slug, e2["baseline"])
        assert math.isclose(e2["baseline"]["signed_shift_m"], exp_shift, abs_tol=1e-6), (slug, e2["baseline"])

    e_s03 = l4_edit_parameter(
        fcstd_paths["s03_open_extrude_sheet"],
        "sf_ext.depth",
        0.03,
        expected_before_m=0.02,
        output_fcstd=tmp_path / "s03_step1.FCStd",
        freecadcmd=COMMAND,
    )
    assert e_s03["ok"] and e_s03["saved_reloaded"] and e_s03["previous_file_preserved"], e_s03
    assert math.isclose(e_s03["baseline"]["surface_area_m2"], 0.0012, rel_tol=1e-6)


def test_multisolid_disjoint_compound_reload_and_baseline_metrics(tmp_path: Path) -> None:
    """v0.4.2 (Issue #119): multi-solid disjoint Part.Compound must aggregate COM & inertia safely."""
    from freecad_mcp.crosscad.baseline import compare_against_baseline

    graph = {
        "schema_version": "crosscad-ir/1.4",
        "profile_version": "1.4.0",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk_left",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": -0.025, "cy": 0.0, "width": 0.02, "height": 0.01}],
            },
            {
                "id": "pad_left",
                "type": "extrude",
                "sketch": "sk_left",
                "operation": "boss",
                "end": "blind",
                "depth": 0.01,
                "merge_result": True,
            },
            {
                "id": "sk_right",
                "type": "sketch",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {"origin": [0.0, 0.0, 0.0], "xdir": [1.0, 0.0, 0.0], "ydir": [0.0, 1.0, 0.0]},
                "profile": [{"kind": "rectangle", "cx": 0.025, "cy": 0.0, "width": 0.02, "height": 0.01}],
            },
            {
                "id": "pad_right",
                "type": "extrude",
                "sketch": "sk_right",
                "operation": "boss",
                "end": "blind",
                "depth": 0.01,
                "merge_result": True,
            },
        ],
    }
    fc_path = tmp_path / "disjoint_islands.FCStd"
    res = compile_ir_graph(graph, fc_path, freecadcmd=COMMAND)
    assert res["ok"], res
    assert res["verify_mode"] == "final_reload"
    assert res["output_kind"] == "solid"
    assert res["local_features"]["body_count"] == 2

    a, b, c = 0.02, 0.01, 0.01
    m_each = a * b * c * 1000.0
    d = 0.025
    ixx = 2.0 * m_each * (b * b + c * c) / 12.0
    iyy = 2.0 * (m_each * (a * a + c * c) / 12.0 + m_each * d * d)
    izz = 2.0 * (m_each * (a * a + b * b) / 12.0 + m_each * d * d)
    expected = {
        "units": "meters",
        "density_kg_m3": 1000.0,
        "volume_m3": 2.0 * a * b * c,
        "surface_area_m2": 2.0 * 2.0 * (a * b + a * c + b * c),
        "center_of_mass_m": [0.0, 0.0, 0.005],
        "tight_bbox_m": {"min": [-0.035, -0.005, 0.0], "max": [0.035, 0.005, 0.01]},
        "bbox_is_conservative": False,
        "inertia_com_kg_m2": {
            "Ixx": ixx,
            "Iyy": iyy,
            "Izz": izz,
            "Ixy": 0.0,
            "Ixz": 0.0,
            "Iyz": 0.0,
            "inertia_product_sign": "physics",
        },
    }
    cmp_res = compare_against_baseline(expected, res["baseline"])
    assert cmp_res["verdict"] == "PASS_CORE_STRICT", (cmp_res, res["baseline"])

    # Also verify measure_body (_modeling_worker.py) aggregates multi-solid Part.Compound safely
    m_res = measure_body(fc_path, body="Body", freecadcmd=COMMAND)
    assert m_res["ok"], m_res
    assert m_res["metrics"]["topology"]["solids"] == 2
    assert math.isclose(m_res["metrics"]["volume_mm3"], 4000.0, rel_tol=1e-6)
    assert math.isclose(m_res["metrics"]["center_of_mass_mm"][0], 0.0, abs_tol=1e-6)
    assert math.isclose(m_res["metrics"]["center_of_mass_mm"][2], 5.0, abs_tol=1e-6)
    assert math.isclose(m_res["metrics"]["inertia_com_kg_m2"]["Izz"], izz, rel_tol=1e-6)
