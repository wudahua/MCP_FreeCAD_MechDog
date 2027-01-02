"""Offline tests for v0.6.7 crosscad-ir@v1.4.6 package verify & 6-DOF gates."""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import crosscad_ir as cx

from freecad_mcp import server
from freecad_mcp.crosscad import (
    audit_crosscad_assembly_dof,
    build_verified_part_package,
    compiler as compiler_mod,
    package_gate,
    verify_crosscad_package,
)
from freecad_mcp.server_state import ServerState


def _is_error_response(res: Any) -> bool:
    return bool(getattr(res, "isError", getattr(res, "is_error", False)))


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _hybrid_part_ir() -> dict[str, Any]:
    return {
        "schema_version": "crosscad-ir/1.4",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "sk1",
                "type": "sketch",
                "sketch_mode": "hybrid",
                "ref": {"datum": "front", "offset": 0.0},
                "frame": {
                    "origin": [0.0, 0.0, 0.0],
                    "xdir": [1.0, 0.0, 0.0],
                    "ydir": [0.0, 1.0, 0.0],
                },
                "profile": [
                    {"eid": "e1", "kind": "line", "x1": 0.0, "y1": 0.0, "x2": 0.04, "y2": 0.0},
                    {"eid": "e2", "kind": "line", "x1": 0.04, "y1": 0.0, "x2": 0.04, "y2": 0.02},
                    {"eid": "e3", "kind": "line", "x1": 0.04, "y1": 0.02, "x2": 0.0, "y2": 0.02},
                    {"eid": "e4", "kind": "line", "x1": 0.0, "y1": 0.02, "x2": 0.0, "y2": 0.0},
                ],
                "constraints": [
                    {"id": "c1", "type": "horizontal", "refs": [{"eid": "e1"}]},
                    {"id": "c2", "type": "vertical", "refs": [{"eid": "e2"}]},
                    {"id": "c3", "type": "horizontal", "refs": [{"eid": "e3"}]},
                    {"id": "c4", "type": "vertical", "refs": [{"eid": "e4"}]},
                    {"id": "c5", "type": "coincident", "refs": [{"eid": "e1", "point": "end"}, {"eid": "e2", "point": "start"}]},
                    {"id": "c6", "type": "coincident", "refs": [{"eid": "e2", "point": "end"}, {"eid": "e3", "point": "start"}]},
                    {"id": "c7", "type": "coincident", "refs": [{"eid": "e3", "point": "end"}, {"eid": "e4", "point": "start"}]},
                    {"id": "c8", "type": "coincident", "refs": [{"eid": "e4", "point": "end"}, {"eid": "e1", "point": "start"}]},
                ],
                "dimensions": [
                    {"id": "d1", "type": "length", "refs": [{"eid": "e1"}], "value": 0.04},
                    {"id": "d2", "type": "length", "refs": [{"eid": "e2"}], "value": 0.02},
                ],
                "intent_summary": {
                    "source_is_fully_defined": True,
                    "source_constraint_count": 8,
                    "source_dimension_count": 2,
                    "exported_constraint_count": 8,
                    "exported_dimension_count": 2,
                    "dropped_external_relations": 0,
                    "dropped_drift_constraints": 0,
                    "dropped_drift_dimensions": 0,
                },
            },
            {
                "id": "pad1",
                "type": "extrude",
                "sketch": "sk1",
                "operation": "boss",
                "end": "blind",
                "depth": 0.01,
                "reversed": False,
                "merge_result": True,
            },
        ],
    }


def _simple_part_baseline() -> dict[str, Any]:
    return {
        "units": "SI",
        "density_kg_m3": 1000.0,
        "volume_m3": 0.04 * 0.02 * 0.01,
        "surface_area_m2": 2 * (0.04 * 0.02 + 0.04 * 0.01 + 0.02 * 0.01),
        "tight_bbox_m": {"min": [0.0, 0.0, 0.0], "max": [0.04, 0.02, 0.01]},
    }


def _write_two_box_assembly_package(root: Path, *, offset_gap_m: float = 0.0) -> Path:
    parts_dir = root / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)
    base_ir = {
        "schema_version": "crosscad-ir/1.4",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "b1",
                "type": "box",
                "ref": {"datum": "front", "offset": 0.0},
                "width": 0.04,
                "depth": 0.04,
                "height": 0.01,
            },
            {
                "id": "h1",
                "type": "hole",
                "on": {"datum": "front", "offset": 0.01},
                "center": [0.0, 0.0],
                "diameter": 0.01,
                "through": True,
            },
        ],
    }
    pin_ir = {
        "schema_version": "crosscad-ir/1.4",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "b1",
                "type": "box",
                "ref": {"datum": "front", "offset": 0.0},
                "width": 0.02,
                "depth": 0.02,
                "height": 0.01,
            },
            {
                "id": "h1",
                "type": "hole",
                "on": {"datum": "front", "offset": 0.01},
                "center": [0.0, 0.0],
                "diameter": 0.01,
                "through": True,
            },
        ],
    }
    (parts_dir / "base.ir.json").write_text(json.dumps(base_ir, indent=2) + "\n", encoding="utf-8")
    (parts_dir / "plate.ir.json").write_text(json.dumps(pin_ir, indent=2) + "\n", encoding="utf-8")

    base_bl = {
        "units": "SI",
        "volume_m3": 0.04 * 0.04 * 0.01,
        "tight_bbox_m": {"min": [-0.02, -0.02, 0.0], "max": [0.02, 0.02, 0.01]},
    }
    plate_bl = {
        "units": "SI",
        "volume_m3": 0.02 * 0.02 * 0.01,
        "tight_bbox_m": {"min": [-0.01, -0.01, 0.0], "max": [0.01, 0.01, 0.01]},
    }
    (parts_dir / "base.baseline.json").write_text(json.dumps(base_bl, indent=2) + "\n", encoding="utf-8")
    (parts_dir / "plate.baseline.json").write_text(json.dumps(plate_bl, indent=2) + "\n", encoding="utf-8")

    asm_ir = {
        "schema_version": "crosscad-ir/1.4",
        "document_type": "assembly",
        "units": "meters",
        "extrude_direction_basis": "sketch_frame",
        "nodes": [
            {
                "id": "base_1",
                "type": "component",
                "source": {"path": "parts/base.ir.json", "sha256": _sha256(parts_dir / "base.ir.json")},
                "transform": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                "fixed": True,
            },
            {
                "id": "plate_1",
                "type": "component",
                "source": {"path": "parts/plate.ir.json", "sha256": _sha256(parts_dir / "plate.ir.json")},
                "transform": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.01 + offset_gap_m, 1.0],
                "fixed": False,
            },
            {
                "id": "m_coinc",
                "type": "mate",
                "mate_type": "coincident",
                "sides": [
                    {
                        "component": "base_1",
                        "kind": "face",
                        "anchor": {"kind": "plane", "near": [0.0, 0.0, 0.01], "dir": [0.0, 0.0, 1.0]},
                    },
                    {
                        "component": "plate_1",
                        "kind": "face",
                        "anchor": {"kind": "plane", "near": [0.005, 0.0, 0.0], "dir": [0.0, 0.0, -1.0]},
                    },
                ],
            },
            {
                "id": "m_conc",
                "type": "mate",
                "mate_type": "concentric",
                "sides": [
                    {
                        "component": "base_1",
                        "kind": "face",
                        "anchor": {"kind": "cylinder", "near": [0.0, 0.0, 0.005], "dir": [0.0, 0.0, 1.0], "radius": 0.005},
                    },
                    {
                        "component": "plate_1",
                        "kind": "face",
                        "anchor": {"kind": "cylinder", "near": [0.0, 0.0, 0.005], "dir": [0.0, 0.0, 1.0], "radius": 0.005},
                    },
                ],
            },
        ],
    }
    (root / "assembly.ir.json").write_text(json.dumps(asm_ir, indent=2) + "\n", encoding="utf-8")
    asm_bl = {
        "units": "SI",
        "volume_m3": base_bl["volume_m3"] + plate_bl["volume_m3"],
        "tight_bbox_m": {"min": [-0.02, -0.02, 0.0], "max": [0.02, 0.02, 0.02 + offset_gap_m]},
    }
    (root / "baseline.json").write_text(json.dumps(asm_bl, indent=2) + "\n", encoding="utf-8")

    manifest = {
        "package_schema": "crosscad-package/1",
        "kind": "assembly",
        "schema_version": "crosscad-ir/1.4",
        "source_cad": "freecad",
        "name": "two_box_asm",
        "entry": "assembly.ir.json",
        "entry_sha256": _sha256(root / "assembly.ir.json"),
        "baseline_file": "baseline.json",
        "baseline_sha256": _sha256(root / "baseline.json"),
        "parts": [
            {
                "path": "parts/base.ir.json",
                "sha256": _sha256(parts_dir / "base.ir.json"),
                "baseline_path": "parts/base.baseline.json",
                "baseline_sha256": _sha256(parts_dir / "base.baseline.json"),
            },
            {
                "path": "parts/plate.ir.json",
                "sha256": _sha256(parts_dir / "plate.ir.json"),
                "baseline_path": "parts/plate.baseline.json",
                "baseline_sha256": _sha256(parts_dir / "plate.baseline.json"),
            },
        ],
        "component_count": 2,
        "mate_count": 2,
    }
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return root


def test_v146_apis_and_package_gate_offline() -> None:
    assert cx.__version__ == "1.5.0"
    assert hasattr(cx, "verify_package")
    assert hasattr(cx, "audit_assembly_dof")
    src = Path(package_gate.__file__).read_text(encoding="utf-8")
    assert "import FreeCAD" not in src
    assert "import Part" not in src


def test_build_and_verify_part_package_matches_cli(tmp_path: Path) -> None:
    pkg_dir = tmp_path / "hybrid_part_pkg"
    res = build_verified_part_package(
        _hybrid_part_ir(),
        pkg_dir,
        name="hybrid_plate",
        baseline=_simple_part_baseline(),
        gaps=[],
        strict_export=True,
        strict_intent=True,
        strict_fields=True,
    )
    assert res["ok"] is True, res
    assert res["native_called"] is False
    pv = res["package_verify"]
    assert pv["errors"] == []
    assert pv["warnings"] == []
    assert pv["crosscad_ir"] == "1.5.0"

    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "crosscad_ir.cli",
            "package",
            "verify",
            str(pkg_dir),
            "--strict-export",
            "--strict-intent",
            "--strict-fields",
            "--check-dof",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr


def test_package_tampering_and_replay_gate_fail_closed(tmp_path: Path, monkeypatch: Any) -> None:
    pkg_dir = tmp_path / "tampered_pkg"
    res = build_verified_part_package(
        _hybrid_part_ir(),
        pkg_dir,
        name="hybrid_plate",
        baseline=_simple_part_baseline(),
        gaps=[],
    )
    assert res["ok"] is True

    # 1. Sync gap warning when compatibility.json records a gap absent from manifest.json
    compat_path = pkg_dir / "compatibility.json"
    compat_path.write_text(json.dumps({"gaps": [{"code": "GAP_DEMO"}]}), encoding="utf-8")
    manifest_path = pkg_dir / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["compatibility_sha256"] = _sha256(compat_path)
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    pv_gap = verify_crosscad_package(pkg_dir, check_dof=False)
    assert any(w["code"] == "PACKAGE_GAPS_OUT_OF_SYNC" for w in pv_gap["warnings"]), pv_gap

    # 2. Tamper IR SHA-256 -> replay_handoff_package must abort BEFORE FreeCAD compile
    manifest["ir_sha256"] = "0" * 64
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    pv_bad = verify_crosscad_package(pkg_dir, check_dof=False)
    assert pv_bad["ok"] is False
    assert any(e["code"] == "PACKAGE_SHA256_MISMATCH" for e in pv_bad["errors"]), pv_bad

    def _boom(*args: Any, **kwargs: Any) -> dict[str, Any]:
        raise AssertionError("compile_ir_file must not be called when package gate fails")

    monkeypatch.setattr(compiler_mod, "compile_ir_file", _boom)
    replay = compiler_mod.replay_handoff_package(
        pkg_dir,
        tmp_path / "out",
        verify_package_gate=True,
    )
    assert replay["ok"] is False
    assert replay["native_called"] is False
    assert replay["compile"] is None
    assert replay["package_verify"]["ok"] is False


def test_dof_audit_clean_and_inconsistent_and_cli(tmp_path: Path) -> None:
    clean_pkg = _write_two_box_assembly_package(tmp_path / "clean_asm", offset_gap_m=0.0)
    rep = audit_crosscad_assembly_dof(clean_pkg, strict=True)
    assert rep["ok"] is True, rep
    assert rep["native_called"] is False
    assert rep["crosscad_ir"] == "1.5.0"
    assert rep["geometric_inconsistencies"] == []
    assert rep["unresolved_mates"] == []
    assert rep["unsupported_mates"] == []

    proc = subprocess.run(
        [sys.executable, "-m", "crosscad_ir.cli", "dof-audit", str(clean_pkg), "--strict"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr

    bad_pkg = _write_two_box_assembly_package(tmp_path / "bad_asm", offset_gap_m=0.005)
    bad_rep = audit_crosscad_assembly_dof(bad_pkg, strict=True)
    assert bad_rep["ok"] is False, bad_rep
    assert len(bad_rep["geometric_inconsistencies"]) >= 1


def test_mcp_tools_verify_package_and_dof_audit(tmp_path: Path, monkeypatch: Any) -> None:
    monkeypatch.setattr(server, "state", ServerState(restricted_mode=False))
    clean_pkg = _write_two_box_assembly_package(tmp_path / "mcp_asm", offset_gap_m=0.0)
    bad_pkg = _write_two_box_assembly_package(tmp_path / "mcp_bad_asm", offset_gap_m=0.005)

    vp_ok = server.freecad_verify_package(SimpleNamespace(), str(clean_pkg))
    assert not _is_error_response(vp_ok)
    assert json.loads(vp_ok[0].text)["ok"] is True

    vp_bad = server.freecad_verify_package(SimpleNamespace(), str(tmp_path / "missing_pkg"))
    assert _is_error_response(vp_bad)
    assert json.loads(vp_bad.content[0].text)["ok"] is False

    dof_ok = server.freecad_dof_audit(SimpleNamespace(), str(clean_pkg))
    assert not _is_error_response(dof_ok)
    assert json.loads(dof_ok[0].text)["ok"] is True

    dof_bad = server.freecad_dof_audit(SimpleNamespace(), str(bad_pkg))
    assert _is_error_response(dof_bad)
    assert json.loads(dof_bad.content[0].text)["ok"] is False
