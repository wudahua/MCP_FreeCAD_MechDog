"""Host-side CrossCAD-IR L3 compiler orchestrator (pure Python, zero FreeCAD imports).

Validates the IR graph offline first via :mod:`freecad_mcp.crosscad.adapter`, then
runs :mod:`freecad_mcp.crosscad._freecad_worker` inside an isolated ``FreeCADCmd``
subprocess with mandatory ``final_reload`` SI baseline measurement.
"""

from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from typing import Any

from ..headless import classify_kernel_crash, detect_freecadcmd, run_headless
from .adapter import evaluate
from .baseline import compare_against_baseline
from .package_gate import verify_crosscad_package

_WORKER_PATH = Path(__file__).resolve().with_name("_freecad_worker.py")


_KNOWN_WORKER_ERROR_CODES: tuple[str, ...] = (
    "CROSSCAD_GAP_REJECTED",
    "FILLET_DEGRADED_SKIPPED_EDGES",
    "ASSEMBLY_COMPONENT_FAILED",
    "REGION_ANCHOR_NOT_FOUND",
    "OCCT_FILLET_TOPOLOGY_ERROR",
    "OCCT_FILLET_CRITICAL_RADIUS",
    "OCCT_FILLET_INVALID_SOLID",
    "EDGE_ANCHOR_NOT_FOUND",
    "NO_ACTIVE_SOLID",
    "UNSUPPORTED_SKETCH_PRIMITIVE",
)


def _extract_worker_error_code(error_text: str, output_text: str) -> str:
    combined = f"{error_text}\n{output_text}"
    for code in _KNOWN_WORKER_ERROR_CODES:
        if code in combined:
            return code
    if "Edge anchor failed to match" in combined:
        return "EDGE_ANCHOR_NOT_FOUND"
    if "has no active solid" in combined or "produced no solid geometry" in combined:
        return "NO_ACTIVE_SOLID"
    if "Unsupported sketch profile primitive" in combined:
        return "UNSUPPORTED_SKETCH_PRIMITIVE"
    return "WORKER_EXECUTION_FAILED"


def _resolve_freecadcmd(explicit: list[str] | None = None) -> list[str]:
    if explicit:
        return list(explicit)
    env_cmd = os.environ.get("FREECAD_TEST_COMMAND")
    if env_cmd:
        parsed = json.loads(env_cmd)
        if isinstance(parsed, list) and parsed:
            return [str(x) for x in parsed]
    detected = detect_freecadcmd()
    if detected:
        return detected
    if os.name == "nt":
        for root in (Path("D:/Program Files"), Path("C:/Program Files")):
            if not root.is_dir():
                continue
            for candidate in sorted(root.glob("FreeCAD*/bin/FreeCADCmd.exe"), reverse=True):
                if candidate.is_file():
                    return [str(candidate)]
    raise RuntimeError("No FreeCADCmd executable found; pass freecadcmd or set FREECAD_TEST_COMMAND")


def _discover_sibling_baseline(ir_path: Path) -> Path | None:
    """Discover sibling ``<key>.baseline.json`` next to an IR file if present."""
    name = ir_path.name
    stem = name[: -len(".ir.json")] if name.endswith(".ir.json") else ir_path.stem
    candidate = ir_path.with_name(f"{stem}.baseline.json")
    return candidate if candidate.is_file() else None


def _apply_fail_closed_post_checks(
    data: dict[str, Any],
    *,
    baseline_file: Path | str | None,
    tier: str,
    approximated: bool,
) -> dict[str, Any]:
    """Enforce Phase 8.5 fail-closed rules: no ``ok=True`` on degraded/FAIL/UNKNOWN."""
    if data.get("degraded"):
        data["ok"] = False
        data.setdefault("status", "degraded")
        data.setdefault("error_code", "FILLET_DEGRADED_SKIPPED_EDGES")

    if baseline_file is not None and data.get("ok", False) and isinstance(data.get("baseline"), dict):
        bl_path = Path(baseline_file).resolve()
        if not bl_path.is_file():
            data["ok"] = False
            data["status"] = "unverified"
            data["error_code"] = "BASELINE_FILE_NOT_FOUND"
            data["baseline_file"] = str(bl_path)
            return data
        expected = json.loads(bl_path.read_text(encoding="utf-8-sig"))
        out_kind = data.get("output_kind")
        cmp_kind = "open_sheet" if out_kind == "open_sheet" else None
        cmp_res = compare_against_baseline(
            expected,
            data["baseline"],
            tier=tier,
            approximated=approximated,
            output_kind=cmp_kind,
        )
        verdict = str(cmp_res.get("verdict") or "UNKNOWN")
        data["baseline_file"] = str(bl_path)
        data["baseline_comparison"] = cmp_res
        data["baseline_verdict"] = verdict
        ok_verdicts = (
            ("PASS_CORE_STRICT", "PASS_APPROXIMATED")
            if (tier == "approximated" or approximated)
            else ("PASS_CORE_STRICT",)
        )
        if verdict not in ok_verdicts:
            data["ok"] = False
            if verdict == "FAIL":
                data["status"] = "baseline_failed"
                data["error_code"] = "BASELINE_MISMATCH"
            else:
                data["status"] = "unverified"
                data["error_code"] = "BASELINE_UNVERIFIED"
    return data


def compile_ir_graph(
    graph: dict[str, Any],
    out_fcstd: Path,
    *,
    package_root: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
    apply_sketch_intent: bool = True,
    baseline_file: Path | str | None = None,
    tier: str = "core_strict",
    approximated: bool = False,
) -> dict[str, Any]:
    """Compile a CrossCAD-IR graph into ``out_fcstd`` and measure ``final_reload``."""
    check = evaluate(graph, level="L2")
    if not check["accepted"] or not check["compiled"]:
        return {
            "ok": False,
            "status": "rejected",
            "error_code": "CROSSCAD_GAP_REJECTED" if check["gaps"] else "IR_VALIDATION_FAILED",
            "native_called": False,
            "verify_mode": None,
            "accepted": check["accepted"],
            "compiled": check["compiled"],
            "codes": check["codes"],
            "gaps": check["gaps"],
            "warnings": check["warnings"],
            "warning_details": check.get("warning_details", []),
        }

    cmd = _resolve_freecadcmd(freecadcmd)
    out_fcstd = Path(out_fcstd).resolve()
    out_fcstd.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="crosscad_fc_") as td:
        job_path = Path(td) / "job.json"
        res_path = Path(td) / "result.json"
        job = {
            "graph": graph,
            "out_fcstd": str(out_fcstd),
            "out_result": str(res_path),
            "package_root": str(Path(package_root).resolve()) if package_root else str(Path.cwd()),
            "apply_sketch_intent": bool(apply_sketch_intent),
        }
        job_path.write_text(json.dumps(job, ensure_ascii=False), encoding="utf-8")
        snippet = (
            "import runpy; "
            f"ns = runpy.run_path({str(_WORKER_PATH)!r}); "
            f"ns['run_job']({str(job_path)!r})"
        )
        run = run_headless(snippet, timeout, cmd)
        if not run.get("success") or not res_path.is_file():
            err_msg = run.get("error") or "worker did not produce result JSON"
            out_txt = run.get("output", "")
            err_payload: dict[str, Any] = {
                "ok": False,
                "native_called": True,
                "error_code": _extract_worker_error_code(str(err_msg), str(out_txt)),
                "error": err_msg,
                "output": out_txt,
                "returncode": run.get("returncode"),
            }
            crash = classify_kernel_crash(run.get("returncode"), out_txt)
            if crash is not None:
                err_payload.update(crash)
            return err_payload
        data = json.loads(res_path.read_text(encoding="utf-8"))
        data["native_called"] = True
        data["warnings"] = check["warnings"]
        data["warning_details"] = check.get("warning_details", [])
        return _apply_fail_closed_post_checks(
            data,
            baseline_file=baseline_file,
            tier=tier,
            approximated=approximated,
        )


def compile_ir_file(
    ir_path: Path,
    out_fcstd: Path,
    *,
    package_root: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
    apply_sketch_intent: bool = True,
    baseline_file: Path | str | None = None,
    auto_baseline: bool = True,
    tier: str = "core_strict",
    approximated: bool = False,
) -> dict[str, Any]:
    """Load an IR JSON file and compile it to ``out_fcstd`` with ``final_reload``."""
    ir_path = Path(ir_path).resolve()
    graph = json.loads(ir_path.read_text(encoding="utf-8-sig"))
    root = Path(package_root).resolve() if package_root else ir_path.parent
    resolved_baseline: Path | str | None = baseline_file
    if resolved_baseline is None and auto_baseline:
        resolved_baseline = _discover_sibling_baseline(ir_path)
    return compile_ir_graph(
        graph,
        out_fcstd,
        package_root=root,
        freecadcmd=freecadcmd,
        timeout=timeout,
        apply_sketch_intent=apply_sketch_intent,
        baseline_file=resolved_baseline,
        tier=tier,
        approximated=approximated,
    )


def replay_handoff_package(
    package_dir: Path,
    out_dir: Path,
    *,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
    tier: str = "core_strict",
    approximated: bool = False,
    apply_sketch_intent: bool = True,
    verify_package_gate: bool = False,
) -> dict[str, Any]:
    """Replay a CrossCAD-IR handoff package and compare against its ``baseline.json``."""
    pkg = Path(package_dir).resolve()
    pv: dict[str, Any] | None = None
    if verify_package_gate:
        pv = verify_crosscad_package(
            pkg,
            strict_export=True,
            strict_intent=True,
            strict_fields=True,
            check_dof=True,
        )
        if not pv["ok"]:
            return {
                "package": pkg.name,
                "ok": False,
                "native_called": False,
                "package_verify": pv,
                "compile": None,
                "compare": None,
            }
    manifest = json.loads((pkg / "manifest.json").read_text(encoding="utf-8-sig"))
    entry_rel = manifest.get("entry") or manifest.get("assembly") or manifest.get("ir_file")
    if not entry_rel:
        raise ValueError(f"Package manifest missing entry/assembly/ir_file: {pkg}")
    baseline_rel = manifest.get("baseline_file", "baseline.json")
    expected = json.loads((pkg / baseline_rel).read_text(encoding="utf-8-sig"))
    out_fcstd = Path(out_dir).resolve() / f"{pkg.name}.FCStd"
    compiled = compile_ir_file(
        pkg / entry_rel,
        out_fcstd,
        package_root=pkg,
        freecadcmd=freecadcmd,
        timeout=timeout,
        apply_sketch_intent=apply_sketch_intent,
    )
    if not compiled.get("ok"):
        result: dict[str, Any] = {
            "package": pkg.name,
            "ok": False,
            "compile": compiled,
            "compare": None,
        }
        if pv is not None:
            result["package_verify"] = pv
        return result
    cmp_res = compare_against_baseline(
        expected, compiled["baseline"], tier=tier, approximated=approximated
    )
    ok_verdicts = ("PASS_CORE_STRICT", "PASS_APPROXIMATED") if (tier == "approximated" or approximated) else ("PASS_CORE_STRICT",)
    out: dict[str, Any] = {
        "package": pkg.name,
        "ok": cmp_res["verdict"] in ok_verdicts,
        "expected": expected,
        "compile": compiled,
        "compare": cmp_res,
    }
    if pv is not None:
        out["package_verify"] = pv
    return out
