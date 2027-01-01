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

_WORKER_PATH = Path(__file__).resolve().with_name("_freecad_worker.py")


_KNOWN_WORKER_ERROR_CODES: tuple[str, ...] = (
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


def compile_ir_graph(
    graph: dict[str, Any],
    out_fcstd: Path,
    *,
    package_root: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
    apply_sketch_intent: bool = True,
) -> dict[str, Any]:
    """Compile a CrossCAD-IR graph into ``out_fcstd`` and measure ``final_reload``."""
    check = evaluate(graph, level="L2")
    if not check["accepted"] or not check["compiled"]:
        return {
            "ok": False,
            "native_called": False,
            "verify_mode": None,
            "accepted": check["accepted"],
            "compiled": check["compiled"],
            "codes": check["codes"],
            "gaps": check["gaps"],
            "warnings": check["warnings"],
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
        return data


def compile_ir_file(
    ir_path: Path,
    out_fcstd: Path,
    *,
    package_root: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
    apply_sketch_intent: bool = True,
) -> dict[str, Any]:
    """Load an IR JSON file and compile it to ``out_fcstd`` with ``final_reload``."""
    ir_path = Path(ir_path).resolve()
    graph = json.loads(ir_path.read_text(encoding="utf-8-sig"))
    root = Path(package_root).resolve() if package_root else ir_path.parent
    return compile_ir_graph(
        graph,
        out_fcstd,
        package_root=root,
        freecadcmd=freecadcmd,
        timeout=timeout,
        apply_sketch_intent=apply_sketch_intent,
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
) -> dict[str, Any]:
    """Replay a CrossCAD-IR handoff package and compare against its ``baseline.json``."""
    pkg = Path(package_dir).resolve()
    manifest = json.loads((pkg / "manifest.json").read_text(encoding="utf-8-sig"))
    entry_rel = manifest.get("entry") or manifest.get("ir_file")
    if not entry_rel:
        raise ValueError(f"Package manifest missing entry/ir_file: {pkg}")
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
        return {
            "package": pkg.name,
            "ok": False,
            "compile": compiled,
            "compare": None,
        }
    cmp_res = compare_against_baseline(
        expected, compiled["baseline"], tier=tier, approximated=approximated
    )
    ok_verdicts = ("PASS_CORE_STRICT", "PASS_APPROXIMATED") if (tier == "approximated" or approximated) else ("PASS_CORE_STRICT",)
    return {
        "package": pkg.name,
        "ok": cmp_res["verdict"] in ok_verdicts,
        "expected": expected,
        "compile": compiled,
        "compare": cmp_res,
    }
