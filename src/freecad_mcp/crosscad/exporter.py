"""Reverse exporter: native ``.FCStd`` -> validated Layer 1 ``crosscad-ir/1.4`` (pure Python host)."""

from __future__ import annotations

import json
import tempfile
from pathlib import Path
from typing import Any

import crosscad_ir as cx

from ..headless import classify_kernel_crash, run_headless
from .compiler import _resolve_freecadcmd

_WORKER_PATH = Path(__file__).resolve().with_name("_freecad_worker.py")


def export_fcstd_to_ir(
    fcstd_path: Path,
    *,
    out_ir: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 60.0,
) -> dict[str, Any]:
    """Export a parametric ``.FCStd`` file to validated Layer 1 ``crosscad-ir/1.4``."""
    src = Path(fcstd_path).resolve()
    if not src.is_file():
        return {"ok": False, "error": f"File not found: {src}"}
    cmd = _resolve_freecadcmd(freecadcmd)
    with tempfile.TemporaryDirectory(prefix="crosscad_exp_") as td:
        job_path = Path(td) / "job.json"
        res_path = Path(td) / "result.json"
        job = {"action": "export_ir", "fcstd_path": str(src), "out_result": str(res_path)}
        job_path.write_text(json.dumps(job, ensure_ascii=False), encoding="utf-8")
        snippet = (
            "import runpy; "
            f"ns = runpy.run_path({str(_WORKER_PATH)!r}); "
            f"ns['run_job']({str(job_path)!r})"
        )
        run = run_headless(snippet, timeout, cmd)
        if not run.get("success") or not res_path.is_file():
            err_payload: dict[str, Any] = {
                "ok": False,
                "fcstd_path": str(src),
                "code": "EXPORT_WORKER_FAILED",
                "error": run.get("error") or "export worker did not produce result JSON",
                "output": run.get("output", ""),
                "returncode": run.get("returncode"),
            }
            crash = classify_kernel_crash(run.get("returncode"), run.get("output", ""))
            if crash is not None:
                err_payload.update(crash)
            return err_payload
        try:
            data = json.loads(res_path.read_text(encoding="utf-8"))
        except Exception as exc:
            return {
                "ok": False,
                "fcstd_path": str(src),
                "code": "EXPORT_WORKER_FAILED",
                "error": f"Failed to parse export worker JSON: {exc}",
            }
    if not data.get("ok", True) or "ir" not in data:
        return {
            "ok": False,
            "fcstd_path": str(src),
            "code": data.get("code", "EXPORT_FAILED"),
            "parametric_mode": data.get("parametric_mode"),
            "error": data.get("error", "Failed to export FCStd to CrossCAD-IR"),
            "object_types": data.get("object_types", {}),
            "unsupported_types": data.get("unsupported_types", []),
            "shape_summary": data.get("shape_summary"),
            "freecad_version": data.get("freecad_version"),
            "occt_version": data.get("occt_version"),
        }
    graph = data["ir"]
    source_summary = data.get("source_summary")
    if not isinstance(source_summary, dict):
        exported_objs = list(data.get("exported_objects") or [])
        source_summary = {
            "source_roots": exported_objs,
            "exported_roots": exported_objs,
            "accounted_gap_roots": [],
        }
    export_profile = "1.5" if str(graph.get("schema_version") or "").startswith("crosscad-ir/1.5") else "1.4"
    ve = cx.verify_export(
        graph,
        profile=export_profile,
        source_summary=source_summary,
        strict_intent=True,
        strict_fields=True,
    )
    if not ve["ok"]:
        return {
            "ok": False,
            "fcstd_path": str(src),
            "code": ve["code"],
            "parametric_mode": data.get("parametric_mode"),
            "error": "; ".join(ve.get("errors") or []) or f"Export verification failed ({ve['code']})",
            "ir": graph,
            "validation": ve["validation"],
            "export_verify": ve,
            "source_summary": source_summary,
            "object_types": data.get("object_types", {}),
            "unsupported_types": data.get("unsupported_types", []),
            "out_ir": None,
            "freecad_version": data.get("freecad_version"),
            "occt_version": data.get("occt_version"),
        }
    if out_ir:
        out_path = Path(out_ir).resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(graph, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return {
        "ok": True,
        "fcstd_path": str(src),
        "parametric_mode": data.get("parametric_mode"),
        "ir": graph,
        "validation": ve["validation"],
        "export_verify": ve,
        "source_summary": source_summary,
        "out_ir": str(Path(out_ir).resolve()) if out_ir else None,
        "freecad_version": data.get("freecad_version"),
        "occt_version": data.get("occt_version"),
    }
