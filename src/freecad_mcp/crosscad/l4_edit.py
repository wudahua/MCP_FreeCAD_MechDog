"""Cold-start stateless L4 parameter inspection and guarded editing (pure Python host).

Never imports FreeCAD on the MCP host. Every edit opens ``fcstd_path`` in a fresh
``FreeCADCmd`` subprocess (``session_cleared: true``), enforces uniqueness and
conflict guards, writes to a new versioned ``.FCStd`` (preserving the original),
and measures post-reload SI geometry & local feature invariants.
"""

from __future__ import annotations

import hashlib
import json
import tempfile
from pathlib import Path
from typing import Any

from ..headless import run_headless
from .compiler import _resolve_freecadcmd

_WORKER_PATH = Path(__file__).resolve().with_name("_freecad_worker.py")


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _run_worker(job: dict[str, Any], *, freecadcmd: list[str] | None = None, timeout: float = 120.0) -> dict[str, Any]:
    cmd = _resolve_freecadcmd(freecadcmd)
    with tempfile.TemporaryDirectory(prefix="crosscad_l4_") as td:
        job_path = Path(td) / "job.json"
        res_path = Path(td) / "result.json"
        job = {**job, "out_result": str(res_path)}
        job_path.write_text(json.dumps(job, ensure_ascii=False), encoding="utf-8")
        snippet = (
            "import runpy; "
            f"ns = runpy.run_path({str(_WORKER_PATH)!r}); "
            f"ns['run_job']({str(job_path)!r})"
        )
        run = run_headless(snippet, timeout, cmd)
        if not run.get("success") or not res_path.is_file():
            return {
                "ok": False,
                "error": run.get("error") or "worker did not produce result JSON",
                "output": run.get("output", ""),
                "returncode": run.get("returncode"),
            }
        return json.loads(res_path.read_text(encoding="utf-8"))


def inspect_editable_parameters(
    fcstd_path: Path,
    *,
    freecadcmd: list[str] | None = None,
    timeout: float = 60.0,
) -> dict[str, Any]:
    """List editable named constraints and driving feature dimensions in ``fcstd_path``."""
    src = Path(fcstd_path).resolve()
    if not src.is_file():
        return {"ok": False, "error": f"File not found: {src}"}
    return _run_worker(
        {"action": "inspect_params", "fcstd_path": str(src)},
        freecadcmd=freecadcmd,
        timeout=timeout,
    )


def l4_edit_parameter(
    fcstd_path: Path,
    parameter: str,
    requested_value_m: float,
    *,
    expected_before_m: float | None = None,
    output_fcstd: Path | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
) -> dict[str, Any]:
    """Perform a guarded, cold-start L4 edit saving to a new ``.FCStd`` file."""
    src = Path(fcstd_path).resolve()
    if not src.is_file():
        return {"ok": False, "write_called": False, "error": f"File not found: {src}"}
    dst = Path(output_fcstd).resolve() if output_fcstd else src.with_name(f"{src.stem}_edited{src.suffix}")
    initial_sha = _sha256_file(src)
    res = _run_worker(
        {
            "action": "l4_edit",
            "fcstd_path": str(src),
            "out_fcstd": str(dst),
            "parameter": parameter,
            "requested_value_m": float(requested_value_m),
            "expected_before_m": float(expected_before_m) if expected_before_m is not None else None,
        },
        freecadcmd=freecadcmd,
        timeout=timeout,
    )
    after_src_sha = _sha256_file(src)
    res["initial_target_file_sha256"] = initial_sha
    res["previous_file_preserved"] = (after_src_sha == initial_sha) and (dst != src)
    if res.get("ok") and dst.is_file():
        res["post_edit_target_file_sha256"] = _sha256_file(dst)
    return res
