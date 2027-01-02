"""Offline CrossCAD-IR whole-package and 6-DOF constraint gates (MIT).

Pure Python with zero FreeCAD imports. Every helper reports ``"native_called": false``.
Wraps ``crosscad_ir.verify_package`` and ``crosscad_ir.audit_assembly_dof`` introduced
in ``crosscad-ir v1.4.6`` so MCP callers, handoff replays, and exporters share one
strict offline gate.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import crosscad_ir as cx


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _write_json(path: Path, payload: Any) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return _sha256_file(path)


def verify_crosscad_package(
    package_dir: Path | str,
    *,
    profile: str | None = None,
    strict_export: bool = True,
    strict_intent: bool = True,
    strict_fields: bool = True,
    check_dof: bool = True,
) -> dict[str, Any]:
    """Verify a ``crosscad-package/1`` directory completely offline."""
    rep = cx.verify_package(
        Path(package_dir),
        profile=profile,
        strict_export=strict_export,
        strict_intent=strict_intent,
        strict_fields=strict_fields,
        check_dof=check_dof,
    )
    return {
        "ok": rep.ok,
        "native_called": False,
        "crosscad_ir": cx.__version__,
        **rep.to_dict(),
    }


def audit_crosscad_assembly_dof(
    target: Path | str | dict[str, Any],
    *,
    base_dir: Path | str | None = None,
    exclude_mates: list[str] | None = None,
    strict: bool = True,
) -> dict[str, Any]:
    """Run zero-CAD instantaneous 6-DOF constraint audit on an assembly package or IR."""
    rep = cx.audit_assembly_dof(
        target,
        base_dir=base_dir,
        exclude_mates=exclude_mates,
    )
    strict_ok = bool(
        rep.ok
        and len(rep.geometric_inconsistencies) == 0
        and len(rep.unresolved_mates) == 0
        and (not strict or len(rep.unsupported_mates) == 0)
    )
    return {
        **rep.to_dict(),
        "ok": strict_ok,
        "strict": strict,
        "native_called": False,
        "crosscad_ir": cx.__version__,
    }


def build_verified_part_package(
    ir_graph: dict[str, Any],
    out_dir: Path | str,
    *,
    name: str,
    baseline: dict[str, Any] | None = None,
    gaps: list[Any] | None = None,
    source_cad: str = "freecad",
    strict_export: bool = True,
    strict_intent: bool = True,
    strict_fields: bool = True,
) -> dict[str, Any]:
    """Write a ``crosscad-package/1`` part directory with SHA-256 digests and verify it."""
    root = Path(out_dir).resolve()
    root.mkdir(parents=True, exist_ok=True)

    ir_rel = f"{name}.ir.json"
    ir_sha = _write_json(root / ir_rel, ir_graph)

    manifest: dict[str, Any] = {
        "package_schema": "crosscad-package/1",
        "kind": "part",
        "schema_version": str(ir_graph.get("schema_version") or "crosscad-ir/1.4"),
        "source_cad": source_cad,
        "name": name,
        "ir_file": ir_rel,
        "ir_sha256": ir_sha,
        "node_count": len(ir_graph.get("nodes") or []) if isinstance(ir_graph.get("nodes"), list) else 0,
    }

    if baseline is not None:
        bl_rel = "baseline.json"
        bl_sha = _write_json(root / bl_rel, baseline)
        manifest["baseline_file"] = bl_rel
        manifest["baseline_sha256"] = bl_sha

    if gaps is not None:
        gap_list = list(gaps)
        manifest["gaps"] = gap_list
        compat_rel = "compatibility.json"
        compat_sha = _write_json(
            root / compat_rel,
            {
                "source_cad": source_cad,
                "name": name,
                "gaps": gap_list,
            },
        )
        manifest["compatibility_file"] = compat_rel
        manifest["compatibility_sha256"] = compat_sha

    _write_json(root / "manifest.json", manifest)

    pv = verify_crosscad_package(
        root,
        strict_export=strict_export,
        strict_intent=strict_intent,
        strict_fields=strict_fields,
        check_dof=False,
    )
    return {
        "ok": pv["ok"],
        "native_called": False,
        "package_dir": str(root),
        "package_verify": pv,
    }
