"""Pure-Python host orchestrator for structured native FreeCAD parametric modeling.

Never imports ``FreeCAD`` on the host. Supports offline ``dry_run`` validation and
isolated ``FreeCADCmd`` execution with mandatory ``final_reload`` numerical verification.
"""

from __future__ import annotations

import json
import tempfile
from pathlib import Path
from typing import Any

from ..crosscad.compiler import _resolve_freecadcmd
from ..headless import classify_kernel_crash, run_headless

_WORKER_PATH = Path(__file__).resolve().with_name("_modeling_worker.py")

SUPPORTED_OPS: frozenset[str] = frozenset({
    "create_body",
    "create_sketch",
    "pad",
    "pocket",
    "revolve",
    "groove",
    "hole",
    "fillet",
    "chamfer",
    "pipe",
    "sweep",
    "helix",
    "mirror",
    "thickness",
    "polar_pattern",
    "linear_pattern",
    "export_step",
    "export_stl",
})


def _pos(value: Any, label: str) -> None:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or float(value) <= 0.0:
        raise ValueError(f"{label} must be a positive number, got {value!r}")


def validate_steps(steps: list[dict[str, Any]]) -> list[str]:
    """Validate structured modeling steps purely offline; returns list of error messages."""
    errors: list[str] = []
    if not isinstance(steps, list) or not steps:
        return ["steps must be a non-empty list"]
    for idx, step in enumerate(steps):
        if not isinstance(step, dict):
            errors.append(f"steps[{idx}] must be an object")
            continue
        op = str(step.get("op") or "").lower()
        if op not in SUPPORTED_OPS:
            errors.append(f"steps[{idx}].op {op!r} is unsupported (allowed: {sorted(SUPPORTED_OPS)})")
            continue
        try:
            if op == "pad":
                if not step.get("sketch"):
                    raise ValueError("missing sketch")
                if str(step.get("mode", "length")).lower() != "up_to_next":
                    _pos(step.get("length_mm"), "length_mm")
            elif op == "pocket":
                if not step.get("sketch"):
                    raise ValueError("missing sketch")
                if str(step.get("mode", "length")).lower() not in ("through_all", "up_to_next"):
                    _pos(step.get("length_mm"), "length_mm")
            elif op in ("revolve", "groove"):
                if not step.get("sketch"):
                    raise ValueError("missing sketch")
                _pos(step.get("angle_deg", 360.0), "angle_deg")
            elif op == "hole":
                if not step.get("sketch"):
                    raise ValueError("missing sketch")
                _pos(step.get("diameter_mm"), "diameter_mm")
                if not step.get("through", True):
                    _pos(step.get("depth_mm"), "depth_mm")
            elif op == "fillet":
                if not step.get("edge_near_mm"):
                    raise ValueError("missing edge_near_mm")
                _pos(step.get("radius_mm"), "radius_mm")
            elif op == "chamfer":
                if not step.get("edge_near_mm"):
                    raise ValueError("missing edge_near_mm")
                _pos(step.get("size_mm"), "size_mm")
            elif op == "pipe":
                if not step.get("profile_sketch") or not step.get("spine_sketch"):
                    raise ValueError("pipe requires profile_sketch and spine_sketch")
            elif op == "sweep":
                if not step.get("profile_sketch") or not (step.get("spine") or step.get("spine_sketch")):
                    raise ValueError("sweep requires profile_sketch and spine")
            elif op == "helix":
                _pos(step.get("pitch_mm"), "pitch_mm")
                _pos(step.get("height_mm"), "height_mm")
                _pos(step.get("radius_mm"), "radius_mm")
            elif op == "mirror":
                if str(step.get("mode", "body")).lower() != "solid" and not step.get("features"):
                    raise ValueError("mirror mode='body' requires features list")
            elif op == "thickness":
                if not step.get("remove_face_near_mm"):
                    raise ValueError("missing remove_face_near_mm")
                _pos(step.get("thickness_mm"), "thickness_mm")
            elif op == "create_sketch":
                prims = step.get("primitives")
                if not prims:
                    raise ValueError("create_sketch requires non-empty primitives")
                for pidx, prim in enumerate(prims):
                    if not isinstance(prim, dict) or not (prim.get("kind") or prim.get("type")):
                        raise ValueError(f"primitives[{pidx}] missing 'kind' (or 'type')")
            elif op in ("export_step", "export_stl"):
                if not step.get("output_path"):
                    raise ValueError(f"{op} requires output_path")
        except ValueError as exc:
            errors.append(f"steps[{idx}] ({op}): {exc}")
    return errors


def _run_worker(job: dict[str, Any], *, freecadcmd: list[str] | None = None, timeout: float = 120.0) -> dict[str, Any]:
    cmd = _resolve_freecadcmd(freecadcmd)
    with tempfile.TemporaryDirectory(prefix="fc_model_") as td:
        job_path = Path(td) / "job.json"
        res_path = Path(td) / "result.json"
        job_payload = {**job, "out_result": str(res_path)}
        job_path.write_text(json.dumps(job_payload, ensure_ascii=False), encoding="utf-8")
        snippet = (
            "import runpy; "
            f"ns = runpy.run_path({str(_WORKER_PATH)!r}); "
            f"ns['run_modeling_job']({str(job_path)!r})"
        )
        run = run_headless(snippet, timeout, cmd)
        if not run.get("success") or not res_path.is_file():
            err_payload: dict[str, Any] = {
                "ok": False,
                "native_called": True,
                "error": run.get("error") or "modeling worker did not produce result JSON",
                "output": run.get("output", ""),
                "returncode": run.get("returncode"),
            }
            crash = classify_kernel_crash(run.get("returncode"), run.get("output", ""))
            if crash is not None:
                err_payload.update(crash)
            return err_payload
        data = json.loads(res_path.read_text(encoding="utf-8"))
        data["native_called"] = True
        return data


def build_parametric_part(
    fcstd_path: Path,
    steps: list[dict[str, Any]],
    *,
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    output_fcstd: Path | None = None,
    dry_run: bool = False,
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
) -> dict[str, Any]:
    """Run a sequence of structured PartDesign steps with reloaded self-verification."""
    errors = validate_steps(steps)
    if errors:
        return {"ok": False, "native_called": False, "errors": errors}
    if dry_run:
        return {
            "ok": True,
            "dry_run": True,
            "native_called": False,
            "step_count": len(steps),
            "ops": [s["op"] for s in steps],
        }
    src = Path(fcstd_path).resolve()
    dst = Path(output_fcstd).resolve() if output_fcstd else src
    return _run_worker(
        {
            "action": "run_steps",
            "fcstd_path": str(src) if src.is_file() else None,
            "out_fcstd": str(dst),
            "body": body,
            "steps": steps,
            "expect": expect,
        },
        freecadcmd=freecadcmd,
        timeout=timeout,
    )


def create_body(fcstd_path: Path, name: str = "Body", **kwargs: Any) -> dict[str, Any]:
    return build_parametric_part(fcstd_path, [{"op": "create_body", "name": name}], body=name, **kwargs)


def create_sketch(
    fcstd_path: Path,
    name: str,
    primitives: list[dict[str, Any]],
    *,
    body: str | None = None,
    plane: str = "XY_Plane",
    offset_mm: float = 0.0,
    face_near_mm: list[float] | None = None,
    **kwargs: Any,
) -> dict[str, Any]:
    step: dict[str, Any] = {
        "op": "create_sketch",
        "name": name,
        "body": body,
        "plane": plane,
        "offset_mm": offset_mm,
        "face_near_mm": face_near_mm,
        "primitives": primitives,
    }
    return build_parametric_part(fcstd_path, [step], body=body, **kwargs)


def pad(
    fcstd_path: Path,
    sketch: str,
    length_mm: float | None = None,
    *,
    mode: str = "length",
    name: str = "Pad",
    body: str | None = None,
    symmetric: bool = False,
    reversed: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{"op": "pad", "name": name, "body": body, "sketch": sketch, "mode": mode, "length_mm": length_mm, "symmetric": symmetric, "reversed": reversed}],
        body=body,
        **kwargs,
    )


def pocket(
    fcstd_path: Path,
    sketch: str,
    *,
    mode: str = "length",
    length_mm: float | None = None,
    name: str = "Pocket",
    body: str | None = None,
    symmetric: bool = False,
    reversed: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{"op": "pocket", "name": name, "body": body, "sketch": sketch, "mode": mode, "length_mm": length_mm, "symmetric": symmetric, "reversed": reversed}],
        body=body,
        **kwargs,
    )


def revolve(
    fcstd_path: Path,
    sketch: str,
    *,
    axis: str = "V",
    angle_deg: float = 360.0,
    cut: bool = False,
    name: str = "Revolution",
    body: str | None = None,
    reversed: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{"op": "groove" if cut else "revolve", "name": name, "body": body, "sketch": sketch, "axis": axis, "angle_deg": angle_deg, "cut": cut, "reversed": reversed}],
        body=body,
        **kwargs,
    )


def hole(
    fcstd_path: Path,
    sketch: str,
    diameter_mm: float,
    *,
    through: bool = True,
    depth_mm: float | None = None,
    counterbore_diameter_mm: float | None = None,
    counterbore_depth_mm: float | None = None,
    countersink_diameter_mm: float | None = None,
    countersink_angle_deg: float = 90.0,
    name: str = "Hole",
    body: str | None = None,
    reversed: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{
            "op": "hole", "name": name, "body": body, "sketch": sketch,
            "diameter_mm": diameter_mm, "through": through, "depth_mm": depth_mm,
            "counterbore_diameter_mm": counterbore_diameter_mm,
            "counterbore_depth_mm": counterbore_depth_mm,
            "countersink_diameter_mm": countersink_diameter_mm,
            "countersink_angle_deg": countersink_angle_deg,
            "reversed": reversed,
        }],
        body=body,
        **kwargs,
    )


def fillet_chamfer(
    fcstd_path: Path,
    kind: str,
    edge_near_mm: list[list[float]],
    size_mm: float,
    *,
    size2_mm: float | None = None,
    edge_kind: str | None = None,
    allow_critical_radius_backoff: bool = False,
    name: str | None = None,
    body: str | None = None,
    **kwargs: Any,
) -> dict[str, Any]:
    k = kind.lower()
    if k == "fillet":
        step: dict[str, Any] = {
            "op": "fillet", "name": name or "Fillet", "body": body,
            "edge_near_mm": edge_near_mm, "radius_mm": size_mm, "edge_kind": edge_kind,
            "allow_critical_radius_backoff": allow_critical_radius_backoff,
        }
    elif k == "chamfer":
        step = {
            "op": "chamfer", "name": name or "Chamfer", "body": body,
            "edge_near_mm": edge_near_mm, "size_mm": size_mm, "size2_mm": size2_mm, "edge_kind": edge_kind,
        }
    else:
        return {"ok": False, "native_called": False, "errors": [f"kind must be 'fillet' or 'chamfer', got {kind!r}"]}
    return build_parametric_part(fcstd_path, [step], body=body, **kwargs)


def sweep_or_shell(
    fcstd_path: Path,
    kind: str,
    *,
    profile_sketch: str | None = None,
    spine_sketch: str | None = None,
    frenet: bool = False,
    solid: bool = True,
    boolean_op: str = "none",
    remove_face_near_mm: list[list[float]] | None = None,
    thickness_mm: float | None = None,
    inward: bool = True,
    name: str | None = None,
    body: str | None = None,
    **kwargs: Any,
) -> dict[str, Any]:
    k = kind.lower()
    if k == "pipe":
        step: dict[str, Any] = {
            "op": "pipe", "name": name or "AdditivePipe", "body": body,
            "profile_sketch": profile_sketch, "spine_sketch": spine_sketch, "frenet": frenet,
        }
    elif k == "sweep":
        step = {
            "op": "sweep", "name": name or "Sweep", "body": body,
            "profile_sketch": profile_sketch, "spine": spine_sketch, "frenet": frenet,
            "solid": solid, "boolean_op": boolean_op,
        }
    elif k == "thickness":
        step = {
            "op": "thickness", "name": name or "Thickness", "body": body,
            "remove_face_near_mm": remove_face_near_mm, "thickness_mm": thickness_mm, "inward": inward,
        }
    else:
        return {"ok": False, "native_called": False, "errors": [f"kind must be 'pipe', 'sweep' or 'thickness', got {kind!r}"]}
    return build_parametric_part(fcstd_path, [step], body=body, **kwargs)


def mirror(
    fcstd_path: Path,
    *,
    features: list[str] | None = None,
    plane: str = "XY_Plane",
    mode: str = "body",
    merge: bool = True,
    target_object: str | None = None,
    name: str = "Mirrored",
    body: str | None = None,
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{
            "op": "mirror", "name": name, "body": body, "features": features or [],
            "plane": plane, "mode": mode, "merge": merge, "target_object": target_object,
        }],
        body=body,
        **kwargs,
    )


def helix(
    fcstd_path: Path,
    pitch_mm: float,
    height_mm: float,
    radius_mm: float,
    *,
    left_handed: bool = False,
    start_angle_deg: float = 0.0,
    origin_mm: list[float] | None = None,
    axis: list[float] | None = None,
    name: str = "Helix",
    **kwargs: Any,
) -> dict[str, Any]:
    return build_parametric_part(
        fcstd_path,
        [{
            "op": "helix", "name": name, "pitch_mm": pitch_mm, "height_mm": height_mm,
            "radius_mm": radius_mm, "left_handed": left_handed,
            "start_angle_deg": start_angle_deg, "origin_mm": origin_mm, "axis": axis,
        }],
        **kwargs,
    )


def export_model(
    fcstd_path: Path,
    output_path: Path,
    *,
    fmt: str = "step",
    body: str | None = None,
    freecadcmd: list[str] | None = None,
    timeout: float = 60.0,
) -> dict[str, Any]:
    op = "export_stl" if fmt.lower() == "stl" else "export_step"
    return build_parametric_part(
        fcstd_path,
        [{"op": op, "body": body, "output_path": str(Path(output_path).resolve())}],
        body=body,
        freecadcmd=freecadcmd,
        timeout=timeout,
    )


def measure_body(
    fcstd_path: Path,
    *,
    body: str | None = None,
    expect: dict[str, Any] | None = None,
    baseline_path: str | Path | None = None,
    tier: str = "core_strict",
    freecadcmd: list[str] | None = None,
    timeout: float = 60.0,
) -> dict[str, Any]:
    src = Path(fcstd_path).resolve()
    if not src.is_file():
        return {"ok": False, "native_called": False, "error": f"File not found: {src}"}
    res = _run_worker(
        {"action": "measure", "fcstd_path": str(src), "body": body, "expect": expect},
        freecadcmd=freecadcmd,
        timeout=timeout,
    )
    if baseline_path and isinstance(res, dict) and isinstance(res.get("metrics"), dict):
        from ..crosscad.baseline import compare_against_baseline

        bp = Path(baseline_path).resolve()
        if not bp.is_file():
            res["baseline_comparison"] = {"verdict": "UNKNOWN", "error": f"baseline_path not found: {bp}"}
        else:
            raw = json.loads(bp.read_text(encoding="utf-8-sig"))
            if isinstance(raw, dict) and isinstance(raw.get("mass_properties"), dict):
                expected = {**raw["mass_properties"], **{k: v for k, v in raw.items() if k != "mass_properties"}}
            else:
                expected = raw
            m = res["metrics"]
            actual_si: dict[str, Any] = {
                "units": "meters",
                "density_kg_m3": 1000.0,
                "volume_m3": float(m["volume_mm3"]) * 1e-9,
                "surface_area_m2": float(m["area_mm2"]) * 1e-6,
            }
            if isinstance(m.get("center_of_mass_mm"), list) and len(m["center_of_mass_mm"]) == 3:
                actual_si["center_of_mass_m"] = [float(c) * 1e-3 for c in m["center_of_mass_mm"]]
            bb = m.get("tight_bbox_mm")
            if isinstance(bb, dict) and "min" in bb and "max" in bb:
                actual_si["tight_bbox_m"] = {
                    "min": [float(c) * 1e-3 for c in bb["min"]],
                    "max": [float(c) * 1e-3 for c in bb["max"]],
                }
            if isinstance(m.get("inertia_com_kg_m2"), dict):
                actual_si["inertia_com_kg_m2"] = m["inertia_com_kg_m2"]
            res["baseline_comparison"] = compare_against_baseline(expected, actual_si, tier=tier)
    return res


def assemble_parts(
    output_fcstd: Path,
    parts: list[dict[str, Any]],
    *,
    mates: list[dict[str, Any]] | None = None,
    clash_tol_mm3: float = 1e-3,
    transform_13_units: str = "mm",
    check_clashes: bool = True,
    wrap_in_part: bool = False,
    assembly_name: str = "Assembly",
    freecadcmd: list[str] | None = None,
    timeout: float = 120.0,
) -> dict[str, Any]:
    """Assemble .FCStd parts using absolute placements and store mates as metadata only.

    ``transform_13_units`` controls translation units (``"mm"`` default, or ``"m"``) for
    ``transform_13[9:12]`` and ``transform_4x4`` unless overridden per-part.
    """
    if not parts:
        return {"ok": False, "native_called": False, "error": "parts must be non-empty"}
    units = str(transform_13_units).strip().lower()
    if units not in ("mm", "m"):
        return {
            "ok": False,
            "native_called": False,
            "error": f"transform_13_units must be 'mm' or 'm', got {transform_13_units!r}",
        }
    return _run_worker(
        {
            "action": "assemble",
            "out_fcstd": str(Path(output_fcstd).resolve()),
            "parts": parts,
            "mates": mates or [],
            "clash_tol_mm3": clash_tol_mm3,
            "transform_13_units": units,
            "check_clashes": bool(check_clashes),
            "wrap_in_part": bool(wrap_in_part),
            "assembly_name": str(assembly_name or "Assembly"),
        },
        freecadcmd=freecadcmd,
        timeout=timeout,
    )
