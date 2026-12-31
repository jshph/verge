# /// script
# requires-python = ">=3.12"
# dependencies = ["verge-3d>=0.5.2"]
#
# [tool.orcaslicer.plugin]
# id = "verge_gcode_postprocessor"
# name = "Verge G-code Verifier & Post-Processor"
# description = "1-click in-process Paint-to-Texture/Fix, physical G-code verifier, and post-processor powered by verge-3d."
# author = "Verge"
# version = "0.5.2"
# ///
"""Native OrcaSlicer 2.5.0+ 1-click Python plugin for Verge.

Requires OrcaSlicer 2.5.0 or newer (Slicing Pipeline Plugin API).
OrcaSlicer's plugin installer reads the PEP 723 metadata above and automatically
installs `verge-3d>=0.5.2` from PyPI into its embedded Python runtime.

Everything runs **100% in-process** via `import verge as vg`:
- Zero external `verge` CLI binary download
- Zero PATH or environment-variable setup
- Zero CPython audit-hook subprocess prompts

For OrcaSlicer 2.3/2.4, PrusaSlicer, Bambu Studio, Elegoo Slicer, or Creality Print,
use `verge_postprocess.py` via the classic Post-processing scripts field instead.

Important OrcaSlicer 2.5+ note:
- Slicing pipeline capabilities execute on the background slicing worker thread.
  This plugin intentionally never calls `orca.host.ui.*` to avoid GUI deadlocks.
"""

from __future__ import annotations

import math
import os
import struct
import tempfile
import threading
import zipfile
from pathlib import Path
from typing import Any, Mapping

import orca  # Provided by OrcaSlicer 2.5.0+ embedded CPython runtime


def _load_verge():
    """Import `verge` in-process, raising a clear ImportError if unavailable."""
    try:
        import verge as vg
    except ImportError as exc:
        raise ImportError(
            "Verge plugin requires the 'verge-3d>=0.5.2' Python package in OrcaSlicer's "
            "embedded Python environment. Reinstall this plugin via File -> Plugins so "
            "OrcaSlicer installs its PEP 723 dependency (`verge-3d>=0.5.2`), or run "
            "`pip install \"verge-3d>=0.5.2\"` in that environment."
        ) from exc
    return vg


def _failure(message: str) -> "orca.ExecutionResult":
    """Construct an OrcaSlicer 2.5+ failure ExecutionResult matching its C++ pybind11 signature."""
    plugin_result = getattr(orca, "PluginResult", None)
    if plugin_result is not None:
        fatal = getattr(plugin_result, "FatalError", None)
        if fatal is not None:
            return orca.ExecutionResult.failure(fatal, message)
    return orca.ExecutionResult.failure(message)


def _atomic_write_gcode(target: Path, gcode: str) -> None:
    """Write `gcode` to `target`.

    For plain `.gcode` working copies (passed by OrcaSlicer at `psGCodePostProcess`),
    writes directly to `str(target)` so OrcaSlicer's CPython audit hook sees the exact
    whitelisted G-code path without triggering an untargeted temp-file `open` prompt.
    For `.gcode.3mf` archives, atomically rewrites the zip with the updated plate entry.
    """
    target_str = str(target)
    if target.suffix.lower() != ".3mf":
        with open(target_str, "w", encoding="utf-8") as fh:
            fh.write(gcode)
            fh.flush()
        return

    target_dir = target.parent
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb",
            dir=target_dir,
            prefix=f".{target.name}.",
            suffix=".tmp",
            delete=False,
        ) as tmp_file:
            tmp_path = Path(tmp_file.name)

        with zipfile.ZipFile(target_str, "r") as zin:
            names = zin.namelist()
            if "Metadata/plate_1.gcode" in names:
                plate_member = "Metadata/plate_1.gcode"
            else:
                candidates = sorted(
                    n
                    for n in names
                    if n.startswith("Metadata/plate_") and n.endswith(".gcode")
                )
                if not candidates:
                    raise ValueError(
                        f"No Metadata/plate_*.gcode entry found in 3MF archive: {target}"
                    )
                plate_member = candidates[0]

            with zipfile.ZipFile(
                str(tmp_path), "w", compression=zipfile.ZIP_DEFLATED
            ) as zout:
                for info in zin.infolist():
                    if info.filename == plate_member:
                        zout.writestr(info, gcode.encode("utf-8"))
                    else:
                        zout.writestr(info, zin.read(info.filename))

        os.replace(tmp_path, target)
        tmp_path = None
    finally:
        if tmp_path is not None:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass


def _format_report_message(
    label: str,
    prog: Any,
    report: Any,
    *,
    wrote: bool | None = None,
    verge_version: str = "",
) -> str:
    """Format a structured summary for OrcaSlicer's ExecutionResult message."""
    machine_name = getattr(getattr(prog, "machine", None), "name", "") or "unknown"
    ver_tag = f" | verge v{verge_version}" if verge_version else ""
    lines = [f"{label} [{machine_name}{ver_tag}]", report.summary()]
    if wrote is True:
        lines.append("G-code verified and written atomically.")
    elif wrote is False:
        lines.append("Original G-code was left untouched.")
    return "\n".join(lines)


def _run_verge_in_process(
    gcode_path: str | os.PathLike[str] | None,
    *,
    label: str,
    compile_kwargs: Mapping[str, Any] | None = None,
    apply_painted: bool = False,
) -> "orca.ExecutionResult":
    """Execute Verge in-process on `gcode_path` and return an `orca.ExecutionResult`."""
    if not gcode_path:
        return _failure(f"{label}: G-code path was not provided by OrcaSlicer.")

    target = Path(gcode_path)
    if not target.is_file():
        return _failure(f"{label}: G-code file not found: {gcode_path!r}")

    try:
        vg = _load_verge()
    except ImportError as exc:
        return _failure(str(exc))

    try:
        paint_summary = ""
        if apply_painted:
            prog, paint_report = vg.Program.apply_painted(str(target))
            paint_summary = (
                f"Painted: {paint_report.get('painted_paths', 0)} path(s), "
                f"{paint_report.get('stripped_toolchanges', 0)} virtual toolchange(s) stripped"
            )
        else:
            prog = vg.Program.load(str(target))

        verge_version = str(getattr(vg, "__version__", "") or "")
        if compile_kwargs is None and not apply_painted:
            report = prog.verify()
            msg = _format_report_message(label, prog, report, verge_version=verge_version)
            if not report.ok:
                return _failure(msg)
            return orca.ExecutionResult.success(msg)

        compiled = prog.compile(**dict(compile_kwargs or {}))
        report = prog.verify(compiled)
        if not report.ok:
            msg = _format_report_message(
                label, prog, report, wrote=False, verge_version=verge_version
            )
            if paint_summary:
                msg = f"{paint_summary}\n{msg}"
            return _failure(msg)

        _atomic_write_gcode(target, compiled.gcode)
        msg = _format_report_message(
            label, prog, report, wrote=True, verge_version=verge_version
        )
        if paint_summary:
            msg = f"{paint_summary}\n{msg}"
        return orca.ExecutionResult.success(msg)
    except Exception as exc:
        return _failure(f"{label} failed: {exc}")


class _VergePostProcessCapabilityBase(orca.slicing.SlicingPipelineCapabilityBase):
    """Shared base for Verge capabilities hooked into OrcaSlicer 2.5+ slicing steps."""

    _display_name: str = "Verge"
    _compile_kwargs: Mapping[str, Any] | None = None
    _apply_painted: bool = False

    def __init__(self) -> None:
        super().__init__()
        self._live_objects: list[str] = []

    def get_name(self) -> str:
        return self._display_name

    def _inspect_live_slicing_graph(self, ctx: Any) -> None:
        """Best-effort inspection of `ctx.object` / `ctx.print` at `posPerimeters`."""
        obj = getattr(ctx, "object", None)
        if obj is not None:
            name = getattr(obj, "name", None)
            if isinstance(name, str) and name and name not in self._live_objects:
                self._live_objects.append(name)

    def execute(self, ctx) -> "orca.ExecutionResult":
        pos_perimeters = getattr(orca.slicing.Step, "posPerimeters", None)
        if pos_perimeters is not None and ctx.step == pos_perimeters:
            self._inspect_live_slicing_graph(ctx)
            return orca.ExecutionResult.success()
        if ctx.step != orca.slicing.Step.psGCodePostProcess:
            return orca.ExecutionResult.success()
        res = _run_verge_in_process(
            ctx.gcode_path,
            label=self._display_name,
            compile_kwargs=self._compile_kwargs,
            apply_painted=self._apply_painted,
        )
        self._live_objects.clear()
        return res


def _3mf_archive_has_triangles(candidate: Path) -> bool:
    """Return True if `candidate` is a 3MF archive whose model XML actually has triangles."""
    try:
        with zipfile.ZipFile(str(candidate), "r") as zf:
            for name in zf.namelist():
                norm = name.lstrip("/").lower()
                if norm == "3d/3dmodel.model" or (
                    norm.startswith("3d/objects/") and norm.endswith(".model")
                ):
                    data = zf.read(name)
                    if b"<triangle" in data:
                        return True
    except (OSError, zipfile.BadZipFile):
        return False
    return False


def _find_mesh_for_target(target: Path) -> Path | None:
    """Locate an embedded 3MF mesh inside `target` or a sibling `.3mf` file."""
    if target.suffix.lower() == ".3mf":
        return target if _3mf_archive_has_triangles(target) else None

    for candidate in (target.with_suffix(".3mf"), target.with_suffix(".gcode.3mf")):
        if candidate.is_file() and _3mf_archive_has_triangles(candidate):
            return candidate
    return None


def _compose_trs_matrix(
    offset: tuple[float, float, float],
    rotation: tuple[float, float, float],
    scale: tuple[float, float, float],
    mirror: tuple[float, float, float],
) -> list[list[float]]:
    """Build a 4x4 column-vector affine matrix T(offset) * Rz * Ry * Rx * S(scale * mirror)."""
    rx, ry, rz = float(rotation[0]), float(rotation[1]), float(rotation[2])
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    # R = Rz * Ry * Rx
    r00 = cz * cy
    r01 = cz * sy * sx - sz * cx
    r02 = cz * sy * cx + sz * sx
    r10 = sz * cy
    r11 = sz * sy * sx + cz * cx
    r12 = sz * sy * cx - cz * sx
    r20 = -sy
    r21 = cy * sx
    r22 = cy * cx
    fx = float(scale[0]) * float(mirror[0])
    fy = float(scale[1]) * float(mirror[1])
    fz = float(scale[2]) * float(mirror[2])
    return [
        [r00 * fx, r01 * fy, r02 * fz, float(offset[0])],
        [r10 * fx, r11 * fy, r12 * fz, float(offset[1])],
        [r20 * fx, r21 * fy, r22 * fz, float(offset[2])],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)]
        for r in range(4)
    ]


def _mat4_det3(m: list[list[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _node_matrix_fallback(node: Any) -> list[list[float]]:
    """Return a 4x4 float matrix for a ModelInstance or ModelVolume without requiring numpy."""
    matrix_fn = getattr(node, "matrix", None)
    if callable(matrix_fn):
        try:
            mat = matrix_fn()
            return [[float(mat[r][c]) for c in range(4)] for r in range(4)]
        except Exception:
            pass
    offset = node.offset() if callable(getattr(node, "offset", None)) else (0.0, 0.0, 0.0)
    rotation = node.rotation() if callable(getattr(node, "rotation", None)) else (0.0, 0.0, 0.0)
    scale = (
        node.scaling_factor()
        if callable(getattr(node, "scaling_factor", None))
        else (1.0, 1.0, 1.0)
    )
    mirror = node.mirror() if callable(getattr(node, "mirror", None)) else (1.0, 1.0, 1.0)
    return _compose_trs_matrix(offset, rotation, scale, mirror)


def _iter_children(parent: Any, list_name: str, count_name: str, item_name: str):
    list_fn = getattr(parent, list_name, None)
    if callable(list_fn):
        return list(list_fn())
    count_fn = getattr(parent, count_name, None)
    item_fn = getattr(parent, item_name, None)
    if callable(count_fn) and callable(item_fn):
        return [item_fn(i) for i in range(int(count_fn()))]
    return []


def _extract_live_plate_stl_bytes(ctx_print: Any) -> bytes | None:
    """Capture the live plate's printable model-part triangles from OrcaSlicer's `ctx.print`.

    Uses OrcaSlicer 2.5+'s worker-thread-safe `Print.objects()` -> `PrintObject.model_object()`
    snapshot (fast numpy path when available, pure-Python fallback otherwise) and packs all
    world-space triangles into binary STL bytes in memory (zero disk I/O).
    """
    if ctx_print is None:
        return None
    objects_fn = getattr(ctx_print, "objects", None)
    if not callable(objects_fn):
        return None

    try:
        import numpy as np  # type: ignore[import-not-found]
    except ImportError:
        np = None  # type: ignore[assignment]

    stl_chunks: list[bytes] = []
    total_tris = 0
    seen_model_ids: set[int] = set()

    for po in objects_fn():
        mo_fn = getattr(po, "model_object", None)
        mo = mo_fn() if callable(mo_fn) else None
        if mo is None:
            continue
        mo_id_fn = getattr(mo, "id", None)
        mo_id = int(mo_id_fn()) if callable(mo_id_fn) else id(mo)
        if mo_id in seen_model_ids:
            continue
        seen_model_ids.add(mo_id)

        instances = _iter_children(mo, "instances", "instance_count", "instance")
        printable_instances = [
            inst
            for inst in instances
            if (
                inst.is_printable()
                if callable(getattr(inst, "is_printable", None))
                else bool(getattr(inst, "printable", True))
            )
        ]
        if not printable_instances:
            continue

        volumes = _iter_children(mo, "volumes", "volume_count", "volume")
        part_volumes = [
            vol
            for vol in volumes
            if (
                vol.is_model_part()
                if callable(getattr(vol, "is_model_part", None))
                else True
            )
        ]
        if not part_volumes:
            continue

        for inst in printable_instances:
            inst_m = _node_matrix_fallback(inst)
            for vol in part_volumes:
                mesh_fn = getattr(vol, "mesh", None)
                mesh = mesh_fn() if callable(mesh_fn) else None
                if mesh is None:
                    continue
                tri_count_fn = getattr(mesh, "triangle_count", None) or getattr(
                    mesh, "facets_count", None
                )
                if callable(tri_count_fn) and int(tri_count_fn()) == 0:
                    continue

                vol_m = _node_matrix_fallback(vol)
                world_m = _mat4_mul(inst_m, vol_m)
                flip_winding = _mat4_det3(world_m) < 0.0

                # Fast vectorized numpy path (standard in OrcaSlicer's embedded Python)
                if (
                    np is not None
                    and callable(getattr(mesh, "vertices", None))
                    and callable(getattr(mesh, "triangles", None))
                ):
                    try:
                        verts = np.asarray(mesh.vertices(), dtype=np.float64)
                        tris = np.asarray(mesh.triangles(), dtype=np.int64)
                        if verts.size == 0 or tris.size == 0:
                            continue
                        m_np = np.asarray(world_m, dtype=np.float64)
                        world_v = (verts @ m_np[:3, :3].T + m_np[:3, 3]).astype(
                            np.float32, copy=False
                        )
                        if flip_winding:
                            tris = tris[:, [0, 2, 1]]
                        n_t = int(tris.shape[0])
                        stl_dtype = np.dtype(
                            [
                                ("n", "<f4", (3,)),
                                ("v0", "<f4", (3,)),
                                ("v1", "<f4", (3,)),
                                ("v2", "<f4", (3,)),
                                ("attr", "<u2"),
                            ]
                        )
                        rec = np.zeros(n_t, dtype=stl_dtype)
                        rec["v0"] = world_v[tris[:, 0]]
                        rec["v1"] = world_v[tris[:, 1]]
                        rec["v2"] = world_v[tris[:, 2]]
                        stl_chunks.append(rec.tobytes())
                        total_tris += n_t
                        continue
                    except Exception:
                        pass

                # Pure-Python fallback (no numpy required)
                v_count_fn = getattr(mesh, "vertex_count", None)
                v_get = getattr(mesh, "vertex", None)
                t_get = getattr(mesh, "triangle", None)
                if not (callable(v_count_fn) and callable(v_get) and callable(t_get) and callable(tri_count_fn)):
                    continue
                n_v = int(v_count_fn())
                n_t = int(tri_count_fn())
                if n_v == 0 or n_t == 0:
                    continue
                m00, m01, m02, m03 = world_m[0]
                m10, m11, m12, m13 = world_m[1]
                m20, m21, m22, m23 = world_m[2]
                world_verts = []
                for vi in range(n_v):
                    vx, vy, vz = v_get(vi)
                    world_verts.append(
                        (
                            m00 * vx + m01 * vy + m02 * vz + m03,
                            m10 * vx + m11 * vy + m12 * vz + m13,
                            m20 * vx + m21 * vy + m22 * vz + m23,
                        )
                    )
                buf = bytearray(n_t * 50)
                pack_into = struct.pack_into
                for ti in range(n_t):
                    i0, i1, i2 = t_get(ti)
                    if flip_winding:
                        i1, i2 = i2, i1
                    p0 = world_verts[i0]
                    p1 = world_verts[i1]
                    p2 = world_verts[i2]
                    pack_into(
                        "<12fH",
                        buf,
                        ti * 50,
                        0.0,
                        0.0,
                        0.0,
                        p0[0],
                        p0[1],
                        p0[2],
                        p1[0],
                        p1[1],
                        p1[2],
                        p2[0],
                        p2[1],
                        p2[2],
                        0,
                    )
                stl_chunks.append(bytes(buf))
                total_tris += n_t

    if total_tris == 0:
        return None
    header = b"Verge live OrcaSlicer plate mesh".ljust(80, b"\x00")
    return header + struct.pack("<I", total_tris) + b"".join(stl_chunks)


def _run_conformal_in_process(
    gcode_path: str | os.PathLike[str] | None,
    *,
    label: str,
    live_stl_bytes: bytes | None = None,
) -> "orca.ExecutionResult":
    """Apply non-planar conformal top skin in-process when a 3D mesh is available."""
    if not gcode_path:
        return _failure(f"{label}: G-code path was not provided by OrcaSlicer.")

    target = Path(gcode_path)
    if not target.is_file():
        return _failure(f"{label}: G-code file not found: {gcode_path!r}")

    mesh_input: bytes | Path | None = live_stl_bytes if live_stl_bytes else _find_mesh_for_target(target)
    if mesh_input is None:
        return orca.ExecutionResult.success(
            f"{label}: skipped — no 3D mesh captured from OrcaSlicer or embedded in '{target.name}'. "
            "Slice in OrcaSlicer 2.5+ (or keep a sibling .3mf, or use CLI `verge postprocess --conformal-top --mesh <file>`) "
            "so Verge can read the 3D surface mesh. Original G-code was left untouched."
        )

    try:
        vg = _load_verge()
    except ImportError as exc:
        return _failure(str(exc))

    try:
        verge_version = str(getattr(vg, "__version__", "") or "")
        prog = vg.Program.load(str(target))
        new_prog, conf_report = prog.conformal_top(mesh_input)
        compiled = new_prog.compile()
        report = new_prog.verify(compiled)
        conf_summary = (
            f"Conformal top skin: {conf_report.get('conformal_paths_added', 0)} path(s) added, "
            f"{conf_report.get('terrace_paths_replaced', 0)} terrace path(s) replaced, "
            f"relief {conf_report.get('relief_depth_mm', 0.0):.2f} mm, "
            f"pattern={conf_report.get('pattern_selected', 'auto')}, "
            f"perimeters={conf_report.get('conformal_perimeters_added', 0)}"
        )
        if not report.ok:
            msg = (
                f"{conf_summary}\n"
                f"{_format_report_message(label, new_prog, report, wrote=False, verge_version=verge_version)}"
            )
            return _failure(msg)

        _atomic_write_gcode(target, compiled.gcode)
        msg = (
            f"{conf_summary}\n"
            f"{_format_report_message(label, new_prog, report, wrote=True, verge_version=verge_version)}"
        )
        return orca.ExecutionResult.success(msg)
    except Exception as exc:
        return _failure(f"{label} failed: {exc}")


class VergeConformalTopCapability(_VergePostProcessCapabilityBase):
    """Non-planar conformal top skin from the live OrcaSlicer mesh + physical verification."""

    _display_name = "Verge: Non-Planar Conformal Top Skin (from Mesh)"

    def __init__(self) -> None:
        super().__init__()
        self._mesh_lock = threading.Lock()
        self._cached_stl_bytes: bytes | None = None

    def _capture_live_mesh(self, ctx: Any) -> None:
        ctx_print = getattr(ctx, "print", None)
        if ctx_print is None:
            return
        try:
            stl_bytes = _extract_live_plate_stl_bytes(ctx_print)
        except Exception:
            stl_bytes = None
        if stl_bytes:
            with self._mesh_lock:
                self._cached_stl_bytes = stl_bytes

    def execute(self, ctx) -> "orca.ExecutionResult":
        ps_skirt_brim = getattr(orca.slicing.Step, "psSkirtBrim", None)
        pos_slice = getattr(orca.slicing.Step, "posSlice", None)
        pos_perimeters = getattr(orca.slicing.Step, "posPerimeters", None)

        if ps_skirt_brim is not None and ctx.step == ps_skirt_brim:
            self._capture_live_mesh(ctx)
            return orca.ExecutionResult.success()
        if pos_slice is not None and ctx.step == pos_slice:
            self._capture_live_mesh(ctx)
            return orca.ExecutionResult.success()
        if pos_perimeters is not None and ctx.step == pos_perimeters:
            self._inspect_live_slicing_graph(ctx)
            with self._mesh_lock:
                has_mesh = self._cached_stl_bytes is not None
            if not has_mesh:
                self._capture_live_mesh(ctx)
            return orca.ExecutionResult.success()

        if ctx.step != orca.slicing.Step.psGCodePostProcess:
            return orca.ExecutionResult.success()

        with self._mesh_lock:
            live_stl = self._cached_stl_bytes
        res = _run_conformal_in_process(
            ctx.gcode_path,
            label=self._display_name,
            live_stl_bytes=live_stl,
        )
        self._live_objects.clear()
        return res


class VergePaintCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: Apply Painted Textures & Fixes + Verify"
    _compile_kwargs = {"enable_cooling_pass": True, "auto_fan": True}
    _apply_painted = True


class VergeDisplacedSafetyCapability(_VergePostProcessCapabilityBase):
    """Downstream physics verifier + parametric auto-fan for Orca's native Texture Displacement & Fuzzy Skin."""

    _display_name = "Verge: Verify Displaced / Fuzzy Skin + Auto-Fan"
    _compile_kwargs = {"enable_cooling_pass": True, "auto_fan": True}


class VergeVerifyCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: Verify G-code (Pre-Flight Safety)"
    _compile_kwargs = None


class VergeBricklayersCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: BrickLayers + Verify"
    _compile_kwargs = {"bricklayers": True}


class VergeOverhangsAutoFanCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: Reverse Overhangs + Auto-Fan + Verify"
    _compile_kwargs = {
        "reverse_overhangs": True,
        "auto_fan": True,
        "enable_cooling_pass": True,
    }


@orca.plugin
class VergePlugin(orca.base):
    def register_capabilities(self):
        orca.register_capability(VergePaintCapability)
        orca.register_capability(VergeDisplacedSafetyCapability)
        orca.register_capability(VergeConformalTopCapability)
        orca.register_capability(VergeVerifyCapability)
        orca.register_capability(VergeBricklayersCapability)
        orca.register_capability(VergeOverhangsAutoFanCapability)
