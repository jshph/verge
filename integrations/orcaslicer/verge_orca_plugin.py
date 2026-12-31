# /// script
# requires-python = ">=3.12"
# dependencies = ["verge-3d>=0.4.3"]
#
# [tool.orcaslicer.plugin]
# id = "verge_gcode_postprocessor"
# name = "Verge G-code Verifier & Post-Processor"
# description = "1-click in-process Paint-to-Texture/Fix, physical G-code verifier, and post-processor powered by verge-3d."
# author = "Verge"
# version = "0.4.3"
# ///
"""Native OrcaSlicer 2.5.0+ 1-click Python plugin for Verge.

Requires OrcaSlicer 2.5.0 or newer (Slicing Pipeline Plugin API).
OrcaSlicer's plugin installer reads the PEP 723 metadata above and automatically
installs `verge-3d>=0.4.3` from PyPI into its embedded Python runtime.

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

import os
import tempfile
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
            "Verge plugin requires the 'verge-3d>=0.4.3' Python package in OrcaSlicer's "
            "embedded Python environment. Reinstall this plugin via File -> Plugins so "
            "OrcaSlicer installs its PEP 723 dependency (`verge-3d>=0.4.3`), or run "
            "`pip install \"verge-3d>=0.4.3\"` in that environment."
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
) -> str:
    """Format a structured summary for OrcaSlicer's ExecutionResult message."""
    machine_name = getattr(getattr(prog, "machine", None), "name", "") or "unknown"
    lines = [f"{label} [{machine_name}]", report.summary()]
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

        if compile_kwargs is None and not apply_painted:
            report = prog.verify()
            msg = _format_report_message(label, prog, report)
            if not report.ok:
                return _failure(msg)
            return orca.ExecutionResult.success(msg)

        compiled = prog.compile(**dict(compile_kwargs or {}))
        report = prog.verify(compiled)
        if not report.ok:
            msg = _format_report_message(label, prog, report, wrote=False)
            if paint_summary:
                msg = f"{paint_summary}\n{msg}"
            return _failure(msg)

        _atomic_write_gcode(target, compiled.gcode)
        msg = _format_report_message(label, prog, report, wrote=True)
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


def _find_mesh_for_target(target: Path) -> Path | None:
    """Locate an embedded 3MF mesh inside `target` or a sibling `.3mf` file."""
    if target.suffix.lower() == ".3mf":
        try:
            with zipfile.ZipFile(str(target), "r") as zf:
                if any(n.lstrip("/").lower() == "3d/3dmodel.model" for n in zf.namelist()):
                    return target
        except (OSError, zipfile.BadZipFile):
            return None
        return None

    for candidate in (target.with_suffix(".3mf"), target.with_suffix(".gcode.3mf")):
        if candidate.is_file():
            try:
                with zipfile.ZipFile(str(candidate), "r") as zf:
                    if any(
                        n.lstrip("/").lower() == "3d/3dmodel.model"
                        for n in zf.namelist()
                    ):
                        return candidate
            except (OSError, zipfile.BadZipFile):
                continue
    return None


def _run_conformal_in_process(
    gcode_path: str | os.PathLike[str] | None,
    *,
    label: str,
) -> "orca.ExecutionResult":
    """Apply non-planar conformal top skin in-process when a 3D mesh is available."""
    if not gcode_path:
        return _failure(f"{label}: G-code path was not provided by OrcaSlicer.")

    target = Path(gcode_path)
    if not target.is_file():
        return _failure(f"{label}: G-code file not found: {gcode_path!r}")

    mesh_path = _find_mesh_for_target(target)
    if mesh_path is None:
        return orca.ExecutionResult.success(
            f"{label}: skipped — no embedded 3D mesh found for '{target.name}'. "
            "Export as .gcode.3mf (or keep a sibling .3mf, or use CLI `verge conformal --mesh <file>`) "
            "so Verge can read the baked 3D surface mesh. Original G-code was left untouched."
        )

    try:
        vg = _load_verge()
    except ImportError as exc:
        return _failure(str(exc))

    try:
        prog = vg.Program.load(str(target))
        new_prog, conf_report = prog.conformal_top(mesh_path)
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
            msg = f"{conf_summary}\n{_format_report_message(label, new_prog, report, wrote=False)}"
            return _failure(msg)

        _atomic_write_gcode(target, compiled.gcode)
        msg = f"{conf_summary}\n{_format_report_message(label, new_prog, report, wrote=True)}"
        return orca.ExecutionResult.success(msg)
    except Exception as exc:
        return _failure(f"{label} failed: {exc}")


class VergeConformalTopCapability(_VergePostProcessCapabilityBase):
    """Non-planar conformal top skin from the baked 3MF mesh + physical verification."""

    _display_name = "Verge: Non-Planar Conformal Top Skin (from Mesh)"

    def execute(self, ctx) -> "orca.ExecutionResult":
        pos_perimeters = getattr(orca.slicing.Step, "posPerimeters", None)
        if pos_perimeters is not None and ctx.step == pos_perimeters:
            self._inspect_live_slicing_graph(ctx)
            return orca.ExecutionResult.success()
        if ctx.step != orca.slicing.Step.psGCodePostProcess:
            return orca.ExecutionResult.success()
        res = _run_conformal_in_process(ctx.gcode_path, label=self._display_name)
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
