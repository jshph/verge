# /// script
# requires-python = ">=3.12"
# dependencies = []
#
# [tool.orcaslicer.plugin]
# id = "verge_gcode_postprocessor"
# name = "Verge G-code Verifier & Post-Processor"
# description = "Verify G-code safety and apply Verge post-processing passes (BrickLayers, overhang reversal, parametric auto-fan) during OrcaSlicer's psGCodePostProcess step."
# author = "Verge"
# version = "0.1.0"
# ///
"""Native OrcaSlicer 2.5.0+ Python plugin for Verge.

Requires OrcaSlicer 2.5.0 or newer (experimental Slicing Pipeline Plugin API).
For OrcaSlicer 2.3/2.4, PrusaSlicer, Bambu Studio, Elegoo Slicer, or Creality Print,
use `verge_postprocess.py` via the classic Post-processing scripts field instead.

Important OrcaSlicer 2.5+ notes:
- Slicing pipeline capabilities execute on the background slicing worker thread.
  This plugin intentionally never calls `orca.host.ui.*` to avoid GUI deadlocks.
- Spawning the external `verge` binary triggers OrcaSlicer's CPython audit hook
  permission prompt once; approve subprocess execution for this plugin.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path
from typing import Mapping, Sequence

import orca  # Provided by OrcaSlicer 2.5.0+ embedded CPython runtime


def _find_verge_binary(env: Mapping[str, str] | None = None) -> Path:
    """Self-contained Verge binary discovery for standalone plugin installs."""
    env_map = os.environ if env is None else env
    win = os.name == "nt"
    bin_name = "verge.exe" if win else "verge"

    env_bin = env_map.get("VERGE_BIN", "").strip()
    if env_bin:
        candidate = Path(env_bin).expanduser()
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(f"VERGE_BIN does not exist: {candidate}")

    on_path = shutil.which(bin_name) or (shutil.which("verge") if win else None)
    if on_path:
        return Path(on_path)

    candidates: list[Path] = []
    if win and env_map.get("USERPROFILE"):
        candidates.append(Path(env_map["USERPROFILE"]) / ".cargo" / "bin" / bin_name)
    candidates.append(Path.home() / ".cargo" / "bin" / bin_name)
    candidates.append(Path(__file__).resolve().parent / bin_name)

    for candidate in candidates:
        if candidate.is_file():
            return candidate

    raise FileNotFoundError(
        "Could not locate 'verge' binary. Install via `cargo install --path .`, "
        "add it to PATH, or set VERGE_BIN."
    )


def _run_verge_on_gcode(
    gcode_path: str,
    verge_args: Sequence[str],
    *,
    env: Mapping[str, str] | None = None,
    runner=None,
) -> "orca.ExecutionResult":
    """Execute `verge` on `gcode_path` and convert outcome to `orca.ExecutionResult`."""
    if not gcode_path or not Path(gcode_path).is_file():
        return orca.ExecutionResult.failure(
            f"Verge plugin: G-code file not found: {gcode_path!r}"
        )

    try:
        verge_bin = _find_verge_binary(env=env)
    except FileNotFoundError as exc:
        return orca.ExecutionResult.failure(str(exc))

    cmd = [str(verge_bin), *verge_args, str(gcode_path)]
    run_fn = subprocess.run if runner is None else runner
    try:
        completed = run_fn(
            cmd,
            env=dict(os.environ if env is None else env),
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        return orca.ExecutionResult.failure(f"Failed to launch '{verge_bin}': {exc}")

    output_parts = [
        part.strip()
        for part in (completed.stderr or "", completed.stdout or "")
        if part and part.strip()
    ]
    summary = "\n".join(output_parts)

    if completed.returncode != 0:
        detail = summary or f"verge exited with code {completed.returncode}"
        return orca.ExecutionResult.failure(f"Verge failed:\n{detail}")

    return orca.ExecutionResult.success(summary or "Verge completed successfully.")


class _VergePostProcessCapabilityBase(orca.slicing.SlicingPipelineCapabilityBase):
    """Shared base for Verge capabilities hooked into `psGCodePostProcess`."""

    _display_name: str = "Verge"
    _verge_args: tuple[str, ...] = ("check",)

    def get_name(self) -> str:
        return self._display_name

    def execute(self, ctx) -> "orca.ExecutionResult":
        if ctx.step != orca.slicing.Step.psGCodePostProcess:
            return orca.ExecutionResult.success()
        return _run_verge_on_gcode(ctx.gcode_path, self._verge_args)


class VergeVerifyCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: Verify G-code Safety"
    _verge_args = ("check",)


class VergeBricklayersCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: BrickLayers + Verify"
    _verge_args = ("postprocess", "--bricklayers")


class VergeOverhangsAutoFanCapability(_VergePostProcessCapabilityBase):
    _display_name = "Verge: Reverse Overhangs + Auto-Fan + Verify"
    _verge_args = ("postprocess", "--reverse-overhangs", "--auto-fan")


@orca.plugin
class VergePlugin(orca.base):
    def register_capabilities(self):
        orca.register_capability(VergeVerifyCapability)
        orca.register_capability(VergeBricklayersCapability)
        orca.register_capability(VergeOverhangsAutoFanCapability)
