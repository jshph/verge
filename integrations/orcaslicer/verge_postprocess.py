#!/usr/bin/env python3
"""Zero-dependency OrcaSlicer / PrusaSlicer / Bambu Studio post-processing wrapper for Verge.

Invoke from a slicer's "Post-processing scripts" field:
    python3 /path/to/verge_postprocess.py --verify-only
    python3 /path/to/verge_postprocess.py --apply-painted --auto-fan
    python3 /path/to/verge_postprocess.py --bricklayers --reverse-overhangs --auto-fan

The slicer automatically appends the exported G-code (or .gcode.3mf / .bgcode)
file path as the final positional argument and passes SLIC3R_* environment
variables, which this wrapper forwards verbatim to `verge`.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from typing import Any, Mapping, Sequence


def _binary_name(is_windows: bool) -> str:
    return "verge.exe" if is_windows else "verge"


def find_verge_binary(
    *,
    explicit_bin: str | None = None,
    env: Mapping[str, str] | None = None,
    script_dir: Path | None = None,
    home_dir: Path | None = None,
    is_windows: bool | None = None,
    which_fn=shutil.which,
) -> Path:
    """Locate the `verge` binary across macOS, Linux, and Windows.

    Search order:
      1. `--verge-bin` CLI flag (if provided)
      2. `VERGE_BIN` environment variable
      3. `PATH` via `shutil.which("verge")` (and `"verge.exe"` on Windows)
      4. Cargo bin directory (`~/.cargo/bin/verge` or `%USERPROFILE%\\.cargo\\bin\\verge.exe`)
      5. Beside this script (`<script_dir>/verge[.exe]`)

    Raises FileNotFoundError with all checked locations if not found.
    """
    env_map = os.environ if env is None else env
    win = (os.name == "nt") if is_windows is None else is_windows
    bin_name = _binary_name(win)
    checked: list[str] = []

    if explicit_bin:
        candidate = Path(explicit_bin).expanduser()
        checked.append(f"--verge-bin={candidate}")
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(
            f"Verge binary specified via --verge-bin does not exist: {candidate}"
        )

    env_bin = env_map.get("VERGE_BIN", "").strip()
    if env_bin:
        candidate = Path(env_bin).expanduser()
        checked.append(f"VERGE_BIN={candidate}")
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(
            f"Verge binary specified via VERGE_BIN does not exist: {candidate}"
        )

    path_env = env_map.get("PATH")
    found_on_path = which_fn(bin_name, path=path_env) if path_env is not None else which_fn(bin_name)
    if not found_on_path and win:
        found_on_path = which_fn("verge", path=path_env) if path_env is not None else which_fn("verge")
    checked.append(f"PATH ({bin_name})")
    if found_on_path:
        return Path(found_on_path)

    cargo_candidates: list[Path] = []
    if win:
        userprofile = env_map.get("USERPROFILE", "").strip()
        if userprofile:
            cargo_candidates.append(Path(userprofile) / ".cargo" / "bin" / bin_name)
    resolved_home = Path.home() if home_dir is None else home_dir
    cargo_home = resolved_home / ".cargo" / "bin" / bin_name
    if cargo_home not in cargo_candidates:
        cargo_candidates.append(cargo_home)

    for candidate in cargo_candidates:
        checked.append(str(candidate))
        if candidate.is_file():
            return candidate

    resolved_script_dir = (
        Path(__file__).resolve().parent if script_dir is None else script_dir
    )
    beside = resolved_script_dir / bin_name
    checked.append(str(beside))
    if beside.is_file():
        return beside

    checked_str = "\n  - ".join(checked)
    raise FileNotFoundError(
        "Could not locate the 'verge' binary.\n"
        f"Searched:\n  - {checked_str}\n"
        "Install with `cargo install --path .` (or place `verge` on PATH), "
        "or set VERGE_BIN=/absolute/path/to/verge."
    )


def _print_help(stream=None) -> None:
    out = sys.stdout if stream is None else stream
    out.write(
        """\
verge_postprocess.py - OrcaSlicer / PrusaSlicer / Bambu Studio post-processing wrapper for Verge

USAGE:
    python3 verge_postprocess.py [OPTIONS] <file.gcode|file.bgcode|file.gcode.3mf>

PRESET MODES:
    --verify-only           Audit G-code with `verge check` without modifying the file
    --apply-painted         Apply OrcaSlicer painted textures/fixes (; VERGE:TEXTURE=... / Verge: Oak)
    --spec <path>           Apply a Verge patch/recipe spec file
    --texture <name>        Apply a built-in texture directly (oak|knurl|scales|ripple)
    --surface <kind>        Surface target for --texture (all|walls|top)
    --z-band <min..max>     Optional Z range for --texture in mm or % (e.g. 10..40 or 25%..75%)
    --bricklayers           Stagger alternating intermediate inner walls (BrickLayers)
    --reverse-overhangs     Reverse overhang paths on odd layers to cancel curling torque
    --auto-fan              Enable parametric feature-aware cooling fan control

ADDITIONAL VERGE OPTIONS:
    --scarf                 Enable volume-conserving scarf seams on closed outer walls
    --fan-lookahead         Enable backward time-integrated fan spin-up look-ahead
    --cooling               Enable dynamic layer-time cooling throttle & fan boost
    --travel-opt            Enable island reordering and keep-out combing
    --spiral-zhop           Use helical spiral Z-hop lifts
    --no-verify             Skip physical verification before writing output
    --machine <profile>     Override auto-inferred machine (a1-mini|p1s|voron|prusa-mk4|cc2-cosmos|<json>)
    --material <mat>        Override material thermal profile (pla|petg|abs|tpu)
    --pause-at-z <mm>       Insert verified mid-print pause at Z >= <mm> (repeatable)
    --pause-message <text>  Message for --pause-at-z
    --report <path.json>    Write JSON verification & compilation report
    -o, --output <file>     Write output to <file> instead of modifying input in-place

WRAPPER OPTIONS:
    --verge-bin <path>      Explicit path to the `verge` binary (overrides VERGE_BIN and PATH)
    -h, --help              Show this help message
"""
    )


class UsageError(ValueError):
    """Raised when wrapper CLI arguments are invalid."""


def parse_wrapper_args(argv: Sequence[str]) -> dict:
    """Parse wrapper arguments without greedily consuming the trailing G-code path."""
    opts: dict = {
        "help": False,
        "verify_only": False,
        "apply_painted": False,
        "bricklayers": False,
        "reverse_overhangs": False,
        "auto_fan": False,
        "scarf": False,
        "fan_lookahead": False,
        "cooling": False,
        "travel_opt": False,
        "spiral_zhop": False,
        "no_verify": False,
        "spec": None,
        "texture": None,
        "surface": None,
        "z_band": None,
        "machine": None,
        "material": None,
        "report": None,
        "output": None,
        "pause_at_z": [],
        "pause_message": None,
        "verge_bin": None,
        "gcode_path": None,
    }

    i = 0
    n = len(argv)

    def next_value(flag: str) -> str:
        nonlocal i
        i += 1
        if i >= n:
            raise UsageError(f"{flag} requires a value")
        return argv[i]

    while i < n:
        arg = argv[i]
        if arg in ("-h", "--help"):
            opts["help"] = True
        elif arg == "--verify-only":
            opts["verify_only"] = True
        elif arg == "--apply-painted":
            opts["apply_painted"] = True
        elif arg == "--bricklayers":
            opts["bricklayers"] = True
        elif arg == "--reverse-overhangs":
            opts["reverse_overhangs"] = True
        elif arg == "--auto-fan":
            opts["auto_fan"] = True
        elif arg == "--scarf":
            opts["scarf"] = True
        elif arg == "--fan-lookahead":
            opts["fan_lookahead"] = True
        elif arg == "--cooling":
            opts["cooling"] = True
        elif arg == "--travel-opt":
            opts["travel_opt"] = True
        elif arg == "--spiral-zhop":
            opts["spiral_zhop"] = True
        elif arg == "--no-verify":
            opts["no_verify"] = True
        elif arg == "--verify":
            opts["no_verify"] = False
        elif arg == "--spec":
            opts["spec"] = next_value("--spec")
        elif arg.startswith("--spec="):
            val = arg.split("=", 1)[1].strip()
            if not val:
                raise UsageError("--spec= requires a non-empty path")
            opts["spec"] = val
        elif arg == "--texture":
            opts["texture"] = next_value("--texture")
        elif arg.startswith("--texture="):
            val = arg.split("=", 1)[1].strip()
            if not val:
                raise UsageError("--texture= requires a non-empty texture name")
            opts["texture"] = val
        elif arg == "--surface":
            opts["surface"] = next_value("--surface")
        elif arg.startswith("--surface="):
            val = arg.split("=", 1)[1].strip()
            if not val:
                raise UsageError("--surface= requires a non-empty surface kind")
            opts["surface"] = val
        elif arg == "--z-band":
            opts["z_band"] = next_value("--z-band")
        elif arg.startswith("--z-band="):
            val = arg.split("=", 1)[1].strip()
            if not val:
                raise UsageError("--z-band= requires a non-empty Z band")
            opts["z_band"] = val
        elif arg in ("--machine", "-m"):
            opts["machine"] = next_value("--machine")
        elif arg.startswith("--machine="):
            opts["machine"] = arg.split("=", 1)[1]
        elif arg == "--material":
            opts["material"] = next_value("--material")
        elif arg.startswith("--material="):
            opts["material"] = arg.split("=", 1)[1]
        elif arg == "--report":
            opts["report"] = next_value("--report")
        elif arg.startswith("--report="):
            opts["report"] = arg.split("=", 1)[1]
        elif arg in ("-o", "--output"):
            opts["output"] = next_value(arg)
        elif arg.startswith("--output="):
            opts["output"] = arg.split("=", 1)[1]
        elif arg == "--pause-at-z":
            opts["pause_at_z"].append(next_value("--pause-at-z"))
        elif arg.startswith("--pause-at-z="):
            opts["pause_at_z"].append(arg.split("=", 1)[1])
        elif arg == "--pause-message":
            opts["pause_message"] = next_value("--pause-message")
        elif arg.startswith("--pause-message="):
            opts["pause_message"] = arg.split("=", 1)[1]
        elif arg == "--verge-bin":
            opts["verge_bin"] = next_value("--verge-bin")
        elif arg.startswith("--verge-bin="):
            opts["verge_bin"] = arg.split("=", 1)[1]
        elif arg.startswith("-"):
            raise UsageError(f"Unknown option: {arg}")
        else:
            if opts["gcode_path"] is not None:
                raise UsageError(
                    f"Unexpected extra positional argument '{arg}' "
                    f"(already have input '{opts['gcode_path']}')"
                )
            opts["gcode_path"] = arg
        i += 1

    return opts


def _validate_wrapper_opts(opts: dict) -> list[str]:
    """Validate option combinations and return the list of enabled transform flags."""
    gcode_path = opts.get("gcode_path")
    if not gcode_path:
        raise UsageError(
            "Missing G-code file path. Slicers append the file path automatically "
            "as the last positional argument."
        )

    transform_flags = [
        flag
        for key, flag in (
            ("apply_painted", "--apply-painted"),
            ("bricklayers", "--bricklayers"),
            ("reverse_overhangs", "--reverse-overhangs"),
            ("auto_fan", "--auto-fan"),
            ("scarf", "--scarf"),
            ("fan_lookahead", "--fan-lookahead"),
            ("cooling", "--cooling"),
            ("travel_opt", "--travel-opt"),
            ("spiral_zhop", "--spiral-zhop"),
        )
        if opts.get(key)
    ]
    has_pauses = bool(opts.get("pause_at_z"))
    has_spec = bool(opts.get("spec"))
    has_texture = bool(opts.get("texture"))
    has_transforms = bool(transform_flags) or has_pauses or has_spec or has_texture

    if opts.get("verify_only") and has_transforms:
        active = list(transform_flags)
        if has_spec:
            active.append("--spec")
        if has_texture:
            active.append("--texture")
        if has_pauses:
            active.append("--pause-at-z")
        raise UsageError(
            "--verify-only cannot be combined with transform flags "
            f"({', '.join(active)})."
        )
    if opts.get("verify_only") and opts.get("no_verify"):
        raise UsageError("--verify-only cannot be combined with --no-verify.")
    if opts.get("verify_only") and opts.get("output"):
        raise UsageError("--verify-only cannot be combined with -o/--output.")

    return transform_flags


def build_verge_command(verge_bin: Path, opts: dict) -> list[str]:
    """Translate parsed wrapper options into the exact `verge` CLI argv list."""
    transform_flags = _validate_wrapper_opts(opts)
    gcode_path = opts["gcode_path"]

    # Pure --verify-only without --report runs `verge check`
    # (which executes both IR verification and raw G-code safety auditing).
    if opts.get("verify_only") and not opts.get("report"):
        cmd = [str(verge_bin), "check"]
        if opts.get("machine"):
            cmd.extend(["--machine", opts["machine"]])
        if opts.get("material"):
            cmd.extend(["--material", opts["material"]])
        cmd.append(str(gcode_path))
        return cmd

    cmd = [str(verge_bin), "postprocess"]
    if opts.get("no_verify"):
        cmd.append("--no-verify")
    cmd.extend(transform_flags)

    if opts.get("spec"):
        cmd.extend(["--spec", opts["spec"]])
    if opts.get("texture"):
        cmd.extend(["--texture", opts["texture"]])
    if opts.get("surface"):
        cmd.extend(["--surface", opts["surface"]])
    if opts.get("z_band"):
        cmd.extend(["--z-band", opts["z_band"]])

    for z_val in opts.get("pause_at_z", []):
        cmd.extend(["--pause-at-z", str(z_val)])
    if opts.get("pause_message"):
        cmd.extend(["--pause-message", opts["pause_message"]])
    if opts.get("machine"):
        cmd.extend(["--machine", opts["machine"]])
    if opts.get("material"):
        cmd.extend(["--material", opts["material"]])
    if opts.get("report"):
        cmd.extend(["--report", opts["report"]])
    if opts.get("output"):
        cmd.extend(["--output", opts["output"]])

    cmd.append(str(gcode_path))
    return cmd


def _try_import_verge():
    """Return the in-process `verge` module if `verge-3d` is installed, else None."""
    try:
        import verge as vg
    except ImportError:
        return None
    return vg


def _atomic_write_gcode(target: Path, gcode: str, source_3mf: Path | None = None) -> None:
    """Atomically write `gcode` to `target` (plain `.gcode` or `.gcode.3mf`)."""
    target_dir = target.parent
    target_dir.mkdir(parents=True, exist_ok=True)
    tmp_path: Path | None = None
    try:
        if target.suffix.lower() == ".3mf":
            base_3mf = source_3mf if source_3mf is not None else target
            with tempfile.NamedTemporaryFile(
                mode="wb",
                dir=target_dir,
                prefix=f".{target.name}.",
                suffix=".tmp",
                delete=False,
            ) as tmp_file:
                tmp_path = Path(tmp_file.name)

            with zipfile.ZipFile(base_3mf, "r") as zin:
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
                            f"No Metadata/plate_*.gcode entry found in 3MF archive: {base_3mf}"
                        )
                    plate_member = candidates[0]

                with zipfile.ZipFile(
                    tmp_path, "w", compression=zipfile.ZIP_DEFLATED
                ) as zout:
                    for info in zin.infolist():
                        if info.filename == plate_member:
                            zout.writestr(info, gcode.encode("utf-8"))
                        else:
                            zout.writestr(info, zin.read(info.filename))
        else:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=target_dir,
                prefix=f".{target.name}.",
                suffix=".tmp",
                delete=False,
            ) as tmp_file:
                tmp_path = Path(tmp_file.name)
                tmp_file.write(gcode)
                tmp_file.flush()

        os.replace(tmp_path, target)
        tmp_path = None
    finally:
        if tmp_path is not None:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass


def _parse_z_band(
    spec: str, z_range: tuple[float, float] | None = None
) -> tuple[float, float]:
    """Parse a `--z-band <min..max>` spec (mm or %) into `(z_min_mm, z_max_mm)`."""
    parts = spec.split("..")
    if len(parts) != 2:
        raise ValueError(
            f"Invalid --z-band '{spec}'. Expected '<min>..<max>' (e.g. '10..40' or '25%..75%')."
        )

    def _parse_bound(raw: str) -> float:
        token = raw.strip()
        if not token:
            raise ValueError(f"Empty bound in --z-band '{spec}'")
        if token.endswith("%"):
            pct = float(token[:-1].strip())
            if z_range is None:
                raise ValueError(
                    f"Cannot resolve percentage --z-band '{spec}' without program Z range"
                )
            z_lo, z_hi = z_range
            return z_lo + (z_hi - z_lo) * (pct / 100.0)
        return float(token)

    z0 = _parse_bound(parts[0])
    z1 = _parse_bound(parts[1])
    if z0 > z1:
        raise ValueError(f"Invalid --z-band '{spec}': min ({z0}) exceeds max ({z1})")
    return (z0, z1)


def _run_in_process_verge(
    vg: Any,
    opts: dict,
    env_map: Mapping[str, str],
    out,
    err,
) -> int:
    """Fallback execution using the in-process `verge-3d` Python package."""
    try:
        _validate_wrapper_opts(opts)
    except UsageError as exc:
        err.write(f"[verge-postprocess] Argument error: {exc}\n")
        return 2

    gcode_path = Path(opts["gcode_path"])

    try:
        machine = None
        if opts.get("machine"):
            m_arg = opts["machine"]
            m_path = Path(m_arg).expanduser()
            machine = (
                vg.Machine.from_json(m_path)
                if m_path.is_file()
                else vg.Machine.preset(m_arg)
            )

        if opts.get("apply_painted"):
            prog, _paint_rep = vg.Program.apply_painted(
                gcode_path, machine=machine, material=opts.get("material")
            )
        else:
            prog = vg.Program.load(gcode_path, machine=machine)
            if opts.get("material"):
                prog.machine = prog.machine.with_material(opts["material"])

        if opts.get("verify_only"):
            report = prog.verify()
            if opts.get("report"):
                Path(opts["report"]).write_text(
                    json.dumps(report.to_dict(), indent=2), encoding="utf-8"
                )

            summary = f"[verge-postprocess] In-process verge-3d [{prog.machine.name}]\n{report.summary()}\n"
            if not report.ok:
                err.write(summary)
                return 1
            out.write(summary)
            return 0

        if opts.get("spec"):
            apply_spec_fn = getattr(prog, "apply_spec", None)
            if apply_spec_fn is None:
                raise RuntimeError(
                    "--spec requires the `verge` CLI binary or a `verge-3d` version with Program.apply_spec"
                )
            res = apply_spec_fn(opts["spec"])
            prog = res[0] if isinstance(res, tuple) else res

        if opts.get("texture"):
            apply_texture_fn = getattr(prog, "apply_texture", None)
            if apply_texture_fn is None:
                raise RuntimeError(
                    "--texture requires the `verge` CLI binary or a `verge-3d` version with Program.apply_texture"
                )
            z_band = None
            if opts.get("z_band"):
                z_range_fn = getattr(prog, "z_range", None)
                z_range = z_range_fn() if callable(z_range_fn) else None
                z_band = _parse_z_band(opts["z_band"], z_range=z_range)
            surface = opts.get("surface") or "all"
            res = apply_texture_fn(opts["texture"], surface=surface, z_band=z_band)
            prog = res[0] if isinstance(res, tuple) else res

        for z_val in opts.get("pause_at_z", []):
            prog = prog.insert_pause(float(z_val), message=opts.get("pause_message"))

        compile_kwargs: dict[str, Any] = {
            "bricklayers": bool(opts.get("bricklayers")),
            "reverse_overhangs": bool(opts.get("reverse_overhangs")),
            "auto_fan": bool(opts.get("auto_fan")),
            "spiral_z_hop": bool(opts.get("spiral_zhop")),
        }
        if opts.get("scarf"):
            compile_kwargs["enable_scarf_seam"] = True
        if opts.get("fan_lookahead"):
            compile_kwargs["enable_fan_lookahead"] = True
        if opts.get("cooling"):
            compile_kwargs["enable_cooling_pass"] = True
        if opts.get("travel_opt"):
            compile_kwargs["enable_island_ordering"] = True
            compile_kwargs["enable_combing"] = True

        compiled = prog.compile(**compile_kwargs)

        report = None
        if not opts.get("no_verify"):
            report = prog.verify(compiled)
            if opts.get("report"):
                Path(opts["report"]).write_text(
                    json.dumps(report.to_dict(), indent=2), encoding="utf-8"
                )
            if not report.ok:
                err.write(
                    f"[verge-postprocess] In-process verge-3d failed [{prog.machine.name}]\n"
                    f"{report.summary()}\n"
                )
                return 1

        output_path = Path(opts["output"]) if opts.get("output") else gcode_path
        _atomic_write_gcode(
            output_path,
            compiled.gcode,
            source_3mf=gcode_path if gcode_path.suffix.lower() == ".3mf" else None,
        )

        if report is not None:
            out.write(
                f"[verge-postprocess] In-process verge-3d [{prog.machine.name}]\n"
                f"{report.summary()}\n"
            )
        else:
            out.write(
                f"[verge-postprocess] In-process verge-3d compiled [{prog.machine.name}] -> {output_path}\n"
            )
        return 0
    except Exception as exc:
        err.write(f"[verge-postprocess] In-process verge-3d error: {exc}\n")
        return 1


def _format_failure_diagnostic(
    cmd: Sequence[str],
    returncode: int,
    stdout: str,
    stderr: str,
    env: Mapping[str, str],
) -> str:
    """Format a clear, actionable stderr message for slicer error dialogs."""
    slic3r_keys = sorted(k for k in env if k.startswith("SLIC3R_"))
    lines = [
        f"[verge-postprocess] Verge failed (exit code {returncode}).",
        f"[verge-postprocess] Command: {' '.join(cmd)}",
    ]
    if slic3r_keys:
        preview_keys = ", ".join(slic3r_keys[:6])
        suffix = f" (+{len(slic3r_keys) - 6} more)" if len(slic3r_keys) > 6 else ""
        lines.append(f"[verge-postprocess] Slicer env detected: {preview_keys}{suffix}")

    stderr_clean = stderr.strip()
    stdout_clean = stdout.strip()
    if stderr_clean:
        lines.append("[verge-postprocess] --- verge stderr ---")
        lines.append(stderr_clean)
    if stdout_clean:
        lines.append("[verge-postprocess] --- verge stdout ---")
        lines.append(stdout_clean)
    if not stderr_clean and not stdout_clean:
        lines.append(
            "[verge-postprocess] Verge produced no output. Check that the binary is "
            "executable and the input G-code path is readable."
        )
    return "\n".join(lines) + "\n"


def run_postprocess(
    argv: Sequence[str],
    *,
    env: Mapping[str, str] | None = None,
    stdout_stream=None,
    stderr_stream=None,
    runner=None,
) -> int:
    """Main entry point returning a process exit code."""
    out = sys.stdout if stdout_stream is None else stdout_stream
    err = sys.stderr if stderr_stream is None else stderr_stream
    env_map = dict(os.environ if env is None else env)
    run_fn = subprocess.run if runner is None else runner

    try:
        opts = parse_wrapper_args(argv)
    except UsageError as exc:
        err.write(f"[verge-postprocess] Argument error: {exc}\n")
        err.write("[verge-postprocess] Run with --help for usage.\n")
        return 2

    if opts["help"]:
        _print_help(out)
        return 0

    gcode_path = opts.get("gcode_path")
    if not gcode_path:
        err.write(
            "[verge-postprocess] Error: missing G-code file path argument.\n"
            "Configure this script in your slicer's Post-processing scripts field "
            "(the slicer automatically appends the G-code file path).\n"
        )
        return 2

    if not Path(gcode_path).is_file():
        err.write(
            f"[verge-postprocess] Error: G-code file not found: {gcode_path}\n"
        )
        return 1

    explicit_requested = bool(opts.get("verge_bin")) or bool(
        env_map.get("VERGE_BIN", "").strip()
    )
    try:
        verge_bin = find_verge_binary(explicit_bin=opts.get("verge_bin"), env=env_map)
    except FileNotFoundError as exc:
        if not explicit_requested:
            vg = _try_import_verge()
            if vg is not None:
                return _run_in_process_verge(vg, opts, env_map, out, err)
            err.write(
                f"[verge-postprocess] Error: {exc}\n"
                "[verge-postprocess] Tip: You can also run without the CLI binary by "
                "installing `verge-3d>=0.2.0` (`pip install \"verge-3d>=0.2.0\"`) into "
                "this Python environment.\n"
            )
            return 1
        err.write(f"[verge-postprocess] Error: {exc}\n")
        return 1

    try:
        cmd = build_verge_command(verge_bin, opts)
    except UsageError as exc:
        err.write(f"[verge-postprocess] Argument error: {exc}\n")
        return 2

    try:
        completed = run_fn(
            cmd,
            env=env_map,
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        err.write(
            f"[verge-postprocess] Error launching '{verge_bin}': {exc}\n"
        )
        return 1

    if completed.returncode != 0:
        err.write(
            _format_failure_diagnostic(
                cmd,
                completed.returncode,
                completed.stdout or "",
                completed.stderr or "",
                env_map,
            )
        )
        return completed.returncode

    if completed.stdout:
        out.write(completed.stdout)
    if completed.stderr:
        err.write(completed.stderr)
    return 0


def main() -> int:
    return run_postprocess(sys.argv[1:])


if __name__ == "__main__":
    raise SystemExit(main())
