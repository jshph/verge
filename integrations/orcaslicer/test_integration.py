"""Unit tests for the OrcaSlicer / PrusaSlicer Verge integration."""

from __future__ import annotations

import importlib
import io
import json
import os
import stat
import subprocess
import sys
import types
from pathlib import Path
from unittest import mock

import pytest

INTEGRATION_DIR = Path(__file__).resolve().parent
if str(INTEGRATION_DIR) not in sys.path:
    sys.path.insert(0, str(INTEGRATION_DIR))

import verge_postprocess as vp  # noqa: E402


# ---------------------------------------------------------------------------
# Binary discovery tests
# ---------------------------------------------------------------------------


def test_find_verge_binary_prefers_explicit_flag(tmp_path: Path) -> None:
    fake_bin = tmp_path / "custom-verge"
    fake_bin.write_text("#!/bin/sh\n", encoding="utf-8")

    found = vp.find_verge_binary(
        explicit_bin=str(fake_bin),
        env={"VERGE_BIN": str(tmp_path / "other")},
        which_fn=lambda *a, **kw: None,
    )
    assert found == fake_bin


def test_find_verge_binary_uses_verge_bin_env(tmp_path: Path) -> None:
    fake_bin = tmp_path / "verge"
    fake_bin.write_text("#!/bin/sh\n", encoding="utf-8")

    found = vp.find_verge_binary(
        env={"VERGE_BIN": str(fake_bin)},
        which_fn=lambda *a, **kw: None,
    )
    assert found == fake_bin


def test_find_verge_binary_errors_when_verge_bin_env_missing_file(tmp_path: Path) -> None:
    missing = tmp_path / "does-not-exist"
    with pytest.raises(FileNotFoundError, match="VERGE_BIN"):
        vp.find_verge_binary(
            env={"VERGE_BIN": str(missing)},
            which_fn=lambda *a, **kw: "/usr/bin/verge",
        )


def test_find_verge_binary_uses_path(tmp_path: Path) -> None:
    found = vp.find_verge_binary(
        env={"PATH": "/usr/local/bin"},
        home_dir=tmp_path,
        script_dir=tmp_path,
        is_windows=False,
        which_fn=lambda name, path=None: "/usr/local/bin/verge" if name == "verge" else None,
    )
    assert found == Path("/usr/local/bin/verge")


def test_find_verge_binary_uses_unix_cargo_bin(tmp_path: Path) -> None:
    cargo_bin = tmp_path / ".cargo" / "bin" / "verge"
    cargo_bin.parent.mkdir(parents=True)
    cargo_bin.write_text("", encoding="utf-8")

    found = vp.find_verge_binary(
        env={},
        home_dir=tmp_path,
        script_dir=tmp_path / "scripts",
        is_windows=False,
        which_fn=lambda *a, **kw: None,
    )
    assert found == cargo_bin


def test_find_verge_binary_uses_windows_userprofile_cargo_bin(tmp_path: Path) -> None:
    win_bin = tmp_path / ".cargo" / "bin" / "verge.exe"
    win_bin.parent.mkdir(parents=True)
    win_bin.write_text("", encoding="utf-8")

    found = vp.find_verge_binary(
        env={"USERPROFILE": str(tmp_path)},
        home_dir=tmp_path / "other-home",
        script_dir=tmp_path / "scripts",
        is_windows=True,
        which_fn=lambda *a, **kw: None,
    )
    assert found == win_bin


def test_find_verge_binary_falls_back_to_beside_script(tmp_path: Path) -> None:
    script_dir = tmp_path / "plugin"
    script_dir.mkdir()
    beside = script_dir / "verge"
    beside.write_text("", encoding="utf-8")

    found = vp.find_verge_binary(
        env={},
        home_dir=tmp_path / "empty-home",
        script_dir=script_dir,
        is_windows=False,
        which_fn=lambda *a, **kw: None,
    )
    assert found == beside


def test_find_verge_binary_not_found_lists_searched_locations(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError) as exc_info:
        vp.find_verge_binary(
            env={},
            home_dir=tmp_path / "home",
            script_dir=tmp_path / "scripts",
            is_windows=False,
            which_fn=lambda *a, **kw: None,
        )
    msg = str(exc_info.value)
    assert "VERGE_BIN" in msg
    assert ".cargo" in msg


# ---------------------------------------------------------------------------
# Argument parsing & command construction tests
# ---------------------------------------------------------------------------


def test_build_command_verify_only_uses_verge_check(tmp_path: Path) -> None:
    gcode = tmp_path / "benchy.gcode"
    opts = vp.parse_wrapper_args(["--verify-only", "--machine", "p1s", "--material", "pla", str(gcode)])
    cmd = vp.build_verge_command(Path("/bin/verge"), opts)
    assert cmd == ["/bin/verge", "check", "--machine", "p1s", "--material", "pla", str(gcode)]


def test_build_command_presets_forwarded(tmp_path: Path) -> None:
    gcode = tmp_path / "plate_1.gcode.3mf"
    opts = vp.parse_wrapper_args(
        ["--bricklayers", "--reverse-overhangs", "--auto-fan", str(gcode)]
    )
    cmd = vp.build_verge_command(Path("/bin/verge"), opts)
    assert cmd == [
        "/bin/verge",
        "postprocess",
        "--bricklayers",
        "--reverse-overhangs",
        "--auto-fan",
        str(gcode),
    ]


def test_build_command_apply_painted_forwarded(tmp_path: Path) -> None:
    gcode = tmp_path / "painted.gcode"
    opts = vp.parse_wrapper_args(["--apply-painted", "--auto-fan", str(gcode)])
    cmd = vp.build_verge_command(Path("/bin/verge"), opts)
    assert cmd == [
        "/bin/verge",
        "postprocess",
        "--apply-painted",
        "--auto-fan",
        str(gcode),
    ]


def test_build_command_texture_surface_and_z_band_forwarded(tmp_path: Path) -> None:
    gcode = tmp_path / "part.gcode"
    opts1 = vp.parse_wrapper_args(
        ["--texture", "oak", "--surface", "walls", "--z-band", "10..40", str(gcode)]
    )
    cmd1 = vp.build_verge_command(Path("/bin/verge"), opts1)
    assert cmd1 == [
        "/bin/verge",
        "postprocess",
        "--texture",
        "oak",
        "--surface",
        "walls",
        "--z-band",
        "10..40",
        str(gcode),
    ]

    opts2 = vp.parse_wrapper_args(
        ["--texture=knurl", "--surface=top", "--z-band=25%..75%", str(gcode)]
    )
    cmd2 = vp.build_verge_command(Path("/bin/verge"), opts2)
    assert cmd2 == [
        "/bin/verge",
        "postprocess",
        "--texture",
        "knurl",
        "--surface",
        "top",
        "--z-band",
        "25%..75%",
        str(gcode),
    ]


def test_build_command_spec_forwarded(tmp_path: Path) -> None:
    gcode = tmp_path / "part.gcode"
    spec = tmp_path / "patch.json"

    opts1 = vp.parse_wrapper_args(["--spec", str(spec), str(gcode)])
    cmd1 = vp.build_verge_command(Path("/bin/verge"), opts1)
    assert cmd1 == ["/bin/verge", "postprocess", "--spec", str(spec), str(gcode)]

    opts2 = vp.parse_wrapper_args([f"--spec={spec}", str(gcode)])
    cmd2 = vp.build_verge_command(Path("/bin/verge"), opts2)
    assert cmd2 == ["/bin/verge", "postprocess", "--spec", str(spec), str(gcode)]


def test_parse_rejects_removed_preview_flags(tmp_path: Path) -> None:
    gcode = tmp_path / "part.gcode"
    for flag in ("--preview", "--preview=out.html", "--preview-path", "--preview-path=out.html"):
        with pytest.raises(vp.UsageError, match="Unknown option"):
            vp.parse_wrapper_args([flag, str(gcode)])


def test_build_command_rejects_verify_only_with_transforms(tmp_path: Path) -> None:
    for extra in (
        ["--bricklayers"],
        ["--apply-painted"],
        ["--texture", "oak"],
        ["--spec", str(tmp_path / "spec.json")],
    ):
        opts = vp.parse_wrapper_args(["--verify-only", *extra, str(tmp_path / "a.gcode")])
        with pytest.raises(vp.UsageError, match="--verify-only cannot be combined"):
            vp.build_verge_command(Path("/bin/verge"), opts)


# ---------------------------------------------------------------------------
# Error surfacing & SLIC3R_* env forwarding tests
# ---------------------------------------------------------------------------


def test_run_postprocess_forwards_slic3r_env_and_surfaces_failure_diagnostics(
    tmp_path: Path,
) -> None:
    gcode = tmp_path / "test.gcode"
    gcode.write_text("G28\n", encoding="utf-8")
    fake_bin = tmp_path / "verge"
    fake_bin.write_text("", encoding="utf-8")

    captured: dict = {}

    def fake_runner(cmd, *, env, capture_output, text, check):
        captured["cmd"] = cmd
        captured["env"] = env
        return subprocess.CompletedProcess(
            args=cmd,
            returncode=1,
            stdout="Verge Check: test.gcode\nFAIL (1 error): X=310.0 out of bed bounds\n",
            stderr="[verge] Inferred machine: Bambu Lab P1S\n",
        )

    out_buf = io.StringIO()
    err_buf = io.StringIO()
    rc = vp.run_postprocess(
        ["--verify-only", str(gcode)],
        env={
            "VERGE_BIN": str(fake_bin),
            "SLIC3R_PRINTER_MODEL": "Bambu Lab P1S",
            "SLIC3R_FILAMENT_TYPE": "PLA",
        },
        stdout_stream=out_buf,
        stderr_stream=err_buf,
        runner=fake_runner,
    )

    assert rc == 1
    assert captured["env"]["SLIC3R_PRINTER_MODEL"] == "Bambu Lab P1S"
    assert captured["env"]["SLIC3R_FILAMENT_TYPE"] == "PLA"
    err_text = err_buf.getvalue()
    assert "Verge failed (exit code 1)" in err_text
    assert "X=310.0 out of bed bounds" in err_text
    assert "Inferred machine: Bambu Lab P1S" in err_text
    assert "SLIC3R_PRINTER_MODEL" in err_text


def test_run_postprocess_missing_gcode_file_gives_clear_stderr(tmp_path: Path) -> None:
    err_buf = io.StringIO()
    rc = vp.run_postprocess(
        ["--verify-only", str(tmp_path / "missing.gcode")],
        env={},
        stderr_stream=err_buf,
    )
    assert rc == 1
    assert "G-code file not found" in err_buf.getvalue()


@pytest.mark.skipif(os.name == "nt", reason="POSIX executable mock script test")
def test_end_to_end_subprocess_with_mock_verge(tmp_path: Path) -> None:
    record_file = tmp_path / "invocation.json"
    mock_verge = tmp_path / "verge"
    mock_verge.write_text(
        f"""#!{sys.executable}
import json, os, sys
payload = {{
    "argv": sys.argv[1:],
    "slic3r": {{k: v for k, v in os.environ.items() if k.startswith("SLIC3R_")}},
}}
with open({str(record_file)!r}, "w", encoding="utf-8") as f:
    json.dump(payload, f)
sys.stderr.write("[verge] OK\\n")
""",
        encoding="utf-8",
    )
    mock_verge.chmod(mock_verge.stat().st_mode | stat.S_IXUSR)

    gcode = tmp_path / "part.gcode"
    gcode.write_text("G1 X10 Y10 E1.0\n", encoding="utf-8")

    env = os.environ.copy()
    env["VERGE_BIN"] = str(mock_verge)
    env["SLIC3R_PRINTER_MODEL"] = "Voron 2.4"

    proc = subprocess.run(
        [
            sys.executable,
            str(INTEGRATION_DIR / "verge_postprocess.py"),
            "--bricklayers",
            "--reverse-overhangs",
            "--auto-fan",
            str(gcode),
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )

    assert proc.returncode == 0, proc.stderr
    assert "[verge] OK" in proc.stderr
    recorded = json.loads(record_file.read_text(encoding="utf-8"))
    assert recorded["argv"] == [
        "postprocess",
        "--bricklayers",
        "--reverse-overhangs",
        "--auto-fan",
        str(gcode),
    ]
    assert recorded["slic3r"] == {"SLIC3R_PRINTER_MODEL": "Voron 2.4"}


# ---------------------------------------------------------------------------
# OrcaSlicer 2.5+ native Python plugin tests (stubbed `orca` module)
# ---------------------------------------------------------------------------


def _make_stub_orca_module():
    orca_mod = types.ModuleType("orca")
    registered_plugins: list = []
    registered_capabilities: list = []

    class PluginResult:
        FatalError = "FatalError"
        RecoverableError = "RecoverableError"

    class ExecutionResult:
        def __init__(self, ok: bool, message: str = "", status: str = "") -> None:
            self.ok = ok
            self.message = message
            self.status = status

        @classmethod
        def success(cls, message: str = "") -> "ExecutionResult":
            return cls(True, message)

        @classmethod
        def failure(cls, status: str, message: str, data: str = "") -> "ExecutionResult":
            if status not in (PluginResult.FatalError, PluginResult.RecoverableError):
                raise TypeError("failure() requires (orca.PluginResult, message: str)")
            return cls(False, message, status=status)

    class Base:
        pass

    class Step:
        posSlice = "posSlice"
        posPerimeters = "posPerimeters"
        psGCodePostProcess = "psGCodePostProcess"

    class SlicingPipelineCapabilityBase:
        pass

    slicing_mod = types.SimpleNamespace(
        Step=Step,
        SlicingPipelineCapabilityBase=SlicingPipelineCapabilityBase,
    )

    def plugin_decorator(cls):
        registered_plugins.append(cls)
        return cls

    def register_capability(cap_cls):
        registered_capabilities.append(cap_cls)

    orca_mod.PluginResult = PluginResult
    orca_mod.ExecutionResult = ExecutionResult
    orca_mod.base = Base
    orca_mod.slicing = slicing_mod
    orca_mod.plugin = plugin_decorator
    orca_mod.register_capability = register_capability
    orca_mod._registered_plugins = registered_plugins
    orca_mod._registered_capabilities = registered_capabilities
    return orca_mod


SAMPLE_VALID_GCODE = """\
; generated by OrcaSlicer 2.5.0
; printer_model = Bambu Lab A1 mini
; filament_type = PLA
; nozzle_diameter = 0.4
M104 S215
M140 S60
G28
M83
G90
;LAYER_CHANGE
;Z:0.2
;HEIGHT:0.2
;TYPE:Outer wall
G0 X50.0 Y50.0 Z0.2 F9000
G1 X70.0 Y50.0 E0.665 F1800
G1 X70.0 Y70.0 E0.665 F1800
G1 X50.0 Y70.0 E0.665 F1800
G1 X50.0 Y50.0 E0.665 F1800
;TYPE:Inner wall
G0 X50.5 Y50.5 Z0.2 F9000
G1 X69.5 Y50.5 E0.632 F1800
G1 X69.5 Y69.5 E0.632 F1800
G1 X50.5 Y69.5 E0.632 F1800
G1 X50.5 Y50.5 E0.632 F1800
;LAYER_CHANGE
;Z:0.4
;HEIGHT:0.2
;TYPE:Outer wall
G0 X50.0 Y50.0 Z0.4 F9000
G1 X70.0 Y50.0 E0.665 F1800
G1 X70.0 Y70.0 E0.665 F1800
G1 X50.0 Y70.0 E0.665 F1800
G1 X50.0 Y50.0 E0.665 F1800
"""

SAMPLE_UNSAFE_GCODE = SAMPLE_VALID_GCODE.replace("X70.0", "X999.0")


def _load_plugin_with_stub_orca():
    stub_orca = _make_stub_orca_module()
    with mock.patch.dict(sys.modules, {"orca": stub_orca}):
        sys.modules.pop("verge_orca_plugin", None)
        plugin_mod = importlib.import_module("verge_orca_plugin")
    return stub_orca, plugin_mod


def test_orca_25_plugin_pep723_metadata_and_background_thread_safety() -> None:
    source = (INTEGRATION_DIR / "verge_orca_plugin.py").read_text(encoding="utf-8")
    assert 'dependencies = ["verge-3d>=' in source
    assert "import subprocess" not in source
    assert "orca.host.ui" not in source.split('"""', 2)[-1]


def test_orca_25_plugin_registers_capabilities_and_skips_other_steps() -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()

    assert plugin_mod.VergePlugin in stub_orca._registered_plugins
    plugin_mod.VergePlugin().register_capabilities()
    assert stub_orca._registered_capabilities == [
        plugin_mod.VergePaintCapability,
        plugin_mod.VergeDisplacedSafetyCapability,
        plugin_mod.VergeConformalTopCapability,
        plugin_mod.VergeVerifyCapability,
        plugin_mod.VergeBricklayersCapability,
        plugin_mod.VergeOverhangsAutoFanCapability,
    ]

    assert "Painted" in plugin_mod.VergePaintCapability().get_name()
    assert "Displaced" in plugin_mod.VergeDisplacedSafetyCapability().get_name()
    assert "Conformal Top Skin" in plugin_mod.VergeConformalTopCapability().get_name()
    assert "Pre-Flight Safety" in plugin_mod.VergeVerifyCapability().get_name()
    assert "BrickLayers" in plugin_mod.VergeBricklayersCapability().get_name()
    assert "Reverse Overhangs" in plugin_mod.VergeOverhangsAutoFanCapability().get_name()

    # Non-postprocess steps must be a fast no-op.
    slice_ctx = types.SimpleNamespace(
        step=stub_orca.slicing.Step.posSlice, gcode_path=None
    )
    for cap_cls in stub_orca._registered_capabilities:
        res_skip = cap_cls().execute(slice_ctx)
        assert res_skip.ok is True


def test_orca_25_plugin_real_in_process_verify_pass_and_fail(tmp_path: Path) -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergeVerifyCapability()

    valid_gcode = tmp_path / "valid.gcode"
    valid_gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    res_ok = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(valid_gcode),
        )
    )
    assert res_ok.ok is True, res_ok.message
    assert "Verification: PASS" in res_ok.message
    assert valid_gcode.read_text(encoding="utf-8") == SAMPLE_VALID_GCODE

    unsafe_gcode = tmp_path / "unsafe.gcode"
    unsafe_gcode.write_text(SAMPLE_UNSAFE_GCODE, encoding="utf-8")
    res_fail = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(unsafe_gcode),
        )
    )
    assert res_fail.ok is False
    assert "Verification: FAIL" in res_fail.message
    assert "outside_printable_area" in res_fail.message
    assert unsafe_gcode.read_text(encoding="utf-8") == SAMPLE_UNSAFE_GCODE


def test_orca_25_plugin_real_in_process_paint_to_texture(tmp_path: Path) -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergePaintCapability()

    painted_gcode = (
        "; generated by OrcaSlicer 2.5.0\n"
        "; printer_model = Bambu Lab P1S 0.4 nozzle\n"
        "; filament_type = PLA\n"
        "; nozzle_diameter = 0.4\n"
        "; filament_settings_id = \"Generic PLA\";\"Verge: Oak\"\n"
        "M104 S215\n"
        "M140 S60\n"
        "G28\n"
        "M83\n"
        "G90\n"
        ";LAYER_CHANGE\n"
        ";Z:0.2\n"
        ";HEIGHT:0.2\n"
        ";TYPE:Outer wall\n"
        "G0 X118.0 Y118.0 Z0.2 F9000\n"
        "G1 X138.0 Y118.0 E0.665 F1800\n"
        "G1 X138.0 Y138.0 E0.665 F1800\n"
        "G1 X118.0 Y138.0 E0.665 F1800\n"
        "G1 X118.0 Y118.0 E0.665 F1800\n"
        ";LAYER_CHANGE\n"
        ";Z:0.6\n"
        ";HEIGHT:0.2\n"
        "T1\n"
        "; VERGE:TEXTURE=oak\n"
        ";TYPE:Outer wall\n"
        "G0 X118.0 Y118.0 Z0.6 F9000\n"
        "G1 X138.0 Y118.0 E0.665 F1800\n"
        "G1 X138.0 Y138.0 E0.665 F1800\n"
        "G1 X118.0 Y138.0 E0.665 F1800\n"
        "G1 X118.0 Y118.0 E0.665 F1800\n"
        "T0\n"
    )
    gcode_file = tmp_path / "painted_oak.gcode"
    gcode_file.write_text(painted_gcode, encoding="utf-8")

    res = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(gcode_file),
        )
    )
    assert res.ok is True, res.message
    assert "Painted:" in res.message
    assert "virtual toolchange(s) stripped" in res.message
    out_text = gcode_file.read_text(encoding="utf-8")
    assert "\nT1\n" not in out_text
    assert ";WIDTH:" in out_text
    assert ";HEIGHT:" in out_text


def test_orca_25_plugin_real_in_process_bricklayers_atomic_write_and_no_corrupt_on_fail(
    tmp_path: Path,
) -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergeBricklayersCapability()

    valid_gcode = tmp_path / "brick.gcode"
    valid_gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    res_ok = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(valid_gcode),
        )
    )
    assert res_ok.ok is True, res_ok.message
    assert "Verification: PASS" in res_ok.message
    assert "written atomically" in res_ok.message
    rewritten = valid_gcode.read_text(encoding="utf-8")
    assert rewritten != SAMPLE_VALID_GCODE
    assert "G1 " in rewritten
    # No stray temp files left behind
    assert [p.name for p in tmp_path.iterdir()] == ["brick.gcode"]

    unsafe_gcode = tmp_path / "brick_unsafe.gcode"
    unsafe_gcode.write_text(SAMPLE_UNSAFE_GCODE, encoding="utf-8")
    res_fail = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(unsafe_gcode),
        )
    )
    assert res_fail.ok is False
    assert "outside_printable_area" in res_fail.message
    assert "left untouched" in res_fail.message
    # Critical: failed verification must never corrupt the original G-code
    assert unsafe_gcode.read_text(encoding="utf-8") == SAMPLE_UNSAFE_GCODE


def test_orca_25_plugin_real_in_process_overhangs_and_autofan(tmp_path: Path) -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergeOverhangsAutoFanCapability()

    valid_gcode = tmp_path / "overhangs.gcode"
    valid_gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    res_ok = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(valid_gcode),
        )
    )
    assert res_ok.ok is True, res_ok.message
    assert "Verification: PASS" in res_ok.message
    assert "written atomically" in res_ok.message
    assert valid_gcode.read_text(encoding="utf-8") != SAMPLE_VALID_GCODE


def test_orca_25_plugin_graceful_error_when_verge_missing_or_gcode_missing(
    tmp_path: Path,
) -> None:
    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergeVerifyCapability()

    res_missing = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(tmp_path / "does_not_exist.gcode"),
        )
    )
    assert res_missing.ok is False
    assert "not found" in res_missing.message

    gcode = tmp_path / "valid.gcode"
    gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    with mock.patch.dict(sys.modules, {"verge": None}):
        res_no_verge = cap.execute(
            types.SimpleNamespace(
                step=stub_orca.slicing.Step.psGCodePostProcess,
                gcode_path=str(gcode),
            )
        )
    assert res_no_verge.ok is False
    assert "verge-3d>=" in res_no_verge.message


def test_orca_25_plugin_conformal_top_3mf_and_plain_gcode(tmp_path: Path) -> None:
    import math
    import zipfile

    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    cap = plugin_mod.VergeConformalTopCapability()

    # 1. Plain .gcode without an embedded or sibling 3MF mesh must succeed gracefully
    plain_gcode = tmp_path / "plain.gcode"
    plain_gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    res_plain = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(plain_gcode),
        )
    )
    assert res_plain.ok is True, res_plain.message
    assert ".3mf" in res_plain.message
    assert "--mesh" in res_plain.message
    assert plain_gcode.read_text(encoding="utf-8") == SAMPLE_VALID_GCODE

    # 2. .gcode.3mf with baked 3D/3dmodel.model dome mesh + matching planar layers
    xmin, xmax, ymin, ymax = 50.0, 70.0, 50.0, 70.0
    cx, cy, hx, hy = 60.0, 60.0, 10.0, 10.0

    def z_top(x: float, y: float) -> float:
        return 1.6 + 1.2 * math.cos(0.5 * math.pi * (x - cx) / hx) * math.cos(
            0.5 * math.pi * (y - cy) / hy
        )

    gcode_lines = [
        "; generated by OrcaSlicer 2.5.0",
        "; printer_model = Bambu Lab A1 mini",
        "; filament_type = PLA",
        "; nozzle_diameter = 0.4",
        "M104 S215",
        "M140 S60",
        "G28",
        "M83",
        "G90",
    ]
    for layer in range(14):
        z = (layer + 1) * 0.20
        gcode_lines.extend(
            [
                ";LAYER_CHANGE",
                f";Z:{z:.2f}",
                ";HEIGHT:0.2",
                ";TYPE:Outer wall",
                f"G0 X{xmin:.1f} Y{ymin:.1f} Z{z:.2f} F9000",
                f"G1 X{xmax:.1f} Y{ymin:.1f} E0.665 F1800",
                f"G1 X{xmax:.1f} Y{ymax:.1f} E0.665 F1800",
                f"G1 X{xmin:.1f} Y{ymax:.1f} E0.665 F1800",
                f"G1 X{xmin:.1f} Y{ymin:.1f} E0.665 F1800",
            ]
        )
    dome_gcode = "\n".join(gcode_lines) + "\n"

    nx, ny = 10, 10
    dx, dy = (xmax - xmin) / nx, (ymax - ymin) / ny
    verts: list[str] = []
    faces: list[str] = []
    idx = 0

    def add_tri(a, b, c) -> None:
        nonlocal idx
        for x, y, z in (a, b, c):
            verts.append(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}" />')
        faces.append(f'<triangle v1="{idx}" v2="{idx + 1}" v3="{idx + 2}" />')
        idx += 3

    for iy in range(ny):
        y0, y1 = ymin + iy * dy, ymin + (iy + 1) * dy
        for ix in range(nx):
            x0, x1 = xmin + ix * dx, xmin + (ix + 1) * dx
            z00, z10, z11, z01 = z_top(x0, y0), z_top(x1, y0), z_top(x1, y1), z_top(x0, y1)
            add_tri((x0, y0, z00), (x1, y0, z10), (x1, y1, z11))
            add_tri((x0, y0, z00), (x1, y1, z11), (x0, y1, z01))
            add_tri((x0, y0, 0.0), (x1, y1, 0.0), (x1, y0, 0.0))
            add_tri((x0, y0, 0.0), (x0, y1, 0.0), (x1, y1, 0.0))

    model_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
        '  <resources><object id="1" type="model"><mesh>\n'
        f'    <vertices>{"".join(verts)}</vertices>\n'
        f'    <triangles>{"".join(faces)}</triangles>\n'
        '  </mesh></object></resources>\n'
        '  <build><item objectid="1" /></build>\n'
        '</model>\n'
    )

    threemf = tmp_path / "dome.gcode.3mf"
    with zipfile.ZipFile(threemf, "w") as zf:
        zf.writestr("Metadata/plate_1.gcode", dome_gcode)
        zf.writestr("3D/3dmodel.model", model_xml)

    res_3mf = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            gcode_path=str(threemf),
        )
    )
    assert res_3mf.ok is True, res_3mf.message
    assert "Conformal top skin:" in res_3mf.message
    assert "pattern=" in res_3mf.message
    assert "perimeters=" in res_3mf.message
    assert "Verification: PASS" in res_3mf.message
    assert "written atomically" in res_3mf.message

    with zipfile.ZipFile(threemf, "r") as zf:
        assert "3D/3dmodel.model" in zf.namelist()
        rewritten = zf.read("Metadata/plate_1.gcode").decode("utf-8")
    assert rewritten != dome_gcode
    assert "G1 " in rewritten


def test_orca_25_plugin_conformal_top_live_ctx_print_capture(tmp_path: Path) -> None:
    """Capture live displaced mesh from Orca 2.5.4 `ctx.print` at `psSkirtBrim` and apply
    conformal top skin to a plain `.gcode` and an empty-stub `.gcode.3mf` (no mesh in zip)."""
    import math
    import zipfile

    stub_orca, plugin_mod = _load_plugin_with_stub_orca()
    stub_orca.slicing.Step.psSkirtBrim = "psSkirtBrim"

    cap = plugin_mod.VergeConformalTopCapability()

    xmin, xmax = 80.0, 100.0
    ymin, ymax = 80.0, 100.0
    cx, cy = 90.0, 90.0

    def z_top(x: float, y: float) -> float:
        r2 = (x - cx) ** 2 + (y - cy) ** 2
        return 2.0 + 0.80 * math.exp(-r2 / (2.0 * 5.0 * 5.0))

    gcode_lines = [
        "; generated by OrcaSlicer 2.5.4",
        "; printer_model = Bambu Lab A1 mini",
        "; filament_type = PLA",
        "; nozzle_diameter = 0.4",
        "M104 S215",
        "M140 S60",
        "G28",
        "M83",
        "G90",
    ]
    for layer in range(14):
        z = (layer + 1) * 0.20
        gcode_lines.extend(
            [
                ";LAYER_CHANGE",
                f";Z:{z:.2f}",
                ";HEIGHT:0.2",
                ";TYPE:Outer wall",
                f"G0 X{xmin:.1f} Y{ymin:.1f} Z{z:.2f} F9000",
                f"G1 X{xmax:.1f} Y{ymin:.1f} E0.665 F1800",
                f"G1 X{xmax:.1f} Y{ymax:.1f} E0.665 F1800",
                f"G1 X{xmin:.1f} Y{ymax:.1f} E0.665 F1800",
                f"G1 X{xmin:.1f} Y{ymin:.1f} E0.665 F1800",
            ]
        )
    dome_gcode = "\n".join(gcode_lines) + "\n"

    # Build local-frame mesh centered at origin, placed at (cx, cy, 0) via ModelInstance.offset()
    nx, ny = 10, 10
    dx, dy = (xmax - xmin) / nx, (ymax - ymin) / ny
    raw_verts: list[tuple[float, float, float]] = []
    raw_tris: list[tuple[int, int, int]] = []

    def add_tri(a, b, c) -> None:
        base = len(raw_verts)
        raw_verts.extend([a, b, c])
        raw_tris.append((base, base + 1, base + 2))

    for iy in range(ny):
        y0, y1 = ymin + iy * dy, ymin + (iy + 1) * dy
        for ix in range(nx):
            x0, x1 = xmin + ix * dx, xmin + (ix + 1) * dx
            z00, z10, z11, z01 = z_top(x0, y0), z_top(x1, y0), z_top(x1, y1), z_top(x0, y1)
            add_tri((x0 - cx, y0 - cy, z00), (x1 - cx, y0 - cy, z10), (x1 - cx, y1 - cy, z11))
            add_tri((x0 - cx, y0 - cy, z00), (x1 - cx, y1 - cy, z11), (x0 - cx, y1 - cy, z01))
            add_tri((x0 - cx, y0 - cy, 0.0), (x1 - cx, y1 - cy, 0.0), (x1 - cx, y0 - cy, 0.0))
            add_tri((x0 - cx, y0 - cy, 0.0), (x0 - cx, y1 - cy, 0.0), (x1 - cx, y1 - cy, 0.0))

    class FakeMesh:
        def vertex_count(self) -> int:
            return len(raw_verts)

        def triangle_count(self) -> int:
            return len(raw_tris)

        def vertex(self, i: int):
            return raw_verts[i]

        def triangle(self, i: int):
            return raw_tris[i]

    class FakeVolume:
        def is_model_part(self) -> bool:
            return True

        def mesh(self):
            return FakeMesh()

        def offset(self):
            return (0.0, 0.0, 0.0)

        def rotation(self):
            return (0.0, 0.0, 0.0)

        def scaling_factor(self):
            return (1.0, 1.0, 1.0)

        def mirror(self):
            return (1.0, 1.0, 1.0)

    class FakeInstance:
        def is_printable(self) -> bool:
            return True

        def offset(self):
            return (cx, cy, 0.0)

        def rotation(self):
            return (0.0, 0.0, 0.0)

        def scaling_factor(self):
            return (1.0, 1.0, 1.0)

        def mirror(self):
            return (1.0, 1.0, 1.0)

    class FakeModelObject:
        def id(self) -> int:
            return 42

        def instance_count(self) -> int:
            return 1

        def instance(self, i: int):
            return FakeInstance()

        def volume_count(self) -> int:
            return 1

        def volume(self, i: int):
            return FakeVolume()

    class FakePrintObject:
        def model_object(self):
            return FakeModelObject()

    class FakePrint:
        def objects(self):
            return [FakePrintObject()]

    # Step 1: Orca fires psSkirtBrim with live ctx.print
    res_capture = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psSkirtBrim,
            print=FakePrint(),
            gcode_path="",
        )
    )
    assert res_capture.ok is True

    # Step 2: Orca fires psGCodePostProcess on a mesh-stripped .gcode.3mf (empty 3D/3dmodel.model)
    empty_stub_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter"><resources></resources><build/></model>\n'
    )
    stripped_3mf = tmp_path / "stripped.gcode.3mf"
    with zipfile.ZipFile(stripped_3mf, "w") as zf:
        zf.writestr("Metadata/plate_1.gcode", dome_gcode)
        zf.writestr("3D/3dmodel.model", empty_stub_xml)

    res_pp = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            print=None,
            gcode_path=str(stripped_3mf),
        )
    )
    assert res_pp.ok is True, res_pp.message
    assert "Conformal top skin:" in res_pp.message
    assert "verge v" in res_pp.message
    assert "Verification: PASS" in res_pp.message
    assert "written atomically" in res_pp.message

    # Step 3: Orca can fire psGCodePostProcess a second time (e.g. export + upload) using cached mesh
    plain_gcode = tmp_path / "export2.gcode"
    plain_gcode.write_text(dome_gcode, encoding="utf-8")
    res_pp2 = cap.execute(
        types.SimpleNamespace(
            step=stub_orca.slicing.Step.psGCodePostProcess,
            print=None,
            gcode_path=str(plain_gcode),
        )
    )
    assert res_pp2.ok is True, res_pp2.message
    assert "Conformal top skin:" in res_pp2.message
    assert plain_gcode.read_text(encoding="utf-8") != dome_gcode


# ---------------------------------------------------------------------------
# Classic wrapper in-process `verge-3d` fallback tests
# ---------------------------------------------------------------------------


def test_run_postprocess_falls_back_to_in_process_verge_when_cli_missing(
    tmp_path: Path,
) -> None:
    valid_gcode = tmp_path / "part.gcode"
    valid_gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")

    out_buf = io.StringIO()
    err_buf = io.StringIO()
    with mock.patch.object(
        vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
    ):
        rc_verify = vp.run_postprocess(
            ["--verify-only", str(valid_gcode)],
            env={},
            stdout_stream=out_buf,
            stderr_stream=err_buf,
        )
    assert rc_verify == 0, err_buf.getvalue()
    assert "Verification: PASS" in out_buf.getvalue()

    out_buf2 = io.StringIO()
    err_buf2 = io.StringIO()
    with mock.patch.object(
        vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
    ):
        rc_brick = vp.run_postprocess(
            ["--bricklayers", str(valid_gcode)],
            env={},
            stdout_stream=out_buf2,
            stderr_stream=err_buf2,
        )
    assert rc_brick == 0, err_buf2.getvalue()
    assert "Verification: PASS" in out_buf2.getvalue()
    assert valid_gcode.read_text(encoding="utf-8") != SAMPLE_VALID_GCODE


def test_run_postprocess_in_process_fallback_preserves_file_on_failure(
    tmp_path: Path,
) -> None:
    unsafe_gcode = tmp_path / "unsafe.gcode"
    unsafe_gcode.write_text(SAMPLE_UNSAFE_GCODE, encoding="utf-8")

    err_buf = io.StringIO()
    with mock.patch.object(
        vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
    ):
        rc = vp.run_postprocess(
            ["--bricklayers", str(unsafe_gcode)],
            env={},
            stderr_stream=err_buf,
        )
    assert rc == 1
    assert "outside_printable_area" in err_buf.getvalue()
    assert unsafe_gcode.read_text(encoding="utf-8") == SAMPLE_UNSAFE_GCODE


def test_run_postprocess_explicit_missing_verge_bin_does_not_fallback(
    tmp_path: Path,
) -> None:
    gcode = tmp_path / "part.gcode"
    gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    err_buf = io.StringIO()
    rc = vp.run_postprocess(
        ["--verify-only", str(gcode)],
        env={"VERGE_BIN": str(tmp_path / "nonexistent-verge")},
        stderr_stream=err_buf,
    )
    assert rc == 1
    assert "VERGE_BIN" in err_buf.getvalue()


def test_run_postprocess_reports_both_cli_and_pypi_when_neither_available(
    tmp_path: Path,
) -> None:
    gcode = tmp_path / "part.gcode"
    gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    err_buf = io.StringIO()
    with (
        mock.patch.object(
            vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
        ),
        mock.patch.dict(sys.modules, {"verge": None}),
    ):
        rc = vp.run_postprocess(
            ["--verify-only", str(gcode)],
            env={},
            stderr_stream=err_buf,
        )
    assert rc == 1
    assert "verge-3d" in err_buf.getvalue()


def test_run_postprocess_in_process_texture_with_surface_and_z_band(
    tmp_path: Path,
) -> None:
    gcode = tmp_path / "textured.gcode"
    gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")

    out_buf = io.StringIO()
    err_buf = io.StringIO()
    with mock.patch.object(
        vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
    ):
        rc = vp.run_postprocess(
            ["--texture", "oak", "--surface", "walls", "--z-band", "0.1..0.5", str(gcode)],
            env={},
            stdout_stream=out_buf,
            stderr_stream=err_buf,
        )
    assert rc == 0, err_buf.getvalue()
    assert "Verification: PASS" in out_buf.getvalue()
    assert gcode.read_text(encoding="utf-8") != SAMPLE_VALID_GCODE


def test_run_postprocess_in_process_spec_invokes_apply_spec_when_available(
    tmp_path: Path,
) -> None:
    gcode = tmp_path / "part.gcode"
    gcode.write_text(SAMPLE_VALID_GCODE, encoding="utf-8")
    spec = tmp_path / "spec.json"
    spec.write_text("{}", encoding="utf-8")

    called: list[str] = []

    class FakeReport:
        ok = True

        def summary(self) -> str:
            return "Verification: PASS"

        def to_dict(self) -> dict:
            return {"ok": True}

    class FakeCompiled:
        gcode = "G1 X10 Y10 E0.5\n"

    class FakeProgram:
        machine = types.SimpleNamespace(name="FakeMachine")

        @classmethod
        def load(cls, path, machine=None):
            return cls()

        def apply_spec(self, spec_path: str):
            called.append(spec_path)
            return self

        def compile(self, **kwargs):
            return FakeCompiled()

        def verify(self, compiled=None):
            return FakeReport()

    fake_vg = types.SimpleNamespace(Program=FakeProgram)
    out_buf = io.StringIO()
    err_buf = io.StringIO()
    with (
        mock.patch.object(
            vp, "find_verge_binary", side_effect=FileNotFoundError("no cli binary")
        ),
        mock.patch.object(vp, "_try_import_verge", return_value=fake_vg),
    ):
        rc = vp.run_postprocess(
            ["--spec", str(spec), str(gcode)],
            env={},
            stdout_stream=out_buf,
            stderr_stream=err_buf,
        )
    assert rc == 0, err_buf.getvalue()
    assert called == [str(spec)]
    assert gcode.read_text(encoding="utf-8") == "G1 X10 Y10 E0.5\n"
