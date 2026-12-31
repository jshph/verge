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


def test_build_command_verify_only_with_preview_uses_postprocess_no_transforms(tmp_path: Path) -> None:
    gcode = tmp_path / "benchy.gcode"
    opts = vp.parse_wrapper_args(["--verify-only", "--preview", str(gcode)])
    cmd = vp.build_verge_command(Path("/bin/verge"), opts)
    assert cmd == [
        "/bin/verge",
        "postprocess",
        "--preview",
        str(tmp_path / "benchy.verge.html"),
        str(gcode),
    ]


def test_build_command_presets_forwarded(tmp_path: Path) -> None:
    gcode = tmp_path / "plate_1.gcode.3mf"
    opts = vp.parse_wrapper_args(
        ["--bricklayers", "--reverse-overhangs", "--auto-fan", "--preview", str(gcode)]
    )
    cmd = vp.build_verge_command(Path("/bin/verge"), opts)
    assert cmd == [
        "/bin/verge",
        "postprocess",
        "--bricklayers",
        "--reverse-overhangs",
        "--auto-fan",
        "--preview",
        str(tmp_path / "plate_1.verge.html"),
        str(gcode),
    ]


def test_build_command_explicit_preview_equals_and_path(tmp_path: Path) -> None:
    gcode = tmp_path / "part.gcode"
    custom_html = tmp_path / "custom.html"

    opts1 = vp.parse_wrapper_args([f"--preview={custom_html}", str(gcode)])
    cmd1 = vp.build_verge_command(Path("/bin/verge"), opts1)
    assert cmd1 == ["/bin/verge", "postprocess", "--preview", str(custom_html), str(gcode)]

    opts2 = vp.parse_wrapper_args(["--preview-path", str(custom_html), str(gcode)])
    cmd2 = vp.build_verge_command(Path("/bin/verge"), opts2)
    assert cmd2 == ["/bin/verge", "postprocess", "--preview", str(custom_html), str(gcode)]


def test_build_command_rejects_verify_only_with_transforms(tmp_path: Path) -> None:
    opts = vp.parse_wrapper_args(["--verify-only", "--bricklayers", str(tmp_path / "a.gcode")])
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

    class ExecutionResult:
        def __init__(self, ok: bool, message: str = "") -> None:
            self.ok = ok
            self.message = message

        @classmethod
        def success(cls, message: str = "") -> "ExecutionResult":
            return cls(True, message)

        @classmethod
        def failure(cls, message: str = "") -> "ExecutionResult":
            return cls(False, message)

    class Base:
        pass

    class Step:
        posSlice = "posSlice"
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

    orca_mod.ExecutionResult = ExecutionResult
    orca_mod.base = Base
    orca_mod.slicing = slicing_mod
    orca_mod.plugin = plugin_decorator
    orca_mod.register_capability = register_capability
    orca_mod._registered_plugins = registered_plugins
    orca_mod._registered_capabilities = registered_capabilities
    return orca_mod


def test_orca_25_plugin_registers_capabilities_and_runs_at_postprocess_step(
    tmp_path: Path,
) -> None:
    stub_orca = _make_stub_orca_module()
    gcode = tmp_path / "plate.gcode"
    gcode.write_text("G28\n", encoding="utf-8")
    fake_bin = tmp_path / "verge"
    fake_bin.write_text("", encoding="utf-8")

    with mock.patch.dict(sys.modules, {"orca": stub_orca}):
        sys.modules.pop("verge_orca_plugin", None)
        plugin_mod = importlib.import_module("verge_orca_plugin")

        assert plugin_mod.VergePlugin in stub_orca._registered_plugins
        plugin_mod.VergePlugin().register_capabilities()
        assert len(stub_orca._registered_capabilities) == 3

        cap = plugin_mod.VergeBricklayersCapability()
        assert "BrickLayers" in cap.get_name()

        # Non-postprocess steps must be a fast no-op.
        slice_ctx = types.SimpleNamespace(
            step=stub_orca.slicing.Step.posSlice, gcode_path=None
        )
        res_skip = cap.execute(slice_ctx)
        assert res_skip.ok is True

        # psGCodePostProcess invokes `verge postprocess --bricklayers <gcode>`.
        calls: list[list[str]] = []

        def fake_run(cmd, **kwargs):
            calls.append(cmd)
            return subprocess.CompletedProcess(
                args=cmd, returncode=0, stdout="", stderr="[verge] Post-processed\n"
            )

        with mock.patch.dict(os.environ, {"VERGE_BIN": str(fake_bin)}):
            with mock.patch.object(plugin_mod.subprocess, "run", side_effect=fake_run):
                post_ctx = types.SimpleNamespace(
                    step=stub_orca.slicing.Step.psGCodePostProcess,
                    gcode_path=str(gcode),
                )
                res_ok = cap.execute(post_ctx)

        assert res_ok.ok is True
        assert calls == [[str(fake_bin), "postprocess", "--bricklayers", str(gcode)]]

        # Failures surface as ExecutionResult.failure with diagnostics.
        def fake_fail(cmd, **kwargs):
            return subprocess.CompletedProcess(
                args=cmd, returncode=1, stdout="FAIL: nozzle temp 350C > max", stderr=""
            )

        with mock.patch.dict(os.environ, {"VERGE_BIN": str(fake_bin)}):
            with mock.patch.object(plugin_mod.subprocess, "run", side_effect=fake_fail):
                res_fail = cap.execute(post_ctx)

        assert res_fail.ok is False
        assert "nozzle temp 350C" in res_fail.message
