# Verge Slicer Integration (OrcaSlicer, PrusaSlicer, Bambu Studio, Elegoo Slicer, Creality Print)

Run Verge's physical G-code safety verifier and safe post-processing passes (BrickLayers, overhang reversal, parametric auto-fan, 3D HTML5 preview) directly from your slicer.

---

## Option A: 1-Click OrcaSlicer 2.5.0+ Native Plugin (Recommended — Zero CLI Required)

OrcaSlicer **2.5.0+** includes an embedded CPython runtime and PEP 723 plugin dependency installer. `verge_orca_plugin.py` declares `dependencies = ["verge-3d>=0.2.0"]` and runs **100% in-process**:

- **Zero external CLI binary download** (no Rust/Cargo required)
- **Zero PATH or `VERGE_BIN` configuration**
- **Zero subprocess audit-hook prompts**
- **Atomic write-back**: compiled G-code is only written back to disk after `prog.verify(compiled)` passes, so failed verification never corrupts your G-code

### Registered Capabilities

| Capability | What it does (in-process via `verge-3d`) |
|---|---|
| **Verge: Verify G-code (Pre-Flight Safety)** | Loads G-code, runs physical safety verification (`prog.verify()`), and fails slicing cleanly with a structured diagnostic if unsafe. Never modifies G-code. |
| **Verge: BrickLayers + Verify** | Compiles with `bricklayers=True`, verifies (`prog.verify(compiled)`), and atomically writes back on pass. |
| **Verge: Reverse Overhangs + Auto-Fan + Verify** | Compiles with `reverse_overhangs=True, auto_fan=True, enable_cooling_pass=True`, verifies, and atomically writes back on pass. |

### 1-Click Install in OrcaSlicer 2.5.0+

1. Open **File → Plugins**, click the dropdown next to **Browse plugins**, and select **Install local plugin** (or copy `verge_orca_plugin.py` into `<OrcaSlicer data_dir>/orca_plugins/`).
2. Select `integrations/orcaslicer/verge_orca_plugin.py` and enable the plugin — OrcaSlicer automatically installs `verge-3d>=0.2.0` from PyPI.
3. In **Process Settings** (Advanced) → **Others** → **Slicing Pipeline Plugin** (`slicing_pipeline_plugin`), pick the Verge capability you want to run.
4. Slice as normal — Verge executes in-process during `psGCodePostProcess`.

---

## Option B: Classic Post-Processing Script (All Slicers & All OrcaSlicer Versions)

Works in **OrcaSlicer (2.3 / 2.4 / 2.5+)**, **PrusaSlicer**, **Bambu Studio**, **Elegoo Slicer**, and **Creality Print**.

### Prerequisites

Choose **either**:
- **Python package (no Cargo needed):** `pip install "verge-3d>=0.2.0"` into the Python interpreter you point the slicer at, **or**
- **Native CLI binary:** `cargo install --path /path/to/verge` (Python 3.9+ stdlib only, zero pip dependencies).

When a `verge` CLI binary is available (via `--verge-bin`, `VERGE_BIN`, `PATH`, or `~/.cargo/bin`), `verge_postprocess.py` prefers it; otherwise it falls back cleanly to in-process `import verge` if `verge-3d` is installed.

### Where to paste the command

| Slicer | Setting Location |
|---|---|
| **OrcaSlicer** | **Process** (Advanced) → **Others** → **Post-processing scripts** |
| **PrusaSlicer** | **Print Settings** (Expert) → **Output options** → **Post-processing scripts** |
| **Bambu Studio** | **Process** (Advanced) → **Others** → **Post-processing scripts** |
| **Elegoo Slicer** | **Process** (Advanced) → **Others** → **Post-processing scripts** |
| **Creality Print** | **Process** (Advanced) → **Others** → **Post-processing scripts** |

### Copy-paste commands

The slicer automatically appends the exported G-code file path as the final argument and passes `SLIC3R_*` environment variables (which Verge uses to auto-infer your printer and material).

#### macOS / Linux

```bash
# Verify only (audit G-code safety without modifying the file)
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --verify-only

# BrickLayers + reverse overhangs + parametric auto-fan (verified before write)
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --bricklayers --reverse-overhangs --auto-fan

# Verify + generate a 3D HTML5 preview (<file>.verge.html) beside the G-code
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --verify-only --preview
```

> **macOS note:** If using Homebrew Python, use `/opt/homebrew/bin/python3` (Apple Silicon) or `/usr/local/bin/python3` (Intel).

#### Windows

```bat
"C:\Program Files\Python312\python.exe" "C:\path\to\verge\integrations\orcaslicer\verge_postprocess.py" --verify-only
```

With transforms + preview:

```bat
"C:\Program Files\Python312\python.exe" "C:\path\to\verge\integrations\orcaslicer\verge_postprocess.py" --bricklayers --reverse-overhangs --auto-fan --preview
```

### Preset Flags

| Flag | Effect |
|---|---|
| `--verify-only` | Audits G-code safety without modifying the file. |
| `--bricklayers` | Staggers alternating intermediate inner walls by `+0.5 * layer_height`. |
| `--reverse-overhangs` | Reverses overhang paths on odd layers to cancel curling torque. |
| `--auto-fan` | Enables parametric feature-aware cooling fan control. |
| `--preview` | Writes a self-contained 3D HTML5 preview (`<stem>.verge.html`) beside the G-code. |
| `--preview=/path/out.html` | Writes the 3D HTML5 preview to an explicit path. |
| `--machine <preset>` | Optional override (`a1-mini`, `p1s`, `voron`, `prusa-mk4`, `cc2-cosmos`, or `.json`). |
| `--material <mat>` | Optional override (`pla`, `petg`, `abs`, `tpu`). |

Additional `verge postprocess` flags (`--scarf`, `--fan-lookahead`, `--cooling`, `--travel-opt`, `--spiral-zhop`, `--pause-at-z <mm>`, `--pause-message <text>`, `--report <path.json>`, `--no-verify`) are also supported.

---

## CLI Binary Discovery & In-Process Fallback (`verge_postprocess.py`)

`verge_postprocess.py` resolves Verge in this order:

1. `--verge-bin <path>`
2. `VERGE_BIN` environment variable
3. `PATH` (`verge` / `verge.exe`)
4. `~/.cargo/bin/verge` (macOS/Linux) or `%USERPROFILE%\.cargo\bin\verge.exe` (Windows)
5. Beside `verge_postprocess.py` itself
6. In-process Python fallback via `import verge` (`verge-3d>=0.2.0`) when no explicit binary flag/env was set

If GUI-launched slicers on macOS don't inherit your shell `PATH`, `~/.cargo/bin/verge` is checked automatically, or pass `--verge-bin /Users/you/.cargo/bin/verge`.

---

## Running the Integration Tests

```bash
crates/verge-py/.venv/bin/pytest -v integrations/orcaslicer/test_integration.py
# or in any environment with verge-3d and pytest installed:
pytest -v integrations/orcaslicer/test_integration.py
```
