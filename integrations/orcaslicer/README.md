# Verge Slicer Integration (OrcaSlicer, PrusaSlicer, Bambu Studio, Elegoo Slicer, Creality Print)

Run Verge's physical G-code safety verifier and safe post-processing passes (BrickLayers, overhang reversal, parametric auto-fan, 3D HTML5 preview) directly from your slicer with **zero Python dependencies**.

## Prerequisites

1. **Install `verge`**:
   ```bash
   cargo install --path /path/to/verge
   ```
   Confirm `verge --version` works in a terminal (or note its full path, e.g., `~/.cargo/bin/verge` or `%USERPROFILE%\.cargo\bin\verge.exe`).
2. **Python 3.9+** (standard library only — no `pip install` needed).

---

## Option A: Classic Post-Processing Script (All Slicers & All OrcaSlicer Versions)

Works in **OrcaSlicer (2.3 / 2.4 / 2.5+)**, **PrusaSlicer**, **Bambu Studio**, **Elegoo Slicer**, and **Creality Print**.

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
| `--verify-only` | Runs `verge check` (IR + raw G-code safety audit). Never modifies the G-code file. |
| `--bricklayers` | Staggers alternating intermediate inner walls by `+0.5 * layer_height`. |
| `--reverse-overhangs` | Reverses overhang paths on odd layers to cancel curling torque. |
| `--auto-fan` | Enables parametric feature-aware cooling fan control. |
| `--preview` | Writes a self-contained 3D HTML5 preview (`<stem>.verge.html`) beside the G-code. |
| `--preview=/path/out.html` | Writes the 3D HTML5 preview to an explicit path. |
| `--machine <preset>` | Optional override (`a1-mini`, `p1s`, `voron`, `prusa-mk4`, `cc2-cosmos`, or `.json`). |
| `--material <mat>` | Optional override (`pla`, `petg`, `abs`, `tpu`). |

Additional `verge postprocess` flags (`--scarf`, `--fan-lookahead`, `--cooling`, `--travel-opt`, `--spiral-zhop`, `--pause-at-z <mm>`, `--pause-message <text>`, `--report <path.json>`, `--no-verify`) are also forwarded.

---

## Option B: Native OrcaSlicer 2.5.0+ Python Plugin (Experimental)

OrcaSlicer **2.5.0+** includes an embedded CPython runtime and an experimental Slicing Pipeline Plugin API (`orca.slicing.SlicingPipelineCapabilityBase` at `orca.slicing.Step.psGCodePostProcess`).

`verge_orca_plugin.py` is a self-contained PEP 723 plugin that registers three slicing-pipeline capabilities:
- **Verge: Verify G-code Safety** (`verge check`)
- **Verge: BrickLayers + Verify** (`verge postprocess --bricklayers`)
- **Verge: Reverse Overhangs + Auto-Fan + Verify** (`verge postprocess --reverse-overhangs --auto-fan`)

### Install in OrcaSlicer 2.5.0+

1. Open **File → Plugins**, click the dropdown next to **Browse plugins**, and select **Install local plugin** (or copy `verge_orca_plugin.py` into `<OrcaSlicer data_dir>/orca_plugins/`).
2. Select `integrations/orcaslicer/verge_orca_plugin.py` and enable the plugin.
3. In **Process Settings** (Advanced) → **Others** → **Slicing Pipeline Plugin** (`slicing_pipeline_plugin`), select the Verge capability you want to run.
4. On first slice, approve OrcaSlicer's CPython audit-hook permission prompt to allow the plugin to spawn the local `verge` binary.

---

## Binary Discovery

Both `verge_postprocess.py` and `verge_orca_plugin.py` locate `verge` automatically in this order:

1. `--verge-bin <path>` (CLI wrapper only)
2. `VERGE_BIN` environment variable
3. `PATH` (`verge` / `verge.exe`)
4. `~/.cargo/bin/verge` (macOS/Linux) or `%USERPROFILE%\.cargo\bin\verge.exe` (Windows)
5. Beside the Python script itself

If GUI-launched slicers on macOS don't inherit your shell `PATH`, `~/.cargo/bin/verge` is checked automatically, or pass `--verge-bin /Users/you/.cargo/bin/verge`.

---

## Running the Integration Tests

```bash
pytest integrations/orcaslicer/test_integration.py
# or with uv:
uv run --with pytest pytest integrations/orcaslicer/test_integration.py
```
