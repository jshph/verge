# Verge Slicer Integration (OrcaSlicer, PrusaSlicer, Bambu Studio, Elegoo Slicer, Creality Print)

Paint surface textures and targeted physical fixes directly onto your 3D models in OrcaSlicer, and run Verge's physical G-code safety verifier and post-processing passes (Paint-to-Texture, Paint-to-Fix, BrickLayers, overhang reversal, parametric auto-fan) right inside your slicer.

---

## Paint-to-Texture & Paint-to-Fix in OrcaSlicer (5-Step Guide)

Use OrcaSlicer's built-in Color Painting tool as a brush for Verge's procedural textures and physical toolpath fixes — even on a **single-extruder printer**.

### Step 1 — Install Verge in OrcaSlicer

Choose **either**:
- **OrcaSlicer 2.5.0+ (Recommended):** Install the 1-click native plugin `integrations/orcaslicer/verge_orca_plugin.py` (see [Option A](#option-a-1-click-orcaslicer-250-native-plugin-recommended--zero-cli-required)), **or**
- **Any OrcaSlicer version (2.3 / 2.4 / 2.5+):** Add `verge postprocess --apply-painted` (via `verge_postprocess.py --apply-painted`) to **Process (Advanced) → Others → Post-processing scripts** (see [Option B](#option-b-classic-post-processing-script-all-slicers--all-orcaslicer-versions)).

### Step 2 — Import a Verge Virtual Filament Preset

Go to **File → Import → Import Configs...** and select any of the ready-to-import presets in [`integrations/orcaslicer/presets/`](presets/):

| Preset File | Filament Name | Swatch | Directive (`filament_start_gcode`) | Effect on Painted Regions |
|---|---|---|---|---|
| [`Verge_Oak.json`](presets/Verge_Oak.json) | `Verge: Oak` | `#8B5A2B` | `; VERGE:TEXTURE=oak` | Procedural oak wood-grain surface texture |
| [`Verge_Knurl.json`](presets/Verge_Knurl.json) | `Verge: Knurl` | `#4A6FA5` | `; VERGE:TEXTURE=knurl` | Diamond-knurled grip texture |
| [`Verge_Scales.json`](presets/Verge_Scales.json) | `Verge: Scales` | `#2E8B7D` | `; VERGE:TEXTURE=scales` | Overlapping organic scale texture |
| [`Verge_Ripple.json`](presets/Verge_Ripple.json) | `Verge: Ripple` | `#7B5EA7` | `; VERGE:TEXTURE=ripple` | Smooth wave / ripple surface texture |
| [`Verge_Fix_Overhang.json`](presets/Verge_Fix_Overhang.json) | `Verge: Fix Overhang` | `#E08E26` | `; VERGE:FIX=overhang` | Overhang reversal + targeted cooling fix |
| [`Verge_Airtight.json`](presets/Verge_Airtight.json) | `Verge: Airtight` | `#1E90FF` | `; VERGE:AIRTIGHT` | Airtight / watertight wall overlap & seam sealing |

> **Manual alternative:** Instead of importing a JSON preset, add a 2nd filament slot in OrcaSlicer, name it e.g. `Verge: Oak`, and paste `; VERGE:TEXTURE=oak` into **Filament Settings → Filament G-code → Filament start G-code**.

### Step 3 — Disable Purge for Single-Extruder Printers

In your project's filament and process settings:
1. Disable **Prime Tower** (**Others → Prime tower → Enable** = unchecked).
2. Click **Flushing volumes** and set all purge volumes to **`0`**.

Because Verge strips virtual toolchanges before printing, your single-extruder printer will print everything continuously with one spool.

### Step 4 — Paint Your Model (`N`)

1. Select your model on the build plate and press **`N`** to open **Color Painting**.
2. Pick a Verge virtual filament (e.g. `Verge: Oak` or `Verge: Fix Overhang`) and paint any faces or regions you want textured or fixed.

### Step 5 — Click **Slice plate** & Inspect in OrcaSlicer's Preview Tab

Click **Slice plate**. During post-processing, Verge automatically:
- Strips the virtual toolchange commands so single-extruder printers never pause or purge,
- Applies the non-planar / variable-width texture or physical fix exclusively to the painted regions, and
- Verifies 3D nozzle collision, kinematics, and volumetric flow safety before writing the G-code back atomically.

OrcaSlicer's own **60 FPS Preview tab** immediately displays the sculpted 3D toolpaths — no external viewer needed.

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
| **Verge: Non-Planar Conformal Top Skin (from Mesh)** (`VergeConformalTopCapability`) | Reads the baked mesh directly from `.gcode.3mf` (including OrcaSlicer's Texture Displacement), auto-selects between contour, streamline, Fermat, and aligned fills with conformal perimeters to turn stepped top terraces into collision-verified smooth non-planar skins, and atomically writes back on pass. |

### 1-Click Install in OrcaSlicer 2.5.0+

1. Open **File → Plugins**, click the dropdown next to **Browse plugins**, and select **Install local plugin** (or copy `verge_orca_plugin.py` into `<OrcaSlicer data_dir>/orca_plugins/`).
2. Select `integrations/orcaslicer/verge_orca_plugin.py` and enable the plugin — OrcaSlicer automatically installs `verge-3d>=0.2.0` from PyPI.
3. In **Process Settings** (Advanced) → **Others** → **Slicing Pipeline Plugin** (`slicing_pipeline_plugin`), pick the Verge capability you want to run.
4. Slice as normal — Verge executes in-process during `psGCodePostProcess` and OrcaSlicer renders the resulting toolpaths in its Preview tab.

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
# Paint-to-Texture & Paint-to-Fix (strips virtual toolchanges, applies painted textures/fixes, verifies)
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --apply-painted

# Verify only (audit G-code safety without modifying the file)
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --verify-only

# BrickLayers + reverse overhangs + parametric auto-fan (verified before write)
/usr/bin/python3 /path/to/verge/integrations/orcaslicer/verge_postprocess.py --bricklayers --reverse-overhangs --auto-fan
```

> **macOS note:** If using Homebrew Python, use `/opt/homebrew/bin/python3` (Apple Silicon) or `/usr/local/bin/python3` (Intel).

#### Windows

```bat
"C:\Program Files\Python312\python.exe" "C:\path\to\verge\integrations\orcaslicer\verge_postprocess.py" --apply-painted
```

With BrickLayers + overhang reversal + auto-fan:

```bat
"C:\Program Files\Python312\python.exe" "C:\path\to\verge\integrations\orcaslicer\verge_postprocess.py" --bricklayers --reverse-overhangs --auto-fan
```

### Preset Flags

| Flag | Effect |
|---|---|
| `--apply-painted` | Strips virtual filament toolchanges and applies painted `; VERGE:...` textures and fixes. |
| `--verify-only` | Audits G-code safety without modifying the file. |
| `--bricklayers` | Staggers alternating intermediate inner walls by `+0.5 * layer_height`. |
| `--reverse-overhangs` | Reverses overhang paths on odd layers to cancel curling torque. |
| `--auto-fan` | Enables parametric feature-aware cooling fan control. |
| `--machine <preset>` | Optional override (`a1-mini`, `p1s`, `voron`, `prusa-mk4`, `cc2-cosmos`, or `.json`). |
| `--material <mat>` | Optional override (`pla`, `petg`, `abs`, `tpu`). |

Additional `verge postprocess` flags (`--conformal-top`, `--conformal-pattern auto|aligned|contour|streamline|fermat`, `--mesh <file.3mf|file.stl>`, `--max-slope <deg>`, `--scarf`, `--fan-lookahead`, `--cooling`, `--travel-opt`, `--spiral-zhop`, `--pause-at-z <mm>`, `--pause-message <text>`, `--report <path.json>`, `--no-verify`) are also supported.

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
