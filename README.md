# `verge`

*Named for the horological **verge**—the escapement that governs discrete mechanical motion—and the physical **verge** (boundary) of safe machine limits.*

![Non-planar variable-width oak grain swatch printed directly from Verge G-code](docs/images/nonplanar_oak_swatch.jpg)
*20 × 20 mm non-planar + variable-width (`0.30–0.67 mm`) oak grain swatch printed in matte gray PLA directly from Python via Verge—no STL, no slicer ([`examples/python/03_nonplanar_oak_swatch_cc2.py`](examples/python/03_nonplanar_oak_swatch_cc2.py)).*

Fast, single-binary **G-code safety linter**, **OrcaSlicer / PrusaSlicer post-processor**, **offline 3D previewer**, and **Python / Rust programmable toolpath compiler**.

`verge` complements your mesh slicer—catching bed/exclusion violations, modal leaks, volumetric flow overruns, thermal weld failures, and 3D printhead collisions in milliseconds, or letting you script and splice non-planar and variable-width toolpaths directly in Python or Rust.

---

## 1. Slicer & Print-Farm CLI

Install the single binary (`serde` + `serde_json` runtime deps only):

```bash
cargo install --path .
```

### Lint, Preview & Post-Process

```bash
# 1. Lint raw G-code or .gcode.3mf (exits 0 on pass, 1 on physical/safety errors; --json for CI)
verge check plate.gcode.3mf

# 2. Render an offline, zero-CDN 3D HTML5 toolpath & error/warning viewer
verge preview plate.gcode.3mf -o preview.html

# 3. Drop into OrcaSlicer / PrusaSlicer / Bambu Studio → Print Settings → Output options → Post-processing scripts:
verge postprocess --scarf --fan-lookahead
```

- `verge postprocess` **verifies by default** before writing back (pass `--no-verify` to opt out), auto-infers the printer profile from slicer headers/env vars, and preserves firmware start/end G-code verbatim. Additional passes: `--cooling`, `--travel-opt`, `--report report.json`, `--preview preview.html`, `-o out.gcode`.
- **Machine profiles:** inspect or export declarative JSON profiles (`a1-mini`, `p1s`, `voron`, `prusa-mk4`) with `PLA`, `PETG`, `ABS`, or `TPU` thermal parameters:

```bash
verge machine list
verge machine dump p1s --material petg > my_p1s_petg.json
verge check part.gcode --machine my_p1s_petg.json
```

> **`.gcode.3mf` support:** The CLI reads and updates `Metadata/plate_*.gcode` inside `.gcode.3mf` archives via system `python3`'s stdlib `zipfile`; the Python package uses stdlib `zipfile` directly with zero extra dependencies.

---

## 2. Python Computational Fabrication & Hybrid Splicing

Build the native PyO3 extension (requires Rust + `maturin`):

```bash
cd crates/verge-py && maturin develop --release
```

Lift any slicer `.gcode` or `.gcode.3mf`, inspect its coordinates, script a non-planar or variable-width region, splice it back into the plate, verify against physics, and preview in the browser (or inline in Jupyter/Colab via `_repr_html_`):

```python
import math
import verge as pc

prog = pc.Program.load("plate.gcode.3mf")          # auto-infers machine & keeps start/end G-code
cx, cy = prog.center_xy
recipe = prog.machine.default_recipe(scarf_seam_length=8.0)

band = [
    pc.Region.rect(24, 24, cx=cx, cy=cy).to_path(z=z, recipe=recipe, closed=True)
    for z in (0.8, 1.0, 1.2, 1.4)
]
curved = pc.Program(band, machine=prog.machine).deform_z(
    lambda x, y, z: z + 0.25 * math.cos(math.pi * (x - cx) / 24.0),
    auto_layer_height=True,
)
spliced = prog.splice_z(0.75, 1.45, curved.nodes)  # accepts Program or list[Path]
compiled = spliced.compile()
report = spliced.verify(compiled)
assert report.ok, report.summary()
compiled.preview("spliced.html", report=report)
```

Runnable examples:
- [`examples/python/01_hybrid_nonplanar_splice.py`](examples/python/01_hybrid_nonplanar_splice.py) — Hybrid non-planar Z-band splice on a lifted Bambu P1S plate.
- [`examples/python/02_variable_width_defextiles_vase.py`](examples/python/02_variable_width_defextiles_vase.py) — Variable-width non-planar vase with `Contract.airtight()`.

---

## 3. Rust Crate & Agent / CI Automation

`verge` is organized around a 7-module core plus optional Cargo features:

| Module | Responsibility |
| :--- | :--- |
| `ir` | Semantic Toolpath IR (`ExtrudePath`, `TravelMove`, `PauseEvent`, `ToolChangeEvent`, `MacroEvent`), `ProcessRecipe`, `FunctionalContract`, `TargetGeometry`, `StressField`. |
| `machine` | `MachineProfile` presets (`a1-mini`, `p1s`, `voron`, `prusa-mk4`), `MaterialProfile` (`PLA`/`PETG`/`ABS`/`TPU`), 3D `PrintheadEnvelope`, exclusion zones, 5-axis tilt limits. |
| `geometry` | Split-aware concave polygon offsetting, scanline infill, Nophead polyholes, visibility-graph keep-out routing, Connected Fermat Spiral fill. |
| `compiler` | Deterministic 6-pass lowering: island ordering, layer-time cooling (L0-safe), volume-conserving scarf seams, combing/wipe/sloped Z-hop/parking, fan spin-up look-ahead, and modal-safe Klipper/Marlin/Bambu + 5-axis `A`/`B` emission with line provenance. |
| `kinematics` | 7-phase jerk-limited S-curve motion planner, `max_z_accel` look-ahead, and volumetric flow estimator. |
| `lifter` | Raw `M82`/`M83` G-code → Semantic IR lifter, automatic machine inference, and `splice_region`. |
| `verifier` | 13-check physical & static verifier (bounds, exclusions, 3D nozzle clearance, NIST-inspired thermal weld history, functional contracts, modal/E-tracking hazard audit). |

### Cargo Features

- `preview` *(default)* — Offline self-contained HTML5 3D Canvas viewer (`verge::preview`).
- `gym` — Optional RL / hillclimbing `ToolpathEnv` with 3D defect attribution (`verge::env`).
- `full` — Enables both `preview` and `gym`.

```toml
[dependencies]
verge = { path = "." }                                # default = ["preview"]
# verge = { path = ".", default-features = false }    # core 7 modules only
# verge = { path = ".", features = ["full"] }         # core + preview + gym
```

### Coding Agent Skill

`verge` ships a lightweight [Agent Skill](skills/verge/SKILL.md) (plus a lazy-loaded [Python API & error-fix reference](skills/verge/references/python-api.md)) so coding agents (bb, Claude Code, Codex, Cursor, Antigravity) can lint, post-process, hybrid-splice, and self-repair toolpaths in a closed verification loop:

```bash
# Install into bb (or copy skills/verge/ into your agent's skills directory)
cp -r skills/verge ~/.bb/skills/verge
```

### Further Reading

- [`docs/machine-abstractions.md`](docs/machine-abstractions.md) — Machine-level abstractions, declarative IR boundaries, and the static `MacroEvent` audit contract.
- [`docs/innovation-precedents.md`](docs/innovation-precedents.md) — Mathematical derivations for scarf seams, PCHIP SAFC, Nophead polyholes, sloped/spiral Z-hop, and fan look-ahead.
- [`tests/literature_benchmarks.rs`](tests/literature_benchmarks.rs) — Executable validation suite covering concave polygon splitting, Connected Fermat Spirals, 5-axis tilt limits, thermal weld optimization, and functional contracts.

## License

Licensed under the [MIT License](LICENSE).
