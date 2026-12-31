# `verge`

*Named for the horological **verge**—the escapement that governs discrete mechanical motion—and the physical **verge** (boundary) of safe machine limits.*

![Non-planar variable-width oak grain swatch printed directly from Verge G-code](docs/images/nonplanar_oak_swatch.jpg)
*20 × 20 mm non-planar + variable-width (`0.30–0.67 mm`) oak grain swatch printed in matte gray PLA directly from Python via Verge—no STL, no slicer ([`examples/python/03_nonplanar_oak_swatch_cc2.py`](examples/python/03_nonplanar_oak_swatch_cc2.py)).*

**The programmable toolpath compiler and physical verifier that sits after your slicer.**

`verge` lifts `.gcode`, Prusa `.bgcode`, and OrcaSlicer/Bambu `.gcode.3mf` files into a typed Semantic Toolpath IR (preserving firmware start/end G-code, AMS macros, and `G2`/`G3` arcs verbatim) so you—or a coding agent—can:

- **Author or hybrid-splice non-planar & variable-width toolpaths** in Python or Rust without abandoning your slicer's supports, bed mesh, or printer profiles.
- **Surgically patch localized defects** (`verge patch --at x,y,z --fix overhang`) or apply **physics-verified G-code mods** (`--bricklayers`, `--reverse-overhangs`, `--spiral-zhop`, `--pause-at-z`) in a single CLI binary.
- **Verify every move before it touches hardware**—catching 3D printhead/shroud collisions, bed/exclusion violations, volumetric flow & flow-slew overruns, thermal weld/slump risks, and modal/E-tracking hazards in milliseconds, with an offline zero-CDN 3D HTML5 previewer.

---

## 1. Python Non-Planar Authoring & Hybrid `.gcode.3mf` Splicing

Build the native PyO3 extension (requires Rust + `maturin`):

```bash
cd crates/verge-py && maturin develop --release
```

Lift any slicer `.gcode`, `.bgcode`, or `.gcode.3mf`, splice a non-planar/variable-width region into the plate, surgically patch a hotspot, verify against machine physics, and preview offline (or inline in Jupyter/Colab via `_repr_html_`):

```python
import math
import verge as vg

prog = vg.Program.load("plate.gcode.3mf")          # auto-infers machine & keeps start/end G-code
cx, cy = prog.center_xy
recipe = prog.machine.default_recipe(scarf_seam_length=7.0)

band = [
    vg.Region.rect(24, 24, cx=cx, cy=cy).to_path(z=z, recipe=recipe, closed=True)
    for z in (0.8, 1.0, 1.2, 1.4)
]
curved = vg.Program(band, machine=prog.machine).deform_z(
    lambda x, y, z: z + 0.25 * math.cos(math.pi * (x - cx) / 24.0),
    auto_layer_height=True,
)
spliced = prog.splice_z(0.75, 1.45, curved.nodes)  # hybrid splice: keeps 95% slicer plate intact
patched, _ = spliced.patch_at(cx + 12.0, cy, 1.6, radius=5.0, fix="seam")

compiled = patched.compile(enable_cooling_pass=True, auto_fan=True)
report = patched.verify(compiled)
assert report.ok, report.summary()
compiled.preview("spliced.html", report=report)
```

### Runnable Examples *(stdlib + `verge` only)*

- [`examples/python/01_hybrid_nonplanar_splice.py`](examples/python/01_hybrid_nonplanar_splice.py) — Lift an OrcaSlicer `.gcode`/`.gcode.3mf` plate, splice a non-planar variable-width ribbed grip band (`Contract.airtight()`), and surgically `patch_at` a seam hotspot.
- [`examples/python/02_nonplanar_wicker_weave.py`](examples/python/02_nonplanar_wicker_weave.py) — True 3D over-under woven wicker swatch with arched non-planar warp bridges verified against 3D nozzle/shroud collisions.
- [`examples/python/03_nonplanar_oak_swatch_cc2.py`](examples/python/03_nonplanar_oak_swatch_cc2.py) — Physically printed 20 × 20 mm sculpted non-planar + variable-width oak grain swatch using `adapt_width_to_spacing(..., fill_gaps=True)` and a layered calibration overlay ([`examples/configs/cc2_pla_matte_cal.json`](examples/configs/cc2_pla_matte_cal.json)).
- [`examples/python/04_conformal_hilbert_saddle.py`](examples/python/04_conformal_hilbert_saddle.py) — Single continuous 3rd-order Hilbert space-filling curve printed conformally across a doubly-curved non-planar saddle.

---

## 2. Post-Slice CLI: Lint, Patch, Mod & Preview

Install the CLI binary (`serde` + `serde_json` runtime deps only):

```bash
cargo install --path .
```

```bash
# 1. Pre-flight safety audit on .gcode, .bgcode, or .gcode.3mf (exits 0 on pass, 1 on errors; --json for CI/agents)
verge check plate.gcode.3mf

# 2. Surgically fix a localized defect without re-slicing (presets: overhang, stringing, seam, bridge, ringing, weak-layer, ...)
verge patch plate.gcode.3mf --at 128,128,14.2 --radius 8 --fix overhang -o fixed.gcode.3mf

# 3. Drop-in OrcaSlicer / PrusaSlicer / Bambu Studio post-processor (verified by default before writing)
verge postprocess --bricklayers --reverse-overhangs --auto-fan

# 4. Render an offline, zero-CDN 3D HTML5 toolpath & error/warning viewer
verge preview plate.gcode.3mf -o preview.html
```

- **Verified by default:** Both `verge patch` and `verge postprocess` verify output before writing (pass `--no-verify` to opt out), auto-infer the printer profile from slicer headers/`SLIC3R_*` env vars, and preserve firmware start/end G-code verbatim. Additional post-processing flags: `--spiral-zhop`, `--pause-at-z <mm>`, `--scarf`, `--fan-lookahead`, `--cooling`, `--travel-opt`, `--report report.json`, `--preview preview.html`.
- **Machine presets & overlays:** Inspect or export declarative JSON profiles (`a1-mini`, `p1s`, `voron`, `prusa-mk4`, `cc2-cosmos`) with `PLA`, `PETG`, `ABS`, or `TPU` thermal parameters—or layer personal calibration overrides with `Machine.with_overlay(...)`:

```bash
verge machine list
verge machine dump p1s --material petg > my_p1s_petg.json
verge check part.gcode --machine my_p1s_petg.json
```

> **`.gcode.3mf` support:** The CLI reads and updates `Metadata/plate_*.gcode` inside `.gcode.3mf` archives via system `python3`'s stdlib `zipfile`; the Python package uses stdlib `zipfile` directly with zero extra dependencies.

---

## 3. Coding Agent Skill & Rust Crate

### Coding Agent Skill

`verge` ships a lightweight [Agent Skill](skills/verge/SKILL.md) (plus a lazy-loaded [Python API & error-fix reference](skills/verge/references/python-api.md)) so coding agents (bb, Claude Code, Codex, Cursor, Antigravity) can lint, patch, hybrid-splice, and self-repair toolpaths in a closed physical-verification loop:

```bash
cp -r skills/verge ~/.bb/skills/verge
```

### Rust Core Architecture

| Module | Responsibility |
| :--- | :--- |
| `ir` | Semantic Toolpath IR (`ExtrudePath`, `TravelMove`, `PauseEvent`, `ToolChangeEvent`, `MacroEvent`, `RawPassthrough`), `ProcessRecipe`, `FunctionalContract`, `TargetGeometry`, `StressField`. |
| `machine` | `MachineProfile` presets (`a1-mini`, `p1s`, `voron`, `prusa-mk4`, `cc2-cosmos`), `MaterialProfile` (`PLA`/`PETG`/`ABS`/`TPU`), 3D `PrintheadEnvelope`, exclusion zones, 5-axis tilt limits. |
| `geometry` | Split-aware concave polygon offsetting, scanline infill, Nophead polyholes, visibility-graph keep-out routing, Connected Fermat Spiral fill. |
| `compiler` | Deterministic multi-pass lowering: island ordering, BrickLayers staggering, reverse-overhangs, layer-time & parametric `auto_fan` cooling, volume-conserving scarf seams, combing/wipe/sloped & spiral Z-hop, fan look-ahead, and modal-safe Klipper/Marlin/Bambu + `G2`/`G3` arc emission with line provenance. |
| `kinematics` | 7-phase jerk-limited S-curve motion planner, `max_z_accel` look-ahead, and volumetric flow / flow-slew estimator. |
| `lifter` / `bgcode` | Lossless `.gcode` (`M82`/`M83`, `G2`/`G3`) & Prusa `.bgcode` → Semantic IR lifter, automatic machine inference, and `splice_region`. |
| `patch` | 3D spatial selectors (`AtPoint`, `ZBand`, `Box3D`, `Feature`) and defect-fix recipes for surgical post-slice repair. |
| `verifier` | Physical & static verifier (bounds, exclusions, 3D nozzle/shroud clearance, lateral bead clearance, NIST-inspired thermal weld & slump history, flow/slew limits, functional contracts, modal/E-tracking hazard audit). |

### Cargo Features

- `preview` *(default)* — Offline self-contained HTML5 3D Canvas viewer (`verge::preview`).
- `gym` — Optional RL / hillclimbing `ToolpathEnv` with 3D defect attribution (`verge::env`).
- `full` — Enables both `preview` and `gym`.

```toml
[dependencies]
verge = { path = "." }                                # default = ["preview"]
# verge = { path = ".", default-features = false }    # core modules only
# verge = { path = ".", features = ["full"] }         # core + preview + gym
```

### Further Reading

- [`docs/machine-abstractions.md`](docs/machine-abstractions.md) — Machine-level abstractions, declarative IR boundaries, and the static `MacroEvent` audit contract.
- [`docs/innovation-precedents.md`](docs/innovation-precedents.md) — Mathematical derivations for scarf seams, PCHIP SAFC, Nophead polyholes, sloped/spiral Z-hop, and fan look-ahead.
- [`tests/literature_benchmarks.rs`](tests/literature_benchmarks.rs) — Executable validation suite covering concave polygon splitting, Connected Fermat Spirals, 5-axis tilt limits, thermal weld optimization, and functional contracts.

## License

Licensed under the [MIT License](LICENSE).
