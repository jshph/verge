# `verge`

*Named for the horological **verge**—the escapement that governs discrete mechanical motion—and the physical **verge** (boundary) of safe machine limits.*

![Non-planar variable-width oak grain swatch printed directly from Verge G-code](docs/images/nonplanar_oak_swatch.jpg)
*20 × 20 mm non-planar + variable-width (`0.30–0.67 mm`) oak grain swatch printed in matte gray PLA directly from Python via Verge—no STL, no slicer ([`examples/python/03_nonplanar_oak_swatch_cc2.py`](examples/python/03_nonplanar_oak_swatch_cc2.py)).*

**Program, splice, patch, and physically verify 3D-printer toolpaths—after your slicer.**

Mesh slicers are great at flat layers, but they chop curved surfaces into stair-steps, can't weave 3D over-under strands or surgically fix one bad overhang without re-slicing, and have no 3D printhead collision verifier when you or an AI agent edit toolpaths directly. `verge` owns that post-slice layer—lifting `.gcode`, Prusa `.bgcode`, and OrcaSlicer/Bambu `.gcode.3mf` files into a typed toolpath IR (preserving start/end G-code, AMS macros, and `G2`/`G3` arcs) and checking every move against machine physics in milliseconds.

---

## 1. Author or Hybrid-Splice Non-Planar Toolpaths (Python)

Keep OrcaSlicer for 95% of your print (supports, bed mesh, AMS start/end G-code), and script only the non-planar or variable-width region you care about—or author surfaces from scratch like the oak swatch above:

```python
import math
import verge as vg

# Lift an OrcaSlicer plate (keeps firmware start/end G-code & auto-infers machine)
prog = vg.Program.load("knob.gcode.3mf")
cx, cy = prog.center_xy
recipe = prog.machine.default_recipe(print_speed=28.0, scarf_seam_length=7.0)

# Build a twisted, variable-width ribbed grip band and deform it smoothly in Z
layers = [
    vg.Region.circle(14.0, cx=cx, cy=cy, n=96)
    .to_path(z=z, recipe=recipe, closed=True, contracts=[vg.Contract.airtight()])
    .modulate_width(lambda x, y, z: 0.44 + 0.14 * math.cos(16 * math.atan2(y - cy, x - cx) + z))
    for z in (1.6, 1.8, 2.0, 2.2, 2.4, 2.6)
]
grip = vg.Program(layers, machine=prog.machine).deform_z(
    lambda x, y, z: z
    + 0.22 * math.sin(math.pi * (z - 1.55) / 1.10) * math.cos(6 * math.atan2(y - cy, x - cx)),
    auto_layer_height=True,
)

# Splice into the plate, surgically clean up a seam hotspot, verify physics, and save
spliced = prog.splice_z(1.55, 2.65, grip)
patched, _ = spliced.patch_at(cx + 14.0, cy, 3.0, radius=5.0, fix="seam")

compiled = patched.compile(enable_cooling_pass=True, auto_fan=True)
report = patched.verify(compiled)          # 3D nozzle/shroud clearance, flow, thermal, bounds
assert report.ok, report.summary()
compiled.save("knob_textured.gcode")       # open in OrcaSlicer's 60 FPS Preview tab to inspect
```

### Runnable Examples *(stdlib + `verge` only)*

- [`examples/python/01_hybrid_nonplanar_splice.py`](examples/python/01_hybrid_nonplanar_splice.py) — Lift an OrcaSlicer plate, splice a non-planar variable-width grip band (`Contract.airtight()`), and surgically `patch_at` a seam hotspot.
- [`examples/python/02_nonplanar_wicker_weave.py`](examples/python/02_nonplanar_wicker_weave.py) — True 3D over-under woven wicker swatch with arched warp bridges verified against 3D nozzle/shroud collisions.
- [`examples/python/03_nonplanar_oak_swatch_cc2.py`](examples/python/03_nonplanar_oak_swatch_cc2.py) — Physically printed 20 × 20 mm oak grain swatch using `adapt_width_to_spacing(..., fill_gaps=True)` and a layered calibration overlay ([`cc2_pla_matte_cal.json`](examples/configs/cc2_pla_matte_cal.json)).
- [`examples/python/04_conformal_hilbert_saddle.py`](examples/python/04_conformal_hilbert_saddle.py) — Single continuous 3rd-order Hilbert curve printed conformally across a doubly-curved non-planar saddle.

---

## 2. Paint-to-Texture, Patch & Mod in OrcaSlicer (CLI & 1-Click Plugin)

Drag [`integrations/orcaslicer/presets/verge_brushes.orca_filament`](integrations/orcaslicer/presets/verge_brushes.orca_filament) into OrcaSlicer for a 1-drag import of all virtual Verge brushes (`Verge: Oak`, `Verge: Knurl`, `Verge: Scales`, `Verge: Ripple`, `Verge: Fix Overhang`, `Verge: Airtight`). Press **`N`** (Color Painting) to paint any face and click **Slice**—Verge strips the virtual toolchange, applies the non-planar/variable-width texture or fix, verifies 3D collision & flow, and renders straight in OrcaSlicer's 60 FPS Preview tab:

```bash
# Drop into OrcaSlicer / PrusaSlicer → Post-processing scripts (or use the 1-click Orca 2.5+ plugin)
verge postprocess --apply-painted --auto-fan
verge postprocess --bricklayers --reverse-overhangs --auto-fan

# Target textures/fixes without painting via CLI flags or a composable JSON spec (--spec - for stdin)
verge postprocess --texture knurl --surface walls --z-band 25%..75% plate.gcode.3mf -o out.gcode.3mf
verge postprocess --spec plan.json --json plate.gcode.3mf -o out.gcode.3mf

# Turn OrcaSlicer Texture Displacement or sculpted .gcode.3mf / --mesh model.stl tops into non-planar skins (--conformal-pattern auto|contour|streamline|fermat|aligned)
verge postprocess --conformal-top plate.gcode.3mf -o smooth_top.gcode.3mf

# Pre-flight safety audit (--json returns geometry + errors) & surgical 3D patch
verge check plate.gcode.3mf --json
verge patch plate.gcode.3mf --at 128,128,14.2 --radius 8 --fix overhang -o fixed.gcode.3mf
```

Run `verge --help` for all flags (`--spiral-zhop`, `--pause-at-z`, `--scarf`, `--cooling`, `verge machine dump`, etc.), or see [`integrations/orcaslicer/`](integrations/orcaslicer/README.md) for the **1-click OrcaSlicer 2.5+ Python plugin** (zero CLI install required) and `verge_brushes.orca_filament`.

---

## 3. Using with Coding Agents

Clone the repo and open it in your coding agent—the built-in [Agent Skill](skills/verge/SKILL.md) (with [API & error reference](skills/verge/references/python-api.md)) lives in `skills/verge/` so agents pick up the CLI, Python API, and physical verifier automatically.

---

## Install & Docs

```bash
# Python package (prebuilt abi3 wheels on PyPI; import as `import verge`)
pip install verge-3d

# CLI single binary — macOS / Linux (pure Rust, zero runtime deps, including .gcode.3mf)
curl -fsSL https://raw.githubusercontent.com/jshph/verge/main/scripts/install.sh | sh

# CLI single binary — Windows (PowerShell)
irm https://raw.githubusercontent.com/jshph/verge/main/scripts/install.ps1 | iex
```

Prebuilt binaries and checksums are also on [GitHub Releases](https://github.com/jshph/verge/releases), with a Homebrew formula in [`packaging/homebrew/verge.rb`](packaging/homebrew/verge.rb). To build from source: `cargo install --path .` (CLI) or `cd crates/verge-py && maturin develop --release` (Python).

- [`docs/machine-abstractions.md`](docs/machine-abstractions.md) — Declarative machine limits, IR boundaries, and the static `MacroEvent` audit contract.
- [`docs/innovation-precedents.md`](docs/innovation-precedents.md) — Mathematical derivations for scarf seams, PCHIP SAFC, Nophead polyholes, sloped/spiral Z-hop, and fan look-ahead.
- [`tests/literature_benchmarks.rs`](tests/literature_benchmarks.rs) — Executable validation suite for concave splitting, Fermat spirals, 5-axis tilt limits, thermal weld physics, and functional contracts.

## License

Licensed under the [MIT License](LICENSE).
