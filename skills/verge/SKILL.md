---
name: verge
description: "Lint, paint-to-texture, surgically patch, post-process, splice, and programmatically author 3D printing toolpaths with verge. Use when checking or fixing .gcode/.bgcode/.gcode.3mf files, applying OrcaSlicer painted textures/fixes or post-processing passes, scripting non-planar or variable-width prints, or splicing custom toolpaths into an existing sliced part."
---

# Verge: Verified 3D Printing Toolpaths

Use `verge` as a closed-loop compiler and physical verifier: **never hand unverified G-code to the user**, and **never start a physical print without explicit user confirmation**.

## Pick the right workflow

1. **2-command agent workflow (inspect geometry → pipe composable JSON spec)** — start with `verge check --json` (returns `geometry`: `bounds_min`, `bounds_max`, `center_xy`, `z_range`, `layer_count`, `top_surface_z_levels`, `objects`, `painted_tools`), then pipe a JSON spec into `verge postprocess --spec - --json`:
   ```sh
   verge check plate.gcode.3mf --json
   verge postprocess --spec - --json plate.gcode.3mf -o out.gcode.3mf <<'JSON'
   {
     "mods": { "auto_fan": true, "bricklayers": true },
     "operations": [
       {
         "texture": "knurl",
         "where": { "surface": "walls", "z_band": ["25%", "75%"], "facing": ["front", "right"] },
         "keep_smooth": { "holes": true, "overhangs_deg": 45.0 }
       }
     ]
   }
   JSON
   ```
   - Also accepts `--spec plan.json`; `--json` returns a `spec_report` audit (`ok`, per-operation `matched_paths`, `textured_area_mm2`, `actual_z_range`, `facing_breakdown`, `masked_out`, `empty_error`). See [references/python-api.md](references/python-api.md) for the full `mods` (including `conformal_top`)/`where`/`keep_smooth` schema.
   - `verge check` auto-infers printer/material and exits `0` on pass, `1` on physical errors. Machine profiles: `verge machine list`, `verge machine dump cc2-cosmos --material petg > my_machine.json`.
   - **With OrcaSlicer CLI:** `orca-slicer --slice 0 --export-3mf plate.gcode.3mf project.3mf` *(wrap headless Linux with `xvfb-run -a`; macOS: `/Applications/OrcaSlicer.app/Contents/MacOS/OrcaSlicer`)*.

2. **Paint-to-Texture/Fix, unpainted `--texture`, surgical `verge patch`, or single-flag passes** — all support `.gcode`, `.bgcode`, and `.gcode.3mf`, verify by default (`--no-verify` to opt out), and preserve start/end G-code verbatim:
   ```sh
   # Paint-to-Texture/Fix (1-drag verge_brushes.orca_filament into OrcaSlicer, paint with N):
   verge postprocess --apply-painted --auto-fan plate.gcode.3mf -o textured.gcode.3mf
   # Quick unpainted texture or surgical repair (--at/--radius, --z-band, --box, --feature):
   verge postprocess --texture oak --surface top plate.gcode.3mf -o oak_top.gcode.3mf
   verge patch part.gcode.3mf --at 125,110,14.2 --radius 8 --fix overhang -o fixed.gcode.3mf
   # Non-planar conformal top skin from embedded .gcode.3mf mesh (optional --mesh <file.3mf|file.stl> --max-slope <deg> --conformal-pattern auto|aligned|contour|streamline|fermat):
   verge postprocess --conformal-top plate.gcode.3mf -o smooth_top.gcode.3mf
   # Whole-file passes: --scarf --fan-lookahead --bricklayers --reverse-overhangs --spiral-zhop --auto-fan --pause-at-z 12.4
   ```
   - `--fix` presets: `overhang`, `stringing`, `seam`, `bridge`, `ringing`, `weak-layer`, `under-extrusion`, `over-extrusion` (combinable with `--speed-scale`, `--fan`, `--fan-lead`, `--flow-scale`, `--wipe`, `--scarf`, `--z-hop`, `--accel`, `--temp-delta`).

3. **Modify part of a real sliced print (hybrid slicing — prefer over coding from scratch)** — load the slicer file in Python, run `base.apply_spec(spec_dict)` / `base.apply_texture(...)` / `base.conformal_top("plate.gcode.3mf")` / `vg.Program.apply_painted(...)`, or script and splice only the custom region:
   ```python
   import verge as vg

   base = vg.Program.load("part.gcode.3mf")
   prog, spec_report = base.apply_spec(spec_dict)   # or base.apply_texture("knurl", surface="walls", z_band=(1.4, 3.6))
   # Or build a custom Z band around base.center_xy and splice: hybrid = base.splice_z(z_min, z_max, custom_paths)
   compiled = prog.compile()
   report = prog.verify(compiled)
   ```
   Read [references/python-api.md](references/python-api.md) before writing Python scripts.

4. **Author a parametric, non-planar, variable-width, or functional print from scratch** — use `vg.Machine` presets (`a1_mini`, `p1s`, `voron`, `prusa_mk4`, `cc2_cosmos`) with `.with_overlay("my_cal.json")`, `vg.Region`, `vg.Path(..., contracts=[...])`, `Program.deform_z(..., auto_layer_height=True)`, `Program.modulate_width(...)`, `Program.adapt_width_to_spacing(..., fill_gaps=...)`, and `compile(auto_fan=True, bricklayers=..., reverse_overhangs=..., spiral_z_hop=...)`. Read [references/python-api.md](references/python-api.md) for exact signatures.

## Non-planar & textured surface rules

- **Separate dense core from textured skin:** Keep non-top structural layers dense, and cross the core layer directly underneath a textured top skin at 45°–90° so top beads bridge across solid support instead of sinking into stacked parallel valleys.
- **Close gaps on diverging curves:** For constant-spacing ripples, keep `spacing <= line_width`. For curving/diverging streamlines (e.g. wood grain parting around a knot), run `prog.adapt_width_to_spacing(roles=("texture",), clamp_to_nozzle=True, adapt_speed=True)`—and pass `fill_gaps=True` to insert tapered medial fill strands where spacing exceeds `max_line_width` (`~2.2×` nozzle diameter).
- **Flow along contours & sweep low-to-high:** Align toolpaths *along* Z-ridges rather than plowing perpendicular across steep cliffs (prevents `nozzle_tip_collision` and `extruder_flow_slew_exceeded`). On steep relief, print lower valleys before taller adjacent peaks.
- **Use parametric fan control on slow prints:** Pass `compile(auto_fan=True)` (or `verge postprocess --auto-fan`) instead of copying high-speed slicer fan profiles (`100%` part + `50%` Aux) onto slow `25–35 mm/s` non-planar prints, which over-cools thin beads and weakens interlayer adhesion.

## Closed-loop verification (required)

Always loop until `report.ok` is true before returning G-code:
1. Run `report = prog.verify(compiled)` (Python) or `verge check <file> --json` (CLI).
2. If `not report.ok`, inspect each error's `code`, `node_index`, `location_xyz`, and `message`, adjust the generating parameters/geometry (see the error-to-fix table in [references/python-api.md](references/python-api.md)), and re-verify.
3. Once `report.ok` is true, save the verified `.gcode`/`.gcode.3mf` (ready to inspect in OrcaSlicer's Preview tab) and report the print time, peak volumetric flow, and any remaining warnings to the user.

## Mistakes that break prints

- **Bed coordinates vs. centered coordinates:** Standalone `vg.Program` coordinates are centered at `(0, 0)` (e.g. `[-128..128]` on P1S), whereas lifted slicer G-code uses bed coordinates. Always inspect `base.center_xy` and `base.z_range` before splicing.
- **PLA defaults on non-PLA materials:** Bare `vg.Recipe()` defaults to PLA (`215°C / 60°C`). Always use `machine.default_recipe(...)` or `vg.Recipe.for_material("petg" | "abs" | "tpu")` so temperatures and fan ceilings match the filament.
- **Contracts belong on `Path`, not `Program`:** Pass `contracts=[vg.Contract.airtight()]` to `vg.Path(...)` or `Region.to_path(...)`; `vg.Program(...)` does not accept a `contracts` keyword argument.
- **Uncompensated non-planar slopes:** Always keep `auto_layer_height=True` and `max_seg_len=1.0` (the defaults) in `Program.deform_z(...)` so long straight edges subdivide cleanly and extrusion volume adapts to local Z spacing.
- **Stripping printer startup/shutdown:** Never manually rebuild start/end G-code when modifying a sliced file; `Program.load()` + `splice_z()` / `patch_at()` / `patch_z()` preserve `preamble_raw`, `epilogue_raw`, `PRINT_START`, homing, bed mesh, and Bambu AMS blocks verbatim.
- **Unprinted assumptions:** Passing `verge check` guarantees geometric, kinematic, flow, and thermal-model safety—not bed adhesion or filament dryness. Always tell the user to inspect the output in OrcaSlicer before printing.
