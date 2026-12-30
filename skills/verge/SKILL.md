---
name: verge
description: "Lint, post-process, preview, splice, and programmatically author 3D printing toolpaths with verge. Use when checking or fixing G-code/.gcode.3mf files, adding OrcaSlicer/PrusaSlicer post-processing passes, scripting non-planar or variable-width prints, or splicing custom toolpaths into an existing sliced part."
---

# Verge: Verified 3D Printing Toolpaths

Use `verge` as a closed-loop compiler and physical verifier: **never hand unverified G-code to the user**, and **never start a physical print without explicit user confirmation**.

## Pick the right workflow

1. **Check, preview, or post-process an existing sliced file (`.gcode` or `.gcode.3mf`)** — use the CLI first.
   ```sh
   verge check plate.gcode.3mf --json
   verge preview plate.gcode.3mf -o preview.html
   verge postprocess --scarf --fan-lookahead plate.gcode.3mf -o out.gcode.3mf
   ```
   - `verge check` auto-infers the printer and material from slicer headers / `SLIC3R_*` env vars and exits `0` on pass, `1` on physical errors.
   - `verge postprocess` verifies by default before writing (`--no-verify` to opt out) and preserves start/end G-code verbatim.

2. **Modify part of a real sliced print (hybrid slicing — prefer this over coding a whole part from scratch)** — load the slicer file in Python, script only the custom region, splice it back in, verify, and preview:
   ```python
   import verge as vg

   base = vg.Program.load("part.gcode.3mf")
   cx, cy = base.center_xy
   recipe = base.machine.default_recipe(scarf_seam_length=4.0, print_speed=45.0)
   # Build only the custom Z band around (cx, cy), then splice:
   hybrid = base.splice_z(z_min, z_max, custom_paths)
   compiled = hybrid.compile()
   report = hybrid.verify(compiled)
   ```
   Read [references/python-api.md](references/python-api.md) before writing Python scripts.

3. **Author a parametric, non-planar, or functional print from scratch** — use `vg.Machine`, `vg.Region`, `vg.Path`, `Program.deform_z(..., auto_layer_height=True)`, and `vg.Contract` (`airtight`, `conductive_trace`, `intentional_under_extrusion`). Read [references/python-api.md](references/python-api.md) for the exact API.

## Closed-loop verification (required)

Always loop until `report.ok` is true before returning G-code:
1. Run `report = prog.verify(compiled)` (Python) or `verge check <file> --json` (CLI).
2. If `not report.ok`, inspect each error's `code`, `node_index`, `location_xyz`, and `message`, adjust the generating parameters/geometry (see the error-to-fix table in [references/python-api.md](references/python-api.md)), and re-verify.
3. Once `report.ok` is true, generate an offline 3D preview (`compiled.preview("preview.html", report=report)` or `verge preview`) and report the print time, peak volumetric flow, and any remaining warnings to the user.

## Mistakes that break prints

- **Bed coordinates vs. centered coordinates:** Standalone `vg.Program` coordinates are centered at `(0, 0)` (e.g. `[-128..128]` on P1S), whereas lifted slicer G-code uses bed coordinates. Always inspect `base.center_xy` and `base.z_range` before splicing.
- **PLA defaults on non-PLA materials:** Bare `vg.Recipe()` defaults to PLA (`215°C / 60°C`). Always use `machine.default_recipe(...)` or `vg.Recipe.for_material("petg" | "abs" | "tpu")` so temperatures and fan ceilings match the filament.
- **Uncompensated non-planar slopes:** Always keep `auto_layer_height=True` and `max_seg_len=1.0` (the defaults) in `Program.deform_z(...)` so long straight edges subdivide cleanly and extrusion volume adapts to local Z spacing.
- **Stripping printer startup/shutdown:** Never manually rebuild start/end G-code when modifying a sliced file; `Program.load()` + `splice_z()` preserve `preamble_raw`, `epilogue_raw`, `PRINT_START`, homing, bed mesh, and Bambu AMS blocks verbatim.
- **Unprinted assumptions:** Passing `verge check` guarantees geometric, kinematic, flow, and thermal-model safety—not bed adhesion or filament dryness. Always tell the user to inspect `preview.html` before printing.
