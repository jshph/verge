# Verge Python API & Error-to-Fix Reference

Load this file when authoring, patching, or repairing Python toolpath scripts with `verge`.

## Core API Cheat-Sheet

```python
import math
import verge as vg

# 1. Machines & materials
# Presets: a1_mini, p1s, voron, prusa_mk4, cc2_cosmos (or Machine.preset(name) / Machine.from_json(path))
m = vg.Machine.p1s().with_material("petg")        # pla | petg | abs | tpu
m = vg.Machine.cc2_cosmos().with_overlay("cal.json")  # deep-merges machine + recipe_defaults + preamble/epilogue
# Also: m.with_overrides({...}), m.with_5axis(max_tilt_deg=30.0)

recipe = m.default_recipe(print_speed=45.0, scarf_seam_length=4.0)
# Or directly: vg.Recipe.for_material("abs", line_width=0.45, layer_height=0.20)
# Clone with tweaks: slow_recipe = recipe.replace(print_speed=25.0, fan_speed=60.0)

# 2. 2D geometry (Rust-backed)
rect = vg.Region.rect(w=40, h=20, cx=0.0, cy=0.0)
ring = vg.Region.circle(r=18.0, n=96, cx=0.0, cy=0.0)
hole = vg.Region.polyhole(r=1.6, cx=0.0, cy=0.0)  # Nophead compensated hole (takes radius r)
inner_islands = rect.offset(-0.8, mitre_limit=2.0) # negative=inset, positive=outset -> list[Region]

# Region.fill() returns 2D polylines: list[list[tuple[float, float]]]
infill_lines = rect.fill(holes=[hole], spacing=1.2, angle=45.0, monotonic=False)
infill_paths = [vg.Path(pts, z=0.2, role="infill", recipe=recipe, layer=0) for pts in infill_lines]

# Static method returning 3D points: list[tuple[float, float, float]]
spiral_pts = vg.Region.fermat_spiral(r=18.0, spacing=0.6, z=0.2, cx=0.0, cy=0.0)
spiral_path = vg.Path(spiral_pts, role="top_solid", recipe=recipe, layer=0)

# 3. Paths, contracts & per-segment modulation
# NOTE: Contracts attach to Path / Region.to_path (NOT Program).
# Contracts: Contract.airtight(), Contract.conductive_trace(),
#            Contract.intentional_under_extrusion(min_flow_ratio=0.3),
#            Contract.stress_aligned(), Contract.interlocking_interface()
p = ring.to_path(
    z=0.2, role="outer_wall", recipe=recipe, feature_id="shell",
    layer=0, closed=True, contracts=[vg.Contract.airtight()],
)
p = p.subdivide(max_seg_len=1.0)
# Path modulators take 3 args (x, y, z) at each segment midpoint (or vertex for deform_z):
p = p.modulate_width(lambda x, y, z: 0.42 + 0.12 * math.sin(x * 0.2))
p = p.modulate_flow(lambda x, y, z: 0.5 if x > 0 else 1.0)
p = p.modulate_speed(lambda x, y, z: 30.0)

# 4. Hybrid loading, Paint-to-Texture/Fix, composable specs, surgical patching & Z-band splicing
base = vg.Program.load("bracket.gcode.3mf")       # or Program.from_gcode(gcode_str, machine=None)
painted, paint_rep = vg.Program.apply_painted("bracket.gcode.3mf")  # apply OrcaSlicer painted textures/fixes & strip virtual T<n>
prog, spec_report = base.apply_spec(spec_dict)    # apply composable JSON spec -> (Program, spec_report dict)
prog, count = base.apply_texture("knurl", surface="walls", z_band=(1.4, 3.6))
# Conformal non-planar top skin from .gcode.3mf/.stl mesh (pattern: "auto"|"aligned"|"contour"|"streamline"|"fermat"):
# Program.conformal_top(mesh_path, *, max_slope_deg=35.0, max_relief_mm=4.0, skin_layers=2, pattern="auto", conformal_perimeters=1) -> tuple[Program, dict]
prog, conf_rep = base.conformal_top("bracket.gcode.3mf", max_slope_deg=35.0, max_relief_mm=4.0, skin_layers=2, pattern="auto", conformal_perimeters=1)
cx, cy = base.center_xy
z0, z1 = base.z_range                             # also base.bounds -> ((min_x,min_y,min_z),(max_x,max_y,max_z))

# Surgical patch (non-mutating; returns (patched_program, patch_report_dict)):
patched, patch_rep = base.patch_at(cx, cy, 12.0, radius=10.0, fix="overhang", speed_scale=0.6)
patched, patch_rep = base.patch_z(4.0, 8.0, fix="weak-layer", nozzle_temp_delta=5.0)
# Optional patch kwargs: speed_scale, fan_speed, fan_lead_time, flow_scale,
#   wipe_distance, scarf_seam_length, z_hop, accel, nozzle_temp_delta
# Mid-print pause at Z >= mm:
paused = base.insert_pause(z=12.4, message="Insert M3 nut")

# Non-planar deformation & variable-width passes across a Program:
band = vg.Program(paths, machine=base.machine, keepouts=[
    vg.KeepOut("fixture", [(-5, -5), (5, -5), (5, 5), (-5, 5)], z_min=0.0, z_max=10.0),
]).deform_z(
    lambda x, y, z: z + 1.2 * math.cos(math.pi * (x - cx) / 30.0),
    auto_layer_height=True,  # recomputes per-segment layer height for volume conservation
    max_seg_len=1.0,         # subdivides long edges before deforming Z
).modulate_width(
    lambda x, y, z: 0.45 + 0.15 * abs(math.sin(y * 0.1)),
    max_seg_len=1.0, clamp_to_nozzle=True, adapt_speed=True, roles=("texture",),
).adapt_width_to_spacing(
    roles=("texture",), overlap=1.05, clamp_to_nozzle=True,
    adapt_speed=True, fill_gaps=True, min_gap_length=1.5,
)
hybrid = base.splice_z(2.0, 4.0, band)            # accepts Program or Iterable[Path]

# 5. Compile, verify, save
# compile() explicit kwargs (all default False):
#   bricklayers, reverse_overhangs, spiral_z_hop, auto_fan
# Additional **options (defaults shown):
#   enable_island_ordering=True, enable_cooling_pass=True, enable_fan_lookahead=True,
#   enable_parametric_fan=False, enable_combing=True, enable_wipe=True,
#   enable_scarf_seam=True, enable_safc=True, enable_bricklayers=False,
#   bricklayers_flow_boost=1.05, enable_reverse_overhangs=False
compiled = hybrid.compile(auto_fan=True, bricklayers=False, reverse_overhangs=False, spiral_z_hop=False)
report = hybrid.verify(compiled)                  # optional: target=TargetGeometry(...), stress_field=StressField...
assert report.ok, report.summary()
compiled.save("out.gcode")                        # open in OrcaSlicer to inspect

# Standalone raw G-code audit (returns dict with ok, errors, warnings, metrics, kinematics):
audit = vg.check_gcode(compiled.gcode, machine=m)
```

### Defect Presets (`fix=` in `patch_at` / `patch_z` and `--fix` in `verge patch`)
`overhang` | `stringing` | `seam` | `bridge` | `ringing` | `weak-layer` | `under-extrusion` | `over-extrusion` (hyphens or underscores accepted).

### Composable JSON Spec (`verge postprocess --spec <file.json|-> --json` & `base.apply_spec(spec_dict)`)
- **`mods`**: `{ bricklayers, reverse_overhangs, spiral_z_hop, auto_fan, scarf, cooling, fan_lookahead, travel_opt, apply_painted, conformal_top, conformal_max_slope_deg, conformal_pattern, conformal_perimeters }`
- **`operations`**: list of `{ texture | fix | airtight, where, keep_smooth, allow_empty }`
  - **`where`**: `{ surface ("all"|"walls"|"top"), z_band ([min, max] in mm or "%"), facing (["front"|"back"|"left"|"right"|"+x"|"-x"|"+y"|"-y"]), angle_deg ([min, max]), box ([[x0,y0,z0],[x1,y1,z1]]), at ([x,y,z]), radius_mm, object, feature }`
  - **`keep_smooth`**: `{ holes (bool), overhangs_deg (float), exclude_box ([[x0,y0,z0],[x1,y1,z1]]) }`
- **Output audit (`spec_report`)**: `{ ok, operations: [{ index, action, matched_paths, textured_area_mm2, actual_z_range, actual_bounds_min, actual_bounds_max, facing_breakdown, masked_out, empty_error }] }`

## Verification Codes → Concrete Fix

All `code` strings match `src/verifier.rs` verbatim (`Error` fails `report.ok`; `Warning` is advisory).

| Code | Severity | Cause | How to Fix |
| :--- | :--- | :--- | :--- |
| `outside_printable_area` | Error | Coordinates outside bed bounds (standalone is centered at `(0, 0)`; lifted G-code uses bed coords). | Center standalone paths at `(0, 0)` or offset around `base.center_xy` when splicing. |
| `exclusion_zone_violation` | Error | Path enters a machine exclusion zone (e.g. Bambu filament-cutter corner). | Shift part away from the keepout corner or shrink footprint. |
| `travel_crosses_keepout` | Error | Non-extruding travel crosses a user `KeepOut` zone. | Pass `keepouts=[vg.KeepOut(...)]` to `Program` and keep `enable_combing=True`, or raise `z_hop`. |
| `nozzle_tip_collision` | Error | Nozzle tip plows into already-deposited material on non-planar/revisited geometry. | Align toolpaths along Z-contours, sweep low-to-high, or reduce `deform_z` slope/amplitude. |
| `printhead_shroud_collision` | Error | Non-planar slope or tall feature intersects the 3D nozzle cone / fan shroud envelope. | Reduce `deform_z` amplitude/slope, print taller features last, or smooth transitions. |
| `travel_collision` / `travel_shroud_collision` | Error | Travel move clips printed geometry with the nozzle tip or fan shroud. | Increase `z_hop`, enable `spiral_z_hop=True`, or print lower regions before taller peaks. |
| `lateral_bead_collision` | Warning | Same-layer adjacent beads overlap excessively laterally. | Increase strand spacing or reduce `line_width` / `overlap` in `adapt_width_to_spacing`. |
| `unsupported_in_air` | Error | Extrusion starts or runs in mid-air with no supporting layer beneath. | Lower Z to touch the previous layer, add support/base layers, or mark intended spans as `role="bridge"`. |
| `overhang_too_steep` | Warning | Step-out exceeds safe unsupported overhang angle. | Reduce flare/slope, widen `line_width`, reduce `layer_height`, enable `reverse_overhangs=True`, or patch with `fix="overhang"`. |
| `bridge_too_long` / `bridge_low_fan` | Warning | Bridge span exceeds safe distance or fan speed is too low during bridging. | Shorten span, raise `fan_speed` on bridge paths, or patch with `fix="bridge"`. |
| `volumetric_flow_exceeded` | Warning | `stadium_area(w, h) * flow_ratio * speed` exceeds `machine.max_volumetric_flow`. | Lower `print_speed`, reduce `line_width`/`layer_height`, or pass `adapt_speed=True`. |
| `extruder_flow_slew_exceeded` | Error / Warning | Rapid volumetric flow jump `dQ/dt` exceeds `extruder.max_flow_slew_rate` (Error if `> 2.5×`). | Smooth width/Z transitions, subdivide long segments, or reduce speed across transitions. |
| `invalid_extrusion_geometry` | Error | Non-positive/NaN width or height, or `line_width` outside hard physical nozzle bounds. | Keep positive finite `line_width` & `layer_height`, or use `clamp_to_nozzle=True`. |
| `unsafe_extrusion_geometry` | Warning | `line_width` or `layer_height` outside safe nozzle envelope (`~0.6–2.2×` / `~0.15–0.85×` nozzle). | Stay within nozzle bounds, pass `clamp_to_nozzle=True`, or attach `Contract.intentional_under_extrusion(...)`. |
| `bead_aspect_ratio_risk` | Warning | `line_width / layer_height` is below `min_width_to_height_ratio` (poor squish). | Increase `line_width` or reduce `layer_height` so `w / h >= 1.05`. |
| `segment_array_length_mismatch` | Error | Per-segment `line_width`/`layer_height`/`print_speed` length ≠ `len(points) - 1`. | Use `Path.modulate_*` / `Program.modulate_width` instead of hand-sizing arrays. |
| `cold_weld_delamination_risk` | Warning | Previous layer cooled below `t_glass_c` before next bead arrives (weak weld). | Increase `nozzle_temp`, lower `fan_speed` (or use `compile(auto_fan=True)`), or patch with `fix="weak-layer"`. |
| `thermal_slump_risk` / `thermal_layer_too_fast` | Warning | Layer stays above `t_slump_c` or completes faster than minimum cooling time. | Keep `enable_cooling_pass=True`, lower `print_speed`, or raise `fan_speed`. |
| `visible_stringing_risk` | Warning | Unwiped/unretracted visible travel crosses open air. | Set `wipe_distance` / `retract_distance`, keep `enable_wipe=True`, or patch with `fix="stringing"`. |
| `kinematic_stutter` | Warning | Very short segments exceed firmware planner throughput. | Reduce over-subdivision (`max_seg_len >= 0.5–1.0 mm`) or lower speed on dense curves. |
| `stability_tip_risk` / `bed_slinger_shaking` | Warning | Tall narrow print risks tipping or bed-slinger Y-axis oscillation. | Add a wider base/brim, lower `accel` / `print_speed` at high Z, or patch with `fix="ringing"`. |
| `unsafe_temperature` / `unsafe_retraction_distance` | Error | Nozzle/bed temp or retract distance outside machine extruder limits. | Use `machine.default_recipe(...)` or `Recipe.for_material(...)` and stay within `machine.extruder` bounds. |
| `tool_tilt_exceeds_machine_limit` | Error | 5-axis `normals` tilt exceeds `machine.max_tilt_deg`. | Clamp normal tilt or configure `machine.with_5axis(max_tilt_deg)`. |
| `airtight_seam_breach` | Error | Open loop or unscarfed/unclosed seam on a `Path` with `Contract.airtight()`. | Use `closed=True`, set `scarf_seam_length > 0`, and keep `enable_scarf_seam=True`. |
| `conductive_trace_break` | Error | Discontinuity or break in a `Path` with `Contract.conductive_trace()`. | Keep trace polyline continuous without mid-trace retracts/gaps. |
| `stress_alignment_contract_weak` / `interlocking_interface_missing` | Warning | Toolpaths misaligned with `StressField` or missing interlocking interface overlap. | Align path tangents to principal stress or add overlapping multi-material interface passes. |
| `target_geometry_mismatch` / `target_geometry_void_filled` | Error | Toolpath misses `TargetGeometry` coverage/features or extrudes inside `forbidden_points`. | Ensure all required features are generated and clip paths out of void/hole regions. |
| `retraction_feedrate_bug` | Error | Pure E-only retract inherits high XY travel feedrate. | Compile through `verge` (which emits explicit retract `F`) rather than hand-formatting G-code. |
| `missing_gcode_mode` | Error / Warning | Raw G-code omits `G90` or `M82`/`M83` positioning/extrusion mode. | Emit explicit `G90` and `M83`/`M82` in preamble or compile through `verge`. |
| `macro_modal_hazard` / `macro_mesh_wipe_hazard` / `macro_blocking_wait` | Error / Warning | `Macro` leaves relative mode, wipes bed mesh (`G28` mid-print), or blocks with `M109`/`M190`. | Restore `G90`/`M83` inside macros, avoid mid-print `G28`, and prefer non-blocking temp changes. |
