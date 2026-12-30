# Verge Python API & Error-to-Fix Reference

Load this file when authoring or repairing Python toolpath scripts with `verge`.

## Core API Cheat-Sheet

```python
import verge as vg

# Machines & materials (presets: a1_mini, p1s, voron, prusa_mk4)
m = vg.Machine.p1s().with_material("petg")   # pla | petg | abs | tpu
recipe = m.default_recipe(print_speed=45.0, scarf_seam_length=4.0)
# Or directly: vg.Recipe.for_material("abs", line_width=0.45, layer_height=0.20)

# 2D geometry (Rust-backed)
rect = vg.Region.rect(40, 20, cx=0, cy=0)
ring = vg.Region.circle(radius=18, segments=96)
hole = vg.Region.polyhole(diameter=3.2)      # Nophead compensated hole
inner_islands = rect.offset(-0.8)            # split-aware concave offset -> list[Region]
infill_paths = rect.fill(spacing=1.2, angle=45, z=0.2, recipe=recipe)
spiral_pts = ring.fermat_spiral(spacing=0.6) # zero-travel Connected Fermat Spiral

# Paths & modulation
p = ring.to_path(z=0.2, recipe=recipe, role="outer_wall", layer=0)
p = p.subdivide(max_seg_len=1.0)
p = p.modulate_width(lambda s, x, y, z: 0.42 + 0.18 * s)
p = p.modulate_flow(lambda s, x, y, z: 0.35 if s > 0.5 else 1.0)
p = p.modulate_speed(lambda s, x, y, z: 30.0)

# Programs: from scratch or hybrid-spliced from OrcaSlicer/Bambu/PrusaSlicer
base = vg.Program.load("bracket.gcode.3mf")  # auto-infers machine, preserves start/end
cx, cy = base.center_xy
z0, z1 = base.z_range

band = vg.Program(paths, machine=base.machine).deform_z(
    lambda x, y, z: z + 1.2 * math.cos(math.pi * (x - cx) / 30.0),
    auto_layer_height=True,  # recomputes per-segment layer height for volume conservation
    max_seg_len=1.0,         # subdivides long edges before deforming Z
)
hybrid = base.splice_z(2.0, 4.0, band)       # accepts Program or Iterable[Path]

# Functional contracts (verified automatically)
prog = vg.Program(paths, machine=m, contracts=[
    vg.Contract.airtight(),
    # vg.Contract.conductive_trace(min_width_mm=0.6),
    # vg.Contract.intentional_under_extrusion(min_flow_ratio=0.2, max_flow_ratio=0.5),
])

# Compile, verify, preview, save
compiled = prog.compile(scarf_seam=True, fan_lookahead=True)
report = prog.verify(compiled)
assert report.ok, report.summary()
compiled.preview("preview.html", report=report)
compiled.save("out.gcode")
```

## Error Code → Concrete Fix

| Verification Error / Warning | Cause | How to Fix |
| :--- | :--- | :--- |
| `outside_printable_area` | Coordinates outside bed bounds (remember standalone is centered at `(0,0)`). | Center standalone paths at `(0,0)` or use `base.center_xy` when splicing. |
| `exclusion_zone_violation` | Path enters a machine keepout (e.g. Bambu filament-cutter corner). | Shift part away from the corner or pass `keepout_zones` to route travels around it. |
| `printhead_shroud_collision` | Non-planar slope or ridge intersects the 3D nozzle cone / shroud envelope. | Reduce `deform_z` amplitude/slope, print taller features last, or smooth transitions. |
| `volumetric_flow_exceeded` | `width * height * speed` exceeds `machine.max_volumetric_flow`. | Lower `print_speed`, reduce `line_width`/`layer_height`, or modulate speed down on thick beads. |
| `unsafe_extrusion_geometry` | `layer_height` or `line_width` outside physical nozzle bounds. | Keep `layer_height` in `[0.05, 0.75 * nozzle]` and `line_width` in `[0.6, 2.0] * nozzle`; use `modulate_flow` instead of crushing `layer_height` to near-zero. |
| `thermal_cold_weld` / `thermal_slump_risk` | Layer cools below `t_glass_c` (weak bond) or stays above `t_slump_c` (sagging). | Adjust `print_speed`, `nozzle_temp`, `fan_speed`, or enable cooling pass (`min_layer_time`). |
| `overhang_too_steep` | Step-out exceeds safe unsupported overhang. | Reduce flare/slope angle, widen `line_width`, reduce `layer_height`, or use `deform_z` conformal support. |
| `contract_airtight_violation` | Open seam or visible unclosed gap on an `airtight` contract. | Ensure closed loops (`closed=True`) and enable `scarf_seam_length` on outer walls. |
| `retraction_feedrate_bug` | Pure E-only retract inherits high XY travel feedrate. | Compile through `verge` (which emits explicit retract `F`) rather than raw G-code string formatting. |
