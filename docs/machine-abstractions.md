# Machine-Level Abstractions for `pathcraft-rs`

**Purpose:** Architectural reference cataloging what modern 3D printing slicers (OrcaSlicer, PrusaSlicer, Bambu Studio, Cura, and Klipper ecosystems) currently hide inside opaque G-code string templates—why those opaque templates are hazardous for a verified toolpath compiler—and the clean boundary between **declarative, verifier-visible IR/machine-profile primitives**, **dialect-level backend emissions**, and **statically audited `MacroEvent` escape hatches**.

---

## 1. Taxonomy of What Modern Slicers Hide in Raw G-Code Templates

Across PrusaSlicer, OrcaSlicer, Bambu Studio, Cura, and Klipper (`printer.cfg` macros), critical physical geometry, safety interlocks, and state transitions are scattered across string templates (`machine_start_gcode`, `machine_end_gcode`, `change_filament_gcode` / `toolchange_gcode`, `machine_pause_gcode`, `before_layer_gcode`, `layer_change_gcode`, `filament_start_gcode`, `extruder_start/end_gcode`, `timelapse_gcode`).

| Category | Slicer / Firmware Examples | What Is Encoded in Raw G-Code | Why Opaque Strings Are Hazardous |
| :--- | :--- | :--- | :--- |
| **1. Bed Exclusion & Disallowed Areas** | Bambu/Orca `bed_exclude_area` (e.g., X1C/P1S front-left `18×28 mm` filament-cutter corner); Cura JSON `machine_disallowed_areas` (bed clips, probe overhang, cable strain relief). | Sometimes partially modeled in slicer UI, but frequently bypassed by hardcoded purge/wipe/park coordinates inside `machine_start_gcode` or `change_filament_gcode`. | Moves inside raw templates bypass slicer collision checks; copying a start/wipe template across models (e.g., A1 vs. X1C) crashes the toolhead into the cutter lever, bed clips, or frame. |
| **2. Auxiliary Station Geometry (Purge, Wipe, Cutter, Park)** | Bambu X1C/P1S/A1 rear poop chute, silicone wiper pad, left-frame cutter lever, chute-tap oscillation mods (`G1 Y264.5` / `Y258`), front/side purge lines; Cura prime blobs; Klipper/Voron nozzle scrubbers & purge buckets. | Hardcoded absolute `X/Y/Z` coordinates, feedrates, acceleration overrides (`M204`), and dwell/shake loops embedded directly in start/toolchange/end G-code strings. | Verifier cannot check whether a part, brim, or prime tower intrudes on the wipe/cutter approach path, whether the chute coordinate is outside printable bounds intentionally, or whether a pause/park trajectory collides with already-printed geometry. |
| **3. Multi-Material & Toolchange Sequences** | Bambu `change_filament_gcode` (`M620` AMS sync, retract, cutter actuation, chute purge, cooling dwell, nozzle wipe, return to prime tower); PrusaSlicer `toolchange_gcode`; Cura per-extruder start/end G-code. | Retraction lengths, standby/active nozzle temperatures, purge volumes, mechanical cutter trips, fan bursts to snap strings, and prime-tower handoffs mixed with raw motion. | Opaque strings hide toolhead offsets, purge volume vs. `max_extrude_only_distance`, cold-extrusion hazards during temp swaps, and unverified travel paths between part, chute, and prime tower (see `DESIGN_AUDIT.md §2.7`). |
| **4. Extruder Drive Architecture & Physical Limits** | Direct-drive (`0.2–1.5 mm` retract, PA `0.02–0.06`) vs. Bowden (`3–7 mm` retract, PA `0.4–1.0+`, load/unload `400+ mm`); Klipper `max_extrude_only_distance`, `max_extrude_cross_section`; PrusaSlicer `machine_limits_usage` (`M201`/`M203`/`M204`/`M205`). | Retraction bounds, volumetric flow caps, and axis accel/velocity caps are split between filament scripts, machine-limit blocks, and firmware configs. | Applying Bowden retractions on a direct-drive hotend pulls molten plastic into the cold break (heat-creep jam); exceeding `max_extrude_only_distance` or `max_extrude_cross_section` halts Klipper mid-print; emitting Marlin `M201–M205` to Klipper causes ignored or conflicting limits. |
| **5. Thermal Staging & Safety Envelopes** | Pre-heat standby (`M104 S140–150` during probing to prevent ooze), bed soak (`M190`), final heat-and-wait (`M109`), chamber heating (`M141`/`M191`), Klipper `min_extrude_temp` (~`170°C`), cooldown (`M104 S0`, `M140 S0`). | Ad-hoc ordering of blocking (`M109`/`M190`) vs. non-blocking (`M104`/`M140`) commands inside start, toolchange, pause, and end templates. | Purging or wiping before `M109` finishes triggers firmware cold-extrusion interlocks or grinds filament; heating to full print temp before probing causes nozzle ooze that corrupts Z-offset; forgetting heater shutoff on end/abort creates a thermal safety hazard. |
| **6. Homing, Leveling & Bed-Mesh Lifecycle** | `G28` (home), `QUAD_GANTRY_LEVEL` / `Z_TILT_ADJUST`, `G29` / `BED_MESH_CALIBRATE` (full or adaptive `AREA_START`/`AREA_END`), Marlin `M420 S1`, Klipper `BED_MESH_CLEAR` & `BED_MESH_PROFILE LOAD=...`. | Calibration order is encoded purely by line order in `machine_start_gcode` or a Klipper `START_PRINT` macro. | **Classic `G28` mesh-wipe hazard:** In Marlin (by default) and Klipper, `G28` after mesh load/calibration disables or misaligns bed-mesh compensation. Omitting `BED_MESH_CLEAR` leaks stale meshes from prior prints; mixing `BED_MESH_PROFILE LOAD` with `BED_MESH_CALIBRATE` silently overwrites the intended mesh. |
| **7. Object Labeling & Cancellation (`EXCLUDE_OBJECT`)** | Klipper `EXCLUDE_OBJECT_DEFINE` / `EXCLUDE_OBJECT_START` / `EXCLUDE_OBJECT_END`; Marlin/Prusa `M486`. | Emitted via slicer post-processors or comment-to-command hooks, coupled to `[exclude_object]` firmware config and adaptive mesh bounds. | Start scripts that strip/reorder headers or omit object polygons break mid-print part cancellation and adaptive bed-mesh bounding boxes silently. |
| **8. Modal State & Coordinate-Frame Transitions** | `G90`/`G91` (XYZ absolute/relative), `M82`/`M83` (E absolute/relative), `G92 E0` (E-origin reset), `G20`/`G21` (units), `M220`/`M221` (speed/flow % overrides), `SET_GCODE_OFFSET` (Z babystepping). | Injected casually inside custom pause, wipe, layer-change, or filament scripts (e.g., `G91; G1 Z10; ...` without restoring `G90`). | **Catastrophic modal leak:** Leaving `G91` active turns the next absolute `G1 Z0.2` into a relative crash; switching `M82`↔`M83` or calling `G92 E0` behind the compiler's back desynchronizes E-tracking and dumps or retracts meters of filament. |
| **9. Hardware Verification, Telemetry & Dialect Calibration** | Prusa `M862.1`/`M862.3` (nozzle/model check); Bambu `M1002` (status/routines), `M970`/`M971` (vibration/resonance), `M983`/`M984` (flow dynamics), `M412` (filament sensor); `M900` vs. `SET_PRESSURE_ADVANCE`; timelapse triggers (`TIMELAPSE_TAKE_FRAME`). | Proprietary M-codes and macro calls interspersed directly with motion and thermal commands. | Coupling non-geometric telemetry/calibration codes to motion strings prevents portability across `FirmwareType::{Marlin, Klipper, Bambu}` and obscures which lines mutate physical machine state. |

---

## 2. What MUST Be Promoted to Declarative, Verifier-Visible Primitives

**Design Principle:** *Anything that constrains printable geometry, consumes physical clearance, mutates kinematic/thermal/modal safety invariants, or must be checked before hardware execution belongs in `MachineProfile` or `IRNode`—never hidden inside a raw G-code string.*

The following primitives extend `src/machine.rs` (`MachineProfile`) and `src/ir.rs` (`IRNode`, `Program`) so `src/verifier.rs` and `src/compiler.rs` can reason over them directly.

### 2.1. `MachineProfile` Declarative Extensions (`src/machine.rs`)

1. **Machine-Level Exclusion Zones (`bed_exclusion_zones: Vec<MachineExclusionZone>`)**
   - First-class 2D/3D polygons in machine coordinates, tagged with `ExclusionKind` (`FilamentCutterLever`, `BedClip`, `ProbeKeepOut`, `FrameObstruction`, `PurgeCorridor`).
   - *Example:* Bambu P1S/X1C carries `FilamentCutterLever` at `[0..18, 0..28]` (unless explicitly marked `cutter_disabled = true`).
   - **Verifier enforcement:** Every `ExtrudePath` (and part/brim/skirt/prime-tower footprint) is checked against `bed_exclusion_zones`—distinct from user-specified `Program::keepout_zones` (e.g., captive-nut cavities).

2. **Auxiliary Station Geometry (`stations: MachineStations`)**
   - Structured coordinates and approach envelopes for physical machine fixtures—explicitly allowed to sit outside printable `bed_size` (e.g., Bambu rear chute at `Y > 256`) while still bounded by `axis_travel_limits`:
     - `axis_travel_limits: ([f64; 2], [f64; 2], [f64; 2])` — true mechanical `X/Y/Z` endstop bounds (superset of printable `bed_size`).
     - `purge_chute: Option<PurgeChuteSpec>` — chute XY center, flap-tap stroke bounds, max single-purge volume (`mm³`), cooling dwell.
     - `wipe_pad: Option<WipePadSpec>` — silicone brush/pad XY segment, wipe Z height, stroke count/speed.
     - `filament_cutter: Option<CutterSpec>` — lever actuation XY approach & press coordinates, required pre-cut retract distance.
     - `park_position: Vec2` & `min_park_z_lift: f64` — canonical safe park location for pauses, toolchanges, and print end.
     - `prime_line: Option<PrimeLineSpec>` — start/end XY, width, height, flow (so the verifier checks it does not overlap the first layer of the part!).

3. **Extruder Architecture & Physical Limits (`extruder: ExtruderLimits`)**
   - `drive_kind: ExtruderDriveKind` (`DirectDrive` | `Bowden { tube_length_mm: f64 }`).
   - `retract_distance_range: [f64; 2]` — hard safety envelope (e.g., Direct Drive `[0.0, 2.5] mm`, Bowden `[0.5, 8.0] mm`) to prevent heat-creep jams or under-retraction.
   - `max_retract_speed: f64`, `max_unretract_speed: f64`.
   - `max_extrude_only_distance: f64` & `max_extrude_cross_section: f64` — mirrors Klipper firmware interlocks so the verifier catches `Move exceeds maximum extrusion` / `Move out of range` before emission.
   - `max_volumetric_flow: f64` (already on `MachineProfile`) + optional per-axis kinematic limits (`max_accel_x`, `max_accel_y`, `max_accel_z`, `max_accel_e`, `max_velocity_x/y/z/e`) to accurately constrain bed-slingers (`bed_slinger_y`) and Z-axis limits.
   - `toolheads: Vec<ToolheadSpec>` (for multi-extruder/IDEX/AMS: tool index, nozzle offset `[dx, dy, dz]`, nozzle diameter, shared vs. independent heater).

4. **Thermal & Safety Envelopes (`thermal: ThermalEnvelope`)**
   - `min_extrude_temp: f64` (e.g., `170.0°C`) — hard cold-extrusion interlock checked before every `ExtrudePath`, purge, or prime move.
   - `max_nozzle_temp: f64`, `max_bed_temp: f64`, `chamber_temp_range: Option<[f64; 2]>`.
   - `probe_standby_nozzle_temp: f64` (e.g., `140–150°C`) — ceiling during bed probing to prevent ooze-corrupted Z-offsets.
   - `allow_first_layer_fan: bool` / `min_fan_layer: usize` — prevents cooling passes from breaking first-layer adhesion.

### 2.2. Verifier-Visible IR State-Transition Primitives (`src/ir.rs`)

Instead of relying on raw `machine_start_gcode` / `change_filament_gcode` / `pause_gcode`, promote lifecycle and state transitions into typed IR nodes whose trajectories and preconditions are checked by `src/verifier.rs`:

1. **`PrintStartSpec` / `CalibrationIntent` (Program Prologue)**
   - Declarative flags: `home_axes: bool`, `leveling: LevelingMode` (`None` | `GantryLevel` | `BedTilt`), `bed_mesh: BedMeshPolicy` (`None` | `LoadProfile(String)` | `CalibrateFull` | `CalibrateAdaptive`), `prime_strategy: PrimeStrategy` (`None` | `PrimeLine` | `PurgeChuteAndWipe`).
   - **Invariant guaranteed by compiler & verifier:** Strict phase ordering:
     `ClearMesh → BedHeat + StandbyNozzleHeat → Home (G28) → Gantry/Tilt Level (+ Re-Home Z) → BedMesh (Load XOR Calibrate) → Final Nozzle Heat & Wait (M109 >= min_extrude_temp) → Prime/Wipe`.
   - Eliminates `G28`-after-mesh wiping, stale mesh bleed-over, and cold-extrusion purges by construction.

2. **Expanded `ToolChangeEvent` (Multi-Material / AMS)**
   - Promote from `{ tool_index, purge_length_mm, new_nozzle_temp }` to include:
     - `strategy: ToolChangeStrategy` (`ChutePurgeAndWipe` | `PrimeTower { footprint_xy: Vec<Vec2> }` | `HybridChuteThenTower`).
     - `retract_before_cut_mm: f64`, `standby_temp: Option<f64>`, `active_temp: f64`, `flush_volume_mm3: f64`, `z_hop_mm: f64`.
   - **Verifier checks:** Retract/purge stays within `ExtruderLimits`; nozzle is `>= min_extrude_temp` before purge; park/chute/cutter/tower travel trajectories clear printed 3D occupancy and `keepout_zones`; prime tower does not intersect `bed_exclusion_zones` or part geometry.

3. **Verified `PauseEvent` (Mid-Print Hardware Insertion)**
   - Keep `PauseEvent`, but require `src/verifier.rs` to simulate the full **retract → Z-lift → travel-to-`park_xy` → hold → travel-back → unretract** trajectory against 3D occupancy, `axis_travel_limits`, and `keepout_zones` (fixing `DESIGN_AUDIT.md §2.7`).
   - Add `keep_heaters_on: bool` / `standby_nozzle_temp: Option<f64>` so resume guarantees `M109` re-heat before extrusion.

4. **`ObjectRegion` / `ExcludeObject` Scoping**
   - Attach `object_id: Option<String>` and per-object 2D hull/center metadata on `Program` (or `Provenance`) so the backend deterministically emits `EXCLUDE_OBJECT_DEFINE`/`START`/`END` (Klipper) or `M486` (Marlin) and derives exact adaptive bed-mesh bounding boxes (`AREA_START`/`AREA_END`) without fragile comment post-processing.

5. **`PrintEndSpec` (Program Epilogue)**
   - Declarative `retract_mm`, `z_lift_mm`, `park_xy`, `disable_heaters: true` (mandatory unless explicitly overridden for sequential queue), `disable_fans: true`, `disable_steppers: bool`.

---

## 3. What Remains Dialect-Level Backend Emissions — and How `MacroEvent` Must Be Audited

### 3.1. Dialect-Level Backend Emissions (`src/compiler.rs`)

Once the IR and `MachineProfile` express *physical intent*, the code generator lowers each declarative primitive into target-specific syntax based on `FirmwareType`:

| Declarative Intent | Klipper Backend | Marlin / Prusa Backend | Bambu Backend |
| :--- | :--- | :--- | :--- |
| **Bed Mesh** | `BED_MESH_CLEAR`, `BED_MESH_CALIBRATE ADAPTIVE=1` or `BED_MESH_PROFILE LOAD=...` | `G29` or `M420 S1` | `G29` / `G29.1` ABL routine |
| **Pressure Advance** | `SET_PRESSURE_ADVANCE ADVANCE=...` | `M900 K...` | `M900 K...` / `M983`/`M984` flow dynamics |
| **Kinematic Limits** | `SET_VELOCITY_LIMIT VELOCITY=... ACCEL=... SQUARE_CORNER_VELOCITY=...` | `M201`, `M203`, `M204`, `M205` | `M204 S...` (vendor motion planner) |
| **Object Exclusion** | `EXCLUDE_OBJECT_DEFINE`, `EXCLUDE_OBJECT_START`, `EXCLUDE_OBJECT_END` | `M486 S<idx>`, `M486 A<name>` | `M622` / Bambu object-skip metadata |
| **Hardware/Nozzle Check** | Optional macro assert | `M862.1 P<nozzle>`, `M862.3 P"<model>"` | `M1002` machine/plate check |
| **AMS / Filament Sync** | `T<n>` / ERCF / BoxTurtle macro | `T<n>` / `M600` | `M620 S<n>A` ... `M621 S<n>A` |
| **Non-Geometric Hooks** | `SET_DISPLAY_TEXT`, `TIMELAPSE_TAKE_FRAME`, LED/chamber status macros | `M117`, `M150`, `M73` progress | `M1002 gcode_claim_action`, `M73`, `M970`/`M971` resonance |

**Rule of Thumb:** If a command only affects *wire syntax, vendor-internal calibration, display/telemetry, LEDs, or camera triggers*—and does not alter verified geometry, clearances, or safety envelopes—it belongs strictly in the dialect backend.

### 3.2. Static Audit Contract for Raw `MacroEvent` Escape Hatches

`IRNode::Macro(MacroEvent)` is still necessary for experimental firmware features, custom hardware peripherals (e.g., solenoid triggers, external sensors), and vendor-specific diagnostics. However, **unchecked raw G-code inside `MacroEvent` can silently invalidate every guarantee of `src/verifier.rs`**.

Every `MacroEvent` must pass a **static G-code hazard auditor** in `src/verifier.rs` (running over each tokenized, comment-stripped line of `macro_event.gcode`) before compilation succeeds:

| Hazard Class | Trigger Tokens / Patterns | Default Verifier Action | Safe Escape / Remediation |
| :--- | :--- | :--- | :--- |
| **1. Modal Positioning / Extrusion Leak** | `G91`, `G90`, `M82`, `M83`, `G20` (inches), `G21` | **Error** if a macro enters `G91`, `M82`, or `G20` and does not restore the compiler's canonical state (`G90`, `M83`, `G21`) before exiting—or **Error** on `G20` unconditionally. | Compiler automatically wraps audited macros in state-save/restore (`SAVE_GCODE_STATE`/`RESTORE_GCODE_STATE` on Klipper; explicit `G90`/`M83` epilogue on Marlin/Bambu) *and* verifier rejects unbalanced modal changes. |
| **2. E-Tracker Desync & Flow/Speed Overrides** | `G92 E...`, `M220`, `M221`, `SET_GCODE_OFFSET` | **Error** on `G92 E` (when in absolute E mode) or uncompensated `SET_GCODE_OFFSET` (can stack Z-offsets and crash bed). **Warning/Error** on `M220`/`M221` (breaks verified volumetric flow & kinematic timing). | Express flow/speed changes via `ProcessRecipe::flow_ratio` / `print_speed`, not `M220`/`M221`. |
| **3. Homing & Bed-Mesh Wiping** | `G28`, `G29`, `M420 S0`, `BED_MESH_CLEAR`, `BED_MESH_PROFILE` | **Error** if emitted after print start (`layer_index >= 0` or after any `ExtrudePath`), because `G28` wipes active bed-mesh compensation and risks colliding the gantry with printed parts. | Express homing/meshing exclusively via `PrintStartSpec` / `CalibrationIntent`. |
| **4. Thermal & Cold-Extrusion Hazards** | `M104`, `M109`, `M140`, `M190`, `M141`, `M191`, `SET_HEATER_TEMPERATURE` | **Error** if target temperature exceeds `thermal.max_nozzle_temp` / `max_bed_temp`, OR if `M104 S<T>` drops nozzle below `thermal.min_extrude_temp` (or `S0`) while subsequent `ExtrudePath` nodes exist without an intervening `M109 >= min_extrude_temp`. | Express temperature transitions via `ProcessRecipe::nozzle_temp`/`bed_temp`, `ToolChangeEvent`, or `PauseEvent`. |
| **5. Unverified Motion / Extrusion** | `G0`, `G1`, `G2`, `G3`, `G5`, `G10`, `G11` | **Error** by default inside `MacroEvent`: raw motion/extrusion bypasses `bed_exclusion_zones`, `axis_travel_limits`, `PrintheadEnvelope` 3D collision, and `ExtruderLimits`. | Emit motion as `ExtrudePath` or `TravelMove`; if a hardware-specific motion macro is unavoidable, require explicit `MacroEffects { declares_bounds, restores_modal_state, max_e_mm }` metadata so the verifier can conservatively check bounds. |
| **6. Opaque Firmware Macros** | Klipper extended macros (e.g., `START_PRINT`, `CLEAN_NOZZLE`, `M600`) | **Warning** (or **Error** in strict verification mode) unless the macro name is registered in an allowlist of known side-effect-free telemetry/peripheral macros (e.g., `TIMELAPSE_TAKE_FRAME`, `SET_LED`, `M117`). | Promote functional macros (`CLEAN_NOZZLE`, `M600`) to declarative `IRNode` primitives (`Wipe`, `PauseEvent`, `ToolChangeEvent`). |

---

## 4. Summary: Architectural Decision Matrix

| Concern | Layer | Rationale |
| :--- | :--- | :--- |
| Bed exclusion polygons (cutter corner, clips) | **`MachineProfile` (Declarative)** | Must block part/prime-tower/extrusion placement in verifier. |
| Purge chute, wipe pad, cutter, park coordinates & `axis_travel_limits` | **`MachineProfile` (Declarative)** | Enables verified park/purge/wipe trajectories even outside printable `bed_size`. |
| Direct-drive vs. Bowden limits, `max_extrude_only_distance`, `max_extrude_cross_section`, per-axis accel/vel | **`MachineProfile` (Declarative)** | Prevents firmware halts, heat-creep jams, and bed-slinger instability. |
| `min_extrude_temp`, max heater caps, probing standby temp | **`MachineProfile` (Declarative)** | Enforces cold-extrusion interlocks and thermal safety envelopes statically. |
| Start/calibration order (`G28` vs. mesh), `ToolChangeEvent`, `PauseEvent`, `ObjectRegion`, `PrintEndSpec` | **IR Primitives (`Program` / `IRNode`)** | Eliminates `G28` mesh wipes, unverified park/purge paths, and broken `EXCLUDE_OBJECT`. |
| `M900` vs. `SET_PRESSURE_ADVANCE`, `M201–M205` vs. `SET_VELOCITY_LIMIT`, `M862`, `M620`, `M1002`, `M486` vs. `EXCLUDE_OBJECT_*` | **Dialect Backend (`compiler.rs`)** | Pure wire-format / vendor lowering of verified declarative intent. |
| Custom peripherals, experimental G-code | **`MacroEvent` + Static Hazard Auditor** | Preserves extensibility without silently undermining modal, mesh, thermal, or collision guarantees. |
