# PathCraft-RS — Iteration 1 Goal-Alignment Review

**Reviewer Role:** Iteration 1 Goal-Alignment Reviewer  
**Scope:** `src/ir.rs`, `src/machine.rs`, `src/lifter.rs`, `src/compiler.rs`, `src/verifier.rs`, `src/kinematics.rs`, `src/geometry.rs`, `src/env.rs`, `src/main.rs`  
**Current Generalization Grade:** **8.3 / 10** (strong Iteration 1 leap; clear, bounded path to **9.3+ / 10** in Iteration 2)

---

## 1. What Genuinely Improved in Iteration 1

Iteration 1 moved `pathcraft-rs` from a promising prototype to a coherent, zero-bloat (`serde` + `serde_json` only) semantic toolpath compiler, verifier, and Gym:

1. **Non-gameable verification & Gym (`src/verifier.rs`, `src/ir.rs`, `src/env.rs`):**
   - External ground-truth `StressField` (`Uniform`, `CantileverArch`) on `TaskSpec` closes the self-declared `stress_direction` cheat.
   - `TargetGeometry::forbidden_points` + `geometry_precision` (`target_geometry_void_filled` error at `< 85%`) closes the solid-block reward hack.
   - `present_features` now requires `IRNode::Extrude` with `length > 1e-6`, closing zero-length/travel feature spoofing.
2. **Declarative machine safety & macro auditing (`src/machine.rs`, `src/verifier.rs` Check 12):**
   - `MachineExclusionZone`, `park_position`, `purge_position`, and `ExtruderLimits` replace raw-G-code assumptions with explicit machine contracts.
   - Raw `MacroEvent` auditing catches unclosed `G91`/`M82` modal corruption, `G28` bed-mesh wipes without `M420`/`BED_MESH_PROFILE`, and mid-print blocking `M109`/`M190`.
3. **Universal G-code lifter & CLI (`src/lifter.rs`, `src/main.rs`):**
   - `pathcraft check <file.gcode>` lifts OrcaSlicer/PrusaSlicer/Bambu/Cura/Klipper/Marlin/gcoordinator G-code (including `G2`/`G3` arc linearization, `G10`/`G11`, `M204`/`SET_VELOCITY_LIMIT`, `M900`/`SET_PRESSURE_ADVANCE`, and slicer feature comments) without panicking on malformed lines.
4. **NIST-inspired local thermal weld history (`src/verifier.rs` Check 2):**
   - Multi-interval 3D Z-occupancy grid now stamps `deposit_time_s` per cell and evaluates inter-layer substrate temperature (`mean_weld_strength`, `cold_weld_ratio`, `thermal_slump_ratio`), wired into `ToolpathEnv`.
5. **Compiler quality & functional contracts (`src/compiler.rs`, `src/ir.rs`, `src/geometry.rs`):**
   - Pass 0 multi-island nearest-neighbor ordering, complementary volume-conserving scarf seams (`F_in(t) + F_out(t) = 1.0`), 45° sloped Z-hop, SAFC short-segment flow compensation, safe `ToolChange`/`Pause` park & return routing, `polyhole_xy`, and `FunctionalContract` enforcement for `Airtight`, `ConductiveTrace`, and `IntentionalUnderExtrusion`.
6. **Discipline against the "accidental slicer" trap:**
   - The crate stayed focused on semantic toolpath IR, verification, and optimization—no STL/mesh slicing bloat crept in.

---

## 2. Candid Gap Audit: What Is Half-Wired, Broken, or Missing

### A. Self-Inflicted `unsafe_extrusion_geometry` Warnings on Demo 1 & Demo 4
- **Root cause:** `pass_scarf_seam` (`src/compiler.rs:1001-1014`) implements the outgoing scarf-seam taper by scaling `layer_height` by `f_out = 0.5 * (1.0 - t)`. As `t -> 1`, `tail_heights` drops to `~0.005 mm`.
- Check 12b (`src/verifier.rs:2124-2148`) then validates `compiled.resolved_nodes` against `min_layer_height_ratio * nozzle_diameter` (`0.15 * 0.4 = 0.06 mm`) and flags every scarf-seamed wall in **Demo 1 (improved)** and **Demo 4 (improved)** with `unsafe_extrusion_geometry`.
- **Deeper IR smell:** `ProcessRecipe::flow_ratio` (`src/ir.rs:203`) is still a scalar `f64` instead of `SegmentValue`. That forced `pass_scarf_seam` to abuse `layer_height` for flow tapering, and also blocks clean per-segment flow modulation for DefeXtiles, 4D-printed strain gradients, and corner-flow compensation.

### B. Half-Wired IR Fields & Unimplemented Functional Contracts
1. **`ExtrudePath::tool_normals` (`src/ir.rs:262`) is effectively dead weight today:**
   - `reversed()` (`ir.rs:324`) and `split_extrude_before_end()` (`compiler.rs:764`) propagate it, **but**:
     - `pass_scarf_seam` (`compiler.rs:903-1044`) ignores `tool_normals` entirely—silently leaving `tool_normals.len()` out of sync with `points.len()` after subdivision/tail-out.
     - `compiler.rs` Pass 5 never reads `tool_normals` (no 5-axis A/B/C or I/J/K emission, no rejection/warning when tilted normals target a 3-axis machine).
     - `verifier.rs` never reads `tool_normals`: `build_shroud_kernel` assumes a fixed vertical `+Z` tool axis, and `MachineProfile` has no `max_tilt_deg` / rotary-axis capability field.
2. **Two of five `FunctionalContract` variants are unverified (`src/ir.rs:243-244`):**
   - `FunctionalContract::StressAligned` and `FunctionalContract::InterlockingInterface` are never matched in Check 13 (`src/verifier.rs:2296-2405`).
   - Additionally, Check 13 (`verifier.rs:2391-2400`) marks `saw_break = true` on **all** active `Airtight` and `ConductiveTrace` entries whenever *any* travel occurs—meaning an unrelated travel between two other features can falsely break a `ConductiveTrace` or `Airtight` feature that resumes later, and `conductive_active` does not verify bead continuity across toolchanges.

### C. `geometry.rs::offset_polygon` Still Fails on Concave Splits & Lacks Variable-Width / CFS Primitives
- `offset_polygon` (`src/geometry.rs:211-320`) returns `Vec<Vec<Vec2>>`, **but only ever returns 0 or 1 polygon**. Lines `313-315`:
  ```rust
  if has_self_intersection(&cleaned) {
      return Vec::new();
  }
  ```
- Any concave polygon that pinches into two or more islands on inward offset (dumbbells, H-brackets, C-clips, thin-walled enclosures with bosses) self-intersects and **silently vanishes**, dropping inner walls/infill. On outward offsets (`route_around_keepouts`, `geometry.rs:560`), concave keepout zones fail and fall back to a coarse bounding box.
- From the CAM literature, we still lack two high-leverage, non-slicer-bloat path primitives:
  - **Concave polygon splitting / boolean loop extraction** for `offset_polygon`.
  - **Connected Fermat Spirals (CFS)** or **medial-axis variable-width centerline** helpers to actually populate `SegmentValue::PerSegment` `line_width` for thin walls and continuous single-stroke area fills.

### D. `kinematics.rs` Is Still Trapezoidal (Infinite Jerk) & Disconnected from Thermal Timestamps
- `segment_trapezoid_profile` (`src/kinematics.rs:48-76`) is pure constant-acceleration trapezoidal/triangular motion with Klipper `square_corner_velocity`.
  - No jerk limit (`max_jerk` / S-curve 7-segment timing or ringing/jerk-spike metric).
  - No Z-axis acceleration limit (Z moves only clamp velocity to `max_z_velocity`, using XY `max_accel` = 10,000 mm/s²).
- **Coupling bug with Check 2 thermal history:** `verifier.rs:888-890` advances `sim_time_s += s_ds[k] / spd_k` (nominal constant speed, ignoring acceleration/deceleration and corner slowdowns) rather than using kinematic segment durations from `simulate_kinematics`. On small features and dense curves, nominal `ds / v` underestimates layer time by 2–3×, biasing `T_sub` and `thermal_slump_ratio`.

### E. `lifter.rs` & `pathcraft check` Will Produce False Positives on Real Slicer G-Code
Testing `pathcraft check` against real OrcaSlicer / Bambu Studio / PrusaSlicer G-code exposes five concrete issues:
1. **Wiped travels falsely flagged as unwiped (`lifter.rs:111` vs `verifier.rs:1641`):** `lifter.rs` sets `wipe_while_retracting = true` when seeing `-E` during XY motion, **but leaves `wipe_points: None`**. Check 8 (`verifier.rs:1641`) only checks `t.wipe_points.is_none()`, so every real slicer wipe-retract is falsely counted in `unwiped_visible_travels`.
2. **Arachne / gap-fill width mismatch (`lifter.rs:178-179` vs `machine.rs:79-80`):** `estimate_width_and_flow` accepts `0.5..2.5 * nd`, while `ExtruderLimits` flags `< 0.6 * nd` or `> 2.2 * nd`. Valid OrcaSlicer Arachne thin walls and gap-fills will trigger `unsafe_extrusion_geometry` warnings.
3. **Start/end G-code prime lines & parking (`lifter.rs:781`, `verifier.rs:1988-2005`):** Bambu/Prusa start G-code prime lines along the front bed edge and end-G-code park moves can intersect `MachineExclusionZone` (e.g. `filament_cutter_corner`) because the lifter does not tag `; EXECUTABLE_BLOCK_START` / `;TYPE:Custom` / prime-line sections, and Check 12a only exempts `ToolChange`/`Pause` travels touching `park_position`/`purge_position`.
4. **Raw G-code audit skipped in `pathcraft check` (`main.rs:123`):** `cmd_check` calls `verify_program(&prog, None, None)`, so Check 11 (`audit_compiled_gcode`, which catches retraction feedrate bugs and missing `G90`/`M83`) never runs on external G-code!
5. **Hardcoded CLI machines & hardcoded PLA thermal constants:** `main.rs` only accepts 3 hardcoded `--machine` names (no `--machine <profile.json>` loader and no auto-detection of nozzle/filament/printer from slicer header comments), and `verifier.rs:980-994` hardcodes PLA temperatures (`T_amb=40°C`, `tau=12s`, `T_cold=60°C`, `T_slump=165°C`) ignoring `fan_speed`, `bed_temp`, and polymer type (PETG/ABS/TPU/PC).

---

## 3. Top 5 Concrete Priorities for Iteration 2 (Path to `9.3+ / 10`)

### Priority 1 — Fix Scarf Seam / Flow IR & Finish Wiring `FunctionalContract` + `tool_normals`
- **Files:** `src/ir.rs`, `src/compiler.rs`, `src/verifier.rs`, `src/machine.rs`
- **Changes:**
  1. Promote `ProcessRecipe::flow_ratio` from `f64` to `SegmentValue` (with `#[serde(deserialize_with = ...)]` or helper so scalar JSON still deserializes cleanly). Update `pass_scarf_seam` to taper `flow_ratio` (keeping `layer_height` physical) and preserve/interpolate `tool_normals`. **Result:** 0 `unsafe_extrusion_geometry` warnings on Demo 1 and Demo 4.
  2. Implement Check 13 enforcement for `FunctionalContract::StressAligned` (assert per-path alignment against `StressField` or `stress_direction` `>= 0.85`) and `FunctionalContract::InterlockingInterface` (verify geometric overlap/interleaving across adjacent tool indices or layers). Scope `airtight_active` / `conductive_active` break detection so unrelated travels don't cause false positives.
  3. Add `max_tilt_deg: f64` (`0.0` for 3-axis machines, e.g. `45.0` for 5-axis) to `MachineProfile`. In `verifier.rs`, check `tool_normals` against `max_tilt_deg` (error if tilted path targets a 3-axis machine) and rotate the nozzle-cone clearance query by the local tool normal on 5-axis paths. In `compiler.rs`, emit tilt/orientation words (or explicit diagnostic) when `tool_normals` is present.

### Priority 2 — Real Concave Polygon Offsetting (Split-Aware) + Variable-Width / Continuous Fill Primitive
- **Files:** `src/geometry.rs`
- **Changes:**
  1. Upgrade `offset_polygon` to split self-intersecting offset rings into valid non-self-intersecting CCW sub-polygons (e.g., planar edge-intersection graph + positive-area face extraction / winding-number filtering). Verify with unit tests on an H-shape, C-clip, and dumbbell that inward offset cleanly splits into 2+ valid islands instead of returning `Vec::new()`.
  2. Add a lightweight **medial-axis / variable-width wall** helper (or **Connected Fermat Spiral** continuous single-stroke area filler) that emits `ExtrudePath` with `SegmentValue::PerSegment` `line_width`, proving the IR's variable-width expressiveness end-to-end without turning PathCraft into a mesh slicer.

### Priority 3 — Jerk-Limited S-Curve Kinematics + Unified Kinematic-Thermal Coupling
- **Files:** `src/machine.rs`, `src/kinematics.rs`, `src/verifier.rs`
- **Changes:**
  1. Add `max_jerk_mm_s3: f64` (S-curve jerk limit) and `max_z_accel: f64` to `MachineProfile` (with sensible defaults for A1 mini, P1S, Voron).
  2. Upgrade `kinematics.rs` from trapezoidal to a **jerk-limited 7-segment S-curve** profile (and apply `max_z_accel` on vertical/non-planar Z components), returning per-segment `timestamps_s` (or cumulative elapsed time per node/segment) plus a `peak_jerk` / ringing-risk metric.
  3. Run `simulate_kinematics` *before* Check 2 in `verifier.rs` and feed the true kinematic timestamps into the NIST thermal weld history (replacing nominal `ds / spd_k`).

### Priority 4 — Material-Aware Thermal Model & Declarative Machine Config CLI
- **Files:** `src/machine.rs`, `src/verifier.rs`, `src/main.rs`
- **Changes:**
  1. Add a compact `MaterialProfile` struct (`name`, `glass_transition_c`, `slump_temp_c`, `cooling_tau_s`, presets for `pla`, `petg`, `abs`, `tpu`) attached to `Program` (defaulting to PLA for backward compatibility).
  2. Couple `verifier.rs` Check 2's cooling decay `tau_eff` to `path.recipe.fan_speed` and `bed_temp` (low layers near the heated bed cool slower; 100% fan cools faster), eliminating PLA-only hardcoding.
  3. Support `--machine <preset|path/to/profile.json>` (and `pathcraft machine dump <preset>`) in `main.rs`, fulfilling the "declarative machine config" goal for real users.

### Priority 5 — Zero-False-Positive `pathcraft check` on Real Slicer G-Code
- **Files:** `src/lifter.rs`, `src/verifier.rs`, `src/main.rs`
- **Changes:**
  1. Populate `TravelMove::wipe_points` in `lifter.rs` whenever wipe-while-retracting (`G1 X.. Y.. E-<d>`) is parsed, eliminating false `visible_stringing_risk` warnings on real slicer files.
  2. Distinguish slicer start/end custom G-code blocks (`; EXECUTABLE_BLOCK_START` / `;TYPE:Custom` / prime-line heuristics) so bed-edge prime lines and end-of-print parks don't trip `exclusion_zone_violation`.
  3. Add a standalone `audit_raw_gcode(&str, &MachineProfile)` pass called by `pathcraft check` so external G-code gets Check 11's retraction-feedrate and modal-safety checks too.
  4. Auto-detect `; nozzle_diameter`, `; filament_diameter`, and bed/origin hints from OrcaSlicer/PrusaSlicer/Bambu header comments when not overridden, and align Arachne thin-feature tolerances in Check 12b so clean real-world slicer exports pass `pathcraft check` with **0 errors and 0 false warnings** (backed by integration tests with real OrcaSlicer/PrusaSlicer/Bambu G-code fixtures).

---

## 4. Boundary Check: Avoiding the "Accidental Slicer" Trap

Iteration 1 stayed cleanly on the right side of the line. For Iteration 2, maintain this rule of thumb:
- **DO build:** IR expressiveness (`SegmentValue` flow, 5-axis `tool_normals`), robust 2D polygon offsetting/splitting, S-curve kinematics, material-aware thermal weld physics, and zero-false-positive G-code linting.
- **DO NOT build:** STL/3MF mesh loaders, triangle-plane slicing, tree-support generators, or GUI previews. Keep `pathcraft-rs` an embeddable, deterministic **toolpath compiler + physical verifier + RL/optimization Gym** that sits *beside* or *underneath* slicers and generative design scripts.
