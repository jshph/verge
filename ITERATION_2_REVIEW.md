# PathCraft-RS — Iteration 2 Goal-Alignment Review

**Reviewer Role:** Iteration 2 Goal-Alignment Reviewer  
**Scope:** `ITERATION_1_REVIEW.md`, `MACHINE_ABSTRACTIONS.md`, `src/geometry.rs`, `src/kinematics.rs`, `src/compiler.rs`, `src/verifier.rs`, `src/machine.rs`, `src/main.rs`, `src/ir.rs`, `src/lifter.rs`, `tests/literature_benchmarks.rs`  
**Updated Generalization & Goal-Alignment Grade:** **9.0 / 10** *(up from 8.3 / 10; core engine is **9.2 / 10**, held back only by a real `M82` bug in `pathcraft check`, one dead-code warning, and missing `README.md` / `LICENSE`)*

---

## 1. Iteration 1 Directive Check-Off & Remaining Rough Edges

### Priority 1 — Scarf Seam / Flow IR, `FunctionalContract`, and 5-Axis `tool_normals`
- [x] **Zero-warning scarf seams:** Solved cleanly via `ExtrudePath::segment_flow_scale: Option<Vec<f64>>` (`src/ir.rs:265`, `src/compiler.rs:1050-1118`) so `layer_height` stays physical while `F_in(t) + F_out(t) = 1.0`. Propagates through `reversed()`, `split_extrude_before_end()`, Pass 5 emission, and Check 7 CoM.
- [x] **All 5 `FunctionalContract` variants wired:** Check 13 (`src/verifier.rs:2445-2743`) now enforces `StressAligned` (`< 70%` warning) and `InterlockingInterface` (staggered-Z BrickLayers or multi-wall XY overlap), and precomputes `airtight_last_idx` / `conductive_last_idx` so completed features are never tainted by later travels.
- [x] **5-axis `tool_normals` end-to-end:** `MachineProfile::max_tilt_deg` + `.with_5axis()` (`src/machine.rs:179,214`), `pass_scarf_seam` normal interpolation (`src/compiler.rs:912-1117`), `A`/`B` rotary word emission (`src/compiler.rs:1450-1482`), and Check 12d `tool_tilt_exceeds_machine_limit` (`src/verifier.rs:2409-2442`), validated in `tests/literature_benchmarks.rs`.
- **Remaining rough edges:**
  1. `src/kinematics.rs:230` computes `area_flow = stadium_area(lw, lh) * path.recipe.flow_ratio` without multiplying by `path.segment_flow_scale`, slightly over-reporting peak flow on tapered scarf segments.
  2. `build_shroud_kernel` (`src/verifier.rs:251`) still assumes a vertical `+Z` printhead cone (known v0.2 limitation on tilted 5-axis paths; document rather than over-engineer).

### Priority 2 — Split-Aware Concave Polygon Offsetting & Continuous Fill Primitive
- [x] **Concave polygon splitting:** `split_self_intersecting_ring` (`src/geometry.rs:261-431`) + `offset_polygon` (`src/geometry.rs:557-598`) split pinched concave offsets into all valid positive-area CCW islands. Verified on a pinched dumbbell in `tests/literature_benchmarks.rs`.
- [x] **Connected Fermat Spiral (CFS):** `generate_fermat_spiral_fill` (`src/optimizers.rs`) validated end-to-end with 0 travels and `>= 90%` coverage in `test_connected_fermat_spiral_zero_travel_disk`.
- **Remaining rough edge:**
  1. **Dead-code compiler warning:** `fn segments_strictly_cross` (`src/geometry.rs:151-159`) is unused. Remove it for a 0-warning build.

### Priority 3 — Jerk-Limited S-Curve Kinematics & Kinematic-Thermal Coupling
- [x] **7-phase S-curve + Z-accel limits:** `MachineProfile::{max_jerk, max_z_accel}` (`src/machine.rs:169-172`), `segment_scurve_profile` (`src/kinematics.rs:84-159`), and `clamp_z_accel` (`src/kinematics.rs:162-168`) implemented.
- [x] **Unified kinematic-thermal timestamps:** `simulate_kinematics` now executes *before* Check 2 (`src/verifier.rs:780`) and feeds `node_start_times_s` / `node_durations_s` directly into the NIST-inspired thermal weld history (`src/verifier.rs:903-913, 969`).
- **Remaining rough edge:**
  1. The forward/backward look-ahead pass (`src/kinematics.rs:427-447`) still clamps junction speeds with constant-acceleration `sqrt(v^2 + 2*a*L)` instead of S-curve minimum ramp distance `d_min`. On dense short segments with large speed jumps, `segment_scurve_profile` hits its `d_min >= length` fallback (`src/kinematics.rs:136-139`) and slightly overestimates `dt`. (Minor, non-blocking; easy to clamp or document.)

### Priority 4 — Material-Aware Thermal Model & Declarative Machine Config CLI
- [x] **`MaterialProfile` (`pla`, `petg`, `abs`, `tpu`):** Added to `MachineProfile` (`src/machine.rs:89-143, 186`), coupled with `fan_speed` in Check 2 (`src/verifier.rs:1059-1085`), and proven via `test_hillclimb_nist_thermal_weld_petg_tower` + `test_declarative_machine_json_roundtrip`.
- [x] **Declarative JSON machine loading:** `pathcraft check --machine <path.json>` implemented (`src/main.rs:49-58`).
- **Remaining rough edge:**
  1. No `pathcraft machine dump <preset>` subcommand (users must hand-author a ~30-field JSON file from scratch to customize a profile).

### Priority 5 — Zero-False-Positive `pathcraft check` on Real Slicer G-Code
- [x] **Wipe-while-retracting:** `src/lifter.rs:802-806, 827-833` now populates `wipe_points`, eliminating false `visible_stringing_risk` warnings.
- [x] **Raw G-code audit wired into `pathcraft check`:** `audit_raw_gcode` (`src/verifier.rs:514`) runs inside `cmd_check` (`src/main.rs:134-137`).
- **Remaining rough edges (highest-impact bugs left in the repo):**
  1. **`audit_raw_gcode` rejects valid `M82` (absolute extrusion) G-code:** `audit_gcode_lines` (`src/verifier.rs:488-508`) unconditionally errors if `M83` is absent (`missing_gcode_mode`), and checks `ev.abs() > 1e-6` / `ev < -1e-6` assuming relative `E` (`src/verifier.rs:451-458`). Valid Cura / Marlin / PrusaSlicer `M82` files will **fail `pathcraft check`** with false `missing_gcode_mode` and `retraction_feedrate_bug` errors, even though `lifter.rs` handles `M82` cleanly!
  2. **Wipe-segment double-counting in `lifter.rs`:** In `src/lifter.rs:802-833`, wipe-retract moves are pushed into *both* `ActiveTravel::wipe_points` and `ActiveTravel::points`, causing `verifier.rs` and `kinematics.rs` to double-count wipe distance and time on lifted G-code.
  3. **Start/end custom prime lines & Arachne tolerances:** `lifter.rs` still lacks `; nozzle_diameter` / `; filament_diameter` header auto-detection and `;TYPE:Custom` prime-line exemption, and `estimate_width_and_flow` (`0.5..2.5 * nd`) is slightly wider than `ExtruderLimits` (`0.6..2.2 * nd`).

### Release-Readiness & Identity Gaps
- [ ] **Missing `README.md`:** No root `README.md` establishing the **"LLVM + Valgrind + Gym for 3D Printing"** identity, architecture diagram, CLI usage (`check`, `benchmark`, `machine dump`), or Rust library quickstart.
- [ ] **Missing `LICENSE` & crate metadata:** No `LICENSE` file (MIT / Apache-2.0) and `Cargo.toml` is missing `license`, `keywords`, and `categories`.

---

## 2. Updated Generalization & Goal-Alignment Grade

| Subsystem | Score | Rationale |
| :--- | :---: | :--- |
| **Semantic Toolpath IR (`ir.rs`)** | **9.3 / 10** | Clean, zero-bloat IR: `SegmentValue`, `segment_flow_scale`, `tool_normals`, all 5 `FunctionalContract`s, `StressField`, and `TargetGeometry` with void precision. |
| **Computational Geometry (`geometry.rs`, `optimizers.rs`)** | **9.2 / 10** | Real split-aware concave `offset_polygon`, `polyhole_xy`, visibility-graph keepout routing, and Connected Fermat Spiral fill. Deducted for dead-code `segments_strictly_cross`. |
| **6-Pass Compiler (`compiler.rs`)** | **9.3 / 10** | Island ordering, layer-0-guarded cooling, volume-conserving scarf seams with 0 false warnings, sloped Z-hop, SAFC, safe park/purge, and 5-axis `A`/`B` emission. |
| **Kinematics & Materials (`kinematics.rs`, `machine.rs`)** | **8.9 / 10** | 7-phase S-curve + `max_z_accel`, `MaterialProfile` presets, JSON roundtrip, and unified kinematic-thermal timestamps. Minor deduction for missing `segment_flow_scale` in `kinematics.rs:230` and trapezoidal look-ahead boundary. |
| **Physical Verifier & Gym (`verifier.rs`, `env.rs`)** | **9.2 / 10** | 13 checks, non-gameable rewards, NIST-inspired material-aware thermal weld history, 5-axis tilt enforcement, full contract checks. Deducted for `M82` bug in `audit_raw_gcode`. |
| **Lifter & CLI (`lifter.rs`, `main.rs`)** | **8.4 / 10** | JSON machine loading and wipe-points work well, but `M82` fails `pathcraft check`, wipe moves double-count in `ActiveTravel`, and `machine dump` is missing. |
| **Docs & Release Readiness (`README.md`, `LICENSE`)** | **6.5 / 10** | Strong design docs and literature benchmark suite (`tests/literature_benchmarks.rs`), but missing `README.md` and `LICENSE`. |
| **Overall Grade** | **9.0 / 10** | **Strong, disciplined, non-slicer-bloat engine.** Iteration 3 polish will take this cleanly to **9.5+ / 10** and release-ready. |

---

## 3. Iteration 3 Final Polish & Release-Readiness Checklist (Tight, High-Impact, Zero-Bloat)

1. **Fix `M82` support in `audit_gcode_lines` (`src/verifier.rs:424-511`):**
   - Accept either `M82` or `M83` for `audit_raw_gcode` (keep strict `M83` requirement only for `audit_compiled_gcode` where PathCraft itself emits `M83`).
   - Track `abs_e` + `prev_e` (reset on `G92 E<v>`) so `de` is computed accurately in both `M82` and `M83` modes before flagging `retraction_feedrate_bug`. Add a unit test checking a valid `M82` Cura-style G-code snippet passes `pathcraft check` with 0 errors.
2. **Fix two small physics/lifter paper-cuts:**
   - Remove unused `segments_strictly_cross` (`src/geometry.rs:151-159`) so `cargo test` builds with **0 warnings**.
   - Multiply `area_flow` by `segment_flow_scale` in `src/kinematics.rs:230`.
   - In `src/lifter.rs:793-834`, keep wipe-retract segments in `wipe_points` without duplicating them into `points` (start `points` at the wipe endpoint so travel length and kinematic timing aren't double-counted).
3. **Add `pathcraft machine dump <preset>` (`src/main.rs`):**
   - Emit `MachineProfile::to_json_pretty()` for `a1-mini`, `p1s`, or `voron` (with optional `--material pla|petg|abs|tpu`) so users can immediately generate and customize declarative machine JSON files for `--machine <path.json>`.
4. **Write a crisp root `README.md`:**
   - Lead with the **"LLVM + Valgrind + Gym for 3D Printing"** positioning (explicitly stating what PathCraft is *not*: no STL/mesh slicer bloat, only `serde` + `serde_json`).
   - Show the 6-pass compiler pipeline, 13-check physical verifier, CLI quickstart (`pathcraft check`, `pathcraft benchmark`, `pathcraft machine dump`), a short Rust library snippet, and a link to `tests/literature_benchmarks.rs` & `MACHINE_ABSTRACTIONS.md`.
5. **Add `LICENSE` (MIT OR Apache-2.0) & finalize `Cargo.toml` metadata:**
   - Add `LICENSE` (or dual `LICENSE-MIT` / `LICENSE-APACHE`) and set `license = "MIT OR Apache-2.0"`, `keywords`, and `categories` in `Cargo.toml`.
6. **Final release gate:**
   - Verify `cargo test --release` passes 100% with **0 compiler warnings**, `pathcraft benchmark` runs cleanly with 0 unexpected warnings on improved demos, and `pathcraft check` passes on both `M83` (Orca/Bambu/Prusa) and `M82` (Cura/Marlin) fixtures.
