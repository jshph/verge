# PathCraft-RS Anti-Overfitting Design Audit

**Scope:** Critical evaluation of `src/ir.rs`, `src/machine.rs`, `src/geometry.rs`, `src/compiler.rs`, `src/verifier.rs`, `src/kinematics.rs`, `src/env.rs`, `src/optimizers.rs`, `src/demos.rs`, and `INNOVATION_PRECEDENTS.md`.

---

## 1. Executive Verdict

**Is `pathcraft-rs` overfitting the 5 demos, or is it a genuinely general-purpose toolpath IR & verification environment?**

**Verdict:** It is **architecturally general-purpose at its core**, not a demo-hardcoded facade—but its **geometry engine, 2.5D heightmap verifier, compiler passes, and reward/attribution layer contain concrete shortcuts and subtle demo-aligned assumptions** that will break or mis-score on arbitrary real-world 3D prints.

Specifically:
- **What generalizes well:** The Semantic IR (`ExtrudePath`, `SegmentValue`, `ProcessRecipe`, `Role`, `Provenance`, `KeepOutZone`, `TargetGeometry`), the Klipper-style SCV look-ahead kinematic simulator (`src/kinematics.rs`), the modal-safe G-code emitter (`src/compiler.rs`), and the multi-axis `VerificationReport` structure are clean, domain-general abstractions.
- **Where shortcuts & demo-bias show up:** 2.5D heightmap overhang/collision checks have a real false-negative bug near taller walls and cannot represent 3D undercuts; `offset_polygon` silently drops concave splits; `stress_alignment` is self-reported on the IR rather than evaluated against an external load field; `pass_scarf_seam` omits the volume-conserving tail-out ramp and skips `Role::Texture`; `defect_knobs` doesn't even match Demo 5's defect type strings; and `TargetGeometry` checks recall without precision (allowing solid-block cavity-fill hacks and feature-ID spoofing).

### Generalization Scorecard

| Subsystem | Score | Rationale |
| :--- | :---: | :--- |
| **Semantic IR (`src/ir.rs`, `src/machine.rs`)** | **8.5 / 10** | Expressive, strongly typed, per-segment process control, firmware-aware profiles. Missing external stress-field specs and multi-material purge-tower/toolhead-offset semantics. |
| **Kinematics (`src/kinematics.rs`)** | **8.0 / 10** | Authentic Klipper SCV junction model + forward/backward trapezoidal acceleration passes. Missing per-axis (bed-slinger Y) accel limits and junction-jerk/resonance modeling. |
| **Compiler (`src/compiler.rs`)** | **6.5 / 10** | Clean 5-pass pipeline and modal G-code safety. Lacks multi-island TSP/seam ordering, complete volume-conserving scarf seams, cooling-pass kinematic awareness, and safe tool-change/pause parking. |
| **Physical Verifier (`src/verifier.rs`)** | **6.5 / 10** | Broad 11-check coverage and fast zero-alloc inner loops. Constrained by 2.5D heightmap assumptions, coarse grid on large beds, permissive bed-slinger slenderness, and self-reported stress vectors. |
| **RL Env & Anti-Hacking (`src/env.rs`)** | **6.5 / 10** | `TargetGeometry` blocks naive stubs/empty programs. Vulnerable to precision-less over-extrusion/cavity filling, `Macro`-based feature-ID spoofing, and cliff-like `-100 * errors` penalties. |
| **Geometry Engine (`src/geometry.rs`)** | **5.0 / 10** | Sufficient for rectangles, circles, and mild convex/keepout polygons. Fails on general concave CAD slices (no topological split handling or boolean ops). |
| **Overall Generalization Score** | **6.8 / 10** | **Strong foundation; production-ready for procedural/parametric toolpath research, but requires 5 targeted architectural upgrades before handling arbitrary general 3D prints.** |

---

## 2. Concrete Shortcuts, Failure Modes & Overfitting Evidence

### 2.1. 2.5D Heightmap (`hmap`) vs. True 3D Occupancy Under Overhangs
- **Evidence:** `src/verifier.rs:632` stores a single scalar `hmap: Vec<f64>` (max deposited Z per `(x, y)` cell).
- **Failure Mode 1 (False-positive collisions under overhangs/arches):** Printing an overhang or arch at `z = 10 mm` stamps `hmap = 10.0`. Any subsequent non-planar or multi-stage move passing *through the empty air beneath* that arch at `z = 4 mm` is flagged as a `nozzle_tip_collision` or `printhead_shroud_collision` because the 2.5D grid cannot represent air beneath solid material.
- **Failure Mode 2 (Phantom support bug near taller walls):** In `src/verifier.rs:818-846`, `z_near` records the maximum `hz` within `near_r = 1.15 * lw`, with **no upper bound** on `hz`. If a path prints in mid-air at `z_k = 5.0` adjacent to a pre-existing `20.0 mm` tall wall (`z_near = 20.0`), then `z_k - z_n = -15.0 <= 2.2 * lh_k`, so `in_air_flags[k]` stays `false`! Mid-air extrusion next to a taller feature is falsely treated as supported.
- **Failure Mode 3 (Resolution degradation on large beds):** `max_dim = 560.0` (`src/verifier.rs:624-627`) caps the grid at `560 × 560`. On a `300 × 300 mm` Voron 2.4 bed (+ shroud padding `~60 mm`), `cell` inflates from `0.45 mm` to `0.64 mm` (> 1.5× nozzle diameter), smearing overhang step detection and tip clearances.

### 2.2. Polygon Offsetting Fails on Concave Shapes & Topological Splits
- **Evidence:** `offset_polygon` (`src/geometry.rs:200-309`) computes a single mitered/beveled ring and calls `has_self_intersection(&cleaned)` (`src/geometry.rs:302`), returning **`Vec::new()`** whenever *any* two non-adjacent edges cross.
- **General-Print Impact:** Real parts (L-brackets, gears, text glyphs, dumbbell cross-sections, thin ribs) routinely pinch during inward offsetting and split into 2+ disjoint islands. Returning an empty `Vec` silently deletes inner walls and infill boundaries.
- **Scanline Hole Fragility:** `fill_polygon` (`src/geometry.rs:312-441`) relies on raw even-odd parity across `exterior` + `holes`. Overlapping or tangent holes (common in raw CAD/procedural unions) invert fill polarity and generate infill inside holes or outside the part.

### 2.3. Self-Reported `stress_direction` (No External Field or FEA)
- **Evidence:** `ExtrudePath::stress_direction: Option<Vec<Vec3>>` (`src/ir.rs:246`) is carried by the candidate `Program` itself, and Check 9 (`src/verifier.rs:1430-1472`) computes `|dot(seg_dir, stress_direction)|`.
- **Overfitting / Gaming Risk:** Because the *candidate* owns `stress_direction` (not `TaskSpec` or `TargetGeometry`):
  1. Setting `stress_direction = None` yields `stress_score = 100.0` (`src/env.rs:232`)!
  2. Setting `stress_direction` to each segment's own unit tangent guarantees `100.0` regardless of actual load paths.
  - Demo 1 (`src/demos.rs:41-124`) avoids this only because both baseline and improved are generated by the same trusted function `generate_nonplanar_stress_bracket`. An unconstrained RL agent or LLM synthesizer will trivially exploit this.

### 2.4. Missing Multi-Island TSP Ordering & Seam Placement
- **Evidence:** `pass_travel_and_combing` (`src/compiler.rs:203-307`) emits travel moves strictly in input `IRNode` order.
- **General-Print Impact:** Multi-island layers (heatsink fins, multi-part plates, pegboards, text) suffer massive unnecessary travel and stringing unless the caller manually orders islands. Similarly, closed loops always start/end at vertex 0 rather than rotating the seam to the nearest travel arrival point or a concave hiding corner.

### 2.5. Incomplete Scarf Seam Pass & Role Filtering Mismatch
- **Evidence:** `pass_scarf_seam` (`src/compiler.rs:489-599`) only tapers Z and `layer_height` on the *incoming* lead-in `[0, scarf_len]` (`0.5 + 0.5 * t`) and never emits the complementary *outgoing* overlapping wedge (`F_out(t) = F_base * (1 - alpha_0)(1 - t)` documented in `INNOVATION_PRECEDENTS.md`).
- **Physical Impact:** Every scarfed loop has a 25% missing-volume groove over `scarf_len`, rather than conserving total bead volume.
- **Silent Demo Bug:** `pass_scarf_seam` filters `path.role != Role::OuterWall` (`src/compiler.rs:494`), while Demo 4 (`src/demos.rs:481-491`) sets `scarf_seam_length: 3.0` on a `Role::Texture` wall—so Demo 4's scarf seam is silently ignored.

### 2.6. Cooling Pass vs. Verifier Mismatch & First-Layer / Material Blind Spots
- **Evidence:**
  - `pass_cooling` (`src/compiler.rs:113-173`) estimates layer duration with naive `dist / print_speed` (ignoring acceleration, cornering, and travel time), whereas `verifier.rs` Check 5 uses full Klipper look-ahead `kin.layer_times_s`.
  - `pass_cooling` unconditionally forces `path.recipe.fan_speed = 100.0` (`src/compiler.rs:167`) even on **layer 0** (breaking first-layer bed adhesion) and regardless of material (warping ABS/ASA/PC).
  - Continuous helical/vase paths spanning `> 3 * lh` are skipped (`src/compiler.rs:137`), leaving narrow vase tips completely unthrottled.

### 2.7. Multi-Material `ToolChangeEvent` & `PauseEvent` Verification Gaps
- **Evidence:**
  - `ToolChange` (`src/compiler.rs:1022-1048`) emits `T{i}`, `M109`, and a stationary `G1 E{purge} F300` **directly over the part** with no park/prime-tower move or pre-change retraction.
  - `Pause` (`src/compiler.rs:984-1021`) lifts Z and parks XY, but `verifier.rs` skips `Pause` and `ToolChange` in collision and keep-out checks (`src/verifier.rs:1169, 1258`), so a park/resume path can collide with the part or drag across a keep-out zone undetected.

### 2.8. Anti-Reward-Hacking Residual Loopholes & Reward Sensitivity
- **What works:** `TargetGeometry` + the `< 50%` fidelity gate (`src/env.rs:297-300`) + `target_geometry_mismatch` error (`src/verifier.rs:1580`) reliably defeat empty programs, short stubs, and hollow wireframes.
- **Residual Loophole 1 (Recall without Precision):** `TargetGeometry` measures only whether `target_points` are covered within `coverage_radius_mm` (3.5–4.0 mm in demos) and `bbox_iou`. Printing a solid rectangular brick that fills in every bolt hole and cavity achieves **100% coverage and 100% BBox IoU**. There is no negative-space / void-exclusion check.
- **Residual Loophole 2 (Feature-ID Spoofing):** `src/verifier.rs:1498` records `present_features.insert(node.provenance().feature_id)` for *all* `IRNode` variants—including empty `Macro` comments or `Travel` moves—allowing required features to be satisfied without extruding a single millimeter of plastic.
- **Reward Cliff & Demo-Tuned Weights:** `reward = weighted_score - 100.0 * report.errors.len()` (`src/env.rs:302`) provides zero gradient wrt penetration depth or violation magnitude when `errors > 0`, stalling coordinate-ascent hillclimbers (`env.hillclimb`) on infeasible initializations. Meanwhile, `demos.rs` hand-tunes `TaskSpec::weights` per demo to spotlight each demo's signature metric, masking multi-objective tradeoffs.

### 2.9. Stability, Slenderness & Defect-Attribution Gaps
- **Convex-Hull Over-Optimism (`src/verifier.rs:1338`):** Using the 2D convex hull of first-layer points treats four thin corner legs as a solid raft and ignores bed-adhesion contact area.
- **Permissive Bed-Slinger Threshold (`src/verifier.rs:1370`):** `slenderness = max_z / y_depth > 18.0` only warns when a part is > 18× taller than its Y footprint (e.g., a 10 mm × 150 mm tall thin wall on a Bambu A1 mini passes with zero warning despite severe Y-axis ringing/detachment risk).
- **Broken Defect-Type Mapping in Demo 5:** `demos.rs:755, 760` emit `defect_type: "seam_blob"` and `"bridge_sag"`, neither of which exists in `defect_knobs()` (`src/env.rs:132-176`). Both fall through to the `_` wildcard (`["print_speed", "flow_ratio", "fan_speed", "layer_height"]`), so `apply_self_healing_patch` (`src/demos.rs:840-870`) never even activates `fix_seam` for `"seam_blob"`!

---

## 3. Prioritized Architectural Recommendations

1. **Upgrade Verifier Occupancy from 2.5D Heightmap to Sparse 3D Voxel / Z-Interval Columns (High Priority)**
   - Replace `hmap: Vec<f64>` with a compact sorted Z-interval list (`Vec<SmallVec<[(f32, f32); 4]>>`) per XY cell (or sparse 3D hash grid).
   - Fixes under-arch false collisions, eliminates the taller-neighbor phantom-support bug (strictly check `z_k - 2.2*lh <= z_top <= z_k + 0.2*lh`), and enables accurate collision checks on `Pause` / `ToolChange` park trajectories.
2. **Replace Single-Ring Miter Offset with a True 2D Polygon Boolean/Offset Engine (High Priority)**
   - Integrate a Vatti/Clipper-style polygon offsetting & boolean module (supporting multi-island splits, hole subtraction, and union) so `offset_polygon` and `fill_polygon` handle arbitrary concave CAD contours without dropping walls.
3. **Close Anti-Reward-Hacking Loopholes in `TargetGeometry` & `stress_alignment` (High Priority)**
   - Add `void_points: Vec<Vec3>` (or signed-distance-field precision penalty) to `TargetGeometry` so filling holes/cavities is penalized.
   - Restrict `present_features` to `IRNode::Extrude` nodes with non-trivial extruded length (`> 1.0 mm`).
   - Move ground-truth `stress_field` (e.g., spatial vector field or sample points with target directions) onto `TargetGeometry` / `TaskSpec` instead of trusting `ExtrudePath::stress_direction`, and default missing stress alignment to `0.0` (not `100.0`) when a stress field is specified.
4. **Add Layer-Level Island Ordering (TSP), Seam Optimization, and Complete Compiler Passes (Medium Priority)**
   - Insert a compiler pass before travel insertion that reorders independent islands within each layer via nearest-neighbor + 2-opt TSP and rotates closed-loop seam indices to minimize travel/hide seams in concave corners.
   - Complete `pass_scarf_seam` with the complementary outgoing tail-out ramp (and allow `Role::Texture`), exclude layer 0 from `pass_cooling` fan overrides, use kinematic layer time for cooling, and add park/prime-tower semantics to `ToolChangeEvent`.
5. **Calibrate Bed-Slinger Dynamics & Continuous Error Penalties (Medium Priority)**
   - Lower bed-slinger slenderness warning threshold to `~6.0–8.0` (or model Y-acceleration overturning torque `a_y * z_com > mu * g * margin`), add first-layer contact area checks, and replace the flat `-100 * errors.len()` cliff with `-100 * errors.len() - k * violation_magnitude` so optimizers get smooth gradients out of infeasible regions.
   - Align `defect_knobs()` in `src/env.rs` with canonical defect taxonomy (adding `"seam_blob"`, `"bridge_sag"`, `"ringing"`, `"overhang_curl"`).
