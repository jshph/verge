# `pathcraft`

> **Slicers are for meshes. `pathcraft` is LLVM + Valgrind + Gym for 3D printing toolpaths.**

`pathcraft` is a fast, zero-bloat Rust library and CLI (only `serde` + `serde_json` dependencies) for **compiling, physically verifying, auditing, and optimizing 3D printing toolpaths**. It sits beneath or alongside your slicer—turning toolpath generation and G-code validation into a deterministic, testable, millisecond-scale engineering pipeline.

---

## What `pathcraft` IS vs. Explicit Non-Goals

| What `pathcraft` **IS** | Explicit **Non-Goals** |
| :--- | :--- |
| **LLVM for Toolpaths:** A typed Semantic Toolpath IR (`ExtrudePath`, `TravelMove`, `PauseEvent`, `ToolChangeEvent`, `MacroEvent`) lowered through a deterministic 6-pass compiler into modal-safe Klipper, Marlin/Prusa, or Bambu G-code. | **Not a desktop mesh slicer GUI:** No STL/3MF viewer, no triangle-mesh repair UI, no printer fleet dashboard. Complements OrcaSlicer, PrusaSlicer, Bambu Studio, and Cura. |
| **Valgrind for G-Code:** A 13-check physical & static verifier (kinematics, 3D printhead clearance, thermal weld history, bed/exclusion bounds, modal/E-tracking safety, functional contracts) that works on both IR and raw slicer G-code. | **Not a cycle-accurate firmware emulator:** Models 7-phase jerk-limited S-curve kinematics and NIST-inspired thermal weld history at millisecond speed—does not emulate stepper ISRs or MCU timers. |
| **Gym for Toolpath Optimization:** A non-gameable RL / native Rust hillclimbing environment (`ToolpathEnv`) with 3D defect attribution, geometric precision + recall, and external stress-field alignment. | **Not a monolithic CAD kernel:** Ships focused computational geometry primitives (split-aware concave polygon offsetting, Nophead polyholes, visibility-graph keep-out routing, Connected Fermat Spirals) rather than a B-rep CAD stack. |

---

## Drop-in OrcaSlicer / PrusaSlicer Post-Processor

Use `pathcraft postprocess` directly inside **OrcaSlicer**, **PrusaSlicer**, or **Bambu Studio** with zero configuration files—it auto-infers your printer profile from slicer headers/environment variables, preserves firmware start/end G-code verbatim, handles both `.gcode` and `.gcode.3mf` archives transparently, and never corrupts your file if `--verify` catches a hard error:

1. Build & install the binary: `cargo install --path .` (or point to `target/release/pathcraft`).
2. Open **Print Settings → Output options → Post-processing scripts** and paste:

```text
pathcraft postprocess --verify --scarf
```

Optional flags you can add to the same line:
- `--fan-lookahead` — inject backward time-integrated `M106` pre-ramps to compensate blower spin-up inertia
- `--cooling` — dynamic layer-time cooling throttle & fan boost (with layer-0 fan protection)
- `--travel-opt` — island reordering and keep-out visibility-graph combing
- `--machine <a1-mini|p1s|voron|prusa-mk4|path.json>` — override auto-inferred machine profile
- `--material <pla|petg|abs|tpu>` — override thermal material profile
- `--report <report.json>` / `--preview <preview.html>` — emit JSON diagnostics and/or a 3D HTML5 preview
- `-o <out.gcode>` — write to a separate file instead of modifying the slicer's output in-place

---

## Three On-Ramps

### 1. Millisecond G-Code Sanitizer, Linter & 3D Previewer (`check` & `preview`)

Lift raw `M83` (OrcaSlicer / Bambu / PrusaSlicer) or `M82` (Cura / Marlin) G-code—including `.gcode.3mf` archives—into Semantic IR and run the full physical verifier + static G-code hazard auditor in milliseconds:

```bash
# Lint slicer G-code or .gcode.3mf (auto-infers printer profile when --machine is omitted)
pathcraft check part.gcode
pathcraft check plate.gcode.3mf

# Override with a built-in preset (a1-mini, p1s, voron, prusa-mk4) and emit JSON for CI
pathcraft check part.gcode --machine prusa-mk4 --json

# Generate a zero-dependency, offline 3D HTML5 toolpath & verification viewer
pathcraft preview part.gcode -o preview.html
pathcraft preview plate.gcode.3mf -o preview.html

# Export a preset with a material profile to declarative JSON, customize it, and check against it
pathcraft machine dump p1s --material petg > my_p1s_petg.json
pathcraft check part.gcode --machine my_p1s_petg.json

# Run all 5 flagship demos through ToolpathEnv
pathcraft benchmark
```

`pathcraft check` exits `0` on pass and `1` on physical/safety errors—catching out-of-bounds moves, bed-exclusion violations (e.g., Bambu filament-cutter corner), cold extrusion, `G28` bed-mesh wipes, modal `G91`/`M82` leaks, retraction feedrate bugs, volumetric flow overruns, and printhead collisions before filament ever hits the build plate. `pathcraft preview` renders an interactive dark-mode Z-up Canvas viewer (orbit, pan, zoom, layer/progress scrubber, play/pause, role coloring, and clickable verification error/warning markers) with zero CDN dependencies.

---

### 2. Semantic Toolpath IR + Deterministic 6-Pass Compiler

Author procedural, non-planar, multi-process, or 5-axis toolpaths in typed IR and let the compiler handle physical lowering:

- **Compiler Passes (`src/compiler.rs`):**
  - **Pass 0 — Island Ordering:** Layer-level multi-island nearest-neighbor ordering.
  - **Pass 1 — Layer-Time Cooling:** Dynamic cooling throttle & fan boost with first-layer (`layer 0`) fan protection.
  - **Pass 2 — Volume-Conserving Scarf Seams:** Complementary Z & `segment_flow_scale` ramps ($F_{\text{in}}(t) + F_{\text{out}}(t) = 1.0$) on closed outer walls with 0 false extrusion warnings.
  - **Pass 3 — Travel, Combing, Sloped Z-Hop & Safe Parking:** Keep-out visibility-graph combing, wipe-while-retracting, sloped Z-hop lifts, and collision-checked `ToolChange` / `Pause` park trajectories.
  - **Pass 4 — Fan Spin-Up Look-Ahead:** Backward time-integrated `M106` pre-ramp injection compensating blower inertia.
  - **Pass 5 — Modal-Safe Dialect Emission:** Emits `G90`/`M83` G-code for Klipper, Marlin, or Bambu—including PCHIP Small Area Flow Compensation (SAFC), Nophead polyholes, 5-axis `A`/`B` rotary normals, and a 1-indexed line provenance map.
- **Physical Verifier (`src/verifier.rs` — 13 Checks):**
  - 7-phase jerk-limited S-curve kinematics + `max_z_accel` limits (`src/kinematics.rs`).
  - Material-aware (`PLA`, `PETG`, `ABS`, `TPU`) NIST-inspired thermal weld history coupled directly to kinematic timestamps.
  - 3D `PrintheadEnvelope` nozzle/shroud clearance, 5-axis `tool_tilt_exceeds_machine_limit`, and bed/keep-out bounds.
  - **Functional Contracts:** `Airtight`, `ConductiveTrace`, `IntentionalUnderExtrusion`, `StressAligned`, and `InterlockingInterface`.

---

### 3. `ToolpathEnv` Gym & Native Rust Hillclimber

Optimize recipes, non-planar trajectories, or continuous fill strategies directly against physics—without reward hacking:

- **Non-Gameable `TargetGeometry`:** Evaluates both **recall** (coverage of target 3D points & required semantic `feature_id`s) and **precision** (`forbidden_points` negative-space void checks) alongside minimum extruded length.
- **External `StressField`:** Scores anisotropic bead-to-stress alignment against external ground-truth fields (`Uniform`, `CantileverArch`) rather than self-reported annotations.
- **3D Defect Attribution:** `env.attribute_defect(...)` maps an observed physical defect `(x, y, z)` back to exact IR node indices, G-code line numbers, semantic `feature_id`, and suggested recipe knobs.
- **Millisecond Rollouts:** Evaluate candidates and run native Rust hillclimbing in milliseconds per step.

---

## Performance & Verification Benchmarks

Measured in release builds (`cargo test --release` & `pathcraft benchmark`):

| Metric | `pathcraft` (Rust `--release`) | Notes |
| :--- | :---: | :--- |
| **Per-Demo Compile + Verify + Score** | **2.6 – 240 ms** | Across all 5 flagship demos (non-planar bracket, zero-travel auxetic, support-free overhang, multi-process enclosure, self-healing loop) |
| **Speedup vs. Python Prototype** | **31× – 142× faster** | Same 6-pass compiler, 13-check verifier, and kinematic/thermal models |
| **Automated Test Suite** | **34 tests** | Unit, integration, and literature-grade benchmarks (`tests/literature_benchmarks.rs`) |
| **Runtime Dependencies** | **2 crates** | `serde` + `serde_json` only |

---

## Rust Quickstart

```rust
use pathcraft::compiler::{compile_program, CompileOptions};
use pathcraft::env::{TaskSpec, ToolpathEnv};
use pathcraft::ir::{
    ExtrudePath, FunctionalContract, IRNode, ProcessRecipe, Program, Provenance, Role,
};
use pathcraft::machine::MachineProfile;

fn main() {
    let machine = MachineProfile::bambu_p1s();

    let mut recipe = ProcessRecipe::default();
    recipe.scarf_seam_length = 12.0; // Volume-conserving scarf seam

    let wall = ExtrudePath::new(
        vec![
            [-20.0, -20.0, 0.2],
            [20.0, -20.0, 0.2],
            [20.0, 20.0, 0.2],
            [-20.0, 20.0, 0.2],
        ],
        Role::OuterWall,
        recipe,
        Provenance::new("outer_shell", Some(0)),
        true,
    )
    .with_contract(FunctionalContract::Airtight);

    let program = Program::new(vec![IRNode::Extrude(wall)], machine);

    // 1. Compile IR -> modal-safe G-code with provenance map
    let compiled = compile_program(&program, &CompileOptions::default());
    assert!(!compiled.gcode.is_empty());

    // 2. Evaluate in ToolpathEnv (compile + 13 physical checks + smooth reward)
    let env = ToolpathEnv::new(TaskSpec::new("airtight_shell"));
    let step = env.evaluate(&program, &CompileOptions::default());
    println!("OK={} | Reward={:.2} | Lines={}", step.report.ok, step.reward, step.compiled.lines.len());
}
```

---

## Architecture Overview

```text
  Raw Slicer G-code (M82/M83)              Declarative Semantic IR (Rust / JSON)
              │                                             │
              ▼                                             │
     [ src/lifter.rs ]                                      │
       G-code -> IR                                         │
              │                                             ▼
              │                              [ src/compiler.rs (6 Passes) ]
              │                              Pass 0: Island ordering
              │                              Pass 1: Layer-time cooling (L0-safe)
              │                              Pass 2: Scarf seams (Z + flow scale)
              │                              Pass 3: Combing, wipe, sloped Z-hop, park
              │                              Pass 4: Fan spin-up look-ahead
              │                              Pass 5: Klipper / Marlin / Bambu + A/B 5-axis
              │                                             │
              └──────────────────────┬──────────────────────┘
                                     ▼
                [ src/kinematics.rs ] ──► [ src/verifier.rs (13 Checks) ]
                7-phase S-curve +         Bounds, exclusions, 3D nozzle clearance,
                Z-accel look-ahead        NIST thermal weld, contracts, modal audit
                                     │
                                     ▼
                         [ src/env.rs (ToolpathEnv) ]
                         Non-gameable TargetGeometry, StressField,
                         3D defect attribution & native hillclimber
```

### Module Map

- `src/ir.rs` — Semantic Toolpath IR, `SegmentValue`, `ProcessRecipe`, `FunctionalContract`, `StressField`, `TargetGeometry`.
- `src/machine.rs` — `MachineProfile` presets (`a1-mini`, `p1s`, `voron`, `prusa-mk4`), `MaterialProfile` (`PLA`, `PETG`, `ABS`, `TPU`), declarative JSON round-trip, 5-axis tilt limits.
- `src/compiler.rs` — Deterministic 6-pass IR → G-code compiler with provenance tracking.
- `src/kinematics.rs` — 7-phase jerk-limited S-curve motion planner & volumetric flow estimator.
- `src/verifier.rs` — 13-check physical verifier + static raw/compiled G-code hazard auditor.
- `src/lifter.rs` — Raw `M82`/`M83` G-code → Semantic IR lifter & automatic machine inference.
- `src/preview.rs` — Zero-dependency self-contained HTML5 3D Canvas toolpath & verification viewer.
- `src/geometry.rs` & `src/optimizers.rs` — Split-aware concave polygon offsetting, Nophead polyholes, visibility-graph keep-out routing, Connected Fermat Spiral fill.
- `src/env.rs` & `src/demos.rs` — Gym environment, defect attribution, and 5 flagship benchmark demos.

---

## Further Reading

- [`MACHINE_ABSTRACTIONS.md`](MACHINE_ABSTRACTIONS.md) — Taxonomy of machine-level abstractions, declarative IR boundaries, and the static `MacroEvent` audit contract.
- [`INNOVATION_PRECEDENTS.md`](INNOVATION_PRECEDENTS.md) — Mathematical derivations for scarf seams, PCHIP SAFC, Nophead polyholes, sloped/spiral Z-hop, and fan look-ahead.
- [`tests/literature_benchmarks.rs`](tests/literature_benchmarks.rs) — Executable validation suite covering concave polygon splitting, Connected Fermat Spirals, 5-axis tilt limits, NIST thermal weld hillclimbing, and functional contracts.

## License

Licensed under the [MIT License](LICENSE).
