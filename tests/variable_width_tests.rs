use std::f64::consts::PI;

use verge::compiler::{CompileOptions, compile_program};
use verge::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, Vec3,
};
use verge::lifter::lift_gcode;
use verge::machine::{FirmwareType, MachineProfile};
use verge::verifier::{Issue, VerificationReport, verify_program};

fn pla_recipe(layer: usize) -> ProcessRecipe {
    let mut r = ProcessRecipe::default();
    r.nozzle_temp = 215.0;
    r.bed_temp = 60.0;
    r.fan_speed = if layer == 0 { 0.0 } else { 100.0 };
    r.print_speed = SegmentValue::Scalar(60.0);
    r.layer_height = SegmentValue::Scalar(0.20);
    r.line_width = SegmentValue::Scalar(0.42);
    r.scarf_seam_length = 0.0;
    r
}

fn has_issue(issues: &[Issue], code: &str) -> bool {
    issues.iter().any(|i| i.code == code)
}

fn has_any_issue(report: &VerificationReport, code: &str) -> bool {
    has_issue(&report.errors, code) || has_issue(&report.warnings, code)
}

/// Generates a closed circular polyline of `n_seg` segments (`n_seg + 1` points).
fn circle_points(radius: f64, n_seg: usize, z_fn: impl Fn(f64) -> f64) -> Vec<Vec3> {
    (0..=n_seg)
        .map(|i| {
            let theta = 2.0 * PI * (i % n_seg) as f64 / n_seg as f64;
            [radius * theta.cos(), radius * theta.sin(), z_fn(theta)]
        })
        .collect()
}

/// Generates a straight horizontal polyline along X from `0.0` to `n_seg * step_mm`.
fn line_points(n_seg: usize, step_mm: f64, y: f64, z: f64) -> Vec<Vec3> {
    (0..=n_seg)
        .map(|i| [i as f64 * step_mm, y, z])
        .collect()
}

/// Extracts feedrates (mm/min) for all extruding G1 moves in compiled G-code.
fn extract_extrude_feedrates(gcode: &str) -> Vec<f64> {
    let mut abs_e = true;
    let mut cur_e = 0.0_f64;
    let mut cur_f: Option<f64> = None;
    let mut feedrates = Vec::new();

    for raw_line in gcode.lines() {
        let code = raw_line.split(';').next().unwrap_or("").trim();
        if code.is_empty() {
            continue;
        }
        let mut tokens = code.split_whitespace();
        let Some(cmd) = tokens.next() else {
            continue;
        };
        match cmd {
            "M82" => abs_e = true,
            "M83" => abs_e = false,
            "G92" => {
                for tok in tokens {
                    if let Some(v) = tok.strip_prefix('E').and_then(|s| s.parse::<f64>().ok()) {
                        cur_e = v;
                    }
                }
            }
            "G0" | "G1" => {
                let mut has_xy = false;
                let mut e_val: Option<f64> = None;
                for tok in tokens {
                    if tok.starts_with('X') || tok.starts_with('Y') {
                        has_xy = true;
                    } else if let Some(v) =
                        tok.strip_prefix('F').and_then(|s| s.parse::<f64>().ok())
                    {
                        cur_f = Some(v);
                    } else if let Some(v) =
                        tok.strip_prefix('E').and_then(|s| s.parse::<f64>().ok())
                    {
                        e_val = Some(v);
                    }
                }
                if let Some(e) = e_val {
                    let de = if abs_e {
                        let d = e - cur_e;
                        cur_e = e;
                        d
                    } else {
                        cur_e += e;
                        e
                    };
                    if cmd == "G1" && has_xy && de > 1e-6 {
                        if let Some(f) = cur_f {
                            feedrates.push(f);
                        }
                    }
                }
            }
            _ => {}
        }
    }
    feedrates
}

#[test]
fn test_valid_planar_variable_width_roundtrip() {
    let machine = MachineProfile::bambu_p1s();
    let n_layers = 10usize;
    let n_seg = 72usize;
    let radius = 12.0;
    let lh = 0.20;

    let widths: Vec<f64> = (0..n_seg)
        .map(|s| {
            let theta = 2.0 * PI * s as f64 / n_seg as f64;
            0.48 + 0.14 * theta.sin() // smooth sinusoidal in [0.34, 0.62] mm
        })
        .collect();

    let mut nodes = Vec::with_capacity(n_layers);
    for layer in 0..n_layers {
        let z = (layer + 1) as f64 * lh;
        let mut recipe = pla_recipe(layer);
        recipe.layer_height = SegmentValue::Scalar(lh);
        recipe.line_width = SegmentValue::PerSegment(widths.clone());

        let pts = circle_points(radius, n_seg, |_| z);
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("var_width_cyl", Some(layer)),
            true,
        )));
    }

    let prog = Program::new(nodes, machine.clone());
    let compiled = compile_program(&prog, &CompileOptions::default());

    let report = verify_program(&prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "Planar variable-width cylinder should verify cleanly in-memory:\n{}",
        report.summary()
    );
    assert!(
        !has_any_issue(&report, "bead_aspect_ratio_risk"),
        "Unexpected bead_aspect_ratio_risk:\n{}",
        report.summary()
    );
    assert!(
        !has_any_issue(&report, "extruder_flow_slew_exceeded"),
        "Unexpected extruder_flow_slew_exceeded:\n{}",
        report.summary()
    );

    let (lifted, _stats) = lift_gcode(&compiled.gcode, machine);
    let lifted_report = verify_program(&lifted, None, None);
    assert!(
        lifted_report.ok && lifted_report.errors.is_empty(),
        "Lifted planar variable-width cylinder should verify cleanly:\n{}",
        lifted_report.summary()
    );

    let mut per_seg_paths = 0usize;
    let mut global_min_w = f64::INFINITY;
    let mut global_max_w = f64::NEG_INFINITY;

    for node in &lifted.nodes {
        if let IRNode::Extrude(ep) = node {
            if ep.points.len() >= 10 {
                if let SegmentValue::PerSegment(ref ws) = ep.recipe.line_width {
                    per_seg_paths += 1;
                    for &w in ws {
                        global_min_w = global_min_w.min(w);
                        global_max_w = global_max_w.max(w);
                    }
                }
            }
        }
    }

    assert!(
        per_seg_paths >= n_layers,
        "Expected at least {n_layers} lifted paths to preserve SegmentValue::PerSegment widths, got {per_seg_paths}"
    );
    assert!(
        (global_min_w - 0.34).abs() <= 0.02,
        "Expected lifted min width near 0.34 mm (±0.02), got {global_min_w:.4} mm"
    );
    assert!(
        (global_max_w - 0.62).abs() <= 0.02,
        "Expected lifted max width near 0.62 mm (±0.02), got {global_max_w:.4} mm"
    );
}

#[test]
fn test_nonplanar_variable_width_roundtrip() {
    let machine = MachineProfile::bambu_p1s();
    let n_layers = 15usize;
    let n_seg = 72usize;
    let radius = 12.0;
    let base_lh = 0.20;
    let max_wave_amp = 0.25;
    let ramp_layers = 6.0;

    let widths: Vec<f64> = (0..n_seg)
        .map(|s| {
            let theta = 2.0 * PI * (s as f64 + 0.5) / n_seg as f64;
            0.48 + 0.12 * theta.cos() // smooth sinusoidal in [0.36, 0.60] mm
        })
        .collect();

    let mut nodes = Vec::with_capacity(n_layers);
    let mut prev_pts: Option<Vec<Vec3>> = None;

    for layer in 0..n_layers {
        // Layer 0 stays flat on the build plate; subsequent layers ramp smoothly to ±0.25 mm wave.
        let amp = if layer == 0 {
            0.0
        } else {
            max_wave_amp * (layer as f64 / ramp_layers).min(1.0)
        };
        let z_base = (layer + 1) as f64 * base_lh;
        let pts = circle_points(radius, n_seg, |theta| z_base + amp * (2.0 * theta).sin());

        let layer_heights: Vec<f64> = match &prev_pts {
            None => vec![base_lh; n_seg],
            Some(prev) => (0..n_seg)
                .map(|s| {
                    let z_cur_mid = 0.5 * (pts[s][2] + pts[s + 1][2]);
                    let z_prev_mid = 0.5 * (prev[s][2] + prev[s + 1][2]);
                    z_cur_mid - z_prev_mid
                })
                .collect(),
        };

        let mut recipe = pla_recipe(layer);
        recipe.layer_height = SegmentValue::PerSegment(layer_heights);
        recipe.line_width = SegmentValue::PerSegment(widths.clone());

        prev_pts = Some(pts.clone());
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("nonplanar_var_width_cyl", Some(layer)),
            true,
        )));
    }

    let prog = Program::new(nodes, machine.clone());
    let compiled = compile_program(&prog, &CompileOptions::default());

    let report = verify_program(&prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "Nonplanar variable-width cylinder should verify cleanly in-memory:\n{}",
        report.summary()
    );

    let (lifted, _stats) = lift_gcode(&compiled.gcode, machine);
    let lifted_report = verify_program(&lifted, None, None);
    assert!(
        lifted_report.ok && lifted_report.errors.is_empty(),
        "Lifted nonplanar variable-width cylinder should verify cleanly:\n{}",
        lifted_report.summary()
    );
    assert!(
        !has_any_issue(&lifted_report, "unsupported_in_air"),
        "Lifted nonplanar cylinder must not trigger unsupported_in_air:\n{}",
        lifted_report.summary()
    );
    assert!(
        !has_any_issue(&lifted_report, "nozzle_tip_collision"),
        "Lifted nonplanar cylinder must not trigger nozzle_tip_collision:\n{}",
        lifted_report.summary()
    );

    let in_mem_flow = report.metrics.peak_volumetric_flow;
    let lifted_flow = lifted_report.metrics.peak_volumetric_flow;
    assert!(in_mem_flow > 0.0, "Expected positive in-memory peak flow");
    let rel_diff = (lifted_flow - in_mem_flow).abs() / in_mem_flow;
    assert!(
        rel_diff <= 0.15,
        "Lifted peak flow ({lifted_flow:.3} mm^3/s) should match in-memory ({in_mem_flow:.3} mm^3/s) within 15% (got {:.1}%)",
        rel_diff * 100.0
    );
}

#[test]
fn test_extreme_width_is_hard_error() {
    let machine = MachineProfile::bambu_p1s(); // nozzle_diameter = 0.4 mm

    // Case 1: Extremely narrow line width (0.05 mm < 0.35 * 0.4 = 0.14 mm) -> hard error.
    {
        let mut recipe = pla_recipe(0);
        recipe.line_width = SegmentValue::Scalar(0.05);
        let path = ExtrudePath::new(
            line_points(10, 2.0, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("too_narrow", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine.clone());
        let report = verify_program(&prog, None, None);
        assert!(
            !report.ok && has_issue(&report.errors, "invalid_extrusion_geometry"),
            "Expected hard error invalid_extrusion_geometry for 0.05 mm width:\n{}",
            report.summary()
        );
    }

    // Case 2: Extremely wide line width (3.0 mm > 3.0 * 0.4 = 1.20 mm) -> hard error.
    {
        let mut recipe = pla_recipe(0);
        recipe.line_width = SegmentValue::Scalar(3.0);
        let path = ExtrudePath::new(
            line_points(10, 2.0, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("too_wide", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine.clone());
        let report = verify_program(&prog, None, None);
        assert!(
            !report.ok && has_issue(&report.errors, "invalid_extrusion_geometry"),
            "Expected hard error invalid_extrusion_geometry for 3.0 mm width:\n{}",
            report.summary()
        );
    }

    // Case 3: Marginally narrow line width (0.20 mm, between 0.35*d=0.14 and 0.6*d=0.24) -> warning.
    {
        let mut recipe = pla_recipe(0);
        recipe.line_width = SegmentValue::Scalar(0.20);
        recipe.layer_height = SegmentValue::Scalar(0.15);
        let path = ExtrudePath::new(
            line_points(10, 2.0, 0.0, 0.15),
            Role::OuterWall,
            recipe,
            Provenance::new("marginal_narrow", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine);
        let report = verify_program(&prog, None, None);
        assert!(
            has_issue(&report.warnings, "unsafe_extrusion_geometry"),
            "Expected warning unsafe_extrusion_geometry for 0.20 mm width:\n{}",
            report.summary()
        );
        assert!(
            !has_issue(&report.errors, "invalid_extrusion_geometry"),
            "0.20 mm width should be a warning, not invalid_extrusion_geometry:\n{}",
            report.summary()
        );
    }
}

#[test]
fn test_segment_array_length_mismatch_is_error() {
    let machine = MachineProfile::bambu_p1s();
    let mut recipe = pla_recipe(0);
    // 10 points -> 9 segments, but PerSegment only provides 5 entries.
    recipe.line_width = SegmentValue::PerSegment(vec![0.42; 5]);

    let pts = line_points(9, 2.0, 0.0, 0.20);
    assert_eq!(pts.len(), 10);

    let path = ExtrudePath::new(
        pts,
        Role::OuterWall,
        recipe,
        Provenance::new("len_mismatch", Some(0)),
        false,
    );
    let prog = Program::new(vec![IRNode::Extrude(path)], machine);
    let report = verify_program(&prog, None, None);

    assert!(
        !report.ok && has_issue(&report.errors, "segment_array_length_mismatch"),
        "Expected segment_array_length_mismatch error:\n{}",
        report.summary()
    );
}

#[test]
fn test_bead_aspect_ratio_risk() {
    let machine = MachineProfile::bambu_p1s();

    // Tall/narrow bead: w = 0.26 mm, h = 0.30 mm -> w/h = 0.87 < 1.05 -> warning.
    {
        let mut recipe = pla_recipe(0);
        recipe.line_width = SegmentValue::Scalar(0.26);
        recipe.layer_height = SegmentValue::Scalar(0.30);

        let path = ExtrudePath::new(
            line_points(10, 2.0, 0.0, 0.30),
            Role::OuterWall,
            recipe,
            Provenance::new("tall_narrow_bead", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine.clone());
        let report = verify_program(&prog, None, None);

        assert!(
            has_issue(&report.warnings, "bead_aspect_ratio_risk"),
            "Expected bead_aspect_ratio_risk warning for w=0.26, h=0.30:\n{}",
            report.summary()
        );
    }

    // Normal bead: w = 0.44 mm, h = 0.20 mm -> w/h = 2.2 -> no aspect ratio warning.
    {
        let mut recipe = pla_recipe(0);
        recipe.line_width = SegmentValue::Scalar(0.44);
        recipe.layer_height = SegmentValue::Scalar(0.20);

        let path = ExtrudePath::new(
            line_points(10, 2.0, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("normal_bead", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine);
        let report = verify_program(&prog, None, None);

        assert!(
            report.ok && !has_any_issue(&report, "bead_aspect_ratio_risk"),
            "Normal bead (w=0.44, h=0.20) must not emit bead_aspect_ratio_risk:\n{}",
            report.summary()
        );
    }
}

#[test]
fn test_extruder_flow_slew_rate_violation() {
    let machine = MachineProfile::bambu_p1s();

    // Harsh square-wave width jump: 0.26 -> 0.84 -> 0.26 mm every 0.6 mm at 60 mm/s.
    {
        let n_seg = 40usize;
        let widths: Vec<f64> = (0..n_seg)
            .map(|s| if s % 2 == 0 { 0.26 } else { 0.84 })
            .collect();
        let mut recipe = pla_recipe(0);
        recipe.print_speed = SegmentValue::Scalar(60.0);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.line_width = SegmentValue::PerSegment(widths);

        let path = ExtrudePath::new(
            line_points(n_seg, 0.6, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("harsh_slew", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine.clone());
        let report = verify_program(&prog, None, None);

        assert!(
            has_any_issue(&report, "extruder_flow_slew_exceeded"),
            "Expected extruder_flow_slew_exceeded for harsh square-wave width jump:\n{}",
            report.summary()
        );
    }

    // Gentle sinusoidal width transition over 40 mm at 60 mm/s -> no slew violation.
    {
        let n_seg = 40usize;
        let widths: Vec<f64> = (0..n_seg)
            .map(|s| 0.55 + 0.20 * (2.0 * PI * s as f64 / n_seg as f64).sin())
            .collect();
        let mut recipe = pla_recipe(0);
        recipe.print_speed = SegmentValue::Scalar(60.0);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.line_width = SegmentValue::PerSegment(widths);

        let path = ExtrudePath::new(
            line_points(n_seg, 1.0, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("gentle_slew", Some(0)),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine);
        let report = verify_program(&prog, None, None);

        assert!(
            !has_any_issue(&report, "extruder_flow_slew_exceeded"),
            "Gentle sinusoidal width transition over 40 mm must not emit extruder_flow_slew_exceeded:\n{}",
            report.summary()
        );
    }

    // Unmodified lifted slicer Arachne path with brief high-speed flow spike -> warning, not hard error.
    {
        let machine = MachineProfile::bambu_p1s();
        let n_seg = 20usize;
        let widths: Vec<f64> = (0..n_seg)
            .map(|s| if s % 2 == 0 { 0.30 } else { 0.72 })
            .collect();
        let mut recipe = pla_recipe(0);
        recipe.print_speed = SegmentValue::Scalar(180.0);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.line_width = SegmentValue::PerSegment(widths);

        let path = ExtrudePath::new(
            line_points(n_seg, 0.5, 0.0, 0.20),
            Role::OuterWall,
            recipe,
            Provenance::new("Outer wall", Some(5)).with_tag("lifted_gcode"),
            false,
        );
        let prog = Program::new(vec![IRNode::Extrude(path)], machine);
        let report = verify_program(&prog, None, None);

        assert!(
            report.ok,
            "Unmodified lifted slicer Arachne path should not fail verification with hard flow-slew errors:\n{}",
            report.summary()
        );
        assert!(
            report
                .warnings
                .iter()
                .any(|i| i.code == "extruder_flow_slew_exceeded"),
            "Expected extruder_flow_slew_exceeded warning on high-speed lifted Arachne spike:\n{}",
            report.summary()
        );
    }
}

#[test]
fn test_lateral_bead_collision_between_adjacent_walls() {
    let machine = MachineProfile::bambu_p1s();
    let n_seg = 20usize;
    let widening_widths: Vec<f64> = (0..n_seg)
        .map(|s| 0.42 + 0.42 * (PI * (s as f64 + 0.5) / n_seg as f64).sin())
        .collect();

    // Colliding walls: y = 0.0 (w = 0.42) and y = 0.42 (w widens to 0.84 -> half-width sum = 0.63 > 0.42).
    {
        let wall1 = ExtrudePath::new(
            line_points(n_seg, 1.0, 0.0, 0.20),
            Role::OuterWall,
            pla_recipe(0),
            Provenance::new("wall_a", Some(0)),
            false,
        );
        let mut r2 = pla_recipe(0);
        r2.line_width = SegmentValue::PerSegment(widening_widths.clone());
        let wall2 = ExtrudePath::new(
            line_points(n_seg, 1.0, 0.42, 0.20),
            Role::InnerWall,
            r2,
            Provenance::new("wall_b", Some(0)),
            false,
        );

        let prog = Program::new(
            vec![IRNode::Extrude(wall1), IRNode::Extrude(wall2)],
            machine.clone(),
        );
        let report = verify_program(&prog, None, None);

        assert!(
            has_issue(&report.warnings, "lateral_bead_collision"),
            "Expected lateral_bead_collision warning for widening wall at y=0.42 mm:\n{}",
            report.summary()
        );
    }

    // Properly spaced walls: y = 0.0 (w = 0.42) and y = 0.80 (half-width sum <= 0.63 < 0.80).
    {
        let wall1 = ExtrudePath::new(
            line_points(n_seg, 1.0, 0.0, 0.20),
            Role::OuterWall,
            pla_recipe(0),
            Provenance::new("wall_a_spaced", Some(0)),
            false,
        );
        let mut r2 = pla_recipe(0);
        r2.line_width = SegmentValue::PerSegment(widening_widths);
        let wall2 = ExtrudePath::new(
            line_points(n_seg, 1.0, 0.80, 0.20),
            Role::InnerWall,
            r2,
            Provenance::new("wall_b_spaced", Some(0)),
            false,
        );

        let prog = Program::new(
            vec![IRNode::Extrude(wall1), IRNode::Extrude(wall2)],
            machine,
        );
        let report = verify_program(&prog, None, None);

        assert!(
            !has_any_issue(&report, "lateral_bead_collision"),
            "Properly spaced walls (y=0.0 and y=0.80 mm) must not emit lateral_bead_collision:\n{}",
            report.summary()
        );
    }
}

#[test]
fn test_compiler_volumetric_speed_cap_on_wide_beads() {
    let machine = MachineProfile::bambu_p1s(); // max_volumetric_flow = 21.0 mm^3/s
    let n_seg = 40usize;
    let requested_speed = 200.0; // mm/s -> F12000
    let lh = 0.30;

    // Width varies smoothly from 0.36 mm (ends, ~17.7 mm^3/s at 200 mm/s)
    // to 0.84 mm (middle, ~46.5 mm^3/s uncapped -> must be capped to ~90 mm/s / F~5400).
    let widths: Vec<f64> = (0..n_seg)
        .map(|s| 0.36 + 0.48 * (PI * (s as f64 + 0.5) / n_seg as f64).sin())
        .collect();

    let mut recipe = pla_recipe(0);
    recipe.line_width = SegmentValue::PerSegment(widths);
    recipe.layer_height = SegmentValue::Scalar(lh);
    recipe.print_speed = SegmentValue::Scalar(requested_speed);

    let path = ExtrudePath::new(
        line_points(n_seg, 1.0, 0.0, lh),
        Role::OuterWall,
        recipe,
        Provenance::new("wide_fast_bead", Some(0)),
        false,
    );
    let prog = Program::new(vec![IRNode::Extrude(path)], machine.clone());

    // Disable cooling pass so feedrate reduction is strictly due to volumetric flow capping.
    let mut opts = CompileOptions::default();
    opts.enable_cooling_pass = false;
    opts.enable_scarf_seam = false;

    let compiled = compile_program(&prog, &opts);
    let feedrates = extract_extrude_feedrates(&compiled.gcode);
    assert!(
        feedrates.len() >= n_seg,
        "Expected at least {n_seg} extrude feedrates in compiled G-code, got {}",
        feedrates.len()
    );

    let min_f = feedrates.iter().copied().fold(f64::INFINITY, f64::min);
    let max_f = feedrates.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let requested_f = requested_speed * 60.0;

    assert!(
        min_f < requested_f * 0.6,
        "Expected compiler to reduce F on wide 0.84 mm segments well below F{requested_f:.0}, got min F{min_f:.1}"
    );
    assert!(
        max_f > min_f + 1000.0,
        "Expected narrow segments to keep higher feedrate than capped wide segments (min F{min_f:.1}, max F{max_f:.1})"
    );

    // Re-lift compiled G-code and confirm volumetric flow stays within machine limits.
    let (lifted, _stats) = lift_gcode(&compiled.gcode, machine.clone());
    let lifted_report = verify_program(&lifted, None, None);
    assert!(
        lifted_report.metrics.peak_volumetric_flow <= machine.max_volumetric_flow * 1.02,
        "Volumetric flow after compiler speed cap ({:.2} mm^3/s) exceeds machine limit ({:.2} mm^3/s)",
        lifted_report.metrics.peak_volumetric_flow,
        machine.max_volumetric_flow
    );
    assert!(
        !has_issue(&lifted_report.errors, "volumetric_flow_exceeded"),
        "Compiled G-code must not exceed volumetric flow limits:\n{}",
        lifted_report.summary()
    );
}

/// Builds, compiles (with cooling pass disabled), and verifies a uniform single-wall cylinder
/// for controlled thermal/cooling verifier tests.
fn run_cooling_cylinder(
    radius: f64,
    n_layers: usize,
    print_speed: f64,
    line_width: f64,
    layer_height: f64,
    fan_speed: f64,
    bed_temp: f64,
) -> VerificationReport {
    let machine = MachineProfile::bambu_p1s();
    let n_seg = 72usize;
    let mut nodes = Vec::with_capacity(n_layers);

    for layer in 0..n_layers {
        let z = (layer + 1) as f64 * layer_height;
        let mut recipe = pla_recipe(layer);
        recipe.bed_temp = bed_temp;
        recipe.fan_speed = fan_speed;
        recipe.print_speed = SegmentValue::Scalar(print_speed);
        recipe.layer_height = SegmentValue::Scalar(layer_height);
        recipe.line_width = SegmentValue::Scalar(line_width);

        let pts = circle_points(radius, n_seg, |_| z);
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("cooling_cyl", Some(layer)),
            true,
        )));
    }

    let prog = Program::new(nodes, machine);
    let mut opts = CompileOptions::default();
    opts.enable_cooling_pass = false;
    opts.enable_scarf_seam = false;
    let compiled = compile_program(&prog, &opts);
    verify_program(&prog, Some(&compiled), None)
}

#[test]
fn test_cooling_scales_with_bead_thermal_mass() {
    // Regime 1 (fast / slump window, dt ≈ 4.5 s at r = 18 mm, 25 mm/s):
    // Wide/thick bead (0.84 × 0.26 mm, higher L_c and thermal mass) retains heat above T_slump,
    // while narrow/thin bead (0.28 × 0.14 mm) cools below T_slump.
    let narrow_fast = run_cooling_cylinder(18.0, 12, 25.0, 0.28, 0.14, 100.0, 40.0);
    let wide_fast = run_cooling_cylinder(18.0, 12, 25.0, 0.84, 0.26, 100.0, 40.0);

    assert!(
        wide_fast.metrics.thermal_slump_ratio > narrow_fast.metrics.thermal_slump_ratio,
        "Wide bead should retain more heat and exhibit higher thermal_slump_ratio than narrow bead \
         (wide={:.3}, narrow={:.3})",
        wide_fast.metrics.thermal_slump_ratio,
        narrow_fast.metrics.thermal_slump_ratio
    );

    // Regime 2 (slow / cold-weld window, dt ≈ 25 s at r = 40 mm, 10 mm/s):
    // Narrow/thin bead cools below T_glass and suffers cold welds, while wide/thick bead stays warm.
    let narrow_slow = run_cooling_cylinder(40.0, 12, 10.0, 0.28, 0.14, 100.0, 40.0);
    let wide_slow = run_cooling_cylinder(40.0, 12, 10.0, 0.84, 0.26, 100.0, 40.0);

    assert!(
        narrow_slow.metrics.cold_weld_ratio > wide_slow.metrics.cold_weld_ratio,
        "Narrow bead should cool faster and exhibit higher cold_weld_ratio than wide bead \
         (narrow={:.3}, wide={:.3})",
        narrow_slow.metrics.cold_weld_ratio,
        wide_slow.metrics.cold_weld_ratio
    );
}

#[test]
fn test_cooling_heated_bed_warms_early_layers() {
    // Slow large ring (r = 48 mm, 10 mm/s -> dt ≈ 30.2 s) over 4 early layers (z = 0.20..0.80 mm):
    // At ambient bed (40°C), nominal PLA (0.42 × 0.20 mm, tau = 12 s) cools to ~54°C (< T_glass = 60°C).
    // With a heated 65°C bed, Costa/Compton-Post bed conduction warms layers 0–4 and reduces cold welds.
    let unheated = run_cooling_cylinder(48.0, 4, 10.0, 0.42, 0.20, 100.0, 40.0);
    let heated = run_cooling_cylinder(48.0, 4, 10.0, 0.42, 0.20, 100.0, 65.0);

    assert!(
        unheated.metrics.cold_weld_ratio > 0.5,
        "Expected substantial cold-weld ratio on unheated 40°C bed at dt ≈ 30 s, got {:.3}",
        unheated.metrics.cold_weld_ratio
    );
    assert!(
        heated.metrics.cold_weld_ratio < unheated.metrics.cold_weld_ratio,
        "Heated 65°C bed should reduce early-layer cold_weld_ratio vs 40°C bed \
         (heated={:.3}, unheated={:.3})",
        heated.metrics.cold_weld_ratio,
        unheated.metrics.cold_weld_ratio
    );
}

#[test]
fn test_cooling_fan_sublinear_effect() {
    // 10-layer medium cylinder (r = 17 mm, 20 mm/s -> dt ≈ 5.34 s, 0.50 × 0.20 mm):
    // Full fan (100%) cools the substrate below T_slump (~156°C < 165°C), whereas fan off (0%)
    // leaves the substrate above T_slump (> 170°C), yielding strictly higher thermal_slump_ratio.
    let fan_off = run_cooling_cylinder(17.0, 10, 20.0, 0.50, 0.20, 0.0, 40.0);
    let fan_full = run_cooling_cylinder(17.0, 10, 20.0, 0.50, 0.20, 100.0, 40.0);

    assert!(
        fan_off.metrics.thermal_slump_ratio > fan_full.metrics.thermal_slump_ratio,
        "fan=0% should produce strictly higher thermal_slump_ratio than fan=100% \
         (fan_off={:.3}, fan_full={:.3})",
        fan_off.metrics.thermal_slump_ratio,
        fan_full.metrics.thermal_slump_ratio
    );
}

#[test]
fn test_parametric_fan_slow_vs_fast_and_aux() {
    let machine = MachineProfile::elegoo_cc2_cosmos();

    // 1. Slow 20x20 mm oak-like multi-path print (~30 s/layer at 28 mm/s).
    let mut slow_nodes = Vec::new();
    for layer in 0..5usize {
        let z = (layer + 1) as f64 * 0.20;
        let mut recipe = pla_recipe(layer);
        recipe.print_speed = SegmentValue::Scalar(28.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);

        // 20x20 mm outer square (80 mm)
        let sq = vec![
            [-10.0, -10.0, z],
            [10.0, -10.0, z],
            [10.0, 10.0, z],
            [-10.0, 10.0, z],
            [-10.0, -10.0, z],
        ];
        slow_nodes.push(IRNode::Extrude(ExtrudePath::new(
            sq,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("oak_wall", Some(layer)),
            true,
        )));

        // Dense interior fill lines (42 lines x 18 mm = 756 mm; total 836 mm / 28 mm/s ~= 29.9 s/layer)
        for k in 0..42usize {
            let y = -9.0 + (k as f64) * (18.0 / 41.0);
            let pts = if k % 2 == 0 {
                vec![[-9.0, y, z], [9.0, y, z]]
            } else {
                vec![[9.0, y, z], [-9.0, y, z]]
            };
            slow_nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::Infill,
                recipe.clone(),
                Provenance::new("oak_infill", Some(layer)),
                false,
            )));
        }
    }

    let mut opts = CompileOptions::default();
    opts.enable_parametric_fan = true;
    opts.enable_scarf_seam = false;

    let slow_prog = Program::new(slow_nodes, machine.clone());
    let slow_compiled = compile_program(&slow_prog, &opts);

    let mut saw_slow_l0 = false;
    let mut saw_slow_upper = false;
    for node in &slow_compiled.resolved_nodes {
        if let IRNode::Extrude(path) = node {
            if path.provenance.layer_index == Some(0) {
                saw_slow_l0 = true;
                assert!(
                    path.recipe.fan_speed.abs() < 1e-6,
                    "Layer 0 part fan must be 0%, got {:.1}%",
                    path.recipe.fan_speed
                );
                assert_eq!(
                    path.recipe.aux_fan_speed,
                    Some(0.0),
                    "Layer 0 aux fan must be 0%"
                );
            } else if path.provenance.layer_index == Some(4) {
                saw_slow_upper = true;
                assert!(
                    path.recipe.fan_speed <= 60.0,
                    "Slow ~30s/layer print should get quiet part fan <= 60%, got {:.1}%",
                    path.recipe.fan_speed
                );
                assert_eq!(
                    path.recipe.aux_fan_speed,
                    Some(0.0),
                    "Slow print should keep aux fan at 0%"
                );
            }
        }
    }
    assert!(saw_slow_l0 && saw_slow_upper);
    assert!(
        slow_compiled.gcode.contains("M106 P2 S0"),
        "Slow print G-code should emit M106 P2 S0 for aux fan off"
    );
    assert!(
        slow_compiled.gcode.contains("M106 P3 S77"),
        "Slow print G-code should emit M106 P3 S77 (30% chamber fan)"
    );

    // 2. Fast tiny 4x4 mm spire (16 mm perimeter at 120 mm/s, ~1 s/layer).
    let mut fast_nodes = Vec::new();
    for layer in 0..8usize {
        let z = (layer + 1) as f64 * 0.20;
        let mut recipe = pla_recipe(layer);
        recipe.print_speed = SegmentValue::Scalar(120.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        let sq = vec![
            [-2.0, -2.0, z],
            [2.0, -2.0, z],
            [2.0, 2.0, z],
            [-2.0, 2.0, z],
            [-2.0, -2.0, z],
        ];
        fast_nodes.push(IRNode::Extrude(ExtrudePath::new(
            sq,
            Role::OuterWall,
            recipe,
            Provenance::new("fast_spire", Some(layer)),
            true,
        )));
    }

    let fast_prog = Program::new(fast_nodes, machine);
    let fast_compiled = compile_program(&fast_prog, &opts);

    let mut saw_fast_l0 = false;
    let mut saw_fast_upper = false;
    for node in &fast_compiled.resolved_nodes {
        if let IRNode::Extrude(path) = node {
            if path.provenance.layer_index == Some(0) {
                saw_fast_l0 = true;
                assert!(
                    path.recipe.fan_speed.abs() < 1e-6,
                    "Spire layer 0 part fan must be 0%, got {:.1}%",
                    path.recipe.fan_speed
                );
                assert_eq!(
                    path.recipe.aux_fan_speed,
                    Some(0.0),
                    "Spire layer 0 aux fan must be 0%"
                );
            } else if path.provenance.layer_index == Some(7) {
                saw_fast_upper = true;
                assert!(
                    (path.recipe.fan_speed - 100.0).abs() < 1e-3,
                    "Fast spire should saturate part fan at 100%, got {:.1}%",
                    path.recipe.fan_speed
                );
                assert!(
                    path.recipe.aux_fan_speed.unwrap_or(0.0) > 0.0,
                    "Fast spire should engage aux fan > 0%, got {:?}",
                    path.recipe.aux_fan_speed
                );
                assert_eq!(
                    path.recipe.chamber_fan_speed,
                    Some(100.0),
                    "Fast spire should ramp chamber fan to 100%"
                );
            }
        }
    }
    assert!(saw_fast_l0 && saw_fast_upper);
    assert!(
        fast_compiled.gcode.contains("M106 S255"),
        "Fast spire G-code should emit M106 S255"
    );
    let has_nonzero_aux = fast_compiled.gcode.lines().any(|line| {
        if let Some(rest) = line.trim().strip_prefix("M106 P2 S") {
            rest.split_whitespace()
                .next()
                .and_then(|s| s.parse::<i32>().ok())
                .is_some_and(|pwm| pwm > 0)
        } else {
            false
        }
    });
    assert!(
        has_nonzero_aux,
        "Fast spire G-code should emit M106 P2 S<pwm> with pwm > 0"
    );
    assert!(
        fast_compiled.gcode.contains("M106 P3 S255"),
        "Fast spire G-code should emit M106 P3 S255"
    );
}

#[test]
fn test_parametric_fan_scales_with_bead_width() {
    let machine = MachineProfile::elegoo_cc2_cosmos();

    let solve_top_layer_fan = |line_width: f64, layer_height: f64| -> f64 {
        // Circumference ~= 400 mm at 40 mm/s -> ~10 s/layer (identical layer time for both widths).
        let radius = 400.0 / (2.0 * PI);
        let mut nodes = Vec::new();
        for layer in 0..6usize {
            let z = (layer + 1) as f64 * layer_height;
            let mut recipe = pla_recipe(layer);
            recipe.line_width = SegmentValue::Scalar(line_width);
            recipe.layer_height = SegmentValue::Scalar(layer_height);
            recipe.print_speed = SegmentValue::Scalar(40.0);
            let pts = circle_points(radius, 72, |_| z);
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                recipe,
                Provenance::new("bead_width_fan", Some(layer)),
                true,
            )));
        }
        let prog = Program::new(nodes, machine.clone());
        let mut opts = CompileOptions::default();
        opts.enable_parametric_fan = true;
        opts.enable_scarf_seam = false;
        let compiled = compile_program(&prog, &opts);
        compiled
            .resolved_nodes
            .iter()
            .filter_map(|n| match n {
                IRNode::Extrude(p) if p.provenance.layer_index == Some(5) => {
                    Some(p.recipe.fan_speed)
                }
                _ => None,
            })
            .next()
            .expect("top layer extrude node present")
    };

    let narrow_fan = solve_top_layer_fan(0.28, 0.16);
    let wide_fan = solve_top_layer_fan(0.84, 0.24);

    assert!(
        wide_fan > narrow_fan,
        "Wide bead (0.84x0.24) must receive strictly higher solved fan_speed than narrow bead \
         (0.28x0.16) at the same layer time (wide={:.1}%, narrow={:.1}%)",
        wide_fan,
        narrow_fan
    );
}

#[test]
fn test_cc2_cosmos_preset_and_pressure_advance() {
    let machine = MachineProfile::elegoo_cc2_cosmos();
    assert_eq!(machine.firmware, FirmwareType::Klipper);
    assert_eq!(machine.bed_size, [256.0, 256.0]);
    assert!(machine.fans.has_aux_fan);
    assert!(machine.fans.has_chamber_fan);

    let mut recipe = pla_recipe(1);
    recipe.pressure_advance = Some(0.024);
    let pts = vec![
        [-10.0, -10.0, 0.40],
        [10.0, -10.0, 0.40],
        [10.0, 10.0, 0.40],
        [-10.0, 10.0, 0.40],
        [-10.0, -10.0, 0.40],
    ];
    let nodes = vec![IRNode::Extrude(ExtrudePath::new(
        pts,
        Role::OuterWall,
        recipe,
        Provenance::new("pa_test", Some(1)),
        true,
    ))];

    let prog = Program::new(nodes, machine);
    let compiled = compile_program(&prog, &CompileOptions::default());

    assert!(
        compiled.gcode.contains("SET_PRESSURE_ADVANCE ADVANCE=0.0240"),
        "Klipper CC2 Cosmos should emit SET_PRESSURE_ADVANCE ADVANCE=0.0240, got:\n{}",
        compiled.gcode
    );
}

#[test]
fn test_fan_and_material_parameterized_interface_cold_weld() {
    let mut no_cool = CompileOptions::default();
    no_cool.enable_cooling_pass = false;
    no_cool.enable_parametric_fan = false;
    no_cool.enable_scarf_seam = false;

    let build_slow_ring = |machine: MachineProfile, recipe: ProcessRecipe, lh: f64| {
        let mut nodes = Vec::new();
        for layer in 0..6usize {
            let z = (layer + 1) as f64 * lh;
            // Radius 60 mm -> circumference ~377 mm @ 10 mm/s => ~37.7 s/layer
            let pts = circle_points(60.0, 72, |_| z);
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                recipe.clone(),
                Provenance::new(format!("slow_ring_L{layer}"), Some(layer)),
                true,
            )));
        }
        let prog = Program::new(nodes, machine);
        let compiled = compile_program(&prog, &no_cool);
        verify_program(&prog, Some(&compiled), None)
    };

    // 1. Slow large PLA print with fan OFF (0%): substrate cools below Tg,
    //    but zero forced convection keeps the re-melted interface above Tg long enough
    //    to avoid cold_weld_delamination_risk.
    {
        let machine = MachineProfile::bambu_p1s();
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(10.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.fan_speed = 0.0;
        recipe.aux_fan_speed = Some(0.0);
        recipe.bed_temp = 40.0;
        let rep = build_slow_ring(machine, recipe, 0.20);
        assert!(
            !has_issue(&rep.warnings, "cold_weld_delamination_risk"),
            "Slow PLA with fan OFF (0%) should not trigger cold_weld_delamination_risk:\n{}",
            rep.summary()
        );
    }

    // 2. Slow thin PLA print blasted with 100% part fan + 70% aux fan in 25 C room air
    //    -> quenched interface triggers cold_weld_delamination_risk.
    {
        let mut machine = MachineProfile::bambu_p1s();
        machine.material.t_ambient_c = 25.0;
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(10.0);
        recipe.line_width = SegmentValue::Scalar(0.28);
        recipe.layer_height = SegmentValue::Scalar(0.14);
        recipe.fan_speed = 100.0;
        recipe.aux_fan_speed = Some(70.0);
        recipe.bed_temp = 25.0;
        let rep = build_slow_ring(machine, recipe, 0.14);
        assert!(
            rep.metrics.cold_weld_ratio > 0.45,
            "Expected cold_weld_ratio > 0.45 for blasted thin PLA, got {}",
            rep.metrics.cold_weld_ratio
        );
        assert!(
            has_issue(&rep.warnings, "cold_weld_delamination_risk"),
            "Blasted 100% part + 70% aux fan on thin PLA must trigger cold_weld_delamination_risk:\n{}",
            rep.summary()
        );
    }

    // 2b. Standard Bambu P1S PLA (0.42x0.20, 220 C, 100% part + 70% aux, 55 C bed, 25 C room)
    //     on a large slow part must NOT false-positive cold_weld_delamination_risk.
    {
        let mut machine = MachineProfile::bambu_p1s();
        machine.material.t_ambient_c = 25.0;
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(10.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.nozzle_temp = 220.0;
        recipe.fan_speed = 100.0;
        recipe.aux_fan_speed = Some(70.0);
        recipe.bed_temp = 55.0;
        let rep = build_slow_ring(machine, recipe, 0.20);
        assert!(
            !has_issue(&rep.warnings, "cold_weld_delamination_risk"),
            "Stock Bambu P1S PLA (0.42x0.20, 220C, 100% part + 70% aux) must not false-positive:\n{}",
            rep.summary()
        );
    }

    // 2c. Textbook heated-chamber ABS (60 C chamber, 260 C nozzle, 30% fan) must NOT false-positive.
    {
        let mut machine = MachineProfile::bambu_p1s();
        machine.material = verge::machine::MaterialProfile::abs();
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(10.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.nozzle_temp = 260.0;
        recipe.bed_temp = 100.0;
        recipe.fan_speed = 30.0;
        recipe.aux_fan_speed = Some(0.0);
        let rep = build_slow_ring(machine, recipe, 0.20);
        assert!(
            !has_issue(&rep.warnings, "cold_weld_delamination_risk"),
            "Heated-chamber ABS (60C chamber, 260C nozzle, 30% fan) must not false-positive:\n{}",
            rep.summary()
        );
    }

    // 3. ABS in a cold chamber (35 C ambient) with 30% fan -> quenched interface triggers
    //    cold_weld_delamination_risk.
    {
        let mut machine = MachineProfile::bambu_p1s();
        machine.material = verge::machine::MaterialProfile::abs();
        machine.material.t_ambient_c = 35.0;
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(10.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);
        recipe.nozzle_temp = 250.0;
        recipe.bed_temp = 35.0;
        recipe.fan_speed = 30.0;
        recipe.aux_fan_speed = Some(0.0);
        let rep = build_slow_ring(machine, recipe, 0.20);
        assert!(
            has_issue(&rep.warnings, "cold_weld_delamination_risk"),
            "ABS in cold 35 C chamber with 30% fan must trigger cold_weld_delamination_risk:\n{}",
            rep.summary()
        );
    }
}

#[test]
fn test_safety_vs_process_heuristic_lifted_arachne() {
    let machine = MachineProfile::bambu_p1s();

    // Unmodified stock slicer Arachne path with tiny sliver width (0.10 mm < 0.35 * 0.4)
    // and abrupt high-speed flow slew spike must pass with warnings only (no hard errors).
    let n_segs = 10;
    let pts = line_points(n_segs, 2.0, 0.0, 0.20);
    let mut widths = vec![0.42; n_segs];
    widths[4] = 0.10; // tiny Arachne sliver
    widths[5] = 0.85; // abrupt Arachne step causing large dQ/dt
    let mut recipe = pla_recipe(0);
    recipe.line_width = SegmentValue::PerSegment(widths);
    recipe.print_speed = SegmentValue::Scalar(220.0);

    let mut lifted_prov = Provenance::new("outer_wall", Some(0));
    lifted_prov.source_tag = "lifted_gcode".into();
    let lifted_path = ExtrudePath::new(
        pts.clone(),
        Role::OuterWall,
        recipe.clone(),
        lifted_prov,
        false,
    );
    let lifted_prog = Program::new(vec![IRNode::Extrude(lifted_path)], machine.clone());
    let lifted_rep = verify_program(&lifted_prog, None, None);
    assert!(
        lifted_rep.ok && lifted_rep.errors.is_empty(),
        "Unmodified lifted_gcode Arachne path must not fail with hard errors:\n{}",
        lifted_rep.summary()
    );
    assert!(
        has_issue(&lifted_rep.warnings, "unsafe_extrusion_geometry"),
        "Unmodified lifted_gcode Arachne sliver should still emit unsafe_extrusion_geometry warning:\n{}",
        lifted_rep.summary()
    );

    // Same path authored by Verge (source_tag != "lifted_gcode") MUST emit hard errors.
    let verge_path = ExtrudePath::new(
        pts.clone(),
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("verge_wall", Some(0)),
        false,
    );
    let verge_prog = Program::new(vec![IRNode::Extrude(verge_path)], machine.clone());
    let verge_rep = verify_program(&verge_prog, None, None);
    assert!(
        !verge_rep.ok && has_issue(&verge_rep.errors, "invalid_extrusion_geometry"),
        "Verge-authored extreme narrow path must still emit hard error invalid_extrusion_geometry:\n{}",
        verge_rep.summary()
    );

    // Hard physical safety invariants (e.g. unsafe nozzle temp) MUST still be Severity::Error
    // even on unmodified lifted_gcode paths.
    let mut unsafe_recipe = recipe;
    unsafe_recipe.nozzle_temp = 450.0;
    let mut unsafe_prov = Provenance::new("outer_wall", Some(0));
    unsafe_prov.source_tag = "lifted_gcode".into();
    let unsafe_path = ExtrudePath::new(pts, Role::OuterWall, unsafe_recipe, unsafe_prov, false);
    let unsafe_prog = Program::new(vec![IRNode::Extrude(unsafe_path)], machine);
    let unsafe_rep = verify_program(&unsafe_prog, None, None);
    assert!(
        !unsafe_rep.ok && has_issue(&unsafe_rep.errors, "unsafe_temperature"),
        "Hard safety invariant (unsafe_temperature) must remain Severity::Error on lifted_gcode:\n{}",
        unsafe_rep.summary()
    );
}
