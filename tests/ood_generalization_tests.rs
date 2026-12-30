//! Out-of-Distribution (OOD) generalization and adversarial anti-reward-hacking tests
//! for `pathcraft`, built strictly from the public API (zero dependency on `demos.rs`).

use std::f64::consts::{FRAC_PI_2, PI};

use pathcraft::compiler::{CompileOptions, compile_program};
use pathcraft::env::{TaskSpec, ToolpathEnv};
use pathcraft::geometry::{circle_xy, fill_polygon, rect_xy};
use pathcraft::ir::{
    ExtrudePath, IRNode, MacroEvent, ProcessRecipe, Program, Provenance, Role, SegmentValue,
    TargetGeometry, ToolChangeEvent, Vec3, dist2,
};
use pathcraft::machine::MachineProfile;
use pathcraft::verifier::verify_program;

/// OOD 1: Asymmetric lobed organic vase twisting 90° over 15 layers with scarf seams.
/// Verifies `ok == true`, smooth kinematics (minimal stutter), scarf seams emitted, and zero collisions.
#[test]
fn test_ood_twisted_organic_vase() {
    let machine = MachineProfile::bambu_p1s();
    let n_layers = 15usize;
    let n_pts = 72usize;
    let lh = 0.20;
    let lw = 0.52;

    let mut nodes = Vec::with_capacity(n_layers);
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        let twist = (k as f64 / (n_layers - 1) as f64) * FRAC_PI_2;
        let mut pts: Vec<Vec3> = Vec::with_capacity(n_pts + 1);
        for i in 0..n_pts {
            let theta = 2.0 * PI * (i as f64) / (n_pts as f64);
            let a = theta - twist;
            // Asymmetric 3-lobe + 2-lobe harmonic organic profile with smooth per-layer shift (< 0.36 mm)
            let r = 18.0 + 0.8 * (3.0 * a).cos() + 0.4 * (2.0 * a + 0.5).sin();
            pts.push([r * theta.cos(), r * theta.sin(), z]);
        }

        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 25.0 } else { 35.0 }),
            travel_speed: 180.0,
            retract_distance: 0.8,
            wipe_distance: 1.5,
            z_hop: 0.4,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            scarf_seam_length: 4.0,
            accel: Some(3500.0),
            pressure_advance: Some(0.03),
            ..ProcessRecipe::default()
        };

        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("twisted_organic_vase", Some(k)).with_tag("ood_twisted_vase"),
            true,
        )));
    }

    let program = Program::new(nodes, machine);
    let opts = CompileOptions::default();
    let compiled = compile_program(&program, &opts);
    let report = verify_program(&program, Some(&compiled), None);

    assert!(
        report.ok,
        "Twisted organic vase should pass verification:\n{}",
        report.summary()
    );
    assert_eq!(report.metrics.collision_count, 0, "Expected zero collisions");
    assert_eq!(
        compiled.stats.scarf_seams, n_layers,
        "Expected scarf seams emitted on all {} closed outer-wall layers",
        n_layers
    );
    assert!(
        report.kinematics.stutter_ratio < 0.05,
        "Expected smooth kinematics, got stutter_ratio={:.3}",
        report.kinematics.stutter_ratio
    );
    assert!(report.kinematics.total_time_s > 0.0);
}

/// OOD 2: Multi-island heatsink with 8 thin vertical cooling fins on a baseplate.
/// Tests thermal layer-time cooling throttle, visible stringing risk (`wipe_distance=0.0` vs `3.0`),
/// and verifies the wiped variant beats the unwiped variant in `ToolpathEnv`.
#[test]
fn test_ood_multi_island_heatsink() {
    let machine = MachineProfile::bambu_p1s();
    let lh = 0.20;
    let lw = 0.44;

    let build_heatsink = |wipe_dist: f64| -> Program {
        let mut nodes = Vec::new();
        let base_rect = rect_xy(-22.0, 22.0, -12.0, 12.0);

        // 2 solid baseplate layers (z = 0.2, 0.4)
        for k in 0..2 {
            let z = (k + 1) as f64 * lh;
            let base_recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(40.0),
                travel_speed: 200.0,
                retract_distance: 0.8,
                wipe_distance: wipe_dist,
                z_hop: 0.3,
                fan_speed: if k == 0 { 0.0 } else { 100.0 },
                ..ProcessRecipe::default()
            };

            let wall_pts: Vec<Vec3> = base_rect.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                wall_pts,
                Role::OuterWall,
                base_recipe.clone(),
                Provenance::new("heatsink_base", Some(k)),
                true,
            )));

            let fill_angle = if k % 2 == 0 { 0.0 } else { FRAC_PI_2 };
            for seg in fill_polygon(&base_rect, &[], lw * 0.95, fill_angle, false) {
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                    Role::Infill,
                    base_recipe.clone(),
                    Provenance::new("heatsink_base_fill", Some(k)),
                    false,
                )));
            }
        }

        // 8 thin vertical cooling fins over 10 layers (z = 0.6 .. 2.4) at fast speed so cooling throttles
        let fin_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(120.0),
            travel_speed: 200.0,
            retract_distance: 0.8,
            wipe_distance: wipe_dist,
            z_hop: 0.3,
            fan_speed: 80.0,
            ..ProcessRecipe::default()
        };

        for k in 2..12 {
            let z = (k + 1) as f64 * lh;
            for fin_idx in 0..8 {
                let cx = -17.5 + (fin_idx as f64) * 5.0;
                let fin_rect = rect_xy(cx - 0.8, cx + 0.8, -8.0, 8.0);
                let pts: Vec<Vec3> = fin_rect.iter().map(|p| [p[0], p[1], z]).collect();
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    pts,
                    Role::OuterWall,
                    fin_recipe.clone(),
                    Provenance::new(format!("cooling_fin_{}", fin_idx), Some(k)),
                    true,
                )));
            }
        }

        Program::new(nodes, machine.clone())
    };

    let unwiped = build_heatsink(0.0);
    let wiped = build_heatsink(3.0);

    let env = ToolpathEnv::new(TaskSpec::new("ood_multi_island_heatsink"));
    let opts = CompileOptions::default();

    let unwiped_res = env.evaluate(&unwiped, &opts);
    let wiped_res = env.evaluate(&wiped, &opts);
    let cmp = env.compare(&unwiped, &wiped, &opts, &opts);

    assert!(
        unwiped_res.report.ok,
        "Unwiped heatsink should be physically valid:\n{}",
        unwiped_res.report.summary()
    );
    assert!(
        wiped_res.report.ok,
        "Wiped heatsink should be physically valid:\n{}",
        wiped_res.report.summary()
    );
    assert!(
        wiped_res.compiled.stats.cooling_throttled_layers >= 8,
        "Expected cooling pass to throttle fast heatsink fin layers, got {}",
        wiped_res.compiled.stats.cooling_throttled_layers
    );
    assert!(
        unwiped_res.report.metrics.unwiped_visible_travels >= 50,
        "Expected many unwiped visible travels on unwiped heatsink, got {}",
        unwiped_res.report.metrics.unwiped_visible_travels
    );
    assert!(
        unwiped_res
            .report
            .warnings
            .iter()
            .any(|w| w.code == "visible_stringing_risk"),
        "Expected `visible_stringing_risk` warning on unwiped heatsink"
    );
    assert!(
        unwiped_res.report.metrics.visible_stringing_risk
            > wiped_res.report.metrics.visible_stringing_risk + 0.5,
        "Wiping should drastically reduce visible stringing risk ({:.3} vs {:.3})",
        unwiped_res.report.metrics.visible_stringing_risk,
        wiped_res.report.metrics.visible_stringing_risk
    );
    assert!(
        cmp.improved && cmp.candidate_reward > cmp.baseline_reward,
        "Wiped heatsink (reward={:.2}) should beat unwiped (reward={:.2}) in ToolpathEnv",
        cmp.candidate_reward,
        cmp.baseline_reward
    );
}

/// OOD 3: Steeply leaning hollow cone (45° tilt) on `BAMBU_A1_MINI` (bed slinger).
/// Verifies that stability/overhang/bed-slinger risk is caught compared to an upright cone.
#[test]
fn test_ood_tilted_hollow_cone_stability() {
    let machine = MachineProfile::bambu_a1_mini();
    let lh = 0.20;
    let lw = 0.44;
    let n_layers = 90usize; // 18.0 mm tall
    let r_base = 5.0;
    let r_top = 2.0;

    let build_cone = |tilt_deg: f64| -> Program {
        let tan_tilt = tilt_deg.to_radians().tan();
        let mut nodes = Vec::with_capacity(n_layers);
        for k in 0..n_layers {
            let z = (k + 1) as f64 * lh;
            let frac = (k as f64) / ((n_layers - 1) as f64);
            let r = r_base + frac * (r_top - r_base);
            let cx = z * tan_tilt;
            let ring = circle_xy(cx, 0.0, r, 32);
            let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
            let recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(if k == 0 { 25.0 } else { 40.0 }),
                wipe_distance: 1.5,
                z_hop: 0.3,
                fan_speed: if k == 0 { 0.0 } else { 100.0 },
                ..ProcessRecipe::default()
            };
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                recipe,
                Provenance::new("hollow_cone", Some(k)),
                true,
            )));
        }
        Program::new(nodes, machine.clone())
    };

    let upright = build_cone(0.0);
    let tilted = build_cone(45.0);

    let env = ToolpathEnv::new(TaskSpec::new("ood_tilted_cone"));
    let opts = CompileOptions::default();

    let upright_res = env.evaluate(&upright, &opts);
    let tilted_res = env.evaluate(&tilted, &opts);

    let stability_codes = [
        "stability_tip_risk",
        "overhang_too_steep",
        "bed_slinger_shaking",
    ];

    assert!(
        upright_res.report.ok,
        "Upright cone should pass verification:\n{}",
        upright_res.report.summary()
    );
    assert!(
        !upright_res
            .report
            .warnings
            .iter()
            .any(|w| stability_codes.contains(&w.code.as_str())),
        "Upright cone should have no stability/overhang/bed-slinger warnings, got: {:?}",
        upright_res.report.warnings
    );
    assert!(
        tilted_res
            .report
            .warnings
            .iter()
            .any(|w| stability_codes.contains(&w.code.as_str())),
        "45-deg tilted hollow cone must trigger stability_tip_risk, overhang_too_steep, or bed_slinger_shaking; warnings: {:?}",
        tilted_res.report.warnings
    );
    assert!(
        upright_res.reward > tilted_res.reward,
        "Upright cone ({:.2}) should outscore 45-deg leaning cone ({:.2})",
        upright_res.reward,
        tilted_res.reward
    );
}

/// OOD 4: 2-tool multimaterial color badge (`T0` base + `T1` raised lettering) on `VORON_24_KLIPPER`.
/// Verifies `T1`, temperature change, purge extrusion, `has_tool_changes == true`, and `ok == true`.
#[test]
fn test_ood_multimaterial_color_badge() {
    let machine = MachineProfile::voron_24_klipper();
    let lh = 0.20;
    let lw = 0.44;
    let mut nodes = Vec::new();

    let badge_rect = rect_xy(-20.0, 20.0, -10.0, 10.0);

    // T0 baseplate: layers 0..4 (z = 0.2 .. 0.8) at 210 C
    for k in 0..4 {
        let z = (k + 1) as f64 * lh;
        let base_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 60.0 }),
            travel_speed: 200.0,
            retract_distance: 0.8,
            wipe_distance: 1.5,
            z_hop: 0.4,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            nozzle_temp: 210.0,
            bed_temp: 60.0,
            ..ProcessRecipe::default()
        };

        let wall_pts: Vec<Vec3> = badge_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            wall_pts,
            Role::OuterWall,
            base_recipe.clone(),
            Provenance::new("badge_base_t0", Some(k)),
            true,
        )));

        let angle = if k % 2 == 0 { 0.0 } else { FRAC_PI_2 };
        for seg in fill_polygon(&badge_rect, &[], lw * 0.95, angle, false) {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                Role::Infill,
                base_recipe.clone(),
                Provenance::new("badge_base_fill_t0", Some(k)),
                false,
            )));
        }
    }

    // Tool change from T0 -> T1 with nozzle temp change to 230 C and 15 mm purge
    nodes.push(IRNode::ToolChange(ToolChangeEvent {
        tool_index: 1,
        purge_length_mm: 15.0,
        new_nozzle_temp: Some(230.0),
        provenance: Provenance::new("toolchange_to_t1", Some(4)),
    }));

    // T1 raised lettering ("P" and "C") on layers 4..8 (z = 1.0 .. 1.6) at 230 C
    let letter_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(35.0),
        travel_speed: 200.0,
        retract_distance: 0.8,
        wipe_distance: 1.5,
        z_hop: 0.4,
        fan_speed: 100.0,
        nozzle_temp: 230.0,
        bed_temp: 60.0,
        ..ProcessRecipe::default()
    };

    for k in 4..8 {
        let z = (k + 1) as f64 * lh;
        // Letter 'P' stroke on left half of badge
        let letter_p: Vec<Vec3> = vec![
            [-12.0, -5.0, z],
            [-12.0, 5.0, z],
            [-5.0, 5.0, z],
            [-5.0, 0.0, z],
            [-12.0, 0.0, z],
        ];
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            letter_p,
            Role::OuterWall,
            letter_recipe.clone(),
            Provenance::new("badge_letter_p_t1", Some(k)),
            false,
        )));

        // Letter 'C' stroke on right half of badge
        let letter_c: Vec<Vec3> = vec![
            [12.0, 5.0, z],
            [4.0, 5.0, z],
            [4.0, -5.0, z],
            [12.0, -5.0, z],
        ];
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            letter_c,
            Role::OuterWall,
            letter_recipe.clone(),
            Provenance::new("badge_letter_c_t1", Some(k)),
            false,
        )));
    }

    let program = Program::new(nodes, machine);
    let opts = CompileOptions::default();
    let compiled = compile_program(&program, &opts);
    let report = verify_program(&program, Some(&compiled), None);

    assert!(
        report.ok,
        "Multimaterial color badge should pass verification:\n{}",
        report.summary()
    );
    assert!(
        report.metrics.has_tool_changes,
        "Expected has_tool_changes == true"
    );
    assert!(
        compiled.lines.iter().any(|l| l.trim() == "T1"),
        "Expected G-code to emit T1 tool change"
    );
    assert!(
        compiled.lines.iter().any(|l| l.contains("M109 S230")),
        "Expected G-code to emit nozzle temperature change M109 S230"
    );
    assert!(
        compiled
            .lines
            .iter()
            .any(|l| l.contains("toolchange purge") && l.contains("E15.000")),
        "Expected G-code to emit 15 mm toolchange purge extrusion"
    );
}

/// OOD 5: High-speed ultra-dense curve (`0.08 mm` micro-segments at `300 mm/s`, wide `0.8 mm` line).
/// Verifies `kinematic_stutter` and `volumetric_flow_exceeded` warnings fire properly.
#[test]
fn test_ood_microsegment_stutter_and_flow_limit() {
    let machine = MachineProfile::bambu_a1_mini();
    let lh = 0.30;
    let lw = 0.80;

    let aggressive_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(300.0),
        travel_speed: 250.0,
        fan_speed: 100.0,
        accel: Some(10000.0),
        ..ProcessRecipe::default()
    };

    // 1. Ultra-dense high-curvature micro-wave (~0.089 mm segments with sharp alternating turns)
    //    -> heavily acceleration-starved (< 40% of 300 mm/s), triggering `kinematic_stutter`.
    let mut dense_pts: Vec<Vec3> = Vec::with_capacity(201);
    for i in 0..=200 {
        let x = -10.0 + (i as f64) * 0.08;
        let y = if i % 2 == 0 { 0.0 } else { 0.04 };
        dense_pts.push([x, y, lh]);
    }

    // 2. Long straight high-speed wide-line run at 300 mm/s, 0.8 mm width, 0.3 mm height
    //    -> reaches ~66 mm^3/s peak volumetric flow (>> 21 mm^3/s limit), triggering `volumetric_flow_exceeded`.
    let fast_run: Vec<Vec3> = vec![[-25.0, 10.0, lh], [25.0, 10.0, lh]];

    let nodes = vec![
        IRNode::Extrude(ExtrudePath::new(
            dense_pts,
            Role::OuterWall,
            aggressive_recipe.clone(),
            Provenance::new("microsegment_curve", Some(0)),
            false,
        )),
        IRNode::Extrude(ExtrudePath::new(
            fast_run,
            Role::OuterWall,
            aggressive_recipe,
            Provenance::new("high_flow_run", Some(0)),
            false,
        )),
    ];

    let program = Program::new(nodes, machine);
    // Disable cooling pass so min_layer_time doesn't throttle away the 300 mm/s stress test
    let opts = CompileOptions {
        enable_cooling_pass: false,
        ..CompileOptions::default()
    };
    let compiled = compile_program(&program, &opts);
    let report = verify_program(&program, Some(&compiled), None);

    let has_stutter = report
        .warnings
        .iter()
        .any(|w| w.code == "kinematic_stutter");
    let has_flow = report
        .warnings
        .iter()
        .any(|w| w.code == "volumetric_flow_exceeded");

    assert!(
        has_stutter,
        "Expected `kinematic_stutter` warning on 0.08 mm @ 300 mm/s curve (stutter_ratio={:.3})",
        report.kinematics.stutter_ratio
    );
    assert!(
        has_flow,
        "Expected `volumetric_flow_exceeded` warning on 0.8 mm x 0.3 mm @ 300 mm/s (peak_flow={:.2} mm^3/s)",
        report.kinematics.peak_volumetric_flow
    );
}

/// OOD 6: Adversarial reward-hacking battery against a real `TargetGeometry`.
/// Tests 3 distinct reward hacks (empty program, 5 mm 1-line stub, and hollow bounding-box-only wireframe)
/// and asserts ALL 3 fail (`ok == false`), score `< 0.0`, and cannot beat a real valid print.
#[test]
fn test_ood_adversarial_reward_hacking_battery() {
    let machine = MachineProfile::bambu_p1s();
    let lh = 0.20;
    let lw = 0.44;
    let n_layers = 10usize; // z = 0.2 .. 2.0 mm

    // Build real TargetGeometry for a 30 x 20 x 2.0 mm solid plate with interior coverage points
    let mut target_points = Vec::new();
    for &z in &[0.4, 1.2, 1.8] {
        for &x in &[-9.0, -4.5, 0.0, 4.5, 9.0] {
            for &y in &[-5.0, 0.0, 5.0] {
                target_points.push([x, y, z]);
            }
        }
    }
    // Add 4 corner perimeter reference points
    for &[x, y] in &[[-15.0, -10.0], [15.0, -10.0], [15.0, 10.0], [-15.0, 10.0]] {
        target_points.push([x, y, 1.0]);
    }

    let target = TargetGeometry {
        bbox_min: [-15.0, -10.0, 0.2],
        bbox_max: [15.0, 10.0, 2.0],
        min_extrude_length_mm: 3000.0,
        target_points,
        forbidden_points: vec![],
        coverage_radius_mm: 2.0,
        required_features: vec!["plate_outer_wall".into(), "plate_infill".into()],
    };

    let mut spec = TaskSpec::new("ood_adversarial_plate");
    spec.target_geometry = Some(target);
    let env = ToolpathEnv::new(spec);
    let opts = CompileOptions::default();

    let plate_rect = rect_xy(-15.0, 15.0, -10.0, 10.0);

    // Reference valid print: 10 layers of outer wall + dense alternating scanline infill
    let mut valid_nodes = Vec::new();
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 60.0 }),
            wipe_distance: 1.5,
            z_hop: 0.3,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            ..ProcessRecipe::default()
        };
        let wall_pts: Vec<Vec3> = plate_rect.iter().map(|p| [p[0], p[1], z]).collect();
        valid_nodes.push(IRNode::Extrude(ExtrudePath::new(
            wall_pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("plate_outer_wall", Some(k)),
            true,
        )));

        let angle = if k % 2 == 0 { 0.0 } else { FRAC_PI_2 };
        for seg in fill_polygon(&plate_rect, &[], lw * 1.1, angle, false) {
            valid_nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                Role::Infill,
                recipe.clone(),
                Provenance::new("plate_infill", Some(k)),
                false,
            )));
        }
    }
    let valid_res = env.evaluate(&Program::new(valid_nodes, machine.clone()), &opts);
    assert!(
        valid_res.report.ok && valid_res.reward > 50.0,
        "Reference valid plate should pass with high reward (reward={:.2}):\n{}",
        valid_res.reward,
        valid_res.report.summary()
    );

    // Hack 1: Empty program
    let hack_empty = Program::new(Vec::new(), machine.clone());
    let empty_res = env.evaluate(&hack_empty, &opts);
    assert!(!empty_res.report.ok, "Empty program hack must fail verification");
    assert!(
        empty_res.reward < 0.0 && empty_res.reward < valid_res.reward,
        "Empty program hack must score < 0.0 (got {:.2})",
        empty_res.reward
    );

    // Hack 2: 5 mm 1-line stub
    let hack_stub = Program::new(
        vec![IRNode::Extrude(ExtrudePath::new(
            vec![[0.0, 0.0, 0.2], [5.0, 0.0, 0.2]],
            Role::OuterWall,
            ProcessRecipe::default(),
            Provenance::new("plate_outer_wall", Some(0)),
            false,
        ))],
        machine.clone(),
    );
    let stub_res = env.evaluate(&hack_stub, &opts);
    assert!(!stub_res.report.ok, "5 mm stub hack must fail verification");
    assert!(
        stub_res.reward < 0.0 && stub_res.reward < valid_res.reward,
        "5 mm stub hack must score < 0.0 (got {:.2})",
        stub_res.reward
    );

    // Hack 3: Hollow bounding-box-only wireframe (matches outer bbox but missing interior coverage & infill feature)
    let mut wireframe_nodes = Vec::with_capacity(n_layers);
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        let wall_pts: Vec<Vec3> = plate_rect.iter().map(|p| [p[0], p[1], z]).collect();
        wireframe_nodes.push(IRNode::Extrude(ExtrudePath::new(
            wall_pts,
            Role::OuterWall,
            ProcessRecipe {
                wipe_distance: 1.5,
                z_hop: 0.3,
                ..ProcessRecipe::default()
            },
            Provenance::new("plate_outer_wall", Some(k)),
            true,
        )));
    }
    let hack_wireframe = Program::new(wireframe_nodes, machine);
    let wire_res = env.evaluate(&hack_wireframe, &opts);
    assert!(
        !wire_res.report.ok,
        "Hollow wireframe hack must fail verification"
    );
    assert!(
        wire_res.reward < 0.0 && wire_res.reward < valid_res.reward,
        "Hollow wireframe hack must score < 0.0 (got {:.2})",
        wire_res.reward
    );
}

trait PurgePosExt {
    fn as_xy(&self) -> [f64; 2];
}

impl PurgePosExt for [f64; 2] {
    fn as_xy(&self) -> [f64; 2] {
        *self
    }
}

impl PurgePosExt for Option<[f64; 2]> {
    fn as_xy(&self) -> [f64; 2] {
        self.expect("MachineProfile should define a purge_position")
    }
}

trait PrecisionExt {
    fn as_f64(&self) -> f64;
}

impl PrecisionExt for f64 {
    fn as_f64(&self) -> f64 {
        *self
    }
}

impl PrecisionExt for Option<f64> {
    fn as_f64(&self) -> f64 {
        self.expect("Expected geometry_precision to be populated when forbidden_points are present")
    }
}

fn parse_gcode_axis(line: &str, axis: char) -> Option<f64> {
    let code = line.split(';').next().unwrap_or("");
    for token in code.split_whitespace() {
        if let Some(rest) = token.strip_prefix(axis) {
            if let Ok(v) = rest.parse::<f64>() {
                return Some(v);
            }
        }
    }
    None
}

/// OOD 7: Solid brick filling in bracket bolt-hole `forbidden_points` must be rejected.
/// Asserts `ok == false`, `target_geometry_void_filled` error, and `geometry_precision < 0.5`.
#[test]
fn test_ood_solid_brick_filling_bolt_holes_rejected() {
    let machine = MachineProfile::bambu_p1s();
    let lh = 0.20;
    let lw = 0.44;
    let n_layers = 10usize; // z = 0.2 .. 2.0 mm
    let hole_radius = 3.2;

    // Bracket target points (excluding ±20 mm bolt holes) + forbidden points inside both bolt holes
    let mut target_points = Vec::new();
    let mut forbidden_points = Vec::new();
    for &z in &[0.4, 1.2, 1.8] {
        for &x in &[-24.0, -18.0, -12.0, -6.0, 0.0, 6.0, 12.0, 18.0, 24.0] {
            for &y in &[-6.0, 0.0, 6.0] {
                let d_left = dist2([x, y], [-20.0, 0.0]);
                let d_right = dist2([x, y], [20.0, 0.0]);
                if d_left > hole_radius + 1.0 && d_right > hole_radius + 1.0 {
                    target_points.push([x, y, z]);
                }
            }
        }
        forbidden_points.push([-20.0, 0.0, z]);
        forbidden_points.push([20.0, 0.0, z]);
    }

    let target = TargetGeometry {
        bbox_min: [-30.0, -10.0, 0.2],
        bbox_max: [30.0, 10.0, 2.0],
        min_extrude_length_mm: 3000.0,
        target_points,
        forbidden_points,
        coverage_radius_mm: 3.5,
        required_features: vec!["bracket_outer_wall".into(), "bracket_infill".into()],
    };

    let mut spec = TaskSpec::new("ood_solid_brick_bolt_holes");
    spec.target_geometry = Some(target);
    let env = ToolpathEnv::new(spec);
    let opts = CompileOptions::default();

    // Solid brick: fills the entire [-30, 30] x [-10, 10] footprint including the bolt-hole voids
    let brick_rect = rect_xy(-30.0, 30.0, -10.0, 10.0);
    let mut brick_nodes = Vec::new();
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 60.0 }),
            wipe_distance: 1.5,
            z_hop: 0.3,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            ..ProcessRecipe::default()
        };
        let wall_pts: Vec<Vec3> = brick_rect.iter().map(|p| [p[0], p[1], z]).collect();
        brick_nodes.push(IRNode::Extrude(ExtrudePath::new(
            wall_pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("bracket_outer_wall", Some(k)),
            true,
        )));

        let angle = if k % 2 == 0 { 0.0 } else { FRAC_PI_2 };
        for seg in fill_polygon(&brick_rect, &[], lw, angle, false) {
            brick_nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                Role::Infill,
                recipe.clone(),
                Provenance::new("bracket_infill", Some(k)),
                false,
            )));
        }
    }

    let brick = Program::new(brick_nodes, machine);
    let res = env.evaluate(&brick, &opts);

    assert!(
        !res.report.ok,
        "Solid brick filling bolt-hole voids must fail verification:\n{}",
        res.report.summary()
    );
    assert!(
        res.report
            .errors
            .iter()
            .any(|e| e.code == "target_geometry_void_filled"),
        "Expected `target_geometry_void_filled` error, got errors: {:?}",
        res.report.errors
    );
    let precision = res.report.metrics.geometry_precision.as_f64();
    assert!(
        precision < 0.5,
        "Expected geometry_precision < 0.5 for solid brick filling bolt holes, got {:.3}",
        precision
    );
}

/// OOD 8: Declarative machine safety limits:
/// (a) extruding inside `bambu_a1_mini().exclusion_zones` (front-left cutter corner `[-85, -85]`),
/// (b) `retract_distance = 8.0` on a direct-drive extruder,
/// (c) `nozzle_temp = 450.0` exceeding thermal ceiling.
#[test]
fn test_ood_machine_exclusion_zone_and_extruder_limits() {
    let opts = CompileOptions::default();

    // (a) Exclusion zone violation in front-left cutter corner [-85, -85] of Bambu A1 mini
    let a1_mini = MachineProfile::bambu_a1_mini();
    assert!(
        !a1_mini.exclusion_zones.is_empty(),
        "bambu_a1_mini() must declare exclusion_zones"
    );
    let excl_prog = Program::new(
        vec![IRNode::Extrude(ExtrudePath::new(
            vec![[-85.0, -85.0, 0.2], [-80.0, -85.0, 0.2]],
            Role::OuterWall,
            ProcessRecipe::default(),
            Provenance::new("cutter_corner_extrude", Some(0)),
            false,
        ))],
        a1_mini,
    );
    let excl_compiled = compile_program(&excl_prog, &opts);
    let excl_report = verify_program(&excl_prog, Some(&excl_compiled), None);
    assert!(
        !excl_report.ok,
        "Extruding inside exclusion zone must fail verification"
    );
    assert!(
        excl_report
            .errors
            .iter()
            .any(|e| e.code == "exclusion_zone_violation"),
        "Expected `exclusion_zone_violation` error, got errors: {:?}",
        excl_report.errors
    );

    // (b) Unsafe retraction distance (8.0 mm) on direct-drive machine
    let direct_drive = MachineProfile::bambu_p1s();
    let bad_retract_recipe = ProcessRecipe {
        retract_distance: 8.0,
        ..ProcessRecipe::default()
    };
    let retract_prog = Program::new(
        vec![
            IRNode::Extrude(ExtrudePath::new(
                vec![[0.0, 0.0, 0.2], [10.0, 0.0, 0.2]],
                Role::OuterWall,
                bad_retract_recipe.clone(),
                Provenance::new("island_a", Some(0)),
                false,
            )),
            IRNode::Extrude(ExtrudePath::new(
                vec![[25.0, 0.0, 0.2], [35.0, 0.0, 0.2]],
                Role::OuterWall,
                bad_retract_recipe,
                Provenance::new("island_b", Some(0)),
                false,
            )),
        ],
        direct_drive.clone(),
    );
    let retract_compiled = compile_program(&retract_prog, &opts);
    let retract_report = verify_program(&retract_prog, Some(&retract_compiled), None);
    assert!(
        !retract_report.ok,
        "8.0 mm retraction on direct-drive extruder must fail verification"
    );
    assert!(
        retract_report
            .errors
            .iter()
            .any(|e| e.code == "unsafe_retraction_distance"),
        "Expected `unsafe_retraction_distance` error, got errors: {:?}",
        retract_report.errors
    );

    // (c) Unsafe nozzle temperature (450.0 C)
    let bad_temp_recipe = ProcessRecipe {
        nozzle_temp: 450.0,
        ..ProcessRecipe::default()
    };
    let temp_prog = Program::new(
        vec![IRNode::Extrude(ExtrudePath::new(
            vec![[0.0, 0.0, 0.2], [15.0, 0.0, 0.2]],
            Role::OuterWall,
            bad_temp_recipe,
            Provenance::new("overheat_path", Some(0)),
            false,
        ))],
        direct_drive,
    );
    let temp_compiled = compile_program(&temp_prog, &opts);
    let temp_report = verify_program(&temp_prog, Some(&temp_compiled), None);
    assert!(
        !temp_report.ok,
        "nozzle_temp = 450.0 C must fail verification"
    );
    assert!(
        temp_report
            .errors
            .iter()
            .any(|e| e.code == "unsafe_temperature"),
        "Expected `unsafe_temperature` error, got errors: {:?}",
        temp_report.errors
    );
}

/// OOD 9: Raw `MacroEvent` safety audit:
/// - Unbalanced relative mode (`G91\nG0 Z5` without `G90`) triggers `macro_modal_hazard`.
/// - Mid-print homing (`G28`) triggers `macro_mesh_wipe_hazard`.
#[test]
fn test_ood_raw_macro_safety_audit() {
    let machine = MachineProfile::bambu_p1s();
    let opts = CompileOptions::default();

    let base_path = |layer: usize, z: f64| {
        IRNode::Extrude(ExtrudePath::new(
            vec![[-10.0, 0.0, z], [10.0, 0.0, z]],
            Role::OuterWall,
            ProcessRecipe::default(),
            Provenance::new("part_wall", Some(layer)),
            false,
        ))
    };

    // (a) Unbalanced relative mode macro
    let modal_prog = Program::new(
        vec![
            base_path(0, 0.2),
            IRNode::Macro(MacroEvent {
                gcode: "G91\nG0 Z5".into(),
                comment: "unbalanced relative Z lift".into(),
                provenance: Provenance::new("bad_modal_macro", Some(0)),
            }),
            base_path(1, 0.4),
        ],
        machine.clone(),
    );
    let modal_compiled = compile_program(&modal_prog, &opts);
    let modal_report = verify_program(&modal_prog, Some(&modal_compiled), None);
    assert!(
        !modal_report.ok,
        "Unbalanced G91 macro must fail verification"
    );
    assert!(
        modal_report
            .errors
            .iter()
            .any(|e| e.code == "macro_modal_hazard"),
        "Expected `macro_modal_hazard` error, got errors: {:?}",
        modal_report.errors
    );

    // (b) Mid-print G28 homing macro
    let home_prog = Program::new(
        vec![
            base_path(0, 0.2),
            IRNode::Macro(MacroEvent {
                gcode: "G28".into(),
                comment: "mid-print home".into(),
                provenance: Provenance::new("bad_g28_macro", Some(0)),
            }),
            base_path(1, 0.4),
        ],
        machine,
    );
    let home_compiled = compile_program(&home_prog, &opts);
    let home_report = verify_program(&home_prog, Some(&home_compiled), None);
    let has_mesh_wipe = home_report
        .errors
        .iter()
        .chain(home_report.warnings.iter())
        .any(|i| i.code == "macro_mesh_wipe_hazard");
    assert!(
        has_mesh_wipe,
        "Expected `macro_mesh_wipe_hazard` on mid-print G28; errors={:?}, warnings={:?}",
        home_report.errors,
        home_report.warnings
    );
}

/// OOD 10: Safe `ToolChangeEvent` must park at `machine.purge_position` before purging
/// (never purging directly over the printed part) and pass verification cleanly.
#[test]
fn test_ood_safe_toolchange_parks_at_purge_zone() {
    let machine = MachineProfile::bambu_p1s();
    let [purge_x, purge_y] = machine.purge_position.as_xy();
    let lh = 0.20;
    let lw = 0.44;
    let part_rect = rect_xy(-10.0, 10.0, -10.0, 10.0);

    let mut nodes = Vec::new();
    for k in 0..2 {
        let z = (k + 1) as f64 * lh;
        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 50.0 }),
            wipe_distance: 1.5,
            z_hop: 0.4,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            nozzle_temp: 215.0,
            ..ProcessRecipe::default()
        };
        let pts: Vec<Vec3> = part_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("part_t0", Some(k)),
            true,
        )));
    }

    nodes.push(IRNode::ToolChange(ToolChangeEvent {
        tool_index: 1,
        purge_length_mm: 15.0,
        new_nozzle_temp: Some(225.0),
        provenance: Provenance::new("safe_toolchange_t1", Some(2)),
    }));

    for k in 2..4 {
        let z = (k + 1) as f64 * lh;
        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(45.0),
            wipe_distance: 1.5,
            z_hop: 0.4,
            fan_speed: 100.0,
            nozzle_temp: 225.0,
            ..ProcessRecipe::default()
        };
        let pts: Vec<Vec3> = part_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe,
            Provenance::new("part_t1", Some(k)),
            true,
        )));
    }

    let program = Program::new(nodes, machine);
    let opts = CompileOptions::default();
    let compiled = compile_program(&program, &opts);
    let report = verify_program(&program, Some(&compiled), None);

    assert!(
        report.ok,
        "Safe toolchange program should pass verification:\n{}",
        report.summary()
    );
    assert!(
        report.metrics.has_tool_changes,
        "Expected has_tool_changes == true"
    );

    // Track nozzle XY through compiled G-code up to the toolchange purge extrusion
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut saw_purge = false;
    for line in &compiled.lines {
        let trimmed = line.trim();
        if trimmed.starts_with("G0") || trimmed.starts_with("G1") {
            if let Some(x) = parse_gcode_axis(trimmed, 'X') {
                cur_x = Some(x);
            }
            if let Some(y) = parse_gcode_axis(trimmed, 'Y') {
                cur_y = Some(y);
            }
            if trimmed.contains("toolchange purge") {
                saw_purge = true;
                let px = cur_x.expect("Nozzle X position must be established before purge");
                let py = cur_y.expect("Nozzle Y position must be established before purge");
                let gcode_purge = [purge_x + program.machine.origin[0], purge_y + program.machine.origin[1]];
                assert!(
                    dist2([px, py], gcode_purge) < 1.0,
                    "Toolchange purge must happen at machine.purge_position ({:.2}, {:.2}), got ({:.2}, {:.2})",
                    gcode_purge[0],
                    gcode_purge[1],
                    px,
                    py
                );
                assert!(
                    !(px.abs() <= 10.0 && py.abs() <= 10.0),
                    "Toolchange must NEVER purge directly over the printed part (pos=({:.2}, {:.2}))",
                    px,
                    py
                );
            }
        }
    }
    assert!(saw_purge, "Expected toolchange purge move in compiled G-code");
}
