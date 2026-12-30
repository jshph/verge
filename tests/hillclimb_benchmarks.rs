use std::collections::HashMap;
use std::f64::consts::PI;
use std::time::Instant;

use pathcraft::compiler::{CompileOptions, compile_program};
use pathcraft::env::{TaskSpec, ToolpathEnv, suggested_knobs_for_defect};
use pathcraft::geometry::{fill_polygon, offset_polygon, polyhole_xy, rect_xy};
use pathcraft::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, TargetGeometry,
    Vec3, dist2,
};
use pathcraft::machine::MachineProfile;
use pathcraft::optimizers::generate_nonplanar_stress_bracket;

fn make_weights(entries: &[(&str, f64)]) -> HashMap<String, f64> {
    entries.iter().map(|&(k, v)| (k.to_string(), v)).collect()
}

#[inline]
fn normalize3(v: Vec3) -> Vec3 {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-12 {
        [v[0] / len, v[1] / len, v[2] / len]
    } else {
        [1.0, 0.0, 0.0]
    }
}

#[test]
fn test_universal_gcode_innovations() {
    // 1. Nophead Polyhole: inscribed apothem equals target_radius exactly
    let r_target = 3.0;
    let hole = polyhole_xy(10.0, -5.0, r_target);
    assert_eq!(hole.len(), 13, "r=3.0 -> n=12 sides -> 13 closed points");
    let expected_r_outer = r_target / (PI / 12.0).cos();
    for p in &hole {
        let r = dist2(*p, [10.0, -5.0]);
        assert!((r - expected_r_outer).abs() < 1e-9);
    }
    for w in hole.windows(2) {
        let mid = [0.5 * (w[0][0] + w[1][0]), 0.5 * (w[0][1] + w[1][1])];
        let apothem = dist2(mid, [10.0, -5.0]);
        assert!(
            (apothem - r_target).abs() < 1e-9,
            "inscribed radius {apothem} != {r_target}"
        );
    }

    // 2. Sloped Z-Hop + SAFC + Per-Role Accel/SCV Throttling
    let mut r_wall = ProcessRecipe::default();
    r_wall.accel = None;
    r_wall.z_hop = 0.6;
    r_wall.retract_distance = 0.8;

    let mut r_infill = ProcessRecipe::default();
    r_infill.accel = None;

    let wall_node = IRNode::Extrude(ExtrudePath::new(
        vec![[0.0, 0.0, 0.2], [10.0, 0.0, 0.2]],
        Role::OuterWall,
        r_wall,
        Provenance::new("outer", Some(0)),
        false,
    ));
    let short_infill = IRNode::Extrude(ExtrudePath::new(
        vec![[30.0, 0.0, 0.2], [32.0, 0.0, 0.2]],
        Role::Infill,
        r_infill,
        Provenance::new("short_infill", Some(0)),
        false,
    ));

    // Klipper (Voron 2.4): SET_VELOCITY_LIMIT ACCEL=2800 SQUARE_CORNER_VELOCITY=3.0
    let prog_klipper = Program::new(
        vec![wall_node.clone(), short_infill.clone()],
        MachineProfile::voron_24_klipper(),
    );
    let mut opts_safc = CompileOptions::default();
    opts_safc.enable_cooling_pass = false;
    let comp_safc = compile_program(&prog_klipper, &opts_safc);

    let mut opts_no_safc = opts_safc.clone();
    opts_no_safc.enable_safc = false;
    let comp_no_safc = compile_program(&prog_klipper, &opts_no_safc);

    assert!(
        comp_safc.stats.sloped_z_hops >= 1,
        "expected sloped Z-hop on 20 mm travel with z_hop=0.6"
    );
    assert!(
        comp_safc.stats.safc_adjusted_segments >= 1,
        "expected SAFC adjustment on 2.0 mm infill segment"
    );
    assert_eq!(comp_no_safc.stats.safc_adjusted_segments, 0);
    assert!(
        comp_safc.stats.total_extrusion_mm < comp_no_safc.stats.total_extrusion_mm,
        "SAFC must reduce extrusion on short infill spans"
    );
    assert!(
        comp_safc
            .gcode
            .contains("SET_VELOCITY_LIMIT ACCEL=2800 SQUARE_CORNER_VELOCITY=3.0"),
        "expected Klipper per-role accel & SCV throttling"
    );

    // Bed-slinger (Bambu A1 mini): 10000 * 0.35 * 0.75 = 2625
    let prog_slinger = Program::new(
        vec![wall_node, short_infill],
        MachineProfile::bambu_a1_mini(),
    );
    let comp_slinger = compile_program(&prog_slinger, &opts_safc);
    assert!(
        comp_slinger.gcode.contains("M204 S2625"),
        "expected bed-slinger 0.75x outer-wall accel throttling (M204 S2625)"
    );

    // 3. Expanded defect -> IR knob attribution
    let seam_knobs = suggested_knobs_for_defect("seam_blob");
    assert!(seam_knobs.iter().any(|k| k == "wipe_distance"));
    assert!(seam_knobs.iter().any(|k| k == "scarf_seam_length"));
    assert!(seam_knobs.iter().any(|k| k == "retract_distance"));

    let bridge_knobs = suggested_knobs_for_defect("bridge_sag");
    assert!(bridge_knobs.iter().any(|k| k == "fan_speed"));
    assert!(bridge_knobs.iter().any(|k| k == "fan_lead_time"));
    assert!(bridge_knobs.iter().any(|k| k == "print_speed"));

    assert!(suggested_knobs_for_defect("ringing").iter().any(|k| k == "accel"));
    assert!(suggested_knobs_for_defect("ghosting").iter().any(|k| k == "accel"));
    assert!(suggested_knobs_for_defect("overhang").iter().any(|k| k == "fan_speed"));
}

#[test]
fn test_hillclimb_nonplanar_bracket_params() {
    let mut machine = MachineProfile::bambu_p1s();
    // Structural filament volumetric flow ceiling so 120 mm/s on thick curved beads exceeds flow.
    machine.max_volumetric_flow = 10.5;

    let length = 64.0;
    let half_l = length * 0.5;
    let width = 22.0;
    let height = 3.6;
    let hole_radius = 3.2;
    let lh = 0.24;

    // Sample target points across the Demo 1 bracket footprint (excluding the ±22 mm bolt holes).
    let mut target_points = Vec::new();
    for &z in &[0.4, 1.8, 3.4] {
        let mut x = -30.0;
        while x <= 30.0 + 1e-6 {
            let mut y = -9.0;
            while y <= 9.0 + 1e-6 {
                let d_left = dist2([x, y], [-22.0, 0.0]);
                let d_right = dist2([x, y], [22.0, 0.0]);
                if d_left > hole_radius + 1.0 && d_right > hole_radius + 1.0 {
                    target_points.push([x, y, z]);
                }
                y += 6.0;
            }
            x += 6.0;
        }
    }

    let spec = TaskSpec {
        name: "hillclimb_nonplanar_bracket".into(),
        description: "Optimize [nonplanar_amp, print_speed, wipe_distance] on Demo 1 bracket".into(),
        weights: make_weights(&[
            ("safety", 0.20),
            ("printability", 0.20),
            ("stress_alignment", 0.35),
            ("stringing", 0.15),
            ("geometry_fidelity", 0.10),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-32.0, -11.0, 0.2],
            bbox_max: [32.0, 11.0, height + 1.6],
            min_extrude_length_mm: 2000.0,
            target_points,
            forbidden_points: vec![],
            coverage_radius_mm: 3.5,
            required_features: vec![
                "bracket_outer_wall".into(),
                "bracket_inner_wall".into(),
                "bracket_infill".into(),
            ],
        }),
        stress_field: None,
    };

    let env = ToolpathEnv::new(spec);
    let builder = |params: &[f64]| -> Program {
        let nonplanar_amp = params[0];
        let print_speed = params[1];
        let wipe_distance = params[2];

        let mut prog = generate_nonplanar_stress_bracket(
            &machine,
            length,
            width,
            height,
            hole_radius,
            lh,
            nonplanar_amp,
            true,
            true,
        );

        // Apply candidate process knobs and evaluate against the bracket's fixed 3D principal stress field.
        for node in &mut prog.nodes {
            if let IRNode::Extrude(path) = node {
                let is_layer_0 = path.provenance.layer_index == Some(0);
                path.recipe.print_speed = SegmentValue::Scalar(if is_layer_0 {
                    print_speed.min(35.0)
                } else {
                    print_speed
                });
                path.recipe.wipe_distance = wipe_distance;

                if path.stress_direction.is_some() && path.points.len() >= 2 {
                    let fixed_stress: Vec<Vec3> = path
                        .points
                        .windows(2)
                        .map(|w| {
                            let xm = 0.5 * (w[0][0] + w[1][0]);
                            let zm = 0.5 * (w[0][2] + w[1][2]);
                            let z_norm = (zm / height).clamp(0.0, 1.0);
                            let u = (xm / half_l).clamp(-1.0, 1.0);
                            let arch_slope = -0.5 * (PI / half_l) * (PI * u).sin();
                            normalize3([1.0, 0.0, 4.0 * z_norm * arch_slope])
                        })
                        .collect();
                    path.stress_direction = Some(fixed_stress);
                }
            }
        }
        prog
    };

    let init_params = vec![0.2, 120.0, 0.0];
    let opts = CompileOptions::default();
    let init_res = env.evaluate(&builder(&init_params), &opts);

    let t0 = Instant::now();
    let (best_params, best_res) = env.hillclimb(
        init_params.clone(),
        &[(0.0, 2.0), (20.0, 140.0), (0.0, 4.0)],
        &[0.6, 40.0, 1.5],
        6,
        builder,
    );
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    println!(
        "\n[Hillclimb 1: Non-Planar Bracket] {:.1} ms | reward {:.2} -> {:.2} | params {:?} -> [{:.2}, {:.1}, {:.2}] | collisions={} | stress_align={:?}",
        elapsed_ms,
        init_res.reward,
        best_res.reward,
        init_params,
        best_params[0],
        best_params[1],
        best_params[2],
        best_res.report.metrics.collision_count,
        best_res.report.metrics.stress_alignment
    );

    assert!(
        best_res.reward > init_res.reward + 10.0,
        "hillclimb must substantially improve reward ({:.2} -> {:.2})",
        init_res.reward,
        best_res.reward
    );
    assert!(
        best_res.report.ok,
        "hillclimbed bracket must be physically valid: {}",
        best_res.report.summary()
    );
    assert_eq!(
        best_res.report.metrics.collision_count, 0,
        "must not trigger shroud or tip collisions"
    );
    assert!(best_res.report.ok, "{}", best_res.report.summary());
    assert!(
        elapsed_ms < 5000.0,
        "hillclimb took {:.1} ms (>= 5000 ms limit)",
        elapsed_ms
    );
}

#[test]
fn test_hillclimb_support_free_bridge_params() {
    let mut machine = MachineProfile::bambu_p1s();
    // Cooling-limited volumetric flow cap so 110 mm/s bridging exceeds flow.
    machine.max_volumetric_flow = 7.5;

    let lh = 0.20;
    let lw = 0.42;

    let spec = TaskSpec {
        name: "hillclimb_support_free_bridge".into(),
        description: "Optimize [bridge_speed, fan_speed, wipe_distance] on a bridged structure".into(),
        weights: make_weights(&[
            ("safety", 0.20),
            ("printability", 0.45),
            ("stringing", 0.25),
            ("thermal", 0.10),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: None,
        stress_field: None,
    };

    let env = ToolpathEnv::new(spec);
    let builder = |params: &[f64]| -> Program {
        let bridge_speed = params[0];
        let fan_speed = params[1];
        let wipe_distance = params[2];

        let mut nodes = Vec::new();
        let pier_specs = [("pier_left", -20.0, -12.0), ("pier_right", 12.0, 20.0)];
        let pier_layers = 8usize;

        for k in 0..pier_layers {
            let z = (k + 1) as f64 * lh;
            let anchor_recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 44.0 }),
                travel_speed: 200.0,
                fan_speed: if k == 0 { 0.0 } else { 100.0 },
                wipe_distance,
                z_hop: 0.3,
                ..ProcessRecipe::default()
            };

            for &(feat_id, xmin, xmax) in &pier_specs {
                let base_rect = rect_xy(xmin, xmax, -7.0, 7.0);
                for w_idx in 0..4 {
                    let inset = -(0.5 + w_idx as f64) * lw;
                    for poly in offset_polygon(&base_rect, inset, 2.0) {
                        if poly.len() < 3 {
                            continue;
                        }
                        let pts: Vec<Vec3> = poly.iter().map(|p| [p[0], p[1], z]).collect();
                        nodes.push(IRNode::Extrude(ExtrudePath::new(
                            pts,
                            Role::Anchor,
                            anchor_recipe.clone(),
                            Provenance::new(feat_id, Some(k)),
                            true,
                        )));
                    }
                }
            }
        }

        // 24 mm clear bridge span at z = 1.8 mm (33 strands * 28 mm = 924 mm -> layer time > 6 s even at 110 mm/s)
        let bridge_z = (pier_layers + 1) as f64 * lh;
        let bridge_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(bridge_speed),
            travel_speed: 200.0,
            fan_speed,
            fan_lead_time: 1.2,
            flow_ratio: 0.94,
            wipe_distance,
            z_hop: 0.3,
            ..ProcessRecipe::default()
        };
        let mut y = -6.72;
        while y <= 6.72 + 1e-6 {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[-14.0, y, bridge_z], [14.0, y, bridge_z]],
                Role::Bridge,
                bridge_recipe.clone(),
                Provenance::new("bridge_span", Some(pier_layers)),
                false,
            )));
            y += lw;
        }

        // Visible outer-wall caps on both piers at z = 2.0 mm (creates visible cross-travel)
        let cap_z = (pier_layers + 2) as f64 * lh;
        let cap_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(40.0),
            travel_speed: 200.0,
            fan_speed: 100.0,
            wipe_distance,
            z_hop: 0.3,
            ..ProcessRecipe::default()
        };
        for &(feat_id, xmin, xmax) in &pier_specs {
            let cap_rect = rect_xy(xmin + 0.5 * lw, xmax - 0.5 * lw, -6.5, 6.5);
            let pts: Vec<Vec3> = cap_rect.iter().map(|p| [p[0], p[1], cap_z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                cap_recipe.clone(),
                Provenance::new(feat_id, Some(pier_layers + 1)),
                true,
            )));
        }

        Program::new(nodes, machine.clone())
    };

    let init_params = vec![110.0, 20.0, 0.0];
    let opts = CompileOptions::default();
    let init_res = env.evaluate(&builder(&init_params), &opts);

    let t0 = Instant::now();
    let (best_params, best_res) = env.hillclimb(
        init_params.clone(),
        &[(15.0, 120.0), (0.0, 100.0), (0.0, 4.0)],
        &[45.0, 80.0, 1.5],
        6,
        builder,
    );
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    println!(
        "[Hillclimb 2: Support-Free Bridge] {:.1} ms | reward {:.2} -> {:.2} | params {:?} -> [{:.1}, {:.1}, {:.2}] | unwiped {} -> {}",
        elapsed_ms,
        init_res.reward,
        best_res.reward,
        init_params,
        best_params[0],
        best_params[1],
        best_params[2],
        init_res.report.metrics.unwiped_visible_travels,
        best_res.report.metrics.unwiped_visible_travels
    );

    assert!(
        best_res.reward > init_res.reward,
        "hillclimb must strictly improve reward ({:.2} -> {:.2})",
        init_res.reward,
        best_res.reward
    );
    assert!(
        best_params[0] < 110.0,
        "expected slower bridge speed (< 110 mm/s), got {:.1}",
        best_params[0]
    );
    assert!(
        best_params[1] >= 80.0,
        "expected high bridge fan (>= 80%), got {:.1}",
        best_params[1]
    );
    assert!(
        best_params[2] > 0.0,
        "expected wiping enabled (> 0 mm), got {:.2}",
        best_params[2]
    );
    assert!(best_res.report.ok, "{}", best_res.report.summary());
    assert!(
        !best_res
            .report
            .warnings
            .iter()
            .any(|w| w.code == "bridge_low_fan"),
        "bridge_low_fan warnings should be eliminated"
    );
}

#[test]
fn test_hillclimb_ood_heatsink_process_params() {
    let mut machine = MachineProfile::bambu_p1s();
    // Realistic hotend volumetric ceiling so 140 mm/s on 0.22 mm fins exceeds volumetric flow,
    // with min_layer_time below fin layer time so Pass 1 cooling doesn't mask the bad initial speed.
    machine.max_volumetric_flow = 9.5;
    machine.min_layer_time = 1.5;

    let lh = 0.22;
    let lw = 0.42;

    let spec = TaskSpec {
        name: "hillclimb_ood_heatsink".into(),
        description: "Optimize [print_speed, wipe_distance, retract_distance, scarf_seam_length] on a novel 5-fin heatsink".into(),
        weights: make_weights(&[
            ("safety", 0.20),
            ("printability", 0.35),
            ("stringing", 0.35),
            ("thermal", 0.10),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: None,
        stress_field: None,
    };

    let env = ToolpathEnv::new(spec);
    let builder = |params: &[f64]| -> Program {
        let print_speed = params[0];
        let wipe_distance = params[1];
        let retract_distance = params[2];
        let scarf_seam_length = params[3];

        let mut nodes = Vec::new();
        let base_rect = rect_xy(-24.0, 24.0, -14.0, 14.0);
        let infill_segs = fill_polygon(&base_rect, &[], lw * 2.5, 0.0, true);

        // 1. Solid rectangular heatsink base (layers 0..2)
        for k in 0..2 {
            let z = (k + 1) as f64 * lh;
            let base_recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(40.0),
                fan_speed: if k == 0 { 0.0 } else { 100.0 },
                retract_distance,
                wipe_distance,
                scarf_seam_length,
                z_hop: 0.4,
                ..ProcessRecipe::default()
            };
            let pts: Vec<Vec3> = base_rect.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                base_recipe.clone(),
                Provenance::new("heatsink_base", Some(k)),
                true,
            )));
            for seg in &infill_segs {
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                    Role::Infill,
                    base_recipe.clone(),
                    Provenance::new("heatsink_base_infill", Some(k)),
                    false,
                )));
            }
        }

        // 2. Five parallel thin vertical cooling fins (layers 2..11) — OOD geometry with heavy fin-to-fin travel
        let fin_centers_x = [-16.0, -8.0, 0.0, 8.0, 16.0];
        let fin_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(print_speed),
            travel_speed: 200.0,
            retract_distance,
            wipe_distance,
            scarf_seam_length,
            z_hop: 0.4,
            fan_speed: 100.0,
            ..ProcessRecipe::default()
        };

        for k in 2..11 {
            let z = (k + 1) as f64 * lh;
            for (f_idx, &xc) in fin_centers_x.iter().enumerate() {
                let fin_poly = rect_xy(xc - 1.2, xc + 1.2, -12.0, 12.0);
                let pts: Vec<Vec3> = fin_poly.iter().map(|p| [p[0], p[1], z]).collect();
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    pts,
                    Role::OuterWall,
                    fin_recipe.clone(),
                    Provenance::new(format!("heatsink_fin_{f_idx}"), Some(k)),
                    true,
                )));
            }
        }

        Program::new(nodes, machine.clone())
    };

    let init_params = vec![140.0, 0.0, 0.0, 0.0];
    let opts = CompileOptions::default();
    let init_res = env.evaluate(&builder(&init_params), &opts);

    let t0 = Instant::now();
    let (best_params, best_res) = env.hillclimb(
        init_params.clone(),
        &[(25.0, 150.0), (0.0, 4.0), (0.0, 2.0), (0.0, 8.0)],
        &[50.0, 2.0, 0.8, 3.0],
        5,
        builder,
    );
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    println!(
        "[Hillclimb 3: OOD 5-Fin Heatsink] {:.1} ms | reward {:.2} -> {:.2} | params {:?} -> [{:.1}, {:.2}, {:.2}, {:.2}] | unwiped {} -> {}",
        elapsed_ms,
        init_res.reward,
        best_res.reward,
        init_params,
        best_params[0],
        best_params[1],
        best_params[2],
        best_params[3],
        init_res.report.metrics.unwiped_visible_travels,
        best_res.report.metrics.unwiped_visible_travels
    );

    assert!(
        best_res.reward > init_res.reward,
        "hillclimb must strictly improve reward ({:.2} -> {:.2})",
        init_res.reward,
        best_res.reward
    );
    assert!(
        init_res.report.metrics.unwiped_visible_travels > 10,
        "initial terrible params should exhibit heavy visible stringing"
    );
    assert_eq!(
        best_res.report.metrics.unwiped_visible_travels, 0,
        "hillclimb must eliminate visible unwiped stringing travels"
    );
    assert!(
        best_params[0] < 140.0,
        "expected print_speed to drop from 140 mm/s, got {:.1}",
        best_params[0]
    );
    assert!(
        best_params[1] > 0.0,
        "expected wipe_distance > 0, got {:.2}",
        best_params[1]
    );
    assert!(best_res.report.ok, "{}", best_res.report.summary());
    assert!(
        !best_res
            .report
            .warnings
            .iter()
            .any(|w| w.code == "volumetric_flow_exceeded"),
        "volumetric flow warning should be eliminated"
    );
}
