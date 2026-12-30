//! Cross-literature benchmark suite validating concave polygon splitting,
//! Connected Fermat Spirals (Zhao et al. SIGGRAPH 2016), 5-axis tool-normal
//! kinematics, declarative JSON machine profiles, functional contracts
//! (airtight pneumatics & DefeXtiles), and NIST-inspired thermal weld hillclimbing.

use std::f64::consts::PI;
use std::time::Instant;

use pathcraft::compiler::{CompileOptions, compile_program};
use pathcraft::env::{TaskSpec, ToolpathEnv};
use pathcraft::geometry::{circle_xy, offset_polygon, polygon_signed_area};
use pathcraft::ir::{
    ExtrudePath, FunctionalContract, IRNode, ProcessRecipe, Program, Provenance, Role,
    SegmentValue, TargetGeometry, Vec2, Vec3,
};
use pathcraft::machine::{MachineProfile, MaterialProfile};
use pathcraft::optimizers::generate_fermat_spiral_fill;
use pathcraft::verifier::verify_program;

#[test]
fn test_concave_dumbbell_offset_splits_into_two_islands() {
    // Two 16x16 squares (x in [-20, -4] and [4, 20], y in [-8, 8])
    // joined by a thin 3 mm bridge (x in [-4, 4], y in [-1.5, 1.5]), CCW.
    let dumbbell: Vec<Vec2> = vec![
        [-20.0, -8.0],
        [-4.0, -8.0],
        [-4.0, -1.5],
        [4.0, -1.5],
        [4.0, -8.0],
        [20.0, -8.0],
        [20.0, 8.0],
        [4.0, 8.0],
        [4.0, 1.5],
        [-4.0, 1.5],
        [-4.0, 8.0],
        [-20.0, 8.0],
        [-20.0, -8.0],
    ];
    assert!(
        polygon_signed_area(&dumbbell) > 500.0,
        "input dumbbell must be valid CCW"
    );

    // Offsetting inward by -2.0 mm pinches off the 3 mm bridge (half-width 1.5 mm < 2.0 mm),
    // cleanly splitting into two ~12x12 CCW islands.
    let islands = offset_polygon(&dumbbell, -2.0, 2.0);
    assert_eq!(
        islands.len(),
        2,
        "expected concave dumbbell inward offset to split into 2 islands, got {}",
        islands.len()
    );

    let mut centroids_x = Vec::new();
    for (idx, island) in islands.iter().enumerate() {
        assert!(
            island.len() >= 4,
            "island {} has too few vertices ({})",
            idx,
            island.len()
        );
        let area = polygon_signed_area(island);
        assert!(
            area > 50.0,
            "island {} must have valid positive CCW area, got {:.2}",
            idx,
            area
        );
        let n = if island.first() == island.last() {
            island.len() - 1
        } else {
            island.len()
        };
        let cx = island[..n].iter().map(|p| p[0]).sum::<f64>() / n as f64;
        centroids_x.push(cx);
    }

    centroids_x.sort_by(|a, b| a.total_cmp(b));
    assert!(
        centroids_x[0] < -6.0 && centroids_x[1] > 6.0,
        "expected two distinct left/right islands separated across the pinched bridge, got centroids {:?}",
        centroids_x
    );
}

#[test]
fn test_connected_fermat_spiral_zero_travel_disk() {
    let machine = MachineProfile::bambu_a1_mini();
    let radius = 14.0;
    let spacing = 0.42;
    let lh = 0.20;
    let n_layers = 4usize;

    let mut all_pts: Vec<Vec3> = Vec::new();
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        let mut layer_pts = generate_fermat_spiral_fill(0.0, 0.0, radius, spacing, z);
        assert!(
            layer_pts.len() >= 20,
            "Fermat spiral layer {} should have dense smooth points",
            k
        );

        let r_start = layer_pts[0][0].hypot(layer_pts[0][1]);
        let r_end = layer_pts.last().unwrap()[0].hypot(layer_pts.last().unwrap()[1]);
        assert!(
            (r_start - radius).abs() < 1e-6 && (r_end - radius).abs() < 1e-6,
            "Fermat spiral entry ({:.3}) and exit ({:.3}) must lie on outer boundary r={:.3}",
            r_start,
            r_end,
            radius
        );

        // Reverse alternating layers so each layer begins at the exact XY where the previous ended.
        if k % 2 == 1 {
            layer_pts.reverse();
        }
        all_pts.extend(layer_pts);
    }

    let recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(spacing),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(60.0),
        travel_speed: 200.0,
        fan_speed: 100.0,
        ..ProcessRecipe::default()
    };

    let path = ExtrudePath::new(
        all_pts,
        Role::Infill,
        recipe,
        Provenance::new("fermat_disk", Some(0)).with_tag("connected_fermat_spiral"),
        false,
    );
    let prog = Program::new(vec![IRNode::Extrude(path)], machine);

    // Sample target points across the 4-layer solid disk.
    let mut target_points = Vec::new();
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        target_points.push([0.0, 0.0, z]);
        for &r in &[3.5, 7.0, 10.5, 13.2] {
            let n_ang = 12usize;
            for a in 0..n_ang {
                let theta = 2.0 * PI * (a as f64) / (n_ang as f64);
                target_points.push([r * theta.cos(), r * theta.sin(), z]);
            }
        }
    }
    let target = TargetGeometry {
        bbox_min: [-radius, -radius, lh],
        bbox_max: [radius, radius, n_layers as f64 * lh],
        min_extrude_length_mm: 500.0,
        target_points,
        coverage_radius_mm: 1.0,
        required_features: vec!["fermat_disk".into()],
        forbidden_points: Vec::new(),
    };

    let compiled = compile_program(&prog, &CompileOptions::default());
    let report = verify_program(&prog, Some(&compiled), Some(&target));

    assert!(
        report.ok,
        "Connected Fermat Spiral disk should pass verification:\n{}",
        report.summary()
    );
    assert_eq!(
        report.metrics.travel_count, 0,
        "Connected Fermat Spiral disk must have zero travel moves"
    );
    let cov = report.metrics.geometry_coverage.unwrap_or(0.0);
    assert!(
        cov >= 0.90,
        "expected high geometry_coverage >= 0.90 for CFS disk, got {:.3}",
        cov
    );
}

#[test]
fn test_5axis_tool_normals_validation_and_rejection() {
    let n_pts = 25usize;
    let tilt_rad = 25.0_f64.to_radians();
    let tilted_normal: Vec3 = [tilt_rad.sin(), 0.0, tilt_rad.cos()];

    let mut pts: Vec<Vec3> = Vec::with_capacity(n_pts);
    let mut normals: Vec<Vec3> = Vec::with_capacity(n_pts);
    for i in 0..n_pts {
        let u = i as f64 / (n_pts - 1) as f64;
        let x = -15.0 + 30.0 * u;
        let y = 4.0 * (PI * u).sin();
        pts.push([x, y, 0.20]);
        normals.push(tilted_normal);
    }

    let recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(0.42),
        layer_height: SegmentValue::Scalar(0.20),
        print_speed: SegmentValue::Scalar(45.0),
        ..ProcessRecipe::default()
    };

    let curved_path = ExtrudePath::new(
        pts,
        Role::OuterWall,
        recipe,
        Provenance::new("tilted_5axis_curve", Some(0)).with_tag("5axis_normal_test"),
        false,
    )
    .with_normals(normals);

    // 1. 3-axis Bambu A1 mini must reject 25° tool tilt.
    let prog_3axis = Program::new(
        vec![IRNode::Extrude(curved_path.clone())],
        MachineProfile::bambu_a1_mini(),
    );
    let comp_3axis = compile_program(&prog_3axis, &CompileOptions::default());
    let rep_3axis = verify_program(&prog_3axis, Some(&comp_3axis), None);
    assert!(
        !rep_3axis.ok,
        "3-axis machine must reject 25-degree tool normals"
    );
    assert!(
        rep_3axis
            .errors
            .iter()
            .any(|e| e.code == "tool_tilt_exceeds_machine_limit"),
        "expected tool_tilt_exceeds_machine_limit error on 3-axis machine, got: {:?}",
        rep_3axis
            .errors
            .iter()
            .map(|e| e.code.as_str())
            .collect::<Vec<_>>()
    );

    // 2. 5-axis Voron 2.4 (45° max tilt) must accept 25° tool tilt.
    let prog_5axis = Program::new(
        vec![IRNode::Extrude(curved_path)],
        MachineProfile::voron_24_klipper().with_5axis(45.0),
    );
    let comp_5axis = compile_program(&prog_5axis, &CompileOptions::default());
    let rep_5axis = verify_program(&prog_5axis, Some(&comp_5axis), None);
    assert!(
        rep_5axis.ok,
        "5-axis machine (45 deg limit) should pass 25 deg tool normals:\n{}",
        rep_5axis.summary()
    );
}

#[test]
fn test_declarative_machine_json_roundtrip() {
    let orig = MachineProfile::bambu_p1s().with_material(MaterialProfile::petg());
    let json = orig
        .to_json_pretty()
        .expect("serialize MachineProfile to pretty JSON");
    let loaded =
        MachineProfile::from_json_str(&json).expect("deserialize MachineProfile from JSON");

    assert_eq!(loaded.name, orig.name);
    assert_eq!(loaded.exclusion_zones.len(), orig.exclusion_zones.len());
    assert!(
        !loaded.exclusion_zones.is_empty(),
        "Bambu P1S should have exclusion zones"
    );
    for (a, b) in loaded
        .exclusion_zones
        .iter()
        .zip(orig.exclusion_zones.iter())
    {
        assert_eq!(a.name, b.name);
        assert_eq!(a.polygon_xy, b.polygon_xy);
    }
    assert_eq!(loaded.park_position, orig.park_position);
    assert_eq!(loaded.purge_position, orig.purge_position);
    assert!(
        (loaded.material.t_glass_c - 80.0).abs() < 1e-6,
        "expected PETG t_glass_c == 80.0, got {}",
        loaded.material.t_glass_c
    );
    assert_eq!(loaded.material.t_glass_c, orig.material.t_glass_c);
    assert_eq!(loaded.max_jerk, orig.max_jerk);
}

#[test]
fn test_literature_airtight_pneumatic_and_defextiles() {
    let machine = MachineProfile::bambu_p1s();
    let lh = 0.20;

    // Part A: Airtight soft-pneumatic chamber wall (scarfed vs un-scarfed)
    let build_pneumatic = |scarf_len: f64| -> Program {
        let mut nodes = Vec::new();
        let ring = circle_xy(0.0, 0.0, 12.0, 48);
        for k in 0..4 {
            let z = (k + 1) as f64 * lh;
            let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
            let recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(0.45),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(35.0),
                scarf_seam_length: scarf_len,
                fan_speed: if k == 0 { 0.0 } else { 80.0 },
                ..ProcessRecipe::default()
            };
            nodes.push(IRNode::Extrude(
                ExtrudePath::new(
                    pts,
                    Role::OuterWall,
                    recipe,
                    Provenance::new("pneumatic_chamber_wall", Some(k)),
                    true,
                )
                .with_contract(FunctionalContract::Airtight),
            ));
        }
        Program::new(nodes, machine.clone())
    };

    let scarfed = build_pneumatic(4.0);
    let scarfed_comp = compile_program(&scarfed, &CompileOptions::default());
    let scarfed_rep = verify_program(&scarfed, Some(&scarfed_comp), None);
    assert!(
        scarfed_rep.ok,
        "scarfed airtight chamber must pass:\n{}",
        scarfed_rep.summary()
    );
    assert_eq!(
        scarfed_rep.metrics.contract_violations, 0,
        "scarfed airtight chamber must have 0 contract violations"
    );

    let unscarfed = build_pneumatic(0.0);
    let unscarfed_comp = compile_program(&unscarfed, &CompileOptions::default());
    let unscarfed_rep = verify_program(&unscarfed, Some(&unscarfed_comp), None);
    assert!(
        !unscarfed_rep.ok,
        "un-scarfed airtight chamber must fail verification"
    );
    assert!(
        unscarfed_rep.metrics.contract_violations > 0,
        "un-scarfed airtight chamber must report contract violations"
    );
    assert!(
        unscarfed_rep
            .errors
            .iter()
            .any(|e| e.code == "airtight_seam_breach"),
        "expected airtight_seam_breach error for un-scarfed chamber"
    );

    // Part B: DefeXtiles quasi-woven cylinder with intentional under-extrusion
    let mut defex_nodes = Vec::new();
    let ring = circle_xy(0.0, 0.0, 10.0, 48);
    for k in 0..5 {
        let z = (k + 1) as f64 * lh;
        let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
        let recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(0.22),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(45.0),
            flow_ratio: 0.38,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            ..ProcessRecipe::default()
        };
        defex_nodes.push(IRNode::Extrude(
            ExtrudePath::new(
                pts,
                Role::OuterWall,
                recipe,
                Provenance::new("defextiles_weave", Some(k)).with_tag("defextiles"),
                true,
            )
            .with_contract(FunctionalContract::IntentionalUnderExtrusion {
                min_flow_ratio: 0.30,
            }),
        ));
    }
    let defex_prog = Program::new(defex_nodes, machine);
    let defex_comp = compile_program(&defex_prog, &CompileOptions::default());
    let defex_rep = verify_program(&defex_prog, Some(&defex_comp), None);
    assert!(
        defex_rep.ok,
        "DefeXtiles cylinder with IntentionalUnderExtrusion contract must pass:\n{}",
        defex_rep.summary()
    );
    assert!(
        !defex_rep
            .warnings
            .iter()
            .any(|w| w.code == "unsafe_extrusion_geometry"),
        "DefeXtiles cylinder must have 0 unsafe_extrusion_geometry warnings"
    );
}

#[test]
fn test_hillclimb_nist_thermal_weld_petg_tower() {
    let mut machine = MachineProfile::bambu_p1s().with_material(MaterialProfile::petg());
    // Allow fast layers so the molten/too-fast starting point genuinely exhibits thermal slump
    // and hillclimbing discovers a slower/cooler PETG recipe with high interlayer weld strength.
    machine.min_layer_time = 1.0;

    let lh = 0.20;
    let lw = 0.42;
    let outer_ring = circle_xy(0.0, 0.0, 8.0, 32);
    let inner_ring = circle_xy(0.0, 0.0, 8.0 - lw, 32);

    let builder = |params: &[f64]| -> Program {
        let print_speed = params[0];
        let nozzle_temp = params[1];
        let mut nodes = Vec::new();
        for k in 0..10 {
            let z = (k + 1) as f64 * lh;
            let recipe = ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(print_speed),
                nozzle_temp,
                bed_temp: 80.0,
                fan_speed: if k == 0 { 0.0 } else { 50.0 },
                ..ProcessRecipe::default()
            };
            let outer_pts: Vec<Vec3> = outer_ring.iter().map(|p| [p[0], p[1], z]).collect();
            let inner_pts: Vec<Vec3> = inner_ring.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                outer_pts,
                Role::OuterWall,
                recipe.clone(),
                Provenance::new("petg_tower_outer", Some(k)),
                true,
            )));
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                inner_pts,
                Role::InnerWall,
                recipe,
                Provenance::new("petg_tower_inner", Some(k)),
                true,
            )));
        }
        Program::new(nodes, machine.clone())
    };

    let env = ToolpathEnv::new(TaskSpec::new("petg_nist_thermal_weld_tower"));
    let init_params = vec![140.0, 255.0];
    let baseline = env.evaluate(&builder(&init_params), &CompileOptions::default());

    let t0 = Instant::now();
    let (opt_params, opt_res) = env.hillclimb(
        init_params,
        &[(12.0, 160.0), (220.0, 265.0)],
        &[40.0, 15.0],
        8,
        builder,
    );
    let elapsed_ms = t0.elapsed().as_millis();

    let base_weld = baseline.report.metrics.mean_weld_strength.unwrap_or(0.0);
    let opt_weld = opt_res.report.metrics.mean_weld_strength.unwrap_or(0.0);

    assert!(
        opt_weld > base_weld,
        "hillclimb should improve PETG mean_weld_strength: baseline={:.3} -> opt={:.3} (params={:?})",
        base_weld,
        opt_weld,
        opt_params
    );
    assert!(
        opt_res.reward > baseline.reward,
        "hillclimb should improve overall reward: baseline={:.2} -> opt={:.2} (params={:?})",
        baseline.reward,
        opt_res.reward,
        opt_params
    );
    assert!(
        elapsed_ms < 5000,
        "hillclimb on PETG tower should complete quickly in milliseconds, took {} ms",
        elapsed_ms
    );
}
