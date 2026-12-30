use std::fs;
use std::process::Command;

use verge::compiler::compile_program;
use verge::geometry::rect_xy;
use verge::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, TravelMove, Vec3,
};
use verge::machine::MachineProfile;
use verge::patch::{
    DefectKind, PatchSpec, RegionSelector, patch_program, point_to_segment_dist3,
    recommended_compile_options,
};
use verge::verifier::verify_program;

fn closed_rect_path(
    xmin: f64,
    xmax: f64,
    ymin: f64,
    ymax: f64,
    z: f64,
    role: Role,
    recipe: ProcessRecipe,
    feature_id: &str,
    layer: usize,
) -> IRNode {
    let pts: Vec<Vec3> = rect_xy(xmin, xmax, ymin, ymax)
        .into_iter()
        .map(|[x, y]| [x, y, z])
        .collect();
    IRNode::Extrude(ExtrudePath::new(
        pts,
        role,
        recipe,
        Provenance::new(feature_id, Some(layer)),
        true,
    ))
}

/// Builds a two-tower printable program (left tower near x=-30, right tower near x=+30)
/// with multiple layers so spatial selectors can isolate one tower or one Z band cleanly.
fn build_two_tower_program(machine: MachineProfile) -> Program {
    let mut nodes = Vec::new();
    let n_layers = 6;
    for layer in 0..n_layers {
        let z = 0.2 + layer as f64 * 0.2;
        let mut base_recipe = ProcessRecipe::for_material(&machine.material);
        base_recipe.print_speed = SegmentValue::Scalar(80.0);
        base_recipe.fan_speed = if layer == 0 { 0.0 } else { 50.0 };
        base_recipe.wipe_distance = 0.0;
        base_recipe.z_hop = 0.0;
        base_recipe.scarf_seam_length = 0.0;
        base_recipe.fan_lead_time = 0.0;

        // Left tower: [-40..-20, -10..10]
        nodes.push(closed_rect_path(
            -40.0,
            -20.0,
            -10.0,
            10.0,
            z,
            Role::OuterWall,
            base_recipe.clone(),
            "left_tower",
            layer,
        ));
        // Right tower: [20..40, -10..10]
        nodes.push(closed_rect_path(
            20.0,
            40.0,
            -10.0,
            10.0,
            z,
            Role::OuterWall,
            base_recipe,
            "right_tower",
            layer,
        ));
    }
    Program::new(nodes, machine)
}

#[test]
fn test_at_point_overhang_patches_only_local_region_and_verifies() {
    let machine = MachineProfile::bambu_a1_mini();
    let prog = build_two_tower_program(machine);

    // Target a point on the upper left tower around (-30, 0, 1.0) with radius 15mm.
    // Right tower is at x=[20..40], distance > 50mm, so it must stay completely untouched.
    let selector = RegionSelector::AtPoint {
        xyz: [-30.0, 0.0, 1.0],
        radius_mm: 15.0,
    };
    let spec = PatchSpec::for_defect(DefectKind::Overhang);

    let (patched, report) = patch_program(&prog, &selector, &spec);

    assert!(report.matched_extrude_nodes > 0);
    assert_eq!(report.matched_features, vec!["left_tower".to_string()]);
    assert!(report.z_range_affected.is_some());
    assert!(report.actions_applied.iter().any(|a| a.contains("fix=overhang")));

    // Verify distant nodes (right_tower) are 100% untouched.
    for (orig, after) in prog.nodes.iter().zip(patched.nodes.iter()) {
        if let (IRNode::Extrude(a), IRNode::Extrude(b)) = (orig, after) {
            if a.provenance.feature_id == "right_tower" {
                assert_eq!(a.recipe, b.recipe, "distant right_tower must be untouched");
            }
        }
    }

    // Verify matched left_tower upper nodes slowed safely and enabled fan look-ahead.
    let mut saw_patched_left = false;
    for node in &patched.nodes {
        if let IRNode::Extrude(p) = node {
            if p.provenance.feature_id == "left_tower" && p.provenance.layer_index == Some(4) {
                saw_patched_left = true;
                let spd = p.recipe.print_speed.mean();
                assert!(
                    spd < 80.0 && spd >= prog.machine.min_print_speed,
                    "expected slowed speed within safe bounds, got {spd}"
                );
                assert!(
                    p.recipe.fan_lead_time > 0.0,
                    "expected fan look-ahead lead time to be enabled"
                );
                assert!((p.recipe.fan_speed - 100.0).abs() < 1e-6);
            }
        }
    }
    assert!(saw_patched_left);

    let compile_opts = recommended_compile_options(&spec);
    assert!(compile_opts.enable_fan_lookahead);
    assert!(!compile_opts.enable_island_ordering);
    assert!(!compile_opts.enable_cooling_pass);

    let compiled = compile_program(&patched, &compile_opts);
    assert!(
        compiled.stats.fan_preramps > 0,
        "expected fan pre-ramps to be injected before overhang region"
    );

    let ver = verify_program(&patched, Some(&compiled), None);
    assert!(
        ver.ok,
        "patched overhang program must verify cleanly: {}",
        ver.summary()
    );
}

#[test]
fn test_z_band_stringing_adds_wipes_zhop_and_reduces_unwiped_visible_travels() {
    let machine = MachineProfile::bambu_a1_mini();
    let mut prog = build_two_tower_program(machine.clone());

    // Also include explicit unwiped TravelMoves (as produced by lift_gcode) between towers.
    let mut nodes_with_travels = Vec::new();
    for pair in prog.nodes.chunks(2) {
        nodes_with_travels.push(pair[0].clone());
        if let (IRNode::Extrude(a), IRNode::Extrude(b)) = (&pair[0], &pair[1]) {
            nodes_with_travels.push(IRNode::Travel(TravelMove {
                points: vec![a.end(), b.start()],
                role: Role::Travel,
                speed: 180.0,
                retract: false,
                retract_distance: 0.0,
                retract_speed: 35.0,
                unretract_speed: 30.0,
                unretract_extra: 0.0,
                wipe_points: None,
                wipe_while_retracting: false,
                provenance: a.provenance.clone(),
            }));
        }
        nodes_with_travels.push(pair[1].clone());
    }
    prog.nodes = nodes_with_travels;

    let before_compiled = compile_program(&prog, &recommended_compile_options(&PatchSpec::default()));
    let before_ver = verify_program(&prog, Some(&before_compiled), None);
    assert!(
        before_ver.metrics.unwiped_visible_travels > 0,
        "baseline should have unwiped visible travels"
    );

    let selector = RegionSelector::ZBand {
        z_min: 0.5,
        z_max: 1.3,
    };
    let spec = PatchSpec::for_defect(DefectKind::Stringing);

    let (patched, report) = patch_program(&prog, &selector, &spec);
    assert!(report.matched_extrude_nodes > 0);
    assert!(report.matched_travel_nodes > 0);

    // Check that matched travels gained wipe_points and Z-hop waypoints.
    let wiped_travels_with_hop = patched
        .nodes
        .iter()
        .filter(|n| match n {
            IRNode::Travel(t) => {
                t.wipe_points.is_some() && t.retract && t.points.len() >= 4
            }
            _ => false,
        })
        .count();
    assert!(
        wiped_travels_with_hop > 0,
        "expected stringing patch to add wipes and sloped Z-hop to travels in Z band"
    );

    let compile_opts = recommended_compile_options(&spec);
    assert!(compile_opts.enable_wipe);
    let after_compiled = compile_program(&patched, &compile_opts);
    let after_ver = verify_program(&patched, Some(&after_compiled), None);

    assert!(
        after_ver.metrics.unwiped_visible_travels < before_ver.metrics.unwiped_visible_travels,
        "expected unwiped_visible_travels to decrease ({} -> {})",
        before_ver.metrics.unwiped_visible_travels,
        after_ver.metrics.unwiped_visible_travels
    );
    assert!(
        after_ver.ok,
        "patched stringing program must verify cleanly: {}",
        after_ver.summary()
    );
}

#[test]
fn test_feature_id_seam_adds_scarf_seam_on_closed_outer_walls() {
    let machine = MachineProfile::bambu_a1_mini();
    let prog = build_two_tower_program(machine);

    // Case-insensitive FeatureId match
    let selector = RegionSelector::FeatureId("RIGHT_TOWER".into());
    let spec = PatchSpec::for_defect(DefectKind::Seam);

    let (patched, report) = patch_program(&prog, &selector, &spec);
    assert_eq!(report.matched_extrude_nodes, 6);
    assert_eq!(report.matched_features, vec!["right_tower".to_string()]);

    for node in &patched.nodes {
        if let IRNode::Extrude(p) = node {
            if p.provenance.feature_id == "right_tower" {
                assert!(
                    p.recipe.scarf_seam_length > 0.0,
                    "right_tower closed outer walls should have scarf_seam_length > 0"
                );
            } else {
                assert_eq!(
                    p.recipe.scarf_seam_length, 0.0,
                    "left_tower must remain untouched"
                );
            }
        }
    }

    let compile_opts = recommended_compile_options(&spec);
    assert!(compile_opts.enable_scarf_seam);
    let compiled = compile_program(&patched, &compile_opts);
    assert_eq!(compiled.stats.scarf_seams, 6);

    let ver = verify_program(&patched, Some(&compiled), None);
    assert!(
        ver.ok,
        "patched seam program must verify cleanly: {}",
        ver.summary()
    );
}

#[test]
fn test_weak_layer_respects_max_nozzle_temp_clamp() {
    let mut machine = MachineProfile::bambu_a1_mini();
    machine.extruder.max_nozzle_temp = 260.0;
    let mut prog = build_two_tower_program(machine);

    // Set initial nozzle temp close to ceiling (256 C); WeakLayer adds +10 C -> must clamp to 260 C.
    for node in &mut prog.nodes {
        if let IRNode::Extrude(p) = node {
            p.recipe.nozzle_temp = 256.0;
        }
    }

    let selector = RegionSelector::ZBand {
        z_min: 0.55,
        z_max: 0.85,
    };
    let spec = PatchSpec::for_defect(DefectKind::WeakLayer);

    let (patched, report) = patch_program(&prog, &selector, &spec);
    assert!(report.matched_extrude_nodes > 0);

    for node in &patched.nodes {
        if let IRNode::Extrude(p) = node {
            assert!(
                p.recipe.nozzle_temp <= prog.machine.extruder.max_nozzle_temp + 1e-9,
                "nozzle_temp {} exceeded max_nozzle_temp {}",
                p.recipe.nozzle_temp,
                prog.machine.extruder.max_nozzle_temp
            );
            if p.points[0][2] >= 0.55 && p.points[0][2] <= 0.85 {
                assert!(
                    (p.recipe.nozzle_temp - 260.0).abs() < 1e-6,
                    "expected clamped nozzle_temp 260.0, got {}",
                    p.recipe.nozzle_temp
                );
            } else {
                assert!((p.recipe.nozzle_temp - 256.0).abs() < 1e-6);
            }
        }
    }

    let compiled = compile_program(&patched, &recommended_compile_options(&spec));
    let ver = verify_program(&patched, Some(&compiled), None);
    assert!(
        ver.ok,
        "clamped weak-layer program must verify cleanly: {}",
        ver.summary()
    );
}

#[test]
fn test_defect_kind_aliases_and_point_to_segment_distance() {
    assert_eq!("overhang_curl".parse::<DefectKind>().unwrap(), DefectKind::Overhang);
    assert_eq!("z_seam".parse::<DefectKind>().unwrap(), DefectKind::Seam);
    assert_eq!("bridge_sag".parse::<DefectKind>().unwrap(), DefectKind::Bridge);
    assert_eq!("ghosting".parse::<DefectKind>().unwrap(), DefectKind::Ringing);
    assert_eq!("weak-layer".parse::<DefectKind>().unwrap(), DefectKind::WeakLayer);
    assert_eq!("delamination".parse::<DefectKind>().unwrap(), DefectKind::WeakLayer);
    assert_eq!(
        "under-extrusion".parse::<DefectKind>().unwrap(),
        DefectKind::UnderExtrusion
    );
    assert_eq!(
        "over_extrusion".parse::<DefectKind>().unwrap(),
        DefectKind::OverExtrusion
    );
    assert!("not_a_real_defect".parse::<DefectKind>().is_err());

    // Exact 3D point-to-segment distance check: midpoint projection vs endpoint clamp.
    let d_mid = point_to_segment_dist3([5.0, 3.0, 4.0], [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
    assert!((d_mid - 5.0).abs() < 1e-9);
    let d_end = point_to_segment_dist3([13.0, 4.0, 0.0], [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
    assert!((d_end - 5.0).abs() < 1e-9);
}

#[test]
fn test_cli_verge_patch_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_verge");
    let machine = MachineProfile::bambu_a1_mini();
    let prog = build_two_tower_program(machine);
    let compiled = compile_program(&prog, &recommended_compile_options(&PatchSpec::default()));

    let tmp_dir = std::env::temp_dir().join(format!(
        "verge_patch_cli_test_{}",
        std::process::id()
    ));
    let _ = fs::create_dir_all(&tmp_dir);
    let in_gcode = tmp_dir.join("input.gcode");
    let out_gcode = tmp_dir.join("patched.gcode");
    let out_json_gcode = tmp_dir.join("patched_json.gcode");

    fs::write(&in_gcode, &compiled.gcode).expect("write temp input gcode");

    // 1. Valid `--at ... --fix overhang -o ...`
    let out1 = Command::new(bin)
        .args([
            "patch",
            in_gcode.to_str().unwrap(),
            "--machine",
            "a1-mini",
            "--at",
            "-30,0,1.0",
            "--radius",
            "15",
            "--fix",
            "overhang",
            "-o",
            out_gcode.to_str().unwrap(),
        ])
        .output()
        .expect("run verge patch");
    assert!(
        out1.status.success(),
        "verge patch --at --fix overhang failed: stdout={} stderr={}",
        String::from_utf8_lossy(&out1.stdout),
        String::from_utf8_lossy(&out1.stderr)
    );
    let stdout1 = String::from_utf8_lossy(&out1.stdout);
    assert!(stdout1.contains("Verge Patch:"));
    assert!(stdout1.contains("PASS"));
    assert!(out_gcode.is_file());

    // 2. Valid `--z-band ... --fix stringing --json`
    let out2 = Command::new(bin)
        .args([
            "patch",
            in_gcode.to_str().unwrap(),
            "--machine",
            "a1-mini",
            "--z-band",
            "0.4..1.2",
            "--fix",
            "stringing",
            "--json",
            "-o",
            out_json_gcode.to_str().unwrap(),
        ])
        .output()
        .expect("run verge patch --json");
    assert!(
        out2.status.success(),
        "verge patch --json failed: stdout={} stderr={}",
        String::from_utf8_lossy(&out2.stdout),
        String::from_utf8_lossy(&out2.stderr)
    );
    let json_val: serde_json::Value =
        serde_json::from_slice(&out2.stdout).expect("stdout must be valid JSON");
    assert_eq!(json_val["ok"], serde_json::Value::Bool(true));
    assert!(
        json_val["plates"][0]["patch_report"]["matched_nodes"]
            .as_u64()
            .unwrap_or(0)
            > 0
    );

    // 3. Bad args: missing selector -> non-zero exit
    let bad1 = Command::new(bin)
        .args([
            "patch",
            in_gcode.to_str().unwrap(),
            "--fix",
            "overhang",
        ])
        .output()
        .expect("run verge patch missing selector");
    assert!(!bad1.status.success(), "missing selector should fail");

    // 4. Bad args: missing fix/override -> non-zero exit
    let bad2 = Command::new(bin)
        .args([
            "patch",
            in_gcode.to_str().unwrap(),
            "--z-band",
            "0.2..1.0",
        ])
        .output()
        .expect("run verge patch missing action");
    assert!(!bad2.status.success(), "missing action should fail");

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_zero_match_selector_empty_actions_and_no_inplace_overwrite() {
    let machine = MachineProfile::bambu_a1_mini();
    let prog = build_two_tower_program(machine);

    let selector = RegionSelector::AtPoint {
        xyz: [500.0, 500.0, 500.0],
        radius_mm: 5.0,
    };
    let spec = PatchSpec::for_defect(DefectKind::Overhang);
    let (_patched, report) = patch_program(&prog, &selector, &spec);
    assert_eq!(report.matched_nodes, 0);
    assert!(
        report.actions_applied.is_empty(),
        "0-match patch must not report actions_applied: {:?}",
        report.actions_applied
    );

    // CLI in-place 0-match must leave input bytes completely untouched.
    let bin = env!("CARGO_BIN_EXE_verge");
    let compiled = compile_program(&prog, &recommended_compile_options(&PatchSpec::default()));
    let tmp_dir = std::env::temp_dir().join(format!(
        "verge_patch_zero_match_test_{}",
        std::process::id()
    ));
    let _ = fs::create_dir_all(&tmp_dir);
    let in_gcode = tmp_dir.join("untouched.gcode");
    let original_bytes = format!("{}\n; sentinel-original-file\n", compiled.gcode);
    fs::write(&in_gcode, &original_bytes).expect("write temp input");

    let out = Command::new(bin)
        .args([
            "patch",
            in_gcode.to_str().unwrap(),
            "--machine",
            "a1-mini",
            "--z-band",
            "90.0..100.0",
            "--fix",
            "overhang",
            "--json",
        ])
        .output()
        .expect("run verge patch 0-match in-place");
    assert!(
        out.status.success(),
        "0-match in-place should exit 0: stderr={}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        stderr.contains("matched 0 nodes; input left unmodified"),
        "expected 0-match warning on stderr, got: {stderr}"
    );
    let json_val: serde_json::Value =
        serde_json::from_slice(&out.stdout).expect("stdout must still be valid JSON");
    assert_eq!(json_val["plates"][0]["patch_report"]["matched_nodes"], 0);
    assert_eq!(
        fs::read_to_string(&in_gcode).expect("read back input"),
        original_bytes,
        "input file must not be overwritten in-place when 0 nodes matched"
    );

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_nan_and_negative_radius_selectors_match_nothing() {
    let machine = MachineProfile::bambu_a1_mini();
    let prog = build_two_tower_program(machine);
    let spec = PatchSpec::for_defect(DefectKind::Overhang);

    let bad_selectors = vec![
        RegionSelector::AtPoint {
            xyz: [-30.0, 0.0, 0.6],
            radius_mm: -5.0,
        },
        RegionSelector::AtPoint {
            xyz: [f64::NAN, 0.0, 0.6],
            radius_mm: 20.0,
        },
        RegionSelector::AtPoint {
            xyz: [-30.0, 0.0, 0.6],
            radius_mm: f64::NAN,
        },
        RegionSelector::ZBand {
            z_min: f64::NAN,
            z_max: 2.0,
        },
        RegionSelector::Box3D {
            min: [-50.0, -50.0, f64::NAN],
            max: [50.0, 50.0, 50.0],
        },
    ];

    for sel in &bad_selectors {
        let (_patched, report) = patch_program(&prog, sel, &spec);
        assert_eq!(report.matched_nodes, 0, "selector {:?} must match 0 nodes", sel);
        assert!(report.actions_applied.is_empty());
    }
}

#[test]
fn test_layer_zero_fan_always_clamped_even_with_explicit_fan_override() {
    let machine = MachineProfile::bambu_a1_mini();
    assert_eq!(machine.material.layer0_fan_speed_pct, 0.0);
    let prog = build_two_tower_program(machine);

    let selector = RegionSelector::ZBand {
        z_min: 0.0,
        z_max: 1.5,
    };
    let spec = PatchSpec::default().with_fan_speed(100.0);

    let (patched, report) = patch_program(&prog, &selector, &spec);
    assert!(report.matched_extrude_nodes > 0);

    let mut checked_l0 = false;
    let mut checked_upper = false;
    for node in &patched.nodes {
        if let IRNode::Extrude(p) = node {
            if p.provenance.layer_index == Some(0) {
                checked_l0 = true;
                assert_eq!(
                    p.recipe.fan_speed, 0.0,
                    "layer 0 fan must stay clamped to layer0_fan_speed_pct even with explicit --fan 100"
                );
            } else {
                checked_upper = true;
                assert!((p.recipe.fan_speed - 100.0).abs() < 1e-6);
            }
        }
    }
    assert!(checked_l0 && checked_upper);
}

#[test]
fn test_box3d_matches_traversing_segment_with_endpoints_outside() {
    let machine = MachineProfile::bambu_a1_mini();
    let mut recipe = ProcessRecipe::for_material(&machine.material);
    recipe.print_speed = SegmentValue::Scalar(100.0);

    // Single straight segment from x=-20 to x=+20 at y=0, z=0.6.
    // Both endpoints are outside the box [-5..5, -5..5, 0.4..0.8], but the segment traverses it.
    let seg_node = IRNode::Extrude(ExtrudePath::new(
        vec![[-20.0, 0.0, 0.6], [20.0, 0.0, 0.6]],
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("traversing_seg", Some(2)),
        false,
    ));
    // Parallel segment at y=30 that misses the box completely.
    let miss_node = IRNode::Extrude(ExtrudePath::new(
        vec![[-20.0, 30.0, 0.6], [20.0, 30.0, 0.6]],
        Role::OuterWall,
        recipe,
        Provenance::new("missed_seg", Some(2)),
        false,
    ));

    let prog = Program::new(vec![seg_node, miss_node], machine);
    let selector = RegionSelector::Box3D {
        min: [-5.0, -5.0, 0.4],
        max: [5.0, 5.0, 0.8],
    };
    let spec = PatchSpec::default().with_speed_scale(0.5);

    let (patched, report) = patch_program(&prog, &selector, &spec);
    assert_eq!(report.matched_extrude_nodes, 1);
    assert_eq!(report.matched_features, vec!["traversing_seg".to_string()]);

    if let IRNode::Extrude(p) = &patched.nodes[0] {
        assert!((p.recipe.print_speed.mean() - 50.0).abs() < 1e-6);
    }
    if let IRNode::Extrude(p) = &patched.nodes[1] {
        assert!((p.recipe.print_speed.mean() - 100.0).abs() < 1e-6);
    }
}
