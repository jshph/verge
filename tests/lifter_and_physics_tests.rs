use std::fs;
use std::path::Path;

use verge::compiler::{CompileOptions, compile_program};
use verge::geometry::circle_xy;
use verge::ir::{
    ExtrudePath, FunctionalContract, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue,
};
use verge::lifter::lift_gcode;
use verge::machine::MachineProfile;
use verge::verifier::{audit_raw_gcode, verify_program};

fn program_extrude_bounds(prog: &Program) -> ([f64; 3], [f64; 3], usize) {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut count = 0usize;
    for node in &prog.nodes {
        if let IRNode::Extrude(path) = node {
            count += 1;
            for pt in &path.points {
                for axis in 0..3 {
                    bmin[axis] = bmin[axis].min(pt[axis]);
                    bmax[axis] = bmax[axis].max(pt[axis]);
                }
            }
        }
    }
    (bmin, bmax, count)
}

#[test]
fn test_lifter_roundtrip_verge_gcode() {
    let machine = MachineProfile::bambu_a1_mini();
    let mut recipe = ProcessRecipe::default();
    recipe.print_speed = SegmentValue::Scalar(35.0);
    recipe.line_width = SegmentValue::Scalar(0.42);
    recipe.layer_height = SegmentValue::Scalar(0.20);
    recipe.scarf_seam_length = 0.0;

    let mut nodes = Vec::new();
    for layer in 0..4 {
        let z = 0.20 * (layer as f64 + 1.0);
        let ring: Vec<[f64; 3]> = circle_xy(0.0, 0.0, 15.0, 36)
            .into_iter()
            .map(|p| [p[0], p[1], z])
            .collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            ring,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new(format!("wall_L{layer}"), Some(layer)),
            true,
        )));
    }

    let orig = Program::new(nodes, machine.clone());
    let mut opts = CompileOptions::default();
    opts.enable_cooling_pass = false;
    let compiled = compile_program(&orig, &opts);

    let (lifted, stats) = lift_gcode(&compiled.gcode, machine);
    let report = verify_program(&lifted, None, None);

    assert!(
        report.ok,
        "Lifted roundtrip G-code should verify cleanly:\n{}",
        report.summary()
    );
    assert!(
        stats.extrude_paths >= 4,
        "Expected at least 4 lifted extrude paths, got {}",
        stats.extrude_paths
    );

    let (orig_min, orig_max, orig_cnt) = program_extrude_bounds(&orig);
    let (lift_min, lift_max, lift_cnt) = program_extrude_bounds(&lifted);
    assert_eq!(
        lift_cnt, orig_cnt,
        "Lifted extrude path count ({lift_cnt}) should match original ({orig_cnt})"
    );
    for axis in 0..3 {
        assert!(
            (orig_min[axis] - lift_min[axis]).abs() < 0.5,
            "Axis {axis} min mismatch: orig={} vs lifted={}",
            orig_min[axis],
            lift_min[axis]
        );
        assert!(
            (orig_max[axis] - lift_max[axis]).abs() < 0.5,
            "Axis {axis} max mismatch: orig={} vs lifted={}",
            orig_max[axis],
            lift_max[axis]
        );
    }
}

#[test]
fn test_lifter_real_gcoordinator_golden_gcode() {
    let golden_path = Path::new(
        "/home/dev/.bb/plugins/environment-personal-workspace/host-data/workspaces/thr_8s862padie/gcoordinator/tests/golden/plate_with_hole.gcode",
    );
    if !golden_path.exists() {
        return;
    }

    let text = fs::read_to_string(golden_path).expect("failed to read golden gcode");
    let (prog, stats) = lift_gcode(&text, MachineProfile::bambu_a1_mini());
    assert!(
        stats.extrude_paths > 0,
        "Golden G-code should lift into >0 extrude paths"
    );

    let report = verify_program(&prog, None, None);
    assert!(
        report.metrics.extrude_length_mm > 0.0,
        "Verified golden G-code should have positive extrude length"
    );
}

#[test]
fn test_lifter_catches_raw_gcode_modal_and_mesh_hazards() {
    let machine = MachineProfile::bambu_a1_mini();

    // Case 1: Unbalanced G91 (relative positioning left open)
    let raw_modal_hazard = "\
G90
M83
G1 X90.0 Y90.0 Z0.2 F3000
G1 X110.0 Y90.0 E1.2 F1800
G91
G1 Z1.0 F600
";
    let (prog_modal, _) = lift_gcode(raw_modal_hazard, machine.clone());
    let rep_modal = verify_program(&prog_modal, None, None);
    assert!(!rep_modal.ok, "Unbalanced G91 should fail verification");
    assert!(
        rep_modal.errors.iter().any(|e| e.code == "macro_modal_hazard"),
        "Expected macro_modal_hazard error, got: {:?}",
        rep_modal.errors
    );

    // Case 2: Mid-print G28 homing without bed mesh restore (M420 / BED_MESH_PROFILE)
    let raw_mesh_hazard = "\
G90
M83
G1 X90.0 Y90.0 Z0.2 F3000
G1 X110.0 Y90.0 E1.2 F1800
G28
G1 X110.0 Y100.0 Z0.4 E1.2 F1800
";
    let (prog_mesh, _) = lift_gcode(raw_mesh_hazard, machine);
    let rep_mesh = verify_program(&prog_mesh, None, None);
    assert!(!rep_mesh.ok, "Mid-print G28 without mesh restore should fail verification");
    assert!(
        rep_mesh
            .errors
            .iter()
            .any(|e| e.code == "macro_mesh_wipe_hazard"),
        "Expected macro_mesh_wipe_hazard error, got: {:?}",
        rep_mesh.errors
    );
}

#[test]
fn test_nist_thermal_weld_slump_vs_cold_weld() {
    let mut no_cool = CompileOptions::default();
    no_cool.enable_cooling_pass = false;

    // 1. Tiny 3 mm diameter spire printed fast -> thermal slump risk
    {
        let machine = MachineProfile::bambu_a1_mini();
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(120.0);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);

        let mut nodes = Vec::new();
        for layer in 0..10 {
            let z = 0.20 * (layer as f64 + 1.0);
            let ring: Vec<[f64; 3]> = circle_xy(0.0, 0.0, 1.5, 24)
                .into_iter()
                .map(|p| [p[0], p[1], z])
                .collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                ring,
                Role::OuterWall,
                recipe.clone(),
                Provenance::new(format!("spire_L{layer}"), Some(layer)),
                true,
            )));
        }
        let prog = Program::new(nodes, machine);
        let compiled = compile_program(&prog, &no_cool);
        let rep = verify_program(&prog, Some(&compiled), None);

        assert!(
            rep.metrics.thermal_slump_ratio > 0.25,
            "Expected thermal_slump_ratio > 0.25 for fast 3mm spire, got {}",
            rep.metrics.thermal_slump_ratio
        );
        assert!(
            rep.warnings.iter().any(|w| w.code == "thermal_slump_risk"),
            "Expected thermal_slump_risk warning, got: {:?}",
            rep.warnings
        );
    }

    // 2. Huge long-perimeter ring printed very slowly (10 mm/s, ~60s/layer) with thin bead
    // and full part + aux fan cooling in room-temp air -> quenched cold weld risk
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

        let mut nodes = Vec::new();
        for layer in 0..6 {
            let z = 0.14 * (layer as f64 + 1.0);
            // Radius 96 mm -> circumference ~603 mm @ 10 mm/s => ~60.3 s/layer
            let ring: Vec<[f64; 3]> = circle_xy(0.0, 0.0, 96.0, 96)
                .into_iter()
                .map(|p| [p[0], p[1], z])
                .collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                ring,
                Role::OuterWall,
                recipe.clone(),
                Provenance::new(format!("huge_ring_L{layer}"), Some(layer)),
                true,
            )));
        }
        let prog = Program::new(nodes, machine);
        let compiled = compile_program(&prog, &no_cool);
        let rep = verify_program(&prog, Some(&compiled), None);

        assert!(
            rep.metrics.cold_weld_ratio > 0.45,
            "Expected cold_weld_ratio > 0.45 for ~60s/layer ring, got {}",
            rep.metrics.cold_weld_ratio
        );
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.code == "cold_weld_delamination_risk"),
            "Expected cold_weld_delamination_risk warning, got: {:?}",
            rep.warnings
        );
    }

    // 3. Well-tuned 20 mm cylinder (~8s/layer) -> high mean weld strength, no slump or cold-weld warnings
    {
        let machine = MachineProfile::bambu_a1_mini();
        let mut recipe = ProcessRecipe::default();
        recipe.print_speed = SegmentValue::Scalar(15.5);
        recipe.line_width = SegmentValue::Scalar(0.42);
        recipe.layer_height = SegmentValue::Scalar(0.20);

        let mut nodes = Vec::new();
        for layer in 0..8 {
            let z = 0.20 * (layer as f64 + 1.0);
            // 20 mm diameter (r=10 mm) outer + inner wall => ~123 mm/layer @ 15.5 mm/s => ~8.0 s/layer
            for (r, role, tag) in [
                (10.0, Role::OuterWall, "outer"),
                (9.58, Role::InnerWall, "inner"),
            ] {
                let ring: Vec<[f64; 3]> = circle_xy(0.0, 0.0, r, 48)
                    .into_iter()
                    .map(|p| [p[0], p[1], z])
                    .collect();
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    ring,
                    role,
                    recipe.clone(),
                    Provenance::new(format!("cyl_{tag}_L{layer}"), Some(layer)),
                    true,
                )));
            }
        }
        let prog = Program::new(nodes, machine);
        let compiled = compile_program(&prog, &no_cool);
        let rep = verify_program(&prog, Some(&compiled), None);

        let mean_weld = rep
            .metrics
            .mean_weld_strength
            .expect("Expected Some(mean_weld_strength) for multi-layer cylinder");
        assert!(
            mean_weld > 0.85,
            "Expected mean_weld_strength > 0.85 for well-tuned 20mm cylinder, got {}",
            mean_weld
        );
        assert!(
            !rep.warnings.iter().any(|w| w.code == "thermal_slump_risk"),
            "Well-tuned cylinder should not trigger thermal_slump_risk: {:?}",
            rep.warnings
        );
        assert!(
            !rep.warnings
                .iter()
                .any(|w| w.code == "cold_weld_delamination_risk"),
            "Well-tuned cylinder should not trigger cold_weld_delamination_risk: {:?}",
            rep.warnings
        );
    }
}

#[test]
fn test_functional_contracts_airtight_conductive_defextiles() {
    let machine = MachineProfile::bambu_a1_mini();
    let mut no_cool = CompileOptions::default();
    no_cool.enable_cooling_pass = false;

    // 1. FunctionalContract::Airtight
    {
        let ring: Vec<[f64; 3]> = circle_xy(0.0, 0.0, 15.0, 36)
            .into_iter()
            .map(|p| [p[0], p[1], 0.2])
            .collect();

        // Un-scarfed closed loop must fail with airtight_seam_breach
        let mut r_unscarfed = ProcessRecipe::default();
        r_unscarfed.scarf_seam_length = 0.0;
        let bad_path = ExtrudePath::new(
            ring.clone(),
            Role::OuterWall,
            r_unscarfed,
            Provenance::new("vessel_wall", Some(0)),
            true,
        )
        .with_contract(FunctionalContract::Airtight);
        let prog_bad = Program::new(vec![IRNode::Extrude(bad_path)], machine.clone());
        let rep_bad = verify_program(&prog_bad, None, None);
        assert!(!rep_bad.ok, "Un-scarfed Airtight loop should fail");
        assert!(
            rep_bad
                .errors
                .iter()
                .any(|e| e.code == "airtight_seam_breach"),
            "Expected airtight_seam_breach, got: {:?}",
            rep_bad.errors
        );

        // Scarfed closed loop (scarf_seam_length = 6.0) must pass
        let mut r_scarfed = ProcessRecipe::default();
        r_scarfed.scarf_seam_length = 6.0;
        let good_path = ExtrudePath::new(
            ring,
            Role::OuterWall,
            r_scarfed,
            Provenance::new("vessel_wall", Some(0)),
            true,
        )
        .with_contract(FunctionalContract::Airtight);
        let prog_good = Program::new(vec![IRNode::Extrude(good_path)], machine.clone());
        let compiled_good = compile_program(&prog_good, &no_cool);
        let rep_good = verify_program(&prog_good, Some(&compiled_good), None);
        assert!(
            rep_good.ok,
            "Scarfed Airtight loop should pass:\n{}",
            rep_good.summary()
        );
    }

    // 2. FunctionalContract::ConductiveTrace
    {
        let recipe = ProcessRecipe::default();

        // 2 disconnected paths sharing feature_id = "trace_1" must fail with conductive_trace_break
        let seg_a = ExtrudePath::new(
            vec![[-20.0, 0.0, 0.2], [-5.0, 0.0, 0.2]],
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("trace_1", Some(0)),
            false,
        )
        .with_contract(FunctionalContract::ConductiveTrace);
        let seg_b = ExtrudePath::new(
            vec![[5.0, 0.0, 0.2], [20.0, 0.0, 0.2]],
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("trace_1", Some(0)),
            false,
        )
        .with_contract(FunctionalContract::ConductiveTrace);

        let prog_broken = Program::new(
            vec![IRNode::Extrude(seg_a), IRNode::Extrude(seg_b)],
            machine.clone(),
        );
        let rep_broken = verify_program(&prog_broken, None, None);
        assert!(!rep_broken.ok, "Disconnected ConductiveTrace should fail");
        assert!(
            rep_broken
                .errors
                .iter()
                .any(|e| e.code == "conductive_trace_break"),
            "Expected conductive_trace_break, got: {:?}",
            rep_broken.errors
        );

        // 1 continuous path passes ok == true
        let continuous = ExtrudePath::new(
            vec![[-20.0, 0.0, 0.2], [0.0, 0.0, 0.2], [20.0, 0.0, 0.2]],
            Role::OuterWall,
            recipe,
            Provenance::new("trace_1", Some(0)),
            false,
        )
        .with_contract(FunctionalContract::ConductiveTrace);
        let prog_ok = Program::new(vec![IRNode::Extrude(continuous)], machine.clone());
        let rep_ok = verify_program(&prog_ok, None, None);
        assert!(
            rep_ok.ok,
            "Continuous ConductiveTrace should pass:\n{}",
            rep_ok.summary()
        );
    }

    // 3. FunctionalContract::IntentionalUnderExtrusion (DefeXtiles)
    {
        let mut recipe = ProcessRecipe::default();
        recipe.flow_ratio = 0.40;
        recipe.line_width = SegmentValue::Scalar(0.20); // normally triggers unsafe_extrusion_geometry on 0.4 mm nozzle
        recipe.layer_height = SegmentValue::Scalar(0.20);

        let defextile_path = ExtrudePath::new(
            vec![[-15.0, 0.0, 0.2], [15.0, 0.0, 0.2]],
            Role::Texture,
            recipe,
            Provenance::new("defextile_mesh", Some(0)),
            false,
        )
        .with_contract(FunctionalContract::IntentionalUnderExtrusion {
            min_flow_ratio: 0.30,
        });

        let prog = Program::new(vec![IRNode::Extrude(defextile_path)], machine);
        let rep = verify_program(&prog, None, None);
        assert!(
            rep.ok,
            "DefeXtiles path with IntentionalUnderExtrusion contract should pass:\n{}",
            rep.summary()
        );
        assert!(
            !rep.warnings
                .iter()
                .any(|w| w.code == "unsafe_extrusion_geometry"),
            "IntentionalUnderExtrusion should suppress unsafe_extrusion_geometry false warning: {:?}",
            rep.warnings
        );
    }
}

#[test]
fn test_audit_m82_absolute_extrusion_gcode() {
    let machine = MachineProfile::bambu_a1_mini();

    // Valid Cura/Marlin-style G90 + M82 + G92 E0 G-code with safe retraction feedrate
    let valid_m82 = "\
G90
M82
G92 E0
G1 X90.0 Y90.0 Z0.2 F6000
G1 X110.0 Y90.0 E1.2000 F1800
G1 E0.4000 F2400
G0 X110.0 Y110.0 F15000
G1 E1.2000 F1800
G92 E0
G1 X90.0 Y110.0 E1.2000 F1800
";
    let (errs, _warns) = audit_raw_gcode(valid_m82, &machine);
    assert!(
        errs.is_empty(),
        "Valid M82 G-code with safe retraction should pass audit_raw_gcode with 0 errors, got: {:?}",
        errs
    );

    // M82 G-code with a fast travel-speed retraction (F15000) must trigger retraction_feedrate_bug
    let fast_retract_m82 = "\
G90
M82
G92 E0
G1 X90.0 Y90.0 Z0.2 F6000
G1 X110.0 Y90.0 E1.2000 F1800
G1 E0.4000 F15000
G0 X110.0 Y110.0 F15000
";
    let (bad_errs, _) = audit_raw_gcode(fast_retract_m82, &machine);
    assert!(
        bad_errs.iter().any(|e| e.code == "retraction_feedrate_bug"),
        "Expected retraction_feedrate_bug on fast M82 retraction, got: {:?}",
        bad_errs
    );
}
