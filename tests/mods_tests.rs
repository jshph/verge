use std::fs;
use std::process::Command;

use verge::compiler::{CompileOptions, compile_program, insert_pause_at_z};
use verge::geometry::rect_xy;
use verge::ir::{
    ExtrudePath, FunctionalContract, IRNode, KeepOutZone, ProcessRecipe, Program, Provenance, Role,
};
use verge::machine::MachineProfile;
use verge::verifier::verify_program;

fn rect_loop_3d(cx: f64, cy: f64, half: f64, z: f64) -> Vec<[f64; 3]> {
    rect_xy(cx - half, cx + half, cy - half, cy + half)
        .into_iter()
        .map(|[x, y]| [x, y, z])
        .collect()
}

fn default_pla_recipe() -> ProcessRecipe {
    let mut r = ProcessRecipe::default();
    r.nozzle_temp = 215.0;
    r.bed_temp = 60.0;
    r.fan_speed = 100.0;
    r.print_speed = verge::ir::SegmentValue::Scalar(60.0);
    r
}

#[test]
fn test_compile_options_serde_backward_compat() {
    let legacy_json = r#"{
        "enable_island_ordering": true,
        "enable_cooling_pass": false,
        "enable_fan_lookahead": true,
        "enable_combing": true,
        "enable_wipe": false,
        "enable_scarf_seam": true,
        "enable_safc": false
    }"#;
    let opts: CompileOptions = serde_json::from_str(legacy_json).expect("legacy json parses");
    assert!(!opts.enable_cooling_pass);
    assert!(!opts.enable_bricklayers);
    assert!((opts.bricklayers_flow_boost - 1.05).abs() < 1e-9);
    assert!(!opts.enable_reverse_overhangs);
    assert!(!opts.spiral_z_hop);
}

#[test]
fn test_bricklayers_shifts_intermediate_inner_walls_and_verifies() {
    let machine = MachineProfile::bambu_p1s();
    let base_recipe = default_pla_recipe();
    let lh = 0.20;
    let lw = 0.42;

    let mut nodes = Vec::new();
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * lh;
        let mut recipe = base_recipe.clone();
        if layer == 0 {
            recipe.fan_speed = 0.0;
        }

        // Outer wall at half-width 15.0 mm
        let outer = ExtrudePath::new(
            rect_loop_3d(0.0, 0.0, 15.0, z),
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("outer_wall", Some(layer)),
            true,
        )
        .with_contract(FunctionalContract::InterlockingInterface);

        // Inner wall #0 (adjacent inward by line_width) -> shifted on intermediate layers
        let inner0 = ExtrudePath::new(
            rect_loop_3d(0.0, 0.0, 15.0 - lw, z),
            Role::InnerWall,
            recipe.clone(),
            Provenance::new("inner_wall_0", Some(layer)),
            true,
        );

        // Inner wall #1 (adjacent inward by 2 * line_width) -> stays nominal (alternating)
        let inner1 = ExtrudePath::new(
            rect_loop_3d(0.0, 0.0, 15.0 - 2.0 * lw, z),
            Role::InnerWall,
            recipe,
            Provenance::new("inner_wall_1", Some(layer)),
            true,
        );

        nodes.push(IRNode::Extrude(outer));
        nodes.push(IRNode::Extrude(inner0));
        nodes.push(IRNode::Extrude(inner1));
    }

    let prog = Program::new(nodes, machine);
    let mut opts = CompileOptions::default();
    opts.enable_scarf_seam = false;
    opts.enable_cooling_pass = false;
    opts.enable_bricklayers = true;

    let compiled = compile_program(&prog, &opts);
    // 2 intermediate layers (layer 1 and layer 2), 1 shifted inner wall per layer.
    assert_eq!(compiled.stats.bricklayers_shifted, 2);

    // Inspect resolved extrude nodes to check exact Z and flow_ratio behavior.
    for node in &compiled.resolved_nodes {
        let IRNode::Extrude(p) = node else {
            continue;
        };
        let layer = p.provenance.layer_index.expect("layer_index set");
        let nominal_z = (layer + 1) as f64 * lh;
        let mean_z = p.points.iter().map(|pt| pt[2]).sum::<f64>() / p.points.len() as f64;

        match p.provenance.feature_id.as_str() {
            "outer_wall" => {
                assert!(
                    (mean_z - nominal_z).abs() < 1e-6,
                    "OuterWall on layer {layer} must stay at nominal Z={nominal_z}, got {mean_z}"
                );
            }
            "inner_wall_0" => {
                if layer == 0 || layer == 3 {
                    assert!(
                        (mean_z - nominal_z).abs() < 1e-6,
                        "First/top layer inner_wall_0 (layer {layer}) must stay at nominal Z={nominal_z}, got {mean_z}"
                    );
                    assert!((p.recipe.flow_ratio - 1.0).abs() < 1e-6);
                } else {
                    let expected_z = nominal_z + 0.5 * lh;
                    assert!(
                        (mean_z - expected_z).abs() < 1e-6,
                        "Intermediate layer {layer} inner_wall_0 must shift to Z={expected_z}, got {mean_z}"
                    );
                    assert!(
                        (p.recipe.flow_ratio - 1.05).abs() < 1e-6,
                        "Expected flow_ratio 1.05, got {}",
                        p.recipe.flow_ratio
                    );
                }
            }
            "inner_wall_1" => {
                assert!(
                    (mean_z - nominal_z).abs() < 1e-6,
                    "Alternating inner_wall_1 on layer {layer} must stay at nominal Z={nominal_z}, got {mean_z}"
                );
            }
            _ => {}
        }
    }

    let report = verify_program(&prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "BrickLayers program should verify with 0 errors:\n{}",
        report.summary()
    );
    assert!(
        !report
            .warnings
            .iter()
            .any(|w| w.code == "interlocking_interface_missing"),
        "BrickLayers must satisfy FunctionalContract::InterlockingInterface; warnings: {:?}",
        report.warnings
    );
}

#[test]
fn test_reverse_on_odd_overhangs() {
    let machine = MachineProfile::bambu_a1_mini();
    let recipe = default_pla_recipe();
    let lh = 0.20;

    let mut nodes = Vec::new();
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * lh;
        let mut r = recipe.clone();
        if layer == 0 {
            r.fan_speed = 0.0;
        }
        let pts = vec![
            [-10.0, 0.0, z],
            [10.0, 0.0, z],
            [10.0, 10.0, z],
        ];
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::Overhang,
            r,
            Provenance::new(format!("overhang_L{layer}"), Some(layer)),
            false,
        )));
    }

    let prog = Program::new(nodes, machine);
    let mut opts = CompileOptions::default();
    opts.enable_island_ordering = false;
    opts.enable_cooling_pass = false;
    opts.enable_reverse_overhangs = true;

    let compiled = compile_program(&prog, &opts);
    assert_eq!(compiled.stats.reversed_overhang_loops, 2);

    for node in &compiled.resolved_nodes {
        let IRNode::Extrude(p) = node else {
            continue;
        };
        let layer = p.provenance.layer_index.unwrap();
        if layer % 2 == 0 {
            assert!((p.start()[0] - (-10.0)).abs() < 1e-6);
            assert!((p.end()[1] - 10.0).abs() < 1e-6);
        } else {
            assert!((p.start()[0] - 10.0).abs() < 1e-6);
            assert!((p.start()[1] - 10.0).abs() < 1e-6);
            assert!((p.end()[0] - (-10.0)).abs() < 1e-6);
        }
    }

    let report = verify_program(&prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "Reverse-on-odd overhangs should verify cleanly:\n{}",
        report.summary()
    );
}

#[test]
fn test_spiral_z_hop_interior_and_edge_fallback() {
    let machine = MachineProfile::bambu_a1_mini();
    let bed_bounds = machine.bed_bounds_object();
    let mut recipe = default_pla_recipe();
    recipe.fan_speed = 0.0;
    recipe.z_hop = 0.4;
    recipe.retract_distance = 0.8;
    recipe.min_travel_for_retract = 1.0;

    // 1. Interior islands: spiral Z-hop succeeds and stays inside bed bounds.
    let p1 = ExtrudePath::new(
        rect_loop_3d(-20.0, 0.0, 5.0, 0.2),
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("island_a", Some(0)),
        true,
    );
    let p2 = ExtrudePath::new(
        rect_loop_3d(20.0, 0.0, 5.0, 0.2),
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("island_b", Some(0)),
        true,
    );
    let prog = Program::new(
        vec![IRNode::Extrude(p1), IRNode::Extrude(p2)],
        machine.clone(),
    );
    let mut opts = CompileOptions::default();
    opts.enable_scarf_seam = false;
    opts.enable_cooling_pass = false;
    opts.spiral_z_hop = true;

    let compiled = compile_program(&prog, &opts);
    assert!(
        compiled.stats.spiral_z_hops >= 1,
        "Expected at least 1 spiral Z-hop on interior travel"
    );

    let travel = compiled
        .resolved_nodes
        .iter()
        .find_map(|n| match n {
            IRNode::Travel(t) => Some(t),
            _ => None,
        })
        .expect("expected travel between islands");
    assert!(
        travel.points.len() >= 6,
        "Spiral Z-hop should emit linearized helical micro-segments, got {} points",
        travel.points.len()
    );
    for pt in &travel.points {
        assert!(
            pt[0] >= bed_bounds.0 && pt[0] <= bed_bounds.1
                && pt[1] >= bed_bounds.2 && pt[1] <= bed_bounds.3,
            "Spiral Z-hop point {:?} outside bed bounds {:?}",
            pt,
            bed_bounds
        );
    }

    let report = verify_program(&prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "Spiral Z-hop interior program should verify with 0 errors:\n{}",
        report.summary()
    );

    // 2. Bed-edge fallback: start travel at `xmin_b + 0.1` so helix (`x0 - 2r`) would go out of bounds.
    let edge_x = bed_bounds.0 + 0.1;
    let e1 = ExtrudePath::new(
        vec![[edge_x + 10.0, 0.0, 0.2], [edge_x, 0.0, 0.2]],
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("edge_start", Some(0)),
        false,
    );
    let e2 = ExtrudePath::new(
        vec![[edge_x + 25.0, 0.0, 0.2], [edge_x + 35.0, 0.0, 0.2]],
        Role::OuterWall,
        recipe.clone(),
        Provenance::new("edge_dest", Some(0)),
        false,
    );
    let edge_prog = Program::new(
        vec![IRNode::Extrude(e1), IRNode::Extrude(e2)],
        machine.clone(),
    );
    let edge_compiled = compile_program(&edge_prog, &opts);
    assert_eq!(
        edge_compiled.stats.spiral_z_hops, 0,
        "Spiral Z-hop near -X bed edge must fall back to sloped Z-hop"
    );
    assert!(
        edge_compiled.stats.sloped_z_hops >= 1,
        "Expected fallback to sloped Z-hop near bed edge"
    );
    let edge_report = verify_program(&edge_prog, Some(&edge_compiled), None);
    assert!(
        edge_report.ok && edge_report.errors.is_empty(),
        "Bed-edge fallback must verify with 0 errors:\n{}",
        edge_report.summary()
    );

    // 3. Keep-out zone fallback: place keepout right in the helix sweep region (-X of start).
    let mut kz_prog = prog.clone();
    // Island A ends at (-25, -5, 0.2); helix sweeps into [-26, -25] x [-5.6, -4.4].
    kz_prog.keepout_zones.push(KeepOutZone {
        name: "helix_blocker".to_string(),
        polygon_xy: rect_xy(-26.5, -25.1, -6.0, -4.0),
        z_min: 0.0,
        z_max: 5.0,
    });
    let kz_compiled = compile_program(&kz_prog, &opts);
    assert_eq!(
        kz_compiled.stats.spiral_z_hops, 0,
        "Spiral Z-hop overlapping keep-out zone must fall back safely"
    );
    let kz_report = verify_program(&kz_prog, Some(&kz_compiled), None);
    assert!(
        kz_report.ok && kz_report.errors.is_empty(),
        "Keep-out fallback must verify with 0 errors:\n{}",
        kz_report.summary()
    );
}

#[test]
fn test_insert_pause_at_z_and_verify() {
    let machine = MachineProfile::bambu_p1s();
    let base_recipe = default_pla_recipe();
    let lh = 0.20;

    let mut nodes = Vec::new();
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * lh;
        let mut r = base_recipe.clone();
        if layer == 0 {
            r.fan_speed = 0.0;
        }
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            rect_loop_3d(0.0, 0.0, 12.0, z),
            Role::OuterWall,
            r,
            Provenance::new(format!("wall_L{layer}"), Some(layer)),
            true,
        )));
    }
    let prog = Program::new(nodes, machine);

    // Out-of-range checks
    assert!(insert_pause_at_z(&prog, 0.1, None).is_err());
    assert!(insert_pause_at_z(&prog, 0.2, None).is_err()); // no layer strictly below 0.2
    assert!(insert_pause_at_z(&prog, 2.0, None).is_err()); // above top layer 0.8
    assert!(insert_pause_at_z(&prog, -0.5, None).is_err());

    // Valid pause at Z = 0.6 (right before layer 2, which is index 2)
    let (paused_prog, idx) =
        insert_pause_at_z(&prog, 0.6, Some("Insert M3 nut".to_string())).expect("pause inserted");
    assert_eq!(idx, 2);
    match &paused_prog.nodes[idx] {
        IRNode::Pause(p) => {
            assert_eq!(p.reason, "user_pause_at_z");
            assert!((p.park_z_lift - 5.0).abs() < 1e-6);
            assert_eq!(p.message, "Insert M3 nut");
        }
        other => panic!("Expected IRNode::Pause at index {idx}, got {other:?}"),
    }

    let mut opts = CompileOptions::default();
    opts.enable_cooling_pass = false;
    opts.enable_scarf_seam = false;
    let compiled = compile_program(&paused_prog, &opts);
    assert!(
        compiled.gcode.contains("M400 U1 ; Insert M3 nut"),
        "Expected Bambu pause command in compiled G-code"
    );

    let report = verify_program(&paused_prog, Some(&compiled), None);
    assert!(
        report.ok && report.errors.is_empty(),
        "Inserted pause program should verify cleanly:\n{}",
        report.summary()
    );
}

#[test]
fn test_cli_postprocess_safe_mods_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_verge");
    let tmp_dir = std::env::temp_dir().join(format!(
        "verge_mods_cli_test_{}",
        std::process::id()
    ));
    let _ = fs::create_dir_all(&tmp_dir);
    let in_file = tmp_dir.join("input_box.gcode");
    let out_file = tmp_dir.join("output_mods.gcode");

    // 4-layer Bambu P1S PLA G-code with outer wall + inner wall + retracted travel between layers.
    let mut gcode = String::from(
        "; generated by OrcaSlicer 2.2.0\n\
         ; HEADER_BLOCK_START\n\
         G28\n\
         G90\n\
         M83\n\
         M140 S60\n\
         M104 S215\n\
         M190 S60\n\
         M109 S215\n\
         M106 P1 S0\n\
         G92 E0\n\
         ; HEADER_BLOCK_END\n",
    );
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * 0.2;
        gcode.push_str(&format!(";LAYER_CHANGE\n;Z:{z:.1}\n;HEIGHT:0.2\n"));
        if layer == 1 {
            gcode.push_str("M106 P1 S255\n");
        }
        // Outer wall 20x20 around center (128, 128)
        gcode.push_str(";TYPE:Outer wall\n");
        gcode.push_str(&format!("G0 X118.000 Y118.000 Z{z:.3} F9000\n"));
        if layer > 0 {
            gcode.push_str("G1 E0.8000 F1800\n");
        }
        gcode.push_str("G1 X138.000 Y118.000 E0.6270 F2400\n");
        gcode.push_str("G1 X138.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y118.000 E0.6270\n");
        gcode.push_str("G1 E-0.8000 F2100\n");

        // Inner wall inset by 0.42 mm
        gcode.push_str(";TYPE:Inner wall\n");
        gcode.push_str(&format!("G0 X118.420 Y118.420 Z{z:.3} F9000\n"));
        gcode.push_str("G1 E0.8000 F1800\n");
        gcode.push_str("G1 X137.580 Y118.420 E0.6000 F2400\n");
        gcode.push_str("G1 X137.580 Y137.580 E0.6000\n");
        gcode.push_str("G1 X118.420 Y137.580 E0.6000\n");
        gcode.push_str("G1 X118.420 Y118.420 E0.6000\n");
        gcode.push_str("G1 E-0.8000 F2100\n");
    }
    gcode.push_str(
        "; EXECUTABLE_BLOCK_END\n\
         M106 P1 S0\n\
         M104 S0\n\
         M140 S0\n\
         ; CONFIG_BLOCK_START\n\
         ; printer_model = Bambu Lab P1S\n\
         ; filament_type = PLA\n\
         ; nozzle_diameter = 0.4\n\
         ; CONFIG_BLOCK_END\n",
    );

    fs::write(&in_file, &gcode).expect("write temp input gcode");

    let output = Command::new(bin)
        .args([
            "postprocess",
            "--bricklayers",
            "--spiral-zhop",
            "--pause-at-z",
            "0.6",
            "--pause-message",
            "Drop magnet",
            "-o",
            out_file.to_str().unwrap(),
            in_file.to_str().unwrap(),
        ])
        .output()
        .expect("run verge postprocess");

    assert!(
        output.status.success(),
        "verge postprocess failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );

    let out_gcode = fs::read_to_string(&out_file).expect("read output gcode");
    assert!(
        out_gcode.contains("M400 U1 ; Drop magnet"),
        "Output G-code must contain inserted pause command"
    );
    assert!(
        out_gcode.contains("Z0.500"),
        "Output G-code must contain BrickLayers staggered inner wall at Z0.500"
    );

    // Also run `verge check` on the post-processed file to confirm end-to-end safety.
    let check_out = Command::new(bin)
        .args(["check", out_file.to_str().unwrap()])
        .output()
        .expect("run verge check");
    assert!(
        check_out.status.success(),
        "verge check failed on post-processed output:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&check_out.stdout),
        String::from_utf8_lossy(&check_out.stderr)
    );

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_insert_pause_at_z_idempotent_and_cli_dedup() {
    let machine = MachineProfile::bambu_p1s();
    let base_recipe = default_pla_recipe();
    let lh = 0.20;

    let mut nodes = Vec::new();
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * lh;
        let mut r = base_recipe.clone();
        if layer == 0 {
            r.fan_speed = 0.0;
        }
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            rect_loop_3d(0.0, 0.0, 12.0, z),
            Role::OuterWall,
            r,
            Provenance::new(format!("wall_L{layer}"), Some(layer)),
            true,
        )));
    }
    let prog = Program::new(nodes, machine);

    // Inserting two pauses that map to the same layer (Z=0.55 and Z=0.60 both target Z=0.60)
    // must be idempotent and only insert ONE PauseEvent.
    let (p1, idx1) = insert_pause_at_z(&prog, 0.55, Some("Insert nut".into())).expect("first pause");
    let (p2, idx2) = insert_pause_at_z(&p1, 0.60, Some("Duplicate".into())).expect("idempotent pause");
    assert_eq!(idx1, idx2);
    let pause_count = p2
        .nodes
        .iter()
        .filter(|n| matches!(n, IRNode::Pause(_)))
        .count();
    assert_eq!(
        pause_count, 1,
        "Same-layer insert_pause_at_z calls must not insert back-to-back pauses"
    );

    // CLI test with unsorted, duplicate, and same-layer --pause-at-z flags.
    let bin = env!("CARGO_BIN_EXE_verge");
    let tmp_dir = std::env::temp_dir().join(format!(
        "verge_mods_pause_dedup_{}",
        std::process::id()
    ));
    let _ = fs::create_dir_all(&tmp_dir);
    let in_file = tmp_dir.join("in.gcode");
    let out_file = tmp_dir.join("out.gcode");

    let mut gcode = String::from(
        "; generated by OrcaSlicer 2.2.0\n\
         ; HEADER_BLOCK_START\n\
         G28\nG90\nM83\nM140 S60\nM104 S215\nM190 S60\nM109 S215\nM106 P1 S0\nG92 E0\n\
         ; HEADER_BLOCK_END\n",
    );
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * 0.2;
        gcode.push_str(&format!(";LAYER_CHANGE\n;Z:{z:.1}\n;HEIGHT:0.2\n"));
        if layer == 1 {
            gcode.push_str("M106 P1 S255\n");
        }
        gcode.push_str(";TYPE:Outer wall\n");
        gcode.push_str(&format!("G0 X118.000 Y118.000 Z{z:.3} F9000\n"));
        if layer > 0 {
            gcode.push_str("G1 E0.8000 F1800\n");
        }
        gcode.push_str("G1 X138.000 Y118.000 E0.6270 F2400\n");
        gcode.push_str("G1 X138.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y118.000 E0.6270\n");
        gcode.push_str("G1 E-0.8000 F2100\n");
    }
    gcode.push_str(
        "; EXECUTABLE_BLOCK_END\nM106 P1 S0\nM104 S0\nM140 S0\n\
         ; CONFIG_BLOCK_START\n; printer_model = Bambu Lab P1S\n; filament_type = PLA\n; nozzle_diameter = 0.4\n; CONFIG_BLOCK_END\n",
    );
    fs::write(&in_file, &gcode).expect("write temp gcode");

    // 0.8 (layer 3), 0.6 (layer 2), 0.6 (exact dup), 0.55 (same layer 2) => exactly 2 pauses!
    let output = Command::new(bin)
        .args([
            "postprocess",
            "--pause-at-z",
            "0.8",
            "--pause-at-z",
            "0.6",
            "--pause-at-z",
            "0.6",
            "--pause-at-z",
            "0.55",
            "--pause-message",
            "Hardware",
            "-o",
            out_file.to_str().unwrap(),
            in_file.to_str().unwrap(),
        ])
        .output()
        .expect("run verge postprocess");
    assert!(
        output.status.success(),
        "verge postprocess failed:\nstderr: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let out_gcode = fs::read_to_string(&out_file).expect("read out gcode");
    let pause_cmds = out_gcode.matches("M400 U1 ; Hardware").count();
    assert_eq!(
        pause_cmds, 2,
        "Expected exactly 2 deduplicated pauses (layers Z=0.6 and Z=0.8), got {pause_cmds}"
    );

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_bricklayers_explicit_travel_no_z_dip() {
    let mut gcode = String::from(
        "; generated by OrcaSlicer 2.2.0\n\
         ; HEADER_BLOCK_START\n\
         G28\nG90\nM83\nM140 S60\nM104 S215\nM190 S60\nM109 S215\nM106 P1 S0\nG92 E0\n\
         ; HEADER_BLOCK_END\n",
    );
    for layer in 0..4usize {
        let z = (layer + 1) as f64 * 0.2;
        gcode.push_str(&format!(";LAYER_CHANGE\n;Z:{z:.1}\n;HEIGHT:0.2\n"));
        if layer == 1 {
            gcode.push_str("M106 P1 S255\n");
        }
        // Print InnerWall first, then explicit retracted travel to OuterWall on the SAME layer
        // (worst-case Z-dip scenario when InnerWall is shifted by +0.5*lh to Z+0.1).
        gcode.push_str(";TYPE:Inner wall\n");
        gcode.push_str(&format!("G0 X118.420 Y118.420 Z{z:.3} F9000\n"));
        if layer > 0 {
            gcode.push_str("G1 E0.8000 F1800\n");
        }
        gcode.push_str("G1 X137.580 Y118.420 E0.6000 F2400\n");
        gcode.push_str("G1 X137.580 Y137.580 E0.6000\n");
        gcode.push_str("G1 X118.420 Y137.580 E0.6000\n");
        gcode.push_str("G1 X118.420 Y118.420 E0.6000\n");
        gcode.push_str("G1 E-0.8000 F2100\n");

        gcode.push_str(";TYPE:Outer wall\n");
        gcode.push_str(&format!("G0 X118.000 Y118.000 Z{z:.3} F9000\n"));
        gcode.push_str("G1 E0.8000 F1800\n");
        gcode.push_str("G1 X138.000 Y118.000 E0.6270 F2400\n");
        gcode.push_str("G1 X138.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y138.000 E0.6270\n");
        gcode.push_str("G1 X118.000 Y118.000 E0.6270\n");
        gcode.push_str("G1 E-0.8000 F2100\n");
    }
    gcode.push_str(
        "; EXECUTABLE_BLOCK_END\nM106 P1 S0\nM104 S0\nM140 S0\n\
         ; CONFIG_BLOCK_START\n; printer_model = Bambu Lab P1S\n; filament_type = PLA\n; nozzle_diameter = 0.4\n; CONFIG_BLOCK_END\n",
    );

    let (prog, _) = verge::lifter::lift_gcode(&gcode, MachineProfile::bambu_p1s());

    for spiral in [false, true] {
        let mut opts = CompileOptions::default();
        opts.enable_cooling_pass = false;
        opts.enable_scarf_seam = false;
        opts.enable_bricklayers = true;
        opts.spiral_z_hop = spiral;

        let compiled = compile_program(&prog, &opts);
        assert!(compiled.stats.bricklayers_shifted >= 2);

        let mut checked_travels = 0usize;
        for w in compiled.resolved_nodes.windows(2) {
            if let (IRNode::Extrude(prev), IRNode::Travel(tr)) = (&w[0], &w[1]) {
                if prev.role == Role::InnerWall && !tr.points.is_empty() {
                    let prev_end = prev.end();
                    let tr_start = tr.points[0];
                    assert!(
                        tr_start[2] >= prev_end[2] - 1e-6,
                        "Explicit travel after shifted InnerWall dipped in Z (spiral={spiral}): prev_end={prev_end:?}, tr_start={tr_start:?}"
                    );
                    checked_travels += 1;
                }
            }
        }
        assert!(
            checked_travels >= 2,
            "Expected to check explicit travels after shifted InnerWalls"
        );

        let rep = verify_program(&prog, Some(&compiled), None);
        assert!(
            rep.ok && rep.errors.is_empty(),
            "Lifted BrickLayers (spiral={spiral}) must verify cleanly:\n{}",
            rep.summary()
        );
    }
}
