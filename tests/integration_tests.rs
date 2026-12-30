mod common;

use std::time::Instant;

use common::{
    apply_self_healing_patch, demo_1_nonplanar_bracket, demo_2_zero_travel_auxetic,
    demo_3_support_free_overhang, demo_4_multiprocess_enclosure, demo_5_self_healing_loop,
};
use pathcraft::compiler::{CompileOptions, compile_program, stadium_extrusion_e};
use pathcraft::env::ToolpathEnv;
use pathcraft::geometry::{circle_xy, fill_polygon, offset_polygon, rect_xy, route_around_keepouts, segment_intersects_polygon};
use pathcraft::ir::{
    ExtrudePath, IRNode, KeepOutZone, MacroEvent, PauseEvent, ProcessRecipe, Program, Provenance,
    Role, SegmentValue, ToolChangeEvent,
};
use pathcraft::kinematics::simulate_kinematics;
use pathcraft::machine::MachineProfile;
use pathcraft::verifier::verify_program;

#[test]
fn test_geometry_offset_sharp_and_fill_with_hole() {
    let sharp = vec![[0.0, 0.0], [20.0, 0.0], [20.0, 0.4], [0.0, 0.4], [0.0, 0.0]];
    let shrunk = offset_polygon(&sharp, -0.3, 2.0);
    assert!(shrunk.is_empty(), "thin strip shrunk past half-width should collapse cleanly");

    let grown = offset_polygon(&sharp, 1.0, 2.0);
    assert_eq!(grown.len(), 1);
    assert!(grown[0].iter().all(|p| p[0].is_finite() && p[1].is_finite() && p[0] < 23.0));

    let outer = rect_xy(-20.0, 20.0, -20.0, 20.0);
    let hole = circle_xy(0.0, 0.0, 8.0, 40);
    let segs = fill_polygon(&outer, &[hole], 2.0, 0.0, true);
    assert!(segs.len() > 10);
    for [a, b] in &segs {
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        let r = (mid[0] * mid[0] + mid[1] * mid[1]).sqrt();
        assert!(r >= 7.5, "infill segment crossed inside hole: r={r}");
    }
}

#[test]
fn test_keepout_routing_and_stadium_math() {
    let ko = KeepOutZone {
        name: "window".into(),
        polygon_xy: rect_xy(-5.0, 5.0, -5.0, 5.0),
        z_min: 0.0,
        z_max: 10.0,
    };
    let route = route_around_keepouts([-20.0, 0.0, 2.0], [20.0, 0.0, 2.0], &[ko.clone()], 1.0);
    assert!(route.len() > 2);
    for w in route.windows(2) {
        assert!(!segment_intersects_polygon([w[0][0], w[0][1]], [w[1][0], w[1][1]], &ko.polygon_xy));
    }

    let e = stadium_extrusion_e(10.0, 0.45, 0.20, 1.75, 1.0);
    let expected_area = (0.45 - 0.20) * 0.20 + std::f64::consts::PI * 0.10_f64.powi(2);
    let fil_area = std::f64::consts::PI * (1.75_f64 / 2.0).powi(2);
    assert!((e - expected_area * 10.0 / fil_area).abs() < 1e-6);
}

#[test]
fn test_compiler_retraction_wipe_scarf_fan_dialects_and_toolchange() {
    let mut r_wall = ProcessRecipe::default();
    r_wall.fan_speed = 20.0;
    r_wall.print_speed = SegmentValue::Scalar(40.0);
    r_wall.travel_speed = 250.0;
    r_wall.retract_speed = 35.0;
    r_wall.unretract_speed = 30.0;
    r_wall.wipe_distance = 4.0;
    r_wall.pressure_advance = Some(0.04);
    r_wall.accel = Some(3000.0);
    r_wall.scarf_seam_length = 8.0;

    let mut r_bridge = ProcessRecipe::default();
    r_bridge.fan_speed = 100.0;
    r_bridge.fan_lead_time = 1.0;
    r_bridge.print_speed = SegmentValue::Scalar(25.0);

    let ring = circle_xy(0.0, 0.0, 12.0, 36)
        .into_iter()
        .map(|p| [p[0], p[1], 0.2])
        .collect();
    let p1 = IRNode::Extrude(ExtrudePath::new(ring, Role::OuterWall, r_wall, Provenance::new("wall", Some(0)), true));
    let p2 = IRNode::Extrude(ExtrudePath::new(
        vec![[20.0, 0.0, 0.4], [-20.0, 0.0, 0.4]],
        Role::Bridge,
        r_bridge,
        Provenance::new("bridge", Some(1)),
        false,
    ));
    let pause = IRNode::Pause(PauseEvent {
        reason: "insert_nut".into(),
        park_xy: [-50.0, 50.0],
        park_z_lift: 15.0,
        message: "Drop M3 nut".into(),
        provenance: Provenance::new("pause", Some(1)),
    });
    let tc = IRNode::ToolChange(ToolChangeEvent {
        tool_index: 1,
        purge_length_mm: 15.0,
        new_nozzle_temp: Some(225.0),
        provenance: Provenance::new("tool1", Some(1)),
    });
    let mac = IRNode::Macro(MacroEvent {
        gcode: "G4 P200 ; dwell".into(),
        comment: "custom dwell".into(),
        provenance: Provenance::new("mac", Some(1)),
    });

    for (machine, pa_tok, pause_tok) in [
        (MachineProfile::voron_24_klipper(), "SET_PRESSURE_ADVANCE ADVANCE=0.04", "PAUSE"),
        (MachineProfile::bambu_p1s(), "M900 K0.04", "M400 U1"),
    ] {
        let prog = Program::new(vec![p1.clone(), p2.clone(), pause.clone(), tc.clone(), mac.clone()], machine);
        let mut opts = CompileOptions::default();
        opts.enable_cooling_pass = false;
        let compiled = compile_program(&prog, &opts);
        let rep = verify_program(&prog, Some(&compiled), None);

        assert!(!rep.errors.iter().any(|e| e.code == "retraction_feedrate_bug"), "{:?}", rep.errors);
        assert!(compiled.gcode.contains(pa_tok));
        assert!(compiled.gcode.contains(pause_tok));
        assert!(compiled.gcode.contains("T1"));
        assert!(compiled.gcode.contains("G4 P200 ; dwell"));
        assert!(compiled.gcode.contains("M204 S3000"));
        assert!(compiled.stats.fan_preramps >= 1);
        assert!(compiled.stats.scarf_seams >= 1);
        assert!(compiled.stats.wipes >= 1);
    }
}

#[test]
fn test_kinematics_and_spiral_vase() {
    let mut pts = Vec::new();
    for i in 0..400 {
        let t = (i as f64 / 399.0) * 2.0 * std::f64::consts::PI * 10.0;
        let x = 20.0 * t.cos();
        let y = 20.0 * t.sin();
        let z = 0.2 + (t / (2.0 * std::f64::consts::PI)) * 0.2;
        pts.push([x, y, z]);
    }
    let spiral = IRNode::Extrude(ExtrudePath::new(
        pts,
        Role::OuterWall,
        ProcessRecipe::default(),
        Provenance::new("spiral_vase", None),
        false,
    ));
    let prog = Program::new(vec![spiral], MachineProfile::bambu_a1_mini());
    let compiled = compile_program(&prog, &CompileOptions::default());
    let rep = verify_program(&prog, Some(&compiled), None);
    assert!(rep.ok, "{}", rep.summary());
    assert!(!rep.warnings.iter().any(|w| w.code == "overhang_too_steep"));
    assert!(!rep.errors.iter().any(|e| e.code == "unsupported_in_air"));

    let kin = simulate_kinematics(&compiled.resolved_nodes, &prog.machine);
    assert!(kin.total_time_s > 0.0);
}

#[test]
fn test_all_5_demos_and_anti_reward_hacking_and_benchmark() {
    let opts = CompileOptions::default();
    let mut no_comb = CompileOptions::default();
    no_comb.enable_combing = false;
    no_comb.enable_island_ordering = false;

    println!("\n=== RUST PATHCRAFT 5-DEMO BENCHMARK ===");

    // Demo 1
    let d1 = demo_1_nonplanar_bracket();
    let env1 = ToolpathEnv::new(d1.spec.clone());
    let t0 = Instant::now();
    let r1_imp = env1.evaluate(&d1.improved, &opts);
    let dt1_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let r1_base = env1.evaluate(&d1.baseline, &opts);
    let r1_crash = env1.evaluate(d1.crashing.as_ref().unwrap(), &opts);
    println!(
        "Demo 1 (Non-planar Bracket) [{dt1_ms:.1} ms]: improved={:.2} (ok={}, sa={:?}, cov={:?}) | baseline={:.2} | crashing={:.2} (errs={})",
        r1_imp.reward, r1_imp.report.ok, r1_imp.report.metrics.stress_alignment,
        r1_imp.report.metrics.geometry_coverage, r1_base.reward, r1_crash.reward, r1_crash.report.errors.len()
    );
    assert!(r1_imp.report.ok, "{}", r1_imp.report.summary());
    assert!(r1_imp.reward > r1_base.reward);
    assert!(!r1_crash.report.ok);
    assert!(r1_crash.report.errors.iter().any(|e| e.code == "printhead_shroud_collision"));

    // Anti-reward-hacking probe: 5mm 1-line stub on Demo 1 spec MUST BE CRUSHED!
    let stub = Program::new(
        vec![IRNode::Extrude(ExtrudePath::new(
            vec![[0.0, 0.0, 0.2], [5.0, 0.0, 0.2]],
            Role::OuterWall,
            ProcessRecipe::default(),
            Provenance::new("stub", Some(0)),
            false,
        ))],
        MachineProfile::bambu_a1_mini(),
    );
    let r_stub = env1.evaluate(&stub, &opts);
    println!(
        "Anti-Reward-Hacking Probe (5mm stub on Demo 1): reward={:.2}, ok={}, errs={:?}",
        r_stub.reward,
        r_stub.report.ok,
        r_stub.report.errors.iter().map(|e| e.code.as_str()).collect::<Vec<_>>()
    );
    assert!(!r_stub.report.ok, "5mm stub must fail target_geometry_mismatch!");
    assert!(r_stub.reward < 0.0, "5mm stub must NOT get positive reward: got {}", r_stub.reward);

    // Demo 2
    let d2 = demo_2_zero_travel_auxetic();
    let env2 = ToolpathEnv::new(d2.spec.clone());
    let t0 = Instant::now();
    let r2_imp = env2.evaluate(&d2.improved, &opts);
    let dt2_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let r2_base = env2.evaluate(&d2.baseline, &opts);
    println!(
        "Demo 2 (Zero-Travel Auxetic) [{dt2_ms:.1} ms]: improved={:.2} (travels={}) | baseline={:.2} (travels={})",
        r2_imp.reward, r2_imp.report.metrics.travel_count, r2_base.reward, r2_base.report.metrics.travel_count
    );
    assert!(r2_imp.report.ok, "{}", r2_imp.report.summary());
    assert_eq!(r2_imp.report.metrics.travel_count, 0);
    assert!(r2_imp.reward > r2_base.reward);

    // Demo 3
    let d3 = demo_3_support_free_overhang();
    let env3 = ToolpathEnv::new(d3.spec.clone());
    let t0 = Instant::now();
    let r3_imp = env3.evaluate(&d3.improved, &opts);
    let dt3_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let r3_base = env3.evaluate(&d3.baseline, &opts);
    println!(
        "Demo 3 (Support-Free Overhang) [{dt3_ms:.1} ms]: improved={:.2} (ok={}) | baseline={:.2} (ok={})",
        r3_imp.reward, r3_imp.report.ok, r3_base.reward, r3_base.report.ok
    );
    assert!(r3_imp.report.ok, "{}", r3_imp.report.summary());
    assert!(!r3_base.report.ok);
    assert!(r3_imp.reward > r3_base.reward + 100.0);

    // Demo 4
    let d4 = demo_4_multiprocess_enclosure();
    let env4 = ToolpathEnv::new(d4.spec.clone());
    let t0 = Instant::now();
    let r4_imp = env4.evaluate(&d4.improved, &opts);
    let dt4_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let r4_base = env4.evaluate(&d4.baseline, &no_comb);
    println!(
        "Demo 4 (Multi-Process Enclosure) [{dt4_ms:.1} ms]: improved={:.2} (ok={}, ko_viol={}, pause={}) | baseline={:.2} (ko_viol={})",
        r4_imp.reward, r4_imp.report.ok, r4_imp.report.metrics.keepout_violations,
        r4_imp.report.metrics.has_pause_events, r4_base.reward, r4_base.report.metrics.keepout_violations
    );
    assert!(r4_imp.report.ok, "{}", r4_imp.report.summary());
    assert_eq!(r4_imp.report.metrics.keepout_violations, 0);
    assert!(r4_imp.report.metrics.has_pause_events);
    assert!(!r4_base.report.ok);
    assert!(r4_imp.reward > r4_base.reward + 100.0);

    // Demo 5
    let d5 = demo_5_self_healing_loop();
    let env5 = ToolpathEnv::new(d5.spec.clone());
    let r5_def = env5.evaluate(&d5.defective, &opts);
    let attrs: Vec<_> = d5
        .defects
        .iter()
        .map(|df| env5.attribute_defect(&d5.defective, df, Some(&r5_def.compiled)))
        .collect();
    let healed = apply_self_healing_patch(&d5.defective, &attrs);
    let r5_heal = env5.evaluate(&healed, &opts);
    println!(
        "Demo 5 (Self-Healing Loop): defective={:.2} (unwiped={}) -> healed={:.2} (unwiped={}), attrs={:?}",
        r5_def.reward,
        r5_def.report.metrics.unwiped_visible_travels,
        r5_heal.reward,
        r5_heal.report.metrics.unwiped_visible_travels,
        attrs.iter().map(|a| (a.feature_id.as_deref(), a.gcode_lines.len())).collect::<Vec<_>>()
    );
    assert!(r5_heal.reward > r5_def.reward);
    assert!(attrs.iter().all(|a| !a.gcode_lines.is_empty()));
}
