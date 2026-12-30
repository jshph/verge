use pathcraft::compiler::{CompileOptions, compile_program};
use pathcraft::demos::{
    demo_1_nonplanar_bracket, demo_2_zero_travel_auxetic, demo_3_support_free_overhang,
};
use pathcraft::ir::IRNode;
use pathcraft::machine::MachineProfile;
use pathcraft::optimizers::generate_nonplanar_stress_bracket;
use pathcraft::verifier::verify_program;
use serde::Serialize;

#[derive(Serialize)]
struct VizSeg {
    a: [f32; 3],
    b: [f32; 3],
    kind: u8, // 0=extrude, 1=travel, 2=wipe
    role: String,
    w: f32,
    fan: f32,
    spd: f32,
}

#[derive(Serialize)]
struct VizScene {
    id: String,
    title: String,
    subtitle: String,
    badge: String,
    shroud_r: f32,
    shroud_z: f32,
    cone_deg: f32,
    stats: String,
    segs: Vec<VizSeg>,
}

fn extract_scene(
    id: &str,
    title: &str,
    subtitle: &str,
    badge: &str,
    prog: &pathcraft::ir::Program,
    max_segs: usize,
) -> VizScene {
    let opts = CompileOptions::default();
    let compiled = compile_program(prog, &opts);
    let report = verify_program(prog, Some(&compiled), None);

    let mut segs = Vec::new();
    let mut cur_fan: f32 = 100.0;

    for node in &compiled.resolved_nodes {
        match node {
            IRNode::Macro(m) => {
                if let Some(pos) = m.gcode.find("M106 S") {
                    let rest = &m.gcode[pos + 6..];
                    let num: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
                    if let Ok(pwm) = num.parse::<f32>() {
                        cur_fan = (pwm / 255.0 * 100.0).clamp(0.0, 100.0);
                    }
                }
            }
            IRNode::Extrude(p) => {
                cur_fan = p.recipe.fan_speed as f32;
                let role = p.role.as_str().to_string();
                for i in 0..p.points.len().saturating_sub(1) {
                    let a = p.points[i];
                    let b = p.points[i + 1];
                    let dx = b[0] - a[0];
                    let dy = b[1] - a[1];
                    let dz = b[2] - a[2];
                    if dx * dx + dy * dy + dz * dz < 1e-6 {
                        continue;
                    }
                    let flow_s = p
                        .segment_flow_scale
                        .as_ref()
                        .and_then(|s| s.get(i).copied())
                        .unwrap_or(1.0);
                    segs.push(VizSeg {
                        a: [a[0] as f32, a[1] as f32, a[2] as f32],
                        b: [b[0] as f32, b[1] as f32, b[2] as f32],
                        kind: 0,
                        role: role.clone(),
                        w: (p.recipe.line_width.at(i) * p.recipe.flow_ratio * flow_s) as f32,
                        fan: cur_fan,
                        spd: p.recipe.print_speed.at(i) as f32,
                    });
                }
            }
            IRNode::Travel(t) => {
                if let Some(ref wp) = t.wipe_points {
                    for w in wp.windows(2) {
                        segs.push(VizSeg {
                            a: [w[0][0] as f32, w[0][1] as f32, w[0][2] as f32],
                            b: [w[1][0] as f32, w[1][1] as f32, w[1][2] as f32],
                            kind: 2,
                            role: "wipe".into(),
                            w: 0.25,
                            fan: cur_fan,
                            spd: t.retract_speed as f32,
                        });
                    }
                }
                for w in t.points.windows(2) {
                    segs.push(VizSeg {
                        a: [w[0][0] as f32, w[0][1] as f32, w[0][2] as f32],
                        b: [w[1][0] as f32, w[1][1] as f32, w[1][2] as f32],
                        kind: 1,
                        role: "travel".into(),
                        w: 0.2,
                        fan: cur_fan,
                        spd: t.speed as f32,
                    });
                }
            }
            _ => {}
        }
    }

    // Downsample gracefully only if huge so HTML stays fast & crisp
    if segs.len() > max_segs {
        let stride = (segs.len() as f64 / max_segs as f64).ceil() as usize;
        let mut thinned = Vec::with_capacity(max_segs);
        for (i, s) in segs.into_iter().enumerate() {
            if i % stride == 0 || s.kind == 1 {
                thinned.push(s);
            }
        }
        segs = thinned;
    }

    let stats = format!(
        "{} | {:.0}s S-curve | {} travels | {} collisions",
        if report.ok { "VERIFIED PASS" } else { "CHECK" },
        report.metrics.total_time_s,
        report.metrics.travel_count,
        report.metrics.collision_count,
    );

    VizScene {
        id: id.into(),
        title: title.into(),
        subtitle: subtitle.into(),
        badge: badge.into(),
        shroud_r: prog.machine.printhead.shroud_radius as f32,
        shroud_z: prog.machine.printhead.shroud_clearance_z as f32,
        cone_deg: prog.machine.printhead.cone_angle_deg as f32,
        stats,
        segs,
    }
}

fn main() {
    // 1. Zero-Travel Auxetic Lattice (real compiled Demo 2)
    let d2 = demo_2_zero_travel_auxetic();
    let s1 = extract_scene(
        "auxetic",
        "1. Unbroken Liquid Calligraphy",
        "Single continuous Eulerian stroke across a 6-layer auxetic lattice — 0 retractions, 0 travels, live 0.35→0.80 mm variable bead width.",
        "0 Travels • Variable Width",
        &d2.improved,
        6000,
    );

    // 2. 3D Non-Planar Stress Bracket (crisp 8-layer continuous-ribbon arch, stock-nozzle safe 1.3mm)
    let _d1 = demo_1_nonplanar_bracket();
    let bracket_viz = generate_nonplanar_stress_bracket(
        &MachineProfile::bambu_p1s(),
        64.0,
        22.0,
        2.4, // 8 layers @ 0.3mm: every single segment rendered unbroken, zero subsampling!
        3.5,
        0.30,
        1.3, // realistic stock-nozzle-safe non-planar arch
        true,
        true,
    );
    let s2 = extract_scene(
        "nonplanar",
        "2. 3D Non-Planar Continuous Ribbons",
        "Continuous curved zigzag ribbons + outer walls dancing in X, Y, and Z around two bolt holes, with 45° sloped Z-hops and live 3D shroud clearance.",
        "Non-Planar • Continuous Ribbons",
        &bracket_viz,
        50000,
    );

    // 3. Support-Free Floating Ledge & Fan-Pre-Ramped Bridge (real compiled Demo 3)
    let d3 = demo_3_support_free_overhang();
    let s3 = extract_scene(
        "overhang",
        "3. Floating Ledge & Pre-Cooled Bridge",
        "4-wall anchor piers, look-ahead fan pre-ramp to 100% before crossing open air, and a horizontal shelf grown sideways into thin air with zero supports.",
        "0 Supports • Look-Ahead Fan",
        &d3.improved,
        6000,
    );

    let scenes = vec![s1, s2, s3];
    let json = serde_json::to_string(&scenes).unwrap();
    std::fs::write("/tmp/pathcraft_viz_data.json", json).unwrap();
    eprintln!(
        "Exported {} scenes ({}, {}, {} segs)",
        scenes.len(),
        scenes[0].segs.len(),
        scenes[1].segs.len(),
        scenes[2].segs.len()
    );
}
