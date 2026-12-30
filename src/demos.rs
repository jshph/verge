//! Five flagship demonstrations and self-healing defect-patching workflow, each paired with
//! a real `TargetGeometry` so `ToolpathEnv` is immune to stub reward-hacking.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

use crate::env::{DefectAttribution, DefectReport, TaskSpec};
use crate::geometry::{circle_xy, fill_polygon, offset_polygon, rect_xy};
use crate::ir::{
    ExtrudePath, IRNode, KeepOutZone, PauseEvent, ProcessRecipe, Program, Provenance, Role,
    SegmentValue, StressField, TargetGeometry, Vec2, Vec3, dist2,
};
use crate::machine::MachineProfile;
use crate::optimizers::{
    build_auxetic_lattice_graph, generate_crashing_nonplanar_bracket,
    generate_nonplanar_stress_bracket, optimize_continuous_graph_stroke,
    plan_support_free_overhang,
};

#[derive(Debug, Clone)]
pub struct DemoBundle {
    pub improved: Program,
    pub baseline: Program,
    pub crashing: Option<Program>,
    pub spec: TaskSpec,
}

#[derive(Debug, Clone)]
pub struct SelfHealingBundle {
    pub defective: Program,
    pub defects: Vec<DefectReport>,
    pub spec: TaskSpec,
}

fn make_weights(entries: &[(&str, f64)]) -> HashMap<String, f64> {
    entries.iter().map(|&(k, v)| (k.to_string(), v)).collect()
}

/// Demo 1: Non-planar stress-aligned cantilever bracket with BrickLayers inner-wall stagger
/// vs. planar ±45° baseline + an intentionally crashing out-of-order variant.
pub fn demo_1_nonplanar_bracket() -> DemoBundle {
    let machine = MachineProfile::bambu_p1s();
    let length = 64.0;
    let width = 22.0;
    let height = 6.0;
    let hole_radius = 3.2;
    let lh = 0.20;

    let improved = generate_nonplanar_stress_bracket(
        &machine,
        length,
        width,
        height,
        hole_radius,
        lh,
        1.6,
        true,
        true,
    );
    let baseline = generate_nonplanar_stress_bracket(
        &machine,
        length,
        width,
        height,
        hole_radius,
        lh,
        0.0,
        false,
        false,
    );
    let crashing = Some(generate_crashing_nonplanar_bracket(&machine));

    // Sample target points across the bracket footprint (excluding the two ±22 mm bolt holes)
    let mut target_points = Vec::new();
    for &z in &[0.4, 2.0, 4.0, 5.8] {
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

    // Void centers inside both ±22 mm bolt holes that MUST stay empty
    let mut forbidden_points = Vec::new();
    for &z in &[0.4, 2.0, 4.0, 5.8] {
        forbidden_points.push([-22.0, 0.0, z]);
        forbidden_points.push([22.0, 0.0, z]);
    }

    let spec = TaskSpec {
        name: "demo_1_nonplanar_bracket".into(),
        description: "Cantilever bracket with curved non-planar stress-aligned infill and BrickLayers inner-wall stagger".into(),
        weights: make_weights(&[
            ("safety", 0.25),
            ("printability", 0.15),
            ("stress_alignment", 0.35),
            ("geometry_fidelity", 0.20),
            ("process_compliance", 0.05),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-32.0, -11.0, 0.2],
            bbox_max: [32.0, 11.0, 6.0],
            min_extrude_length_mm: 4000.0,
            target_points,
            forbidden_points,
            coverage_radius_mm: 3.5,
            required_features: vec![
                "bracket_outer_wall".into(),
                "bracket_inner_wall".into(),
                "bracket_infill".into(),
            ],
        }),
        stress_field: Some(StressField::CantileverArch {
            length: 64.0,
            height: 6.0,
            amp: 1.8,
        }),
    };

    DemoBundle {
        improved,
        baseline,
        crashing,
        spec,
    }
}

/// Demo 2: Zero-travel continuous Chinese-postman Eulerian tour of a re-entrant auxetic lattice
/// vs. naive edge-by-edge slicing with heavy travel/retraction overhead.
pub fn demo_2_zero_travel_auxetic() -> DemoBundle {
    let machine = MachineProfile::bambu_a1_mini();
    let (nodes_xy, edges) = build_auxetic_lattice_graph(4, 3, 14.0, 12.0);
    let tour = optimize_continuous_graph_stroke(&nodes_xy, &edges);

    let lh = 0.20;
    let lw = 0.44;
    let n_layers = 10usize;

    // Improved: ONE continuous helical-transition stroke across all layers -> 0 travels, 0 retractions!
    let mut continuous_pts: Vec<Vec3> = Vec::with_capacity(tour.len() * n_layers);
    for k in 0..n_layers {
        let z_curr = (k + 1) as f64 * lh;
        let z_prev = k as f64 * lh;
        for (step_idx, &v_idx) in tour.iter().enumerate() {
            let p = nodes_xy[v_idx];
            if k > 0 && step_idx == 0 {
                // Already at the exact same XY from the end of the previous Eulerian circuit
                continue;
            }
            let z = if k > 0 && step_idx == 1 {
                // Smooth ramp up to the new layer height on the first strut
                0.5 * (z_prev + z_curr)
            } else {
                z_curr
            };
            continuous_pts.push([p[0], p[1], z]);
        }
    }

    let improved_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(48.0),
        travel_speed: 180.0,
        retract_distance: 0.0,
        wipe_distance: 0.0,
        z_hop: 0.0,
        fan_speed: 100.0,
        accel: Some(5000.0),
        pressure_advance: Some(0.03),
        ..ProcessRecipe::default()
    };

    let improved = Program::new(
        vec![IRNode::Extrude(ExtrudePath::new(
            continuous_pts,
            Role::OuterWall,
            improved_recipe,
            Provenance::new("auxetic_lattice", Some(0)).with_tag("continuous_eulerian_zero_travel"),
            false,
        ))],
        machine.clone(),
    );

    // Baseline: naive edge-by-edge printing with travel moves between disjoint struts
    let baseline_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(48.0),
        travel_speed: 180.0,
        retract_distance: 0.8,
        fan_speed: 100.0,
        ..ProcessRecipe::default()
    };
    let mut baseline_nodes = Vec::with_capacity(edges.len() * n_layers);
    for k in 0..n_layers {
        let z = (k + 1) as f64 * lh;
        for &(u, v) in &edges {
            let a = nodes_xy[u];
            let b = nodes_xy[v];
            baseline_nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[a[0], a[1], z], [b[0], b[1], z]],
                Role::OuterWall,
                baseline_recipe.clone(),
                Provenance::new("auxetic_lattice", Some(k)).with_tag("naive_edge_by_edge"),
                false,
            )));
        }
    }
    let baseline = Program::new(baseline_nodes, machine);

    let mut target_points = Vec::new();
    for &z in &[0.2, 1.0, 2.0] {
        for &p in &nodes_xy {
            target_points.push([p[0], p[1], z]);
        }
    }

    let spec = TaskSpec {
        name: "demo_2_zero_travel_auxetic".into(),
        description: "Continuous zero-travel Chinese-postman Eulerian tour of a re-entrant auxetic mesh".into(),
        weights: make_weights(&[
            ("safety", 0.15),
            ("printability", 0.15),
            ("travel_efficiency", 0.35),
            ("stringing", 0.15),
            ("geometry_fidelity", 0.15),
            ("process_compliance", 0.05),
        ]),
        require_zero_travels: true,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-28.0, -18.0, 0.2],
            bbox_max: [28.0, 18.0, 2.0],
            min_extrude_length_mm: 1500.0,
            target_points,
            forbidden_points: vec![],
            coverage_radius_mm: 2.0,
            required_features: vec!["auxetic_lattice".into()],
        }),
        stress_field: None,
    };

    DemoBundle {
        improved,
        baseline,
        crashing: None,
        spec,
    }
}

/// Demo 3: Support-free overhang with multi-wall anchor piers, fan-pre-ramped 24 mm bridge,
/// and `0.78 * line_width` sideways concentric ledge vs. naive unanchored overhang.
pub fn demo_3_support_free_overhang() -> DemoBundle {
    let machine = MachineProfile::bambu_p1s();
    let improved = plan_support_free_overhang(&machine, true);
    let baseline = plan_support_free_overhang(&machine, false);

    let mut target_points = Vec::new();
    // Piers
    for &z in &[0.4, 3.0, 5.8] {
        for &x in &[-18.0, -14.0, 14.0, 18.0] {
            for &y in &[-5.0, 0.0, 5.0] {
                target_points.push([x, y, z]);
            }
        }
    }
    // Bridge
    for &x in &[-10.0, -5.0, 0.0, 5.0, 10.0] {
        for &y in &[-4.0, 0.0, 4.0] {
            target_points.push([x, y, 6.2]);
        }
    }
    // Overhang ledge
    for &x in &[-16.0, -8.0, 0.0, 8.0, 16.0] {
        for &y in &[10.0, 16.0, 22.0] {
            target_points.push([x, y, 6.6]);
        }
    }

    let spec = TaskSpec {
        name: "demo_3_support_free_overhang".into(),
        description: "Multi-wall anchor piers, fan-pre-ramped 24 mm bridge, and 0.78*lw sideways concentric support-free ledge".into(),
        weights: make_weights(&[
            ("safety", 0.20),
            ("printability", 0.40),
            ("thermal", 0.15),
            ("geometry_fidelity", 0.20),
            ("process_compliance", 0.05),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-20.0, -7.0, 0.2],
            bbox_max: [20.0, 23.0, 7.0],
            min_extrude_length_mm: 1500.0,
            target_points,
            forbidden_points: vec![[0.0, 0.0, 2.0], [0.0, 0.0, 4.0]],
            coverage_radius_mm: 3.5,
            required_features: vec![
                "pier_left".into(),
                "pier_right".into(),
                "overhang_bridge".into(),
                "support_free_ledge".into(),
            ],
        }),
        stress_field: None,
    };

    DemoBundle {
        improved,
        baseline,
        crashing: None,
        spec,
    }
}

fn build_textured_enclosure_perimeter(
    half_x: f64,
    half_y: f64,
    z: f64,
    amp: f64,
    layer_idx: usize,
) -> Vec<Vec3> {
    let mut pts = Vec::new();
    let step = 1.5;
    let phase = (layer_idx as f64) * 0.6;

    // Bottom edge: (-half_x, -half_y) -> (+half_x, -half_y)
    let nx = ((2.0 * half_x) / step).ceil() as usize;
    for i in 0..nx {
        let t = i as f64 / nx as f64;
        let x = -half_x + 2.0 * half_x * t;
        pts.push([x, -half_y, z]);
    }

    // Right grip edge (with micro-wave texture): (+half_x, -half_y) -> (+half_x, +half_y)
    let ny = ((2.0 * half_y) / step).ceil() as usize;
    for i in 0..ny {
        let t = i as f64 / ny as f64;
        let y = -half_y + 2.0 * half_y * t;
        let wave = amp * (2.0 * PI * t * 6.0 + phase).sin();
        pts.push([half_x + wave, y, z]);
    }

    // Top edge: (+half_x, +half_y) -> (-half_x, +half_y)
    for i in 0..nx {
        let t = i as f64 / nx as f64;
        let x = half_x - 2.0 * half_x * t;
        pts.push([x, half_y, z]);
    }

    // Left grip edge (with micro-wave texture): (-half_x, +half_y) -> (-half_x, -half_y)
    for i in 0..ny {
        let t = i as f64 / ny as f64;
        let y = half_y - 2.0 * half_y * t;
        let wave = amp * (2.0 * PI * t * 6.0 + phase).sin();
        pts.push([-half_x - wave, y, z]);
    }

    pts
}

fn build_enclosure_program(machine: &MachineProfile, improved: bool) -> Program {
    let lh = 0.20;
    let lw = 0.42;
    let half_x = 30.0;
    let half_y = 22.0;

    let keepout = KeepOutZone {
        name: "pcb_keepout".into(),
        polygon_xy: rect_xy(-16.0, 16.0, -10.0, 10.0),
        z_min: 0.7,
        z_max: 10.0,
    };

    let mut nodes = Vec::new();
    let outer_rect = rect_xy(-half_x, half_x, -half_y, half_y);
    let inner_wall_polys = offset_polygon(&outer_rect, -1.5 * lw, 2.0);
    let optical_window = rect_xy(-14.0, 14.0, -8.0, 8.0);

    // Base layers (z = 0.2, 0.4 — below keepout z_min = 0.5) including optical window
    for k in 0..2 {
        let z = (k + 1) as f64 * lh;
        let wall_pts: Vec<Vec3> = outer_rect.iter().map(|p| [p[0], p[1], z]).collect();
        let base_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(35.0),
            fan_speed: 0.0,
            ..ProcessRecipe::default()
        };
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            wall_pts,
            Role::OuterWall,
            base_recipe.clone(),
            Provenance::new("enclosure_base", Some(k)),
            true,
        )));

        // Inner wall base so layer 2 inner wall is supported from the bed
        for poly in &inner_wall_polys {
            let pts: Vec<Vec3> = poly.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::InnerWall,
                base_recipe.clone(),
                Provenance::new("enclosure_inner_wall", Some(k)),
                true,
            )));
        }

        // Boss base columns from layer 0 so top alignment bosses are fully supported
        for &c in &[[-24.0, -16.0], [24.0, -16.0], [24.0, 16.0], [-24.0, 16.0]] {
            let ring = circle_xy(c[0], c[1], 2.5, 20);
            let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::InnerWall,
                base_recipe.clone(),
                Provenance::new("top_alignment_boss", Some(k)),
                true,
            )));
        }

        // Optical window fill
        let opt_segs = fill_polygon(&optical_window, &[], lw * 0.98, 0.0, true);
        let opt_recipe = if improved {
            ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(20.0),
                fan_speed: 20.0,
                nozzle_temp: 225.0,
                flow_ratio: 1.03,
                wipe_distance: 1.5,
                ..ProcessRecipe::default()
            }
        } else {
            ProcessRecipe {
                line_width: SegmentValue::Scalar(lw),
                layer_height: SegmentValue::Scalar(lh),
                print_speed: SegmentValue::Scalar(90.0),
                fan_speed: 100.0,
                nozzle_temp: 210.0,
                flow_ratio: 0.98,
                ..ProcessRecipe::default()
            }
        };
        let opt_role = if improved { Role::Optical } else { Role::Infill };
        for seg in opt_segs {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[seg[0][0], seg[0][1], z], [seg[1][0], seg[1][1], z]],
                opt_role,
                opt_recipe.clone(),
                Provenance::new("optical_window", Some(k)),
                false,
            )));
        }
    }

    // Enclosure walls: z = 0.6 .. 5.0 (layers 2..25)
    let wall_top_layer = 25usize;
    for k in 2..wall_top_layer {
        if improved && k == 10 {
            // Mid-print pause to insert captive PCB / sensor assembly into the keep-out cavity
            nodes.push(IRNode::Pause(PauseEvent {
                reason: "Insert captive PCB and M3 brass nuts".into(),
                park_xy: [-80.0, 80.0],
                park_z_lift: 15.0,
                message: "Insert PCB into cavity and resume".into(),
                provenance: Provenance::new("pcb_insert_pause", Some(k)),
            }));
        }

        let z = (k + 1) as f64 * lh;
        let tex_amp = if improved { 0.18 } else { 0.0 };
        let outer_pts = build_textured_enclosure_perimeter(half_x, half_y, z, tex_amp, k);
        let tex_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if improved { 35.0 } else { 75.0 }),
            fan_speed: 100.0,
            wipe_distance: if improved { 1.5 } else { 0.0 },
            scarf_seam_length: if improved { 3.0 } else { 0.0 },
            z_hop: if improved { 0.4 } else { 0.0 },
            ..ProcessRecipe::default()
        };
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            outer_pts,
            if improved {
                Role::Texture
            } else {
                Role::OuterWall
            },
            tex_recipe,
            Provenance::new("grip_texture", Some(k)).with_tag(if improved {
                "micro_wave_018mm"
            } else {
                "flat_wall"
            }),
            true,
        )));

        let inner_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(65.0),
            fan_speed: 100.0,
            z_hop: if improved { 0.4 } else { 0.0 },
            ..ProcessRecipe::default()
        };
        for poly in &inner_wall_polys {
            let pts: Vec<Vec3> = poly.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::InnerWall,
                inner_recipe.clone(),
                Provenance::new("enclosure_inner_wall", Some(k)),
                true,
            )));
        }

        // Continue alignment boss columns through the wall height
        for &c in &[[-24.0, -16.0], [24.0, -16.0], [24.0, 16.0], [-24.0, 16.0]] {
            let ring = circle_xy(c[0], c[1], 2.5, 20);
            let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::InnerWall,
                inner_recipe.clone(),
                Provenance::new("top_alignment_boss", Some(k)),
                true,
            )));
        }
    }

    // Top alignment bosses: z = 5.2 .. 6.0 (layers 25..30)
    // Improved visits them cyclically around the perimeter (never crossing the central keep-out).
    // Baseline visits them diagonally, cutting directly across the PCB keep-out zone!
    let boss_centers: [Vec2; 4] = if improved {
        [[-24.0, -16.0], [24.0, -16.0], [24.0, 16.0], [-24.0, 16.0]]
    } else {
        [[-24.0, -16.0], [24.0, 16.0], [-24.0, 16.0], [24.0, -16.0]]
    };

    let boss_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(30.0),
        fan_speed: 100.0,
        retract_distance: 0.8,
        wipe_distance: if improved { 1.5 } else { 0.0 },
        z_hop: if improved { 0.4 } else { 0.0 },
        ..ProcessRecipe::default()
    };

    for k in wall_top_layer..(wall_top_layer + 5) {
        let z = (k + 1) as f64 * lh;
        for &c in &boss_centers {
            let ring = circle_xy(c[0], c[1], 2.5, 20);
            let pts: Vec<Vec3> = ring.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                boss_recipe.clone(),
                Provenance::new("top_alignment_boss", Some(k)),
                true,
            )));
        }
    }

    Program::new(nodes, machine.clone()).with_keepouts(vec![keepout])
}

/// Demo 4: Multi-process electronics enclosure with `KeepOutZone` at `z_min = 0.5`,
/// mid-print `PauseEvent`, `Role::Optical` window, gentle `Role::Texture` micro-wave grip
/// (`amp = 0.18`), and keep-out-clean top alignment bosses.
pub fn demo_4_multiprocess_enclosure() -> DemoBundle {
    let machine = MachineProfile::bambu_p1s();
    let improved = build_enclosure_program(&machine, true);
    let baseline = build_enclosure_program(&machine, false);

    let mut target_points = Vec::new();
    // Optical window base
    for &x in &[-10.0, 0.0, 10.0] {
        for &y in &[-5.0, 0.0, 5.0] {
            target_points.push([x, y, 0.4]);
        }
    }
    // Perimeter walls
    for &z in &[1.0, 3.0, 5.0] {
        for &x in &[-30.0, 0.0, 30.0] {
            target_points.push([x, -22.0, z]);
            target_points.push([x, 22.0, z]);
        }
        for &y in &[-11.0, 0.0, 11.0] {
            target_points.push([-30.0, y, z]);
            target_points.push([30.0, y, z]);
        }
    }
    // Top alignment bosses
    for &[bx, by] in &[[-24.0, -16.0], [24.0, -16.0], [24.0, 16.0], [-24.0, 16.0]] {
        target_points.push([bx, by, 5.6]);
    }

    let spec = TaskSpec {
        name: "demo_4_multiprocess_enclosure".into(),
        description: "Multi-process enclosure with PCB keep-out zone, mid-print pause, optical window, micro-wave grip texture, and alignment bosses".into(),
        weights: make_weights(&[
            ("safety", 0.25),
            ("printability", 0.20),
            ("stringing", 0.15),
            ("thermal", 0.10),
            ("geometry_fidelity", 0.15),
            ("process_compliance", 0.15),
        ]),
        require_zero_travels: false,
        require_keepout_clean: true,
        require_pause: true,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-30.0, -22.0, 0.2],
            bbox_max: [30.0, 22.0, 6.0],
            min_extrude_length_mm: 2500.0,
            target_points,
            forbidden_points: vec![
                [0.0, 0.0, 2.6],
                [-6.0, 0.0, 2.6],
                [6.0, 0.0, 2.6],
                [0.0, 0.0, 4.2],
                [-6.0, 0.0, 4.2],
                [6.0, 0.0, 4.2],
            ],
            coverage_radius_mm: 3.5,
            required_features: vec![
                "optical_window".into(),
                "grip_texture".into(),
                "top_alignment_boss".into(),
            ],
        }),
        stress_field: None,
    };

    DemoBundle {
        improved,
        baseline,
        crashing: None,
        spec,
    }
}

/// Demo 5: Closed-loop self-healing print with 3 localized defects (seam blob, bridge sag,
/// and top-boss under-extrusion/ringing) ready for provenance attribution and targeted patching.
pub fn demo_5_self_healing_loop() -> SelfHealingBundle {
    let machine = MachineProfile::bambu_p1s();
    let lh = 0.20;
    let lw = 0.42;
    let mut nodes = Vec::new();

    let housing_rect = rect_xy(-24.0, 24.0, -16.0, 16.0);

    // 1. Housing outer walls (z = 0.2 .. 4.0) with defective seam/retract settings
    let bad_wall_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(110.0),
        retract_distance: 0.0,
        wipe_distance: 0.0,
        scarf_seam_length: 0.0,
        fan_speed: 80.0,
        ..ProcessRecipe::default()
    };

    let boss_ring = circle_xy(-14.0, 8.0, 4.0, 24);
    let boss_base_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(55.0),
        wipe_distance: 2.0,
        fan_speed: 100.0,
        ..ProcessRecipe::default()
    };

    for k in 0..20 {
        let z = (k + 1) as f64 * lh;
        let pts: Vec<Vec3> = housing_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            bad_wall_recipe.clone(),
            Provenance::new("housing_outer_wall", Some(k)).with_tag("defective_seam"),
            true,
        )));
        // Support column for top_detail_boss from layer 0 (creates real visible cross-travels!)
        let bpts: Vec<Vec3> = boss_ring.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            bpts,
            Role::InnerWall,
            boss_base_recipe.clone(),
            Provenance::new("top_detail_boss", Some(k)).with_tag("boss_support_column"),
            true,
        )));
    }

    // 2. Front bridge span at z = 4.0 .. 4.4 with defective cooling and speed
    let bad_bridge_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(95.0),
        fan_speed: 15.0,
        fan_lead_time: 0.0,
        flow_ratio: 1.06,
        ..ProcessRecipe::default()
    };

    for k in 20..22 {
        let z = (k + 1) as f64 * lh;
        let bpts: Vec<Vec3> = boss_ring.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            bpts,
            Role::InnerWall,
            boss_base_recipe.clone(),
            Provenance::new("top_detail_boss", Some(k)).with_tag("boss_support_column"),
            true,
        )));
        let mut y = -16.0;
        while y <= -13.0 + 1e-6 {
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                vec![[-14.0, y, z], [14.0, y, z]],
                Role::Bridge,
                bad_bridge_recipe.clone(),
                Provenance::new("front_bridge_span", Some(k)).with_tag("defective_bridge"),
                false,
            )));
            y += lw * 1.1;
        }
    }

    // 3. Top detail boss at (-14.0, 8.0), z = 4.6 .. 6.0 with under-extrusion & ringing
    let bad_boss_recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(120.0),
        flow_ratio: 0.82,
        accel: Some(10000.0),
        fan_speed: 100.0,
        wipe_distance: 2.0,
        ..ProcessRecipe::default()
    };

    for k in 22..30 {
        let z = (k + 1) as f64 * lh;
        let pts: Vec<Vec3> = boss_ring.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            bad_boss_recipe.clone(),
            Provenance::new("top_detail_boss", Some(k)).with_tag("defective_underextrusion"),
            true,
        )));
    }

    let defective = Program::new(nodes, machine);

    let defects = vec![
        DefectReport {
            location_xyz: [24.0, 0.0, 2.0],
            defect_type: "seam_blob".into(),
            description: "Visible seam blob and stringing along right housing outer wall".into(),
        },
        DefectReport {
            location_xyz: [0.0, -15.0, 4.2],
            defect_type: "bridge_sag".into(),
            description: "Drooping and sagging strands across front bridge span".into(),
        },
        DefectReport {
            location_xyz: [-14.0, 8.0, 5.4],
            defect_type: "under_extrusion".into(),
            description: "Gaps and ghosting on top detail boss".into(),
        },
    ];

    let mut target_points = Vec::new();
    for &z in &[0.6, 2.0, 3.8] {
        for &x in &[-24.0, 0.0, 24.0] {
            target_points.push([x, -16.0, z]);
            target_points.push([x, 16.0, z]);
        }
        target_points.push([-24.0, 0.0, z]);
        target_points.push([24.0, 0.0, z]);
    }
    for &x in &[-10.0, 0.0, 10.0] {
        target_points.push([x, -15.0, 4.2]);
    }
    target_points.push([-14.0, 8.0, 5.4]);

    let spec = TaskSpec {
        name: "demo_5_self_healing_loop".into(),
        description: "Closed-loop defect attribution and semantic IR recipe patching".into(),
        weights: make_weights(&[
            ("safety", 0.20),
            ("printability", 0.30),
            ("stringing", 0.25),
            ("thermal", 0.10),
            ("geometry_fidelity", 0.15),
        ]),
        require_zero_travels: false,
        require_keepout_clean: false,
        require_pause: false,
        target_geometry: Some(TargetGeometry {
            bbox_min: [-24.0, -16.0, 0.2],
            bbox_max: [24.0, 16.0, 6.0],
            min_extrude_length_mm: 1500.0,
            target_points,
            forbidden_points: vec![],
            coverage_radius_mm: 4.0,
            required_features: vec![
                "housing_outer_wall".into(),
                "front_bridge_span".into(),
                "top_detail_boss".into(),
            ],
        }),
        stress_field: None,
    };

    SelfHealingBundle {
        defective,
        defects,
        spec,
    }
}

/// Apply targeted semantic IR recipe patches to every node/feature identified by
/// `DefectAttribution` reports.
pub fn apply_self_healing_patch(program: &Program, attributions: &[DefectAttribution]) -> Program {
    let mut patched = program.clone();

    for attr in attributions {
        let mut target_indices: HashSet<usize> = attr.node_indices.iter().copied().collect();
        if let Some(ref fid) = attr.feature_id {
            for (idx, node) in patched.nodes.iter().enumerate() {
                if node.provenance().feature_id == *fid {
                    target_indices.insert(idx);
                }
            }
        }

        let knobs_lower: Vec<String> = attr
            .suggested_knobs
            .iter()
            .map(|k| k.to_lowercase())
            .collect();
        let has_knob = |needle: &str| knobs_lower.iter().any(|k| k.contains(needle));

        let fix_seam = has_knob("seam")
            || has_knob("scarf")
            || has_knob("blob")
            || has_knob("retract")
            || has_knob("wipe")
            || has_knob("string");
        let fix_bridge = has_knob("fan")
            || has_knob("cool")
            || has_knob("bridge")
            || has_knob("overhang")
            || has_knob("sag")
            || has_knob("droop");
        let fix_flow = has_knob("flow") || has_knob("extrusion") || has_knob("under");
        let fix_speed = has_knob("speed") || has_knob("accel") || has_knob("ring") || has_knob("ghost");
        let fix_zhop = has_knob("z_hop") || has_knob("zhop") || has_knob("collision");
        let any_specific = fix_seam || fix_bridge || fix_flow || fix_speed || fix_zhop;

        for idx in target_indices {
            let Some(node) = patched.nodes.get_mut(idx) else {
                continue;
            };
            match node {
                IRNode::Extrude(path) => {
                    let r = &mut path.recipe;
                    if fix_seam {
                        r.retract_distance = r.retract_distance.max(0.8);
                        r.wipe_distance = r.wipe_distance.max(2.0);
                        r.wipe_while_retracting = true;
                        r.scarf_seam_length = r.scarf_seam_length.max(4.0);
                        r.print_speed = r.print_speed.scaled(0.60, 25.0);
                    }
                    if fix_bridge {
                        r.fan_speed = 100.0;
                        r.fan_lead_time = r.fan_lead_time.max(1.2);
                        r.print_speed = SegmentValue::Scalar(r.print_speed.mean().min(22.0));
                        r.flow_ratio = r.flow_ratio.min(0.94);
                    }
                    if fix_flow {
                        r.flow_ratio = (r.flow_ratio * 1.22).clamp(1.0, 1.06);
                    }
                    if fix_speed {
                        r.print_speed = r.print_speed.scaled(0.50, 25.0);
                        r.accel = Some(r.accel.unwrap_or(4000.0).min(3000.0));
                    }
                    if fix_zhop {
                        r.z_hop = r.z_hop.max(0.6);
                    }

                    // Role-based fallback if suggested_knobs didn't match a specific keyword
                    if !any_specific {
                        match path.role {
                            Role::Bridge | Role::Overhang | Role::SupportFreeLedge => {
                                r.fan_speed = 100.0;
                                r.fan_lead_time = r.fan_lead_time.max(1.2);
                                r.print_speed = SegmentValue::Scalar(22.0);
                                r.flow_ratio = 0.94;
                            }
                            Role::OuterWall | Role::Texture | Role::Optical => {
                                r.retract_distance = r.retract_distance.max(0.8);
                                r.wipe_distance = r.wipe_distance.max(2.0);
                                r.scarf_seam_length = r.scarf_seam_length.max(4.0);
                                r.print_speed = r.print_speed.scaled(0.55, 25.0);
                                r.flow_ratio = r.flow_ratio.max(1.0);
                                r.accel = Some(r.accel.unwrap_or(4000.0).min(3000.0));
                            }
                            _ => {
                                r.print_speed = r.print_speed.scaled(0.70, 25.0);
                                r.flow_ratio = r.flow_ratio.max(1.0);
                                r.fan_speed = r.fan_speed.max(80.0);
                            }
                        }
                    }

                    if !path.provenance.notes.is_empty() {
                        path.provenance.notes.push_str("; ");
                    }
                    path.provenance.notes.push_str("self_healed");
                }
                IRNode::Travel(tr) => {
                    if fix_seam || !any_specific {
                        tr.retract = true;
                        tr.retract_distance = tr.retract_distance.max(0.8);
                    }
                }
                _ => {}
            }
        }
    }

    patched
        .metadata
        .insert("self_healing_applied".into(), "true".into());
    patched
}
