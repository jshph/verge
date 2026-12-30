#![allow(dead_code)]
//! Test-only benchmark fixtures and flagship demo builders moved out of the core library.

use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_4, PI};

use pathcraft::env::{DefectAttribution, DefectReport, TaskSpec};
use pathcraft::geometry::{
    circle_xy, fill_polygon, offset_polygon, optimize_continuous_graph_stroke, rect_xy,
    segment_intersects_polygon,
};
use pathcraft::ir::{
    ExtrudePath, IRNode, KeepOutZone, PauseEvent, ProcessRecipe, Program, Provenance, Role,
    SegmentValue, StressField, TargetGeometry, Vec2, Vec3, dist2,
};
use pathcraft::machine::MachineProfile;

// ---------------------------------------------------------------------------
// Demo-only geometry & toolpath builders (formerly in src/optimizers.rs)
// ---------------------------------------------------------------------------

/// Subdivide a 2D polyline so no segment exceeds `max_seg_len` mm.
fn resample_polyline_2d(pts: &[Vec2], max_seg_len: f64, closed: bool) -> Vec<Vec2> {
    if pts.len() < 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(pts.len() * 2);
    let n_edges = if closed { pts.len() } else { pts.len() - 1 };
    for i in 0..n_edges {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let d = dist2(a, b);
        if i == 0 {
            out.push(a);
        }
        if d > 1e-9 {
            let steps = (d / max_seg_len).ceil().max(1.0) as usize;
            for s in 1..=steps {
                let t = s as f64 / steps as f64;
                out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
            }
        }
    }
    out
}

#[inline]
fn arch_profile(x: f64, half_len: f64) -> f64 {
    let u = (x / half_len).clamp(-1.0, 1.0);
    0.5 * (1.0 + (PI * u).cos())
}

#[inline]
fn arch_slope_dx(x: f64, half_len: f64) -> f64 {
    let u = (x / half_len).clamp(-1.0, 1.0);
    -0.5 * (PI / half_len) * (PI * u).sin()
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

/// Lift a 2D polyline onto a curved non-planar surface and compute per-segment layer heights
/// and optional 3D longitudinal stress directions.
fn lift_to_surface(
    pts_2d: &[Vec2],
    base_z: f64,
    prev_base_z: f64,
    eff_amp: f64,
    ramp_curr: f64,
    ramp_prev: f64,
    z_offset: f64,
    half_len: f64,
    max_lh: f64,
) -> (Vec<Vec3>, Vec<f64>, Vec<Vec3>) {
    let mut pts_3d = Vec::with_capacity(pts_2d.len());
    for &p in pts_2d {
        let z = base_z + eff_amp * ramp_curr * arch_profile(p[0], half_len) + z_offset;
        pts_3d.push([p[0], p[1], z]);
    }
    let n_segs = pts_3d.len().saturating_sub(1);
    let mut seg_lh = Vec::with_capacity(n_segs);
    let mut stress = Vec::with_capacity(n_segs);
    for w in pts_3d.windows(2) {
        let xm = 0.5 * (w[0][0] + w[1][0]);
        let a = arch_profile(xm, half_len);
        let z_curr = base_z + eff_amp * ramp_curr * a;
        let z_prev = prev_base_z + eff_amp * ramp_prev * a;
        let lh = (z_curr - z_prev).clamp(0.06, max_lh);
        seg_lh.push(lh);

        let dz_dx = eff_amp * ramp_curr * arch_slope_dx(xm, half_len);
        stress.push(normalize3([1.0, 0.0, dz_dx]));
    }
    (pts_3d, seg_lh, stress)
}

/// Generate a cantilever stress bracket with two bolt holes (`x = ±22`), optional curved
/// non-planar arch (clamped within `machine.printhead.shroud_clearance_z`), longitudinal
/// load-bearing infill with 3D `stress_direction`, and optional BrickLayers half-layer stagger
/// on inner walls (printed after infill).
#[allow(clippy::too_many_arguments)]
pub fn generate_nonplanar_stress_bracket(
    machine: &MachineProfile,
    length: f64,
    width: f64,
    height: f64,
    hole_radius: f64,
    layer_height: f64,
    nonplanar_amp: f64,
    brick_stagger: bool,
    nonplanar: bool,
) -> Program {
    let half_l = length * 0.5;
    let half_w = width * 0.5;
    let lw = (machine.nozzle_diameter * 1.05).max(0.40);
    let max_lh = (machine.nozzle_diameter * 0.80).max(layer_height);

    // Clamp non-planar arch amplitude safely inside printhead shroud clearance.
    let max_safe_amp = (machine.printhead.shroud_clearance_z - 0.8).max(0.0);
    let eff_amp = if nonplanar {
        nonplanar_amp.clamp(0.0, max_safe_amp)
    } else {
        0.0
    };

    // Z-hop clears the curved dome when nonplanar=true.
    let z_hop = if nonplanar { eff_amp + 0.4 } else { 0.0 };

    let hole_x = if half_l >= 22.0 + hole_radius + 1.5 {
        22.0
    } else {
        (half_l * 0.62).max(hole_radius + 2.0)
    };

    let n_layers = ((height / layer_height).round() as usize).max(2);
    let outer_rect = rect_xy(-half_l, half_l, -half_w, half_w);
    let outer_wall_polys = offset_polygon(&outer_rect, -0.5 * lw, 2.0);
    let inner_wall_polys = offset_polygon(&outer_rect, -1.5 * lw, 2.0);
    let infill_bound_polys = offset_polygon(&outer_rect, -2.2 * lw, 2.0);

    let hole_centers = [[-hole_x, 0.0], [hole_x, 0.0]];
    let hole_outer_polys: Vec<Vec<Vec2>> = hole_centers
        .iter()
        .map(|c| circle_xy(c[0], c[1], hole_radius + 0.5 * lw, 24))
        .collect();
    let hole_inner_polys: Vec<Vec<Vec2>> = hole_centers
        .iter()
        .map(|c| circle_xy(c[0], c[1], hole_radius + 1.5 * lw, 24))
        .collect();
    let infill_holes: Vec<Vec<Vec2>> = hole_centers
        .iter()
        .map(|c| circle_xy(c[0], c[1], hole_radius + 2.1 * lw, 20))
        .collect();

    let mut nodes = Vec::new();
    let max_seg_len = if nonplanar { 2.0 } else { 10.0 };

    for k in 0..n_layers {
        let base_z = (k + 1) as f64 * layer_height;
        let prev_base_z = k as f64 * layer_height;
        let ramp_curr = if nonplanar && k > 0 {
            k as f64 / (n_layers - 1) as f64
        } else {
            0.0
        };
        let ramp_prev = if nonplanar && k > 1 {
            (k - 1) as f64 / (n_layers - 1) as f64
        } else {
            0.0
        };

        let make_recipe = |speed: f64, seg_lh: Vec<f64>, scarf: f64, fan: f64| ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: if nonplanar {
                SegmentValue::PerSegment(seg_lh)
            } else {
                SegmentValue::Scalar(layer_height)
            },
            print_speed: SegmentValue::Scalar(speed),
            travel_speed: 200.0,
            retract_distance: 0.8,
            retract_speed: 40.0,
            unretract_speed: 35.0,
            wipe_distance: if nonplanar { 1.5 } else { 0.0 },
            wipe_while_retracting: true,
            z_hop,
            fan_speed: if k == 0 { 0.0 } else { fan },
            fan_lead_time: 0.0,
            nozzle_temp: 215.0,
            bed_temp: 60.0,
            flow_ratio: 1.0,
            accel: Some(if nonplanar { 5000.0 } else { 7000.0 }),
            pressure_advance: Some(0.03),
            scarf_seam_length: scarf,
            ..ProcessRecipe::default()
        };

        // 1. Outer perimeter walls
        for poly in &outer_wall_polys {
            let dense = resample_polyline_2d(poly, max_seg_len, true);
            if dense.len() < 2 {
                continue;
            }
            let (pts_3d, seg_lh, stress) = lift_to_surface(
                &dense,
                base_z,
                prev_base_z,
                eff_amp,
                ramp_curr,
                ramp_prev,
                0.0,
                half_l,
                max_lh,
            );
            let recipe = make_recipe(
                if k == 0 { 30.0 } else { 55.0 },
                seg_lh,
                if nonplanar { 4.0 } else { 0.0 },
                100.0,
            );
            let prov = Provenance::new("bracket_outer_wall", Some(k)).with_tag(if nonplanar {
                "nonplanar_arch"
            } else {
                "planar_baseline"
            });
            nodes.push(IRNode::Extrude(
                ExtrudePath::new(pts_3d, Role::OuterWall, recipe, prov, true).with_stress(stress),
            ));
        }

        // Bolt hole outer walls
        for (h_idx, hole) in hole_outer_polys.iter().enumerate() {
            let dense = resample_polyline_2d(hole, max_seg_len, true);
            if dense.len() < 2 {
                continue;
            }
            let (pts_3d, seg_lh, _) = lift_to_surface(
                &dense,
                base_z,
                prev_base_z,
                eff_amp,
                ramp_curr,
                ramp_prev,
                0.0,
                half_l,
                max_lh,
            );
            let recipe = make_recipe(
                if k == 0 { 28.0 } else { 45.0 },
                seg_lh,
                if nonplanar { 2.5 } else { 0.0 },
                100.0,
            );
            let prov = Provenance::new(format!("bolt_hole_{h_idx}"), Some(k));
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts_3d,
                Role::OuterWall,
                recipe,
                prov,
                true,
            )));
        }

        // 2. Load-bearing infill (longitudinal 0° when nonplanar, ±45° when planar)
        let infill_angle = if nonplanar {
            0.0
        } else if k % 2 == 0 {
            FRAC_PI_4
        } else {
            -FRAC_PI_4
        };
        let infill_spacing = if k == 0 || k + 1 == n_layers {
            lw * 1.05
        } else {
            lw * 2.2
        };

        for bound in &infill_bound_polys {
            let segments = fill_polygon(bound, &infill_holes, infill_spacing, infill_angle, false);
            // Chain adjacent zigzag segments into continuous curved ribbons whenever they connect
            // cleanly without crossing a bolt hole (cuts non-planar Z-hop travels by ~8-10x!).
            let max_connect = infill_spacing * 2.6;
            let mut ribbons: Vec<Vec<Vec2>> = Vec::new();
            for seg in segments {
                if dist2(seg[0], seg[1]) < 0.3 {
                    continue;
                }
                let dense = resample_polyline_2d(&seg, max_seg_len, false);
                if dense.len() < 2 {
                    continue;
                }
                let can_chain = ribbons.last().map_or(false, |cur| {
                    let prev_end = *cur.last().unwrap();
                    let next_start = dense[0];
                    if dist2(prev_end, next_start) > max_connect {
                        return false;
                    }
                    // Ensure the short connector doesn't cross inside any bolt hole
                    !infill_holes
                        .iter()
                        .any(|h| segment_intersects_polygon(prev_end, next_start, h))
                });
                if can_chain {
                    let cur = ribbons.last_mut().unwrap();
                    cur.extend_from_slice(&dense);
                } else {
                    ribbons.push(dense);
                }
            }

            for ribbon in ribbons {
                if ribbon.len() < 2 {
                    continue;
                }
                let (pts_3d, seg_lh, stress) = lift_to_surface(
                    &ribbon,
                    base_z,
                    prev_base_z,
                    eff_amp,
                    ramp_curr,
                    ramp_prev,
                    0.0,
                    half_l,
                    max_lh,
                );
                let recipe = make_recipe(if k == 0 { 35.0 } else { 85.0 }, seg_lh, 0.0, 100.0);
                let prov = Provenance::new("bracket_infill", Some(k)).with_tag(if nonplanar {
                    "stress_aligned_continuous_ribbon"
                } else {
                    "planar_45deg"
                });
                nodes.push(IRNode::Extrude(
                    ExtrudePath::new(pts_3d, Role::Infill, recipe, prov, false).with_stress(stress),
                ));
            }
        }

        // 3. Inner walls printed AFTER infill with optional BrickLayers half-layer Z stagger
        let stagger_z = if brick_stagger && k > 0 && k + 1 < n_layers {
            0.5 * layer_height
        } else {
            0.0
        };
        let inner_tag = if brick_stagger {
            "brick_stagger"
        } else {
            "standard_inner"
        };

        for poly in &inner_wall_polys {
            let dense = resample_polyline_2d(poly, max_seg_len, true);
            if dense.len() < 2 {
                continue;
            }
            let (pts_3d, seg_lh, stress) = lift_to_surface(
                &dense,
                base_z,
                prev_base_z,
                eff_amp,
                ramp_curr,
                ramp_prev,
                stagger_z,
                half_l,
                max_lh,
            );
            let recipe = make_recipe(if k == 0 { 32.0 } else { 70.0 }, seg_lh, 0.0, 100.0);
            let prov = Provenance::new("bracket_inner_wall", Some(k)).with_tag(inner_tag);
            nodes.push(IRNode::Extrude(
                ExtrudePath::new(pts_3d, Role::InnerWall, recipe, prov, true).with_stress(stress),
            ));
        }

        for (h_idx, hole) in hole_inner_polys.iter().enumerate() {
            let dense = resample_polyline_2d(hole, max_seg_len, true);
            if dense.len() < 2 {
                continue;
            }
            let (pts_3d, seg_lh, _) = lift_to_surface(
                &dense,
                base_z,
                prev_base_z,
                eff_amp,
                ramp_curr,
                ramp_prev,
                stagger_z,
                half_l,
                max_lh,
            );
            let recipe = make_recipe(if k == 0 { 30.0 } else { 60.0 }, seg_lh, 0.0, 100.0);
            let prov =
                Provenance::new(format!("bolt_hole_inner_{h_idx}"), Some(k)).with_tag(inner_tag);
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts_3d,
                Role::InnerWall,
                recipe,
                prov,
                true,
            )));
        }
    }

    let mut prog = Program::new(nodes, machine.clone());
    prog.metadata.insert(
        "strategy".into(),
        if nonplanar {
            "nonplanar_stress_brick".into()
        } else {
            "planar_baseline".into()
        },
    );
    prog
}

/// Intentionally unsafe non-planar/out-of-order toolpath: prints an 8 mm tall boss first,
/// then drops down to print an adjacent low region ~5 mm away so the printhead shroud collides.
pub fn generate_crashing_nonplanar_bracket(machine: &MachineProfile) -> Program {
    let mut nodes = Vec::new();
    let lh = 0.20;
    let lw = (machine.nozzle_diameter * 1.05).max(0.42);
    let recipe = ProcessRecipe {
        line_width: SegmentValue::Scalar(lw),
        layer_height: SegmentValue::Scalar(lh),
        print_speed: SegmentValue::Scalar(60.0),
        travel_speed: 180.0,
        z_hop: 0.0,
        ..ProcessRecipe::default()
    };

    // Stage 1: Print an 8.0 mm tall boss at x in [-4, 4], y in [-4, 4]
    let boss_rect = rect_xy(-4.0, 4.0, -4.0, 4.0);
    let boss_layers = (8.0 / lh).round() as usize;
    for k in 0..boss_layers {
        let z = (k + 1) as f64 * lh;
        let pts: Vec<Vec3> = boss_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("tall_boss", Some(k)).with_tag("crashing_sequence"),
            true,
        )));
    }

    // Stage 2: Drop down to z = 0.2..2.0 and print an adjacent pad ~5 mm away (x in [7, 19])
    // Well inside machine.printhead.shroud_radius (~22-26 mm) and far below 8 mm - shroud_clearance_z.
    let low_pad_rect = rect_xy(7.0, 19.0, -6.0, 6.0);
    for k in 0..10 {
        let z = (k + 1) as f64 * lh;
        let pts: Vec<Vec3> = low_pad_rect.iter().map(|p| [p[0], p[1], z]).collect();
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::OuterWall,
            recipe.clone(),
            Provenance::new("low_adjacent_pad", Some(k)).with_tag("crashing_sequence"),
            true,
        )));
    }

    let mut prog = Program::new(nodes, machine.clone());
    prog.metadata
        .insert("strategy".into(), "crashing_out_of_order".into());
    prog
}

/// Build a connected planar re-entrant / bow-tie auxetic lattice mesh graph.
pub fn build_auxetic_lattice_graph(
    nx: usize,
    ny: usize,
    cell_x: f64,
    cell_y: f64,
) -> (Vec<Vec2>, Vec<(usize, usize)>) {
    if nx == 0 || ny == 0 {
        return (Vec::new(), Vec::new());
    }

    let total_w = nx as f64 * cell_x;
    let total_h = ny as f64 * cell_y;
    let indent = cell_x * 0.22;

    let mut nodes: Vec<Vec2> = Vec::new();
    let mut coord_to_id: HashMap<(i64, i64), usize> = HashMap::new();
    let mut edge_set: HashSet<(usize, usize)> = HashSet::new();
    let mut edges: Vec<(usize, usize)> = Vec::new();

    let mut get_or_insert = |x: f64, y: f64| -> usize {
        let key = ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64);
        if let Some(&id) = coord_to_id.get(&key) {
            id
        } else {
            let id = nodes.len();
            nodes.push([x, y]);
            coord_to_id.insert(key, id);
            id
        }
    };

    let mut add_edge = |u: usize, v: usize| {
        if u == v {
            return;
        }
        let canon = if u < v { (u, v) } else { (v, u) };
        if edge_set.insert(canon) {
            edges.push(canon);
        }
    };

    for iy in 0..ny {
        let y_bot = iy as f64 * cell_y - total_h * 0.5;
        let y_top = y_bot + cell_y;
        let y_mid = 0.5 * (y_bot + y_top);

        for ix in 0..nx {
            let x_left = ix as f64 * cell_x - total_w * 0.5;
            let x_right = x_left + cell_x;

            let bl = get_or_insert(x_left, y_bot);
            let br = get_or_insert(x_right, y_bot);
            let tl = get_or_insert(x_left, y_top);
            let tr = get_or_insert(x_right, y_top);

            let ml = get_or_insert(x_left + indent, y_mid);
            let mr = get_or_insert(x_right - indent, y_mid);

            // Top and bottom horizontal ribs
            add_edge(bl, br);
            add_edge(tl, tr);

            // Re-entrant bow-tie side V-struts
            add_edge(bl, ml);
            add_edge(ml, tl);
            add_edge(br, mr);
            add_edge(mr, tr);
        }
    }

    (nodes, edges)
}

/// Plan a support-free overhang/bridge test part with two anchor piers, a 24 mm clear bridge span,
/// and a 16 mm cantilevered ledge.
pub fn plan_support_free_overhang(
    machine: &MachineProfile,
    supported_strategy: bool,
) -> Program {
    let lh = 0.20;
    let lw = (machine.nozzle_diameter * 1.05).max(0.42);
    let mut nodes = Vec::new();

    // Two piers at x in [-20, -12] and x in [12, 20], y in [-7, 7] -> exact 24 mm clear span!
    let pier_specs = [("pier_left", -20.0, -12.0), ("pier_right", 12.0, 20.0)];
    let pier_layers = 30usize; // z = 0.2 .. 6.0 mm
    let n_pier_walls = if supported_strategy { 4usize } else { 1usize };

    for k in 0..pier_layers {
        let z = (k + 1) as f64 * lh;
        let anchor_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(if k == 0 { 30.0 } else { 55.0 }),
            travel_speed: 200.0,
            fan_speed: if k == 0 { 0.0 } else { 100.0 },
            wipe_distance: if supported_strategy { 1.5 } else { 0.0 },
            z_hop: if supported_strategy { 0.3 } else { 0.0 },
            ..ProcessRecipe::default()
        };

        for &(feat_id, xmin, xmax) in &pier_specs {
            let base_rect = rect_xy(xmin, xmax, -7.0, 7.0);
            for w_idx in 0..n_pier_walls {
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
                        Provenance::new(feat_id, Some(k)).with_tag(if supported_strategy {
                            "multi_wall_anchor"
                        } else {
                            "single_wall_pier"
                        }),
                        true,
                    )));
                }
            }
        }
    }

    // Bridge layer at z = 6.2 mm spanning x = -14.0 .. +14.0 (24 mm clear span + 2 mm anchor overlap)
    let bridge_z = (pier_layers + 1) as f64 * lh;
    let bridge_recipe = if supported_strategy {
        ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(22.0),
            travel_speed: 200.0,
            fan_speed: 100.0,
            fan_lead_time: 1.2,
            flow_ratio: 0.92,
            z_hop: 0.3,
            ..ProcessRecipe::default()
        }
    } else {
        ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(110.0),
            travel_speed: 200.0,
            fan_speed: 15.0,
            fan_lead_time: 0.0,
            flow_ratio: 1.05,
            z_hop: 0.0,
            ..ProcessRecipe::default()
        }
    };

    let mut y = -6.5;
    let mut toggle = false;
    while y <= 6.5 + 1e-6 {
        let pts = if toggle {
            vec![[14.0, y, bridge_z], [-14.0, y, bridge_z]]
        } else {
            vec![[-14.0, y, bridge_z], [14.0, y, bridge_z]]
        };
        nodes.push(IRNode::Extrude(ExtrudePath::new(
            pts,
            Role::Bridge,
            bridge_recipe.clone(),
            Provenance::new("overhang_bridge", Some(pier_layers)).with_tag(
                if supported_strategy {
                    "fan_preramped_bridge"
                } else {
                    "uncooled_fast_bridge"
                },
            ),
            false,
        )));
        y += lw * 1.02;
        toggle = !toggle;
    }

    // Upper ledge layers: z = 6.4 .. 7.0 mm (4 layers), extending 16 mm outward in +Y (y = 7.0 .. 23.0)
    let ledge_layers = 4usize;
    let overhang_depth = 16.0;

    if supported_strategy {
        // Sideways concentric Role::SupportFreeLedge stepping outward by 0.78 * line_width per pass
        let step = 0.78 * lw;
        let n_passes = (overhang_depth / step).ceil() as usize;
        let ledge_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(26.0),
            travel_speed: 200.0,
            fan_speed: 100.0,
            fan_lead_time: 1.2,
            flow_ratio: 0.96,
            z_hop: 0.3,
            ..ProcessRecipe::default()
        };

        for lk in 0..ledge_layers {
            let layer_idx = pier_layers + 1 + lk;
            let z = (layer_idx + 1) as f64 * lh;

            // Anchor perimeter directly over the piers + bridge (y in [-6.0, 6.0]) first
            let anchor_base = rect_xy(-19.5, 19.5, -6.0, 6.0);
            let anchor_pts: Vec<Vec3> = anchor_base.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                anchor_pts,
                Role::SupportFreeLedge,
                ledge_recipe.clone(),
                Provenance::new("support_free_ledge", Some(layer_idx))
                    .with_tag("sideways_concentric_anchor"),
                true,
            )));

            // Grow outward sideways in 0.78 * line_width increments from y = 6.0 to y = 22.0
            for p_idx in 1..=n_passes {
                let y_front = (6.0 + p_idx as f64 * step).min(6.0 + overhang_depth);
                let y_back = (y_front - step).max(5.8);
                let loop_pts = vec![
                    [-19.5, y_back, z],
                    [-19.5, y_front, z],
                    [19.5, y_front, z],
                    [19.5, y_back, z],
                ];
                nodes.push(IRNode::Extrude(ExtrudePath::new(
                    loop_pts,
                    Role::SupportFreeLedge,
                    ledge_recipe.clone(),
                    Provenance::new("support_free_ledge", Some(layer_idx))
                        .with_tag("sideways_concentric_078lw"),
                    false,
                )));
            }
        }
    } else {
        // Baseline: 16 mm mid-air unanchored Role::OuterWall ledge
        let naive_recipe = ProcessRecipe {
            line_width: SegmentValue::Scalar(lw),
            layer_height: SegmentValue::Scalar(lh),
            print_speed: SegmentValue::Scalar(85.0),
            travel_speed: 200.0,
            fan_speed: 20.0,
            fan_lead_time: 0.0,
            flow_ratio: 1.0,
            z_hop: 0.0,
            ..ProcessRecipe::default()
        };

        for lk in 0..ledge_layers {
            let layer_idx = pier_layers + 1 + lk;
            let z = (layer_idx + 1) as f64 * lh;
            let ledge_rect = rect_xy(-19.5, 19.5, 7.0, 7.0 + overhang_depth);
            let pts: Vec<Vec3> = ledge_rect.iter().map(|p| [p[0], p[1], z]).collect();
            nodes.push(IRNode::Extrude(ExtrudePath::new(
                pts,
                Role::OuterWall,
                naive_recipe.clone(),
                Provenance::new("support_free_ledge", Some(layer_idx))
                    .with_tag("unanchored_midair_ledge"),
                true,
            )));
        }
    }

    let mut prog = Program::new(nodes, machine.clone());
    prog.metadata.insert(
        "strategy".into(),
        if supported_strategy {
            "support_free_sideways_concentric".into()
        } else {
            "naive_unanchored_overhang".into()
        },
    );
    prog
}

// ---------------------------------------------------------------------------
// Five flagship demonstrations & self-healing workflow (formerly in src/demos.rs)
// ---------------------------------------------------------------------------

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
        let fix_speed =
            has_knob("speed") || has_knob("accel") || has_knob("ring") || has_knob("ghost");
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
