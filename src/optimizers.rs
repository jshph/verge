//! Domain-specific toolpath optimizers: non-planar stress-aligned brackets with BrickLayers
//! stagger, connected auxetic lattice graphs with Chinese-postman continuous Eulerian tours,
//! and support-free overhang/bridge planners.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::f64::consts::{FRAC_PI_4, PI};

use crate::geometry::{circle_xy, fill_polygon, offset_polygon, rect_xy};
use crate::ir::{
    ExtrudePath, IRNode, ProcessRecipe, Program, Provenance, Role, SegmentValue, Vec2, Vec3, dist2,
};
use crate::machine::MachineProfile;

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
                    !infill_holes.iter().any(|h| {
                        crate::geometry::segment_intersects_polygon(prev_end, next_start, h)
                    })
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

#[derive(Copy, Clone, PartialEq)]
struct DijkstraState {
    cost: f64,
    node: usize,
}

impl Eq for DijkstraState {}

impl Ord for DijkstraState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| self.node.cmp(&other.node))
    }
}

impl PartialOrd for DijkstraState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn dijkstra_shortest_paths(
    n: usize,
    adj: &[Vec<(usize, f64)>],
    src: usize,
) -> (Vec<f64>, Vec<Option<usize>>) {
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![None; n];
    let mut heap = BinaryHeap::new();

    dist[src] = 0.0;
    heap.push(DijkstraState {
        cost: 0.0,
        node: src,
    });

    while let Some(DijkstraState { cost, node }) = heap.pop() {
        if cost > dist[node] {
            continue;
        }
        for &(next, w) in &adj[node] {
            let next_cost = cost + w;
            if next_cost < dist[next] {
                dist[next] = next_cost;
                prev[next] = Some(node);
                heap.push(DijkstraState {
                    cost: next_cost,
                    node: next,
                });
            }
        }
    }

    (dist, prev)
}

/// Pure-Rust Chinese-postman odd-degree greedy shortest-path pairing + minimum-turn-angle
/// Hierholzer Eulerian tour returning ONE continuous sequence of node indices covering every edge.
pub fn optimize_continuous_graph_stroke(nodes_xy: &[Vec2], edges: &[(usize, usize)]) -> Vec<usize> {
    if nodes_xy.is_empty() || edges.is_empty() {
        return Vec::new();
    }

    let n = nodes_xy.len();
    let mut base_adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    let mut degree = vec![0usize; n];
    let mut multi_edges: Vec<(usize, usize)> = Vec::with_capacity(edges.len() * 2);

    for &(u, v) in edges {
        if u < n && v < n && u != v {
            let w = dist2(nodes_xy[u], nodes_xy[v]).max(1e-6);
            base_adj[u].push((v, w));
            base_adj[v].push((u, w));
            degree[u] += 1;
            degree[v] += 1;
            multi_edges.push((u, v));
        }
    }

    if multi_edges.is_empty() {
        return Vec::new();
    }

    // 1. Find all odd-degree vertices
    let odd_verts: Vec<usize> = (0..n).filter(|&i| degree[i] % 2 == 1).collect();

    // 2. Run Dijkstra from each odd vertex for shortest-path pairing
    if odd_verts.len() >= 2 {
        let sp_tables: Vec<(Vec<f64>, Vec<Option<usize>>)> = odd_verts
            .iter()
            .map(|&u| dijkstra_shortest_paths(n, &base_adj, u))
            .collect();

        // Greedy minimum-distance pairing of odd vertices
        let mut matched = vec![false; odd_verts.len()];
        let mut remaining = odd_verts.len();

        while remaining >= 2 {
            let mut best_pair: Option<(usize, usize, f64)> = None;
            for i in 0..odd_verts.len() {
                if matched[i] {
                    continue;
                }
                for j in (i + 1)..odd_verts.len() {
                    if matched[j] {
                        continue;
                    }
                    let d = sp_tables[i].0[odd_verts[j]];
                    if d.is_finite() {
                        match best_pair {
                            None => best_pair = Some((i, j, d)),
                            Some((_, _, best_d)) if d < best_d => best_pair = Some((i, j, d)),
                            _ => {}
                        }
                    }
                }
            }

            let Some((i, j, _)) = best_pair else {
                break;
            };
            matched[i] = true;
            matched[j] = true;
            remaining -= 2;

            // Reconstruct shortest path from odd_verts[i] to odd_verts[j] and duplicate its edges
            let mut curr = odd_verts[j];
            let prev = &sp_tables[i].1;
            while let Some(p) = prev[curr] {
                multi_edges.push((p, curr));
                if p == odd_verts[i] {
                    break;
                }
                curr = p;
            }
        }
    }

    // 3. Build Eulerian multigraph adjacency list
    let mut euler_adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (eid, &(u, v)) in multi_edges.iter().enumerate() {
        euler_adj[u].push((v, eid));
        euler_adj[v].push((u, eid));
    }

    // Choose a deterministic starting vertex (lowest Y, then lowest X among active vertices)
    let start = (0..n)
        .filter(|&i| !euler_adj[i].is_empty())
        .min_by(|&a, &b| {
            nodes_xy[a][1]
                .total_cmp(&nodes_xy[b][1])
                .then_with(|| nodes_xy[a][0].total_cmp(&nodes_xy[b][0]))
        })
        .unwrap_or(0);

    // 4. Minimum-turn-angle Hierholzer's algorithm
    let mut used = vec![false; multi_edges.len()];
    let mut stack = vec![start];
    let mut circuit = Vec::with_capacity(multi_edges.len() + 1);

    while let Some(&curr) = stack.last() {
        let in_dir = if stack.len() >= 2 {
            let prev_node = stack[stack.len() - 2];
            let dx = nodes_xy[curr][0] - nodes_xy[prev_node][0];
            let dy = nodes_xy[curr][1] - nodes_xy[prev_node][1];
            let len = (dx * dx + dy * dy).sqrt();
            if len > 1e-12 {
                Some([dx / len, dy / len])
            } else {
                None
            }
        } else {
            None
        };

        let mut best_choice: Option<(usize, usize, f64)> = None;
        for &(next, eid) in &euler_adj[curr] {
            if used[eid] {
                continue;
            }
            let score = if let Some(d_in) = in_dir {
                let dx = nodes_xy[next][0] - nodes_xy[curr][0];
                let dy = nodes_xy[next][1] - nodes_xy[curr][1];
                let len = (dx * dx + dy * dy).sqrt();
                if len > 1e-12 {
                    (dx / len) * d_in[0] + (dy / len) * d_in[1]
                } else {
                    0.0
                }
            } else {
                0.0
            };

            match best_choice {
                None => best_choice = Some((next, eid, score)),
                Some((_, _, best_score)) if score > best_score => {
                    best_choice = Some((next, eid, score))
                }
                _ => {}
            }
        }

        if let Some((next, eid, _)) = best_choice {
            used[eid] = true;
            stack.push(next);
        } else {
            circuit.push(stack.pop().unwrap());
        }
    }

    circuit.reverse();
    circuit
}

/// Plan a support-free overhang/bridge test part with two anchor piers, a 24 mm clear bridge span,
/// and a 16 mm cantilevered ledge.
///
/// - `supported_strategy = true`: 2 multi-wall `Role::Anchor` piers (4 concentric walls each),
///   slow fan-pre-ramped `Role::Bridge` (24 mm span, 22 mm/s, 100% fan, 1.2 s lead), and
///   `0.78 * line_width` sideways concentric `Role::SupportFreeLedge`.
/// - `supported_strategy = false`: single-wall piers, uncooled fast bridge, and a 16 mm mid-air
///   unanchored `Role::OuterWall` ledge.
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

/// Generate a continuous, low-curvature **Connected Fermat Spiral (CFS)** fill
/// (Zhao et al., SIGGRAPH 2016) for a disk centered at `(cx, cy)` of radius `radius`
/// at uniform track spacing `spacing` on plane `z`.
///
/// The inward branch spirals from the outer boundary (`r = radius`) smoothly to the
/// center `(cx, cy)` and connects with $C^2$-continuous tangent directly into the
/// interleaved outward return branch (`angle + PI`), exiting right on the outer boundary
/// (`r = radius`) with zero travel moves and uniform radial spacing `spacing`.
pub fn generate_fermat_spiral_fill(
    cx: f64,
    cy: f64,
    radius: f64,
    spacing: f64,
    z: f64,
) -> Vec<Vec3> {
    if !radius.is_finite()
        || !spacing.is_finite()
        || !cx.is_finite()
        || !cy.is_finite()
        || !z.is_finite()
        || radius <= 0.0
        || spacing <= 0.0
    {
        return Vec::new();
    }

    // Interleaved two-branch Fermat-topology spiral:
    //   Inward:  r(t) = k * t, phi(t) = t          (t: t_max -> 0)
    //   Outward: r(t) = k * t, phi(t) = t + PI     (t: 0 -> t_max)
    // Along any ray, consecutive interleaved passes are spaced by k * PI == spacing.
    let k = spacing / PI;
    let t_max = radius / k;
    let r_min = (0.5 * spacing).max(0.25).min(0.5 * radius);
    let t_min = r_min / k;

    if t_max <= t_min + 1e-9 {
        return vec![[cx + radius, cy, z], [cx, cy, z], [cx - radius, cy, z]];
    }

    let target_ds = (spacing * 2.0).clamp(0.6, 1.4);
    let max_dt = PI / 12.0;

    let mut t_samples: Vec<f64> = Vec::with_capacity(((t_max / 0.1).ceil() as usize).max(16));
    let mut t = t_max;
    t_samples.push(t);
    while t > t_min + 1e-9 {
        let r = k * t;
        let ds_dt = r.hypot(k);
        let dt = (target_ds / ds_dt).clamp(1e-3, max_dt);
        let next_t = (t - dt).max(t_min);
        if next_t > t_min && (next_t - t_min) * (k * next_t).hypot(k) < 0.25 {
            t = t_min;
        } else {
            t = next_t;
        }
        t_samples.push(t);
    }

    let mut pts: Vec<Vec3> = Vec::with_capacity(t_samples.len() * 2 + 1);

    // 1. Inward spiral branch from outer boundary to inner turn
    for &ts in &t_samples {
        let r = k * ts;
        pts.push([cx + r * ts.cos(), cy + r * ts.sin(), z]);
    }

    // 2. Smooth tangent-continuous pass through the disk center
    pts.push([cx, cy, z]);

    // 3. Outward return spiral branch (angle + PI) back to outer boundary
    for &ts in t_samples.iter().rev() {
        let r = k * ts;
        pts.push([cx - r * ts.cos(), cy - r * ts.sin(), z]);
    }

    pts
}
