//! Pure-Rust 2D/3D computational geometry for toolpath generation, polygon offsetting,
//! scanline infill, wiping, and visibility-graph keepout routing.

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::f64::consts::PI;

use crate::ir::{ExtrudePath, KeepOutZone, Vec2, Vec3, dist2, dist3};

/// Closed axis-aligned rectangle in XY (5 points, CCW).
pub fn rect_xy(xmin: f64, xmax: f64, ymin: f64, ymax: f64) -> Vec<Vec2> {
    vec![
        [xmin, ymin],
        [xmax, ymin],
        [xmax, ymax],
        [xmin, ymax],
        [xmin, ymin],
    ]
}

/// Closed circle in XY (`n_pts + 1` points, CCW).
pub fn circle_xy(cx: f64, cy: f64, r: f64, n_pts: usize) -> Vec<Vec2> {
    if n_pts == 0 {
        return Vec::new();
    }
    let mut pts = Vec::with_capacity(n_pts + 1);
    let step = 2.0 * PI / (n_pts as f64);
    for i in 0..n_pts {
        let theta = step * (i as f64);
        pts.push([cx + r * theta.cos(), cy + r * theta.sin()]);
    }
    pts.push(pts[0]);
    pts
}

/// Closed Nophead polyhole in XY (`n + 1` points, CCW) whose inscribed clearance radius
/// equals `target_radius`, compensating for polygon chord faceting on 3D-printed bolt holes.
pub fn polyhole_xy(cx: f64, cy: f64, target_radius: f64) -> Vec<Vec2> {
    if target_radius <= 0.0 || !target_radius.is_finite() {
        return Vec::new();
    }
    let n = ((4.0 * target_radius).round() as usize).max(3);
    let r_outer = target_radius / (PI / n as f64).cos();
    circle_xy(cx, cy, r_outer, n)
}

/// Signed area of a 2D polygon (positive = CCW, negative = CW).
/// Works for both closed and open vertex rings.
pub fn polygon_signed_area(poly: &[Vec2]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

/// Ray-casting point-in-polygon test.
pub fn point_in_polygon(pt: Vec2, poly: &[Vec2]) -> bool {
    let verts = open_ring(poly);
    let n = verts.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = verts[i];
        let b = verts[j];
        if (a[1] > pt[1]) != (b[1] > pt[1]) {
            let x_int = a[0] + (pt[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if pt[0] < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Returns the open vertex slice (stripping trailing duplicate closing point if present).
fn open_ring(poly: &[Vec2]) -> &[Vec2] {
    if poly.len() >= 2 && dist2(poly[0], poly[poly.len() - 1]) < 1e-9 {
        &poly[..poly.len() - 1]
    } else {
        poly
    }
}

/// Deduplicates consecutive near-identical vertices and strips closing duplicate.
fn clean_open_ring(poly: &[Vec2]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(poly.len());
    for &p in poly {
        if out.last().map_or(true, |&prev| dist2(prev, p) > 1e-9) {
            out.push(p);
        }
    }
    if out.len() >= 2 && dist2(out[0], *out.last().unwrap()) <= 1e-9 {
        out.pop();
    }
    out
}

#[inline]
fn orient2d(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

#[inline]
fn on_segment(a: Vec2, p: Vec2, b: Vec2, eps: f64) -> bool {
    p[0] >= a[0].min(b[0]) - eps
        && p[0] <= a[0].max(b[0]) + eps
        && p[1] >= a[1].min(b[1]) - eps
        && p[1] <= a[1].max(b[1]) + eps
}

/// Tests whether 2D line segments `ab` and `cd` intersect (including touching/collinear overlap).
pub fn segments_intersect_2d(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let eps = 1e-9;
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);

    if ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
    {
        return true;
    }
    if o1.abs() <= eps && on_segment(a, c, b, eps) {
        return true;
    }
    if o2.abs() <= eps && on_segment(a, d, b, eps) {
        return true;
    }
    if o3.abs() <= eps && on_segment(c, a, d, eps) {
        return true;
    }
    if o4.abs() <= eps && on_segment(c, b, d, eps) {
        return true;
    }
    false
}

/// Strict interior crossing test (excludes shared endpoints).
fn segments_strictly_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let eps = 1e-9;
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

/// Tests whether segment `ab` intersects or lies inside `poly`.
pub fn segment_intersects_polygon(a: Vec2, b: Vec2, poly: &[Vec2]) -> bool {
    let verts = open_ring(poly);
    let n = verts.len();
    if n < 3 {
        return false;
    }
    let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    if point_in_polygon(a, verts) || point_in_polygon(b, verts) || point_in_polygon(mid, verts) {
        return true;
    }
    for i in 0..n {
        let p = verts[i];
        let q = verts[(i + 1) % n];
        if segments_intersect_2d(a, b, p, q) {
            return true;
        }
    }
    false
}

/// Checks if an open polygon ring has any non-adjacent self-intersecting edges.
fn has_self_intersection(verts: &[Vec2]) -> bool {
    let n = verts.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a = verts[i];
        let b = verts[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let c = verts[j];
            let d = verts[(j + 1) % n];
            if segments_strictly_cross(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

/// Cleanly offsets a closed 2D polygon outward (`distance > 0`) or inward (`distance < 0`).
///
/// Normalizes winding to CCW so positive always grows and negative always shrinks,
/// clamps miter length to `mitre_limit * distance.abs()` (beveling sharp spikes),
/// skips zero-length edges, and returns an empty `Vec` if the polygon collapses,
/// flips orientation, or self-intersects severely.
pub fn offset_polygon(poly: &[Vec2], distance: f64, mitre_limit: f64) -> Vec<Vec<Vec2>> {
    let mut verts = clean_open_ring(poly);
    if verts.len() < 3 {
        return Vec::new();
    }

    let orig_area = polygon_signed_area(&verts);
    if orig_area.abs() < 1e-9 {
        return Vec::new();
    }

    // Normalize winding to CCW so positive distance always expands outward.
    if orig_area < 0.0 {
        verts.reverse();
    }

    if distance.abs() < 1e-9 {
        let mut closed = verts;
        closed.push(closed[0]);
        return vec![closed];
    }

    let n = verts.len();
    let max_miter = mitre_limit.max(1.0) * distance.abs();
    let mut offset_verts: Vec<Vec2> = Vec::with_capacity(n * 2);

    // Precompute unit tangents and outward normals for each edge.
    let mut tangents: Vec<Vec2> = Vec::with_capacity(n);
    let mut normals: Vec<Vec2> = Vec::with_capacity(n);
    for i in 0..n {
        let a = verts[i];
        let b = verts[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-9 {
            tangents.push([0.0, 0.0]);
            normals.push([0.0, 0.0]);
        } else {
            tangents.push([dx / len, dy / len]);
            // For CCW winding, outward normal is right-hand normal (dy, -dx) / len.
            normals.push([dy / len, -dx / len]);
        }
    }

    for i in 0..n {
        let prev = (i + n - 1) % n;
        let t1 = tangents[prev];
        let t2 = tangents[i];
        let n1 = normals[prev];
        let n2 = normals[i];

        if (n1[0] == 0.0 && n1[1] == 0.0) || (n2[0] == 0.0 && n2[1] == 0.0) {
            continue;
        }

        let p = verts[i];
        let dot = (n1[0] * n2[0] + n1[1] * n2[1]).clamp(-1.0, 1.0);
        let denom = 1.0 + dot;
        let cross = t1[0] * t2[1] - t1[1] * t2[0];
        let is_outer_corner = (cross > 0.0 && distance > 0.0) || (cross < 0.0 && distance < 0.0);

        if denom < 1e-6 {
            // Nearly 180-degree spike: bevel cleanly.
            offset_verts.push([p[0] + n1[0] * distance, p[1] + n1[1] * distance]);
            offset_verts.push([p[0] + n2[0] * distance, p[1] + n2[1] * distance]);
            continue;
        }

        let bx = (n1[0] + n2[0]) * (distance / denom);
        let by = (n1[1] + n2[1]) * (distance / denom);
        let miter_len = (bx * bx + by * by).sqrt();

        if miter_len > max_miter {
            if is_outer_corner {
                // Bevel sharp outward spike instead of exploding.
                offset_verts.push([p[0] + n1[0] * distance, p[1] + n1[1] * distance]);
                offset_verts.push([p[0] + n2[0] * distance, p[1] + n2[1] * distance]);
            } else {
                // Clamp inward miter along bisector.
                let scale = max_miter / miter_len;
                offset_verts.push([p[0] + bx * scale, p[1] + by * scale]);
            }
        } else {
            offset_verts.push([p[0] + bx, p[1] + by]);
        }
    }

    let cleaned = clean_open_ring(&offset_verts);
    if cleaned.len() < 3 {
        return Vec::new();
    }

    let new_area = polygon_signed_area(&cleaned);
    // Reject flipped orientation or collapsed area (< 0.05 mm^2).
    if new_area < 0.05 {
        return Vec::new();
    }
    // Reject severe self-intersection or inverted shrinkage.
    if distance < 0.0 && new_area >= orig_area.abs() {
        return Vec::new();
    }
    if has_self_intersection(&cleaned) {
        return Vec::new();
    }

    let mut closed = cleaned;
    closed.push(closed[0]);
    vec![closed]
}

/// Generates clipped scanline infill segments inside `exterior` and outside `holes`.
pub fn fill_polygon(
    exterior: &[Vec2],
    holes: &[Vec<Vec2>],
    spacing: f64,
    angle_rad: f64,
    monotonic: bool,
) -> Vec<[Vec2; 2]> {
    let ext = clean_open_ring(exterior);
    if ext.len() < 3 || spacing <= 1e-6 {
        return Vec::new();
    }

    let cos_a = angle_rad.cos();
    let sin_a = angle_rad.sin();

    // Rotate by -angle_rad into scanline-aligned coordinates.
    let rot = |p: Vec2| -> Vec2 {
        [
            p[0] * cos_a + p[1] * sin_a,
            -p[0] * sin_a + p[1] * cos_a,
        ]
    };
    // Rotate back by +angle_rad into world coordinates.
    let inv_rot = |p: Vec2| -> Vec2 {
        [
            p[0] * cos_a - p[1] * sin_a,
            p[0] * sin_a + p[1] * cos_a,
        ]
    };

    let mut rings: Vec<Vec<Vec2>> = Vec::with_capacity(1 + holes.len());
    let rot_ext: Vec<Vec2> = ext.iter().map(|&p| rot(p)).collect();
    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;
    for &p in &rot_ext {
        y_min = y_min.min(p[1]);
        y_max = y_max.max(p[1]);
    }
    rings.push(rot_ext);

    for hole in holes {
        let h = clean_open_ring(hole);
        if h.len() >= 3 {
            rings.push(h.iter().map(|&p| rot(p)).collect());
        }
    }

    let k_start = (y_min / spacing).floor() as i64;
    let k_end = (y_max / spacing).ceil() as i64;

    let mut segments: Vec<[Vec2; 2]> = Vec::new();
    let mut xs: Vec<f64> = Vec::new();

    for k in k_start..=k_end {
        let y = (k as f64) * spacing;
        xs.clear();

        for ring in &rings {
            let n = ring.len();
            for i in 0..n {
                let a = ring[i];
                let b = ring[(i + 1) % n];
                // Half-open Y interval avoids double-counting shared vertices.
                if (a[1] <= y && b[1] > y) || (b[1] <= y && a[1] > y) {
                    let t = (y - a[1]) / (b[1] - a[1]);
                    xs.push(a[0] + t * (b[0] - a[0]));
                }
            }
        }

        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(Ordering::Equal));

        let mut idx = 0;
        while idx + 1 < xs.len() {
            let x0 = xs[idx];
            let x1 = xs[idx + 1];
            idx += 2;
            if (x1 - x0) > 1e-4 {
                segments.push([inv_rot([x0, y]), inv_rot([x1, y])]);
            }
        }
    }

    if monotonic || segments.len() <= 1 {
        return segments;
    }

    // Nearest-neighbor zigzag ordering to minimize non-extruding travel.
    let n = segments.len();
    let mut used = vec![false; n];
    let mut ordered = Vec::with_capacity(n);
    used[0] = true;
    ordered.push(segments[0]);
    let mut cur = segments[0][1];

    for _ in 1..n {
        let mut best_idx = 0;
        let mut best_flip = false;
        let mut best_dist = f64::INFINITY;

        for i in 0..n {
            if used[i] {
                continue;
            }
            let d_fwd = dist2(cur, segments[i][0]);
            if d_fwd < best_dist {
                best_dist = d_fwd;
                best_idx = i;
                best_flip = false;
            }
            let d_rev = dist2(cur, segments[i][1]);
            if d_rev < best_dist {
                best_dist = d_rev;
                best_idx = i;
                best_flip = true;
            }
        }

        used[best_idx] = true;
        let seg = if best_flip {
            [segments[best_idx][1], segments[best_idx][0]]
        } else {
            segments[best_idx]
        };
        cur = seg[1];
        ordered.push(seg);
    }

    ordered
}

/// Computes a nozzle wipe trajectory retracing backward along `path` for `wipe_distance` mm.
pub fn compute_wipe_points(path: &ExtrudePath, wipe_distance: f64) -> Option<Vec<Vec3>> {
    if wipe_distance <= 1e-6 || path.points.len() < 2 {
        return None;
    }

    let mut wipe = Vec::new();
    wipe.push(*path.points.last().unwrap());
    let mut remaining = wipe_distance;

    for i in (1..path.points.len()).rev() {
        let p_from = path.points[i];
        let p_to = path.points[i - 1];
        let seg_len = dist3(p_from, p_to);
        if seg_len < 1e-9 {
            continue;
        }
        if seg_len >= remaining {
            let t = remaining / seg_len;
            wipe.push([
                p_from[0] + t * (p_to[0] - p_from[0]),
                p_from[1] + t * (p_to[1] - p_from[1]),
                p_from[2] + t * (p_to[2] - p_from[2]),
            ]);
            remaining = 0.0;
            break;
        } else {
            wipe.push(p_to);
            remaining -= seg_len;
        }
    }

    if wipe.len() >= 2 && remaining < wipe_distance - 1e-6 {
        Some(wipe)
    } else {
        None
    }
}

#[derive(Copy, Clone, Debug)]
struct HeapState {
    cost: f64,
    node: usize,
}

impl PartialEq for HeapState {
    fn eq(&self, other: &Self) -> bool {
        self.cost == other.cost && self.node == other.node
    }
}

impl Eq for HeapState {}

impl Ord for HeapState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .partial_cmp(&self.cost)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.node.cmp(&other.node))
    }
}

impl PartialOrd for HeapState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Routes a 3D travel move around any active `KeepOutZone`s using a 2D visibility graph + Dijkstra,
/// linearly interpolating Z along the resulting collision-free XY path.
pub fn route_around_keepouts(
    start: Vec3,
    end: Vec3,
    keepouts: &[KeepOutZone],
    margin: f64,
) -> Vec<Vec3> {
    let z_lo = start[2].min(end[2]);
    let z_hi = start[2].max(end[2]);

    let active: Vec<&KeepOutZone> = keepouts
        .iter()
        .filter(|z| z.polygon_xy.len() >= 3 && z.z_max >= z_lo - 1e-6 && z.z_min <= z_hi + 1e-6)
        .collect();

    if active.is_empty() {
        return vec![start, end];
    }

    let start_xy = [start[0], start[1]];
    let end_xy = [end[0], end[1]];

    let direct_blocked = active
        .iter()
        .any(|z| segment_intersects_polygon(start_xy, end_xy, &z.polygon_xy));
    if !direct_blocked {
        return vec![start, end];
    }

    // Build visibility graph nodes: [start_xy, end_xy, buffered keepout vertices...].
    let mut nodes: Vec<Vec2> = Vec::new();
    nodes.push(start_xy);
    nodes.push(end_xy);

    let buf_margin = margin.max(0.25);
    for zone in &active {
        let buffered = offset_polygon(&zone.polygon_xy, buf_margin, 2.5);
        let candidates: Vec<Vec2> = if let Some(poly) = buffered.first() {
            clean_open_ring(poly)
        } else {
            // Bounding-box fallback if polygon offset failed.
            let mut xmin = f64::INFINITY;
            let mut xmax = f64::NEG_INFINITY;
            let mut ymin = f64::INFINITY;
            let mut ymax = f64::NEG_INFINITY;
            for &p in &zone.polygon_xy {
                xmin = xmin.min(p[0]);
                xmax = xmax.max(p[0]);
                ymin = ymin.min(p[1]);
                ymax = ymax.max(p[1]);
            }
            vec![
                [xmin - buf_margin, ymin - buf_margin],
                [xmax + buf_margin, ymin - buf_margin],
                [xmax + buf_margin, ymax + buf_margin],
                [xmin - buf_margin, ymax + buf_margin],
            ]
        };

        for v in candidates {
            let inside_any = active
                .iter()
                .any(|z| point_in_polygon(v, &z.polygon_xy));
            if !inside_any {
                nodes.push(v);
            }
        }
    }

    let n = nodes.len();
    let is_visible = |u: Vec2, v: Vec2| -> bool {
        for zone in &active {
            if segment_intersects_polygon(u, v, &zone.polygon_xy) {
                return false;
            }
        }
        true
    };

    // Build adjacency list.
    let mut adj: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in (i + 1)..n {
            if is_visible(nodes[i], nodes[j]) {
                let d = dist2(nodes[i], nodes[j]);
                adj[i].push((j, d));
                adj[j].push((i, d));
            }
        }
    }

    // Dijkstra from node 0 (start) to node 1 (end).
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![None; n];
    let mut heap = BinaryHeap::new();

    dist[0] = 0.0;
    heap.push(HeapState {
        cost: 0.0,
        node: 0,
    });

    while let Some(HeapState { cost, node }) = heap.pop() {
        if node == 1 {
            break;
        }
        if cost > dist[node] + 1e-12 {
            continue;
        }
        for &(next, w) in &adj[node] {
            let next_cost = cost + w;
            if next_cost < dist[next] - 1e-12 {
                dist[next] = next_cost;
                prev[next] = Some(node);
                heap.push(HeapState {
                    cost: next_cost,
                    node: next,
                });
            }
        }
    }

    if !dist[1].is_finite() {
        return vec![start, end];
    }

    // Reconstruct XY path.
    let mut path_xy = Vec::new();
    let mut cur = Some(1);
    while let Some(idx) = cur {
        path_xy.push(nodes[idx]);
        cur = prev[idx];
    }
    path_xy.reverse();

    // Linearly interpolate Z along cumulative XY arc length.
    let mut cum_len = vec![0.0; path_xy.len()];
    for i in 1..path_xy.len() {
        cum_len[i] = cum_len[i - 1] + dist2(path_xy[i - 1], path_xy[i]);
    }
    let total_len = *cum_len.last().unwrap_or(&0.0);

    path_xy
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let t = if total_len > 1e-9 {
                cum_len[i] / total_len
            } else {
                0.0
            };
            let z = start[2] + t * (end[2] - start[2]);
            [p[0], p[1], z]
        })
        .collect()
}
