//! Physical, geometric, kinematic, thermal, target-fidelity, and G-code verifier for Verge programs.

use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

use crate::compiler::CompiledProgram;
use crate::geometry::{point_in_polygon, segment_intersects_polygon};
use crate::ir::{
    ExtrudePath, FunctionalContract, IRNode, Program, Role, SegmentValue, StressField,
    TargetGeometry, Vec2, Vec3, dist2, dist3, dist_xy,
};
use crate::kinematics::{KinematicReport, simulate_kinematics};
use crate::machine::MachineProfile;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Severity {
    Error,
    Warning,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Issue {
    pub severity: Severity,
    pub code: String,
    pub message: String,
    pub node_index: Option<usize>,
    pub feature_id: Option<String>,
    pub location_xyz: Option<Vec3>,
    pub metric: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct VerificationMetrics {
    pub total_time_s: f64,
    pub extrude_length_mm: f64,
    pub travel_length_mm: f64,
    pub travel_count: usize,
    pub retraction_count: usize,
    pub travel_ratio: f64,
    pub peak_volumetric_flow: f64,
    pub stutter_ratio: f64,
    pub stress_alignment: Option<f64>,
    pub min_layer_time_s: Option<f64>,
    pub collision_count: usize,
    pub keepout_violations: usize,
    pub overhang_bad_ratio: f64,
    pub unwiped_visible_travels: usize,
    pub visible_stringing_risk: f64,
    pub has_pause_events: bool,
    pub has_tool_changes: bool,
    pub geometry_coverage: Option<f64>,
    pub geometry_precision: Option<f64>,
    pub geometry_bbox_iou: Option<f64>,
    pub missing_features: Vec<String>,
    pub exclusion_zone_violations: usize,
    pub macro_hazards: usize,
    pub max_z_mm: f64,
    pub mean_weld_strength: Option<f64>,
    pub cold_weld_ratio: f64,
    pub thermal_slump_ratio: f64,
    pub contract_violations: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VerificationReport {
    pub ok: bool,
    pub errors: Vec<Issue>,
    pub warnings: Vec<Issue>,
    pub metrics: VerificationMetrics,
    pub kinematics: KinematicReport,
}

impl VerificationReport {
    pub fn summary(&self) -> String {
        let status = if self.ok { "PASS" } else { "FAIL" };
        let mut lines = vec![
            format!(
                "Verification: {} ({} errors, {} warnings)",
                status,
                self.errors.len(),
                self.warnings.len()
            ),
            format!(
                "  Time: {:.1}s (extrude {:.1}s, travel {:.1}s)",
                self.kinematics.total_time_s,
                self.kinematics.extrude_time_s,
                self.kinematics.travel_time_s
            ),
            format!(
                "  Peak flow: {:.2} mm^3/s | Travels: {} ({:.1} mm) | Unwiped visible: {}",
                self.kinematics.peak_volumetric_flow,
                self.metrics.travel_count,
                self.metrics.travel_length_mm,
                self.metrics.unwiped_visible_travels
            ),
        ];
        if let (Some(cov), Some(iou)) = (
            self.metrics.geometry_coverage,
            self.metrics.geometry_bbox_iou,
        ) {
            if let Some(prec) = self.metrics.geometry_precision {
                lines.push(format!(
                    "  Target fidelity: coverage={:.1}%, precision={:.1}%, bbox_iou={:.1}%",
                    cov * 100.0,
                    prec * 100.0,
                    iou * 100.0
                ));
            } else {
                lines.push(format!(
                    "  Target fidelity: coverage={:.1}%, bbox_iou={:.1}%",
                    cov * 100.0,
                    iou * 100.0
                ));
            }
        }
        if !self.errors.is_empty() {
            lines.push("  Errors:".into());
            for err in self.errors.iter().take(10) {
                let loc = match err.location_xyz {
                    Some(p) => format!(" @ ({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]),
                    None => String::new(),
                };
                lines.push(format!(
                    "    [{}] (node={:?}) {}{}",
                    err.code, err.node_index, err.message, loc
                ));
            }
        }
        if !self.warnings.is_empty() {
            lines.push("  Warnings:".into());
            for warn in self.warnings.iter().take(10) {
                lines.push(format!(
                    "    [{}] (node={:?}) {}",
                    warn.code, warn.node_index, warn.message
                ));
            }
        }
        lines.join("\n")
    }
}

/// Resample a 3D polyline at spacing `<= step_mm`.
#[allow(clippy::too_many_arguments)]
fn sample_polyline(
    pts: &[Vec3],
    step_mm: f64,
    lh_val: Option<&SegmentValue>,
    lw_val: Option<&SegmentValue>,
    spd_val: Option<&SegmentValue>,
    out_pts: &mut Vec<Vec3>,
    out_ds: &mut Vec<f64>,
    out_lh: &mut Vec<f64>,
    out_lw: &mut Vec<f64>,
    out_spd: &mut Vec<f64>,
) {
    out_pts.clear();
    out_ds.clear();
    out_lh.clear();
    out_lw.clear();
    out_spd.clear();
    if pts.is_empty() {
        return;
    }
    if pts.len() == 1 {
        out_pts.push(pts[0]);
        out_ds.push(0.0);
        if let Some(lh) = lh_val {
            out_lh.push(lh.at(0));
        }
        if let Some(lw) = lw_val {
            out_lw.push(lw.at(0));
        }
        if let Some(spd) = spd_val {
            out_spd.push(spd.at(0));
        }
        return;
    }
    let step = step_mm.max(1e-3);
    let n_segs = pts.len() - 1;
    for i in 0..n_segs {
        let p0 = pts[i];
        let p1 = pts[i + 1];
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let dz = p1[2] - p0[2];
        let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
        let c = ((seg_len / step).ceil() as usize).max(1);
        let ds = seg_len / c as f64;
        let lh = lh_val.map(|v| v.at(i)).unwrap_or(0.0);
        let lw = lw_val.map(|v| v.at(i)).unwrap_or(0.0);
        let spd = spd_val.map(|v| v.at(i)).unwrap_or(0.0);
        for k in 0..c {
            let t = k as f64 / c as f64;
            out_pts.push([p0[0] + t * dx, p0[1] + t * dy, p0[2] + t * dz]);
            out_ds.push(ds);
            if lh_val.is_some() {
                out_lh.push(lh);
            }
            if lw_val.is_some() {
                out_lw.push(lw);
            }
            if spd_val.is_some() {
                out_spd.push(spd);
            }
        }
    }
    out_pts.push(*pts.last().unwrap());
    out_ds.push(0.0);
    if let Some(lh) = lh_val {
        out_lh.push(lh.at(n_segs - 1));
    }
    if let Some(lw) = lw_val {
        out_lw.push(lw.at(n_segs - 1));
    }
    if let Some(spd) = spd_val {
        out_spd.push(spd.at(n_segs - 1));
    }
}

/// Generate `(dy, dx, dist_mm)` integer grid offsets within `(min_radius_mm, radius_mm]`.
fn disk_offsets(
    radius_mm: f64,
    cell_mm: f64,
    min_radius_mm: f64,
    stride: isize,
) -> Vec<(isize, isize, f64)> {
    let r_cells = (radius_mm / cell_mm).ceil().max(1.0) as isize;
    let stride = stride.max(1);
    let mut out = Vec::new();
    let mut dy = -r_cells;
    while dy <= r_cells {
        let mut dx = -r_cells;
        while dx <= r_cells {
            let dist = ((dx * dx + dy * dy) as f64).sqrt() * cell_mm;
            let keep = if min_radius_mm <= 0.0 {
                dist <= radius_mm + 1e-9
            } else {
                dist > min_radius_mm + 1e-9 && dist <= radius_mm + 1e-9
            };
            if keep {
                out.push((dy, dx, dist));
            }
            dx += stride;
        }
        dy += stride;
    }
    out
}

/// Build `(dy, dx, clearance_z + 0.25)` offsets for nozzle cone + fan shroud.
fn build_shroud_kernel(machine: &MachineProfile, cell_mm: f64) -> Vec<(isize, isize, f64)> {
    let ph = &machine.printhead;
    let tan_cone = ph.cone_angle_deg.to_radians().tan().max(1e-3);
    let cone_outer_r = ph.tip_radius + ph.shroud_clearance_z / tan_cone;
    let near_r = ph.shroud_radius.min((cone_outer_r + 1.5).max(6.0));

    let mut offsets = disk_offsets(near_r, cell_mm, ph.tip_radius, 1);
    if ph.shroud_radius > near_r + cell_mm {
        let stride_far = (1.0 / cell_mm).round().max(2.0) as isize;
        offsets.extend(disk_offsets(ph.shroud_radius, cell_mm, near_r, stride_far));
    }

    offsets
        .into_iter()
        .map(|(dy, dx, r)| (dy, dx, ph.clearance_z(r) + 0.25))
        .collect()
}

/// Andrew's monotone chain 2D convex hull.
fn convex_hull_2d(pts: &[Vec2]) -> Vec<Vec2> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut sorted = pts.to_vec();
    sorted.sort_by(|a, b| {
        a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1]))
    });
    sorted.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
    if sorted.len() < 3 {
        return sorted;
    }

    #[inline]
    fn cross(o: Vec2, a: Vec2, b: Vec2) -> f64 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    }

    let mut lower: Vec<Vec2> = Vec::with_capacity(sorted.len());
    for &p in &sorted {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }

    let mut upper: Vec<Vec2> = Vec::with_capacity(sorted.len());
    for &p in sorted.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }

    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

#[inline]
fn point_to_segment_dist_2d(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let vx = b[0] - a[0];
    let vy = b[1] - a[1];
    let len_sq = vx * vx + vy * vy;
    if len_sq <= 1e-12 {
        return dist2(p, a);
    }
    let t = (((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / len_sq).clamp(0.0, 1.0);
    let proj = [a[0] + t * vx, a[1] + t * vy];
    dist2(p, proj)
}

fn polygon_area_2d(poly: &[Vec2]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum.abs()
}

fn point_to_polygon_boundary_dist(p: Vec2, poly: &[Vec2]) -> f64 {
    let mut best = f64::INFINITY;
    for i in 0..poly.len() {
        let d = point_to_segment_dist_2d(p, poly[i], poly[(i + 1) % poly.len()]);
        if d < best {
            best = d;
        }
    }
    best
}

fn bbox_iou_3d(a_min: Vec3, a_max: Vec3, b_min: Vec3, b_max: Vec3) -> f64 {
    let mut inter = 1.0;
    let mut vol_a = 1.0;
    let mut vol_b = 1.0;
    for d in 0..3 {
        let da = (a_max[d] - a_min[d]).max(0.0);
        let db = (b_max[d] - b_min[d]).max(0.0);
        let lo = a_min[d].max(b_min[d]);
        let hi = a_max[d].min(b_max[d]);
        let di = (hi - lo).max(0.0);
        inter *= di;
        vol_a *= da;
        vol_b *= db;
    }
    let union = vol_a + vol_b - inter;
    if union <= 1e-12 {
        0.0
    } else {
        (inter / union).clamp(0.0, 1.0)
    }
}

/// Parsed G-code words for a single line (before `;` comment).
struct ParsedGcodeWords {
    g_val: Option<i32>,
    m_val: Option<i32>,
    x_val: Option<f64>,
    y_val: Option<f64>,
    f_val: Option<f64>,
    e_val: Option<f64>,
    s_val: Option<f64>,
    has_xy: bool,
}

/// Fast zero-regex G-code word parser for a single line (before `;` comment).
fn parse_gcode_words(line: &str) -> ParsedGcodeWords {
    let code = match line.find(';') {
        Some(pos) => &line[..pos],
        None => line,
    }
    .trim();
    if code.is_empty() {
        return ParsedGcodeWords {
            g_val: None,
            m_val: None,
            x_val: None,
            y_val: None,
            f_val: None,
            e_val: None,
            s_val: None,
            has_xy: false,
        };
    }

    let bytes = code.as_bytes();
    let n = bytes.len();
    let mut i = 0;
    let mut g_val: Option<i32> = None;
    let mut m_val: Option<i32> = None;
    let mut x_val: Option<f64> = None;
    let mut y_val: Option<f64> = None;
    let mut f_val: Option<f64> = None;
    let mut e_val: Option<f64> = None;
    let mut s_val: Option<f64> = None;
    let mut has_xy = false;

    while i < n {
        let ch = bytes[i].to_ascii_uppercase();
        if ch.is_ascii_alphabetic() {
            let start = i + 1;
            let mut end = start;
            while end < n {
                let c = bytes[end];
                if c.is_ascii_digit() || c == b'.' || c == b'-' || c == b'+' {
                    end += 1;
                } else {
                    break;
                }
            }
            if end > start {
                if let Ok(val) = code[start..end].parse::<f64>() {
                    if val.is_finite() {
                        match ch {
                            b'G' => g_val = Some(val as i32),
                            b'M' => m_val = Some(val as i32),
                            b'X' => {
                                x_val = Some(val);
                                has_xy = true;
                            }
                            b'Y' => {
                                y_val = Some(val);
                                has_xy = true;
                            }
                            b'F' => f_val = Some(val),
                            b'E' => e_val = Some(val),
                            b'S' => s_val = Some(val),
                            _ => {}
                        }
                    }
                }
            }
            i = end;
        } else {
            i += 1;
        }
    }

    ParsedGcodeWords {
        g_val,
        m_val,
        x_val,
        y_val,
        f_val,
        e_val,
        s_val,
        has_xy,
    }
}

fn is_audit_layer_marker(comment_upper: &str) -> bool {
    comment_upper == "CHANGE_LAYER"
        || comment_upper.starts_with("CHANGE_LAYER ")
        || comment_upper == "LAYER_CHANGE"
        || comment_upper.starts_with("LAYER_CHANGE ")
        || (comment_upper.starts_with("LAYER:")
            && comment_upper[6..].trim().parse::<usize>().is_ok())
}

/// Audit raw G-code lines for G90 and M82/M83 modes and retraction feedrate bugs.
fn audit_gcode_lines<'a>(
    lines: impl Iterator<Item = &'a str>,
    machine: &MachineProfile,
) -> (Vec<Issue>, Vec<Issue>) {
    let all_lines: Vec<&'a str> = lines.collect();

    // Lightweight pre-scan to locate print-body boundaries (first layer/extrusion and last extrusion)
    // so start-gcode / AMS / filament-cutter / epilogue moves aren't flagged as print-body violations.
    let mut layer_markers: Vec<usize> = Vec::new();
    let mut extrude_lines: Vec<usize> = Vec::new();
    {
        let mut is_abs_pos = true;
        let mut is_abs_e = true;
        let mut cx = 0.0_f64;
        let mut cy = 0.0_f64;
        let mut cur_e = 0.0_f64;

        for (idx, &raw) in all_lines.iter().enumerate() {
            if let Some(pos) = raw.find(';') {
                let c_upper = raw[pos + 1..].trim().to_ascii_uppercase();
                if is_audit_layer_marker(&c_upper) {
                    layer_markers.push(idx);
                }
            }
            let w = parse_gcode_words(raw);
            if w.g_val == Some(90) {
                is_abs_pos = true;
            } else if w.g_val == Some(91) {
                is_abs_pos = false;
            }
            if w.m_val == Some(82) {
                is_abs_e = true;
            } else if w.m_val == Some(83) {
                is_abs_e = false;
            }
            if w.g_val == Some(92) {
                if let Some(ev) = w.e_val {
                    cur_e = ev;
                }
                if let Some(xv) = w.x_val {
                    cx = xv;
                }
                if let Some(yv) = w.y_val {
                    cy = yv;
                }
                continue;
            }
            if matches!(w.g_val, Some(0) | Some(1) | Some(2) | Some(3)) {
                let nx = match w.x_val {
                    Some(x) if is_abs_pos => x,
                    Some(dx) => cx + dx,
                    None => cx,
                };
                let ny = match w.y_val {
                    Some(y) if is_abs_pos => y,
                    Some(dy) => cy + dy,
                    None => cy,
                };
                let xy_dist = (nx - cx).hypot(ny - cy);
                cx = nx;
                cy = ny;
                if let Some(ev) = w.e_val {
                    let de = if is_abs_e {
                        let d = ev - cur_e;
                        cur_e = ev;
                        d
                    } else {
                        cur_e += ev;
                        ev
                    };
                    if matches!(w.g_val, Some(1) | Some(2) | Some(3))
                        && de > 1e-6
                        && xy_dist > 1e-6
                    {
                        extrude_lines.push(idx);
                    }
                }
            }
        }
    }

    let first_body_line: usize = if extrude_lines.is_empty() {
        usize::MAX
    } else {
        let mut first_extruding_layer: Option<usize> = None;
        for (i, &lm) in layer_markers.iter().enumerate() {
            let next_lm = layer_markers.get(i + 1).copied().unwrap_or(usize::MAX);
            if extrude_lines.iter().any(|&ex| ex > lm && ex < next_lm) {
                first_extruding_layer = Some(lm);
                break;
            }
        }
        first_extruding_layer.unwrap_or(extrude_lines[0])
    };
    let last_extrude_line: usize = extrude_lines.last().copied().unwrap_or(0);

    let mut errors: Vec<Issue> = Vec::new();
    let mut warnings: Vec<Issue> = Vec::new();
    let mut has_g90 = false;
    let mut has_e_mode = false;
    let mut has_start_macro = false;
    let mut is_abs_pos = true;
    let mut is_abs_e = true;
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    let mut cur_e = 0.0_f64;
    let mut modal_f: Option<f64> = None;
    let mut in_toolchange_block = false;
    let mut in_wipe_block = false;
    let mut in_epilogue = false;
    let max_retract_f = machine.max_retract_speed * 60.0 * 1.05;
    let mut retract_bug_count = 0usize;

    for (idx, &raw) in all_lines.iter().enumerate() {
        let line_no = idx + 1;
        let (code_raw, comment_opt) = match raw.find(';') {
            Some(pos) => (&raw[..pos], Some(&raw[pos + 1..])),
            None => (raw, None),
        };
        let comment_upper = comment_opt.map(|c| c.trim().to_ascii_uppercase());
        let first_tok_upper = code_raw
            .split_whitespace()
            .next()
            .map(|t| t.to_ascii_uppercase())
            .unwrap_or_default();

        if matches!(first_tok_upper.as_str(), "PRINT_START" | "START_PRINT") {
            has_start_macro = true;
        }

        // Detect end-gcode / epilogue boundary after the last extrusion move.
        if !extrude_lines.is_empty() && idx > last_extrude_line {
            let is_end_comment = comment_upper.as_deref().is_some_and(|cu| {
                cu.contains("MACHINE_END_GCODE")
                    || cu.contains("END_GCODE")
                    || cu.contains("EXECUTABLE_BLOCK_END")
                    || cu.contains("END_OF_PRINT")
                    || cu.contains("END GCODE")
            });
            let is_end_cmd = matches!(
                first_tok_upper.as_str(),
                "PRINT_END" | "END_PRINT" | "M84" | "M18"
            );
            if is_end_comment || is_end_cmd {
                in_epilogue = true;
            }
        }

        // Track AMS / toolchange blocks so filament-cutter & unload moves aren't flagged.
        if comment_upper.as_deref().is_some_and(is_audit_layer_marker) {
            in_toolchange_block = false;
        }
        if first_tok_upper == "M620"
            || comment_upper.as_deref().is_some_and(|cu| {
                cu == "CHANGE_FILAMENT"
                    || cu.starts_with("CHANGE_FILAMENT ")
                    || cu == "CHANGE_FILAMENT_START"
                    || cu == "CP TOOLCHANGE START"
            })
        {
            in_toolchange_block = true;
        }

        if comment_upper.as_deref().is_some_and(|cu| cu == "WIPE_START") {
            in_wipe_block = true;
        }

        let w = parse_gcode_words(raw);

        if !extrude_lines.is_empty()
            && idx > last_extrude_line
            && matches!(w.m_val, Some(104) | Some(140))
            && w.s_val.is_some_and(|s| s <= 0.0)
        {
            in_epilogue = true;
        }

        if w.g_val == Some(90) {
            has_g90 = true;
            is_abs_pos = true;
        } else if w.g_val == Some(91) {
            is_abs_pos = false;
        }
        if w.m_val == Some(82) {
            has_e_mode = true;
            is_abs_e = true;
        } else if w.m_val == Some(83) {
            has_e_mode = true;
            is_abs_e = false;
        }

        if w.g_val == Some(92) {
            if let Some(ev) = w.e_val {
                cur_e = ev;
            }
            if let Some(xv) = w.x_val {
                cx = xv;
            }
            if let Some(yv) = w.y_val {
                cy = yv;
            }
            continue;
        }

        if matches!(w.g_val, Some(0) | Some(1) | Some(2) | Some(3)) {
            if let Some(f) = w.f_val {
                modal_f = Some(f);
            }
            let nx = match w.x_val {
                Some(x) if is_abs_pos => x,
                Some(dx) => cx + dx,
                None => cx,
            };
            let ny = match w.y_val {
                Some(y) if is_abs_pos => y,
                Some(dy) => cy + dy,
                None => cy,
            };
            let xy_dist = (nx - cx).hypot(ny - cy);
            cx = nx;
            cy = ny;

            if let Some(ev) = w.e_val {
                let de = if is_abs_e {
                    let d = ev - cur_e;
                    cur_e = ev;
                    d
                } else {
                    cur_e += ev;
                    ev
                };

                let in_print_body =
                    idx >= first_body_line && !in_epilogue && !in_toolchange_block;
                let is_epilogue_unload =
                    !extrude_lines.is_empty() && idx > last_extrude_line && de <= -5.0;

                if in_print_body
                    && !is_epilogue_unload
                    && matches!(w.g_val, Some(0) | Some(1))
                {
                    let is_pure_retract_or_unretract = !w.has_xy && de.abs() > 1e-6;
                    let is_wipe_retract = (w.has_xy || in_wipe_block) && de < -1e-6;

                    // Ignore sub-2-micron quantization dust inside wipe-while-retracting moves
                    // (e.g. G1 X... Y... E-.00004 where 3-decimal XY rounding collapses xy_dist).
                    let is_wipe_dust = is_wipe_retract && de.abs() < 0.002;

                    if !is_wipe_dust && (is_pure_retract_or_unretract || is_wipe_retract) {
                        let (bad_f, reported_speed_mm_s) = if in_wipe_block && is_wipe_retract {
                            // Inside an explicit slicer `;WIPE_START..;WIPE_END` block, modal F is
                            // the XY wipe speed cap and firmware planners automatically throttle
                            // combined XY+E moves to the extruder's max velocity (M203 E).
                            (false, None)
                        } else if is_wipe_retract && xy_dist > 1e-4 {
                            // Unmarked combined XY+E wipe-while-retracting move outside WIPE_START.
                            let wipe_e_limit = (machine.max_retract_speed * 2.5).max(120.0);
                            match modal_f {
                                None => (true, None),
                                Some(f) if f <= 1e-6 => (true, Some(0.0)),
                                Some(f) => {
                                    let dt = xy_dist / (f / 60.0);
                                    let eff_e_speed = de.abs() / dt;
                                    (eff_e_speed > wipe_e_limit, Some(eff_e_speed))
                                }
                            }
                        } else {
                            // Pure E-only retract/unretract.
                            match modal_f {
                                None => (true, None),
                                Some(f) => (f > max_retract_f, Some(f / 60.0)),
                            }
                        };

                        if bad_f {
                            retract_bug_count += 1;
                            if retract_bug_count <= 5 {
                                let f_desc = match modal_f {
                                    Some(f) => format!("F{:.1}", f),
                                    None => "no feedrate".to_string(),
                                };
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "retraction_feedrate_bug".into(),
                                    message: format!(
                                        "Line {}: retraction/unretraction move `{}` uses {} exceeding max retract feedrate {:.1} mm/min",
                                        line_no,
                                        raw.trim(),
                                        f_desc,
                                        max_retract_f
                                    ),
                                    node_index: None,
                                    feature_id: None,
                                    location_xyz: None,
                                    metric: reported_speed_mm_s,
                                });
                            }
                        }
                    }
                }
            }
        }

        if comment_upper.as_deref().is_some_and(|cu| cu == "WIPE_END") {
            in_wipe_block = false;
        }

        if first_tok_upper == "M621"
            || comment_upper.as_deref().is_some_and(|cu| {
                cu == "CHANGE_FILAMENT_END"
                    || cu == "CP TOOLCHANGE END"
                    || cu == "CHANGE_FILAMENT_DONE"
            })
        {
            in_toolchange_block = false;
        }
    }

    if !has_g90 || !has_e_mode {
        let mut missing = Vec::new();
        if !has_g90 {
            missing.push("G90");
        }
        if !has_e_mode {
            missing.push("M82/M83");
        }
        if has_start_macro {
            warnings.push(Issue {
                severity: Severity::Warning,
                code: "missing_gcode_mode".into(),
                message: format!(
                    "G-code relies on PRINT_START/START_PRINT macro without explicit top-level positioning/extrusion mode(s): {}",
                    missing.join(", ")
                ),
                node_index: None,
                feature_id: None,
                location_xyz: None,
                metric: None,
            });
        } else {
            errors.push(Issue {
                severity: Severity::Error,
                code: "missing_gcode_mode".into(),
                message: format!(
                    "G-code missing required positioning/extrusion mode(s): {}",
                    missing.join(", ")
                ),
                node_index: None,
                feature_id: None,
                location_xyz: None,
                metric: None,
            });
        }
    }

    (errors, warnings)
}

/// Audit raw G-code text for G90 and M82/M83 modal safety and retraction feedrate bugs.
pub fn audit_raw_gcode(gcode: &str, machine: &MachineProfile) -> (Vec<Issue>, Vec<Issue>) {
    audit_gcode_lines(gcode.lines(), machine)
}

/// Check 11: Audit compiled G-code for G90/M83 modes and retraction feedrate bugs.
fn audit_compiled_gcode(
    compiled: &CompiledProgram,
    machine: &MachineProfile,
    errors: &mut Vec<Issue>,
    warnings: &mut Vec<Issue>,
) {
    let (errs, warns) = audit_gcode_lines(compiled.lines.iter().map(|s| s.as_str()), machine);
    errors.extend(errs);
    warnings.extend(warns);
}

/// Deposited Z-interval and thermal state for an XY cell in the 3D occupancy grid.
#[derive(Debug, Clone, Copy)]
struct DepositInterval {
    z_lo: f64,
    z_hi: f64,
    step_id: i32,
    dep_t: f64,
    dep_temp_c: f64,
    tau_eff_s: f64,
}

/// Effective FDM bead cooling time constant (seconds) grounded in Bellehumeur et al. (2004),
/// Costa et al. (2015, 2017), Nusselt-Reynolds sublinear fan convection, and Heisler Biot core lag.
fn bead_thermal_tau_s(
    lw_mm: f64,
    lh_mm: f64,
    fan_pct: f64,
    aux_fan_pct: f64,
    machine: &MachineProfile,
) -> f64 {
    let nd = machine.nozzle_diameter.max(0.1);
    let w = if lw_mm.is_finite() && lw_mm > 1e-3 {
        lw_mm
    } else {
        1.05 * nd
    };
    let h = if lh_mm.is_finite() && lh_mm > 1e-3 {
        lh_mm
    } else {
        0.50 * nd
    };

    let bead_lc = |bw: f64, bh: f64| -> f64 {
        let area = if bw >= bh {
            (bw - bh) * bh + std::f64::consts::PI * (0.5 * bh) * (0.5 * bh)
        } else {
            std::f64::consts::PI * (0.5 * bw) * (0.5 * bh)
        };
        let p_exp = (bw + std::f64::consts::PI * bh).max(1e-6);
        area / p_exp
    };

    let w0 = 1.05 * nd;
    let h0 = 0.50 * nd;
    let lc = bead_lc(w, h);
    let lc0 = bead_lc(w0, h0).max(1e-6);
    let lc_ratio = (lc / lc0).clamp(0.25, 4.0);

    let mat = &machine.material;
    let f = (fan_pct / 100.0).clamp(0.0, 1.0);
    let f_aux = (aux_fan_pct / 100.0).clamp(0.0, 1.0);
    let h_nat = mat.h_nat_w_m2k.max(1.0);
    let h_forced = mat.h_forced_w_m2k.max(0.0);
    let h_eff = h_nat + h_forced * f.powf(0.65) + 0.60 * h_forced * f_aux.powf(0.65);
    let f_ref = (mat.max_fan_speed_pct / 100.0).clamp(0.0, 1.0);
    let h_ref = h_nat + h_forced * f_ref.powf(0.65);

    let k = mat.thermal_conductivity_w_mk.max(0.05);
    let bi = h_eff * (lc * 1e-3) / k;
    let biot_factor = 1.0 + bi / 3.0;

    (mat.tau_cool_s.max(0.5) * lc_ratio * (h_ref / h_eff) * biot_factor).clamp(0.5, 300.0)
}

/// Minimum interface time above Tg (seconds) required for reptation weld healing,
/// derived from material glass-transition temperature (low-Tg PLA/TPU <= 60 C: 8.0 s,
/// scaling linearly up to high-Tg amorphous ABS/ASA >= 105 C: 11.5 s).
#[inline]
fn material_min_weld_time_s(t_glass_c: f64) -> f64 {
    let frac = ((t_glass_c - 60.0) / 45.0).clamp(0.0, 1.0);
    8.0 + 3.5 * frac
}

/// Local equilibrium temperature (C) blending ambient air and heated-bed thermal boundary layer
/// (Costa et al. 2015; Compton & Post 2017).
#[inline]
fn equilibrium_temp_c(z_mm: f64, t_amb: f64, t_bed: f64) -> f64 {
    let bed_weight = (-z_mm.max(0.0) / 1.2).exp();
    t_amb + bed_weight * (t_bed - t_amb)
}

/// Insert a `DepositInterval` into a cell's sorted Z-interval list, merging overlapping intervals.
#[allow(clippy::too_many_arguments)]
fn stamp_z_interval(
    cell: &mut Vec<DepositInterval>,
    z_lo: f64,
    z_hi: f64,
    stamp: i32,
    deposit_time_s: f64,
    dep_temp_c: f64,
    tau_eff_s: f64,
) {
    let mut lo = z_lo;
    let mut hi = z_hi;
    let mut st = stamp;
    let mut dep_t = deposit_time_s;
    let mut dep_temp = dep_temp_c;
    let mut tau_eff = tau_eff_s;
    let mut i = 0;
    while i < cell.len() {
        let iv = cell[i];
        if iv.z_lo <= hi + 1e-6 && lo <= iv.z_hi + 1e-6 {
            lo = lo.min(iv.z_lo);
            hi = hi.max(iv.z_hi);
            if iv.step_id > st || (iv.step_id == st && iv.dep_t > dep_t) {
                st = iv.step_id;
                dep_t = iv.dep_t;
                dep_temp = iv.dep_temp_c;
                tau_eff = iv.tau_eff_s;
            }
            cell.remove(i);
        } else {
            i += 1;
        }
    }
    let pos = cell.partition_point(|iv| iv.z_lo < lo);
    cell.insert(
        pos,
        DepositInterval {
            z_lo: lo,
            z_hi: hi,
            step_id: st,
            dep_t,
            dep_temp_c: dep_temp,
            tau_eff_s: tau_eff,
        },
    );
}

fn infer_path_layer_bucket(path: &ExtrudePath) -> i32 {
    if let Some(li) = path.provenance.layer_index {
        return li as i32;
    }
    let z_mid = if path.points.is_empty() {
        0.0
    } else {
        path.points.iter().map(|p| p[2]).sum::<f64>() / path.points.len() as f64
    };
    let lh = path.recipe.layer_height.mean().max(0.05);
    ((z_mid / lh).round() as i32 - 1).max(0)
}

fn segment_value_min_max(v: &SegmentValue) -> Option<(f64, f64)> {
    match v {
        SegmentValue::Scalar(x) => Some((*x, *x)),
        SegmentValue::PerSegment(arr) => {
            if arr.is_empty() {
                None
            } else {
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for &x in arr {
                    lo = lo.min(x);
                    hi = hi.max(x);
                }
                Some((lo, hi))
            }
        }
    }
}

fn path_xy_bbox(pts: &[Vec3]) -> (f64, f64, f64, f64) {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in pts {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_y = min_y.min(p[1]);
        max_y = max_y.max(p[1]);
    }
    (min_x, max_x, min_y, max_y)
}

fn polylines_overlap_xy(a: &[Vec3], b: &[Vec3], tol: f64) -> bool {
    let check = |pts: &[Vec3], segs: &[Vec3]| -> bool {
        if segs.len() < 2 {
            return false;
        }
        for p in pts {
            let p2 = [p[0], p[1]];
            for w in segs.windows(2) {
                let s0 = [w[0][0], w[0][1]];
                let s1 = [w[1][0], w[1][1]];
                if p2[0] < s0[0].min(s1[0]) - tol
                    || p2[0] > s0[0].max(s1[0]) + tol
                    || p2[1] < s0[1].min(s1[1]) - tol
                    || p2[1] > s0[1].max(s1[1]) + tol
                {
                    continue;
                }
                if point_to_segment_dist_2d(p2, s0, s1) <= tol {
                    return true;
                }
            }
        }
        false
    };
    check(a, b) || check(b, a)
}

/// Run all physical, geometric, kinematic, thermal, target-fidelity, machine-safety, and G-code checks.
pub fn verify_program(
    program: &Program,
    compiled: Option<&CompiledProgram>,
    target: Option<&TargetGeometry>,
) -> VerificationReport {
    verify_program_with_stress(program, compiled, target, None)
}

/// Run all verification checks with an optional external ground-truth `StressField`.
pub fn verify_program_with_stress(
    program: &Program,
    compiled: Option<&CompiledProgram>,
    target: Option<&TargetGeometry>,
    stress_field: Option<&StressField>,
) -> VerificationReport {
    let machine = &program.machine;
    let nodes: &[IRNode] = match compiled {
        Some(c) if !c.resolved_nodes.is_empty() => &c.resolved_nodes,
        _ => &program.nodes,
    };

    let mut errors: Vec<Issue> = Vec::new();
    let mut warnings: Vec<Issue> = Vec::new();

    // ------------------------------------------------------------------
    // Check 1: Printable Volume & global extents
    // ------------------------------------------------------------------
    let mut extrude_length = 0.0;
    let mut travel_length = 0.0;
    let mut travel_count = 0usize;
    let mut retraction_count = 0usize;
    let mut pause_count = 0usize;
    let mut tool_change_count = 0usize;
    let mut max_z = 0.0_f64;
    let mut min_z = f64::INFINITY;

    let mut xy_min_x = f64::INFINITY;
    let mut xy_max_x = f64::NEG_INFINITY;
    let mut xy_min_y = f64::INFINITY;
    let mut xy_max_y = f64::NEG_INFINITY;
    let mut has_xy_pts = false;

    let (xmin_b, xmax_b, ymin_b, ymax_b) = machine.bed_bounds_object();

    for (idx, node) in nodes.iter().enumerate() {
        match node {
            IRNode::Pause(_) => {
                pause_count += 1;
            }
            IRNode::ToolChange(_) => {
                tool_change_count += 1;
            }
            IRNode::Macro(_) => {}
            IRNode::RawPassthrough { label, lines } => {
                if label == "wipe"
                    && lines
                        .iter()
                        .any(|l| l.contains("E-") || l.contains("e-"))
                {
                    retraction_count += 1;
                } else if label == "ams_toolchange" {
                    tool_change_count += 1;
                }
            }
            IRNode::Extrude(path) => {
                extrude_length += path.length();
                let mut flagged = false;
                for &p in &path.points {
                    has_xy_pts = true;
                    xy_min_x = xy_min_x.min(p[0]);
                    xy_max_x = xy_max_x.max(p[0]);
                    xy_min_y = xy_min_y.min(p[1]);
                    xy_max_y = xy_max_y.max(p[1]);
                    max_z = max_z.max(p[2]);
                    min_z = min_z.min(p[2]);
                    if !flagged
                        && (p[0] < xmin_b - 1e-6
                            || p[0] > xmax_b + 1e-6
                            || p[1] < ymin_b - 1e-6
                            || p[1] > ymax_b + 1e-6
                            || p[2] <= 0.0
                            || p[2] > machine.printable_height + 1e-6)
                    {
                        flagged = true;
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "outside_printable_area".into(),
                            message: format!(
                                "ExtrudePath point ({:.2}, {:.2}, {:.2}) outside printable volume X[{:.1},{:.1}] Y[{:.1},{:.1}] Z(0,{:.1}]",
                                p[0], p[1], p[2], xmin_b, xmax_b, ymin_b, ymax_b, machine.printable_height
                            ),
                            node_index: Some(idx),
                            feature_id: Some(path.provenance.feature_id.clone()),
                            location_xyz: Some(p),
                            metric: None,
                        });
                    }
                }
            }
            IRNode::Travel(t) => {
                travel_count += 1;
                if t.retract && t.retract_distance > 0.0 {
                    retraction_count += 1;
                }
                for w in t.points.windows(2) {
                    travel_length += dist3(w[0], w[1]);
                }
                if let Some(ref wp) = t.wipe_points {
                    for w in wp.windows(2) {
                        travel_length += dist3(w[0], w[1]);
                    }
                }
                let mut flagged = false;
                let mut check_pts = |pts: &[Vec3]| {
                    for &p in pts {
                        has_xy_pts = true;
                        xy_min_x = xy_min_x.min(p[0]);
                        xy_max_x = xy_max_x.max(p[0]);
                        xy_min_y = xy_min_y.min(p[1]);
                        xy_max_y = xy_max_y.max(p[1]);
                        max_z = max_z.max(p[2]);
                        if !flagged
                            && (p[0] < xmin_b - 1e-6
                                || p[0] > xmax_b + 1e-6
                                || p[1] < ymin_b - 1e-6
                                || p[1] > ymax_b + 1e-6
                                || p[2] <= 0.0
                                || p[2] > machine.printable_height + 1e-6)
                        {
                            flagged = true;
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "outside_printable_area".into(),
                                message: format!(
                                    "TravelMove point ({:.2}, {:.2}, {:.2}) outside printable volume",
                                    p[0], p[1], p[2]
                                ),
                                node_index: Some(idx),
                                feature_id: Some(t.provenance.feature_id.clone()),
                                location_xyz: Some(p),
                                metric: None,
                            });
                        }
                    }
                };
                check_pts(&t.points);
                if let Some(ref wp) = t.wipe_points {
                    check_pts(wp);
                }
            }
        }
    }

    // Run S-curve kinematic simulation first so Check 2 thermal weld history uses true kinematic timestamps.
    let kin = simulate_kinematics(nodes, machine);

    // ------------------------------------------------------------------
    // Check 2 (3D Printhead Clearance Cone Collision),
    // Check 3 (Order-Aware Overhang, Bridge & Sideways-Ledge) &
    // NIST-Inspired Material-Aware Local Thermal Weld History
    // ------------------------------------------------------------------
    let mut collision_count = 0usize;
    let mut overhang_bad_len = 0.0;
    let mut non_bed_extrude_len = 0.0;
    let mut weld_score_sum = 0.0_f64;
    let mut weld_contact_count = 0usize;
    let mut cold_weld_contacts = 0usize;
    let mut quenched_weld_contacts = 0usize;
    let mut quenched_time_sum_s = 0.0_f64;
    let mut thermal_slump_contacts = 0usize;
    let mut unthrottled_slump_contacts = 0usize;

    if has_xy_pts {
        let pad = machine.printhead.shroud_radius + 4.0;
        let gx_min = xy_min_x - pad;
        let gx_max = xy_max_x + pad;
        let gy_min = xy_min_y - pad;
        let gy_max = xy_max_y + pad;

        let span_x = (gx_max - gx_min).max(1.0);
        let span_y = (gy_max - gy_min).max(1.0);
        let mut cell = 0.45_f64;
        let max_dim = 560.0_f64;
        if span_x.max(span_y) / cell > max_dim {
            cell = span_x.max(span_y) / max_dim;
        }
        let inv_cell = 1.0 / cell;

        let nx = (span_x / cell).ceil() as usize + 2;
        let ny = (span_y / cell).ceil() as usize + 2;
        // Multi-interval 3D Z-occupancy per XY cell: sorted non-overlapping DepositInterval entries
        let mut z_grid: Vec<Vec<DepositInterval>> = vec![Vec::new(); ny * nx];

        let tip_kernel = disk_offsets(machine.printhead.tip_radius, cell, 0.0, 1);
        let shroud_kernel = build_shroud_kernel(machine, cell);
        let min_shroud_clear = shroud_kernel
            .iter()
            .map(|&(_, _, c)| c)
            .fold(1e9_f64, f64::min);

        let support_r = (2.5 * machine.nozzle_diameter).max(1.5);
        let sup_kernel = disk_offsets(support_r, cell, 0.0, 1);

        let recent_steps = ((2.0 / cell).ceil() as i32).max(4);
        let mut global_step: i32 = 0;
        let mut max_deposited_z = 0.0_f64;
        let mut sim_time_s = 0.0_f64;

        let shroud_stride = ((1.0 / cell).round() as usize).max(1);
        let default_lh = (0.5 * machine.nozzle_diameter).max(0.2);

        // Precompute nominal max Z per layer_index in O(N) so multi-node scarf ramps
        // (split across ;TYPE: changes like Outer wall -> Overhang wall) know the current layer's Z top.
        let mut layer_max_z: HashMap<usize, f64> = HashMap::new();
        for node in nodes {
            if let IRNode::Extrude(ep) = node {
                if let Some(li) = ep.provenance.layer_index {
                    let z_hi = ep.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                    if z_hi.is_finite() {
                        layer_max_z
                            .entry(li)
                            .and_modify(|v| *v = v.max(z_hi))
                            .or_insert(z_hi);
                    }
                }
            }
        }

        // Reusable scratch buffers (zero heap allocations in inner loops)
        let mut s_pts: Vec<Vec3> = Vec::with_capacity(512);
        let mut s_ds: Vec<f64> = Vec::with_capacity(512);
        let mut s_lh: Vec<f64> = Vec::with_capacity(512);
        let mut s_lw: Vec<f64> = Vec::with_capacity(512);
        let mut s_spd: Vec<f64> = Vec::with_capacity(512);
        let mut s_time: Vec<f64> = Vec::with_capacity(512);
        let mut s_dep_temp: Vec<f64> = Vec::with_capacity(512);
        let mut s_tau_eff: Vec<f64> = Vec::with_capacity(512);
        let mut iy_all: Vec<isize> = Vec::with_capacity(512);
        let mut ix_all: Vec<isize> = Vec::with_capacity(512);
        let mut in_air_flags: Vec<bool> = Vec::with_capacity(512);
        let mut steep_flags: Vec<bool> = Vec::with_capacity(512);
        let mut lat_hit_flags: Vec<bool> = Vec::with_capacity(512);
        let mut lateral_collision_warn_count = 0usize;

        let check_shroud_slice = |z_grid: &[Vec<DepositInterval>],
                                  pts: &[Vec3],
                                  iys: &[isize],
                                  ixs: &[isize],
                                  max_dep_z: f64|
         -> (Option<Vec3>, f64) {
            if shroud_kernel.is_empty() || pts.is_empty() {
                return (None, 0.0);
            }
            let mut worst_pen = 0.0_f64;
            let mut worst_loc: Option<Vec3> = None;
            let mut ci = 0usize;
            while ci < pts.len() {
                let p = pts[ci];
                if max_dep_z > p[2] + min_shroud_clear {
                    let cy = iys[ci];
                    let cx = ixs[ci];
                    for &(dy, dx, cz) in &shroud_kernel {
                        let yy = cy + dy;
                        let xx = cx + dx;
                        if yy >= 0 && (yy as usize) < ny && xx >= 0 && (xx as usize) < nx {
                            let intervals = &z_grid[yy as usize * nx + xx as usize];
                            if let Some(iv) = intervals.last() {
                                let pen = iv.z_hi - (p[2] + cz);
                                if pen > worst_pen {
                                    worst_pen = pen;
                                    worst_loc = Some(p);
                                }
                            }
                        }
                    }
                }
                ci += shroud_stride;
            }
            (worst_loc, worst_pen)
        };

        let has_passthrough_toolchanges = nodes.iter().any(|n| {
            matches!(
                n,
                IRNode::RawPassthrough { label, .. } if label == "ams_toolchange"
            )
        });

        for (idx, node) in nodes.iter().enumerate() {
            match node {
                IRNode::Extrude(path) => {
                    if path.points.is_empty() {
                        continue;
                    }
                    sample_polyline(
                        &path.points,
                        cell,
                        Some(&path.recipe.layer_height),
                        Some(&path.recipe.line_width),
                        Some(&path.recipe.print_speed),
                        &mut s_pts,
                        &mut s_ds,
                        &mut s_lh,
                        &mut s_lw,
                        &mut s_spd,
                    );
                    let n_samp = s_pts.len();
                    if let Some(&t_start) = kin.node_start_times_s.get(&idx) {
                        sim_time_s = t_start;
                    }
                    let nom_time: f64 = (0..n_samp)
                        .map(|k| s_ds[k] / s_spd[k].clamp(1e-3, machine.max_velocity))
                        .sum();
                    let time_scale = match kin.node_durations_s.get(&idx).copied() {
                        Some(dur) if dur > 0.0 && nom_time > 1e-9 => dur / nom_time,
                        Some(dur) if dur <= 0.0 => 0.0,
                        _ => 1.0,
                    };
                    s_time.clear();
                    s_time.resize(n_samp, 0.0);
                    s_dep_temp.clear();
                    s_dep_temp.resize(n_samp, 0.0);
                    s_tau_eff.clear();
                    s_tau_eff.resize(n_samp, 0.0);
                    iy_all.clear();
                    ix_all.clear();
                    for &p in &s_pts {
                        let ix = (((p[0] - gx_min) * inv_cell) as isize).clamp(0, nx as isize - 1);
                        let iy = (((p[1] - gy_min) * inv_cell) as isize).clamp(0, ny as isize - 1);
                        ix_all.push(ix);
                        iy_all.push(iy);
                    }

                    in_air_flags.clear();
                    in_air_flags.resize(n_samp, false);
                    steep_flags.clear();
                    steep_flags.resize(n_samp, false);
                    let check_lateral = matches!(path.recipe.line_width, SegmentValue::PerSegment(_))
                        && matches!(path.role, Role::OuterWall | Role::InnerWall)
                        && n_samp >= 2;
                    if check_lateral {
                        lat_hit_flags.clear();
                        lat_hit_flags.resize(n_samp, false);
                    }
                    let path_start_step = global_step;

                    let mut tip_hit_loc: Option<Vec3> = None;
                    let mut tip_hit_pen = 0.0_f64;
                    let mut shroud_hit_loc: Option<Vec3> = None;
                    let mut shroud_hit_pen = 0.0_f64;

                    let path_z_min = path.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
                    let path_z_max = path.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                    let path_lh_max = s_lh.iter().copied().fold(default_lh, f64::max);
                    let layer_z_hi = path
                        .provenance
                        .layer_index
                        .and_then(|li| layer_max_z.get(&li).copied())
                        .unwrap_or(path_z_max)
                        .max(path_z_max);
                    let path_has_scarf_ramp = ((path_z_max - path_z_min) > 1e-4
                        && (layer_z_hi - path_z_min) <= 1.25 * path_lh_max)
                        || ((layer_z_hi - path_z_min) > 0.02
                            && (layer_z_hi - path_z_min) <= 1.05 * path_lh_max);

                    let chunk = ((1.6 / cell).round() as usize).max(4);
                    let mut start_k = 0usize;
                    while start_k < n_samp {
                        let end_k = (start_k + chunk).min(n_samp);

                        // Shroud check on chunk before stamping
                        let mut min_z_chunk = f64::INFINITY;
                        for k in start_k..end_k {
                            min_z_chunk = min_z_chunk.min(s_pts[k][2]);
                        }
                        if max_deposited_z > min_z_chunk + min_shroud_clear {
                            let (loc, pen) = check_shroud_slice(
                                &z_grid,
                                &s_pts[start_k..end_k],
                                &iy_all[start_k..end_k],
                                &ix_all[start_k..end_k],
                                max_deposited_z,
                            );
                            if let Some(l) = loc {
                                if pen > shroud_hit_pen {
                                    shroud_hit_pen = pen;
                                    shroud_hit_loc = Some(l);
                                }
                            }
                        }

                        for k in start_k..end_k {
                            let p = s_pts[k];
                            let z_k = p[2];
                            let lh_k = s_lh[k];
                            let lw_k = s_lw[k];
                            let spd_k = s_spd[k].clamp(1e-3, machine.max_velocity);
                            let t_k = sim_time_s;
                            s_time[k] = t_k;
                            sim_time_s += (s_ds[k] / spd_k) * time_scale;
                            let iy_k = iy_all[k];
                            let ix_k = ix_all[k];
                            let cutoff_step = global_step + (k - start_k) as i32 - recent_steps;

                            // Nozzle tip collision check against 3D Z-intervals (allows air cavities under arches
                            // and same-layer scarf-seam Z ramps that intentionally dip inside the current layer)
                            let mut z_tip_tol = z_k + 0.5 * lh_k;
                            if path_has_scarf_ramp && z_k < layer_z_hi - 0.005 {
                                z_tip_tol = z_tip_tol.max(layer_z_hi + 0.02);
                            }
                            for &(dy, dx, _) in &tip_kernel {
                                let yy = iy_k + dy;
                                let xx = ix_k + dx;
                                if yy >= 0 && (yy as usize) < ny && xx >= 0 && (xx as usize) < nx {
                                    let cell_idx = yy as usize * nx + xx as usize;
                                    for iv in &z_grid[cell_idx] {
                                        if iv.step_id < cutoff_step
                                            && iv.z_lo <= z_tip_tol
                                            && iv.z_hi > z_tip_tol + 0.02
                                        {
                                            let pen = iv.z_hi - z_tip_tol;
                                            if pen > tip_hit_pen {
                                                tip_hit_pen = pen;
                                                tip_hit_loc = Some(p);
                                            }
                                        }
                                    }
                                }
                            }

                            // Check 3: Order-aware overhang, bridge & sideways-ledge + Local Thermal Weld History
                            let mut dep_temp_0 =
                                0.85 * path.recipe.nozzle_temp + 0.15 * path.recipe.bed_temp;
                            let is_first_layer_bed = path.provenance.layer_index == Some(0)
                                && z_k <= 1.25 * lh_k;
                            let is_ironing = path.provenance.feature_id.contains("ironing");
                            let is_passthrough_wipe_tower =
                                path.role == Role::Wipe && has_passthrough_toolchanges;
                            if z_k > 1.6 * lh_k
                                && !is_first_layer_bed
                                && !is_ironing
                                && !is_passthrough_wipe_tower
                                && !matches!(path.role, Role::Skirt | Role::Brim)
                            {
                                non_bed_extrude_len += s_ds[k];
                                let mut any_old = false;
                                let mut z_near = 0.0_f64;
                                let mut has_near = false;
                                let mut has_ledge_sup = false;
                                let mut min_below_step = f64::INFINITY;
                                let mut min_any_step = f64::INFINITY;
                                let mut weld_sub_z = f64::NEG_INFINITY;
                                let mut weld_sub_t: Option<f64> = None;
                                let mut weld_sub_temp = path.recipe.nozzle_temp;
                                let mut weld_sub_tau = machine.material.tau_cool_s.max(0.5);

                                let z_floor = z_k - 2.2 * lh_k;
                                let z_below_ceil = z_k - 0.05 * lh_k;
                                let z_near_ceil = z_k + 0.05 * lh_k;
                                let z_wall_ceil = z_k + 0.25 * lh_k;
                                let near_r = (1.15 * lw_k).max(cell * 1.45);
                                let ledge_r = (0.95 * lw_k).max(cell * 1.05);

                                for &(dy, dx, d) in &sup_kernel {
                                    let yy = iy_k + dy;
                                    let xx = ix_k + dx;
                                    if yy >= 0
                                        && (yy as usize) < ny
                                        && xx >= 0
                                        && (xx as usize) < nx
                                    {
                                        let cell_idx = yy as usize * nx + xx as usize;
                                        for iv in &z_grid[cell_idx] {
                                            if iv.step_id < cutoff_step {
                                                any_old = true;
                                                // Strictly below/at z_k, or a BrickLayers-staggered adjacent wall (up to +0.6*lh)
                                                // whose merged Z-interval extends below z_k; ignore much taller walls.
                                                if d <= near_r {
                                                    if iv.z_hi <= z_near_ceil {
                                                        if !has_near || iv.z_hi > z_near {
                                                            z_near = iv.z_hi;
                                                            has_near = true;
                                                        }
                                                        if iv.z_hi >= z_floor
                                                            && iv.z_hi < z_below_ceil
                                                            && iv.z_hi > weld_sub_z
                                                        {
                                                            weld_sub_z = iv.z_hi;
                                                            weld_sub_t = Some(iv.dep_t);
                                                            weld_sub_temp = iv.dep_temp_c;
                                                            weld_sub_tau = iv.tau_eff_s;
                                                        }
                                                    } else if iv.z_lo < z_below_ceil
                                                        && iv.z_hi <= z_k + 0.6 * lh_k
                                                    {
                                                        if !has_near || z_below_ceil > z_near {
                                                            z_near = z_below_ceil;
                                                            has_near = true;
                                                        }
                                                    }
                                                }
                                                if iv.z_hi >= z_floor && iv.z_hi <= z_wall_ceil {
                                                    if d < min_any_step {
                                                        min_any_step = d;
                                                    }
                                                    if d <= ledge_r {
                                                        has_ledge_sup = true;
                                                    }
                                                    if iv.z_hi < z_below_ceil
                                                        && d < min_below_step
                                                    {
                                                        min_below_step = d;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }

                                if let Some(prev_t) = weld_sub_t {
                                    let dt_sub = (t_k - prev_t).max(0.0);
                                    let mat = &machine.material;
                                    let t_amb = mat.t_ambient_c;
                                    let t_glass = mat.t_glass_c;
                                    let t_slump = mat.t_slump_c;
                                    let t_eq = equilibrium_temp_c(
                                        weld_sub_z,
                                        t_amb,
                                        path.recipe.bed_temp,
                                    );
                                    let t_sub = t_eq
                                        + (weld_sub_temp - t_eq)
                                            * (-dt_sub / weld_sub_tau.max(0.5)).exp();
                                    dep_temp_0 =
                                        0.80 * path.recipe.nozzle_temp + 0.20 * t_sub;
                                    let cold_span = (t_glass - t_amb).max(5.0);
                                    let hot_span = (path.recipe.nozzle_temp - t_slump).max(10.0);
                                    let weld_score = if t_sub < t_glass {
                                        cold_weld_contacts += 1;
                                        let aux_pct = if machine.fans.has_aux_fan {
                                            path.recipe.aux_fan_speed.unwrap_or(0.0)
                                        } else {
                                            0.0
                                        };
                                        let tau_new = bead_thermal_tau_s(
                                            lw_k,
                                            lh_k,
                                            path.recipe.fan_speed,
                                            aux_pct,
                                            machine,
                                        );
                                        let t_int = 0.5 * (path.recipe.nozzle_temp + t_sub);
                                        let t_above_tg = if t_int <= t_glass {
                                            0.0
                                        } else if t_eq >= t_glass {
                                            f64::INFINITY
                                        } else {
                                            tau_new * ((t_int - t_eq) / (t_glass - t_eq)).ln()
                                        };
                                        if t_above_tg < material_min_weld_time_s(t_glass) {
                                            quenched_weld_contacts += 1;
                                            quenched_time_sum_s += t_above_tg;
                                        }
                                        ((t_sub - t_amb) / cold_span).clamp(0.1, 1.0)
                                    } else if t_sub > t_slump {
                                        thermal_slump_contacts += 1;
                                        if spd_k > machine.min_print_speed * 1.2 {
                                            unthrottled_slump_contacts += 1;
                                        }
                                        ((path.recipe.nozzle_temp - t_sub) / hot_span)
                                            .clamp(0.2, 1.0)
                                    } else {
                                        1.0
                                    };
                                    weld_score_sum += weld_score;
                                    weld_contact_count += 1;
                                }

                                if !any_old {
                                    if z_k > 2.2 * lh_k {
                                        in_air_flags[k] = true;
                                    }
                                } else {
                                    let z_n = if has_near { z_near } else { 0.0 };
                                    let steep_step_limit = (1.1 * lw_k).max(cell * 1.45);
                                    if path.role == Role::SupportFreeLedge && has_ledge_sup {
                                        // Sideways concentric ledge: held laterally by prior same-layer line
                                    } else if z_k - z_n > 2.2 * lh_k {
                                        in_air_flags[k] = true;
                                    } else if path.role == Role::SupportFreeLedge {
                                        if !has_ledge_sup && min_any_step > steep_step_limit {
                                            steep_flags[k] = true;
                                        }
                                    } else if min_below_step < f64::INFINITY {
                                        if min_below_step > steep_step_limit {
                                            steep_flags[k] = true;
                                        }
                                    } else if min_any_step > steep_step_limit {
                                        steep_flags[k] = true;
                                    }
                                }
                            }
                            let aux_pct = if machine.fans.has_aux_fan {
                                path.recipe.aux_fan_speed.unwrap_or(0.0)
                            } else {
                                0.0
                            };
                            s_dep_temp[k] = dep_temp_0;
                            s_tau_eff[k] = bead_thermal_tau_s(
                                lw_k,
                                lh_k,
                                path.recipe.fan_speed,
                                aux_pct,
                                machine,
                            );
                        }

                        // Lateral adjacent-bead overlap check before stamping chunk
                        if check_lateral && lateral_collision_warn_count < 5 {
                            let lat_cutoff = path_start_step.min(global_step - 20);
                            for k in start_k..end_k {
                                let p = s_pts[k];
                                let lw_k = s_lw[k];
                                let lh_k = s_lh[k];
                                if !lw_k.is_finite() || lw_k <= 0.0 || !lh_k.is_finite() || lh_k <= 0.0
                                {
                                    continue;
                                }
                                let (mut tx, mut ty) = if k + 1 < n_samp {
                                    (s_pts[k + 1][0] - p[0], s_pts[k + 1][1] - p[1])
                                } else {
                                    (p[0] - s_pts[k - 1][0], p[1] - s_pts[k - 1][1])
                                };
                                let mut t_len = tx.hypot(ty);
                                if t_len <= 1e-9 && k > 0 {
                                    tx = p[0] - s_pts[k - 1][0];
                                    ty = p[1] - s_pts[k - 1][1];
                                    t_len = tx.hypot(ty);
                                }
                                if t_len <= 1e-9 {
                                    continue;
                                }
                                let nx_v = -ty / t_len;
                                let ny_v = tx / t_len;
                                let z_k = p[2];
                                if path_has_scarf_ramp && z_k < layer_z_hi - 0.01 {
                                    continue;
                                }
                                let z_lo = (z_k - lh_k).max(0.0);
                                let off = 0.45 * lw_k;
                                let mut hit = false;
                                for sign in [-1.0_f64, 1.0_f64] {
                                    let sx = p[0] + sign * off * nx_v;
                                    let sy = p[1] + sign * off * ny_v;
                                    let s_ix = ((sx - gx_min) * inv_cell) as isize;
                                    let s_iy = ((sy - gy_min) * inv_cell) as isize;
                                    if s_iy >= 0
                                        && (s_iy as usize) < ny
                                        && s_ix >= 0
                                        && (s_ix as usize) < nx
                                    {
                                        let cidx = s_iy as usize * nx + s_ix as usize;
                                        for iv in &z_grid[cidx] {
                                            if iv.step_id < lat_cutoff
                                                && iv.z_hi >= z_k - 0.25 * lh_k
                                                && iv.z_lo <= z_lo + 0.25 * lh_k
                                            {
                                                hit = true;
                                                break;
                                            }
                                        }
                                    }
                                    if hit {
                                        break;
                                    }
                                }
                                if hit {
                                    lat_hit_flags[k] = true;
                                }
                            }
                        }

                        // Stamp chunk into 3D Z-interval grid (true radius-based circular disk stamp)
                        for k in start_k..end_k {
                            let z_k = s_pts[k][2];
                            let z_lo = (z_k - s_lh[k]).max(0.0);
                            let iy_k = iy_all[k];
                            let ix_k = ix_all[k];
                            let step_id = global_step + (k - start_k) as i32;
                            let dep_t = s_time[k];
                            let dep_temp = s_dep_temp[k];
                            let tau_eff = s_tau_eff[k];
                            let half_w = if s_lw[k].is_finite() {
                                (0.5 * s_lw[k]).max(0.0)
                            } else {
                                0.0
                            };
                            let r_cells = ((half_w / cell).ceil() as isize).clamp(0, 3);
                            let stamp_r = half_w + 0.25 * cell;
                            for dy_n in -r_cells..=r_cells {
                                let ny_i = iy_k + dy_n;
                                if ny_i < 0 || (ny_i as usize) >= ny {
                                    continue;
                                }
                                for dx_n in -r_cells..=r_cells {
                                    let nx_i = ix_k + dx_n;
                                    if nx_i < 0 || (nx_i as usize) >= nx {
                                        continue;
                                    }
                                    if ((dx_n as f64) * cell).hypot((dy_n as f64) * cell)
                                        <= stamp_r
                                    {
                                        let nidx = ny_i as usize * nx + nx_i as usize;
                                        stamp_z_interval(
                                            &mut z_grid[nidx],
                                            z_lo,
                                            z_k,
                                            step_id,
                                            dep_t,
                                            dep_temp,
                                            tau_eff,
                                        );
                                    }
                                }
                            }
                            if z_k > max_deposited_z {
                                max_deposited_z = z_k;
                            }
                        }

                        global_step += (end_k - start_k) as i32;
                        start_k = end_k;
                    }

                    if let (Some(&t_start), Some(&dur)) = (
                        kin.node_start_times_s.get(&idx),
                        kin.node_durations_s.get(&idx),
                    ) {
                        sim_time_s = t_start + dur;
                    }

                    if check_lateral && lateral_collision_warn_count < 5 {
                        let mut k = 0usize;
                        while k < n_samp && lateral_collision_warn_count < 5 {
                            if !lat_hit_flags[k] {
                                k += 1;
                                continue;
                            }
                            let mut j = k;
                            let mut run_len = 0.0_f64;
                            while j < n_samp && lat_hit_flags[j] {
                                run_len += s_ds[j];
                                j += 1;
                            }
                            if run_len > 2.0 {
                                lateral_collision_warn_count += 1;
                                let mid_loc = s_pts[(k + j - 1) / 2];
                                warnings.push(Issue {
                                    severity: Severity::Warning,
                                    code: "lateral_bead_collision".into(),
                                    message: format!(
                                        "Variable-width wall overlaps adjacent same-layer bead for {:.1} mm",
                                        run_len
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: Some(mid_loc),
                                    metric: Some(run_len),
                                });
                            }
                            k = j;
                        }
                    }

                    if let Some(loc) = tip_hit_loc {
                        collision_count += 1;
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "nozzle_tip_collision".into(),
                            message: format!(
                                "Nozzle tip collides with previously deposited material (penetration {:.2} mm)",
                                tip_hit_pen
                            ),
                            node_index: Some(idx),
                            feature_id: Some(path.provenance.feature_id.clone()),
                            location_xyz: Some(loc),
                            metric: Some(tip_hit_pen),
                        });
                    }
                    if let Some(loc) = shroud_hit_loc {
                        collision_count += 1;
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "printhead_shroud_collision".into(),
                            message: format!(
                                "Printhead cone/shroud collides with previously deposited material (penetration {:.2} mm)",
                                shroud_hit_pen
                            ),
                            node_index: Some(idx),
                            feature_id: Some(path.provenance.feature_id.clone()),
                            location_xyz: Some(loc),
                            metric: Some(shroud_hit_pen),
                        });
                    }

                    // Contiguous in-air spans
                    let mut k = 0usize;
                    while k < n_samp {
                        if !in_air_flags[k] {
                            k += 1;
                            continue;
                        }
                        let mut j = k;
                        let mut span_len = 0.0;
                        while j < n_samp && in_air_flags[j] {
                            span_len += s_ds[j];
                            j += 1;
                        }
                        let mid_loc = s_pts[(k + j - 1) / 2];
                        if span_len > 10.0 {
                            let mut start_anchored = k > 0;
                            let mut end_anchored = j < n_samp;
                            if path.role == Role::Overhang {
                                // OrcaSlicer emits `;TYPE:Overhang wall` for 100% overhang / bridge perimeters
                                // anchored to adjacent walls in neighboring nodes. Check adjacent Extrude nodes.
                                if !start_anchored {
                                    let p_start = s_pts[k];
                                    let anchor_r = (2.0 * s_lw[k]).max(cell * 1.5);
                                    if let Some(prev_end) = nodes[..idx].iter().rev().find_map(|n| match n {
                                        IRNode::Extrude(ep) => ep.points.last().copied(),
                                        _ => None,
                                    }) {
                                        if dist_xy(p_start, prev_end) <= anchor_r
                                            && (p_start[2] - prev_end[2]).abs() <= 1.5 * s_lh[k]
                                        {
                                            start_anchored = true;
                                        }
                                    }
                                }
                                if !end_anchored {
                                    let p_end = s_pts[j - 1];
                                    let anchor_r = (2.0 * s_lw[j - 1]).max(cell * 1.5);
                                    if let Some(next_start) = nodes[(idx + 1)..].iter().find_map(|n| match n {
                                        IRNode::Extrude(ep) => ep.points.first().copied(),
                                        _ => None,
                                    }) {
                                        if dist_xy(p_end, next_start) <= anchor_r
                                            && (p_end[2] - next_start[2]).abs() <= 1.5 * s_lh[j - 1]
                                        {
                                            end_anchored = true;
                                        }
                                    }
                                }
                            }
                            if matches!(path.role, Role::Bridge | Role::Overhang) {
                                if !(start_anchored && end_anchored) {
                                    overhang_bad_len += span_len;
                                    errors.push(Issue {
                                        severity: Severity::Error,
                                        code: "unsupported_in_air".into(),
                                        message: format!(
                                            "{} span of {:.1} mm is not anchored at both ends",
                                            if path.role == Role::Bridge { "Bridge" } else { "Overhang" },
                                            span_len
                                        ),
                                        node_index: Some(idx),
                                        feature_id: Some(path.provenance.feature_id.clone()),
                                        location_xyz: Some(mid_loc),
                                        metric: Some(span_len),
                                    });
                                } else {
                                    if span_len > 35.0 {
                                        warnings.push(Issue {
                                            severity: Severity::Warning,
                                            code: "bridge_too_long".into(),
                                            message: format!(
                                                "Bridge span {:.1} mm exceeds 35 mm recommended limit",
                                                span_len
                                            ),
                                            node_index: Some(idx),
                                            feature_id: Some(path.provenance.feature_id.clone()),
                                            location_xyz: Some(mid_loc),
                                            metric: Some(span_len),
                                        });
                                    }
                                    if path.role == Role::Bridge && path.recipe.fan_speed < 80.0 {
                                        warnings.push(Issue {
                                            severity: Severity::Warning,
                                            code: "bridge_low_fan".into(),
                                            message: format!(
                                                "Bridge printed with fan {:.0}% (< 80%)",
                                                path.recipe.fan_speed
                                            ),
                                            node_index: Some(idx),
                                            feature_id: Some(path.provenance.feature_id.clone()),
                                            location_xyz: Some(mid_loc),
                                            metric: Some(path.recipe.fan_speed),
                                        });
                                    }
                                }
                            } else {
                                overhang_bad_len += span_len;
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "unsupported_in_air".into(),
                                    message: format!(
                                        "Non-bridge path ({}) prints in air for {:.1} mm (> 10 mm)",
                                        path.role.as_str(),
                                        span_len
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: Some(mid_loc),
                                    metric: Some(span_len),
                                });
                            }
                        }
                        k = j;
                    }

                    // Contiguous steep overhang runs
                    let mut worst_run = 0.0_f64;
                    let mut worst_loc: Option<Vec3> = None;
                    let mut k = 0usize;
                    while k < n_samp {
                        if !steep_flags[k] {
                            k += 1;
                            continue;
                        }
                        let mut j = k;
                        let mut run_len = 0.0;
                        while j < n_samp && steep_flags[j] {
                            run_len += s_ds[j];
                            j += 1;
                        }
                        overhang_bad_len += run_len;
                        if run_len > worst_run {
                            worst_run = run_len;
                            worst_loc = Some(s_pts[(k + j - 1) / 2]);
                        }
                        k = j;
                    }
                    if worst_run >= 4.0 {
                        warnings.push(Issue {
                            severity: Severity::Warning,
                            code: "overhang_too_steep".into(),
                            message: format!(
                                "Sustained steep overhang run of {:.1} mm (step > 1.1 * line_width)",
                                worst_run
                            ),
                            node_index: Some(idx),
                            feature_id: Some(path.provenance.feature_id.clone()),
                            location_xyz: worst_loc,
                            metric: Some(worst_run),
                        });
                    }
                }
                IRNode::Travel(t) => {
                    // Advance running simulation time using true S-curve kinematic timestamps when available
                    if let (Some(&t_start), Some(&dur)) = (
                        kin.node_start_times_s.get(&idx),
                        kin.node_durations_s.get(&idx),
                    ) {
                        sim_time_s = t_start + dur;
                    } else {
                        if t.retract && t.retract_distance > 0.0 {
                            if !(t.wipe_points.is_some() && t.wipe_while_retracting) {
                                sim_time_s += t.retract_distance / t.retract_speed.max(1e-3);
                            }
                            sim_time_s += (t.retract_distance + t.unretract_extra.max(0.0))
                                / t.unretract_speed.max(1e-3);
                        }
                        if let Some(ref wp) = t.wipe_points {
                            let wipe_v = t
                                .speed
                                .min(t.retract_speed.max(30.0))
                                .clamp(1e-3, machine.max_velocity);
                            for w in wp.windows(2) {
                                sim_time_s += dist3(w[0], w[1]) / wipe_v;
                            }
                        }
                        let travel_v = t.speed.clamp(1e-3, machine.max_velocity);
                        for w in t.points.windows(2) {
                            sim_time_s += dist3(w[0], w[1]) / travel_v;
                        }
                    }

                    let mut t_tip_loc: Option<Vec3> = None;
                    let mut t_tip_pen = 0.0_f64;
                    let mut t_shroud_loc: Option<Vec3> = None;
                    let mut t_shroud_pen = 0.0_f64;

                    let slices: [Option<&[Vec3]>; 2] = [
                        t.wipe_points.as_deref(),
                        Some(t.points.as_slice()),
                    ];
                    for slice_opt in slices {
                        let Some(pts_t) = slice_opt else {
                            continue;
                        };
                        if pts_t.is_empty() {
                            continue;
                        }
                        sample_polyline(
                            pts_t,
                            cell,
                            None,
                            None,
                            None,
                            &mut s_pts,
                            &mut s_ds,
                            &mut s_lh,
                            &mut s_lw,
                            &mut s_spd,
                        );
                        iy_all.clear();
                        ix_all.clear();
                        let mut min_z_t = f64::INFINITY;
                        for &p in &s_pts {
                            min_z_t = min_z_t.min(p[2]);
                            let ix =
                                (((p[0] - gx_min) * inv_cell) as isize).clamp(0, nx as isize - 1);
                            let iy =
                                (((p[1] - gy_min) * inv_cell) as isize).clamp(0, ny as isize - 1);
                            ix_all.push(ix);
                            iy_all.push(iy);
                        }

                        // Detect vertical Z-descent into (or lift out of) a scarf-seam ramp endpoint (O(1) lookahead)
                        let next_scarf_z_max: Option<(Vec3, f64)> = nodes[(idx + 1)..]
                            .iter()
                            .find_map(|n| match n {
                                IRNode::Extrude(ep) => Some(ep),
                                _ => None,
                            })
                            .and_then(|ep| {
                                if ep.points.len() < 2 {
                                    return None;
                                }
                                let z_lo = ep.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
                                let z_hi_ep = ep.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                                let z_hi = ep
                                    .provenance
                                    .layer_index
                                    .and_then(|li| layer_max_z.get(&li).copied())
                                    .unwrap_or(z_hi_ep)
                                    .max(z_hi_ep);
                                let lh_hi = segment_value_min_max(&ep.recipe.layer_height)
                                    .map(|(_, hi)| hi)
                                    .unwrap_or(default_lh)
                                    .max(default_lh);
                                if (z_hi - z_lo) > 0.02
                                    && (z_hi - z_lo) <= 1.25 * lh_hi
                                    && ep.points[0][2] < z_hi - 0.005
                                {
                                    Some((ep.points[0], z_hi))
                                } else {
                                    None
                                }
                            });
                        let prev_scarf_z_max: Option<(Vec3, f64)> = nodes[..idx]
                            .iter()
                            .rev()
                            .find_map(|n| match n {
                                IRNode::Extrude(ep) => Some(ep),
                                _ => None,
                            })
                            .and_then(|ep| {
                                if ep.points.len() < 2 {
                                    return None;
                                }
                                let z_lo = ep.points.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
                                let z_hi_ep = ep.points.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                                let z_hi = ep
                                    .provenance
                                    .layer_index
                                    .and_then(|li| layer_max_z.get(&li).copied())
                                    .unwrap_or(z_hi_ep)
                                    .max(z_hi_ep);
                                let lh_hi = segment_value_min_max(&ep.recipe.layer_height)
                                    .map(|(_, hi)| hi)
                                    .unwrap_or(default_lh)
                                    .max(default_lh);
                                let last = *ep.points.last().unwrap();
                                if (z_hi - z_lo) > 0.02
                                    && (z_hi - z_lo) <= 1.25 * lh_hi
                                    && last[2] < z_hi - 0.005
                                {
                                    Some((last, z_hi))
                                } else {
                                    None
                                }
                            });

                        // Tip collision along travel (interval-aware, allows air cavities under arches
                        // and vertical descents/lifts at scarf-seam ramp endpoints)
                        if max_deposited_z > min_z_t + 0.5 * default_lh {
                            for k in 0..s_pts.len() {
                                let p = s_pts[k];
                                let z_k = p[2];
                                let mut z_tip_tol = z_k + 0.5 * default_lh;
                                if let Some((ns_pt, ns_z_hi)) = next_scarf_z_max {
                                    if dist_xy(p, ns_pt) <= 0.15 && z_k < ns_z_hi {
                                        z_tip_tol = z_tip_tol.max(ns_z_hi + 0.02);
                                    }
                                }
                                if let Some((ps_pt, ps_z_hi)) = prev_scarf_z_max {
                                    if dist_xy(p, ps_pt) <= 0.15 && z_k < ps_z_hi {
                                        z_tip_tol = z_tip_tol.max(ps_z_hi + 0.02);
                                    }
                                }
                                if max_deposited_z <= z_tip_tol {
                                    continue;
                                }
                                let iy_k = iy_all[k];
                                let ix_k = ix_all[k];
                                for &(dy, dx, _) in &tip_kernel {
                                    let yy = iy_k + dy;
                                    let xx = ix_k + dx;
                                    if yy >= 0
                                        && (yy as usize) < ny
                                        && xx >= 0
                                        && (xx as usize) < nx
                                    {
                                        for iv in &z_grid[yy as usize * nx + xx as usize] {
                                            if iv.z_lo <= z_tip_tol && iv.z_hi > z_tip_tol {
                                                let pen = iv.z_hi - z_tip_tol;
                                                if pen > t_tip_pen {
                                                    t_tip_pen = pen;
                                                    t_tip_loc = Some(p);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        // Shroud collision along travel
                        if max_deposited_z > min_z_t + min_shroud_clear {
                            let (loc, pen) = check_shroud_slice(
                                &z_grid,
                                &s_pts,
                                &iy_all,
                                &ix_all,
                                max_deposited_z,
                            );
                            if let Some(l) = loc {
                                if pen > t_shroud_pen {
                                    t_shroud_pen = pen;
                                    t_shroud_loc = Some(l);
                                }
                            }
                        }
                    }

                    if let Some(loc) = t_tip_loc {
                        collision_count += 1;
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "travel_collision".into(),
                            message: format!(
                                "Travel move collides with previously deposited material (penetration {:.2} mm)",
                                t_tip_pen
                            ),
                            node_index: Some(idx),
                            feature_id: Some(t.provenance.feature_id.clone()),
                            location_xyz: Some(loc),
                            metric: Some(t_tip_pen),
                        });
                    }
                    if let Some(loc) = t_shroud_loc {
                        collision_count += 1;
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "travel_shroud_collision".into(),
                            message: format!(
                                "Travel move printhead shroud collides with previously deposited material (penetration {:.2} mm)",
                                t_shroud_pen
                            ),
                            node_index: Some(idx),
                            feature_id: Some(t.provenance.feature_id.clone()),
                            location_xyz: Some(loc),
                            metric: Some(t_shroud_pen),
                        });
                    }
                }
                IRNode::Pause(_)
                | IRNode::ToolChange(_)
                | IRNode::Macro(_)
                | IRNode::RawPassthrough { .. } => {
                    if let (Some(&t_start), Some(&dur)) = (
                        kin.node_start_times_s.get(&idx),
                        kin.node_durations_s.get(&idx),
                    ) {
                        sim_time_s = t_start + dur;
                    }
                }
            }
        }
    }

    let (
        mean_weld_strength,
        cold_weld_ratio,
        quenched_weld_ratio,
        mean_quenched_time_s,
        thermal_slump_ratio,
        unthrottled_slump_ratio,
    ) = if weld_contact_count > 0 {
        let denom = weld_contact_count as f64;
        let mean_q_t = if quenched_weld_contacts > 0 {
            quenched_time_sum_s / quenched_weld_contacts as f64
        } else {
            0.0
        };
        (
            Some((weld_score_sum / denom).clamp(0.0, 1.0)),
            cold_weld_contacts as f64 / denom,
            quenched_weld_contacts as f64 / denom,
            mean_q_t,
            thermal_slump_contacts as f64 / denom,
            unthrottled_slump_contacts as f64 / denom,
        )
    } else {
        (None, 0.0, 0.0, 0.0, 0.0, 0.0)
    };

    if thermal_slump_ratio > 0.25 && unthrottled_slump_ratio > 0.25 {
        warnings.push(Issue {
            severity: Severity::Warning,
            code: "thermal_slump_risk".into(),
            message: format!(
                "Local thermal slump risk: {:.1}% of inter-layer contacts deposited on molten substrate (> {:.0} C)",
                thermal_slump_ratio * 100.0,
                machine.material.t_slump_c
            ),
            node_index: None,
            feature_id: None,
            location_xyz: None,
            metric: Some(thermal_slump_ratio),
        });
    }
    if quenched_weld_ratio > 0.45 {
        let min_weld_time_s = material_min_weld_time_s(machine.material.t_glass_c);
        warnings.push(Issue {
            severity: Severity::Warning,
            code: "cold_weld_delamination_risk".into(),
            message: format!(
                "Cold-weld delamination risk ({}): {:.1}% of inter-layer contacts quenched below Tg={:.0} C in mean {:.1} s (< {:.1} s min weld time); reduce part/aux fan cooling or raise nozzle/chamber temp",
                machine.material.name,
                quenched_weld_ratio * 100.0,
                machine.material.t_glass_c,
                mean_quenched_time_s,
                min_weld_time_s,
            ),
            node_index: None,
            feature_id: None,
            location_xyz: None,
            metric: Some(quenched_weld_ratio),
        });
    }

    // ------------------------------------------------------------------
    // Check 4: Volumetric Flow & Kinematics
    // ------------------------------------------------------------------
    if kin.peak_volumetric_flow > machine.max_volumetric_flow * 1.02 {
        warnings.push(Issue {
            severity: Severity::Warning,
            code: "volumetric_flow_exceeded".into(),
            message: format!(
                "Peak volumetric flow {:.2} mm^3/s exceeds machine limit {:.2} mm^3/s",
                kin.peak_volumetric_flow, machine.max_volumetric_flow
            ),
            node_index: kin.max_flow_node_index,
            feature_id: None,
            location_xyz: None,
            metric: Some(kin.peak_volumetric_flow),
        });
    }
    if kin.stutter_ratio > 0.25 {
        warnings.push(Issue {
            severity: Severity::Warning,
            code: "kinematic_stutter".into(),
            message: format!(
                "Kinematic stutter ratio {:.1}% ({} short segments severely acceleration-starved)",
                kin.stutter_ratio * 100.0,
                kin.stutter_segment_count
            ),
            node_index: None,
            feature_id: None,
            location_xyz: None,
            metric: Some(kin.stutter_ratio),
        });
    }

    // ------------------------------------------------------------------
    // Check 5: Thermal Layer-Time
    // ------------------------------------------------------------------
    let mut min_layer_time_s: Option<f64> = None;
    let mut extruding_layers: Vec<i32> = kin.layer_extrude_speeds.keys().copied().collect();
    extruding_layers.sort_unstable();
    if extruding_layers.len() > 1 {
        let first_layer = extruding_layers[0];
        let fast_threshold = machine.min_layer_time * 0.7;
        let speed_threshold = machine.min_print_speed * 1.5;
        for &lb in &extruding_layers {
            if lb == first_layer {
                continue;
            }
            let dt = kin.layer_times_s.get(&lb).copied().unwrap_or(0.0);
            min_layer_time_s = Some(match min_layer_time_s {
                Some(prev) => prev.min(dt),
                None => dt,
            });
            let avg_spd = kin.layer_extrude_speeds.get(&lb).copied().unwrap_or(0.0);
            if dt < fast_threshold && avg_spd > speed_threshold {
                warnings.push(Issue {
                    severity: Severity::Warning,
                    code: "thermal_layer_too_fast".into(),
                    message: format!(
                        "Layer {} takes {:.2}s (< {:.2}s) while printing at {:.1} mm/s",
                        lb, dt, fast_threshold, avg_spd
                    ),
                    node_index: None,
                    feature_id: None,
                    location_xyz: None,
                    metric: Some(dt),
                });
            }
        }
    } else if extruding_layers.len() == 1 {
        min_layer_time_s = Some(
            kin.layer_times_s
                .get(&extruding_layers[0])
                .copied()
                .unwrap_or(0.0),
        );
    }

    // ------------------------------------------------------------------
    // Check 6: Keep-Out Zone Travel Crossings
    // ------------------------------------------------------------------
    let mut keepout_violations = 0usize;
    if !program.keepout_zones.is_empty() {
        for (idx, node) in nodes.iter().enumerate() {
            let IRNode::Travel(t) = node else {
                continue;
            };
            let mut hit_zones: HashSet<&str> = HashSet::new();
            for w in t.points.windows(2) {
                let p0 = w[0];
                let p1 = w[1];
                let seg_z_min = p0[2].min(p1[2]);
                let seg_z_max = p0[2].max(p1[2]);
                let a = [p0[0], p0[1]];
                let b = [p1[0], p1[1]];
                for zone in &program.keepout_zones {
                    if zone.polygon_xy.len() < 3 || hit_zones.contains(zone.name.as_str()) {
                        continue;
                    }
                    if seg_z_max < zone.z_min || seg_z_min > zone.z_max {
                        continue;
                    }
                    if segment_intersects_polygon(a, b, &zone.polygon_xy) {
                        hit_zones.insert(zone.name.as_str());
                        keepout_violations += 1;
                        let mid = [
                            0.5 * (p0[0] + p1[0]),
                            0.5 * (p0[1] + p1[1]),
                            0.5 * (p0[2] + p1[2]),
                        ];
                        errors.push(Issue {
                            severity: Severity::Error,
                            code: "travel_crosses_keepout".into(),
                            message: format!("TravelMove crosses keep-out zone '{}'", zone.name),
                            node_index: Some(idx),
                            feature_id: Some(t.provenance.feature_id.clone()),
                            location_xyz: Some(mid),
                            metric: None,
                        });
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // Check 7: Stability CoM vs 1st-Layer Convex Hull & Bed-Slinger Slenderness
    // ------------------------------------------------------------------
    let mut first_layer_xy: Vec<Vec2> = Vec::new();
    let mut com_num = [0.0_f64; 3];
    let mut com_den = 0.0_f64;

    for node in nodes {
        let IRNode::Extrude(path) = node else {
            continue;
        };
        if path.points.len() < 2 {
            continue;
        }
        let mut lh_max = 0.0_f64;
        for k in 0..(path.points.len() - 1) {
            let p0 = path.points[k];
            let p1 = path.points[k + 1];
            let seg_len = dist3(p0, p1);
            let lw = path.recipe.line_width.at(k);
            let lh = path.recipe.layer_height.at(k);
            lh_max = lh_max.max(lh);
            let flow_scale = path
                .segment_flow_scale
                .as_ref()
                .and_then(|arr| arr.get(k).copied())
                .unwrap_or(1.0);
            let w = seg_len * lw * lh * path.recipe.flow_ratio * flow_scale;
            com_num[0] += 0.5 * (p0[0] + p1[0]) * w;
            com_num[1] += 0.5 * (p0[1] + p1[1]) * w;
            com_num[2] += 0.5 * (p0[2] + p1[2]) * w;
            com_den += w;
        }
        let bed_z_thresh = (1.6 * lh_max).max(min_z + 0.5 * lh_max);
        for &p in &path.points {
            if p[2] <= bed_z_thresh {
                first_layer_xy.push([p[0], p[1]]);
            }
        }
    }

    if !first_layer_xy.is_empty() && com_den > 1e-9 {
        let com = [com_num[0] / com_den, com_num[1] / com_den, com_num[2] / com_den];
        if first_layer_xy.len() >= 3 {
            let hull = convex_hull_2d(&first_layer_xy);
            if hull.len() >= 3 && polygon_area_2d(&hull) > 1e-6 {
                let com_xy = [com[0], com[1]];
                if !point_in_polygon(com_xy, &hull) {
                    let dist = point_to_polygon_boundary_dist(com_xy, &hull);
                    if dist > 0.5 {
                        warnings.push(Issue {
                            severity: Severity::Warning,
                            code: "stability_tip_risk".into(),
                            message: format!(
                                "Part center of mass ({:.1}, {:.1}) lies {:.1} mm outside first-layer support footprint",
                                com[0], com[1], dist
                            ),
                            node_index: None,
                            feature_id: None,
                            location_xyz: Some(com),
                            metric: Some(dist),
                        });
                    }
                }
            }
        }
        if machine.bed_slinger_y {
            let mut y_min = f64::INFINITY;
            let mut y_max = f64::NEG_INFINITY;
            for &p in &first_layer_xy {
                y_min = y_min.min(p[1]);
                y_max = y_max.max(p[1]);
            }
            let y_depth = y_max - y_min;
            if y_depth > 1e-6 {
                let slenderness = max_z / y_depth;
                if slenderness > 18.0 {
                    warnings.push(Issue {
                        severity: Severity::Warning,
                        code: "bed_slinger_shaking".into(),
                        message: format!(
                            "Part Y-slenderness ratio {:.1} (> 18) on bed-slinger machine '{}' risks Y-axis ringing/detachment",
                            slenderness, machine.name
                        ),
                        node_index: None,
                        feature_id: None,
                        location_xyz: None,
                        metric: Some(slenderness),
                    });
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // Check 8: Visible Unwiped Stringing Risk
    // ------------------------------------------------------------------
    let mut unwiped_visible_travels = 0usize;
    let mut prev_extrude_role: Option<Role> = None;
    for (idx, node) in nodes.iter().enumerate() {
        match node {
            IRNode::Extrude(p) => {
                prev_extrude_role = Some(p.role);
            }
            IRNode::Travel(t) => {
                let next_extrude_role = nodes[(idx + 1)..].iter().find_map(|n| match n {
                    IRNode::Extrude(p) => Some(p.role),
                    _ => None,
                });
                let touches_visible = prev_extrude_role.is_some_and(|r| r.is_visible_surface())
                    || next_extrude_role.is_some_and(|r| r.is_visible_surface());
                let xy_dist: f64 = t.points.windows(2).map(|w| dist_xy(w[0], w[1])).sum();
                let preceded_by_wipe = idx > 0
                    && matches!(
                        &nodes[idx - 1],
                        IRNode::RawPassthrough { label, .. } if label == "wipe"
                    );
                if touches_visible && xy_dist > 2.0 && t.wipe_points.is_none() && !preceded_by_wipe {
                    unwiped_visible_travels += 1;
                }
            }
            _ => {}
        }
    }
    let visible_stringing_risk = 1.0 - (-0.15 * unwiped_visible_travels as f64).exp();
    if unwiped_visible_travels >= 3 {
        warnings.push(Issue {
            severity: Severity::Warning,
            code: "visible_stringing_risk".into(),
            message: format!(
                "{} unwiped travel moves (> 2.0 mm XY) start or end on visible surfaces",
                unwiped_visible_travels
            ),
            node_index: None,
            feature_id: None,
            location_xyz: None,
            metric: Some(unwiped_visible_travels as f64),
        });
    }

    // ------------------------------------------------------------------
    // Check 9: Stress Alignment Metric (External Ground-Truth StressField or IR fallback)
    // ------------------------------------------------------------------
    let mut stress_num = 0.0_f64;
    let mut stress_den = 0.0_f64;
    if let Some(sf) = stress_field {
        for node in nodes {
            let IRNode::Extrude(path) = node else {
                continue;
            };
            if path.points.len() < 2 {
                continue;
            }
            for k in 0..(path.points.len() - 1) {
                let p0 = path.points[k];
                let p1 = path.points[k + 1];
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let dz = p1[2] - p0[2];
                let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                if seg_len <= 1e-9 {
                    continue;
                }
                let mid_pt = [
                    0.5 * (p0[0] + p1[0]),
                    0.5 * (p0[1] + p1[1]),
                    0.5 * (p0[2] + p1[2]),
                ];
                let s = sf.direction_at(mid_pt);
                let s_norm = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
                if s_norm <= 1e-9 {
                    continue;
                }
                let dot = ((dx * s[0] + dy * s[1] + dz * s[2]) / (seg_len * s_norm)).abs();
                stress_num += dot * seg_len;
                stress_den += seg_len;
            }
        }
    } else {
        for node in nodes {
            let IRNode::Extrude(path) = node else {
                continue;
            };
            let Some(ref sd) = path.stress_direction else {
                continue;
            };
            if sd.is_empty() || path.points.len() < 2 {
                continue;
            }
            for k in 0..(path.points.len() - 1) {
                let p0 = path.points[k];
                let p1 = path.points[k + 1];
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let dz = p1[2] - p0[2];
                let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                if seg_len <= 1e-9 {
                    continue;
                }
                let s = if sd.len() == 1 {
                    sd[0]
                } else {
                    sd[k.min(sd.len() - 1)]
                };
                let s_norm = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
                if s_norm <= 1e-9 {
                    continue;
                }
                let dot = ((dx * s[0] + dy * s[1] + dz * s[2]) / (seg_len * s_norm)).abs();
                stress_num += dot * seg_len;
                stress_den += seg_len;
            }
        }
    }
    let stress_alignment = if stress_den > 1e-9 {
        Some(stress_num / stress_den)
    } else if stress_field.is_some() {
        Some(0.0)
    } else {
        None
    };

    // ------------------------------------------------------------------
    // Check 10: Target Geometry Fidelity (Coverage, Precision/Voids, BBox IoU, Extrude-Only Features)
    // ------------------------------------------------------------------
    let mut geometry_coverage: Option<f64> = None;
    let mut geometry_precision: Option<f64> = None;
    let mut geometry_bbox_iou: Option<f64> = None;
    let mut missing_features: Vec<String> = Vec::new();

    if let Some(tgt) = target {
        let mut act_min = [f64::INFINITY; 3];
        let mut act_max = [f64::NEG_INFINITY; 3];
        let mut any_ext = false;

        let cell_sz = tgt.coverage_radius_mm.max(0.5);
        let inv_cell_sz = 1.0 / cell_sz;
        let sample_step = if tgt.forbidden_points.is_empty() {
            (tgt.coverage_radius_mm * 0.5).max(0.4)
        } else {
            (tgt.coverage_radius_mm * 0.25).max(0.25)
        };
        let mut spatial_grid: HashMap<(i32, i32, i32), Vec<Vec3>> = HashMap::new();
        let mut present_features: HashSet<&str> = HashSet::new();

        let mut tmp_pts: Vec<Vec3> = Vec::new();
        let mut tmp_ds: Vec<f64> = Vec::new();
        let mut tmp_a: Vec<f64> = Vec::new();
        let mut tmp_b: Vec<f64> = Vec::new();
        let mut tmp_c: Vec<f64> = Vec::new();

        for node in nodes {
            if let IRNode::Extrude(path) = node {
                if path.points.is_empty() {
                    continue;
                }
                if path.length() > 1e-6 {
                    present_features.insert(path.provenance.feature_id.as_str());
                }
                any_ext = true;
                sample_polyline(
                    &path.points,
                    sample_step,
                    None,
                    None,
                    None,
                    &mut tmp_pts,
                    &mut tmp_ds,
                    &mut tmp_a,
                    &mut tmp_b,
                    &mut tmp_c,
                );
                for &p in &tmp_pts {
                    for d in 0..3 {
                        act_min[d] = act_min[d].min(p[d]);
                        act_max[d] = act_max[d].max(p[d]);
                    }
                    let key = (
                        (p[0] * inv_cell_sz).floor() as i32,
                        (p[1] * inv_cell_sz).floor() as i32,
                        (p[2] * inv_cell_sz).floor() as i32,
                    );
                    spatial_grid.entry(key).or_default().push(p);
                }
            }
        }

        let cov = if tgt.target_points.is_empty() {
            1.0
        } else if !any_ext {
            0.0
        } else {
            let r_sq = tgt.coverage_radius_mm * tgt.coverage_radius_mm;
            let mut covered = 0usize;
            for &tp in &tgt.target_points {
                let gx = (tp[0] * inv_cell_sz).floor() as i32;
                let gy = (tp[1] * inv_cell_sz).floor() as i32;
                let gz = (tp[2] * inv_cell_sz).floor() as i32;
                let mut found = false;
                'cell_search: for dz in -1..=1 {
                    for dy in -1..=1 {
                        for dx in -1..=1 {
                            if let Some(bucket) = spatial_grid.get(&(gx + dx, gy + dy, gz + dz)) {
                                for &sp in bucket {
                                    let ddx = sp[0] - tp[0];
                                    let ddy = sp[1] - tp[1];
                                    let ddz = sp[2] - tp[2];
                                    if ddx * ddx + ddy * ddy + ddz * ddz <= r_sq {
                                        found = true;
                                        break 'cell_search;
                                    }
                                }
                            }
                        }
                    }
                }
                if found {
                    covered += 1;
                }
            }
            covered as f64 / tgt.target_points.len() as f64
        };

        if !tgt.forbidden_points.is_empty() {
            let forbid_r = 0.5 * tgt.coverage_radius_mm;
            let forbid_r_sq = forbid_r * forbid_r;
            let mut violated = 0usize;
            if any_ext {
                for &fp in &tgt.forbidden_points {
                    let gx = (fp[0] * inv_cell_sz).floor() as i32;
                    let gy = (fp[1] * inv_cell_sz).floor() as i32;
                    let gz = (fp[2] * inv_cell_sz).floor() as i32;
                    let mut hit = false;
                    'forbid_search: for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                if let Some(bucket) = spatial_grid.get(&(gx + dx, gy + dy, gz + dz)) {
                                    for &sp in bucket {
                                        let ddx = sp[0] - fp[0];
                                        let ddy = sp[1] - fp[1];
                                        let ddz = sp[2] - fp[2];
                                        if ddx * ddx + ddy * ddy + ddz * ddz <= forbid_r_sq {
                                            hit = true;
                                            break 'forbid_search;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if hit {
                        violated += 1;
                    }
                }
            }
            let prec = 1.0 - (violated as f64 / tgt.forbidden_points.len() as f64);
            geometry_precision = Some(prec);
            if prec < 0.85 {
                errors.push(Issue {
                    severity: Severity::Error,
                    code: "target_geometry_void_filled".into(),
                    message: format!(
                        "Target geometry void/cavity filled: precision={:.1}% ({}/{} forbidden points violated within {:.2} mm)",
                        prec * 100.0,
                        violated,
                        tgt.forbidden_points.len(),
                        forbid_r
                    ),
                    node_index: None,
                    feature_id: None,
                    location_xyz: None,
                    metric: Some(prec),
                });
            }
        }

        let iou = if any_ext {
            bbox_iou_3d(act_min, act_max, tgt.bbox_min, tgt.bbox_max)
        } else {
            0.0
        };

        for req in &tgt.required_features {
            if !present_features.contains(req.as_str()) {
                missing_features.push(req.clone());
            }
        }

        geometry_coverage = Some(cov);
        geometry_bbox_iou = Some(iou);

        if cov < 0.5
            || extrude_length < 0.5 * tgt.min_extrude_length_mm
            || !missing_features.is_empty()
        {
            errors.push(Issue {
                severity: Severity::Error,
                code: "target_geometry_mismatch".into(),
                message: format!(
                    "Target geometry mismatch: coverage={:.1}%, bbox_iou={:.1}%, extrude_len={:.1}/{:.1} mm, missing_features={:?}",
                    cov * 100.0,
                    iou * 100.0,
                    extrude_length,
                    tgt.min_extrude_length_mm,
                    missing_features
                ),
                node_index: None,
                feature_id: None,
                location_xyz: None,
                metric: Some(cov),
            });
        }
    }

    // ------------------------------------------------------------------
    // Check 11: Compiled G-code Audit
    // ------------------------------------------------------------------
    if let Some(comp) = compiled {
        audit_compiled_gcode(comp, machine, &mut errors, &mut warnings);
    }

    // ------------------------------------------------------------------
    // Check 12: Declarative Machine Safety Envelopes & Raw Macro Safety Auditor
    // ------------------------------------------------------------------
    let mut exclusion_zone_violations = 0usize;
    let mut macro_hazards = 0usize;

    // 12a. Machine Exclusion Zones
    if !machine.exclusion_zones.is_empty() {
        for (idx, node) in nodes.iter().enumerate() {
            match node {
                IRNode::Extrude(path) => {
                    let mut hit_zones: HashSet<usize> = HashSet::new();
                    for w in path.points.windows(2) {
                        let a = [w[0][0], w[0][1]];
                        let b = [w[1][0], w[1][1]];
                        for (z_idx, zone) in machine.exclusion_zones.iter().enumerate() {
                            if zone.polygon_xy.len() < 3 || hit_zones.contains(&z_idx) {
                                continue;
                            }
                            if segment_intersects_polygon(a, b, &zone.polygon_xy) {
                                hit_zones.insert(z_idx);
                                exclusion_zone_violations += 1;
                                let mid = [
                                    0.5 * (w[0][0] + w[1][0]),
                                    0.5 * (w[0][1] + w[1][1]),
                                    0.5 * (w[0][2] + w[1][2]),
                                ];
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "exclusion_zone_violation".into(),
                                    message: format!(
                                        "ExtrudePath enters machine exclusion zone #{}",
                                        z_idx
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: Some(mid),
                                    metric: None,
                                });
                            }
                        }
                    }
                }
                IRNode::Travel(t) => {
                    let tag_lower = t.provenance.source_tag.to_lowercase();
                    let feat_lower = t.provenance.feature_id.to_lowercase();
                    let is_park_or_purge_prov = matches!(t.role, Role::ToolChange | Role::Pause)
                        || tag_lower.contains("tool_change")
                        || tag_lower.contains("pause")
                        || feat_lower.contains("tool_change")
                        || feat_lower.contains("pause");
                    let touches_park_or_purge = t.points.first().is_some_and(|p| {
                        dist2([p[0], p[1]], machine.park_position) <= 2.0
                            || dist2([p[0], p[1]], machine.purge_position) <= 2.0
                    }) || t.points.last().is_some_and(|p| {
                        dist2([p[0], p[1]], machine.park_position) <= 2.0
                            || dist2([p[0], p[1]], machine.purge_position) <= 2.0
                    });
                    if is_park_or_purge_prov && touches_park_or_purge {
                        continue;
                    }

                    let mut hit_zones: HashSet<usize> = HashSet::new();
                    let slices: [Option<&[Vec3]>; 2] = [
                        t.wipe_points.as_deref(),
                        Some(t.points.as_slice()),
                    ];
                    for slice_opt in slices {
                        let Some(pts_t) = slice_opt else {
                            continue;
                        };
                        for w in pts_t.windows(2) {
                            let a = [w[0][0], w[0][1]];
                            let b = [w[1][0], w[1][1]];
                            for (z_idx, zone) in machine.exclusion_zones.iter().enumerate() {
                                if zone.polygon_xy.len() < 3 || hit_zones.contains(&z_idx) {
                                    continue;
                                }
                                if segment_intersects_polygon(a, b, &zone.polygon_xy) {
                                    hit_zones.insert(z_idx);
                                    exclusion_zone_violations += 1;
                                    let mid = [
                                        0.5 * (w[0][0] + w[1][0]),
                                        0.5 * (w[0][1] + w[1][1]),
                                        0.5 * (w[0][2] + w[1][2]),
                                    ];
                                    errors.push(Issue {
                                        severity: Severity::Error,
                                        code: "exclusion_zone_violation".into(),
                                        message: format!(
                                            "TravelMove enters machine exclusion zone #{}",
                                            z_idx
                                        ),
                                        node_index: Some(idx),
                                        feature_id: Some(t.provenance.feature_id.clone()),
                                        location_xyz: Some(mid),
                                        metric: None,
                                    });
                                }
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }

    // 12b. Extruder & Thermal Envelopes
    {
        let ext = &machine.extruder;
        let nd = machine.nozzle_diameter;
        let lw_min = ext.min_line_width_ratio * nd;
        let lw_max = ext.max_line_width_ratio * nd;
        let lh_min = ext.min_layer_height_ratio * nd;
        let lh_max = ext.max_layer_height_ratio * nd;
        let hard_lw_min = 0.35 * nd;
        let hard_lw_max = 3.0 * nd;
        let default_lh = (0.5 * nd).max(0.2);
        let mut retract_err_count = 0usize;
        let mut temp_err_count = 0usize;
        let mut mismatch_err_count = 0usize;
        let mut geom_err_count = 0usize;
        let mut geom_warn_count = 0usize;
        let mut aspect_warn_count = 0usize;

        let has_non_pos_or_nan = |sv: &SegmentValue| -> bool {
            match sv {
                SegmentValue::Scalar(v) => !v.is_finite() || *v <= 0.0,
                SegmentValue::PerSegment(arr) => arr.iter().any(|&v| !v.is_finite() || v <= 0.0),
            }
        };

        for (idx, node) in nodes.iter().enumerate() {
            match node {
                IRNode::Extrude(path) => {
                    let r = &path.recipe;
                    if r.retract_distance > ext.max_retract_distance + 1e-6 {
                        retract_err_count += 1;
                        if retract_err_count <= 5 {
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "unsafe_retraction_distance".into(),
                                message: format!(
                                    "Retraction distance {:.2} mm exceeds machine extruder limit {:.2} mm",
                                    r.retract_distance, ext.max_retract_distance
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: path.points.first().copied(),
                                metric: Some(r.retract_distance),
                            });
                        }
                    }
                    if r.nozzle_temp < ext.min_nozzle_temp - 1e-6
                        || r.nozzle_temp > ext.max_nozzle_temp + 1e-6
                    {
                        temp_err_count += 1;
                        if temp_err_count <= 5 {
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "unsafe_temperature".into(),
                                message: format!(
                                    "Nozzle temperature {:.1} C outside machine range [{:.1}, {:.1}] C",
                                    r.nozzle_temp, ext.min_nozzle_temp, ext.max_nozzle_temp
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: path.points.first().copied(),
                                metric: Some(r.nozzle_temp),
                            });
                        }
                    }
                    if r.bed_temp > ext.max_bed_temp + 1e-6 || r.bed_temp < -1e-6 {
                        temp_err_count += 1;
                        if temp_err_count <= 5 {
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "unsafe_temperature".into(),
                                message: format!(
                                    "Bed temperature {:.1} C exceeds machine limit {:.1} C",
                                    r.bed_temp, ext.max_bed_temp
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: path.points.first().copied(),
                                metric: Some(r.bed_temp),
                            });
                        }
                    }
                    if path.points.len() >= 2 {
                        let n_segs = path.points.len() - 1;
                        for (field_name, sv) in [
                            ("line_width", &r.line_width),
                            ("layer_height", &r.layer_height),
                            ("print_speed", &r.print_speed),
                        ] {
                            if let SegmentValue::PerSegment(arr) = sv {
                                if arr.len() != n_segs {
                                    mismatch_err_count += 1;
                                    if mismatch_err_count <= 5 {
                                        errors.push(Issue {
                                            severity: Severity::Error,
                                            code: "segment_array_length_mismatch".into(),
                                            message: format!(
                                                "PerSegment {} length {} does not match segment count {}",
                                                field_name,
                                                arr.len(),
                                                n_segs
                                            ),
                                            node_index: Some(idx),
                                            feature_id: Some(path.provenance.feature_id.clone()),
                                            location_xyz: path.points.first().copied(),
                                            metric: Some(arr.len() as f64),
                                        });
                                    }
                                }
                            }
                        }
                    }

                    let is_ironing = path.provenance.feature_id.contains("ironing");
                    let is_gap_infill = path.provenance.feature_id == "gap_infill";
                    let eff_lw_min = if is_gap_infill || is_ironing {
                        (0.20 * machine.nozzle_diameter).min(lw_min)
                    } else {
                        lw_min
                    };
                    let eff_lh_min = if is_ironing { 0.001 } else { lh_min };
                    let eff_lh_max = if path.role == Role::Bridge {
                        (1.10 * machine.nozzle_diameter).max(lh_max)
                    } else {
                        lh_max
                    };
                    let intentional_under_ext = path.contracts.iter().any(|c| {
                        matches!(
                            c,
                            FunctionalContract::IntentionalUnderExtrusion { min_flow_ratio }
                                if r.flow_ratio >= *min_flow_ratio - 1e-9
                        )
                    });

                    let is_lifted_unmodified = path.provenance.source_tag == "lifted_gcode";
                    let non_pos_bad =
                        has_non_pos_or_nan(&r.line_width) || has_non_pos_or_nan(&r.layer_height);
                    let lw_hard_bad = !is_ironing
                        && !is_gap_infill
                        && !intentional_under_ext
                        && segment_value_min_max(&r.line_width).is_some_and(|(lo, hi)| {
                            lo < hard_lw_min - 1e-6 || hi > hard_lw_max + 1e-6
                        });

                    // Hard IR integrity (non-positive/NaN) is always a Severity::Error.
                    // Extreme line widths on unmodified stock slicer paths (e.g. OrcaSlicer
                    // Arachne slivers) are downgraded to warnings while Verge-authored paths
                    // remain strict hard errors.
                    if non_pos_bad || (lw_hard_bad && !is_lifted_unmodified) {
                        geom_err_count += 1;
                        if geom_err_count <= 5 {
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "invalid_extrusion_geometry".into(),
                                message: format!(
                                    "Invalid extrusion geometry (non-positive/NaN value or line_width outside hard physical bounds [{:.2}, {:.2}] mm)",
                                    hard_lw_min, hard_lw_max
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: path.points.first().copied(),
                                metric: None,
                            });
                        }
                    } else {
                        let lw_bad = segment_value_min_max(&r.line_width)
                            .is_some_and(|(lo, hi)| lo < eff_lw_min - 1e-6 || hi > lw_max + 1e-6);
                        let lh_bad = segment_value_min_max(&r.layer_height)
                            .is_some_and(|(lo, hi)| lo < eff_lh_min - 1e-6 || hi > eff_lh_max + 1e-6);
                        if (lw_bad || lh_bad || lw_hard_bad) && !intentional_under_ext {
                            geom_warn_count += 1;
                            if geom_warn_count <= 5 {
                                warnings.push(Issue {
                                    severity: Severity::Warning,
                                    code: "unsafe_extrusion_geometry".into(),
                                    message: format!(
                                        "Extrusion geometry outside safe nozzle envelope (line_width [{:.2}, {:.2}] mm, layer_height [{:.2}, {:.2}] mm)",
                                        lw_min, lw_max, lh_min, lh_max
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: path.points.first().copied(),
                                    metric: None,
                                });
                            }
                        }
                    }

                    if !non_pos_bad
                        && path.points.len() >= 2
                        && path.role != Role::Bridge
                        && !is_ironing
                        && !is_gap_infill
                        && !intentional_under_ext
                        && aspect_warn_count < 5
                    {
                        let n_segs = path.points.len() - 1;
                        let mut worst_ratio = f64::INFINITY;
                        let mut worst_loc: Option<Vec3> = None;
                        for k in 0..n_segs {
                            let lw = r.line_width.at(k);
                            let lh = r.layer_height.at(k);
                            if r.scarf_seam_length > 0.0 && lh < 0.5 * default_lh {
                                continue;
                            }
                            let ratio = lw / lh.max(1e-6);
                            if ratio < ext.min_width_to_height_ratio - 1e-6 && ratio < worst_ratio {
                                worst_ratio = ratio;
                                let p0 = path.points[k];
                                let p1 = path.points[k + 1];
                                worst_loc = Some([
                                    0.5 * (p0[0] + p1[0]),
                                    0.5 * (p0[1] + p1[1]),
                                    0.5 * (p0[2] + p1[2]),
                                ]);
                            }
                        }
                        if let Some(loc) = worst_loc {
                            aspect_warn_count += 1;
                            warnings.push(Issue {
                                severity: Severity::Warning,
                                code: "bead_aspect_ratio_risk".into(),
                                message: format!(
                                    "Bead width-to-height ratio {:.2} is below minimum squish ratio {:.2}",
                                    worst_ratio, ext.min_width_to_height_ratio
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: Some(loc),
                                metric: Some(worst_ratio),
                            });
                        }
                    }
                }
                IRNode::Travel(t) => {
                    if t.retract && t.retract_distance > ext.max_retract_distance + 1e-6 {
                        retract_err_count += 1;
                        if retract_err_count <= 5 {
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "unsafe_retraction_distance".into(),
                                message: format!(
                                    "Travel retraction distance {:.2} mm exceeds machine extruder limit {:.2} mm",
                                    t.retract_distance, ext.max_retract_distance
                                ),
                                node_index: Some(idx),
                                feature_id: Some(t.provenance.feature_id.clone()),
                                location_xyz: t.points.first().copied(),
                                metric: Some(t.retract_distance),
                            });
                        }
                    }
                }
                IRNode::ToolChange(tc) => {
                    if let Some(temp) = tc.new_nozzle_temp {
                        if temp < ext.min_nozzle_temp - 1e-6 || temp > ext.max_nozzle_temp + 1e-6 {
                            temp_err_count += 1;
                            if temp_err_count <= 5 {
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "unsafe_temperature".into(),
                                    message: format!(
                                        "ToolChange nozzle temperature {:.1} C outside machine range [{:.1}, {:.1}] C",
                                        temp, ext.min_nozzle_temp, ext.max_nozzle_temp
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(tc.provenance.feature_id.clone()),
                                    location_xyz: None,
                                    metric: Some(temp),
                                });
                            }
                        }
                    }
                }
                _ => {}
            }
        }

        // Flow slew rate violations (prioritize hard errors, cap total emitted at 5)
        let mut slew_emitted = 0usize;
        for is_err_pass in [true, false] {
            for &(node_idx, loc, dq_dt) in &kin.flow_slew_violations {
                if slew_emitted >= 5 {
                    break;
                }
                let (feature_id, is_lifted_unmodified) = match nodes.get(node_idx) {
                    Some(IRNode::Extrude(p)) => (
                        Some(p.provenance.feature_id.clone()),
                        p.provenance.source_tag == "lifted_gcode",
                    ),
                    _ => (None, false),
                };
                // Stock slicer Arachne / texture-displacement walls at high speed can produce
                // brief millisecond flow-slew spikes handled natively by firmware PA; report as
                // warnings on unmodified lifted paths while keeping hard errors on Verge-authored paths.
                let is_err = !is_lifted_unmodified && dq_dt > 2.5 * ext.max_flow_slew_rate;
                if is_err != is_err_pass {
                    continue;
                }
                slew_emitted += 1;
                let issue = Issue {
                    severity: if is_err {
                        Severity::Error
                    } else {
                        Severity::Warning
                    },
                    code: "extruder_flow_slew_exceeded".into(),
                    message: format!(
                        "Volumetric flow slew rate {:.1} mm^3/s^2 exceeds machine limit {:.1} mm^3/s^2",
                        dq_dt, ext.max_flow_slew_rate
                    ),
                    node_index: Some(node_idx),
                    feature_id,
                    location_xyz: Some(loc),
                    metric: Some(dq_dt),
                };
                if is_err {
                    errors.push(issue);
                } else {
                    warnings.push(issue);
                }
            }
        }
    }

    // 12c. Raw MacroEvent Safety Auditor
    for (idx, node) in nodes.iter().enumerate() {
        let IRNode::Macro(m) = node else {
            continue;
        };
        if m.comment.to_lowercase().contains("fan pre-ramp")
            || m.gcode.to_lowercase().contains("fan pre-ramp")
        {
            continue;
        }

        let mut unclosed_g91 = false;
        let mut unclosed_m82 = false;
        let mut saw_g28 = false;
        let mut saw_mesh_restore = false;
        let mut saw_blocking_wait = false;

        for raw_line in m.gcode.lines() {
            let code = match raw_line.find(';') {
                Some(pos) => &raw_line[..pos],
                None => raw_line,
            }
            .trim();
            if code.is_empty() {
                continue;
            }
            let upper = code.to_ascii_uppercase();
            if upper.contains("BED_MESH_PROFILE") {
                saw_mesh_restore = true;
            }
            for tok in upper.split_whitespace() {
                if tok == "G91" {
                    unclosed_g91 = true;
                } else if tok == "G90" {
                    unclosed_g91 = false;
                } else if tok == "M82" {
                    unclosed_m82 = true;
                } else if tok == "M83" {
                    unclosed_m82 = false;
                } else if tok == "G28" {
                    saw_g28 = true;
                    saw_mesh_restore = false;
                } else if tok == "M420" {
                    saw_mesh_restore = true;
                } else if tok == "M109" || tok == "M190" {
                    saw_blocking_wait = true;
                }
            }
        }

        if unclosed_g91 || unclosed_m82 {
            macro_hazards += 1;
            let mut modes = Vec::new();
            if unclosed_g91 {
                modes.push("G91 without G90");
            }
            if unclosed_m82 {
                modes.push("M82 without M83");
            }
            errors.push(Issue {
                severity: Severity::Error,
                code: "macro_modal_hazard".into(),
                message: format!(
                    "Raw MacroEvent leaves modal state corrupted ({})",
                    modes.join(", ")
                ),
                node_index: Some(idx),
                feature_id: Some(m.provenance.feature_id.clone()),
                location_xyz: None,
                metric: None,
            });
        }
        if saw_g28 && !saw_mesh_restore {
            macro_hazards += 1;
            errors.push(Issue {
                severity: Severity::Error,
                code: "macro_mesh_wipe_hazard".into(),
                message: "Raw MacroEvent executes G28 homing without restoring bed mesh (M420 or BED_MESH_PROFILE)".into(),
                node_index: Some(idx),
                feature_id: Some(m.provenance.feature_id.clone()),
                location_xyz: None,
                metric: None,
            });
        }
        if saw_blocking_wait {
            warnings.push(Issue {
                severity: Severity::Warning,
                code: "macro_blocking_wait".into(),
                message: "Raw MacroEvent contains blocking thermal wait (M109/M190) mid-print".into(),
                node_index: Some(idx),
                feature_id: Some(m.provenance.feature_id.clone()),
                location_xyz: None,
                metric: None,
            });
        }
    }

    // 12d. 5-Axis Tool Normal Tilt Limit Verification
    for (idx, node) in nodes.iter().enumerate() {
        let IRNode::Extrude(path) = node else {
            continue;
        };
        let Some(ref normals) = path.tool_normals else {
            continue;
        };
        let mut worst_tilt = 0.0_f64;
        let mut worst_loc: Option<Vec3> = None;
        for (k, &n) in normals.iter().enumerate() {
            let norm_len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            let nz = if norm_len > 1e-9 { n[2] / norm_len } else { 1.0 };
            let tilt_deg = nz.clamp(-1.0, 1.0).acos().to_degrees();
            if tilt_deg > worst_tilt {
                worst_tilt = tilt_deg;
                worst_loc = path.points.get(k).or_else(|| path.points.first()).copied();
            }
        }
        if worst_tilt > machine.max_tilt_deg + 0.5 {
            errors.push(Issue {
                severity: Severity::Error,
                code: "tool_tilt_exceeds_machine_limit".into(),
                message: format!(
                    "5-axis tool normal tilt {:.1} deg exceeds machine max_tilt_deg {:.1} deg",
                    worst_tilt, machine.max_tilt_deg
                ),
                node_index: Some(idx),
                feature_id: Some(path.provenance.feature_id.clone()),
                location_xyz: worst_loc,
                metric: Some(worst_tilt),
            });
        }
    }

    // ------------------------------------------------------------------
    // Check 13: Functional Contract Enforcement
    // ------------------------------------------------------------------
    let mut contract_violations = 0usize;
    {
        // Precompute last node index per feature so finished features are never tainted by later travels.
        let mut airtight_last_idx: HashMap<(String, i32), usize> = HashMap::new();
        let mut conductive_last_idx: HashMap<String, usize> = HashMap::new();
        let mut interlocking_indices: Vec<usize> = Vec::new();

        for (idx, node) in nodes.iter().enumerate() {
            if let IRNode::Extrude(path) = node {
                if path
                    .contracts
                    .iter()
                    .any(|c| matches!(c, FunctionalContract::Airtight))
                {
                    airtight_last_idx.insert(
                        (
                            path.provenance.feature_id.clone(),
                            infer_path_layer_bucket(path),
                        ),
                        idx,
                    );
                }
                if path
                    .contracts
                    .iter()
                    .any(|c| matches!(c, FunctionalContract::ConductiveTrace))
                    && !path.points.is_empty()
                {
                    conductive_last_idx.insert(path.provenance.feature_id.clone(), idx);
                }
                if path
                    .contracts
                    .iter()
                    .any(|c| matches!(c, FunctionalContract::InterlockingInterface))
                    && !path.points.is_empty()
                {
                    interlocking_indices.push(idx);
                }
            }
        }

        // (feature_id, layer_bucket) -> saw_travel_or_retract_since_last_extrude
        let mut airtight_active: HashMap<(String, i32), bool> = HashMap::new();
        // feature_id -> (saw_big_travel, max_travel_mm, prev_end)
        let mut conductive_active: HashMap<String, (bool, f64, Vec3)> = HashMap::new();

        for (idx, node) in nodes.iter().enumerate() {
            match node {
                IRNode::Extrude(path) => {
                    let has_airtight = path
                        .contracts
                        .iter()
                        .any(|c| matches!(c, FunctionalContract::Airtight));
                    let has_conductive = path
                        .contracts
                        .iter()
                        .any(|c| matches!(c, FunctionalContract::ConductiveTrace));
                    let has_stress_aligned = path
                        .contracts
                        .iter()
                        .any(|c| matches!(c, FunctionalContract::StressAligned));

                    if has_airtight {
                        if path.closed && path.recipe.scarf_seam_length <= 0.0 {
                            contract_violations += 1;
                            errors.push(Issue {
                                severity: Severity::Error,
                                code: "airtight_seam_breach".into(),
                                message: format!(
                                    "Closed Airtight path '{}' has scarf_seam_length <= 0.0 (abrupt Z-seam pinhole risk)",
                                    path.provenance.feature_id
                                ),
                                node_index: Some(idx),
                                feature_id: Some(path.provenance.feature_id.clone()),
                                location_xyz: path.points.first().copied(),
                                metric: Some(path.recipe.scarf_seam_length),
                            });
                        }

                        let key = (
                            path.provenance.feature_id.clone(),
                            infer_path_layer_bucket(path),
                        );
                        if let Some(saw_break) = airtight_active.get_mut(&key) {
                            if *saw_break {
                                contract_violations += 1;
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "airtight_seam_breach".into(),
                                    message: format!(
                                        "Airtight feature '{}' broken by retraction/travel within the same layer",
                                        path.provenance.feature_id
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: path.points.first().copied(),
                                    metric: None,
                                });
                                *saw_break = false;
                            }
                        } else {
                            airtight_active.insert(key.clone(), false);
                        }
                        if airtight_last_idx.get(&key).copied() == Some(idx) {
                            airtight_active.remove(&key);
                        }
                    }

                    if has_conductive && !path.points.is_empty() {
                        let feat = path.provenance.feature_id.clone();
                        let cur_start = path.points[0];
                        let cur_end = *path.points.last().unwrap();
                        if let Some((saw_big_travel, max_t_len, prev_end)) =
                            conductive_active.get_mut(&feat)
                        {
                            let direct_gap = dist3(*prev_end, cur_start);
                            let break_len = if *saw_big_travel {
                                max_t_len.max(direct_gap)
                            } else {
                                direct_gap
                            };
                            if *saw_big_travel || direct_gap > 1.0 {
                                contract_violations += 1;
                                errors.push(Issue {
                                    severity: Severity::Error,
                                    code: "conductive_trace_break".into(),
                                    message: format!(
                                        "ConductiveTrace feature '{}' broken across a {:.2} mm gap/travel (> 1.0 mm)",
                                        feat, break_len
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(feat.clone()),
                                    location_xyz: Some(cur_start),
                                    metric: Some(break_len),
                                });
                                *saw_big_travel = false;
                                *max_t_len = 0.0;
                            }
                            *prev_end = cur_end;
                        } else {
                            conductive_active.insert(feat.clone(), (false, 0.0, cur_end));
                        }
                        if conductive_last_idx.get(&feat).copied() == Some(idx) {
                            conductive_active.remove(&feat);
                        }
                    }

                    if has_stress_aligned && path.points.len() >= 2 {
                        let mut p_num = 0.0_f64;
                        let mut p_den = 0.0_f64;
                        for k in 0..(path.points.len() - 1) {
                            let p0 = path.points[k];
                            let p1 = path.points[k + 1];
                            let dx = p1[0] - p0[0];
                            let dy = p1[1] - p0[1];
                            let dz = p1[2] - p0[2];
                            let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                            if seg_len <= 1e-9 {
                                continue;
                            }
                            let s_opt = if let Some(sf) = stress_field {
                                let mid = [
                                    0.5 * (p0[0] + p1[0]),
                                    0.5 * (p0[1] + p1[1]),
                                    0.5 * (p0[2] + p1[2]),
                                ];
                                Some(sf.direction_at(mid))
                            } else if let Some(ref sd) = path.stress_direction {
                                if sd.is_empty() {
                                    None
                                } else if sd.len() == 1 {
                                    Some(sd[0])
                                } else {
                                    Some(sd[k.min(sd.len() - 1)])
                                }
                            } else {
                                None
                            };
                            if let Some(s) = s_opt {
                                let s_norm = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
                                if s_norm > 1e-9 {
                                    let dot = ((dx * s[0] + dy * s[1] + dz * s[2])
                                        / (seg_len * s_norm))
                                        .abs();
                                    p_num += dot * seg_len;
                                    p_den += seg_len;
                                }
                            }
                        }
                        if p_den > 1e-9 {
                            let align = p_num / p_den;
                            if align < 0.70 {
                                warnings.push(Issue {
                                    severity: Severity::Warning,
                                    code: "stress_alignment_contract_weak".into(),
                                    message: format!(
                                        "StressAligned path '{}' has mean alignment {:.1}% (< 70.0%)",
                                        path.provenance.feature_id,
                                        align * 100.0
                                    ),
                                    node_index: Some(idx),
                                    feature_id: Some(path.provenance.feature_id.clone()),
                                    location_xyz: path.points.first().copied(),
                                    metric: Some(align),
                                });
                            }
                        }
                    }
                }
                IRNode::Travel(t) => {
                    let t_len: f64 = t.points.windows(2).map(|w| dist3(w[0], w[1])).sum();
                    if t.retract || t_len > 1.0 {
                        for saw_break in airtight_active.values_mut() {
                            *saw_break = true;
                        }
                    }
                    if t_len > 1.0 {
                        for (saw_big, max_len, _) in conductive_active.values_mut() {
                            *saw_big = true;
                            *max_len = max_len.max(t_len);
                        }
                    }
                }
                _ => {}
            }
        }

        // Verify FunctionalContract::InterlockingInterface: staggered Z (BrickLayers) or multi-wall overlap
        if !interlocking_indices.is_empty() {
            let mut interlock_detected = false;
            'interlock_check: for &idx_a in &interlocking_indices {
                let IRNode::Extrude(path_a) = &nodes[idx_a] else {
                    continue;
                };
                let z_a = path_a.points.iter().map(|p| p[2]).sum::<f64>()
                    / path_a.points.len() as f64;
                let lh_a = path_a.recipe.layer_height.mean().max(0.05);
                let lw_a = path_a.recipe.line_width.mean().max(0.1);
                let (ax0, ax1, ay0, ay1) = path_xy_bbox(&path_a.points);
                let pad = 2.0 * lw_a;

                for (idx_b, node_b) in nodes.iter().enumerate() {
                    if idx_b == idx_a {
                        continue;
                    }
                    let IRNode::Extrude(path_b) = node_b else {
                        continue;
                    };
                    if path_b.points.is_empty() {
                        continue;
                    }
                    let (bx0, bx1, by0, by1) = path_xy_bbox(&path_b.points);
                    if bx1 < ax0 - pad
                        || bx0 > ax1 + pad
                        || by1 < ay0 - pad
                        || by0 > ay1 + pad
                    {
                        continue;
                    }
                    let z_b = path_b.points.iter().map(|p| p[2]).sum::<f64>()
                        / path_b.points.len() as f64;
                    let dz = (z_a - z_b).abs();
                    // Staggered Z (BrickLayers-style fractional layer offset)
                    if dz >= 0.15 * lh_a && dz <= 0.85 * lh_a {
                        interlock_detected = true;
                        break 'interlock_check;
                    }
                    // Same-layer multi-wall XY overlap
                    if dz <= 0.5 * lh_a
                        && polylines_overlap_xy(&path_a.points, &path_b.points, 0.95 * lw_a)
                    {
                        interlock_detected = true;
                        break 'interlock_check;
                    }
                }
            }
            if !interlock_detected {
                let first_idx = interlocking_indices[0];
                let (feat_id, loc) = match &nodes[first_idx] {
                    IRNode::Extrude(p) => (
                        Some(p.provenance.feature_id.clone()),
                        p.points.first().copied(),
                    ),
                    _ => (None, None),
                };
                warnings.push(Issue {
                    severity: Severity::Warning,
                    code: "interlocking_interface_missing".into(),
                    message: "InterlockingInterface contract declared, but neither staggered Z (BrickLayers) nor multi-wall XY overlap was detected".into(),
                    node_index: Some(first_idx),
                    feature_id: feat_id,
                    location_xyz: loc,
                    metric: None,
                });
            }
        }
    }

    let total_motion_len = extrude_length + travel_length;
    let travel_ratio = if total_motion_len > 1e-9 {
        travel_length / total_motion_len
    } else {
        0.0
    };
    let overhang_bad_ratio = if non_bed_extrude_len > 1e-9 {
        overhang_bad_len / non_bed_extrude_len
    } else {
        0.0
    };

    let metrics = VerificationMetrics {
        total_time_s: kin.total_time_s,
        extrude_length_mm: extrude_length,
        travel_length_mm: travel_length,
        travel_count,
        retraction_count,
        travel_ratio,
        peak_volumetric_flow: kin.peak_volumetric_flow,
        stutter_ratio: kin.stutter_ratio,
        stress_alignment,
        min_layer_time_s,
        collision_count,
        keepout_violations,
        overhang_bad_ratio,
        unwiped_visible_travels,
        visible_stringing_risk,
        has_pause_events: pause_count > 0,
        has_tool_changes: tool_change_count > 0,
        geometry_coverage,
        geometry_precision,
        geometry_bbox_iou,
        missing_features,
        exclusion_zone_violations,
        macro_hazards,
        max_z_mm: max_z,
        mean_weld_strength,
        cold_weld_ratio,
        thermal_slump_ratio,
        contract_violations,
    };

    VerificationReport {
        ok: errors.is_empty(),
        errors,
        warnings,
        metrics,
        kinematics: kin,
    }
}
