//! Universal G-Code -> Semantic IR Lifter for `pathcraft check`.
//!
//! Parses G-code from OrcaSlicer, PrusaSlicer, Bambu Studio, Cura, Klipper, Marlin,
//! `gcoordinator`, and `pathcraft` into a semantic [`Program`] for physical verification.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::ir::{
    ExtrudePath, IRNode, MacroEvent, PauseEvent, ProcessRecipe, Program, Provenance, Role,
    SegmentValue, ToolChangeEvent, TravelMove, Vec3, dist3,
};
use crate::machine::MachineProfile;

/// Summary statistics produced by [`lift_gcode`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LiftStats {
    pub lines_parsed: usize,
    pub extrude_paths: usize,
    pub travel_moves: usize,
    pub pause_events: usize,
    pub tool_changes: usize,
    pub macro_events: usize,
    pub unknown_commands: usize,
}

#[derive(Debug)]
struct ActiveExtrude {
    points: Vec<Vec3>,
    seg_widths: Vec<f64>,
    seg_heights: Vec<f64>,
    seg_speeds: Vec<f64>,
    seg_flows: Vec<f64>,
    role: Role,
    provenance: Provenance,
    nozzle_temp: f64,
    bed_temp: f64,
    fan_speed: f64,
    accel: Option<f64>,
    pressure_advance: Option<f64>,
}

impl ActiveExtrude {
    fn into_node(self) -> Option<IRNode> {
        if self.points.len() < 2 {
            return None;
        }
        let closed =
            self.points.len() >= 3 && dist3(self.points[0], *self.points.last().unwrap()) <= 0.05;

        let line_width = collapse_segment_values(&self.seg_widths, 0.01, 0.42);
        let layer_height = collapse_segment_values(&self.seg_heights, 0.01, 0.20);
        let print_speed = collapse_segment_values(&self.seg_speeds, 0.5, 60.0);
        let flow_ratio = if self.seg_flows.is_empty() {
            1.0
        } else {
            self.seg_flows.iter().sum::<f64>() / self.seg_flows.len() as f64
        };

        let recipe = ProcessRecipe {
            line_width,
            layer_height,
            print_speed,
            fan_speed: self.fan_speed,
            nozzle_temp: self.nozzle_temp,
            bed_temp: self.bed_temp,
            flow_ratio,
            accel: self.accel,
            pressure_advance: self.pressure_advance,
            ..ProcessRecipe::default()
        };

        Some(IRNode::Extrude(ExtrudePath::new(
            self.points,
            self.role,
            recipe,
            self.provenance,
            closed,
        )))
    }
}

#[derive(Debug)]
struct ActiveTravel {
    points: Vec<Vec3>,
    speed: f64,
    retract: bool,
    retract_distance: f64,
    retract_speed: f64,
    unretract_speed: f64,
    unretract_extra: f64,
    wipe_points: Vec<Vec3>,
    wipe_while_retracting: bool,
    provenance: Provenance,
}

impl ActiveTravel {
    fn into_node(self) -> Option<IRNode> {
        if self.points.len() < 2 && self.wipe_points.len() < 2 {
            return None;
        }
        let wipe_points = if self.wipe_points.len() >= 2 {
            Some(self.wipe_points)
        } else {
            None
        };
        Some(IRNode::Travel(TravelMove {
            points: self.points,
            role: Role::Travel,
            speed: self.speed,
            retract: self.retract,
            retract_distance: self.retract_distance,
            retract_speed: self.retract_speed,
            unretract_speed: self.unretract_speed,
            unretract_extra: self.unretract_extra,
            wipe_points,
            wipe_while_retracting: self.wipe_while_retracting,
            provenance: self.provenance,
        }))
    }
}

#[inline]
fn to_obj(xyz: Vec3, origin: [f64; 2]) -> Vec3 {
    [xyz[0] - origin[0], xyz[1] - origin[1], xyz[2]]
}

fn collapse_segment_values(vals: &[f64], tol: f64, default_val: f64) -> SegmentValue {
    if vals.is_empty() {
        return SegmentValue::Scalar(default_val);
    }
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    let mut sum = 0.0;
    for &v in vals {
        if v < min_v {
            min_v = v;
        }
        if v > max_v {
            max_v = v;
        }
        sum += v;
    }
    if (max_v - min_v) <= tol {
        SegmentValue::Scalar(sum / vals.len() as f64)
    } else {
        SegmentValue::PerSegment(vals.to_vec())
    }
}

/// Estimates `(line_width, flow_ratio)` safely from `de` (mm filament) and `seg_len` (mm).
fn estimate_width_and_flow(
    de: f64,
    seg_len: f64,
    layer_height: f64,
    nozzle_diameter: f64,
    filament_diameter: f64,
) -> (f64, f64) {
    let default_w = nozzle_diameter.max(0.1);
    let h = layer_height.clamp(0.02, 2.0);
    if !de.is_finite()
        || !seg_len.is_finite()
        || de <= 0.0
        || seg_len <= 1e-6
        || filament_diameter <= 0.0
    {
        return (default_w, 1.0);
    }

    let fil_area = PI * (0.5 * filament_diameter).powi(2);
    if fil_area <= 1e-12 {
        return (default_w, 1.0);
    }
    let actual_area = (de * fil_area) / seg_len;
    if !actual_area.is_finite() || actual_area <= 0.0 {
        return (default_w, 1.0);
    }

    // Invert stadium cross-section: A = (w - h)*h + pi*(h/2)^2  =>  w = (A - pi*(h/2)^2)/h + h
    let cap_area = PI * (0.5 * h).powi(2);
    let est_w = (actual_area - cap_area) / h + h;

    let min_w = default_w * 0.5;
    let max_w = default_w * 2.5;
    if est_w.is_finite() && est_w >= min_w && est_w <= max_w {
        (est_w, 1.0)
    } else {
        let nom_area = if default_w >= h {
            (default_w - h) * h + cap_area
        } else {
            PI * (0.5 * default_w) * (0.5 * h)
        };
        let flow = if nom_area > 1e-12 {
            (actual_area / nom_area).clamp(0.01, 10.0)
        } else {
            1.0
        };
        (default_w, flow)
    }
}

fn map_comment_to_role(label: &str) -> Role {
    let lower = label.trim().to_ascii_lowercase();
    if lower.contains("overhang") {
        Role::Overhang
    } else if lower.contains("bridge") {
        Role::Bridge
    } else if lower.contains("outer")
        || lower.contains("external")
        || lower.contains("wall-outer")
        || (lower.contains("perimeter") && !lower.contains("inner") && !lower.contains("internal"))
    {
        Role::OuterWall
    } else if lower.contains("inner")
        || lower.contains("internal")
        || lower.contains("wall-inner")
        || lower.contains("wall")
    {
        Role::InnerWall
    } else if lower.contains("skirt") {
        Role::Skirt
    } else if lower.contains("brim") {
        Role::Brim
    } else if lower.contains("wipe") {
        Role::Wipe
    } else if lower.contains("optical") {
        Role::Optical
    } else if lower.contains("texture") {
        Role::Texture
    } else if lower.contains("anchor") {
        Role::Anchor
    } else if lower.contains("support_free_ledge") || lower.contains("ledge") {
        Role::SupportFreeLedge
    } else if lower.contains("infill")
        || lower.contains("fill")
        || lower.contains("solid")
        || lower.contains("top")
        || lower.contains("bottom")
        || lower.contains("gap")
        || lower.contains("support")
    {
        Role::Infill
    } else {
        Role::OuterWall
    }
}

fn normalize_feature_id(label: &str) -> String {
    let cleaned: String = label
        .trim()
        .to_ascii_lowercase()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = cleaned.trim_matches('_');
    if trimmed.is_empty() {
        "lifted".to_string()
    } else {
        trimmed.to_string()
    }
}

fn parse_word_f64(tokens: &[&str], letter: u8) -> Option<f64> {
    let target = letter.to_ascii_uppercase();
    for &tok in tokens {
        let bytes = tok.as_bytes();
        if bytes.len() >= 2 && bytes[0].to_ascii_uppercase() == target {
            if let Ok(v) = tok[1..].parse::<f64>() {
                if v.is_finite() {
                    return Some(v);
                }
            }
        }
    }
    None
}

fn parse_kv_f64(tokens: &[&str], key_upper: &str) -> Option<f64> {
    for &tok in tokens {
        if let Some((k, v)) = tok.split_once('=') {
            if k.eq_ignore_ascii_case(key_upper) {
                if let Ok(val) = v.parse::<f64>() {
                    if val.is_finite() {
                        return Some(val);
                    }
                }
            }
        }
    }
    None
}

fn strip_line_number_and_checksum(raw_code: &str) -> &str {
    // Strip trailing Marlin checksum `*<digits>` if present.
    let no_cksum = match raw_code.rfind('*') {
        Some(pos) => {
            let tail = raw_code[pos + 1..].trim();
            if !tail.is_empty() && tail.bytes().all(|b| b.is_ascii_digit()) {
                &raw_code[..pos]
            } else {
                raw_code
            }
        }
        None => raw_code,
    }
    .trim();

    // Strip leading Marlin line number `N<digits>` if followed by whitespace.
    let bytes = no_cksum.as_bytes();
    if bytes.len() >= 2 && (bytes[0] == b'N' || bytes[0] == b'n') && bytes[1].is_ascii_digit() {
        if let Some(ws) = no_cksum.find(char::is_whitespace) {
            return no_cksum[ws..].trim();
        }
    }
    no_cksum
}

/// Linearizes a G2 (CW) / G3 (CCW) XY arc into intermediate 3D points (excluding start, including end).
fn linearize_arc(
    start: Vec3,
    end: Vec3,
    i_off: f64,
    j_off: f64,
    clockwise: bool,
) -> Vec<Vec3> {
    let cx = start[0] + i_off;
    let cy = start[1] + j_off;
    let r = (i_off * i_off + j_off * j_off).sqrt();
    if !r.is_finite() || r < 1e-5 {
        return vec![end];
    }

    let start_ang = (start[1] - cy).atan2(start[0] - cx);
    let end_ang = (end[1] - cy).atan2(end[0] - cx);
    let mut sweep = end_ang - start_ang;
    if clockwise {
        if sweep >= 0.0 {
            sweep -= 2.0 * PI;
        }
        if sweep.abs() < 1e-6 && dist3(start, end) < 1e-3 {
            sweep = -2.0 * PI;
        }
    } else {
        if sweep <= 0.0 {
            sweep += 2.0 * PI;
        }
        if sweep.abs() < 1e-6 && dist3(start, end) < 1e-3 {
            sweep = 2.0 * PI;
        }
    }

    let arc_len = r * sweep.abs();
    let n_segs = ((arc_len / 0.5).ceil() as usize).clamp(2, 64);
    let mut pts = Vec::with_capacity(n_segs);
    for k in 1..=n_segs {
        let t = k as f64 / n_segs as f64;
        if k == n_segs {
            pts.push(end);
        } else {
            let ang = start_ang + sweep * t;
            let x = cx + r * ang.cos();
            let y = cy + r * ang.sin();
            let z = start[2] + (end[2] - start[2]) * t;
            pts.push([x, y, z]);
        }
    }
    pts
}

fn is_known_harmless_command(cmd_upper: &str) -> bool {
    matches!(
        cmd_upper,
        "G4" | "G17"
            | "G20"
            | "G21"
            | "G29"
            | "G32"
            | "M1"
            | "M17"
            | "M18"
            | "M73"
            | "M84"
            | "M107"
            | "M117"
            | "M118"
            | "M141"
            | "M191"
            | "M201"
            | "M203"
            | "M205"
            | "M207"
            | "M208"
            | "M220"
            | "M221"
            | "M400"
            | "M412"
            | "M420"
            | "M486"
            | "M500"
            | "M501"
            | "M620"
            | "M621"
            | "M622"
            | "M623"
            | "M981"
            | "M983"
            | "M1002"
            | "M1004"
            | "BED_MESH_PROFILE"
            | "BED_MESH_CALIBRATE"
            | "EXCLUDE_OBJECT_DEFINE"
            | "EXCLUDE_OBJECT_START"
            | "EXCLUDE_OBJECT_END"
            | "START_PRINT"
            | "PRINT_START"
            | "END_PRINT"
            | "PRINT_END"
            | "SET_HEATER_TEMPERATURE"
            | "TEMPERATURE_WAIT"
            | "TIMELAPSE_TAKE_FRAME"
            | "SET_GCODE_OFFSET"
            | "SAVE_GCODE_STATE"
            | "RESTORE_GCODE_STATE"
            | "QUAD_GANTRY_LEVEL"
            | "Z_TILT_ADJUST"
            | "CLEAN_NOZZLE"
            | "RESPOND"
    )
}

/// Parses arbitrary G-code into a semantic [`Program`] and [`LiftStats`].
///
/// Never panics on malformed, empty, or comment-only lines.
pub fn lift_gcode(gcode: &str, machine: MachineProfile) -> (Program, LiftStats) {
    let mut stats = LiftStats::default();
    let mut nodes: Vec<IRNode> = Vec::new();

    // Modal machine state
    let mut abs_pos = true;
    let mut abs_e = true;
    let mut cur_xyz: Vec3 = [machine.origin[0], machine.origin[1], 0.0];
    let mut cur_e: f64 = 0.0;
    let mut cur_f: f64 = 60.0; // mm/s
    let mut cur_temp: f64 = 215.0;
    let mut cur_bed: f64 = 60.0;
    let mut cur_fan: f64 = 0.0; // 0..100 %
    let mut cur_accel: Option<f64> = None;
    let mut cur_pa: Option<f64> = None;

    // Semantic state
    let mut cur_role = Role::OuterWall;
    let mut cur_feature_id = String::from("lifted");
    let mut cur_layer_idx: Option<usize> = None;
    let mut cur_layer_height: f64 = 0.2;
    let mut explicit_layer_height = false;
    let mut last_extrude_z: Option<f64> = None;
    let mut last_pause_comment: Option<String> = None;

    // Print body & hazard tracking
    let mut has_extruded = false;
    let mut mid_print_g91_open = false;
    let mut mid_print_g91_prov: Option<Provenance> = None;
    let mut mid_print_m82_open = false;
    let mut mid_print_m82_prov: Option<Provenance> = None;
    let mut just_toolchanged = false;

    // Active builders
    let mut active_extrude: Option<ActiveExtrude> = None;
    let mut active_travel: Option<ActiveTravel> = None;
    let mut pending_retract: Option<(f64, f64)> = None; // (distance_mm, speed_mm_s)

    let make_prov = |feat: &str, layer: Option<usize>| -> Provenance {
        Provenance::new(feat, layer).with_tag("lifted_gcode")
    };

    let flush_extrude = |active: &mut Option<ActiveExtrude>,
                         nodes: &mut Vec<IRNode>,
                         stats: &mut LiftStats| {
        if let Some(ext) = active.take() {
            if let Some(node) = ext.into_node() {
                nodes.push(node);
                stats.extrude_paths += 1;
            }
        }
    };

    let flush_travel = |active: &mut Option<ActiveTravel>,
                        nodes: &mut Vec<IRNode>,
                        stats: &mut LiftStats| {
        if let Some(tr) = active.take() {
            if let Some(node) = tr.into_node() {
                nodes.push(node);
                stats.travel_moves += 1;
            }
        }
    };

    for raw_line in gcode.lines() {
        stats.lines_parsed += 1;

        let (code_raw, comment_opt) = match raw_line.find(';') {
            Some(idx) => (&raw_line[..idx], Some(&raw_line[idx + 1..])),
            None => (raw_line, None),
        };

        // 1. Parse slicer semantic comments.
        if let Some(comment_raw) = comment_opt {
            let c = comment_raw.trim();
            let c_upper = c.to_ascii_uppercase();

            if c_upper.starts_with("TYPE:") {
                let val = c[5..].trim();
                let new_role = map_comment_to_role(val);
                let new_feat = normalize_feature_id(val);
                if new_role != cur_role || new_feat != cur_feature_id {
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    cur_role = new_role;
                    cur_feature_id = new_feat;
                }
            } else if c_upper.starts_with("FEATURE:") {
                let val = c[8..].trim();
                let new_role = map_comment_to_role(val);
                let new_feat = normalize_feature_id(val);
                if new_role != cur_role || new_feat != cur_feature_id {
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    cur_role = new_role;
                    cur_feature_id = new_feat;
                }
            } else if c_upper.starts_with("LAYER:") {
                let val = c[6..].trim();
                if let Ok(idx) = val.parse::<usize>() {
                    if cur_layer_idx != Some(idx) {
                        flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                        cur_layer_idx = Some(idx);
                    }
                }
            } else if c_upper == "CHANGE_LAYER"
                || c_upper.starts_with("CHANGE_LAYER ")
                || c_upper == "LAYER_CHANGE"
                || c_upper.starts_with("LAYER_CHANGE ")
            {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                cur_layer_idx = Some(cur_layer_idx.map_or(0, |n| n + 1));
            } else if c_upper.starts_with("HEIGHT:") {
                if let Ok(h) = c[7..].trim().parse::<f64>() {
                    if h.is_finite() && (0.02..=1.5).contains(&h) {
                        cur_layer_height = h;
                        explicit_layer_height = true;
                    }
                }
            } else if c_upper.starts_with("LAYER_HEIGHT:") {
                if let Ok(h) = c[13..].trim().parse::<f64>() {
                    if h.is_finite() && (0.02..=1.5).contains(&h) {
                        cur_layer_height = h;
                        explicit_layer_height = true;
                    }
                }
            } else if c_upper.starts_with("PAUSE:") {
                let msg = c[6..].trim();
                if !msg.is_empty() {
                    last_pause_comment = Some(msg.to_string());
                }
            }
        }

        // 2. Parse G-code command & parameters.
        let code = strip_line_number_and_checksum(code_raw);
        if code.is_empty() {
            continue;
        }

        let tokens: Vec<&str> = code.split_whitespace().collect();
        if tokens.is_empty() {
            continue;
        }

        let cmd_upper = tokens[0].to_ascii_uppercase();
        let params = &tokens[1..];

        // Clear `just_toolchanged` if this command is not M109/M104/G1-purge.
        let is_toolchange_followup = matches!(cmd_upper.as_str(), "M109" | "M104" | "G1");
        if !is_toolchange_followup {
            just_toolchanged = false;
        }

        match cmd_upper.as_str() {
            "G0" | "G1" | "G2" | "G3" => {
                if let Some(f_mm_min) = parse_word_f64(params, b'F') {
                    if f_mm_min > 0.0 {
                        cur_f = (f_mm_min / 60.0).max(0.1);
                    }
                }

                let x_opt = parse_word_f64(params, b'X');
                let y_opt = parse_word_f64(params, b'Y');
                let z_opt = parse_word_f64(params, b'Z');
                let e_opt = parse_word_f64(params, b'E');

                let prev_xyz = cur_xyz;
                let mut next_xyz = cur_xyz;
                if abs_pos {
                    if let Some(x) = x_opt {
                        next_xyz[0] = x;
                    }
                    if let Some(y) = y_opt {
                        next_xyz[1] = y;
                    }
                    if let Some(z) = z_opt {
                        next_xyz[2] = z;
                    }
                } else {
                    if let Some(dx) = x_opt {
                        next_xyz[0] += dx;
                    }
                    if let Some(dy) = y_opt {
                        next_xyz[1] += dy;
                    }
                    if let Some(dz) = z_opt {
                        next_xyz[2] += dz;
                    }
                }

                let de = if let Some(e_val) = e_opt {
                    if abs_e {
                        let d = e_val - cur_e;
                        cur_e = e_val;
                        d
                    } else {
                        cur_e += e_val;
                        e_val
                    }
                } else {
                    0.0
                };

                let prev_obj = to_obj(prev_xyz, machine.origin);
                let next_obj = to_obj(next_xyz, machine.origin);
                let move_dist = dist3(prev_obj, next_obj);
                cur_xyz = next_xyz;

                let is_extrude_cmd = matches!(cmd_upper.as_str(), "G1" | "G2" | "G3");

                if is_extrude_cmd && de > 1e-6 && move_dist > 1e-6 {
                    // Extruding move
                    just_toolchanged = false;
                    flush_travel(&mut active_travel, &mut nodes, &mut stats);
                    pending_retract = None;
                    has_extruded = true;

                    // Infer layer height from Z step if not explicitly specified in comments.
                    if !explicit_layer_height {
                        if let Some(lz) = last_extrude_z {
                            let dz = next_obj[2] - lz;
                            if (0.04..=0.8).contains(&dz) {
                                cur_layer_height = dz;
                            }
                        } else if (0.04..=0.8).contains(&next_obj[2]) {
                            cur_layer_height = next_obj[2];
                        }
                    }
                    last_extrude_z = Some(next_obj[2]);

                    // Build sub-segments (arc linearization for G2/G3, single segment for G1).
                    let sub_targets: Vec<Vec3> = if cmd_upper == "G2" || cmd_upper == "G3" {
                        let i_off = parse_word_f64(params, b'I').unwrap_or(0.0);
                        let j_off = parse_word_f64(params, b'J').unwrap_or(0.0);
                        if i_off.abs() > 1e-6 || j_off.abs() > 1e-6 {
                            linearize_arc(prev_obj, next_obj, i_off, j_off, cmd_upper == "G2")
                        } else {
                            vec![next_obj]
                        }
                    } else {
                        vec![next_obj]
                    };

                    let mut seg_start = prev_obj;
                    let total_sub_len: f64 = sub_targets
                        .iter()
                        .scan(prev_obj, |prev, &pt| {
                            let d = dist3(*prev, pt);
                            *prev = pt;
                            Some(d)
                        })
                        .sum::<f64>()
                        .max(1e-9);

                    for pt in sub_targets {
                        let seg_len = dist3(seg_start, pt);
                        if seg_len <= 1e-6 {
                            continue;
                        }
                        let seg_de = de * (seg_len / total_sub_len);
                        let (w, flow) = estimate_width_and_flow(
                            seg_de,
                            seg_len,
                            cur_layer_height,
                            machine.nozzle_diameter,
                            machine.filament_diameter,
                        );

                        let need_new = match active_extrude.as_ref() {
                            None => true,
                            Some(ext) => {
                                let end_pt = *ext.points.last().unwrap();
                                dist3(end_pt, seg_start) > 1e-3
                                    || ext.role != cur_role
                                    || (ext.nozzle_temp - cur_temp).abs() > 0.5
                                    || (ext.bed_temp - cur_bed).abs() > 0.5
                                    || (ext.fan_speed - cur_fan).abs() > 1.0
                                    || ext.accel != cur_accel
                                    || ext.pressure_advance != cur_pa
                            }
                        };

                        if need_new {
                            flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                            active_extrude = Some(ActiveExtrude {
                                points: vec![seg_start],
                                seg_widths: Vec::new(),
                                seg_heights: Vec::new(),
                                seg_speeds: Vec::new(),
                                seg_flows: Vec::new(),
                                role: cur_role,
                                provenance: make_prov(&cur_feature_id, cur_layer_idx),
                                nozzle_temp: cur_temp,
                                bed_temp: cur_bed,
                                fan_speed: cur_fan,
                                accel: cur_accel,
                                pressure_advance: cur_pa,
                            });
                        }

                        if let Some(ext) = active_extrude.as_mut() {
                            ext.points.push(pt);
                            ext.seg_widths.push(w);
                            ext.seg_heights.push(cur_layer_height);
                            ext.seg_speeds.push(cur_f);
                            ext.seg_flows.push(flow);
                        }
                        seg_start = pt;
                    }
                } else if de < -1e-6 && move_dist <= 1e-6 {
                    // Pure retraction
                    just_toolchanged = false;
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    let retract_dist = -de;
                    match pending_retract.as_mut() {
                        Some((d, spd)) => {
                            *d += retract_dist;
                            *spd = cur_f;
                        }
                        None => {
                            pending_retract = Some((retract_dist, cur_f));
                        }
                    }
                } else if de > 1e-6 && move_dist <= 1e-6 {
                    // Pure unretraction or toolchange purge
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    if let Some(mut tr) = active_travel.take() {
                        tr.unretract_speed = cur_f;
                        if tr.retract {
                            tr.unretract_extra = (de - tr.retract_distance).max(0.0);
                        }
                        if let Some(node) = tr.into_node() {
                            nodes.push(node);
                            stats.travel_moves += 1;
                        }
                        just_toolchanged = false;
                    } else if just_toolchanged {
                        if let Some(IRNode::ToolChange(tc)) = nodes.last_mut() {
                            tc.purge_length_mm += de;
                        }
                        just_toolchanged = false;
                    } else {
                        pending_retract = None;
                    }
                } else if move_dist > 1e-6 {
                    // Non-extruding travel move (skip initial homing/positioning before first extrusion)
                    just_toolchanged = false;
                    if !has_extruded {
                        continue;
                    }
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);

                    let wipe_retract = if de < -1e-6 { Some(-de) } else { None };
                    if active_travel.is_none() {
                        let (retract, r_dist, r_spd, wipe_flag) =
                            if let Some((pd, ps)) = pending_retract.take() {
                                (true, pd + wipe_retract.unwrap_or(0.0), ps, wipe_retract.is_some())
                            } else if let Some(wd) = wipe_retract {
                                (true, wd, cur_f, true)
                            } else {
                                (false, 0.0, 35.0, false)
                            };
                        let (points, wipe_points) = if wipe_flag {
                            (vec![next_obj], vec![prev_obj, next_obj])
                        } else {
                            (vec![prev_obj, next_obj], Vec::new())
                        };
                        active_travel = Some(ActiveTravel {
                            points,
                            speed: cur_f,
                            retract,
                            retract_distance: r_dist,
                            retract_speed: r_spd,
                            unretract_speed: 30.0,
                            unretract_extra: 0.0,
                            wipe_points,
                            wipe_while_retracting: wipe_flag,
                            provenance: make_prov(&cur_feature_id, cur_layer_idx),
                        });
                    } else if let Some(tr) = active_travel.as_mut() {
                        if let Some(wd) = wipe_retract {
                            tr.retract = true;
                            tr.retract_distance += wd;
                            tr.retract_speed = cur_f;
                            tr.wipe_while_retracting = true;
                            if tr.wipe_points.is_empty()
                                || dist3(*tr.wipe_points.last().unwrap(), prev_obj) > 1e-6
                            {
                                tr.wipe_points.push(prev_obj);
                            }
                            tr.wipe_points.push(next_obj);
                            if tr.points.len() <= 1 {
                                tr.points = vec![next_obj];
                            }
                        } else {
                            tr.points.push(next_obj);
                            tr.speed = tr.speed.max(cur_f);
                        }
                    }
                }
            }
            "G10" => {
                // Firmware retract
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                pending_retract = Some((0.8, 35.0));
            }
            "G11" => {
                // Firmware unretract
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                if let Some(mut tr) = active_travel.take() {
                    tr.unretract_speed = 30.0;
                    if let Some(node) = tr.into_node() {
                        nodes.push(node);
                        stats.travel_moves += 1;
                    }
                } else {
                    pending_retract = None;
                }
            }
            "G90" => {
                abs_pos = true;
                mid_print_g91_open = false;
                mid_print_g91_prov = None;
            }
            "G91" => {
                abs_pos = false;
                if has_extruded {
                    mid_print_g91_open = true;
                    mid_print_g91_prov = Some(make_prov(&cur_feature_id, cur_layer_idx));
                }
            }
            "M82" => {
                if has_extruded && !abs_e {
                    mid_print_m82_open = true;
                    mid_print_m82_prov = Some(make_prov(&cur_feature_id, cur_layer_idx));
                }
                abs_e = true;
            }
            "M83" => {
                abs_e = false;
                mid_print_m82_open = false;
                mid_print_m82_prov = None;
            }
            "G92" => {
                if let Some(e_val) = parse_word_f64(params, b'E') {
                    cur_e = e_val;
                }
                if let Some(x_val) = parse_word_f64(params, b'X') {
                    cur_xyz[0] = x_val;
                }
                if let Some(y_val) = parse_word_f64(params, b'Y') {
                    cur_xyz[1] = y_val;
                }
                if let Some(z_val) = parse_word_f64(params, b'Z') {
                    cur_xyz[2] = z_val;
                }
            }
            "G28" => {
                if has_extruded {
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    flush_travel(&mut active_travel, &mut nodes, &mut stats);
                    nodes.push(IRNode::Macro(MacroEvent {
                        gcode: code.to_string(),
                        comment: "Mid-print G28 homing".into(),
                        provenance: make_prov(&cur_feature_id, cur_layer_idx),
                    }));
                    stats.macro_events += 1;
                }
            }
            "M420" | "BED_MESH_PROFILE" => {
                // If this immediately follows a mid-print G28 MacroEvent, attach it so
                // the verifier's macro auditor sees bed mesh restoration.
                if let Some(IRNode::Macro(m)) = nodes.last_mut() {
                    if m.gcode.to_ascii_uppercase().contains("G28") {
                        m.gcode.push('\n');
                        m.gcode.push_str(code);
                    }
                }
            }
            "M104" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    cur_temp = s;
                }
            }
            "M109" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    cur_temp = s;
                    if just_toolchanged {
                        if let Some(IRNode::ToolChange(tc)) = nodes.last_mut() {
                            tc.new_nozzle_temp = Some(s);
                        }
                    } else if has_extruded {
                        flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                        flush_travel(&mut active_travel, &mut nodes, &mut stats);
                        nodes.push(IRNode::Macro(MacroEvent {
                            gcode: code.to_string(),
                            comment: "Mid-print blocking nozzle temperature wait".into(),
                            provenance: make_prov(&cur_feature_id, cur_layer_idx),
                        }));
                        stats.macro_events += 1;
                    }
                }
            }
            "M140" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    cur_bed = s;
                }
            }
            "M190" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    cur_bed = s;
                    if has_extruded {
                        flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                        flush_travel(&mut active_travel, &mut nodes, &mut stats);
                        nodes.push(IRNode::Macro(MacroEvent {
                            gcode: code.to_string(),
                            comment: "Mid-print blocking bed temperature wait".into(),
                            provenance: make_prov(&cur_feature_id, cur_layer_idx),
                        }));
                        stats.macro_events += 1;
                    }
                }
            }
            "M106" => {
                // Only update part-cooling fan (no P param, or P0 / P1 on Bambu).
                let p_idx = parse_word_f64(params, b'P').map(|v| v.round() as i32);
                if matches!(p_idx, None | Some(0) | Some(1)) {
                    if let Some(s) = parse_word_f64(params, b'S') {
                        let pct = if s <= 1.0 && s > 0.0 && params.iter().any(|t| t.contains('.')) {
                            (s * 100.0).clamp(0.0, 100.0)
                        } else {
                            (s / 255.0 * 100.0).clamp(0.0, 100.0)
                        };
                        cur_fan = pct;
                    }
                }
            }
            "M107" => {
                cur_fan = 0.0;
            }
            "M204" => {
                if let Some(s) = parse_word_f64(params, b'S').or_else(|| parse_word_f64(params, b'P'))
                {
                    if s > 0.0 {
                        cur_accel = Some(s);
                    }
                }
            }
            "M900" => {
                if let Some(k) = parse_word_f64(params, b'K') {
                    if k >= 0.0 {
                        cur_pa = Some(k);
                    }
                }
            }
            "SET_VELOCITY_LIMIT" => {
                if let Some(a) = parse_kv_f64(params, "ACCEL") {
                    if a > 0.0 {
                        cur_accel = Some(a);
                    }
                }
            }
            "SET_PRESSURE_ADVANCE" => {
                if let Some(a) = parse_kv_f64(params, "ADVANCE") {
                    if a >= 0.0 {
                        cur_pa = Some(a);
                    }
                }
            }
            "M0" | "M600" | "PAUSE" => {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                let obj = to_obj(cur_xyz, machine.origin);
                let msg = if !params.is_empty() {
                    params.join(" ")
                } else {
                    last_pause_comment.take().unwrap_or_default()
                };
                let reason = if cmd_upper == "M600" {
                    "filament_change".to_string()
                } else {
                    "pause".to_string()
                };
                nodes.push(IRNode::Pause(PauseEvent {
                    reason,
                    park_xy: [obj[0], obj[1]],
                    park_z_lift: 0.0,
                    message: msg,
                    provenance: make_prov(&cur_feature_id, cur_layer_idx),
                }));
                stats.pause_events += 1;
            }
            "T0" | "T1" | "T2" | "T3" | "T4" | "T5" | "T6" | "T7" => {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                let idx = (cmd_upper.as_bytes()[1] - b'0') as u8;
                nodes.push(IRNode::ToolChange(ToolChangeEvent {
                    tool_index: idx,
                    purge_length_mm: 0.0,
                    new_nozzle_temp: None,
                    provenance: make_prov(&cur_feature_id, cur_layer_idx),
                }));
                stats.tool_changes += 1;
                just_toolchanged = true;
            }
            other => {
                if !is_known_harmless_command(other) {
                    stats.unknown_commands += 1;
                }
            }
        }
    }

    // Flush any trailing open builders.
    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
    flush_travel(&mut active_travel, &mut nodes, &mut stats);

    // Emit MacroEvents for unbalanced mid-print modal switches so the verifier's macro auditor catches them.
    if mid_print_g91_open {
        nodes.push(IRNode::Macro(MacroEvent {
            gcode: "G91".into(),
            comment: "Unbalanced G91 left open without G90".into(),
            provenance: mid_print_g91_prov
                .unwrap_or_else(|| make_prov(&cur_feature_id, cur_layer_idx)),
        }));
        stats.macro_events += 1;
    }
    if mid_print_m82_open {
        nodes.push(IRNode::Macro(MacroEvent {
            gcode: "M82".into(),
            comment: "Unbalanced M82 left open without M83".into(),
            provenance: mid_print_m82_prov
                .unwrap_or_else(|| make_prov(&cur_feature_id, cur_layer_idx)),
        }));
        stats.macro_events += 1;
    }

    let mut program = Program::new(nodes, machine);
    program
        .metadata
        .insert("source".into(), "lifted_gcode".into());
    (program, stats)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lifts_basic_closed_loop_and_travel_with_retract() {
        let gcode = "\
; header
G28
G90
M83
M104 S210
M140 S60
M106 S255
;LAYER:0
;TYPE:Outer wall
G0 X118 Y118 Z0.2 F9000
G1 X138 Y118 E0.627 F1800
G1 X138 Y138 E0.627
G1 X118 Y138 E0.627
G1 X118 Y118 E0.627
G1 E-0.8 F2100
G0 X150 Y150 F10800
G1 E0.8 F1800
G92 E0
";
        let machine = MachineProfile::bambu_p1s(); // origin [128, 128]
        let (prog, stats) = lift_gcode(gcode, machine);

        assert_eq!(stats.extrude_paths, 1);
        assert_eq!(stats.travel_moves, 1); // initial move + retracted travel
        assert_eq!(stats.macro_events, 0); // header G28 must NOT trigger macro hazard
        assert_eq!(stats.unknown_commands, 0);

        let extrude = prog
            .nodes
            .iter()
            .find_map(|n| match n {
                IRNode::Extrude(p) => Some(p),
                _ => None,
            })
            .expect("expected extrude path");
        assert!(extrude.closed);
        assert_eq!(extrude.role, Role::OuterWall);
        assert_eq!(extrude.provenance.layer_index, Some(0));
        assert!((extrude.points[0][0] - (-10.0)).abs() < 1e-6);
        assert!((extrude.points[0][1] - (-10.0)).abs() < 1e-6);
        assert!((extrude.recipe.nozzle_temp - 210.0).abs() < 1e-6);
        assert!((extrude.recipe.fan_speed - 100.0).abs() < 1e-3);

        let retracted_travel = prog
            .nodes
            .iter()
            .rev()
            .find_map(|n| match n {
                IRNode::Travel(t) if t.retract => Some(t),
                _ => None,
            })
            .expect("expected retracted travel");
        assert!((retracted_travel.retract_distance - 0.8).abs() < 1e-6);
        assert!((retracted_travel.retract_speed - 35.0).abs() < 1e-6);
        assert!((retracted_travel.unretract_speed - 30.0).abs() < 1e-6);
    }

    #[test]
    fn preserves_mid_print_hazards_and_events() {
        let gcode = "\
G28
G90
M83
;FEATURE:Inner wall
G0 X128 Y128 Z0.2 F6000
G1 X148 Y128 E0.65 F1800
G28
M0 Insert M3 nut
T1
M109 S230
G1 E2.5 F300
G91
G1 X10 Y0 E0.3 F1800
M82
";
        let (prog, stats) = lift_gcode(gcode, MachineProfile::bambu_p1s());
        assert_eq!(stats.pause_events, 1);
        assert_eq!(stats.tool_changes, 1);
        assert!(stats.macro_events >= 3); // mid-print G28 + unbalanced G91 + unbalanced M82

        let tc = prog
            .nodes
            .iter()
            .find_map(|n| match n {
                IRNode::ToolChange(t) => Some(t),
                _ => None,
            })
            .expect("expected tool change");
        assert_eq!(tc.tool_index, 1);
        assert_eq!(tc.new_nozzle_temp, Some(230.0));
        assert!((tc.purge_length_mm - 2.5).abs() < 1e-6);
    }

    #[test]
    fn never_panics_on_malformed_input() {
        let gcode = "\n;;;\nG1 Xnotanumber YNaN Zinf E-inf F0\nN123 G1 X10 Y20*99\nFOOBAR_CUSTOM 123\n";
        let (_prog, stats) = lift_gcode(gcode, MachineProfile::voron_24_klipper());
        assert_eq!(stats.lines_parsed, 5);
        assert_eq!(stats.unknown_commands, 1);
    }
}
