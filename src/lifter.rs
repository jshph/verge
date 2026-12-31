//! Universal G-Code -> Semantic IR Lifter for `verge check`.
//!
//! Parses G-code from OrcaSlicer, PrusaSlicer, Bambu Studio, Cura, Klipper, Marlin,
//! `gcoordinator`, and `verge` into a semantic [`Program`] for physical verification.

use std::collections::HashMap;
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::ir::{
    ArcSpan, ExtrudePath, IRNode, MacroEvent, PauseEvent, ProcessRecipe, Program, Provenance, Role,
    SegmentValue, ToolChangeEvent, TravelMove, Vec3, dist3,
};
use crate::machine::{FirmwareType, MachineProfile, MaterialProfile};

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
    arcs: Vec<ArcSpan>,
    hinted_width: Option<f64>,
    hinted_height: Option<f64>,
}

impl ActiveExtrude {
    fn into_node(self) -> Option<IRNode> {
        if self.points.len() < 2 {
            return None;
        }
        let closed =
            self.points.len() >= 3 && dist3(self.points[0], *self.points.last().unwrap()) <= 0.05;

        let line_width = collapse_segment_values(&self.seg_widths, 0.01, 0.42);
        let layer_height = collapse_segment_values(&self.seg_heights, 0.005, 0.20);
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

        let mut ep = ExtrudePath::new(
            self.points,
            self.role,
            recipe,
            self.provenance,
            false,
        );
        ep.closed = closed;
        ep.arcs = self.arcs;
        Some(IRNode::Extrude(ep))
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

    let min_w = default_w * 0.6;
    let max_w = default_w * 2.2;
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

/// Estimates `flow_ratio` for a segment when both `line_width` and `layer_height` are known
/// (e.g. from Verge `;W<width> H<height>` inline hints).
fn estimate_flow_for_wh(
    de: f64,
    seg_len: f64,
    line_width: f64,
    layer_height: f64,
    filament_diameter: f64,
) -> f64 {
    if !de.is_finite()
        || !seg_len.is_finite()
        || de <= 0.0
        || seg_len <= 1e-6
        || filament_diameter <= 0.0
    {
        return 1.0;
    }
    let fil_area = PI * (0.5 * filament_diameter).powi(2);
    if fil_area <= 1e-12 {
        return 1.0;
    }
    let actual_area = (de * fil_area) / seg_len;
    if !actual_area.is_finite() || actual_area <= 0.0 {
        return 1.0;
    }
    let w = line_width.max(0.05);
    let h = layer_height.max(0.01);
    let nom_area = if w >= h {
        (w - h) * h + PI * (0.5 * h).powi(2)
    } else {
        PI * (0.5 * w) * (0.5 * h)
    };
    if nom_area > 1e-12 {
        (actual_area / nom_area).clamp(0.01, 10.0)
    } else {
        1.0
    }
}

/// Parses Verge inline bead-geometry hints `;W<width> H<height>` (or `;W<width>`).
///
/// Matches strictly so unrelated slicer comments like `; perimeter` or `;WIPE_START`
/// are never misparsed: the trimmed comment must start with `W` immediately followed by
/// a finite positive float in `[0.05, 5.0]`, and optionally ` H` immediately followed by
/// a finite positive float in `[0.01, 3.0]` with no trailing tokens.
fn parse_verge_wh_hint(comment: &str) -> Option<(f64, Option<f64>)> {
    let trimmed = comment.trim();
    let mut parts = trimmed.split_whitespace();
    let w_tok = parts.next()?;
    let w_str = w_tok.strip_prefix('W')?;
    let first_w = w_str.as_bytes().first().copied()?;
    if !first_w.is_ascii_digit() && first_w != b'.' {
        return None;
    }
    let w = w_str.parse::<f64>().ok()?;
    if !w.is_finite() || !(0.05..=5.0).contains(&w) {
        return None;
    }
    let h_opt = if let Some(h_tok) = parts.next() {
        let h_str = h_tok.strip_prefix('H')?;
        let first_h = h_str.as_bytes().first().copied()?;
        if !first_h.is_ascii_digit() && first_h != b'.' {
            return None;
        }
        let h = h_str.parse::<f64>().ok()?;
        if !h.is_finite() || !(0.01..=3.0).contains(&h) {
            return None;
        }
        Some(h)
    } else {
        None
    };
    if parts.next().is_some() {
        return None;
    }
    Some((w, h_opt))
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
        || (lower.contains("internal") && !lower.contains("infill") && !lower.contains("solid"))
        || lower.contains("wall-inner")
        || lower.contains("wall")
    {
        Role::InnerWall
    } else if lower.contains("skirt") {
        Role::Skirt
    } else if lower.contains("brim") {
        Role::Brim
    } else if lower.contains("wipe")
        || lower.contains("prime tower")
        || lower.contains("prime_tower")
    {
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

/// Resolves the XY center of a `G2`/`G3` arc from either `I`/`J` offsets (relative to `start`)
/// or signed radius `R` (`R > 0` minor arc, `R < 0` major arc).
fn resolve_arc_center(
    start: Vec3,
    end: Vec3,
    i_opt: Option<f64>,
    j_opt: Option<f64>,
    r_opt: Option<f64>,
    clockwise: bool,
) -> Option<[f64; 2]> {
    if i_opt.is_some() || j_opt.is_some() {
        let i_off = i_opt.unwrap_or(0.0);
        let j_off = j_opt.unwrap_or(0.0);
        let r = i_off.hypot(j_off);
        if r.is_finite() && r >= 1e-5 {
            return Some([start[0] + i_off, start[1] + j_off]);
        }
        return None;
    }
    if let Some(r_signed) = r_opt {
        let r = r_signed.abs();
        let dx = end[0] - start[0];
        let dy = end[1] - start[1];
        let d = dx.hypot(dy);
        if !r.is_finite() || r < 1e-5 || d < 1e-6 {
            return None;
        }
        let h = (r * r - 0.25 * d * d).max(0.0).sqrt();
        let mx = 0.5 * (start[0] + end[0]);
        let my = 0.5 * (start[1] + end[1]);
        let px = -dy / d;
        let py = dx / d;
        let sign = if (r_signed > 0.0) != clockwise { 1.0 } else { -1.0 };
        let cx = mx + sign * h * px;
        let cy = my + sign * h * py;
        if cx.is_finite() && cy.is_finite() {
            return Some([cx, cy]);
        }
    }
    None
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
            | "G29.1"
            | "G29.2"
            | "G32"
            | "G39.4"
            | "G80"
            | "G180"
            | "G380"
            | "G392"
            | "M1"
            | "M17"
            | "M18"
            | "M73"
            | "M73.2"
            | "M74"
            | "M75"
            | "M76"
            | "M77"
            | "M84"
            | "M98"
            | "M105"
            | "M107"
            | "M115"
            | "M117"
            | "M118"
            | "M141"
            | "M142"
            | "M191"
            | "M201"
            | "M201.2"
            | "M203"
            | "M205"
            | "M207"
            | "M208"
            | "M211"
            | "M220"
            | "M221"
            | "M290"
            | "M302"
            | "M400"
            | "M403"
            | "M412"
            | "M420"
            | "M486"
            | "M500"
            | "M501"
            | "M555"
            | "M567"
            | "M569"
            | "M572"
            | "M593"
            | "M620"
            | "M620.1"
            | "M620.3"
            | "M620.11"
            | "M621"
            | "M622"
            | "M622.1"
            | "M623"
            | "M624"
            | "M625"
            | "M628"
            | "M629"
            | "M630"
            | "M702"
            | "M710"
            | "M729"
            | "M862.1"
            | "M862.3"
            | "M862.5"
            | "M862.6"
            | "M907"
            | "M960"
            | "M970.3"
            | "M971"
            | "M974"
            | "M975"
            | "M976"
            | "M981"
            | "M982.2"
            | "M983"
            | "M984"
            | "M991"
            | "M1001"
            | "M1002"
            | "M1003"
            | "M1004"
            | "M1006"
            | "M1007"
            | "M2100"
            | "M4010"
            | "M6211"
            | "M8213"
            | "M9833.2"
            | "T255"
            | "T1000"
            | "T1100"
            | "BED_MESH_PROFILE"
            | "BED_MESH_CALIBRATE"
            | "EXCLUDE_OBJECT_DEFINE"
            | "EXCLUDE_OBJECT_START"
            | "EXCLUDE_OBJECT_END"
            | "SET_PRINT_STATS_INFO"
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
            | "IF"
            | "ELIF"
            | "ELSE"
            | "WHILE"
            | "ECHO"
            | "ABORT"
            | "VAR"
            | "SET"
            | "GLOBAL"
    )
}

fn is_layer_change_comment(c_upper: &str) -> bool {
    c_upper == "CHANGE_LAYER"
        || c_upper.starts_with("CHANGE_LAYER ")
        || c_upper == "LAYER_CHANGE"
        || c_upper.starts_with("LAYER_CHANGE ")
        || (c_upper.starts_with("LAYER:") && c_upper[6..].trim().parse::<isize>().is_ok())
}

fn parse_print_start_temps(params: &[&str]) -> (Option<f64>, Option<f64>) {
    let mut nozzle: Option<f64> = None;
    let mut bed: Option<f64> = None;
    for &tok in params {
        if let Some((k, v)) = tok.split_once('=') {
            let v_clean = v.trim_matches(|c: char| c == '"' || c == '\'' || c == ',');
            let Ok(val) = v_clean.parse::<f64>() else {
                continue;
            };
            if !val.is_finite() {
                continue;
            }
            let k_upper = k.trim().to_ascii_uppercase();
            match k_upper.as_str() {
                "EXTRUDER"
                | "EXTRUDER_TEMP"
                | "NOZZLE_TEMP"
                | "NOZZLE"
                | "HOTEND"
                | "HOTEND_TEMP"
                | "T_EXTRUDER"
                | "FIRST_LAYER_TEMPERATURE" => {
                    if val > 0.0 {
                        nozzle = Some(val);
                    }
                }
                "BED" | "BED_TEMP" | "FIRST_LAYER_BED_TEMPERATURE" | "T_BED" => {
                    if val >= 0.0 {
                        bed = Some(val);
                    }
                }
                _ => {}
            }
        }
    }
    (nozzle, bed)
}

/// Pre-scans raw G-code lines to locate `(preamble_end, last_extrude_idx)`.
///
/// `preamble_end` is the first `;LAYER_CHANGE`/`;CHANGE_LAYER`/`;LAYER:N` marker that contains
/// extrusion (so start-gcode prime lines stay in `preamble_raw`), or the first extrusion move
/// if no layer markers precede print extrusion.
fn find_body_boundaries(raw_lines: &[&str]) -> (Option<usize>, Option<usize>) {
    let mut abs_pos = true;
    let mut abs_e = true;
    let mut cur_xyz: Vec3 = [0.0, 0.0, 0.0];
    let mut cur_e: f64 = 0.0;

    let mut layer_markers: Vec<usize> = Vec::new();
    let mut extrude_lines: Vec<usize> = Vec::new();

    for (idx, &raw_line) in raw_lines.iter().enumerate() {
        let (code_raw, comment_opt) = match raw_line.find(';') {
            Some(pos) => (&raw_line[..pos], Some(&raw_line[pos + 1..])),
            None => (raw_line, None),
        };
        if let Some(c_raw) = comment_opt {
            let c_upper = c_raw.trim().to_ascii_uppercase();
            if is_layer_change_comment(&c_upper) {
                layer_markers.push(idx);
            }
        }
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

        match cmd_upper.as_str() {
            "G90" => abs_pos = true,
            "G91" => abs_pos = false,
            "M82" => abs_e = true,
            "M83" => abs_e = false,
            "G92" => {
                if let Some(e) = parse_word_f64(params, b'E') {
                    cur_e = e;
                }
                if let Some(x) = parse_word_f64(params, b'X') {
                    cur_xyz[0] = x;
                }
                if let Some(y) = parse_word_f64(params, b'Y') {
                    cur_xyz[1] = y;
                }
                if let Some(z) = parse_word_f64(params, b'Z') {
                    cur_xyz[2] = z;
                }
            }
            "G0" | "G1" | "G2" | "G3" => {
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
                let de = if let Some(ev) = e_opt {
                    if abs_e {
                        let d = ev - cur_e;
                        cur_e = ev;
                        d
                    } else {
                        cur_e += ev;
                        ev
                    }
                } else {
                    0.0
                };
                let move_dist = dist3(prev_xyz, next_xyz);
                cur_xyz = next_xyz;

                let has_arc_geom = matches!(cmd_upper.as_str(), "G2" | "G3")
                    && (parse_word_f64(params, b'I').is_some_and(|v| v.abs() > 1e-6)
                        || parse_word_f64(params, b'J').is_some_and(|v| v.abs() > 1e-6)
                        || parse_word_f64(params, b'R').is_some_and(|v| v.abs() > 1e-6));
                if matches!(cmd_upper.as_str(), "G1" | "G2" | "G3")
                    && de > 1e-6
                    && (move_dist > 1e-6 || has_arc_geom)
                {
                    extrude_lines.push(idx);
                }
            }
            _ => {}
        }
    }

    if extrude_lines.is_empty() {
        return (None, None);
    }

    let first_ext = extrude_lines[0];
    let last_ext = *extrude_lines.last().unwrap();

    // Find the first layer marker that actually contains at least one extrusion before the next marker.
    let mut first_extruding_layer: Option<usize> = None;
    for (i, &lm) in layer_markers.iter().enumerate() {
        let next_lm = layer_markers.get(i + 1).copied().unwrap_or(usize::MAX);
        if extrude_lines.iter().any(|&ex| ex > lm && ex < next_lm) {
            first_extruding_layer = Some(lm);
            break;
        }
    }

    let preamble_end = first_extruding_layer.unwrap_or(first_ext);
    (Some(preamble_end), Some(last_ext))
}

/// Parses arbitrary G-code into a semantic [`Program`] and [`LiftStats`].
///
/// Never panics on malformed, empty, or comment-only lines.
pub fn lift_gcode(gcode: &str, machine: MachineProfile) -> (Program, LiftStats) {
    let raw_lines: Vec<&str> = gcode.lines().collect();
    let (preamble_end, last_extrude_idx) = find_body_boundaries(&raw_lines);

    let mut stats = LiftStats::default();
    let mut nodes: Vec<IRNode> = Vec::new();

    // Modal machine state
    let mut abs_pos = true;
    let mut abs_e = true;
    let mut volumetric_e = false;
    let mut cur_xyz: Vec3 = [machine.origin[0], machine.origin[1], 0.0];
    let mut cur_e: f64 = 0.0;
    let mut cur_f: f64 = 60.0; // mm/s
    let mut cur_temp: f64 = 215.0;
    let mut cur_tool: u8 = 0;
    let mut tool_temps: HashMap<u8, f64> = HashMap::new();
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
    let mut active_passthrough: Option<(String, Vec<String>)> = None;
    let mut pending_retract: Option<(f64, f64)> = None; // (distance_mm, speed_mm_s)
    let mut pending_retract_lines: Vec<String> = Vec::new();
    let mut pending_wipe_unretract = false;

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

    let flush_passthrough = |active: &mut Option<(String, Vec<String>)>, nodes: &mut Vec<IRNode>| {
        if let Some((label, lines)) = active.take() {
            if !lines.is_empty() {
                nodes.push(IRNode::RawPassthrough { lines, label });
            }
        }
    };

    // Determine epilogue boundary: only treat lines after `last_extrude_idx` as `epilogue_raw`
    // when an actual end-of-print / shutdown sequence is present (so synthetic snippets without
    // end-gcode still lift trailing travels/hazards, while real slicer files never duplicate
    // trailing wipes/retracts/end-gcode into both IR nodes and `epilogue_raw`).
    let epilogue_start: Option<usize> = last_extrude_idx.and_then(|le| {
        if le + 1 >= raw_lines.len() {
            return None;
        }
        let has_epilogue_marker = raw_lines[le + 1..].iter().any(|&raw| {
            let (code_raw, comment_opt) = match raw.find(';') {
                Some(idx) => (&raw[..idx], Some(&raw[idx + 1..])),
                None => (raw, None),
            };
            let is_end_comment = comment_opt.is_some_and(|c| {
                let cu = c.trim().to_ascii_uppercase();
                cu.contains("END_GCODE")
                    || cu.contains("END GCODE")
                    || cu.contains("EXECUTABLE_BLOCK_END")
                    || cu.contains("END_OF_PRINT")
                    || cu.contains("CONFIG_BLOCK_START")
            });
            if is_end_comment {
                return true;
            }
            let code = strip_line_number_and_checksum(code_raw);
            let mut toks = code.split_whitespace();
            let first = toks.next().map(|t| t.to_ascii_uppercase()).unwrap_or_default();
            if matches!(first.as_str(), "PRINT_END" | "END_PRINT" | "M84" | "M18") {
                return true;
            }
            if matches!(first.as_str(), "M104" | "M140") {
                let rest: Vec<&str> = toks.collect();
                if parse_word_f64(&rest, b'S').is_some_and(|s| s <= 0.0) {
                    return true;
                }
            }
            false
        });
        if has_epilogue_marker {
            Some(le + 1)
        } else {
            None
        }
    });

    for (line_idx, &raw_line) in raw_lines.iter().enumerate() {
        stats.lines_parsed += 1;

        if epilogue_start.is_some_and(|es| line_idx >= es) {
            continue;
        }

        let in_preamble = preamble_end.is_some_and(|pe| line_idx < pe);

        let (code_raw, comment_opt) = match raw_line.find(';') {
            Some(idx) => (&raw_line[..idx], Some(&raw_line[idx + 1..])),
            None => (raw_line, None),
        };

        let comment_upper = comment_opt.map(|c| c.trim().to_ascii_uppercase());
        let code = strip_line_number_and_checksum(code_raw);
        let tokens: Vec<&str> = if code.is_empty() {
            Vec::new()
        } else {
            code.split_whitespace().collect()
        };
        let cmd_upper = tokens
            .first()
            .map(|t| t.to_ascii_uppercase())
            .unwrap_or_default();
        let params: &[&str] = if tokens.len() > 1 { &tokens[1..] } else { &[] };

        // Check if an active passthrough block (AMS toolchange or wipe) should close BEFORE this line.
        if let Some((ref label, _)) = active_passthrough {
            let is_layer_boundary = comment_upper
                .as_deref()
                .is_some_and(is_layer_change_comment);
            let is_wipe_extrude = label == "wipe"
                && matches!(cmd_upper.as_str(), "G1" | "G2" | "G3")
                && parse_word_f64(params, b'E').is_some_and(|ev| {
                    let de = if abs_e { ev - cur_e } else { ev };
                    de > 1e-6
                })
                && (parse_word_f64(params, b'X').is_some()
                    || parse_word_f64(params, b'Y').is_some());
            if is_layer_boundary || is_wipe_extrude {
                flush_passthrough(&mut active_passthrough, &mut nodes);
            }
        }

        // Detect start of Bambu AMS / toolchange / wipe passthrough blocks (only in print body).
        if !in_preamble && active_passthrough.is_none() {
            let starts_ams = comment_upper.as_deref().is_some_and(|cu| {
                cu == "CHANGE_FILAMENT"
                    || cu.starts_with("CHANGE_FILAMENT ")
                    || cu == "CHANGE_FILAMENT_START"
                    || cu == "CP TOOLCHANGE START"
            }) || cmd_upper == "M620";

            let starts_wipe = has_extruded
                && comment_upper
                    .as_deref()
                    .is_some_and(|cu| cu == "WIPE_START");

            let starts_conditional_timelapse = has_extruded && cmd_upper == "M622";

            if starts_ams {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                active_passthrough = Some(("ams_toolchange".to_string(), Vec::new()));
            } else if starts_conditional_timelapse {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                active_passthrough = Some(("conditional_timelapse".to_string(), Vec::new()));
            } else if starts_wipe {
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                let mut init_lines = Vec::new();
                if pending_retract.take().is_some() {
                    init_lines.append(&mut pending_retract_lines);
                }
                pending_wipe_unretract = true;
                active_passthrough = Some(("wipe".to_string(), init_lines));
            }
        }

        // If inside a passthrough block, capture raw line verbatim while keeping modal state in sync.
        if active_passthrough.is_some() {
            let mut ends_block = false;
            if let Some((ref label, ref mut lines)) = active_passthrough {
                lines.push(raw_line.to_string());

                // Keep modal state synchronized across passthrough commands.
                match cmd_upper.as_str() {
                    "G90" => abs_pos = true,
                    "G91" => abs_pos = false,
                    "M82" => abs_e = true,
                    "M83" => abs_e = false,
                    "G92" => {
                        if let Some(e) = parse_word_f64(params, b'E') {
                            cur_e = e;
                        }
                        if let Some(x) = parse_word_f64(params, b'X') {
                            cur_xyz[0] = x;
                        }
                        if let Some(y) = parse_word_f64(params, b'Y') {
                            cur_xyz[1] = y;
                        }
                        if let Some(z) = parse_word_f64(params, b'Z') {
                            cur_xyz[2] = z;
                        }
                    }
                    "G0" | "G1" | "G2" | "G3" => {
                        if let Some(f_mm_min) = parse_word_f64(params, b'F') {
                            if f_mm_min > 0.0 {
                                cur_f = (f_mm_min / 60.0).max(0.1);
                            }
                        }
                        if label != "conditional_timelapse" {
                            if abs_pos {
                                if let Some(x) = parse_word_f64(params, b'X') {
                                    cur_xyz[0] = x;
                                }
                                if let Some(y) = parse_word_f64(params, b'Y') {
                                    cur_xyz[1] = y;
                                }
                                if let Some(z) = parse_word_f64(params, b'Z') {
                                    cur_xyz[2] = z;
                                }
                            } else {
                                if let Some(dx) = parse_word_f64(params, b'X') {
                                    cur_xyz[0] += dx;
                                }
                                if let Some(dy) = parse_word_f64(params, b'Y') {
                                    cur_xyz[1] += dy;
                                }
                                if let Some(dz) = parse_word_f64(params, b'Z') {
                                    cur_xyz[2] += dz;
                                }
                            }
                        }
                        if let Some(ev) = parse_word_f64(params, b'E') {
                            if abs_e {
                                cur_e = ev;
                            } else {
                                cur_e += ev;
                            }
                        }
                    }
                    "M104" | "M109" => {
                        if let Some(s) = parse_word_f64(params, b'S') {
                            cur_temp = s;
                        }
                    }
                    "M140" | "M190" => {
                        if let Some(s) = parse_word_f64(params, b'S') {
                            cur_bed = s;
                        }
                    }
                    "M106" => {
                        let p_idx = parse_word_f64(params, b'P').map(|v| v.round() as i32);
                        if matches!(p_idx, None | Some(0) | Some(1)) {
                            if let Some(s) = parse_word_f64(params, b'S') {
                                cur_fan = (s / 255.0 * 100.0).clamp(0.0, 100.0);
                            }
                        }
                    }
                    "M107" => cur_fan = 0.0,
                    "M200" => {
                        if let Some(d) = parse_word_f64(params, b'D') {
                            volumetric_e = d > 0.0;
                        }
                    }
                    "M204" => {
                        if let Some(s) =
                            parse_word_f64(params, b'S').or_else(|| parse_word_f64(params, b'P'))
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
                    "T0" | "T1" | "T2" | "T3" | "T4" | "T5" | "T6" | "T7" => {
                        if label == "ams_toolchange" {
                            stats.tool_changes += 1;
                            cur_tool = cmd_upper.as_bytes()[1] - b'0';
                        }
                    }
                    _ => {}
                }

                ends_block = if label == "ams_toolchange" {
                    cmd_upper == "M621"
                        || comment_upper.as_deref().is_some_and(|cu| {
                            cu == "CHANGE_FILAMENT_END"
                                || cu == "CP TOOLCHANGE END"
                                || cu == "CHANGE_FILAMENT_DONE"
                        })
                } else if label == "conditional_timelapse" {
                    cmd_upper == "M623"
                } else {
                    comment_upper
                        .as_deref()
                        .is_some_and(|cu| cu == "WIPE_END")
                };
            }

            if ends_block {
                flush_passthrough(&mut active_passthrough, &mut nodes);
            }
            continue;
        }

        // 1. Parse slicer semantic comments.
        if let Some(comment_raw) = comment_opt {
            let c = comment_raw.trim();
            let c_upper = comment_upper.as_deref().unwrap_or("");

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
                if let Ok(raw_idx) = val.parse::<isize>() {
                    let idx = if raw_idx < 0 { 0usize } else { raw_idx as usize };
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
            } else if c_upper.starts_with("Z:") {
                if let Some(ext) = active_extrude.as_mut() {
                    ext.hinted_width = None;
                    ext.hinted_height = None;
                }
            } else if c_upper.starts_with("HEIGHT:") {
                if let Ok(h) = c[7..].trim().parse::<f64>() {
                    if h.is_finite() && (0.02..=1.5).contains(&h) {
                        cur_layer_height = h;
                        explicit_layer_height = true;
                    }
                }
            } else if c_upper.starts_with("LAYER_HEIGHT:") || c_upper.starts_with("LAYER HEIGHT:") {
                let rest = if c_upper.starts_with("LAYER_HEIGHT:") {
                    &c[13..]
                } else {
                    &c[13..]
                };
                if let Ok(h) = rest.trim().parse::<f64>() {
                    if h.is_finite() && (0.02..=1.5).contains(&h) {
                        cur_layer_height = h;
                        explicit_layer_height = true;
                    }
                }
            } else if c_upper.starts_with("FLAVOR:") {
                let flavor = c_upper[7..].trim();
                if flavor == "ULTIGCODE" {
                    volumetric_e = true;
                }
            } else if c_upper.starts_with("PAUSE:") {
                let msg = c[6..].trim();
                if !msg.is_empty() {
                    last_pause_comment = Some(msg.to_string());
                }
            }
        }

        // 2. Parse G-code command & parameters.
        if tokens.is_empty() {
            continue;
        }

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

                let raw_de = if let Some(e_val) = e_opt {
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
                let de = if volumetric_e {
                    let fil_area = PI * (0.5 * machine.filament_diameter).powi(2);
                    if fil_area > 1e-12 {
                        raw_de / fil_area
                    } else {
                        raw_de
                    }
                } else {
                    raw_de
                };

                let prev_obj = to_obj(prev_xyz, machine.origin);
                let next_obj = to_obj(next_xyz, machine.origin);
                let move_dist = dist3(prev_obj, next_obj);
                cur_xyz = next_xyz;

                // Lines before the print body (e.g. prime line in start G-code) are preserved verbatim
                // in `program.preamble_raw` and only update modal state here.
                if in_preamble {
                    continue;
                }

                let is_arc_cmd = cmd_upper == "G2" || cmd_upper == "G3";
                let is_extrude_cmd = cmd_upper == "G1" || is_arc_cmd;
                let arc_i_opt = if is_arc_cmd {
                    parse_word_f64(params, b'I')
                } else {
                    None
                };
                let arc_j_opt = if is_arc_cmd {
                    parse_word_f64(params, b'J')
                } else {
                    None
                };
                let arc_r_opt = if is_arc_cmd {
                    parse_word_f64(params, b'R')
                } else {
                    None
                };
                let arc_center_xy = if is_arc_cmd {
                    resolve_arc_center(
                        prev_obj,
                        next_obj,
                        arc_i_opt,
                        arc_j_opt,
                        arc_r_opt,
                        cmd_upper == "G2",
                    )
                } else {
                    None
                };

                if is_extrude_cmd && de > 1e-6 && (move_dist > 1e-6 || arc_center_xy.is_some()) {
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
                    let sub_targets: Vec<Vec3> = if let Some(center) = arc_center_xy {
                        linearize_arc(
                            prev_obj,
                            next_obj,
                            center[0] - prev_obj[0],
                            center[1] - prev_obj[1],
                            cmd_upper == "G2",
                        )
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

                    let line_wh_hint = comment_opt.and_then(parse_verge_wh_hint);
                    let mut arc_start_idx: Option<usize> = None;

                    for pt in sub_targets {
                        let seg_len = dist3(seg_start, pt);
                        if seg_len <= 1e-6 {
                            continue;
                        }
                        let seg_de = de * (seg_len / total_sub_len);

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
                                arcs: Vec::new(),
                                hinted_width: None,
                                hinted_height: None,
                            });
                        }

                        if arc_start_idx.is_none() {
                            if let Some(ext) = active_extrude.as_ref() {
                                arc_start_idx = Some(ext.points.len() - 1);
                            }
                        }

                        if let Some(ext) = active_extrude.as_mut() {
                            if let Some((hw, hh_opt)) = line_wh_hint {
                                ext.hinted_width = Some(hw);
                                if let Some(hh) = hh_opt {
                                    ext.hinted_height = Some(hh);
                                }
                            }
                            let seg_h = ext.hinted_height.unwrap_or(cur_layer_height);
                            let (w, flow) = if let Some(hw) = ext.hinted_width {
                                (
                                    hw,
                                    estimate_flow_for_wh(
                                        seg_de,
                                        seg_len,
                                        hw,
                                        seg_h,
                                        machine.filament_diameter,
                                    ),
                                )
                            } else {
                                estimate_width_and_flow(
                                    seg_de,
                                    seg_len,
                                    seg_h,
                                    machine.nozzle_diameter,
                                    machine.filament_diameter,
                                )
                            };
                            ext.points.push(pt);
                            ext.seg_widths.push(w);
                            ext.seg_heights.push(seg_h);
                            ext.seg_speeds.push(cur_f);
                            ext.seg_flows.push(flow);
                        }
                        pending_wipe_unretract = false;
                        seg_start = pt;
                    }

                    if let (Some(center_xy), Some(start_idx), Some(ext)) =
                        (arc_center_xy, arc_start_idx, active_extrude.as_mut())
                    {
                        let end_idx = ext.points.len() - 1;
                        if end_idx > start_idx {
                            ext.arcs.push(ArcSpan {
                                start_idx,
                                end_idx,
                                cw: cmd_upper == "G2",
                                center_xy,
                            });
                        }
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
                    pending_retract_lines.push(raw_line.to_string());
                } else if de > 1e-6 && move_dist <= 1e-6 {
                    // Pure unretraction or toolchange purge
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    if let Some(mut tr) = active_travel.take() {
                        tr.unretract_speed = cur_f;
                        if tr.retract {
                            tr.unretract_extra = (de - tr.retract_distance).max(0.0);
                            if let Some(node) = tr.into_node() {
                                nodes.push(node);
                                stats.travel_moves += 1;
                            }
                        } else if pending_wipe_unretract {
                            if let Some(node) = tr.into_node() {
                                nodes.push(node);
                                stats.travel_moves += 1;
                            }
                            let unretract_line = if parse_word_f64(params, b'F').is_some() {
                                raw_line.to_string()
                            } else {
                                let safe_f = (cur_f.min(machine.max_retract_speed) * 60.0).max(60.0);
                                format!("{} F{:.0}", raw_line.trim_end(), safe_f)
                            };
                            nodes.push(IRNode::RawPassthrough {
                                lines: vec![unretract_line],
                                label: "unretract".to_string(),
                            });
                            pending_wipe_unretract = false;
                        } else if let Some(node) = tr.into_node() {
                            nodes.push(node);
                            stats.travel_moves += 1;
                        }
                        just_toolchanged = false;
                    } else if pending_wipe_unretract {
                        let unretract_line = if parse_word_f64(params, b'F').is_some() {
                            raw_line.to_string()
                        } else {
                            let safe_f = (cur_f.min(machine.max_retract_speed) * 60.0).max(60.0);
                            format!("{} F{:.0}", raw_line.trim_end(), safe_f)
                        };
                        nodes.push(IRNode::RawPassthrough {
                            lines: vec![unretract_line],
                            label: "unretract".to_string(),
                        });
                        pending_wipe_unretract = false;
                        just_toolchanged = false;
                    } else if just_toolchanged {
                        if let Some(IRNode::ToolChange(tc)) = nodes.last_mut() {
                            tc.purge_length_mm += de;
                        }
                        just_toolchanged = false;
                    } else {
                        pending_retract = None;
                        pending_retract_lines.clear();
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
                                pending_retract_lines.clear();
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
                // RepRapFirmware (Duet) uses `G10 P<tool> S<temp> R<standby>` for tool temperatures/offsets.
                // Marlin/UltiGCode/RepRap firmware retraction uses `G10` (or `G10 S1`) with no `P`/`R`.
                if let Some(p_val) = parse_word_f64(params, b'P') {
                    let ti = p_val.round().max(0.0) as u8;
                    if let Some(s) = parse_word_f64(params, b'S') {
                        if s >= 0.0 {
                            tool_temps.insert(ti, s);
                            if ti == cur_tool {
                                cur_temp = s;
                            }
                        }
                    }
                    continue;
                }
                if parse_word_f64(params, b'R').is_some() {
                    continue;
                }
                if in_preamble {
                    continue;
                }
                // Firmware retract
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                let retract_len = 0.8_f64.min(machine.extruder.max_retract_distance);
                let retract_spd = 35.0_f64.min(machine.max_retract_speed);
                pending_retract = Some((retract_len, retract_spd));
                pending_retract_lines.push(raw_line.to_string());
            }
            "G11" => {
                if in_preamble {
                    continue;
                }
                // Firmware unretract
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                if let Some(mut tr) = active_travel.take() {
                    tr.unretract_speed = 30.0_f64.min(machine.max_retract_speed);
                    if let Some(node) = tr.into_node() {
                        nodes.push(node);
                        stats.travel_moves += 1;
                    }
                } else {
                    pending_retract = None;
                    pending_retract_lines.clear();
                }
            }
            "M200" => {
                if let Some(d) = parse_word_f64(params, b'D') {
                    volumetric_e = d > 0.0;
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
                    if let Some(t_val) = parse_word_f64(params, b'T') {
                        let ti = t_val.round().max(0.0) as u8;
                        tool_temps.insert(ti, s);
                        if ti == cur_tool {
                            cur_temp = s;
                        }
                    } else {
                        tool_temps.insert(cur_tool, s);
                        cur_temp = s;
                    }
                }
            }
            "M109" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    let target_tool = parse_word_f64(params, b'T')
                        .map(|t| t.round().max(0.0) as u8)
                        .unwrap_or(cur_tool);
                    tool_temps.insert(target_tool, s);
                    if target_tool == cur_tool {
                        cur_temp = s;
                    }
                    if just_toolchanged {
                        if let Some(IRNode::ToolChange(tc)) = nodes.last_mut() {
                            tc.new_nozzle_temp = Some(s);
                        }
                    } else if has_extruded && target_tool == cur_tool {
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
            "PRINT_START" | "START_PRINT" => {
                let (nozzle_t, bed_t) = parse_print_start_temps(params);
                if let Some(t) = nozzle_t {
                    cur_temp = t;
                }
                if let Some(b) = bed_t {
                    cur_bed = b;
                }
            }
            "SET_HEATER_TEMPERATURE" => {
                let mut heater = "";
                let mut target: Option<f64> = None;
                for &tok in params {
                    if let Some((k, v)) = tok.split_once('=') {
                        if k.eq_ignore_ascii_case("HEATER") {
                            heater = v;
                        } else if k.eq_ignore_ascii_case("TARGET") {
                            if let Ok(val) = v.parse::<f64>() {
                                if val.is_finite() {
                                    target = Some(val);
                                }
                            }
                        }
                    }
                }
                if let Some(t) = target {
                    let h_lower = heater.to_ascii_lowercase();
                    if h_lower.contains("extruder") || h_lower.contains("hotend") {
                        if t > 0.0 {
                            cur_temp = t;
                        }
                    } else if h_lower.contains("bed") && t >= 0.0 {
                        cur_bed = t;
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
            "M572" => {
                if let Some(s) = parse_word_f64(params, b'S') {
                    if s >= 0.0 {
                        cur_pa = Some(s);
                    }
                }
            }
            "M400" => {
                // BambuStudio emits `M400 U1` for user-scheduled print pauses.
                if !in_preamble && parse_word_f64(params, b'U').is_some_and(|u| (u - 1.0).abs() < 1e-6) {
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    flush_travel(&mut active_travel, &mut nodes, &mut stats);
                    let obj = to_obj(cur_xyz, machine.origin);
                    let msg = last_pause_comment.take().unwrap_or_else(|| "M400 U1".to_string());
                    nodes.push(IRNode::Pause(PauseEvent {
                        reason: "pause".to_string(),
                        park_xy: [obj[0], obj[1]],
                        park_z_lift: 0.0,
                        message: msg,
                        provenance: make_prov(&cur_feature_id, cur_layer_idx),
                    }));
                    stats.pause_events += 1;
                }
            }
            "M0" | "M600" | "PAUSE" => {
                if in_preamble {
                    continue;
                }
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
                let idx = (cmd_upper.as_bytes()[1] - b'0') as u8;
                cur_tool = idx;
                if let Some(&t) = tool_temps.get(&idx) {
                    cur_temp = t;
                }
                if in_preamble {
                    continue;
                }
                flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                flush_travel(&mut active_travel, &mut nodes, &mut stats);
                nodes.push(IRNode::ToolChange(ToolChangeEvent {
                    tool_index: idx,
                    purge_length_mm: 0.0,
                    new_nozzle_temp: None,
                    provenance: make_prov(&cur_feature_id, cur_layer_idx),
                }));
                stats.tool_changes += 1;
                just_toolchanged = true;
            }
            "EXCLUDE_OBJECT_DEFINE" | "EXCLUDE_OBJECT_START" | "EXCLUDE_OBJECT_END" => {
                if !in_preamble {
                    flush_extrude(&mut active_extrude, &mut nodes, &mut stats);
                    flush_travel(&mut active_travel, &mut nodes, &mut stats);
                    nodes.push(IRNode::RawPassthrough {
                        lines: vec![raw_line.to_string()],
                        label: "exclude_object".to_string(),
                    });
                }
            }
            other => {
                if !is_known_harmless_command(other) && !other.starts_with('_') {
                    stats.unknown_commands += 1;
                }
            }
        }
    }

    // Flush any trailing open builders.
    flush_passthrough(&mut active_passthrough, &mut nodes);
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
    if let Some(pe) = preamble_end {
        if pe > 0 {
            program.preamble_raw = Some(raw_lines[..pe].join("\n"));
        }
    }
    if let Some(es) = epilogue_start {
        if es < raw_lines.len() {
            program.epilogue_raw = Some(raw_lines[es..].join("\n"));
        }
    }
    program
        .metadata
        .insert("source".into(), "lifted_gcode".into());
    (program, stats)
}

fn parse_first_f64_csv(raw: &str) -> Option<f64> {
    let first = raw.split([',', ';']).next()?.trim();
    let cleaned = first.trim_matches(|c: char| c == '"' || c == '\'' || c == '%');
    let v = cleaned.parse::<f64>().ok()?;
    if v.is_finite() { Some(v) } else { None }
}

fn parse_bed_shape(raw: &str) -> Option<([f64; 2], [f64; 2])> {
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut count = 0usize;

    for pair in raw.split(',') {
        let pair = pair.trim();
        let Some((xs, ys)) = pair.split_once('x').or_else(|| pair.split_once('X')) else {
            continue;
        };
        let (Ok(x), Ok(y)) = (xs.trim().parse::<f64>(), ys.trim().parse::<f64>()) else {
            continue;
        };
        if x.is_finite() && y.is_finite() {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
            count += 1;
        }
    }

    if count >= 2 && max_x > min_x + 1.0 && max_y > min_y + 1.0 {
        let w = max_x - min_x;
        let d = max_y - min_y;
        Some(([w, d], [0.5 * w, 0.5 * d]))
    } else {
        None
    }
}

/// Auto-infers a [`MachineProfile`] from `SLIC3R_*` environment variables and G-code `; config`
/// header/EOF comments. Returns `(profile, notes)` listing what was inferred (or a warning if
/// no metadata was found).
pub fn infer_machine_from_gcode(
    gcode: &str,
    env_vars: Option<&HashMap<String, String>>,
) -> (MachineProfile, Vec<String>) {
    let mut notes: Vec<String> = Vec::new();
    let mut comment_kv: HashMap<String, String> = HashMap::new();
    let mut slicer_generator: Option<String> = None;
    let mut banner_model: Option<String> = None;
    let mut cura_setting3_buf = String::new();
    let mut explicit_bed_w: Option<f64> = None;
    let mut explicit_bed_d: Option<f64> = None;
    let mut cura_layer_height: Option<f64> = None;

    for raw_line in gcode.lines() {
        let trimmed = raw_line.trim_start();
        let Some(rest) = trimmed.strip_prefix(';') else {
            continue;
        };
        let body = rest.trim();
        if body.is_empty() {
            continue;
        }
        if let Some(s3) = body.strip_prefix("SETTING_3 ") {
            cura_setting3_buf.push_str(s3);
            continue;
        }
        let lower = body.to_ascii_lowercase();
        if slicer_generator.is_none() {
            if lower.contains("generated by")
                || lower.contains("generated with")
                || lower.contains("sliced by")
            {
                for (needle, label) in [
                    ("orcaslicer", "OrcaSlicer"),
                    ("prusaslicer", "PrusaSlicer"),
                    ("bambustudio", "BambuStudio"),
                    ("bambu studio", "Bambu Studio"),
                    ("superslicer", "SuperSlicer"),
                    ("cura_steamengine", "Cura"),
                    ("cura", "Cura"),
                    ("creality print", "Creality Print"),
                    ("cxengine", "Creality Print"),
                    ("ideamaker", "ideaMaker"),
                    ("simplify3d", "Simplify3D"),
                ] {
                    if lower.contains(needle) {
                        slicer_generator = Some(label.to_string());
                        break;
                    }
                }
            }
        }
        if banner_model.is_none() {
            if let Some(pos) = lower.find("generated by") {
                if let Some(for_rel) = lower[pos..].find(" for ") {
                    let candidate = body[pos + for_rel + 5..].trim();
                    if !candidate.is_empty() && candidate.len() <= 64 {
                        banner_model = Some(candidate.to_string());
                    }
                }
            } else if lower.contains("cc2_start_gcode") {
                banner_model = Some("Elegoo Centauri Carbon 2".to_string());
            }
        }
        // Parse `key = val`, `key: val` (Cura/Creality/ideaMaker), and `key,val` (Simplify3D).
        if let Some((k, v)) = body.split_once('=') {
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim();
            if !key.is_empty() && !val.is_empty() {
                comment_kv.entry(key).or_insert_with(|| val.to_string());
            }
        } else if let Some((k, v)) = body.split_once(':') {
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim();
            if !val.is_empty() {
                match key.as_str() {
                    "flavor" => {
                        comment_kv
                            .entry("gcode_flavor".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "layer height" => {
                        if let Ok(h) = val.parse::<f64>() {
                            if h.is_finite() && (0.02..=2.0).contains(&h) {
                                cura_layer_height = Some(h);
                            }
                        }
                    }
                    "machine name" | "printer type" => {
                        comment_kv
                            .entry("printer_model".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "machine width" => {
                        if let Ok(w) = val.parse::<f64>() {
                            if w.is_finite() && w > 20.0 {
                                explicit_bed_w = Some(w);
                            }
                        }
                    }
                    "machine depth" => {
                        if let Ok(d) = val.parse::<f64>() {
                            if d.is_finite() && d > 20.0 {
                                explicit_bed_d = Some(d);
                            }
                        }
                    }
                    "dimension" => {
                        // ideaMaker: `;Dimension: 250.000 250.000 250.000 0.400`
                        let parts: Vec<f64> = val
                            .split_whitespace()
                            .filter_map(|p| p.parse::<f64>().ok())
                            .collect();
                        if parts.len() >= 2 && parts[0] > 20.0 && parts[1] > 20.0 {
                            explicit_bed_w = Some(parts[0]);
                            explicit_bed_d = Some(parts[1]);
                        }
                        if parts.len() >= 4 && (0.05..=2.5).contains(&parts[3]) {
                            comment_kv
                                .entry("nozzle_diameter".to_string())
                                .or_insert_with(|| format!("{}", parts[3]));
                        }
                    }
                    _ => {}
                }
            }
        } else if let Some((k, v)) = body.split_once(',') {
            // Simplify3D header comments: `; printMaterial,PLA`, `; extruderDiameter,0.4`, etc.
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim();
            if !val.is_empty() {
                match key.as_str() {
                    "printmaterial" => {
                        comment_kv
                            .entry("filament_type".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "extruderdiameter" => {
                        comment_kv
                            .entry("nozzle_diameter".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "strokexoverride" => {
                        if let Ok(w) = val.parse::<f64>() {
                            if w.is_finite() && w > 20.0 {
                                explicit_bed_w = Some(w);
                            }
                        }
                    }
                    "strokeyoverride" => {
                        if let Ok(d) = val.parse::<f64>() {
                            if d.is_finite() && d > 20.0 {
                                explicit_bed_d = Some(d);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    // Parse Cura `;SETTING_3` JSON-escaped INI block (definition, retraction_amount, bed size, nozzle).
    if !cura_setting3_buf.is_empty() {
        let unescaped = cura_setting3_buf.replace("\\\\n", "\n").replace("\\n", "\n");
        for line in unescaped.lines() {
            if let Some((k, v)) = line.split_once('=') {
                let key = k.trim().trim_matches('"').to_ascii_lowercase();
                let val = v.trim().trim_matches(|c: char| c == '"' || c == ',' || c == '}');
                if val.is_empty() {
                    continue;
                }
                match key.as_str() {
                    "definition" => {
                        if val != "fdmprinter" && val != "fdmextruder" {
                            comment_kv
                                .entry("printer_model".to_string())
                                .or_insert_with(|| val.to_string());
                        }
                    }
                    "retraction_amount" => {
                        comment_kv
                            .entry("retraction_length".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "retraction_speed" => {
                        comment_kv
                            .entry("retraction_speed".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    "machine_width" => {
                        if let Ok(w) = val.parse::<f64>() {
                            if w.is_finite() && w > 20.0 {
                                explicit_bed_w = Some(w);
                            }
                        }
                    }
                    "machine_depth" => {
                        if let Ok(d) = val.parse::<f64>() {
                            if d.is_finite() && d > 20.0 {
                                explicit_bed_d = Some(d);
                            }
                        }
                    }
                    "machine_nozzle_size" => {
                        comment_kv
                            .entry("nozzle_diameter".to_string())
                            .or_insert_with(|| val.to_string());
                    }
                    _ => {}
                }
            }
        }
    }

    let get_val = |env_key: &str, comment_keys: &[&str]| -> Option<(String, &'static str)> {
        if let Some(env) = env_vars {
            if let Some(v) = env.get(env_key) {
                let t = v.trim();
                if !t.is_empty() {
                    return Some((t.to_string(), "env"));
                }
            }
        }
        for &ck in comment_keys {
            if let Some(v) = comment_kv.get(ck) {
                let t = v.trim();
                if !t.is_empty() {
                    return Some((t.to_string(), "gcode"));
                }
            }
        }
        None
    };

    let model_opt = get_val(
        "SLIC3R_PRINTER_MODEL",
        &["printer_model", "printer_settings_id"],
    )
    .or_else(|| banner_model.clone().map(|m| (m, "gcode")));
    let settings_id_opt = get_val("SLIC3R_PRINTER_SETTINGS_ID", &["printer_settings_id"]);
    let bed_shape_opt = get_val("SLIC3R_BED_SHAPE", &["bed_shape", "printable_area"])
        .or_else(|| get_val("SLIC3R_PRINTABLE_AREA", &["printable_area"]));
    let nozzle_opt = get_val("SLIC3R_NOZZLE_DIAMETER", &["nozzle_diameter"]);
    let filament_opt = get_val("SLIC3R_FILAMENT_TYPE", &["filament_type"]);
    let max_vol_opt = get_val(
        "SLIC3R_FILAMENT_MAX_VOLUMETRIC_SPEED",
        &["filament_max_volumetric_speed"],
    );
    let retract_len_opt = get_val(
        "SLIC3R_RETRACT_LENGTH",
        &["retract_length", "retraction_length"],
    );
    let retract_spd_opt = get_val(
        "SLIC3R_RETRACT_SPEED",
        &["retract_speed", "retraction_speed"],
    );
    let max_accel_opt = get_val(
        "SLIC3R_MACHINE_MAX_ACCELERATION_X",
        &["machine_max_acceleration_x", "default_acceleration"],
    );
    let flavor_opt = get_val("SLIC3R_GCODE_FLAVOR", &["gcode_flavor"]);

    if let Some(ref slicer_name) = slicer_generator {
        notes.push(format!("slicer: {slicer_name}"));
    }

    // 1. Match known base preset.
    let mut hint_parts: Vec<&str> = Vec::new();
    if let Some((ref m, _)) = model_opt {
        hint_parts.push(m.as_str());
    }
    if let Some((ref s, _)) = settings_id_opt {
        hint_parts.push(s.as_str());
    }
    let combined_lower = hint_parts.join(" ").to_ascii_lowercase();

    let (mut profile, matched_preset) = if combined_lower.contains("a1 mini")
        || combined_lower.contains("a1_mini")
        || combined_lower.contains("a1mini")
    {
        (MachineProfile::bambu_a1_mini(), true)
    } else if combined_lower.contains("p1s")
        || combined_lower.contains("p1p")
        || combined_lower.contains("x1c")
        || combined_lower.contains("x1e")
        || combined_lower.contains("x1")
        || combined_lower.contains("bambu")
    {
        (MachineProfile::bambu_p1s(), true)
    } else if combined_lower.contains("voron") {
        (MachineProfile::voron_24_klipper(), true)
    } else if combined_lower.contains("mk4") || combined_lower.contains("prusa") {
        (MachineProfile::prusa_mk4(), true)
    } else {
        (MachineProfile::bambu_p1s(), false)
    };

    if matched_preset {
        if let Some((ref m, src)) = model_opt {
            notes.push(format!("preset: {} (from {src} '{m}')", profile.name));
        } else {
            notes.push(format!("preset: {}", profile.name));
        }
    } else if let Some((ref m, src)) = model_opt {
        profile.name = m.clone();
        notes.push(format!(
            "printer_model: '{m}' (from {src}, using generic base profile)"
        ));
    }

    // 2. Apply parsed overrides.
    let mut any_override = matched_preset || model_opt.is_some() || slicer_generator.is_some();

    if let Some((ref raw, src)) = bed_shape_opt {
        if let Some((bed_size, origin)) = parse_bed_shape(raw) {
            profile.bed_size = bed_size;
            profile.origin = origin;
            any_override = true;
            notes.push(format!(
                "bed_size: {:.0}x{:.0} mm (from {src})",
                bed_size[0], bed_size[1]
            ));
        }
    } else if let (Some(w), Some(d)) = (explicit_bed_w, explicit_bed_d) {
        profile.bed_size = [w, d];
        profile.origin = [0.5 * w, 0.5 * d];
        any_override = true;
        notes.push(format!("bed_size: {w:.0}x{d:.0} mm (from gcode)"));
    }

    if let Some((ref raw, src)) = nozzle_opt {
        if let Some(nd) = parse_first_f64_csv(raw) {
            if (0.05..=2.5).contains(&nd) {
                profile.nozzle_diameter = nd;
                any_override = true;
                notes.push(format!("nozzle_diameter: {nd:.2} mm (from {src})"));
            }
        }
    } else if let Some(lh) = cura_layer_height {
        // Large-nozzle profiles (e.g. LulzBot MOARstruder 0.9mm layer height) without explicit nozzle metadata
        if lh > 0.34 {
            let inferred_nd = (lh / 0.75).clamp(0.4, 2.0);
            profile.nozzle_diameter = inferred_nd;
            any_override = true;
            notes.push(format!(
                "nozzle_diameter: {inferred_nd:.2} mm (inferred from layer height {lh:.2} mm)"
            ));
        }
    }

    if let Some((ref raw, src)) = filament_opt {
        let first = raw.split([';', ',']).next().unwrap_or(raw).trim();
        let upper = first.to_ascii_uppercase();
        let mat = if upper.contains("PETG") {
            Some(MaterialProfile::petg())
        } else if upper.contains("ABS") || upper.contains("ASA") {
            Some(MaterialProfile::abs())
        } else if upper.contains("TPU") || upper.contains("TPE") || upper.contains("FLEX") {
            Some(MaterialProfile::tpu())
        } else if upper.contains("PLA") {
            Some(MaterialProfile::pla())
        } else {
            None
        };
        if let Some(m) = mat {
            let mname = m.name.clone();
            profile.material = m;
            any_override = true;
            notes.push(format!("material: {mname} (from {src} '{first}')"));
        }
    }

    if let Some((ref raw, src)) = max_vol_opt {
        if let Some(mv) = parse_first_f64_csv(raw) {
            if mv > 0.0 {
                profile.max_volumetric_flow = mv;
                any_override = true;
                notes.push(format!(
                    "max_volumetric_flow: {mv:.1} mm^3/s (from {src})"
                ));
            }
        }
    }

    if let Some((ref raw, src)) = retract_len_opt {
        if let Some(rl) = parse_first_f64_csv(raw) {
            if rl > 0.0 {
                if rl > profile.extruder.max_retract_distance {
                    profile.extruder.max_retract_distance = (rl * 1.25).max(rl + 0.5);
                }
                any_override = true;
                notes.push(format!("retract_length: {rl:.2} mm (from {src})"));
            }
        }
    } else if !matched_preset
        && matches!(
            slicer_generator.as_deref(),
            Some("Cura") | Some("ideaMaker") | Some("Simplify3D")
        )
    {
        // Unconfigured Cura/ideaMaker/Simplify3D profiles are frequently Bowden (4-7 mm retract).
        profile.extruder.max_retract_distance = profile.extruder.max_retract_distance.max(8.0);
    }

    if let Some((ref raw, src)) = retract_spd_opt {
        if let Some(rs) = parse_first_f64_csv(raw) {
            if rs > 0.0 {
                profile.max_retract_speed = rs.max(10.0);
                any_override = true;
                notes.push(format!("max_retract_speed: {rs:.1} mm/s (from {src})"));
            }
        }
    }

    if let Some((ref raw, src)) = max_accel_opt {
        if let Some(acc) = parse_first_f64_csv(raw) {
            if acc > 0.0 {
                profile.max_accel = acc;
                any_override = true;
                notes.push(format!("max_accel: {acc:.0} mm/s^2 (from {src})"));
            }
        }
    }

    if let Some((ref raw, src)) = flavor_opt {
        let lower = raw.to_ascii_lowercase();
        let is_bambu_printer = profile.name.to_ascii_lowercase().contains("bambu");
        let fw = if lower.contains("klipper") {
            Some(FirmwareType::Klipper)
        } else if lower.contains("bambu") || (lower.contains("marlin") && is_bambu_printer) {
            Some(FirmwareType::Bambu)
        } else if lower.contains("marlin")
            || lower.contains("reprap")
            || lower.contains("sprinter")
            || lower.contains("smoothie")
        {
            Some(FirmwareType::Marlin)
        } else {
            None
        };
        if let Some(f) = fw {
            profile.firmware = f;
            any_override = true;
            notes.push(format!("firmware: {f:?} (from {src} '{raw}')"));
        }
    }

    if !any_override {
        notes.push(
            "warning: no slicer metadata or SLIC3R_* environment variables found; using default Bambu P1S profile"
                .to_string(),
        );
    }

    (profile, notes)
}

fn node_z_range(node: &IRNode) -> Option<(f64, f64)> {
    match node {
        IRNode::Extrude(p) => {
            if p.points.is_empty() {
                return None;
            }
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for pt in &p.points {
                lo = lo.min(pt[2]);
                hi = hi.max(pt[2]);
            }
            Some((lo, hi))
        }
        IRNode::Travel(t) => {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            let mut any = false;
            for pt in &t.points {
                lo = lo.min(pt[2]);
                hi = hi.max(pt[2]);
                any = true;
            }
            if let Some(ref wp) = t.wipe_points {
                for pt in wp {
                    lo = lo.min(pt[2]);
                    hi = hi.max(pt[2]);
                    any = true;
                }
            }
            if any { Some((lo, hi)) } else { None }
        }
        IRNode::Pause(_)
        | IRNode::ToolChange(_)
        | IRNode::Macro(_)
        | IRNode::RawPassthrough { .. } => None,
    }
}

/// Surgically replaces the contiguous Z-band `[z_min, z_max]` in `base` with `replacement` at the
/// exact insertion point, preserving `preamble_raw`, `epilogue_raw`, `machine`, `keepout_zones`,
/// `metadata`, and all `IRNode`s whose Z lies outside `[z_min, z_max]`.
pub fn splice_region(
    base: &Program,
    z_min: f64,
    z_max: f64,
    mut replacement: Vec<IRNode>,
) -> Program {
    let lo = z_min.min(z_max);
    let hi = z_min.max(z_max);

    let mut new_nodes: Vec<IRNode> = Vec::with_capacity(base.nodes.len() + replacement.len());
    let mut inserted = false;
    let mut last_z: Option<f64> = None;

    for node in &base.nodes {
        let z_range = node_z_range(node);
        let in_band = match z_range {
            Some((nz_min, nz_max)) => {
                last_z = Some(0.5 * (nz_min + nz_max));
                nz_max >= lo - 1e-6 && nz_min <= hi + 1e-6
            }
            None => last_z.is_some_and(|z| z >= lo - 1e-6 && z <= hi + 1e-6),
        };

        if in_band {
            if !inserted {
                new_nodes.extend(replacement.drain(..));
                inserted = true;
            }
        } else {
            if !inserted {
                if let Some((nz_min, _)) = z_range {
                    if nz_min > hi + 1e-6 {
                        new_nodes.extend(replacement.drain(..));
                        inserted = true;
                    }
                }
            }
            new_nodes.push(node.clone());
        }
    }

    if !inserted {
        new_nodes.extend(replacement);
    }

    let mut out = base.clone();
    out.nodes = new_nodes;
    out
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

    #[test]
    fn parses_verge_wh_hints_strictly() {
        assert_eq!(parse_verge_wh_hint("W0.520 H0.215"), Some((0.520, Some(0.215))));
        assert_eq!(parse_verge_wh_hint("  W0.600  "), Some((0.600, None)));
        assert_eq!(parse_verge_wh_hint("perimeter"), None);
        assert_eq!(parse_verge_wh_hint("WIPE_START"), None);
        assert_eq!(parse_verge_wh_hint("W0.01 H0.20"), None);
        assert_eq!(parse_verge_wh_hint("W0.42 H4.50"), None);
        assert_eq!(parse_verge_wh_hint("W0.42 H0.20 extra"), None);
        assert_eq!(parse_verge_wh_hint("W+0.42 H0.20"), None);
    }

    #[test]
    fn lifts_variable_wh_hints_and_resets_across_paths() {
        let gcode = "\
G90
M83
;LAYER_CHANGE
;Z:0.200
;HEIGHT:0.200
;TYPE:Outer wall
G0 X118 Y118 Z0.200 F9000
G1 X128 Y118 Z0.220 E0.31000 F1800 ;W0.420 H0.200
G1 X138 Y118 Z0.260 E0.45000 ;W0.560 H0.240
G1 X148 Y118 Z0.300 E0.45000
;LAYER_CHANGE
;Z:0.500
;HEIGHT:0.200
G0 X118 Y128 Z0.500 F9000
G1 X128 Y128 Z0.500 E0.31350 F1800
G1 X138 Y128 Z0.500 E0.31350
";
        let (prog, stats) = lift_gcode(gcode, MachineProfile::bambu_p1s());
        assert_eq!(stats.extrude_paths, 2);

        let extrudes: Vec<&ExtrudePath> = prog
            .nodes
            .iter()
            .filter_map(|n| match n {
                IRNode::Extrude(p) => Some(p),
                _ => None,
            })
            .collect();
        assert_eq!(extrudes.len(), 2);

        match &extrudes[0].recipe.line_width {
            SegmentValue::PerSegment(ws) => {
                assert_eq!(ws.len(), 3);
                assert!((ws[0] - 0.42).abs() < 1e-6);
                assert!((ws[1] - 0.56).abs() < 1e-6);
                assert!((ws[2] - 0.56).abs() < 1e-6);
            }
            other => panic!("expected PerSegment line_width, got {:?}", other),
        }
        match &extrudes[0].recipe.layer_height {
            SegmentValue::PerSegment(hs) => {
                assert_eq!(hs.len(), 3);
                assert!((hs[0] - 0.20).abs() < 1e-6);
                assert!((hs[1] - 0.24).abs() < 1e-6);
                assert!((hs[2] - 0.24).abs() < 1e-6);
            }
            other => panic!("expected PerSegment layer_height, got {:?}", other),
        }

        // Second planar path has no hints and must collapse cleanly to Scalar(0.20).
        match &extrudes[1].recipe.layer_height {
            SegmentValue::Scalar(h) => assert!((h - 0.20).abs() < 1e-6),
            other => panic!("expected Scalar layer_height on planar path, got {:?}", other),
        }
    }
}
