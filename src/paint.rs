//! Paint-to-Texture & Paint-to-Fix engine for OrcaSlicer / Bambu Studio / PrusaSlicer G-code.
//!
//! Lets makers press `N` (Color Painting) in OrcaSlicer, paint any surface with a virtual
//! Verge filament (e.g. `Verge: Oak`, `Verge: Knurl`, `Verge: Scales`, `Verge: Ripple`,
//! `Verge: Fix Overhang`, `Verge: Airtight`), and transform ONLY those painted segments into
//! physically verified non-planar / variable-width textures or surgical defect fixes—while
//! stripping virtual toolchanges so single-extruder printers print in one filament with zero
//! purge (and preserving real multicolor / AMS toolchanges untouched).

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::fmt;
use std::str::FromStr;

use crate::compiler::stadium_area_mm2;
use crate::ir::{
    ExtrudePath, FunctionalContract, IRNode, Program, Role, SegmentValue, Vec3, dist3,
};
use crate::lifter::{infer_machine_from_gcode, lift_gcode};
use crate::machine::{MachineProfile, MaterialProfile};
use crate::patch::DefectKind;

const PAINT_SUFFIX_PREFIX: &str = "__vpaint_";

/// Procedural non-planar / variable-width surface texture presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TextureKind {
    Oak,
    Knurl,
    Scales,
    Ripple,
}

impl TextureKind {
    pub fn from_name(name: &str) -> Option<Self> {
        let norm = name
            .trim()
            .trim_matches(|c: char| c == '"' || c == '\'')
            .to_ascii_lowercase()
            .replace(['-', ' '], "_");
        match norm.as_str() {
            "oak" | "wood" | "wood_grain" | "woodgrain" => Some(TextureKind::Oak),
            "knurl" | "knurled" | "diamond" | "grip" => Some(TextureKind::Knurl),
            "scales" | "scale" | "dragon" | "dragon_scales" | "fish_scales" => {
                Some(TextureKind::Scales)
            }
            "ripple" | "ripples" | "wave" | "waves" => Some(TextureKind::Ripple),
            _ => None,
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            TextureKind::Oak => "oak",
            TextureKind::Knurl => "knurl",
            TextureKind::Scales => "scales",
            TextureKind::Ripple => "ripple",
        }
    }
}

impl fmt::Display for TextureKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Semantic paint directive bound to a virtual OrcaSlicer filament slot.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PaintDirective {
    Texture(TextureKind),
    Fix(String),
    Airtight,
}

impl PaintDirective {
    /// Parses a paint directive from a bare tag (`"oak"`, `"overhang"`, `"airtight"`),
    /// an inline comment tag (`"VERGE:TEXTURE=oak"`, `"VERGE:FIX=overhang"`, `"VERGE:AIRTIGHT"`),
    /// or a slicer filament preset name (`"Verge: Oak"`, `"Verge: Fix Overhang"`, `"Verge: Airtight"`).
    pub fn parse(tag: &str) -> Option<Self> {
        let mut s = tag
            .trim()
            .trim_matches(|c: char| c == '"' || c == '\'')
            .trim();
        if s.is_empty() {
            return None;
        }

        // Strip optional leading `VERGE:` / `Verge -` / `Verge ` prefix.
        let lower = s.to_ascii_lowercase();
        if lower.starts_with("verge:") {
            s = s[6..].trim();
        } else if lower.starts_with("verge-") {
            s = s[6..].trim();
        } else if lower.starts_with("verge ") {
            s = s[6..].trim();
            if let Some(after_dash) = s.strip_prefix('-').or_else(|| s.strip_prefix(':')) {
                s = after_dash.trim();
            }
        }

        if s.is_empty() {
            return None;
        }

        let lower = s.to_ascii_lowercase();

        // Explicit `TEXTURE=<name>` / `TEXTURE:<name>` / `TEXTURE <name>`.
        for prefix in ["texture=", "texture:", "texture "] {
            if lower.starts_with(prefix) {
                let rest = s[prefix.len()..].trim();
                return TextureKind::from_name(rest).map(PaintDirective::Texture);
            }
        }

        // Explicit `FIX=<defect>` / `FIX:<defect>` / `FIX <defect>`.
        for prefix in ["fix=", "fix:", "fix "] {
            if lower.starts_with(prefix) {
                let rest = s[prefix.len()..].trim();
                return DefectKind::from_str(rest)
                    .ok()
                    .map(|d| PaintDirective::Fix(d.as_str().to_string()));
            }
        }

        // Airtight contract.
        if matches!(lower.as_str(), "airtight" | "watertight" | "sealed" | "seal") {
            return Some(PaintDirective::Airtight);
        }

        // Direct texture name.
        if let Some(tex) = TextureKind::from_name(s) {
            return Some(PaintDirective::Texture(tex));
        }

        // Direct defect preset name.
        if let Ok(defect) = DefectKind::from_str(s) {
            return Some(PaintDirective::Fix(defect.as_str().to_string()));
        }

        None
    }

    /// Canonical human-readable tag for reports and provenance.
    pub fn label(&self) -> String {
        match self {
            PaintDirective::Texture(t) => format!("texture:{}", t.as_str()),
            PaintDirective::Fix(d) => format!("fix:{d}"),
            PaintDirective::Airtight => "airtight".to_string(),
        }
    }
}

/// Summary report returned by [`lift_and_apply_painted`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PaintReport {
    pub detected_tools: Vec<(u8, String)>,
    pub stripped_toolchanges: usize,
    pub painted_paths: usize,
    pub applied_textures: Vec<String>,
    pub applied_fixes: Vec<String>,
    pub warnings: Vec<String>,
}

/// Parses a `T<n>` command token (0..=15, excluding Bambu sentinel tools like `T255`/`T1000`).
fn parse_tool_cmd(cmd_upper: &str) -> Option<u8> {
    let rest = cmd_upper.strip_prefix('T')?;
    if rest.is_empty() || !rest.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let idx = rest.parse::<u16>().ok()?;
    if idx <= 15 { Some(idx as u8) } else { None }
}

/// Parses the target tool index from a Bambu AMS `M620 S<n>[A]` line (ignoring `S255` unload).
fn parse_m620_tool(tokens: &[&str]) -> Option<u8> {
    if !tokens
        .first()
        .is_some_and(|t| t.eq_ignore_ascii_case("M620"))
    {
        return None;
    }
    for &tok in &tokens[1..] {
        let up = tok.to_ascii_uppercase();
        if let Some(rest) = up.strip_prefix('S') {
            let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
            if let Ok(idx) = digits.parse::<u16>() {
                if idx <= 15 {
                    return Some(idx as u8);
                }
            }
        }
    }
    None
}

/// Extracts an inline `; VERGE:...` paint directive from a comment body (text after `;`).
fn parse_inline_verge_comment(comment_body: &str) -> Option<PaintDirective> {
    let trimmed = comment_body.trim();
    let lower = trimmed.to_ascii_lowercase();
    if !lower.starts_with("verge:") {
        return None;
    }
    // Ignore our own emitted `; VERGE_PAINT:...` comments if re-processed.
    if lower.starts_with("verge_paint") {
        return None;
    }
    PaintDirective::parse(trimmed)
}

/// Detects virtual Verge filament slots in OrcaSlicer / Bambu Studio / PrusaSlicer G-code.
///
/// Recognizes both:
/// - **Signal A (Config block):** `; filament_settings_id = "Generic PLA";"Verge: Oak";"Verge: Fix Overhang"`
/// - **Signal B (Inline filament start G-code comments):** `; VERGE:TEXTURE=oak`, `; VERGE:FIX=overhang`,
///   `; VERGE:AIRTIGHT` appearing right after `T<n>` or inside a `; CHANGE_FILAMENT_START ... ; CHANGE_FILAMENT_END`
///   / `M620 S<n>A` block.
pub fn detect_virtual_tools(gcode: &str) -> BTreeMap<u8, PaintDirective> {
    let mut tools: BTreeMap<u8, PaintDirective> = BTreeMap::new();

    // Signal B tracking state.
    let mut last_tool: Option<u8> = None;
    let mut in_tc_block = false;
    let mut pending_block_directive: Option<PaintDirective> = None;

    for raw_line in gcode.lines() {
        let (code_raw, comment_opt) = match raw_line.find(';') {
            Some(pos) => (&raw_line[..pos], Some(&raw_line[pos + 1..])),
            None => (raw_line, None),
        };

        let code_trimmed = code_raw.trim();
        let tokens: Vec<&str> = if code_trimmed.is_empty() {
            Vec::new()
        } else {
            code_trimmed.split_whitespace().collect()
        };
        let cmd_upper = tokens
            .first()
            .map(|t| t.to_ascii_uppercase())
            .unwrap_or_default();

        // Track toolchange commands (`T<n>`, `M620 S<n>A`, `M621`).
        if let Some(t_idx) = parse_m620_tool(&tokens) {
            in_tc_block = true;
            last_tool = Some(t_idx);
            if let Some(dir) = pending_block_directive.take() {
                tools.insert(t_idx, dir);
            }
        } else if let Some(t_idx) = parse_tool_cmd(&cmd_upper) {
            last_tool = Some(t_idx);
            if let Some(dir) = pending_block_directive.take() {
                tools.insert(t_idx, dir);
            }
        } else if cmd_upper == "M621" {
            in_tc_block = false;
            pending_block_directive = None;
        }

        if let Some(comment_raw) = comment_opt {
            let body = comment_raw.trim();
            let upper = body.to_ascii_uppercase();

            // Signal A: `; filament_settings_id = "Generic PLA";"Verge: Oak";...`
            if let Some((k, v)) = body.split_once('=') {
                if k.trim().eq_ignore_ascii_case("filament_settings_id") {
                    for (slot, raw_item) in v.split(';').enumerate() {
                        if slot > 15 {
                            break;
                        }
                        let item = raw_item
                            .trim()
                            .trim_matches(|c: char| c == '"' || c == '\'')
                            .trim();
                        let item_lower = item.to_ascii_lowercase();
                        if item_lower.starts_with("verge:")
                            || item_lower.starts_with("verge ")
                            || item_lower.starts_with("verge-")
                        {
                            if let Some(dir) = PaintDirective::parse(item) {
                                tools.entry(slot as u8).or_insert(dir);
                            }
                        }
                    }
                    continue;
                }
            }

            if upper == "CHANGE_FILAMENT"
                || upper.starts_with("CHANGE_FILAMENT ")
                || upper == "CHANGE_FILAMENT_START"
                || upper == "CP TOOLCHANGE START"
            {
                in_tc_block = true;
                pending_block_directive = None;
            } else if upper == "CHANGE_FILAMENT_END"
                || upper == "CP TOOLCHANGE END"
                || upper == "CHANGE_FILAMENT_DONE"
            {
                in_tc_block = false;
                pending_block_directive = None;
            } else if let Some(dir) = parse_inline_verge_comment(body) {
                if let Some(t_idx) = last_tool {
                    tools.insert(t_idx, dir);
                } else if in_tc_block {
                    pending_block_directive = Some(dir);
                }
            }
        }
    }

    tools
}

fn is_layer_boundary_comment(c_upper: &str) -> bool {
    c_upper == "CHANGE_LAYER"
        || c_upper.starts_with("CHANGE_LAYER ")
        || c_upper == "LAYER_CHANGE"
        || c_upper.starts_with("LAYER_CHANGE ")
        || (c_upper.starts_with("LAYER:") && c_upper[6..].trim().parse::<isize>().is_ok())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TcBlockKind {
    CommentBlock,
    M620Block,
}

struct PreprocessResult {
    cleaned_gcode: String,
    directives: Vec<PaintDirective>,
    stripped_toolchanges: usize,
}

/// Pre-processes raw G-code before lifting:
/// - Strips virtual toolchanges (both bare `T<v>` and `M620..M621` / `; CHANGE_FILAMENT_START..END`).
/// - Strips redundant switch-backs to the already-active real physical tool.
/// - Preserves real physical toolchanges (e.g. Bambu AMS multicolor switches) verbatim.
/// - Injects clean `;FEATURE:<type>__vpaint_<idx>` markers so `lift_gcode` tags painted paths
///   with exact boundary flushing and zero changes to `src/lifter.rs`.
fn preprocess_painted_gcode(
    gcode: &str,
    virtual_tools: &BTreeMap<u8, PaintDirective>,
) -> PreprocessResult {
    // Stable index table for directives.
    let mut directives: Vec<PaintDirective> = Vec::new();
    let mut tool_to_dir_idx: BTreeMap<u8, usize> = BTreeMap::new();
    for (&tool, dir) in virtual_tools {
        let idx = if let Some(pos) = directives.iter().position(|d| d == dir) {
            pos
        } else {
            let p = directives.len();
            directives.push(dir.clone());
            p
        };
        tool_to_dir_idx.insert(tool, idx);
    }

    let mut out_lines: Vec<String> = Vec::with_capacity(gcode.lines().count() + 32);
    let mut stripped_toolchanges = 0usize;

    let mut current_real_tool: u8 = 0;
    let mut active_dir_idx: Option<usize> = None;
    let mut cur_type_label = String::from("Outer wall");

    // Buffered toolchange block when inside `M620..M621` or `; CHANGE_FILAMENT_START..END`.
    let mut tc_block: Option<(TcBlockKind, Vec<String>)> = None;

    let emit_feature_marker =
        |out: &mut Vec<String>, type_label: &str, dir_idx: Option<usize>, dirs: &[PaintDirective]| {
            if let Some(idx) = dir_idx {
                out.push(format!("; VERGE_PAINT:{}", dirs[idx].label()));
                out.push(format!(";FEATURE:{type_label}{PAINT_SUFFIX_PREFIX}{idx}"));
            } else {
                out.push(format!(";FEATURE:{type_label}"));
            }
        };

    let finalize_tc_block = |block_lines: Vec<String>,
                             out: &mut Vec<String>,
                             current_real_tool: &mut u8,
                             active_dir_idx: &mut Option<usize>,
                             stripped_toolchanges: &mut usize,
                             cur_type_label: &str| {
        // Determine target tool index inside the buffered block.
        let mut target_tool: Option<u8> = None;
        for line in &block_lines {
            let code = match line.find(';') {
                Some(p) => &line[..p],
                None => line.as_str(),
            }
            .trim();
            if code.is_empty() {
                continue;
            }
            let toks: Vec<&str> = code.split_whitespace().collect();
            if let Some(t) = parse_m620_tool(&toks) {
                target_tool = Some(t);
            } else if let Some(cmd) = toks.first() {
                if let Some(t) = parse_tool_cmd(&cmd.to_ascii_uppercase()) {
                    target_tool = Some(t);
                }
            }
        }

        if let Some(t_idx) = target_tool {
            if let Some(&dir_idx) = tool_to_dir_idx.get(&t_idx) {
                // Virtual tool: strip entire block and activate directive.
                *stripped_toolchanges += 1;
                *active_dir_idx = Some(dir_idx);
                emit_feature_marker(out, cur_type_label, *active_dir_idx, &directives);
                return;
            }

            if t_idx == *current_real_tool && active_dir_idx.is_some() {
                // Redundant switch-back to already-loaded real filament: strip entire block.
                *stripped_toolchanges += 1;
                *active_dir_idx = None;
                emit_feature_marker(out, cur_type_label, None, &directives);
                return;
            }

            // Real toolchange to a different real filament: preserve verbatim!
            *current_real_tool = t_idx;
            out.extend(block_lines);
            if active_dir_idx.is_some() {
                *active_dir_idx = None;
                emit_feature_marker(out, cur_type_label, None, &directives);
            }
            return;
        }

        // Unrecognized block without a tool index: preserve verbatim.
        out.extend(block_lines);
    };

    for raw_line in gcode.lines() {
        let (code_raw, comment_opt) = match raw_line.find(';') {
            Some(pos) => (&raw_line[..pos], Some(&raw_line[pos + 1..])),
            None => (raw_line, None),
        };
        let comment_upper = comment_opt.map(|c| c.trim().to_ascii_uppercase());
        let code_trimmed = code_raw.trim();
        let tokens: Vec<&str> = if code_trimmed.is_empty() {
            Vec::new()
        } else {
            code_trimmed.split_whitespace().collect()
        };
        let cmd_upper = tokens
            .first()
            .map(|t| t.to_ascii_uppercase())
            .unwrap_or_default();

        // Safety valve: flush an open toolchange block if a layer boundary arrives.
        if tc_block.is_some()
            && comment_upper
                .as_deref()
                .is_some_and(is_layer_boundary_comment)
        {
            if let Some((_, lines)) = tc_block.take() {
                finalize_tc_block(
                    lines,
                    &mut out_lines,
                    &mut current_real_tool,
                    &mut active_dir_idx,
                    &mut stripped_toolchanges,
                    &cur_type_label,
                );
            }
        }

        // If currently buffering a toolchange block, append and check for end marker.
        if let Some((kind, ref mut lines)) = tc_block {
            lines.push(raw_line.to_string());
            let ends = match kind {
                TcBlockKind::CommentBlock => comment_upper.as_deref().is_some_and(|cu| {
                    cu == "CHANGE_FILAMENT_END"
                        || cu == "CP TOOLCHANGE END"
                        || cu == "CHANGE_FILAMENT_DONE"
                }),
                TcBlockKind::M620Block => cmd_upper == "M621",
            };
            if ends {
                if let Some((_, finished)) = tc_block.take() {
                    finalize_tc_block(
                        finished,
                        &mut out_lines,
                        &mut current_real_tool,
                        &mut active_dir_idx,
                        &mut stripped_toolchanges,
                        &cur_type_label,
                    );
                }
            }
            continue;
        }

        // Detect start of a comment-wrapped or Bambu M620 toolchange block.
        let starts_comment_tc = comment_upper.as_deref().is_some_and(|cu| {
            cu == "CHANGE_FILAMENT"
                || cu.starts_with("CHANGE_FILAMENT ")
                || cu == "CHANGE_FILAMENT_START"
                || cu == "CP TOOLCHANGE START"
        });
        let starts_m620_tc = cmd_upper == "M620" && parse_m620_tool(&tokens).is_some();

        if starts_comment_tc {
            tc_block = Some((TcBlockKind::CommentBlock, vec![raw_line.to_string()]));
            continue;
        }
        if starts_m620_tc {
            tc_block = Some((TcBlockKind::M620Block, vec![raw_line.to_string()]));
            continue;
        }

        // Detect bare `T<n>` toolchange outside a block.
        if let Some(t_idx) = parse_tool_cmd(&cmd_upper) {
            if let Some(&dir_idx) = tool_to_dir_idx.get(&t_idx) {
                stripped_toolchanges += 1;
                active_dir_idx = Some(dir_idx);
                emit_feature_marker(&mut out_lines, &cur_type_label, active_dir_idx, &directives);
                continue;
            }
            if t_idx == current_real_tool && active_dir_idx.is_some() {
                stripped_toolchanges += 1;
                active_dir_idx = None;
                emit_feature_marker(&mut out_lines, &cur_type_label, None, &directives);
                continue;
            }
            // Real physical toolchange.
            current_real_tool = t_idx;
            out_lines.push(raw_line.to_string());
            if active_dir_idx.is_some() {
                active_dir_idx = None;
                emit_feature_marker(&mut out_lines, &cur_type_label, None, &directives);
            }
            continue;
        }

        // Track `;TYPE:` / `;FEATURE:` comments and preserve paint suffix while active.
        if tokens.is_empty() {
            if let Some(c_raw) = comment_opt {
                let c = c_raw.trim();
                let c_up = comment_upper.as_deref().unwrap_or("");
                if c_up.starts_with("TYPE:") {
                    let val = c[5..].trim();
                    if !val.is_empty() {
                        cur_type_label = val.to_string();
                    }
                    if let Some(idx) = active_dir_idx {
                        out_lines.push(format!(";TYPE:{cur_type_label}{PAINT_SUFFIX_PREFIX}{idx}"));
                        continue;
                    }
                } else if c_up.starts_with("FEATURE:") {
                    let val = c[8..].trim();
                    if !val.is_empty() {
                        cur_type_label = val.to_string();
                    }
                    if let Some(idx) = active_dir_idx {
                        out_lines
                            .push(format!(";FEATURE:{cur_type_label}{PAINT_SUFFIX_PREFIX}{idx}"));
                        continue;
                    }
                }
            }
        }

        out_lines.push(raw_line.to_string());
    }

    // Flush any unterminated toolchange block at EOF.
    if let Some((_, lines)) = tc_block.take() {
        finalize_tc_block(
            lines,
            &mut out_lines,
            &mut current_real_tool,
            &mut active_dir_idx,
            &mut stripped_toolchanges,
            &cur_type_label,
        );
    }

    PreprocessResult {
        cleaned_gcode: out_lines.join("\n"),
        directives,
        stripped_toolchanges,
    }
}

/// Strips `__vpaint_<idx>` from a `feature_id`, returning `Some(idx)` if present.
fn strip_paint_suffix(feature_id: &mut String) -> Option<usize> {
    let pos = feature_id.rfind(PAINT_SUFFIX_PREFIX)?;
    let num_str = &feature_id[pos + PAINT_SUFFIX_PREFIX.len()..];
    let idx = num_str.parse::<usize>().ok()?;
    feature_id.truncate(pos);
    if feature_id.is_empty() {
        feature_id.push_str("outer_wall");
    }
    Some(idx)
}

#[inline]
fn smoothstep(edge0: f64, edge1: f64, x: f64) -> f64 {
    if (edge1 - edge0).abs() <= 1e-12 {
        return if x >= edge1 { 1.0 } else { 0.0 };
    }
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Subdivides segments longer than `max_seg_len` so non-planar / variable-width textures are smooth.
fn subdivide_path(
    path: &ExtrudePath,
    max_seg_len: f64,
) -> (Vec<Vec3>, Vec<f64>, Vec<f64>, Vec<f64>) {
    let max_len = max_seg_len.max(0.2);
    let n_orig = path.points.len();
    if n_orig < 2 {
        return (path.points.clone(), Vec::new(), Vec::new(), Vec::new());
    }

    let mut pts: Vec<Vec3> = Vec::with_capacity(n_orig * 2);
    let mut widths: Vec<f64> = Vec::with_capacity(n_orig * 2);
    let mut heights: Vec<f64> = Vec::with_capacity(n_orig * 2);
    let mut speeds: Vec<f64> = Vec::with_capacity(n_orig * 2);

    pts.push(path.points[0]);
    for i in 0..(n_orig - 1) {
        let p0 = path.points[i];
        let p1 = path.points[i + 1];
        let seg_len = dist3(p0, p1);
        if seg_len <= 1e-7 {
            continue;
        }
        let w = path.recipe.line_width.at(i);
        let h = path.recipe.layer_height.at(i);
        let s = path.recipe.print_speed.at(i);
        let n_sub = ((seg_len / max_len).ceil() as usize).max(1);
        for k in 1..=n_sub {
            let t = k as f64 / n_sub as f64;
            let pt = if k == n_sub {
                p1
            } else {
                [
                    p0[0] + t * (p1[0] - p0[0]),
                    p0[1] + t * (p1[1] - p0[1]),
                    p0[2] + t * (p1[2] - p0[2]),
                ]
            };
            pts.push(pt);
            widths.push(w);
            heights.push(h);
            speeds.push(s);
        }
    }

    (pts, widths, heights, speeds)
}

/// Evaluates the deterministic 3D procedural texture field at `(x, y, z)`.
/// Returns `(dz_norm, dr_norm, width_factor)` where `dz_norm, dr_norm` are in `[-1, 1]`.
fn evaluate_texture_field(kind: TextureKind, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    match kind {
        TextureKind::Oak => {
            // Organic flowing wood-grain streamlines + subtle oval knot relief.
            let grain_coord =
                (x * 0.35 + y * 0.25) + 1.8 * (z * 0.18 + 0.4 * (x * 0.12).sin()).sin();
            let ring = (grain_coord * 2.2).sin();
            let fine = 0.35 * (grain_coord * 5.7 + z * 0.4).sin();
            let kx = ((x + 14.0).rem_euclid(28.0) - 14.0) / 5.0;
            let kz = ((z + 10.0).rem_euclid(20.0) - 10.0) / 3.2;
            let knot = (-0.5 * (kx * kx + kz * kz)).exp();
            let field = (0.65 * ring + fine + 0.55 * knot).clamp(-1.0, 1.0);
            (0.75 * field, 0.65 * field, 1.0 + 0.24 * field)
        }
        TextureKind::Knurl => {
            // Crisp diamond cross-hatch radial relief + matching width modulation.
            let pitch = 3.2;
            let a = ((x + y) / pitch + z / pitch) * TAU;
            let b = ((x - y) / pitch - z / pitch) * TAU;
            let diamond = (a.cos() * b.cos()).clamp(-1.0, 1.0);
            let crisp = diamond.signum() * diamond.abs().powf(0.75);
            (0.45 * crisp, crisp, 1.0 + 0.28 * crisp)
        }
        TextureKind::Scales => {
            // Staggered half-period scalloped arches (`sqrt(max(0, 1 - u^2))`) with raised crests
            // and smooth Z-envelope so row boundaries never step downward abruptly.
            let scale_w = 5.0;
            let scale_h = 3.6;
            let row = (z / scale_h).floor() as i64;
            let z_frac = (z / scale_h).rem_euclid(1.0);
            let stagger = if row.rem_euclid(2) == 1 {
                0.5 * scale_w
            } else {
                0.0
            };
            let u_local = (((x + y + stagger) / scale_w).rem_euclid(1.0) - 0.5) * 2.0;
            let arch = (1.0 - u_local * u_local).max(0.0).sqrt();
            let z_env = (PI * z_frac).sin();
            let field = (arch * z_env * 2.0 - 0.5).clamp(-1.0, 1.0);
            (0.80 * field, 0.85 * field, 1.0 + 0.25 * field)
        }
        TextureKind::Ripple => {
            // Smooth helical sinusoidal Z + radial + width wave.
            let phase = x * 0.45 + y * 0.45 + z * 0.85;
            let wave = phase.sin();
            (0.90 * wave, 0.75 * wave, 1.0 + 0.26 * wave)
        }
    }
}

/// Applies a physically-safe non-planar + variable-width procedural texture to a painted
/// `ExtrudePath`.
///
/// Only mutates visible exterior / top-surface paths (`Role::OuterWall`, `Role::Texture`,
/// `Role::Overhang`, or top-surface features), leaving inner walls and infill structurally
/// untouched. Returns `true` if the path was textured.
pub fn apply_texture_to_path(
    path: &mut ExtrudePath,
    kind: TextureKind,
    machine: &MachineProfile,
) -> bool {
    if path.points.len() < 2 {
        return false;
    }

    let feat_lower = path.provenance.feature_id.to_ascii_lowercase();
    let is_top_surface = feat_lower.contains("top_surface")
        || feat_lower.contains("top_solid")
        || feat_lower == "top";
    let eligible =
        matches!(path.role, Role::OuterWall | Role::Texture | Role::Overhang) || is_top_surface;
    if !eligible {
        return false;
    }

    let (mut pts, base_widths, base_heights, base_speeds) = subdivide_path(path, 0.9);
    if pts.len() < 2 || base_widths.len() != pts.len() - 1 {
        return false;
    }

    let n_pts = pts.len();
    let n_segs = n_pts - 1;

    // Cumulative arc length for open-path edge fading.
    let mut arc = vec![0.0_f64; n_pts];
    for i in 1..n_pts {
        arc[i] = arc[i - 1] + dist3(pts[i - 1], pts[i]);
    }
    let total_len = arc[n_pts - 1].max(1e-6);

    // 2D unit perpendicular normals at each vertex.
    let mut normals_xy = vec![[0.0_f64, 0.0_f64]; n_pts];
    for i in 0..n_pts {
        let (dx, dy) = if path.closed && n_pts >= 3 && (i == 0 || i == n_pts - 1) {
            let prev = pts[n_pts - 2];
            let next = pts[1];
            (next[0] - prev[0], next[1] - prev[1])
        } else if i == 0 {
            (pts[1][0] - pts[0][0], pts[1][1] - pts[0][1])
        } else if i == n_pts - 1 {
            (
                pts[n_pts - 1][0] - pts[n_pts - 2][0],
                pts[n_pts - 1][1] - pts[n_pts - 2][1],
            )
        } else {
            (pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1])
        };
        let len = dx.hypot(dy);
        if len > 1e-9 {
            normals_xy[i] = [-dy / len, dx / len];
        }
    }

    let nd = machine.nozzle_diameter.max(0.1);
    let w_min = (0.75 * nd).max(machine.extruder.min_line_width_ratio * nd);
    let w_max = (1.55 * nd).min(machine.extruder.max_line_width_ratio * nd);
    let h_min = (0.25 * nd).max(machine.extruder.min_layer_height_ratio * nd);
    let h_max = (0.72 * nd).min(machine.extruder.max_layer_height_ratio * nd);
    let min_aspect = machine.extruder.min_width_to_height_ratio + 0.05;

    let mean_lh = (base_heights.iter().sum::<f64>() / n_segs as f64).clamp(h_min, h_max);
    // Keep Z wave strictly below 0.45 * layer_height (and <= 0.14 mm) so adjacent layers and
    // travels never trigger nozzle-tip or travel collision errors.
    let amp_z = (0.45 * mean_lh).min(0.14);
    let amp_r = (0.20 * nd).min(0.09);

    let (xmin_b, xmax_b, ymin_b, ymax_b) = machine.bed_bounds_object();
    let x_lo = xmin_b + 0.5;
    let x_hi = (xmax_b - 0.5).max(x_lo);
    let y_lo = ymin_b + 0.5;
    let y_hi = (ymax_b - 0.5).max(y_lo);
    let z_hi = (machine.printable_height - 0.1).max(0.2);

    let mut applied_dz = vec![0.0_f64; n_pts];
    let mut vertex_wf = vec![1.0_f64; n_pts];

    for i in 0..n_pts {
        let p = pts[i];
        // Keep layer 0 (z <= 0.40 mm) completely flat for bed adhesion; ramp in over [0.40, 0.80].
        let z_fade = smoothstep(0.40, 0.80, p[2]);
        let edge_fade = if path.closed {
            1.0
        } else {
            let u = (arc[i] / total_len).clamp(0.0, 1.0);
            smoothstep(0.0, 0.15, u) * smoothstep(0.0, 0.15, 1.0 - u)
        };
        let fade = z_fade * edge_fade;

        let (dz_norm, dr_norm, w_factor) = evaluate_texture_field(kind, p[0], p[1], p[2]);
        let dz = fade * amp_z * dz_norm;
        let dr = if is_top_surface {
            0.0
        } else {
            fade * amp_r * dr_norm
        };

        pts[i] = [
            (p[0] + dr * normals_xy[i][0]).clamp(x_lo, x_hi),
            (p[1] + dr * normals_xy[i][1]).clamp(y_lo, y_hi),
            (p[2] + dz).clamp(0.05, z_hi),
        ];
        applied_dz[i] = dz;
        vertex_wf[i] = 1.0 + fade * (w_factor - 1.0);
    }

    if path.closed && n_pts >= 2 {
        pts[n_pts - 1] = pts[0];
        applied_dz[n_pts - 1] = applied_dz[0];
        vertex_wf[n_pts - 1] = vertex_wf[0];
    }

    // Compute volume-conserving per-segment width, layer height, and flow-capped speed.
    let mut seg_widths = Vec::with_capacity(n_segs);
    let mut seg_heights = Vec::with_capacity(n_segs);
    let mut seg_speeds = Vec::with_capacity(n_segs);
    let flow_ratio = path.recipe.flow_ratio.max(0.1);
    let max_q = if machine.max_volumetric_flow > 0.0 {
        0.85 * machine.max_volumetric_flow
    } else {
        f64::INFINITY
    };

    for k in 0..n_segs {
        let mid_dz = 0.5 * (applied_dz[k] + applied_dz[k + 1]);
        let mid_wf = 0.5 * (vertex_wf[k] + vertex_wf[k + 1]);

        let h_k = (base_heights[k] + 0.30 * mid_dz).clamp(h_min, h_max);
        let w_k = (base_widths[k] * mid_wf)
            .max(h_k * min_aspect)
            .clamp(w_min, w_max);

        let area = stadium_area_mm2(w_k, h_k) * flow_ratio;
        let v_flow = if area > 1e-9 && max_q.is_finite() {
            max_q / area
        } else {
            machine.max_velocity
        };
        let v_k = base_speeds[k]
            .min(v_flow)
            .min(machine.max_velocity)
            .max(machine.min_print_speed);

        seg_widths.push(w_k);
        seg_heights.push(h_k);
        seg_speeds.push(v_k);
    }

    // Smooth flow-slew limiter so adjacent segment flow changes never exceed machine slew limits.
    let max_slew = (0.55 * machine.extruder.max_flow_slew_rate).max(5.0);
    for _pass in 0..2 {
        for k in 1..n_segs {
            let len_k = dist3(pts[k], pts[k + 1]).max(0.05);
            let q_prev =
                stadium_area_mm2(seg_widths[k - 1], seg_heights[k - 1]) * flow_ratio * seg_speeds[k - 1];
            let area_k = stadium_area_mm2(seg_widths[k], seg_heights[k]) * flow_ratio;
            let q_k = area_k * seg_speeds[k];
            let dt = (len_k / seg_speeds[k].max(1.0)).max(1e-3);
            let dq_dt = (q_k - q_prev).abs() / dt;
            if dq_dt > max_slew && area_k > 1e-9 {
                let target_q = if q_k > q_prev {
                    q_prev + max_slew * dt
                } else {
                    (q_prev - max_slew * dt).max(area_k * machine.min_print_speed)
                };
                seg_speeds[k] = (target_q / area_k).clamp(machine.min_print_speed, seg_speeds[k]);
            }
        }
    }

    path.points = pts;
    path.recipe.line_width = SegmentValue::PerSegment(seg_widths);
    path.recipe.layer_height = SegmentValue::PerSegment(seg_heights);
    path.recipe.print_speed = SegmentValue::PerSegment(seg_speeds);
    path.arcs.clear();
    path.segment_flow_scale = None;
    if path.role == Role::OuterWall {
        path.role = Role::Texture;
    }

    true
}

fn is_layer_zero(path: &ExtrudePath) -> bool {
    if path.provenance.layer_index == Some(0) {
        return true;
    }
    if path.provenance.layer_index.is_none() && !path.points.is_empty() {
        let max_z = path
            .points
            .iter()
            .map(|p| p[2])
            .fold(f64::NEG_INFINITY, f64::max);
        return max_z <= 0.35;
    }
    false
}

fn clamp_seg_val(sv: &SegmentValue, scale: f64, lo: f64, hi: f64) -> SegmentValue {
    let hi = hi.max(lo);
    match sv {
        SegmentValue::Scalar(v) => SegmentValue::Scalar((v * scale).clamp(lo, hi)),
        SegmentValue::PerSegment(arr) => {
            SegmentValue::PerSegment(arr.iter().map(|v| (v * scale).clamp(lo, hi)).collect())
        }
    }
}

/// Applies a surgical defect fix preset (matching `src/patch.rs` `DefectKind` presets) to a
/// single painted `ExtrudePath`, clamping all parameters strictly to `machine` safety envelopes.
pub fn apply_fix_to_path(
    path: &mut ExtrudePath,
    defect: &str,
    machine: &MachineProfile,
) -> Result<String, String> {
    let kind = DefectKind::from_str(defect)?;
    let max_fan = machine.material.max_fan_speed_pct.clamp(0.0, 100.0);
    let l0_fan = machine.material.layer0_fan_speed_pct.clamp(0.0, max_fan);
    let max_accel = machine.max_accel.max(1.0);
    let min_accel = 100.0_f64.min(max_accel);
    let max_retract = machine.extruder.max_retract_distance.max(0.0);
    let t_lo = machine
        .extruder
        .min_nozzle_temp
        .min(machine.extruder.max_nozzle_temp);
    let t_hi = machine
        .extruder
        .min_nozzle_temp
        .max(machine.extruder.max_nozzle_temp);

    let set_fan = |path: &mut ExtrudePath, pct: f64| {
        if is_layer_zero(path) {
            path.recipe.fan_speed = pct.clamp(0.0, l0_fan);
        } else {
            path.recipe.fan_speed = pct.clamp(0.0, max_fan);
        }
    };

    match kind {
        DefectKind::Overhang => {
            path.recipe.print_speed = clamp_seg_val(
                &path.recipe.print_speed,
                0.5,
                machine.min_print_speed,
                machine.max_velocity,
            );
            set_fan(path, max_fan);
            path.recipe.fan_lead_time = machine.fan_spinup_time.max(0.8);
        }
        DefectKind::Stringing => {
            path.recipe.wipe_distance = 2.0;
            path.recipe.wipe_while_retracting = true;
            path.recipe.z_hop = 0.4;
            path.recipe.nozzle_temp = (path.recipe.nozzle_temp - 5.0).clamp(t_lo, t_hi);
            path.recipe.retract_distance = path
                .recipe
                .retract_distance
                .max(0.8_f64.min(max_retract))
                .min(max_retract);
        }
        DefectKind::Seam => {
            if path.closed && matches!(path.role, Role::OuterWall | Role::Texture) {
                path.recipe.scarf_seam_length = 10.0;
            }
            path.recipe.wipe_distance = 1.5;
            path.recipe.wipe_while_retracting = true;
        }
        DefectKind::Bridge => {
            path.recipe.print_speed = clamp_seg_val(
                &path.recipe.print_speed,
                0.65,
                machine.min_print_speed,
                machine.max_velocity,
            );
            set_fan(path, max_fan);
            path.recipe.fan_lead_time = machine.fan_spinup_time.max(1.0);
            path.recipe.flow_ratio = (path.recipe.flow_ratio * 0.92).clamp(0.5, 1.5);
        }
        DefectKind::Ringing => {
            path.recipe.print_speed = clamp_seg_val(
                &path.recipe.print_speed,
                0.6,
                machine.min_print_speed,
                machine.max_velocity,
            );
            let target_accel = (max_accel * 0.3)
                .clamp(min_accel, 2500.0_f64.max(min_accel))
                .min(max_accel);
            path.recipe.accel = Some(target_accel);
        }
        DefectKind::WeakLayer => {
            path.recipe.nozzle_temp = (path.recipe.nozzle_temp + 10.0).clamp(t_lo, t_hi);
            set_fan(path, (max_fan * 0.5).min(50.0));
            path.recipe.print_speed = clamp_seg_val(
                &path.recipe.print_speed,
                0.8,
                machine.min_print_speed,
                machine.max_velocity,
            );
        }
        DefectKind::UnderExtrusion => {
            path.recipe.flow_ratio = (path.recipe.flow_ratio * 1.08).clamp(0.5, 1.5);
            path.recipe.print_speed = clamp_seg_val(
                &path.recipe.print_speed,
                0.85,
                machine.min_print_speed,
                machine.max_velocity,
            );
        }
        DefectKind::OverExtrusion => {
            path.recipe.flow_ratio = (path.recipe.flow_ratio * 0.93).clamp(0.5, 1.5);
        }
    }

    Ok(kind.as_str().to_string())
}

/// Applies the `Airtight` functional contract + scarf seam sealing to a painted `ExtrudePath`.
fn apply_airtight_to_path(path: &mut ExtrudePath) {
    if !path
        .contracts
        .iter()
        .any(|c| matches!(c, FunctionalContract::Airtight))
    {
        path.contracts.push(FunctionalContract::Airtight);
    }
    if path.closed {
        path.recipe.scarf_seam_length = path.recipe.scarf_seam_length.max(10.0);
    }
    path.recipe.wipe_distance = path.recipe.wipe_distance.max(1.5);
    path.recipe.wipe_while_retracting = true;
    path.recipe.flow_ratio = path.recipe.flow_ratio.max(1.03).clamp(0.5, 1.5);
}

/// Detects virtual Verge paint filaments in raw OrcaSlicer / Bambu Studio G-code, strips
/// virtual toolchanges (preserving real multicolor switches), lifts to semantic IR, and
/// applies all painted textures, defect fixes, and airtight contracts.
pub fn lift_and_apply_painted(
    gcode: &str,
    machine_override: Option<MachineProfile>,
    material_override: Option<MaterialProfile>,
) -> Result<(Program, PaintReport), String> {
    let mut machine = match machine_override {
        Some(m) => m,
        None => infer_machine_from_gcode(gcode, None).0,
    };
    if let Some(mat) = material_override {
        machine = machine.with_material(mat);
    }

    let virtual_tools = detect_virtual_tools(gcode);
    if virtual_tools.is_empty() {
        let (program, _stats) = lift_gcode(gcode, machine);
        return Ok((program, PaintReport::default()));
    }

    let detected_tools: Vec<(u8, String)> = virtual_tools
        .iter()
        .map(|(&tool, dir)| (tool, dir.label()))
        .collect();

    let pre = preprocess_painted_gcode(gcode, &virtual_tools);
    let (mut program, _stats) = lift_gcode(&pre.cleaned_gcode, machine.clone());

    let mut painted_paths = 0usize;
    let mut applied_textures_set: BTreeSet<String> = BTreeSet::new();
    let mut applied_fixes_set: BTreeSet<String> = BTreeSet::new();
    let mut warnings: Vec<String> = Vec::new();

    for node in &mut program.nodes {
        match node {
            IRNode::Extrude(path) => {
                let Some(dir_idx) = strip_paint_suffix(&mut path.provenance.feature_id) else {
                    continue;
                };
                let Some(directive) = pre.directives.get(dir_idx) else {
                    continue;
                };
                path.provenance.source_tag = format!("verge_paint:{}", directive.label());

                match directive {
                    PaintDirective::Texture(kind) => {
                        if apply_texture_to_path(path, *kind, &machine) {
                            painted_paths += 1;
                            applied_textures_set.insert(kind.as_str().to_string());
                        }
                    }
                    PaintDirective::Fix(defect) => match apply_fix_to_path(path, defect, &machine) {
                        Ok(canonical) => {
                            painted_paths += 1;
                            applied_fixes_set.insert(canonical);
                        }
                        Err(err) => {
                            warnings.push(err);
                        }
                    },
                    PaintDirective::Airtight => {
                        apply_airtight_to_path(path);
                        painted_paths += 1;
                        applied_fixes_set.insert("airtight".to_string());
                    }
                }
            }
            IRNode::Travel(t) => {
                let _ = strip_paint_suffix(&mut t.provenance.feature_id);
            }
            IRNode::Pause(p) => {
                let _ = strip_paint_suffix(&mut p.provenance.feature_id);
            }
            IRNode::ToolChange(tc) => {
                let _ = strip_paint_suffix(&mut tc.provenance.feature_id);
            }
            IRNode::Macro(m) => {
                let _ = strip_paint_suffix(&mut m.provenance.feature_id);
            }
            IRNode::RawPassthrough { .. } => {}
        }
    }

    let report = PaintReport {
        detected_tools,
        stripped_toolchanges: pre.stripped_toolchanges,
        painted_paths,
        applied_textures: applied_textures_set.into_iter().collect(),
        applied_fixes: applied_fixes_set.into_iter().collect(),
        warnings,
    };

    Ok((program, report))
}

/// Which surface roles `--texture` / `apply_texture_to_program` targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TextureSurface {
    /// Both outer walls and top surfaces (default).
    All,
    /// Vertical / sloped outer walls only.
    Walls,
    /// Top surfaces / explicit texture paths only.
    Top,
}

impl TextureSurface {
    pub fn from_name(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "all" | "both" => Some(Self::All),
            "wall" | "walls" | "outer" | "outer_wall" => Some(Self::Walls),
            "top" | "tops" | "top_surface" | "skin" => Some(Self::Top),
            _ => None,
        }
    }
}

/// Compact spatial summary of a sliced plate for agent-friendly texture & patch targeting.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlateGeometrySummary {
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    pub center_xy: [f64; 2],
    pub z_range: [f64; 2],
    pub layer_count: usize,
    pub top_surface_z_levels: Vec<f64>,
    pub painted_tools: Vec<(u8, String)>,
}

/// Compute a compact 3D spatial summary of `program` (plus any OrcaSlicer painted tools in `gcode`).
pub fn summarize_plate_geometry(program: &Program, gcode: &str) -> PlateGeometrySummary {
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    let mut max_layer = 0usize;
    let mut has_any = false;
    let mut top_zs: BTreeSet<i64> = BTreeSet::new();

    for node in &program.nodes {
        if let IRNode::Extrude(path) = node {
            if path.points.is_empty() {
                continue;
            }
            has_any = true;
            if let Some(li) = path.provenance.layer_index {
                max_layer = max_layer.max(li + 1);
            }
            for pt in &path.points {
                for d in 0..3 {
                    if pt[d] < min_p[d] {
                        min_p[d] = pt[d];
                    }
                    if pt[d] > max_p[d] {
                        max_p[d] = pt[d];
                    }
                }
            }
            if matches!(path.role, Role::Texture)
                || path
                    .provenance
                    .feature_id
                    .to_ascii_lowercase()
                    .contains("top")
            {
                let z_avg = path.points.iter().map(|p| p[2]).sum::<f64>()
                    / (path.points.len() as f64);
                top_zs.insert((z_avg * 100.0).round() as i64);
            }
        }
    }

    if !has_any {
        min_p = [0.0; 3];
        max_p = [0.0; 3];
    }

    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let bounds_min = [r2(min_p[0]), r2(min_p[1]), r2(min_p[2])];
    let bounds_max = [r2(max_p[0]), r2(max_p[1]), r2(max_p[2])];
    let center_xy = [
        r2(0.5 * (min_p[0] + max_p[0])),
        r2(0.5 * (min_p[1] + max_p[1])),
    ];
    let z_range = [bounds_min[2], bounds_max[2]];
    let top_surface_z_levels: Vec<f64> = top_zs.into_iter().map(|z| z as f64 / 100.0).collect();
    let painted_tools: Vec<(u8, String)> = detect_virtual_tools(gcode)
        .into_iter()
        .map(|(t, d)| (t, d.label()))
        .collect();

    PlateGeometrySummary {
        bounds_min,
        bounds_max,
        center_xy,
        z_range,
        layer_count: max_layer,
        top_surface_z_levels,
        painted_tools,
    }
}

/// Parse a Z-band selector in either absolute mm (`"10..40"`) or relative percentages
/// (`"25%..75%"`) of `[z_min_part, z_max_part]`.
pub fn parse_z_band_spec(spec: &str, z_min_part: f64, z_max_part: f64) -> Result<(f64, f64), String> {
    let Some((lo_s, hi_s)) = spec.split_once("..") else {
        return Err(format!(
            "Invalid --z-band '{spec}': expected <min>..<max> (e.g. 10..40 or 25%..75%)"
        ));
    };
    let span = (z_max_part - z_min_part).max(0.0);
    let parse_bound = |s: &str| -> Result<f64, String> {
        let t = s.trim();
        if let Some(pct_s) = t.strip_suffix('%') {
            let pct: f64 = pct_s
                .trim()
                .parse()
                .map_err(|_| format!("Invalid percentage '{t}' in --z-band '{spec}'"))?;
            if !pct.is_finite() || !(0.0..=100.0).contains(&pct) {
                return Err(format!(
                    "Percentage '{t}' in --z-band must be within 0%..100%"
                ));
            }
            Ok(z_min_part + span * (pct / 100.0))
        } else {
            let mm: f64 = t
                .parse()
                .map_err(|_| format!("Invalid Z value '{t}' in --z-band '{spec}'"))?;
            if !mm.is_finite() {
                return Err(format!("Non-finite Z value '{t}' in --z-band"));
            }
            Ok(mm)
        }
    };
    let lo = parse_bound(lo_s)?;
    let hi = parse_bound(hi_s)?;
    if hi < lo {
        return Err(format!(
            "Invalid --z-band '{spec}': upper bound ({hi:.2}) < lower bound ({lo:.2})"
        ));
    }
    Ok((lo, hi))
}

/// Apply a built-in texture directly to an unpainted (or lifted) `Program`, optionally
/// restricted to `surface` (`All` / `Walls` / `Top`) and `z_band` (`(z_min, z_max)` mm).
///
/// Returns the number of paths modified.
pub fn apply_texture_to_program(
    program: &mut Program,
    kind: TextureKind,
    surface: TextureSurface,
    z_band: Option<(f64, f64)>,
) -> usize {
    let machine = program.machine.clone();
    let mut modified = 0usize;

    for node in &mut program.nodes {
        let IRNode::Extrude(path) = node else {
            continue;
        };
        let is_top = matches!(path.role, Role::Texture)
            || path
                .provenance
                .feature_id
                .to_ascii_lowercase()
                .contains("top");
        let role_matches = match surface {
            TextureSurface::All => matches!(path.role, Role::OuterWall) || is_top,
            TextureSurface::Walls => matches!(path.role, Role::OuterWall),
            TextureSurface::Top => is_top,
        };
        if !role_matches || path.points.is_empty() {
            continue;
        }
        if let Some((z_lo, z_hi)) = z_band {
            let z_avg =
                path.points.iter().map(|p| p[2]).sum::<f64>() / (path.points.len() as f64);
            if z_avg < z_lo - 1e-6 || z_avg > z_hi + 1e-6 {
                continue;
            }
        }
        if apply_texture_to_path(path, kind, &machine) {
            path.provenance.source_tag = format!("verge_texture:{}", kind.as_str());
            modified += 1;
        }
    }

    modified
}
