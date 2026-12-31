//! Surgical "Point-to-Patch" localized print defect repair on semantic Toolpath IR.
//!
//! Enables makers and AI agents to fix localized defects (overhang curling, stringing,
//! Z-seam visibility, bridge sag, ringing/ghosting, weak layer adhesion, under/over-extrusion)
//! inside a 3D region without modifying the rest of the print.

use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt;
use std::str::FromStr;

use crate::compiler::CompileOptions;
use crate::geometry::compute_wipe_points;
use crate::ir::{ExtrudePath, IRNode, Program, Role, SegmentValue, TravelMove, Vec3, dist3, dist_xy};
use crate::machine::MachineProfile;

/// Spatial or semantic selector identifying which IR nodes a patch should target.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum RegionSelector {
    /// Matches any `ExtrudePath` or `TravelMove` whose 3D polyline comes within `radius_mm`
    /// of `xyz`, using exact 3D point-to-segment distance.
    AtPoint { xyz: Vec3, radius_mm: f64 },
    /// Matches any `ExtrudePath` or `TravelMove` with any point or segment intersecting `[z_min, z_max]`.
    ZBand { z_min: f64, z_max: f64 },
    /// Matches any `ExtrudePath` or `TravelMove` with any point inside the 3D AABB `[min, max]`.
    Box3D { min: Vec3, max: Vec3 },
    /// Matches nodes whose `provenance.feature_id` equals this string (case-insensitive).
    FeatureId(String),
    /// Matches nodes with the given semantic `Role`.
    Role(Role),
}

/// High-level print defect presets with physically grounded, machine-safe remediation recipes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DefectKind {
    Overhang,
    Stringing,
    Seam,
    Bridge,
    Ringing,
    WeakLayer,
    UnderExtrusion,
    OverExtrusion,
}

impl DefectKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            DefectKind::Overhang => "overhang",
            DefectKind::Stringing => "stringing",
            DefectKind::Seam => "seam",
            DefectKind::Bridge => "bridge",
            DefectKind::Ringing => "ringing",
            DefectKind::WeakLayer => "weak_layer",
            DefectKind::UnderExtrusion => "under_extrusion",
            DefectKind::OverExtrusion => "over_extrusion",
        }
    }
}

impl fmt::Display for DefectKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl FromStr for DefectKind {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let normalized = s.trim().to_ascii_lowercase().replace('-', "_");
        match normalized.as_str() {
            "overhang" | "overhang_curl" | "curling" => Ok(DefectKind::Overhang),
            "stringing" | "oozing" | "ooze" | "wisps" => Ok(DefectKind::Stringing),
            "seam" | "z_seam" | "zseam" | "scarf" => Ok(DefectKind::Seam),
            "bridge" | "bridge_sag" | "bridging" => Ok(DefectKind::Bridge),
            "ringing" | "ghosting" | "echo" | "vfa" => Ok(DefectKind::Ringing),
            "weak_layer" | "delamination" | "layer_adhesion" | "weak" => Ok(DefectKind::WeakLayer),
            "under_extrusion" | "underextrusion" | "gaps" => Ok(DefectKind::UnderExtrusion),
            "over_extrusion" | "overextrusion" | "blobs" | "bulging" => {
                Ok(DefectKind::OverExtrusion)
            }
            other => Err(format!(
                "Unknown defect kind '{other}'. Expected one of: overhang, stringing, seam, bridge, ringing, weak-layer, under-extrusion, over-extrusion"
            )),
        }
    }
}

/// Specification of a localized process patch: an optional high-level defect preset
/// plus optional explicit parameter overrides applied on top of (or instead of) the preset.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PatchSpec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fix: Option<DefectKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_scale: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fan_speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fan_lead_time: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flow_scale: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wipe_distance: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scarf_seam_length: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_hop: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accel: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nozzle_temp_delta: Option<f64>,
}

impl PatchSpec {
    pub fn for_defect(kind: DefectKind) -> Self {
        Self {
            fix: Some(kind),
            ..Self::default()
        }
    }

    pub fn with_fix(mut self, kind: DefectKind) -> Self {
        self.fix = Some(kind);
        self
    }

    pub fn with_speed_scale(mut self, factor: f64) -> Self {
        self.speed_scale = Some(factor);
        self
    }

    pub fn with_fan_speed(mut self, pct: f64) -> Self {
        self.fan_speed = Some(pct);
        self
    }

    pub fn with_fan_lead_time(mut self, seconds: f64) -> Self {
        self.fan_lead_time = Some(seconds);
        self
    }

    pub fn with_flow_scale(mut self, factor: f64) -> Self {
        self.flow_scale = Some(factor);
        self
    }

    pub fn with_wipe_distance(mut self, mm: f64) -> Self {
        self.wipe_distance = Some(mm);
        self
    }

    pub fn with_scarf_seam_length(mut self, mm: f64) -> Self {
        self.scarf_seam_length = Some(mm);
        self
    }

    pub fn with_z_hop(mut self, mm: f64) -> Self {
        self.z_hop = Some(mm);
        self
    }

    pub fn with_accel(mut self, accel_mm_s2: f64) -> Self {
        self.accel = Some(accel_mm_s2);
        self
    }

    pub fn with_nozzle_temp_delta(mut self, delta_c: f64) -> Self {
        self.nozzle_temp_delta = Some(delta_c);
        self
    }

    /// Returns `true` when neither `fix` nor any explicit parameter override is set.
    pub fn is_empty(&self) -> bool {
        self.fix.is_none()
            && self.speed_scale.is_none()
            && self.fan_speed.is_none()
            && self.fan_lead_time.is_none()
            && self.flow_scale.is_none()
            && self.wipe_distance.is_none()
            && self.scarf_seam_length.is_none()
            && self.z_hop.is_none()
            && self.accel.is_none()
            && self.nozzle_temp_delta.is_none()
    }
}

/// Summary of what a surgical patch matched and modified.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PatchReport {
    pub matched_nodes: usize,
    pub matched_extrude_nodes: usize,
    pub matched_travel_nodes: usize,
    pub matched_features: Vec<String>,
    pub z_range_affected: Option<[f64; 2]>,
    pub actions_applied: Vec<String>,
}

/// Exact 3D Euclidean distance from point `p` to line segment `ab`.
#[inline]
pub fn point_to_segment_dist3(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let len_sq = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
    if len_sq <= 1e-18 {
        return dist3(p, a);
    }
    let t = ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len_sq).clamp(0.0, 1.0);
    let proj = [a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]];
    dist3(p, proj)
}

fn segment_intersects_aabb(a: Vec3, b: Vec3, lo: Vec3, hi: Vec3) -> bool {
    let mut t_min = 0.0_f64;
    let mut t_max = 1.0_f64;
    for axis in 0..3 {
        let d = b[axis] - a[axis];
        if d.abs() <= 1e-12 {
            if a[axis] < lo[axis] || a[axis] > hi[axis] {
                return false;
            }
        } else {
            let inv_d = 1.0 / d;
            let mut t0 = (lo[axis] - a[axis]) * inv_d;
            let mut t1 = (hi[axis] - a[axis]) * inv_d;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            t_min = t_min.max(t0);
            t_max = t_max.min(t1);
            if t_min > t_max {
                return false;
            }
        }
    }
    true
}

fn polyline_matches_selector(points: &[Vec3], selector: &RegionSelector) -> bool {
    if points.is_empty() {
        return false;
    }
    match selector {
        RegionSelector::AtPoint { xyz, radius_mm } => {
            if !xyz.iter().all(|v| v.is_finite()) || !radius_mm.is_finite() || *radius_mm < 0.0 {
                return false;
            }
            let r = *radius_mm;
            if points.len() == 1 {
                return dist3(*xyz, points[0]) <= r + 1e-9;
            }
            points
                .windows(2)
                .any(|w| point_to_segment_dist3(*xyz, w[0], w[1]) <= r + 1e-9)
        }
        RegionSelector::ZBand { z_min, z_max } => {
            if !z_min.is_finite() || !z_max.is_finite() {
                return false;
            }
            let lo = z_min.min(*z_max) - 1e-6;
            let hi = z_min.max(*z_max) + 1e-6;
            if points.iter().any(|p| p[2] >= lo && p[2] <= hi) {
                return true;
            }
            points.windows(2).any(|w| {
                let seg_lo = w[0][2].min(w[1][2]);
                let seg_hi = w[0][2].max(w[1][2]);
                seg_lo <= hi && seg_hi >= lo
            })
        }
        RegionSelector::Box3D { min, max } => {
            if !min.iter().all(|v| v.is_finite()) || !max.iter().all(|v| v.is_finite()) {
                return false;
            }
            let lo = [
                min[0].min(max[0]) - 1e-6,
                min[1].min(max[1]) - 1e-6,
                min[2].min(max[2]) - 1e-6,
            ];
            let hi = [
                min[0].max(max[0]) + 1e-6,
                min[1].max(max[1]) + 1e-6,
                min[2].max(max[2]) + 1e-6,
            ];
            if points.iter().any(|p| {
                p[0] >= lo[0]
                    && p[0] <= hi[0]
                    && p[1] >= lo[1]
                    && p[1] <= hi[1]
                    && p[2] >= lo[2]
                    && p[2] <= hi[2]
            }) {
                return true;
            }
            points
                .windows(2)
                .any(|w| segment_intersects_aabb(w[0], w[1], lo, hi))
        }
        RegionSelector::FeatureId(_) | RegionSelector::Role(_) => false,
    }
}

fn node_matches_selector(node: &IRNode, selector: &RegionSelector) -> bool {
    match selector {
        RegionSelector::FeatureId(target) => {
            matches!(node, IRNode::Extrude(_) | IRNode::Travel(_))
                && node.provenance().feature_id.eq_ignore_ascii_case(target)
        }
        RegionSelector::Role(target_role) => {
            matches!(node, IRNode::Extrude(_) | IRNode::Travel(_)) && node.role() == *target_role
        }
        RegionSelector::AtPoint { .. }
        | RegionSelector::ZBand { .. }
        | RegionSelector::Box3D { .. } => match node {
            IRNode::Extrude(p) => polyline_matches_selector(&p.points, selector),
            IRNode::Travel(t) => polyline_matches_selector(&t.points, selector),
            _ => false,
        },
    }
}

/// Resolved concrete actions computed from `PatchSpec` + `MachineProfile` safety envelopes.
#[derive(Debug, Clone, Default)]
struct ResolvedPatch {
    speed_scale: Option<f64>,
    fan_speed: Option<f64>,
    fan_lead_time: Option<f64>,
    flow_scale: Option<f64>,
    wipe_distance: Option<f64>,
    scarf_seam_length: Option<f64>,
    z_hop: Option<f64>,
    accel: Option<f64>,
    nozzle_temp_delta: Option<f64>,
    min_retract_distance: Option<f64>,
    patch_adjacent_travels: bool,
}

fn resolve_patch(spec: &PatchSpec, machine: &MachineProfile) -> ResolvedPatch {
    let mut r = ResolvedPatch::default();
    let max_fan = machine.material.max_fan_speed_pct.clamp(0.0, 100.0);
    let max_accel = machine.max_accel.max(1.0);
    let min_accel = 100.0_f64.min(max_accel);
    let max_retract = machine.extruder.max_retract_distance.max(0.0);

    if let Some(fix) = spec.fix {
        match fix {
            DefectKind::Overhang => {
                r.speed_scale = Some(0.5);
                r.fan_speed = Some(max_fan);
                r.fan_lead_time = Some(machine.fan_spinup_time.max(0.8));
            }
            DefectKind::Stringing => {
                r.wipe_distance = Some(2.0);
                r.z_hop = Some(0.4);
                r.nozzle_temp_delta = Some(-5.0);
                r.min_retract_distance = Some(0.8_f64.min(max_retract));
                r.patch_adjacent_travels = true;
            }
            DefectKind::Seam => {
                r.scarf_seam_length = Some(10.0);
                r.wipe_distance = Some(1.5);
                r.patch_adjacent_travels = true;
            }
            DefectKind::Bridge => {
                r.speed_scale = Some(0.65);
                r.fan_speed = Some(max_fan);
                r.fan_lead_time = Some(machine.fan_spinup_time.max(1.0));
                r.flow_scale = Some(0.92);
            }
            DefectKind::Ringing => {
                r.speed_scale = Some(0.6);
                let target_accel = (max_accel * 0.3)
                    .clamp(min_accel, 2500.0_f64.max(min_accel))
                    .min(max_accel);
                r.accel = Some(target_accel);
            }
            DefectKind::WeakLayer => {
                r.nozzle_temp_delta = Some(10.0);
                r.fan_speed = Some((max_fan * 0.5).min(50.0));
                r.speed_scale = Some(0.8);
            }
            DefectKind::UnderExtrusion => {
                r.flow_scale = Some(1.08);
                r.speed_scale = Some(0.85);
            }
            DefectKind::OverExtrusion => {
                r.flow_scale = Some(0.93);
            }
        }
    }

    // Layer explicit overrides on top of preset.
    if let Some(v) = spec.speed_scale {
        if v.is_finite() && v > 0.0 {
            r.speed_scale = Some(v);
        }
    }
    if let Some(v) = spec.fan_speed {
        if v.is_finite() {
            r.fan_speed = Some(v.clamp(0.0, max_fan));
        }
    }
    if let Some(v) = spec.fan_lead_time {
        if v.is_finite() {
            r.fan_lead_time = Some(v.max(0.0));
        }
    }
    if let Some(v) = spec.flow_scale {
        if v.is_finite() && v > 0.0 {
            r.flow_scale = Some(v);
        }
    }
    if let Some(v) = spec.wipe_distance {
        if v.is_finite() {
            let clamped = v.clamp(0.0, 10.0);
            r.wipe_distance = Some(clamped);
            if clamped > 0.0 {
                r.patch_adjacent_travels = true;
            }
        }
    }
    if let Some(v) = spec.scarf_seam_length {
        if v.is_finite() {
            r.scarf_seam_length = Some(v.clamp(0.0, 50.0));
        }
    }
    if let Some(v) = spec.z_hop {
        if v.is_finite() {
            let clamped = v.clamp(0.0, 5.0);
            r.z_hop = Some(clamped);
            if clamped > 0.0 {
                r.patch_adjacent_travels = true;
            }
        }
    }
    if let Some(v) = spec.accel {
        if v.is_finite() && v > 0.0 {
            r.accel = Some(v.clamp(min_accel, max_accel));
        }
    }
    if let Some(v) = spec.nozzle_temp_delta {
        if v.is_finite() {
            r.nozzle_temp_delta = Some(v);
        }
    }

    r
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

fn clamp_segment_value(sv: &SegmentValue, scale: f64, min_val: f64, max_val: f64) -> SegmentValue {
    let hi = max_val.max(min_val);
    match sv {
        SegmentValue::Scalar(v) => SegmentValue::Scalar((v * scale).clamp(min_val, hi)),
        SegmentValue::PerSegment(arr) => {
            SegmentValue::PerSegment(arr.iter().map(|v| (v * scale).clamp(min_val, hi)).collect())
        }
    }
}

/// Applies a 45° sloped Z-hop lift to a travel's waypoints if not already Z-hopped.
fn apply_sloped_z_hop_to_travel(travel: &mut TravelMove, z_hop: f64, machine: &MachineProfile) {
    if travel.points.len() < 2 || z_hop <= 1e-6 {
        return;
    }
    let start = travel.points[0];
    let end = *travel.points.last().unwrap();
    let base_max_z = start[2].max(end[2]);

    // Skip if travel already lifts significantly above start/end Z.
    if travel.points.len() >= 3
        && travel.points[1..travel.points.len() - 1]
            .iter()
            .any(|p| p[2] > base_max_z + 0.05)
    {
        return;
    }

    let hop_z = (base_max_z + z_hop).min(machine.printable_height);
    if hop_z <= base_max_z + 1e-6 {
        return;
    }

    let next = travel.points[1];
    let dx = next[0] - start[0];
    let dy = next[1] - start[1];
    let seg_xy = (dx * dx + dy * dy).sqrt();
    let (xmin_b, xmax_b, ymin_b, ymax_b) = machine.bed_bounds_object();

    let lift_pt = if seg_xy > 2.0 * z_hop {
        let rx = start[0] + z_hop * (dx / seg_xy);
        let ry = start[1] + z_hop * (dy / seg_xy);
        if rx >= xmin_b && rx <= xmax_b && ry >= ymin_b && ry <= ymax_b {
            [rx, ry, hop_z]
        } else {
            [start[0], start[1], hop_z]
        }
    } else {
        [start[0], start[1], hop_z]
    };

    let mut lifted = Vec::with_capacity(travel.points.len() + 2);
    lifted.push(start);
    lifted.push(lift_pt);
    for &p in &travel.points[1..travel.points.len() - 1] {
        lifted.push([p[0], p[1], hop_z]);
    }
    lifted.push([end[0], end[1], hop_z]);
    lifted.push(end);

    let mut deduped: Vec<Vec3> = Vec::with_capacity(lifted.len());
    for p in lifted {
        if deduped.last().map_or(true, |&prev| dist3(prev, p) > 1e-6) {
            deduped.push(p);
        }
    }
    travel.points = deduped;
}

fn patch_travel_node(
    travel: &mut TravelMove,
    prev_extrude: Option<&ExtrudePath>,
    resolved: &ResolvedPatch,
    machine: &MachineProfile,
) -> bool {
    if travel.points.len() < 2 {
        return false;
    }
    let xy_dist = dist_xy(travel.points[0], *travel.points.last().unwrap());
    let mut changed = false;

    if xy_dist > 1.0 {
        if let Some(min_retract) = resolved.min_retract_distance {
            if min_retract > 0.0 {
                travel.retract = true;
                travel.retract_distance = travel
                    .retract_distance
                    .max(min_retract)
                    .min(machine.extruder.max_retract_distance);
                changed = true;
            }
        }

        if let Some(wipe_dist) = resolved.wipe_distance {
            if wipe_dist > 0.0 && travel.wipe_points.is_none() {
                if let Some(prev) = prev_extrude {
                    if let Some(wp) = compute_wipe_points(prev, wipe_dist) {
                        if let Some(&wipe_end) = wp.last() {
                            travel.points[0] = wipe_end;
                        }
                        travel.wipe_points = Some(wp);
                        travel.wipe_while_retracting = true;
                        if travel.retract_distance <= 0.0 {
                            travel.retract_distance =
                                0.8_f64.min(machine.extruder.max_retract_distance);
                        }
                        travel.retract = travel.retract_distance > 0.0;
                        changed = true;
                    }
                }
            }
        }

        if let Some(z_hop) = resolved.z_hop {
            if z_hop > 0.0 {
                let before_len = travel.points.len();
                apply_sloped_z_hop_to_travel(travel, z_hop, machine);
                if travel.points.len() != before_len {
                    changed = true;
                }
            }
        }
    }

    changed
}

fn update_z_range(z_range: &mut Option<[f64; 2]>, points: &[Vec3]) {
    for p in points {
        match z_range {
            Some([lo, hi]) => {
                if p[2] < *lo {
                    *lo = p[2];
                }
                if p[2] > *hi {
                    *hi = p[2];
                }
            }
            None => *z_range = Some([p[2], p[2]]),
        }
    }
}

/// Applies a surgical process patch to all IR nodes matching `selector`, leaving
/// all unmatched regions of `program` completely untouched.
///
/// Preserves `preamble_raw`, `epilogue_raw`, `machine`, `keepout_zones`, and `metadata`.
/// Clamps all modified parameters to `program.machine` safety envelopes.
pub fn patch_program(
    program: &Program,
    selector: &RegionSelector,
    spec: &PatchSpec,
) -> (Program, PatchReport) {
    let mut patched = program.clone();
    let machine = program.machine.clone();
    let resolved = resolve_patch(spec, &machine);

    let mut matched_extrude_nodes = 0usize;
    let mut matched_travel_nodes = 0usize;
    let mut matched_features_set: BTreeSet<String> = BTreeSet::new();
    let mut z_range_affected: Option<[f64; 2]> = None;

    // Track whether any matched node actually received each category of modification
    // so `actions_applied` reflects what was genuinely applied.
    let mut did_speed = false;
    let mut did_fan = false;
    let mut did_fan_lead = false;
    let mut did_flow = false;
    let mut did_wipe = false;
    let mut did_scarf = false;
    let mut did_z_hop = false;
    let mut did_accel = false;
    let mut did_temp = false;
    let mut did_retract = false;

    let mut prev_extrude: Option<ExtrudePath> = None;
    let mut prev_extrude_matched = false;

    for node in &mut patched.nodes {
        let is_match = node_matches_selector(node, selector);

        match node {
            IRNode::Extrude(path) => {
                if is_match {
                    matched_extrude_nodes += 1;
                    matched_features_set.insert(path.provenance.feature_id.clone());
                    update_z_range(&mut z_range_affected, &path.points);

                    if let Some(scale) = resolved.speed_scale {
                        path.recipe.print_speed = clamp_segment_value(
                            &path.recipe.print_speed,
                            scale,
                            machine.min_print_speed,
                            machine.max_velocity,
                        );
                        did_speed = true;
                    }

                    if let Some(fan) = resolved.fan_speed {
                        let max_fan = machine.material.max_fan_speed_pct.clamp(0.0, 100.0);
                        let target_fan = if is_layer_zero(path) {
                            let l0_max = machine.material.layer0_fan_speed_pct.clamp(0.0, max_fan);
                            fan.clamp(0.0, l0_max)
                        } else {
                            fan.clamp(0.0, max_fan)
                        };
                        path.recipe.fan_speed = target_fan;
                        did_fan = true;
                    }

                    if let Some(lead) = resolved.fan_lead_time {
                        path.recipe.fan_lead_time = lead.max(0.0);
                        did_fan_lead = true;
                    }

                    if let Some(flow_scale) = resolved.flow_scale {
                        path.recipe.flow_ratio =
                            (path.recipe.flow_ratio * flow_scale).clamp(0.5, 1.5);
                        did_flow = true;
                    }

                    if let Some(wipe) = resolved.wipe_distance {
                        path.recipe.wipe_distance = wipe.clamp(0.0, 10.0);
                        if wipe > 0.0 {
                            path.recipe.wipe_while_retracting = true;
                        }
                        did_wipe = true;
                    }

                    if let Some(scarf) = resolved.scarf_seam_length {
                        if path.closed && matches!(path.role, Role::OuterWall | Role::Texture) {
                            path.recipe.scarf_seam_length = scarf.clamp(0.0, 50.0);
                            did_scarf = true;
                        }
                    }

                    if let Some(z_hop) = resolved.z_hop {
                        path.recipe.z_hop = z_hop.clamp(0.0, 5.0);
                        did_z_hop = true;
                    }

                    if let Some(accel) = resolved.accel {
                        let max_a = machine.max_accel.max(1.0);
                        let min_a = 100.0_f64.min(max_a);
                        path.recipe.accel = Some(accel.clamp(min_a, max_a));
                        did_accel = true;
                    }

                    if let Some(delta_c) = resolved.nozzle_temp_delta {
                        let t_lo = machine
                            .extruder
                            .min_nozzle_temp
                            .min(machine.extruder.max_nozzle_temp);
                        let t_hi = machine
                            .extruder
                            .min_nozzle_temp
                            .max(machine.extruder.max_nozzle_temp);
                        path.recipe.nozzle_temp =
                            (path.recipe.nozzle_temp + delta_c).clamp(t_lo, t_hi);
                        did_temp = true;
                    }

                    if let Some(min_retract) = resolved.min_retract_distance {
                        path.recipe.retract_distance = path
                            .recipe
                            .retract_distance
                            .max(min_retract)
                            .min(machine.extruder.max_retract_distance);
                        did_retract = true;
                    }

                    if path.provenance.source_tag == "lifted_gcode" {
                        path.provenance.source_tag = "verge_patch".to_string();
                    }
                }

                prev_extrude = Some(path.clone());
                prev_extrude_matched = is_match;
            }
            IRNode::Travel(travel) => {
                let apply_to_travel = is_match
                    || (resolved.patch_adjacent_travels && prev_extrude_matched);
                if apply_to_travel {
                    let changed = patch_travel_node(
                        travel,
                        prev_extrude.as_ref(),
                        &resolved,
                        &machine,
                    );
                    if is_match || changed {
                        matched_travel_nodes += 1;
                        matched_features_set.insert(travel.provenance.feature_id.clone());
                        update_z_range(&mut z_range_affected, &travel.points);
                        if changed {
                            if resolved.wipe_distance.map_or(false, |v| v > 0.0) {
                                did_wipe = true;
                            }
                            if resolved.z_hop.map_or(false, |v| v > 0.0) {
                                did_z_hop = true;
                            }
                            if resolved.min_retract_distance.map_or(false, |v| v > 0.0) {
                                did_retract = true;
                            }
                        }
                    }
                }
                prev_extrude_matched = false;
            }
            _ => {
                prev_extrude_matched = false;
            }
        }
    }

    let matched_nodes = matched_extrude_nodes + matched_travel_nodes;
    let mut actions_applied = Vec::new();
    if matched_nodes > 0 {
        if let Some(fix) = spec.fix {
            actions_applied.push(format!("fix={}", fix));
        }
    }
    if did_speed {
        if let Some(scale) = resolved.speed_scale {
            actions_applied.push(format!("speed x{scale:.2}"));
        }
    }
    if did_fan {
        if let Some(fan) = resolved.fan_speed {
            actions_applied.push(format!("fan {fan:.0}%"));
        }
    }
    if did_fan_lead {
        if let Some(lead) = resolved.fan_lead_time {
            actions_applied.push(format!("fan_lead {lead:.2}s"));
        }
    }
    if did_flow {
        if let Some(flow) = resolved.flow_scale {
            actions_applied.push(format!("flow x{flow:.2}"));
        }
    }
    if did_wipe {
        if let Some(wipe) = resolved.wipe_distance {
            actions_applied.push(format!("wipe {wipe:.1}mm"));
        }
    }
    if did_scarf {
        if let Some(scarf) = resolved.scarf_seam_length {
            actions_applied.push(format!("scarf_seam {scarf:.1}mm"));
        }
    }
    if did_z_hop {
        if let Some(z_hop) = resolved.z_hop {
            actions_applied.push(format!("z_hop {z_hop:.2}mm"));
        }
    }
    if did_accel {
        if let Some(accel) = resolved.accel {
            actions_applied.push(format!("accel {accel:.0}mm/s^2"));
        }
    }
    if did_temp {
        if let Some(delta_c) = resolved.nozzle_temp_delta {
            actions_applied.push(format!("nozzle_temp {delta_c:+.0}C"));
        }
    }
    if did_retract {
        if let Some(r) = resolved.min_retract_distance {
            actions_applied.push(format!("min_retract {r:.2}mm"));
        }
    }

    let report = PatchReport {
        matched_nodes,
        matched_extrude_nodes,
        matched_travel_nodes,
        matched_features: matched_features_set.into_iter().collect(),
        z_range_affected,
        actions_applied,
    };

    (patched, report)
}

/// Returns conservative `CompileOptions` tailored to `spec` so untouched regions of a
/// lifted slicer file remain intact (`enable_island_ordering = false`,
/// `enable_cooling_pass = false`, `enable_combing = false`, `enable_safc = false`).
pub fn recommended_compile_options(spec: &PatchSpec) -> CompileOptions {
    let enable_scarf_seam = matches!(spec.fix, Some(DefectKind::Seam))
        || spec.scarf_seam_length.map_or(false, |v| v > 0.0);
    let enable_fan_lookahead = matches!(spec.fix, Some(DefectKind::Overhang | DefectKind::Bridge))
        || spec.fan_lead_time.map_or(false, |v| v > 0.0);
    let enable_wipe = matches!(spec.fix, Some(DefectKind::Stringing | DefectKind::Seam))
        || spec.wipe_distance.map_or(false, |v| v > 0.0);

    #[allow(clippy::needless_update)]
    CompileOptions {
        enable_island_ordering: false,
        enable_cooling_pass: false,
        enable_fan_lookahead,
        enable_combing: false,
        enable_wipe,
        enable_scarf_seam,
        enable_safc: false,
        ..CompileOptions::default()
    }
}
