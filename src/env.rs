//! Gym-style verification, defect attribution, smooth reward shaping, and native hillclimbing environment.

use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

use crate::compiler::{CompileOptions, CompiledProgram, compile_program};
use crate::ir::{IRNode, Program, StressField, TargetGeometry, Vec3};
use crate::verifier::{VerificationReport, verify_program_with_stress};

pub fn default_weights() -> HashMap<String, f64> {
    HashMap::from([
        ("safety".into(), 0.22),
        ("printability".into(), 0.20),
        ("travel_efficiency".into(), 0.12),
        ("stringing".into(), 0.10),
        ("thermal".into(), 0.10),
        ("stress_alignment".into(), 0.08),
        ("geometry_fidelity".into(), 0.10),
        ("process_compliance".into(), 0.08),
    ])
}

/// Reward specification and hard process constraints for a PathCraft task.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TaskSpec {
    pub name: String,
    pub description: String,
    pub weights: HashMap<String, f64>,
    pub require_zero_travels: bool,
    pub require_keepout_clean: bool,
    pub require_pause: bool,
    pub target_geometry: Option<TargetGeometry>,
    #[serde(default)]
    pub stress_field: Option<StressField>,
}

impl Default for TaskSpec {
    fn default() -> Self {
        Self {
            name: "default".into(),
            description: String::new(),
            weights: default_weights(),
            require_zero_travels: false,
            require_keepout_clean: true,
            require_pause: false,
            target_geometry: None,
            stress_field: None,
        }
    }
}

impl TaskSpec {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }
}

/// A physical print defect observed at a 3D coordinate on the part.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DefectReport {
    pub location_xyz: Vec3,
    pub defect_type: String,
    pub description: String,
}

/// Structured attribution mapping a physical defect back to IR nodes, G-code lines, and knobs.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DefectAttribution {
    pub feature_id: Option<String>,
    pub role: Option<String>,
    pub node_indices: Vec<usize>,
    pub distance_mm: Option<f64>,
    pub gcode_lines: Vec<usize>,
    pub suggested_knobs: Vec<String>,
}

/// Result of compiling, verifying, and scoring a candidate Program.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StepResult {
    pub report: VerificationReport,
    pub reward: f64,
    pub breakdown: HashMap<String, f64>,
    pub compiled: CompiledProgram,
}

/// Structured A/B comparison between a baseline and candidate Program.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ComparisonResult {
    pub baseline_reward: f64,
    pub candidate_reward: f64,
    pub reward_delta: f64,
    pub error_delta: isize,
    pub warning_delta: isize,
    pub improved: bool,
}

/// Exact minimum 3D Euclidean distance from a point to a polyline.
fn point_to_polyline_distance(point: Vec3, polyline: &[Vec3]) -> f64 {
    if polyline.is_empty() {
        return f64::INFINITY;
    }
    if polyline.len() == 1 {
        let p = polyline[0];
        return ((point[0] - p[0]).powi(2) + (point[1] - p[1]).powi(2) + (point[2] - p[2]).powi(2))
            .sqrt();
    }
    let mut best = f64::INFINITY;
    for w in polyline.windows(2) {
        let a = w[0];
        let b = w[1];
        let vx = b[0] - a[0];
        let vy = b[1] - a[1];
        let vz = b[2] - a[2];
        let v_dot_v = vx * vx + vy * vy + vz * vz;
        let t = if v_dot_v > 1e-12 {
            (((point[0] - a[0]) * vx + (point[1] - a[1]) * vy + (point[2] - a[2]) * vz) / v_dot_v)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = point[0] - (a[0] + t * vx);
        let dy = point[1] - (a[1] + t * vy);
        let dz = point[2] - (a[2] + t * vz);
        let d = (dx * dx + dy * dy + dz * dz).sqrt();
        if d < best {
            best = d;
        }
    }
    best
}

pub fn suggested_knobs_for_defect(defect_type: &str) -> Vec<String> {
    let raw: &[&str] = match defect_type.to_lowercase().as_str() {
        "seam_blob" | "seam" | "z_seam" => &[
            "wipe_distance",
            "scarf_seam_length",
            "retract_distance",
            "retract_speed",
            "wipe_while_retracting",
            "pressure_advance",
        ],
        "bridge_sag" | "sagging" | "bridge_droop" => &[
            "fan_speed",
            "fan_lead_time",
            "print_speed",
            "Role::Anchor walls",
            "Role::Bridge",
            "layer_height",
        ],
        "stringing" => &[
            "wipe_distance",
            "wipe_while_retracting",
            "retract_distance",
            "retract_speed",
            "travel_speed",
            "nozzle_temp",
            "z_hop",
            "keepout_travel_routing",
        ],
        "overhang" | "overhang_curl" | "drooping" => &[
            "fan_speed",
            "fan_lead_time",
            "print_speed",
            "layer_height",
            "line_width",
            "Role::Overhang",
            "Role::SupportFreeLedge",
        ],
        "ringing" | "ghosting" => &[
            "accel",
            "print_speed",
            "pressure_advance",
            "square_corner_velocity",
            "bed_slinger_y",
        ],
        "collision" => &[
            "z_hop",
            "travel_routing",
            "printhead_clearance_margin",
            "non_planar_slope_limit",
        ],
        "surface_roughness" => &[
            "print_speed",
            "accel",
            "pressure_advance",
            "line_width",
            "layer_height",
            "min_layer_time",
        ],
        "under_extrusion" => &[
            "flow_ratio",
            "print_speed",
            "nozzle_temp",
            "unretract_extra",
        ],
        "over_extrusion" => &["flow_ratio", "line_width", "pressure_advance", "enable_safc"],
        "warping" => &["bed_temp", "fan_speed", "Role::Brim", "first_layer_speed"],
        _ => &["print_speed", "flow_ratio", "fan_speed", "layer_height"],
    };
    raw.iter().map(|s| (*s).to_string()).collect()
}

/// Gym-style evaluation, defect attribution, A/B comparison, and coordinate-ascent hillclimbing environment.
pub struct ToolpathEnv {
    pub spec: TaskSpec,
}

impl ToolpathEnv {
    pub fn new(spec: TaskSpec) -> Self {
        Self { spec }
    }

    fn compute_reward(&self, report: &VerificationReport) -> (f64, HashMap<String, f64>) {
        let m = &report.metrics;
        let count_err = |code: &str| report.errors.iter().filter(|e| e.code == code).count() as f64;
        let count_warn =
            |code: &str| report.warnings.iter().filter(|w| w.code == code).count() as f64;

        // 1. Safety [0, 100]
        let mut safety = 100.0;
        safety -= 50.0 * m.collision_count as f64;
        safety -= 50.0 * count_err("outside_printable_area");
        safety -= 50.0 * count_err("retraction_feedrate_bug");
        safety -= 40.0 * count_err("missing_gcode_mode");
        safety -= 50.0 * count_err("exclusion_zone_violation");
        safety -= 50.0 * count_err("unsafe_retraction_distance");
        safety -= 50.0 * count_err("unsafe_temperature");
        safety -= 50.0 * count_err("macro_modal_hazard");
        safety -= 50.0 * count_err("macro_mesh_wipe_hazard");
        safety -= 50.0 * count_err("tool_tilt_exceeds_machine_limit");
        safety = safety.clamp(0.0, 100.0);

        // 2. Printability [0, 100] — smooth decay on overhangs, bridges, flow, stutter, stability
        let overhang_factor = (-2.0 * m.overhang_bad_ratio).exp();
        let stutter_factor = (-1.5 * m.stutter_ratio).exp();
        let mut printability = 100.0 * (0.65 * overhang_factor + 0.35 * stutter_factor);
        printability -= 45.0 * count_err("unsupported_in_air");
        printability -= 12.0 * count_warn("overhang_too_steep");
        printability -= 18.0 * count_warn("volumetric_flow_exceeded");
        printability -= 12.0 * count_warn("kinematic_stutter");
        printability -= 20.0 * count_warn("stability_tip_risk");
        printability -= 18.0 * count_warn("bed_slinger_shaking");
        printability -= 10.0 * count_warn("bridge_too_long");
        printability -= 10.0 * count_warn("bridge_low_fan");
        printability = printability.clamp(0.0, 100.0);

        // 3. Travel efficiency [0, 100] — smooth exponential, never flatlines at 0
        let travel_eff = if self.spec.require_zero_travels && m.travel_count > 0 {
            0.0
        } else {
            (100.0 * (-1.5 * m.travel_ratio).exp()).clamp(0.0, 100.0)
        };

        // 4. Stringing [0, 100] — smooth exponential on unwiped visible travels
        let stringing = (100.0 * (-0.12 * m.unwiped_visible_travels as f64).exp()).clamp(0.0, 100.0);

        // 5. Thermal health [0, 100]
        let mut thermal_layer_score = 100.0 - 25.0 * count_warn("thermal_layer_too_fast");
        thermal_layer_score -= 20.0 * count_warn("thermal_slump_risk");
        thermal_layer_score -= 20.0 * count_warn("cold_weld_delamination_risk");
        thermal_layer_score = thermal_layer_score.clamp(0.0, 100.0);
        let thermal = match m.mean_weld_strength {
            Some(weld) => {
                (0.6 * thermal_layer_score + 0.4 * (100.0 * weld.clamp(0.0, 1.0))).clamp(0.0, 100.0)
            }
            None => thermal_layer_score,
        };

        // 6. Stress alignment [0, 100]
        let stress_score = match m.stress_alignment {
            Some(sa) => (100.0 * sa).clamp(0.0, 100.0),
            None => {
                if self.spec.stress_field.is_some() {
                    0.0
                } else {
                    100.0
                }
            }
        };

        // 7. Geometry fidelity [0, 100]
        let geometry_fidelity = if self.spec.target_geometry.is_some() {
            let cov = m.geometry_coverage.unwrap_or(0.0);
            let iou = m.geometry_bbox_iou.unwrap_or(0.0);
            if let Some(prec) = m.geometry_precision {
                (100.0 * (0.45 * cov + 0.35 * prec + 0.20 * iou)).clamp(0.0, 100.0)
            } else {
                (100.0 * (0.6 * cov + 0.4 * iou)).clamp(0.0, 100.0)
            }
        } else {
            100.0
        };

        // 8. Process compliance [0, 100]
        let mut compliance = 100.0;
        if self.spec.require_keepout_clean && m.keepout_violations > 0 {
            compliance -= 60.0;
        }
        if self.spec.require_pause && !m.has_pause_events {
            compliance -= 60.0;
        }
        if self.spec.require_zero_travels && m.travel_count > 0 {
            compliance -= 60.0;
        }
        if !m.missing_features.is_empty() {
            compliance -= 40.0 * m.missing_features.len() as f64;
        }
        if m.contract_violations > 0 {
            compliance -= 50.0 * m.contract_violations as f64;
        }
        compliance = compliance.clamp(0.0, 100.0);

        let breakdown = HashMap::from([
            ("safety".into(), safety),
            ("printability".into(), printability),
            ("travel_efficiency".into(), travel_eff),
            ("stringing".into(), stringing),
            ("thermal".into(), thermal),
            ("stress_alignment".into(), stress_score),
            ("geometry_fidelity".into(), geometry_fidelity),
            ("process_compliance".into(), compliance),
        ]);

        let fallback_weights;
        let weights = if self.spec.weights.is_empty() {
            fallback_weights = default_weights();
            &fallback_weights
        } else {
            &self.spec.weights
        };

        let mut w_sum = 0.0;
        let mut w_acc = 0.0;
        for (k, &v) in &breakdown {
            let w = weights.get(k).copied().unwrap_or(0.0);
            w_sum += w;
            w_acc += w * v;
        }
        if w_sum <= 1e-9 {
            let def = default_weights();
            for (k, &v) in &breakdown {
                let w = def.get(k).copied().unwrap_or(0.0);
                w_sum += w;
                w_acc += w * v;
            }
        }
        let mut weighted_score = if w_sum > 1e-9 { w_acc / w_sum } else { 0.0 };

        // Anti-reward-hacking gate: if target geometry is specified and fidelity < 50%, gate positive score
        if self.spec.target_geometry.is_some() && geometry_fidelity < 50.0 {
            let gate = (geometry_fidelity / 50.0).clamp(0.0, 1.0);
            weighted_score *= gate;
        }

        let reward = weighted_score - 100.0 * report.errors.len() as f64;
        (reward, breakdown)
    }

    pub fn evaluate(&self, program: &Program, opts: &CompileOptions) -> StepResult {
        let compiled = compile_program(program, opts);
        let report = verify_program_with_stress(
            program,
            Some(&compiled),
            self.spec.target_geometry.as_ref(),
            self.spec.stress_field.as_ref(),
        );
        let (reward, breakdown) = self.compute_reward(&report);
        StepResult {
            report,
            reward,
            breakdown,
            compiled,
        }
    }

    pub fn compare(
        &self,
        baseline: &Program,
        candidate: &Program,
        base_opts: &CompileOptions,
        cand_opts: &CompileOptions,
    ) -> ComparisonResult {
        let base_res = self.evaluate(baseline, base_opts);
        let cand_res = self.evaluate(candidate, cand_opts);

        let error_delta = cand_res.report.errors.len() as isize - base_res.report.errors.len() as isize;
        let warning_delta =
            cand_res.report.warnings.len() as isize - base_res.report.warnings.len() as isize;
        let reward_delta = cand_res.reward - base_res.reward;

        ComparisonResult {
            baseline_reward: base_res.reward,
            candidate_reward: cand_res.reward,
            reward_delta,
            error_delta,
            warning_delta,
            improved: reward_delta > 0.0 && error_delta <= 0,
        }
    }

    pub fn attribute_defect(
        &self,
        program: &Program,
        defect: &DefectReport,
        compiled: Option<&CompiledProgram>,
    ) -> DefectAttribution {
        let knobs = suggested_knobs_for_defect(&defect.defect_type);
        let mut candidates: Vec<(f64, usize, String, String)> = Vec::new();

        for (idx, node) in program.nodes.iter().enumerate() {
            match node {
                IRNode::Extrude(path) => {
                    let d = point_to_polyline_distance(defect.location_xyz, &path.points);
                    candidates.push((
                        d,
                        idx,
                        path.provenance.feature_id.clone(),
                        path.role.as_str().to_string(),
                    ));
                }
                IRNode::Travel(t) => {
                    let mut d = point_to_polyline_distance(defect.location_xyz, &t.points);
                    if let Some(ref wp) = t.wipe_points {
                        d = d.min(point_to_polyline_distance(defect.location_xyz, wp));
                    }
                    candidates.push((
                        d,
                        idx,
                        t.provenance.feature_id.clone(),
                        t.role.as_str().to_string(),
                    ));
                }
                _ => {}
            }
        }

        if candidates.is_empty() {
            return DefectAttribution {
                feature_id: None,
                role: None,
                node_indices: Vec::new(),
                distance_mm: None,
                gcode_lines: Vec::new(),
                suggested_knobs: knobs,
            };
        }

        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (best_dist, best_idx, best_feature, best_role) = candidates[0].clone();
        let radius_cutoff = (best_dist + 1.0).max(2.0);
        let mut node_indices: Vec<usize> = candidates
            .iter()
            .filter(|c| c.0 <= radius_cutoff)
            .map(|c| c.1)
            .take(5)
            .collect();
        if !node_indices.contains(&best_idx) {
            node_indices.insert(0, best_idx);
        }

        let mut gcode_lines: Vec<usize> = Vec::new();
        if let Some(comp) = compiled {
            let node_set: HashSet<usize> = node_indices.iter().copied().collect();
            for (&line_no, (n_idx, feat_id, _role)) in &comp.provenance_map {
                if feat_id == &best_feature || node_set.contains(n_idx) {
                    gcode_lines.push(line_no);
                }
            }
            gcode_lines.sort_unstable();
        }

        DefectAttribution {
            feature_id: Some(best_feature),
            role: Some(best_role),
            node_indices,
            distance_mm: Some(best_dist),
            gcode_lines,
            suggested_knobs: knobs,
        }
    }

    /// Coordinate-ascent + adaptive step-decay hillclimber running directly against `self.evaluate`.
    pub fn hillclimb<F>(
        &self,
        init_params: Vec<f64>,
        bounds: &[(f64, f64)],
        step_sizes: &[f64],
        max_iters: usize,
        builder: F,
    ) -> (Vec<f64>, StepResult)
    where
        F: Fn(&[f64]) -> Program,
    {
        let opts = CompileOptions::default();
        let mut best_params = init_params;
        for (i, p) in best_params.iter_mut().enumerate() {
            if let Some(&(lo, hi)) = bounds.get(i) {
                *p = p.clamp(lo, hi);
            }
        }

        let mut best_res = self.evaluate(&builder(&best_params), &opts);
        let dim = best_params.len();
        if dim == 0 || max_iters == 0 {
            return (best_params, best_res);
        }

        let mut steps: Vec<f64> = (0..dim)
            .map(|i| step_sizes.get(i).copied().unwrap_or(1.0).abs())
            .collect();

        for _ in 0..max_iters {
            let mut improved_any = false;
            for d in 0..dim {
                let step = steps[d];
                if step <= 1e-9 {
                    continue;
                }
                let orig = best_params[d];
                let (lo, hi) = bounds
                    .get(d)
                    .copied()
                    .unwrap_or((f64::NEG_INFINITY, f64::INFINITY));

                let mut best_d_val = orig;
                let mut best_d_res: Option<StepResult> = None;

                for dir in [1.0_f64, -1.0_f64] {
                    let cand_val = (orig + dir * step).clamp(lo, hi);
                    if (cand_val - orig).abs() <= 1e-12 {
                        continue;
                    }
                    best_params[d] = cand_val;
                    let cand_res = self.evaluate(&builder(&best_params), &opts);
                    let cur_best_reward = best_d_res
                        .as_ref()
                        .map(|r| r.reward)
                        .unwrap_or(best_res.reward);
                    if cand_res.reward > cur_best_reward + 1e-9 {
                        best_d_val = cand_val;
                        best_d_res = Some(cand_res);
                    }
                }

                if let Some(res) = best_d_res {
                    best_params[d] = best_d_val;
                    best_res = res;
                    improved_any = true;
                } else {
                    best_params[d] = orig;
                }
            }

            if !improved_any {
                let mut max_step = 0.0_f64;
                for s in &mut steps {
                    *s *= 0.5;
                    max_step = max_step.max(*s);
                }
                if max_step < 1e-6 {
                    break;
                }
            }
        }

        (best_params, best_res)
    }
}
