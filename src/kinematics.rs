//! Klipper-style look-ahead motion planner and kinematic simulator for Verge IR.

use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::PI;

use crate::ir::{IRNode, Vec3, dist3};
use crate::machine::MachineProfile;

const SQRT2_MINUS_1: f64 = std::f64::consts::SQRT_2 - 1.0;

/// Aggregate kinematic simulation results for a toolpath program.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct KinematicReport {
    pub total_time_s: f64,
    pub extrude_time_s: f64,
    pub travel_time_s: f64,
    pub peak_volumetric_flow: f64,
    pub max_flow_node_index: Option<usize>,
    pub stutter_segment_count: usize,
    pub stutter_ratio: f64,
    pub layer_times_s: HashMap<i32, f64>,
    pub layer_extrude_speeds: HashMap<i32, f64>,
    #[serde(default)]
    pub node_start_times_s: HashMap<usize, f64>,
    #[serde(default)]
    pub node_durations_s: HashMap<usize, f64>,
    #[serde(default)]
    pub max_flow_slew_rate: f64,
    #[serde(default)]
    pub flow_slew_violations: Vec<(usize, [f64; 3], f64)>,
}

/// Cross-sectional area (mm^2) of an extruded bead using the Slic3r/OrcaSlicer stadium formula.
#[inline]
fn stadium_area(line_width: f64, layer_height: f64) -> f64 {
    if line_width >= layer_height {
        (line_width - layer_height) * layer_height + PI * (0.5 * layer_height).powi(2)
    } else {
        PI * (0.5 * line_width) * (0.5 * layer_height)
    }
}

#[inline]
fn infer_layer_bucket(layer_index: Option<usize>, z_mid: f64, layer_height: f64) -> i32 {
    if let Some(li) = layer_index {
        li as i32
    } else {
        let lh = layer_height.max(0.05);
        ((z_mid / lh).round() as i32 - 1).max(0)
    }
}

/// Return `(duration_s, peak_speed)` for a segment with exact trapezoidal/triangular profile.
#[inline]
fn segment_trapezoid_profile(
    length: f64,
    v_nom: f64,
    v_entry: f64,
    v_exit: f64,
    accel: f64,
) -> (f64, f64) {
    if length <= 1e-12 {
        return (0.0, 0.0);
    }
    let v_nom = v_nom.max(1e-3);
    let v_entry = v_entry.clamp(0.0, v_nom);
    let v_exit = v_exit.clamp(0.0, v_nom);
    let accel = accel.max(1.0);

    let v_peak_sq = 0.5 * (v_entry * v_entry + v_exit * v_exit) + accel * length;
    let v_peak = v_peak_sq.max(0.0).sqrt();

    if v_peak <= v_nom {
        let t = (2.0 * v_peak - v_entry - v_exit) / accel;
        return (t.max(length / v_peak.max(1e-3)), v_peak);
    }

    let d_acc = (v_nom * v_nom - v_entry * v_entry) / (2.0 * accel);
    let d_dec = (v_nom * v_nom - v_exit * v_exit) / (2.0 * accel);
    let d_cruise = (length - d_acc - d_dec).max(0.0);
    let t = (v_nom - v_entry) / accel + d_cruise / v_nom + (v_nom - v_exit) / accel;
    (t.max(length / v_nom), v_nom)
}

/// Duration and distance for a single jerk-limited S-curve velocity ramp from `v0` to `v1`.
#[inline]
fn scurve_ramp(v0: f64, v1: f64, accel: f64, max_jerk: f64) -> (f64, f64) {
    let dv = (v1 - v0).abs();
    if dv <= 1e-12 {
        return (0.0, 0.0);
    }
    let dv_crit = (accel * accel) / max_jerk;
    let t_ramp = if dv >= dv_crit {
        // Reaches full acceleration: jerk-up (t_j = a / j) + const-accel + jerk-down
        dv / accel + accel / max_jerk
    } else {
        // Jerk-limited triangular acceleration: jerk-up + jerk-down
        2.0 * (dv / max_jerk).sqrt()
    };
    let d_ramp = 0.5 * (v0 + v1) * t_ramp;
    (t_ramp, d_ramp)
}

/// Return `(duration_s, peak_speed)` for a segment with a 7-phase jerk-limited S-curve profile.
/// Falls back to exact trapezoidal/triangular timing when `max_jerk <= 0.0`.
#[inline]
fn segment_scurve_profile(
    length: f64,
    v_nom: f64,
    v_entry: f64,
    v_exit: f64,
    accel: f64,
    max_jerk: f64,
) -> (f64, f64) {
    if length <= 1e-12 {
        return (0.0, 0.0);
    }
    if max_jerk <= 0.0 || !max_jerk.is_finite() {
        return segment_trapezoid_profile(length, v_nom, v_entry, v_exit, accel);
    }

    let v_nom = v_nom.max(1e-3);
    let v_entry = v_entry.clamp(0.0, v_nom);
    let v_exit = v_exit.clamp(0.0, v_nom);
    let accel = accel.max(1.0);

    // Full 7-phase S-curve check: phases 1-3 accel, phase 4 cruise, phases 5-7 decel
    let (t_acc, d_acc) = scurve_ramp(v_entry, v_nom, accel, max_jerk);
    let (t_dec, d_dec) = scurve_ramp(v_nom, v_exit, accel, max_jerk);
    if d_acc + d_dec <= length {
        let d_cruise = (length - d_acc - d_dec).max(0.0);
        let t = t_acc + d_cruise / v_nom + t_dec;
        return (t.max(length / v_nom), v_nom);
    }

    // Cannot reach cruise speed v_nom: check minimum single-ramp distance between v_entry and v_exit
    let v_hi = v_entry.max(v_exit);
    let (t_min, d_min) = scurve_ramp(v_entry, v_exit, accel, max_jerk);
    if d_min >= length {
        let t = t_min.max(length / v_hi.max(1e-3));
        return (t, v_hi);
    }

    // Binary search peak speed v_peak in [v_hi, v_nom] where d_acc(v_peak) + d_dec(v_peak) == length
    let mut lo = v_hi;
    let mut hi = v_nom;
    for _ in 0..28 {
        let mid = 0.5 * (lo + hi);
        let (_, da) = scurve_ramp(v_entry, mid, accel, max_jerk);
        let (_, dd) = scurve_ramp(mid, v_exit, accel, max_jerk);
        if da + dd <= length {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let v_peak = lo;
    let (ta, _) = scurve_ramp(v_entry, v_peak, accel, max_jerk);
    let (td, _) = scurve_ramp(v_peak, v_exit, accel, max_jerk);
    let t = (ta + td).max(length / v_peak.max(1e-3));
    (t, v_peak)
}

#[inline]
fn clamp_z_accel(base_accel: f64, seg_len: f64, abs_dz: f64, max_z_accel: f64) -> f64 {
    if abs_dz > 1e-9 && max_z_accel > 0.0 {
        base_accel.min(max_z_accel * (seg_len / abs_dz)).max(1.0)
    } else {
        base_accel.max(1.0)
    }
}

struct MoveSeg {
    start: Vec3,
    end: Vec3,
    unit_dir: Vec3,
    length: f64,
    v_req: f64,
    accel: f64,
    is_extrude: bool,
    node_idx: usize,
    layer_bucket: i32,
    area_flow: f64,
    tau_pa: f64,
    break_before: bool,
}

/// Run a Klipper-style look-ahead kinematic simulation over IR nodes.
pub fn simulate_kinematics(nodes: &[IRNode], machine: &MachineProfile) -> KinematicReport {
    let mut segs: Vec<MoveSeg> = Vec::with_capacity(nodes.len() * 8);
    let mut retract_time_total = 0.0;
    let mut retract_dwells: Vec<(usize, f64)> = Vec::new();
    let mut layer_times: HashMap<i32, f64> = HashMap::new();

    let default_lh = (0.5 * machine.nozzle_diameter).max(0.2);
    let max_accel_machine = machine.max_accel.max(1.0);
    let max_z_accel = machine.max_z_accel;
    let mut force_break = true;

    for (idx, node) in nodes.iter().enumerate() {
        match node {
            IRNode::Extrude(path) => {
                let pts = &path.points;
                if pts.len() < 2 {
                    continue;
                }
                let base_accel = path
                    .recipe
                    .accel
                    .unwrap_or(machine.max_accel)
                    .min(machine.max_accel)
                    .max(1.0);
                let path_tau_pa = path
                    .recipe
                    .pressure_advance
                    .filter(|pa| pa.is_finite() && *pa > 0.0)
                    .map(|pa| pa.clamp(0.015, 0.080))
                    .unwrap_or_else(|| machine.flow_slew_time_constant_s());
                let mut break_first = false;
                for k in 0..(pts.len() - 1) {
                    let p0 = pts[k];
                    let p1 = pts[k + 1];
                    let dx = p1[0] - p0[0];
                    let dy = p1[1] - p0[1];
                    let dz = p1[2] - p0[2];
                    let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                    if seg_len <= 1e-9 {
                        continue;
                    }
                    let mut v = path.recipe.print_speed.at(k).clamp(1e-3, machine.max_velocity);
                    let abs_dz = dz.abs();
                    if abs_dz > 1e-9 {
                        v = v.min(machine.max_z_velocity * (seg_len / abs_dz));
                    }
                    let accel = clamp_z_accel(base_accel, seg_len, abs_dz, max_z_accel);
                    let lw = path.recipe.line_width.at(k);
                    let lh = path.recipe.layer_height.at(k);
                    let z_mid = 0.5 * (p0[2] + p1[2]);
                    let lb = infer_layer_bucket(path.provenance.layer_index, z_mid, lh);
                    let flow_scale = path
                        .segment_flow_scale
                        .as_ref()
                        .and_then(|s| s.get(k).copied())
                        .unwrap_or(1.0);
                    let area_flow =
                        stadium_area(lw, lh).max(0.0) * path.recipe.flow_ratio * flow_scale;

                    segs.push(MoveSeg {
                        start: p0,
                        end: p1,
                        unit_dir: [dx / seg_len, dy / seg_len, dz / seg_len],
                        length: seg_len,
                        v_req: v,
                        accel,
                        is_extrude: true,
                        node_idx: idx,
                        layer_bucket: lb,
                        area_flow,
                        tau_pa: path_tau_pa,
                        break_before: break_first || force_break,
                    });
                    break_first = false;
                    force_break = false;
                }
            }
            IRNode::Travel(t) => {
                // Retraction / unretraction dwell time
                let mut extra_t = 0.0;
                if t.retract && t.retract_distance > 0.0 {
                    if !(t.wipe_points.is_some() && t.wipe_while_retracting) {
                        extra_t += t.retract_distance / t.retract_speed.max(1e-3);
                    }
                    extra_t += (t.retract_distance + t.unretract_extra.max(0.0))
                        / t.unretract_speed.max(1e-3);
                }
                if extra_t > 0.0 {
                    retract_time_total += extra_t;
                    retract_dwells.push((idx, extra_t));
                    if let Some(p0) = t.points.first() {
                        let lb_r = infer_layer_bucket(t.provenance.layer_index, p0[2], default_lh);
                        *layer_times.entry(lb_r).or_insert(0.0) += extra_t;
                    }
                }

                // Optional wipe polyline
                if let Some(ref wp) = t.wipe_points {
                    if wp.len() >= 2 {
                        let wipe_v = t.speed.min(t.retract_speed.max(30.0));
                        let mut break_first = false;
                        for k in 0..(wp.len() - 1) {
                            let p0 = wp[k];
                            let p1 = wp[k + 1];
                            let dx = p1[0] - p0[0];
                            let dy = p1[1] - p0[1];
                            let dz = p1[2] - p0[2];
                            let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                            if seg_len <= 1e-9 {
                                continue;
                            }
                            let mut v = wipe_v.clamp(1e-3, machine.max_velocity);
                            let abs_dz = dz.abs();
                            if abs_dz > 1e-9 {
                                v = v.min(machine.max_z_velocity * (seg_len / abs_dz));
                            }
                            let accel =
                                clamp_z_accel(max_accel_machine, seg_len, abs_dz, max_z_accel);
                            let z_mid = 0.5 * (p0[2] + p1[2]);
                            let lb = infer_layer_bucket(t.provenance.layer_index, z_mid, default_lh);
                            segs.push(MoveSeg {
                                start: p0,
                                end: p1,
                                unit_dir: [dx / seg_len, dy / seg_len, dz / seg_len],
                                length: seg_len,
                                v_req: v,
                                accel,
                                is_extrude: false,
                                node_idx: idx,
                                layer_bucket: lb,
                                area_flow: 0.0,
                                tau_pa: 0.020,
                                break_before: break_first || force_break,
                            });
                            break_first = false;
                            force_break = false;
                        }
                    }
                }

                // Main travel polyline
                let mut break_travel =
                    t.retract && !(t.wipe_points.is_some() && t.wipe_while_retracting);
                if t.points.len() >= 2 {
                    for k in 0..(t.points.len() - 1) {
                        let p0 = t.points[k];
                        let p1 = t.points[k + 1];
                        let dx = p1[0] - p0[0];
                        let dy = p1[1] - p0[1];
                        let dz = p1[2] - p0[2];
                        let seg_len = (dx * dx + dy * dy + dz * dz).sqrt();
                        if seg_len <= 1e-9 {
                            continue;
                        }
                        let mut v = t.speed.clamp(1e-3, machine.max_velocity);
                        let abs_dz = dz.abs();
                        if abs_dz > 1e-9 {
                            v = v.min(machine.max_z_velocity * (seg_len / abs_dz));
                        }
                        let accel = clamp_z_accel(max_accel_machine, seg_len, abs_dz, max_z_accel);
                        let z_mid = 0.5 * (p0[2] + p1[2]);
                        let lb = infer_layer_bucket(t.provenance.layer_index, z_mid, default_lh);
                        segs.push(MoveSeg {
                            start: p0,
                            end: p1,
                            unit_dir: [dx / seg_len, dy / seg_len, dz / seg_len],
                            length: seg_len,
                            v_req: v,
                            accel,
                            is_extrude: false,
                            node_idx: idx,
                            layer_bucket: lb,
                            area_flow: 0.0,
                            tau_pa: 0.020,
                            break_before: break_travel || force_break,
                        });
                        break_travel = false;
                        force_break = false;
                    }
                }
                if t.retract {
                    force_break = true;
                }
            }
            IRNode::Pause(_)
            | IRNode::ToolChange(_)
            | IRNode::Macro(_)
            | IRNode::RawPassthrough { .. } => {
                force_break = true;
            }
        }
    }

    let n_seg = segs.len();
    if n_seg == 0 {
        let mut node_start_times_s = HashMap::new();
        let mut node_durations_s = HashMap::new();
        let mut sim_time_s = 0.0;
        for (d_idx, d_t) in retract_dwells {
            node_start_times_s.entry(d_idx).or_insert(sim_time_s);
            *node_durations_s.entry(d_idx).or_insert(0.0) += d_t;
            sim_time_s += d_t;
        }
        return KinematicReport {
            total_time_s: retract_time_total,
            extrude_time_s: 0.0,
            travel_time_s: retract_time_total,
            peak_volumetric_flow: 0.0,
            max_flow_node_index: None,
            stutter_segment_count: 0,
            stutter_ratio: 0.0,
            layer_times_s: layer_times,
            layer_extrude_speeds: HashMap::new(),
            node_start_times_s,
            node_durations_s,
            max_flow_slew_rate: 0.0,
            flow_slew_violations: Vec::new(),
        };
    }

    // Junction speeds using Klipper's square_corner_velocity model
    let mut v_entry = vec![0.0_f64; n_seg];
    let mut v_exit = vec![0.0_f64; n_seg];
    let scv_sq = machine.square_corner_velocity * machine.square_corner_velocity;

    for i in 1..n_seg {
        let prev = &segs[i - 1];
        let curr = &segs[i];
        let v_j = if curr.break_before || dist3(curr.start, prev.end) > 1e-2 {
            0.0
        } else {
            let dot = (prev.unit_dir[0] * curr.unit_dir[0]
                + prev.unit_dir[1] * curr.unit_dir[1]
                + prev.unit_dir[2] * curr.unit_dir[2])
                .clamp(-1.0, 1.0);
            let cos_theta = -dot;
            if cos_theta > 0.999_999 {
                0.0
            } else {
                let sin_half = (0.5 * (1.0 - cos_theta)).max(0.0).sqrt();
                if sin_half >= 0.999_999 {
                    prev.v_req.min(curr.v_req)
                } else {
                    let a_eff = prev.accel.min(curr.accel);
                    let centripetal_v2 = (a_eff / max_accel_machine)
                        * scv_sq
                        * SQRT2_MINUS_1
                        * sin_half
                        / (1.0 - sin_half);
                    prev.v_req
                        .min(curr.v_req)
                        .min(centripetal_v2.max(0.0).sqrt())
                }
            }
        };
        v_exit[i - 1] = v_j;
        v_entry[i] = v_j;
    }

    v_entry[0] = 0.0;
    v_exit[n_seg - 1] = 0.0;

    // Backward acceleration-limiting pass
    for i in (0..n_seg).rev() {
        let v_max_start = (v_exit[i] * v_exit[i] + 2.0 * segs[i].accel * segs[i].length).sqrt();
        if v_entry[i] > v_max_start {
            v_entry[i] = v_max_start;
        }
        if i > 0 && v_exit[i - 1] > v_entry[i] {
            v_exit[i - 1] = v_entry[i];
        }
    }

    // Forward acceleration-limiting pass
    for i in 0..n_seg {
        let v_max_end = (v_entry[i] * v_entry[i] + 2.0 * segs[i].accel * segs[i].length).sqrt();
        if v_exit[i] > v_max_end {
            v_exit[i] = v_max_end;
        }
        if i + 1 < n_seg && v_entry[i + 1] > v_exit[i] {
            v_entry[i + 1] = v_exit[i];
        }
    }

    let mut extrude_time = 0.0;
    let mut travel_time = retract_time_total;
    let mut peak_flow = 0.0;
    let mut max_flow_node: Option<usize> = None;
    let mut stutter_count: usize = 0;
    let mut extrude_seg_count: usize = 0;
    let mut layer_ext_len: HashMap<i32, f64> = HashMap::new();
    let mut layer_ext_time: HashMap<i32, f64> = HashMap::new();
    let mut node_start_times_s: HashMap<usize, f64> = HashMap::new();
    let mut node_durations_s: HashMap<usize, f64> = HashMap::new();
    let mut sim_time_s = 0.0;
    let mut dwell_cursor = 0usize;
    let mut max_flow_slew_rate = 0.0_f64;
    let mut flow_slew_violations: Vec<(usize, [f64; 3], f64)> = Vec::new();
    // (node_idx, area_flow, q_vol, v_avg, seg_time, seg_len)
    let mut prev_ext: Option<(usize, f64, f64, f64, f64, f64)> = None;

    for i in 0..n_seg {
        let s = &segs[i];

        while dwell_cursor < retract_dwells.len() && retract_dwells[dwell_cursor].0 < s.node_idx {
            let (d_idx, d_t) = retract_dwells[dwell_cursor];
            node_start_times_s.entry(d_idx).or_insert(sim_time_s);
            *node_durations_s.entry(d_idx).or_insert(0.0) += d_t;
            sim_time_s += d_t;
            dwell_cursor += 1;
        }

        node_start_times_s.entry(s.node_idx).or_insert(sim_time_s);
        if dwell_cursor < retract_dwells.len() && retract_dwells[dwell_cursor].0 == s.node_idx {
            let (_, d_t) = retract_dwells[dwell_cursor];
            *node_durations_s.entry(s.node_idx).or_insert(0.0) += d_t;
            sim_time_s += d_t;
            dwell_cursor += 1;
        }

        let (dt, v_peak) = segment_scurve_profile(
            s.length,
            s.v_req,
            v_entry[i],
            v_exit[i],
            s.accel,
            machine.max_jerk,
        );
        *node_durations_s.entry(s.node_idx).or_insert(0.0) += dt;
        sim_time_s += dt;
        let v_avg = if dt > 1e-12 { s.length / dt } else { 0.0 };

        *layer_times.entry(s.layer_bucket).or_insert(0.0) += dt;

        if s.is_extrude {
            extrude_time += dt;
            extrude_seg_count += 1;
            *layer_ext_len.entry(s.layer_bucket).or_insert(0.0) += s.length;
            *layer_ext_time.entry(s.layer_bucket).or_insert(0.0) += dt;
            let flow = s.area_flow * v_peak;
            if flow > peak_flow {
                peak_flow = flow;
                max_flow_node = Some(s.node_idx);
            }
            let q_cur = s.area_flow * v_avg;
            if s.break_before {
                prev_ext = None;
            }
            if let Some((prev_node, prev_area, prev_q, prev_v, prev_dt, prev_len)) = prev_ext {
                if prev_node == s.node_idx && prev_len >= 0.1 && s.length >= 0.1 {
                    let dt_avg = 0.5 * (prev_dt + dt);
                    let area_max = s.area_flow.max(prev_area);
                    if dt_avg >= 0.002
                        && area_max > 1e-12
                        && (s.area_flow - prev_area).abs() / area_max > 0.08
                    {
                        let dt_eff = dt_avg.max(s.tau_pa);
                        let v_mid = 0.5 * (prev_v + v_avg);
                        let dq_area = (s.area_flow - prev_area).abs() * v_mid;
                        let dq = (q_cur - prev_q).abs().min(dq_area);
                        let dq_dt = dq / dt_eff;
                        if dq_dt.is_finite() {
                            if dq_dt > max_flow_slew_rate {
                                max_flow_slew_rate = dq_dt;
                            }
                            if dq_dt > machine.extruder.max_flow_slew_rate {
                                let mid_xyz = [
                                    0.5 * (s.start[0] + s.end[0]),
                                    0.5 * (s.start[1] + s.end[1]),
                                    0.5 * (s.start[2] + s.end[2]),
                                ];
                                let hard_thresh = 2.5 * machine.extruder.max_flow_slew_rate;
                                if flow_slew_violations.len() < 20 {
                                    flow_slew_violations.push((s.node_idx, mid_xyz, dq_dt));
                                } else if dq_dt > hard_thresh {
                                    // Never let earlier warning-level Arachne spikes starve later hard errors.
                                    if let Some(slot) = flow_slew_violations
                                        .iter_mut()
                                        .find(|(_, _, prev_rate)| *prev_rate <= hard_thresh)
                                    {
                                        *slot = (s.node_idx, mid_xyz, dq_dt);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            prev_ext = Some((s.node_idx, s.area_flow, q_cur, v_avg, dt, s.length));
            if s.length < 0.3 && v_avg < 0.4 * s.v_req {
                stutter_count += 1;
            }
        } else {
            prev_ext = None;
            travel_time += dt;
        }
    }

    while dwell_cursor < retract_dwells.len() {
        let (d_idx, d_t) = retract_dwells[dwell_cursor];
        node_start_times_s.entry(d_idx).or_insert(sim_time_s);
        *node_durations_s.entry(d_idx).or_insert(0.0) += d_t;
        sim_time_s += d_t;
        dwell_cursor += 1;
    }

    let mut layer_extrude_speeds: HashMap<i32, f64> = HashMap::with_capacity(layer_ext_len.len());
    for (lb, len) in &layer_ext_len {
        if let Some(&t) = layer_ext_time.get(lb) {
            if t > 1e-9 {
                layer_extrude_speeds.insert(*lb, len / t);
            }
        }
    }

    let stutter_ratio = if extrude_seg_count > 0 {
        stutter_count as f64 / extrude_seg_count as f64
    } else {
        0.0
    };

    KinematicReport {
        total_time_s: extrude_time + travel_time,
        extrude_time_s: extrude_time,
        travel_time_s: travel_time,
        peak_volumetric_flow: peak_flow,
        max_flow_node_index: max_flow_node,
        stutter_segment_count: stutter_count,
        stutter_ratio,
        layer_times_s: layer_times,
        layer_extrude_speeds,
        node_start_times_s,
        node_durations_s,
        max_flow_slew_rate,
        flow_slew_violations,
    }
}
