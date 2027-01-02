//! Purposeful, fast, non-planar top-skin fill patterns for `verge`.
//!
//! Pure-geometry, `std`-only module operating on a borrowed [`PatternGrid`] view:
//! 1. [`generate_serpentine_ribbons`] — continuous 3D serpentine ribbons aligned
//!    perpendicular to the dominant ridge axis (zero $\Delta z_\perp$ between adjacent lines).
//! 2. [`generate_topo_contours`] — true topographic iso-Z contours extracted directly on
//!    `z_printable(x, y)` (ordered strictly bottom-to-top) plus serpentine fill for flat
//!    plateaus, valleys, and uncovered pockets.
//! 3. [`generate_uphill_streamlines`] — RK2 ridge-following streamlines with adaptive line
//!    width and bottom-to-top elevation ordering.
//! 4. [`choose_auto_pattern`] — geometry-driven automatic selector between
//!    [`AutoPatternChoice::Serpentine`], [`AutoPatternChoice::Topo`], and
//!    [`AutoPatternChoice::Flow`].
//! 5. [`generate_t_field_ribbons`] — smooth collision-safe scalar print-time field $T(x, y)$
//!    with 3D-spaced level extraction, flat-zone serpentine coverage, and continuous
//!    helical-spiral / serpentine linking.

use std::collections::HashMap;

/// Borrowed view over a conformal surface heightfield and interior fill mask.
#[derive(Debug, Clone, Copy)]
pub struct PatternGrid<'a> {
    pub nx: usize,
    pub ny: usize,
    pub step: f64,
    pub min_x: f64,
    pub min_y: f64,
    /// Printable top-surface height at each grid cell (`f64::NAN` outside valid surface).
    pub z_printable: &'a [f64],
    /// Interior fill mask (already inset from boundaries, perimeters, and holes).
    pub interior_mask: &'a [bool],
}

impl<'a> PatternGrid<'a> {
    /// World `(x, y)` center of cell `(ix, iy)`.
    #[inline]
    pub fn cell_center(&self, ix: usize, iy: usize) -> (f64, f64) {
        (
            self.min_x + (ix as f64 + 0.5) * self.step,
            self.min_y + (iy as f64 + 0.5) * self.step,
        )
    }

    /// Map world `(x, y)` to grid cell `(ix, iy)`, or `None` if out of bounds.
    #[inline]
    pub fn xy_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        if self.nx == 0 || self.ny == 0 || self.step <= 0.0 {
            return None;
        }
        let ix = ((x - self.min_x) / self.step).floor() as isize;
        let iy = ((y - self.min_y) / self.step).floor() as isize;
        if ix >= 0 && ix < self.nx as isize && iy >= 0 && iy < self.ny as isize {
            Some((ix as usize, iy as usize))
        } else {
            None
        }
    }

    /// Return `true` if `(x, y)` falls inside `interior_mask` and has finite `z_printable`.
    #[inline]
    pub fn in_interior(&self, x: f64, y: f64) -> bool {
        self.xy_to_cell(x, y).is_some_and(|(ix, iy)| {
            let idx = iy * self.nx + ix;
            idx < self.interior_mask.len()
                && idx < self.z_printable.len()
                && self.interior_mask[idx]
                && self.z_printable[idx].is_finite()
        })
    }

    /// Return a shallow copy of this view using a different `interior_mask`.
    #[inline]
    pub fn with_mask<'b>(&self, mask: &'b [bool]) -> PatternGrid<'b>
    where
        'a: 'b,
    {
        PatternGrid {
            nx: self.nx,
            ny: self.ny,
            step: self.step,
            min_x: self.min_x,
            min_y: self.min_y,
            z_printable: self.z_printable,
            interior_mask: mask,
        }
    }

    /// Bilinearly sample `z_printable` at `(x, y)`, falling back to nearest valid corner.
    pub fn sample_z(&self, x: f64, y: f64) -> Option<f64> {
        if self.nx == 0 || self.ny == 0 || self.step <= 0.0 {
            return None;
        }
        let fx = (x - self.min_x) / self.step - 0.5;
        let fy = (y - self.min_y) / self.step - 0.5;
        let ix0 = fx.floor() as isize;
        let iy0 = fy.floor() as isize;
        let tx = (fx - ix0 as f64).clamp(0.0, 1.0);
        let ty = (fy - iy0 as f64).clamp(0.0, 1.0);

        let get_z = |ix: isize, iy: isize| -> Option<f64> {
            if ix < 0 || ix >= self.nx as isize || iy < 0 || iy >= self.ny as isize {
                return None;
            }
            let idx = iy as usize * self.nx + ix as usize;
            let z = *self.z_printable.get(idx)?;
            if z.is_finite() { Some(z) } else { None }
        };

        let z00 = get_z(ix0, iy0);
        let z10 = get_z(ix0 + 1, iy0);
        let z01 = get_z(ix0, iy0 + 1);
        let z11 = get_z(ix0 + 1, iy0 + 1);

        match (z00, z10, z01, z11) {
            (Some(a), Some(b), Some(c), Some(d)) => {
                let z0 = a * (1.0 - tx) + b * tx;
                let z1 = c * (1.0 - tx) + d * tx;
                Some(z0 * (1.0 - ty) + z1 * ty)
            }
            _ => {
                let cands = [
                    (z00, tx * tx + ty * ty),
                    (z10, (1.0 - tx).powi(2) + ty * ty),
                    (z01, tx * tx + (1.0 - ty).powi(2)),
                    (z11, (1.0 - tx).powi(2) + (1.0 - ty).powi(2)),
                ];
                let mut best: Option<(f64, f64)> = None;
                for (zv, d2) in cands {
                    if let Some(z) = zv {
                        if best.is_none_or(|(_, bd)| d2 < bd) {
                            best = Some((z, d2));
                        }
                    }
                }
                best.map(|(z, _)| z)
            }
        }
    }

    /// Sample `(z, dz/dx, dz/dy)` at `(x, y)`.
    pub fn sample_z_and_grad(&self, x: f64, y: f64) -> Option<(f64, f64, f64)> {
        let z_val = self.sample_z(x, y)?;
        let fx = (x - self.min_x) / self.step - 0.5;
        let fy = (y - self.min_y) / self.step - 0.5;
        let c_ix = fx.round() as isize;
        let c_iy = fy.round() as isize;

        let get_z = |ix: isize, iy: isize| -> Option<f64> {
            if ix < 0 || ix >= self.nx as isize || iy < 0 || iy >= self.ny as isize {
                return None;
            }
            let idx = iy as usize * self.nx + ix as usize;
            let z = *self.z_printable.get(idx)?;
            if z.is_finite() { Some(z) } else { None }
        };

        let gx = match (get_z(c_ix - 1, c_iy), get_z(c_ix + 1, c_iy)) {
            (Some(l), Some(r)) => (r - l) / (2.0 * self.step),
            (Some(l), None) => (z_val - l) / self.step,
            (None, Some(r)) => (r - z_val) / self.step,
            _ => 0.0,
        };
        let gy = match (get_z(c_ix, c_iy - 1), get_z(c_ix, c_iy + 1)) {
            (Some(d), Some(u)) => (u - d) / (2.0 * self.step),
            (Some(d), None) => (z_val - d) / self.step,
            (None, Some(u)) => (u - z_val) / self.step,
            _ => 0.0,
        };

        Some((z_val, gx, gy))
    }
}

/// Top-skin pattern selected by [`choose_auto_pattern`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutoPatternChoice {
    /// Continuous 3D serpentine ribbons (fastest; best for low relief or smooth 1D waves/ramps).
    Serpentine,
    /// True topographic iso-Z contours + flat-zone serpentine (best for domes, scales, organic hills).
    Topo,
    /// Uphill-ordered continuous ridge streamlines (best for directional ridges, bark, wood grain).
    Flow,
}

#[inline]
fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Compute central-difference gradients on `grid.z_printable` plus 1-pass 3x3 Gaussian smoothing.
fn compute_smoothed_gradients(grid: &PatternGrid<'_>) -> (Vec<f64>, Vec<f64>, Vec<bool>) {
    let n = grid.nx * grid.ny;
    let mut raw_gx = vec![0.0_f64; n];
    let mut raw_gy = vec![0.0_f64; n];
    let mut has_grad = vec![false; n];
    if grid.nx < 2 || grid.ny < 2 || grid.step <= 0.0 {
        return (raw_gx, raw_gy, has_grad);
    }

    let inv_step = 1.0 / grid.step;
    let inv_two_step = 0.5 * inv_step;

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            let zc = grid.z_printable[idx];
            if !zc.is_finite() {
                continue;
            }
            let zl = if ix > 0 {
                let v = grid.z_printable[idx - 1];
                if v.is_finite() { Some(v) } else { None }
            } else {
                None
            };
            let zr = if ix + 1 < grid.nx {
                let v = grid.z_printable[idx + 1];
                if v.is_finite() { Some(v) } else { None }
            } else {
                None
            };
            let zd = if iy > 0 {
                let v = grid.z_printable[idx - grid.nx];
                if v.is_finite() { Some(v) } else { None }
            } else {
                None
            };
            let zu = if iy + 1 < grid.ny {
                let v = grid.z_printable[idx + grid.nx];
                if v.is_finite() { Some(v) } else { None }
            } else {
                None
            };

            let gx = match (zl, zr) {
                (Some(l), Some(r)) => Some((r - l) * inv_two_step),
                (Some(l), None) => Some((zc - l) * inv_step),
                (None, Some(r)) => Some((r - zc) * inv_step),
                _ => None,
            };
            let gy = match (zd, zu) {
                (Some(d), Some(u)) => Some((u - d) * inv_two_step),
                (Some(d), None) => Some((zc - d) * inv_step),
                (None, Some(u)) => Some((u - zc) * inv_step),
                _ => None,
            };

            if let (Some(x_g), Some(y_g)) = (gx, gy) {
                raw_gx[idx] = x_g;
                raw_gy[idx] = y_g;
                has_grad[idx] = true;
            }
        }
    }

    // 1-pass 3x3 binomial smoothing `[1, 2, 1]` to suppress mesh faceting noise.
    let mut sm_gx = raw_gx.clone();
    let mut sm_gy = raw_gy.clone();
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !has_grad[idx] {
                continue;
            }
            let mut sx = 0.0_f64;
            let mut sy = 0.0_f64;
            let mut w_sum = 0.0_f64;
            for dy in -1isize..=1 {
                let ny_i = iy as isize + dy;
                if ny_i < 0 || ny_i >= grid.ny as isize {
                    continue;
                }
                for dx in -1isize..=1 {
                    let nx_i = ix as isize + dx;
                    if nx_i < 0 || nx_i >= grid.nx as isize {
                        continue;
                    }
                    let n_idx = ny_i as usize * grid.nx + nx_i as usize;
                    if has_grad[n_idx] {
                        let wt = if dx == 0 && dy == 0 {
                            4.0
                        } else if dx == 0 || dy == 0 {
                            2.0
                        } else {
                            1.0
                        };
                        sx += wt * raw_gx[n_idx];
                        sy += wt * raw_gy[n_idx];
                        w_sum += wt;
                    }
                }
            }
            if w_sum > 0.0 {
                sm_gx[idx] = sx / w_sum;
                sm_gy[idx] = sy / w_sum;
            }
        }
    }

    (sm_gx, sm_gy, has_grad)
}

/// Compute global structure tensor `(jxx, jxy, jyy)` over `grid.interior_mask` cells.
fn global_structure_tensor(
    grid: &PatternGrid<'_>,
    gx: &[f64],
    gy: &[f64],
    has_grad: &[bool],
) -> (f64, f64, f64) {
    let mut jxx = 0.0_f64;
    let mut jxy = 0.0_f64;
    let mut jyy = 0.0_f64;
    for idx in 0..(grid.nx * grid.ny) {
        if !grid.interior_mask[idx] || !has_grad[idx] {
            continue;
        }
        let x = gx[idx];
        let y = gy[idx];
        jxx += x * x;
        jxy += x * y;
        jyy += y * y;
    }
    (jxx, jxy, jyy)
}

/// Dominant gradient angle (radians) and global anisotropy `[0, 1]` from the
/// structure tensor `J = sum(grad * grad^T)`.
///
/// The returned angle is **perpendicular to the dominant ridge axis**.
pub(crate) fn dominant_gradient_angle_and_anisotropy(grid: &PatternGrid<'_>) -> (f64, f64) {
    let (gx, gy, has_grad) = compute_smoothed_gradients(grid);
    let (jxx, jxy, jyy) = global_structure_tensor(grid, &gx, &gy, &has_grad);
    let tr = jxx + jyy;
    if tr <= 1e-8 {
        return (0.0, 0.0);
    }
    let diff = jxx - jyy;
    let disc = (diff * diff + 4.0 * jxy * jxy).sqrt();
    let l1 = 0.5 * (tr + disc);
    let l2 = (0.5 * (tr - disc)).max(0.0);
    let aniso = ((l1 - l2) / (l1 + l2)).clamp(0.0, 1.0);
    (0.5 * (2.0 * jxy).atan2(diff), aniso)
}

/// Preferred serpentine scanline angle (radians) for a surface:
/// - High-anisotropy 1D waves/ramps (`aniso >= 0.75`): scan along the gradient so every bead
///   climbs and descends the wave continuously (`dZ != 0`) with `dz_perp ≈ 0`.
/// - 2D domes, hills, and smooth 2D waves (`aniso < 0.75`): scan perpendicular to the dominant
///   gradient (`theta + 90°`) so every bead still curves across the 2D relief (`dZ != 0`) while
///   row-to-row steps climb uphill along the steeper axis (preventing diagonal tip self-trapping).
#[allow(dead_code)]
pub(crate) fn preferred_serpentine_angle(grid: &PatternGrid<'_>) -> f64 {
    let (theta_grad, aniso) = dominant_gradient_angle_and_anisotropy(grid);
    if aniso >= 0.75 {
        theta_grad
    } else {
        theta_grad + std::f64::consts::FRAC_PI_2
    }
}

// ============================================================================
// Pattern 1: Continuous 3D Serpentine Ribbons
// ============================================================================

/// Generate crest-aware, uphill-ordered continuous 3D serpentine ribbons clipped to
/// `grid.interior_mask`.
///
/// - When `angle_rad` is `None`, scans perpendicular to the dominant ridge axis (along the
///   principal gradient direction of the structure tensor) so adjacent lines sit at nearly
///   identical Z (`Δz_⊥ ≈ 0`), eliminating tip collisions and Z-band chopping on 1D waves/ramps.
/// - Rows are grouped into maximal monotonically uphill chains (scanning from the lowest
///   unclaimed row either forward or backward while every overlapping sample stays within
///   `0.35 * h_skin` of the chain's running Z maximum). On a dome, this produces ~2 continuous
///   uphill 3D serpentine ribbons meeting at the crest instead of a self-trapping downhill ribbon.
/// - Any row that cannot be stitched uphill is emitted as its own continuous straight-across 3D
///   stroke so the scheduler orders it valley-to-peak.
pub fn generate_serpentine_ribbons(
    grid: &PatternGrid<'_>,
    line_spacing: f64,
    angle_rad: Option<f64>,
    h_skin: f64,
) -> Vec<Vec<[f64; 2]>> {
    if grid.nx == 0
        || grid.ny == 0
        || grid.step <= 0.0
        || !line_spacing.is_finite()
        || line_spacing <= 1e-4
    {
        return Vec::new();
    }

    let (theta_grad, aniso) = dominant_gradient_angle_and_anisotropy(grid);
    let angle = angle_rad.unwrap_or_else(|| {
        if aniso >= 0.75 {
            theta_grad
        } else {
            theta_grad + std::f64::consts::FRAC_PI_2
        }
    });
    let cos_a = angle.cos();
    let sin_a = angle.sin();

    // Bounding box in rotated (u, v) coordinates over interior cells.
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !grid.z_printable[idx].is_finite() {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            let u = cx * cos_a + cy * sin_a;
            let v = -cx * sin_a + cy * cos_a;
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            v_min = v_min.min(v);
            v_max = v_max.max(v);
        }
    }
    if !u_min.is_finite() || u_max <= u_min || v_max < v_min {
        return Vec::new();
    }

    let du = (grid.step * 0.5).min(0.5 * line_spacing).clamp(0.04, 0.20);
    let min_run_len = (0.75 * line_spacing).max(0.5 * grid.step);
    let max_turnaround_len = 2.2 * line_spacing;
    let uphill_tol = (0.35 * h_skin.max(0.05)).max(0.025);

    // Check whether a turnaround link `a -> b` is short, stays inside `interior_mask`,
    // and does not step downhill by more than `0.35 * h_skin`.
    let can_stitch = |a: [f64; 2], b: [f64; 2]| -> bool {
        let len = dist2(a, b);
        if len > max_turnaround_len {
            return false;
        }
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        if !grid.in_interior(mid[0], mid[1]) {
            return false;
        }
        // Sample along the turnaround so it never bridges across a bolt hole or concave gap.
        let steps = ((len / (0.5 * grid.step)).ceil() as usize).max(2);
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let px = a[0] + t * (b[0] - a[0]);
            let py = a[1] + t * (b[1] - a[1]);
            if !grid.in_interior(px, py) {
                return false;
            }
        }
        let (Some(z0), Some(z1)) = (grid.sample_z(a[0], a[1]), grid.sample_z(b[0], b[1])) else {
            return false;
        };
        z1 - z0 >= -uphill_tol
    };

    // Extract scanline rows evenly centered in [v_min, v_max] so neither edge
    // is left with an uncovered > 1.0 * line_spacing gap.
    let v_span = (v_max - v_min).max(0.0);
    let n_rows = (v_span / line_spacing).round().max(1.0) as usize;
    let v_step = v_span / n_rows as f64;

    // Uniform `u` profile grid for crest-aware uphill chain detection.
    let du_bin = grid.step.max(0.25);
    let n_bins = (((u_max - u_min) / du_bin).ceil() as usize).max(1) + 1;

    let mut rows: Vec<Vec<[[f64; 2]; 2]>> = Vec::with_capacity(n_rows);
    let mut row_profiles: Vec<Vec<f64>> = Vec::with_capacity(n_rows);
    let mut row_mean_z: Vec<f64> = Vec::with_capacity(n_rows);

    for row_idx in 0..n_rows {
        let v = v_min + (row_idx as f64 + 0.5) * v_step;
        let mut row_segs: Vec<[[f64; 2]; 2]> = Vec::new();
        let mut row_u_runs: Vec<(f64, f64)> = Vec::new();
        let mut run_start: Option<f64> = None;
        let mut last_in = u_min;

        let mut u = u_min;
        while u <= u_max + du {
            let x = u * cos_a - v * sin_a;
            let y = u * sin_a + v * cos_a;
            if grid.in_interior(x, y) {
                if run_start.is_none() {
                    run_start = Some(u);
                }
                last_in = u;
            } else if let Some(us) = run_start.take() {
                if last_in - us >= min_run_len {
                    let p0 = [us * cos_a - v * sin_a, us * sin_a + v * cos_a];
                    let p1 = [last_in * cos_a - v * sin_a, last_in * sin_a + v * cos_a];
                    row_segs.push([p0, p1]);
                    row_u_runs.push((us, last_in));
                }
            }
            u += du;
        }
        if let Some(us) = run_start {
            if last_in - us >= min_run_len {
                let p0 = [us * cos_a - v * sin_a, us * sin_a + v * cos_a];
                let p1 = [last_in * cos_a - v * sin_a, last_in * sin_a + v * cos_a];
                row_segs.push([p0, p1]);
                row_u_runs.push((us, last_in));
            }
        }

        // Sample Z profile along active runs of this row.
        let mut profile = vec![f64::NAN; n_bins];
        let mut z_sum = 0.0_f64;
        let mut z_cnt = 0usize;
        for &(us, ue) in &row_u_runs {
            let b0 = ((us - u_min) / du_bin).floor().max(0.0) as usize;
            let b1 = (((ue - u_min) / du_bin).ceil() as usize).min(n_bins - 1);
            for b in b0..=b1 {
                let ub = (u_min + b as f64 * du_bin).clamp(us, ue);
                let x = ub * cos_a - v * sin_a;
                let y = ub * sin_a + v * cos_a;
                if let Some(zv) = grid.sample_z(x, y) {
                    profile[b] = if profile[b].is_finite() {
                        profile[b].max(zv)
                    } else {
                        zv
                    };
                    z_sum += zv;
                    z_cnt += 1;
                }
            }
        }
        row_mean_z.push(if z_cnt > 0 {
            z_sum / z_cnt as f64
        } else {
            f64::INFINITY
        });
        row_profiles.push(profile);
        rows.push(row_segs);
    }

    // Build maximal monotonically uphill chains starting from the lowest unclaimed row.
    // On a dome, this produces continuous uphill flank ribbons meeting near the crest; on a
    // 1D wave/ramp, 1 continuous uphill chain. For 2D reliefs (`aniso < 0.75`), also enforce
    // lateral nozzle-tip clearance (`~1.0 mm` along `u`) so a steep crest row never poisons
    // an entire uphill flank ribbon into self-trapping.
    let lat_bins = if aniso < 0.75 {
        (1.0 / du_bin).ceil() as usize
    } else {
        0usize
    };
    let try_extend = |start_r: usize, step: isize, claimed: &[bool]| -> Vec<usize> {
        let mut chain = vec![start_r];
        let mut chain_max_z = row_profiles[start_r].clone();
        let mut cur = start_r as isize;
        loop {
            let nxt_i = cur + step;
            if nxt_i < 0 || nxt_i >= n_rows as isize {
                break;
            }
            let nxt = nxt_i as usize;
            if claimed[nxt] {
                break;
            }
            let nxt_prof = &row_profiles[nxt];
            let mut has_overlap = false;
            let mut uphill_ok = true;
            'bin_check: for b in 0..n_bins {
                let z_nxt = nxt_prof[b];
                if !z_nxt.is_finite() {
                    continue;
                }
                if chain_max_z[b].is_finite() {
                    has_overlap = true;
                }
                let lo = b.saturating_sub(lat_bins);
                let hi = (b + lat_bins).min(n_bins - 1);
                for bp in lo..=hi {
                    let z_prev = chain_max_z[bp];
                    if z_prev.is_finite() && z_prev > z_nxt + uphill_tol {
                        uphill_ok = false;
                        break 'bin_check;
                    }
                }
            }
            if !has_overlap || !uphill_ok {
                break;
            }
            for b in 0..n_bins {
                let z_nxt = nxt_prof[b];
                if z_nxt.is_finite() {
                    chain_max_z[b] = if chain_max_z[b].is_finite() {
                        chain_max_z[b].max(z_nxt)
                    } else {
                        z_nxt
                    };
                }
            }
            chain.push(nxt);
            cur = nxt_i;
        }
        chain
    };

    let mut claimed: Vec<bool> = rows.iter().map(|r| r.is_empty()).collect();
    let mut chains: Vec<Vec<usize>> = Vec::new();

    loop {
        // Pick the unclaimed row with minimum mean Z; tie-break by outer-edge proximity so
        // flat/1D-wave surfaces start cleanly at row 0 and domes start at both outer flanks.
        let mut best_r: Option<usize> = None;
        let mut best_z = f64::INFINITY;
        let mut best_edge = usize::MAX;
        for r in 0..n_rows {
            if claimed[r] {
                continue;
            }
            let mz = row_mean_z[r];
            let edge_d = r.min(n_rows - 1 - r);
            if mz < best_z - 1e-4
                || ((mz - best_z).abs() <= 1e-4
                    && (edge_d < best_edge || (edge_d == best_edge && best_r.is_none_or(|br| r < br))))
            {
                best_z = mz;
                best_edge = edge_d;
                best_r = Some(r);
            }
        }
        let Some(r_start) = best_r else {
            break;
        };

        let fwd = try_extend(r_start, 1, &claimed);
        let bwd = try_extend(r_start, -1, &claimed);
        let chosen = if bwd.len() > fwd.len() { bwd } else { fwd };
        for &r in &chosen {
            claimed[r] = true;
        }
        chains.push(chosen);
    }

    // Hole-aware serpentine stitching within each uphill chain.
    let mut finished: Vec<Vec<[f64; 2]>> = Vec::new();

    for chain in chains {
        let mut active: Vec<Vec<[f64; 2]>> = Vec::new();

        for (step_idx, row_idx) in chain.into_iter().enumerate() {
            let row_segs = &rows[row_idx];
            let mut seg_used = vec![false; row_segs.len()];
            let mut next_active: Vec<Vec<[f64; 2]>> = Vec::new();

            for mut ribbon in active {
                let prev_end = *ribbon.last().unwrap();
                let mut best: Option<(usize, bool, f64)> = None; // (seg_idx, reversed, dist)

                for (si, seg) in row_segs.iter().enumerate() {
                    if seg_used[si] {
                        continue;
                    }
                    let d0 = dist2(prev_end, seg[0]);
                    if d0 <= max_turnaround_len && can_stitch(prev_end, seg[0]) {
                        if best.is_none_or(|(_, _, bd)| d0 < bd) {
                            best = Some((si, false, d0));
                        }
                    }
                    let d1 = dist2(prev_end, seg[1]);
                    if d1 <= max_turnaround_len && can_stitch(prev_end, seg[1]) {
                        if best.is_none_or(|(_, _, bd)| d1 < bd) {
                            best = Some((si, true, d1));
                        }
                    }
                }

                if let Some((si, reversed, _)) = best {
                    seg_used[si] = true;
                    let (enter, exit) = if reversed {
                        (row_segs[si][1], row_segs[si][0])
                    } else {
                        (row_segs[si][0], row_segs[si][1])
                    };
                    if dist2(prev_end, enter) > 1e-6 {
                        ribbon.push(enter);
                    }
                    if dist2(*ribbon.last().unwrap(), exit) > 1e-6 {
                        ribbon.push(exit);
                    }
                    next_active.push(ribbon);
                } else if ribbon.len() >= 2 {
                    finished.push(ribbon);
                }
            }

            // Start new active ribbons for any unconsumed segments on this row.
            for (si, seg) in row_segs.iter().enumerate() {
                if !seg_used[si] {
                    if step_idx % 2 == 1 {
                        next_active.push(vec![seg[1], seg[0]]);
                    } else {
                        next_active.push(vec![seg[0], seg[1]]);
                    }
                }
            }

            active = next_active;
        }

        for ribbon in active {
            if ribbon.len() >= 2 {
                finished.push(ribbon);
            }
        }
    }

    finished
}

// ============================================================================
// Pattern 2: True Topographic Iso-Z Contours + Flat-Zone Serpentine
// ============================================================================

/// Extract both closed loops and open chains at `z_printable == iso` via Marching Squares.
/// Precompute `(row_z_min, row_z_max)` for each marching-squares cell row `iy`
/// (spanning grid rows `iy` and `iy + 1`) so iso-level passes can skip rows whose
/// Z range does not bracket `iso`.
fn compute_marching_squares_row_ranges(grid: &PatternGrid<'_>) -> Vec<(f64, f64)> {
    let n_cell_rows = grid.ny.saturating_sub(1);
    if n_cell_rows == 0 || grid.nx < 2 {
        return Vec::new();
    }
    let mut grid_row_ranges = vec![(f64::INFINITY, f64::NEG_INFINITY); grid.ny];
    for iy in 0..grid.ny {
        let row = &grid.z_printable[iy * grid.nx..(iy + 1) * grid.nx];
        let mut rmin = f64::INFINITY;
        let mut rmax = f64::NEG_INFINITY;
        for &z in row {
            if z.is_finite() {
                rmin = rmin.min(z);
                rmax = rmax.max(z);
            }
        }
        grid_row_ranges[iy] = (rmin, rmax);
    }
    (0..n_cell_rows)
        .map(|iy| {
            let (min0, max0) = grid_row_ranges[iy];
            let (min1, max1) = grid_row_ranges[iy + 1];
            if !min0.is_finite() || !min1.is_finite() {
                (f64::INFINITY, f64::NEG_INFINITY)
            } else {
                (min0.min(min1), max0.max(max1))
            }
        })
        .collect()
}

fn extract_marching_squares_contours(
    grid: &PatternGrid<'_>,
    iso: f64,
    row_ranges: &[(f64, f64)],
) -> Vec<(Vec<[f64; 2]>, bool)> {
    let mut segs: Vec<[[f64; 2]; 2]> = Vec::new();
    let interp = |a: [f64; 2], b: [f64; 2], va: f64, vb: f64| -> [f64; 2] {
        let denom = vb - va;
        let t = if denom.abs() > 1e-12 {
            ((iso - va) / denom).clamp(0.0, 1.0)
        } else {
            0.5
        };
        [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
    };

    for iy in 0..grid.ny.saturating_sub(1) {
        let (row_z_min, row_z_max) = row_ranges[iy];
        if iso < row_z_min || iso > row_z_max {
            continue;
        }
        for ix in 0..grid.nx.saturating_sub(1) {
            let i00 = iy * grid.nx + ix;
            let i10 = iy * grid.nx + (ix + 1);
            let i11 = (iy + 1) * grid.nx + (ix + 1);
            let i01 = (iy + 1) * grid.nx + ix;

            let v00 = grid.z_printable[i00];
            let v10 = grid.z_printable[i10];
            let v11 = grid.z_printable[i11];
            let v01 = grid.z_printable[i01];
            if !v00.is_finite() || !v10.is_finite() || !v11.is_finite() || !v01.is_finite() {
                continue;
            }

            let b0 = if v00 >= iso { 1u8 } else { 0u8 };
            let b1 = if v10 >= iso { 2u8 } else { 0u8 };
            let b2 = if v11 >= iso { 4u8 } else { 0u8 };
            let b3 = if v01 >= iso { 8u8 } else { 0u8 };
            let case = b0 | b1 | b2 | b3;
            if case == 0 || case == 15 {
                continue;
            }

            let c00 = grid.cell_center(ix, iy);
            let c10 = grid.cell_center(ix + 1, iy);
            let c11 = grid.cell_center(ix + 1, iy + 1);
            let c01 = grid.cell_center(ix, iy + 1);
            let p00 = [c00.0, c00.1];
            let p10 = [c10.0, c10.1];
            let p11 = [c11.0, c11.1];
            let p01 = [c01.0, c01.1];

            let e0 = || interp(p00, p10, v00, v10);
            let e1 = || interp(p10, p11, v10, v11);
            let e2 = || interp(p01, p11, v01, v11);
            let e3 = || interp(p00, p01, v00, v01);

            match case {
                1 => segs.push([e3(), e0()]),
                2 => segs.push([e0(), e1()]),
                3 => segs.push([e3(), e1()]),
                4 => segs.push([e1(), e2()]),
                5 => {
                    let avg = 0.25 * (v00 + v10 + v11 + v01);
                    if avg >= iso {
                        segs.push([e3(), e2()]);
                        segs.push([e1(), e0()]);
                    } else {
                        segs.push([e3(), e0()]);
                        segs.push([e1(), e2()]);
                    }
                }
                6 => segs.push([e0(), e2()]),
                7 => segs.push([e3(), e2()]),
                8 => segs.push([e2(), e3()]),
                9 => segs.push([e2(), e0()]),
                10 => {
                    let avg = 0.25 * (v00 + v10 + v11 + v01);
                    if avg >= iso {
                        segs.push([e0(), e3()]);
                        segs.push([e2(), e1()]);
                    } else {
                        segs.push([e0(), e1()]);
                        segs.push([e2(), e3()]);
                    }
                }
                11 => segs.push([e2(), e1()]),
                12 => segs.push([e1(), e3()]),
                13 => segs.push([e1(), e0()]),
                14 => segs.push([e0(), e3()]),
                _ => {}
            }
        }
    }

    if segs.is_empty() {
        return Vec::new();
    }

    // Two-pass directed segment chainer:
    // Pass 1 chains open contours from true start vertices (in_degree == 0);
    // Pass 2 chains remaining closed loops.
    let qkey = |p: [f64; 2]| -> (i64, i64) {
        ((p[0] * 10_000.0).round() as i64, (p[1] * 10_000.0).round() as i64)
    };
    let mut start_map: HashMap<(i64, i64), Vec<usize>> = HashMap::with_capacity(segs.len());
    let mut in_deg: HashMap<(i64, i64), usize> = HashMap::with_capacity(segs.len());
    for (i, s) in segs.iter().enumerate() {
        let k0 = qkey(s[0]);
        let k1 = qkey(s[1]);
        if k0 != k1 {
            start_map.entry(k0).or_default().push(i);
            *in_deg.entry(k1).or_insert(0) += 1;
        }
    }

    let mut used = vec![false; segs.len()];
    let mut out: Vec<(Vec<[f64; 2]>, bool)> = Vec::new();

    let trace_from = |first_idx: usize,
                      used: &mut [bool],
                      start_map: &HashMap<(i64, i64), Vec<usize>>|
     -> (Vec<[f64; 2]>, bool) {
        let start_k = qkey(segs[first_idx][0]);
        let mut cur_k = qkey(segs[first_idx][1]);
        used[first_idx] = true;
        let mut chain = vec![segs[first_idx][0], segs[first_idx][1]];

        while cur_k != start_k {
            let next_idx = start_map
                .get(&cur_k)
                .and_then(|list| list.iter().copied().find(|&idx| !used[idx]));
            let Some(ni) = next_idx else {
                break;
            };
            used[ni] = true;
            let nxt_pt = segs[ni][1];
            if dist2(*chain.last().unwrap(), nxt_pt) > 1e-5 {
                chain.push(nxt_pt);
            }
            cur_k = qkey(nxt_pt);
        }

        let is_closed = cur_k == start_k && chain.len() >= 4;
        if is_closed && dist2(chain[0], *chain.last().unwrap()) < 1e-3 {
            chain.pop();
        }
        (chain, is_closed)
    };

    // Pass 1: open contours (start nodes with in-degree 0).
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        let k0 = qkey(segs[i][0]);
        let k1 = qkey(segs[i][1]);
        if k0 == k1 {
            used[i] = true;
            continue;
        }
        if in_deg.get(&k0).copied().unwrap_or(0) == 0 {
            let (chain, is_closed) = trace_from(i, &mut used, &start_map);
            if chain.len() >= 2 {
                out.push((chain, is_closed));
            }
        }
    }

    // Pass 2: closed loops (and any remaining open pieces).
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        let k0 = qkey(segs[i][0]);
        let k1 = qkey(segs[i][1]);
        if k0 == k1 {
            used[i] = true;
            continue;
        }
        let (chain, is_closed) = trace_from(i, &mut used, &start_map);
        if (is_closed && chain.len() >= 3) || (!is_closed && chain.len() >= 2) {
            out.push((chain, is_closed));
        }
    }

    out
}

/// Clip a closed or open contour polyline to `grid.interior_mask`.
fn clip_contour_to_interior(
    pts: &[[f64; 2]],
    is_closed: bool,
    grid: &PatternGrid<'_>,
) -> Vec<(Vec<[f64; 2]>, bool)> {
    let n = pts.len();
    if n < 2 {
        return Vec::new();
    }
    let inside: Vec<bool> = pts.iter().map(|p| grid.in_interior(p[0], p[1])).collect();
    if inside.iter().all(|&b| b) {
        return vec![(pts.to_vec(), is_closed)];
    }
    if inside.iter().all(|&b| !b) {
        return Vec::new();
    }

    // For a closed loop partially outside the mask, rotate to start at an outside vertex
    // so an interior arc is never split artificially at index 0.
    let mut ordered: Vec<[f64; 2]> = pts.to_vec();
    let mut ordered_in: Vec<bool> = inside;
    if is_closed {
        if let Some(out_pos) = ordered_in.iter().position(|&b| !b) {
            ordered.rotate_left(out_pos);
            ordered_in.rotate_left(out_pos);
        }
    }

    let mut pieces = Vec::new();
    let mut run: Vec<[f64; 2]> = Vec::new();
    for (p, &is_in) in ordered.into_iter().zip(ordered_in.iter()) {
        if is_in {
            run.push(p);
        } else if run.len() >= 2 {
            pieces.push((std::mem::take(&mut run), false));
        } else {
            run.clear();
        }
    }
    if run.len() >= 2 {
        pieces.push((run, false));
    }
    pieces
}

/// 1-pass Laplacian smoothing (clamped to `interior_mask`) + segment resampling.
fn smooth_and_resample_contour(
    pts: &[[f64; 2]],
    is_closed: bool,
    grid: &PatternGrid<'_>,
    max_seg_len: f64,
) -> Vec<[f64; 2]> {
    let n = pts.len();
    if (is_closed && n < 3) || (!is_closed && n < 2) {
        return Vec::new();
    }

    let mut smoothed = Vec::with_capacity(n);
    for i in 0..n {
        if !is_closed && (i == 0 || i + 1 == n) {
            smoothed.push(pts[i]);
            continue;
        }
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let cand = [
            0.25 * prev[0] + 0.5 * curr[0] + 0.25 * next[0],
            0.25 * prev[1] + 0.5 * curr[1] + 0.25 * next[1],
        ];
        if grid.in_interior(cand[0], cand[1]) {
            smoothed.push(cand);
        } else {
            smoothed.push(curr);
        }
    }

    let target_step = max_seg_len.clamp(0.15, 0.80);
    let min_keep = (0.25 * target_step).min(0.14);
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(n);
    out.push(smoothed[0]);

    let seg_count = if is_closed { n } else { n - 1 };
    for i in 0..seg_count {
        let a = smoothed[i];
        let b = smoothed[(i + 1) % n];
        let d = dist2(a, b);
        if d > target_step {
            let sub = (d / target_step).ceil() as usize;
            for k in 1..=sub {
                let t = k as f64 / sub as f64;
                let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                let is_last_open = !is_closed && i + 1 == seg_count && k == sub;
                if is_last_open || dist2(*out.last().unwrap(), p) >= min_keep {
                    out.push(p);
                }
            }
        } else {
            let is_last_open = !is_closed && i + 1 == seg_count;
            let is_closing = is_closed && i + 1 == seg_count;
            if is_last_open {
                if dist2(*out.last().unwrap(), b) > 1e-6 {
                    out.push(b);
                }
            } else if !is_closing && dist2(*out.last().unwrap(), b) >= min_keep {
                out.push(b);
            }
        }
    }

    if is_closed && out.len() >= 2 && dist2(out[0], *out.last().unwrap()) < min_keep {
        out.pop();
    }
    out
}

/// 3D spatial hash for fast nearest-neighbor queries on kept contour points.
struct SpatialHash3D {
    cell: f64,
    buckets: HashMap<(i32, i32, i32), Vec<[f64; 3]>>,
}

impl SpatialHash3D {
    fn new(cell: f64) -> Self {
        Self {
            cell: cell.max(0.1),
            buckets: HashMap::new(),
        }
    }

    #[inline]
    fn key(&self, p: [f64; 3]) -> (i32, i32, i32) {
        (
            (p[0] / self.cell).floor() as i32,
            (p[1] / self.cell).floor() as i32,
            (p[2] / self.cell).floor() as i32,
        )
    }

    fn insert(&mut self, p: [f64; 3]) {
        let k = self.key(p);
        self.buckets.entry(k).or_default().push(p);
    }

    fn nearest_dist(&self, p: [f64; 3], search_radius_cells: i32) -> f64 {
        let (kx, ky, kz) = self.key(p);
        let mut best_sq = f64::INFINITY;
        for dz in -search_radius_cells..=search_radius_cells {
            for dy in -search_radius_cells..=search_radius_cells {
                for dx in -search_radius_cells..=search_radius_cells {
                    if let Some(bucket) = self.buckets.get(&(kx + dx, ky + dy, kz + dz)) {
                        for &q in bucket {
                            let rx = p[0] - q[0];
                            let ry = p[1] - q[1];
                            let rz = p[2] - q[2];
                            let d2 = rx * rx + ry * ry + rz * rz;
                            if d2 < best_sq {
                                best_sq = d2;
                            }
                        }
                    }
                }
            }
        }
        best_sq.sqrt()
    }
}

fn polyline_length(pts: &[[f64; 2]], is_closed: bool) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut len: f64 = pts.windows(2).map(|w| dist2(w[0], w[1])).sum();
    if is_closed && pts.len() >= 3 {
        len += dist2(*pts.last().unwrap(), pts[0]);
    }
    len
}

/// Generate true topographic iso-Z contours directly on `grid.z_printable`,
/// plus serpentine fill for flat plateaus, valleys, and uncovered pockets.
///
/// - Extracts iso-Z contours strictly bottom-to-top using multi-pass adaptive 3D spacing
///   (`>= 0.78 * w0` 3D surface separation) on sloped regions (`|∇z| >= tan(7°)`).
/// - Builds a `flat_uncovered_mask` for flat plateaus/valleys or cells farther than `1.25 * w0`
///   from any extracted contour, and fills them cleanly with [`generate_serpentine_ribbons`].
/// - Returns `(polyline, is_closed)` ordered strictly bottom-to-top by elevation.
pub fn generate_topo_contours(
    grid: &PatternGrid<'_>,
    w0: f64,
    max_seg_len_mm: f64,
    h_skin: f64,
) -> Vec<(Vec<[f64; 2]>, bool)> {
    if grid.nx == 0 || grid.ny == 0 || grid.step <= 0.0 || !w0.is_finite() || w0 <= 1e-4 {
        return Vec::new();
    }

    let min_slope_tan = 7.0_f64.to_radians().tan(); // ~0.1228
    let (sm_gx, sm_gy, has_grad) = compute_smoothed_gradients(grid);

    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for idx in 0..(grid.nx * grid.ny) {
        if grid.interior_mask[idx] && grid.z_printable[idx].is_finite() {
            let z = grid.z_printable[idx];
            z_min = z_min.min(z);
            z_max = z_max.max(z);
        }
    }
    if !z_min.is_finite() || !z_max.is_finite() {
        return Vec::new();
    }

    let relief = (z_max - z_min).max(0.0);
    let mut tagged_paths: Vec<(f64, Vec<[f64; 2]>, bool)> = Vec::new();
    let mut occ = SpatialHash3D::new(w0.max(0.25));

    // Helper: local slope magnitude at (x, y) from smoothed gradient field.
    let slope_at = |x: f64, y: f64| -> f64 {
        grid.xy_to_cell(x, y).map_or(0.0, |(ix, iy)| {
            let idx = iy * grid.nx + ix;
            if has_grad[idx] {
                sm_gx[idx].hypot(sm_gy[idx])
            } else {
                0.0
            }
        })
    };

    // Multi-pass adaptive iso-Z extraction: march at fine `dz_fine` from `z_min` to `z_max`
    // and keep contours / arcs spaced at least `0.78 * w0` in 3D from previously kept contours.
    if relief >= 0.04 {
        let sin_min_slope = min_slope_tan / (1.0 + min_slope_tan * min_slope_tan).sqrt();
        let dz_fine = (w0 * sin_min_slope * 0.85).clamp(0.025, 0.08);
        let n_levels = ((relief / dz_fine).ceil() as usize).clamp(1, 400);
        let dz_step = relief / (n_levels as f64 + 1.0);
        let min_3d_sep = 0.78 * w0;
        let min_contour_len = 1.8 * w0;

        let row_ranges = compute_marching_squares_row_ranges(grid);

        for li in 1..=n_levels {
            let iso = z_min + li as f64 * dz_step;
            let raw_contours = extract_marching_squares_contours(grid, iso, &row_ranges);

            for (raw_pts, raw_closed) in raw_contours {
                let clipped = clip_contour_to_interior(&raw_pts, raw_closed, grid);
                for (c_pts, c_closed) in clipped {
                    let clean = smooth_and_resample_contour(&c_pts, c_closed, grid, max_seg_len_mm);
                    if (c_closed && clean.len() < 3) || (!c_closed && clean.len() < 2) {
                        continue;
                    }

                    // Evaluate per-vertex 3D distance to already-kept contours and local slope.
                    let mut dists = Vec::with_capacity(clean.len());
                    let mut sloped_count = 0usize;
                    for &p in &clean {
                        let d = occ.nearest_dist([p[0], p[1], iso], 2);
                        dists.push(d);
                        if slope_at(p[0], p[1]) >= min_slope_tan * 0.85 {
                            sloped_count += 1;
                        }
                    }

                    // Skip contours that live almost entirely on flat plateaus/valleys.
                    if sloped_count * 4 < clean.len() {
                        continue;
                    }

                    let mut accepted_pieces: Vec<(Vec<[f64; 2]>, bool)> = Vec::new();
                    if c_closed {
                        let min_d = dists.iter().copied().fold(f64::INFINITY, f64::min);
                        let max_d = dists.iter().copied().fold(0.0_f64, f64::max);
                        let well_spaced = dists.iter().filter(|&&d| d >= min_3d_sep).count();
                        if min_d >= 0.72 * w0 && well_spaced * 5 >= clean.len() * 4 {
                            // Keep the entire closed ring unbroken!
                            accepted_pieces.push((clean, true));
                        } else if max_d >= 1.35 * w0 && well_spaced >= 2 {
                            // Genuinely asymmetric slope: insert adaptive open arcs on the wide side
                            // without prematurely shattering symmetric rings on earlier Z levels.
                            let mut rot_pts = clean;
                            let mut rot_keep: Vec<bool> = dists
                                .iter()
                                .zip(rot_pts.iter())
                                .map(|(&d, &p)| {
                                    d >= min_3d_sep && slope_at(p[0], p[1]) >= min_slope_tan * 0.75
                                })
                                .collect();
                            if let Some(false_pos) = rot_keep.iter().position(|&k| !k) {
                                rot_pts.rotate_left(false_pos);
                                rot_keep.rotate_left(false_pos);
                            }
                            let mut run = Vec::new();
                            for (p, &keep) in rot_pts.into_iter().zip(rot_keep.iter()) {
                                if keep {
                                    run.push(p);
                                } else if run.len() >= 2 {
                                    accepted_pieces.push((std::mem::take(&mut run), false));
                                } else {
                                    run.clear();
                                }
                            }
                            if run.len() >= 2 {
                                accepted_pieces.push((run, false));
                            }
                        }
                    } else {
                        let mut run = Vec::new();
                        for (p, &d) in clean.into_iter().zip(dists.iter()) {
                            let keep =
                                d >= min_3d_sep && slope_at(p[0], p[1]) >= min_slope_tan * 0.75;
                            if keep {
                                run.push(p);
                            } else if run.len() >= 2 {
                                accepted_pieces.push((std::mem::take(&mut run), false));
                            } else {
                                run.clear();
                            }
                        }
                        if run.len() >= 2 {
                            accepted_pieces.push((run, false));
                        }
                    }

                    for (piece, is_closed) in accepted_pieces {
                        if polyline_length(&piece, is_closed) < min_contour_len {
                            continue;
                        }
                        // Stamp dense 3D points along the accepted contour into the occupancy hash.
                        let seg_cnt = if is_closed { piece.len() } else { piece.len() - 1 };
                        for i in 0..seg_cnt {
                            let a = piece[i];
                            let b = piece[(i + 1) % piece.len()];
                            let l = dist2(a, b);
                            let sub = ((l / (0.35 * w0)).ceil() as usize).max(1);
                            for s in 0..=sub {
                                let t = s as f64 / sub as f64;
                                occ.insert([
                                    a[0] + t * (b[0] - a[0]),
                                    a[1] + t * (b[1] - a[1]),
                                    iso,
                                ]);
                            }
                        }
                        tagged_paths.push((iso, piece, is_closed));
                    }
                }
            }
        }
    }

    // Build `flat_uncovered_mask` for flat plateaus/valleys or cells farther than `1.25 * w0`
    // from any extracted iso-Z contour, and fill them with continuous serpentine ribbons.
    let n_cells = grid.nx * grid.ny;
    let mut flat_uncovered_mask = vec![false; n_cells];
    let mut has_uncovered_pocket = false;
    let mut cell_dists = vec![f64::INFINITY; n_cells];

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !grid.z_printable[idx].is_finite() {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            let cz = grid.z_printable[idx];
            let d = if occ.buckets.is_empty() {
                f64::INFINITY
            } else {
                occ.nearest_dist([cx, cy, cz], 2)
            };
            cell_dists[idx] = d;
            let slope = if has_grad[idx] {
                sm_gx[idx].hypot(sm_gy[idx])
            } else {
                0.0
            };
            if d > 1.25 * w0 || (slope < min_slope_tan && d > 0.90 * w0) {
                has_uncovered_pocket = true;
            }
        }
    }

    if has_uncovered_pocket {
        // Allow serpentine fill to approach within `0.55 * w0` of kept iso-Z contours so
        // the first serpentine row (inset by ~0.5 * w0) lands ~1.0 * w0 from the last contour.
        for idx in 0..n_cells {
            if grid.interior_mask[idx]
                && grid.z_printable[idx].is_finite()
                && cell_dists[idx] > 0.55 * w0
            {
                flat_uncovered_mask[idx] = true;
            }
        }

        let flat_grid = grid.with_mask(&flat_uncovered_mask);
        let ribbons = generate_serpentine_ribbons(&flat_grid, w0, None, h_skin);
        for ribbon in ribbons {
            if ribbon.len() < 2 {
                continue;
            }
            let mut z_sum = 0.0_f64;
            let mut z_cnt = 0usize;
            for &p in &ribbon {
                if let Some(z) = grid.sample_z(p[0], p[1]) {
                    z_sum += z;
                    z_cnt += 1;
                }
            }
            let mean_z = if z_cnt > 0 {
                z_sum / z_cnt as f64
            } else {
                z_min
            };
            tagged_paths.push((mean_z, ribbon, false));
        }
    }

    // Order strictly bottom-to-top by elevation.
    tagged_paths.sort_by(|a, b| a.0.total_cmp(&b.0));
    tagged_paths
        .into_iter()
        .map(|(_, pts, is_closed)| (pts, is_closed))
        .collect()
}

// ============================================================================
// Pattern 3: Uphill-Ordered Continuous Ridge Streamlines
// ============================================================================

/// Generate uphill-ordered continuous ridge-following RK2 streamlines with adaptive line widths.
///
/// - Computes a smoothed 3D ridge tangent field (perpendicular to `∇z` on steep flanks
///   `|∇z| >= 0.22`, smoothly blended with a 7x7 Gaussian local structure-tensor minor
///   eigenvector on gentle crests, valleys, and domes `|∇z| < 0.22`).
/// - Traces RK2 streamlines with a damped Newton elevation-projection step on steep flanks
///   (`|∇z| >= 0.22`) to eliminate Z-drift along winding ridges while preserving true 3D `dZ`
///   climb on gentle regions (`|∇z| < 0.22`).
/// - Applies a `0.80 * w0` spacing guard (`seed_sep = 0.92 * w0`), filters tiny `< 2.2 * w0`
///   stubs, computes smooth rate-limited adaptive widths in `[0.88 * w0, 1.30 * w0]`, and orders
///   streamlines bottom-to-top by elevation (valley → flank → ridge crest).
pub fn generate_uphill_streamlines(
    grid: &PatternGrid<'_>,
    w0: f64,
    max_seg_len_mm: f64,
) -> Vec<(Vec<[f64; 2]>, Vec<f64>)> {
    if grid.nx == 0 || grid.ny == 0 || grid.step <= 0.0 || !w0.is_finite() || w0 <= 1e-4 {
        return Vec::new();
    }

    let n_cells = grid.nx * grid.ny;
    let (sm_gx, sm_gy, has_grad) = compute_smoothed_gradients(grid);
    let (gjxx, gjxy, gjyy) = global_structure_tensor(grid, &sm_gx, &sm_gy, &has_grad);

    // Global ridge tangent = minor eigenvector of global structure tensor (along dominant ridge axis).
    let global_grad_rad = if gjxx + gjyy > 1e-8 {
        0.5 * (2.0 * gjxy).atan2(gjxx - gjyy)
    } else {
        0.0
    };
    let global_ridge_t = [-global_grad_rad.sin(), global_grad_rad.cos()];

    // Precompute per-cell smoothed 7x7 Gaussian-weighted local structure tensor `(t_xx, t_xy, t_yy)`.
    // On steep flanks (`|∇z| >= 0.22`), tracing perpendicular to `∇z` with elevation projection
    // eliminates Z-drift and 35° side-slope mutual-trapping cycles. On gentle ridge peaks/crests
    // (`|∇z| < 0.22`), `∇z` orbits 360° around local maxima (causing concentric ovals), whereas
    // the 7x7 structure tensor's minor eigenvector points smoothly along the ridge spine right
    // across the peak — eliminating peak concentric ovals while preserving true 3D `dZ` climb!
    let mut t_xx = vec![0.0_f64; n_cells];
    let mut t_xy = vec![0.0_f64; n_cells];
    let mut t_yy = vec![0.0_f64; n_cells];
    const G7: [f64; 7] = [1.0, 6.0, 15.0, 20.0, 15.0, 6.0, 1.0];
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.z_printable[idx].is_finite() {
                continue;
            }
            let mut jxx = 0.0_f64;
            let mut jxy = 0.0_f64;
            let mut jyy = 0.0_f64;
            for dy in -3isize..=3 {
                let ny_i = iy as isize + dy;
                if ny_i < 0 || ny_i >= grid.ny as isize {
                    continue;
                }
                let wy = G7[(dy + 3) as usize];
                for dx in -3isize..=3 {
                    let nx_i = ix as isize + dx;
                    if nx_i < 0 || nx_i >= grid.nx as isize {
                        continue;
                    }
                    let n_idx = ny_i as usize * grid.nx + nx_i as usize;
                    if has_grad[n_idx] {
                        let w = wy * G7[(dx + 3) as usize];
                        let gx = sm_gx[n_idx];
                        let gy = sm_gy[n_idx];
                        jxx += w * gx * gx;
                        jxy += w * gx * gy;
                        jyy += w * gy * gy;
                    }
                }
            }
            t_xx[idx] = jxx;
            t_xy[idx] = jxy;
            t_yy[idx] = jyy;
        }
    }

    let sample_tangent = |x: f64, y: f64, prev_dir: Option<[f64; 2]>| -> [f64; 2] {
        let Some((ix, iy)) = grid.xy_to_cell(x, y) else {
            return prev_dir.unwrap_or(global_ridge_t);
        };
        let idx = iy * grid.nx + ix;
        let gx = sm_gx[idx];
        let gy = sm_gy[idx];
        let mag = gx.hypot(gy);

        // Smoothed local ridge-spine tangent from 7x7 structure tensor (no peak singularity).
        let tr = t_xx[idx] + t_yy[idx];
        let mut t_spine = if tr > 1e-4 {
            let theta_g = 0.5 * (2.0 * t_xy[idx]).atan2(t_xx[idx] - t_yy[idx]);
            [-theta_g.sin(), theta_g.cos()]
        } else {
            prev_dir.unwrap_or(global_ridge_t)
        };
        if let Some(pd) = prev_dir {
            if t_spine[0] * pd[0] + t_spine[1] * pd[1] < 0.0 {
                t_spine = [-t_spine[0], -t_spine[1]];
            }
        }

        // Smooth blend: use `t_spine` on gentle crests/peaks (`mag <= 0.14`, <= 8°) to eliminate
        // concentric peak ovals; blend smoothly to iso-Z flank flow (`[-gy/mag, gx/mag]`) by
        // `mag >= 0.22` (>= 12.4°) so steep flanks align with the Newton elevation projection.
        let mut t = if !has_grad[idx] || mag <= 0.14 {
            t_spine
        } else {
            let mut t_iso = [-gy / mag, gx / mag];
            if let Some(pd) = prev_dir {
                if t_iso[0] * pd[0] + t_iso[1] * pd[1] < 0.0 {
                    t_iso = [-t_iso[0], -t_iso[1]];
                }
            } else if t_iso[0] * t_spine[0] + t_iso[1] * t_spine[1] < 0.0 {
                t_iso = [-t_iso[0], -t_iso[1]];
            }
            if mag >= 0.22 {
                t_iso
            } else {
                let alpha = (mag - 0.14) / (0.22 - 0.14);
                let bx = (1.0 - alpha) * t_spine[0] + alpha * t_iso[0];
                let by = (1.0 - alpha) * t_spine[1] + alpha * t_iso[1];
                let bl = bx.hypot(by);
                if bl > 1e-6 {
                    [bx / bl, by / bl]
                } else {
                    t_spine
                }
            }
        };
        if let Some(pd) = prev_dir {
            if t[0] * pd[0] + t[1] * pd[1] < 0.0 {
                t = [-t[0], -t[1]];
            }
        }
        t
    };

    // Spatial hash for O(1) spacing guard & adaptive width queries.
    let hash_cell = w0.max(0.25);
    let mut occ_hash: HashMap<(i32, i32), Vec<(u32, [f64; 2])>> = HashMap::new();
    let hkey = |p: [f64; 2]| -> (i32, i32) {
        (
            (p[0] / hash_cell).floor() as i32,
            (p[1] / hash_cell).floor() as i32,
        )
    };
    let nearest_other_dist = |occ: &HashMap<(i32, i32), Vec<(u32, [f64; 2])>>,
                              p: [f64; 2],
                              exclude_sid: Option<u32>|
     -> f64 {
        let (hx, hy) = hkey(p);
        let mut best_sq = f64::INFINITY;
        for dy in -2..=2 {
            for dx in -2..=2 {
                if let Some(bucket) = occ.get(&(hx + dx, hy + dy)) {
                    for &(sid, q) in bucket {
                        if exclude_sid == Some(sid) {
                            continue;
                        }
                        let rx = p[0] - q[0];
                        let ry = p[1] - q[1];
                        let d2 = rx * rx + ry * ry;
                        if d2 < best_sq {
                            best_sq = d2;
                        }
                    }
                }
            }
        }
        best_sq.sqrt()
    };

    // Collect candidate seeds inside `interior_mask`, sorted lowest Z → highest Z so valleys
    // seed first and flanks/crests build uphill.
    let seed_stride = ((0.85 * w0) / grid.step).round().max(1.0) as usize;
    let mut seeds: Vec<(f64, [f64; 2])> = Vec::new();
    let mut iy = 0;
    while iy < grid.ny {
        let mut ix = 0;
        while ix < grid.nx {
            let idx = iy * grid.nx + ix;
            if grid.interior_mask[idx] && grid.z_printable[idx].is_finite() {
                let (cx, cy) = grid.cell_center(ix, iy);
                seeds.push((grid.z_printable[idx], [cx, cy]));
            }
            ix += seed_stride;
        }
        iy += seed_stride;
    }
    seeds.sort_by(|a, b| a.0.total_cmp(&b.0));

    let ds = (0.5 * w0).min(max_seg_len_mm.max(0.15)).clamp(0.10, 0.50);
    // Jobard-Lefer hysteresis (`min_sep < seed_sep`): seed at `0.92 * w0` for watertight
    // ~1.00x volumetric top-skin fill while letting active streamlines narrow smoothly down to
    // `0.80 * w0` without overlapping blobs or pinching off into short stubs.
    let min_sep = 0.80 * w0;
    let seed_sep = 0.92 * w0;
    let max_steps = ((200.0 / ds).ceil() as usize).clamp(120, 600);

    let mut streamlines: Vec<(u32, f64, Vec<[f64; 2]>)> = Vec::new();
    let mut next_sid: u32 = 1;

    for (_, seed) in seeds {
        if nearest_other_dist(&occ_hash, seed, None) < seed_sep {
            continue;
        }
        let sid = next_sid;
        let t_init = sample_tangent(seed[0], seed[1], None);
        let z_seed = grid.sample_z(seed[0], seed[1]).unwrap_or(0.0);

        let trace_dir = |start_dir: [f64; 2], other_branch: &[[f64; 2]]| -> Vec<[f64; 2]> {
            let mut pts = Vec::new();
            let mut cur = seed;
            let mut dir = start_dir;
            let mut z_target = z_seed;
            for _ in 0..max_steps {
                let t0 = sample_tangent(cur[0], cur[1], Some(dir));
                let mid = [cur[0] + 0.5 * ds * t0[0], cur[1] + 0.5 * ds * t0[1]];
                let t_mid = sample_tangent(mid[0], mid[1], Some(t0));
                if t_mid[0] * dir[0] + t_mid[1] * dir[1] < 0.25 {
                    break;
                }
                let mut nxt = [cur[0] + ds * t_mid[0], cur[1] + ds * t_mid[1]];
                if !grid.in_interior(nxt[0], nxt[1]) {
                    break;
                }
                // Elevation-projected steep-flank tracing: lock `z_target` on steep flanks
                // (`|∇z| >= 0.22`) and apply a damped Newton step back onto `z == z_target`
                // so winding 30°–35° ridges accumulate zero Z-drift; on gentle crests, valleys,
                // and domes (`|∇z| < 0.22`), smoothly track `z_cur` to preserve true 3D climb.
                if let Some((z_cur, gx, gy)) = grid.sample_z_and_grad(nxt[0], nxt[1]) {
                    let grad_mag = gx.hypot(gy);
                    if grad_mag >= 0.22 {
                        let dz_err = z_cur - z_target;
                        if dz_err.abs() > 0.005 {
                            let delta = (dz_err / grad_mag).clamp(-0.35 * ds, 0.35 * ds);
                            let cand = [
                                nxt[0] - delta * (gx / grad_mag),
                                nxt[1] - delta * (gy / grad_mag),
                            ];
                            if grid.in_interior(cand[0], cand[1])
                                && grid
                                    .sample_z(cand[0], cand[1])
                                    .is_some_and(|z_cand| (z_cand - z_target).abs() < dz_err.abs())
                            {
                                nxt = cand;
                            }
                        }
                    } else {
                        z_target = z_cur;
                    }
                }
                if nearest_other_dist(&occ_hash, nxt, Some(sid)) < min_sep {
                    break;
                }
                if other_branch.len() > 4
                    && other_branch[4..].iter().any(|&q| dist2(q, nxt) < min_sep)
                {
                    break;
                }
                if pts.len() > 3
                    && pts[..pts.len() - 3]
                        .iter()
                        .any(|&q| dist2(q, nxt) < min_sep)
                {
                    break;
                }
                pts.push(nxt);
                cur = nxt;
                dir = t_mid;
            }
            pts
        };

        let mut back = trace_dir([-t_init[0], -t_init[1]], &[]);
        let fwd = trace_dir(t_init, &back);
        back.reverse();
        back.push(seed);
        back.extend(fwd);

        let arc_len: f64 = back.windows(2).map(|w| dist2(w[0], w[1])).sum();
        if back.len() >= 3 && arc_len >= 2.2 * w0 {
            let mut z_sum = 0.0_f64;
            let mut z_cnt = 0usize;
            for &p in &back {
                occ_hash.entry(hkey(p)).or_default().push((sid, p));
                if let Some(z) = grid.sample_z(p[0], p[1]) {
                    z_sum += z;
                    z_cnt += 1;
                }
            }
            let mean_z = if z_cnt > 0 {
                z_sum / z_cnt as f64
            } else {
                0.0
            };
            streamlines.push((sid, mean_z, back));
            next_sid += 1;
        }
    }

    // Order streamlines strictly bottom-to-top by mean elevation.
    streamlines.sort_by(|a, b| a.1.total_cmp(&b.1));

    // Compute smooth adaptive line width per vertex in `[0.68 * w0, 1.42 * w0]`.
    let w_min = 0.68 * w0;
    let w_max = 1.42 * w0;
    let max_dw_per_mm = 0.08;
    let mut out = Vec::with_capacity(streamlines.len());

    for (sid, _, pts) in streamlines {
        let mut widths: Vec<f64> = pts
            .iter()
            .map(|&p| {
                let d_nbr = nearest_other_dist(&occ_hash, p, Some(sid));
                if d_nbr.is_finite() && d_nbr < 2.2 * w0 {
                    d_nbr.clamp(w_min, w_max)
                } else {
                    w0.clamp(w_min, w_max)
                }
            })
            .collect();

        // Forward/backward rate-limit + 1-pass smoothing to prevent volumetric flow-slew spikes.
        for i in 1..widths.len() {
            let max_dw = max_dw_per_mm * dist2(pts[i - 1], pts[i]);
            widths[i] = widths[i]
                .clamp(widths[i - 1] - max_dw, widths[i - 1] + max_dw)
                .clamp(w_min, w_max);
        }
        for i in (0..widths.len().saturating_sub(1)).rev() {
            let max_dw = max_dw_per_mm * dist2(pts[i], pts[i + 1]);
            widths[i] = widths[i]
                .clamp(widths[i + 1] - max_dw, widths[i + 1] + max_dw)
                .clamp(w_min, w_max);
        }
        if widths.len() >= 3 {
            let orig = widths.clone();
            for i in 1..(widths.len() - 1) {
                widths[i] = (0.25 * orig[i - 1] + 0.5 * orig[i] + 0.25 * orig[i + 1])
                    .clamp(w_min, w_max);
            }
        }
        out.push((pts, widths));
    }

    out
}

// ============================================================================
// Pattern 4: Smart Auto-Selector
// ============================================================================

/// Automatically choose the best top-skin pattern from the surface heightfield geometry:
///
/// - Low relief (`relief < 0.35 mm`) or smooth 1D wave/ramp → [`AutoPatternChoice::Serpentine`]
/// - High-frequency directional ridges / Bark / wood grain → [`AutoPatternChoice::Flow`]
/// - Isotropic domes / multi-peak scales / organic hills → [`AutoPatternChoice::Topo`]
pub fn choose_auto_pattern(grid: &PatternGrid<'_>) -> AutoPatternChoice {
    if grid.nx == 0 || grid.ny == 0 || grid.step <= 0.0 {
        return AutoPatternChoice::Serpentine;
    }

    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut peak_z = f64::NEG_INFINITY;
    let mut peak_xy = [0.0_f64; 2];
    let mut sum_x = 0.0_f64;
    let mut sum_y = 0.0_f64;
    let mut valid_cnt = 0usize;

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !grid.z_printable[idx].is_finite() {
                continue;
            }
            let z = grid.z_printable[idx];
            z_min = z_min.min(z);
            z_max = z_max.max(z);
            let (cx, cy) = grid.cell_center(ix, iy);
            sum_x += cx;
            sum_y += cy;
            valid_cnt += 1;
            if z > peak_z {
                peak_z = z;
                peak_xy = [cx, cy];
            }
        }
    }

    if valid_cnt == 0 {
        return AutoPatternChoice::Serpentine;
    }
    let relief = (z_max - z_min).max(0.0);
    if relief < 0.35 {
        return AutoPatternChoice::Serpentine;
    }

    let (sm_gx, sm_gy, has_grad) = compute_smoothed_gradients(grid);
    let (jxx, jxy, jyy) = global_structure_tensor(grid, &sm_gx, &sm_gy, &has_grad);
    let g_trace = jxx + jyy;
    if g_trace <= 1e-8 {
        return AutoPatternChoice::Serpentine;
    }

    let g_diff = jxx - jyy;
    let g_disc = (g_diff * g_diff + 4.0 * jxy * jxy).sqrt();
    let gl1 = 0.5 * (g_trace + g_disc);
    let gl2 = (0.5 * (g_trace - g_disc)).max(0.0);
    let global_anisotropy = ((gl1 - gl2) / (gl1 + gl2)).clamp(0.0, 1.0);

    // Compute dominant gradient unit vector and surface frequency ratio along it.
    let theta_g = 0.5 * (2.0 * jxy).atan2(jxx - jyy);
    let dg = [theta_g.cos(), theta_g.sin()];
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut slope_along_sum = 0.0_f64;
    let mut slope_along_cnt = 0usize;
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !has_grad[idx] {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            let u = cx * dg[0] + cy * dg[1];
            u_min = u_min.min(u);
            u_max = u_max.max(u);
            slope_along_sum += (sm_gx[idx] * dg[0] + sm_gy[idx] * dg[1]).abs();
            slope_along_cnt += 1;
        }
    }
    let span_u = (u_max - u_min).max(grid.step);
    let mean_abs_slope_u = if slope_along_cnt > 0 {
        slope_along_sum / slope_along_cnt as f64
    } else {
        0.0
    };
    // For a ramp: ~0.5; for a 1-cycle smooth sine wave: ~1.0; for 5+ parallel ridges: >= 3.0.
    let freq_ratio = (mean_abs_slope_u * span_u) / (2.0 * relief);

    // Smooth 1D wave or ramp: overwhelmingly unidirectional gradient + low spatial frequency.
    if global_anisotropy >= 0.88 && freq_ratio <= 2.2 {
        return AutoPatternChoice::Serpentine;
    }

    // Local 5x5 structure-tensor coherence.
    let mut coh_sum = 0.0_f64;
    let mut coh_cnt = 0usize;
    for iy in 2..grid.ny.saturating_sub(2) {
        for ix in 2..grid.nx.saturating_sub(2) {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !has_grad[idx] {
                continue;
            }
            let mut lxx = 0.0_f64;
            let mut lxy = 0.0_f64;
            let mut lyy = 0.0_f64;
            let mut w_cnt = 0usize;
            for dy in -2isize..=2 {
                for dx in -2isize..=2 {
                    let n_idx = (iy as isize + dy) as usize * grid.nx + (ix as isize + dx) as usize;
                    if has_grad[n_idx] {
                        let gx = sm_gx[n_idx];
                        let gy = sm_gy[n_idx];
                        lxx += gx * gx;
                        lxy += gx * gy;
                        lyy += gy * gy;
                        w_cnt += 1;
                    }
                }
            }
            let tr = lxx + lyy;
            if w_cnt >= 5 && tr > 1e-6 {
                let d = lxx - lyy;
                let disc = (d * d + 4.0 * lxy * lxy).sqrt();
                let l1 = 0.5 * (tr + disc);
                let l2 = (0.5 * (tr - disc)).max(0.0);
                coh_sum += ((l1 - l2) / (l1 + l2)).clamp(0.0, 1.0);
                coh_cnt += 1;
            }
        }
    }
    let local_coherence = if coh_cnt > 0 {
        coh_sum / coh_cnt as f64
    } else {
        global_anisotropy
    };

    // Radial score around peak and centroid (high on domes / radial bowls).
    let centroid_xy = [sum_x / valid_cnt as f64, sum_y / valid_cnt as f64];
    let radial_about = |center: [f64; 2]| -> f64 {
        let mut r_sum = 0.0_f64;
        let mut r_cnt = 0usize;
        let min_r = 1.5 * grid.step;
        for iy in 0..grid.ny {
            for ix in 0..grid.nx {
                let idx = iy * grid.nx + ix;
                if !grid.interior_mask[idx] || !has_grad[idx] {
                    continue;
                }
                let gx = sm_gx[idx];
                let gy = sm_gy[idx];
                let g_mag = gx.hypot(gy);
                if g_mag < 0.025 {
                    continue;
                }
                let (cx, cy) = grid.cell_center(ix, iy);
                let rx = cx - center[0];
                let ry = cy - center[1];
                let r_mag = rx.hypot(ry);
                if r_mag < min_r {
                    continue;
                }
                r_sum += (gx * rx + gy * ry) / (g_mag * r_mag);
                r_cnt += 1;
            }
        }
        if r_cnt > 0 {
            (r_sum / r_cnt as f64).abs()
        } else {
            0.0
        }
    };
    let radial_score = radial_about(peak_xy).max(radial_about(centroid_xy));

    // Radial domes (including elliptical domes with high anisotropy) -> true 3D uphill Serpentine.
    if radial_score >= 0.55 {
        return AutoPatternChoice::Serpentine;
    }

    // Directional ridges / Bark / curved wood grain -> Flow (elevation-locked streamlines).
    if global_anisotropy >= 0.32 {
        return AutoPatternChoice::Flow;
    }
    // Deep multi-peak isotropic reliefs (e.g., dragon scales, dimples) -> continuous helical
    // T(x, y) field ribbons (`Topo`), which spiralize each peak cleanly with fewer strokes.
    if local_coherence >= 0.60
        && (local_coherence - global_anisotropy) >= 0.25
        && radial_score < 0.45
    {
        if relief >= 0.80 && global_anisotropy < 0.25 {
            return AutoPatternChoice::Topo;
        }
        return AutoPatternChoice::Flow;
    }

    // Isotropic domes, multi-peak scales, organic hills -> true 3D uphill Serpentine
    // (explicit `--conformal-pattern contour` remains available for planar iso-Z Topo rings).
    AutoPatternChoice::Serpentine
}

// ============================================================================
// Pattern 5: Scalar Print-Time Field T(x, y) + Continuous Helical/Serpentine Linker
// ============================================================================

/// Light 3x3 binomial Gaussian smoothing of `grid.z_printable` over finite cells.
fn smooth_heightfield(grid: &PatternGrid<'_>, passes: usize) -> Vec<f64> {
    let n = grid.nx * grid.ny;
    let mut cur = grid.z_printable.to_vec();
    let mut next = cur.clone();
    for _ in 0..passes {
        for iy in 0..grid.ny {
            for ix in 0..grid.nx {
                let idx = iy * grid.nx + ix;
                if !cur[idx].is_finite() {
                    next[idx] = f64::NAN;
                    continue;
                }
                let mut sum = 0.0_f64;
                let mut w_sum = 0.0_f64;
                for dy in -1isize..=1 {
                    let ny_i = iy as isize + dy;
                    if ny_i < 0 || ny_i >= grid.ny as isize {
                        continue;
                    }
                    for dx in -1isize..=1 {
                        let nx_i = ix as isize + dx;
                        if nx_i < 0 || nx_i >= grid.nx as isize {
                            continue;
                        }
                        let n_idx = ny_i as usize * grid.nx + nx_i as usize;
                        let zv = cur[n_idx];
                        if zv.is_finite() {
                            let wt = if dx == 0 && dy == 0 {
                                4.0
                            } else if dx == 0 || dy == 0 {
                                2.0
                            } else {
                                1.0
                            };
                            sum += wt * zv;
                            w_sum += wt;
                        }
                    }
                }
                next[idx] = if w_sum > 0.0 { sum / w_sum } else { cur[idx] };
            }
        }
        std::mem::swap(&mut cur, &mut next);
    }
    debug_assert_eq!(cur.len(), n);
    cur
}

#[inline]
fn signed_area_2d(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut area2 = 0.0_f64;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area2 += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * area2
}

#[inline]
fn bbox_2d(pts: &[[f64; 2]]) -> [f64; 4] {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &p in pts {
        min_x = min_x.min(p[0]);
        min_y = min_y.min(p[1]);
        max_x = max_x.max(p[0]);
        max_y = max_y.max(p[1]);
    }
    [min_x, min_y, max_x, max_y]
}

#[inline]
fn bbox_min_dist(a: [f64; 4], b: [f64; 4]) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]).max(0.0);
    let dy = (a[1] - b[3]).max(b[1] - a[3]).max(0.0);
    dx.hypot(dy)
}

#[inline]
fn append_bridge_subdivided(
    dst: &mut Vec<[f64; 2]>,
    from: [f64; 2],
    to: [f64; 2],
    max_seg_len: f64,
) {
    let d = dist2(from, to);
    let step = max_seg_len.clamp(0.15, 0.80);
    if d > step {
        let sub = (d / step).ceil() as usize;
        for k in 1..sub {
            let t = k as f64 / sub as f64;
            dst.push([from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1])]);
        }
    }
}

/// Compute smooth, rate-limited per-vertex adaptive widths in `[0.68 * w0, 1.42 * w0]`
/// across all emitted ribbons (measuring adjacent passes of the same spiral/serpentine
/// while excluding nearby vertices along the same stroke within `2.5 * w0` arc length).
fn compute_adaptive_widths(
    grid: &PatternGrid<'_>,
    ribbons: &[(Vec<[f64; 2]>, bool)],
    w0: f64,
) -> Vec<Vec<f64>> {
    let cell = w0.max(0.25);
    let hkey = |p: [f64; 3]| -> (i32, i32, i32) {
        (
            (p[0] / cell).floor() as i32,
            (p[1] / cell).floor() as i32,
            (p[2] / cell).floor() as i32,
        )
    };

    // Precompute cumulative arc length and 3D coordinates for every vertex.
    let mut ribbon_arc: Vec<Vec<f64>> = Vec::with_capacity(ribbons.len());
    let mut ribbon_pts3: Vec<Vec<[f64; 3]>> = Vec::with_capacity(ribbons.len());
    let mut ribbon_total_len: Vec<f64> = Vec::with_capacity(ribbons.len());
    let mut buckets: HashMap<(i32, i32, i32), Vec<(usize, f64, [f64; 3])>> = HashMap::new();

    for (rid, (pts, is_closed)) in ribbons.iter().enumerate() {
        let mut arcs = Vec::with_capacity(pts.len());
        let mut pts3 = Vec::with_capacity(pts.len());
        let mut acc = 0.0_f64;
        for (i, &p) in pts.iter().enumerate() {
            if i > 0 {
                acc += dist2(pts[i - 1], p);
            }
            let z = grid.sample_z(p[0], p[1]).unwrap_or(0.0);
            let p3 = [p[0], p[1], z];
            arcs.push(acc);
            pts3.push(p3);
        }
        let total = if *is_closed && pts.len() >= 3 {
            acc + dist2(*pts.last().unwrap(), pts[0])
        } else {
            acc
        };
        // Insert dense samples into the 3D spatial hash for accurate neighbor queries.
        let seg_cnt = if *is_closed {
            pts.len()
        } else {
            pts.len().saturating_sub(1)
        };
        for i in 0..seg_cnt {
            let j = (i + 1) % pts.len();
            let a = pts3[i];
            let b = pts3[j];
            let seg_l = dist2(pts[i], pts[j]);
            let sub = ((seg_l / (0.45 * w0)).ceil() as usize).max(1);
            for s in 0..sub {
                let t = s as f64 / sub as f64;
                let q = [
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    a[2] + t * (b[2] - a[2]),
                ];
                let q_arc = arcs[i] + t * seg_l;
                buckets.entry(hkey(q)).or_default().push((rid, q_arc, q));
            }
        }
        if !*is_closed && !pts3.is_empty() {
            let last_i = pts3.len() - 1;
            buckets
                .entry(hkey(pts3[last_i]))
                .or_default()
                .push((rid, arcs[last_i], pts3[last_i]));
        }
        ribbon_arc.push(arcs);
        ribbon_pts3.push(pts3);
        ribbon_total_len.push(total);
    }

    let w_min = 0.68 * w0;
    let w_max = 1.42 * w0;
    let self_arc_excl = 2.5 * w0;
    let max_dw_per_mm = 0.08;
    let mut all_widths = Vec::with_capacity(ribbons.len());

    for (rid, (pts, is_closed)) in ribbons.iter().enumerate() {
        let arcs = &ribbon_arc[rid];
        let pts3 = &ribbon_pts3[rid];
        let total = ribbon_total_len[rid];
        let mut widths = Vec::with_capacity(pts.len());

        for i in 0..pts.len() {
            let p = pts3[i];
            let my_arc = arcs[i];
            let (kx, ky, kz) = hkey(p);
            let mut best_sq = f64::INFINITY;
            for dz in -2..=2 {
                for dy in -2..=2 {
                    for dx in -2..=2 {
                        if let Some(list) = buckets.get(&(kx + dx, ky + dy, kz + dz)) {
                            for &(other_rid, other_arc, q) in list {
                                if other_rid == rid {
                                    let mut da = (other_arc - my_arc).abs();
                                    if *is_closed && total > 0.0 {
                                        da = da.min(total - da);
                                    }
                                    if da < self_arc_excl {
                                        continue;
                                    }
                                }
                                let rx = p[0] - q[0];
                                let ry = p[1] - q[1];
                                let rz = p[2] - q[2];
                                let d2 = rx * rx + ry * ry + rz * rz;
                                if d2 < best_sq {
                                    best_sq = d2;
                                }
                            }
                        }
                    }
                }
            }
            let d_nbr = best_sq.sqrt();
            let w = if d_nbr.is_finite() && d_nbr < 1.85 * w0 {
                d_nbr.clamp(w_min, w_max)
            } else {
                w0.clamp(w_min, w_max)
            };
            widths.push(w);
        }

        // Forward/backward rate-limiting + 1-pass smoothing.
        for i in 1..widths.len() {
            let max_dw = max_dw_per_mm * dist2(pts[i - 1], pts[i]);
            widths[i] = widths[i]
                .clamp(widths[i - 1] - max_dw, widths[i - 1] + max_dw)
                .clamp(w_min, w_max);
        }
        for i in (0..widths.len().saturating_sub(1)).rev() {
            let max_dw = max_dw_per_mm * dist2(pts[i], pts[i + 1]);
            widths[i] = widths[i]
                .clamp(widths[i + 1] - max_dw, widths[i + 1] + max_dw)
                .clamp(w_min, w_max);
        }
        if widths.len() >= 3 {
            let orig = widths.clone();
            for i in 1..(widths.len() - 1) {
                widths[i] = (0.25 * orig[i - 1] + 0.5 * orig[i] + 0.25 * orig[i + 1])
                    .clamp(w_min, w_max);
            }
        }
        all_widths.push(widths);
    }

    all_widths
}

/// Result of continuous scalar print-time field path generation:
/// each entry is `(polyline_xy, is_closed, per_vertex_widths)`.
///
/// Builds a smooth, collision-safe scalar print-time field $T(x, y)$ that tracks smoothed
/// elevation $z_{\text{sm}}$ on steep flanks ($|\nabla z_{\text{sm}}| \ge 0.18$) and blends
/// in a tiny monotonic directional tilt along the dominant ridge spine on flat/gentle regions
/// to break degeneracies. Extracts 3D-surface-spaced iso-levels bottom-to-top, fills any
/// uncovered flat pockets with continuous serpentine ribbons, and links nested closed loops
/// into continuous upward 3D helical spirals and consecutive open contours into continuous
/// uphill serpentine ribbons.
pub fn generate_t_field_ribbons(
    grid: &PatternGrid<'_>,
    w0: f64,
    max_seg_len_mm: f64,
    h_skin: f64,
) -> Vec<(Vec<[f64; 2]>, bool, Vec<f64>)> {
    if grid.nx == 0 || grid.ny == 0 || grid.step <= 0.0 || !w0.is_finite() || w0 <= 1e-4 {
        return Vec::new();
    }

    let n_cells = grid.nx * grid.ny;

    // ------------------------------------------------------------------------
    // Stage 1: Smooth Collision-Safe Print-Time Field T(x, y)
    // ------------------------------------------------------------------------
    let z_sm = smooth_heightfield(grid, 1);
    let sm_grid = PatternGrid {
        nx: grid.nx,
        ny: grid.ny,
        step: grid.step,
        min_x: grid.min_x,
        min_y: grid.min_y,
        z_printable: &z_sm,
        interior_mask: grid.interior_mask,
    };
    let (sm_gx, sm_gy, has_grad) = compute_smoothed_gradients(&sm_grid);
    let (jxx, jxy, jyy) = global_structure_tensor(&sm_grid, &sm_gx, &sm_gy, &has_grad);

    // Dominant ridge-spine unit vector `u_dom` (minor eigenvector of global structure tensor).
    let theta_grad = if jxx + jyy > 1e-8 {
        0.5 * (2.0 * jxy).atan2(jxx - jyy)
    } else {
        0.0
    };
    let u_dom = [-theta_grad.sin(), theta_grad.cos()];

    // Compute interior centroid and span along `u_dom` so the flat-zone tilt is centered
    // and bounded so it never violates `z_prev <= z_cur + 0.5 * h_skin`.
    let mut sum_x = 0.0_f64;
    let mut sum_y = 0.0_f64;
    let mut valid_cnt = 0usize;
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if grid.interior_mask[idx] && z_sm[idx].is_finite() {
                let (cx, cy) = grid.cell_center(ix, iy);
                sum_x += cx;
                sum_y += cy;
                valid_cnt += 1;
                let s = cx * u_dom[0] + cy * u_dom[1];
                s_min = s_min.min(s);
                s_max = s_max.max(s);
            }
        }
    }
    if valid_cnt == 0 {
        return Vec::new();
    }
    let cx0 = sum_x / valid_cnt as f64;
    let cy0 = sum_y / valid_cnt as f64;
    let half_span = (0.5 * (s_max - s_min)).max(1.0);
    // Keep total flat-zone directional tilt strictly tiny (<= 0.003 mm across the part,
    // and always <= 0.008 mm/mm) so it breaks flat-zone degeneracies cleanly without
    // warping curved valley/crest iso-contours across adjacent level steps.
    let eps_tilt = 0.008_f64.min((0.003 / half_span).min((0.25 * h_skin.max(0.05)) / half_span));

    let mut t_field = vec![f64::NAN; n_cells];
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            let zv = grid.z_printable[idx];
            if !zv.is_finite() {
                continue;
            }
            let grad_mag = if has_grad[idx] {
                sm_gx[idx].hypot(sm_gy[idx])
            } else {
                0.0
            };
            let tv = if grad_mag >= 0.18 {
                zv
            } else {
                let u = ((0.18 - grad_mag) / 0.18).clamp(0.0, 1.0);
                let w_flat = u * u * (3.0 - 2.0 * u);
                let (cx, cy) = grid.cell_center(ix, iy);
                let s = (cx - cx0) * u_dom[0] + (cy - cy0) * u_dom[1];
                zv + w_flat * eps_tilt * s
            };
            t_field[idx] = tv;
            if grid.interior_mask[idx] {
                t_min = t_min.min(tv);
                t_max = t_max.max(tv);
            }
        }
    }
    if !t_min.is_finite() || !t_max.is_finite() {
        return Vec::new();
    }

    let t_grid = PatternGrid {
        nx: grid.nx,
        ny: grid.ny,
        step: grid.step,
        min_x: grid.min_x,
        min_y: grid.min_y,
        z_printable: &t_field,
        interior_mask: grid.interior_mask,
    };

    // ------------------------------------------------------------------------
    // Stage 2: 3D-Surface-Spaced Level Extraction
    // ------------------------------------------------------------------------
    let min_slope_tan = 2.0_f64.to_radians().tan();
    let slope_at = |x: f64, y: f64| -> f64 {
        grid.xy_to_cell(x, y).map_or(0.0, |(ix, iy)| {
            let idx = iy * grid.nx + ix;
            if has_grad[idx] {
                sm_gx[idx].hypot(sm_gy[idx])
            } else {
                0.0
            }
        })
    };

    let t_relief = (t_max - t_min).max(0.0);
    let mut occ = SpatialHash3D::new(w0.max(0.25));

    struct LevelContour {
        pts: Vec<[f64; 2]>,
        is_closed: bool,
        bbox: [f64; 4],
    }
    // Extracted contours grouped by ascending iso-level `(t_iso, Vec<LevelContour>)`.
    let mut levels: Vec<(f64, Vec<LevelContour>)> = Vec::new();

    if t_relief >= 0.04 {
        let dt_fine = (w0 * 0.065).clamp(0.022, 0.04);
        let n_levels = ((t_relief / dt_fine).ceil() as usize).clamp(1, 400);
        let dt_step = t_relief / (n_levels as f64 + 1.0);
        let min_3d_sep = 0.80 * w0;
        let min_closed_len = 1.0 * w0;
        let min_open_len = 2.0 * w0;

        let row_ranges = compute_marching_squares_row_ranges(&t_grid);

        for li in 1..=n_levels {
            let iso = t_min + li as f64 * dt_step;
            let raw_contours = extract_marching_squares_contours(&t_grid, iso, &row_ranges);
            if raw_contours.is_empty() {
                continue;
            }

            let mut level_kept: Vec<LevelContour> = Vec::new();

            for (raw_pts, raw_closed) in raw_contours {
                let clipped = clip_contour_to_interior(&raw_pts, raw_closed, grid);
                for (c_pts, c_closed) in clipped {
                    let clean = smooth_and_resample_contour(&c_pts, c_closed, grid, max_seg_len_mm);
                    if (c_closed && clean.len() < 3) || (!c_closed && clean.len() < 2) {
                        continue;
                    }

                    let mut dists = Vec::with_capacity(clean.len());
                    let mut sloped_count = 0usize;
                    for &p in &clean {
                        let zp = grid.sample_z(p[0], p[1]).unwrap_or(iso);
                        let d = occ.nearest_dist([p[0], p[1], zp], 2);
                        dists.push(d);
                        if slope_at(p[0], p[1]) >= min_slope_tan * 0.85 {
                            sloped_count += 1;
                        }
                    }

                    if sloped_count * 4 < clean.len() {
                        continue;
                    }

                    let mut accepted_pieces: Vec<(Vec<[f64; 2]>, bool)> = Vec::new();
                    let min_d = dists.iter().copied().fold(f64::INFINITY, f64::min);
                    let max_d = dists.iter().copied().fold(0.0_f64, f64::max);
                    let well_spaced = dists.iter().filter(|&&d| d >= min_3d_sep).count();

                    if min_d >= 0.65 * w0 && well_spaced * 4 >= clean.len() * 3 {
                        // Keep the entire contour (closed loop or open flank contour) unbroken!
                        accepted_pieces.push((clean, c_closed));
                    } else if max_d >= 1.45 * w0 && well_spaced >= 2 {
                        // Genuinely wide asymmetric-slope gap: extract only the wide-gap arcs
                        // without prematurely shattering full-length contours on earlier levels.
                        let mut ord_pts = clean;
                        let mut ord_keep: Vec<bool> = dists
                            .iter()
                            .zip(ord_pts.iter())
                            .map(|(&d, &p)| {
                                d >= min_3d_sep && slope_at(p[0], p[1]) >= min_slope_tan * 0.75
                            })
                            .collect();
                        if c_closed {
                            if let Some(false_pos) = ord_keep.iter().position(|&k| !k) {
                                ord_pts.rotate_left(false_pos);
                                ord_keep.rotate_left(false_pos);
                            }
                        }
                        let mut run = Vec::new();
                        for (p, &keep) in ord_pts.into_iter().zip(ord_keep.iter()) {
                            if keep {
                                run.push(p);
                            } else if run.len() >= 2 {
                                accepted_pieces.push((std::mem::take(&mut run), false));
                            } else {
                                run.clear();
                            }
                        }
                        if run.len() >= 2 {
                            accepted_pieces.push((run, false));
                        }
                    }

                    for (piece, is_closed) in accepted_pieces {
                        let min_len = if is_closed {
                            min_closed_len
                        } else {
                            min_open_len
                        };
                        if polyline_length(&piece, is_closed) < min_len {
                            continue;
                        }
                        // Stamp dense 3D points into occupancy hash.
                        let seg_cnt = if is_closed { piece.len() } else { piece.len() - 1 };
                        for i in 0..seg_cnt {
                            let a = piece[i];
                            let b = piece[(i + 1) % piece.len()];
                            let l = dist2(a, b);
                            let sub = ((l / (0.35 * w0)).ceil() as usize).max(1);
                            for s in 0..=sub {
                                let t = s as f64 / sub as f64;
                                let px = a[0] + t * (b[0] - a[0]);
                                let py = a[1] + t * (b[1] - a[1]);
                                let pz = grid.sample_z(px, py).unwrap_or(iso);
                                occ.insert([px, py, pz]);
                            }
                        }
                        let bbox = bbox_2d(&piece);
                        level_kept.push(LevelContour {
                            pts: piece,
                            is_closed,
                            bbox,
                        });
                    }
                }
            }

            if !level_kept.is_empty() {
                levels.push((iso, level_kept));
            }
        }
    }

    // ------------------------------------------------------------------------
    // Stage 3: Continuous Helical / Spiral & Serpentine Linking
    // ------------------------------------------------------------------------
    let max_link_dist = 2.2 * w0;
    let uphill_tol = (0.35 * h_skin.max(0.05)).max(0.025);

    let bridge_safe = |a: [f64; 2], b: [f64; 2]| -> bool {
        let d = dist2(a, b);
        if d > max_link_dist {
            return false;
        }
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        if !grid.in_interior(mid[0], mid[1]) {
            return false;
        }
        let steps = ((d / (0.4 * grid.step)).ceil() as usize).max(2);
        for s in 1..steps {
            let t = s as f64 / steps as f64;
            let px = a[0] + t * (b[0] - a[0]);
            let py = a[1] + t * (b[1] - a[1]);
            if !grid.in_interior(px, py) {
                return false;
            }
        }
        let (Some(za), Some(zb)) = (grid.sample_z(a[0], a[1]), grid.sample_z(b[0], b[1])) else {
            return false;
        };
        zb >= za - uphill_tol
    };

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum ChainKind {
        /// Started from a closed loop (still closed if `link_count == 0`, open spiral if `>= 1`).
        Spiral,
        /// Started from an open contour (serpentine ribbon).
        Open,
    }

    struct ActiveChain {
        kind: ChainKind,
        pts: Vec<[f64; 2]>,
        is_closed: bool,
        winding_sign: f64,
        last_t: f64,
        link_count: usize,
        tail_bbox: [f64; 4],
    }

    enum LinkPlan {
        /// Splice a closed loop `L_next` onto an unopened closed loop `chain` at `(i_prev, i_next)`.
        CloseToClose { i_prev: usize, i_next: usize },
        /// Splice a closed loop `L_next` onto the tail of an open spiral/chain at `i_next`.
        TailToClose { i_next: usize },
        /// Stitch an open chain `C_next` onto an open chain.
        OpenToOpen { rev_chain: bool, rev_next: bool },
    }

    let mut active_chains: Vec<ActiveChain> = Vec::new();
    let max_t_gap = 3.0 * w0;

    for (iso, level_contours) in levels {
        let mut contour_used = vec![false; level_contours.len()];
        let mut chain_used = vec![false; active_chains.len()];

        // Build all valid candidate links between active chains from earlier levels and
        // contours at the current level, then greedily assign by shortest bridge distance.
        // Priority: (0 = Spiral<-Closed, 1 = Open<-Open, 2 = Open<-Closed summit cap).
        let mut candidates: Vec<(u8, f64, usize, usize, LinkPlan)> = Vec::new();

        for (ci, chain) in active_chains.iter().enumerate() {
            if iso - chain.last_t > max_t_gap {
                continue;
            }
            for (ki, contour) in level_contours.iter().enumerate() {
                if bbox_min_dist(chain.tail_bbox, contour.bbox) > max_link_dist {
                    continue;
                }

                match (chain.kind, contour.is_closed) {
                    (ChainKind::Spiral, true) => {
                        if chain.is_closed {
                            // Closest vertex pair `(i_prev, i_next)` between two closed loops.
                            let mut best: Option<(f64, usize, usize)> = None;
                            for (ip, &pa) in chain.pts.iter().enumerate() {
                                for (inext, &pb) in contour.pts.iter().enumerate() {
                                    let d = dist2(pa, pb);
                                    if d <= max_link_dist
                                        && best.is_none_or(|(bd, _, _)| d < bd)
                                        && bridge_safe(pa, pb)
                                    {
                                        best = Some((d, ip, inext));
                                    }
                                }
                            }
                            if let Some((d, i_prev, i_next)) = best {
                                candidates.push((
                                    0,
                                    d,
                                    ci,
                                    ki,
                                    LinkPlan::CloseToClose { i_prev, i_next },
                                ));
                            }
                        } else {
                            // Already-open spiral: find closest vertex on `contour` to `tail`.
                            let tail = *chain.pts.last().unwrap();
                            let mut best: Option<(f64, usize)> = None;
                            for (inext, &pb) in contour.pts.iter().enumerate() {
                                let d = dist2(tail, pb);
                                if d <= max_link_dist
                                    && best.is_none_or(|(bd, _)| d < bd)
                                    && bridge_safe(tail, pb)
                                {
                                    best = Some((d, inext));
                                }
                            }
                            if let Some((d, i_next)) = best {
                                candidates.push((0, d, ci, ki, LinkPlan::TailToClose { i_next }));
                            }
                        }
                    }
                    (ChainKind::Open, false) => {
                        let c_first = chain.pts[0];
                        let c_last = *chain.pts.last().unwrap();
                        let n_first = contour.pts[0];
                        let n_last = *contour.pts.last().unwrap();

                        let mut opts: Vec<(f64, bool, bool)> = Vec::with_capacity(4);
                        if bridge_safe(c_last, n_first) {
                            opts.push((dist2(c_last, n_first), false, false));
                        }
                        if bridge_safe(c_last, n_last) {
                            opts.push((dist2(c_last, n_last), false, true));
                        }
                        // Only allow reversing `chain` if it has not yet been linked across levels
                        // (preserving strict bottom-to-top T-monotonicity!).
                        if chain.link_count == 0 {
                            if bridge_safe(c_first, n_first) {
                                opts.push((dist2(c_first, n_first), true, false));
                            }
                            if bridge_safe(c_first, n_last) {
                                opts.push((dist2(c_first, n_last), true, true));
                            }
                        }
                        if let Some(&(d, rev_chain, rev_next)) =
                            opts.iter().min_by(|a, b| a.0.total_cmp(&b.0))
                        {
                            candidates.push((
                                1,
                                d,
                                ci,
                                ki,
                                LinkPlan::OpenToOpen {
                                    rev_chain,
                                    rev_next,
                                },
                            ));
                        }
                    }
                    (ChainKind::Open, true) => {
                        // Summit closed loop can cap an open flank ribbon if no spiral claims it.
                        let tail = *chain.pts.last().unwrap();
                        let mut best: Option<(f64, usize)> = None;
                        for (inext, &pb) in contour.pts.iter().enumerate() {
                            let d = dist2(tail, pb);
                            if d <= max_link_dist
                                && best.is_none_or(|(bd, _)| d < bd)
                                && bridge_safe(tail, pb)
                            {
                                best = Some((d, inext));
                            }
                        }
                        if let Some((d, i_next)) = best {
                            candidates.push((2, d, ci, ki, LinkPlan::TailToClose { i_next }));
                        }
                    }
                    (ChainKind::Spiral, false) => {}
                }
            }
        }

        candidates.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));

        // Store consumed contours as Option so we can move their Vecs cleanly.
        let mut opt_contours: Vec<Option<LevelContour>> =
            level_contours.into_iter().map(Some).collect();

        for (_, _, ci, ki, plan) in candidates {
            if chain_used[ci] || contour_used[ki] {
                continue;
            }
            let Some(mut contour) = opt_contours[ki].take() else {
                continue;
            };
            chain_used[ci] = true;
            contour_used[ki] = true;

            let chain = &mut active_chains[ci];
            match plan {
                LinkPlan::CloseToClose { i_prev, mut i_next } => {
                    let n0 = chain.pts.len();
                    let n1 = contour.pts.len();
                    // Match winding direction so the helical splice is tangent-smooth.
                    let area_next = signed_area_2d(&contour.pts);
                    if chain.winding_sign * area_next < 0.0 {
                        contour.pts.reverse();
                        i_next = n1 - 1 - i_next;
                    }
                    // Rotate `chain.pts` so `i_prev` becomes the last vertex.
                    chain.pts.rotate_left((i_prev + 1) % n0);
                    // Rotate `contour.pts` so `i_next` becomes the first vertex.
                    contour.pts.rotate_left(i_next);

                    let from = *chain.pts.last().unwrap();
                    let to = contour.pts[0];
                    append_bridge_subdivided(&mut chain.pts, from, to, max_seg_len_mm);
                    chain.pts.extend(contour.pts);
                    chain.is_closed = false;
                    chain.last_t = iso;
                    chain.link_count += 1;
                    let new_tail = *chain.pts.last().unwrap();
                    chain.tail_bbox = [new_tail[0], new_tail[1], new_tail[0], new_tail[1]];
                }
                LinkPlan::TailToClose { mut i_next } => {
                    let n1 = contour.pts.len();
                    let area_next = signed_area_2d(&contour.pts);
                    if chain.winding_sign != 0.0 && chain.winding_sign * area_next < 0.0 {
                        contour.pts.reverse();
                        i_next = n1 - 1 - i_next;
                    } else if chain.winding_sign == 0.0 && area_next != 0.0 {
                        chain.winding_sign = area_next.signum();
                    }
                    contour.pts.rotate_left(i_next);

                    let from = *chain.pts.last().unwrap();
                    let to = contour.pts[0];
                    append_bridge_subdivided(&mut chain.pts, from, to, max_seg_len_mm);
                    chain.pts.extend(contour.pts);
                    chain.is_closed = false;
                    chain.last_t = iso;
                    chain.link_count += 1;
                    let new_tail = *chain.pts.last().unwrap();
                    chain.tail_bbox = [new_tail[0], new_tail[1], new_tail[0], new_tail[1]];
                }
                LinkPlan::OpenToOpen {
                    rev_chain,
                    rev_next,
                } => {
                    if rev_chain {
                        chain.pts.reverse();
                    }
                    if rev_next {
                        contour.pts.reverse();
                    }
                    let from = *chain.pts.last().unwrap();
                    let to = contour.pts[0];
                    append_bridge_subdivided(&mut chain.pts, from, to, max_seg_len_mm);
                    if dist2(from, to) > 1e-6 {
                        chain.pts.extend(contour.pts);
                    } else {
                        chain.pts.extend(contour.pts.into_iter().skip(1));
                    }
                    chain.last_t = iso;
                    chain.link_count += 1;
                    let new_tail = *chain.pts.last().unwrap();
                    chain.tail_bbox = [new_tail[0], new_tail[1], new_tail[0], new_tail[1]];
                }
            }
        }

        // Start new active chains for any unlinked contours at this level.
        for contour in opt_contours.into_iter().flatten() {
            let (kind, winding_sign, tail_bbox) = if contour.is_closed {
                let area = signed_area_2d(&contour.pts);
                (
                    ChainKind::Spiral,
                    if area >= 0.0 { 1.0 } else { -1.0 },
                    contour.bbox,
                )
            } else {
                let first = contour.pts[0];
                let last = *contour.pts.last().unwrap();
                (
                    ChainKind::Open,
                    0.0,
                    [
                        first[0].min(last[0]),
                        first[1].min(last[1]),
                        first[0].max(last[0]),
                        first[1].max(last[1]),
                    ],
                )
            };
            active_chains.push(ActiveChain {
                kind,
                pts: contour.pts,
                is_closed: contour.is_closed,
                winding_sign,
                last_t: iso,
                link_count: 0,
                tail_bbox,
            });
        }
    }

    // ------------------------------------------------------------------------
    // Stage 4: Flat-Zone Seamless Coverage + Ordering + Adaptive Widths
    // ------------------------------------------------------------------------
    let mut tagged_ribbons: Vec<(f64, Vec<[f64; 2]>, bool)> = Vec::new();
    let min_ribbon_len = 2.0 * w0;

    let mean_z_of = |pts: &[[f64; 2]]| -> f64 {
        let mut z_sum = 0.0_f64;
        let mut z_cnt = 0usize;
        for &p in pts {
            if let Some(z) = grid.sample_z(p[0], p[1]) {
                z_sum += z;
                z_cnt += 1;
            }
        }
        if z_cnt > 0 {
            z_sum / z_cnt as f64
        } else {
            t_min
        }
    };

    for chain in active_chains {
        if (chain.is_closed && chain.pts.len() < 3) || (!chain.is_closed && chain.pts.len() < 2) {
            continue;
        }
        if polyline_length(&chain.pts, chain.is_closed) < min_ribbon_len {
            continue;
        }
        let mz = mean_z_of(&chain.pts);
        tagged_ribbons.push((mz, chain.pts, chain.is_closed));
    }

    // Fill only genuine uncovered flat pockets (connected regions containing cells with
    // `d > 0.90 * w0`), expanded seamlessly into adjacent `d > 0.55 * w0` cells so real
    // flat borders/plateaus blend cleanly into T-contours without filling narrow
    // already-covered `0.55..0.85 * w0` valley/crest seams with tiny overlapping stubs.
    let mut flat_uncovered_mask = vec![false; n_cells];
    let mut cell_dists = vec![f64::INFINITY; n_cells];
    let mut queue: Vec<usize> = Vec::new();

    for iy in 0..grid.ny {
        for ix in 0..grid.nx {
            let idx = iy * grid.nx + ix;
            if !grid.interior_mask[idx] || !grid.z_printable[idx].is_finite() {
                continue;
            }
            let (cx, cy) = grid.cell_center(ix, iy);
            let cz = grid.z_printable[idx];
            let d = if occ.buckets.is_empty() {
                f64::INFINITY
            } else {
                occ.nearest_dist([cx, cy, cz], 2)
            };
            cell_dists[idx] = d;
            if d > 1.25 * w0 {
                flat_uncovered_mask[idx] = true;
                queue.push(idx);
            }
        }
    }

    // Flood-fill from genuine uncovered pockets (`d > 0.95 * w0`) into `d > 0.55 * w0`.
    let mut head = 0usize;
    while head < queue.len() {
        let idx = queue[head];
        head += 1;
        let ix = idx % grid.nx;
        let iy = idx / grid.nx;
        let nbrs = [
            (ix > 0).then(|| idx - 1),
            (ix + 1 < grid.nx).then(|| idx + 1),
            (iy > 0).then(|| idx - grid.nx),
            (iy + 1 < grid.ny).then(|| idx + grid.nx),
        ];
        for n_idx in nbrs.into_iter().flatten() {
            if !flat_uncovered_mask[n_idx]
                && grid.interior_mask[n_idx]
                && grid.z_printable[n_idx].is_finite()
                && cell_dists[n_idx] > 0.55 * w0
            {
                flat_uncovered_mask[n_idx] = true;
                queue.push(n_idx);
            }
        }
    }

    if !queue.is_empty() {
        let flat_grid = grid.with_mask(&flat_uncovered_mask);
        let flat_angle = if occ.buckets.is_empty() {
            None
        } else {
            Some(u_dom[1].atan2(u_dom[0]))
        };
        let flat_ribbons = generate_serpentine_ribbons(&flat_grid, w0, flat_angle, h_skin);
        for ribbon in flat_ribbons {
            if ribbon.len() < 2 || polyline_length(&ribbon, false) < min_ribbon_len {
                continue;
            }
            let mz = mean_z_of(&ribbon);
            tagged_ribbons.push((mz, ribbon, false));
        }
    }

    // Sort all ribbons bottom-to-top by elevation.
    tagged_ribbons.sort_by(|a, b| a.0.total_cmp(&b.0));

    let ribbons_no_w: Vec<(Vec<[f64; 2]>, bool)> = tagged_ribbons
        .into_iter()
        .map(|(_, pts, is_closed)| (pts, is_closed))
        .collect();
    let all_widths = compute_adaptive_widths(grid, &ribbons_no_w, w0);

    ribbons_no_w
        .into_iter()
        .zip(all_widths)
        .map(|((pts, is_closed), widths)| (pts, is_closed, widths))
        .collect()
}

// ============================================================================
// Standalone Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn make_grid<F, M>(
        nx: usize,
        ny: usize,
        step: f64,
        z_fn: F,
        mask_fn: M,
    ) -> (Vec<f64>, Vec<bool>)
    where
        F: Fn(f64, f64) -> f64,
        M: Fn(f64, f64) -> bool,
    {
        let mut z = vec![f64::NAN; nx * ny];
        let mut mask = vec![false; nx * ny];
        for iy in 0..ny {
            let cy = (iy as f64 + 0.5) * step;
            for ix in 0..nx {
                let cx = (ix as f64 + 0.5) * step;
                let idx = iy * nx + ix;
                let zv = z_fn(cx, cy);
                if zv.is_finite() {
                    z[idx] = zv;
                    mask[idx] = mask_fn(cx, cy);
                }
            }
        }
        (z, mask)
    }

    #[test]
    fn test_serpentine_ribbons_wave_and_hole() {
        let nx = 80;
        let ny = 80;
        let step = 0.5; // 40 x 40 mm tile
        let (z, mask) = make_grid(
            nx,
            ny,
            step,
            |x, _y| 5.0 + 1.0 * (2.0 * PI * x / 25.0).sin(),
            |x, y| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0,
        );
        let grid = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z,
            interior_mask: &mask,
        };

        let ribbons = generate_serpentine_ribbons(&grid, 0.45, None, 0.20);
        assert!(
            !ribbons.is_empty() && ribbons.len() <= 3,
            "smooth 1D wave should stitch into very few continuous ribbons, got {}",
            ribbons.len()
        );
        let total_pts: usize = ribbons.iter().map(|r| r.len()).sum();
        assert!(
            total_pts > 100,
            "expected dense stitched serpentine vertices, got {total_pts}"
        );
        for ribbon in &ribbons {
            for &p in ribbon {
                assert!(
                    grid.in_interior(p[0], p[1]),
                    "ribbon vertex {:?} outside interior_mask",
                    p
                );
            }
        }

        // Now punch a 10mm-diameter bolt hole in the center and verify no turnaround bridges it.
        let (z_hole, mask_hole) = make_grid(
            nx,
            ny,
            step,
            |x, _y| 5.0 + 1.0 * (2.0 * PI * x / 25.0).sin(),
            |x, y| {
                let in_box = x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0;
                let d_hole = (x - 20.0).hypot(y - 20.0);
                in_box && d_hole >= 5.0
            },
        );
        let grid_hole = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_hole,
            interior_mask: &mask_hole,
        };
        let hole_ribbons = generate_serpentine_ribbons(&grid_hole, 0.45, None, 0.20);
        assert!(
            hole_ribbons.len() >= 2,
            "bolt hole should split ribbons cleanly around the hole"
        );
        for ribbon in &hole_ribbons {
            for w in ribbon.windows(2) {
                let steps = ((dist2(w[0], w[1]) / 0.25).ceil() as usize).max(1);
                for s in 0..=steps {
                    let t = s as f64 / steps as f64;
                    let px = w[0][0] + t * (w[1][0] - w[0][0]);
                    let py = w[0][1] + t * (w[1][1] - w[0][1]);
                    assert!(
                        (px - 20.0).hypot(py - 20.0) >= 4.2,
                        "serpentine segment bridged across bolt hole at ({px:.2}, {py:.2})"
                    );
                }
            }
        }
    }

    #[test]
    fn test_topo_contours_dome_with_flat_border() {
        let nx = 80;
        let ny = 80;
        let step = 0.5; // 40 x 40 mm tile
        let r_dome = 11.0;
        let (z, mask) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                let r = (x - 20.0).hypot(y - 20.0);
                if r < r_dome {
                    let u = r / r_dome;
                    5.0 + 3.0 * (1.0 - u * u)
                } else {
                    5.0
                }
            },
            |x, y| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0,
        );
        let grid = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z,
            interior_mask: &mask,
        };

        let w0 = 0.45;
        let paths = generate_topo_contours(&grid, w0, 0.5, 0.20);
        let closed_count = paths.iter().filter(|(_, closed)| *closed).count();
        let open_count = paths.iter().filter(|(_, closed)| !*closed).count();
        assert!(
            closed_count >= 5,
            "expected multiple closed iso-Z rings wrapping the dome, got {closed_count}"
        );
        assert!(
            open_count >= 1,
            "expected serpentine fill ribbons covering the flat border, got {open_count}"
        );

        // Verify strict bottom-to-top elevation ordering across closed iso-Z rings.
        let mut prev_z = f64::NEG_INFINITY;
        for (pts, is_closed) in &paths {
            if !*is_closed {
                continue;
            }
            let mean_z: f64 = pts
                .iter()
                .filter_map(|p| grid.sample_z(p[0], p[1]))
                .sum::<f64>()
                / pts.len() as f64;
            assert!(
                mean_z >= prev_z - 0.05,
                "iso-Z contours not ordered bottom-to-top: {mean_z:.3} < {prev_z:.3}"
            );
            prev_z = mean_z;
        }

        // Verify coverage on both the flat border and the dome (zero big uncovered gaps).
        let mut all_pts: Vec<[f64; 2]> = Vec::new();
        for (pts, is_closed) in &paths {
            let seg_cnt = if *is_closed { pts.len() } else { pts.len() - 1 };
            for i in 0..seg_cnt {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                let sub = ((dist2(a, b) / 0.25).ceil() as usize).max(1);
                for s in 0..=sub {
                    let t = s as f64 / sub as f64;
                    all_pts.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
                }
            }
        }
        let sample_checks = [[5.0, 5.0], [35.0, 35.0], [20.0, 14.0], [26.0, 20.0]];
        for sp in sample_checks {
            let nearest = all_pts
                .iter()
                .map(|&p| dist2(p, sp))
                .fold(f64::INFINITY, f64::min);
            assert!(
                nearest <= 1.6 * w0,
                "uncovered gap at {:?}: nearest path is {:.3} mm away (w0={w0})",
                sp,
                nearest
            );
        }
    }

    #[test]
    fn test_uphill_streamlines_bark() {
        let nx = 80;
        let ny = 80;
        let step = 0.5;
        let (z, mask) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                5.0 + 0.9 * (0.75 * x + 1.4 * (0.16 * y).sin()).sin()
                    + 0.35 * (1.45 * x - 0.7 * (0.22 * y).cos()).sin()
            },
            |x, y| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0,
        );
        let grid = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z,
            interior_mask: &mask,
        };

        let w0 = 0.45;
        let streams = generate_uphill_streamlines(&grid, w0, 0.5);
        assert!(
            streams.len() >= 15,
            "expected rich bark ridge streamlines, got {}",
            streams.len()
        );

        let mut prev_mean_z = f64::NEG_INFINITY;
        for (pts, widths) in &streams {
            assert_eq!(pts.len(), widths.len());
            for &w in widths {
                assert!(
                    w >= 0.68 * w0 - 1e-9 && w <= 1.42 * w0 + 1e-9,
                    "adaptive width {w:.4} out of bounds [{:.4}, {:.4}]",
                    0.68 * w0,
                    1.42 * w0
                );
            }
            let mean_z: f64 = pts
                .iter()
                .filter_map(|p| grid.sample_z(p[0], p[1]))
                .sum::<f64>()
                / pts.len() as f64;
            assert!(
                mean_z >= prev_mean_z - 1e-6,
                "streamlines not ordered uphill: {mean_z:.4} < {prev_mean_z:.4}"
            );
            prev_mean_z = mean_z;
        }
    }

    #[test]
    fn test_choose_auto_pattern() {
        let nx = 80;
        let ny = 80;
        let step = 0.5;
        let in_box = |x: f64, y: f64| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0;

        // 1. Smooth 1D wave -> Serpentine
        let (z_wave, m_wave) = make_grid(
            nx,
            ny,
            step,
            |x, _y| 5.0 + 1.0 * (2.0 * PI * x / 30.0).sin(),
            in_box,
        );
        let g_wave = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_wave,
            interior_mask: &m_wave,
        };
        assert_eq!(choose_auto_pattern(&g_wave), AutoPatternChoice::Serpentine);

        // 2. Low-relief surface -> Serpentine
        let (z_flat, m_flat) = make_grid(
            nx,
            ny,
            step,
            |x, y| 5.0 + 0.1 * (0.3 * x).sin() * (0.3 * y).cos(),
            in_box,
        );
        let g_flat = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_flat,
            interior_mask: &m_flat,
        };
        assert_eq!(choose_auto_pattern(&g_flat), AutoPatternChoice::Serpentine);

        // 3. Dome -> Serpentine (true 3D non-planar uphill serpentine)
        let (z_dome, m_dome) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                let r = (x - 20.0).hypot(y - 20.0);
                if r < 14.0 {
                    5.0 + 2.8 * (1.0 - (r / 14.0).powi(2))
                } else {
                    5.0
                }
            },
            in_box,
        );
        let g_dome = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_dome,
            interior_mask: &m_dome,
        };
        assert_eq!(choose_auto_pattern(&g_dome), AutoPatternChoice::Serpentine);

        // 4. Bark / multi-ridge -> Flow
        let (z_bark, m_bark) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                5.0 + 0.9 * (0.75 * x + 1.4 * (0.16 * y).sin()).sin()
                    + 0.35 * (1.45 * x - 0.7 * (0.22 * y).cos()).sin()
            },
            in_box,
        );
        let g_bark = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_bark,
            interior_mask: &m_bark,
        };
        assert_eq!(choose_auto_pattern(&g_bark), AutoPatternChoice::Flow);

        // 5. 2:1 elliptical dome (high radial score AND high anisotropy) -> Serpentine
        let (z_ellip, m_ellip) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                let u = ((x - 20.0) / 16.0).hypot((y - 20.0) / 8.0);
                if u < 1.0 {
                    5.0 + 3.0 * (1.0 - u * u)
                } else {
                    5.0
                }
            },
            in_box,
        );
        let g_ellip = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z_ellip,
            interior_mask: &m_ellip,
        };
        assert_eq!(choose_auto_pattern(&g_ellip), AutoPatternChoice::Serpentine);
    }

    #[test]
    fn test_serpentine_ribbons_vmax_edge_coverage() {
        // Choose a v-span of ~10.67 * line_spacing (4.8 mm / 0.45 mm) that previously
        // left a ~1.17 * line_spacing uncovered gap near v_max.
        let nx = 80;
        let ny = 40;
        let step = 0.25;
        let line_spacing = 0.45;
        let y_min_box = 2.0;
        let y_max_box = 6.8;
        let (z, mask) = make_grid(
            nx,
            ny,
            step,
            |_x, _y| 5.0,
            |x, y| x >= 2.0 && x <= 18.0 && y >= y_min_box && y <= y_max_box,
        );
        let grid = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z,
            interior_mask: &mask,
        };

        let ribbons = generate_serpentine_ribbons(&grid, line_spacing, Some(0.0), 0.20);
        assert!(!ribbons.is_empty(), "expected non-empty serpentine ribbons");

        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for ribbon in &ribbons {
            for &p in ribbon {
                min_y = min_y.min(p[1]);
                max_y = max_y.max(p[1]);
            }
        }
        // Compute actual interior cell bounds in y (cell centers inside [y_min_box, y_max_box]).
        let mut v_min_actual = f64::INFINITY;
        let mut v_max_actual = f64::NEG_INFINITY;
        for iy in 0..ny {
            for ix in 0..nx {
                if mask[iy * nx + ix] {
                    let (_, cy) = grid.cell_center(ix, iy);
                    v_min_actual = v_min_actual.min(cy);
                    v_max_actual = v_max_actual.max(cy);
                }
            }
        }

        let gap_min = min_y - v_min_actual;
        let gap_max = v_max_actual - max_y;
        assert!(
            gap_min < line_spacing,
            "uncovered gap near v_min: {gap_min:.4} mm >= {line_spacing:.4} mm"
        );
        assert!(
            gap_max < line_spacing,
            "uncovered gap near v_max: {gap_max:.4} mm >= {line_spacing:.4} mm"
        );
    }

    #[test]
    fn test_uphill_streamlines_steep_bark_z_stability() {
        // Steep 30°-35° winding Bark ridge heightfield (peak |∇z| ~ 0.65-0.70, ~33°-35°).
        let nx = 80;
        let ny = 80;
        let step = 0.5; // 40 x 40 mm tile
        let (z, mask) = make_grid(
            nx,
            ny,
            step,
            |x, y| {
                // Winding ridge with amplitude 1.1 mm and wavelength ~10.5 mm -> max slope ~0.66 (~33.4°)
                let phase = 0.60 * x + 1.8 * (0.15 * y).sin();
                5.0 + 1.1 * phase.sin()
            },
            |x, y| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0,
        );
        let grid = PatternGrid {
            nx,
            ny,
            step,
            min_x: 0.0,
            min_y: 0.0,
            z_printable: &z,
            interior_mask: &mask,
        };

        let w0 = 0.45;
        let streams = generate_uphill_streamlines(&grid, w0, 0.5);
        assert!(
            streams.len() >= 15,
            "expected rich steep bark streamlines, got {}",
            streams.len()
        );

        let mut max_steep_z_drift = 0.0_f64;
        let mut steep_span_count = 0usize;
        let mut lengths: Vec<f64> = Vec::with_capacity(streams.len());

        for (pts, _) in &streams {
            let len = polyline_length(pts, false);
            assert!(
                len >= 2.2 * w0 - 1e-6,
                "emitted tiny stub streamline of length {len:.3} mm (< {:.3} mm)",
                2.2 * w0
            );
            lengths.push(len);

            // Inspect maximal contiguous steep-flank spans (|∇z| >= 0.25) along each streamline.
            let mut span_z_ref: Option<f64> = None;
            let mut span_len_pts = 0usize;
            let mut span_max_dev = 0.0_f64;
            for &p in pts {
                if let Some((zv, gx, gy)) = grid.sample_z_and_grad(p[0], p[1]) {
                    if gx.hypot(gy) >= 0.25 {
                        let z0 = *span_z_ref.get_or_insert(zv);
                        span_max_dev = span_max_dev.max((zv - z0).abs());
                        span_len_pts += 1;
                    } else {
                        if span_len_pts >= 5 {
                            steep_span_count += 1;
                            max_steep_z_drift = max_steep_z_drift.max(span_max_dev);
                        }
                        span_z_ref = None;
                        span_len_pts = 0;
                        span_max_dev = 0.0;
                    }
                }
            }
            if span_len_pts >= 5 {
                steep_span_count += 1;
                max_steep_z_drift = max_steep_z_drift.max(span_max_dev);
            }
        }

        lengths.sort_by(|a, b| a.total_cmp(b));
        let median_len = lengths[lengths.len() / 2];
        let max_len = *lengths.last().unwrap();

        assert!(
            steep_span_count >= 10,
            "expected >= 10 steep-flank spans on 33° bark ridges, got {steep_span_count}"
        );
        assert!(
            max_steep_z_drift < 0.06,
            "steep-flank Z drift {max_steep_z_drift:.4} mm exceeded 0.06 mm limit"
        );
        assert!(
            median_len >= 12.0 && max_len >= 30.0,
            "expected long unbroken steep-bark strokes (median={median_len:.2} mm, max={max_len:.2} mm)"
        );

        // Verify dense surface coverage (no big uncovered pockets from spacing hysteresis).
        let mut all_pts: Vec<[f64; 2]> = Vec::new();
        for (pts, _) in &streams {
            all_pts.extend_from_slice(pts);
        }
        let mut checked = 0usize;
        let mut covered = 0usize;
        for iy in (6..ny - 6).step_by(3) {
            for ix in (6..nx - 6).step_by(3) {
                let idx = iy * nx + ix;
                if !mask[idx] {
                    continue;
                }
                let (cx, cy) = grid.cell_center(ix, iy);
                checked += 1;
                let nearest = all_pts
                    .iter()
                    .map(|&p| dist2(p, [cx, cy]))
                    .fold(f64::INFINITY, f64::min);
                if nearest <= 1.35 * w0 {
                    covered += 1;
                }
            }
        }
        assert!(
            covered * 20 >= checked * 19,
            "expected >= 95% interior coverage within 1.35*w0, got {covered}/{checked}"
        );
    }

    #[test]
    fn test_t_field_ribbons_bark_scales_and_hole() {
        let w0 = 0.45;
        let max_seg = 0.5;
        let h_skin = 0.20;

        // --------------------------------------------------------------------
        // 1. Steep 33° winding Bark (40 x 40 mm)
        // --------------------------------------------------------------------
        {
            let nx = 80;
            let ny = 80;
            let step = 0.5;
            let (z, mask) = make_grid(
                nx,
                ny,
                step,
                |x, y| {
                    let phase = 0.60 * x + 1.8 * (0.15 * y).sin();
                    5.0 + 1.1 * phase.sin()
                },
                |x, y| x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0,
            );
            let grid = PatternGrid {
                nx,
                ny,
                step,
                min_x: 0.0,
                min_y: 0.0,
                z_printable: &z,
                interior_mask: &mask,
            };

            let unlinked = generate_topo_contours(&grid, w0, max_seg, h_skin);
            let ribbons = generate_t_field_ribbons(&grid, w0, max_seg, h_skin);

            assert!(
                !ribbons.is_empty(),
                "expected non-empty T-field ribbons on steep Bark"
            );
            assert!(
                ribbons.len() * 2 < unlinked.len(),
                "expected far fewer linked T-field ribbons ({}) than unlinked topo contours ({})",
                ribbons.len(),
                unlinked.len()
            );

            let mut lengths: Vec<f64> = Vec::with_capacity(ribbons.len());
            let mut prev_mean_z = f64::NEG_INFINITY;
            for (pts, is_closed, widths) in &ribbons {
                assert_eq!(pts.len(), widths.len());
                let len = polyline_length(pts, *is_closed);
                assert!(
                    len >= 2.0 * w0 - 1e-6,
                    "emitted tiny < 2*w0 crumb on Bark: {len:.3} mm"
                );
                lengths.push(len);

                for &w in widths {
                    assert!(
                        w >= 0.68 * w0 - 1e-9 && w <= 1.42 * w0 + 1e-9,
                        "adaptive width {w:.4} out of bounds [{:.4}, {:.4}]",
                        0.68 * w0,
                        1.42 * w0
                    );
                }

                let mean_z: f64 = pts
                    .iter()
                    .filter_map(|p| grid.sample_z(p[0], p[1]))
                    .sum::<f64>()
                    / pts.len() as f64;
                assert!(
                    mean_z >= prev_mean_z - 1e-6,
                    "Bark T-field ribbons not ordered monotonically uphill: {mean_z:.4} < {prev_mean_z:.4}"
                );
                prev_mean_z = mean_z;
            }

            lengths.sort_by(|a, b| a.total_cmp(b));
            let median_len = lengths[lengths.len() / 2];
            assert!(
                median_len >= 15.0,
                "expected median Bark stroke length >= 15 mm, got {median_len:.2} mm (n={})",
                ribbons.len()
            );

            // Coverage check: >= 94% interior coverage within 1.35 * w0.
            let mut all_pts: Vec<[f64; 2]> = Vec::new();
            for (pts, is_closed, _) in &ribbons {
                let seg_cnt = if *is_closed { pts.len() } else { pts.len() - 1 };
                for i in 0..seg_cnt {
                    let a = pts[i];
                    let b = pts[(i + 1) % pts.len()];
                    let sub = ((dist2(a, b) / 0.25).ceil() as usize).max(1);
                    for s in 0..=sub {
                        let t = s as f64 / sub as f64;
                        all_pts.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
                    }
                }
            }
            let mut checked = 0usize;
            let mut covered = 0usize;
            for iy in (6..ny - 6).step_by(3) {
                for ix in (6..nx - 6).step_by(3) {
                    let idx = iy * nx + ix;
                    if !mask[idx] {
                        continue;
                    }
                    let (cx, cy) = grid.cell_center(ix, iy);
                    checked += 1;
                    let nearest = all_pts
                        .iter()
                        .map(|&p| dist2(p, [cx, cy]))
                        .fold(f64::INFINITY, f64::min);
                    if nearest <= 1.35 * w0 {
                        covered += 1;
                    }
                }
            }
            let cov_pct = 100.0 * covered as f64 / checked as f64;
            assert!(
                cov_pct >= 94.0,
                "expected >= 94% Bark interior coverage within 1.35*w0, got {cov_pct:.1}% ({covered}/{checked})"
            );
        }

        // --------------------------------------------------------------------
        // 2. Multi-peak Scales (30 x 30 mm, 4 dome peaks)
        // --------------------------------------------------------------------
        {
            let nx = 60;
            let ny = 60;
            let step = 0.5;
            let peaks = [(8.5, 8.5), (21.5, 8.5), (8.5, 21.5), (21.5, 21.5)];
            let r_peak = 6.0;
            let (z, mask) = make_grid(
                nx,
                ny,
                step,
                |x, y| {
                    let mut h = 0.0_f64;
                    for &(px, py) in &peaks {
                        let r = (x - px).hypot(y - py);
                        if r < r_peak {
                            let u = r / r_peak;
                            h = h.max(2.8 * (1.0 - u * u));
                        }
                    }
                    5.0 + h
                },
                |x, y| x >= 1.5 && x <= 28.5 && y >= 1.5 && y <= 28.5,
            );
            let grid = PatternGrid {
                nx,
                ny,
                step,
                min_x: 0.0,
                min_y: 0.0,
                z_printable: &z,
                interior_mask: &mask,
            };

            let raw_topo = generate_topo_contours(&grid, w0, max_seg, h_skin);
            let raw_ring_count = raw_topo.iter().filter(|(_, c)| *c).count();
            let ribbons = generate_t_field_ribbons(&grid, w0, max_seg, h_skin);

            assert!(
                raw_ring_count >= 20,
                "expected >= 20 raw closed rings across 4 scale peaks, got {raw_ring_count}"
            );
            assert!(
                ribbons.len() * 2 < raw_topo.len(),
                "expected helical spiralization to merge scale rings into far fewer strokes: linked={} vs raw={} (raw_rings={})",
                ribbons.len(),
                raw_topo.len(),
                raw_ring_count
            );
            for (pts, is_closed, widths) in &ribbons {
                assert_eq!(pts.len(), widths.len());
                let len = polyline_length(pts, *is_closed);
                assert!(
                    len >= 2.0 * w0 - 1e-6,
                    "emitted tiny < 2*w0 crumb on Scales: {len:.3} mm"
                );
            }
        }

        // --------------------------------------------------------------------
        // 3. Bolt-hole plate (40 x 40 mm, center r = 5 mm hole)
        // --------------------------------------------------------------------
        {
            let nx = 80;
            let ny = 80;
            let step = 0.5;
            let (z, mask) = make_grid(
                nx,
                ny,
                step,
                |x, y| {
                    let phase = 0.55 * x + 1.5 * (0.14 * y).sin();
                    5.0 + 1.0 * phase.sin()
                },
                |x, y| {
                    let in_box = x >= 2.0 && x <= 38.0 && y >= 2.0 && y <= 38.0;
                    let d_hole = (x - 20.0).hypot(y - 20.0);
                    in_box && d_hole >= 5.0
                },
            );
            let grid = PatternGrid {
                nx,
                ny,
                step,
                min_x: 0.0,
                min_y: 0.0,
                z_printable: &z,
                interior_mask: &mask,
            };

            let ribbons = generate_t_field_ribbons(&grid, w0, max_seg, h_skin);
            assert!(
                !ribbons.is_empty(),
                "expected non-empty T-field ribbons on bolt-hole plate"
            );

            for (pts, is_closed, _) in &ribbons {
                for &p in pts {
                    assert!(
                        grid.in_interior(p[0], p[1]),
                        "T-field ribbon vertex {:?} outside interior_mask",
                        p
                    );
                    assert!(
                        (p[0] - 20.0).hypot(p[1] - 20.0) >= 4.5,
                        "T-field ribbon vertex {:?} entered center r=5mm bolt hole",
                        p
                    );
                }
                let seg_cnt = if *is_closed { pts.len() } else { pts.len() - 1 };
                for i in 0..seg_cnt {
                    let a = pts[i];
                    let b = pts[(i + 1) % pts.len()];
                    let steps = ((dist2(a, b) / 0.20).ceil() as usize).max(1);
                    for s in 0..=steps {
                        let t = s as f64 / steps as f64;
                        let px = a[0] + t * (b[0] - a[0]);
                        let py = a[1] + t * (b[1] - a[1]);
                        assert!(
                            (px - 20.0).hypot(py - 20.0) >= 4.2,
                            "T-field ribbon segment bridged into bolt hole at ({px:.2}, {py:.2})"
                        );
                    }
                }
            }
        }
    }
}
