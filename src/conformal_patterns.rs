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
    // Jobard-Lefer hysteresis (`min_sep < seed_sep`): seed tightly enough (`0.92 * w0`) to close
    // diverging valley/flank gaps while letting active streamlines narrow smoothly down to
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

    // Compute smooth adaptive line width per vertex in `[0.88 * w0, 1.30 * w0]`.
    let w_min = 0.88 * w0;
    let w_max = 1.30 * w0;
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

    // Directional ridges / Bark / curved wood grain -> Flow.
    if global_anisotropy >= 0.32 {
        return AutoPatternChoice::Flow;
    }
    if local_coherence >= 0.60
        && (local_coherence - global_anisotropy) >= 0.25
        && radial_score < 0.45
    {
        return AutoPatternChoice::Flow;
    }

    // Isotropic domes, multi-peak scales, organic hills -> true 3D uphill Serpentine
    // (explicit `--conformal-pattern contour` remains available for planar iso-Z Topo rings).
    AutoPatternChoice::Serpentine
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
                    w >= 0.88 * w0 - 1e-9 && w <= 1.30 * w0 + 1e-9,
                    "adaptive width {w:.4} out of bounds [{:.4}, {:.4}]",
                    0.88 * w0,
                    1.30 * w0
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
}
