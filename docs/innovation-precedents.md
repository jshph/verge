# Cutting-Edge Slicer & Toolpath Innovation Precedents for `pathcraft-rs`

This brief synthesizes real-world FDM toolpath innovations from **OrcaSlicer**, **PrusaSlicer**, **Klipper**, **SIGGRAPH / academic manufacturing**, and expert FDM communities into concrete, implementable math and compiler/verifier passes for `pathcraft-rs`.

---

## 1. Scarf Seams (OrcaSlicer)

**Problem:** Traditional perimeter loops end in a vertical "butt joint" where instantaneous stop/start pressure transients and Z-steps leave a visible ridge or pit on outer walls.

**Mechanism:** Replace the single-point butt joint with an overlapping, tapered 3D wedge along the closed contour of length $L$ (`scarf_length`, typically `15–25 mm`) discretized into $N$ micro-segments (`scarf_steps`, typically `10–20`).

### Exact Math
Given a closed outer perimeter at nominal layer Z-height $Z_{\text{layer}}$, layer height $H$, nominal extrusion per unit length $e_0$, and optional start-height offset $H_{\text{start}} = \alpha_0 H$ (`scarf_start_height`, typically `0%–50%` of $H$):

1. **Discretization:** Divide scarf overlap $L$ into $N$ steps of length $\Delta s = L / N$. For step $i \in \{0, \dots, N-1\}$, define normalized progress:
   $$t_i = \frac{i + 0.5}{N} \in (0, 1)$$
2. **Incoming Lead-In Ramp (start of loop, $s \in [0, L]$):**
   - **Z-ramp:** Ramps smoothly from the underlying layer top up to $Z_{\text{layer}}$:
     $$Z_{\text{in}}(t) = (Z_{\text{layer}} - H) + H_{\text{start}} + (H - H_{\text{start}}) \cdot t$$
   - **Flow ramp:** Scales extrusion cross-section proportionally to local bead height:
     $$F_{\text{in}}(t) = F_{\text{base}} \cdot \left(\alpha_0 + (1 - \alpha_0)\,t\right)$$
3. **Outgoing Tail-Out Ramp (overlapping tail past seam anchor, $s \in [0, L]$):**
   - **Z-profile:** Holds at $Z_{\text{layer}}$ (so the flat top of the outgoing wedge mates cleanly with the sloped underside of the incoming wedge).
   - **Complementary flow ramp:** Tapers down to zero so local combined volume is conserved:
     $$F_{\text{out}}(t) = F_{\text{base}} \cdot (1 - \alpha_0)(1 - t)$$
   - **Volume conservation invariant:**
     $$F_{\text{in}}(t) + F_{\text{out}}(t) = F_{\text{base}} \quad \forall\, t \in [0, 1]$$
4. **Conditional Gating:** Skip scarfing if the seam anchor sits on a sharp corner (turn angle $> \theta_{\text{sharp}}$, e.g. $45^\circ$—where a corner naturally hides the seam) or if overhang fraction exceeds a threshold (e.g. $> 25\%$).

**`pathcraft-rs` Fit:** `ProcessRecipe::scarf_seam_length` already exists in `src/ir.rs`. A compiler pass splits closed `Role::OuterWall` polylines into `SegmentValue::PerSegment` Z/E ramps, and the physical verifier can check volume conservation and max Z-step $\le H / N$.

---

## 2. Small Area Flow Compensation (SAFC) & Polyhole / Hole Compensation

### 2A. Small Area Flow Compensation (SAFC — OrcaSlicer / Alexander T. Moss)
**Problem:** On short solid-infill and top-surface lines ($L < 10\text{ mm}$, e.g., lettering, bosses, thin ribs), the toolhead never reaches steady-state velocity/backpressure and turnaround bead overlap causes systematic over-extrusion and pilling.

**Mechanism:** Map individual extrusion segment length $L$ (mm) to a flow correction factor $F(L)$ via an empirical control-point table $\{(L_k, F_k)\}_{k=0}^{m}$ with mandatory anchor $L_0 = 0$, interpolated using **PCHIP (Piecewise Cubic Hermite Interpolating Polynomial)** (Fritsch–Carlson).

### Exact Math (PCHIP)
Given sorted knots $L_0 < L_1 < \dots < L_m$, secant slopes $\delta_k = \frac{F_{k+1} - F_k}{L_{k+1} - L_k}$, and intervals $h_k = L_{k+1} - L_k$:
1. **Monotonicity-preserving tangents $d_k$:**
   - If $\delta_{k-1} \cdot \delta_k \le 0$, set $d_k = 0$ (strictly prevents overshoot/oscillation).
   - Otherwise, weighted harmonic mean:
     $$w_1 = 2 h_k + h_{k-1}, \quad w_2 = h_k + 2 h_{k-1}, \quad d_k = \frac{w_1 + w_2}{\frac{w_1}{\delta_{k-1}} + \frac{w_2}{\delta_k}}$$
2. **Cubic Hermite evaluation** on $L \in [L_k, L_{k+1}]$ with $u = \frac{L - L_k}{h_k}$:
   $$F(L) = (2u^3 - 3u^2 + 1)F_k + (u^3 - 2u^2 + u)h_k d_k + (-2u^3 + 3u^2)F_{k+1} + (u^3 - u^2)h_k d_{k+1}$$
3. **Applied extrusion:** $\Delta E_{\text{final}} = \Delta E_{\text{nominal}} \cdot F(L) \cdot F_{\text{filament}}$. Applied to short `Role::Infill` / top-surface / solid-fill spans.

### 2B. Polyholes (Nophead) & Contour-Aware Hole Compensation
**Problem:** Printed internal circular holes consistently come out undersized due to (1) polygon chord faceting (CAD/STL inscribes chords inside the true circle) and (2) inward polymer tension/shrinkage along concave arcs.

### Exact Math
Keep the three dimensional error sources orthogonal:
1. **Nophead Polyhole Correction (faceting error):** To guarantee an inscribed clearance radius $R_{\text{inner}}$ for an $n$-gon hole, expand vertices to the circumscribed radius:
   $$n = \max\!\left(\operatorname{round}(2 \cdot d_{\text{inner}}),\; 3\right), \qquad R_{\text{outer}} = \frac{R_{\text{inner}}}{\cos\!\left(\frac{\pi}{n}\right)}$$
2. **Topology-Aware Linear Offsets (concavity & bead squish):** Classify closed loops by winding/containment (outer contour vs. internal hole):
   - Internal holes: $r_{\text{hole}}' = r_{\text{hole}} + \delta_{\text{hole}}$ (typically $+0.05\text{ to }+0.15\text{ mm}$).
   - Outer contours: $r_{\text{contour}}' = r_{\text{contour}} + \delta_{\text{contour}}$.
3. **Global Thermal Shrinkage (material contraction):** Affine XY scale $p'_{xy} = s_{xy}\, p_{xy}$ (e.g., $s_{xy} = 1.002\text{–}1.006$ for ABS/ASA/Nylon) applied uniformly *before* linear hole/contour offsets.

---

## 3. Dynamic Overhang Speed + Reverse-on-Odd + Extra Perimeters + Fan Spin-Up Look-Ahead

**Problem:** Steep overhangs droop, curl upward into the nozzle, and delaminate because cooling fans lag behind toolhead arrival and unidirectional nozzle drag accumulates curling torque.

### Exact Heuristics & Math
1. **Overhang Fraction ($\eta$):** For each perimeter segment of width $w$, compute unsupported overhang fraction relative to the union of layer $z - H$ footprints:
   $$\eta = 1 - \frac{w_{\text{supported}}}{w} \in [0, 1]$$
2. **Dynamic Overhang Speed Bands (OrcaSlicer):** Piecewise speed lookup by $\eta$:
   | Overhang Band $\eta$ | Typical Speed (or % of outer wall) |
   | :--- | :--- |
   | $[0.10, 0.25)$ | `60 mm/s` (~50%) |
   | $[0.25, 0.50)$ | `40 mm/s` (~35%) |
   | $[0.50, 0.75)$ | `20 mm/s` (~20%) |
   | $[0.75, 1.00]$ | `10 mm/s` (~10%) |
   *Smoothing:* Ramp speed transitions over $1\text{–}2\text{ mm}$ (or tune Klipper PA smooth time `0.015–0.02 s`) to avoid pressure-advance blobs on sudden `200 -> 15 mm/s` drops.
3. **Reverse-on-Odd / Even:** If a closed perimeter contains segments with $\eta \ge \eta_{\text{rev}}$ (default `0.50`), flip loop winding direction (`CW <-> CCW`) on odd layers (`layer_index % 2 == 1`). This alternates directional nozzle-drag torque and cancels asymmetric curling/warping.
4. **Extra Perimeters on Overhangs:** Where $\eta > 0.25$, insert an additional inward-offset backing loop beneath/behind the overhanging wall so subsequent outer beads have lateral shear support.
5. **Fan Spin-Up Look-Ahead (`fan_speedup_time`) + Kickstart:**
   - Blower fans have physical inertia ($\tau_{\text{fan}} \approx 0.5\text{–}1.5\text{ s}$).
   - **Backward time-integration:** Given a target fan increase $S_{\text{new}} > S_{\text{cur}}$ at node/segment $k$, walk backward through preceding moves $j = k-1, k-2, \dots$ accumulating $\Delta t_j = L_j / v_j$ until $\sum \Delta t_j \ge t_{\text{lead}}$ (`MachineProfile::fan_spinup_time` / `ProcessRecipe::fan_lead_time`), splitting segment $j$ if needed to inject `M106 S{S_new}` early.
   - **Kickstart:** When transitioning from `S0` to a low PWM ($0 < S_{\text{new}} < 75$), emit `M106 S255` for `0.1–0.3 s` before dropping to `S_new` to overcome fan static friction.

**`pathcraft-rs` Fit:** `MachineProfile::fan_spinup_time`, `ProcessRecipe::fan_lead_time`, `Role::Overhang`, and `ExtrudePath::reversed()` are already defined in the IR.

---

## 4. Spiral / Sloped Z-Hop & Ramp Lift vs. Vertical Z-Hop

**Problem:** Standard vertical (`Normal`) Z-hop pulls the nozzle straight up out of the melt pool with zero lateral shear, acting like a syringe that draws out viscous polymer strings and leaves dwell blobs.

### Exact Geometry & Math
Let the retraction lift start at $p_0 = (x_0, y_0, z_0)$, target lift height be $\Delta Z = \text{z\_hop}$, travel destination be $p_1$, and climb angle be $\theta \in (0^\circ, 90^\circ)$ (`travel_slope`, typically $45^\circ$; $\theta = 90^\circ$ degenerates to vertical Z-hop):

1. **Slope (Ramp) Lift:** Blend the vertical lift directly into the initial segment of the XY travel vector $\hat{u} = \frac{(p_1 - p_0)_{xy}}{\|(p_1 - p_0)_{xy}\|}$:
   $$d_{\text{ramp}} = \min\!\left(\frac{\Delta Z}{\tan\theta},\; \frac{\|(p_1 - p_0)_{xy}\|}{2}\right)$$
   Emit diagonal lift $p_0 \to (x_0 + d_{\text{ramp}}\,\hat{u}_x,\; y_0 + d_{\text{ramp}}\,\hat{u}_y,\; z_0 + \Delta Z)$, travel at $z_0 + \Delta Z$, then descend. Lateral motion immediately shears the filament strand.
2. **Spiral Lift (Helical Arc):** When traveling near curled overhangs where a straight diagonal ramp could clip adjacent geometry, lift along a compact upward helix of radius $r$ (typically $r \in [1.0, 2.0] \times d_{\text{nozzle}}$, e.g. `0.4–0.8 mm`) and total sweep angle $\Phi = \frac{\Delta Z}{r \tan\theta}$:
   $$x(\phi) = x_0 + r(\cos\phi - 1), \quad y(\phi) = y_0 + r\sin\phi, \quad z(\phi) = z_0 + \Delta Z \cdot \frac{\phi}{\Phi}, \quad \phi \in [0, \Phi]$$
   - Emit as `G2`/`G3` helical arc (`I, J, Z`) when firmware supports `[gcode_arcs]`, or fallback to $M$-segment `G1` polyline (e.g., $M = \lceil \Phi / 15^\circ \rceil$).
   - **Critical safety guard:** Clamp/verify that the helix bounding circle stays inside `MachineProfile::bed_bounds_object()` (prevents Klipper `Move out of range` errors) and outside `KeepOutZone` polygons.
3. **Auto Lift Policy:** Select **Spiral** when leaving an overhang/small island or when a Slope ramp intersects printed geometry within `PrintheadEnvelope`; otherwise select **Slope**.

---

## 5. Dynamic Flow-Temperature Coupling & Acceleration / SCV Limiting

### 5A. Per-Role Acceleration & Square Corner Velocity (SCV) Limiting
**Problem:** Running infill-grade accelerations (`8,000–10,000 mm/s²`) and high SCV on outer walls excites frame resonance (ringing/ghosting) and rounds sharp corners; running outer-wall acceleration everywhere destroys print time.

**Mechanism:** Emit firmware-specific motion limits per semantic `Role`:
- **Klipper:** `SET_VELOCITY_LIMIT ACCEL={a} SQUARE_CORNER_VELOCITY={scv}`
- **Marlin / Bambu:** `M204 S{a}` (print accel) / `M204 T{a_travel}` and `M205 X{j} Y{j}`

**Heuristics:**
- `Role::OuterWall`, `Role::Optical`, `Role::Texture`: $a \approx 0.25\text{–}0.45\,a_{\max}$ (e.g., `2500–4000 mm/s²`), $\text{SCV} \approx 0.5\text{–}0.7\,\text{SCV}_{\max}$.
- `Role::Overhang`, `Role::Bridge`: $a \approx 0.15\text{–}0.30\,a_{\max}$ to avoid whipping molten spans.
- `Role::Infill`, `Role::InnerWall`, `Role::Travel`: full $a_{\max}$ and $\text{SCV}_{\max}$.
- **Bed-Slinger Y-Axis Coupling:** When `MachineProfile::bed_slinger_y == true`, cap acceleration on moves with high $|v_y| / \|v\|$ or tall $Z$ height ($a_y(Z) = a_{\max} / (1 + \beta Z / Z_{\max})$) to prevent tall parts from wobbling or detaching.

### 5B. Dynamic Flow-Temperature Coupling (Look-Ahead Thermal Control)
**Problem:** Static nozzle temperature forces a tradeoff: too cold at peak volumetric flow ($Q = v \cdot w \cdot h$) causes under-extrusion; too hot at slow detail speeds causes oozing and overhang droop.

**Exact Math:**
1. **Instantaneous Volumetric Flow:** $Q(t) = v(t) \cdot w(t) \cdot h(t)\; [\text{mm}^3/\text{s}]$.
2. **Low-Pass Filtered Demand:** Smooth $Q(t)$ with an exponential moving average over window $\tau_{\text{win}} \approx 3\text{–}6\text{ s}$ (matching hotend thermal inertia) so brief 0.2 s spikes don't trigger useless heater commands.
3. **Temperature Mapping:**
   $$T_{\text{target}}(t) = \operatorname{clamp}\!\left(T_{\text{base}} + k_T \cdot \max(0, \bar{Q}(t + \tau_{\text{lag}}) - Q_{\text{ref}}),\; T_{\min},\; T_{\max}\right)$$
   where $k_T \approx 1.0\text{–}2.0\,^\circ\text{C}/(\text{mm}^3/\text{s})$ and $\tau_{\text{lag}} \approx 3\text{–}8\text{ s}$ is the look-ahead lead time compensating heater block + melt-zone transit lag.
4. **Hysteresis & Emission:** Emit non-blocking `M104 S{T}` (never `M109`) only when $|T_{\text{target}} - T_{\text{last}}| \ge 2^\circ\text{C}$ and at least $2\text{ s}$ have elapsed since the last command.

---

## 6. Non-Planar Ironing, BrickLayers, Interlocking Walls & Continuous Eulerian Paths

1. **BrickLayers (Staggered Interlocking Walls — TengerTechnologies / CNC Kitchen):**
   - **Math:** Keep outer perimeter at nominal $Z = k H$, but shift alternating inner perimeters vertically by $\Delta Z = +0.5 H$ for layers $k \in [k_{\text{start}}, k_{\text{end}} - 1]$ (typically $k_{\text{start}} \ge 2$ to preserve first-layer bed squish and top-layer flatness), with a slight flow boost ($1.05\text{–}1.10\times$) to close micro-voids. Breaks continuous horizontal cleavage planes, increasing Z-tensile/shear strength by ~10–30%.
   - **Non-Planar Sinusoidal Variant:** Modulate $Z(s) = Z_0 + A\sin(2\pi s / \lambda)$ with opposite phase ($\pi$) on adjacent walls ($A \le 0.5 H$), subject to `PrintheadEnvelope` clearance.
2. **Non-Planar Ironing:**
   - Re-trace curved or stepped top surfaces along true 3D surface normals/iso-contours with low flow ($5\text{–}15\%$), tight spacing ($\approx 0.1\text{ mm}$), and slow speed ($15\text{–}30\text{ mm/s}$). Must verify nozzle cone & shroud clearance using `PrintheadEnvelope::clearance_z(r)` against all previously deposited points.
3. **Continuous Eulerian Toolpaths (SIGGRAPH / Thin-Walled & Infill Graph Theory):**
   - Represent a layer's infill or thin-wall skeleton as a planar graph $G = (V, E)$.
   - Identify odd-degree vertices $V_{\text{odd}}$; pair them via minimum-weight perfect matching (or edge doubling along shortest paths) to make every vertex even-degree, then extract a single **Eulerian circuit** (Hierholzer's algorithm) with minimal sharp turns.
   - Eliminates retractions, travel moves, and seam defects across complex lattices/thin walls.

---

## Prioritized Top 5 Universal Innovations for `pathcraft-rs`

Ranked by **universality across ALL 3D prints**, **physical quality/reliability ROI**, **clean fit with `pathcraft-rs`'s Semantic IR**, and **deterministic physical verifiability**:

| Priority | Innovation | Why It Generalizes to ALL Prints | Compiler Pass & Physical Verifier Hook in `pathcraft-rs` |
| :--- | :--- | :--- | :--- |
| **1** | **Scarf Seams (Z + E Ramp)** | Every FDM print has closed outer walls with Z-seams; scarfing removes the #1 universal cosmetic & dimensional seam defect. | `ProcessRecipe::scarf_seam_length` already in IR. Pass splits closed `Role::OuterWall` loops into $N$ `PerSegment` Z/E ramps with conditional corner/overhang gating. Verifier enforces $\sum(F_{\text{in}} + F_{\text{out}}) = F_{\text{base}}$ and bounded Z-slope. |
| **2** | **Spiral / Sloped Z-Hop & Auto-Lift** | Nearly every print has non-extruding travels; replacing vertical Z-hop with Slope/Spiral eliminates stringing blobs and overhang collisions universally. | Pass lowers `TravelMove` with `z_hop > 0` into `Slope` (open travel) or `Spiral` (`G2`/`G3` or segmented `G1` near overhangs). Verifier checks bed-bounds clamping, `KeepOutZone` avoidance, and `PrintheadEnvelope` clearance. |
| **3** | **Fan Spin-Up Look-Ahead + Dynamic Overhang Speed + Reverse-on-Odd** | Every real-world part has overhangs, bridges, or short cooling transitions; combining look-ahead cooling with banded overhang slowdown and alternating winding prevents curling/drooping universally. | `fan_spinup_time`, `fan_lead_time`, `Role::Overhang`, and `ExtrudePath::reversed()` already in IR. Pass runs backward time-integration for `M106` look-ahead + kickstart, scales `print_speed` by $\eta$, and flips odd-layer winding. Verifier scores cooling arrival margin at overhang entry. |
| **4** | **Per-Role Acceleration & SCV Limiting (+ Bed-Slinger Y-Scaling)** | Every print trades off outer-wall surface fidelity (ringing/corners) against infill/travel speed; per-role kinematics improve both quality and cycle time universally. | `ProcessRecipe::accel`, `MachineProfile::square_corner_velocity`, `bed_slinger_y`, and `FirmwareType` already in IR. Pass emits `SET_VELOCITY_LIMIT` (Klipper) or `M204`/`M205` (Marlin/Bambu) on role transitions. Verifier simulates Klipper look-ahead cornering & resonance/jerk bounds. |
| **5** | **Small Area Flow Compensation (PCHIP SAFC) + Polyhole / Hole-vs-Contour Offsets** | Every functional or detailed print has short top-surface fills and circular holes; PCHIP SAFC fixes top-surface over-extrusion while Nophead polyholes + hole offsets fix undersized bolt/bearing fits universally. | Pass evaluates Fritsch–Carlson PCHIP $F(L)$ on short infill/top-surface segments and applies Nophead $1/\cos(\pi/n)$ + linear hole offset on internal closed loops. Verifier checks local volumetric flow density and hole clearance against `TargetGeometry`. |

### Tier 2 (High-Impact Specialized / Future Passes)
- **Dynamic Flow-Temperature Coupling (`M104` look-ahead):** High value on high-flow prints with large speed variance, but depends heavily on per-hotend thermal time constants ($\tau_{\text{lag}}$); best added once the thermal simulator models heater-block inertia.
- **BrickLayers / Non-Planar Ironing / Continuous Eulerian Paths:** Transformative for structural Z-strength, curved top surfaces, and thin-walled lattices, but require multi-wall topology / 3D surface normals / graph-level infill synthesis rather than purely universal per-path compilation.
