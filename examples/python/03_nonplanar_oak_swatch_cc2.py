#!/usr/bin/env python3
"""20x20 mm gap-free sculpted non-planar + variable-width oak swatch on Elegoo CC2 (COSMOS).

Demonstrates:
- Layered printer configuration: stock ``Machine.cc2_cosmos()`` preset + personal
  calibration overlay ``examples/configs/cc2_pla_matte_cal.json`` (temp, flow, PA).
- Dense cross-hatched structural core (layers 0..8, ending with 90-deg Y-lines on L8
  perpendicular to the X-flowing oak top skin so top beads never sink into parallel valleys).
- Curved XY oak streamlines on the top 2 skin layers (L9..L10) + concentric knot-eye rings.
- Non-planar Z relief via ``Program.deform_z(..., auto_layer_height=True)``.
- Spacing-adapted variable width + tapered medial gap-fill strands via
  ``Program.adapt_width_to_spacing(..., fill_gaps=True)``.
- Parametric Costa/Bellehumeur/Compton-Post fan control via ``compile(auto_fan=True)``.

Usage:
    python3 examples/python/03_nonplanar_oak_swatch_cc2.py
"""

from __future__ import annotations

import math
import tempfile
from pathlib import Path

import verge as vg

KX, KY = -1.5, 0.5  # Oval oak knot center (mm)


def deflect_y(x: float, y_base: float, strength: float = 1.0) -> float:
    """Monotonic streamline deflection: fibers part (+/-1.55 mm) around the oval knot."""
    dx = x - KX
    dy0 = y_base - KY
    gauss_x = math.exp(-((dx / 4.4) ** 2))
    gauss_y = math.exp(-((dy0 / 3.8) ** 2))
    part = 1.55 * strength * gauss_x * gauss_y * math.tanh(dy0 / 0.85)
    wave = 0.48 * strength * math.sin(0.30 * x + 0.28 * y_base)
    return y_base + part + wave


def oak_field(x: float, y: float) -> tuple[float, float]:
    """Return ``(grain_ridge in [-1, 1], knot_bump in [0, 1])`` aligned with fibers."""
    dx = x - KX
    dy = y - KY
    r2 = (dx / 4.2) ** 2 + (dy / 2.9) ** 2
    knot = math.exp(-r2 * 1.25)

    y_inv = y - 1.25 * math.exp(-((dx / 4.4) ** 2) - ((dy / 3.8) ** 2)) * math.tanh(dy / 0.95)
    phase = 1.35 * y_inv + 0.50 * math.sin(0.30 * x + 0.28 * y_inv)
    grain = math.cos(phase)
    return grain, knot


def main() -> None:
    overlay_path = Path(__file__).resolve().parents[1] / "configs" / "cc2_pla_matte_cal.json"
    machine = vg.Machine.cc2_cosmos().with_overlay(overlay_path)

    base_l0 = machine.default_recipe(
        line_width=0.50,
        layer_height=0.20,
        print_speed=35.0,
        travel_speed=250.0,
        fan_speed=0.0,
        accel=500.0,
    )
    core_recipe = base_l0.replace(
        line_width=0.42,
        print_speed=45.0,
        z_hop=1.2,
        accel=2000.0,
    )
    skin_recipe = base_l0.replace(
        line_width=0.44,
        print_speed=24.0,
        z_hop=1.6,
        accel=2000.0,
    )

    print(
        f"Machine: {machine.name} | overlay: {overlay_path.name} | "
        f"nozzle={base_l0.nozzle_temp:.0f}C, bed={base_l0.bed_temp:.0f}C, "
        f"flow={base_l0.flow_ratio:.2f}, PA={base_l0.pressure_advance}"
    )

    half = 10.0  # 20 x 20 mm square
    margin = half - 0.22
    inner = margin - 0.36
    paths: list[vg.Path] = []

    # Layers 0..8: Dense cross-hatched structural core (L0..L2 flat, L3..L8 non-planar).
    # Layer 8 runs along Y (90 deg) directly underneath the X-flowing oak skin.
    for layer in range(9):
        z_nom = (layer + 1) * 0.20
        rec = base_l0 if layer == 0 else core_recipe
        lw = 0.50 if layer == 0 else 0.42
        inset = half - 0.5 * lw

        corners = [(-inset, -inset), (inset, -inset), (inset, inset), (-inset, inset)]
        perim_pts: list[tuple[float, float, float]] = []
        n_edge = 1 if layer < 3 else 24
        for c_i in range(4):
            x0, y0 = corners[c_i]
            x1, y1 = corners[(c_i + 1) % 4]
            for s in range(n_edge):
                u = s / n_edge
                perim_pts.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0), z_nom))
        paths.append(
            vg.Path(
                perim_pts,
                role="outer_wall",
                recipe=rec,
                feature_id=f"core_wall_L{layer}",
                layer=layer,
                closed=True,
            )
        )

        y_running = (layer % 2 == 1) or (layer == 8)
        fill_lim = inset - lw * 0.78
        step = lw * 0.96
        n_lines = int(round((2.0 * fill_lim) / step))
        coords = [-fill_lim + (2.0 * fill_lim) * i / max(1, n_lines) for i in range(n_lines + 1)]
        n_pts = 1 if layer < 3 else 36
        fill_pts: list[tuple[float, float, float]] = []
        if not y_running:
            for idx, y in enumerate(coords):
                x0, x1 = (-fill_lim, fill_lim) if idx % 2 == 0 else (fill_lim, -fill_lim)
                for s in range(n_pts + 1):
                    u = s / n_pts
                    fill_pts.append((x0 + u * (x1 - x0), y, z_nom))
        else:
            for idx, x in enumerate(coords):
                y0, y1 = (-fill_lim, fill_lim) if idx % 2 == 0 else (fill_lim, -fill_lim)
                for s in range(n_pts + 1):
                    u = s / n_pts
                    fill_pts.append((x, y0 + u * (y1 - y0), z_nom))

        paths.append(
            vg.Path(
                fill_pts,
                role="infill",
                recipe=rec,
                feature_id=f"core_fill_L{layer}",
                layer=layer,
                closed=False,
            )
        )

    # Layers 9..10 (top 2 skin layers): Curved oak streamlines + concentric knot-eye rings
    n_y = 39
    n_x = 48
    for layer in (9, 10):
        z_nom = (layer + 1) * 0.20

        corners = [(-margin, -margin), (margin, -margin), (margin, margin), (-margin, margin)]
        border_pts: list[tuple[float, float, float]] = []
        for c_i in range(4):
            x0, y0 = corners[c_i]
            x1, y1 = corners[(c_i + 1) % 4]
            for s in range(24):
                u = s / 24.0
                border_pts.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0), z_nom))
        paths.append(
            vg.Path(
                border_pts,
                role="outer_wall",
                recipe=skin_recipe,
                feature_id=f"oak_border_L{layer}",
                layer=layer,
                closed=True,
            )
        )

        ys = [-inner + (2.0 * inner) * j / (n_y - 1) for j in range(n_y)]
        xs_fwd = [-inner + (2.0 * inner) * i / n_x for i in range(n_x + 1)]
        surf_pts: list[tuple[float, float, float]] = []
        for j, y_base in enumerate(ys):
            xs = xs_fwd if j % 2 == 0 else list(reversed(xs_fwd))
            for x in xs:
                y_cur = deflect_y(x, y_base, strength=1.0)
                surf_pts.append((x, max(-inner, min(inner, y_cur)), z_nom))

        paths.append(
            vg.Path(
                surf_pts,
                role="texture",
                recipe=skin_recipe,
                feature_id=f"oak_skin_L{layer}",
                layer=layer,
                closed=False,
            )
        )

        if layer == 10:
            for r_idx, (rx, ry) in enumerate([(2.1, 1.05), (1.05, 0.48)]):
                ring_pts = [
                    (
                        KX + rx * math.cos(2.0 * math.pi * i / 36),
                        KY + ry * math.sin(2.0 * math.pi * i / 36),
                        z_nom + 0.14,
                    )
                    for i in range(36)
                ]
                paths.append(
                    vg.Path(
                        ring_pts,
                        role="outer_wall",
                        recipe=skin_recipe.replace(line_width=0.52, print_speed=22.0),
                        feature_id=f"oak_knot_eye_L{layer}_{r_idx}",
                        layer=layer,
                        closed=True,
                    )
                )

    def z_relief(x: float, y: float, z: float) -> float:
        if z <= 0.60 + 1e-6:
            return z
        fade = min(1.0, max(0.0, (z - 0.60) / 1.60))
        edge_dist = min(half - abs(x), half - abs(y))
        edge_fade = min(1.0, max(0.0, (edge_dist - 0.25) / 1.2))
        grain, knot = oak_field(x, y)
        return z + fade * edge_fade * (0.10 * (0.5 + 0.5 * grain) + 0.17 * knot)

    prog = (
        vg.Program(paths, machine=machine)
        .deform_z(z_relief, auto_layer_height=True, max_seg_len=0.7)
        .adapt_width_to_spacing(
            roles=("texture",),
            overlap=1.06,
            clamp_to_nozzle=True,
            adapt_speed=True,
            fill_gaps=True,
            min_gap_length=1.5,
        )
    )

    gap_fills = [n for n in prog.nodes if isinstance(n, vg.Path) and "_gapfill_" in n.feature_id]
    print(f"adapt_width_to_spacing inserted {len(gap_fills)} tapered medial gap-fill strand(s)")

    compiled = prog.compile(enable_cooling_pass=True, auto_fan=True)
    report = prog.verify(compiled)
    print(report.summary())
    assert report.ok, f"In-memory verification failed: {report.errors}"

    relifted = vg.check_gcode(compiled.gcode, machine=machine)
    assert relifted["ok"], f"Re-lift verification failed: {relifted['errors']}"

    out_dir = Path(tempfile.gettempdir()) / "verge_examples"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_gcode = out_dir / "03_nonplanar_oak_swatch_cc2.gcode"
    out_html = out_dir / "03_nonplanar_oak_swatch_cc2.html"
    compiled.save(out_gcode)
    compiled.preview(out_html, report=report, title="20mm Gap-Free Non-Planar Oak Swatch (CC2)")
    print(f"Re-lift check: PASS ({len(relifted['errors'])} errors, {len(relifted['warnings'])} warnings)")
    print(f"Wrote G-code:  {out_gcode}")
    print(f"Wrote preview: {out_html}")


if __name__ == "__main__":
    main()
