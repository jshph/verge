#!/usr/bin/env python3
"""Conformal space-filling Hilbert curve on a doubly-curved saddle using Verge.

Demonstrates:
- A 24 x 18 mm structural core that morphs smoothly from a flat Layer 0 bed
  into a doubly-curved hyperbolic saddle (`z_saddle(x, y)`), eliminating
  planar stair-stepping.
- A **single continuous 3rd-order Hilbert space-filling curve** projected
  conformally onto the curved saddle top skin—zero interior travel moves,
  zero retractions across the visible surface.
- Automatic non-planar layer-height recomputation (`deform_z(..., auto_layer_height=True)`),
  parametric ``auto_fan=True``, and full IR + re-lift physical verification.

Usage:
    python3 examples/python/04_conformal_hilbert_saddle.py
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import verge as vg


def _linspace(start: float, stop: float, count: int) -> list[float]:
    if count <= 1:
        return [start]
    step = (stop - start) / (count - 1)
    return [start + i * step for i in range(count)]


def _hilbert_xy(index: int, order_steps: tuple[int, ...] = (1, 2, 4)) -> tuple[float, float]:
    """Map 1D Hilbert index (0..63 for order 3) to 2D coordinates on [-10.5, 10.5] x [-7.875, 7.875]."""
    x = 0
    y = 0
    d = index
    for s in order_steps:
        a = (d // 2) % 2
        b = (d ^ a) % 2
        if b == 0:
            if a == 1:
                x = s - 1 - x
                y = s - 1 - y
            x, y = y, x
        x += s * a
        y += s * b
        d //= 4
    # Center the 8x8 grid (0..7) and scale cleanly inside the 24 x 18 mm saddle
    return ((x - 3.5) * 3.0, (y - 3.5) * 2.25)


def saddle_relief(x: float, y: float) -> float:
    """Doubly-curved hyperbolic saddle relief (mm): rises at X ends, dips at Y ends."""
    return 0.42 * (1.0 + (x / 12.0) ** 2 - (y / 9.0) ** 2)


def main() -> None:
    machine = vg.Machine.p1s()
    base_recipe = machine.default_recipe(
        line_width=0.46,
        layer_height=0.20,
        print_speed=36.0,
        fan_speed=0.0,
        wipe_distance=0.0,
        z_hop=1.0,
    )
    core_recipe = base_recipe.replace(print_speed=26.0, z_hop=1.2)
    skin_recipe = base_recipe.replace(line_width=0.50, print_speed=24.0, z_hop=1.4)

    xs = _linspace(-12.0, 12.0, 97)
    n_core_layers = 8
    paths: list[vg.Path] = []

    # Layers 0..7: Planar base transitioning progressively into the saddle surface
    for layer in range(n_core_layers):
        z_nom = (layer + 1) * 0.20
        rec = base_recipe if layer == 0 else core_recipe
        pts: list[tuple[float, float, float]] = []
        y_val = -9.0
        row_idx = 0
        while y_val <= 9.01:
            row_xs = xs if row_idx % 2 == 0 else list(reversed(xs))
            for x in row_xs:
                pts.append((x, y_val, z_nom))
            y_val += 0.45
            row_idx += 1
        paths.append(
            vg.Path(
                pts,
                role="infill",
                recipe=rec,
                feature_id=f"saddle_core_L{layer}",
                layer=layer,
                closed=False,
            )
        )

    # Layer 8: Single continuous 3rd-order Hilbert curve crowning the curved saddle
    z_skin = (n_core_layers + 1) * 0.20
    corners = [_hilbert_xy(d) for d in range(64)]
    hilbert_pts: list[tuple[float, float, float]] = []
    subdiv = 10
    for (x0, y0), (x1, y1) in zip(corners, corners[1:]):
        for s in range(subdiv):
            u = s / subdiv
            hilbert_pts.append((x0 + u * (x1 - x0), y0 + u * (y1 - y0), z_skin))
    hilbert_pts.append((corners[-1][0], corners[-1][1], z_skin))

    paths.append(
        vg.Path(
            hilbert_pts,
            role="texture",
            recipe=skin_recipe,
            feature_id="conformal_hilbert_skin",
            layer=n_core_layers,
            closed=False,
        )
    )

    # Morph Z smoothly from flat (z <= 0.20 mm) to full saddle relief at the top skin
    z_top_nom = n_core_layers * 0.20
    prog = vg.Program(paths, machine=machine).deform_z(
        lambda x, y, z: z
        + saddle_relief(x, y) * min(1.0, max(0.0, (z - 0.20) / max(0.20, z_top_nom - 0.20))),
        auto_layer_height=True,
        max_seg_len=0.8,
    )

    compiled = prog.compile(
        enable_island_ordering=False,
        enable_cooling_pass=True,
        auto_fan=True,
    )
    report = prog.verify(compiled)
    print(report.summary())
    assert report.ok, f"In-memory verification failed: {report.errors}"

    relifted = vg.check_gcode(compiled.gcode, machine=machine)
    assert relifted["ok"], f"Re-lift verification failed: {relifted['errors']}"

    out_dir = Path(tempfile.gettempdir()) / "verge_examples"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_gcode = out_dir / "04_conformal_hilbert_saddle.gcode"
    out_html = out_dir / "04_conformal_hilbert_saddle.html"
    compiled.save(out_gcode)
    compiled.preview(out_html, report=report, title="Conformal Hilbert Curve on Saddle")
    print(f"Re-lift check: PASS ({len(relifted['errors'])} errors, {len(relifted['warnings'])} warnings)")
    print(f"Wrote G-code:  {out_gcode}")
    print(f"Wrote preview: {out_html}")


if __name__ == "__main__":
    main()
