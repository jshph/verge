#!/usr/bin/env python3
"""True 3D over-under woven wicker swatch using Verge (zero NumPy required).

Demonstrates a geometry that is structurally impossible in any 2.5D planar slicer:
- A flat 24 x 18 mm structural base (layer 0) for clean bed adhesion.
- Alternating **warp** (Y-running) and **weft** (X-running) twin-bead strands
  that physically arch *over* and dip *under* each other in 3D Z space.
- 3D nozzle/shroud clearance verification confirming every arched bridge clears
  the previously deposited perpendicular strands, plus parametric ``auto_fan``.

Usage:
    python3 examples/python/02_nonplanar_wicker_weave.py
"""

from __future__ import annotations

import math
import tempfile
from pathlib import Path

import verge as vg


def _linspace(start: float, stop: float, count: int) -> list[float]:
    if count <= 1:
        return [start]
    step = (stop - start) / (count - 1)
    return [start + i * step for i in range(count)]


def _wicker_edge(xs: list[float], y_val: float) -> list[tuple[float, float, float]]:
    """Final sinusoidal perimeter strand crowning the front edge of the weave."""
    return [
        (x, y_val, 0.505 + 0.095 * math.cos(2.0 * math.pi * x / 2.65))
        for x in xs
    ]


def main() -> None:
    machine = vg.Machine.p1s()
    base_recipe = machine.default_recipe(
        line_width=0.46,
        layer_height=0.20,
        print_speed=32.0,
        fan_speed=0.0,
        wipe_distance=0.0,
        z_hop=1.0,
    )
    weave_recipe = base_recipe.replace(
        print_speed=24.0,
        wipe_distance=0.0,  # Backtracking wipe along arched strands would clip adjacent ridges; use vertical Z-hop
        z_hop=1.2,
    )

    xs = _linspace(-12.0, 12.0, 193)
    paths: list[vg.Path] = []
    trace_idx = 0

    def add_path(
        pts: list[tuple[float, float, float]],
        layer: int,
        role: str = "texture",
        recipe: vg.Recipe = weave_recipe,
    ) -> None:
        nonlocal trace_idx
        paths.append(
            vg.Path(
                pts,
                role=role,
                recipe=recipe,
                feature_id=f"wicker_{trace_idx}",
                layer=layer,
                closed=False,
            )
        )
        trace_idx += 1

    # Layer 0: Flat 24 x 18 mm solid bed base (alternating raster for minimal travel)
    y_val = -9.0
    row_idx = 0
    while y_val <= 9.01:
        row_xs = xs if row_idx % 2 == 0 else list(reversed(xs))
        add_path([(x, y_val, 0.20) for x in row_xs], layer=0, role="infill", recipe=base_recipe)
        y_val += 0.45
        row_idx += 1

    # Layer 1 (warp base segments) + deferred Layer 3 (arched warp over-bridges)
    bridges: list[list[tuple[float, float, float]]] = []
    bridge_offsets = _linspace(-0.72, 0.72, 25)
    for j in range(-4, 5):
        for dx in (-0.23, 0.23):
            x_strand = j * 2.65 + dx
            left = -9.0
            for k in range(-3, 4):
                if (k + j) % 2 != 0:
                    continue
                mid = k * 2.0
                # Low warp segment running underneath the alternating weft crossings
                ys_seg = _linspace(left, mid - 0.72, 44)
                add_path([(x_strand, y, 0.40) for y in ys_seg], layer=1)
                left = mid + 0.72
                # High arched bridge saved for Layer 3 (deposited *after* the weft)
                bridges.append(
                    [
                        (x_strand, mid + v, 0.59 + 0.055 * math.cos(v * 1.85))
                        for v in bridge_offsets
                    ]
                )
            ys_tail = _linspace(left, 9.0, 44)
            add_path([(x_strand, y, 0.40) for y in ys_tail], layer=1)

    # Layer 2: Continuous non-planar weft strands rising over Layer-1 warp & dipping under Layer-3 bridges
    for k in range(4, -4, -1):
        for dy in (0.23, -0.23):
            y_strand = 2.0 * k + dy
            weft_pts: list[tuple[float, float, float]] = []
            for x in xs:
                wave = (0.5 + 0.5 * math.cos(math.pi * (x / 2.65 + k))) if k != 4 else 0.0
                z = 0.41 + 0.19 * (0.5 + 0.5 * math.cos(2.0 * math.pi * x / 2.65)) * (1.0 - wave**3)
                weft_pts.append((x, y_strand, z))
            add_path(weft_pts, layer=2)

    # Layer 3: Deposit the deferred warp over-bridges cleanly across the weft
    for bridge_pts in bridges:
        add_path(bridge_pts, layer=3)

    # Layer 4: Twin sinusoidal finishing edge strands
    for dy in (0.23, -0.23):
        add_path(_wicker_edge(xs, -8.0 + dy), layer=4, role="outer_wall")

    prog = vg.Program(paths, machine=machine)

    # Preserve exact weave deposition order (island ordering/combing off so bridges stay after weft)
    compiled = prog.compile(
        enable_island_ordering=False,
        enable_combing=False,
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
    out_gcode = out_dir / "02_nonplanar_wicker_weave.gcode"
    out_html = out_dir / "02_nonplanar_wicker_weave.html"
    compiled.save(out_gcode)
    compiled.preview(out_html, report=report, title="3D Over-Under Woven Wicker Swatch")
    print(f"Re-lift check: PASS ({len(relifted['errors'])} errors, {len(relifted['warnings'])} warnings)")
    print(f"Wrote G-code:  {out_gcode}")
    print(f"Wrote preview: {out_html}")


if __name__ == "__main__":
    main()
